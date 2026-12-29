// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * TX ring lifetime, queue draining and flush.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "sfa28_tx.h"

void sfa28_tx_unmap_slot(struct sfa28_dev *sdev,
			 struct sfa28_tx_slot *slot)
{
	u32 i;

	for (i = 0; i < slot->nr_segs; i++) {
		if (slot->seg_page_mask & BIT(i))
			dma_unmap_page(sdev->dev, slot->seg_dmas[i],
				       slot->seg_lens[i], DMA_TO_DEVICE);
		else
			dma_unmap_single(sdev->dev, slot->seg_dmas[i],
					 slot->seg_lens[i], DMA_TO_DEVICE);
	}
	slot->nr_segs = 0;
	slot->seg_page_mask = 0;
}

static void sfa28_tx_clear_all_rings(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac, i;

	rcu_read_lock();
	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];

		spin_lock_bh(&ring->lock);
		for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
			struct sfa28_tx_slot *slot = &ring->slots[i];
			struct sk_buff *skb = slot->skb;

			if (!skb)
				continue;
			if (slot->sta_idx < SFA28_MAX_PEERS) {
				struct ieee80211_sta *pubsta =
					rcu_dereference(sdev->peers[slot->sta_idx]);
				if (pubsta) {
					struct sfa28_sta *ssta =
						(struct sfa28_sta *)pubsta->drv_priv;

					if (READ_ONCE(ssta->sta_gen) ==
					    slot->sta_gen) {
						if (IEEE80211_SKB_CB(skb)->flags &
						    IEEE80211_TX_STATUS_EOSP)
							ieee80211_sta_eosp(pubsta);
						atomic_dec(&ssta->tx_in_flight);
						if (slot->txq_credited &&
						    slot->tid < IEEE80211_NUM_TIDS &&
						    pubsta->txq[slot->tid]) {
							struct sfa28_txq *stxq =
								(struct sfa28_txq *)pubsta->txq[slot->tid]->drv_priv;
							stxq->credits = stxq->credit_limit;
						}
					}
				}
			}
			slot->skb = NULL;
			slot->sta_idx = SFA28_STA_IDX_NONE;
			slot->txq_credited = false;
			sfa28_tx_unmap_slot(sdev, slot);
			ieee80211_free_txskb(sdev->hw, skb);
		}
		ring->free_mask[0] = ~0ULL;
		ring->free_mask[1] = ~0ULL;
		ring->sub_prod = 0;
		ring->cfm_cons = 0;
		ring->in_flight = 0;
		sfa28_tx_wake_stopped_qs_locked(sdev, ring);
		spin_unlock_bh(&ring->lock);
	}
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *pubsta = rcu_dereference(sdev->peers[i]);

		if (!pubsta)
			continue;
		sfa28_tx_purge_sta_filtered(sdev, pubsta);
		if (tx->locks_inited) {
			struct sfa28_sta *ssta =
				(struct sfa28_sta *)pubsta->drv_priv;

			spin_lock_bh(&tx->ps_mask_lock);
			if (atomic_xchg(&ssta->ps_blocked, 0)) {
				ieee80211_sta_block_awake(sdev->hw, pubsta,
							  false);
				atomic_inc(&tx->ps_unblock_awake);
			}
			spin_unlock_bh(&tx->ps_mask_lock);
		}
	}
	rcu_read_unlock();

	if (tx->locks_inited) {
		spin_lock_bh(&tx->ps_mask_lock);
		tx->sta_ps_mask = 0;
		if (sdev->iram_enabled) {
			sfa28_iram_wr32(sdev,
					offsetof(struct sfa28_iram_header, sta_ps_mask),
					0);
			sfa28_iram_wr32(sdev,
					offsetof(struct sfa28_iram_header, sta_ps_mask) +
					sizeof(u32),
					0);
		}
		spin_unlock_bh(&tx->ps_mask_lock);
	}

	if (sdev->iram_enabled) {
		for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
			for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
				u32 soff = tx_sub_slot_off(ac, i);
				u32 coff = tx_cfm_slot_off(ac, i);

				sfa28_iram_wr32(sdev,
					  soff + offsetof(struct sfa28_tx_sub_desc, ctrl),
					  0);
				sfa28_iram_wr32(sdev,
					  coff + offsetof(struct sfa28_tx_cfm_desc, status),
					  0);
			}
		}
		wmb();
	}
}

void sfa28_tx_reset_prof(struct sfa28_dev *sdev)
{
	u32 ac;

	if (!sdev->tx.locks_inited)
		return;
	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &sdev->tx.ac[ac];

		spin_lock_bh(&ring->sched_lock);
		spin_lock(&ring->lock);
		ring->prof_sched_wake = 0;
		ring->prof_sched_poll = 0;
		memset(ring->prof_burst_hist, 0, sizeof(ring->prof_burst_hist));
		ring->prof_credit_starved = 0;
		ring->prof_ring_full = 0;
		ring->prof_doorbells = 0;
		ring->prof_doorbell_mpdus = 0;
		ring->prof_ext_segs = 0;
		ring->prof_linearized = 0;
		spin_unlock(&ring->lock);
		spin_unlock_bh(&ring->sched_lock);
	}
}

int sfa28_tx_init(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	size_t total_slots = SFA28_TX_AC_COUNT * SFA28_TX_RING_SIZE;
	size_t pool_bytes = total_slots * sizeof(struct sfa28_tx_meta_desc);
	size_t ext_bytes = total_slots * SFA28_TX_EXT_SEG_STRIDE;
	u32 ac, i;

	tx->deferred_cleanup = false;
	tx->running = false;
	tx->accepting = false;

	tx->meta_pool_raw = kzalloc(pool_bytes + 64U, GFP_KERNEL);
	if (!tx->meta_pool_raw)
		return -ENOMEM;

	tx->meta_pool = PTR_ALIGN(tx->meta_pool_raw, 64U);
	tx->meta_pool_size = pool_bytes;
	tx->meta_pool_dma = dma_map_single(sdev->dev, tx->meta_pool, pool_bytes,
					   DMA_TO_DEVICE);
	if (dma_mapping_error(sdev->dev, tx->meta_pool_dma) ||
	    (tx->meta_pool_dma & 63U) != 0 ||
	    (u64)tx->meta_pool_dma + pool_bytes - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, tx->meta_pool_dma))
			dma_unmap_single(sdev->dev, tx->meta_pool_dma,
					 pool_bytes, DMA_TO_DEVICE);
		kfree(tx->meta_pool_raw);
		tx->meta_pool_raw = NULL;
		tx->meta_pool = NULL;
		return -ENOMEM;
	}

	tx->ext_pool_raw = kzalloc(ext_bytes + 64U, GFP_KERNEL);
	if (!tx->ext_pool_raw) {
		dma_unmap_single(sdev->dev, tx->meta_pool_dma,
				 pool_bytes, DMA_TO_DEVICE);
		kfree(tx->meta_pool_raw);
		tx->meta_pool_raw = NULL;
		tx->meta_pool = NULL;
		return -ENOMEM;
	}

	tx->ext_pool = PTR_ALIGN(tx->ext_pool_raw, 64U);
	tx->ext_pool_size = ext_bytes;
	tx->ext_pool_dma = dma_map_single(sdev->dev, tx->ext_pool, ext_bytes,
					  DMA_TO_DEVICE);
	if (dma_mapping_error(sdev->dev, tx->ext_pool_dma) ||
	    (tx->ext_pool_dma & 63U) != 0 ||
	    (u64)tx->ext_pool_dma + ext_bytes - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, tx->ext_pool_dma))
			dma_unmap_single(sdev->dev, tx->ext_pool_dma,
					 ext_bytes, DMA_TO_DEVICE);
		kfree(tx->ext_pool_raw);
		tx->ext_pool_raw = NULL;
		tx->ext_pool = NULL;
		dma_unmap_single(sdev->dev, tx->meta_pool_dma,
				 pool_bytes, DMA_TO_DEVICE);
		kfree(tx->meta_pool_raw);
		tx->meta_pool_raw = NULL;
		tx->meta_pool = NULL;
		return -ENOMEM;
	}

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];

		if (!tx->locks_inited) {
			spin_lock_init(&ring->sched_lock);
			spin_lock_init(&ring->lock);
		}
		spin_lock_bh(&ring->lock);
		ring->free_mask[0] = ~0ULL;
		ring->free_mask[1] = ~0ULL;
		ring->sub_prod = 0;
		ring->cfm_cons = 0;
		ring->in_flight = 0;
		ring->stopped_q_mask = 0;
		for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
			size_t flat = ac * SFA28_TX_RING_SIZE + i;

			ring->slots[i].meta_va = &tx->meta_pool[flat];
			ring->slots[i].meta_dma =
				tx->meta_pool_dma +
				flat * sizeof(struct sfa28_tx_meta_desc);
			ring->slots[i].ext_va =
				(struct sfa28_tx_sg_seg *)((u8 *)tx->ext_pool +
							   flat * SFA28_TX_EXT_SEG_STRIDE);
			ring->slots[i].ext_dma =
				tx->ext_pool_dma +
				flat * SFA28_TX_EXT_SEG_STRIDE;
			ring->slots[i].sta_idx = SFA28_STA_IDX_NONE;
			ring->slots[i].txq_credited = false;
		}
		spin_unlock_bh(&ring->lock);
	}
	if (!tx->locks_inited) {
		spin_lock_init(&tx->ps_mask_lock);
		tasklet_setup(&tx->wake_tasklet, sfa28_tx_wake_tasklet);
		tx->locks_inited = true;
	}
	tx->sta_ps_mask = 0;

	return 0;
}

static void sfa28_tx_destroy_resources(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (!tx->meta_pool_raw)
		return;

	sfa28_tx_clear_all_rings(sdev);
	if (tx->ext_pool_raw) {
		dma_unmap_single(sdev->dev, tx->ext_pool_dma,
				 tx->ext_pool_size, DMA_TO_DEVICE);
		kfree(tx->ext_pool_raw);
		tx->ext_pool_raw = NULL;
		tx->ext_pool = NULL;
		tx->ext_pool_dma = 0;
	}
	dma_unmap_single(sdev->dev, tx->meta_pool_dma,
			 tx->meta_pool_size, DMA_TO_DEVICE);
	kfree(tx->meta_pool_raw);
	tx->meta_pool_raw = NULL;
	tx->meta_pool = NULL;
	tx->meta_pool_dma = 0;
	tx->deferred_cleanup = false;
}

void sfa28_tx_fini_pre_reset(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (!tx->meta_pool_raw)
		return;

	if (READ_ONCE(tx->running)) {
		sfa28_tx_quiesce_submit(sdev);
		sfa28_tx_stop(sdev, false);
	}

	if (tx->deferred_cleanup)
		return;

	sfa28_tx_destroy_resources(sdev);
}

void sfa28_tx_fini_post_reset(struct sfa28_dev *sdev)
{
	if (!sdev->tx.meta_pool_raw)
		return;
	sfa28_tx_destroy_resources(sdev);
}

int sfa28_tx_start(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (tx->deferred_cleanup)
		return -EIO;

	sfa28_tx_clear_all_rings(sdev);

	WRITE_ONCE(tx->running, true);
	WRITE_ONCE(tx->accepting, true);
	sfa28_ipc_tx_irq_enable(sdev);
	return 0;
}

void sfa28_tx_quiesce_submit(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac;

	WRITE_ONCE(tx->accepting, false);
	atomic_set(&tx->wake_ac_mask, 0);
	if (tx->locks_inited)
		tasklet_kill(&tx->wake_tasklet);
	/* Synchronize with any concurrent TXQ scheduler or direct submit. */
	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		spin_lock_bh(&tx->ac[ac].sched_lock);
		spin_lock(&tx->ac[ac].lock);
		spin_unlock(&tx->ac[ac].lock);
		spin_unlock_bh(&tx->ac[ac].sched_lock);
	}
}

void sfa28_tx_resume_submit(struct sfa28_dev *sdev)
{
	int ac;

	if (READ_ONCE(sdev->tx.running) && !READ_ONCE(sdev->crashed)) {
		WRITE_ONCE(sdev->tx.accepting, true);
		for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0; ac--)
			sfa28_txq_schedule(sdev, (u32)ac);
	}
}

void sfa28_tx_stop(struct sfa28_dev *sdev, bool hw_quiesced)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (!READ_ONCE(tx->running))
		return;

	sfa28_tx_quiesce_submit(sdev);
	WRITE_ONCE(tx->running, false);
	sfa28_ipc_tx_irq_disable(sdev);

	if (hw_quiesced) {
		sfa28_tx_clear_all_rings(sdev);
	} else {
		WRITE_ONCE(sdev->crashed, true);
		tx->deferred_cleanup = true;
	}
}

void sfa28_tx_irq_notify(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->tx.running) && sdev->rx.napi_dev)
		napi_schedule(&sdev->rx.napi);
}

/* A host slot stays allocated through IRAM, DMA, CAB and all BA retries. */
struct sfa28_tx_filter {
	u8 sta_idx;
	u32 sta_gen;
	int tid;
	u8 key;
	bool match_sta;
};

static bool sfa28_tx_matches(const struct sfa28_tx_slot *slot,
			     const struct sfa28_tx_filter *filter)
{
	if (filter->match_sta)
		return slot->sta_idx == filter->sta_idx &&
		       slot->sta_gen == filter->sta_gen &&
		       (filter->tid < 0 || slot->tid == filter->tid);
	if (filter->key != SFA28_KEY_IDX_NONE)
		return slot->hw_key_idx == filter->key;
	/* CLEAR_ALL retires all peers and keys, including unprotected STA TX. */
	return slot->sta_idx != SFA28_STA_IDX_NONE ||
	       slot->hw_key_idx != SFA28_KEY_IDX_NONE;
}

static bool sfa28_tx_pending(struct sfa28_dev *sdev,
			     const struct sfa28_tx_filter *filter)
{
	unsigned int ac, word;

	if (!READ_ONCE(sdev->tx.running))
		return false;
	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &sdev->tx.ac[ac];

		spin_lock_bh(&ring->lock);
		for (word = 0; word < ARRAY_SIZE(ring->free_mask); word++) {
			u64 used = ~ring->free_mask[word];

			while (used) {
				unsigned int id = word * 64 + __ffs64(used);

				if (sfa28_tx_matches(&ring->slots[id], filter)) {
					spin_unlock_bh(&ring->lock);
					return true;
				}
				used &= used - 1;
			}
		}
		spin_unlock_bh(&ring->lock);
	}
	return false;
}

void sfa28_tx_retire_failed(struct sfa28_dev *sdev, int err)
{
	if (READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed))
		return;
	/* Never reuse a key/peer whose last hardware reference is unknown. */
	dev_err(sdev->dev, "TX retirement failed (%d), quarantining band\n", err);
	WRITE_ONCE(sdev->crashed, true);
	sfa28_schedule_recovery(sdev);
}

static int sfa28_tx_drain(struct sfa28_dev *sdev,
			  const struct sfa28_tx_filter *filter)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);

	while (sfa28_tx_pending(sdev, filter)) {
		if (READ_ONCE(sdev->crashed) || READ_ONCE(sdev->closing))
			return -EIO;
		if (time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		sfa28_tx_irq_notify(sdev);
		usleep_range(200, 500);
	}
	return (READ_ONCE(sdev->crashed) || READ_ONCE(sdev->closing)) ? -EIO : 0;
}

int sfa28_tx_drain_sta(struct sfa28_dev *sdev, const struct sfa28_sta *sta, int tid)
{
	u8 sta_idx = READ_ONCE(sta->sta_idx);
	struct sfa28_tx_filter filter;

	if (sta_idx >= SFA28_MAX_PEERS)
		return 0;

	/* Pair with smp_wmb() in sfa28_sta_add_locked() before reading sta_gen. */
	smp_rmb();
	filter = (struct sfa28_tx_filter){
		.sta_idx = sta_idx,
		.sta_gen = READ_ONCE(sta->sta_gen),
		.tid = tid,
		.key = SFA28_KEY_IDX_NONE,
		.match_sta = true,
	};
	return sfa28_tx_drain(sdev, &filter);
}

int sfa28_tx_drain_key(struct sfa28_dev *sdev, u8 vif_idx,
		       const struct ieee80211_key_conf *key)
{
	const struct sfa28_tx_filter filter = {
		.tid = -1,
		.key = key->hw_key_idx,
	};
	int ret;

	/* Even ordinary multicast can be queued behind CAB until DTIM. */
	if (!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE) &&
	    sfa28_tx_pending(sdev, &filter)) {
		ret = sfa28_fw_set_key(sdev, SFA28_KEY_OP_QUIESCE_GTK, vif_idx,
					SFA28_STA_IDX_NONE, key->keyidx,
					SFA28_KEY_CIPHER_NULL, 0, NULL, 0, NULL);
		if (ret)
			return ret;
	}

	return sfa28_tx_drain(sdev, &filter);
}

int sfa28_tx_drain_security(struct sfa28_dev *sdev)
{
	const struct sfa28_tx_filter filter = {
		.tid = -1,
		.key = SFA28_KEY_IDX_NONE,
	};

	return sfa28_tx_drain(sdev, &filter);
}

static bool sfa28_tx_rings_empty(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac;

	if (atomic_read(&tx->wake_ac_mask) != 0 ||
	    atomic_read(&tx->wake_active) != 0)
		return false;

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];
		bool empty;

		spin_lock_bh(&ring->lock);
		empty = (ring->in_flight == 0);
		spin_unlock_bh(&ring->lock);
		if (!empty)
			return false;
	}
	if (atomic_read(&tx->wake_ac_mask) != 0 ||
	    atomic_read(&tx->wake_active) != 0)
		return false;
	return true;
}

void sfa28_tx_flush(struct sfa28_dev *sdev, bool drop)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);

	if (!READ_ONCE(sdev->tx.running) || READ_ONCE(sdev->crashed))
		return;

	while (!sfa28_tx_rings_empty(sdev)) {
		if (READ_ONCE(sdev->crashed) || READ_ONCE(sdev->closing))
			break;
		if (time_after(jiffies, deadline)) {
			dev_warn(sdev->dev, "tx flush timeout (drop=%d)\n", drop);
			break;
		}
		if (atomic_read(&sdev->tx.wake_ac_mask) && sdev->tx.locks_inited)
			tasklet_schedule(&sdev->tx.wake_tasklet);
		if (sdev->rx.napi_dev)
			napi_schedule(&sdev->rx.napi);
		usleep_range(200, 500);
	}
}
