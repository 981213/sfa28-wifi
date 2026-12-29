// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Split IRAM TX submission/completion rings (128 slots/AC), O(1) out-of-order
 * slot recycling, custom mac80211 TXQ burst scheduling with per-TXQ BAW
 * credit flow control, zero-copy SG DMA mapping, and shared-NAPI TX status
 * completion for Siflower SF19A28.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

#define SFA28_TXQ_SCHED_BURST_MAX	32

static inline u8 sfa28_ceva_ac_to_tid(u32 ceva_ac)
{
	switch (ceva_ac) {
	case 0:
		return 1; /* BK */
	case 2:
		return 4; /* VI */
	case 3:
		return 6; /* VO */
	default:
		return 0; /* BE */
	}
}

static inline u32 tx_sub_slot_off(u32 ac, u32 idx)
{
	u32 slot = idx & (SFA28_TX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_TX_SUB_RINGS +
	       (ac * SFA28_TX_RING_SIZE + slot) *
	       sizeof(struct sfa28_tx_sub_desc);
}

static inline u32 tx_cfm_slot_off(u32 ac, u32 idx)
{
	u32 slot = idx & (SFA28_TX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_TX_CFM_RINGS +
	       (ac * SFA28_TX_RING_SIZE + slot) *
	       sizeof(struct sfa28_tx_cfm_desc);
}

static inline void sfa28_txq_ensure_init_locked(struct sfa28_txq *stxq)
{
	if (unlikely(!stxq->initialized)) {
		stxq->credit_limit = SFA28_TX_NON_BA_CREDITS;
		stxq->credits = SFA28_TX_NON_BA_CREDITS;
		stxq->ba_active = false;
		skb_queue_head_init(&stxq->ps_filtered);
		skb_queue_head_init(&stxq->ps_requeue);
		stxq->initialized = true;
	}
}

static inline int sfa28_tx_alloc_slot_locked(struct sfa28_tx_ac_ring *ring)
{
	int bit;

	BUILD_BUG_ON(SFA28_TX_RING_SIZE != 128);
	if (ring->free_mask[0]) {
		bit = __ffs64(ring->free_mask[0]);
		ring->free_mask[0] &= ~BIT_ULL(bit);
		ring->in_flight++;
		return bit;
	}
	if (ring->free_mask[1]) {
		bit = __ffs64(ring->free_mask[1]);
		ring->free_mask[1] &= ~BIT_ULL(bit);
		ring->in_flight++;
		return bit + 64;
	}
	return -1;
}

static inline void sfa28_tx_stop_linux_q_locked(struct sfa28_dev *sdev,
						struct sfa28_tx_ac_ring *ring,
						u16 linux_ac)
{
	u8 bit = BIT(min_t(u16, linux_ac, SFA28_TX_AC_COUNT - 1));

	if (!(ring->stopped_q_mask & bit)) {
		ring->stopped_q_mask |= bit;
		if (sdev->hw)
			ieee80211_stop_queue(sdev->hw, linux_ac);
	}
}

static inline void sfa28_tx_wake_stopped_qs_locked(struct sfa28_dev *sdev,
						   struct sfa28_tx_ac_ring *ring)
{
	u8 mask = ring->stopped_q_mask;
	u16 q;

	if (!mask)
		return;
	ring->stopped_q_mask = 0;
	if (!sdev->hw)
		return;
	for (q = 0; q < SFA28_TX_AC_COUNT; q++) {
		if (mask & BIT(q))
			ieee80211_wake_queue(sdev->hw, q);
	}
}

static u32 sfa28_encode_rate_step(struct sfa28_dev *sdev,
				  const struct ieee80211_tx_info *info,
				  struct ieee80211_tx_rate *r,
				  bool no_ack, bool no_cck)
{
	bool is_hb = (sdev->cfg->band == SFA28_BAND_HB);
	u32 format_mod = SFA28_FMT_NON_HT;
	u32 mcs_idx = 0;
	u32 bw = 0;
	u32 nav_prot = 0;
	u32 word = 0;
	u32 n_retry;

	if (r->idx < 0 || r->count == 0)
		return 0;

	n_retry = no_ack ? 1U : clamp_t(u32, r->count, 1U, 7U);

	if (r->flags & IEEE80211_TX_RC_VHT_MCS) {
		u8 nss = ieee80211_rate_get_vht_nss(r);
		u8 mcs = ieee80211_rate_get_vht_mcs(r);

		format_mod = SFA28_FMT_VHT;
		mcs_idx = (((u32)(nss > 0 ? nss - 1 : 0) & 0x7U) << 4) |
			  ((u32)mcs & 0xFU);
		if (r->flags & IEEE80211_TX_RC_80_MHZ_WIDTH)
			bw = 2U;
		else if (r->flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
			bw = 1U;
		if (r->flags & IEEE80211_TX_RC_SHORT_GI)
			word |= SFA28_RCX_SHORT_GI_BIT;
	} else if (r->flags & IEEE80211_TX_RC_MCS) {
		format_mod = (r->flags & IEEE80211_TX_RC_GREEN_FIELD) ?
			     SFA28_FMT_HT_GF : SFA28_FMT_HT_MF;
		mcs_idx = (u32)r->idx & 0x7FU;
		if (r->flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
			bw = 1U;
		if (r->flags & IEEE80211_TX_RC_SHORT_GI)
			word |= SFA28_RCX_SHORT_GI_BIT;
	} else {
		/* Legacy CCK/OFDM: 5 GHz rate index 0..7 maps to MAC v10 4..11. */
		u32 hw_rate = (u32)r->idx;

		if (is_hb) {
			hw_rate = min_t(u32, hw_rate, SFA28_NUM_RATES_5GHZ - 1) + 4U;
		} else {
			hw_rate = min_t(u32, hw_rate, SFA28_NUM_RATES_2GHZ - 1);
			if (no_cck && hw_rate < 4U)
				hw_rate = 4U;
		}
		format_mod = SFA28_FMT_NON_HT;
		mcs_idx = hw_rate;
		if (hw_rate <= 3U &&
		    (hw_rate == 0U || !(r->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE)))
			word |= SFA28_RCX_PRE_TYPE_LONG_BIT;
	}

	{
		u32 cur_bw = READ_ONCE(sdev->cur_bw);

		if (bw > cur_bw) {
			bw = cur_bw;
			r->flags &= ~(IEEE80211_TX_RC_80_MHZ_WIDTH |
				      IEEE80211_TX_RC_40_MHZ_WIDTH);
			if (bw == 1U)
				r->flags |= IEEE80211_TX_RC_40_MHZ_WIDTH;
		}
		/*
		 * VHT 20 MHz 1SS/2SS forbids MCS 9 (valid range is MCS 0..8);
		 * normalize unconditionally for both MAC HW and TX status.
		 */
		if (format_mod == SFA28_FMT_VHT && bw == 0U &&
		    (mcs_idx & 0xFU) == 9U) {
			u8 nss = ieee80211_rate_get_vht_nss(r);

			mcs_idx = (mcs_idx & ~0xFU) | 8U;
			ieee80211_rate_set_vht(r, 8, nss ? nss : 1);
		}
	}

	if (!no_ack) {
		if (r->flags & IEEE80211_TX_RC_USE_RTS_CTS)
			nav_prot = 2U;
		else if (r->flags & IEEE80211_TX_RC_USE_CTS_PROTECT)
			nav_prot = 1U;
	}

	if (nav_prot != 0) {
		s8 rts_idx = info->control.rts_cts_rate_idx;
		u32 prot_mcs, prot_bw, prot_fmt;

		if (is_hb) {
			/* 5 GHz strictly requires OFDM protection (6..24 Mbps, hw_rate 4..8). */
			prot_mcs = (rts_idx >= 0) ?
				   min_t(u32, (u32)rts_idx, SFA28_NUM_RATES_5GHZ - 1) + 4U :
				   4U;
			prot_mcs = clamp_t(u32, prot_mcs, 4U, 8U);
			prot_bw = bw;
			prot_fmt = (prot_bw > 0) ? SFA28_FMT_NON_HT_DUP : SFA28_FMT_NON_HT;
		} else {
			if (nav_prot == 1U && !no_cck) {
				prot_mcs = (format_mod == SFA28_FMT_NON_HT &&
					    rts_idx >= 0 && rts_idx <= 3) ?
					   (u32)rts_idx : 3U;
				prot_bw = 0U;
				prot_fmt = SFA28_FMT_NON_HT;
			} else if (format_mod != SFA28_FMT_NON_HT ||
				   mcs_idx >= 4U || no_cck) {
				prot_mcs = (format_mod == SFA28_FMT_NON_HT &&
					    rts_idx >= 4) ?
					   clamp_t(u32, (u32)rts_idx, 4U, 8U) :
					   4U;
				prot_bw = bw;
				prot_fmt = (prot_bw > 0) ?
					   SFA28_FMT_NON_HT_DUP : SFA28_FMT_NON_HT;
			} else {
				prot_mcs = (rts_idx >= 0) ?
					   min_t(u32, (u32)rts_idx, 3U) : 0U;
				prot_bw = 0U;
				prot_fmt = SFA28_FMT_NON_HT;
			}
		}

		word |= (nav_prot & 0x7U) << SFA28_RCX_NAV_PROT_SHIFT;
		word |= (prot_mcs & 0x7FU) << SFA28_RCX_MCS_PROT_SHIFT;
		word |= (prot_bw & 0x3U) << SFA28_RCX_BW_PROT_SHIFT;
		word |= (prot_fmt & 0x7U) << SFA28_RCX_FMT_PROT_SHIFT;
	}

	word |= (mcs_idx & 0x7FU) << SFA28_RCX_MCS_SHIFT;
	word |= (bw & 0x3U) << SFA28_RCX_BW_SHIFT;
	word |= (format_mod & 0x7U) << SFA28_RCX_FORMAT_MOD_SHIFT;
	word |= (n_retry & 0x7U) << SFA28_RCX_N_RETRY_SHIFT;
	return word;
}

static u32 sfa28_default_rate_step(struct sfa28_dev *sdev, bool no_cck,
				   u32 n_retry)
{
	u32 hw_rate = (sdev->cfg->band == SFA28_BAND_HB || no_cck) ? 4U : 0U;
	u32 word = (hw_rate << SFA28_RCX_MCS_SHIFT) |
		   (SFA28_FMT_NON_HT << SFA28_RCX_FORMAT_MOD_SHIFT) |
		   ((n_retry & 0x7U) << SFA28_RCX_N_RETRY_SHIFT);

	if (hw_rate == 0U)
		word |= SFA28_RCX_PRE_TYPE_LONG_BIT;
	return word;
}

u32 sfa28_tx_beacon_rate_ctrl(struct sfa28_dev *sdev)
{
	return sfa28_default_rate_step(sdev, false, 1U);
}

static void sfa28_tx_unmap_slot(struct sfa28_dev *sdev,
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

static bool sfa28_tx_sync_sta_ps_locked(struct sfa28_dev *sdev, u8 sta_idx,
					bool sleeping)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u64 bit;
	bool changed;

	if (sta_idx >= SFA28_MAX_PEERS)
		return false;

	bit = BIT_ULL(sta_idx);
	if (sleeping) {
		changed = !(tx->sta_ps_mask & bit);
		tx->sta_ps_mask |= bit;
	} else {
		changed = !!(tx->sta_ps_mask & bit);
		tx->sta_ps_mask &= ~bit;
	}
	if (changed && sdev->iram_enabled) {
		u32 word = sta_idx >> 5;
		u32 val = (u32)(tx->sta_ps_mask >> (word * 32U));

		sfa28_iram_wr32(sdev,
				offsetof(struct sfa28_iram_header, sta_ps_mask) +
				word * sizeof(u32),
				val);
		wmb();
	}
	return changed;
}

static void sfa28_tx_readvertise_sta_filtered(struct sfa28_dev *sdev,
					      struct ieee80211_sta *sta)
{
	u16 tid;

	if (!sta || !sdev->tx.locks_inited)
		return;

	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_txq *txq = sta->txq[tid];
		struct sfa28_tx_ac_ring *ring;
		struct sfa28_txq *stxq;

		if (!txq)
			continue;
		ring = &sdev->tx.ac[sfa28_linux_to_ceva_ac(txq->ac)];
		stxq = (struct sfa28_txq *)txq->drv_priv;

		spin_lock_bh(&ring->lock);
		if (stxq->initialized && !skb_queue_empty(&stxq->ps_filtered))
			ieee80211_sta_set_buffered(sta, tid, true);
		spin_unlock_bh(&ring->lock);
	}
}

static void sfa28_tx_wake_sta_filtered(struct sfa28_dev *sdev,
				       struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta;
	u16 tid;

	if (!sta || !sdev->hw || !sdev->tx.locks_inited)
		return;
	ssta = (struct sfa28_sta *)sta->drv_priv;
	if (!atomic_read(&ssta->ps_filtered_cnt))
		return;

	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_txq *txq = sta->txq[tid];
		struct sfa28_tx_ac_ring *ring;
		struct sfa28_txq *stxq;
		bool has_filtered;

		if (!txq)
			continue;
		ring = &sdev->tx.ac[sfa28_linux_to_ceva_ac(txq->ac)];
		stxq = (struct sfa28_txq *)txq->drv_priv;

		spin_lock_bh(&ring->lock);
		has_filtered = stxq->initialized &&
			       !skb_queue_empty(&stxq->ps_filtered);
		spin_unlock_bh(&ring->lock);

		if (has_filtered) {
			ieee80211_schedule_txq(sdev->hw, txq);
			sfa28_tx_wake_tx_queue(sdev, txq);
		}
	}
}

static bool sfa28_tx_splice_sta_requeue(struct sfa28_dev *sdev,
					struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	bool spliced = false;
	u16 tid;

	if (!sdev->tx.locks_inited)
		return false;

	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_txq *txq = sta->txq[tid];
		struct sfa28_tx_ac_ring *ring;
		struct sfa28_txq *stxq;

		if (!txq)
			continue;
		ring = &sdev->tx.ac[sfa28_linux_to_ceva_ac(txq->ac)];
		stxq = (struct sfa28_txq *)txq->drv_priv;

		spin_lock_bh(&ring->lock);
		if (stxq->initialized && !skb_queue_empty(&stxq->ps_requeue)) {
			u32 cnt = skb_queue_len(&stxq->ps_requeue);

			/*
			 * Prepend returning in-flight frames ahead of any
			 * newer frames still parked in ps_filtered so CCMP PNs
			 * stay strictly ascending across sleep/wake bounces.
			 */
			skb_queue_splice_init(&stxq->ps_requeue,
					      &stxq->ps_filtered);
			atomic_sub((int)cnt, &ssta->ps_requeue_cnt);
			atomic_add((int)cnt, &ssta->ps_filtered_cnt);
			atomic_add((int)cnt, &ring->ps_filtered_cnt);
			ieee80211_sta_set_buffered(sta, tid, true);
			spliced = true;
		}
		spin_unlock_bh(&ring->lock);
	}
	return spliced;
}

static void sfa28_tx_ps_drain_done(struct sfa28_dev *sdev,
				   struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	bool had_requeue = false;
	bool unblocked = false;

	if (likely(!atomic_read(&ssta->ps_blocked) &&
		   !atomic_read(&ssta->ps_requeue_cnt)))
		return;

	if (atomic_read(&ssta->ps_requeue_cnt) > 0)
		had_requeue = sfa28_tx_splice_sta_requeue(sdev, sta);

	if (atomic_read(&ssta->ps_blocked)) {
		u8 sta_idx = READ_ONCE(ssta->sta_idx);

		spin_lock_bh(&sdev->tx.ps_mask_lock);
		if (atomic_read(&ssta->tx_in_flight) == 0 &&
		    atomic_xchg(&ssta->ps_blocked, 0)) {
			/*
			 * If the peer woke up while drain was in progress,
			 * clear firmware sta_ps_mask only now that all
			 * pre-sleep frames have been accounted for.
			 */
			if (!READ_ONCE(ssta->ps_sleeping) &&
			    sta_idx < SFA28_MAX_PEERS)
				sfa28_tx_sync_sta_ps_locked(sdev, sta_idx,
							    false);
			ieee80211_sta_block_awake(sdev->hw, sta, false);
			atomic_inc(&sdev->tx.ps_unblock_awake);
			unblocked = true;
		}
		spin_unlock_bh(&sdev->tx.ps_mask_lock);
	}

	if ((unblocked || had_requeue) && !READ_ONCE(ssta->ps_sleeping))
		sfa28_tx_wake_sta_filtered(sdev, sta);
}

void sfa28_tx_purge_sta_filtered(struct sfa28_dev *sdev,
				 struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta;
	struct sk_buff_head purged;
	struct sk_buff *skb;
	u16 tid;

	if (!sta || !sdev->tx.locks_inited)
		return;

	ssta = (struct sfa28_sta *)sta->drv_priv;
	__skb_queue_head_init(&purged);
	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_txq *txq = sta->txq[tid];
		struct sfa28_tx_ac_ring *ring;
		struct sfa28_txq *stxq;

		if (!txq)
			continue;
		ring = &sdev->tx.ac[sfa28_linux_to_ceva_ac(txq->ac)];
		stxq = (struct sfa28_txq *)txq->drv_priv;

		spin_lock_bh(&ring->lock);
		if (stxq->initialized) {
			if (!skb_queue_empty(&stxq->ps_requeue)) {
				u32 cnt = skb_queue_len(&stxq->ps_requeue);

				skb_queue_splice_tail_init(&stxq->ps_requeue,
							   &purged);
				atomic_sub((int)cnt, &ssta->ps_requeue_cnt);
			}
			if (!skb_queue_empty(&stxq->ps_filtered)) {
				u32 cnt = skb_queue_len(&stxq->ps_filtered);

				skb_queue_splice_tail_init(&stxq->ps_filtered,
							   &purged);
				atomic_sub((int)cnt, &ssta->ps_filtered_cnt);
				atomic_sub((int)cnt, &ring->ps_filtered_cnt);
				ieee80211_sta_set_buffered(sta, tid, false);
			}
		}
		spin_unlock_bh(&ring->lock);
	}

	while ((skb = __skb_dequeue(&purged)))
		ieee80211_free_txskb(sdev->hw, skb);
}

void sfa28_tx_ps_sleep_enter(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);
	bool kick_fw = false;

	WRITE_ONCE(ssta->ps_sleeping, true);
	smp_mb();
	atomic_inc(&sdev->tx.ps_sleep_enter);
	ieee80211_sta_ps_transition(sta, true);

	/*
	 * mac80211 zeroes driver_buffered_tids on wakeup; re-advertise any
	 * still-queued ps_filtered TIDs if the peer sleeps before drain finishes.
	 */
	if (atomic_read(&ssta->ps_filtered_cnt) > 0)
		sfa28_tx_readvertise_sta_filtered(sdev, sta);

	if (sdev->tx.locks_inited) {
		spin_lock_bh(&sdev->tx.ps_mask_lock);
		kick_fw = sfa28_tx_sync_sta_ps_locked(sdev, sta_idx, true);
		if (atomic_read(&ssta->tx_in_flight) > 0 &&
		    !atomic_xchg(&ssta->ps_blocked, 1)) {
			/*
			 * Re-check after ps_blocked=1 full barrier: either we
			 * see tx_in_flight==0 here, or the final decrement sees
			 * ps_blocked==1 and unblocks under ps_mask_lock.
			 */
			if (atomic_read(&ssta->tx_in_flight) > 0) {
				ieee80211_sta_block_awake(sdev->hw, sta, true);
				atomic_inc(&sdev->tx.ps_block_awake);
			} else {
				atomic_set(&ssta->ps_blocked, 0);
			}
		}
		spin_unlock_bh(&sdev->tx.ps_mask_lock);
	}

	/* Wake firmware TxWork immediately on sleep entry to withdraw queued BAW entries. */
	if (kick_fw && READ_ONCE(sdev->tx.running) &&
	    !READ_ONCE(sdev->crashed) && !READ_ONCE(sdev->closing))
		sfa28_ipc_trigger_tx(sdev);
}

void sfa28_tx_ps_sleep_exit(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);
	bool wake_now = true;

	if (sdev->tx.locks_inited) {
		spin_lock_bh(&sdev->tx.ps_mask_lock);
		if (!atomic_read(&ssta->ps_blocked)) {
			sfa28_tx_sync_sta_ps_locked(sdev, sta_idx, false);
			WRITE_ONCE(ssta->ps_sleeping, false);
		} else {
			/*
			 * Keep firmware sta_ps_mask asserted until pre-sleep
			 * in-flight slots finish draining so newer IRAM frames
			 * cannot overtake withdrawn BAW entries.
			 */
			WRITE_ONCE(ssta->ps_sleeping, false);
			wake_now = false;
		}
		spin_unlock_bh(&sdev->tx.ps_mask_lock);
	} else {
		WRITE_ONCE(ssta->ps_sleeping, false);
	}

	atomic_inc(&sdev->tx.ps_sleep_exit);
	ieee80211_sta_ps_transition(sta, false);
	if (wake_now) {
		smp_mb();
		sfa28_tx_wake_sta_filtered(sdev, sta);
	}
}

void sfa28_tx_ps_sta_cleanup(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);

	sfa28_tx_purge_sta_filtered(sdev, sta);
	if (sdev->tx.locks_inited) {
		spin_lock_bh(&sdev->tx.ps_mask_lock);
		WRITE_ONCE(ssta->ps_sleeping, false);
		sfa28_tx_sync_sta_ps_locked(sdev, sta_idx, false);
		if (atomic_xchg(&ssta->ps_blocked, 0)) {
			ieee80211_sta_block_awake(sdev->hw, sta, false);
			atomic_inc(&sdev->tx.ps_unblock_awake);
		}
		spin_unlock_bh(&sdev->tx.ps_mask_lock);
	} else {
		WRITE_ONCE(ssta->ps_sleeping, false);
	}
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

static u32 sfa28_tx_count_skb_segs(const struct sk_buff *skb, bool *nested)
{
	const struct sk_buff *f;
	u32 n = (skb_headlen(skb) > 0 ? 1U : 0U) + skb_shinfo(skb)->nr_frags;

	skb_walk_frags(skb, f) {
		if (unlikely(skb_has_frag_list(f))) {
			*nested = true;
			return SFA28_TX_MAX_SEGS + 1U;
		}
		n += (skb_headlen(f) > 0 ? 1U : 0U) + skb_shinfo(f)->nr_frags;
	}
	return n;
}

struct sfa28_tx_mapping {
	dma_addr_t seg_dmas[SFA28_TX_MAX_SEGS];
	u16 seg_lens[SFA28_TX_MAX_SEGS];
	u32 seg_page_mask;
	u32 nr_segs;
};

static int sfa28_tx_map_one_skb(struct sfa28_dev *sdev,
				const struct sk_buff *skb,
				struct sfa28_tx_mapping *map)
{
	const struct skb_shared_info *shinfo = skb_shinfo(skb);
	u32 headlen = skb_headlen(skb);
	u32 i;

	if (headlen > 0) {
		dma_addr_t d;

		if (unlikely(map->nr_segs >= SFA28_TX_MAX_SEGS))
			return -EINVAL;
		d = dma_map_single(sdev->dev, skb->data, headlen,
				   DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, d) ||
		    (u64)d + headlen - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, d))
				dma_unmap_single(sdev->dev, d, headlen,
						 DMA_TO_DEVICE);
			return -ENOMEM;
		}
		map->seg_dmas[map->nr_segs] = d;
		map->seg_lens[map->nr_segs] = (u16)headlen;
		map->nr_segs++;
	}

	for (i = 0; i < shinfo->nr_frags; i++) {
		const skb_frag_t *frag = &shinfo->frags[i];
		u32 flen = skb_frag_size(frag);
		dma_addr_t d;

		if (flen == 0)
			continue;
		if (unlikely(map->nr_segs >= SFA28_TX_MAX_SEGS))
			return -EINVAL;
		d = skb_frag_dma_map(sdev->dev, frag, 0, flen, DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, d) ||
		    (u64)d + flen - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, d))
				dma_unmap_page(sdev->dev, d, flen,
					       DMA_TO_DEVICE);
			return -ENOMEM;
		}
		map->seg_dmas[map->nr_segs] = d;
		map->seg_lens[map->nr_segs] = (u16)flen;
		map->seg_page_mask |= BIT(map->nr_segs);
		map->nr_segs++;
	}
	return 0;
}

struct sfa28_tx_rate_plan {
	u32 rate_steps[4];
	u8 rate_tries[4];
	u8 rate_stages;
	u32 total_attempts;
	bool has_ht_vht;
	bool stbc_ok;
};

/* The caller owns the mapped segments until publication transfers them to a slot. */
struct sfa28_tx_prepared {
	struct sfa28_tx_mapping map;
	struct sfa28_tx_rate_plan plan;
	u16 tx_flags;
	u16 stop_linux_ac;
	u8 sta_idx;
	u8 vif_idx;
	u8 key_id;
	u8 tid;
	u8 hw_key_idx;
	bool no_ack;
	bool linearized;
};

static void sfa28_tx_prepare_rates(struct sfa28_dev *sdev,
				   struct ieee80211_tx_info *info,
				   bool no_ack, bool no_cck,
				   struct sfa28_tx_rate_plan *plan)
{
	u32 i;

	memset(plan, 0, sizeof(*plan));
	plan->stbc_ok = true;

	for (i = 0; i < 4 && i < IEEE80211_TX_MAX_RATES; i++) {
		struct ieee80211_tx_rate *r = &info->control.rates[i];
		u32 step = sfa28_encode_rate_step(sdev, info, r, no_ack, no_cck);
		u32 tries;

		if (!step)
			break;
		tries = no_ack ? 1U : clamp_t(u32, r->count, 1U, 7U);
		plan->rate_steps[plan->rate_stages] = step;
		plan->rate_tries[plan->rate_stages] = (u8)tries;
		plan->rate_stages++;
		plan->total_attempts += tries;

		if (r->flags & IEEE80211_TX_RC_VHT_MCS) {
			plan->has_ht_vht = true;
			if (ieee80211_rate_get_vht_nss(r) != 1)
				plan->stbc_ok = false;
		} else if (r->flags & IEEE80211_TX_RC_MCS) {
			plan->has_ht_vht = true;
			if (r->idx >= 8)
				plan->stbc_ok = false;
		}

		if (no_ack)
			break;
	}

	if (plan->rate_stages == 0) {
		u32 tries = no_ack ? 1U : 4U;

		plan->rate_steps[0] = sfa28_default_rate_step(sdev, no_cck, tries);
		plan->rate_tries[0] = (u8)tries;
		plan->rate_stages = 1;
		plan->total_attempts = tries;
		info->control.rates[0].idx =
			(sdev->cfg->band == SFA28_BAND_HB || !no_cck) ? 0 : 4;
		info->control.rates[0].flags = 0;
		info->control.rates[0].count = (u8)tries;
		info->control.rates[1].idx = -1;
	}
}

static void sfa28_tx_unmap_sg(struct sfa28_dev *sdev,
			      const struct sfa28_tx_mapping *map)
{
	u32 i;

	for (i = 0; i < map->nr_segs; i++) {
		if (map->seg_page_mask & BIT(i))
			dma_unmap_page(sdev->dev, map->seg_dmas[i], map->seg_lens[i],
				       DMA_TO_DEVICE);
		else
			dma_unmap_single(sdev->dev, map->seg_dmas[i], map->seg_lens[i],
					 DMA_TO_DEVICE);
	}
}

static int sfa28_tx_map_sg(struct sfa28_dev *sdev, struct sk_buff *skb,
			   struct sfa28_tx_mapping *map)
{
	const struct sk_buff *frag_skb;

	map->nr_segs = 0;
	map->seg_page_mask = 0;
	if (sfa28_tx_map_one_skb(sdev, skb, map))
		return -ENOMEM;

	skb_walk_frags(skb, frag_skb) {
		if (sfa28_tx_map_one_skb(sdev, frag_skb, map))
			return -ENOMEM;
	}
	return 0;
}

static void sfa28_tx_commit_slot_locked(struct sfa28_dev *sdev,
					struct sfa28_tx_ac_ring *ring,
					u32 ceva_ac, u32 sub_idx, u32 off,
					u32 slot_id, struct ieee80211_sta *sta,
					struct sk_buff *skb,
					struct ieee80211_txq *txq,
					const struct sfa28_tx_prepared *frame)
{
	const struct sfa28_tx_mapping *map = &frame->map;
	struct sfa28_tx_slot *slot = &ring->slots[slot_id];
	struct sfa28_tx_meta_desc *desc = slot->meta_va;
	struct sfa28_tx_meta_header *meta = &desc->header;
	dma_addr_t ext_dma = 0;
	u16 rts_thresh;
	u32 i;

	slot->skb = skb;
	slot->hw_key_idx = frame->hw_key_idx;
	slot->nr_segs = (u8)map->nr_segs;
	slot->seg_page_mask = map->seg_page_mask;
	slot->rate_stages = frame->plan.rate_stages;
	memcpy(slot->rate_tries, frame->plan.rate_tries, sizeof(slot->rate_tries));
	memcpy(slot->seg_dmas, map->seg_dmas, map->nr_segs * sizeof(dma_addr_t));
	memcpy(slot->seg_lens, map->seg_lens, map->nr_segs * sizeof(u16));

	/* Fill pre-allocated 64-byte-aligned extra SG table for overflow segments. */
	if (map->nr_segs > SFA28_TX_INLINE_SEGS) {
		u32 extra_n = map->nr_segs - SFA28_TX_INLINE_SEGS;
		size_t ext_sync_len =
			ALIGN(extra_n * sizeof(struct sfa28_tx_sg_seg), 64U);
		struct sfa28_tx_sg_seg *ext_va = slot->ext_va;

		for (i = 0; i < extra_n; i++) {
			ext_va[i].dma_addr =
				cpu_to_le32((u32)map->seg_dmas[SFA28_TX_INLINE_SEGS + i]);
			ext_va[i].len =
				cpu_to_le16(map->seg_lens[SFA28_TX_INLINE_SEGS + i]);
			ext_va[i].reserved = 0;
		}
		dma_sync_single_for_device(sdev->dev, slot->ext_dma,
					   ext_sync_len, DMA_TO_DEVICE);
		ext_dma = slot->ext_dma;
	}

	if (sta && frame->sta_idx < SFA28_MAX_PEERS) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

		slot->sta_idx = frame->sta_idx;
		slot->sta_gen = READ_ONCE(ssta->sta_gen);
		/* tx_in_flight was already incremented in sfa28_tx_enqueue_one(). */
		if (txq && txq->sta && txq->tid < IEEE80211_NUM_TIDS) {
			struct sfa28_txq *stxq = (struct sfa28_txq *)txq->drv_priv;

			sfa28_txq_ensure_init_locked(stxq);
			stxq->credits--;
			slot->tid = txq->tid;
			slot->txq_credited = true;
		} else {
			slot->tid = (frame->tx_flags & SFA28_TX_FLAG_ASSIGN_QOS_SEQ) ?
				    frame->tid : sfa28_ceva_ac_to_tid(ceva_ac);
			slot->txq_credited = false;
		}
	} else {
		slot->sta_idx = SFA28_STA_IDX_NONE;
		slot->tid = 0;
		slot->txq_credited = false;
		slot->sta_gen = 0;
	}

	rts_thresh = (sdev->hw && sdev->hw->wiphy &&
		      sdev->hw->wiphy->rts_threshold < 0x0FFFU) ?
		     (u16)sdev->hw->wiphy->rts_threshold : 0x0FFFU;

	meta->total_len = cpu_to_le16((u16)skb->len);
	meta->tx_flags = cpu_to_le16(frame->tx_flags);
	meta->nr_segs = (u8)map->nr_segs;
	meta->power_idx = 0;
	meta->short_retry = (u8)clamp_t(u32, frame->no_ack ? 1U : frame->plan.total_attempts,
					1U, 28U);
	meta->long_retry = meta->short_retry;
	meta->sta_idx = frame->sta_idx;
	meta->vif_key_tid =
		(u8)(((frame->vif_idx & 0x03U) << SFA28_TX_VIF_SHIFT) |
		     ((frame->key_id & 0x03U) << SFA28_TX_KEY_ID_SHIFT) |
		     ((frame->tid & 0x0FU) << SFA28_TX_TID_SHIFT));
	meta->rts_thresh = cpu_to_le16(rts_thresh);
	meta->ext_segs_dma_addr = cpu_to_le32((u32)ext_dma);
	for (i = 0; i < 4; i++)
		meta->rate_steps[i] = cpu_to_le32(frame->plan.rate_steps[i]);
	for (i = 0; i < min_t(u32, map->nr_segs, SFA28_TX_INLINE_SEGS); i++) {
		desc->segs[i].dma_addr = cpu_to_le32((u32)map->seg_dmas[i]);
		desc->segs[i].len = cpu_to_le16(map->seg_lens[i]);
		desc->segs[i].reserved = 0;
	}

	dma_sync_single_for_device(sdev->dev, slot->meta_dma,
				   map->nr_segs <= SFA28_TX_FIRST_LINE_SEGS ? 64 : sizeof(*desc),
				   DMA_TO_DEVICE);

	sfa28_iram_wr32(sdev, off + offsetof(struct sfa28_tx_sub_desc, meta_dma_addr),
			(u32)slot->meta_dma);
	wmb();
	sfa28_iram_wr32(sdev, off + offsetof(struct sfa28_tx_sub_desc, ctrl),
			SFA28_TX_SUB_OWN_FW |
			(((u32)slot_id & 0xFFU) << SFA28_TX_SUB_SLOT_SHIFT) |
			((u32)skb->len & SFA28_TX_SUB_LEN_MASK));
	wmb();
	ring->sub_prod = sub_idx + 1;

	if (!txq && ring->in_flight >= SFA28_TX_RING_SIZE)
		sfa28_tx_stop_linux_q_locked(sdev, ring, frame->stop_linux_ac);

	ring->submitted++;
	if (frame->tx_flags & SFA28_TX_FLAG_CCMP)
		ring->encrypted++;
	if (frame->tx_flags & SFA28_TX_FLAG_CAB)
		ring->cab_submitted++;
	if (ext_dma)
		ring->prof_ext_segs++;
	if (frame->linearized)
		ring->prof_linearized++;
	ring->bytes += skb->len;
}

enum sfa28_tx_result {
	SFA28_TX_SUBMITTED,
	SFA28_TX_PARKED,
	SFA28_TX_DROPPED,
};

/* Prepare outside the AC lock. Failure leaves no mapped segments. */
static bool sfa28_tx_prepare(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
			     struct sk_buff *skb, struct ieee80211_vif *vif,
			     struct ieee80211_key_conf *hw_key,
			     struct sfa28_tx_prepared *frame)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *hdr;
	bool no_cck, nested_frags = false;
	u32 hdrlen, total_segs;
	__le16 fc;

	frame->sta_idx = SFA28_STA_IDX_NONE;
	frame->vif_idx = SFA28_VIF_IDX_NONE;
	frame->hw_key_idx = SFA28_KEY_IDX_NONE;
	frame->key_id = 0;
	frame->tid = 0;
	frame->linearized = false;

	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed))
		return false;

	if (skb->len < 10U || skb->len > sdev->max_tx_mpdu_len) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}

	/* Ensure 802.11 header (FC, addr1, and full QoS header if present) is linear. */
	if (skb_headlen(skb) < 10U && !pskb_may_pull(skb, 10U)) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}
	hdr = (const struct ieee80211_hdr *)skb->data;
	fc = hdr->frame_control;
	hdrlen = ieee80211_hdrlen(fc);
	if (skb->len >= hdrlen && skb_headlen(skb) < hdrlen &&
	    !pskb_may_pull(skb, hdrlen)) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}

	/* Linearize only when SG fragments across head + frag_list exceed 20. */
	total_segs = sfa28_tx_count_skb_segs(skb, &nested_frags);
	if (unlikely(nested_frags || total_segs > SFA28_TX_MAX_SEGS)) {
		if (skb_linearize(skb)) {
			atomic_inc(&tx->host_tx_drops_map);
			return false;
		}
		frame->linearized = true;
	}
	hdr = (const struct ieee80211_hdr *)skb->data;
	fc = hdr->frame_control;

	if (sta) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
		u8 cand = READ_ONCE(ssta->sta_idx);
		u8 idx = READ_ONCE(ssta->vif_idx);

		if (idx < SFA28_MAX_VIFS)
			frame->vif_idx = idx;
		if (cand < SFA28_MAX_PEERS)
			frame->sta_idx = cand;
	}
	if (frame->vif_idx >= SFA28_MAX_VIFS && vif) {
		struct sfa28_vif *svif = sfa28_vif_priv(vif);
		u8 idx = READ_ONCE(svif->vif_idx);

		if (idx < SFA28_MAX_VIFS)
			frame->vif_idx = idx;
	}

	frame->no_ack = !!(info->flags & IEEE80211_TX_CTL_NO_ACK) ||
		 !!(info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM) ||
		 is_multicast_ether_addr(hdr->addr1);
	no_cck = !!(info->flags & IEEE80211_TX_CTL_NO_CCK_RATE);
	sfa28_tx_prepare_rates(sdev, info, frame->no_ack, no_cck, &frame->plan);

	frame->tx_flags = frame->no_ack ? SFA28_TX_FLAG_NO_ACK : 0;
	if (hw_key && hw_key->cipher == WLAN_CIPHER_SUITE_CCMP) {
		frame->key_id = (u8)(hw_key->keyidx & 0x03U);
		frame->hw_key_idx = hw_key->hw_key_idx;
		if (hw_key->flags & IEEE80211_KEY_FLAG_PAIRWISE) {
			if (frame->sta_idx >= SFA28_MAX_PEERS) {
				atomic_inc(&tx->host_tx_drops_invalid);
				return false;
			}
			frame->tx_flags |= SFA28_TX_FLAG_CCMP |
				    SFA28_TX_FLAG_KEY_PAIRWISE;
		} else {
			frame->tx_flags |= SFA28_TX_FLAG_CCMP;
		}
	}
	if (frame->plan.has_ht_vht && (info->flags & IEEE80211_TX_CTL_LDPC))
		frame->tx_flags |= SFA28_TX_FLAG_LDPC;
	if (frame->plan.has_ht_vht && frame->plan.stbc_ok && (info->flags & IEEE80211_TX_CTL_STBC))
		frame->tx_flags |= SFA28_TX_FLAG_STBC;
	if (info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM)
		frame->tx_flags |= SFA28_TX_FLAG_CAB;
	else if (info->control.flags & IEEE80211_TX_CTRL_PS_RESPONSE)
		frame->tx_flags |= SFA28_TX_FLAG_PS_RESP;
	else if (info->flags & IEEE80211_TX_CTL_AMPDU)
		frame->tx_flags |= SFA28_TX_FLAG_AMPDU;

	if (!(info->flags & IEEE80211_TX_CTL_INJECTED) &&
	    !(info->control.flags & IEEE80211_TX_CTRL_NO_SEQNO) &&
	    skb->len >= 24U && !ieee80211_is_ctl(fc)) {
		if ((info->flags & IEEE80211_TX_CTL_ASSIGN_SEQ) ||
		    ieee80211_is_qos_nullfunc(fc)) {
			frame->tx_flags |= SFA28_TX_FLAG_ASSIGN_SEQ;
			if ((info->flags & IEEE80211_TX_CTL_FIRST_FRAGMENT) ||
			    ieee80211_is_qos_nullfunc(fc))
				frame->tx_flags |= SFA28_TX_FLAG_FIRST_FRAG;
		} else if (ieee80211_is_data_qos(fc) &&
			   !is_multicast_ether_addr(hdr->addr1) &&
			   frame->sta_idx < SFA28_MAX_PEERS &&
			   skb->len >= hdrlen) {
			frame->tid = ieee80211_get_tid((struct ieee80211_hdr *)hdr) &
			      0x07U;
			frame->tx_flags |= SFA28_TX_FLAG_ASSIGN_QOS_SEQ;
			if ((le16_to_cpu(hdr->seq_ctrl) & IEEE80211_SCTL_FRAG) == 0)
				frame->tx_flags |= SFA28_TX_FLAG_FIRST_FRAG;
		}
	}

	/* Map SKB head, paged frags, and A-MSDU frag_list zero-copy (DMA_TO_DEVICE). */
	if (sfa28_tx_map_sg(sdev, skb, &frame->map)) {
		atomic_inc(&tx->host_tx_drops_map);
		sfa28_tx_unmap_sg(sdev, &frame->map);
		return false;
	}
	if (frame->map.nr_segs == 0) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}
	return true;
}

/*
 * Enqueues one SKB into `ceva_ac`'s IRAM submission ring without ringing the
 * doorbell (caller batches one `sfa28_ipc_trigger_tx` per burst).
 *
 * When `txq != NULL` and `txq->sta != NULL` with a valid `sta_idx`, debits 1
 * credit from `txq->drv_priv` atomically under `ring->lock`.
 *
 * Consumes the skb in all cases. Only SUBMITTED needs a doorbell.
 * PARKED leaves the skb in ps_filtered, DROPPED frees it.
 */
static enum sfa28_tx_result
sfa28_tx_enqueue_one(struct sfa28_dev *sdev,
		     struct ieee80211_sta *sta,
		     struct sk_buff *skb,
		     struct ieee80211_txq *txq,
		     u32 ceva_ac, bool from_filtered)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct sfa28_tx_ac_ring *ring = &tx->ac[ceva_ac];
	struct sfa28_tx_prepared frame;
	u32 sub_idx, off;
	bool flight_counted = false;
	int slot_id;
	struct ieee80211_key_conf *hw_key = info->control.hw_key;
	struct ieee80211_vif *vif = info->control.vif;

	if (!sfa28_tx_prepare(sdev, sta, skb, vif, hw_key, &frame))
		goto drop_free;

	spin_lock_bh(&ring->lock);
	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed)) {
		spin_unlock_bh(&ring->lock);
		goto err_unmap_segs;
	}

	/*
	 * Retirement unpublishes the peer/key before taking each ring lock.
	 * A concurrent enqueue either owns a visible slot or drops here, even
	 * if it started mapping before DISABLE_KEY and the slot was reused.
	 */
	if (frame.sta_idx < SFA28_MAX_PEERS &&
	    unlikely(rcu_access_pointer(sdev->peers[frame.sta_idx]) != sta))
		goto stale;
	if ((frame.tx_flags & SFA28_TX_FLAG_CAB) &&
	    (!vif || frame.vif_idx >= SFA28_MAX_VIFS ||
	     rcu_dereference(sdev->vifs[frame.vif_idx]) != vif))
		goto stale;
	if (frame.tx_flags & SFA28_TX_FLAG_CCMP) {
		const struct sfa28_sta *ssta;
		const struct ieee80211_key_conf *current_key;

		if (frame.tx_flags & SFA28_TX_FLAG_KEY_PAIRWISE) {
			ssta = (const struct sfa28_sta *)sta->drv_priv;
			current_key = READ_ONCE(ssta->ptk_conf);
		} else {
			struct sfa28_vif *svif;

			if (!vif || frame.vif_idx >= SFA28_MAX_VIFS ||
			    rcu_dereference(sdev->vifs[frame.vif_idx]) != vif)
				goto stale;
			svif = sfa28_vif_priv(vif);
			current_key = READ_ONCE(svif->gtk_conf[frame.key_id]);
		}
		if (unlikely(current_key != hw_key))
			goto stale;
	}

	if (sta && frame.sta_idx < SFA28_MAX_PEERS) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

		atomic_inc(&ssta->tx_in_flight);
		flight_counted = true;
		/*
		 * Dekker pair with WRITE_ONCE(ps_sleeping, true) + smp_mb() +
		 * atomic_read(tx_in_flight) in sfa28_tx_ps_sleep_enter().
		 */
		smp_mb__after_atomic();
		if (txq && txq->sta && txq->tid < IEEE80211_NUM_TIDS &&
		    !(frame.tx_flags & SFA28_TX_FLAG_PS_RESP) &&
		    unlikely(sfa28_sta_ps_paused(ssta)) &&
		    atomic_cmpxchg(&ssta->tx_in_flight, 1, 0) == 1) {
			/*
			 * Peer entered PS while we were mapping this frame and
			 * no older frames are in firmware: park it directly in
			 * stxq->ps_filtered without touching IRAM or reordering
			 * PNs.
			 */
			struct sfa28_txq *stxq =
				(struct sfa28_txq *)txq->drv_priv;
			bool was_empty;

			sfa28_txq_ensure_init_locked(stxq);
			was_empty = skb_queue_empty(&stxq->ps_filtered);
			if (from_filtered)
				__skb_queue_head(&stxq->ps_filtered, skb);
			else
				__skb_queue_tail(&stxq->ps_filtered, skb);
			atomic_inc(&ssta->ps_filtered_cnt);
			atomic_inc(&ring->ps_filtered_cnt);
			atomic_inc(&tx->ps_filtered_park);
			if (was_empty)
				ieee80211_sta_set_buffered(sta, txq->tid, true);
			spin_unlock_bh(&ring->lock);
			sfa28_tx_unmap_sg(sdev, &frame.map);
			sfa28_tx_ps_drain_done(sdev, sta);
			/*
			 * Pair with ps_sleeping=false + smp_mb() in sleep_exit:
			 * if the peer woke up before ps_filtered_cnt became
			 * visible, schedule drain now so the frame is not stranded.
			 */
			smp_mb();
			if (!READ_ONCE(ssta->ps_sleeping) &&
			    !atomic_read(&ssta->ps_blocked))
				sfa28_tx_wake_sta_filtered(sdev, sta);
			return SFA28_TX_PARKED;
		}
	}

	sub_idx = ring->sub_prod;
	off = tx_sub_slot_off(ceva_ac, sub_idx);
	frame.stop_linux_ac = (frame.tx_flags & (SFA28_TX_FLAG_CAB | SFA28_TX_FLAG_PS_RESP)) ?
			min_t(u16, skb_get_queue_mapping(skb),
			      SFA28_TX_AC_COUNT - 1) :
			sfa28_ceva_to_linux_ac(ceva_ac);
	if (ring->in_flight >= SFA28_TX_RING_SIZE ||
	    (sfa28_iram_rd32(sdev, off + offsetof(struct sfa28_tx_sub_desc, ctrl)) &
	     SFA28_TX_SUB_OWN_FW)) {
		if (!txq)
			sfa28_tx_stop_linux_q_locked(sdev, ring, frame.stop_linux_ac);
		goto full;
	}

	slot_id = sfa28_tx_alloc_slot_locked(ring);
	if (unlikely(slot_id < 0))
		goto full;

	if (frame.vif_idx >= SFA28_MAX_VIFS)
		frame.vif_idx = 0;
	sfa28_tx_commit_slot_locked(sdev, ring, ceva_ac, sub_idx, off,
				    (u32)slot_id, sta, skb, txq, &frame);
	spin_unlock_bh(&ring->lock);
	return SFA28_TX_SUBMITTED;

full:
	spin_unlock_bh(&ring->lock);
	if (flight_counted &&
	    atomic_dec_and_test(&((struct sfa28_sta *)sta->drv_priv)->tx_in_flight))
		sfa28_tx_ps_drain_done(sdev, sta);
	atomic_inc(&tx->host_tx_drops_full);
	goto err_unmap_segs;
stale:
	spin_unlock_bh(&ring->lock);
	atomic_inc(&tx->host_tx_drops_invalid);
err_unmap_segs:
	sfa28_tx_unmap_sg(sdev, &frame.map);
drop_free:
	if (sta && (info->flags & IEEE80211_TX_STATUS_EOSP))
		ieee80211_sta_eosp(sta);
	ieee80211_free_txskb(sdev->hw, skb);
	return SFA28_TX_DROPPED;
}

void sfa28_tx_submit(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		     struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	u32 ceva_ac;

	if ((info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM) ||
	    (info->control.flags & IEEE80211_TX_CTRL_PS_RESPONSE)) {
		/*
		 * Route DTIM CAB and PS-Poll/U-APSD responses through AC3 (VO)
		 * so CAB enters firmware's CAB FIFO and cross-AC PS responses
		 * preserve strict FIFO ordering through the EOSP tail frame.
		 */
		ceva_ac = 3U;
	} else {
		u16 linux_ac = min_t(u16, skb_get_queue_mapping(skb),
				     SFA28_TX_AC_COUNT - 1);

		ceva_ac = sfa28_linux_to_ceva_ac(linux_ac);
	}

	rcu_read_lock();
	if (sfa28_tx_enqueue_one(sdev, sta, skb, NULL, ceva_ac, false) == SFA28_TX_SUBMITTED)
		sfa28_ipc_trigger_tx(sdev);
	rcu_read_unlock();
}

void sfa28_tx_release_buffered_frames(struct sfa28_dev *sdev,
				      struct ieee80211_sta *sta,
				      u16 tids, int nframes,
				      enum ieee80211_frame_release_type reason,
				      bool more_data)
{
	/* Strict WMM priority order: VO -> VI -> BE -> BK. */
	static const u8 prio_tids[] = { 7, 6, 5, 4, 3, 0, 2, 1 };
	struct sfa28_tx_ac_ring *ac3_ring = &sdev->tx.ac[3];
	struct sk_buff_head frames;
	struct sk_buff *skb;
	bool has_more = more_data;
	bool need_eosp_null = false;
	bool pushed = false;
	int eosp_tid = -1;
	int ac3_avail;
	int i;

	atomic_inc(&sdev->tx.ps_release_calls);
	if (reason == IEEE80211_FRAME_RELEASE_PSPOLL && nframes > 1)
		nframes = 1;

	__skb_queue_head_init(&frames);

	local_bh_disable();
	rcu_read_lock();
	spin_lock(&ac3_ring->lock);
	/* Reserve 4 slots of headroom on AC3 for concurrent VO / EOSP Null frames. */
	ac3_avail = (int)SFA28_TX_RING_SIZE - (int)ac3_ring->in_flight - 4;
	spin_unlock(&ac3_ring->lock);
	if (ac3_avail < 0)
		ac3_avail = 0;

	for (i = 0; i < ARRAY_SIZE(prio_tids); i++) {
		u8 tid = prio_tids[i];
		struct ieee80211_txq *txq;
		struct sfa28_tx_ac_ring *ring;
		struct sfa28_txq *stxq;
		u32 ceva_ac;

		if (!(tids & BIT(tid)))
			continue;
		if (eosp_tid < 0)
			eosp_tid = tid;
		txq = sta->txq[tid];
		if (!txq)
			continue;

		ceva_ac = sfa28_linux_to_ceva_ac(txq->ac);
		ring = &sdev->tx.ac[ceva_ac];
		stxq = (struct sfa28_txq *)txq->drv_priv;

		/*
		 * Serialize against sfa28_txq_schedule_from() on this AC and
		 * bound the burst by AC3 ring capacity (max_sp=0 can ask for
		 * 128 frames) so the EOSP tail frame is not overrun. Drain
		 * driver-owned ps_filtered frames before fq_codel to preserve
		 * strictly ascending CCMP PNs.
		 */
		spin_lock(&ring->sched_lock);
		spin_lock(&ring->lock);
		if (stxq->initialized && !skb_queue_empty(&stxq->ps_filtered)) {
			struct sfa28_sta *ssta =
				(struct sfa28_sta *)sta->drv_priv;

			while (nframes > 0 && ac3_avail > 0) {
				skb = __skb_dequeue(&stxq->ps_filtered);
				if (!skb)
					break;
				atomic_dec(&ssta->ps_filtered_cnt);
				atomic_dec(&ring->ps_filtered_cnt);
				__skb_queue_tail(&frames, skb);
				ac3_avail--;
				nframes--;
			}
			if (skb_queue_empty(&stxq->ps_filtered))
				ieee80211_sta_set_buffered(sta, tid, false);
		}
		spin_unlock(&ring->lock);

		while (nframes > 0 && ac3_avail > 0) {
			skb = ieee80211_tx_dequeue(sdev->hw, txq);
			if (!skb)
				break;
			__skb_queue_tail(&frames, skb);
			ac3_avail--;
			nframes--;
		}
		spin_unlock(&ring->sched_lock);

		if (nframes <= 0 || ac3_avail <= 0)
			break;
	}

	if (!has_more) {
		for (i = 0; i < ARRAY_SIZE(prio_tids); i++) {
			u8 tid = prio_tids[i];
			struct ieee80211_txq *txq;
			struct sfa28_tx_ac_ring *ring;
			struct sfa28_txq *stxq;
			unsigned long frame_cnt = 0;
			bool has_filtered;

			if (!(tids & BIT(tid)))
				continue;
			txq = sta->txq[tid];
			if (!txq)
				continue;
			ring = &sdev->tx.ac[sfa28_linux_to_ceva_ac(txq->ac)];
			stxq = (struct sfa28_txq *)txq->drv_priv;
			spin_lock(&ring->lock);
			has_filtered = stxq->initialized &&
				       !skb_queue_empty(&stxq->ps_filtered);
			spin_unlock(&ring->lock);
			if (has_filtered) {
				has_more = true;
				break;
			}
			ieee80211_txq_get_depth(txq, &frame_cnt, NULL);
			if (frame_cnt > 0) {
				has_more = true;
				break;
			}
		}
	}

	if (skb_queue_empty(&frames)) {
		rcu_read_unlock();
		local_bh_enable();
		if (reason == IEEE80211_FRAME_RELEASE_UAPSD) {
			atomic_inc(&sdev->tx.ps_eosp_null);
			ieee80211_send_eosp_nullfunc(sta, eosp_tid >= 0 ? eosp_tid : 7);
		} else {
			ieee80211_sta_eosp(sta);
		}
		return;
	}

	while ((skb = __skb_dequeue(&frames))) {
		struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
		bool is_last = skb_queue_empty(&frames);
		struct ieee80211_hdr *hdr;
		__le16 fc;

		info->flags |= IEEE80211_TX_CTL_NO_PS_BUFFER;
		info->flags &= ~IEEE80211_TX_CTL_AMPDU;
		info->control.flags |= IEEE80211_TX_CTRL_PS_RESPONSE;

		if (skb_headlen(skb) >= sizeof(__le16)) {
			hdr = (struct ieee80211_hdr *)skb->data;
			fc = hdr->frame_control;
			if (!is_last || has_more)
				hdr->frame_control |=
					cpu_to_le16(IEEE80211_FCTL_MOREDATA);
			else
				hdr->frame_control &=
					cpu_to_le16(~IEEE80211_FCTL_MOREDATA);

			if ((ieee80211_is_data_qos(fc) ||
			     ieee80211_is_qos_nullfunc(fc)) &&
			    skb_headlen(skb) >= ieee80211_hdrlen(fc)) {
				u8 *qc = ieee80211_get_qos_ctl(hdr);

				if (is_last &&
				    reason == IEEE80211_FRAME_RELEASE_UAPSD) {
					*qc |= IEEE80211_QOS_CTL_EOSP;
					info->flags |= IEEE80211_TX_STATUS_EOSP |
						       IEEE80211_TX_CTL_REQ_TX_STATUS;
				} else {
					*qc &= ~IEEE80211_QOS_CTL_EOSP;
					if (is_last)
						info->flags |= IEEE80211_TX_STATUS_EOSP |
							       IEEE80211_TX_CTL_REQ_TX_STATUS;
				}
			} else if (is_last) {
				if (reason == IEEE80211_FRAME_RELEASE_UAPSD) {
					hdr->frame_control |=
						cpu_to_le16(IEEE80211_FCTL_MOREDATA);
					need_eosp_null = true;
				} else {
					info->flags |= IEEE80211_TX_STATUS_EOSP |
						       IEEE80211_TX_CTL_REQ_TX_STATUS;
				}
			}
		} else if (is_last) {
			info->flags |= IEEE80211_TX_STATUS_EOSP |
				       IEEE80211_TX_CTL_REQ_TX_STATUS;
		}

		/*
		 * Route all PS responses onto AC3 (VO) with txq=NULL: firmware
		 * sends SFA28_TX_FLAG_PS_RESP frames as strict-FIFO non-BA
		 * singletons outside TxBaw, so host TXQ credits are untouched.
		 */
		if (sfa28_tx_enqueue_one(sdev, sta, skb, NULL, 3U, false) == SFA28_TX_SUBMITTED) {
			atomic_inc(&sdev->tx.ps_release_frames);
			pushed = true;
		}
	}
	rcu_read_unlock();

	if (pushed)
		sfa28_ipc_trigger_tx(sdev);
	local_bh_enable();

	if (need_eosp_null) {
		atomic_inc(&sdev->tx.ps_eosp_null);
		ieee80211_send_eosp_nullfunc(sta, eosp_tid >= 0 ? eosp_tid : 7);
	}
}

static inline u32 sfa28_prof_burst_bucket(int count)
{
	if (count <= 0)
		return 0;
	if (count == 1)
		return 1;
	if (count <= 3)
		return 2;
	if (count <= 7)
		return 3;
	if (count <= 15)
		return 4;
	if (count <= 31)
		return 5;
	return 6;
}

/*
 * Drain driver-owned ps_filtered queues on `ceva_ac` directly without going
 * through ieee80211_next_txq(). Filtered completions retain their original AQL
 * charges until finally transmitted, so an AQL-saturated burst would otherwise
 * be skipped forever by mac80211's airtime check inside ieee80211_next_txq().
 */
static void sfa28_txq_drain_filtered_ac(struct sfa28_dev *sdev,
					struct sfa28_tx_ac_ring *ring,
					u32 ceva_ac, int *pushed_total)
{
	u32 sta_idx;

	for (sta_idx = 0;
	     sta_idx < SFA28_MAX_PEERS &&
	     *pushed_total < SFA28_TXQ_SCHED_BURST_MAX &&
	     atomic_read(&ring->ps_filtered_cnt) > 0;
	     sta_idx++) {
		struct ieee80211_sta *sta = rcu_dereference(sdev->peers[sta_idx]);
		struct sfa28_sta *ssta;
		u16 tid;

		if (!sta)
			continue;
		ssta = (struct sfa28_sta *)sta->drv_priv;
		if (sfa28_sta_ps_paused(ssta) ||
		    !atomic_read(&ssta->ps_filtered_cnt))
			continue;

		for (tid = 0;
		     tid < IEEE80211_NUM_TIDS &&
		     *pushed_total < SFA28_TXQ_SCHED_BURST_MAX &&
		     atomic_read(&ssta->ps_filtered_cnt) > 0;
		     tid++) {
			struct ieee80211_txq *txq = sta->txq[tid];
			struct sfa28_txq *stxq;
			int avail_credits, ring_free, burst;

			if (!txq || sfa28_linux_to_ceva_ac(txq->ac) != ceva_ac)
				continue;
			stxq = (struct sfa28_txq *)txq->drv_priv;

			spin_lock(&ring->lock);
			if (!stxq->initialized ||
			    skb_queue_empty(&stxq->ps_filtered)) {
				spin_unlock(&ring->lock);
				continue;
			}
			ring_free = (int)SFA28_TX_RING_SIZE - (int)ring->in_flight;
			avail_credits = stxq->credits;
			spin_unlock(&ring->lock);

			if (avail_credits <= 0 || ring_free <= 0)
				continue;

			burst = min3(avail_credits, ring_free,
				     SFA28_TXQ_SCHED_BURST_MAX - *pushed_total);
			while (burst > 0) {
				struct sk_buff *skb = NULL;

				if (unlikely(sfa28_sta_ps_paused(ssta)))
					break;
				spin_lock(&ring->lock);
				if (stxq->initialized &&
				    !skb_queue_empty(&stxq->ps_filtered)) {
					skb = __skb_dequeue(&stxq->ps_filtered);
					atomic_dec(&ssta->ps_filtered_cnt);
					atomic_dec(&ring->ps_filtered_cnt);
					if (skb_queue_empty(&stxq->ps_filtered))
						ieee80211_sta_set_buffered(sta,
									   tid,
									   false);
				}
				spin_unlock(&ring->lock);
				if (!skb)
					break;
				if (sfa28_tx_enqueue_one(sdev, sta, skb, txq,
							 ceva_ac, true) == SFA28_TX_SUBMITTED)
					(*pushed_total)++;
				else if (unlikely(sfa28_sta_ps_paused(ssta)))
					break;
				burst--;
			}
		}
	}
}

static void sfa28_txq_schedule_from(struct sfa28_dev *sdev, u32 ceva_ac,
				    bool from_wake)
{
	struct ieee80211_hw *hw = sdev->hw;
	struct sfa28_tx_state *tx = &sdev->tx;
	struct sfa28_tx_ac_ring *ring;
	struct ieee80211_txq *txq;
	u16 linux_ac;
	int pushed_total = 0;

	if (!hw || ceva_ac >= SFA28_TX_AC_COUNT)
		return;
	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed))
		return;

	ring = &tx->ac[ceva_ac];
	linux_ac = sfa28_ceva_to_linux_ac(ceva_ac);

	rcu_read_lock();
	if (from_wake) {
		if (!spin_trylock_bh(&ring->sched_lock)) {
			/*
			 * Another CPU (e.g. TX completion NAPI poll) is already
			 * draining this AC ring. Ask it to re-check before
			 * leaving instead of spinning across its DMA flushes.
			 */
			atomic_or(BIT(ceva_ac), &tx->wake_ac_mask);
			smp_mb__after_atomic();
			if (!spin_trylock_bh(&ring->sched_lock)) {
				rcu_read_unlock();
				return;
			}
		}
	} else {
		spin_lock_bh(&ring->sched_lock);
	}
	if (from_wake)
		ring->prof_sched_wake++;
	else
		ring->prof_sched_poll++;

	if (unlikely(atomic_read(&ring->ps_filtered_cnt) > 0))
		sfa28_txq_drain_filtered_ac(sdev, ring, ceva_ac, &pushed_total);

	ieee80211_txq_schedule_start(hw, linux_ac);

	while (pushed_total < SFA28_TXQ_SCHED_BURST_MAX &&
	       (txq = ieee80211_next_txq(hw, linux_ac))) {
		struct sfa28_txq *stxq = (struct sfa28_txq *)txq->drv_priv;
		int avail_credits, ring_free, burst;
		bool has_sta_credits = (txq->sta != NULL &&
					txq->tid < IEEE80211_NUM_TIDS);
		bool keep_scheduled = true;
		bool has_filtered = false;

		if (txq->sta) {
			struct sfa28_sta *ssta =
				(struct sfa28_sta *)txq->sta->drv_priv;

			if (unlikely(sfa28_sta_ps_paused(ssta)))
				continue;
		}

		spin_lock(&ring->lock);
		ring_free = (int)SFA28_TX_RING_SIZE - (int)ring->in_flight;
		if (has_sta_credits) {
			sfa28_txq_ensure_init_locked(stxq);
			avail_credits = stxq->credits;
		} else {
			avail_credits = min_t(int, ring_free,
					      SFA28_TX_NON_BA_CREDITS);
		}
		has_filtered = stxq->initialized &&
			       !skb_queue_empty(&stxq->ps_filtered);
		spin_unlock(&ring->lock);

		if (has_sta_credits && avail_credits <= 0) {
			ring->prof_credit_starved++;
			/*
			 * Park starved peer/TID TXQ outside active_txqs[ac] so
			 * other peers on the same AC experience zero HoL blocking.
			 * sfa28_tx_poll() re-schedules it once credits_released > 0.
			 */
			continue;
		}

		if (ring_free <= 0) {
			ring->prof_ring_full++;
			ieee80211_return_txq(hw, txq, has_filtered);
			break;
		}

		burst = min3(avail_credits, ring_free,
			     SFA28_TXQ_SCHED_BURST_MAX - pushed_total);
		while (burst > 0) {
			struct sk_buff *skb = NULL;
			bool from_filtered = false;

			if (txq->sta &&
			    unlikely(sfa28_sta_ps_paused((struct sfa28_sta *)txq->sta->drv_priv))) {
				keep_scheduled = false;
				break;
			}

			if (unlikely(atomic_read(&ring->ps_filtered_cnt) > 0)) {
				spin_lock(&ring->lock);
				if (stxq->initialized &&
				    !skb_queue_empty(&stxq->ps_filtered)) {
					skb = __skb_dequeue(&stxq->ps_filtered);
					from_filtered = true;
					atomic_dec(&ring->ps_filtered_cnt);
					if (txq->sta) {
						struct sfa28_sta *ssta =
							(struct sfa28_sta *)txq->sta->drv_priv;

						atomic_dec(&ssta->ps_filtered_cnt);
					}
					if (skb_queue_empty(&stxq->ps_filtered) &&
					    txq->sta &&
					    txq->tid < IEEE80211_NUM_TIDS)
						ieee80211_sta_set_buffered(txq->sta,
									   txq->tid,
									   false);
				}
				spin_unlock(&ring->lock);
			}

			if (!skb) {
				if (!ieee80211_txq_airtime_check(hw, txq))
					break;
				skb = ieee80211_tx_dequeue(hw, txq);
				if (!skb)
					break;
			}
			if (sfa28_tx_enqueue_one(sdev, txq->sta, skb, txq,
						 ceva_ac, from_filtered) == SFA28_TX_SUBMITTED) {
				pushed_total++;
			} else if (txq->sta &&
				   unlikely(sfa28_sta_ps_paused((struct sfa28_sta *)txq->sta->drv_priv))) {
				keep_scheduled = false;
				break;
			}
			burst--;
		}

		if (keep_scheduled) {
			spin_lock(&ring->lock);
			if (has_sta_credits)
				keep_scheduled = (stxq->credits > 0);
			has_filtered = stxq->initialized &&
				       !skb_queue_empty(&stxq->ps_filtered);
			spin_unlock(&ring->lock);
		}
		if (keep_scheduled && txq->sta &&
		    unlikely(sfa28_sta_ps_paused((struct sfa28_sta *)txq->sta->drv_priv)))
			keep_scheduled = false;

		if (keep_scheduled)
			ieee80211_return_txq(hw, txq, has_filtered);
	}

	ring->prof_burst_hist[sfa28_prof_burst_bucket(pushed_total)]++;
	if (pushed_total > 0) {
		ring->prof_doorbells++;
		ring->prof_doorbell_mpdus += pushed_total;
	}
	if (pushed_total >= SFA28_TXQ_SCHED_BURST_MAX)
		atomic_or(BIT(ceva_ac), &tx->wake_ac_mask);

	spin_unlock_bh(&ring->sched_lock);
	if (pushed_total > 0)
		sfa28_ipc_trigger_tx(sdev);
	smp_mb();
	if ((atomic_read(&tx->wake_ac_mask) & BIT(ceva_ac)) &&
	    READ_ONCE(tx->accepting) && READ_ONCE(tx->running))
		tasklet_schedule(&tx->wake_tasklet);
	rcu_read_unlock();
}

void sfa28_txq_schedule(struct sfa28_dev *sdev, u32 ceva_ac)
{
	sfa28_txq_schedule_from(sdev, ceva_ac, false);
}

static void sfa28_tx_wake_tasklet(struct tasklet_struct *t)
{
	struct sfa28_tx_state *tx = from_tasklet(tx, t, wake_tasklet);
	struct sfa28_dev *sdev = container_of(tx, struct sfa28_dev, tx);
	u32 mask;
	int ac;

	if (unlikely(!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running)))
		return;

	atomic_inc(&tx->wake_active);
	/* Order wake_active++ before clearing wake_ac_mask for sfa28_tx_flush(). */
	smp_mb__after_atomic();
	mask = (u32)atomic_xchg(&tx->wake_ac_mask, 0);
	for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0; ac--) {
		if (mask & BIT(ac))
			sfa28_txq_schedule_from(sdev, (u32)ac, true);
	}
	smp_mb__before_atomic();
	atomic_dec(&tx->wake_active);

	if (atomic_read(&tx->wake_ac_mask) &&
	    READ_ONCE(tx->accepting) && READ_ONCE(tx->running))
		tasklet_schedule(&tx->wake_tasklet);
}

void sfa28_tx_wake_tx_queue(struct sfa28_dev *sdev, struct ieee80211_txq *txq)
{
	u32 ceva_ac = sfa28_linux_to_ceva_ac(txq->ac);

	if (unlikely(!READ_ONCE(sdev->tx.accepting) ||
		     !READ_ONCE(sdev->tx.running)))
		return;

	/*
	 * Defer TXQ dequeue to a local tasklet on the caller's CPU (Core 0)
	 * so frames arriving during an eth0 NAPI poll burst coalesce in
	 * mac80211 fq_codel (enabling TX_AMSDU and batched IRAM doorbells)
	 * without pulling Core 1's RX/TX-done NAPI onto Core 0.
	 */
	atomic_or(BIT(ceva_ac), &sdev->tx.wake_ac_mask);
	tasklet_schedule(&sdev->tx.wake_tasklet);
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

void sfa28_tx_update_ba_credits(struct sfa28_dev *sdev,
				struct ieee80211_txq *txq, u16 new_limit,
				bool ba_active)
{
	struct sfa28_tx_ac_ring *ring;
	struct sfa28_txq *stxq;
	u32 ceva_ac;
	bool wake = false;
	bool has_filtered = false;

	if (!txq)
		return;
	ceva_ac = sfa28_linux_to_ceva_ac(txq->ac);
	ring = &sdev->tx.ac[ceva_ac];
	stxq = (struct sfa28_txq *)txq->drv_priv;

	spin_lock_bh(&ring->lock);
	sfa28_txq_ensure_init_locked(stxq);
	if (stxq->credit_limit != new_limit) {
		int delta = (int)new_limit - (int)stxq->credit_limit;
		int old_credits = stxq->credits;

		stxq->credits += delta;
		stxq->credit_limit = new_limit;
		if (old_credits <= 0 && stxq->credits > 0)
			wake = true;
	}
	stxq->ba_active = ba_active;
	has_filtered = !skb_queue_empty(&stxq->ps_filtered);
	spin_unlock_bh(&ring->lock);

	if (wake) {
		struct sfa28_sta *ssta = txq->sta ?
			(struct sfa28_sta *)txq->sta->drv_priv : NULL;

		if (!ssta || !sfa28_sta_ps_paused(ssta)) {
			local_bh_disable();
			ieee80211_return_txq(sdev->hw, txq, has_filtered);
			sfa28_txq_schedule(sdev, ceva_ac);
			local_bh_enable();
		}
	}
}

void sfa28_tx_reset_sta_txqs(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	u16 tid;

	sfa28_tx_purge_sta_filtered(sdev, sta);
	for (tid = 0; tid < IEEE80211_NUM_TIDS; tid++) {
		struct ieee80211_txq *txq = sta->txq[tid];
		struct sfa28_tx_ac_ring *ring;
		struct sfa28_txq *stxq;

		if (!txq)
			continue;
		ring = &sdev->tx.ac[sfa28_linux_to_ceva_ac(txq->ac)];
		stxq = (struct sfa28_txq *)txq->drv_priv;
		spin_lock_bh(&ring->lock);
		if (!stxq->initialized) {
			skb_queue_head_init(&stxq->ps_filtered);
			skb_queue_head_init(&stxq->ps_requeue);
		}
		stxq->credit_limit = SFA28_TX_NON_BA_CREDITS;
		stxq->credits = SFA28_TX_NON_BA_CREDITS;
		stxq->ba_active = false;
		stxq->initialized = true;
		spin_unlock_bh(&ring->lock);

		/*
		 * Re-arm surviving TXQs with mac80211's scheduler so any queue
		 * that was parked at zero credits before recovery resumes TX.
		 */
		local_bh_disable();
		ieee80211_return_txq(sdev->hw, txq, false);
		local_bh_enable();
	}
}

bool sfa28_tx_has_ready_slot(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	int ac;

	for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0; ac--) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];
		bool ready = false;

		spin_lock_bh(&ring->lock);
		{
			u32 off = tx_cfm_slot_off((u32)ac, ring->cfm_cons);
			u32 st = sfa28_iram_rd32(sdev,
					   off + offsetof(struct sfa28_tx_cfm_desc, status));

			if (st & SFA28_TX_CFM_OWN_HOST)
				ready = true;
		}
		spin_unlock_bh(&ring->lock);
		if (ready)
			return true;
	}
	return false;
}

static struct ieee80211_sta *
sfa28_tx_lookup_peer_rcu(struct sfa28_dev *sdev, u8 sta_idx, u32 sta_gen)
{
	struct ieee80211_sta *pubsta;
	struct sfa28_sta *ssta;

	if (sta_idx >= SFA28_MAX_PEERS)
		return NULL;
	pubsta = rcu_dereference(sdev->peers[sta_idx]);
	if (!pubsta)
		return NULL;
	ssta = (struct sfa28_sta *)pubsta->drv_priv;
	if (READ_ONCE(ssta->sta_gen) != sta_gen)
		return NULL;
	return pubsta;
}

static struct ieee80211_txq *
sfa28_tx_restore_credits_locked(struct ieee80211_sta *pubsta,
				u32 credits_released, u8 tid, bool *force_out)
{
	struct ieee80211_txq *txq;
	struct sfa28_txq *stxq;
	bool was_starved;

	*force_out = false;
	if (!pubsta || credits_released == 0 || tid >= IEEE80211_NUM_TIDS)
		return NULL;

	txq = pubsta->txq[tid];
	if (!txq)
		return NULL;

	stxq = (struct sfa28_txq *)txq->drv_priv;
	sfa28_txq_ensure_init_locked(stxq);
	was_starved = (stxq->credits <= 0);
	stxq->credits += (int)credits_released;
	if (was_starved && stxq->credits > 0) {
		*force_out = !skb_queue_empty(&stxq->ps_filtered);
		return txq;
	}
	return NULL;
}

static void sfa28_tx_prepare_status(struct sfa28_dev *sdev,
				    struct sfa28_tx_ac_ring *ring,
				    struct sfa28_tx_completion *done)
{
	struct sk_buff *skb = done->skb;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_sta *pubsta = done->sta;
	u32 st = done->status;
	bool acked = st & SFA28_TX_DONE_ACKED;
	bool retry_limit = st & SFA28_TX_DONE_RETRY_LIMIT;
	u8 res = FIELD_GET(SFA28_TX_DONE_RESULT_MASK, st);
	u8 mpdu_retries = FIELD_GET(SFA28_TX_DONE_MPDU_RETRIES_MASK, st);
	u8 rts_retries = FIELD_GET(SFA28_TX_DONE_RTS_RETRIES_MASK, st);
	u32 ampdu_stat = done->ampdu_stat;
	u32 stage_tries = done->stage_tries;
	const u8 *rate_tries = done->rate_tries;
	u8 max_stages = min_t(u8, done->rate_stages,
			      min_t(u8, 4U, IEEE80211_TX_MAX_RATES));

	ieee80211_tx_info_clear_status(info);
	if (res == SFA28_TX_RES_PS_FILTERED) {
		/*
		 * Firmware withdrew this frame on peer sleep and rolled back
		 * its BAW SN. Clear AMPDU so mac80211 re-buffers it into
		 * sta->tx_filtered instead of dropping it, and leave rates
		 * invalid so minstrel_ht does not penalize the MCS.
		 */
		info->flags &= ~IEEE80211_TX_CTL_AMPDU;
		info->flags |= IEEE80211_TX_STAT_TX_FILTERED;
		info->status.rates[0].idx = -1;
		return;
	}
	if (acked)
		info->flags |= IEEE80211_TX_STAT_ACK;
	else if (res == SFA28_TX_RES_NO_ACK_OK)
		info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;

	if (ampdu_stat & SFA28_TX_CFM_AMPDU_VALID) {
		info->flags |= IEEE80211_TX_STAT_AMPDU;
		info->status.ampdu_len =
			(ampdu_stat & SFA28_TX_CFM_AMPDU_LEN_MASK) >>
			SFA28_TX_CFM_AMPDU_LEN_SHIFT;
		info->status.ampdu_ack_len =
			(ampdu_stat & SFA28_TX_CFM_AMPDU_ACK_MASK) >>
			SFA28_TX_CFM_AMPDU_ACK_SHIFT;
	}

	if (ampdu_stat & SFA28_TX_CFM_STAGE_TRIES_VALID) {
		u32 i, dst = 0;

		for (i = 0; i < max_stages; i++) {
			u8 cnt = (u8)((stage_tries >> (i * 8U)) & 0xFFU);

			if (cnt == 0)
				continue;
			if (dst != i)
				info->status.rates[dst] = info->status.rates[i];
			info->status.rates[dst].count = cnt;
			dst++;
		}
		if (dst < IEEE80211_TX_MAX_RATES)
			info->status.rates[dst].idx = -1;
	} else if (!acked && res != SFA28_TX_RES_NO_ACK_OK &&
		   !retry_limit && mpdu_retries == 0 && rts_retries == 0) {
		info->status.rates[0].idx = -1;
	} else {
		u32 sum_tries = 0, total_used, rem, i;

		for (i = 0; i < max_stages; i++)
			sum_tries += rate_tries[i];

		if (sum_tries == 0) {
			info->status.rates[0].idx = -1;
		} else {
			if (acked)
				total_used = (u32)mpdu_retries +
					     (u32)rts_retries + 1U;
			else if (res == SFA28_TX_RES_NO_ACK_OK)
				total_used = 1U;
			else if (retry_limit)
				total_used = sum_tries;
			else
				total_used = (u32)mpdu_retries +
					     (u32)rts_retries;

			rem = clamp_t(u32, total_used, 1U, sum_tries);
			for (i = 0; i < max_stages && rem > 0; i++) {
				u32 used = min_t(u32, rem, rate_tries[i]);

				info->status.rates[i].count = (u8)used;
				rem -= used;
			}
			if (i < IEEE80211_TX_MAX_RATES)
				info->status.rates[i].idx = -1;
		}
	}

	if (pubsta) {
		u32 tx_airtime = done->airtime_us;

		if (unlikely(!done->airtime_valid &&
			     (acked || res == SFA28_TX_RES_NO_ACK_OK ||
			      retry_limit || mpdu_retries > 0 ||
			      rts_retries > 0))) {
			u32 est = ieee80211_calc_tx_airtime(sdev->hw, info,
							    skb->len);

			if (est > 0) {
				tx_airtime += est;
				spin_lock(&ring->lock);
				ring->airtime_sw_fb++;
				spin_unlock(&ring->lock);
			}
		}
		if (tx_airtime > 0)
			ieee80211_sta_register_airtime(pubsta, done->tid,
						       tx_airtime, 0);
	}
}

static bool sfa28_tx_simple_ack(struct sfa28_tx_completion *done,
				struct ieee80211_tx_info *info)
{
	u32 retries = SFA28_TX_DONE_RETRY_LIMIT | SFA28_TX_DONE_MPDU_RETRIES_MASK |
		      SFA28_TX_DONE_RTS_RETRIES_MASK;
	u32 special = IEEE80211_TX_CTL_REQ_TX_STATUS | IEEE80211_TX_INTFL_MLME_CONN_TX |
		      IEEE80211_TX_STATUS_EOSP | IEEE80211_TX_CTL_INJECTED;

	return done->sta && (done->status & SFA28_TX_DONE_ACKED) &&
	       !(done->status & retries) && done->airtime_valid &&
	       !(done->ampdu_stat & SFA28_TX_CFM_AMPDU_VALID) &&
	       (info->flags & IEEE80211_TX_CTL_AMPDU) && !(info->flags & special) &&
	       !(info->control.flags & IEEE80211_TX_CTRL_PS_RESPONSE) &&
	       !info->status_data_idr && !info->status_data;
}

static void sfa28_tx_report_status(struct sfa28_dev *sdev,
				   struct sfa28_tx_ac_ring *ring,
				   struct sfa28_tx_completion *done,
				   struct list_head *free_list, int budget)
{
	struct sk_buff *skb = done->skb;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_tx_status status = {
		.sta = done->sta,
		.skb = skb,
		.free_list = free_list,
	};
	struct sk_buff *frags = NULL, *child, *next;
	bool monitor = READ_ONCE(sdev->mon_count) ||
		       (READ_ONCE(sdev->hw->conf.flags) & IEEE80211_CONF_MONITOR);

	/* Firmware reports aggregate rates on the first confirmation. Keep
	 * full status for STA connection tracking and monitor radiotap.
	 */
	if (!monitor && !READ_ONCE(sdev->sta_vif_count) &&
	    sfa28_tx_simple_ack(done, info)) {
		/* mac80211 still releases AQL and reads ACK for socket owners. */
		info->flags |= IEEE80211_TX_STAT_ACK;
		if (unlikely(done->airtime_us))
			ieee80211_sta_register_airtime(done->sta, done->tid,
						       done->airtime_us, 0);
	} else {
		sfa28_tx_prepare_status(sdev, ring, done);
		status.info = info;
	}

	/*
	 * With REPORTS_TX_ACK_STATUS, mac80211 short-circuits unacked frames
	 * for a sleeping STA in ieee80211_tx_status_ext() before reaching
	 * __ieee80211_tx_status(), so clear WLAN_STA_SP explicitly on failure.
	 */
	if (done->sta && (info->flags & IEEE80211_TX_STATUS_EOSP) &&
	    !(done->status & SFA28_TX_DONE_ACKED)) {
		atomic_inc(&sdev->tx.ps_eosp_unacked);
		ieee80211_sta_eosp(done->sta);
	}

	/* Unacked frames can be requeued for a sleeping peer. */
	if (!monitor && (done->status & SFA28_TX_DONE_ACKED) &&
	    skb_has_frag_list(skb)) {
		frags = skb_shinfo(skb)->frag_list;
		skb_shinfo(skb)->frag_list = NULL;
	}
	ieee80211_tx_status_ext(sdev->hw, &status);
	skb_list_walk_safe(frags, child, next) {
		skb_mark_not_on_list(child);
		napi_consume_skb(child, budget);
	}
}

static int sfa28_tx_reap_batch(struct sfa28_dev *sdev, u32 ac, int limit, int budget)
{
	struct sfa28_tx_completion *batch = sdev->tx.batch;
	struct sfa28_tx_ac_ring *ring = &sdev->tx.ac[ac];
	u64 released[ARRAY_SIZE(ring->free_mask)] = {};
	struct sk_buff *skb, *next;
	LIST_HEAD(free_list);
	int consumed = 0, count = 0, i;

	spin_lock(&ring->lock);
	while (consumed < limit) {
		struct sfa28_tx_completion *done = &batch[count];
		u32 off = tx_cfm_slot_off(ac, ring->cfm_cons);
		u32 status_off = off + offsetof(struct sfa28_tx_cfm_desc, status);
		struct sfa28_tx_slot *slot;
		u32 st, meta, id, word;
		u64 bit;

		st = sfa28_iram_rd32(sdev, status_off);
		if (!(st & SFA28_TX_CFM_OWN_HOST))
			break;
		/* Read the payload after observing firmware ownership transfer. */
		rmb();
		meta = sfa28_iram_rd32(sdev, off + offsetof(struct sfa28_tx_cfm_desc, slot_meta));
		done->ampdu_stat = sfa28_iram_rd32(sdev, off + offsetof(struct sfa28_tx_cfm_desc,
									ampdu_stat));
		done->stage_tries = sfa28_iram_rd32(sdev, off + offsetof(struct sfa28_tx_cfm_desc,
									 stage_tries));
		/* Finish reading before returning the entry to firmware. */
		rmb();
		sfa28_iram_wr32(sdev, status_off, 0);
		/* Publish the clear before advancing the consumer. */
		wmb();
		ring->cfm_cons++;
		consumed++;

		id = FIELD_GET(SFA28_TX_CFM_SLOT_MASK, meta);
		word = id / 64;
		bit = BIT_ULL(id % 64);
		if (WARN_ON_ONCE(id >= SFA28_TX_RING_SIZE ||
				 (ring->free_mask[word] | released[word]) & bit))
			continue;
		released[word] |= bit;
		slot = &ring->slots[id];
		done->slot = slot;
		done->skb = slot->skb;
		done->status = st;
		done->tid = slot->tid;
		done->rate_stages = slot->rate_stages;
		memcpy(done->rate_tries, slot->rate_tries, sizeof(done->rate_tries));
		done->airtime_valid = meta & SFA28_TX_CFM_FLAG_AIRTIME_VALID;
		done->airtime_us = FIELD_GET(SFA28_TX_CFM_AIRTIME_MASK, done->ampdu_stat);
		done->sta = sfa28_tx_lookup_peer_rcu(sdev, slot->sta_idx, slot->sta_gen);
		done->wake_txq = NULL;
		done->wake_txq_force = false;
		done->requeue_txq = false;
		if (slot->txq_credited) {
			u32 credits = FIELD_GET(SFA28_TX_CFM_CREDITS_MASK, meta);

			/* Only the first positive credit transition wakes a TXQ
			 * while the ring lock excludes all credit consumption.
			 */
			done->wake_txq = sfa28_tx_restore_credits_locked(done->sta, credits,
									 done->tid,
									 &done->wake_txq_force);
			if (FIELD_GET(SFA28_TX_DONE_RESULT_MASK, st) ==
			    SFA28_TX_RES_PS_FILTERED &&
			    done->sta && done->tid < IEEE80211_NUM_TIDS &&
			    done->sta->txq[done->tid])
				done->requeue_txq = true;
		}
		ring->completed++;
		ring->airtime_hw_us += done->airtime_us;
		if (st & SFA28_TX_DONE_ACKED)
			ring->acked++;
		else if (FIELD_GET(SFA28_TX_DONE_RESULT_MASK, st) == SFA28_TX_RES_NO_ACK_OK)
			ring->no_ack_ok++;
		else if (FIELD_GET(SFA28_TX_DONE_RESULT_MASK, st) == SFA28_TX_RES_PS_FILTERED)
			atomic_inc(&sdev->tx.ps_filtered_fw);
		else
			ring->failed++;
		count++;
	}
	spin_unlock(&ring->lock);
	if (!count)
		return consumed;

	/* Keep slots allocated and peer/key tags visible to drains until
	 * unmap completes. Teardown disables shared NAPI before ring reset.
	 */
	for (i = 0; i < count; i++) {
		sfa28_tx_unmap_slot(sdev, batch[i].slot);
		batch[i].slot->skb = NULL;
	}

	spin_lock(&ring->lock);
	for (i = 0; i < count; i++) {
		struct sfa28_tx_completion *done = &batch[i];

		if (!done->requeue_txq)
			continue;
		{
			struct ieee80211_txq *txq = done->sta->txq[done->tid];
			struct sfa28_txq *stxq = (struct sfa28_txq *)txq->drv_priv;
			struct sfa28_sta *ssta =
				(struct sfa28_sta *)done->sta->drv_priv;

			sfa28_txq_ensure_init_locked(stxq);
			__skb_queue_tail(&stxq->ps_requeue, done->skb);
			atomic_inc(&ssta->ps_requeue_cnt);
			atomic_inc(&sdev->tx.ps_filtered_requeue);
		}
	}
	for (i = 0; i < ARRAY_SIZE(released); i++)
		ring->free_mask[i] |= released[i];
	ring->in_flight -= count;
	if (ring->stopped_q_mask && ring->in_flight <= SFA28_TX_RING_SIZE - 4)
		sfa28_tx_wake_stopped_qs_locked(sdev, ring);
	spin_unlock(&ring->lock);

	for (i = 0; i < count; i++) {
		struct sfa28_tx_completion *done = &batch[i];

		if (done->wake_txq) {
			struct sfa28_sta *ssta = done->sta ?
				(struct sfa28_sta *)done->sta->drv_priv : NULL;

			if (!ssta || !sfa28_sta_ps_paused(ssta))
				ieee80211_return_txq(sdev->hw, done->wake_txq,
						     done->wake_txq_force);
		}
		if (!done->requeue_txq)
			sfa28_tx_report_status(sdev, ring, done, &free_list, budget);
		if (done->sta) {
			struct sfa28_sta *ssta =
				(struct sfa28_sta *)done->sta->drv_priv;

			if (atomic_dec_and_test(&ssta->tx_in_flight))
				sfa28_tx_ps_drain_done(sdev, done->sta);
		}
	}
	list_for_each_entry_safe(skb, next, &free_list, list) {
		skb_list_del_init(skb);
		napi_consume_skb(skb, budget);
	}
	return consumed;
}

int sfa28_tx_poll(struct sfa28_dev *sdev, int budget)
{
	int work_done = 0;
	u32 reaped_ac_mask = 0;
	int ac;

	/* Drain highest-priority AC3 (VO) down to AC0 (BK). */
	rcu_read_lock();
	for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0 && work_done < budget; ac--) {
		while (work_done < budget) {
			int limit = min(budget - work_done, SFA28_TX_REAP_BATCH);
			int n = sfa28_tx_reap_batch(sdev, ac, limit, budget);

			if (n)
				reaped_ac_mask |= BIT(ac);
			work_done += n;
			if (n < limit)
				break;
		}
	}
	rcu_read_unlock();

	/* Immediately refill newly freed AC slots & restored TXQ credits. */
	if (reaped_ac_mask) {
		for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0; ac--) {
			if (reaped_ac_mask & BIT(ac))
				sfa28_txq_schedule(sdev, (u32)ac);
		}
	}

	return work_done;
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
