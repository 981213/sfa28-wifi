// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * TX completion processing and mac80211 status reporting.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>

#include "sfa28_tx.h"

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
