// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Station power save, filtered queues and buffered frame release.
 */

#include <linux/bitops.h>
#include <linux/ieee80211.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>

#include "sfa28_tx.h"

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

void sfa28_tx_wake_sta_filtered(struct sfa28_dev *sdev,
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

void sfa28_tx_ps_drain_done(struct sfa28_dev *sdev,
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
