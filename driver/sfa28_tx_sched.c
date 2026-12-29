// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Per-AC mac80211 TXQ scheduling and BA credits.
 */

#include <linux/bitops.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>

#include "sfa28_tx.h"

#define SFA28_TXQ_SCHED_BURST_MAX	32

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

void sfa28_tx_wake_tasklet(struct tasklet_struct *t)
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
