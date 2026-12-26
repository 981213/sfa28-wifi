// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Host-side 64-slot RX Block Ack reorder buffer, 100 ms stall timer, and
 * post-BA 48-bit CCMP PN replay protection for Siflower SF19A28 RX decap
 * offload (`IEEE80211_HW_SUPPORTS_REORDERING_BUFFER`).
 */

#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/timer.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

#define SFA28_RX_BA_TIMEOUT_MS	100U

static inline u16 sfa28_sn_sub(u16 a, u16 b)
{
	return (a - b) & 0x0FFFU;
}

static void sfa28_rx_ba_free_session(struct sfa28_rx_ring *rx,
				     struct sfa28_rx_ba_session *ba)
{
	u32 i;

	if (!ba)
		return;
	if (rx->ba_stored_total >= ba->stored)
		rx->ba_stored_total -= ba->stored;
	else
		rx->ba_stored_total = 0;
	for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++)
		__skb_queue_purge(&ba->slots[i]);
	kfree(ba);
}

int sfa28_rx_ba_start(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		      u8 tid, u16 ssn, u16 win_size)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	struct sfa28_rx_ba_session *ba, *old;
	u32 i;

	if (tid >= SFA28_NUM_QOS_TIDS)
		return -EINVAL;

	ba = kzalloc(sizeof(*ba), GFP_KERNEL);
	if (!ba)
		return -ENOMEM;

	ba->head_sn = ssn & 0x0FFFU;
	ba->win_size = clamp_t(u16, win_size, 1, SFA28_TX_MAX_BA_WIN);
	for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++)
		__skb_queue_head_init(&ba->slots[i]);

	spin_lock_bh(&rx->ba_lock);
	old = ssta->rx_ba[tid];
	ssta->rx_ba[tid] = ba;
	if (old)
		sfa28_rx_ba_free_session(rx, old);
	spin_unlock_bh(&rx->ba_lock);
	return 0;
}

void sfa28_rx_ba_stop(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		      u8 tid)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	struct sfa28_rx_ba_session *old;

	if (tid >= SFA28_NUM_QOS_TIDS)
		return;

	spin_lock_bh(&rx->ba_lock);
	old = ssta->rx_ba[tid];
	ssta->rx_ba[tid] = NULL;
	if (old)
		sfa28_rx_ba_free_session(rx, old);
	spin_unlock_bh(&rx->ba_lock);
}

void sfa28_rx_ba_stop_sta(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 tid;

	spin_lock_bh(&rx->ba_lock);
	for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
		if (ssta->rx_ba[tid]) {
			sfa28_rx_ba_free_session(rx, ssta->rx_ba[tid]);
			ssta->rx_ba[tid] = NULL;
		}
	}
	spin_unlock_bh(&rx->ba_lock);
}

void sfa28_rx_ba_stop_all(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 i, tid;

	rcu_read_lock();
	spin_lock_bh(&rx->ba_lock);
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *pubsta = rcu_dereference(sdev->peers[i]);
		struct sfa28_sta *ssta;

		if (!pubsta)
			continue;
		ssta = (struct sfa28_sta *)pubsta->drv_priv;
		for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
			if (ssta->rx_ba[tid]) {
				sfa28_rx_ba_free_session(rx, ssta->rx_ba[tid]);
				ssta->rx_ba[tid] = NULL;
			}
		}
	}
	spin_unlock_bh(&rx->ba_lock);
	rcu_read_unlock();
}

/*
 * Synchronizes host CCMP PN state with firmware's 2-bit wrapping PTK
 * generation stamped on decrypted unicast frames. When a frame crosses into a
 * newer key generation, any old-key frames already buffered in BA reorder
 * slots are validated against the outgoing key's PN baseline and stripped of
 * slot_has_pn so they cannot poison the new key's PN sequence when flushed.
 */
bool sfa28_rx_sync_key_gen_locked(struct sfa28_rx_ring *rx,
				  struct sfa28_sta *ssta, u8 frame_gen)
{
	u8 diff = (frame_gen - ssta->rx_key_gen) & 3U;
	u8 tid;
	u32 i;

	if (likely(diff == 0))
		return true;
	if (unlikely(diff == 3U))
		return false;

	for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
		struct sfa28_rx_ba_session *ba = ssta->rx_ba[tid];
		u8 bit = BIT(tid);

		if (!ba)
			continue;
		for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++) {
			if (skb_queue_empty(&ba->slots[i]) || !ba->slot_has_pn[i])
				continue;
			if ((ssta->rx_ccmp_pn_valid & bit) &&
			    ba->slot_pn[i] <= ssta->rx_ccmp_pn[tid]) {
				__skb_queue_purge(&ba->slots[i]);
				if (ba->stored > 0)
					ba->stored--;
				if (rx->ba_stored_total > 0)
					rx->ba_stored_total--;
				ba->slot_closed[i] = 0;
			}
			ba->slot_has_pn[i] = 0;
		}
	}
	ssta->rx_key_gen = frame_gen;
	ssta->rx_ccmp_pn_valid = 0;
	ssta->rx_amsdu_active = 0;
	return true;
}

bool sfa28_rx_ccmp_pn_accept_locked(struct sfa28_sta *ssta, u8 tid, u64 pn)
{
	u8 bit = BIT(tid);

	if ((ssta->rx_ccmp_pn_valid & bit) && pn <= ssta->rx_ccmp_pn[tid])
		return false;
	ssta->rx_ccmp_pn[tid] = pn;
	ssta->rx_ccmp_pn_valid |= bit;
	return true;
}

static void sfa28_rx_ba_release_slot_locked(struct sfa28_dev *sdev,
					    struct ieee80211_sta *pubsta,
					    struct sfa28_rx_ba_session *ba,
					    u8 tid, u16 sn,
					    struct list_head *rx_list)
{
	u32 idx = sn & (SFA28_TX_MAX_BA_WIN - 1);
	struct sk_buff_head *q = &ba->slots[idx];
	struct sk_buff *queued;
	bool ok = true;

	if (skb_queue_empty(q))
		return;

	if (ba->slot_has_pn[idx]) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)pubsta->drv_priv;

		ok = sfa28_rx_ccmp_pn_accept_locked(ssta, tid,
						    ba->slot_pn[idx]);
	}
	ba->slot_has_pn[idx] = 0;
	ba->slot_closed[idx] = 0;

	if (likely(ok)) {
		while ((queued = __skb_dequeue(q)) != NULL)
			ieee80211_rx_list(sdev->hw, pubsta, queued, rx_list);
	} else {
		__skb_queue_purge(q);
	}
	ba->stored--;
	if (sdev->rx.ba_stored_total > 0)
		sdev->rx.ba_stored_total--;
}

static void sfa28_rx_ba_release_ready_locked(struct sfa28_dev *sdev,
					     struct ieee80211_sta *pubsta,
					     struct sfa28_rx_ba_session *ba,
					     u8 tid, struct list_head *rx_list)
{
	while (ba->stored > 0 &&
	       !skb_queue_empty(&ba->slots[ba->head_sn & (SFA28_TX_MAX_BA_WIN - 1)])) {
		sfa28_rx_ba_release_slot_locked(sdev, pubsta, ba, tid,
						ba->head_sn, rx_list);
		ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
		ba->cur_amsdu_active = false;
	}
}

void sfa28_rx_ba_advance_to_locked(struct sfa28_dev *sdev,
				   struct ieee80211_sta *pubsta,
				   struct sfa28_rx_ba_session *ba,
				   u8 tid, u16 target_sn,
				   struct list_head *rx_list)
{
	u16 diff = sfa28_sn_sub(target_sn, ba->head_sn);

	if (diff == 0 || diff >= 2048U)
		return;

	ba->cur_amsdu_active = false;
	if (diff >= SFA28_TX_MAX_BA_WIN) {
		u32 i;

		for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++) {
			u16 sn = (ba->head_sn + i) & 0x0FFFU;

			sfa28_rx_ba_release_slot_locked(sdev, pubsta, ba, tid,
							sn, rx_list);
		}
		ba->head_sn = target_sn & 0x0FFFU;
	} else {
		while (ba->head_sn != (target_sn & 0x0FFFU)) {
			sfa28_rx_ba_release_slot_locked(sdev, pubsta, ba, tid,
							ba->head_sn, rx_list);
			ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
		}
	}
	sfa28_rx_ba_release_ready_locked(sdev, pubsta, ba, tid, rx_list);
}

static void sfa28_rx_ba_deliver_head_locked(struct sfa28_dev *sdev,
					    struct ieee80211_sta *pubsta,
					    struct sfa28_sta *ssta,
					    struct sfa28_rx_ba_session *ba,
					    struct sk_buff *skb, u8 tid,
					    bool is_amsdu_sub,
					    bool is_amsdu_last,
					    bool has_pn, u64 pn,
					    struct list_head *rx_list)
{
	bool ok = true;

	if (has_pn) {
		if (!is_amsdu_sub || !ba->cur_amsdu_active) {
			ok = sfa28_rx_ccmp_pn_accept_locked(ssta, tid, pn);
			if (is_amsdu_sub) {
				ba->cur_amsdu_active = true;
				ba->cur_amsdu_pn_ok = ok;
			}
		} else {
			ok = ba->cur_amsdu_pn_ok;
		}
	}

	if (likely(ok))
		ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
	else
		dev_kfree_skb_any(skb);

	if (!is_amsdu_sub || is_amsdu_last) {
		ba->cur_amsdu_active = false;
		ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
		if (unlikely(ba->stored > 0))
			sfa28_rx_ba_release_ready_locked(sdev, pubsta, ba, tid,
							 rx_list);
	}
}

void sfa28_rx_ba_reorder_locked(struct sfa28_dev *sdev,
				struct ieee80211_sta *pubsta,
				struct sfa28_sta *ssta,
				struct sfa28_rx_ba_session *ba,
				struct sk_buff *skb, u8 tid, u16 sn,
				bool is_amsdu_sub, bool is_amsdu_last,
				bool has_pn, u64 pn,
				struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u16 diff;

	if (likely(sn == ba->head_sn)) {
		sfa28_rx_ba_deliver_head_locked(sdev, pubsta, ssta, ba, skb,
						tid, is_amsdu_sub,
						is_amsdu_last, has_pn, pn,
						rx_list);
		return;
	}

	diff = sfa28_sn_sub(sn, ba->head_sn);
	if (diff >= 2048U) {
		/* Duplicate or stale frame behind BA window. */
		dev_kfree_skb_any(skb);
		return;
	}

	if (diff >= ba->win_size) {
		u16 new_head = (sn - ba->win_size + 1U) & 0x0FFFU;

		sfa28_rx_ba_advance_to_locked(sdev, pubsta, ba, tid,
					      new_head, rx_list);
	}
	if (sn == ba->head_sn) {
		sfa28_rx_ba_deliver_head_locked(sdev, pubsta, ssta, ba, skb,
						tid, is_amsdu_sub,
						is_amsdu_last, has_pn, pn,
						rx_list);
	} else {
		u32 idx = sn & (SFA28_TX_MAX_BA_WIN - 1);
		struct sk_buff_head *q = &ba->slots[idx];

		if (skb_queue_empty(q)) {
			ba->stored++;
			rx->ba_stored_total++;
			ba->slot_time[idx] = jiffies;
			ba->slot_pn[idx] = pn;
			ba->slot_has_pn[idx] = has_pn ? 1U : 0U;
			ba->slot_closed[idx] =
				(!is_amsdu_sub || is_amsdu_last) ? 1U : 0U;
			__skb_queue_tail(q, skb);
			if (!timer_pending(&rx->ba_timer))
				mod_timer(&rx->ba_timer,
					  jiffies + msecs_to_jiffies(SFA28_RX_BA_TIMEOUT_MS));
		} else if (is_amsdu_sub && !ba->slot_closed[idx]) {
			__skb_queue_tail(q, skb);
			if (is_amsdu_last)
				ba->slot_closed[idx] = 1U;
		} else {
			/* Duplicate out-of-order frame. */
			dev_kfree_skb_any(skb);
		}
	}
}

void sfa28_rx_ba_flush_expired(struct sfa28_dev *sdev,
			       struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	unsigned long now = jiffies;
	unsigned long timeout = msecs_to_jiffies(SFA28_RX_BA_TIMEOUT_MS);
	unsigned long next_deadline = 0;
	bool has_next_deadline = false;
	u32 i, tid;

	if (likely(READ_ONCE(rx->ba_stored_total) == 0))
		return;

	rcu_read_lock();
	spin_lock(&rx->ba_lock);
	for (i = 0; i < SFA28_MAX_PEERS && rx->ba_stored_total > 0; i++) {
		struct ieee80211_sta *pubsta = rcu_dereference(sdev->peers[i]);
		struct sfa28_sta *ssta;

		if (!pubsta)
			continue;
		ssta = (struct sfa28_sta *)pubsta->drv_priv;
		for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
			struct sfa28_rx_ba_session *ba = ssta->rx_ba[tid];
			u16 step;

			if (!ba || ba->stored == 0)
				continue;
			for (step = 0; step < ba->win_size && ba->stored > 0; step++) {
				u16 sn = (ba->head_sn + step) & 0x0FFFU;
				u32 idx = sn & (SFA28_TX_MAX_BA_WIN - 1);
				unsigned long deadline;

				if (skb_queue_empty(&ba->slots[idx]))
					continue;
				deadline = ba->slot_time[idx] + timeout;
				if (time_after_eq(now, deadline)) {
					sfa28_rx_ba_advance_to_locked(
						sdev, pubsta, ba, (u8)tid,
						(sn + 1U) & 0x0FFFU, rx_list);
					step = 0;
				} else {
					if (!has_next_deadline ||
					    time_before(deadline, next_deadline)) {
						next_deadline = deadline;
						has_next_deadline = true;
					}
					break;
				}
			}
		}
	}
	if (has_next_deadline && READ_ONCE(rx->running))
		mod_timer(&rx->ba_timer, next_deadline);
	spin_unlock(&rx->ba_lock);
	rcu_read_unlock();
}

void sfa28_rx_ba_timer_fn(struct timer_list *t)
{
	struct sfa28_rx_ring *rx = timer_container_of(rx, t, ba_timer);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);

	if (READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed) && READ_ONCE(rx->ba_stored_total) > 0)
		napi_schedule(&rx->napi);
}
