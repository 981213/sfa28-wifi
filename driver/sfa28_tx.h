// SPDX-License-Identifier: GPL-2.0-only
#ifndef SFA28_TX_H
#define SFA28_TX_H

#include "sfa28_wifi.h"

static inline bool sfa28_sta_ps_paused(const struct sfa28_sta *ssta)
{
	return READ_ONCE(ssta->ps_sleeping) || atomic_read(&ssta->ps_blocked);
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

enum sfa28_tx_result {
	SFA28_TX_SUBMITTED,
	SFA28_TX_PARKED,
	SFA28_TX_DROPPED,
};

void sfa28_tx_unmap_slot(struct sfa28_dev *sdev,
			 struct sfa28_tx_slot *slot);
void sfa28_tx_wake_sta_filtered(struct sfa28_dev *sdev,
				struct ieee80211_sta *sta);
void sfa28_tx_ps_drain_done(struct sfa28_dev *sdev,
			    struct ieee80211_sta *sta);
enum sfa28_tx_result
sfa28_tx_enqueue_one(struct sfa28_dev *sdev,
		     struct ieee80211_sta *sta,
		     struct sk_buff *skb,
		     struct ieee80211_txq *txq,
		     u32 ceva_ac, bool from_filtered);
void sfa28_tx_wake_tasklet(struct tasklet_struct *t);

/* sfa28_tx_sched.c */
void sfa28_txq_schedule(struct sfa28_dev *sdev, u32 ceva_ac);

/* sfa28_tx_status.c */
int sfa28_tx_poll(struct sfa28_dev *sdev, int budget);
bool sfa28_tx_has_ready_slot(struct sfa28_dev *sdev);

#endif
