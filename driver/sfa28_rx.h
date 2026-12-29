// SPDX-License-Identifier: GPL-2.0-only
#ifndef SFA28_RX_H
#define SFA28_RX_H

#include <linux/sizes.h>

#include "sfa28_wifi.h"

#define SFA28_RX_BUF_SIZE SZ_2K

static inline u32 rx_ring_slot_off(u32 idx)
{
	u32 slot = idx & (SFA28_RX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_RX_RING +
	       slot * sizeof(struct sfa28_rx_ring_desc);
}

struct sfa28_rx_airtime {
	struct ieee80211_sta *sta;
	u32 usec;
	u8 tid;
};

u32 sfa28_rx_refill_ring(struct sfa28_dev *sdev);
int sfa28_rx_reap(struct sfa28_dev *sdev, int budget);
void sfa28_rx_flush_airtime(struct sfa28_rx_airtime *batch);
void sfa28_rx_process_batch(struct sfa28_dev *sdev, int n,
			    struct list_head *rx_list,
			    struct sfa28_rx_airtime *batch);
int sfa28_rx_napi_poll(struct napi_struct *napi, int budget);

/* sfa28_rx_ba.c */
void sfa28_rx_ba_stop_all(struct sfa28_dev *sdev);
bool sfa28_rx_sync_key_gen_locked(struct sfa28_rx_ring *rx,
				  struct sfa28_sta *ssta, u8 frame_gen);
bool sfa28_rx_ccmp_pn_accept_locked(struct sfa28_sta *ssta, u8 tid, u64 pn);
void sfa28_rx_ba_advance_to_locked(struct sfa28_dev *sdev,
				   struct ieee80211_sta *pubsta,
				   struct sfa28_rx_ba_session *ba,
				   u8 tid, u16 target_sn,
				   struct list_head *rx_list);
void sfa28_rx_ba_reorder_locked(struct sfa28_dev *sdev,
				struct ieee80211_sta *pubsta,
				struct sfa28_sta *ssta,
				struct sfa28_rx_ba_session *ba,
				struct sk_buff *skb, u8 tid, u16 sn,
				bool is_amsdu_sub, bool is_amsdu_last,
				bool has_pn, u64 pn,
				struct list_head *rx_list);
void sfa28_rx_ba_flush_expired(struct sfa28_dev *sdev,
			       struct list_head *rx_list);
void sfa28_rx_ba_timer_fn(struct timer_list *t);

#endif
