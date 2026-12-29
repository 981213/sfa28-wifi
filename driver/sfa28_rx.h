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

#endif
