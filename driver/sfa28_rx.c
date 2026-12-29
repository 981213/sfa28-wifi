// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * RX page pool, IRAM ownership and buffer recycling.
 */

#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <net/mac80211.h>
#include <net/page_pool/helpers.h>

#include "sfa28_rx.h"

/*
 * Allocate a 64-byte-aligned fragment from page_pool and hand slot `rx->refill_idx`
 * to firmware by publishing `dma_addr` followed by `OWN_FW | payload_cap`.
 */
static int sfa28_rx_post_one(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 idx = rx->refill_idx;
	u32 slot_idx = idx & (SFA28_RX_RING_SIZE - 1);
	struct sfa28_rx_slot *slot = &rx->slots[slot_idx];
	struct page *page;
	dma_addr_t dma;
	u32 off;

	if (WARN_ON(slot->page != NULL))
		return -EBUSY;

	page = page_pool_dev_alloc_frag(rx->pool, &slot->offset,
					SFA28_RX_BUF_SIZE);
	if (!page) {
		rx->host_rx_drops_alloc++;
		return -ENOMEM;
	}

	dma = page_pool_get_dma_addr(page) + slot->offset;
	if (WARN_ON((dma & 63U) != 0) ||
	    (u64)dma + SFA28_RX_BUF_SIZE - 1 > 0x1FFFFFFFULL) {
		page_pool_put_full_page(rx->pool, page, false);
		rx->host_rx_drops_alloc++;
		return -ENOMEM;
	}

	slot->page = page;
	slot->dma = dma;

	off = rx_ring_slot_off(idx);
	sfa28_iram_wr32(sdev, off + offsetof(struct sfa28_rx_ring_desc, dma_addr),
		  (u32)dma);
	wmb();
	sfa28_iram_wr32(sdev, off + offsetof(struct sfa28_rx_ring_desc, len_flags),
		  SFA28_RX_RING_OWN_FW | rx->payload_cap);

	rx->refill_idx = idx + 1;
	return 0;
}

u32 sfa28_rx_refill_ring(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 posted = 0;

	while ((u32)(rx->refill_idx - rx->reap_idx) < rx->ring_depth) {
		if (sfa28_rx_post_one(sdev) != 0)
			break;
		posted++;
	}

	if (posted > 0) {
		wmb();
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_prod),
			  rx->refill_idx);
		wmb();
	}
	return posted;
}

static void sfa28_rx_ring_clear_all(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 i;

	if (sdev->iram_enabled) {
		for (i = 0; i < SFA28_RX_RING_SIZE; i++) {
			u32 off = rx_ring_slot_off(i);

			sfa28_iram_wr32(sdev,
				  off + offsetof(struct sfa28_rx_ring_desc, len_flags),
				  0);
			sfa28_iram_wr32(sdev,
				  off + offsetof(struct sfa28_rx_ring_desc, dma_addr),
				  0);
		}
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_prod), 0);
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_cons), 0);
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_reap), 0);
		wmb();
	}

	for (i = 0; i < SFA28_RX_RING_SIZE; i++) {
		struct sfa28_rx_slot *slot = &rx->slots[i];

		if (slot->page) {
			page_pool_put_full_page(rx->pool, slot->page, false);
			slot->page = NULL;
			slot->dma = 0;
		}
	}

	if (rx->frag_skb) {
		dev_kfree_skb_any(rx->frag_skb);
		rx->frag_skb = NULL;
	}
	rx->frag_sta_idx = SFA28_STA_IDX_NONE;
	rx->frag_rx_flags = 0;
	rx->frag_drop = false;
	rx->airtime_last_ampdu_ref = 0;
	rx->airtime_last_ampdu_valid = false;
	rx->airtime_last_amsdu_active = false;

	rx->reap_idx = 0;
	rx->refill_idx = 0;
}

int sfa28_rx_reap(struct sfa28_dev *sdev, int budget)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	int n = 0;

	budget = min(budget, SFA28_RX_NAPI_BUDGET);
	while (n < budget && rx->reap_idx != rx->refill_idx) {
		u32 idx = rx->reap_idx;
		struct sfa28_rx_slot *slot = &rx->slots[idx & (SFA28_RX_RING_SIZE - 1)];
		u32 off = rx_ring_slot_off(idx);
		u32 flags;

		off += offsetof(struct sfa28_rx_ring_desc, len_flags);
		flags = sfa28_iram_rd32(sdev, off);
		if (flags & SFA28_RX_RING_OWN_FW)
			break;
		/* Observe firmware DMA writes after ownership transfers. */
		rmb();

		rx->reap_buf[n].buf = *slot;
		rx->reap_buf[n++].len_flags = flags;
		slot->page = NULL;
		slot->dma = 0;
		rx->reap_idx = idx + 1;
	}

	/* Return slots before touching DDR payloads or entering mac80211. */
	if (n)
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_reap),
				rx->reap_idx);

	return n;
}

static void sfa28_rx_refill_work(struct work_struct *work)
{
	struct sfa28_rx_ring *rx = container_of(work, struct sfa28_rx_ring,
						refill_work.work);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);

	if (READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed))
		napi_schedule(&rx->napi);
}

int sfa28_rx_init(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct page_pool_params pp_params = {
		.nid = NUMA_NO_NODE,
		.dev = sdev->dev,
		.dma_dir = DMA_FROM_DEVICE,
		.offset = 0,
		/* Sync both fragments when the last reference returns. */
		.max_len = PAGE_SIZE,
		.flags = PP_FLAG_DMA_MAP | PP_FLAG_DMA_SYNC_DEV,
	};
	int ret;

	rx->payload_cap = round_down(SKB_WITH_OVERHEAD(SFA28_RX_BUF_SIZE) -
				     SFA28_RX_HEADROOM, 64U);
	rx->cont_cap = rx->payload_cap + SFA28_RX_HEADROOM;
	if (rx->payload_cap < ETH_DATA_LEN)
		return -EINVAL;

	spin_lock_init(&rx->ba_lock);
	timer_setup(&rx->ba_timer, sfa28_rx_ba_timer_fn, 0);
	rx->ba_stored_total = 0;
	INIT_DELAYED_WORK(&rx->refill_work, sfa28_rx_refill_work);
	rx->deferred_cleanup = false;

	rx->napi_dev = alloc_netdev_dummy(0);
	if (!rx->napi_dev)
		return -ENOMEM;

	netif_napi_add_weight(rx->napi_dev, &rx->napi, sfa28_rx_napi_poll,
			      SFA28_RX_NAPI_BUDGET);

	/* LB slides a smaller buffer window across the full IRAM ring. */
	static_assert(SFA28_RX_RING_SIZE >= 256);
	rx->ring_depth = sdev->cfg->band == SFA28_BAND_HB ? SFA28_RX_RING_SIZE : 256;
	pp_params.pool_size = rx->ring_depth;
	pp_params.napi = &rx->napi;
	rx->pool = page_pool_create(&pp_params);
	if (IS_ERR(rx->pool)) {
		ret = PTR_ERR(rx->pool);
		rx->pool = NULL;
		netif_napi_del(&rx->napi);
		free_netdev(rx->napi_dev);
		rx->napi_dev = NULL;
		return ret;
	}

	return 0;
}

static void sfa28_rx_destroy_resources(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (!rx->napi_dev)
		return;

	timer_delete_sync(&rx->ba_timer);
	sfa28_rx_ba_stop_all(sdev);
	sfa28_rx_ring_clear_all(sdev);
	if (rx->pool) {
		page_pool_destroy(rx->pool);
		rx->pool = NULL;
	}
	netif_napi_del(&rx->napi);
	free_netdev(rx->napi_dev);
	rx->napi_dev = NULL;
	rx->deferred_cleanup = false;
}

void sfa28_rx_fini_pre_reset(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (!rx->napi_dev)
		return;

	if (READ_ONCE(rx->running))
		sfa28_rx_stop(sdev, false);

	/*
	 * If firmware/Host DMA was not confirmed quiesced (crash or failed
	 * disable RPC), retain all posted RX pages and page_pool until
	 * sfa28_rx_fini_post_reset() runs after DSP + WLAN reset.
	 */
	if (rx->deferred_cleanup)
		return;

	sfa28_rx_destroy_resources(sdev);
}

void sfa28_rx_fini_post_reset(struct sfa28_dev *sdev)
{
	if (!sdev->rx.napi_dev)
		return;
	sfa28_rx_destroy_resources(sdev);
}

int sfa28_rx_start(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 posted;

	if (rx->deferred_cleanup)
		return -EIO;

	sfa28_rx_ring_clear_all(sdev);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_headroom),
		  SFA28_RX_HEADROOM);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_buf_size),
		  min_t(u32, sdev->max_rx_mpdu_len,
			rx->payload_cap + (SFA28_RX_MAX_RAW_SLOTS - 1) *
			rx->cont_cap));
	wmb();

	posted = sfa28_rx_refill_ring(sdev);
	if (posted == 0)
		return -ENOMEM;

	WRITE_ONCE(rx->running, true);
	napi_enable(&rx->napi);
	sfa28_ipc_rx_irq_enable(sdev);
	sfa28_ipc_trigger_rx_refill(sdev);
	return 0;
}

void sfa28_rx_stop(struct sfa28_dev *sdev, bool hw_quiesced)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (!READ_ONCE(rx->running))
		return;

	WRITE_ONCE(rx->running, false);
	timer_delete_sync(&rx->ba_timer);
	cancel_delayed_work_sync(&rx->refill_work);
	sfa28_ipc_rx_irq_disable(sdev);
	napi_disable(&rx->napi);
	/* Flush any final refill retry that raced with running=false. */
	cancel_delayed_work_sync(&rx->refill_work);

	if (hw_quiesced) {
		sfa28_rx_ring_clear_all(sdev);
	} else {
		/*
		 * Firmware/Host DMA may still hold ownership of posted RX pages;
		 * fault the device and retain pages until DSP + WLAN reset.
		 */
		WRITE_ONCE(sdev->crashed, true);
		rx->deferred_cleanup = true;
	}
}

void sfa28_rx_irq_notify(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->rx.running))
		napi_schedule(&sdev->rx.napi);
}
