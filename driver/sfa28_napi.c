// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Shared RX and TX completion polling and IRQ rearming.
 */

#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <net/gro.h>
#include <net/mac80211.h>

#include "sfa28_datapath.h"
#include "sfa28_rx.h"
#include "sfa28_tx.h"

static inline u32 sfa28_napi_bucket(int count)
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

void sfa28_napi_reset_prof(struct sfa28_dev *sdev)
{
	struct sfa28_napi *ctx = &sdev->napi;

	ctx->polls = 0;
	memset(ctx->rx_hist, 0, sizeof(ctx->rx_hist));
	memset(ctx->tx_hist, 0, sizeof(ctx->tx_hist));
	ctx->budget_hit = 0;
	ctx->resched_race = 0;
}

static void sfa28_rx_deliver_list(struct napi_struct *napi, struct list_head *list)
{
	struct sk_buff *skb, *tmp;
	unsigned int count = 0;

	list_for_each_entry_safe(skb, tmp, list, list) {
		skb_list_del_init(skb);
		napi_gro_receive(napi, skb);

		/*
		 * RPS counts a fraglist as one backlog entry. Limit how
		 * many RX buffers it can pin under small-packet overload.
		 */
		if (++count == 8) {
			napi_gro_flush(napi, false);
			count = 0;
		}
	}
}

static int sfa28_napi_poll(struct napi_struct *napi, int budget)
{
	struct sfa28_napi *ctx = container_of(napi, struct sfa28_napi, poll);
	struct sfa28_dev *sdev = container_of(ctx, struct sfa28_dev, napi);
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_rx_airtime batch = {};
	LIST_HEAD(rx_list);
	int tx_done = 0;
	int rx_done = 0;
	bool refill_pending = false;
	int work_done;

	if (unlikely(!budget))
		return 0;

	if (READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed)) {
		napi_complete_done(napi, 0);
		return 0;
	}

	/*
	 * Share a single NAPI context on Core 1 for RX delivery and TX
	 * completions so mac80211's BH serialization holds across SMP VPEs.
	 * Process RX (including AP_LINK_PS sleep/wake transitions) before TX
	 * status so TX_FILTERED frames always observe the updated PS state.
	 */
	if (READ_ONCE(rx->running)) {
		/* Keep each station alive from lookup through the last airtime flush. */
		rcu_read_lock();
		while (rx_done < budget) {
			int n = sfa28_rx_reap(sdev, budget - rx_done);
			u32 remaining = rx->refill_idx - rx->reap_idx;

			if (sfa28_rx_refill_ring(sdev))
				refill_pending = true;
			if (!n)
				break;

			/* Publish every refill, but only interrupt firmware early under load. */
			rx_done += n;
			if (refill_pending && (remaining <= rx->ring_depth / 2 ||
					       rx_done == budget)) {
				sfa28_ipc_trigger_rx_refill(sdev);
				refill_pending = false;
			}
			sfa28_rx_process_batch(sdev, n, &rx_list, &batch);
		}
		if (refill_pending)
			sfa28_ipc_trigger_rx_refill(sdev);
		sfa28_rx_flush_airtime(&batch);
		rcu_read_unlock();

		sfa28_rx_ba_flush_expired(sdev, &rx_list);
		sfa28_rx_deliver_list(napi, &rx_list);

		/*
		 * If allocation failure left the ring completely empty, schedule a
		 * delayed retry via NAPI so RX cannot permanently stall under OOM.
		 */
		if (unlikely(rx->reap_idx == rx->refill_idx) &&
		    READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
		    !READ_ONCE(sdev->crashed))
			schedule_delayed_work(&rx->refill_work,
					      msecs_to_jiffies(20));
	}

	if (READ_ONCE(sdev->tx.running))
		tx_done = sfa28_tx_poll(sdev, budget);

	if (!READ_ONCE(rx->running)) {
		if (tx_done < budget && napi_complete_done(napi, tx_done)) {
			if (READ_ONCE(sdev->tx.running) &&
			    !READ_ONCE(sdev->closing) &&
			    !READ_ONCE(sdev->crashed)) {
				sfa28_ipc_tx_irq_enable(sdev);
				if (sfa28_tx_has_ready_slot(sdev)) {
					sfa28_ipc_tx_irq_disable(sdev);
					napi_schedule(napi);
				}
			}
		}
		return tx_done;
	}

	work_done = max(tx_done, rx_done);
	ctx->polls++;
	ctx->rx_hist[sfa28_napi_bucket(rx_done)]++;
	ctx->tx_hist[sfa28_napi_bucket(tx_done)]++;
	if (work_done >= budget)
		ctx->budget_hit++;

	if (work_done < budget && napi_complete_done(napi, work_done)) {
		if (!READ_ONCE(sdev->closing) && !READ_ONCE(sdev->crashed)) {
			bool rx_active = READ_ONCE(rx->running);
			bool tx_active = READ_ONCE(sdev->tx.running);
			bool need_resched = false;
			u32 irq_mask = (rx_active ? SFA28_E2A_BIT_RX : 0) |
				       (tx_active ? SFA28_E2A_BIT_TX_DONE : 0);

			sfa28_ipc_data_irq_enable(sdev, irq_mask);

			/* Guard against frames completed between drain and unmask. */
			if (rx_active && rx->reap_idx != rx->refill_idx) {
				u32 off = rx_ring_slot_off(rx->reap_idx);
				u32 lf = sfa28_iram_rd32(sdev,
						   off + offsetof(struct sfa28_rx_ring_desc, len_flags));
				if (!(lf & SFA28_RX_RING_OWN_FW))
					need_resched = true;
			}
			if (tx_active && sfa28_tx_has_ready_slot(sdev))
				need_resched = true;

			if (need_resched) {
				ctx->resched_race++;
				sfa28_ipc_data_irq_disable(sdev, irq_mask);
				napi_schedule(napi);
			}
		}
	}

	return work_done;
}

int sfa28_napi_init(struct sfa28_dev *sdev)
{
	struct sfa28_napi *ctx = &sdev->napi;

	ctx->dev = alloc_netdev_dummy(0);
	if (!ctx->dev)
		return -ENOMEM;

	netif_napi_add_weight(ctx->dev, &ctx->poll, sfa28_napi_poll,
			      SFA28_NAPI_BUDGET);
	return 0;
}

void sfa28_napi_fini(struct sfa28_dev *sdev)
{
	struct sfa28_napi *ctx = &sdev->napi;

	netif_napi_del(&ctx->poll);
	free_netdev(ctx->dev);
	ctx->dev = NULL;
}

void sfa28_napi_enable(struct sfa28_dev *sdev)
{
	napi_enable(&sdev->napi.poll);
}

void sfa28_napi_disable(struct sfa28_dev *sdev)
{
	napi_disable(&sdev->napi.poll);
}

void sfa28_napi_sync(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->rx.running))
		napi_synchronize(&sdev->napi.poll);
}
