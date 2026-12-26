// SPDX-License-Identifier: GPL-2.0-only
/*
 * Compact ownership-bit IRAM RX ring, page_pool DMA buffer management,
 * 64-byte-aligned DDR headroom RxDoneDesc parsing, and NAPI poll loop
 * for Siflower SF19A28.
 */

#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>
#include <net/page_pool/helpers.h>

#include "sfa28_wifi.h"

static inline u32 iram_rd32(struct sfa28_dev *sdev, u32 off)
{
	return readl(sdev->iram_base + off);
}

static inline void iram_wr32(struct sfa28_dev *sdev, u32 off, u32 val)
{
	writel(val, sdev->iram_base + off);
}

static inline u32 rx_ring_slot_off(u32 idx)
{
	u32 slot = idx & (SFA28_RX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_RX_RING +
	       slot * sizeof(struct sfa28_rx_ring_desc);
}

/*
 * Allocate a 64-byte-aligned page from page_pool and hand slot `rx->refill_idx`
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

	page = page_pool_dev_alloc_pages(rx->pool);
	if (!page) {
		rx->host_rx_drops_alloc++;
		return -ENOMEM;
	}

	dma = page_pool_get_dma_addr(page);
	if (WARN_ON((dma & 63U) != 0) ||
	    (u64)dma + rx->alloc_size - 1 > 0x1FFFFFFFULL) {
		page_pool_put_full_page(rx->pool, page, false);
		rx->host_rx_drops_alloc++;
		return -ENOMEM;
	}

	slot->page = page;
	slot->dma = dma;

	off = rx_ring_slot_off(idx);
	iram_wr32(sdev, off + offsetof(struct sfa28_rx_ring_desc, dma_addr),
		  (u32)dma);
	wmb();
	iram_wr32(sdev, off + offsetof(struct sfa28_rx_ring_desc, len_flags),
		  SFA28_RX_RING_OWN_FW | rx->payload_cap);

	rx->refill_idx = idx + 1;
	return 0;
}

static u32 sfa28_rx_refill_ring(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 posted = 0;

	while ((u32)(rx->refill_idx - rx->reap_idx) < SFA28_RX_RING_SIZE) {
		if (sfa28_rx_post_one(sdev) != 0)
			break;
		posted++;
	}

	if (posted > 0) {
		wmb();
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_prod),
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

			iram_wr32(sdev,
				  off + offsetof(struct sfa28_rx_ring_desc, len_flags),
				  0);
			iram_wr32(sdev,
				  off + offsetof(struct sfa28_rx_ring_desc, dma_addr),
				  0);
		}
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_prod), 0);
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_cons), 0);
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_reap), 0);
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
	rx->frag_drop = false;

	rx->reap_idx = 0;
	rx->refill_idx = 0;
}

static void sfa28_fill_rx_status(struct sfa28_dev *sdev,
				 struct ieee80211_rx_status *st,
				 const struct sfa28_rx_done_desc *d)
{
	u16 flags = le16_to_cpu(d->rx_flags);
	u16 freq = le16_to_cpu(d->center_freq);
	bool is_5g = !!(flags & SFA28_RX_FLAG_BAND_5G);
	s8 r0 = d->rssi_ant0;
	s8 r1 = d->rssi_ant1;

	memset(st, 0, sizeof(*st));
	st->mactime = ((u64)le32_to_cpu(d->tsf_hi) << 32) |
		      le32_to_cpu(d->tsf_lo);
	st->flag |= RX_FLAG_MACTIME_END;
	st->band = is_5g ? NL80211_BAND_5GHZ : NL80211_BAND_2GHZ;
	st->freq = freq ? freq : sdev->cur_prim20;

	st->chains = BIT(0) | BIT(1);
	st->chain_signal[0] = r0;
	st->chain_signal[1] = r1;
	st->signal = max(r0, r1);

	if (flags & SFA28_RX_FLAG_FCS_ERR)
		st->flag |= RX_FLAG_FAILED_FCS_CRC;
	if (flags & SFA28_RX_FLAG_PHY_ERR)
		st->flag |= RX_FLAG_FAILED_PLCP_CRC;
	if (flags & SFA28_RX_FLAG_DECRYPTED) {
		/*
		 * MAC HW v10 strips the 8-byte CCMP MIC (along with 4-byte FCS)
		 * while preserving the 8-byte CCMP IV header so mac80211 checks
		 * 48-bit PN replay protection and strips the IV in software.
		 */
		st->flag |= RX_FLAG_DECRYPTED | RX_FLAG_MIC_STRIPPED;
		sdev->rx.host_rx_decrypted++;
	}
	if (flags & SFA28_RX_FLAG_AMPDU) {
		st->flag |= RX_FLAG_AMPDU_DETAILS;
		st->ampdu_reference = le16_to_cpu(d->ampdu_ref);
	}

	switch (d->bw) {
	case SFA28_BW_40:
		st->bw = RATE_INFO_BW_40;
		break;
	case SFA28_BW_80:
		st->bw = RATE_INFO_BW_80;
		break;
	default:
		st->bw = RATE_INFO_BW_20;
		break;
	}

	switch (d->format_mod) {
	case SFA28_RX_FMT_HT_MF:
	case SFA28_RX_FMT_HT_GF:
		st->encoding = RX_ENC_HT;
		st->rate_idx = min_t(u8, d->rate_or_mcs, 31);
		if (d->format_mod == SFA28_RX_FMT_HT_GF)
			st->enc_flags |= RX_ENC_FLAG_HT_GF;
		if (flags & SFA28_RX_FLAG_SGI)
			st->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		if (flags & SFA28_RX_FLAG_LDPC)
			st->enc_flags |= RX_ENC_FLAG_LDPC;
		if (flags & SFA28_RX_FLAG_STBC)
			st->enc_flags |= 1U << RX_ENC_FLAG_STBC_SHIFT;
		break;
	case SFA28_RX_FMT_VHT:
		st->encoding = RX_ENC_VHT;
		st->rate_idx = min_t(u8, d->rate_or_mcs, 9);
		st->nss = clamp_t(u8, d->nss, 1, 2);
		if (flags & SFA28_RX_FLAG_SGI)
			st->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		if (flags & SFA28_RX_FLAG_LDPC)
			st->enc_flags |= RX_ENC_FLAG_LDPC;
		if (flags & SFA28_RX_FLAG_STBC)
			st->enc_flags |= 1U << RX_ENC_FLAG_STBC_SHIFT;
		break;
	default:
		st->encoding = RX_ENC_LEGACY;
		if (is_5g) {
			u8 idx = d->rate_or_mcs >= 4 ? d->rate_or_mcs - 4 : 0;

			st->rate_idx = min_t(u8, idx, SFA28_NUM_RATES_5GHZ - 1);
		} else {
			u8 idx = d->rate_or_mcs < SFA28_NUM_RATES_2GHZ ?
				 d->rate_or_mcs : 0;

			st->rate_idx = idx;
		}
		if (flags & SFA28_RX_FLAG_SHORT_PREAMBLE)
			st->enc_flags |= RX_ENC_FLAG_SHORTPRE;
		break;
	}
}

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

void sfa28_rx_reset_prof(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	rx->prof_napi_polls = 0;
	memset(rx->prof_napi_rx_hist, 0, sizeof(rx->prof_napi_rx_hist));
	memset(rx->prof_napi_tx_hist, 0, sizeof(rx->prof_napi_tx_hist));
	rx->prof_napi_budget_hit = 0;
	rx->prof_napi_resched_race = 0;
}

static void sfa28_rx_deliver_skb(struct sfa28_dev *sdev, struct sk_buff *skb,
				 u8 sta_idx, struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct ieee80211_sta *pubsta = NULL;

	rx->host_rx_packets++;
	rx->host_rx_bytes += skb->len;

	rcu_read_lock();
	if (sta_idx < SFA28_MAX_PEERS && !READ_ONCE(sdev->mon_count)) {
		pubsta = rcu_dereference(sdev->peers[sta_idx]);
		/*
		 * Guard against sta_idx slot reuse ABA while this RX completion
		 * was queued in the ring (802.11 header is linear in slot 0).
		 */
		if (pubsta &&
		    (skb_headlen(skb) < offsetofend(struct ieee80211_hdr, addr2) ||
		     !ether_addr_equal(pubsta->addr,
				       ((const struct ieee80211_hdr *)skb->data)->addr2)))
			pubsta = NULL;
	}
	if (pubsta)
		rx->host_rx_sta_matched++;
	ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
	rcu_read_unlock();
}

static int sfa28_rx_napi_poll(struct napi_struct *napi, int budget)
{
	struct sfa28_rx_ring *rx = container_of(napi, struct sfa28_rx_ring, napi);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);
	LIST_HEAD(rx_list);
	int tx_done = 0;
	int rx_done = 0;
	int work_done;

	if (unlikely(!budget))
		return 0;

	if (READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed)) {
		napi_complete_done(napi, 0);
		return 0;
	}

	/*
	 * Share a single NAPI context on Core 1 for TX completions
	 * (ieee80211_tx_status_skb) and RX delivery (ieee80211_rx_list) so
	 * mac80211's BH serialization requirement holds across SMP VPEs.
	 */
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

	while (rx_done < budget && rx->reap_idx != rx->refill_idx) {
		u32 idx = rx->reap_idx;
		u32 slot_idx = idx & (SFA28_RX_RING_SIZE - 1);
		u32 off = rx_ring_slot_off(idx);
		u32 len_flags;
		struct sfa28_rx_slot *slot;
		struct page *page;
		dma_addr_t dma;
		u16 seg_len;
		bool more, trunc;

		len_flags = iram_rd32(sdev,
				      off + offsetof(struct sfa28_rx_ring_desc, len_flags));
		if (len_flags & SFA28_RX_RING_OWN_FW)
			break;
		rmb();

		slot = &rx->slots[slot_idx];
		page = slot->page;
		dma = slot->dma;
		slot->page = NULL;
		slot->dma = 0;
		rx->reap_idx = idx + 1;

		seg_len = (u16)(len_flags & SFA28_RX_RING_LEN_MASK);
		more = !!(len_flags & SFA28_RX_RING_FLAG_MORE);
		trunc = !!(len_flags & SFA28_RX_RING_FLAG_TRUNCATED);

		if (unlikely(!page)) {
			rx->host_rx_bad_id++;
			if (rx->frag_skb) {
				dev_kfree_skb_any(rx->frag_skb);
				rx->frag_skb = NULL;
			}
			rx->frag_drop = more;
			continue;
		}

		if (unlikely(rx->frag_drop)) {
			page_pool_recycle_direct(rx->pool, page);
			if (!more)
				rx->frag_drop = false;
			rx_done++;
			continue;
		}

		if (rx->frag_skb) {
			/* Continuation page (offset 0, up to cont_cap bytes). */
			if (unlikely(seg_len == 0 || seg_len > rx->cont_cap ||
				     trunc ||
				     skb_shinfo(rx->frag_skb)->nr_frags >= MAX_SKB_FRAGS)) {
				rx->host_rx_drops_trunc++;
				page_pool_recycle_direct(rx->pool, page);
				dev_kfree_skb_any(rx->frag_skb);
				rx->frag_skb = NULL;
				rx->frag_drop = more;
			} else {
				dma_sync_single_for_cpu(sdev->dev, dma, seg_len,
							DMA_FROM_DEVICE);
				skb_add_rx_frag(rx->frag_skb,
						skb_shinfo(rx->frag_skb)->nr_frags,
						page, 0, seg_len,
						rx->alloc_size);
				if (!more) {
					struct sk_buff *skb = rx->frag_skb;
					u8 sta_idx = rx->frag_sta_idx;

					rx->frag_skb = NULL;
					rx->host_rx_multi_frag++;
					sfa28_rx_deliver_skb(sdev, skb, sta_idx,
							     &rx_list);
				}
			}
		} else if (unlikely(seg_len == 0 || seg_len > rx->payload_cap ||
				    trunc)) {
			rx->host_rx_drops_trunc++;
			page_pool_recycle_direct(rx->pool, page);
			rx->frag_drop = more;
		} else {
			struct sfa28_rx_done_desc desc;
			struct sk_buff *skb;
			void *va = page_address(page);

			/* Sync only the 64 B metadata line + actual frame bytes. */
			dma_sync_single_for_cpu(sdev->dev, dma, 64U,
						DMA_FROM_DEVICE);
			memcpy(&desc, va, sizeof(desc));

			dma_sync_single_for_cpu(sdev->dev,
						dma + SFA28_RX_HEADROOM,
						seg_len, DMA_FROM_DEVICE);

			skb = napi_build_skb(va, rx->alloc_size);
			if (unlikely(!skb)) {
				rx->host_rx_drops_alloc++;
				page_pool_recycle_direct(rx->pool, page);
				rx->frag_drop = more;
			} else {
				skb_mark_for_recycle(skb);
				skb_reserve(skb, SFA28_RX_HEADROOM);
				skb_put(skb, seg_len);
				sfa28_fill_rx_status(sdev,
						     IEEE80211_SKB_RXCB(skb),
						     &desc);
				if (more) {
					rx->frag_skb = skb;
					rx->frag_sta_idx = desc.sta_idx;
				} else {
					sfa28_rx_deliver_skb(sdev, skb,
							     desc.sta_idx,
							     &rx_list);
				}
			}
		}

		rx_done++;
	}

	/*
	 * Refill the IRAM RX ring and notify firmware BEFORE handing the batch
	 * to the network stack (br_forward -> stmmac_xmit) so M6251 immediately
	 * gets fresh buffers for the next A-MPDU burst while CPU 3 forwards.
	 */
	if (rx_done > 0) {
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_reap),
			  rx->reap_idx);
	}

	if (sfa28_rx_refill_ring(sdev) > 0)
		sfa28_ipc_trigger_rx_refill(sdev);

	/*
	 * Deliver batched RX frames without WiFi-side software GRO: SF19A28's
	 * DWMAC 3.73a lacks hardware TSO, so coalescing into GRO super-SKBs
	 * forces immediate software skb_gso_segment() on WiFi->Eth forwarding.
	 */
	netif_receive_skb_list(&rx_list);

	/*
	 * If allocation failure left the ring completely empty, schedule a
	 * delayed retry via NAPI so RX cannot permanently stall under OOM.
	 */
	if (unlikely(rx->reap_idx == rx->refill_idx) &&
	    READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed))
		schedule_delayed_work(&rx->refill_work, msecs_to_jiffies(20));

	work_done = max(tx_done, rx_done);
	rx->prof_napi_polls++;
	rx->prof_napi_rx_hist[sfa28_napi_bucket(rx_done)]++;
	rx->prof_napi_tx_hist[sfa28_napi_bucket(tx_done)]++;
	if (work_done >= budget)
		rx->prof_napi_budget_hit++;

	if (work_done < budget && napi_complete_done(napi, work_done)) {
		if (!READ_ONCE(sdev->closing) && !READ_ONCE(sdev->crashed)) {
			bool rx_active = READ_ONCE(rx->running);
			bool tx_active = READ_ONCE(sdev->tx.running);
			bool need_resched = false;

			if (rx_active)
				sfa28_ipc_rx_irq_enable(sdev);
			if (tx_active)
				sfa28_ipc_tx_irq_enable(sdev);

			/* Guard against frames completed between drain and unmask. */
			if (rx_active && rx->reap_idx != rx->refill_idx) {
				u32 off = rx_ring_slot_off(rx->reap_idx);
				u32 lf = iram_rd32(sdev,
						   off + offsetof(struct sfa28_rx_ring_desc, len_flags));
				if (!(lf & SFA28_RX_RING_OWN_FW))
					need_resched = true;
			}
			if (tx_active && sfa28_tx_has_ready_slot(sdev))
				need_resched = true;

			if (need_resched) {
				rx->prof_napi_resched_race++;
				if (rx_active)
					sfa28_ipc_rx_irq_disable(sdev);
				if (tx_active)
					sfa28_ipc_tx_irq_disable(sdev);
				napi_schedule(napi);
			}
		}
	}

	return work_done;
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
	u32 alloc_size = PAGE_SIZE << sdev->cfg->rx_page_order;
	u32 tailroom = SKB_DATA_ALIGN(sizeof(struct skb_shared_info));
	struct page_pool_params pp_params = {
		.order = sdev->cfg->rx_page_order,
		.pool_size = SFA28_RX_RING_SIZE,
		.nid = NUMA_NO_NODE,
		.dev = sdev->dev,
		.dma_dir = DMA_FROM_DEVICE,
		.offset = 0,
		.max_len = alloc_size,
		.flags = PP_FLAG_DMA_MAP | PP_FLAG_DMA_SYNC_DEV,
	};
	int ret;

	if (alloc_size <= SFA28_RX_HEADROOM + tailroom + 64U)
		return -EINVAL;

	INIT_DELAYED_WORK(&rx->refill_work, sfa28_rx_refill_work);
	rx->deferred_cleanup = false;
	rx->alloc_size = alloc_size;
	rx->payload_cap = round_down(alloc_size - SFA28_RX_HEADROOM - tailroom,
				     64U);
	rx->cont_cap = rx->payload_cap + SFA28_RX_HEADROOM;

	rx->napi_dev = alloc_netdev_dummy(0);
	if (!rx->napi_dev)
		return -ENOMEM;

	netif_napi_add_weight(rx->napi_dev, &rx->napi, sfa28_rx_napi_poll, 64);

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
	iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_headroom),
		  SFA28_RX_HEADROOM);
	iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_buf_size),
		  min_t(u32, sdev->max_rx_mpdu_len,
			rx->payload_cap + 2U * rx->cont_cap));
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
