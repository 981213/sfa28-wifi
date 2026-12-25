// SPDX-License-Identifier: GPL-2.0-only
/*
 * Per-AC compact ownership-bit IRAM TX rings, pre-allocated 64-byte cached DDR
 * TxMetaDesc pool, zero-copy scatter-gather mapping (4 inline + chained extra
 * segments up to 20), and shared-NAPI TX status completion for Siflower SF19A28.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

/* MAC HW v10 TxPolicyTbl::ratecntrlinfo[i] bit positions (matches HAL tx.rs). */
#define SFA28_RCX_MCS_SHIFT		0U
#define SFA28_RCX_BW_SHIFT		7U
#define SFA28_RCX_SHORT_GI_BIT		BIT(9)
#define SFA28_RCX_PRE_TYPE_LONG_BIT	BIT(10)
#define SFA28_RCX_FORMAT_MOD_SHIFT	11U
#define SFA28_RCX_NAV_PROT_SHIFT	14U
#define SFA28_RCX_N_RETRY_SHIFT		29U

#define SFA28_FMT_NON_HT		0U
#define SFA28_FMT_HT_MF			2U
#define SFA28_FMT_HT_GF			3U
#define SFA28_FMT_VHT			4U

static inline u32 iram_rd32(struct sfa28_dev *sdev, u32 off)
{
	return readl(sdev->iram_base + off);
}

static inline void iram_wr32(struct sfa28_dev *sdev, u32 off, u32 val)
{
	writel(val, sdev->iram_base + off);
}

static inline u32 tx_ring_slot_off(u32 ac, u32 idx)
{
	u32 slot = idx & (SFA28_TX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_TX_RINGS +
	       (ac * SFA28_TX_RING_SIZE + slot) *
	       sizeof(struct sfa28_tx_ring_desc);
}

/*
 * Linux mac80211 queue mapping: 0=VO, 1=VI, 2=BE, 3=BK.
 * CEVA MAC HW v10 AC numbering: 0=BK, 1=BE, 2=VI, 3=VO.
 */
static inline u32 linux_to_ceva_ac(u16 linux_q)
{
	u32 q = min_t(u32, linux_q, SFA28_TX_AC_COUNT - 1);

	return (SFA28_TX_AC_COUNT - 1) - q;
}

static inline u16 ceva_to_linux_ac(u32 ceva_ac)
{
	return (u16)((SFA28_TX_AC_COUNT - 1) - ceva_ac);
}

static u32 sfa28_encode_rate_step(struct sfa28_dev *sdev,
				  const struct ieee80211_tx_rate *r,
				  bool no_ack)
{
	u32 format_mod = SFA28_FMT_NON_HT;
	u32 mcs_idx = 0;
	u32 bw = 0;
	u32 word = 0;
	u32 n_retry;

	if (r->idx < 0 || r->count == 0)
		return 0;

	n_retry = no_ack ? 1U : clamp_t(u32, r->count, 1U, 7U);

	if (r->flags & IEEE80211_TX_RC_VHT_MCS) {
		u8 nss = ieee80211_rate_get_vht_nss(r);
		u8 mcs = ieee80211_rate_get_vht_mcs(r);

		format_mod = SFA28_FMT_VHT;
		mcs_idx = (((u32)(nss > 0 ? nss - 1 : 0) & 0x7U) << 4) |
			  ((u32)mcs & 0xFU);
		if (r->flags & IEEE80211_TX_RC_80_MHZ_WIDTH)
			bw = 2U;
		else if (r->flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
			bw = 1U;
		if (r->flags & IEEE80211_TX_RC_SHORT_GI)
			word |= SFA28_RCX_SHORT_GI_BIT;
	} else if (r->flags & IEEE80211_TX_RC_MCS) {
		format_mod = (r->flags & IEEE80211_TX_RC_GREEN_FIELD) ?
			     SFA28_FMT_HT_GF : SFA28_FMT_HT_MF;
		mcs_idx = (u32)r->idx & 0x7FU;
		if (r->flags & IEEE80211_TX_RC_40_MHZ_WIDTH)
			bw = 1U;
		if (r->flags & IEEE80211_TX_RC_SHORT_GI)
			word |= SFA28_RCX_SHORT_GI_BIT;
	} else {
		/* Legacy CCK/OFDM: 5 GHz rate index 0..7 maps to MAC v10 4..11. */
		u32 hw_rate = (u32)r->idx;

		if (sdev->cfg->band == SFA28_BAND_HB) {
			hw_rate = min_t(u32, hw_rate, SFA28_NUM_RATES_5GHZ - 1) + 4U;
		} else {
			hw_rate = min_t(u32, hw_rate, SFA28_NUM_RATES_2GHZ - 1);
		}
		format_mod = SFA28_FMT_NON_HT;
		mcs_idx = hw_rate;
		if (hw_rate <= 3U &&
		    (hw_rate == 0U || !(r->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE)))
			word |= SFA28_RCX_PRE_TYPE_LONG_BIT;
	}

	if (r->flags & IEEE80211_TX_RC_USE_RTS_CTS)
		word |= 2U << SFA28_RCX_NAV_PROT_SHIFT;
	else if (r->flags & IEEE80211_TX_RC_USE_CTS_PROTECT)
		word |= 1U << SFA28_RCX_NAV_PROT_SHIFT;

	word |= (mcs_idx & 0x7FU) << SFA28_RCX_MCS_SHIFT;
	word |= (bw & 0x3U) << SFA28_RCX_BW_SHIFT;
	word |= (format_mod & 0x7U) << SFA28_RCX_FORMAT_MOD_SHIFT;
	word |= (n_retry & 0x7U) << SFA28_RCX_N_RETRY_SHIFT;
	return word;
}

static u32 sfa28_default_rate_step(struct sfa28_dev *sdev, bool no_cck,
				   u32 n_retry)
{
	u32 hw_rate = (sdev->cfg->band == SFA28_BAND_HB || no_cck) ? 4U : 0U;
	u32 word = (hw_rate << SFA28_RCX_MCS_SHIFT) |
		   (SFA28_FMT_NON_HT << SFA28_RCX_FORMAT_MOD_SHIFT) |
		   ((n_retry & 0x7U) << SFA28_RCX_N_RETRY_SHIFT);

	if (hw_rate == 0U)
		word |= SFA28_RCX_PRE_TYPE_LONG_BIT;
	return word;
}

static u32 sfa28_encode_legacy_step(u32 hw_rate, u32 n_retry)
{
	u32 word = (hw_rate << SFA28_RCX_MCS_SHIFT) |
		   (SFA28_FMT_NON_HT << SFA28_RCX_FORMAT_MOD_SHIFT) |
		   ((n_retry & 0x7U) << SFA28_RCX_N_RETRY_SHIFT);

	if (hw_rate == 0U)
		word |= SFA28_RCX_PRE_TYPE_LONG_BIT;
	return word;
}

u32 sfa28_tx_beacon_rate_ctrl(struct sfa28_dev *sdev)
{
	return sfa28_default_rate_step(sdev, false, 1U);
}

static void sfa28_tx_unmap_slot(struct sfa28_dev *sdev,
				struct sfa28_tx_slot *slot)
{
	u32 i;

	for (i = 0; i < slot->nr_segs; i++) {
		if (slot->seg_page_mask & BIT(i))
			dma_unmap_page(sdev->dev, slot->seg_dmas[i],
				       slot->seg_lens[i], DMA_TO_DEVICE);
		else
			dma_unmap_single(sdev->dev, slot->seg_dmas[i],
					 slot->seg_lens[i], DMA_TO_DEVICE);
	}
	slot->nr_segs = 0;
	slot->seg_page_mask = 0;

	if (slot->ext_segs_raw) {
		dma_unmap_single(sdev->dev, slot->ext_segs_dma,
				 slot->ext_segs_map_len, DMA_TO_DEVICE);
		kfree(slot->ext_segs_raw);
		slot->ext_segs_raw = NULL;
		slot->ext_segs_dma = 0;
		slot->ext_segs_map_len = 0;
	}
}

static void sfa28_tx_program_iram_addrs(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac, i;

	if (!sdev->iram_enabled)
		return;

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
			struct sfa28_tx_slot *slot = &tx->ac[ac].slots[i];
			u32 off = tx_ring_slot_off(ac, i);

			iram_wr32(sdev,
				  off + offsetof(struct sfa28_tx_ring_desc, ctrl_status),
				  0);
			iram_wr32(sdev,
				  off + offsetof(struct sfa28_tx_ring_desc, meta_dma_addr),
				  (u32)slot->meta_dma);
		}
	}
	wmb();
}

static void sfa28_tx_clear_all_rings(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac, i;

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];
		unsigned long flags;

		spin_lock_irqsave(&ring->lock, flags);
		for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
			struct sfa28_tx_slot *slot = &ring->slots[i];
			struct sk_buff *skb = slot->skb;

			if (!skb)
				continue;
			slot->skb = NULL;
			sfa28_tx_unmap_slot(sdev, slot);
			ieee80211_free_txskb(sdev->hw, skb);
		}
		ring->prod_idx = 0;
		ring->reap_idx = 0;
		if (ring->stopped) {
			ring->stopped = false;
			if (sdev->hw)
				ieee80211_wake_queue(sdev->hw,
						     ceva_to_linux_ac(ac));
		}
		spin_unlock_irqrestore(&ring->lock, flags);
	}

	if (sdev->iram_enabled) {
		for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
			for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
				u32 off = tx_ring_slot_off(ac, i);

				iram_wr32(sdev,
					  off + offsetof(struct sfa28_tx_ring_desc, ctrl_status),
					  0);
			}
		}
		wmb();
	}
}

void sfa28_tx_submit(struct sfa28_dev *sdev, struct sk_buff *skb)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *hdr;
	u16 linux_ac = min_t(u16, skb_get_queue_mapping(skb),
			     SFA28_TX_AC_COUNT - 1);
	u32 ceva_ac = linux_to_ceva_ac(linux_ac);
	struct sfa28_tx_ac_ring *ring = &tx->ac[ceva_ac];
	struct sfa28_tx_slot *slot;
	struct sfa28_tx_meta_desc *meta;
	struct skb_shared_info *shinfo;
	dma_addr_t seg_dmas[SFA28_TX_MAX_SEGS];
	u16 seg_lens[SFA28_TX_MAX_SEGS];
	u32 seg_page_mask = 0;
	u32 nr_segs = 0;
	u32 headlen;
	void *ext_raw = NULL;
	struct sfa28_tx_sg_seg *ext_va = NULL;
	dma_addr_t ext_dma = 0;
	size_t ext_map_len = 0;
	bool no_ack, no_cck;
	u8 tx_flags;
	u8 fixed_rate_cnt = 0;
	u8 fixed_rate_idx[2] = { 0, 0 };
	u8 fixed_rate_tries[2] = { 0, 0 };
	u32 total_attempts = 0;
	u32 rate_steps[4] = { 0, 0, 0, 0 };
	u32 i, idx, slot_idx, off;
	unsigned long flags;

	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed))
		goto drop_free;

	if (skb->len < 10U || skb->len > SFA28_TX_MAX_MPDU_LEN) {
		atomic_inc(&tx->host_tx_drops_invalid);
		goto drop_free;
	}

	/* Only linearize in the extraordinary case of > 20 SG fragments. */
	shinfo = skb_shinfo(skb);
	headlen = skb_headlen(skb);
	if ((headlen > 0 ? 1U : 0U) + shinfo->nr_frags > SFA28_TX_MAX_SEGS) {
		if (skb_linearize(skb)) {
			atomic_inc(&tx->host_tx_drops_map);
			goto drop_free;
		}
		shinfo = skb_shinfo(skb);
		headlen = skb_headlen(skb);
	}

	/* Ensure 802.11 header (at least addr1 for multicast check) is linear. */
	if (headlen < 10U && !pskb_may_pull(skb, 10U)) {
		atomic_inc(&tx->host_tx_drops_invalid);
		goto drop_free;
	}
	shinfo = skb_shinfo(skb);
	headlen = skb_headlen(skb);
	hdr = (const struct ieee80211_hdr *)skb->data;

	no_ack = !!(info->flags & IEEE80211_TX_CTL_NO_ACK) ||
		 is_multicast_ether_addr(hdr->addr1);
	no_cck = !!(info->flags & IEEE80211_TX_CTL_NO_CCK_RATE);

	/*
	 * Slice 5 fixed low-rate policy:
	 * - Monitor-injected frames honor Radiotap rates in info->control.rates[].
	 * - STA/AP SoftMAC frames use fixed robust legacy rates (LB: 1 Mbps CCK for
	 *   mgmt/mcast/no-ack, 6 Mbps OFDM -> 1 Mbps CCK fallback for unicast data;
	 *   HB: 6 Mbps OFDM) until Slice 6 enables Minstrel_HT rate control.
	 */
	if ((info->flags & IEEE80211_TX_CTL_INJECTED) ||
	    !info->control.vif ||
	    info->control.vif->type == NL80211_IFTYPE_MONITOR) {
		for (i = 0; i < 4 && i < IEEE80211_TX_MAX_RATES; i++) {
			u32 step = sfa28_encode_rate_step(sdev,
							  &info->control.rates[i],
							  no_ack);
			if (!step)
				break;
			rate_steps[i] = step;
			total_attempts += no_ack ? 1U :
					  clamp_t(u32, info->control.rates[i].count, 1U, 7U);
			if (no_ack)
				break;
		}
		if (rate_steps[0] == 0) {
			u32 tries = no_ack ? 1U : 4U;

			rate_steps[0] = sfa28_default_rate_step(sdev, no_cck, tries);
			total_attempts = tries;
		}
	} else {
		bool is_data = ieee80211_is_data(hdr->frame_control);
		bool is_hb = (sdev->cfg->band == SFA28_BAND_HB);
		u8 ofdm_6m_sband_idx = is_hb ? 0U : 4U;

		if (no_ack) {
			rate_steps[0] = sfa28_default_rate_step(sdev, no_cck, 1U);
			total_attempts = 1U;
			fixed_rate_cnt = 1U;
			fixed_rate_idx[0] = (is_hb || !no_cck) ? 0U : ofdm_6m_sband_idx;
			fixed_rate_tries[0] = 1U;
		} else if (is_hb || no_cck) {
			rate_steps[0] = sfa28_encode_legacy_step(4U, 7U); /* 6 Mbps OFDM */
			total_attempts = 7U;
			fixed_rate_cnt = 1U;
			fixed_rate_idx[0] = ofdm_6m_sband_idx;
			fixed_rate_tries[0] = 7U;
		} else if (is_data) {
			/* 2.4 GHz unicast data: 6 Mbps OFDM (4 tries) -> 1 Mbps CCK (4 tries) */
			rate_steps[0] = sfa28_encode_legacy_step(4U, 4U);
			rate_steps[1] = sfa28_encode_legacy_step(0U, 4U);
			total_attempts = 8U;
			fixed_rate_cnt = 2U;
			fixed_rate_idx[0] = 4U;
			fixed_rate_tries[0] = 4U;
			fixed_rate_idx[1] = 0U;
			fixed_rate_tries[1] = 4U;
		} else {
			/* 2.4 GHz unicast mgmt/ctrl: 1 Mbps CCK Long (7 tries) */
			rate_steps[0] = sfa28_encode_legacy_step(0U, 7U);
			total_attempts = 7U;
			fixed_rate_cnt = 1U;
			fixed_rate_idx[0] = 0U;
			fixed_rate_tries[0] = 7U;
		}
	}

	/* Map SKB head + paged frags zero-copy (DMA_TO_DEVICE). */
	if (headlen > 0) {
		dma_addr_t d = dma_map_single(sdev->dev, skb->data, headlen,
					      DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, d) ||
		    (u64)d + headlen - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, d))
				dma_unmap_single(sdev->dev, d, headlen,
						 DMA_TO_DEVICE);
			atomic_inc(&tx->host_tx_drops_map);
			goto drop_free;
		}
		seg_dmas[nr_segs] = d;
		seg_lens[nr_segs] = (u16)headlen;
		nr_segs++;
	}

	for (i = 0; i < shinfo->nr_frags; i++) {
		const skb_frag_t *frag = &shinfo->frags[i];
		u32 flen = skb_frag_size(frag);
		dma_addr_t d;

		if (flen == 0)
			continue;
		d = skb_frag_dma_map(sdev->dev, frag, 0, flen, DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, d) ||
		    (u64)d + flen - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, d))
				dma_unmap_page(sdev->dev, d, flen, DMA_TO_DEVICE);
			atomic_inc(&tx->host_tx_drops_map);
			goto err_unmap_segs;
		}
		seg_dmas[nr_segs] = d;
		seg_lens[nr_segs] = (u16)flen;
		seg_page_mask |= BIT(nr_segs);
		nr_segs++;
	}

	if (nr_segs == 0) {
		atomic_inc(&tx->host_tx_drops_invalid);
		goto drop_free;
	}

	/* Allocate chained 64-byte-aligned extra SG segment table when nr_segs > 4. */
	if (nr_segs > SFA28_TX_INLINE_SEGS) {
		u32 extra_n = nr_segs - SFA28_TX_INLINE_SEGS;

		ext_map_len = ALIGN(extra_n * sizeof(struct sfa28_tx_sg_seg), 64U);
		ext_raw = kmalloc(ext_map_len + 64U, GFP_ATOMIC);
		if (!ext_raw) {
			atomic_inc(&tx->host_tx_drops_map);
			goto err_unmap_segs;
		}
		ext_va = PTR_ALIGN(ext_raw, 64U);
		memset(ext_va, 0, ext_map_len);
		for (i = 0; i < extra_n; i++) {
			ext_va[i].dma_addr =
				cpu_to_le32((u32)seg_dmas[SFA28_TX_INLINE_SEGS + i]);
			ext_va[i].len =
				cpu_to_le16(seg_lens[SFA28_TX_INLINE_SEGS + i]);
			ext_va[i].reserved = 0;
		}
		ext_dma = dma_map_single(sdev->dev, ext_va, ext_map_len,
					 DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, ext_dma) ||
		    (ext_dma & 63U) != 0 ||
		    (u64)ext_dma + ext_map_len - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, ext_dma))
				dma_unmap_single(sdev->dev, ext_dma, ext_map_len,
						 DMA_TO_DEVICE);
			kfree(ext_raw);
			ext_raw = NULL;
			atomic_inc(&tx->host_tx_drops_map);
			goto err_unmap_segs;
		}
	}

	spin_lock_irqsave(&ring->lock, flags);
	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed)) {
		spin_unlock_irqrestore(&ring->lock, flags);
		goto err_unmap_all;
	}

	if ((u32)(ring->prod_idx - ring->reap_idx) >= SFA28_TX_RING_SIZE) {
		if (!ring->stopped) {
			ring->stopped = true;
			ieee80211_stop_queue(sdev->hw, linux_ac);
		}
		spin_unlock_irqrestore(&ring->lock, flags);
		atomic_inc(&tx->host_tx_drops_full);
		goto err_unmap_all;
	}

	idx = ring->prod_idx;
	slot_idx = idx & (SFA28_TX_RING_SIZE - 1);
	slot = &ring->slots[slot_idx];
	meta = slot->meta_va;

	slot->skb = skb;
	slot->nr_segs = (u8)nr_segs;
	slot->seg_page_mask = seg_page_mask;
	slot->fixed_rate_cnt = fixed_rate_cnt;
	slot->fixed_rate_idx[0] = fixed_rate_idx[0];
	slot->fixed_rate_idx[1] = fixed_rate_idx[1];
	slot->fixed_rate_tries[0] = fixed_rate_tries[0];
	slot->fixed_rate_tries[1] = fixed_rate_tries[1];
	memcpy(slot->seg_dmas, seg_dmas, nr_segs * sizeof(dma_addr_t));
	memcpy(slot->seg_lens, seg_lens, nr_segs * sizeof(u16));
	slot->ext_segs_raw = ext_raw;
	slot->ext_segs_dma = ext_dma;
	slot->ext_segs_map_len = ext_map_len;

	tx_flags = no_ack ? SFA28_TX_FLAG_NO_ACK : 0;
	if (!(info->flags & IEEE80211_TX_CTL_INJECTED) &&
	    (info->flags & IEEE80211_TX_CTL_ASSIGN_SEQ) &&
	    skb->len >= 24U) {
		tx_flags |= SFA28_TX_FLAG_ASSIGN_SEQ;
		if (info->flags & IEEE80211_TX_CTL_FIRST_FRAGMENT)
			tx_flags |= SFA28_TX_FLAG_FIRST_FRAG;
	}

	/* Populate 64-byte cached DDR TxMetaDesc and clean its single cache line. */
	memset(meta, 0, sizeof(*meta));
	meta->total_len = cpu_to_le16((u16)skb->len);
	meta->nr_segs = (u8)nr_segs;
	meta->tx_flags = tx_flags;
	meta->power_idx = 0;
	meta->short_retry = (u8)clamp_t(u32, no_ack ? 1U : total_attempts, 1U, 15U);
	meta->long_retry = (u8)clamp_t(u32, no_ack ? 1U : min_t(u32, total_attempts, 7U), 1U, 15U);
	meta->key_idx = 0xFF;
	meta->rts_thresh = cpu_to_le16(2347U);
	meta->ext_segs_dma_addr = cpu_to_le32((u32)ext_dma);
	for (i = 0; i < 4; i++)
		meta->rate_steps[i] = cpu_to_le32(rate_steps[i]);
	for (i = 0; i < min_t(u32, nr_segs, SFA28_TX_INLINE_SEGS); i++) {
		meta->segs[i].dma_addr = cpu_to_le32((u32)seg_dmas[i]);
		meta->segs[i].len = cpu_to_le16(seg_lens[i]);
	}

	dma_sync_single_for_device(sdev->dev, slot->meta_dma, sizeof(*meta),
				   DMA_TO_DEVICE);

	/* Single 32-bit IRAM write hands ownership to M6251 (meta_dma_addr is static). */
	off = tx_ring_slot_off(ceva_ac, idx);
	wmb();
	iram_wr32(sdev, off + offsetof(struct sfa28_tx_ring_desc, ctrl_status),
		  SFA28_TX_RING_OWN_FW | ((u32)skb->len & SFA28_TX_RING_LEN_MASK));
	wmb();
	ring->prod_idx = idx + 1;

	if ((u32)(ring->prod_idx - ring->reap_idx) >= SFA28_TX_RING_SIZE &&
	    !ring->stopped) {
		ring->stopped = true;
		ieee80211_stop_queue(sdev->hw, linux_ac);
	}

	ring->submitted++;
	ring->bytes += skb->len;
	spin_unlock_irqrestore(&ring->lock, flags);

	sfa28_ipc_trigger_tx(sdev);
	return;

err_unmap_all:
	if (ext_raw) {
		dma_unmap_single(sdev->dev, ext_dma, ext_map_len, DMA_TO_DEVICE);
		kfree(ext_raw);
	}
err_unmap_segs:
	for (i = 0; i < nr_segs; i++) {
		if (seg_page_mask & BIT(i))
			dma_unmap_page(sdev->dev, seg_dmas[i], seg_lens[i],
				       DMA_TO_DEVICE);
		else
			dma_unmap_single(sdev->dev, seg_dmas[i], seg_lens[i],
					 DMA_TO_DEVICE);
	}
drop_free:
	ieee80211_free_txskb(sdev->hw, skb);
}

bool sfa28_tx_has_ready_slot(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	int ac;

	for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0; ac--) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];
		unsigned long flags;
		bool ready = false;

		spin_lock_irqsave(&ring->lock, flags);
		if (ring->reap_idx != ring->prod_idx) {
			u32 off = tx_ring_slot_off((u32)ac, ring->reap_idx);
			u32 st = iram_rd32(sdev,
					   off + offsetof(struct sfa28_tx_ring_desc, ctrl_status));

			if (!(st & SFA28_TX_RING_OWN_FW))
				ready = true;
		}
		spin_unlock_irqrestore(&ring->lock, flags);
		if (ready)
			return true;
	}
	return false;
}

int sfa28_tx_poll(struct sfa28_dev *sdev, int budget)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	int work_done = 0;
	int ac;

	/* Drain highest-priority AC3 (VO) down to AC0 (BK). */
	for (ac = SFA28_TX_AC_COUNT - 1; ac >= 0 && work_done < budget; ac--) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];

		while (work_done < budget) {
			struct sfa28_tx_slot *slot;
			struct sk_buff *skb;
			struct ieee80211_tx_info *info;
			unsigned long flags;
			u32 idx, slot_idx, off, st;
			u8 res, mpdu_retries;
			u8 fixed_cnt, fixed_idx[2], fixed_tries[2];
			bool acked;

			spin_lock_irqsave(&ring->lock, flags);
			idx = ring->reap_idx;
			if (idx == ring->prod_idx) {
				spin_unlock_irqrestore(&ring->lock, flags);
				break;
			}

			off = tx_ring_slot_off((u32)ac, idx);
			st = iram_rd32(sdev,
				       off + offsetof(struct sfa28_tx_ring_desc, ctrl_status));
			if (st & SFA28_TX_RING_OWN_FW) {
				spin_unlock_irqrestore(&ring->lock, flags);
				break;
			}
			rmb();

			slot_idx = idx & (SFA28_TX_RING_SIZE - 1);
			slot = &ring->slots[slot_idx];
			skb = slot->skb;
			slot->skb = NULL;
			fixed_cnt = slot->fixed_rate_cnt;
			fixed_idx[0] = slot->fixed_rate_idx[0];
			fixed_idx[1] = slot->fixed_rate_idx[1];
			fixed_tries[0] = slot->fixed_rate_tries[0];
			fixed_tries[1] = slot->fixed_rate_tries[1];
			sfa28_tx_unmap_slot(sdev, slot);
			ring->reap_idx = idx + 1;
			ring->completed++;
			if (ring->stopped &&
			    (u32)(ring->prod_idx - ring->reap_idx) <=
			    SFA28_TX_RING_SIZE - 2) {
				ring->stopped = false;
				ieee80211_wake_queue(sdev->hw,
						     ceva_to_linux_ac((u32)ac));
			}

			acked = !!(st & SFA28_TX_DONE_ACKED);
			res = (u8)((st & SFA28_TX_DONE_RESULT_MASK) >>
				   SFA28_TX_DONE_RESULT_SHIFT);
			mpdu_retries = (u8)((st & SFA28_TX_DONE_MPDU_RETRIES_MASK) >>
					    SFA28_TX_DONE_MPDU_RETRIES_SHIFT);
			if (acked)
				ring->acked++;
			else if (res == SFA28_TX_RES_NO_ACK_OK)
				ring->no_ack_ok++;
			else
				ring->failed++;
			spin_unlock_irqrestore(&ring->lock, flags);

			if (unlikely(!skb)) {
				work_done++;
				continue;
			}

			info = IEEE80211_SKB_CB(skb);
			ieee80211_tx_info_clear_status(info);
			if (acked)
				info->flags |= IEEE80211_TX_STAT_ACK;
			else if (res == SFA28_TX_RES_NO_ACK_OK)
				info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;

			if (fixed_cnt > 0) {
				u32 attempts = (u32)mpdu_retries + 1U;
				u32 c0 = min_t(u32, attempts, fixed_tries[0]);

				info->status.rates[0].idx = fixed_idx[0];
				info->status.rates[0].flags = 0;
				info->status.rates[0].count = (u8)c0;
				if (fixed_cnt > 1 && attempts > c0) {
					info->status.rates[1].idx = fixed_idx[1];
					info->status.rates[1].flags = 0;
					info->status.rates[1].count =
						(u8)min_t(u32, attempts - c0,
							  fixed_tries[1]);
					info->status.rates[2].idx = -1;
				} else {
					info->status.rates[1].idx = -1;
				}
			} else {
				/* Preserve injected/monitor rate encoding (including HT/VHT flags). */
				if (info->status.rates[0].idx < 0) {
					info->status.rates[0].idx = 0;
					info->status.rates[0].flags = 0;
				}
				info->status.rates[0].count =
					(u8)min_t(u32, (u32)mpdu_retries + 1U, 255U);
				info->status.rates[1].idx = -1;
			}

			ieee80211_tx_status_skb(sdev->hw, skb);
			work_done++;
		}
	}

	return work_done;
}

int sfa28_tx_init(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	size_t total_slots = SFA28_TX_AC_COUNT * SFA28_TX_RING_SIZE;
	size_t pool_bytes = total_slots * sizeof(struct sfa28_tx_meta_desc);
	u32 ac, i;

	tx->deferred_cleanup = false;
	tx->running = false;
	tx->accepting = false;

	tx->meta_pool_raw = kzalloc(pool_bytes + 64U, GFP_KERNEL);
	if (!tx->meta_pool_raw)
		return -ENOMEM;

	tx->meta_pool = PTR_ALIGN(tx->meta_pool_raw, 64U);
	tx->meta_pool_size = pool_bytes;
	tx->meta_pool_dma = dma_map_single(sdev->dev, tx->meta_pool, pool_bytes,
					   DMA_TO_DEVICE);
	if (dma_mapping_error(sdev->dev, tx->meta_pool_dma) ||
	    (tx->meta_pool_dma & 63U) != 0 ||
	    (u64)tx->meta_pool_dma + pool_bytes - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, tx->meta_pool_dma))
			dma_unmap_single(sdev->dev, tx->meta_pool_dma,
					 pool_bytes, DMA_TO_DEVICE);
		kfree(tx->meta_pool_raw);
		tx->meta_pool_raw = NULL;
		tx->meta_pool = NULL;
		return -ENOMEM;
	}

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];

		spin_lock_init(&ring->lock);
		ring->prod_idx = 0;
		ring->reap_idx = 0;
		ring->stopped = false;
		for (i = 0; i < SFA28_TX_RING_SIZE; i++) {
			size_t flat = ac * SFA28_TX_RING_SIZE + i;

			ring->slots[i].meta_va = &tx->meta_pool[flat];
			ring->slots[i].meta_dma =
				tx->meta_pool_dma +
				flat * sizeof(struct sfa28_tx_meta_desc);
		}
	}

	return 0;
}

static void sfa28_tx_destroy_resources(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (!tx->meta_pool_raw)
		return;

	sfa28_tx_clear_all_rings(sdev);
	dma_unmap_single(sdev->dev, tx->meta_pool_dma,
			 tx->meta_pool_size, DMA_TO_DEVICE);
	kfree(tx->meta_pool_raw);
	tx->meta_pool_raw = NULL;
	tx->meta_pool = NULL;
	tx->meta_pool_dma = 0;
	tx->deferred_cleanup = false;
}

void sfa28_tx_fini_pre_reset(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (!tx->meta_pool_raw)
		return;

	if (READ_ONCE(tx->running)) {
		sfa28_tx_quiesce_submit(sdev);
		sfa28_tx_stop(sdev, false);
	}

	if (tx->deferred_cleanup)
		return;

	sfa28_tx_destroy_resources(sdev);
}

void sfa28_tx_fini_post_reset(struct sfa28_dev *sdev)
{
	if (!sdev->tx.meta_pool_raw)
		return;
	sfa28_tx_destroy_resources(sdev);
}

int sfa28_tx_start(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (tx->deferred_cleanup)
		return -EIO;

	sfa28_tx_clear_all_rings(sdev);
	sfa28_tx_program_iram_addrs(sdev);

	WRITE_ONCE(tx->running, true);
	WRITE_ONCE(tx->accepting, true);
	sfa28_ipc_tx_irq_enable(sdev);
	return 0;
}

void sfa28_tx_quiesce_submit(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac;

	WRITE_ONCE(tx->accepting, false);
	/* Synchronize with any concurrent sfa28_tx_submit() holding an AC lock. */
	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		unsigned long flags;

		spin_lock_irqsave(&tx->ac[ac].lock, flags);
		spin_unlock_irqrestore(&tx->ac[ac].lock, flags);
	}
}

void sfa28_tx_resume_submit(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->tx.running) && !READ_ONCE(sdev->crashed))
		WRITE_ONCE(sdev->tx.accepting, true);
}

void sfa28_tx_stop(struct sfa28_dev *sdev, bool hw_quiesced)
{
	struct sfa28_tx_state *tx = &sdev->tx;

	if (!READ_ONCE(tx->running))
		return;

	sfa28_tx_quiesce_submit(sdev);
	WRITE_ONCE(tx->running, false);
	sfa28_ipc_tx_irq_disable(sdev);

	if (hw_quiesced) {
		sfa28_tx_clear_all_rings(sdev);
	} else {
		/*
		 * Firmware/Host DMA may still be reading in-flight SKB/TxMetaDesc
		 * mappings; fault the device and retain them until DSP + WLAN reset.
		 */
		WRITE_ONCE(sdev->crashed, true);
		tx->deferred_cleanup = true;
	}
}

void sfa28_tx_irq_notify(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->tx.running) && sdev->rx.napi_dev)
		napi_schedule(&sdev->rx.napi);
}

static bool sfa28_tx_rings_empty(struct sfa28_dev *sdev)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	u32 ac;

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];
		unsigned long flags;
		bool empty;

		spin_lock_irqsave(&ring->lock, flags);
		empty = (ring->prod_idx == ring->reap_idx);
		spin_unlock_irqrestore(&ring->lock, flags);
		if (!empty)
			return false;
	}
	return true;
}

void sfa28_tx_flush(struct sfa28_dev *sdev, bool drop)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(1000);

	if (!READ_ONCE(sdev->tx.running) || READ_ONCE(sdev->crashed))
		return;

	while (!sfa28_tx_rings_empty(sdev)) {
		if (READ_ONCE(sdev->crashed) || READ_ONCE(sdev->closing))
			break;
		if (time_after(jiffies, deadline)) {
			dev_warn(sdev->dev, "tx flush timeout (drop=%d)\n", drop);
			break;
		}
		if (sdev->rx.napi_dev)
			napi_schedule(&sdev->rx.napi);
		msleep(5);
	}
}
