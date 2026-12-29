// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * TX rate selection, scatter-gather DMA and IRAM submission.
 */

#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>

#include "sfa28_tx.h"

static inline u8 sfa28_ceva_ac_to_tid(u32 ceva_ac)
{
	switch (ceva_ac) {
	case 0:
		return 1; /* BK */
	case 2:
		return 4; /* VI */
	case 3:
		return 6; /* VO */
	default:
		return 0; /* BE */
	}
}

static inline int sfa28_tx_alloc_slot_locked(struct sfa28_tx_ac_ring *ring)
{
	int bit;

	BUILD_BUG_ON(SFA28_TX_RING_SIZE != 128);
	if (ring->free_mask[0]) {
		bit = __ffs64(ring->free_mask[0]);
		ring->free_mask[0] &= ~BIT_ULL(bit);
		ring->in_flight++;
		return bit;
	}
	if (ring->free_mask[1]) {
		bit = __ffs64(ring->free_mask[1]);
		ring->free_mask[1] &= ~BIT_ULL(bit);
		ring->in_flight++;
		return bit + 64;
	}
	return -1;
}

static inline void sfa28_tx_stop_linux_q_locked(struct sfa28_dev *sdev,
						struct sfa28_tx_ac_ring *ring,
						u16 linux_ac)
{
	u8 bit = BIT(min_t(u16, linux_ac, SFA28_TX_AC_COUNT - 1));

	if (!(ring->stopped_q_mask & bit)) {
		ring->stopped_q_mask |= bit;
		if (sdev->hw)
			ieee80211_stop_queue(sdev->hw, linux_ac);
	}
}

static u32 sfa28_encode_rate_step(struct sfa28_dev *sdev,
				  const struct ieee80211_tx_info *info,
				  struct ieee80211_tx_rate *r,
				  bool no_ack, bool no_cck)
{
	bool is_hb = (sdev->cfg->band == SFA28_BAND_HB);
	u32 format_mod = SFA28_FMT_NON_HT;
	u32 mcs_idx = 0;
	u32 bw = 0;
	u32 nav_prot = 0;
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

		if (is_hb) {
			hw_rate = min_t(u32, hw_rate, SFA28_NUM_RATES_5GHZ - 1) + 4U;
		} else {
			hw_rate = min_t(u32, hw_rate, SFA28_NUM_RATES_2GHZ - 1);
			if (no_cck && hw_rate < 4U)
				hw_rate = 4U;
		}
		format_mod = SFA28_FMT_NON_HT;
		mcs_idx = hw_rate;
		if (hw_rate <= 3U &&
		    (hw_rate == 0U || !(r->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE)))
			word |= SFA28_RCX_PRE_TYPE_LONG_BIT;
	}

	{
		u32 cur_bw = READ_ONCE(sdev->cur_bw);

		if (bw > cur_bw) {
			bw = cur_bw;
			r->flags &= ~(IEEE80211_TX_RC_80_MHZ_WIDTH |
				      IEEE80211_TX_RC_40_MHZ_WIDTH);
			if (bw == 1U)
				r->flags |= IEEE80211_TX_RC_40_MHZ_WIDTH;
		}
		/*
		 * VHT 20 MHz 1SS/2SS forbids MCS 9 (valid range is MCS 0..8);
		 * normalize unconditionally for both MAC HW and TX status.
		 */
		if (format_mod == SFA28_FMT_VHT && bw == 0U &&
		    (mcs_idx & 0xFU) == 9U) {
			u8 nss = ieee80211_rate_get_vht_nss(r);

			mcs_idx = (mcs_idx & ~0xFU) | 8U;
			ieee80211_rate_set_vht(r, 8, nss ? nss : 1);
		}
	}

	if (!no_ack) {
		if (r->flags & IEEE80211_TX_RC_USE_RTS_CTS)
			nav_prot = 2U;
		else if (r->flags & IEEE80211_TX_RC_USE_CTS_PROTECT)
			nav_prot = 1U;
	}

	if (nav_prot != 0) {
		s8 rts_idx = info->control.rts_cts_rate_idx;
		u32 prot_mcs, prot_bw, prot_fmt;

		if (is_hb) {
			/* 5 GHz strictly requires OFDM protection (6..24 Mbps, hw_rate 4..8). */
			prot_mcs = (rts_idx >= 0) ?
				   min_t(u32, (u32)rts_idx, SFA28_NUM_RATES_5GHZ - 1) + 4U :
				   4U;
			prot_mcs = clamp_t(u32, prot_mcs, 4U, 8U);
			prot_bw = bw;
			prot_fmt = (prot_bw > 0) ? SFA28_FMT_NON_HT_DUP : SFA28_FMT_NON_HT;
		} else {
			if (nav_prot == 1U && !no_cck) {
				prot_mcs = (format_mod == SFA28_FMT_NON_HT &&
					    rts_idx >= 0 && rts_idx <= 3) ?
					   (u32)rts_idx : 3U;
				prot_bw = 0U;
				prot_fmt = SFA28_FMT_NON_HT;
			} else if (format_mod != SFA28_FMT_NON_HT ||
				   mcs_idx >= 4U || no_cck) {
				prot_mcs = (format_mod == SFA28_FMT_NON_HT &&
					    rts_idx >= 4) ?
					   clamp_t(u32, (u32)rts_idx, 4U, 8U) :
					   4U;
				prot_bw = bw;
				prot_fmt = (prot_bw > 0) ?
					   SFA28_FMT_NON_HT_DUP : SFA28_FMT_NON_HT;
			} else {
				prot_mcs = (rts_idx >= 0) ?
					   min_t(u32, (u32)rts_idx, 3U) : 0U;
				prot_bw = 0U;
				prot_fmt = SFA28_FMT_NON_HT;
			}
		}

		word |= (nav_prot & 0x7U) << SFA28_RCX_NAV_PROT_SHIFT;
		word |= (prot_mcs & 0x7FU) << SFA28_RCX_MCS_PROT_SHIFT;
		word |= (prot_bw & 0x3U) << SFA28_RCX_BW_PROT_SHIFT;
		word |= (prot_fmt & 0x7U) << SFA28_RCX_FMT_PROT_SHIFT;
	}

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

u32 sfa28_tx_beacon_rate_ctrl(struct sfa28_dev *sdev)
{
	return sfa28_default_rate_step(sdev, false, 1U);
}

static u32 sfa28_tx_count_skb_segs(const struct sk_buff *skb, bool *nested)
{
	const struct sk_buff *f;
	u32 n = (skb_headlen(skb) > 0 ? 1U : 0U) + skb_shinfo(skb)->nr_frags;

	skb_walk_frags(skb, f) {
		if (unlikely(skb_has_frag_list(f))) {
			*nested = true;
			return SFA28_TX_MAX_SEGS + 1U;
		}
		n += (skb_headlen(f) > 0 ? 1U : 0U) + skb_shinfo(f)->nr_frags;
	}
	return n;
}

struct sfa28_tx_mapping {
	dma_addr_t seg_dmas[SFA28_TX_MAX_SEGS];
	u16 seg_lens[SFA28_TX_MAX_SEGS];
	u32 seg_page_mask;
	u32 nr_segs;
};

static int sfa28_tx_map_one_skb(struct sfa28_dev *sdev,
				const struct sk_buff *skb,
				struct sfa28_tx_mapping *map)
{
	const struct skb_shared_info *shinfo = skb_shinfo(skb);
	u32 headlen = skb_headlen(skb);
	u32 i;

	if (headlen > 0) {
		dma_addr_t d;

		if (unlikely(map->nr_segs >= SFA28_TX_MAX_SEGS))
			return -EINVAL;
		d = dma_map_single(sdev->dev, skb->data, headlen,
				   DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, d) ||
		    (u64)d + headlen - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, d))
				dma_unmap_single(sdev->dev, d, headlen,
						 DMA_TO_DEVICE);
			return -ENOMEM;
		}
		map->seg_dmas[map->nr_segs] = d;
		map->seg_lens[map->nr_segs] = (u16)headlen;
		map->nr_segs++;
	}

	for (i = 0; i < shinfo->nr_frags; i++) {
		const skb_frag_t *frag = &shinfo->frags[i];
		u32 flen = skb_frag_size(frag);
		dma_addr_t d;

		if (flen == 0)
			continue;
		if (unlikely(map->nr_segs >= SFA28_TX_MAX_SEGS))
			return -EINVAL;
		d = skb_frag_dma_map(sdev->dev, frag, 0, flen, DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, d) ||
		    (u64)d + flen - 1 > 0x1FFFFFFFULL) {
			if (!dma_mapping_error(sdev->dev, d))
				dma_unmap_page(sdev->dev, d, flen,
					       DMA_TO_DEVICE);
			return -ENOMEM;
		}
		map->seg_dmas[map->nr_segs] = d;
		map->seg_lens[map->nr_segs] = (u16)flen;
		map->seg_page_mask |= BIT(map->nr_segs);
		map->nr_segs++;
	}
	return 0;
}

struct sfa28_tx_rate_plan {
	u32 rate_steps[4];
	u8 rate_tries[4];
	u8 rate_stages;
	u32 total_attempts;
	bool has_ht_vht;
	bool stbc_ok;
};

/* The caller owns the mapped segments until publication transfers them to a slot. */
struct sfa28_tx_prepared {
	struct sfa28_tx_mapping map;
	struct sfa28_tx_rate_plan plan;
	u16 tx_flags;
	u16 stop_linux_ac;
	u8 sta_idx;
	u8 vif_idx;
	u8 key_id;
	u8 tid;
	u8 hw_key_idx;
	bool no_ack;
	bool linearized;
};

static void sfa28_tx_prepare_rates(struct sfa28_dev *sdev,
				   struct ieee80211_tx_info *info,
				   bool no_ack, bool no_cck,
				   struct sfa28_tx_rate_plan *plan)
{
	u32 i;

	memset(plan, 0, sizeof(*plan));
	plan->stbc_ok = true;

	for (i = 0; i < 4 && i < IEEE80211_TX_MAX_RATES; i++) {
		struct ieee80211_tx_rate *r = &info->control.rates[i];
		u32 step = sfa28_encode_rate_step(sdev, info, r, no_ack, no_cck);
		u32 tries;

		if (!step)
			break;
		tries = no_ack ? 1U : clamp_t(u32, r->count, 1U, 7U);
		plan->rate_steps[plan->rate_stages] = step;
		plan->rate_tries[plan->rate_stages] = (u8)tries;
		plan->rate_stages++;
		plan->total_attempts += tries;

		if (r->flags & IEEE80211_TX_RC_VHT_MCS) {
			plan->has_ht_vht = true;
			if (ieee80211_rate_get_vht_nss(r) != 1)
				plan->stbc_ok = false;
		} else if (r->flags & IEEE80211_TX_RC_MCS) {
			plan->has_ht_vht = true;
			if (r->idx >= 8)
				plan->stbc_ok = false;
		}

		if (no_ack)
			break;
	}

	if (plan->rate_stages == 0) {
		u32 tries = no_ack ? 1U : 4U;

		plan->rate_steps[0] = sfa28_default_rate_step(sdev, no_cck, tries);
		plan->rate_tries[0] = (u8)tries;
		plan->rate_stages = 1;
		plan->total_attempts = tries;
		info->control.rates[0].idx =
			(sdev->cfg->band == SFA28_BAND_HB || !no_cck) ? 0 : 4;
		info->control.rates[0].flags = 0;
		info->control.rates[0].count = (u8)tries;
		info->control.rates[1].idx = -1;
	}
}

static void sfa28_tx_unmap_sg(struct sfa28_dev *sdev,
			      const struct sfa28_tx_mapping *map)
{
	u32 i;

	for (i = 0; i < map->nr_segs; i++) {
		if (map->seg_page_mask & BIT(i))
			dma_unmap_page(sdev->dev, map->seg_dmas[i], map->seg_lens[i],
				       DMA_TO_DEVICE);
		else
			dma_unmap_single(sdev->dev, map->seg_dmas[i], map->seg_lens[i],
					 DMA_TO_DEVICE);
	}
}

static int sfa28_tx_map_sg(struct sfa28_dev *sdev, struct sk_buff *skb,
			   struct sfa28_tx_mapping *map)
{
	const struct sk_buff *frag_skb;

	map->nr_segs = 0;
	map->seg_page_mask = 0;
	if (sfa28_tx_map_one_skb(sdev, skb, map))
		return -ENOMEM;

	skb_walk_frags(skb, frag_skb) {
		if (sfa28_tx_map_one_skb(sdev, frag_skb, map))
			return -ENOMEM;
	}
	return 0;
}

static void sfa28_tx_commit_slot_locked(struct sfa28_dev *sdev,
					struct sfa28_tx_ac_ring *ring,
					u32 ceva_ac, u32 sub_idx, u32 off,
					u32 slot_id, struct ieee80211_sta *sta,
					struct sk_buff *skb,
					struct ieee80211_txq *txq,
					const struct sfa28_tx_prepared *frame)
{
	const struct sfa28_tx_mapping *map = &frame->map;
	struct sfa28_tx_slot *slot = &ring->slots[slot_id];
	struct sfa28_tx_meta_desc *desc = slot->meta_va;
	struct sfa28_tx_meta_header *meta = &desc->header;
	dma_addr_t ext_dma = 0;
	u16 rts_thresh;
	u32 i;

	slot->skb = skb;
	slot->hw_key_idx = frame->hw_key_idx;
	slot->nr_segs = (u8)map->nr_segs;
	slot->seg_page_mask = map->seg_page_mask;
	slot->rate_stages = frame->plan.rate_stages;
	memcpy(slot->rate_tries, frame->plan.rate_tries, sizeof(slot->rate_tries));
	memcpy(slot->seg_dmas, map->seg_dmas, map->nr_segs * sizeof(dma_addr_t));
	memcpy(slot->seg_lens, map->seg_lens, map->nr_segs * sizeof(u16));

	/* Fill pre-allocated 64-byte-aligned extra SG table for overflow segments. */
	if (map->nr_segs > SFA28_TX_INLINE_SEGS) {
		u32 extra_n = map->nr_segs - SFA28_TX_INLINE_SEGS;
		size_t ext_sync_len =
			ALIGN(extra_n * sizeof(struct sfa28_tx_sg_seg), 64U);
		struct sfa28_tx_sg_seg *ext_va = slot->ext_va;

		for (i = 0; i < extra_n; i++) {
			ext_va[i].dma_addr =
				cpu_to_le32((u32)map->seg_dmas[SFA28_TX_INLINE_SEGS + i]);
			ext_va[i].len =
				cpu_to_le16(map->seg_lens[SFA28_TX_INLINE_SEGS + i]);
			ext_va[i].reserved = 0;
		}
		dma_sync_single_for_device(sdev->dev, slot->ext_dma,
					   ext_sync_len, DMA_TO_DEVICE);
		ext_dma = slot->ext_dma;
	}

	if (sta && frame->sta_idx < SFA28_MAX_PEERS) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

		slot->sta_idx = frame->sta_idx;
		slot->sta_gen = READ_ONCE(ssta->sta_gen);
		/* tx_in_flight was already incremented in sfa28_tx_enqueue_one(). */
		if (txq && txq->sta && txq->tid < IEEE80211_NUM_TIDS) {
			struct sfa28_txq *stxq = (struct sfa28_txq *)txq->drv_priv;

			sfa28_txq_ensure_init_locked(stxq);
			stxq->credits--;
			slot->tid = txq->tid;
			slot->txq_credited = true;
		} else {
			slot->tid = (frame->tx_flags & SFA28_TX_FLAG_ASSIGN_QOS_SEQ) ?
				    frame->tid : sfa28_ceva_ac_to_tid(ceva_ac);
			slot->txq_credited = false;
		}
	} else {
		slot->sta_idx = SFA28_STA_IDX_NONE;
		slot->tid = 0;
		slot->txq_credited = false;
		slot->sta_gen = 0;
	}

	rts_thresh = (sdev->hw && sdev->hw->wiphy &&
		      sdev->hw->wiphy->rts_threshold < 0x0FFFU) ?
		     (u16)sdev->hw->wiphy->rts_threshold : 0x0FFFU;

	meta->total_len = cpu_to_le16((u16)skb->len);
	meta->tx_flags = cpu_to_le16(frame->tx_flags);
	meta->nr_segs = (u8)map->nr_segs;
	meta->power_idx = 0;
	meta->short_retry = (u8)clamp_t(u32, frame->no_ack ? 1U : frame->plan.total_attempts,
					1U, 28U);
	meta->long_retry = meta->short_retry;
	meta->sta_idx = frame->sta_idx;
	meta->vif_key_tid =
		(u8)(((frame->vif_idx & 0x03U) << SFA28_TX_VIF_SHIFT) |
		     ((frame->key_id & 0x03U) << SFA28_TX_KEY_ID_SHIFT) |
		     ((frame->tid & 0x0FU) << SFA28_TX_TID_SHIFT));
	meta->rts_thresh = cpu_to_le16(rts_thresh);
	meta->ext_segs_dma_addr = cpu_to_le32((u32)ext_dma);
	for (i = 0; i < 4; i++)
		meta->rate_steps[i] = cpu_to_le32(frame->plan.rate_steps[i]);
	for (i = 0; i < min_t(u32, map->nr_segs, SFA28_TX_INLINE_SEGS); i++) {
		desc->segs[i].dma_addr = cpu_to_le32((u32)map->seg_dmas[i]);
		desc->segs[i].len = cpu_to_le16(map->seg_lens[i]);
		desc->segs[i].reserved = 0;
	}

	dma_sync_single_for_device(sdev->dev, slot->meta_dma,
				   map->nr_segs <= SFA28_TX_FIRST_LINE_SEGS ? 64 : sizeof(*desc),
				   DMA_TO_DEVICE);

	sfa28_iram_wr32(sdev, off + offsetof(struct sfa28_tx_sub_desc, meta_dma_addr),
			(u32)slot->meta_dma);
	wmb();
	sfa28_iram_wr32(sdev, off + offsetof(struct sfa28_tx_sub_desc, ctrl),
			SFA28_TX_SUB_OWN_FW |
			(((u32)slot_id & 0xFFU) << SFA28_TX_SUB_SLOT_SHIFT) |
			((u32)skb->len & SFA28_TX_SUB_LEN_MASK));
	wmb();
	ring->sub_prod = sub_idx + 1;

	if (!txq && ring->in_flight >= SFA28_TX_RING_SIZE)
		sfa28_tx_stop_linux_q_locked(sdev, ring, frame->stop_linux_ac);

	ring->submitted++;
	if (frame->tx_flags & SFA28_TX_FLAG_CCMP)
		ring->encrypted++;
	if (frame->tx_flags & SFA28_TX_FLAG_CAB)
		ring->cab_submitted++;
	if (ext_dma)
		ring->prof_ext_segs++;
	if (frame->linearized)
		ring->prof_linearized++;
	ring->bytes += skb->len;
}

/* Prepare outside the AC lock. Failure leaves no mapped segments. */
static bool sfa28_tx_prepare(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
			     struct sk_buff *skb, struct ieee80211_vif *vif,
			     struct ieee80211_key_conf *hw_key,
			     struct sfa28_tx_prepared *frame)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	const struct ieee80211_hdr *hdr;
	bool no_cck, nested_frags = false;
	u32 hdrlen, total_segs;
	__le16 fc;

	frame->sta_idx = SFA28_STA_IDX_NONE;
	frame->vif_idx = SFA28_VIF_IDX_NONE;
	frame->hw_key_idx = SFA28_KEY_IDX_NONE;
	frame->key_id = 0;
	frame->tid = 0;
	frame->linearized = false;

	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed))
		return false;

	if (skb->len < 10U || skb->len > sdev->max_tx_mpdu_len) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}

	/* Ensure 802.11 header (FC, addr1, and full QoS header if present) is linear. */
	if (skb_headlen(skb) < 10U && !pskb_may_pull(skb, 10U)) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}
	hdr = (const struct ieee80211_hdr *)skb->data;
	fc = hdr->frame_control;
	hdrlen = ieee80211_hdrlen(fc);
	if (skb->len >= hdrlen && skb_headlen(skb) < hdrlen &&
	    !pskb_may_pull(skb, hdrlen)) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}

	/* Linearize only when SG fragments across head + frag_list exceed 20. */
	total_segs = sfa28_tx_count_skb_segs(skb, &nested_frags);
	if (unlikely(nested_frags || total_segs > SFA28_TX_MAX_SEGS)) {
		if (skb_linearize(skb)) {
			atomic_inc(&tx->host_tx_drops_map);
			return false;
		}
		frame->linearized = true;
	}
	hdr = (const struct ieee80211_hdr *)skb->data;
	fc = hdr->frame_control;

	if (sta) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
		u8 cand = READ_ONCE(ssta->sta_idx);
		u8 idx = READ_ONCE(ssta->vif_idx);

		if (idx < SFA28_MAX_VIFS)
			frame->vif_idx = idx;
		if (cand < SFA28_MAX_PEERS)
			frame->sta_idx = cand;
	}
	if (frame->vif_idx >= SFA28_MAX_VIFS && vif) {
		struct sfa28_vif *svif = sfa28_vif_priv(vif);
		u8 idx = READ_ONCE(svif->vif_idx);

		if (idx < SFA28_MAX_VIFS)
			frame->vif_idx = idx;
	}

	frame->no_ack = !!(info->flags & IEEE80211_TX_CTL_NO_ACK) ||
		 !!(info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM) ||
		 is_multicast_ether_addr(hdr->addr1);
	no_cck = !!(info->flags & IEEE80211_TX_CTL_NO_CCK_RATE);
	sfa28_tx_prepare_rates(sdev, info, frame->no_ack, no_cck, &frame->plan);

	frame->tx_flags = frame->no_ack ? SFA28_TX_FLAG_NO_ACK : 0;
	if (hw_key && hw_key->cipher == WLAN_CIPHER_SUITE_CCMP) {
		frame->key_id = (u8)(hw_key->keyidx & 0x03U);
		frame->hw_key_idx = hw_key->hw_key_idx;
		if (hw_key->flags & IEEE80211_KEY_FLAG_PAIRWISE) {
			if (frame->sta_idx >= SFA28_MAX_PEERS) {
				atomic_inc(&tx->host_tx_drops_invalid);
				return false;
			}
			frame->tx_flags |= SFA28_TX_FLAG_CCMP |
				    SFA28_TX_FLAG_KEY_PAIRWISE;
		} else {
			frame->tx_flags |= SFA28_TX_FLAG_CCMP;
		}
	}
	if (frame->plan.has_ht_vht && (info->flags & IEEE80211_TX_CTL_LDPC))
		frame->tx_flags |= SFA28_TX_FLAG_LDPC;
	if (frame->plan.has_ht_vht && frame->plan.stbc_ok && (info->flags & IEEE80211_TX_CTL_STBC))
		frame->tx_flags |= SFA28_TX_FLAG_STBC;
	if (info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM)
		frame->tx_flags |= SFA28_TX_FLAG_CAB;
	else if (info->control.flags & IEEE80211_TX_CTRL_PS_RESPONSE)
		frame->tx_flags |= SFA28_TX_FLAG_PS_RESP;
	else if (info->flags & IEEE80211_TX_CTL_AMPDU)
		frame->tx_flags |= SFA28_TX_FLAG_AMPDU;

	if (!(info->flags & IEEE80211_TX_CTL_INJECTED) &&
	    !(info->control.flags & IEEE80211_TX_CTRL_NO_SEQNO) &&
	    skb->len >= 24U && !ieee80211_is_ctl(fc)) {
		if ((info->flags & IEEE80211_TX_CTL_ASSIGN_SEQ) ||
		    ieee80211_is_qos_nullfunc(fc)) {
			frame->tx_flags |= SFA28_TX_FLAG_ASSIGN_SEQ;
			if ((info->flags & IEEE80211_TX_CTL_FIRST_FRAGMENT) ||
			    ieee80211_is_qos_nullfunc(fc))
				frame->tx_flags |= SFA28_TX_FLAG_FIRST_FRAG;
		} else if (ieee80211_is_data_qos(fc) &&
			   !is_multicast_ether_addr(hdr->addr1) &&
			   frame->sta_idx < SFA28_MAX_PEERS &&
			   skb->len >= hdrlen) {
			frame->tid = ieee80211_get_tid((struct ieee80211_hdr *)hdr) &
			      0x07U;
			frame->tx_flags |= SFA28_TX_FLAG_ASSIGN_QOS_SEQ;
			if ((le16_to_cpu(hdr->seq_ctrl) & IEEE80211_SCTL_FRAG) == 0)
				frame->tx_flags |= SFA28_TX_FLAG_FIRST_FRAG;
		}
	}

	/* Map SKB head, paged frags, and A-MSDU frag_list zero-copy (DMA_TO_DEVICE). */
	if (sfa28_tx_map_sg(sdev, skb, &frame->map)) {
		atomic_inc(&tx->host_tx_drops_map);
		sfa28_tx_unmap_sg(sdev, &frame->map);
		return false;
	}
	if (frame->map.nr_segs == 0) {
		atomic_inc(&tx->host_tx_drops_invalid);
		return false;
	}
	return true;
}

/*
 * Enqueues one SKB into `ceva_ac`'s IRAM submission ring without ringing the
 * doorbell (caller batches one `sfa28_ipc_trigger_tx` per burst).
 *
 * When `txq != NULL` and `txq->sta != NULL` with a valid `sta_idx`, debits 1
 * credit from `txq->drv_priv` atomically under `ring->lock`.
 *
 * Consumes the skb in all cases. Only SUBMITTED needs a doorbell.
 * PARKED leaves the skb in ps_filtered, DROPPED frees it.
 */
enum sfa28_tx_result
sfa28_tx_enqueue_one(struct sfa28_dev *sdev,
		     struct ieee80211_sta *sta,
		     struct sk_buff *skb,
		     struct ieee80211_txq *txq,
		     u32 ceva_ac, bool from_filtered)
{
	struct sfa28_tx_state *tx = &sdev->tx;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct sfa28_tx_ac_ring *ring = &tx->ac[ceva_ac];
	struct sfa28_tx_prepared frame;
	u32 sub_idx, off;
	bool flight_counted = false;
	int slot_id;
	struct ieee80211_key_conf *hw_key = info->control.hw_key;
	struct ieee80211_vif *vif = info->control.vif;

	if (!sfa28_tx_prepare(sdev, sta, skb, vif, hw_key, &frame))
		goto drop_free;

	spin_lock_bh(&ring->lock);
	if (!READ_ONCE(tx->accepting) || !READ_ONCE(tx->running) ||
	    READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed)) {
		spin_unlock_bh(&ring->lock);
		goto err_unmap_segs;
	}

	/*
	 * Retirement unpublishes the peer/key before taking each ring lock.
	 * A concurrent enqueue either owns a visible slot or drops here, even
	 * if it started mapping before DISABLE_KEY and the slot was reused.
	 */
	if (frame.sta_idx < SFA28_MAX_PEERS &&
	    unlikely(rcu_access_pointer(sdev->peers[frame.sta_idx]) != sta))
		goto stale;
	if ((frame.tx_flags & SFA28_TX_FLAG_CAB) &&
	    (!vif || frame.vif_idx >= SFA28_MAX_VIFS ||
	     rcu_dereference(sdev->vifs[frame.vif_idx]) != vif))
		goto stale;
	if (frame.tx_flags & SFA28_TX_FLAG_CCMP) {
		const struct sfa28_sta *ssta;
		const struct ieee80211_key_conf *current_key;

		if (frame.tx_flags & SFA28_TX_FLAG_KEY_PAIRWISE) {
			ssta = (const struct sfa28_sta *)sta->drv_priv;
			current_key = READ_ONCE(ssta->ptk_conf);
		} else {
			struct sfa28_vif *svif;

			if (!vif || frame.vif_idx >= SFA28_MAX_VIFS ||
			    rcu_dereference(sdev->vifs[frame.vif_idx]) != vif)
				goto stale;
			svif = sfa28_vif_priv(vif);
			current_key = READ_ONCE(svif->gtk_conf[frame.key_id]);
		}
		if (unlikely(current_key != hw_key))
			goto stale;
	}

	if (sta && frame.sta_idx < SFA28_MAX_PEERS) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

		atomic_inc(&ssta->tx_in_flight);
		flight_counted = true;
		/*
		 * Dekker pair with WRITE_ONCE(ps_sleeping, true) + smp_mb() +
		 * atomic_read(tx_in_flight) in sfa28_tx_ps_sleep_enter().
		 */
		smp_mb__after_atomic();
		if (txq && txq->sta && txq->tid < IEEE80211_NUM_TIDS &&
		    !(frame.tx_flags & SFA28_TX_FLAG_PS_RESP) &&
		    unlikely(sfa28_sta_ps_paused(ssta)) &&
		    atomic_cmpxchg(&ssta->tx_in_flight, 1, 0) == 1) {
			/*
			 * Peer entered PS while we were mapping this frame and
			 * no older frames are in firmware: park it directly in
			 * stxq->ps_filtered without touching IRAM or reordering
			 * PNs.
			 */
			struct sfa28_txq *stxq =
				(struct sfa28_txq *)txq->drv_priv;
			bool was_empty;

			sfa28_txq_ensure_init_locked(stxq);
			was_empty = skb_queue_empty(&stxq->ps_filtered);
			if (from_filtered)
				__skb_queue_head(&stxq->ps_filtered, skb);
			else
				__skb_queue_tail(&stxq->ps_filtered, skb);
			atomic_inc(&ssta->ps_filtered_cnt);
			atomic_inc(&ring->ps_filtered_cnt);
			atomic_inc(&tx->ps_filtered_park);
			if (was_empty)
				ieee80211_sta_set_buffered(sta, txq->tid, true);
			spin_unlock_bh(&ring->lock);
			sfa28_tx_unmap_sg(sdev, &frame.map);
			sfa28_tx_ps_drain_done(sdev, sta);
			/*
			 * Pair with ps_sleeping=false + smp_mb() in sleep_exit:
			 * if the peer woke up before ps_filtered_cnt became
			 * visible, schedule drain now so the frame is not stranded.
			 */
			smp_mb();
			if (!READ_ONCE(ssta->ps_sleeping) &&
			    !atomic_read(&ssta->ps_blocked))
				sfa28_tx_wake_sta_filtered(sdev, sta);
			return SFA28_TX_PARKED;
		}
	}

	sub_idx = ring->sub_prod;
	off = tx_sub_slot_off(ceva_ac, sub_idx);
	frame.stop_linux_ac = (frame.tx_flags & (SFA28_TX_FLAG_CAB | SFA28_TX_FLAG_PS_RESP)) ?
			min_t(u16, skb_get_queue_mapping(skb),
			      SFA28_TX_AC_COUNT - 1) :
			sfa28_ceva_to_linux_ac(ceva_ac);
	if (ring->in_flight >= SFA28_TX_RING_SIZE ||
	    (sfa28_iram_rd32(sdev, off + offsetof(struct sfa28_tx_sub_desc, ctrl)) &
	     SFA28_TX_SUB_OWN_FW)) {
		if (!txq)
			sfa28_tx_stop_linux_q_locked(sdev, ring, frame.stop_linux_ac);
		goto full;
	}

	slot_id = sfa28_tx_alloc_slot_locked(ring);
	if (unlikely(slot_id < 0))
		goto full;

	if (frame.vif_idx >= SFA28_MAX_VIFS)
		frame.vif_idx = 0;
	sfa28_tx_commit_slot_locked(sdev, ring, ceva_ac, sub_idx, off,
				    (u32)slot_id, sta, skb, txq, &frame);
	spin_unlock_bh(&ring->lock);
	return SFA28_TX_SUBMITTED;

full:
	spin_unlock_bh(&ring->lock);
	if (flight_counted &&
	    atomic_dec_and_test(&((struct sfa28_sta *)sta->drv_priv)->tx_in_flight))
		sfa28_tx_ps_drain_done(sdev, sta);
	atomic_inc(&tx->host_tx_drops_full);
	goto err_unmap_segs;
stale:
	spin_unlock_bh(&ring->lock);
	atomic_inc(&tx->host_tx_drops_invalid);
err_unmap_segs:
	sfa28_tx_unmap_sg(sdev, &frame.map);
drop_free:
	if (sta && (info->flags & IEEE80211_TX_STATUS_EOSP))
		ieee80211_sta_eosp(sta);
	ieee80211_free_txskb(sdev->hw, skb);
	return SFA28_TX_DROPPED;
}

void sfa28_tx_submit(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		     struct sk_buff *skb)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	u32 ceva_ac;

	if ((info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM) ||
	    (info->control.flags & IEEE80211_TX_CTRL_PS_RESPONSE)) {
		/*
		 * Route DTIM CAB and PS-Poll/U-APSD responses through AC3 (VO)
		 * so CAB enters firmware's CAB FIFO and cross-AC PS responses
		 * preserve strict FIFO ordering through the EOSP tail frame.
		 */
		ceva_ac = 3U;
	} else {
		u16 linux_ac = min_t(u16, skb_get_queue_mapping(skb),
				     SFA28_TX_AC_COUNT - 1);

		ceva_ac = sfa28_linux_to_ceva_ac(linux_ac);
	}

	rcu_read_lock();
	if (sfa28_tx_enqueue_one(sdev, sta, skb, NULL, ceva_ac, false) == SFA28_TX_SUBMITTED)
		sfa28_ipc_trigger_tx(sdev);
	rcu_read_unlock();
}
