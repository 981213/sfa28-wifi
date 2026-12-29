// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Compact ownership-bit IRAM RX ring, page_pool DMA buffer management,
 * 64-byte-aligned DDR headroom RxDoneDesc parsing, and NAPI poll loop
 * for Siflower SF19A28.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <net/gro.h>
#include <net/mac80211.h>
#include <net/page_pool/helpers.h>

#include "sfa28_wifi.h"

#define SFA28_RX_BUF_SIZE SZ_2K

static inline u32 rx_ring_slot_off(u32 idx)
{
	u32 slot = idx & (SFA28_RX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_RX_RING +
	       slot * sizeof(struct sfa28_rx_ring_desc);
}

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

static u32 sfa28_rx_refill_ring(struct sfa28_dev *sdev)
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
		 * MAC HW v10 strips the 8-byte CCMP MIC (along with 4-byte FCS).
		 * For decapped 802.3 frames firmware also validates the 48-bit
		 * CCMP PN and strips the 8-byte IV; raw 802.11 frames preserve
		 * the IV for mac80211 software PN validation and stripping.
		 */
		st->flag |= RX_FLAG_DECRYPTED | RX_FLAG_MIC_STRIPPED;
		if (flags & SFA28_RX_FLAG_DECAP_8023)
			st->flag |= RX_FLAG_IV_STRIPPED | RX_FLAG_PN_VALIDATED;
		sdev->rx.host_rx_decrypted++;
	}
	if (flags & SFA28_RX_FLAG_DECAP_8023) {
		st->flag |= RX_FLAG_8023 | RX_FLAG_DUP_VALIDATED;
		sdev->rx.host_rx_decap_8023++;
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

struct sfa28_rx_airtime {
	struct ieee80211_sta *sta;
	u32 usec;
	u8 tid;
};

static void sfa28_rx_flush_airtime(struct sfa28_rx_airtime *batch)
{
	if (batch->usec) {
		ieee80211_sta_register_airtime(batch->sta, batch->tid, 0, batch->usec);
		batch->usec = 0;
	}
}

/*
 * Account RX airtime for associated STAs.
 *
 * mac80211's ieee80211_calc_rx_airtime() adds fixed HT/VHT PHY preamble
 * overhead (36 + 4 * nss us) on every call, regardless of RX_FLAG_AMPDU_DETAILS.
 * Strip duplicate PHY overhead on trailing MPDUs sharing the same ampdu_reference
 * and on trailing decapped subframes of a non-AMPDU A-MSDU so each PPDU only
 * pays PHY overhead once while preserving per-subframe payload duration.
 */
static inline void sfa28_rx_account_airtime(struct sfa28_dev *sdev,
					    struct ieee80211_sta *pubsta,
					    const struct sfa28_sta *ssta,
					    struct sk_buff *skb, u8 tid,
					    bool is_amsdu_sub,
					    bool is_amsdu_last,
					    struct sfa28_rx_airtime *batch)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	bool is_ampdu = !!(st->flag & RX_FLAG_AMPDU_DETAILS);
	bool skip_overhead = false;
	u32 airtime;

	if (unlikely(!READ_ONCE(ssta->assoc) ||
		     (st->flag & (RX_FLAG_FAILED_FCS_CRC |
				  RX_FLAG_FAILED_PLCP_CRC))))
		return;

	if (is_ampdu) {
		if (rx->airtime_last_ampdu_valid &&
		    st->ampdu_reference == rx->airtime_last_ampdu_ref)
			skip_overhead = true;
		rx->airtime_last_ampdu_ref = st->ampdu_reference;
		rx->airtime_last_ampdu_valid = true;
		rx->airtime_last_amsdu_active = false;
	} else {
		rx->airtime_last_ampdu_valid = false;
		if (is_amsdu_sub) {
			if (rx->airtime_last_amsdu_active)
				skip_overhead = true;
			rx->airtime_last_amsdu_active = !is_amsdu_last;
		} else {
			rx->airtime_last_amsdu_active = false;
		}
	}

	airtime = ieee80211_calc_rx_airtime(sdev->hw, st, skb->len);
	if (skip_overhead && airtime > 0 &&
	    (st->encoding == RX_ENC_HT || st->encoding == RX_ENC_VHT)) {
		u32 streams = (st->encoding == RX_ENC_VHT) ?
			      max_t(u32, st->nss, 1U) :
			      ((u32)(st->rate_idx >> 3) + 1U);
		u32 overhead = 36U + (streams << 2);

		airtime = (airtime > overhead) ? (airtime - overhead) : 0;
	}

	if (likely(airtime > 0)) {
		if (batch->sta != pubsta || batch->tid != tid) {
			sfa28_rx_flush_airtime(batch);
			batch->sta = pubsta;
			batch->tid = tid;
		}
		batch->usec += airtime;
		rx->host_rx_airtime_us += airtime;
	}
}

static bool sfa28_rx_ap_peer(struct sfa28_dev *sdev, struct sfa28_sta *ssta,
			     const u8 *bssid)
{
	u8 idx = READ_ONCE(ssta->vif_idx);
	struct ieee80211_vif *vif;
	struct sfa28_vif *svif;

	if (idx >= SFA28_MAX_VIFS)
		return false;
	vif = rcu_dereference(sdev->vifs[idx]);
	if (!vif)
		return false;
	svif = sfa28_vif_priv(vif);
	return svif->role == SFA28_VIF_ROLE_AP &&
	       (!bssid || ether_addr_equal(svif->bssid, bssid));
}

static inline struct ieee80211_vif *
sfa28_rx_mesh_vif(struct sfa28_dev *sdev, const struct sfa28_sta *ssta)
{
	u8 idx = READ_ONCE(ssta->vif_idx);
	struct ieee80211_vif *vif;

	if (idx >= SFA28_MAX_VIFS)
		return NULL;
	vif = rcu_dereference(sdev->vifs[idx]);
	return (vif && sfa28_vif_priv(vif)->role == SFA28_VIF_ROLE_MESH) ?
	       vif : NULL;
}

static inline bool sfa28_rx_mesh_raw_fast_eligible(struct ieee80211_vif *vif,
						   const struct sk_buff *skb,
						   const struct ieee80211_hdr *hdr)
{
	__le16 fc = hdr->frame_control;
	u16 qc;

	if (!ieee80211_has_a4(fc) || ieee80211_has_pm(fc) ||
	    skb_headlen(skb) < 32)
		return false;
	if (ether_addr_equal(hdr->addr4, vif->addr))
		return false;
	qc = get_unaligned_le16(ieee80211_get_qos_ctl((struct ieee80211_hdr *)hdr));
	return !!(qc & IEEE80211_QOS_CTL_MESH_CONTROL_PRESENT);
}

static void sfa28_rx_deliver_decap(struct sfa28_dev *sdev, struct sk_buff *skb,
				   const struct sfa28_rx_done_desc *desc,
				   struct list_head *rx_list,
				   struct sfa28_rx_airtime *batch)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u8 sta_idx = desc->sta_idx;
	u16 flags = le16_to_cpu(desc->rx_flags);
	u16 sn_tid = le16_to_cpu(desc->qos_sn_tid);
	u8 tid = (sn_tid >> 12) & 7;
	u16 sn = sn_tid & 0x0FFFU;
	bool is_amsdu_sub = !!(flags & SFA28_RX_FLAG_AMSDU_SUB);
	bool is_amsdu_last = !!(flags & SFA28_RX_FLAG_AMSDU_LAST);
	bool retry = !!(flags & SFA28_RX_FLAG_RETRY);
	bool has_pn = !!(flags & SFA28_RX_FLAG_DECRYPTED);
	u8 key_gen = (u8)((flags & SFA28_RX_FLAG_KEY_GEN_MASK) >>
			  SFA28_RX_FLAG_KEY_GEN_SHIFT);
	u64 pn = has_pn ? (((u64)le16_to_cpu(desc->ccmp_pn_hi) << 32) |
			   le32_to_cpu(desc->ccmp_pn_lo)) : 0;
	struct ieee80211_sta *pubsta = NULL;
	struct sfa28_sta *ssta;
	struct sfa28_rx_ba_session *ba;

	rx->host_rx_packets++;
	rx->host_rx_bytes += skb->len;

	if (likely(sta_idx < SFA28_MAX_PEERS && !READ_ONCE(sdev->mon_count)))
		pubsta = rcu_dereference(sdev->peers[sta_idx]);

	if (unlikely(!pubsta)) {
		dev_kfree_skb_any(skb);
		return;
	}

	rx->host_rx_sta_matched++;
	ssta = (struct sfa28_sta *)pubsta->drv_priv;
	/* An in-flight completion can predate a change of address mode. */
	if (unlikely(!!(sn_tid & SFA28_RX_QOS_4ADDR) !=
		     (READ_ONCE(ssta->use_4addr) ||
		      !!sfa28_rx_mesh_vif(sdev, ssta)))) {
		dev_kfree_skb_any(skb);
		return;
	}
	if (sn_tid & SFA28_RX_QOS_4ADDR)
		rx->host_rx_decap_4addr++;
	sfa28_rx_account_airtime(sdev, pubsta, ssta, skb, tid & 0x07U,
				 is_amsdu_sub, is_amsdu_last, batch);
	if (unlikely(READ_ONCE(ssta->ps_sleeping)) &&
	    READ_ONCE(ssta->assoc) &&
	    sfa28_rx_ap_peer(sdev, ssta, NULL))
		sfa28_tx_ps_sleep_exit(sdev, pubsta);

	spin_lock(&rx->ba_lock);
	if (has_pn && unlikely(!sfa28_rx_sync_key_gen_locked(rx, ssta, key_gen))) {
		spin_unlock(&rx->ba_lock);
		dev_kfree_skb_any(skb);
		return;
	}

	ba = (tid < SFA28_NUM_QOS_TIDS) ? ssta->rx_ba[tid] : NULL;
	if (!ba) {
		bool ok = true;

		if (tid < SFA28_NUM_QOS_TIDS) {
			u8 bit = BIT(tid);
			bool same_amsdu = is_amsdu_sub &&
					  (ssta->rx_amsdu_active & bit) &&
					  ssta->rx_last_sn[tid] == sn;

			if (!same_amsdu && retry &&
			    (ssta->rx_last_sn_valid & bit) &&
			    ssta->rx_last_sn[tid] == sn) {
				ok = false;
				if (is_amsdu_sub)
					ssta->rx_amsdu_pn_ok &= ~bit;
			} else if (has_pn) {
				if (!same_amsdu) {
					ok = sfa28_rx_ccmp_pn_accept_locked(
						ssta, tid, pn);
					if (is_amsdu_sub) {
						if (ok)
							ssta->rx_amsdu_pn_ok |= bit;
						else
							ssta->rx_amsdu_pn_ok &= ~bit;
					}
				} else {
					ok = !!(ssta->rx_amsdu_pn_ok & bit);
				}
			}
			if (ok && !same_amsdu) {
				ssta->rx_last_sn[tid] = sn;
				ssta->rx_last_sn_valid |= bit;
			}
			if (is_amsdu_sub && !is_amsdu_last && ok)
				ssta->rx_amsdu_active |= bit;
			else if (!is_amsdu_sub || is_amsdu_last)
				ssta->rx_amsdu_active &= ~bit;
		}
		spin_unlock(&rx->ba_lock);
		if (likely(ok))
			ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
		else
			dev_kfree_skb_any(skb);
		return;
	}

	sfa28_rx_ba_reorder_locked(sdev, pubsta, ssta, ba, skb, tid, sn,
				   is_amsdu_sub, is_amsdu_last, has_pn, pn,
				   rx_list);
	spin_unlock(&rx->ba_lock);
}

static bool sfa28_rx_raw_extract_ccmp_pn(struct sk_buff *skb,
					 const struct sfa28_sta *ssta,
					 u64 *pn_out)
{
	struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	const struct ieee80211_hdr *hdr;
	const u8 *iv;
	unsigned int hdrlen;

	if (!(st->flag & RX_FLAG_DECRYPTED) ||
	    skb_headlen(skb) < IEEE80211_QOS_CTL_LEN + 24 + 8)
		return false;

	hdr = (const struct ieee80211_hdr *)skb->data;
	if (!ieee80211_has_protected(hdr->frame_control) ||
	    ieee80211_has_morefrags(hdr->frame_control) ||
	    (le16_to_cpu(hdr->seq_ctrl) & 0x000FU) != 0)
		return false;

	hdrlen = ieee80211_hdrlen(hdr->frame_control);
	if (skb_headlen(skb) < hdrlen + 8)
		return false;

	iv = skb->data + hdrlen;
	if (!(iv[3] & 0x20U) || ((iv[3] >> 6) & 3U) != ssta->ptk_keyidx)
		return false;

	*pn_out = (u64)iv[0] | ((u64)iv[1] << 8) | ((u64)iv[4] << 16) |
		  ((u64)iv[5] << 24) | ((u64)iv[6] << 32) | ((u64)iv[7] << 40);
	return true;
}

static void sfa28_rx_deliver_skb(struct sfa28_dev *sdev, struct sk_buff *skb,
				 u8 sta_idx, u16 rx_flags,
				 struct list_head *rx_list,
				 struct sfa28_rx_airtime *batch)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct ieee80211_sta *pubsta = NULL;
	bool delivered = false;

	rx->host_rx_packets++;
	rx->host_rx_bytes += skb->len;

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
	/*
	 * Control frames (such as PS-Poll under AP_LINK_PS) may arrive without
	 * a hardware sta_idx match; fall back to matching TA against active
	 * peers so sleeping legacy STAs always receive buffered frames.
	 */
	if (unlikely(!pubsta && READ_ONCE(sdev->ap_vif_count) &&
		     !READ_ONCE(sdev->mon_count) &&
		     skb_headlen(skb) >= sizeof(struct ieee80211_pspoll))) {
		const struct ieee80211_pspoll *psp =
			(const struct ieee80211_pspoll *)skb->data;

		if (ieee80211_is_pspoll(psp->frame_control)) {
			u32 i;

			for (i = 0; i < SFA28_MAX_PEERS; i++) {
				struct ieee80211_sta *cand =
					rcu_dereference(sdev->peers[i]);

				if (cand && ether_addr_equal(cand->addr, psp->ta) &&
				    sfa28_rx_ap_peer(sdev, (void *)cand->drv_priv,
						     psp->bssid)) {
					pubsta = cand;
					break;
				}
			}
		}
	}
	if (pubsta) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)pubsta->drv_priv;

		rx->host_rx_sta_matched++;
		if (skb_headlen(skb) >= sizeof(__le16)) {
			const struct ieee80211_hdr *hdr =
				(const struct ieee80211_hdr *)skb->data;
			__le16 fc = hdr->frame_control;
			u8 rx_tid;

			if (ieee80211_is_data(fc) && ieee80211_has_a4(fc))
				rx->host_rx_raw_4addr++;

			if ((ieee80211_is_data_qos(fc) ||
			     ieee80211_is_qos_nullfunc(fc)) &&
			    skb_headlen(skb) >= ieee80211_hdrlen(fc))
				rx_tid = ieee80211_get_tid(
					(struct ieee80211_hdr *)hdr) & 0x07U;
			else if (ieee80211_is_mgmt(fc) || ieee80211_is_ctl(fc))
				rx_tid = 6;
			else
				rx_tid = 0;

			sfa28_rx_account_airtime(sdev, pubsta, ssta, skb,
						 rx_tid, false, false, batch);

			if (READ_ONCE(ssta->assoc) &&
			    !(rx_flags & (SFA28_RX_FLAG_FCS_ERR |
					  SFA28_RX_FLAG_PHY_ERR)) &&
			    sfa28_rx_ap_peer(sdev, ssta, NULL)) {
				if (unlikely(ieee80211_is_pspoll(fc))) {
					atomic_inc(&sdev->tx.ps_poll_rx);
					if (!READ_ONCE(ssta->ps_sleeping))
						sfa28_tx_ps_sleep_enter(sdev, pubsta);
					ieee80211_sta_pspoll(pubsta);
					dev_kfree_skb_any(skb);
					return;
				}
				if (!ieee80211_has_morefrags(fc) &&
				    !is_multicast_ether_addr(hdr->addr1) &&
				    (ieee80211_is_data(fc) ||
				     (ieee80211_is_mgmt(fc) &&
				      !ieee80211_is_probe_req(fc)))) {
					bool pm = ieee80211_has_pm(fc);
					bool was_sleeping =
						READ_ONCE(ssta->ps_sleeping);

					if (unlikely(pm != was_sleeping)) {
						if (pm)
							sfa28_tx_ps_sleep_enter(
								sdev, pubsta);
						else
							sfa28_tx_ps_sleep_exit(
								sdev, pubsta);
					} else if (unlikely(was_sleeping && pm &&
							    (ieee80211_is_data_qos(fc) ||
							     ieee80211_is_qos_nullfunc(fc)) &&
							    skb_headlen(skb) >= ieee80211_hdrlen(fc))) {
						static const u8 tid_to_uapsd_ac[8] = {
							IEEE80211_WMM_IE_STA_QOSINFO_AC_BE,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_BK,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_BK,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_BE,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_VI,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_VI,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_VO,
							IEEE80211_WMM_IE_STA_QOSINFO_AC_VO,
						};
						u8 trig_tid = ieee80211_get_tid(
							(struct ieee80211_hdr *)hdr);

						if (pubsta->uapsd_queues &
						    tid_to_uapsd_ac[trig_tid & 0x07U])
							atomic_inc(&sdev->tx.uapsd_trigger_rx);
						ieee80211_sta_uapsd_trigger(
							pubsta, trig_tid);
					}
				}
			}

			/*
			 * Unify raw 802.11 QoS-Data fallbacks (e.g. EAPOL, PM=1,
			 * non-RFC1042) with both the host RX BA window and the
			 * single per-(sta, tid) CCMP PN replay baseline.
			 */
			if (ieee80211_is_data_qos(fc) &&
			    !ieee80211_is_qos_nullfunc(fc) &&
			    skb_headlen(skb) >= ieee80211_hdrlen(fc) &&
			    !is_multicast_ether_addr(hdr->addr1)) {
				u8 tid = ieee80211_get_tid((struct ieee80211_hdr *)hdr);
				u16 seq_ctrl = le16_to_cpu(hdr->seq_ctrl);
				u16 sn = seq_ctrl >> 4;
				bool is_frag = ieee80211_has_morefrags(fc) ||
					       (seq_ctrl & 0x000FU) != 0;
				struct ieee80211_vif *mesh_vif =
					sfa28_rx_mesh_vif(sdev, ssta);
				bool fast_dup_ok = !is_frag &&
					(!mesh_vif ||
					 sfa28_rx_mesh_raw_fast_eligible(
						 mesh_vif, skb, hdr));
				u64 pn = 0;
				bool has_pn = sfa28_rx_raw_extract_ccmp_pn(
					skb, ssta, &pn);
				u8 key_gen = (u8)((rx_flags & SFA28_RX_FLAG_KEY_GEN_MASK) >>
						  SFA28_RX_FLAG_KEY_GEN_SHIFT);

				if (tid < SFA28_NUM_QOS_TIDS) {
					spin_lock(&rx->ba_lock);
					if (has_pn) {
						if (unlikely(!sfa28_rx_sync_key_gen_locked(
								rx, ssta, key_gen))) {
							spin_unlock(&rx->ba_lock);
							dev_kfree_skb_any(skb);
							return;
						}
						/* Keep IV intact for mac80211 to strip. */
						IEEE80211_SKB_RXCB(skb)->flag |=
							RX_FLAG_PN_VALIDATED;
					}
					if (ssta->rx_ba[tid]) {
						if (fast_dup_ok)
							IEEE80211_SKB_RXCB(skb)->flag |=
								RX_FLAG_DUP_VALIDATED;
						sfa28_rx_ba_reorder_locked(
							sdev, pubsta, ssta,
							ssta->rx_ba[tid], skb,
							tid, sn, false, false,
							has_pn, pn, rx_list);
						delivered = true;
					} else {
						u8 bit = BIT(tid);
						bool drop = false;

						if (!is_frag &&
						    ieee80211_has_retry(fc) &&
						    (ssta->rx_last_sn_valid & bit) &&
						    ssta->rx_last_sn[tid] == sn) {
							drop = true;
						} else if (has_pn &&
							   !sfa28_rx_ccmp_pn_accept_locked(
								   ssta, tid, pn)) {
							drop = true;
						}
						if (drop) {
							dev_kfree_skb_any(skb);
							delivered = true;
						} else if (!is_frag) {
							ssta->rx_last_sn[tid] = sn;
							ssta->rx_last_sn_valid |= bit;
							ssta->rx_amsdu_active &= ~bit;
							if (fast_dup_ok)
								IEEE80211_SKB_RXCB(skb)->flag |=
									RX_FLAG_DUP_VALIDATED;
						}
					}
					spin_unlock(&rx->ba_lock);
				}
			} else if (skb_headlen(skb) >= sizeof(struct ieee80211_bar) &&
				   ieee80211_is_back_req(fc)) {
				const struct ieee80211_bar *bar =
					(const struct ieee80211_bar *)skb->data;
				u16 ctrl = le16_to_cpu(bar->control);
				u8 tid = (u8)((ctrl & IEEE80211_BAR_CTRL_TID_INFO_MASK) >>
					      IEEE80211_BAR_CTRL_TID_INFO_SHIFT);
				u16 ssn = le16_to_cpu(bar->start_seq_num) >> 4;

				if (tid < SFA28_NUM_QOS_TIDS) {
					spin_lock(&rx->ba_lock);
					if (ssta->rx_ba[tid])
						sfa28_rx_ba_advance_to_locked(
							sdev, pubsta,
							ssta->rx_ba[tid], tid,
							ssn, rx_list);
					spin_unlock(&rx->ba_lock);
				}
			}
		}
	}
	if (!delivered)
		ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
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

static int sfa28_rx_reap(struct sfa28_dev *sdev, int budget)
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

static void sfa28_rx_prepare(struct sfa28_dev *sdev,
			     const struct sfa28_rx_completion *done, bool cont)
{
	const struct sfa28_rx_slot *buf = &done->buf;
	u32 len = done->len_flags & SFA28_RX_RING_LEN_MASK;
	void *va;

	if (unlikely(!buf->page || !len ||
		     len > (cont ? sdev->rx.cont_cap : sdev->rx.payload_cap) ||
		     (done->len_flags & SFA28_RX_RING_FLAG_TRUNCATED)))
		return;

	/* Continuations start at offset zero without an RX descriptor. */
	if (!cont)
		len += SFA28_RX_HEADROOM;
	dma_sync_single_for_cpu(sdev->dev, buf->dma, len, DMA_FROM_DEVICE);
	va = page_address(buf->page) + buf->offset;
	prefetch(va);
	if (!cont)
		net_prefetch(va + SFA28_RX_HEADROOM - ETH_HLEN);
}

static void sfa28_rx_process_batch(struct sfa28_dev *sdev, int n,
				   struct list_head *rx_list,
				   struct sfa28_rx_airtime *batch)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	int i;

	sfa28_rx_prepare(sdev, rx->reap_buf, rx->frag_skb || rx->frag_drop);
	for (i = 0; i < n; i++) {
		const struct sfa28_rx_completion *done = &rx->reap_buf[i];
		const struct sfa28_rx_slot *slot = &done->buf;
		struct page *page = slot->page;
		u16 seg_len = done->len_flags & SFA28_RX_RING_LEN_MASK;
		bool more = done->len_flags & SFA28_RX_RING_FLAG_MORE;
		bool trunc = done->len_flags & SFA28_RX_RING_FLAG_TRUNCATED;

		if (i + 1 < n)
			sfa28_rx_prepare(sdev, done + 1, more);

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
				skb_add_rx_frag(rx->frag_skb,
						skb_shinfo(rx->frag_skb)->nr_frags,
						page, slot->offset, seg_len,
						SFA28_RX_BUF_SIZE);
				if (!more) {
					struct sk_buff *skb = rx->frag_skb;
					u8 sta_idx = rx->frag_sta_idx;
					u16 rx_flags = rx->frag_rx_flags;

					rx->frag_skb = NULL;
					rx->host_rx_multi_frag++;
					sfa28_rx_deliver_skb(sdev, skb, sta_idx,
							     rx_flags, rx_list, batch);
				}
			}
		} else if (unlikely(seg_len == 0 || seg_len > rx->payload_cap ||
				    trunc)) {
			rx->host_rx_drops_trunc++;
			page_pool_recycle_direct(rx->pool, page);
			rx->frag_drop = more;
		} else {
			const struct sfa28_rx_done_desc *desc;
			struct sk_buff *skb;
			void *va = page_address(page) + slot->offset;
			bool is_decap;

			/* The descriptor stays in skb headroom until delivery. */
			desc = va;
			is_decap = !!(le16_to_cpu(desc->rx_flags) &
				      SFA28_RX_FLAG_DECAP_8023);

			skb = napi_build_skb(va, SFA28_RX_BUF_SIZE);
			if (unlikely(!skb)) {
				rx->host_rx_drops_alloc++;
				page_pool_recycle_direct(rx->pool, page);
				rx->frag_drop = more;
			} else {
				skb_mark_for_recycle(skb);
				if (is_decap && !more) {
					skb_reserve(skb, SFA28_RX_HEADROOM - ETH_HLEN);
					skb_put(skb, ETH_HLEN + seg_len);
					sfa28_fill_rx_status(sdev,
							     IEEE80211_SKB_RXCB(skb),
							     desc);
					sfa28_rx_deliver_decap(sdev, skb, desc,
							       rx_list, batch);
				} else {
					skb_reserve(skb, SFA28_RX_HEADROOM);
					skb_put(skb, seg_len);
					sfa28_fill_rx_status(sdev,
							     IEEE80211_SKB_RXCB(skb),
							     desc);
					if (more) {
						rx->frag_skb = skb;
						rx->frag_sta_idx = desc->sta_idx;
						rx->frag_rx_flags =
							le16_to_cpu(desc->rx_flags);
					} else {
						sfa28_rx_deliver_skb(
							sdev, skb, desc->sta_idx,
							le16_to_cpu(desc->rx_flags),
							rx_list, batch);
					}
				}
			}
		}
	}
}

static int sfa28_rx_napi_poll(struct napi_struct *napi, int budget)
{
	struct sfa28_rx_ring *rx = container_of(napi, struct sfa28_rx_ring, napi);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);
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
				rx->prof_napi_resched_race++;
				sfa28_ipc_data_irq_disable(sdev, irq_mask);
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
