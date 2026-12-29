// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * RX status, frame assembly and delivery to mac80211.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>
#include <net/page_pool/helpers.h>

#include "sfa28_rx.h"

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

void sfa28_rx_flush_airtime(struct sfa28_rx_airtime *batch)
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

void sfa28_rx_process_batch(struct sfa28_dev *sdev, int n,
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
