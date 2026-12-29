// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Station lifetime, capabilities and receive offload.
 */

#include <linux/etherdevice.h>
#include <linux/seq_file.h>

#include "sfa28_mac.h"

void sfa28_sta_init(struct sfa28_dev *sdev)
{
	u32 i;

	for (i = 0; i < SFA28_MAX_PEERS; i++)
		RCU_INIT_POINTER(sdev->peers[i], NULL);
}

/* Stop and recovery discard the host mirror without per-peer RPCs. */
void sfa28_sta_reset_peers_locked(struct sfa28_dev *sdev)
{
	u32 i;

	lockdep_assert_held(&sdev->mac_lock);
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *sta;
		int k;

		sta = rcu_dereference_protected(sdev->peers[i],
						lockdep_is_held(&sdev->mac_lock));
		if (sta) {
			struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

			WRITE_ONCE(ssta->ptk_conf, NULL);
			ssta->ptk_hw_loaded = false;
			for (k = 0; k < ARRAY_SIZE(ssta->mgtk_conf); k++)
				WRITE_ONCE(ssta->mgtk_conf[k], NULL);
		}
		rcu_assign_pointer(sdev->peers[i], NULL);
	}
}

static void sfa28_fill_peer_caps(const struct ieee80211_sta *sta,
				 enum ieee80211_sta_state state,
				 u16 *flags_out, u32 *max_ampdu_out,
				 u8 *spacing_out, u8 *max_bw_out,
				 u8 *rx_nss_out)
{
	const struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	const struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;
	u16 flags = 0;
	u32 max_ampdu = 0;
	u8 spacing = 0;
	u8 max_bw = SFA28_BW_20;
	u8 rx_nss = clamp_t(u8, sta->deflink.rx_nss, 1U, 2U);

	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

	if (sta->wme)
		flags |= SFA28_PEER_FLAG_QOS;
	if (sta->mfp)
		flags |= SFA28_PEER_FLAG_MFP;
	if (state >= IEEE80211_STA_ASSOC)
		flags |= SFA28_PEER_FLAG_ASSOC;
	if (state >= IEEE80211_STA_AUTHORIZED)
		flags |= SFA28_PEER_FLAG_AUTHORIZED;
	if (ssta->use_4addr)
		flags |= SFA28_PEER_FLAG_4ADDR;
	if (ssta->decap_offload)
		flags |= SFA28_PEER_FLAG_DECAP_OFFLOAD;

	if (ht->ht_supported) {
		flags |= SFA28_PEER_FLAG_HT;
		max_ampdu = (1U << (13U + (ht->ampdu_factor & 0x3U))) - 1U;
		spacing = ht->ampdu_density & 0x7U;
	}
	if (vht->vht_supported) {
		u32 vht_exp =
			(vht->cap &
			 IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK) >>
			IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT;
		u32 vht_max = (1U << (13U + min_t(u32, vht_exp, 7U))) - 1U;

		flags |= SFA28_PEER_FLAG_VHT;
		if (vht_max > max_ampdu)
			max_ampdu = vht_max;
	}

	switch (sta->deflink.bandwidth) {
	case IEEE80211_STA_RX_BW_80:
	case IEEE80211_STA_RX_BW_160:
		max_bw = SFA28_BW_80;
		break;
	case IEEE80211_STA_RX_BW_40:
		max_bw = SFA28_BW_40;
		break;
	default:
		max_bw = SFA28_BW_20;
		break;
	}

	*flags_out = flags;
	*max_ampdu_out = max_ampdu;
	*spacing_out = spacing;
	*max_bw_out = max_bw;
	*rx_nss_out = rx_nss;
}

void sfa28_ops_sta_pre_rcu_remove(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_sta *sta)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);

	if (sta_idx < SFA28_MAX_PEERS &&
	    rcu_access_pointer(sdev->peers[sta_idx]) == sta)
		rcu_assign_pointer(sdev->peers[sta_idx], NULL);
}

static int sfa28_sta_add_locked(struct sfa28_dev *sdev,
				struct ieee80211_vif *vif,
				struct ieee80211_sta *sta,
				enum ieee80211_sta_state new_state)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	struct sfa28_sta_add_req req;
	u16 pflags;
	u32 max_ampdu;
	u8 spacing, max_bw, rx_nss;
	u8 sta_idx = SFA28_STA_IDX_NONE;
	u8 hw_slot = SFA28_KEY_IDX_NONE;
	int ret;

	sfa28_tx_reset_sta_txqs(sdev, sta);
	sfa28_rx_ba_stop_sta(sdev, sta);
	WRITE_ONCE(ssta->sta_idx, SFA28_STA_IDX_NONE);
	WRITE_ONCE(ssta->vif_idx, SFA28_VIF_IDX_NONE);
	ssta->ptk_keyidx = 0;
	ssta->rx_key_gen = 0;
	ssta->rx_ccmp_pn_valid = 0;
	ssta->rx_amsdu_active = 0;
	ssta->rx_amsdu_pn_ok = 0;
	ssta->rx_last_sn_valid = 0;
	WRITE_ONCE(ssta->assoc, false);
	/* mac80211 replays sta_state on restart without replaying the
	 * four-address and decap callbacks. New STA private data is zeroed.
	 */
	WRITE_ONCE(ssta->ps_sleeping, false);
	atomic_set(&ssta->ps_blocked, 0);
	atomic_set(&ssta->tx_in_flight, 0);
	ssta->ptk_hw_loaded = false;
	WRITE_ONCE(ssta->ptk_conf, NULL);

	if (!sdev->phy_ready || READ_ONCE(sdev->crashed))
		return -EIO;
	if (!sfa28_vif_active(sdev, vif))
		return -EINVAL;

	sfa28_fill_peer_caps(sta, new_state, &pflags, &max_ampdu,
			     &spacing, &max_bw, &rx_nss);
	memset(&req, 0, sizeof(req));
	WRITE_ONCE(ssta->vif_idx, svif->vif_idx);
	req.vif_idx = svif->vif_idx;
	req.min_mpdu_spacing = spacing;
	req.max_bw = max_bw;
	req.rx_nss = rx_nss;
	ether_addr_copy(req.mac_addr, sta->addr);
	req.aid = cpu_to_le16(sta->aid);
	req.flags = cpu_to_le16(pflags);
	req.max_ampdu_len = cpu_to_le32(max_ampdu);

	ret = sfa28_fw_sta_add(sdev, &req, &sta_idx, &hw_slot);
	if (ret) {
		dev_err(sdev->dev, "%s: STA_ADD failed for %pM: %d\n",
			sdev->cfg->name, sta->addr, ret);
		return ret;
	}

	ssta->ba_rx_start = 0;
	ssta->ba_tx_operational = 0;
	ssta->ptk_rekeys = 0;
	WRITE_ONCE(ssta->sta_gen, ++sdev->next_sta_gen);
	smp_wmb();
	WRITE_ONCE(ssta->sta_idx, sta_idx);
	rcu_assign_pointer(sdev->peers[sta_idx], sta);
	dev_dbg(sdev->dev, "%s: STA %pM added (sta_idx=%u hw_slot=%u)\n",
		sdev->cfg->name, sta->addr, sta_idx, hw_slot);
	return 0;
}

static int sfa28_sta_update_locked(struct sfa28_dev *sdev,
				   struct ieee80211_sta *sta,
				   enum ieee80211_sta_state state,
				   u32 changed_mask, bool zero_aid)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);
	struct sfa28_sta_update_req req;
	u16 pflags;
	u32 max_ampdu;
	u8 spacing, max_bw, rx_nss;

	if (sta_idx >= SFA28_MAX_PEERS || !sdev->phy_ready ||
	    READ_ONCE(sdev->crashed))
		return 0;

	sfa28_fill_peer_caps(sta, state, &pflags, &max_ampdu,
			     &spacing, &max_bw, &rx_nss);
	memset(&req, 0, sizeof(req));
	req.sta_idx = sta_idx;
	req.changed_mask = cpu_to_le32(changed_mask);
	req.flags = cpu_to_le16(pflags);
	if (changed_mask & SFA28_STA_CHG_AID)
		req.aid = zero_aid ? 0 : cpu_to_le16(sta->aid);
	if (changed_mask & SFA28_STA_CHG_AMPDU) {
		req.max_ampdu_len = cpu_to_le32(max_ampdu);
		req.min_mpdu_spacing = spacing;
	}
	if (changed_mask & SFA28_STA_CHG_PHY) {
		req.max_bw = max_bw;
		req.rx_nss = rx_nss;
	}
	return sfa28_fw_sta_update(sdev, &req);
}

static bool sfa28_sta_remove_locked(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);
	bool cleared_late = false;

	if (sta_idx >= SFA28_MAX_PEERS)
		return false;

	sfa28_tx_ps_sta_cleanup(sdev, sta);
	if (rcu_access_pointer(sdev->peers[sta_idx]) == sta) {
		rcu_assign_pointer(sdev->peers[sta_idx], NULL);
		cleared_late = true;
	}
	if (sdev->phy_ready && READ_ONCE(sdev->dsp_running) &&
	    !READ_ONCE(sdev->crashed)) {
		int dret = sfa28_tx_drain_sta(sdev, ssta, -1);

		if (!dret)
			dret = sfa28_fw_sta_del(sdev, sta_idx, ssta->vif_idx,
						 NULL);
		if (dret && dret != -ENOENT)
			sfa28_tx_retire_failed(sdev, dret);
		dev_dbg(sdev->dev,
			"%s: STA %pM removed (sta_idx=%u ret=%d)\n",
			sdev->cfg->name, sta->addr, sta_idx, dret);
	}
	sfa28_tx_reset_sta_txqs(sdev, sta);
	sfa28_rx_ba_stop_sta(sdev, sta);
	WRITE_ONCE(ssta->sta_idx, SFA28_STA_IDX_NONE);
	WRITE_ONCE(ssta->vif_idx, SFA28_VIF_IDX_NONE);
	WRITE_ONCE(ssta->assoc, false);
	WRITE_ONCE(ssta->ps_sleeping, false);
	ssta->decap_offload = false;
	WRITE_ONCE(ssta->use_4addr, false);
	ssta->ptk_hw_loaded = false;
	WRITE_ONCE(ssta->ptk_conf, NULL);
	memset(ssta->mgtk_conf, 0, sizeof(ssta->mgtk_conf));
	return cleared_late;
}

void sfa28_sta_clear_vif_locked(struct sfa28_dev *sdev, u8 vif_idx)
{
	u32 i;

	lockdep_assert_held(&sdev->mac_lock);
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *sta;
		struct sfa28_sta *ssta;

		sta = rcu_dereference_protected(sdev->peers[i],
						lockdep_is_held(&sdev->mac_lock));
		if (!sta)
			continue;
		ssta = (struct sfa28_sta *)sta->drv_priv;
		if (ssta->vif_idx != vif_idx)
			continue;
		if (ssta->assoc && sdev->assoc_sta_count)
			sdev->assoc_sta_count--;
		sfa28_sta_remove_locked(sdev, sta);
	}
}

int sfa28_ops_sta_state(struct ieee80211_hw *hw,
			struct ieee80211_vif *vif,
			struct ieee80211_sta *sta,
			enum ieee80211_sta_state old_state,
			enum ieee80211_sta_state new_state)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	int ret;

	mutex_lock(&sdev->mac_lock);

	ssta->state = new_state;
	if (old_state == IEEE80211_STA_NOTEXIST &&
	    new_state == IEEE80211_STA_NONE) {
		ret = sfa28_sta_add_locked(sdev, vif, sta, new_state);
		mutex_unlock(&sdev->mac_lock);
		return ret;
	}

	if (old_state < IEEE80211_STA_ASSOC && new_state >= IEEE80211_STA_ASSOC) {
		ret = sfa28_sta_update_locked(sdev, sta, new_state,
					      SFA28_STA_CHG_FLAGS |
					      SFA28_STA_CHG_AID |
					      SFA28_STA_CHG_AMPDU |
					      SFA28_STA_CHG_PHY,
					      false);
		if (ret)
			dev_warn(sdev->dev,
				 "%s: STA_UPDATE(assoc) failed for %pM (sta_idx=%u): %d\n",
				 sdev->cfg->name, sta->addr,
				 READ_ONCE(ssta->sta_idx), ret);
		WRITE_ONCE(ssta->assoc, true);
		sdev->assoc_sta_count++;
		dev_dbg(sdev->dev,
			"%s: STA %pM associated (sta_idx=%u aid=%u total=%u)\n",
			sdev->cfg->name, sta->addr, READ_ONCE(ssta->sta_idx),
			sta->aid, sdev->assoc_sta_count);
	} else if (old_state >= IEEE80211_STA_ASSOC &&
		   new_state < IEEE80211_STA_ASSOC) {
		WRITE_ONCE(ssta->assoc, false);
		sfa28_tx_ps_sta_cleanup(sdev, sta);
		WRITE_ONCE(ssta->use_4addr, false);
		if (vif->type == NL80211_IFTYPE_MESH_POINT)
			ssta->decap_offload = false;
		sfa28_sec_flush_deferred_ptk_locked(sdev, sta);
		sfa28_sta_update_locked(sdev, sta, new_state,
					SFA28_STA_CHG_FLAGS | SFA28_STA_CHG_AID,
					true);
		if (sdev->assoc_sta_count > 0)
			sdev->assoc_sta_count--;
		dev_dbg(sdev->dev,
			"%s: STA %pM disassociated (sta_idx=%u total=%u)\n",
			sdev->cfg->name, sta->addr, READ_ONCE(ssta->sta_idx),
			sdev->assoc_sta_count);
	} else if ((old_state == IEEE80211_STA_ASSOC &&
		    new_state == IEEE80211_STA_AUTHORIZED) ||
		   (old_state == IEEE80211_STA_AUTHORIZED &&
		    new_state == IEEE80211_STA_ASSOC)) {
		/*
		 * mac80211 does not invoke .sta_set_decap_offload() for
		 * MESH_POINT, yet ieee80211_check_fast_rx() populates
		 * sta->fast_rx once a mesh peer is AUTHORIZED with either open
		 * security or a HW-uploaded CCMP PTK. Enable firmware 802.3
		 * mesh decap directly here so locally destined mesh frames
		 * bypass CPU decapsulation via __ieee80211_rx_handle_8023().
		 */
		if (vif->type == NL80211_IFTYPE_MESH_POINT)
			ssta->decap_offload =
				(new_state == IEEE80211_STA_AUTHORIZED);
		sfa28_sta_update_locked(sdev, sta, new_state,
					SFA28_STA_CHG_FLAGS, false);
	}

	if (new_state == IEEE80211_STA_NOTEXIST) {
		bool cleared_late = sfa28_sta_remove_locked(sdev, sta);

		mutex_unlock(&sdev->mac_lock);
		if (cleared_late)
			synchronize_rcu();
		return 0;
	}

	mutex_unlock(&sdev->mac_lock);
	return 0;
}

static void sfa28_update_rx_flags_locked(struct sfa28_dev *sdev,
					 struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	int ret;

	ret = sfa28_sta_update_locked(sdev, sta, ssta->state,
				      SFA28_STA_CHG_FLAGS, false);
	if (ret)
		dev_warn(sdev->dev, "%s: RX flags update for %pM failed: %d\n",
			 sdev->cfg->name, sta->addr, ret);
}

void sfa28_ops_sta_set_4addr(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta, bool enabled)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

	mutex_lock(&sdev->mac_lock);
	WRITE_ONCE(ssta->use_4addr, enabled);
	sfa28_update_rx_flags_locked(sdev, sta);
	mutex_unlock(&sdev->mac_lock);
}

void sfa28_ops_sta_set_decap_offload(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_sta *sta,
				     bool enabled)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

	mutex_lock(&sdev->mac_lock);
	ssta->decap_offload = enabled;
	sfa28_update_rx_flags_locked(sdev, sta);
	mutex_unlock(&sdev->mac_lock);
}

void sfa28_sta_dump_peers(struct sfa28_dev *sdev, struct seq_file *s)
{
	struct sfa28_get_peer_summary_resp sum;
	struct sfa28_get_peer_info_resp p;
	u64 mask;
	u32 i;
	int ret;

	mutex_lock(&sdev->mac_lock);
	if (!sdev->phy_ready || !READ_ONCE(sdev->dsp_running) ||
	    READ_ONCE(sdev->crashed)) {
		mutex_unlock(&sdev->mac_lock);
		seq_printf(s, "band=%s active_peers=0 max_peers=%u host_rx_sta_matched=%llu\n",
			   sdev->cfg->name, SFA28_MAX_PEERS,
			   sdev->rx.host_rx_sta_matched);
		return;
	}

	ret = sfa28_fw_get_peer_summary(sdev, &sum);
	if (ret) {
		mutex_unlock(&sdev->mac_lock);
		seq_printf(s, "band=%s err=%d\n", sdev->cfg->name, ret);
		return;
	}

	seq_printf(s, "band=%s active_peers=%u max_peers=%u host_rx_sta_matched=%llu\n",
		   sdev->cfg->name, sum.active_peers, sum.max_peers,
		   sdev->rx.host_rx_sta_matched);

	mask = ((u64)le32_to_cpu(sum.active_mask_hi) << 32) |
	       le32_to_cpu(sum.active_mask_lo);
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *sta;
		struct sfa28_sta *ssta;
		const char *ptk_name;
		u32 tid;
		bool first_tid = true;

		if (!(mask & BIT_ULL(i)))
			continue;
		if (sfa28_fw_get_peer_info(sdev, (u8)i, &p) != 0)
			continue;

		ptk_name = (p.ptk_cipher == SFA28_KEY_CIPHER_CCMP_128) ?
			   "CCMP" : "NONE";
		seq_printf(s,
			   "sta_idx=%u hw_slot=%u vif=%u mac=%pM aid=%u flags=0x%04x ptk=%s(id=%u,spp=%u) ampdu_max=%u spacing=%u bw=%u nss=%u tx=%u rx=%u qos_sn=",
			   p.sta_idx, p.hw_key_idx, p.vif_idx, p.mac_addr,
			   le16_to_cpu(p.aid), le16_to_cpu(p.flags),
			   ptk_name, p.ptk_key_id, p.ptk_spp,
			   le32_to_cpu(p.max_ampdu_len), p.min_mpdu_spacing,
			   p.max_bw, p.rx_nss,
			   le32_to_cpu(p.tx_frames), le32_to_cpu(p.rx_frames));
		if (p.tx_qos_seq_init == 0) {
			seq_puts(s, "none");
		} else {
			for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
				if (!(p.tx_qos_seq_init & BIT(tid)))
					continue;
				seq_printf(s, "%s%u:%u",
					   first_tid ? "" : ",", tid,
					   le16_to_cpu(p.tx_qos_seq[tid]));
				first_tid = false;
			}
		}
		sta = rcu_dereference_protected(sdev->peers[i],
						lockdep_is_held(&sdev->mac_lock));
		if (sta) {
			ssta = (struct sfa28_sta *)sta->drv_priv;
			seq_printf(s, " sta_gen=%u ba_rx_start=%u ba_tx_operational=%u ptk_rekeys=%u",
				   ssta->sta_gen, ssta->ba_rx_start,
				   ssta->ba_tx_operational, ssta->ptk_rekeys);
		}
		seq_putc(s, '\n');
	}
	mutex_unlock(&sdev->mac_lock);
}
