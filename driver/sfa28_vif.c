// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * VIF roles, receive filters and BSS configuration.
 */

#include <linux/etherdevice.h>

#include "sfa28_mac.h"

static u32 sfa28_compute_rx_filter(struct sfa28_dev *sdev)
{
	u32 filter;

	if (!sdev->vif_active_mask) {
		filter = SFA28_RX_FILTER_MONITOR |
			 SFA28_RX_FILTER_ACCEPT_CONTROL |
			 SFA28_RX_FILTER_ACCEPT_OTHER_BSS;
		if (sdev->fif_flags & (FIF_FCSFAIL | FIF_PLCPFAIL))
			filter |= SFA28_RX_FILTER_ACCEPT_FCS_ERR;
		return filter;
	}

	filter = 0;
	if (sdev->ap_vif_count)
		/*
		 * Accept wildcard-BSSID Probe Requests (BSSID=ff:ff:ff:ff:ff:ff)
		 * while keeping ACCEPT_ALL_BEACON clear unless promiscuous.
		 */
		filter |= SFA28_RX_FILTER_ACCEPT_PS_POLL |
			  SFA28_RX_FILTER_ACCEPT_PROBE_REQ |
			  SFA28_RX_FILTER_ACCEPT_OTHER_BSS;
	if (sdev->mesh_vif_count)
		filter |= SFA28_RX_FILTER_ACCEPT_PROBE_REQ |
			  SFA28_RX_FILTER_ACCEPT_OTHER_BSS |
			  SFA28_RX_FILTER_ACCEPT_ALL_BEACON;
	if (hweight8(sdev->vif_active_mask) > 1)
		filter |= SFA28_RX_FILTER_ACCEPT_OTHER_BSS;
	if (sdev->fif_flags & FIF_PSPOLL)
		filter |= SFA28_RX_FILTER_ACCEPT_PS_POLL;
	if (sdev->mon_count > 0)
		filter |= SFA28_RX_FILTER_ACCEPT_UNICAST;
	if (sdev->mon_count > 0 ||
	    (sdev->fif_flags & (FIF_OTHER_BSS | FIF_BCN_PRBRESP_PROMISC)))
		filter |= SFA28_RX_FILTER_ACCEPT_OTHER_BSS |
			  SFA28_RX_FILTER_ACCEPT_ALL_BEACON;
	if (sdev->mon_count > 0 || (sdev->fif_flags & FIF_PROBE_REQ))
		filter |= SFA28_RX_FILTER_ACCEPT_PROBE_REQ;
	if (sdev->mon_count > 0 || (sdev->fif_flags & FIF_CONTROL))
		filter |= SFA28_RX_FILTER_ACCEPT_CONTROL;
	if (sdev->fif_flags & (FIF_FCSFAIL | FIF_PLCPFAIL))
		filter |= SFA28_RX_FILTER_ACCEPT_FCS_ERR;
	return filter;
}

static int sfa28_apply_rx_filter_locked(struct sfa28_dev *sdev)
{
	u32 filter = sfa28_compute_rx_filter(sdev);

	sdev->cur_filter_flags = filter;
	if (sdev->phy_ready && READ_ONCE(sdev->rx.running) &&
	    !READ_ONCE(sdev->crashed))
		return sfa28_fw_set_rx_config(sdev, true, filter);
	return 0;
}

static inline bool sfa28_role_is_data(u8 role)
{
	return role == SFA28_VIF_ROLE_AP || role == SFA28_VIF_ROLE_STA ||
	       role == SFA28_VIF_ROLE_MESH;
}

static u8 sfa28_iftype_to_role(enum nl80211_iftype type)
{
	switch (type) {
	case NL80211_IFTYPE_STATION:
		return SFA28_VIF_ROLE_STA;
	case NL80211_IFTYPE_AP:
		return SFA28_VIF_ROLE_AP;
	case NL80211_IFTYPE_MESH_POINT:
		return SFA28_VIF_ROLE_MESH;
	case NL80211_IFTYPE_MONITOR:
		return SFA28_VIF_ROLE_MONITOR;
	default:
		return SFA28_VIF_ROLE_NONE;
	}
}

static int sfa28_set_role_locked(struct sfa28_dev *sdev, struct ieee80211_vif *vif,
				 u8 role)
{
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	bool active = sfa28_vif_active(sdev, vif);
	bool monitor = svif->role == SFA28_VIF_ROLE_MONITOR;
	bool data = sfa28_role_is_data(role);
	bool ready = sdev->phy_ready && !READ_ONCE(sdev->crashed) &&
		     !READ_ONCE(sdev->recovering);
	u8 idx = svif->vif_idx;
	int ret = 0;

	if (!ready && role != SFA28_VIF_ROLE_NONE)
		return -EIO;
	if (role == svif->role)
		return 0;
	if (role == SFA28_VIF_ROLE_STA &&
	    (sdev->sta_vif_count || sdev->mesh_vif_count))
		return -EBUSY;
	if (role == SFA28_VIF_ROLE_MESH &&
	    (sdev->mesh_vif_count || sdev->sta_vif_count))
		return -EBUSY;
	if (data && !active) {
		/* nl80211 accepts explicit addresses outside the advertised mask.
		 * A lone VIF may use any address, but all share one MAC filter.
		 */
		if (sdev->vif_active_mask) {
			struct ieee80211_vif *other;
			u64 diff;

			other = sfa28_vif_locked(sdev, __ffs(sdev->vif_active_mask));
			diff = ether_addr_to_u64(other->addr) ^ ether_addr_to_u64(vif->addr);
			if (diff & ~ether_addr_to_u64(sdev->hw->wiphy->addr_mask))
				return -EINVAL;
		}
		idx = ffz(sdev->vif_active_mask);
		if (idx >= SFA28_MAX_VIFS)
			return -ENOSPC;
	}

	if (active) {
		sfa28_disable_beacon_locked(sdev, svif);
		rcu_assign_pointer(sdev->vifs[idx], NULL);
		sfa28_sec_clear_vif_locked(sdev, vif);
		sfa28_sta_clear_vif_locked(sdev, svif->vif_idx);
	}

	if (ready) {
		if (data) {
			if (!active) {
				unsigned long used = sdev->vif_active_mask;
				unsigned int cand;

				ret = -ENOSPC;
				for_each_clear_bit(cand, &used, SFA28_MAX_VIFS) {
					idx = (u8)cand;
					ret = sfa28_fw_set_vif(sdev, idx, role,
								vif->addr, NULL);
					if (ret != -EBUSY)
						break;
				}
			} else {
				ret = sfa28_fw_set_vif(sdev, idx, role,
							vif->addr, NULL);
			}
		} else if (active) {
			ret = sfa28_fw_set_vif(sdev, idx, SFA28_VIF_ROLE_NONE,
						sdev->mac_addr, NULL);
		} else if (!sdev->vif_active_mask &&
			   (role == SFA28_VIF_ROLE_MONITOR || sdev->mon_count == 1)) {
			ret = sfa28_fw_set_vif(sdev, 0, role, vif->addr, NULL);
		}
	}
	if (ret && role != SFA28_VIF_ROLE_NONE) {
		if (active)
			rcu_assign_pointer(sdev->vifs[idx], vif);
		return ret;
	}

	if (active) {
		sdev->vif_active_mask &= ~BIT(idx);
		if (svif->role == SFA28_VIF_ROLE_AP)
			sdev->ap_vif_count--;
		else if (svif->role == SFA28_VIF_ROLE_MESH)
			sdev->mesh_vif_count--;
		else
			sdev->sta_vif_count--;
		/* A role change reuses drv_priv while RX may still see the old role. */
		if (role != SFA28_VIF_ROLE_NONE)
			synchronize_rcu();
	} else if (monitor && sdev->mon_count) {
		sdev->mon_count--;
	}

	if (role != SFA28_VIF_ROLE_NONE) {
		memset(svif, 0, sizeof(*svif));
		svif->role = role;
		svif->vif_idx = data ? idx : SFA28_VIF_IDX_NONE;
		svif->beacon_int = 100;
		svif->dtim_period = 1;
	}
	if (data) {
		if (role == SFA28_VIF_ROLE_AP) {
			ether_addr_copy(svif->bssid, vif->addr);
			sdev->ap_vif_count++;
		} else if (role == SFA28_VIF_ROLE_MESH) {
			ether_addr_copy(svif->bssid, vif->addr);
			sdev->mesh_vif_count++;
		} else {
			sdev->sta_vif_count++;
		}
		sdev->vif_active_mask |= BIT(idx);
		rcu_assign_pointer(sdev->vifs[idx], vif);
	} else {
		if (role == SFA28_VIF_ROLE_MONITOR)
			sdev->mon_count++;
		if (ready && active && !sdev->vif_active_mask && sdev->mon_count)
			sfa28_fw_set_vif(sdev, 0, SFA28_VIF_ROLE_MONITOR,
					  sdev->mac_addr, NULL);
	}
	sfa28_apply_rx_filter_locked(sdev);
	return ret;
}

int sfa28_ops_add_interface(struct ieee80211_hw *hw,
			    struct ieee80211_vif *vif)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	u8 role = sfa28_iftype_to_role(vif->type);
	int ret;

	if (role == SFA28_VIF_ROLE_NONE)
		return -EOPNOTSUPP;

	mutex_lock(&sdev->mac_lock);
	svif->vif_idx = SFA28_VIF_IDX_NONE;
	svif->role = SFA28_VIF_ROLE_NONE;
	ret = sfa28_set_role_locked(sdev, vif, role);
	mutex_unlock(&sdev->mac_lock);
	return ret;
}

void sfa28_ops_remove_interface(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_vif *svif = sfa28_vif_priv(vif);

	bool was_mesh;

	mutex_lock(&sdev->mac_lock);
	was_mesh = svif->role == SFA28_VIF_ROLE_MESH;
	sfa28_set_role_locked(sdev, vif, SFA28_VIF_ROLE_NONE);
	mutex_unlock(&sdev->mac_lock);
	if (was_mesh)
		cancel_delayed_work_sync(&sdev->mesh_bcn_work);
	synchronize_rcu();
	svif->vif_idx = SFA28_VIF_IDX_NONE;
	svif->role = SFA28_VIF_ROLE_NONE;
}

int sfa28_ops_change_interface(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       enum nl80211_iftype new_type, bool p2p)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	u8 role = sfa28_iftype_to_role(new_type);
	int ret;

	if (p2p || role == SFA28_VIF_ROLE_NONE)
		return -EOPNOTSUPP;

	mutex_lock(&sdev->mac_lock);
	ret = sfa28_set_role_locked(sdev, vif, role);
	mutex_unlock(&sdev->mac_lock);
	return ret;
}

void sfa28_ops_vif_cfg_changed(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       u64 changed)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	struct sfa28_set_bss_info_req req;
	u32 chg = 0;

	if (vif->type != NL80211_IFTYPE_STATION)
		return;

	memset(&req, 0, sizeof(req));
	if (changed & BSS_CHANGED_ASSOC) {
		chg |= SFA28_BSS_CHG_AID | SFA28_BSS_CHG_FLAGS;
		req.aid = cpu_to_le16(vif->cfg.assoc ? vif->cfg.aid : 0);
		if (vif->cfg.assoc)
			req.flags |= SFA28_BSS_FLAG_ASSOC |
				     SFA28_BSS_FLAG_TSF_SYNC;
	}
	if (!chg)
		return;

	req.changed_mask = cpu_to_le32(chg);
	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed) &&
	    sfa28_vif_active(sdev, vif)) {
		req.vif_idx = svif->vif_idx;
		svif->assoc = vif->cfg.assoc;
		svif->aid = le16_to_cpu(req.aid);
		if (svif->use_short_preamble)
			req.flags |= SFA28_BSS_FLAG_SHORT_PREAMBLE;
		if (svif->use_cts_prot)
			req.flags |= SFA28_BSS_FLAG_CTS_PROT;
		sfa28_fw_set_bss_info(sdev, &req);
	}
	mutex_unlock(&sdev->mac_lock);
}

void sfa28_ops_link_info_changed(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_bss_conf *info,
				 u64 changed)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	struct sfa28_set_bss_info_req req;
	u32 chg = 0;

	if (vif->type == NL80211_IFTYPE_MONITOR)
		return;

	memset(&req, 0, sizeof(req));

	if (changed & BSS_CHANGED_BSSID) {
		chg |= SFA28_BSS_CHG_BSSID;
		if (info->bssid)
			memcpy(req.bssid, info->bssid, ETH_ALEN);
	}
	if (changed & BSS_CHANGED_BASIC_RATES) {
		/*
		 * MAC Core v10 RATES[11:0]: [3:0]=CCK 1..11M, [11:4]=OFDM 6..54M.
		 * mac80211 5 GHz basic_rates bits [7:0] start at 6 Mbps -> shift << 4.
		 */
		u16 hw_mask = (sdev->cfg->band == SFA28_BAND_HB) ?
			      (u16)((info->basic_rates & 0xFFU) << 4) :
			      (u16)(info->basic_rates & 0x0FFFU);
		chg |= SFA28_BSS_CHG_BASIC_RATES;
		req.basic_rates_mask = cpu_to_le16(hw_mask);
	}
	if (changed & BSS_CHANGED_ERP_SLOT) {
		chg |= SFA28_BSS_CHG_SLOT_TIME;
		req.slot_time_us = (info->use_short_slot ||
				    sdev->cfg->band == SFA28_BAND_HB) ? 9 : 20;
	}
	if (changed & BSS_CHANGED_BEACON_INT) {
		chg |= SFA28_BSS_CHG_BEACON_INT;
		req.beacon_int = cpu_to_le16(info->beacon_int ?
					     info->beacon_int : 100);
	}
	if (changed & BSS_CHANGED_BEACON_INFO) {
		chg |= SFA28_BSS_CHG_DTIM_PERIOD;
		req.dtim_period = info->dtim_period ? info->dtim_period : 1;
	}
	if (changed & (BSS_CHANGED_ERP_PREAMBLE | BSS_CHANGED_ERP_CTS_PROT)) {
		chg |= SFA28_BSS_CHG_FLAGS;
		if (info->use_short_preamble)
			req.flags |= SFA28_BSS_FLAG_SHORT_PREAMBLE;
		if (info->use_cts_prot)
			req.flags |= SFA28_BSS_FLAG_CTS_PROT;
		if (vif->type == NL80211_IFTYPE_STATION && vif->cfg.assoc)
			req.flags |= SFA28_BSS_FLAG_ASSOC |
				     SFA28_BSS_FLAG_TSF_SYNC;
	}

	mutex_lock(&sdev->mac_lock);
	if (!sdev->phy_ready || READ_ONCE(sdev->crashed) ||
	    !sfa28_vif_active(sdev, vif)) {
		mutex_unlock(&sdev->mac_lock);
		return;
	}

	req.vif_idx = svif->vif_idx;
	if (changed & BSS_CHANGED_BSSID)
		ether_addr_copy(svif->bssid, req.bssid);
	if (changed & BSS_CHANGED_BASIC_RATES)
		svif->basic_rates_mask = le16_to_cpu(req.basic_rates_mask);
	if (changed & BSS_CHANGED_BEACON_INT)
		svif->beacon_int = le16_to_cpu(req.beacon_int);
	if (changed & BSS_CHANGED_BEACON_INFO)
		svif->dtim_period = req.dtim_period;
	if (changed & BSS_CHANGED_ERP_SLOT)
		svif->use_short_slot = info->use_short_slot;
	if (changed & BSS_CHANGED_ERP_PREAMBLE)
		svif->use_short_preamble = info->use_short_preamble;
	if (changed & BSS_CHANGED_ERP_CTS_PROT)
		svif->use_cts_prot = info->use_cts_prot;

	if (chg) {
		req.changed_mask = cpu_to_le32(chg);
		sfa28_fw_set_bss_info(sdev, &req);
	}

	if ((vif->type == NL80211_IFTYPE_AP ||
	     vif->type == NL80211_IFTYPE_MESH_POINT) &&
	    (changed & (BSS_CHANGED_BEACON | BSS_CHANGED_BEACON_ENABLED))) {
		if (info->enable_beacon) {
			int ret = sfa28_upload_beacon_locked(sdev, vif, info);

			if (ret && !READ_ONCE(sdev->crashed) &&
			    !READ_ONCE(sdev->closing)) {
				if (info->csa_active) {
					dev_warn(sdev->dev,
						 "%s: CSA beacon upload failed (%d), finishing switch\n",
						 sdev->cfg->name, ret);
					ieee80211_csa_finish(vif, 0);
				} else {
					dev_warn(sdev->dev,
						 "%s: beacon upload failed for vif %u (%d)\n",
						 sdev->cfg->name, svif->vif_idx,
						 ret);
				}
			}
		} else {
			sfa28_disable_beacon_locked(sdev, svif);
		}
	}
	mutex_unlock(&sdev->mac_lock);
}

void sfa28_ops_configure_filter(struct ieee80211_hw *hw,
				unsigned int changed_flags,
				unsigned int *total_flags,
				u64 multicast)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	*total_flags &= FIF_ALLMULTI | FIF_FCSFAIL | FIF_PLCPFAIL |
			FIF_CONTROL | FIF_OTHER_BSS | FIF_BCN_PRBRESP_PROMISC |
			FIF_PROBE_REQ | FIF_PSPOLL;

	mutex_lock(&sdev->mac_lock);
	sdev->fif_flags = *total_flags;
	sfa28_apply_rx_filter_locked(sdev);
	mutex_unlock(&sdev->mac_lock);
}
