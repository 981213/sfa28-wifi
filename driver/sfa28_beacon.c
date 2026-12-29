// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Beacon templates, TIM updates and mesh beacon work.
 */

#include <linux/etherdevice.h>

#include "sfa28_mac.h"

int sfa28_upload_beacon_locked(struct sfa28_dev *sdev,
			       struct ieee80211_vif *vif,
			       struct ieee80211_bss_conf *link_conf)
{
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	struct ieee80211_mutable_offsets offs = {};
	struct sk_buff *skb;
	u16 bi = link_conf->beacon_int ? link_conf->beacon_int : 100;
	u8 dtim = link_conf->dtim_period ? link_conf->dtim_period : 1;
	u16 csa_offsets[SFA28_BCN_MAX_CSA_COUNTERS] = {};
	u8 csa_count = 0;
	bool preserve_csa = svif->beacon_enabled && svif->csa_active &&
			    link_conf->csa_active;
	int ret, i;

	if (!sdev->phy_ready || READ_ONCE(sdev->crashed) ||
	    READ_ONCE(sdev->closing))
		return -EIO;

	skb = ieee80211_beacon_get_template(sdev->hw, vif, &offs,
					    link_conf->link_id);
	if (!skb)
		return -ENOMEM;

	BUILD_BUG_ON(SFA28_BCN_MAX_CSA_COUNTERS !=
		     IEEE80211_MAX_CNTDWN_COUNTERS_NUM);

	if (link_conf->csa_active) {
		for (i = 0; i < SFA28_BCN_MAX_CSA_COUNTERS; i++) {
			u16 off = offs.cntdwn_counter_offs[i];

			if (off >= 24U && off < skb->len) {
				csa_offsets[i] = off;
				if (!csa_count)
					csa_count = skb->data[off];
			}
		}
	}

	ret = sfa28_fw_set_beacon(sdev, svif->vif_idx, skb,
				   offs.tim_offset, offs.tim_length,
				   bi, dtim, sfa28_tx_beacon_rate_ctrl(sdev),
				   csa_count, csa_offsets,
				   preserve_csa ? SFA28_BCN_FLAG_PRESERVE_CSA : 0);
	dev_kfree_skb(skb);
	if (!ret) {
		svif->beacon_enabled = true;
		svif->csa_active = link_conf->csa_active;
		sdev->bcn_vif_mask |= BIT(svif->vif_idx);
		svif->beacon_int = bi;
		svif->dtim_period = dtim;
		if (svif->role == SFA28_VIF_ROLE_MESH)
			mod_delayed_work(system_wq, &sdev->mesh_bcn_work,
					 usecs_to_jiffies(max_t(u32, bi, 20U) * 1024U));
	}
	return ret;
}

static bool sfa28_has_mesh_beacon_locked(struct sfa28_dev *sdev)
{
	unsigned long mask = sdev->bcn_vif_mask;
	int i;

	for_each_set_bit(i, &mask, SFA28_MAX_VIFS) {
		struct ieee80211_vif *vif = sfa28_vif_locked(sdev, i);

		if (vif && sfa28_vif_priv(vif)->role == SFA28_VIF_ROLE_MESH)
			return true;
	}
	return false;
}

void sfa28_disable_beacon_locked(struct sfa28_dev *sdev,
				 struct sfa28_vif *svif)
{
	clear_bit(svif->vif_idx, &sdev->tim_update_mask);
	if (!svif->beacon_enabled)
		return;
	svif->beacon_enabled = false;
	svif->csa_active = false;
	sdev->bcn_vif_mask &= ~BIT(svif->vif_idx);
	if (svif->role == SFA28_VIF_ROLE_MESH && !sfa28_has_mesh_beacon_locked(sdev))
		cancel_delayed_work(&sdev->mesh_bcn_work);
	if (sdev->phy_ready && READ_ONCE(sdev->dsp_running) &&
	    !READ_ONCE(sdev->crashed))
		sfa28_fw_set_beacon(sdev, svif->vif_idx, NULL, 0, 0, 0, 0, 0,
				     0, NULL, 0);
}

void sfa28_mac80211_csa_done(struct sfa28_dev *sdev, u8 vif_mask)
{
	unsigned long mask = vif_mask;
	int i;

	if (READ_ONCE(sdev->closing) || !READ_ONCE(sdev->hw_registered))
		return;

	rcu_read_lock();
	for_each_set_bit(i, &mask, SFA28_MAX_VIFS) {
		struct ieee80211_vif *vif = rcu_dereference(sdev->vifs[i]);

		if (vif && (vif->type == NL80211_IFTYPE_AP ||
			    vif->type == NL80211_IFTYPE_MESH_POINT) &&
		    vif->bss_conf.csa_active)
			ieee80211_csa_finish(vif, 0);
	}
	rcu_read_unlock();
}

static inline bool sfa28_role_sends_beacons(u8 role)
{
	return role == SFA28_VIF_ROLE_AP || role == SFA28_VIF_ROLE_MESH;
}

static void sfa28_tim_work_fn(struct work_struct *work)
{
	struct sfa28_dev *sdev = container_of(work, struct sfa28_dev, tim_work);
	unsigned long pending;
	int i;

	mutex_lock(&sdev->mac_lock);
	pending = xchg(&sdev->tim_update_mask, 0) & sdev->bcn_vif_mask;
	for_each_set_bit(i, &pending, SFA28_MAX_VIFS) {
		struct ieee80211_vif *vif = sfa28_vif_locked(sdev, i);

		if (vif && sfa28_role_sends_beacons(sfa28_vif_priv(vif)->role))
			sfa28_upload_beacon_locked(sdev, vif, &vif->bss_conf);
	}
	mutex_unlock(&sdev->mac_lock);
}

/*
 * Firmware transmits the uploaded beacon template autonomously on each TBTT.
 * Periodically pull the template for active Mesh VIFs so mac80211's
 * mesh_sync_offset_adjust_tsf() hook runs and schedules TSF drift corrections
 * without pausing firmware TX to re-upload unchanged templates.
 */
static void sfa28_mesh_bcn_work_fn(struct work_struct *work)
{
	struct sfa28_dev *sdev = container_of(work, struct sfa28_dev,
					      mesh_bcn_work.work);
	unsigned long mask;
	u16 next_ms = 0;
	int i;

	mutex_lock(&sdev->mac_lock);
	if (READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed) ||
	    !sdev->phy_ready) {
		mutex_unlock(&sdev->mac_lock);
		return;
	}

	mask = sdev->bcn_vif_mask;
	for_each_set_bit(i, &mask, SFA28_MAX_VIFS) {
		struct ieee80211_vif *vif = sfa28_vif_locked(sdev, i);
		struct sfa28_vif *svif;
		struct sk_buff *skb;
		u16 bi;

		if (!vif)
			continue;
		svif = sfa28_vif_priv(vif);
		if (svif->role != SFA28_VIF_ROLE_MESH || !svif->beacon_enabled)
			continue;

		skb = ieee80211_beacon_get_template(sdev->hw, vif, NULL, 0);
		dev_kfree_skb(skb);

		bi = max_t(u16, svif->beacon_int, 20U);
		if (!next_ms || bi < next_ms)
			next_ms = bi;
	}
	if (next_ms)
		schedule_delayed_work(&sdev->mesh_bcn_work,
				      usecs_to_jiffies((u32)next_ms * 1024U));
	mutex_unlock(&sdev->mac_lock);
}

int sfa28_ops_start_ap(struct ieee80211_hw *hw,
		       struct ieee80211_vif *vif,
		       struct ieee80211_bss_conf *link_conf)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	int ret;

	mutex_lock(&sdev->mac_lock);
	if (!sdev->phy_ready || READ_ONCE(sdev->crashed) ||
	    !sfa28_vif_active(sdev, vif)) {
		mutex_unlock(&sdev->mac_lock);
		return -EIO;
	}
	ret = sfa28_upload_beacon_locked(sdev, vif, link_conf);
	mutex_unlock(&sdev->mac_lock);
	return ret;
}

void sfa28_ops_stop_ap(struct ieee80211_hw *hw,
		       struct ieee80211_vif *vif,
		       struct ieee80211_bss_conf *link_conf)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	mutex_lock(&sdev->mac_lock);
	if (sfa28_vif_active(sdev, vif))
		sfa28_disable_beacon_locked(sdev, sfa28_vif_priv(vif));
	mutex_unlock(&sdev->mac_lock);
}

int sfa28_ops_set_tim(struct ieee80211_hw *hw,
		      struct ieee80211_sta *sta, bool set)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 idx = READ_ONCE(ssta->vif_idx);

	if (idx < SFA28_MAX_VIFS && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed)) {
		set_bit(idx, &sdev->tim_update_mask);
		schedule_work(&sdev->tim_work);
	}
	return 0;
}

void sfa28_beacon_init(struct sfa28_dev *sdev)
{
	INIT_WORK(&sdev->tim_work, sfa28_tim_work_fn);
	INIT_DELAYED_WORK(&sdev->mesh_bcn_work, sfa28_mesh_bcn_work_fn);
}
