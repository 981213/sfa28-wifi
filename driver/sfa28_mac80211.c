// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * mac80211 wiphy registration, band capability tables, and ieee80211_ops
 * for Siflower SF19A28.
 */

#include <linux/build_bug.h>
#include <linux/etherdevice.h>
#include <linux/log2.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

/* 2.4 GHz (LB) channels 1..13 and legacy rates */
#define CHAN2G(_ch, _freq) { \
	.band = NL80211_BAND_2GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 20, \
}

static const struct ieee80211_channel sfa28_channels_2ghz[] = {
	CHAN2G(1, 2412),  CHAN2G(2, 2417),  CHAN2G(3, 2422),  CHAN2G(4, 2427),
	CHAN2G(5, 2432),  CHAN2G(6, 2437),  CHAN2G(7, 2442),  CHAN2G(8, 2447),
	CHAN2G(9, 2452),  CHAN2G(10, 2457), CHAN2G(11, 2462), CHAN2G(12, 2467),
	CHAN2G(13, 2472),
};

/* 5 GHz (HB) channels */
#define CHAN5G(_ch, _freq) { \
	.band = NL80211_BAND_5GHZ, \
	.center_freq = (_freq), \
	.hw_value = (_ch), \
	.max_power = 20, \
}

static const struct ieee80211_channel sfa28_channels_5ghz[] = {
	CHAN5G(36, 5180),  CHAN5G(40, 5200),  CHAN5G(44, 5220),  CHAN5G(48, 5240),
	CHAN5G(52, 5260),  CHAN5G(56, 5280),  CHAN5G(60, 5300),  CHAN5G(64, 5320),
	CHAN5G(100, 5500), CHAN5G(104, 5520), CHAN5G(108, 5540), CHAN5G(112, 5560),
	CHAN5G(116, 5580), CHAN5G(120, 5600), CHAN5G(124, 5620), CHAN5G(128, 5640),
	CHAN5G(132, 5660), CHAN5G(136, 5680), CHAN5G(140, 5700), CHAN5G(144, 5720),
	CHAN5G(149, 5745), CHAN5G(153, 5765), CHAN5G(157, 5785), CHAN5G(161, 5805),
	CHAN5G(165, 5825),
};

#define RATE(_bitrate, _hw, _flags) { \
	.bitrate = (_bitrate), \
	.hw_value = (_hw), \
	.flags = (_flags), \
}

/* Matches firmware's normalized `RxDoneDesc::rate_or_mcs` (0..11). */
static struct ieee80211_rate sfa28_rates_2ghz[] = {
	RATE(10,  0, 0),
	RATE(20,  1, IEEE80211_RATE_SHORT_PREAMBLE),
	RATE(55,  2, IEEE80211_RATE_SHORT_PREAMBLE),
	RATE(110, 3, IEEE80211_RATE_SHORT_PREAMBLE),
	RATE(60,  4, 0),
	RATE(90,  5, 0),
	RATE(120, 6, 0),
	RATE(180, 7, 0),
	RATE(240, 8, 0),
	RATE(360, 9, 0),
	RATE(480, 10, 0),
	RATE(540, 11, 0),
};

/* 5 GHz OFDM rates (indices 0..7 correspond to normalized `rate_or_mcs - 4`). */
static struct ieee80211_rate sfa28_rates_5ghz[] = {
	RATE(60,  4, 0),
	RATE(90,  5, 0),
	RATE(120, 6, 0),
	RATE(180, 7, 0),
	RATE(240, 8, 0),
	RATE(360, 9, 0),
	RATE(480, 10, 0),
	RATE(540, 11, 0),
};

static void sfa28_init_ht_cap(struct ieee80211_sta_ht_cap *ht_cap)
{
	ht_cap->ht_supported = true;
	ht_cap->cap = IEEE80211_HT_CAP_LDPC_CODING |
		      IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
		      IEEE80211_HT_CAP_SGI_20 |
		      IEEE80211_HT_CAP_SGI_40 |
		      (1U << IEEE80211_HT_CAP_RX_STBC_SHIFT);
	ht_cap->ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	ht_cap->ampdu_density = IEEE80211_HT_MPDU_DENSITY_4;
	ht_cap->mcs.rx_mask[0] = 0xFF;
	ht_cap->mcs.rx_mask[1] = 0xFF;
	ht_cap->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
}

static void sfa28_init_sband_2ghz(struct ieee80211_supported_band *sband,
				  struct ieee80211_channel *chans)
{
	BUILD_BUG_ON(ARRAY_SIZE(sfa28_rates_2ghz) != SFA28_NUM_RATES_2GHZ);

	memcpy(chans, sfa28_channels_2ghz, sizeof(sfa28_channels_2ghz));
	sband->band = NL80211_BAND_2GHZ;
	sband->channels = chans;
	sband->n_channels = ARRAY_SIZE(sfa28_channels_2ghz);
	sband->bitrates = sfa28_rates_2ghz;
	sband->n_bitrates = ARRAY_SIZE(sfa28_rates_2ghz);
	sfa28_init_ht_cap(&sband->ht_cap);
}

static void sfa28_init_sband_5ghz(struct ieee80211_supported_band *sband,
				  struct ieee80211_channel *chans)
{
	BUILD_BUG_ON(ARRAY_SIZE(sfa28_rates_5ghz) != SFA28_NUM_RATES_5GHZ);

	memcpy(chans, sfa28_channels_5ghz, sizeof(sfa28_channels_5ghz));
	sband->band = NL80211_BAND_5GHZ;
	sband->channels = chans;
	sband->n_channels = ARRAY_SIZE(sfa28_channels_5ghz);
	sband->bitrates = sfa28_rates_5ghz;
	sband->n_bitrates = ARRAY_SIZE(sfa28_rates_5ghz);
	sfa28_init_ht_cap(&sband->ht_cap);

	sband->vht_cap.vht_supported = true;
	sband->vht_cap.cap = IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_7991 |
			     IEEE80211_VHT_CAP_RXLDPC |
			     IEEE80211_VHT_CAP_SHORT_GI_80 |
			     IEEE80211_VHT_CAP_RXSTBC_1 |
			     (7U << IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT);
	/* 2x2 MCS 0..9 */
	sband->vht_cap.vht_mcs.rx_mcs_map = cpu_to_le16(0xFFFA);
	sband->vht_cap.vht_mcs.tx_mcs_map = cpu_to_le16(0xFFFA);
}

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
		return sfa28_phy_set_rx_config(sdev, true, filter);
	return 0;
}

static int sfa28_upload_beacon_locked(struct sfa28_dev *sdev,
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

	ret = sfa28_phy_set_beacon(sdev, svif->vif_idx, skb,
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

static void sfa28_disable_beacon_locked(struct sfa28_dev *sdev,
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
		sfa28_phy_set_beacon(sdev, svif->vif_idx, NULL, 0, 0, 0, 0, 0,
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

static inline bool sfa28_role_is_data(u8 role)
{
	return role == SFA28_VIF_ROLE_AP || role == SFA28_VIF_ROLE_STA ||
	       role == SFA28_VIF_ROLE_MESH;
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

static void sfa28_ops_tx(struct ieee80211_hw *hw,
			 struct ieee80211_tx_control *control,
			 struct sk_buff *skb)
{
	struct sfa28_mac_priv *priv = hw->priv;

	sfa28_tx_submit(priv->sdev, control ? control->sta : NULL, skb);
}

static void sfa28_ops_wake_tx_queue(struct ieee80211_hw *hw,
				    struct ieee80211_txq *txq)
{
	struct sfa28_mac_priv *priv = hw->priv;

	sfa28_tx_wake_tx_queue(priv->sdev, txq);
}

static void sfa28_datapath_stop_locked(struct sfa28_dev *sdev,
				       bool quiesce_fw_tx, bool quiesce_fw_rx,
				       bool clear_sec)
{
	bool tx_was_running = READ_ONCE(sdev->tx.running);
	bool rx_was_running = READ_ONCE(sdev->rx.running);
	bool fw_live = READ_ONCE(sdev->dsp_running) && !READ_ONCE(sdev->crashed);
	bool tx_quiesced = !quiesce_fw_tx;
	bool rx_quiesced = !quiesce_fw_rx;

	if (tx_was_running) {
		sfa28_tx_quiesce_submit(sdev);
		if (quiesce_fw_tx && fw_live)
			tx_quiesced = (sfa28_phy_set_tx_config(sdev, false, 0, 0) == 0);
	}
	if (rx_was_running && quiesce_fw_rx && fw_live)
		rx_quiesced = (sfa28_phy_set_rx_config(sdev, false,
						       sdev->cur_filter_flags) == 0);

	/* Disable shared NAPI via sfa28_rx_stop() BEFORE tearing down TX rings. */
	if (tx_was_running)
		sfa28_ipc_tx_irq_disable(sdev);
	if (rx_was_running)
		sfa28_rx_stop(sdev, rx_quiesced);
	if (tx_was_running)
		sfa28_tx_stop(sdev, tx_quiesced);
	/* The TX stop path quarantines the band on unconfirmed DMA ownership. */
	if (clear_sec)
		sfa28_sec_clear_all_locked(sdev);
}

static int sfa28_ops_start(struct ieee80211_hw *hw)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	int ret;

	mutex_lock(&sdev->mac_lock);
	if (!READ_ONCE(sdev->phy_ready) || READ_ONCE(sdev->crashed) ||
	    READ_ONCE(sdev->recovering)) {
		mutex_unlock(&sdev->mac_lock);
		return -EIO;
	}

	/* Guard against double start (which would BUG_ON in napi_enable). */
	if (READ_ONCE(sdev->rx.running) || READ_ONCE(sdev->tx.running))
		sfa28_datapath_stop_locked(sdev, true, true, false);

	ret = sfa28_tx_start(sdev);
	if (ret) {
		mutex_unlock(&sdev->mac_lock);
		return ret;
	}

	ret = sfa28_rx_start(sdev);
	if (ret) {
		sfa28_tx_stop(sdev, true);
		mutex_unlock(&sdev->mac_lock);
		return ret;
	}

	ret = sfa28_phy_set_rx_config(sdev, true, sdev->cur_filter_flags);
	if (ret) {
		sfa28_datapath_stop_locked(sdev, false, true, false);
		mutex_unlock(&sdev->mac_lock);
		return ret;
	}

	ret = sfa28_phy_set_tx_config(sdev, true, READ_ONCE(sdev->tx_power_override),
				      SFA28_TX_DEFAULT_WATCHDOG_US);
	if (ret)
		sfa28_datapath_stop_locked(sdev, true, true, false);
	mutex_unlock(&sdev->mac_lock);
	return ret;
}

static void sfa28_ops_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	int i;

	mutex_lock(&sdev->mac_lock);
	for (i = 0; i < SFA28_MAX_VIFS; i++) {
		struct ieee80211_vif *vif = sfa28_vif_locked(sdev, i);

		if (vif && (sdev->bcn_vif_mask & BIT(i)))
			sfa28_disable_beacon_locked(sdev, sfa28_vif_priv(vif));
	}
	mutex_unlock(&sdev->mac_lock);
	cancel_work_sync(&sdev->tim_work);
	cancel_delayed_work_sync(&sdev->mesh_bcn_work);

	mutex_lock(&sdev->mac_lock);
	sfa28_datapath_stop_locked(sdev, true, true, true);
	mutex_unlock(&sdev->mac_lock);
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
	}

	if (ready) {
		if (data) {
			if (!active) {
				unsigned long used = sdev->vif_active_mask;
				unsigned int cand;

				ret = -ENOSPC;
				for_each_clear_bit(cand, &used, SFA28_MAX_VIFS) {
					idx = (u8)cand;
					ret = sfa28_phy_set_vif(sdev, idx, role,
								vif->addr, NULL);
					if (ret != -EBUSY)
						break;
				}
			} else {
				ret = sfa28_phy_set_vif(sdev, idx, role,
							vif->addr, NULL);
			}
		} else if (active) {
			ret = sfa28_phy_set_vif(sdev, idx, SFA28_VIF_ROLE_NONE,
						sdev->mac_addr, NULL);
		} else if (!sdev->vif_active_mask &&
			   (role == SFA28_VIF_ROLE_MONITOR || sdev->mon_count == 1)) {
			ret = sfa28_phy_set_vif(sdev, 0, role, vif->addr, NULL);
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
			sfa28_phy_set_vif(sdev, 0, SFA28_VIF_ROLE_MONITOR,
					  sdev->mac_addr, NULL);
	}
	sfa28_apply_rx_filter_locked(sdev);
	return ret;
}

static int sfa28_ops_add_interface(struct ieee80211_hw *hw,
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

static void sfa28_ops_remove_interface(struct ieee80211_hw *hw,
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

static int sfa28_ops_change_interface(struct ieee80211_hw *hw,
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

static void sfa28_ops_vif_cfg_changed(struct ieee80211_hw *hw,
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
		sfa28_phy_set_bss_info(sdev, &req);
	}
	mutex_unlock(&sdev->mac_lock);
}

static void sfa28_ops_link_info_changed(struct ieee80211_hw *hw,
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
		sfa28_phy_set_bss_info(sdev, &req);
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

static int sfa28_ops_start_ap(struct ieee80211_hw *hw,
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

static void sfa28_ops_stop_ap(struct ieee80211_hw *hw,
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

static int sfa28_ops_conf_tx(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif,
			     unsigned int link_id, u16 ac,
			     const struct ieee80211_tx_queue_params *params)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	u8 ceva_ac, cw_min_exp, cw_max_exp;
	int ret = 0;

	if (ac >= SFA28_TX_AC_COUNT)
		return -EINVAL;

	ceva_ac = (u8)sfa28_linux_to_ceva_ac(ac);
	cw_min_exp = params->cw_min ? (u8)ilog2((u32)params->cw_min + 1U) : 4;
	cw_max_exp = params->cw_max ? (u8)ilog2((u32)params->cw_max + 1U) : 10;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		ret = sfa28_phy_set_edca(sdev, ceva_ac, params->aifs,
					 cw_min_exp, cw_max_exp, params->txop);
	mutex_unlock(&sdev->mac_lock);
	return ret;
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

static void sfa28_ops_sta_pre_rcu_remove(struct ieee80211_hw *hw,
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

	ret = sfa28_phy_sta_add(sdev, &req, &sta_idx, &hw_slot);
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
	return sfa28_phy_sta_update(sdev, &req);
}

bool sfa28_sta_remove_locked(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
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
			dret = sfa28_phy_sta_del(sdev, sta_idx, ssta->vif_idx,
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

static int sfa28_ops_sta_state(struct ieee80211_hw *hw,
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

static void sfa28_ops_release_buffered_frames(struct ieee80211_hw *hw,
					      struct ieee80211_sta *sta,
					      u16 tids, int nframes,
					      enum ieee80211_frame_release_type reason,
					      bool more_data)
{
	struct sfa28_mac_priv *priv = hw->priv;

	sfa28_tx_release_buffered_frames(priv->sdev, sta, tids, nframes,
					 reason, more_data);
}

static int sfa28_ops_set_tim(struct ieee80211_hw *hw,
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

static void sfa28_ops_flush_sta(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
				struct ieee80211_sta *sta)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

	if (sfa28_tx_drain_sta(sdev, ssta, -1) == -ETIMEDOUT)
		dev_warn(sdev->dev, "%s: flush_sta timeout for %pM\n",
			 sdev->cfg->name, sta->addr);
}

static void sfa28_ops_flush(struct ieee80211_hw *hw,
			    struct ieee80211_vif *vif,
			    u32 queues, bool drop)
{
	struct sfa28_mac_priv *priv = hw->priv;

	sfa28_tx_flush(priv->sdev, drop);
}

static u64 sfa28_ops_get_tsf(struct ieee80211_hw *hw,
			     struct ieee80211_vif *vif)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	u64 tsf = 0;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		sfa28_phy_tsf_op(sdev, SFA28_TSF_OP_GET, 0, &tsf);
	mutex_unlock(&sdev->mac_lock);
	return tsf;
}

static void sfa28_ops_set_tsf(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif, u64 tsf)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		sfa28_phy_tsf_op(sdev, SFA28_TSF_OP_SET, tsf, NULL);
	mutex_unlock(&sdev->mac_lock);
}

static void sfa28_ops_offset_tsf(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif, s64 offset)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		sfa28_phy_tsf_op(sdev, SFA28_TSF_OP_OFFSET, (u64)offset, NULL);
	mutex_unlock(&sdev->mac_lock);
}

static void sfa28_ops_reset_tsf(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		sfa28_phy_tsf_op(sdev, SFA28_TSF_OP_RESET, 0, NULL);
	mutex_unlock(&sdev->mac_lock);
}

struct sfa28_survey {
	u64 time_us;
	u64 busy_us;
	s8 noise;
};

static void sfa28_survey_add(struct sfa28_mac_priv *priv,
			     const struct sfa28_survey_sample *sample)
{
	u16 freq = le16_to_cpu(sample->prim20_freq);
	u16 flags = le16_to_cpu(sample->flags);
	u32 time = le32_to_cpu(sample->time_us);
	u32 busy = le32_to_cpu(sample->busy_us);
	struct sfa28_survey *entry;
	int i;

	lockdep_assert_held(&priv->sdev->mac_lock);
	if (!(flags & SFA28_SURVEY_TIME) || !(flags & SFA28_SURVEY_BUSY) ||
	    !time || busy > time)
		return;

	for (i = 0; i < priv->sband->n_channels; i++) {
		if (priv->sband->channels[i].center_freq != freq)
			continue;

		entry = &priv->survey[i];
		entry->time_us += time;
		entry->busy_us += busy;
		/* Report the noisier of the valid primary 20 MHz chains. */
		if (flags & SFA28_SURVEY_NOISE0)
			entry->noise = sample->noise0_dbm;
		if (flags & SFA28_SURVEY_NOISE1) {
			if (flags & SFA28_SURVEY_NOISE0)
				entry->noise = max(entry->noise, sample->noise1_dbm);
			else
				entry->noise = sample->noise1_dbm;
		}
		return;
	}
}

static bool sfa28_survey_active(struct sfa28_dev *sdev)
{
	return sdev->phy_ready && READ_ONCE(sdev->rx.running) &&
	       !READ_ONCE(sdev->crashed) && !READ_ONCE(sdev->recovering);
}

static void sfa28_ops_sw_scan_start(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif, const u8 *mac_addr)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct sfa28_survey_sample discard;

	mutex_lock(&sdev->mac_lock);
	/* Each ACS pass starts a new window, even on the home channel. */
	memset(priv->survey, 0, sizeof(*priv->survey) * priv->sband->n_channels);
	if (sfa28_survey_active(sdev))
		sfa28_phy_get_survey(sdev, &discard);
	mutex_unlock(&sdev->mac_lock);
}

static int sfa28_ops_get_survey(struct ieee80211_hw *hw, int idx,
				struct survey_info *survey)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct sfa28_survey_sample sample;
	struct sfa28_survey *entry;

	if (idx < 0 || idx >= priv->sband->n_channels)
		return -ENOENT;

	mutex_lock(&sdev->mac_lock);
	survey->channel = &priv->sband->channels[idx];
	survey->filled = 0;
	if (survey->channel->center_freq == sdev->cur_prim20 &&
	    sfa28_survey_active(sdev)) {
		if (!sfa28_phy_get_survey(sdev, &sample))
			sfa28_survey_add(priv, &sample);
		survey->filled |= SURVEY_INFO_IN_USE;
	}

	entry = &priv->survey[idx];
	if (entry->time_us >= USEC_PER_MSEC) {
		survey->time = div_u64(entry->time_us, USEC_PER_MSEC);
		survey->time_busy = div_u64(entry->busy_us, USEC_PER_MSEC);
		survey->filled |= SURVEY_INFO_TIME | SURVEY_INFO_TIME_BUSY;
		if (entry->noise) {
			survey->noise = entry->noise;
			survey->filled |= SURVEY_INFO_NOISE_DBM;
		}
	}
	mutex_unlock(&sdev->mac_lock);
	return 0;
}

static int sfa28_ops_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	int ret = 0;

	if (!(changed & IEEE80211_CONF_CHANGE_CHANNEL))
		return 0;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed)) {
		struct sfa28_survey_sample previous;
		struct cfg80211_chan_def *cd = &hw->conf.chandef;
		u16 prim20 = cd->chan->center_freq;
		u16 center1 = cd->center_freq1 ? cd->center_freq1 : prim20;
		u16 center2 = cd->center_freq2;
		u8 bw;

		switch (cd->width) {
		case NL80211_CHAN_WIDTH_20_NOHT:
		case NL80211_CHAN_WIDTH_20:
			bw = SFA28_BW_20;
			break;
		case NL80211_CHAN_WIDTH_40:
			bw = SFA28_BW_40;
			break;
		case NL80211_CHAN_WIDTH_80:
			bw = SFA28_BW_80;
			break;
		default:
			mutex_unlock(&sdev->mac_lock);
			return -EINVAL;
		}

		bool tx_quiesced = READ_ONCE(sdev->tx.running);

		if (tx_quiesced)
			sfa28_tx_quiesce_submit(sdev);
		ret = sfa28_phy_set_channel(sdev, prim20, center1, center2, bw,
					    &previous);
		if (!ret)
			sfa28_survey_add(priv, &previous);
		if (tx_quiesced && ret == 0)
			sfa28_tx_resume_submit(sdev);
		else if (tx_quiesced && ret == -EINVAL)
			sfa28_tx_resume_submit(sdev);
	}
	mutex_unlock(&sdev->mac_lock);
	return ret;
}

static void sfa28_ops_configure_filter(struct ieee80211_hw *hw,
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

static int sfa28_ops_ampdu_action(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_ampdu_params *params)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	struct ieee80211_sta *sta = params->sta;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	struct sfa28_ba_action_resp resp;
	u16 tid = params->tid;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);
	int ret = 0;

	if (tid >= IEEE80211_NUM_TIDS || sta_idx >= SFA28_MAX_PEERS)
		return -EINVAL;

	if (READ_ONCE(sdev->crashed) || READ_ONCE(sdev->recovering) ||
	    !READ_ONCE(sdev->phy_ready)) {
		if (params->action == IEEE80211_AMPDU_TX_STOP_CONT)
			ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, tid);
		return 0;
	}

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START: {
		u8 win = (u8)clamp_t(u16, params->buf_size, 1,
				     SFA28_TX_MAX_BA_WIN);

		ret = sfa28_rx_ba_start(sdev, sta, (u8)tid, params->ssn, win);
		if (ret)
			return ret;
		mutex_lock(&sdev->mac_lock);
		ret = sfa28_phy_ba_action(sdev, SFA28_BA_ACTION_RX_START,
					  sta_idx, (u8)tid, win, params->ssn,
					  params->timeout, NULL);
		if (!ret)
			ssta->ba_rx_start++;
		mutex_unlock(&sdev->mac_lock);
		if (ret) {
			sfa28_rx_ba_stop(sdev, sta, (u8)tid);
			return ret;
		}
		dev_dbg(sdev->dev,
			"%s: BA RX_START sta_idx=%u tid=%u win=%u ssn=%u\n",
			sdev->cfg->name, sta_idx, tid, win, params->ssn);
		return 0;
	}
	case IEEE80211_AMPDU_RX_STOP:
		sfa28_rx_ba_stop(sdev, sta, (u8)tid);
		mutex_lock(&sdev->mac_lock);
		ret = sfa28_phy_ba_action(sdev, SFA28_BA_ACTION_RX_STOP,
					  sta_idx, (u8)tid, 0, 0, 0, NULL);
		mutex_unlock(&sdev->mac_lock);
		return ret;
	case IEEE80211_AMPDU_TX_START:
		/*
		 * Drain any pre-BA non-aggregated frames for this (sta, tid) so
		 * firmware's per-TID QoS sequence counter reflects the exact
		 * starting SN without stalling behind unrelated CAB or peers.
		 */
		ret = sfa28_tx_drain_sta(sdev, ssta, tid);
		if (ret) {
			if (ret == -ETIMEDOUT)
				dev_warn(sdev->dev,
					 "%s: BA TX_START drain timeout sta_idx=%u tid=%u\n",
					 sdev->cfg->name, sta_idx, tid);
			return ret;
		}
		mutex_lock(&sdev->mac_lock);
		ret = sfa28_phy_ba_action(sdev, SFA28_BA_ACTION_TX_START,
					  sta_idx, (u8)tid, 0, 0, 0, &resp);
		mutex_unlock(&sdev->mac_lock);
		if (ret)
			return ret;
		params->ssn = le16_to_cpu(resp.ssn) & 0x0FFFU;
		dev_dbg(sdev->dev,
			"%s: BA TX_START sta_idx=%u tid=%u ssn=%u\n",
			sdev->cfg->name, sta_idx, tid, params->ssn);
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;
	case IEEE80211_AMPDU_TX_OPERATIONAL: {
		u8 win = (u8)clamp_t(u16, params->buf_size, 1,
				     SFA28_TX_MAX_BA_WIN);

		mutex_lock(&sdev->mac_lock);
		ret = sfa28_phy_ba_action(sdev, SFA28_BA_ACTION_TX_OPERATIONAL,
					  sta_idx, (u8)tid, win, 0, 0, &resp);
		if (!ret)
			ssta->ba_tx_operational++;
		mutex_unlock(&sdev->mac_lock);
		if (ret)
			return ret;
		if (resp.win_size >= 1 && resp.win_size <= SFA28_TX_MAX_BA_WIN)
			win = resp.win_size;
		sfa28_tx_update_ba_credits(sdev, sta->txq[tid], win, true);
		dev_dbg(sdev->dev,
			"%s: BA TX_OPERATIONAL sta_idx=%u tid=%u win=%u ssn=%u\n",
			sdev->cfg->name, sta_idx, tid, win,
			le16_to_cpu(resp.ssn));
		return 0;
	}
	case IEEE80211_AMPDU_TX_STOP_CONT:
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT: {
		bool cont = params->action == IEEE80211_AMPDU_TX_STOP_CONT;
		u8 action = cont ? SFA28_BA_ACTION_TX_STOP_CONT :
				   SFA28_BA_ACTION_TX_STOP_FLUSH;

		mutex_lock(&sdev->mac_lock);
		ret = sfa28_phy_ba_action(sdev, action, sta_idx, (u8)tid,
					  0, 0, 0, NULL);
		mutex_unlock(&sdev->mac_lock);
		if (ret)
			sfa28_tx_retire_failed(sdev, ret);
		else if (sfa28_tx_drain_sta(sdev, ssta, tid) == -ETIMEDOUT)
			dev_warn(sdev->dev,
				 "%s: BA TX_STOP drain timeout sta_idx=%u tid=%u\n",
				 sdev->cfg->name, sta_idx, tid);
		sfa28_tx_update_ba_credits(sdev, sta->txq[tid],
					   SFA28_TX_NON_BA_CREDITS, false);
		if (cont) {
			ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, tid);
			dev_dbg(sdev->dev,
				"%s: BA TX_STOP_CONT sta_idx=%u tid=%u\n",
				sdev->cfg->name, sta_idx, tid);
		}
		return 0;
	}
	default:
		return -EOPNOTSUPP;
	}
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

static void sfa28_ops_sta_set_4addr(struct ieee80211_hw *hw,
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

static void sfa28_ops_sta_set_decap_offload(struct ieee80211_hw *hw,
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

static bool sfa28_ops_can_aggregate_in_amsdu(struct ieee80211_hw *hw,
					     struct sk_buff *head,
					     struct sk_buff *skb)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	/*
	 * Never re-aggregate an already-built/retransmitted frame (e.g. a
	 * PS-filtered A-MSDU whose IEEE80211_TX_CTRL_AMSDU flag was cleared).
	 */
	if (IEEE80211_SKB_CB(head)->flags & IEEE80211_TX_INTFL_RETRANSMISSION)
		return false;

	/*
	 * Reserve margin for 802.11 QoS header, CCMP IV, and A-MSDU subframe
	 * header/padding so the assembled MPDU stays within firmware's per-band
	 * max_tx_mpdu_len (4095 B LB / 7991 B HB).
	 */
	return head->len + skb->len + 64U <= sdev->max_tx_mpdu_len;
}

static void sfa28_ops_reconfig_complete(struct ieee80211_hw *hw,
					enum ieee80211_reconfig_type reconfig_type)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	dev_info(sdev->dev, "%s: mac80211 reconfig complete (type=%u)\n",
		 sdev->cfg->name, reconfig_type);

	if (reconfig_type == IEEE80211_RECONFIG_TYPE_RESTART)
		sfa28_tx_resume_submit(sdev);
}

static const struct ieee80211_ops sfa28_mac80211_ops = {
	.tx = sfa28_ops_tx,
	.wake_tx_queue = sfa28_ops_wake_tx_queue,
	.start = sfa28_ops_start,
	.stop = sfa28_ops_stop,
	.reconfig_complete = sfa28_ops_reconfig_complete,
	.add_interface = sfa28_ops_add_interface,
	.change_interface = sfa28_ops_change_interface,
	.remove_interface = sfa28_ops_remove_interface,
	.config = sfa28_ops_config,
	.get_survey = sfa28_ops_get_survey,
	.sw_scan_start = sfa28_ops_sw_scan_start,
	.vif_cfg_changed = sfa28_ops_vif_cfg_changed,
	.link_info_changed = sfa28_ops_link_info_changed,
	.start_ap = sfa28_ops_start_ap,
	.stop_ap = sfa28_ops_stop_ap,
	.configure_filter = sfa28_ops_configure_filter,
	.set_key = sfa28_sec_set_key,
	.set_tim = sfa28_ops_set_tim,
	.release_buffered_frames = sfa28_ops_release_buffered_frames,
	.sta_state = sfa28_ops_sta_state,
	.sta_pre_rcu_remove = sfa28_ops_sta_pre_rcu_remove,
	.sta_set_4addr = sfa28_ops_sta_set_4addr,
	.sta_set_decap_offload = sfa28_ops_sta_set_decap_offload,
	.ampdu_action = sfa28_ops_ampdu_action,
	.can_aggregate_in_amsdu = sfa28_ops_can_aggregate_in_amsdu,
	.conf_tx = sfa28_ops_conf_tx,
	.get_tsf = sfa28_ops_get_tsf,
	.set_tsf = sfa28_ops_set_tsf,
	.offset_tsf = sfa28_ops_offset_tsf,
	.reset_tsf = sfa28_ops_reset_tsf,
	.flush = sfa28_ops_flush,
	.flush_sta = sfa28_ops_flush_sta,
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
};

static const struct ieee80211_iface_limit sfa28_iface_limits[] = {
	{ .max = SFA28_MAX_VIFS, .types = BIT(NL80211_IFTYPE_AP) },
	{ .max = 1, .types = BIT(NL80211_IFTYPE_STATION) |
			     BIT(NL80211_IFTYPE_MESH_POINT) },
};

static const struct ieee80211_iface_combination sfa28_iface_combination = {
	.limits = sfa28_iface_limits,
	.n_limits = ARRAY_SIZE(sfa28_iface_limits),
	.max_interfaces = SFA28_MAX_VIFS,
	.num_different_channels = 1,
	.beacon_int_infra_match = true,
};

static const u32 sfa28_cipher_suites[] = {
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,
	WLAN_CIPHER_SUITE_BIP_CMAC_256,
	WLAN_CIPHER_SUITE_BIP_GMAC_128,
	WLAN_CIPHER_SUITE_BIP_GMAC_256,
};

int sfa28_mac80211_register(struct sfa28_dev *sdev)
{
	struct ieee80211_hw *hw;
	struct sfa28_mac_priv *priv;
	struct ieee80211_supported_band *sband;
	struct ieee80211_channel *chans;
	static const u8 global_xor[] = { 0, 2, 6, 10 };
	static const u8 local_xor[] = { 0, 4, 8, 12 };
	const u8 *addr_xor = is_local_ether_addr(sdev->mac_addr) ?
			     local_xor : global_xor;
	int ret, i;

	INIT_WORK(&sdev->tim_work, sfa28_tim_work_fn);
	INIT_DELAYED_WORK(&sdev->mesh_bcn_work, sfa28_mesh_bcn_work_fn);
	sfa28_sec_init(sdev);

	hw = ieee80211_alloc_hw(sizeof(*priv), &sfa28_mac80211_ops);
	if (!hw)
		return -ENOMEM;

	priv = hw->priv;
	priv->sdev = sdev;
	sdev->hw = hw;

	SET_IEEE80211_DEV(hw, sdev->dev);
	SET_IEEE80211_PERM_ADDR(hw, sdev->mac_addr);

	/* Match OpenWrt MAC allocation and preserve an existing local bit. */
	hw->wiphy->addr_mask[0] = 0x0e;
	for (i = 0; i < SFA28_MAX_VIFS; i++) {
		ether_addr_copy(sdev->addresses[i].addr, sdev->mac_addr);
		sdev->addresses[i].addr[0] ^= addr_xor[i];
	}
	hw->wiphy->addresses = sdev->addresses;
	hw->wiphy->n_addresses = SFA28_MAX_VIFS;
	hw->wiphy->iface_combinations = &sfa28_iface_combination;
	hw->wiphy->n_iface_combinations = 1;
	hw->vif_data_size = sizeof(struct sfa28_vif);
	hw->queues = 4;
	hw->max_rates = 4;
	hw->max_rate_tries = 7;
	hw->max_tx_fragments = SFA28_TX_MAX_SEGS;
	hw->max_tx_aggregation_subframes = SFA28_TX_MAX_BA_WIN;
	hw->max_rx_aggregation_subframes = SFA28_TX_MAX_BA_WIN;
	hw->sta_data_size = sizeof(struct sfa28_sta);
	hw->txq_data_size = sizeof(struct sfa28_txq);
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) |
				     BIT(NL80211_IFTYPE_AP) |
				     BIT(NL80211_IFTYPE_AP_VLAN) |
				     BIT(NL80211_IFTYPE_MESH_POINT) |
				     BIT(NL80211_IFTYPE_MONITOR);
	hw->wiphy->software_iftypes |= BIT(NL80211_IFTYPE_AP_VLAN);
	hw->wiphy->cipher_suites = sfa28_cipher_suites;
	hw->wiphy->n_cipher_suites = ARRAY_SIZE(sfa28_cipher_suites);
	hw->wiphy->flags |= WIPHY_FLAG_HAS_CHANNEL_SWITCH |
			    WIPHY_FLAG_AP_UAPSD;

	/*
	 * SoftMAC capabilities: hardware AES-CCMP-128 Key RAM offload + MFP/PMF
	 * (broadcast BIP in mac80211 software via SW_CRYPTO_CONTROL), 64-frame
	 * RX/TX A-MPDU aggregation with firmware-internal BAW retries, fast TX
	 * path, zero-copy frag_list TX A-MSDU (and A-MSDU inside A-MPDU), and
	 * minstrel_ht rate control.
	 * Note: MAC HW v10 strips the 4-byte FCS before writing RxHd::frmlen, so
	 * IEEE80211_HW_RX_INCLUDES_FCS must NOT be set.
	 */
	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
	ieee80211_hw_set(hw, MFP_CAPABLE);
	ieee80211_hw_set(hw, SW_CRYPTO_CONTROL);
	ieee80211_hw_set(hw, SUPPORTS_PER_STA_GTK);
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	ieee80211_hw_set(hw, SUPPORT_FAST_XMIT);
	ieee80211_hw_set(hw, SUPPORTS_CLONED_SKBS);
	ieee80211_hw_set(hw, TX_AMSDU);
	ieee80211_hw_set(hw, TX_FRAG_LIST);
	ieee80211_hw_set(hw, SUPPORTS_AMSDU_IN_AMPDU);
	ieee80211_hw_set(hw, AP_LINK_PS);
	ieee80211_hw_set(hw, SUPPORTS_RX_DECAP_OFFLOAD);
	ieee80211_hw_set(hw, SUPPORTS_REORDERING_BUFFER);
	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_CAN_REPLACE_PTK0);
	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_AQL);
	wiphy_ext_feature_set(hw->wiphy, NL80211_EXT_FEATURE_AIRTIME_FAIRNESS);

	sband = devm_kzalloc(sdev->dev, sizeof(*sband), GFP_KERNEL);
	if (!sband) {
		ret = -ENOMEM;
		goto err_free_hw;
	}

	if (sdev->cfg->band == SFA28_BAND_LB) {
		chans = devm_kcalloc(sdev->dev, ARRAY_SIZE(sfa28_channels_2ghz),
				     sizeof(*chans), GFP_KERNEL);
		if (!chans) {
			ret = -ENOMEM;
			goto err_free_hw;
		}
		sfa28_init_sband_2ghz(sband, chans);
		hw->wiphy->bands[NL80211_BAND_2GHZ] = sband;
	} else {
		chans = devm_kcalloc(sdev->dev, ARRAY_SIZE(sfa28_channels_5ghz),
				     sizeof(*chans), GFP_KERNEL);
		if (!chans) {
			ret = -ENOMEM;
			goto err_free_hw;
		}
		sfa28_init_sband_5ghz(sband, chans);
		hw->wiphy->bands[NL80211_BAND_5GHZ] = sband;
	}

	priv->sband = sband;
	priv->survey = devm_kcalloc(sdev->dev, sband->n_channels,
				    sizeof(*priv->survey), GFP_KERNEL);
	if (!priv->survey) {
		ret = -ENOMEM;
		goto err_free_hw;
	}

	ret = ieee80211_register_hw(hw);
	if (ret) {
		dev_err(sdev->dev, "ieee80211_register_hw failed: %d\n", ret);
		goto err_free_hw;
	}
	WRITE_ONCE(sdev->hw_registered, true);

	dev_info(sdev->dev, "registered mac80211 PHY %s (%s)\n",
		 wiphy_name(hw->wiphy), sdev->cfg->name);
	return 0;

err_free_hw:
	ieee80211_free_hw(hw);
	sdev->hw = NULL;
	return ret;
}

void sfa28_mac80211_unregister(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->hw_registered)) {
		cancel_work_sync(&sdev->tim_work);
		cancel_delayed_work_sync(&sdev->mesh_bcn_work);
		ieee80211_unregister_hw(sdev->hw);
		cancel_work_sync(&sdev->tim_work);
		cancel_delayed_work_sync(&sdev->mesh_bcn_work);
		WRITE_ONCE(sdev->hw_registered, false);
	}
}

void sfa28_mac80211_free(struct sfa28_dev *sdev)
{
	if (sdev->hw) {
		ieee80211_free_hw(sdev->hw);
		sdev->hw = NULL;
	}
}
