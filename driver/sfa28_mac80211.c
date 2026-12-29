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

#include "sfa28_mac.h"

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
			tx_quiesced = (sfa28_fw_set_tx_config(sdev, false, 0, 0) == 0);
	}
	if (rx_was_running && quiesce_fw_rx && fw_live)
		rx_quiesced = (sfa28_fw_set_rx_config(sdev, false,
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

	ret = sfa28_fw_set_rx_config(sdev, true, sdev->cur_filter_flags);
	if (ret) {
		sfa28_datapath_stop_locked(sdev, false, true, false);
		mutex_unlock(&sdev->mac_lock);
		return ret;
	}

	ret = sfa28_fw_set_tx_config(sdev, true, READ_ONCE(sdev->tx_power_override),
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
		ret = sfa28_fw_set_edca(sdev, ceva_ac, params->aifs,
					 cw_min_exp, cw_max_exp, params->txop);
	mutex_unlock(&sdev->mac_lock);
	return ret;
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
		sfa28_fw_tsf_op(sdev, SFA28_TSF_OP_GET, 0, &tsf);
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
		sfa28_fw_tsf_op(sdev, SFA28_TSF_OP_SET, tsf, NULL);
	mutex_unlock(&sdev->mac_lock);
}

static void sfa28_ops_offset_tsf(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif, s64 offset)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		sfa28_fw_tsf_op(sdev, SFA28_TSF_OP_OFFSET, (u64)offset, NULL);
	mutex_unlock(&sdev->mac_lock);
}

static void sfa28_ops_reset_tsf(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;

	mutex_lock(&sdev->mac_lock);
	if (sdev->phy_ready && !READ_ONCE(sdev->crashed))
		sfa28_fw_tsf_op(sdev, SFA28_TSF_OP_RESET, 0, NULL);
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
		sfa28_fw_get_survey(sdev, &discard);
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
		if (!sfa28_fw_get_survey(sdev, &sample))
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

	sfa28_beacon_init(sdev);
	sfa28_sta_init(sdev);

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

void sfa28_mac_reset_state_locked(struct sfa28_dev *sdev)
{
	lockdep_assert_held(&sdev->mac_lock);

	/*
	 * Reset driver SoftMAC mirrors because ieee80211_restart_hw() replays
	 * start -> add_interface -> config -> sta_state -> set_key -> start_ap
	 * without invoking ops->stop() or remove_interface() first.
	 */
	sfa28_sec_clear_all_locked(sdev);
	for (int i = 0; i < SFA28_MAX_VIFS; i++)
		rcu_assign_pointer(sdev->vifs[i], NULL);
	sdev->vif_active_mask = 0;
	sdev->ap_vif_count = 0;
	sdev->sta_vif_count = 0;
	sdev->mesh_vif_count = 0;
	sdev->bcn_vif_mask = 0;
	xchg(&sdev->tim_update_mask, 0);
	sdev->mon_count = 0;
	sdev->assoc_sta_count = 0;
}
