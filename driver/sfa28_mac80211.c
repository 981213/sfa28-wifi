// SPDX-License-Identifier: GPL-2.0-only
/*
 * mac80211 wiphy registration, band capability tables, and ieee80211_ops
 * for Siflower SF19A28.
 */

#include <linux/build_bug.h>
#include <linux/etherdevice.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

struct sfa28_mac_priv {
	struct sfa28_dev *sdev;
};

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

	sband->ht_cap.ht_supported = true;
	sband->ht_cap.cap = IEEE80211_HT_CAP_LDPC_CODING |
			    IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
			    IEEE80211_HT_CAP_SGI_20 |
			    IEEE80211_HT_CAP_SGI_40 |
			    (1U << IEEE80211_HT_CAP_RX_STBC_SHIFT);
	sband->ht_cap.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	sband->ht_cap.ampdu_density = IEEE80211_HT_MPDU_DENSITY_4;
	sband->ht_cap.mcs.rx_mask[0] = 0xFF;
	sband->ht_cap.mcs.rx_mask[1] = 0xFF;
	sband->ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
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

	sband->ht_cap.ht_supported = true;
	sband->ht_cap.cap = IEEE80211_HT_CAP_LDPC_CODING |
			    IEEE80211_HT_CAP_SUP_WIDTH_20_40 |
			    IEEE80211_HT_CAP_SGI_20 |
			    IEEE80211_HT_CAP_SGI_40 |
			    (1U << IEEE80211_HT_CAP_RX_STBC_SHIFT);
	sband->ht_cap.ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
	sband->ht_cap.ampdu_density = IEEE80211_HT_MPDU_DENSITY_4;
	sband->ht_cap.mcs.rx_mask[0] = 0xFF;
	sband->ht_cap.mcs.rx_mask[1] = 0xFF;
	sband->ht_cap.mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;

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

	sfa28_tx_submit(priv->sdev, skb);
}

static int sfa28_ops_start(struct ieee80211_hw *hw)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	int ret;

	mutex_lock(&sdev->mac_lock);
	if (!sdev->phy_ready || READ_ONCE(sdev->crashed)) {
		mutex_unlock(&sdev->mac_lock);
		return -EIO;
	}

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
		bool rx_q = !READ_ONCE(sdev->crashed) &&
			    (sfa28_phy_set_rx_config(sdev, false,
						     sdev->cur_filter_flags) == 0);
		sfa28_tx_quiesce_submit(sdev);
		sfa28_ipc_tx_irq_disable(sdev);
		sfa28_rx_stop(sdev, rx_q);
		sfa28_tx_stop(sdev, true);
		mutex_unlock(&sdev->mac_lock);
		return ret;
	}

	ret = sfa28_phy_set_tx_config(sdev, true, 0,
				      SFA28_TX_DEFAULT_WATCHDOG_US);
	if (ret) {
		bool tx_q = !READ_ONCE(sdev->crashed) &&
			    (sfa28_phy_set_tx_config(sdev, false, 0, 0) == 0);
		bool rx_q = !READ_ONCE(sdev->crashed) &&
			    (sfa28_phy_set_rx_config(sdev, false,
						     sdev->cur_filter_flags) == 0);
		sfa28_tx_quiesce_submit(sdev);
		sfa28_ipc_tx_irq_disable(sdev);
		sfa28_rx_stop(sdev, rx_q);
		sfa28_tx_stop(sdev, tx_q);
	}
	mutex_unlock(&sdev->mac_lock);
	return ret;
}

static void sfa28_ops_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct sfa28_mac_priv *priv = hw->priv;
	struct sfa28_dev *sdev = priv->sdev;
	bool tx_quiesced = false;
	bool rx_quiesced = false;
	bool tx_was_running, rx_was_running;

	mutex_lock(&sdev->mac_lock);
	tx_was_running = READ_ONCE(sdev->tx.running);
	rx_was_running = READ_ONCE(sdev->rx.running);

	if (tx_was_running) {
		sfa28_tx_quiesce_submit(sdev);
		if (READ_ONCE(sdev->dsp_running) && !READ_ONCE(sdev->crashed))
			tx_quiesced = (sfa28_phy_set_tx_config(sdev, false, 0, 0) == 0);
	}
	if (rx_was_running) {
		if (READ_ONCE(sdev->dsp_running) && !READ_ONCE(sdev->crashed))
			rx_quiesced = (sfa28_phy_set_rx_config(sdev, false,
							       sdev->cur_filter_flags) == 0);
	}

	/* Disable shared NAPI via sfa28_rx_stop() BEFORE tearing down TX rings. */
	if (tx_was_running)
		sfa28_ipc_tx_irq_disable(sdev);
	if (rx_was_running)
		sfa28_rx_stop(sdev, rx_quiesced);
	if (tx_was_running)
		sfa28_tx_stop(sdev, tx_quiesced);
	mutex_unlock(&sdev->mac_lock);
}

static int sfa28_ops_add_interface(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif)
{
	if (vif->type != NL80211_IFTYPE_MONITOR)
		return -EOPNOTSUPP;
	return 0;
}

static void sfa28_ops_remove_interface(struct ieee80211_hw *hw,
				       struct ieee80211_vif *vif)
{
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
		ret = sfa28_phy_set_channel(sdev, prim20, center1, center2, bw);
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
	u32 filter = SFA28_RX_FILTER_MONITOR |
		     SFA28_RX_FILTER_ACCEPT_CONTROL |
		     SFA28_RX_FILTER_ACCEPT_OTHER_BSS;

	*total_flags &= FIF_ALLMULTI | FIF_FCSFAIL | FIF_PLCPFAIL |
			FIF_CONTROL | FIF_OTHER_BSS | FIF_BCN_PRBRESP_PROMISC |
			FIF_PROBE_REQ;

	if (*total_flags & (FIF_FCSFAIL | FIF_PLCPFAIL))
		filter |= SFA28_RX_FILTER_ACCEPT_FCS_ERR;

	mutex_lock(&sdev->mac_lock);
	sdev->cur_filter_flags = filter;
	if (sdev->phy_ready && READ_ONCE(sdev->rx.running) &&
	    !READ_ONCE(sdev->crashed))
		sfa28_phy_set_rx_config(sdev, true, filter);
	mutex_unlock(&sdev->mac_lock);
}

static const struct ieee80211_ops sfa28_mac80211_ops = {
	.tx = sfa28_ops_tx,
	.wake_tx_queue = ieee80211_handle_wake_tx_queue,
	.start = sfa28_ops_start,
	.stop = sfa28_ops_stop,
	.add_interface = sfa28_ops_add_interface,
	.remove_interface = sfa28_ops_remove_interface,
	.config = sfa28_ops_config,
	.configure_filter = sfa28_ops_configure_filter,
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
};

int sfa28_mac80211_register(struct sfa28_dev *sdev)
{
	struct ieee80211_hw *hw;
	struct sfa28_mac_priv *priv;
	struct ieee80211_supported_band *sband;
	struct ieee80211_channel *chans;
	int ret;

	hw = ieee80211_alloc_hw(sizeof(*priv), &sfa28_mac80211_ops);
	if (!hw)
		return -ENOMEM;

	priv = hw->priv;
	priv->sdev = sdev;
	sdev->hw = hw;

	SET_IEEE80211_DEV(hw, sdev->dev);
	SET_IEEE80211_PERM_ADDR(hw, sdev->mac_addr);

	hw->queues = 4;
	hw->max_rates = 4;
	hw->max_rate_tries = 7;
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_MONITOR);
	hw->wiphy->flags |= WIPHY_FLAG_HAS_CHANNEL_SWITCH;

	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, RX_INCLUDES_FCS);
	ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
	ieee80211_hw_set(hw, SUPPORTS_PER_STA_GTK);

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

	ret = ieee80211_register_hw(hw);
	if (ret) {
		dev_err(sdev->dev, "ieee80211_register_hw failed: %d\n", ret);
		goto err_free_hw;
	}
	sdev->hw_registered = true;

	dev_info(sdev->dev, "registered mac80211 monitor PHY %s (%s)\n",
		 wiphy_name(hw->wiphy), sdev->cfg->name);
	return 0;

err_free_hw:
	ieee80211_free_hw(hw);
	sdev->hw = NULL;
	return ret;
}

void sfa28_mac80211_unregister(struct sfa28_dev *sdev)
{
	if (sdev->hw_registered) {
		ieee80211_unregister_hw(sdev->hw);
		sdev->hw_registered = false;
	}
}

void sfa28_mac80211_free(struct sfa28_dev *sdev)
{
	if (sdev->hw) {
		ieee80211_free_hw(sdev->hw);
		sdev->hw = NULL;
	}
}
