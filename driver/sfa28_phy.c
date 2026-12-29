// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * PHY microcode loading, Modem/MAC control RPCs, and Catena RF event
 * coordination for Siflower SF19A28.
 */

#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/slab.h>

#include "sfa28_wifi.h"
#include "sfa28_rf.h"

static int sfa28_load_one_phy_ram(struct sfa28_dev *sdev, const char *fw_name,
				  u32 target, size_t max_len)
{
	const struct firmware *fw;
	struct sfa28_load_phy_ram_req req;
	struct sfa28_load_phy_ram_resp lr;
	int ret;

	ret = request_firmware(&fw, fw_name, sdev->dev);
	if (ret) {
		dev_err(sdev->dev, "failed to load %s: %d\n", fw_name, ret);
		return ret;
	}

	if (fw->size < max_len) {
		dev_err(sdev->dev, "%s truncated (%zu B < required %zu B)\n",
			fw_name, fw->size, max_len);
		release_firmware(fw);
		return -EINVAL;
	}

	req.target = cpu_to_le32(target);
	ret = sfa28_rpc_dma_in(sdev, SFA28_CMD_LOAD_PHY_RAM, &req, sizeof(req),
			       fw->data, max_len, &lr, sizeof(lr));
	release_firmware(fw);
	if (ret) {
		dev_err(sdev->dev, "CMD_LOAD_PHY_RAM(%s) failed: %d\n",
			fw_name, ret);
		return ret;
	}

	dev_dbg(sdev->dev, "loaded %s (%u B via host-dma, ticks=%u)\n",
		fw_name, le32_to_cpu(lr.bytes_written),
		le32_to_cpu(lr.elapsed_ticks));
	return 0;
}

int sfa28_phy_load_microcode(struct sfa28_dev *sdev)
{
	int ret;

	ret = sfa28_load_one_phy_ram(sdev, "ldpcram.bin", SFA28_PHY_RAM_LDPC,
				     sdev->cfg->ldpc_max_bytes);
	if (ret)
		return ret;

	return sfa28_load_one_phy_ram(sdev, sdev->cfg->agc_fw_name,
				      SFA28_PHY_RAM_AGC, 2048U);
}

static int sfa28_rf_event_cb(void *data, enum sfa28_rf_event event)
{
	struct sfa28_dev *sdev = data;
	struct sfa28_rf_event_req req;
	int ret;

	if (READ_ONCE(sdev->closing))
		return 0;

	/*
	 * Handle FATAL_RESET even during single-band recovery so a concurrent
	 * RF reset marks the in-flight boot crashed and re-queues recovery_work.
	 */
	if (event == SFA28_RF_EVENT_FATAL_RESET) {
		dev_err(sdev->dev,
			"%s: Catena RF fatal reset; scheduling band recovery\n",
			sdev->cfg->name);
		WRITE_ONCE(sdev->crashed, true);
		sfa28_schedule_recovery(sdev);
		return 0;
	}

	if (!READ_ONCE(sdev->dsp_running) || READ_ONCE(sdev->crashed) ||
	    READ_ONCE(sdev->recovering) || !READ_ONCE(sdev->phy_ready))
		return 0;

	memset(&req, 0, sizeof(req));
	switch (event) {
	case SFA28_RF_EVENT_STOP_BUSINESS:
		req.event = cpu_to_le32(SFA28_RF_EVT_STOP_BUSINESS);
		break;
	case SFA28_RF_EVENT_START_BUSINESS:
		req.event = cpu_to_le32(SFA28_RF_EVT_START_BUSINESS);
		break;
	case SFA28_RF_EVENT_TRX_RECALI:
		req.event = cpu_to_le32(SFA28_RF_EVT_TRX_RECALI);
		break;
	default:
		return 0;
	}

	mutex_lock(&sdev->mac_lock);
	if (READ_ONCE(sdev->closing) || !READ_ONCE(sdev->dsp_running) ||
	    READ_ONCE(sdev->crashed) || READ_ONCE(sdev->recovering) ||
	    !READ_ONCE(sdev->phy_ready)) {
		mutex_unlock(&sdev->mac_lock);
		return 0;
	}
	ret = sfa28_rpc_exec(sdev, SFA28_CMD_RF_EVENT, &req, sizeof(req),
			     NULL, 0);
	mutex_unlock(&sdev->mac_lock);

	if (ret) {
		dev_warn(sdev->dev, "RF event %u failed: %d\n", event, ret);
		return ret;
	}
	return 0;
}

int sfa28_phy_reinit(struct sfa28_dev *sdev)
{
	struct sfa28_phy_mac_init_req req;
	struct sfa28_rf_caps rf_caps;
	u32 rf_feat = 0;
	int ret;

	sdev->cur_prim20 = sdev->cfg->default_freq;
	sdev->cur_center1 = sdev->cfg->default_freq;
	sdev->cur_bw = SFA28_BW_20;
	sdev->cur_filter_flags = SFA28_RX_FILTER_MONITOR |
				 SFA28_RX_FILTER_ACCEPT_CONTROL |
				 SFA28_RX_FILTER_ACCEPT_OTHER_BSS;

	ret = sfa28_rf_get_caps(sdev->rf_phy, &rf_caps);
	if (ret) {
		dev_err(sdev->dev, "sfa28_rf_get_caps failed: %d\n", ret);
		return ret;
	}
	if (rf_caps.ext_pa_lb)
		rf_feat |= SFA28_RF_FEAT_EXPA_LB;
	if (rf_caps.ext_pa_hb)
		rf_feat |= SFA28_RF_FEAT_EXPA_HB;
	if (rf_caps.dual_cal)
		rf_feat |= SFA28_RF_FEAT_DUAL_CAL;
	sdev->rf_features = rf_feat;
	sdev->rf_base_gain = (sdev->cfg->band == SFA28_BAND_HB) ?
			     rf_caps.hb_base_gain : rf_caps.lb_base_gain;

	memset(&req, 0, sizeof(req));
	req.rf_features = cpu_to_le32(rf_feat);
	req.init_prim20_freq = cpu_to_le16(sdev->cur_prim20);
	req.init_center1_freq = cpu_to_le16(sdev->cur_center1);
	req.init_bw = sdev->cur_bw;
	memcpy(req.mac_addr, sdev->mac_addr, ETH_ALEN);
	req.rf_base_gain = SFA28_RF_BASE_GAIN_VALID |
			   (sdev->rf_base_gain & SFA28_RF_BASE_GAIN_MASK);
	req.rx_filter_flags = cpu_to_le32(sdev->cur_filter_flags);

	ret = sfa28_rpc_exec(sdev, SFA28_CMD_PHY_MAC_INIT, &req, sizeof(req),
			     &sdev->hw_info, sizeof(sdev->hw_info));
	if (ret) {
		dev_err(sdev->dev, "CMD_PHY_MAC_INIT failed: %d\n", ret);
		return ret;
	}

	sdev->max_tx_mpdu_len = le16_to_cpu(sdev->hw_info.max_tx_mpdu_len);
	sdev->max_rx_mpdu_len = le16_to_cpu(sdev->hw_info.max_rx_mpdu_len);
	sdev->shram_tx_be_bytes = le32_to_cpu(sdev->hw_info.shram_tx_be_bytes);
	if (!sdev->max_tx_mpdu_len)
		sdev->max_tx_mpdu_len = (sdev->cfg->band == SFA28_BAND_HB) ?
					7991U : 4095U;
	if (!sdev->max_rx_mpdu_len)
		sdev->max_rx_mpdu_len = (sdev->cfg->band == SFA28_BAND_HB) ?
					7991U : 4091U;
	WRITE_ONCE(sdev->phy_ready, true);

	ret = sfa28_cal_push_channel_locked(sdev, sdev->cur_prim20);
	if (ret)
		dev_warn(sdev->dev,
			 "%s: initial TX power cal push failed: %d\n",
			 sdev->cfg->name, ret);

	dev_info(sdev->dev, "PHY/MAC ready (%s): mac=%pM\n",
		 sdev->cfg->name, sdev->mac_addr);
	dev_dbg(sdev->dev,
		"%s: mac_v1=0x%08x hdmcfg=0x%08x hdmver=0x%08x riu=0x%08x rf_feat=0x%x max_mpdu=%u/%u tx_be=%u\n",
		sdev->cfg->name,
		le32_to_cpu(sdev->hw_info.mac_ver1),
		le32_to_cpu(sdev->hw_info.mdm_hdmconfig),
		le32_to_cpu(sdev->hw_info.mdm_hdmversion),
		le32_to_cpu(sdev->hw_info.riu_version),
		rf_feat, sdev->max_tx_mpdu_len, sdev->max_rx_mpdu_len,
		sdev->shram_tx_be_bytes);
	return 0;
}

int sfa28_phy_init(struct sfa28_dev *sdev)
{
	int ret;

	/*
	 * Register the RF event callback before initializing PHY/MAC (outside
	 * mac_lock, preserving state_lock -> mac_lock order) so an RF IRQ can
	 * serialize behind mac_lock once init starts. Single-band crash
	 * recovery keeps the registration active.
	 */
	if (!sdev->rf_registered) {
		ret = sfa28_rf_register_client(sdev->rf_phy, sfa28_rf_event_cb,
					       sdev);
		if (ret) {
			dev_err(sdev->dev,
				"sfa28_rf_register_client failed: %d\n", ret);
			return ret;
		}
		sdev->rf_registered = true;
	}

	mutex_lock(&sdev->mac_lock);
	ret = sfa28_phy_reinit(sdev);
	mutex_unlock(&sdev->mac_lock);
	if (ret) {
		sfa28_phy_fini(sdev);
		return ret;
	}
	return 0;
}

void sfa28_phy_fini(struct sfa28_dev *sdev)
{
	if (sdev->rf_registered) {
		sfa28_rf_unregister_client(sdev->rf_phy);
		sdev->rf_registered = false;
	}
	WRITE_ONCE(sdev->phy_ready, false);
}

int sfa28_phy_set_channel(struct sfa28_dev *sdev, u16 prim20, u16 center1,
			  u16 center2, u8 bw,
			  struct sfa28_survey_sample *previous)
{
	struct sfa28_set_channel_req req;
	struct sfa28_set_channel_resp resp;
	int ret;

	memset(&req, 0, sizeof(req));
	req.prim20_freq = cpu_to_le16(prim20);
	req.center1_freq = cpu_to_le16(center1);
	req.center2_freq = cpu_to_le16(center2);
	req.bw = bw;

	ret = sfa28_rpc_exec(sdev, SFA28_CMD_SET_CHANNEL, &req, sizeof(req),
			     &resp, sizeof(resp));
	if (ret)
		return ret;

	*previous = resp.previous;
	sdev->cur_prim20 = prim20;
	sdev->cur_center1 = center1;
	sdev->cur_bw = bw;

	ret = sfa28_cal_push_channel_locked(sdev, prim20);
	if (ret)
		dev_warn(sdev->dev,
			 "%s: TX power cal push for %u MHz failed: %d\n",
			 sdev->cfg->name, prim20, ret);
	return 0;
}
