// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * PHY microcode loading, Modem/MAC control RPCs, and Catena RF event
 * coordination for Siflower SF19A28.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/slab.h>

#include "sfa28_wifi.h"
#include "sfa28_rf.h"

static int sfa28_fw_status_to_errno(s16 st)
{
	switch (st) {
	case 0:
		return 0;
	case -2:
		return -ENOENT;
	case -5:
		return -EIO;
	case -16:
		return -EBUSY;
	case -17:
		return -EEXIST;
	case -22:
		return -EINVAL;
	case -28:
		return -ENOSPC;
	case -71:
		return -EPROTO;
	case -95:
		return -EOPNOTSUPP;
	case -110:
		return -ETIMEDOUT;
	default:
		return -EIO;
	}
}

/*
 * Executes an inline RPC and validates firmware status plus optional inline
 * response length. When @out is non-NULL and @out_len > 0, copies the inline
 * response payload into @out (or returns -EIO if truncated).
 */
static int sfa28_rpc_exec(struct sfa28_dev *sdev, u16 opcode,
			  const void *req, size_t req_len,
			  void *out, size_t out_len)
{
	struct sfa28_resp_desc resp;
	s16 st;
	int ret;

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call(sdev, opcode, req, req_len, &resp,
			     SFA28_RPC_TIMEOUT_MS);
	if (ret)
		return ret;

	st = (s16)le16_to_cpu(resp.status);
	if (st)
		return sfa28_fw_status_to_errno(st);

	if (out && out_len > 0) {
		if (le16_to_cpu(resp.inline_len) < out_len)
			return -EIO;
		memcpy(out, resp.payload, out_len);
	}
	return 0;
}

/*
 * Copies @data into a DMA-able buffer within M6251's 29-bit Host DMA window,
 * executes a `HAS_DMA_IN` RPC, and quarantines the buffer (triggering recovery
 * on latched Host DMA fault `-EIO`) if firmware failed to return ownership.
 */
static int sfa28_rpc_dma_in(struct sfa28_dev *sdev, u16 opcode,
			    const void *req, size_t req_len,
			    const void *data, size_t data_len,
			    void *out, size_t out_len)
{
	struct sfa28_resp_desc resp;
	bool ownership_returned = false;
	void *buf;
	dma_addr_t dma;
	s16 st;
	int ret;

	buf = kmemdup(data, data_len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	dma = dma_map_single(sdev->dev, buf, data_len, DMA_TO_DEVICE);
	if (dma_mapping_error(sdev->dev, dma) ||
	    (u64)dma + data_len - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, dma))
			dma_unmap_single(sdev->dev, dma, data_len,
					 DMA_TO_DEVICE);
		kfree(buf);
		return -ENOMEM;
	}

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call_dma(sdev, opcode, SFA28_CMD_FLAG_HAS_DMA_IN,
				 (u32)dma, (u32)data_len, req, req_len, &resp,
				 SFA28_RPC_TIMEOUT_MS, &ownership_returned);

	/*
	 * Quarantine the source DMA buffer if firmware failed to confirm return
	 * or reported a latched Host DMA fault (-EIO), since AXI transactions
	 * are only guaranteed quiesced after WLAN reset.
	 */
	if (!ownership_returned ||
	    (ret == 0 && (s16)le16_to_cpu(resp.status) == -EIO)) {
		sfa28_dma_quarantine(sdev, buf, dma, data_len, DMA_TO_DEVICE);
		if (ret == 0) {
			WRITE_ONCE(sdev->crashed, true);
			sfa28_schedule_recovery(sdev);
		}
	} else {
		dma_unmap_single(sdev->dev, dma, data_len, DMA_TO_DEVICE);
		kfree(buf);
	}

	if (ret)
		return ret;

	st = (s16)le16_to_cpu(resp.status);
	if (st)
		return sfa28_fw_status_to_errno(st);

	if (out && out_len > 0) {
		if (le16_to_cpu(resp.inline_len) < out_len)
			return -EIO;
		memcpy(out, resp.payload, out_len);
	}
	return 0;
}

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

int sfa28_phy_set_rx_config(struct sfa28_dev *sdev, bool enable,
			    u32 filter_flags)
{
	struct sfa28_set_rx_config_req req = {
		.enable = cpu_to_le32(enable ? 1U : 0U),
		.rx_filter_flags = cpu_to_le32(filter_flags),
	};

	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_RX_CONFIG, &req, sizeof(req),
			      NULL, 0);
}

int sfa28_phy_set_tx_config(struct sfa28_dev *sdev, bool enable,
			    u32 default_power_idx, u32 watchdog_timeout_us)
{
	struct sfa28_set_tx_config_req req = {
		.enable = cpu_to_le32(enable ? 1U : 0U),
		.default_power_idx = cpu_to_le32(default_power_idx),
		.watchdog_timeout_us = cpu_to_le32(watchdog_timeout_us),
	};

	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_TX_CONFIG, &req, sizeof(req),
			      NULL, 0);
}

int sfa28_phy_get_survey(struct sfa28_dev *sdev,
			 struct sfa28_survey_sample *sample)
{
	return sfa28_rpc_exec(sdev, SFA28_CMD_GET_SURVEY, NULL, 0,
			      sample, sizeof(*sample));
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

int sfa28_phy_set_vif(struct sfa28_dev *sdev, u8 vif_idx, u8 role,
		      const u8 *mac_addr, const u8 *mac_mask)
{
	struct sfa28_set_vif_req req;

	memset(&req, 0, sizeof(req));
	req.vif_idx = vif_idx;
	req.role = role;
	memcpy(req.mac_addr, mac_addr ? mac_addr : sdev->mac_addr, ETH_ALEN);
	if (mac_mask)
		memcpy(req.mac_mask, mac_mask, ETH_ALEN);

	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_VIF, &req, sizeof(req),
			      NULL, 0);
}

int sfa28_phy_set_bss_info(struct sfa28_dev *sdev,
			   const struct sfa28_set_bss_info_req *req)
{
	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_BSS_INFO, req, sizeof(*req),
			      NULL, 0);
}

int sfa28_phy_set_edca(struct sfa28_dev *sdev, u8 ceva_ac, u8 aifsn,
		       u8 cw_min_exp, u8 cw_max_exp, u16 txop_limit_32us)
{
	struct sfa28_set_edca_req req;

	memset(&req, 0, sizeof(req));
	req.ac = ceva_ac;
	req.aifsn = aifsn;
	req.cw_min_exp = cw_min_exp;
	req.cw_max_exp = cw_max_exp;
	req.txop_limit_32us = cpu_to_le16(txop_limit_32us);

	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_EDCA, &req, sizeof(req),
			      NULL, 0);
}

int sfa28_phy_set_beacon(struct sfa28_dev *sdev, u8 vif_idx,
			 const struct sk_buff *skb,
			 u16 tim_offset, u16 tim_len, u16 beacon_int,
			 u8 dtim_period, u32 rate_ctrl, u8 csa_count,
			 const u16 *csa_offsets, u8 flags)
{
	struct sfa28_set_beacon_req req;
	int i;

	memset(&req, 0, sizeof(req));
	req.vif_idx = vif_idx;
	if (!skb) {
		req.enable = 0;
		return sfa28_rpc_exec(sdev, SFA28_CMD_SET_BEACON,
				      &req, sizeof(req), NULL, 0);
	}

	if (skb->len < 24U || skb->len > SFA28_BCN_MAX_LEN)
		return -EINVAL;

	req.enable = 1;
	req.dtim_period = dtim_period ? dtim_period : 1;
	req.power_idx = 0;
	req.flags = flags;
	req.tim_offset = cpu_to_le16(tim_offset);
	req.tim_len = cpu_to_le16(tim_len);
	req.beacon_int = cpu_to_le16(beacon_int ? beacon_int : 100);
	req.csa_count = csa_count;
	req.rate_ctrl = cpu_to_le32(rate_ctrl);
	if (csa_offsets) {
		for (i = 0; i < SFA28_BCN_MAX_CSA_COUNTERS; i++)
			req.csa_offsets[i] = cpu_to_le16(csa_offsets[i]);
	}

	return sfa28_rpc_dma_in(sdev, SFA28_CMD_SET_BEACON, &req, sizeof(req),
				skb->data, skb->len, NULL, 0);
}

int sfa28_phy_tsf_op(struct sfa28_dev *sdev, u32 op, u64 tsf_in, u64 *tsf_out)
{
	struct sfa28_tsf_op_req req = {
		.op = cpu_to_le32(op),
		.tsf_lo = cpu_to_le32((u32)tsf_in),
		.tsf_hi = cpu_to_le32((u32)(tsf_in >> 32)),
	};
	struct sfa28_tsf_op_resp tr;
	int ret;

	ret = sfa28_rpc_exec(sdev, SFA28_CMD_TSF_OP, &req, sizeof(req),
			     &tr, sizeof(tr));
	if (ret)
		return ret;

	if (tsf_out)
		*tsf_out = ((u64)le32_to_cpu(tr.tsf_hi) << 32) |
			   le32_to_cpu(tr.tsf_lo);
	return 0;
}

int sfa28_phy_set_key(struct sfa28_dev *sdev, u8 op, u8 vif_idx, u8 sta_idx,
		      u8 key_id, u8 cipher, u8 flags, const u8 *key_data,
		      u8 key_len, u8 *hw_key_idx_out)
{
	struct sfa28_set_key_req req;
	struct sfa28_set_key_resp kr;
	int ret;

	memset(&req, 0, sizeof(req));
	req.op = op;
	req.vif_idx = vif_idx;
	req.sta_idx = sta_idx;
	req.key_id = key_id;
	req.cipher = cipher;
	req.flags = flags;
	req.key_len = key_len;
	if (key_data && key_len > 0) {
		if (key_len > sizeof(req.key))
			return -EINVAL;
		memcpy(req.key, key_data, key_len);
	}

	ret = sfa28_rpc_exec(sdev, SFA28_CMD_SET_KEY, &req, sizeof(req),
			     hw_key_idx_out ? &kr : NULL,
			     hw_key_idx_out ? sizeof(kr) : 0);
	if (ret)
		return ret;

	if (hw_key_idx_out)
		*hw_key_idx_out = kr.hw_key_idx;
	return 0;
}

int sfa28_phy_sta_add(struct sfa28_dev *sdev,
		      const struct sfa28_sta_add_req *req,
		      u8 *sta_idx_out, u8 *hw_key_idx_out)
{
	struct sfa28_sta_add_resp sr;
	int ret;

	ret = sfa28_rpc_exec(sdev, SFA28_CMD_STA_ADD, req, sizeof(*req),
			     &sr, sizeof(sr));
	if (ret)
		return ret;
	if (sr.sta_idx >= SFA28_MAX_PEERS)
		return -EIO;
	if (sta_idx_out)
		*sta_idx_out = sr.sta_idx;
	if (hw_key_idx_out)
		*hw_key_idx_out = sr.hw_key_idx;
	return 0;
}

int sfa28_phy_sta_update(struct sfa28_dev *sdev,
			 const struct sfa28_sta_update_req *req)
{
	return sfa28_rpc_exec(sdev, SFA28_CMD_STA_UPDATE, req, sizeof(*req),
			      NULL, 0);
}

int sfa28_phy_sta_del(struct sfa28_dev *sdev, u8 sta_idx, u8 vif_idx,
		      u8 *deleted_out)
{
	struct sfa28_sta_del_req req;
	struct sfa28_sta_del_resp dr;
	int ret;

	memset(&req, 0, sizeof(req));
	req.sta_idx = sta_idx;
	req.vif_idx = vif_idx;

	ret = sfa28_rpc_exec(sdev, SFA28_CMD_STA_DEL, &req, sizeof(req),
			     deleted_out ? &dr : NULL,
			     deleted_out ? sizeof(dr) : 0);
	if (ret)
		return ret;

	if (deleted_out)
		*deleted_out = dr.deleted_count;
	return 0;
}

int sfa28_phy_get_peer_summary(struct sfa28_dev *sdev,
			       struct sfa28_get_peer_summary_resp *out)
{
	struct sfa28_get_peer_info_req req;

	memset(&req, 0, sizeof(req));
	req.sta_idx = SFA28_STA_IDX_NONE;
	req.vif_idx = 0;

	return sfa28_rpc_exec(sdev, SFA28_CMD_GET_PEER_INFO, &req, sizeof(req),
			      out, sizeof(*out));
}

int sfa28_phy_get_peer_info(struct sfa28_dev *sdev, u8 sta_idx,
			    struct sfa28_get_peer_info_resp *out)
{
	struct sfa28_get_peer_info_req req;

	memset(&req, 0, sizeof(req));
	req.sta_idx = sta_idx;
	req.vif_idx = 0;

	return sfa28_rpc_exec(sdev, SFA28_CMD_GET_PEER_INFO, &req, sizeof(req),
			      out, sizeof(*out));
}

int sfa28_phy_ba_action(struct sfa28_dev *sdev, u8 action, u8 sta_idx, u8 tid,
			u8 win_size, u16 ssn, u16 timeout_tu,
			struct sfa28_ba_action_resp *out)
{
	struct sfa28_ba_action_req req;

	memset(&req, 0, sizeof(req));
	req.action = action;
	req.sta_idx = sta_idx;
	req.tid = tid;
	req.win_size = win_size;
	req.ssn = cpu_to_le16(ssn);
	req.timeout_tu = cpu_to_le16(timeout_tu);

	return sfa28_rpc_exec(sdev, SFA28_CMD_BA_ACTION, &req, sizeof(req),
			      out, out ? sizeof(*out) : 0);
}

int sfa28_phy_get_prof_stats(struct sfa28_dev *sdev, bool reset,
			     struct sfa28_prof_stats *out)
{
	struct sfa28_get_prof_stats_req req = {
		.reset = cpu_to_le32(reset ? 1U : 0U),
	};
	struct sfa28_resp_desc resp;
	bool owner_back = true;
	size_t len = sizeof(*out);
	void *raw;
	void *aligned;
	dma_addr_t dma;
	s16 st;
	int ret;

	raw = kzalloc(len + 64U, GFP_KERNEL);
	if (!raw)
		return -ENOMEM;

	aligned = PTR_ALIGN(raw, 64U);
	dma = dma_map_single(sdev->dev, aligned, len, DMA_FROM_DEVICE);
	if (dma_mapping_error(sdev->dev, dma) ||
	    (dma & 63U) != 0 ||
	    (u64)dma + len - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, dma))
			dma_unmap_single(sdev->dev, dma, len, DMA_FROM_DEVICE);
		kfree(raw);
		return -ENOMEM;
	}

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call_dma(sdev, SFA28_CMD_GET_PROF_STATS,
				 SFA28_CMD_FLAG_HAS_DMA_OUT,
				 (u32)dma, (u32)len,
				 &req, sizeof(req), &resp,
				 SFA28_RPC_TIMEOUT_MS, &owner_back);

	if (!owner_back) {
		sfa28_dma_quarantine(sdev, raw, dma, len, DMA_FROM_DEVICE);
		return ret ? ret : -EIO;
	}

	dma_unmap_single(sdev->dev, dma, len, DMA_FROM_DEVICE);
	if (ret) {
		kfree(raw);
		return ret;
	}

	st = (s16)le16_to_cpu(resp.status);
	if (st || le32_to_cpu(resp.dma_len) < len) {
		kfree(raw);
		return st ? sfa28_fw_status_to_errno(st) : -EIO;
	}

	if (out)
		memcpy(out, aligned, len);
	kfree(raw);
	return 0;
}

int sfa28_phy_set_chan_tx_power(struct sfa28_dev *sdev, bool enable, u8 count,
				const struct sfa28_chan_tx_power_table *tbl)
{
	struct sfa28_set_chan_tx_power_req req = {
		.enable = enable ? 1U : 0U,
		.count = enable ? count : 0U,
	};
	struct sfa28_resp_desc resp;
	bool owner_back = false;
	size_t len = sizeof(*tbl);
	void *raw;
	void *aligned;
	dma_addr_t dma;
	s16 st;
	int ret;

	static_assert(sizeof(struct sfa28_set_chan_tx_power_req) == 4);
	static_assert(sizeof(struct sfa28_chan_tx_power_table) == 128);
	static_assert(offsetof(struct sfa28_chan_tx_power_table, ant1) == 64);

	if (!enable)
		return sfa28_rpc_exec(sdev, SFA28_CMD_SET_CHAN_TX_POWER,
				      &req, sizeof(req), NULL, 0);

	if (!tbl)
		return -EINVAL;

	raw = kmalloc(len + 64U, GFP_KERNEL);
	if (!raw)
		return -ENOMEM;

	aligned = PTR_ALIGN(raw, 64U);
	memcpy(aligned, tbl, len);

	dma = dma_map_single(sdev->dev, aligned, len, DMA_TO_DEVICE);
	if (dma_mapping_error(sdev->dev, dma) ||
	    (dma & 63U) != 0 ||
	    (u64)dma + len - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, dma))
			dma_unmap_single(sdev->dev, dma, len, DMA_TO_DEVICE);
		kfree(raw);
		return -ENOMEM;
	}

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call_dma(sdev, SFA28_CMD_SET_CHAN_TX_POWER,
				 SFA28_CMD_FLAG_HAS_DMA_IN,
				 (u32)dma, (u32)len,
				 &req, sizeof(req), &resp,
				 SFA28_RPC_TIMEOUT_MS, &owner_back);

	if (!owner_back) {
		sfa28_dma_quarantine(sdev, raw, dma, len, DMA_TO_DEVICE);
		return ret ? ret : -EIO;
	}

	dma_unmap_single(sdev->dev, dma, len, DMA_TO_DEVICE);
	kfree(raw);
	if (ret)
		return ret;

	st = (s16)le16_to_cpu(resp.status);
	return st ? sfa28_fw_status_to_errno(st) : 0;
}
