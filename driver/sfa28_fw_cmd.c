// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Encode MAC, peer and diagnostic firmware commands.
 */

#include <linux/etherdevice.h>

#include "sfa28_wifi.h"

int sfa28_fw_set_rx_config(struct sfa28_dev *sdev, bool enable,
			   u32 filter_flags)
{
	struct sfa28_set_rx_config_req req = {
		.enable = cpu_to_le32(enable ? 1U : 0U),
		.rx_filter_flags = cpu_to_le32(filter_flags),
	};

	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_RX_CONFIG, &req, sizeof(req),
			      NULL, 0);
}

int sfa28_fw_set_tx_config(struct sfa28_dev *sdev, bool enable,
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

int sfa28_fw_get_survey(struct sfa28_dev *sdev,
			struct sfa28_survey_sample *sample)
{
	return sfa28_rpc_exec(sdev, SFA28_CMD_GET_SURVEY, NULL, 0,
			      sample, sizeof(*sample));
}

int sfa28_fw_set_vif(struct sfa28_dev *sdev, u8 vif_idx, u8 role,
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

int sfa28_fw_set_bss_info(struct sfa28_dev *sdev,
			  const struct sfa28_set_bss_info_req *req)
{
	return sfa28_rpc_exec(sdev, SFA28_CMD_SET_BSS_INFO, req, sizeof(*req),
			      NULL, 0);
}

int sfa28_fw_set_edca(struct sfa28_dev *sdev, u8 ceva_ac, u8 aifsn,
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

int sfa28_fw_set_beacon(struct sfa28_dev *sdev, u8 vif_idx,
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

int sfa28_fw_tsf_op(struct sfa28_dev *sdev, u32 op, u64 tsf_in, u64 *tsf_out)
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

int sfa28_fw_set_key(struct sfa28_dev *sdev, u8 op, u8 vif_idx, u8 sta_idx,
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

int sfa28_fw_sta_add(struct sfa28_dev *sdev,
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

int sfa28_fw_sta_update(struct sfa28_dev *sdev,
			const struct sfa28_sta_update_req *req)
{
	return sfa28_rpc_exec(sdev, SFA28_CMD_STA_UPDATE, req, sizeof(*req),
			      NULL, 0);
}

int sfa28_fw_sta_del(struct sfa28_dev *sdev, u8 sta_idx, u8 vif_idx,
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

int sfa28_fw_get_peer_summary(struct sfa28_dev *sdev,
			      struct sfa28_get_peer_summary_resp *out)
{
	struct sfa28_get_peer_info_req req;

	memset(&req, 0, sizeof(req));
	req.sta_idx = SFA28_STA_IDX_NONE;
	req.vif_idx = 0;

	return sfa28_rpc_exec(sdev, SFA28_CMD_GET_PEER_INFO, &req, sizeof(req),
			      out, sizeof(*out));
}

int sfa28_fw_get_peer_info(struct sfa28_dev *sdev, u8 sta_idx,
			   struct sfa28_get_peer_info_resp *out)
{
	struct sfa28_get_peer_info_req req;

	memset(&req, 0, sizeof(req));
	req.sta_idx = sta_idx;
	req.vif_idx = 0;

	return sfa28_rpc_exec(sdev, SFA28_CMD_GET_PEER_INFO, &req, sizeof(req),
			      out, sizeof(*out));
}

int sfa28_fw_ba_action(struct sfa28_dev *sdev, u8 action, u8 sta_idx, u8 tid,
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

int sfa28_fw_get_prof_stats(struct sfa28_dev *sdev, bool reset,
			    struct sfa28_prof_stats *out)
{
	struct sfa28_get_prof_stats_req req = {
		.reset = cpu_to_le32(reset ? 1U : 0U),
	};

	return sfa28_rpc_aligned(sdev, SFA28_CMD_GET_PROF_STATS, &req, sizeof(req),
				 NULL, out, sizeof(*out));
}

int sfa28_fw_set_chan_tx_power(struct sfa28_dev *sdev, bool enable, u8 count,
			       const struct sfa28_chan_tx_power_table *tbl)
{
	struct sfa28_set_chan_tx_power_req req = {
		.enable = enable ? 1U : 0U,
		.count = enable ? count : 0U,
	};

	static_assert(sizeof(struct sfa28_set_chan_tx_power_req) == 4);
	static_assert(sizeof(struct sfa28_chan_tx_power_table) == 128);
	static_assert(offsetof(struct sfa28_chan_tx_power_table, ant1) == 64);

	if (!enable)
		return sfa28_rpc_exec(sdev, SFA28_CMD_SET_CHAN_TX_POWER,
				      &req, sizeof(req), NULL, 0);

	if (!tbl)
		return -EINVAL;
	return sfa28_rpc_aligned(sdev, SFA28_CMD_SET_CHAN_TX_POWER, &req, sizeof(req),
				 tbl, NULL, sizeof(*tbl));
}
