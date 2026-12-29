// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Coordinate mac80211 BA sessions with firmware and host queues.
 */

#include <linux/etherdevice.h>

#include "sfa28_mac.h"

int sfa28_ops_ampdu_action(struct ieee80211_hw *hw,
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
		ret = sfa28_fw_ba_action(sdev, SFA28_BA_ACTION_RX_START,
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
		ret = sfa28_fw_ba_action(sdev, SFA28_BA_ACTION_RX_STOP,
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
		ret = sfa28_fw_ba_action(sdev, SFA28_BA_ACTION_TX_START,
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
		ret = sfa28_fw_ba_action(sdev, SFA28_BA_ACTION_TX_OPERATIONAL,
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
		ret = sfa28_fw_ba_action(sdev, action, sta_idx, (u8)tid,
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
