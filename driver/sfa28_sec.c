// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Thin mac80211 set_key offload and firmware-authoritative peer/key debugfs
 * formatting for Siflower SF19A28.
 *
 * All MAC Core v10 Key Storage RAM slot allocation (`0..15` VIF GTKs, `16..78`
 * peer slots = `16 + sta_idx`, `79` permanently-NULL sentinel) is owned by
 * firmware's PeerTable. The host only passes `(vif_idx, sta_idx | NONE, keyidx)`
 * and keeps lightweight `ieee80211_key_conf *` guards to prevent stale
 * `DISABLE_KEY(old_key)` calls during PTK/GTK rekey from wiping a newly
 * installed replacement key.
 */

#include <linux/etherdevice.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

void sfa28_sec_init(struct sfa28_dev *sdev)
{
	u32 i;

	for (i = 0; i < SFA28_MAX_PEERS; i++)
		RCU_INIT_POINTER(sdev->peers[i], NULL);
}

void sfa28_sec_clear_all_locked(struct sfa28_dev *sdev)
{
	u32 i;

	lockdep_assert_held(&sdev->mac_lock);

	for (i = 0; i < SFA28_MAX_VIFS; i++) {
		struct ieee80211_vif *vif = sfa28_vif_locked(sdev, i);
		struct sfa28_vif *svif;
		int k;

		if (!vif)
			continue;
		svif = sfa28_vif_priv(vif);
		for (k = 0; k < ARRAY_SIZE(svif->gtk_conf); k++)
			WRITE_ONCE(svif->gtk_conf[k], NULL);
	}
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

	if (sdev->phy_ready && READ_ONCE(sdev->dsp_running) &&
	    !READ_ONCE(sdev->crashed)) {
		int ret = sfa28_tx_drain_security(sdev);

		if (!ret)
			ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_CLEAR_ALL, 0,
						SFA28_STA_IDX_NONE, 0,
						SFA28_KEY_CIPHER_NULL, 0,
						NULL, 0, NULL);
		if (ret)
			sfa28_tx_retire_failed(sdev, ret);
	}
}

static int sfa28_delete_gtk_locked(struct sfa28_dev *sdev, struct sfa28_vif *svif,
				   const struct ieee80211_key_conf *key)
{
	u8 hw_slot = SFA28_KEY_IDX_NONE;
	int ret;

	WRITE_ONCE(svif->gtk_conf[key->keyidx], NULL);
	if (!sdev->phy_ready || !READ_ONCE(sdev->dsp_running) ||
	    READ_ONCE(sdev->crashed))
		return 0;

	ret = sfa28_tx_drain_key(sdev, svif->vif_idx, key);
	if (ret)
		return ret;
	ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_DEL, svif->vif_idx,
				SFA28_STA_IDX_NONE, key->keyidx,
				SFA28_KEY_CIPHER_NULL, 0, NULL, 0, &hw_slot);
	dev_dbg(sdev->dev,
		"%s: removed HW CCMP-128 GTK vif=%u slot=%u keyidx=%u (ret=%d)\n",
		sdev->cfg->name, svif->vif_idx, hw_slot, key->keyidx, ret);
	return ret;
}

void sfa28_sec_clear_vif_locked(struct sfa28_dev *sdev, struct ieee80211_vif *vif)
{
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	int i;

	lockdep_assert_held(&sdev->mac_lock);
	for (i = 0; i < ARRAY_SIZE(svif->gtk_conf); i++) {
		int ret;

		if (!svif->gtk_conf[i])
			continue;
		ret = sfa28_delete_gtk_locked(sdev, svif, svif->gtk_conf[i]);
		if (ret)
			sfa28_tx_retire_failed(sdev, ret);
	}
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *sta;
		struct sfa28_sta *ssta;

		sta = rcu_dereference_protected(sdev->peers[i],
						lockdep_is_held(&sdev->mac_lock));
		if (!sta)
			continue;
		ssta = (struct sfa28_sta *)sta->drv_priv;
		if (ssta->vif_idx != svif->vif_idx)
			continue;
		if (ssta->assoc && sdev->assoc_sta_count)
			sdev->assoc_sta_count--;
		sfa28_sta_remove_locked(sdev, sta);
	}
}

void sfa28_sec_flush_deferred_ptk_locked(struct sfa28_dev *sdev,
					 struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 sta_idx = READ_ONCE(ssta->sta_idx);
	u8 hw_slot = SFA28_KEY_IDX_NONE;
	int ret;

	lockdep_assert_held(&sdev->mac_lock);

	if (!ssta->ptk_hw_loaded || ssta->ptk_conf)
		return;

	if (sta_idx < SFA28_MAX_PEERS && sdev->phy_ready &&
	    READ_ONCE(sdev->dsp_running) && !READ_ONCE(sdev->crashed)) {
		ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_DEL, ssta->vif_idx,
					sta_idx, ssta->ptk_keyidx,
					SFA28_KEY_CIPHER_NULL,
					SFA28_KEY_FLAG_PAIRWISE, NULL, 0,
					&hw_slot);
		if (ret && ret != -ENOENT)
			sfa28_tx_retire_failed(sdev, ret);
		dev_dbg(sdev->dev,
			"%s: flushed deferred HW CCMP-128 PTK sta_idx=%u slot=%u keyidx=%u peer=%pM (ret=%d)\n",
			sdev->cfg->name, sta_idx, hw_slot, ssta->ptk_keyidx,
			sta->addr, ret);
	}
	ssta->ptk_hw_loaded = false;
}

int sfa28_sec_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		      struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		      struct ieee80211_key_conf *key)
{
	struct sfa28_dev *sdev = sfa28_hw_to_dev(hw);
	struct sfa28_vif *svif = sfa28_vif_priv(vif);
	bool pairwise = !!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE);
	struct sfa28_sta *ssta = sta ? (struct sfa28_sta *)sta->drv_priv : NULL;
	u8 hw_slot = SFA28_KEY_IDX_NONE;
	int ret = 0;

	/*
	 * Offload AES-CCMP-128 in Key Storage RAM. Authorize mac80211 software
	 * crypto (return 1) only for BIP suites (Protected=0 broadcast mgmt
	 * frames), so IEEE80211_HW_SW_CRYPTO_CONTROL rejects unsupported or
	 * exhausted Protected=1 keys cleanly instead of falling back to broken
	 * SW crypto (MAC HW v10 drops Protected=1 frames matching cType=NULL).
	 */
	switch (key->cipher) {
	case WLAN_CIPHER_SUITE_AES_CMAC:
	case WLAN_CIPHER_SUITE_BIP_CMAC_256:
	case WLAN_CIPHER_SUITE_BIP_GMAC_128:
	case WLAN_CIPHER_SUITE_BIP_GMAC_256:
		return (cmd == DISABLE_KEY) ? 0 : 1;
	case WLAN_CIPHER_SUITE_CCMP:
		if (key->keylen != 16)
			return -EOPNOTSUPP;
		break;
	default:
		return -EOPNOTSUPP;
	}

	if (key->keyidx < 0 || key->keyidx >= 4)
		return -EOPNOTSUPP;

	/*
	 * Per-STA group keys (802.11s neighbor RX MGTKs) are offloaded into
	 * firmware-allocated Key RAM default-key VLAN groups (`0..=3`),
	 * keeping hardware auto-decryption enabled with zero RX filter changes.
	 */
	if (sta && !pairwise && vif->type != NL80211_IFTYPE_MESH_POINT)
		return -EOPNOTSUPP;

	mutex_lock(&sdev->mac_lock);
	if (!READ_ONCE(sdev->phy_ready) || READ_ONCE(sdev->crashed) ||
	    READ_ONCE(sdev->recovering)) {
		mutex_unlock(&sdev->mac_lock);
		return (cmd == DISABLE_KEY) ? 0 : -EIO;
	}

	if (!sfa28_vif_active(sdev, vif) ||
	    (sta && (!ssta || ssta->vif_idx != svif->vif_idx))) {
		mutex_unlock(&sdev->mac_lock);
		return cmd == DISABLE_KEY ? 0 : -EINVAL;
	}

	if (cmd == SET_KEY) {
		u8 key_flags = 0;
		u8 sta_idx = SFA28_STA_IDX_NONE;
		u8 vif_idx = svif->vif_idx;
		bool per_sta_gtk = sta && !pairwise;

		if (sta) {
			sta_idx = READ_ONCE(ssta->sta_idx);
			if (sta_idx >= SFA28_MAX_PEERS) {
				mutex_unlock(&sdev->mac_lock);
				return -ENOENT;
			}
		}
		if (pairwise) {
			key_flags |= SFA28_KEY_FLAG_PAIRWISE;
			if (key->flags & IEEE80211_KEY_FLAG_SPP_AMSDU)
				key_flags |= SFA28_KEY_FLAG_SPP_AMSDU;
		}

		/* A same-slot replacement must go through DISABLE_KEY first. */
		if (pairwise ? ssta->ptk_conf :
		    (per_sta_gtk ? ssta->mgtk_conf[key->keyidx] :
				   svif->gtk_conf[key->keyidx])) {
			mutex_unlock(&sdev->mac_lock);
			return -EBUSY;
		}
		ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_ADD, vif_idx,
					sta_idx, key->keyidx,
					SFA28_KEY_CIPHER_CCMP_128, key_flags,
					key->key, key->keylen, &hw_slot);
		if (ret) {
			mutex_unlock(&sdev->mac_lock);
			return ret;
		}

		key->hw_key_idx = hw_slot;
		if (pairwise) {
			/* A loaded PTK without a config was deferred by DISABLE_KEY. */
			if (ssta->ptk_hw_loaded && ssta->ptk_slot == hw_slot)
				ssta->ptk_rekeys++;
			ssta->ptk_slot = hw_slot;
			WRITE_ONCE(ssta->ptk_conf, key);
			ssta->ptk_hw_loaded = true;
			ssta->ptk_keyidx = key->keyidx;
		} else if (per_sta_gtk) {
			WRITE_ONCE(ssta->mgtk_conf[key->keyidx], key);
		} else {
			WRITE_ONCE(svif->gtk_conf[key->keyidx], key);
		}

		/*
		 * Request mac80211 to generate and prepend the 8-byte CCMP IV
		 * header while hardware computes/appends the 8-byte MIC on TX.
		 */
		key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV;

		if (pairwise)
			dev_dbg(sdev->dev,
				"%s: installed HW CCMP-128 PTK sta_idx=%u slot=%u keyidx=%u peer=%pM\n",
				sdev->cfg->name, sta_idx, hw_slot,
				key->keyidx, sta->addr);
		else
			dev_dbg(sdev->dev,
				"%s: installed HW CCMP-128 GTK vif=%u slot=%u keyidx=%u\n",
				sdev->cfg->name, vif_idx, hw_slot,
				key->keyidx);
	} else {
		if (pairwise) {
			u8 sta_idx;

			sta_idx = READ_ONCE(ssta->sta_idx);
			if (sta_idx < SFA28_MAX_PEERS && ssta->ptk_conf == key) {
				/* Old IVs, including firmware retries, must use the old PTK. */
				WRITE_ONCE(ssta->ptk_conf, NULL);
				ret = sfa28_tx_drain_key(sdev, svif->vif_idx, key);
				sfa28_tx_purge_sta_filtered(sdev, sta);
				if (ret)
					goto retire_err;
				/*
				 * MT76-style in-place PTK0 replacement: while the
				 * peer remains associated, keep the old PTK in
				 * Key RAM slot `16 + sta_idx` rather than
				 * reverting to cType=NULL. In-flight MAC HW
				 * frames never hit a plaintext gap, and the
				 * immediately following SET_KEY overwrites the
				 * slot atomically in HW_ACTIVE. If the peer
				 * instead disassociates, sta_state flushes it.
				 */
				if (ssta->assoc) {
					dev_dbg(sdev->dev,
						"%s: removed HW CCMP-128 PTK sta_idx=%u slot=%u keyidx=%u peer=%pM (deferred in-place, ret=0)\n",
						sdev->cfg->name, sta_idx,
						key->hw_key_idx, key->keyidx,
						sta->addr);
				} else {
					ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_DEL,
								ssta->vif_idx, sta_idx,
								key->keyidx,
								SFA28_KEY_CIPHER_NULL,
								SFA28_KEY_FLAG_PAIRWISE,
								NULL, 0, &hw_slot);
					ssta->ptk_hw_loaded = false;
					dev_dbg(sdev->dev,
						"%s: removed HW CCMP-128 PTK sta_idx=%u slot=%u keyidx=%u peer=%pM (ret=%d)\n",
						sdev->cfg->name, sta_idx, hw_slot,
						key->keyidx, sta->addr, ret);
				}
			}
		} else if (sta && ssta->mgtk_conf[key->keyidx] == key) {
			u8 sta_idx = READ_ONCE(ssta->sta_idx);

			WRITE_ONCE(ssta->mgtk_conf[key->keyidx], NULL);
			if (sta_idx < SFA28_MAX_PEERS && sdev->phy_ready &&
			    READ_ONCE(sdev->dsp_running) &&
			    !READ_ONCE(sdev->crashed))
				ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_DEL,
							ssta->vif_idx, sta_idx,
							key->keyidx,
							SFA28_KEY_CIPHER_NULL,
							0, NULL, 0, &hw_slot);
		} else if (!sta && svif->gtk_conf[key->keyidx] == key) {
			ret = sfa28_delete_gtk_locked(sdev, svif, key);
		}
retire_err:
		if (ret)
			sfa28_tx_retire_failed(sdev, ret);
	}

	mutex_unlock(&sdev->mac_lock);

	/* Synchronize any active NAPI RX poll after pairwise key transition. */
	if (pairwise && !ret && READ_ONCE(sdev->rx.running))
		napi_synchronize(&sdev->rx.napi);

	return ret;
}

void sfa28_sec_dump_keys(struct sfa28_dev *sdev, struct seq_file *s)
{
	struct sfa28_get_peer_summary_resp sum;
	struct sfa28_get_peer_info_resp *info;
	struct {
		bool is_mgtk;
		u8 vif_idx;
		u8 sta_idx;
		u8 addr[ETH_ALEN];
	} slot_owner[SFA28_MAX_VIFS * 4] = {};
	u32 ptk_count = 0, gtk_count = 0, i, v, k;
	u64 mask;
	int ret;

	info = kcalloc(SFA28_MAX_PEERS, sizeof(*info), GFP_KERNEL);
	if (!info) {
		seq_printf(s, "band=%s err=-12\n", sdev->cfg->name);
		return;
	}

	mutex_lock(&sdev->mac_lock);
	if (!sdev->phy_ready || !READ_ONCE(sdev->dsp_running) ||
	    READ_ONCE(sdev->crashed)) {
		mutex_unlock(&sdev->mac_lock);
		kfree(info);
		seq_printf(s, "band=%s active_keys=0 null_slot=%u\n",
			   sdev->cfg->name, SFA28_KEY_IDX_NULL_SLOT);
		return;
	}

	ret = sfa28_phy_get_peer_summary(sdev, &sum);
	if (ret) {
		mutex_unlock(&sdev->mac_lock);
		kfree(info);
		seq_printf(s, "band=%s err=%d\n", sdev->cfg->name, ret);
		return;
	}

	for (v = 0; v < SFA28_MAX_VIFS; v++) {
		for (k = 0; k < 4; k++) {
			if (sum.vif_gtk_cipher[v][k] != SFA28_KEY_CIPHER_NULL)
				gtk_count++;
		}
	}

	mask = ((u64)le32_to_cpu(sum.active_mask_hi) << 32) |
	       le32_to_cpu(sum.active_mask_lo);
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *sta;

		sta = rcu_dereference_protected(sdev->peers[i],
						lockdep_is_held(&sdev->mac_lock));
		if (sta) {
			struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

			for (k = 0; k < 4; k++) {
				const struct ieee80211_key_conf *kc = ssta->mgtk_conf[k];

				if (kc && kc->hw_key_idx < ARRAY_SIZE(slot_owner)) {
					slot_owner[kc->hw_key_idx].is_mgtk = true;
					slot_owner[kc->hw_key_idx].vif_idx = ssta->vif_idx;
					slot_owner[kc->hw_key_idx].sta_idx = (u8)i;
					ether_addr_copy(slot_owner[kc->hw_key_idx].addr,
							sta->addr);
				}
			}
		}
		if (!(mask & BIT_ULL(i)))
			continue;
		if (sfa28_phy_get_peer_info(sdev, (u8)i, &info[ptk_count]) == 0 &&
		    info[ptk_count].ptk_cipher != SFA28_KEY_CIPHER_NULL)
			ptk_count++;
	}
	mutex_unlock(&sdev->mac_lock);

	seq_printf(s, "band=%s active_keys=%u null_slot=%u\n",
		   sdev->cfg->name, gtk_count + ptk_count, sum.null_slot);
	for (v = 0; v < SFA28_MAX_VIFS; v++) {
		for (k = 0; k < 4; k++) {
			u32 slot = v * 4U + k;
			u8 cipher = sum.vif_gtk_cipher[v][k];

			if (cipher == SFA28_KEY_CIPHER_NULL)
				continue;
			if (slot_owner[slot].is_mgtk)
				seq_printf(s,
					   "slot=%u type=MGTK vif=%u sta_idx=%u vlan=%u keyidx=%u cipher=%u peer=%pM\n",
					   slot, slot_owner[slot].vif_idx,
					   slot_owner[slot].sta_idx, v, k,
					   cipher, slot_owner[slot].addr);
			else
				seq_printf(s,
					   "slot=%u type=GTK vif=%u keyidx=%u cipher=%u peer=ff:ff:ff:ff:ff:ff\n",
					   slot, v, k, cipher);
		}
	}
	for (i = 0; i < ptk_count; i++) {
		const struct sfa28_get_peer_info_resp *p = &info[i];

		seq_printf(s,
			   "slot=%u type=PTK vif=%u sta_idx=%u keyidx=%u cipher=%u spp=%u peer=%pM\n",
			   p->hw_key_idx, p->vif_idx, p->sta_idx, p->ptk_key_id,
			   p->ptk_cipher, p->ptk_spp, p->mac_addr);
	}
	kfree(info);
}

void sfa28_sec_dump_peers(struct sfa28_dev *sdev, struct seq_file *s)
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

	ret = sfa28_phy_get_peer_summary(sdev, &sum);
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
		if (sfa28_phy_get_peer_info(sdev, (u8)i, &p) != 0)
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
