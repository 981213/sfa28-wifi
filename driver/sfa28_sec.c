// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hardware AES-CCMP-128 Key Storage RAM slot allocator and mac80211 set_key
 * offload for Siflower SF19A28.
 *
 * MAC Core v10 Key RAM partition (`ENCR_RAM_CONFIG = 0x0004_4F10`):
 * - Slots `0..3`:   VIF 0 default / GTK keys (`key->keyidx`)
 * - Slots `4..15`:  reserved for VIFs 1..3
 * - Slots `16..78`: 63 pairwise STA PTK slots (1 deterministic slot per STA)
 * - Slot  `79`:     permanently `cType = NULL` sentinel used by plaintext and
 *                   software-encrypted TX frames to prevent GTK slot 0 collisions
 */

#include <linux/bitmap.h>
#include <linux/etherdevice.h>
#include <linux/seq_file.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

void sfa28_sec_init(struct sfa28_dev *sdev)
{
	memset(sdev->keys, 0, sizeof(sdev->keys));
	bitmap_zero(sdev->ptk_slot_map, SFA28_PTK_SLOTS_COUNT);
}

void sfa28_sec_sta_init(struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

	ssta->ptk_slot = SFA28_KEY_IDX_NONE;
}

void sfa28_sec_clear_all_locked(struct sfa28_dev *sdev)
{
	lockdep_assert_held(&sdev->mac_lock);

	if (sdev->phy_ready && READ_ONCE(sdev->dsp_running) &&
	    !READ_ONCE(sdev->crashed))
		sfa28_phy_set_key(sdev, SFA28_KEY_OP_CLEAR_ALL, 0,
				  SFA28_KEY_CIPHER_NULL, 0, 0, NULL, NULL, 0);

	memset(sdev->keys, 0, sizeof(sdev->keys));
	bitmap_zero(sdev->ptk_slot_map, SFA28_PTK_SLOTS_COUNT);
}

void sfa28_sec_sta_cleanup_locked(struct sfa28_dev *sdev,
				  struct ieee80211_sta *sta)
{
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 slot = ssta->ptk_slot;

	lockdep_assert_held(&sdev->mac_lock);

	if (slot < SFA28_KEY_STA_START || slot > SFA28_KEY_STA_END)
		return;

	if (sdev->keys[slot].active) {
		if (sdev->phy_ready && READ_ONCE(sdev->dsp_running) &&
		    !READ_ONCE(sdev->crashed))
			sfa28_phy_set_key(sdev, SFA28_KEY_OP_DEL, slot,
					  SFA28_KEY_CIPHER_NULL, 0, 0,
					  NULL, NULL, 0);
		memset(&sdev->keys[slot], 0, sizeof(sdev->keys[slot]));
	}
	clear_bit(slot - SFA28_KEY_STA_START, sdev->ptk_slot_map);
	ssta->ptk_slot = SFA28_KEY_IDX_NONE;
}

int sfa28_sec_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		      struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		      struct ieee80211_key_conf *key)
{
	struct sfa28_dev *sdev = *(struct sfa28_dev **)hw->priv;
	bool pairwise = !!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE);
	u8 slot;
	int ret = 0;

	/*
	 * Offload AES-CCMP-128 only. Return -EOPNOTSUPP for BIP (AES-CMAC-128
	 * for WPA3/802.11w broadcast management frames) and legacy/other suites
	 * so mac80211 handles them transparently in software.
	 */
	if (key->cipher != WLAN_CIPHER_SUITE_CCMP || key->keylen != 16)
		return -EOPNOTSUPP;

	if (!pairwise && key->keyidx >= 4)
		return -EOPNOTSUPP;

	mutex_lock(&sdev->mac_lock);
	if (!sdev->phy_ready || READ_ONCE(sdev->crashed)) {
		mutex_unlock(&sdev->mac_lock);
		return (cmd == DISABLE_KEY) ? 0 : -EIO;
	}

	if (cmd == SET_KEY) {
		u8 key_flags = 0;
		const u8 *mac_addr = NULL;
		bool newly_alloc = false;

		if (sdev->active_vif != vif) {
			mutex_unlock(&sdev->mac_lock);
			return -EINVAL;
		}

		if (pairwise) {
			struct sfa28_sta *ssta;

			if (!sta) {
				mutex_unlock(&sdev->mac_lock);
				return -EINVAL;
			}
			ssta = (struct sfa28_sta *)sta->drv_priv;
			if (ssta->ptk_slot >= SFA28_KEY_STA_START &&
			    ssta->ptk_slot <= SFA28_KEY_STA_END) {
				/* Reuse STA's deterministic slot on PTK rekey. */
				slot = ssta->ptk_slot;
			} else {
				unsigned long bit =
					find_first_zero_bit(sdev->ptk_slot_map,
							    SFA28_PTK_SLOTS_COUNT);
				if (bit >= SFA28_PTK_SLOTS_COUNT) {
					mutex_unlock(&sdev->mac_lock);
					return -ENOSPC;
				}
				slot = (u8)(SFA28_KEY_STA_START + bit);
				newly_alloc = true;
			}
			key_flags |= SFA28_KEY_FLAG_PAIRWISE;
			if (key->flags & IEEE80211_KEY_FLAG_SPP_AMSDU)
				key_flags |= SFA28_KEY_FLAG_SPP_AMSDU;
			mac_addr = sta->addr;
		} else {
			/* VIF 0 default / group key slot 0..3 */
			slot = (u8)key->keyidx;
		}

		ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_ADD, slot,
					SFA28_KEY_CIPHER_CCMP_128, 0,
					key_flags, mac_addr,
					key->key, key->keylen);
		if (ret) {
			mutex_unlock(&sdev->mac_lock);
			return ret;
		}

		if (pairwise) {
			struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;

			if (newly_alloc)
				set_bit(slot - SFA28_KEY_STA_START,
					sdev->ptk_slot_map);
			ssta->ptk_slot = slot;
		}

		sdev->keys[slot].active = true;
		sdev->keys[slot].pairwise = pairwise;
		sdev->keys[slot].vif_idx = 0;
		sdev->keys[slot].keyidx = key->keyidx;
		sdev->keys[slot].cipher = SFA28_KEY_CIPHER_CCMP_128;
		if (mac_addr)
			ether_addr_copy(sdev->keys[slot].mac_addr, mac_addr);
		else
			eth_broadcast_addr(sdev->keys[slot].mac_addr);
		sdev->keys[slot].conf = key;

		key->hw_key_idx = slot;
		/*
		 * Request mac80211 to generate and prepend the 8-byte CCMP IV
		 * header while hardware computes/appends the 8-byte MIC on TX.
		 */
		key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV;

		dev_info(sdev->dev,
			 "%s: installed HW CCMP-128 %s key slot=%u keyidx=%u peer=%pM\n",
			 sdev->cfg->name, pairwise ? "PTK" : "GTK",
			 slot, key->keyidx, sdev->keys[slot].mac_addr);
	} else {
		slot = key->hw_key_idx;
		if (slot < SFA28_KEY_SLOTS_TOTAL &&
		    sdev->keys[slot].active &&
		    sdev->keys[slot].conf == key) {
			ret = sfa28_phy_set_key(sdev, SFA28_KEY_OP_DEL, slot,
						SFA28_KEY_CIPHER_NULL, 0, 0,
						NULL, NULL, 0);
			dev_info(sdev->dev,
				 "%s: removed HW CCMP-128 %s key slot=%u keyidx=%u peer=%pM (ret=%d)\n",
				 sdev->cfg->name,
				 sdev->keys[slot].pairwise ? "PTK" : "GTK",
				 slot, sdev->keys[slot].keyidx,
				 sdev->keys[slot].mac_addr, ret);
			memset(&sdev->keys[slot], 0, sizeof(sdev->keys[slot]));
			if (slot >= SFA28_KEY_STA_START) {
				clear_bit(slot - SFA28_KEY_STA_START,
					  sdev->ptk_slot_map);
				if (sta) {
					struct sfa28_sta *ssta =
						(struct sfa28_sta *)sta->drv_priv;
					if (ssta->ptk_slot == slot)
						ssta->ptk_slot = SFA28_KEY_IDX_NONE;
				}
			}
		}
	}

	mutex_unlock(&sdev->mac_lock);
	return ret;
}

void sfa28_sec_dump_keys(struct sfa28_dev *sdev, struct seq_file *s)
{
	u32 i, count = 0;

	mutex_lock(&sdev->mac_lock);
	for (i = 0; i < SFA28_KEY_SLOTS_TOTAL; i++) {
		if (sdev->keys[i].active)
			count++;
	}
	seq_printf(s, "band=%s active_keys=%u null_slot=%u\n",
		   sdev->cfg->name, count, SFA28_KEY_IDX_NULL_SLOT);
	for (i = 0; i < SFA28_KEY_SLOTS_TOTAL; i++) {
		const struct sfa28_key_entry *e = &sdev->keys[i];

		if (!e->active)
			continue;
		seq_printf(s, "slot=%u type=%s vif=%u keyidx=%u cipher=%u peer=%pM\n",
			   i, e->pairwise ? "PTK" : "GTK",
			   e->vif_idx, e->keyidx, e->cipher, e->mac_addr);
	}
	mutex_unlock(&sdev->mac_lock);
}
