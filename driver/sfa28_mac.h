// SPDX-License-Identifier: GPL-2.0-only
#ifndef SFA28_MAC_H
#define SFA28_MAC_H

#include "sfa28_wifi.h"

/* sfa28_vif.c */
int sfa28_ops_add_interface(struct ieee80211_hw *hw,
			    struct ieee80211_vif *vif);
void sfa28_ops_remove_interface(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif);
int sfa28_ops_change_interface(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       enum nl80211_iftype new_type, bool p2p);
void sfa28_ops_vif_cfg_changed(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       u64 changed);
void sfa28_ops_link_info_changed(struct ieee80211_hw *hw,
				 struct ieee80211_vif *vif,
				 struct ieee80211_bss_conf *info,
				 u64 changed);
void sfa28_ops_configure_filter(struct ieee80211_hw *hw,
				unsigned int changed_flags,
				unsigned int *total_flags,
				u64 multicast);

/* sfa28_beacon.c */
int sfa28_upload_beacon_locked(struct sfa28_dev *sdev,
			       struct ieee80211_vif *vif,
			       struct ieee80211_bss_conf *link_conf);
void sfa28_disable_beacon_locked(struct sfa28_dev *sdev,
				 struct sfa28_vif *svif);
int sfa28_ops_start_ap(struct ieee80211_hw *hw,
		       struct ieee80211_vif *vif,
		       struct ieee80211_bss_conf *link_conf);
void sfa28_ops_stop_ap(struct ieee80211_hw *hw,
		       struct ieee80211_vif *vif,
		       struct ieee80211_bss_conf *link_conf);
int sfa28_ops_set_tim(struct ieee80211_hw *hw,
		      struct ieee80211_sta *sta, bool set);
void sfa28_beacon_init(struct sfa28_dev *sdev);

/* sfa28_sec.c */
void sfa28_sec_clear_vif_locked(struct sfa28_dev *sdev, struct ieee80211_vif *vif);
void sfa28_sec_clear_all_locked(struct sfa28_dev *sdev);
void sfa28_sec_flush_deferred_ptk_locked(struct sfa28_dev *sdev,
					 struct ieee80211_sta *sta);
int sfa28_sec_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		      struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		      struct ieee80211_key_conf *key);

/* sfa28_sta.c */
void sfa28_sta_init(struct sfa28_dev *sdev);
void sfa28_sta_reset_peers_locked(struct sfa28_dev *sdev);
void sfa28_sta_clear_vif_locked(struct sfa28_dev *sdev, u8 vif_idx);
void sfa28_ops_sta_pre_rcu_remove(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_sta *sta);
int sfa28_ops_sta_state(struct ieee80211_hw *hw,
			struct ieee80211_vif *vif,
			struct ieee80211_sta *sta,
			enum ieee80211_sta_state old_state,
			enum ieee80211_sta_state new_state);
void sfa28_ops_sta_set_4addr(struct ieee80211_hw *hw,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta, bool enabled);
void sfa28_ops_sta_set_decap_offload(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_sta *sta,
				     bool enabled);

/* sfa28_ba.c */
int sfa28_ops_ampdu_action(struct ieee80211_hw *hw,
			   struct ieee80211_vif *vif,
			   struct ieee80211_ampdu_params *params);

#endif
