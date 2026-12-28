// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Shared interface between the SF19A28 Catena Begonia RF platform driver
 * (sfa28_rf) and the LB/HB WMAC driver (sfa28_wifi).
 */

#ifndef _SFA28_RF_H_
#define _SFA28_RF_H_

#include <linux/types.h>

struct phy;

enum sfa28_rf_event {
	SFA28_RF_EVENT_STOP_BUSINESS = 0,
	SFA28_RF_EVENT_START_BUSINESS,
	SFA28_RF_EVENT_TRX_RECALI,
	SFA28_RF_EVENT_FATAL_RESET,
};

struct sfa28_rf_caps {
	bool ext_pa_lb;
	bool ext_pa_hb;
	bool dual_cal;
	u8 lb_base_gain;
	u8 hb_base_gain;
};

typedef int (*sfa28_rf_event_fn)(void *priv, enum sfa28_rf_event event);

int sfa28_rf_get_caps(struct phy *phy, struct sfa28_rf_caps *caps);
int sfa28_rf_register_client(struct phy *phy, sfa28_rf_event_fn cb, void *priv);
void sfa28_rf_unregister_client(struct phy *phy);
int sfa28_rf_get_temp(struct phy *phy, int *temp_mc);

#endif /* _SFA28_RF_H_ */
