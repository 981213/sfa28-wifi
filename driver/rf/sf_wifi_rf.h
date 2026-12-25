/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _SF_WIFI_RF_H_
#define _SF_WIFI_RF_H_

#include <linux/bits.h>
#include <linux/types.h>

struct phy;

#define SF_WIFI_RF_NUM_BANDS 2

enum sf_wifi_rf_event {
	RF_EVENT_NEED_RESTART = BIT(0),
	RF_EVENT_STOP_BUSINESS = BIT(1),
	RF_EVENT_START_BUSINESS = BIT(2),
	RF_EVENT_TRX_RECALI = BIT(3),
	RF_EVENT_DUMP_CMD = BIT(4),
	RF_EVENT_GET_TEMP = BIT(5),
	RF_EVENT_COOLING_TEMP = BIT(6),
	RF_EVENT_TEMP_CTL = BIT(7),
};

enum sf_wifi_rf_event_flags {
	RF_FLAGS_NONBLOCK = BIT(0),
};

enum sf_wifi_rf_callback_result {
	RF_RET_FAILED = -1,
	RF_RET_OK = 0,
	RF_RET_AGAIN,
};

typedef int (*sf_wifi_rf_callback_t)(void *data, u32 event, u32 flags,
				     void *parameters);

enum sfax8_rf_cooling_state {
	RF_COOLING_STATE_NORMAL,
	RF_COOLING_STATE_LV1,
	RF_COOLING_STATE_LV2,
	RF_COOLING_STATE_LV3,
	RF_COOLING_STATE_LV4,
	RF_COOLING_STATE_LV5,
	RF_COOLING_STATE_LV6,
	RF_COOLING_STATE_LV7,
	RF_COOLING_STATE_LV8,
	RF_COOLING_STATE_LV9,
	RF_COOLING_STATE_LV10,
	RF_COOLING_STATE_LV11,
	RF_COOLING_STATE_LV12,
};

struct rf_cooling_temp_set {
	u8 max_index[SF_WIFI_RF_NUM_BANDS];
	bool flag;
	int thermal_on;
	int trig_temp;
	unsigned long cool_state;
	u32 hb_low_power_state;
	int change_power_trend[3];
	int change_power[3];
	int cur_temp;
	int dual_cali_enable;
};

struct rf_get_temp {
	u16 value;
};

struct rf_cmd_dump_set {
	u32 address;
	u32 size;
	u32 count;
	u8 flag;
};

/* Keep this layout synchronized with the LMAC firmware ABI. */
struct rf_cmd_dump_val {
	u16 cmdid;
	u16 argnum;
	u16 arg0;
	u16 arg1;
	u16 arg2;
	u16 arg3;
};

enum sf_wifi_rf_feature {
	RF_FEATURE_SUPPORT_ENHANCE_LOWRATE_POWER = BIT(0),
	RF_FEATURE_SUPPORT_EXTERNAL_PA_HB = BIT(1),
	RF_FEATURE_SUPPORT_EXTERNAL_PA_LB = BIT(2),
	RF_FEATURE_DUAL_ANTENNA_CALIBRATE = BIT(3),
};

int sf_wifi_rf_register(struct phy *phy, sf_wifi_rf_callback_t callback,
			void *data);
void sf_wifi_rf_unregister(struct phy *phy);
int sf_wifi_rf_get_features(struct phy *phy);
int sf_wifi_rf_set_xo(struct phy *phy, u8 value);
void sf_wifi_rf_set_ate_active(struct phy *phy, bool active);
int sf_wifi_rf_switch_test_trx(struct phy *phy, int config);
int sf_wifi_rf_set_test_dc(struct phy *phy, u8 path, bool enable,
			   u16 dcre, u16 dcim);
int sf_wifi_rf_set_trx_state(struct phy *phy, int txpower_idx, bool rx);

#endif
