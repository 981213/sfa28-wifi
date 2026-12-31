// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Catena WFAC2x2 (Begonia) TX analog/DBB gain LUT presets (iPA vs EXPA) and
 * optional Device Tree override parser.
 */

#include <linux/of.h>

#include "sfa28_rf_priv.h"

/*
 * 5 GHz (HB) low-drive TX gain table for boards with an external 5 GHz FEM.
 * Internal-PA boards keep the native high-drive table (0x008a..0x01ff) loaded
 * from rf_default_reg.bin.
 */
static const u16 sfa28_rf_hb_gain_expa[SFA28_RF_TX_GAIN_ENTRIES] = {
	0x0005, 0x0007, 0x0009, 0x0025, 0x0027, 0x0029, 0x0035, 0x0037,
	0x0039, 0x0076, 0x0078, 0x007a, 0x0086, 0x0088, 0x008a, 0x0096,
	0x0098, 0x009a, 0x00d7, 0x00e3, 0x00e5, 0x00e7, 0x0135, 0x0137,
	0x0139, 0x0145, 0x0147, 0x0149, 0x01a5, 0x01a7, 0x01a9, 0x01b5,
};

/* 2.4 GHz (LB) TX gain table for internal-PA boards in dual-cal mode. */
static const u16 sfa28_rf_lb_gain_ipa[SFA28_RF_TX_GAIN_ENTRIES] = {
	0x009d, 0x00a9, 0x00ab, 0x00ad, 0x00e9, 0x00eb, 0x00ed, 0x00f8,
	0x00fa, 0x00fc, 0x00fe, 0x014a, 0x014c, 0x014e, 0x015a, 0x015c,
	0x015e, 0x016a, 0x016c, 0x016e, 0x017a, 0x017c, 0x017e, 0x01db,
	0x01dd, 0x01ea, 0x01ec, 0x01ee, 0x01fa, 0x01fc, 0x01fe, 0x01ff,
};

/* 2.4 GHz (LB) low-drive TX gain table for boards with an external 2.4 GHz FEM. */
static const u16 sfa28_rf_lb_gain_expa[SFA28_RF_TX_GAIN_ENTRIES] = {
	0x0006, 0x0022, 0x0024, 0x0026, 0x0032, 0x0034, 0x0036, 0x0042,
	0x0044, 0x0046, 0x0052, 0x0054, 0x0056, 0x0092, 0x0094, 0x0096,
	0x00a2, 0x00a4, 0x00a6, 0x00b2, 0x00b4, 0x00b6, 0x00f2, 0x00f4,
	0x00f6, 0x0102, 0x0104, 0x0106, 0x0112, 0x0114, 0x0116, 0x0162,
};

/* 2.4 GHz (LB) TX digital baseband gain table used in dual-cal mode. */
static const u16 sfa28_rf_lb_dbb_gain[SFA28_RF_LB_DBB_ENTRIES] = {
	0x01c9, 0x01e4, 0x0201, 0x021f, 0x0240, 0x0262, 0x0286, 0x02ac,
	0x02d5, 0x0300, 0x032d, 0x035d, 0x0390, 0x03c6, 0x0400, 0x0500,
};

static int sfa28_rf_parse_u16_table(struct device *dev, const char *prop,
				    u16 *out, size_t expected, bool *present)
{
	struct device_node *np = dev->of_node;
	int count, ret;

	*present = false;
	if (!of_property_present(np, prop))
		return 0;

	count = of_property_count_elems_of_size(np, prop, sizeof(u16));
	if (count != expected) {
		dev_err(dev, "%s must contain exactly %zu u16 entries (got %d)\n",
			prop, expected, count);
		return -EINVAL;
	}

	ret = of_property_read_u16_array(np, prop, out, expected);
	if (ret) {
		dev_err(dev, "failed to read %s: %d\n", prop, ret);
		return ret;
	}

	*present = true;
	return 0;
}

static int sfa28_rf_parse_base_gain(struct device *dev, const char *prop,
				    u8 default_val, u8 *out)
{
	bool present;
	u8 val;
	int ret;

	*out = default_val;
	ret = sfa28_rf_read_strict_u8(dev, prop, &val, &present);
	if (ret || !present)
		return ret;

	if (val > SFA28_RF_MAX_GAIN_INDEX) {
		dev_err(dev, "%s=%u exceeds max gain index %u\n",
			prop, val, SFA28_RF_MAX_GAIN_INDEX);
		return -EINVAL;
	}

	*out = val;
	return 0;
}

int sfa28_rf_parse_gain_dt(struct sfa28_rf *rf)
{
	u8 def_hb_base = rf->ext_pa_hb ? SFA28_RF_DEFAULT_HB_BASE_EXPA :
					 SFA28_RF_DEFAULT_HB_BASE_IPA;
	int ret;

	ret = sfa28_rf_parse_base_gain(rf->dev, "siflower,lb-base-gain",
				       SFA28_RF_DEFAULT_LB_BASE_GAIN,
				       &rf->lb_base_gain);
	if (ret)
		return ret;

	ret = sfa28_rf_parse_base_gain(rf->dev, "siflower,hb-base-gain",
				       def_hb_base, &rf->hb_base_gain);
	if (ret)
		return ret;

	ret = sfa28_rf_parse_u16_table(rf->dev, "siflower,hb-tx-gain-table",
				       rf->dt_hb_gain,
				       SFA28_RF_TX_GAIN_ENTRIES,
				       &rf->has_dt_hb_gain);
	if (ret)
		return ret;

	ret = sfa28_rf_parse_u16_table(rf->dev, "siflower,lb-tx-gain-table",
				       rf->dt_lb_gain,
				       SFA28_RF_TX_GAIN_ENTRIES,
				       &rf->has_dt_lb_gain);
	if (ret)
		return ret;

	return sfa28_rf_parse_u16_table(rf->dev, "siflower,lb-dbb-gain-table",
					rf->dt_lb_dbb_gain,
					SFA28_RF_LB_DBB_ENTRIES,
					&rf->has_dt_lb_dbb_gain);
}

static void sfa28_rf_write_table_locked(struct sfa28_rf *rf, u16 base_addr,
					const u16 *table, size_t count)
{
	size_t i;

	lockdep_assert_held(&rf->cmd_lock);
	for (i = 0; i < count; i++)
		sfa28_rf_write(rf, base_addr + i, table[i]);
}

/*
 * Applies the active board's TX analog and DBB gain tables after _APP_Activate.
 * Catena internal TX calibration requires the silicon default tables during
 * _APP_Activate, so board overrides are written only after OPERATING is reached.
 */
void sfa28_rf_apply_gain_tables_locked(struct sfa28_rf *rf)
{
	const u16 *hb_tbl = NULL;
	const u16 *lb_tbl = NULL;
	const u16 *dbb_tbl = NULL;

	lockdep_assert_held(&rf->cmd_lock);

	/*
	 * Built-in shifted TX gain presets belong to V4 dual-antenna calibration
	 * (NEW_TXCMD_API_VER = 1 with BASE_GAIN). Legacy V2/V3/XO calibration
	 * tables (dual_cal == false) are calibrated directly against the native
	 * rf_default_reg.bin tables unless a board explicitly overrides them in DT.
	 */
	if (rf->has_dt_hb_gain)
		hb_tbl = rf->dt_hb_gain;
	else if (rf->dual_cal && rf->ext_pa_hb)
		hb_tbl = sfa28_rf_hb_gain_expa;

	if (rf->has_dt_lb_gain)
		lb_tbl = rf->dt_lb_gain;
	else if (rf->dual_cal && rf->ext_pa_lb)
		lb_tbl = sfa28_rf_lb_gain_expa;
	else if (rf->dual_cal)
		lb_tbl = sfa28_rf_lb_gain_ipa;

	if (rf->has_dt_lb_dbb_gain)
		dbb_tbl = rf->dt_lb_dbb_gain;
	else if (rf->dual_cal)
		dbb_tbl = sfa28_rf_lb_dbb_gain;

	if (hb_tbl)
		sfa28_rf_write_table_locked(rf, SFA28_RF_REG_HB_TX_GAIN_TBL,
					    hb_tbl, SFA28_RF_TX_GAIN_ENTRIES);
	if (lb_tbl)
		sfa28_rf_write_table_locked(rf, SFA28_RF_REG_LB_TX_GAIN_TBL,
					    lb_tbl, SFA28_RF_TX_GAIN_ENTRIES);
	if (dbb_tbl)
		sfa28_rf_write_table_locked(rf, SFA28_RF_REG_LB_TX_DBB_TBL,
					    dbb_tbl, SFA28_RF_LB_DBB_ENTRIES);
}

void sfa28_rf_restore_def_gain_tables_locked(struct sfa28_rf *rf)
{
	lockdep_assert_held(&rf->cmd_lock);

	if (rf->def_hb_gain_valid)
		sfa28_rf_write_table_locked(rf, SFA28_RF_REG_HB_TX_GAIN_TBL,
					    rf->def_hb_gain,
					    SFA28_RF_TX_GAIN_ENTRIES);
	if (rf->def_lb_gain_valid)
		sfa28_rf_write_table_locked(rf, SFA28_RF_REG_LB_TX_GAIN_TBL,
					    rf->def_lb_gain,
					    SFA28_RF_TX_GAIN_ENTRIES);
	if (rf->def_lb_dbb_valid)
		sfa28_rf_write_table_locked(rf, SFA28_RF_REG_LB_TX_DBB_TBL,
					    rf->def_lb_dbb_gain,
					    SFA28_RF_LB_DBB_ENTRIES);
}
