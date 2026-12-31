// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Catena WFAC2x2 (Begonia) APB/RSBUS register access, PMEM/default-register
 * firmware loading, ASP host command engine, boot, and recalibration sequences.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/unaligned.h>

#include "sfa28_rf_priv.h"

#define SFA28_RF_FW_PMEM		"rf_pmem.bin"
#define SFA28_RF_FW_DEFAULT_REG		"rf_default_reg.bin"

#define SFA28_RF_CMD_TIMEOUT_US		200000U
#define SFA28_RF_ACTIVATE_TIMEOUT_US	3000000U
#define SFA28_RF_RSBUS_TIMEOUT_US	10000U

u16 sfa28_rf_read(struct sfa28_rf *rf, u16 addr)
{
	return readw(rf->base + ((u32)addr << 1));
}

void sfa28_rf_write(struct sfa28_rf *rf, u16 addr, u16 val)
{
	writew(val, rf->base + ((u32)addr << 1));
	/* RSBUS bridge serializes writes; wait 50 us before the next access. */
	if (addr >= SFA28_RF_RSBUS_ADDR_MIN && addr <= SFA28_RF_RSBUS_ADDR_MAX)
		udelay(50);
}

int sfa28_rf_rsbus_read(struct sfa28_rf *rf, u16 addr, u16 *val)
{
	u16 status;
	int ret;

	(void)sfa28_rf_read(rf, addr);
	ret = readw_poll_timeout(rf->base + (SFA28_RF_REG_RSBUS_STATUS << 1),
				 status, status & SFA28_RF_RSBUS_STATUS_READY,
				 10, SFA28_RF_RSBUS_TIMEOUT_US);
	if (ret)
		return ret;

	*val = sfa28_rf_read(rf, SFA28_RF_REG_RSBUS_READ);
	return 0;
}

static int sfa28_rf_cmd_locked_opts(struct sfa28_rf *rf, u16 cmd,
				    const u16 *args, u8 nargs,
				    u16 *resp_data, u8 expected_data,
				    unsigned int timeout_us, bool quiet)
{
	u16 hdr, rtc;
	u8 argc, i;
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	sfa28_rf_write(rf, SFA28_RF_CMD_ML_P1 + SFA28_RF_CMD_OFF_HDR, cmd);
	for (i = 0; i < nargs; i++)
		sfa28_rf_write(rf, SFA28_RF_CMD_ML_P1 + SFA28_RF_CMD_OFF_ARG(i),
			       args[i]);

	ret = readw_poll_timeout(
		rf->base + ((SFA28_RF_CMD_ML_P1 + SFA28_RF_CMD_OFF_RSP_HDR) << 1),
		hdr,
		(hdr & SFA28_RF_RSP_READY) && FIELD_GET(SFA28_RF_RSP_ID_MASK, hdr),
		100, timeout_us);
	if (ret) {
		if (!quiet)
			dev_err(rf->dev,
				"ASP cmd 0x%04x timed out (rsp_hdr=0x%04x)\n",
				cmd, hdr);
		return -ETIMEDOUT;
	}

	if (hdr & SFA28_RF_RSP_ERR) {
		rtc = sfa28_rf_read(rf, SFA28_RF_CMD_ML_P1 + SFA28_RF_CMD_OFF_RSP_RTC);
		if (!quiet)
			dev_err(rf->dev,
				"ASP cmd 0x%04x failed (rsp_hdr=0x%04x rtc=0x%04x)\n",
				cmd, hdr, rtc);
		return -EIO;
	}

	if (FIELD_GET(SFA28_RF_RSP_ID_MASK, hdr) !=
	    FIELD_GET(SFA28_RF_RSP_ID_MASK, cmd)) {
		if (!quiet)
			dev_err(rf->dev,
				"ASP cmd 0x%04x response ID mismatch (rsp_hdr=0x%04x)\n",
				cmd, hdr);
		return -EPROTO;
	}

	argc = FIELD_GET(SFA28_RF_RSP_ARGC_MASK, hdr);
	if (argc != expected_data + 1) {
		if (!quiet)
			dev_err(rf->dev,
				"ASP cmd 0x%04x unexpected argc %u (expected %u)\n",
				cmd, argc, expected_data + 1);
		return -EPROTO;
	}

	rtc = sfa28_rf_read(rf, SFA28_RF_CMD_ML_P1 + SFA28_RF_CMD_OFF_RSP_RTC);
	if (rtc != 0) {
		if (!quiet)
			dev_err(rf->dev, "ASP cmd 0x%04x returned rtc=0x%04x\n",
				cmd, rtc);
		return -EIO;
	}

	for (i = 0; i < expected_data; i++)
		resp_data[i] = sfa28_rf_read(
			rf, SFA28_RF_CMD_ML_P1 + SFA28_RF_CMD_OFF_RSP_DATA(i));

	return 0;
}

static int sfa28_rf_cmd_locked(struct sfa28_rf *rf, u16 cmd,
			       const u16 *args, u8 nargs,
			       u16 *resp_data, u8 expected_data,
			       unsigned int timeout_us)
{
	return sfa28_rf_cmd_locked_opts(rf, cmd, args, nargs,
					resp_data, expected_data,
					timeout_us, false);
}

int sfa28_rf_get_property_locked(struct sfa28_rf *rf, u8 prop_id, u16 *val,
				 bool quiet)
{
	u16 args[2] = { prop_id, 1 };

	return sfa28_rf_cmd_locked_opts(rf, SFA28_RF_CMD_GEN_GET_PROPERTY,
					args, ARRAY_SIZE(args), val, 1,
					SFA28_RF_CMD_TIMEOUT_US, quiet);
}

int sfa28_rf_set_property_locked(struct sfa28_rf *rf, u8 prop_id, u16 val)
{
	u16 args[2] = { prop_id, val };

	return sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_GEN_SET_PROPERTY,
				   args, ARRAY_SIZE(args), NULL, 0,
				   SFA28_RF_CMD_TIMEOUT_US);
}

static int sfa28_rf_config_fem_locked(struct sfa28_rf *rf)
{
	const u8 *hb = rf->hb_fem_ctrl;
	const u8 *lb = rf->lb_fem_ctrl;
	u16 args[8];

	/*
	 * Convert human-readable per-chain [idle, rx, tx, pa] x 2 arrays into
	 * Catena APP_ConfigFemCtrl wire order: chain1 in [7:0], chain2 in [15:8].
	 */
	args[0] = hb[0] | ((u16)hb[4] << 8); /* HB1/HB2 IDLE */
	args[1] = hb[1] | ((u16)hb[5] << 8); /* HB1/HB2 RX */
	args[2] = hb[2] | ((u16)hb[6] << 8); /* HB1/HB2 TX */
	args[3] = hb[3] | ((u16)hb[7] << 8); /* HB1/HB2 PA */
	args[4] = lb[0] | ((u16)lb[4] << 8); /* LB1/LB2 IDLE */
	args[5] = lb[1] | ((u16)lb[5] << 8); /* LB1/LB2 RX */
	args[6] = lb[2] | ((u16)lb[6] << 8); /* LB1/LB2 TX */
	args[7] = lb[3] | ((u16)lb[7] << 8); /* LB1/LB2 PA */

	return sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_CONFIG_FEM,
				   args, ARRAY_SIZE(args), NULL, 0,
				   SFA28_RF_CMD_TIMEOUT_US);
}

static int sfa28_rf_apply_post_activate_props_locked(struct sfa28_rf *rf)
{
	int ret;

	ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_NEW_TXCMD_API_VER,
					   rf->dual_cal ? 1 : 0);
	if (ret)
		return ret;

	if (rf->dual_cal) {
		ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_LB_BASE_GAIN,
						   rf->lb_base_gain);
		if (ret)
			return ret;

		ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_HB_BASE_GAIN,
						   rf->hb_base_gain);
		if (ret)
			return ret;
	}

	ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_HK_INTERVAL,
					   SFA28_RF_HK_INTERVAL_DEFAULT);
	if (ret)
		return ret;

	/* HB EXPA Step2 properties exist in Begonia firmware >= 1.10. */
	if (rf->ext_pa_hb && rf->has_hb_step2 &&
	    (rf->fw_major > 1 || (rf->fw_major == 1 && rf->fw_minor >= 10))) {
		u16 step2_val = rf->hb_rx_step2_val |
				((u16)rf->hb_rx_step2_val << 8);

		ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_HB_RX_STEP2_DELAY,
						   rf->hb_rx_step2_delay);
		if (ret)
			return ret;
		ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_HB_RX_STEP2_VALUE,
						   step2_val);
		if (ret)
			return ret;
		ret = sfa28_rf_set_property_locked(rf, SFA28_RF_PROP_HB_TX_STEP2_DELAY,
						   rf->hb_tx_step2_delay);
		if (ret)
			return ret;
	}

	return 0;
}

static int sfa28_rf_activate_and_verify_locked(struct sfa28_rf *rf)
{
	u16 sys_state = 0;
	int ret;

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_ACTIVATE,
				  NULL, 0, NULL, 0,
				  SFA28_RF_ACTIVATE_TIMEOUT_US);
	if (ret)
		return ret;

	msleep(5);

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_GET_STATUS,
				  NULL, 0, &sys_state, 1,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	if (sys_state != SFA28_RF_SS_OPERATING) {
		dev_err(rf->dev, "unexpected Catena state %u after activate\n",
			sys_state);
		return -EIO;
	}

	return 0;
}

int sfa28_rf_load_fw_locked(struct sfa28_rf *rf)
{
	const struct firmware *fw;
	u16 misc;
	size_t i;
	u32 hb_seen = 0, lb_seen = 0, dbb_seen = 0;
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	ret = request_firmware(&fw, SFA28_RF_FW_PMEM, rf->dev);
	if (ret) {
		dev_err(rf->dev, "failed to load %s: %d\n",
			SFA28_RF_FW_PMEM, ret);
		return ret;
	}
	if (fw->size == 0 || (fw->size % 2) != 0) {
		dev_err(rf->dev, "invalid %s size %zu\n",
			SFA28_RF_FW_PMEM, fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	misc = sfa28_rf_read(rf, SFA28_RF_REG_MISC_DEBUG);
	sfa28_rf_write(rf, SFA28_RF_REG_MISC_DEBUG,
		       misc & ~SFA28_RF_MISC_DEBUG_PMEM_LOCK);
	sfa28_rf_write(rf, SFA28_RF_REG_PMEM_CTRL, SFA28_RF_PMEM_CTRL_LOAD);
	sfa28_rf_write(rf, SFA28_RF_REG_PMEM_PTR, 0);

	for (i = 0; i < fw->size; i += 2)
		sfa28_rf_write(rf, SFA28_RF_REG_PMEM_DATA,
			       get_unaligned_le16(fw->data + i));
	release_firmware(fw);

	ret = request_firmware(&fw, SFA28_RF_FW_DEFAULT_REG, rf->dev);
	if (ret) {
		dev_err(rf->dev, "failed to load %s: %d\n",
			SFA28_RF_FW_DEFAULT_REG, ret);
		return ret;
	}
	if (fw->size == 0 || (fw->size % 4) != 0) {
		dev_err(rf->dev, "invalid %s size %zu\n",
			SFA28_RF_FW_DEFAULT_REG, fw->size);
		release_firmware(fw);
		return -EINVAL;
	}

	rf->def_hb_gain_valid = false;
	rf->def_lb_gain_valid = false;
	rf->def_lb_dbb_valid = false;

	/*
	 * Stream <value, addr> 16-bit LE pairs and snapshot the silicon default
	 * TX gain tables so recalibration can restore them before _APP_Activate
	 * without duplicating default tables in C.
	 */
	for (i = 0; i < fw->size; i += 4) {
		u16 val = get_unaligned_le16(fw->data + i);
		u16 addr = get_unaligned_le16(fw->data + i + 2);

		sfa28_rf_write(rf, addr, val);

		if (addr >= SFA28_RF_REG_HB_TX_GAIN_TBL &&
		    addr < SFA28_RF_REG_HB_TX_GAIN_TBL + SFA28_RF_TX_GAIN_ENTRIES) {
			u16 idx = addr - SFA28_RF_REG_HB_TX_GAIN_TBL;

			rf->def_hb_gain[idx] = val;
			hb_seen |= BIT(idx);
		} else if (addr >= SFA28_RF_REG_LB_TX_GAIN_TBL &&
			   addr < SFA28_RF_REG_LB_TX_GAIN_TBL + SFA28_RF_TX_GAIN_ENTRIES) {
			u16 idx = addr - SFA28_RF_REG_LB_TX_GAIN_TBL;

			rf->def_lb_gain[idx] = val;
			lb_seen |= BIT(idx);
		} else if (addr >= SFA28_RF_REG_LB_TX_DBB_TBL &&
			   addr < SFA28_RF_REG_LB_TX_DBB_TBL + SFA28_RF_LB_DBB_ENTRIES) {
			u16 idx = addr - SFA28_RF_REG_LB_TX_DBB_TBL;

			rf->def_lb_dbb_gain[idx] = val;
			dbb_seen |= BIT(idx);
		}
	}
	release_firmware(fw);

	rf->def_hb_gain_valid = (hb_seen == U32_MAX);
	rf->def_lb_gain_valid = (lb_seen == U32_MAX);
	rf->def_lb_dbb_valid = (dbb_seen == GENMASK(15, 0));
	if (!rf->def_hb_gain_valid || !rf->def_lb_gain_valid ||
	    !rf->def_lb_dbb_valid)
		dev_warn(rf->dev,
			 "%s missing default gain entries (hb=%d lb=%d dbb=%d)\n",
			 SFA28_RF_FW_DEFAULT_REG, rf->def_hb_gain_valid,
			 rf->def_lb_gain_valid, rf->def_lb_dbb_valid);

	/* Wait for the Catena MCU to finish automatic post-load startup. */
	msleep(10);
	return 0;
}

/*
 * Cold-boot silicon erratum workaround: briefly bias the analog PA stages to
 * warm the die when PLL/VCO calibration fails to lock at low ambient temps.
 */
void sfa28_rf_heat_pa_locked(struct sfa28_rf *rf, unsigned int duration_ms)
{
	static const u16 addrs[32] = {
		0x0001, 0x1001, 0x2001, 0x2080,
		0x2332, 0x2338, 0x2352, 0x2358,
		0x2382, 0x2388, 0x23a2, 0x23a8,
		0x233b, 0x235b, 0x238b, 0x23ab,
		0x233c, 0x235c, 0x238c, 0x23ac,
		0x233d, 0x235d, 0x238d, 0x23ad,
		0x0030, 0x1030, 0x01cf, 0x11cf,
		0x01bf, 0x11bf, 0x0003, 0x1003,
	};
	static const u16 heat_vals[32] = {
		0x0f00, 0x0f00, 0x0002, 0x0000,
		0x0400, 0x0303, 0x0400, 0x0303,
		0x0400, 0x0303, 0x0400, 0x0303,
		0x286d, 0x286d, 0x1066, 0x1066,
		0x1f77, 0x1f77, 0x1f43, 0x1f43,
		0x6000, 0x6000, 0x6000, 0x6000,
		0x0007, 0x0007, 0x3f3f, 0x3f3f,
		0x01ff, 0x01ff, 0x1f1f, 0x1f1f,
	};
	u16 saved[32];
	size_t i;

	lockdep_assert_held(&rf->cmd_lock);

	for (i = 0; i < ARRAY_SIZE(addrs); i++) {
		if (addrs[i] >= SFA28_RF_RSBUS_ADDR_MIN &&
		    addrs[i] <= SFA28_RF_RSBUS_ADDR_MAX) {
			if (sfa28_rf_rsbus_read(rf, addrs[i], &saved[i]))
				saved[i] = 0;
		} else {
			saved[i] = sfa28_rf_read(rf, addrs[i]);
		}
	}

	for (i = 0; i < ARRAY_SIZE(addrs); i++)
		sfa28_rf_write(rf, addrs[i], heat_vals[i]);

	msleep(duration_ms);

	for (i = 0; i < ARRAY_SIZE(addrs); i++)
		sfa28_rf_write(rf, addrs[i], saved[i]);
}

int sfa28_rf_boot_locked(struct sfa28_rf *rf)
{
	u16 ver[3];
	u16 arg;
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_GEN_GET_VERSION,
				  NULL, 0, ver, ARRAY_SIZE(ver),
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	rf->hw_version = ver[0];
	rf->fw_target = FIELD_GET(GENMASK(15, 12), ver[1]);
	rf->fw_major = FIELD_GET(GENMASK(11, 8), ver[1]);
	rf->fw_minor = FIELD_GET(GENMASK(7, 0), ver[1]);
	rf->fw_debug = !!(ver[2] & BIT(15));
	rf->fw_test = FIELD_GET(GENMASK(14, 8), ver[2]);
	rf->fw_build = FIELD_GET(GENMASK(7, 0), ver[2]);

	if (rf->ext_pa_lb || rf->ext_pa_hb) {
		ret = sfa28_rf_config_fem_locked(rf);
		if (ret)
			return ret;
	}

	arg = rf->trx_path_mask;
	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_CONFIG_TRX,
				  &arg, 1, NULL, 0,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	arg = rf->xo_config & 0xff;
	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_CLK_SET_XO,
				  &arg, 1, NULL, 0,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	ret = sfa28_rf_activate_and_verify_locked(rf);
	if (ret)
		return ret;

	ret = sfa28_rf_apply_post_activate_props_locked(rf);
	if (ret)
		return ret;

	sfa28_rf_apply_gain_tables_locked(rf);
	return 0;
}

int sfa28_rf_sys_calibrate_locked(struct sfa28_rf *rf)
{
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	sfa28_rf_restore_def_gain_tables_locked(rf);
	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_CALIBRATE,
				  NULL, 0, NULL, 0,
				  SFA28_RF_ACTIVATE_TIMEOUT_US);
	sfa28_rf_apply_gain_tables_locked(rf);
	return ret;
}

int sfa28_rf_clk_recalibrate_locked(struct sfa28_rf *rf)
{
	u16 arg = rf->trx_path_mask;
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	sfa28_rf_restore_def_gain_tables_locked(rf);

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_DEACTIVATE,
				  NULL, 0, NULL, 0,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		goto out_apply;

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_CONFIG_TRX,
				  &arg, 1, NULL, 0,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		goto out_apply;

	arg = rf->xo_config & 0xff;
	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_CLK_SET_XO,
				  &arg, 1, NULL, 0,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		goto out_apply;

	ret = sfa28_rf_activate_and_verify_locked(rf);
	if (ret)
		goto out_apply;

	ret = sfa28_rf_apply_post_activate_props_locked(rf);
out_apply:
	sfa28_rf_apply_gain_tables_locked(rf);
	return ret;
}

int sfa28_rf_read_temp_locked(struct sfa28_rf *rf, int *temp_mc)
{
	u16 raw = 0;
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_APP_GET_TEMP,
				  NULL, 0, &raw, 1,
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	*temp_mc = (int)(s16)raw * 1000;
	return 0;
}

int sfa28_rf_get_trx_status_locked(struct sfa28_rf *rf, unsigned int band,
				   struct sfa28_rf_trx_status *st)
{
	u16 trx_id = sfa28_rf_band_to_trx_id(band);
	u16 resp[3];
	int ret;

	lockdep_assert_held(&rf->cmd_lock);

	ret = sfa28_rf_cmd_locked(rf, SFA28_RF_CMD_TRX_GET_STATUS,
				  &trx_id, 1, resp, ARRAY_SIZE(resp),
				  SFA28_RF_CMD_TIMEOUT_US);
	if (ret)
		return ret;

	st->state = resp[0];
	st->freq_100khz = resp[1];
	st->chbw = resp[2];
	return 0;
}
