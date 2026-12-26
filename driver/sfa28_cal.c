// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Dual-antenna TX power calibration table (Siflower V4 / V2-V3 / XO format)
 * loader, channel-slice mapper, and debugfs runtime control for SF19A28.
 *
 * Loading priority (all read-only, zero SPI NOR writes):
 *   1. Optional firmware override `sfa28_txpower_cal.bin` (`firmware_request_nowarn`)
 *   2. Board NVMEM cell `"calibration"` (e.g. SPI NOR `factory + 0x800`)
 *   3. Built-in firmware default gain fallback
 */

#include <linux/firmware.h>
#include <linux/nvmem-consumer.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "sfa28_wifi.h"

#define SFA28_CAL_FW_NAME		"sfa28_txpower_cal.bin"
#define SFA28_CAL_LB_CHANS		13U
#define SFA28_CAL_HB_CHANS		25U
#define SFA28_CAL_OFF_LB_ANT0		4U
#define SFA28_CAL_OFF_HB_ANT0		(SFA28_CAL_OFF_LB_ANT0 + SFA28_CAL_LB_CHANS * SFA28_TX_PWR_LB_RATES)
#define SFA28_CAL_OFF_LB_ANT1		(SFA28_CAL_OFF_HB_ANT0 + SFA28_CAL_HB_CHANS * SFA28_TX_PWR_HB_RATES)
#define SFA28_CAL_OFF_HB_ANT1		(SFA28_CAL_OFF_LB_ANT1 + SFA28_CAL_LB_CHANS * SFA28_TX_PWR_LB_RATES)

static_assert(SFA28_CAL_OFF_HB_ANT0 == 368U);
static_assert(SFA28_CAL_OFF_LB_ANT1 == 1693U);
static_assert(SFA28_CAL_OFF_HB_ANT1 == 2057U);
static_assert(SFA28_CAL_OFF_HB_ANT1 + SFA28_CAL_HB_CHANS * SFA28_TX_PWR_HB_RATES ==
	      SFA28_CAL_V4_SIZE);

static const char *sfa28_cal_src_name(enum sfa28_cal_source src)
{
	switch (src) {
	case SFA28_CAL_SRC_FIRMWARE:
		return "firmware";
	case SFA28_CAL_SRC_NVMEM:
		return "nvmem";
	case SFA28_CAL_SRC_DEBUGFS:
		return "debugfs";
	default:
		return "none";
	}
}

static int sfa28_cal_freq_to_chan_idx(u32 band, u16 freq)
{
	if (band == SFA28_BAND_LB) {
		if (freq == 2484)
			return SFA28_CAL_LB_CHANS - 1;
		if (freq < 2412 || freq > 2472 || ((freq - 2412) % 5) != 0)
			return -EINVAL;
		return (int)((freq - 2412) / 5);
	}

	if (freq >= 5180 && freq <= 5320 && ((freq - 5180) % 20) == 0)
		return (int)((freq - 5180) / 20);
	if (freq >= 5500 && freq <= 5720 && ((freq - 5500) % 20) == 0)
		return 8 + (int)((freq - 5500) / 20);
	if (freq >= 5745 && freq <= 5825 && ((freq - 5745) % 20) == 0)
		return 20 + (int)((freq - 5745) / 20);
	return -EINVAL;
}

static u8 sfa28_cal_base_gain(struct sfa28_dev *sdev)
{
	if (sdev->cfg->band == SFA28_BAND_HB &&
	    (sdev->rf_features & SFA28_RF_FEAT_EXPA_HB))
		return 10U;
	return 16U;
}

static int sfa28_cal_parse_blob_locked(struct sfa28_dev *sdev,
				       const u8 *blob, size_t len,
				       enum sfa28_cal_source src)
{
	struct sfa28_cal_state *cal = &sdev->cal;
	bool is_v4;
	size_t n_chans, n_rates, off0, off1;
	u8 max_gain = 0;
	size_t c, r;

	if (len < SFA28_CAL_V2_SIZE)
		return -EINVAL;

	if (blob[0] == 'V' && blob[1] == '4') {
		if (len < SFA28_CAL_V4_SIZE)
			return -EINVAL;
		is_v4 = true;
	} else if ((blob[0] == 'X' && blob[1] == 'O') ||
		   (blob[0] == 'V' && (blob[1] == '2' || blob[1] == '3'))) {
		is_v4 = false;
	} else {
		return -EINVAL;
	}

	if (sdev->cfg->band == SFA28_BAND_LB) {
		n_chans = SFA28_CAL_LB_CHANS;
		n_rates = SFA28_TX_PWR_LB_RATES;
		off0 = SFA28_CAL_OFF_LB_ANT0;
		off1 = is_v4 ? SFA28_CAL_OFF_LB_ANT1 : SFA28_CAL_OFF_LB_ANT0;
	} else {
		n_chans = SFA28_CAL_HB_CHANS;
		n_rates = SFA28_TX_PWR_HB_RATES;
		off0 = SFA28_CAL_OFF_HB_ANT0;
		off1 = is_v4 ? SFA28_CAL_OFF_HB_ANT1 : SFA28_CAL_OFF_HB_ANT0;
	}

	for (c = 0; c < n_chans; c++) {
		for (r = 0; r < n_rates; r++) {
			u8 g0 = blob[off0 + c * n_rates + r] & 0x1FU;
			u8 g1 = blob[off1 + c * n_rates + r] & 0x1FU;

			if (g0 > max_gain)
				max_gain = g0;
			if (g1 > max_gain)
				max_gain = g1;
		}
	}
	if (max_gain == 0)
		return -EINVAL;

	memset(cal, 0, sizeof(*cal));
	cal->source = src;
	cal->dual_ant = is_v4;
	cal->values_are_offsets = (max_gain <= 15U);
	cal->xo_config = (u16)blob[2] | ((u16)blob[3] << 8);
	cal->n_chans = (u8)n_chans;
	cal->n_rates = (u8)n_rates;

	for (c = 0; c < n_chans; c++) {
		memcpy(cal->ant0[c], blob + off0 + c * n_rates, n_rates);
		memcpy(cal->ant1[c], blob + off1 + c * n_rates, n_rates);
	}

	dev_info(sdev->dev,
		 "%s: loaded %s TX power cal (%c%c, %u ch x %u rates, %s, xo=0x%04x)\n",
		 sdev->cfg->name, sfa28_cal_src_name(src), blob[0], blob[1],
		 cal->n_chans, cal->n_rates,
		 cal->values_are_offsets ? "4b-offset" : "5b-abs",
		 cal->xo_config);
	return 0;
}

static int sfa28_cal_load_firmware_locked(struct sfa28_dev *sdev)
{
	const struct firmware *fw = NULL;
	int ret;

	ret = firmware_request_nowarn(&fw, SFA28_CAL_FW_NAME, sdev->dev);
	if (ret || !fw)
		return -ENOENT;

	ret = sfa28_cal_parse_blob_locked(sdev, fw->data, fw->size,
					  SFA28_CAL_SRC_FIRMWARE);
	if (ret)
		dev_warn(sdev->dev,
			 "%s: invalid %s (%zu B): %d\n",
			 sdev->cfg->name, SFA28_CAL_FW_NAME, fw->size, ret);
	release_firmware(fw);
	return ret;
}

static int sfa28_cal_load_nvmem_locked(struct sfa28_dev *sdev)
{
	struct nvmem_cell *cell;
	void *buf;
	size_t len = 0;
	int ret;

	cell = nvmem_cell_get(sdev->dev, "calibration");
	if (IS_ERR(cell))
		return PTR_ERR(cell);

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	ret = sfa28_cal_parse_blob_locked(sdev, buf, len, SFA28_CAL_SRC_NVMEM);
	if (ret)
		dev_warn(sdev->dev,
			 "%s: ignoring invalid NVMEM calibration cell (%zu B)\n",
			 sdev->cfg->name, len);
	kfree(buf);
	return ret;
}

static void sfa28_cal_build_chan_table(struct sfa28_dev *sdev, int ch_idx,
				       struct sfa28_chan_tx_power_table *tbl)
{
	struct sfa28_cal_state *cal = &sdev->cal;
	u8 add = cal->values_are_offsets ? sfa28_cal_base_gain(sdev) : 0U;
	size_t r;

	memset(tbl, 0, sizeof(*tbl));
	for (r = 0; r < cal->n_rates && r < SFA28_TX_PWR_TABLE_SLOTS; r++) {
		u8 raw0 = cal->ant0[ch_idx][r];
		u8 raw1 = cal->ant1[ch_idx][r];
		u8 g0 = min_t(u8, (raw0 & 0x1FU) + add, 31U);
		u8 g1 = min_t(u8, (raw1 & 0x1FU) + add, 31U);

		tbl->ant0[r] = (raw0 & 0xE0U) | g0;
		tbl->ant1[r] = (raw1 & 0xE0U) | g1;
	}
}

void sfa28_cal_init(struct sfa28_dev *sdev)
{
	memset(&sdev->cal, 0, sizeof(sdev->cal));

	if (sfa28_cal_load_firmware_locked(sdev) == 0)
		return;
	if (sfa28_cal_load_nvmem_locked(sdev) == 0)
		return;

	dev_info(sdev->dev,
		 "%s: no TX power calibration table found; using defaults\n",
		 sdev->cfg->name);
}

int sfa28_cal_push_channel_locked(struct sfa28_dev *sdev, u16 prim20_freq)
{
	struct sfa28_chan_tx_power_table tbl;
	int ch_idx;

	if (!sdev->phy_ready || READ_ONCE(sdev->crashed))
		return 0;

	if (sdev->cal.source == SFA28_CAL_SRC_NONE)
		return sfa28_phy_set_chan_tx_power(sdev, false, 0, NULL);

	ch_idx = sfa28_cal_freq_to_chan_idx(sdev->cfg->band, prim20_freq);
	if (ch_idx < 0 || ch_idx >= sdev->cal.n_chans) {
		dev_warn(sdev->dev,
			 "%s: no cal entry for freq %u MHz; falling back to defaults\n",
			 sdev->cfg->name, prim20_freq);
		return sfa28_phy_set_chan_tx_power(sdev, false, 0, NULL);
	}

	sfa28_cal_build_chan_table(sdev, ch_idx, &tbl);
	return sfa28_phy_set_chan_tx_power(sdev, true, sdev->cal.n_rates, &tbl);
}

void sfa28_cal_dump(struct sfa28_dev *sdev, struct seq_file *s)
{
	struct sfa28_chan_tx_power_table tbl;
	int ch_idx;
	u16 freq;
	size_t r;

	mutex_lock(&sdev->mac_lock);
	freq = sdev->cur_prim20;
	seq_printf(s, "source=%s dual_ant=%u freq=%u rates=%u xo=0x%04x\n",
		   sfa28_cal_src_name(sdev->cal.source),
		   sdev->cal.dual_ant ? 1U : 0U, freq, sdev->cal.n_rates,
		   sdev->cal.xo_config);

	if (sdev->cal.source == SFA28_CAL_SRC_NONE) {
		mutex_unlock(&sdev->mac_lock);
		return;
	}

	ch_idx = sfa28_cal_freq_to_chan_idx(sdev->cfg->band, freq);
	if (ch_idx < 0 || ch_idx >= sdev->cal.n_chans) {
		seq_puts(s, "active_channel=unmapped\n");
		mutex_unlock(&sdev->mac_lock);
		return;
	}

	sfa28_cal_build_chan_table(sdev, ch_idx, &tbl);
	seq_printf(s, "chan_idx=%d\nant0:", ch_idx);
	for (r = 0; r < sdev->cal.n_rates; r++)
		seq_printf(s, " %u", tbl.ant0[r] & 0x1FU);
	seq_puts(s, "\nant1:");
	for (r = 0; r < sdev->cal.n_rates; r++)
		seq_printf(s, " %u", tbl.ant1[r] & 0x1FU);
	seq_putc(s, '\n');
	mutex_unlock(&sdev->mac_lock);
}

ssize_t sfa28_cal_write(struct sfa28_dev *sdev, const char __user *ubuf,
			size_t count)
{
	u8 *buf;
	int ret;

	if (count == 0 || count > 4096U)
		return -EINVAL;

	buf = kmalloc(count + 1U, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (copy_from_user(buf, ubuf, count)) {
		kfree(buf);
		return -EFAULT;
	}
	buf[count] = '\0';

	mutex_lock(&sdev->mac_lock);
	if (count >= SFA28_CAL_V2_SIZE) {
		ret = sfa28_cal_parse_blob_locked(sdev, buf, count,
						  SFA28_CAL_SRC_DEBUGFS);
	} else {
		char *cmd = strim((char *)buf);

		if (!strcmp(cmd, "off") || !strcmp(cmd, "none")) {
			memset(&sdev->cal, 0, sizeof(sdev->cal));
			ret = 0;
		} else if (!strcmp(cmd, "nvmem")) {
			ret = sfa28_cal_load_nvmem_locked(sdev);
		} else if (!strcmp(cmd, "reload") || !strcmp(cmd, "firmware")) {
			ret = sfa28_cal_load_firmware_locked(sdev);
			if (ret && !strcmp(cmd, "reload"))
				ret = sfa28_cal_load_nvmem_locked(sdev);
		} else {
			ret = -EINVAL;
		}
	}

	if (!ret)
		ret = sfa28_cal_push_channel_locked(sdev, sdev->cur_prim20);
	mutex_unlock(&sdev->mac_lock);

	kfree(buf);
	return ret ? ret : (ssize_t)count;
}
