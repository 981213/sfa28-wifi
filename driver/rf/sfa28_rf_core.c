// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Siflower SF19A28 Catena WFAC2x2 (Begonia) dual-band RF platform driver.
 *
 * Brings up the shared Catena RF block (which also supplies the 960 MHz clock
 * required before LB/HB WMAC MMIO access), exposes LB/HB Generic PHYs for
 * deterministic probe ordering, and coordinates housekeeping recalibration
 * IRQs across both WMAC instances.
 */

#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>

#include "sfa28_rf_priv.h"

#define SFA28_RF_BOOT_MAX_RETRIES	20
#define SFA28_RF_COLD_HEAT_RETRIES	2
#define SFA28_RF_COLD_HEAT_MS		10000
#define SFA28_RF_IRQ_CLEAR_MAX_POLLS	8

static int sfa28_rf_hw_enable(struct sfa28_rf *rf)
{
	int ret;

	if (rf->hw_enabled)
		return 0;

	/* Exit Catena SRAM power-down before enabling clocks and pulsing SYSM reset. */
	writel(0, rf->mem_ctrl);
	wmb();

	ret = clk_prepare_enable(rf->bus_clk);
	if (ret)
		goto err_mem;

	/* CATIP_SYSM_RESET is synchronous to the upstream BUS2 clock. */
	writew(1, rf->sysm_reset);
	wmb();

	ret = clk_bulk_prepare_enable(rf->num_clks, rf->clks);
	if (ret)
		goto err_bus_clk;

	ret = reset_control_deassert(rf->reset);
	if (ret)
		goto err_clks;

	rf->hw_enabled = true;
	return 0;

err_clks:
	clk_bulk_disable_unprepare(rf->num_clks, rf->clks);
err_bus_clk:
	clk_disable_unprepare(rf->bus_clk);
err_mem:
	writel(BIT(1), rf->mem_ctrl);
	return ret;
}

static void sfa28_rf_hw_disable(struct sfa28_rf *rf)
{
	if (!rf->hw_enabled)
		return;

	reset_control_assert(rf->reset);
	clk_bulk_disable_unprepare(rf->num_clks, rf->clks);
	clk_disable_unprepare(rf->bus_clk);
	writel(BIT(1), rf->mem_ctrl);
	rf->hw_enabled = false;
}

static void sfa28_rf_hw_disable_action(void *data)
{
	sfa28_rf_hw_disable(data);
}

static void sfa28_rf_irq_quiesce_action(void *data)
{
	struct sfa28_rf *rf = data;

	mutex_lock(&rf->state_lock);
	mutex_lock(&rf->cmd_lock);
	rf->removing = true;
	rf->booted = false;
	if (rf->hw_enabled)
		sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, 0);
	mutex_unlock(&rf->cmd_lock);
	mutex_unlock(&rf->state_lock);
}

int sfa28_rf_read_strict_u8(struct device *dev, const char *prop,
			    u8 *val, bool *present)
{
	struct device_node *np = dev->of_node;
	int count, ret;

	*present = false;
	if (!of_property_present(np, prop))
		return 0;

	/*
	 * Reject 4-byte cells (e.g. `<0xf4>` without `/bits/ 8`), which
	 * of_property_read_u8() would silently read as 0x00 on big-endian FDT.
	 */
	count = of_property_count_elems_of_size(np, prop, sizeof(u8));
	if (count != 1) {
		dev_err(dev,
			"%s must be a 1-byte u8 property (use `/bits/ 8`, got %d bytes)\n",
			prop, count);
		return -EINVAL;
	}

	ret = of_property_read_u8(np, prop, val);
	if (ret) {
		dev_err(dev, "failed to read %s: %d\n", prop, ret);
		return ret;
	}

	*present = true;
	return 0;
}

static int sfa28_rf_read_strict_bool(struct device *dev, const char *prop,
				     bool *present)
{
	const struct property *pp;
	int len = 0;

	*present = false;
	pp = of_find_property(dev->of_node, prop, &len);
	if (!pp)
		return 0;

	if (len != 0) {
		dev_err(dev,
			"%s must be an empty boolean property (got %d value bytes)\n",
			prop, len);
		return -EINVAL;
	}

	*present = true;
	return 0;
}

static int sfa28_rf_parse_band_pa(struct device *dev, const char *band,
				  const char *ipa_prop, const char *fem_prop,
				  bool *ext_pa, u8 fem_ctrl[8])
{
	struct device_node *np = dev->of_node;
	bool has_ipa = false;
	bool has_fem = of_property_present(np, fem_prop);
	int count, ret;

	memset(fem_ctrl, SFA28_RF_FEM_DEFAULT_OFF, 8);

	ret = sfa28_rf_read_strict_bool(dev, ipa_prop, &has_ipa);
	if (ret)
		return ret;

	if (has_ipa && has_fem) {
		dev_err(dev, "%s: %s and %s are mutually exclusive\n",
			band, ipa_prop, fem_prop);
		return -EINVAL;
	}

	/*
	 * Fail safe: never silently assume internal PA, which would overdrive
	 * an external FEM if a board DTS omits front-end properties.
	 */
	if (!has_ipa && !has_fem) {
		dev_err(dev, "%s: must specify either %s or %s in DT\n",
			band, ipa_prop, fem_prop);
		return -EINVAL;
	}

	if (has_ipa) {
		*ext_pa = false;
		return 0;
	}

	count = of_property_count_elems_of_size(np, fem_prop, sizeof(u8));
	if (count != 8) {
		dev_err(dev, "%s: %s must contain exactly 8 bytes (got %d)\n",
			band, fem_prop, count);
		return -EINVAL;
	}

	ret = of_property_read_u8_array(np, fem_prop, fem_ctrl, 8);
	if (ret) {
		dev_err(dev, "%s: failed to read %s: %d\n", band, fem_prop, ret);
		return ret;
	}

	*ext_pa = true;
	return 0;
}

static int sfa28_rf_parse_dt(struct sfa28_rf *rf)
{
	struct device *dev = rf->dev;
	bool present;
	u8 val;
	int ret;

	ret = sfa28_rf_parse_band_pa(dev, "lb", "siflower,lb-internal-pa",
				     "siflower,lb-fem-ctrl",
				     &rf->ext_pa_lb, rf->lb_fem_ctrl);
	if (ret)
		return ret;

	ret = sfa28_rf_parse_band_pa(dev, "hb", "siflower,hb-internal-pa",
				     "siflower,hb-fem-ctrl",
				     &rf->ext_pa_hb, rf->hb_fem_ctrl);
	if (ret)
		return ret;

	rf->trx_path_mask = 0xff;
	ret = sfa28_rf_read_strict_u8(dev, "siflower,trx-path-mask",
				      &val, &present);
	if (ret)
		return ret;
	if (present) {
		if (val == 0) {
			dev_err(dev, "siflower,trx-path-mask must be non-zero\n");
			return -EINVAL;
		}
		rf->trx_path_mask = val;
	}

	rf->hb_rx_step2_delay = SFA28_RF_FEM_STEP2_DELAY_DEF;
	rf->hb_tx_step2_delay = SFA28_RF_FEM_STEP2_DELAY_DEF;

	ret = sfa28_rf_read_strict_u8(dev, "siflower,hb-fem-rx-step2",
				      &val, &present);
	if (ret)
		return ret;
	if (present) {
		if (!rf->ext_pa_hb) {
			dev_err(dev,
				"siflower,hb-fem-rx-step2 requires siflower,hb-fem-ctrl\n");
			return -EINVAL;
		}
		rf->hb_rx_step2_val = val;
		rf->has_hb_step2 = true;
	}

	ret = sfa28_rf_read_strict_u8(dev, "siflower,hb-fem-rx-step2-delay",
				      &val, &present);
	if (ret)
		return ret;
	if (present) {
		if (!rf->ext_pa_hb)
			return -EINVAL;
		rf->hb_rx_step2_delay = val;
	}

	ret = sfa28_rf_read_strict_u8(dev, "siflower,hb-fem-tx-step2-delay",
				      &val, &present);
	if (ret)
		return ret;
	if (present) {
		if (!rf->ext_pa_hb)
			return -EINVAL;
		rf->hb_tx_step2_delay = val;
	}

	return sfa28_rf_parse_gain_dt(rf);
}

static int sfa28_rf_read_calibration(struct sfa28_rf *rf)
{
	struct nvmem_cell *cell;
	u8 *buf;
	size_t len = 0;

	/* Default to V4 dual-antenna protocol when calibration is absent. */
	rf->dual_cal = true;
	rf->xo_config = 0;

	cell = devm_nvmem_cell_get(rf->dev, "calibration");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -ENOENT) {
			dev_info(rf->dev,
				 "no calibration NVMEM cell; using XO=0x0, dual-cal\n");
			return 0;
		}
		return dev_err_probe(rf->dev, PTR_ERR(cell),
				     "failed to get RF calibration NVMEM cell\n");
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(rf->dev, PTR_ERR(buf),
				     "failed to read RF calibration NVMEM cell\n");

	if (len < 4) {
		dev_warn(rf->dev,
			 "RF calibration NVMEM cell too short (%zu B); using defaults\n",
			 len);
		goto out;
	}

	if (buf[0] == 'V' && buf[1] == '4') {
		rf->dual_cal = true;
	} else if ((buf[0] == 'X' && buf[1] == 'O') ||
		   (buf[0] == 'V' && (buf[1] == '2' || buf[1] == '3'))) {
		rf->dual_cal = false;
	} else {
		dev_warn(rf->dev,
			 "unknown RF calibration header %02x %02x; using defaults\n",
			 buf[0], buf[1]);
		goto out;
	}

	rf->xo_config = get_unaligned_le16(buf + 2);
	dev_info(rf->dev, "calibration NVMEM %c%c, XO=0x%04x, dual_cal=%u\n",
		 buf[0], buf[1], rf->xo_config, rf->dual_cal);

out:
	kfree(buf);
	return 0;
}

static int sfa28_rf_boot_with_retries_locked(struct sfa28_rf *rf)
{
	int attempt, ret = -EIO;

	lockdep_assert_held(&rf->cmd_lock);

	for (attempt = 0; attempt < SFA28_RF_BOOT_MAX_RETRIES; attempt++) {
		if (attempt > 0) {
			sfa28_rf_hw_disable(rf);
			msleep(1);
			ret = sfa28_rf_hw_enable(rf);
			if (ret)
				return ret;
		}

		ret = sfa28_rf_load_fw_locked(rf);
		if (ret) {
			/* Missing firmware file will not be fixed by retrying. */
			if (ret == -ENOENT || ret == -EINVAL)
				return ret;
			dev_warn(rf->dev, "RF firmware load failed (attempt %d): %d\n",
				 attempt + 1, ret);
			continue;
		}

		if (attempt > 0 && attempt <= SFA28_RF_COLD_HEAT_RETRIES) {
			dev_warn(rf->dev,
				 "running cold-boot PA warm-up before retry %d\n",
				 attempt + 1);
			sfa28_rf_heat_pa_locked(rf, SFA28_RF_COLD_HEAT_MS);
		}

		ret = sfa28_rf_boot_locked(rf);
		if (!ret)
			return 0;

		dev_warn(rf->dev, "Catena RF boot failed (attempt %d/%d): %d\n",
			 attempt + 1, SFA28_RF_BOOT_MAX_RETRIES, ret);
	}

	return ret;
}

static int sfa28_rf_notify_band_locked(struct sfa28_rf *rf, unsigned int band,
				       enum sfa28_rf_event event)
{
	struct sfa28_rf_client *client = &rf->clients[band];

	lockdep_assert_held(&rf->state_lock);
	if (!client->active || !client->cb)
		return 0;

	return client->cb(client->priv, event);
}

static int sfa28_rf_reset_and_reboot_locked(struct sfa28_rf *rf)
{
	unsigned int band;
	int ret;

	lockdep_assert_held(&rf->state_lock);

	mutex_lock(&rf->cmd_lock);
	rf->booted = false;
	sfa28_rf_hw_disable(rf);
	msleep(1);
	ret = sfa28_rf_hw_enable(rf);
	if (!ret)
		ret = sfa28_rf_boot_with_retries_locked(rf);
	if (!ret) {
		rf->booted = true;
		(void)sfa28_rf_read(rf, SFA28_RF_REG_IRQ_SOURCE);
	}
	mutex_unlock(&rf->cmd_lock);

	if (ret) {
		dev_err(rf->dev, "Catena RF recovery boot failed: %d\n", ret);
		return ret;
	}

	for (band = 0; band < SFA28_RF_NUM_BANDS; band++)
		sfa28_rf_notify_band_locked(rf, band, SFA28_RF_EVENT_FATAL_RESET);

	return 0;
}

static int sfa28_rf_handle_boot_error_locked(struct sfa28_rf *rf)
{
	unsigned int band;

	lockdep_assert_held(&rf->state_lock);
	dev_err(rf->dev, "Catena BOOT_ERROR IRQ; resetting RF and notifying WMACs\n");

	for (band = 0; band < SFA28_RF_NUM_BANDS; band++)
		sfa28_rf_notify_band_locked(rf, band, SFA28_RF_EVENT_STOP_BUSINESS);

	return sfa28_rf_reset_and_reboot_locked(rf);
}

static int sfa28_rf_resume_bands_locked(struct sfa28_rf *rf,
					unsigned int band_mask)
{
	unsigned int band;
	int err = 0;

	lockdep_assert_held(&rf->state_lock);

	for (band = 0; band < SFA28_RF_NUM_BANDS; band++) {
		int ret;

		if (!(band_mask & BIT(band)))
			continue;

		ret = sfa28_rf_notify_band_locked(rf, band,
						  SFA28_RF_EVENT_START_BUSINESS);
		if (ret) {
			dev_err(rf->dev,
				"band %u START_BUSINESS failed (%d); escalating to reset\n",
				band, ret);
			sfa28_rf_notify_band_locked(rf, band,
						    SFA28_RF_EVENT_FATAL_RESET);
			if (!err)
				err = ret;
		}
	}

	return err;
}

static int sfa28_rf_handle_app_recal_locked(struct sfa28_rf *rf, bool full_clk)
{
	unsigned int stopped_mask = 0;
	unsigned int band;
	int ret, resume_ret;

	lockdep_assert_held(&rf->state_lock);

	for (band = 0; band < SFA28_RF_NUM_BANDS; band++) {
		if (!rf->clients[band].active)
			continue;

		ret = sfa28_rf_notify_band_locked(rf, band,
						  SFA28_RF_EVENT_STOP_BUSINESS);
		if (ret) {
			dev_err(rf->dev,
				"band %u STOP_BUSINESS failed (%d); aborting %s recalibration\n",
				band, ret, full_clk ? "clock" : "system");
			sfa28_rf_resume_bands_locked(rf, stopped_mask);
			return ret;
		}
		stopped_mask |= BIT(band);
	}

	mutex_lock(&rf->cmd_lock);
	ret = full_clk ? sfa28_rf_clk_recalibrate_locked(rf) :
			 sfa28_rf_sys_calibrate_locked(rf);
	mutex_unlock(&rf->cmd_lock);

	if (ret) {
		dev_err(rf->dev, "%s recalibration failed: %d\n",
			full_clk ? "clock" : "system", ret);
		if (full_clk) {
			/*
			 * Once _APP_Deactivate has run, a failed reactivate or
			 * property restore leaves Catena in an unverified state.
			 */
			sfa28_rf_reset_and_reboot_locked(rf);
			return ret;
		}
	}

	resume_ret = sfa28_rf_resume_bands_locked(rf, stopped_mask);
	return ret ? ret : resume_ret;
}

static irqreturn_t sfa28_rf_irq_handler(int irq, void *data)
{
	struct sfa28_rf *rf = data;
	unsigned long flags;
	u16 src = 0, raw;
	int i;

	spin_lock_irqsave(&rf->irq_lock, flags);

	for (i = 0; i < SFA28_RF_IRQ_CLEAR_MAX_POLLS; i++) {
		raw = sfa28_rf_read(rf, SFA28_RF_REG_IRQ_SOURCE) &
		      SFA28_RF_IRQ_VALID_MASK;
		if (!raw)
			break;
		src |= raw;
	}

	if (!src) {
		spin_unlock_irqrestore(&rf->irq_lock, flags);
		return IRQ_NONE;
	}

	rf->irq_total++;
	for (i = 0; i < ARRAY_SIZE(rf->irq_counts); i++) {
		if (src & BIT(i))
			rf->irq_counts[i]++;
	}

	if (src & SFA28_RF_IRQ_ACTION_MASK) {
		sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, 0);
		rf->pending_irq_bits |= src;
		spin_unlock_irqrestore(&rf->irq_lock, flags);
		return IRQ_WAKE_THREAD;
	}

	spin_unlock_irqrestore(&rf->irq_lock, flags);
	return IRQ_HANDLED;
}

static int sfa28_rf_dispatch_irq_locked(struct sfa28_rf *rf, u16 pending)
{
	int ret = 0;

	lockdep_assert_held(&rf->state_lock);

	WRITE_ONCE(rf->recalibrating, true);
	dev_info(rf->dev, "handling RF IRQ 0x%03x\n", pending);

	if (pending & SFA28_RF_IRQ_BOOT_ERROR) {
		ret = sfa28_rf_handle_boot_error_locked(rf);
	} else if (pending & SFA28_RF_IRQ_CAL_REQ_CLK) {
		ret = sfa28_rf_handle_app_recal_locked(rf, true);
	} else if (pending & SFA28_RF_IRQ_CAL_REQ_SYS) {
		ret = sfa28_rf_handle_app_recal_locked(rf, false);
	} else {
		if (pending & SFA28_RF_IRQ_STOP_REQ_LB) {
			int r = sfa28_rf_notify_band_locked(rf, SFA28_RF_BAND_LB,
							    SFA28_RF_EVENT_TRX_RECALI);
			if (r && !ret)
				ret = r;
		}
		if (pending & SFA28_RF_IRQ_STOP_REQ_HB) {
			int r = sfa28_rf_notify_band_locked(rf, SFA28_RF_BAND_HB,
							    SFA28_RF_EVENT_TRX_RECALI);
			if (r && !ret)
				ret = r;
		}
	}

	if (!ret)
		rf->recal_count++;
	WRITE_ONCE(rf->recalibrating, false);
	return ret;
}

static irqreturn_t sfa28_rf_irq_thread(int irq, void *data)
{
	struct sfa28_rf *rf = data;
	unsigned long flags;
	u16 pending;

	spin_lock_irqsave(&rf->irq_lock, flags);
	pending = rf->pending_irq_bits;
	rf->pending_irq_bits = 0;
	spin_unlock_irqrestore(&rf->irq_lock, flags);

	if (!pending)
		return IRQ_HANDLED;

	mutex_lock(&rf->state_lock);
	if (rf->removing || !rf->booted) {
		mutex_unlock(&rf->state_lock);
		return IRQ_HANDLED;
	}

	(void)sfa28_rf_dispatch_irq_locked(rf, pending);

	mutex_lock(&rf->cmd_lock);
	if (!rf->removing && rf->booted)
		sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, SFA28_RF_IRQ_UNMASK);
	mutex_unlock(&rf->cmd_lock);
	mutex_unlock(&rf->state_lock);

	return IRQ_HANDLED;
}

int sfa28_rf_trigger_recal(struct sfa28_rf *rf, u16 irq_bits)
{
	int ret = 0;

	if (!(irq_bits & SFA28_RF_IRQ_ACTION_MASK) ||
	    (irq_bits & ~SFA28_RF_IRQ_ACTION_MASK))
		return -EINVAL;

	/* Serialize against any in-flight hardware IRQ thread before locking. */
	disable_irq(rf->irq);
	mutex_lock(&rf->state_lock);
	if (rf->removing || !rf->booted) {
		ret = -ENODEV;
		goto out_unlock;
	}

	/* Mask without reading IRQ_SOURCE so genuine latched IRQs stay pending. */
	mutex_lock(&rf->cmd_lock);
	sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, 0);
	mutex_unlock(&rf->cmd_lock);

	ret = sfa28_rf_dispatch_irq_locked(rf, irq_bits);

	mutex_lock(&rf->cmd_lock);
	if (!rf->removing && rf->booted)
		sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, SFA28_RF_IRQ_UNMASK);
	mutex_unlock(&rf->cmd_lock);

out_unlock:
	mutex_unlock(&rf->state_lock);
	enable_irq(rf->irq);
	return ret;
}

static struct sfa28_rf_phy *sfa28_rf_phy_from_handle(struct phy *phy)
{
	struct sfa28_rf_phy *rf_phy;

	if (!phy)
		return NULL;

	rf_phy = phy_get_drvdata(phy);
	if (!rf_phy || !rf_phy->rf || rf_phy->band >= SFA28_RF_NUM_BANDS)
		return NULL;

	return rf_phy;
}

static int sfa28_rf_phy_init(struct phy *phy)
{
	struct sfa28_rf_phy *rf_phy = sfa28_rf_phy_from_handle(phy);
	struct sfa28_rf *rf;
	struct sfa28_rf_client *client;
	int ret = 0;

	if (!rf_phy)
		return -ENODEV;

	rf = rf_phy->rf;
	mutex_lock(&rf->state_lock);
	if (!rf->booted || rf->removing) {
		ret = -EIO;
		goto out;
	}

	client = &rf->clients[rf_phy->band];
	if (!client->registered || client->active) {
		ret = -EBUSY;
		goto out;
	}

	client->active = true;
	dev_info(rf->dev, "%s-band WMAC client registered\n",
		 rf_phy->band == SFA28_RF_BAND_LB ? "low" : "high");
out:
	mutex_unlock(&rf->state_lock);
	return ret;
}

static int sfa28_rf_phy_exit(struct phy *phy)
{
	struct sfa28_rf_phy *rf_phy = sfa28_rf_phy_from_handle(phy);
	struct sfa28_rf *rf;

	if (!rf_phy)
		return -ENODEV;

	rf = rf_phy->rf;
	mutex_lock(&rf->state_lock);
	memset(&rf->clients[rf_phy->band], 0, sizeof(rf->clients[rf_phy->band]));
	mutex_unlock(&rf->state_lock);
	return 0;
}

static const struct phy_ops sfa28_rf_phy_ops = {
	.init = sfa28_rf_phy_init,
	.exit = sfa28_rf_phy_exit,
	.owner = THIS_MODULE,
};

static struct phy *sfa28_rf_xlate(struct device *dev,
				  const struct of_phandle_args *args)
{
	struct sfa28_rf *rf = dev_get_drvdata(dev);
	unsigned int band;

	if (args->args_count != 1)
		return ERR_PTR(-EINVAL);

	band = args->args[0];
	if (band >= SFA28_RF_NUM_BANDS)
		return ERR_PTR(-ENODEV);

	return rf->phys[band].phy;
}

int sfa28_rf_get_caps(struct phy *phy, struct sfa28_rf_caps *caps)
{
	struct sfa28_rf_phy *rf_phy = sfa28_rf_phy_from_handle(phy);
	struct sfa28_rf *rf;

	if (!rf_phy || !caps)
		return -EINVAL;

	rf = rf_phy->rf;
	caps->ext_pa_lb = rf->ext_pa_lb;
	caps->ext_pa_hb = rf->ext_pa_hb;
	caps->dual_cal = rf->dual_cal;
	caps->lb_base_gain = rf->lb_base_gain;
	caps->hb_base_gain = rf->hb_base_gain;
	return 0;
}
EXPORT_SYMBOL_NS_GPL(sfa28_rf_get_caps, "SFA28_RF");

int sfa28_rf_register_client(struct phy *phy, sfa28_rf_event_fn cb, void *priv)
{
	struct sfa28_rf_phy *rf_phy = sfa28_rf_phy_from_handle(phy);
	struct sfa28_rf_client *client;
	struct sfa28_rf *rf;
	int ret;

	if (!rf_phy || !cb)
		return -EINVAL;

	rf = rf_phy->rf;
	mutex_lock(&rf->state_lock);
	client = &rf->clients[rf_phy->band];
	if (client->registered || client->active) {
		mutex_unlock(&rf->state_lock);
		return -EBUSY;
	}
	client->registered = true;
	client->cb = cb;
	client->priv = priv;
	mutex_unlock(&rf->state_lock);

	ret = phy_init(phy);
	if (ret) {
		mutex_lock(&rf->state_lock);
		memset(client, 0, sizeof(*client));
		mutex_unlock(&rf->state_lock);
	}
	return ret;
}
EXPORT_SYMBOL_NS_GPL(sfa28_rf_register_client, "SFA28_RF");

void sfa28_rf_unregister_client(struct phy *phy)
{
	struct sfa28_rf_phy *rf_phy = sfa28_rf_phy_from_handle(phy);
	struct sfa28_rf *rf;
	bool active;

	if (!rf_phy)
		return;

	rf = rf_phy->rf;
	mutex_lock(&rf->state_lock);
	active = rf->clients[rf_phy->band].active;
	mutex_unlock(&rf->state_lock);

	if (active)
		phy_exit(phy);
}
EXPORT_SYMBOL_NS_GPL(sfa28_rf_unregister_client, "SFA28_RF");

int sfa28_rf_read_temp_dev(struct sfa28_rf *rf, int *temp_mc)
{
	int ret;

	mutex_lock(&rf->cmd_lock);
	if (!rf->booted || rf->removing) {
		mutex_unlock(&rf->cmd_lock);
		return -ENODEV;
	}
	if (READ_ONCE(rf->recalibrating)) {
		mutex_unlock(&rf->cmd_lock);
		return -EAGAIN;
	}
	ret = sfa28_rf_read_temp_locked(rf, temp_mc);
	mutex_unlock(&rf->cmd_lock);
	return ret;
}

int sfa28_rf_get_temp(struct phy *phy, int *temp_mc)
{
	struct sfa28_rf_phy *rf_phy = sfa28_rf_phy_from_handle(phy);

	if (!rf_phy || !temp_mc)
		return -EINVAL;

	return sfa28_rf_read_temp_dev(rf_phy->rf, temp_mc);
}
EXPORT_SYMBOL_NS_GPL(sfa28_rf_get_temp, "SFA28_RF");

#if IS_REACHABLE(CONFIG_HWMON)
static umode_t sfa28_rf_hwmon_is_visible(const void *drvdata,
					 enum hwmon_sensor_types type,
					 u32 attr, int channel)
{
	if (type != hwmon_temp || channel != 0)
		return 0;

	if (attr == hwmon_temp_input || attr == hwmon_temp_label)
		return 0444;

	return 0;
}

static int sfa28_rf_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			       u32 attr, int channel, long *val)
{
	struct sfa28_rf *rf = dev_get_drvdata(dev);
	int temp_mc, ret;

	if (type != hwmon_temp || attr != hwmon_temp_input || channel != 0)
		return -EOPNOTSUPP;

	ret = sfa28_rf_read_temp_dev(rf, &temp_mc);
	if (ret)
		return ret;

	*val = temp_mc;
	return 0;
}

static int sfa28_rf_hwmon_read_string(struct device *dev,
				      enum hwmon_sensor_types type, u32 attr,
				      int channel, const char **str)
{
	if (type != hwmon_temp || attr != hwmon_temp_label || channel != 0)
		return -EOPNOTSUPP;

	*str = "rf_die";
	return 0;
}

static const struct hwmon_ops sfa28_rf_hwmon_ops = {
	.is_visible = sfa28_rf_hwmon_is_visible,
	.read = sfa28_rf_hwmon_read,
	.read_string = sfa28_rf_hwmon_read_string,
};

static const struct hwmon_channel_info * const sfa28_rf_hwmon_info[] = {
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT | HWMON_T_LABEL),
	NULL
};

static const struct hwmon_chip_info sfa28_rf_hwmon_chip_info = {
	.ops = &sfa28_rf_hwmon_ops,
	.info = sfa28_rf_hwmon_info,
};

static int sfa28_rf_hwmon_init(struct sfa28_rf *rf)
{
	struct device *hwmon;

	hwmon = devm_hwmon_device_register_with_info(rf->dev, "sfa28_rf", rf,
						     &sfa28_rf_hwmon_chip_info,
						     NULL);
	if (IS_ERR(hwmon))
		return dev_err_probe(rf->dev, PTR_ERR(hwmon),
				     "failed to register RF hwmon device\n");
	return 0;
}
#else
static int sfa28_rf_hwmon_init(struct sfa28_rf *rf)
{
	return 0;
}
#endif

#if IS_REACHABLE(CONFIG_THERMAL) && IS_ENABLED(CONFIG_THERMAL_OF)
static int sfa28_rf_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct sfa28_rf *rf = thermal_zone_device_priv(tz);

	return sfa28_rf_read_temp_dev(rf, temp);
}

static const struct thermal_zone_device_ops sfa28_rf_thermal_ops = {
	.get_temp = sfa28_rf_thermal_get_temp,
};

static int sfa28_rf_thermal_init(struct sfa28_rf *rf)
{
	struct thermal_zone_device *tzd;

	tzd = devm_thermal_of_zone_register(rf->dev, 0, rf,
					    &sfa28_rf_thermal_ops);
	if (IS_ERR(tzd)) {
		if (PTR_ERR(tzd) == -ENODEV)
			return 0;
		return dev_err_probe(rf->dev, PTR_ERR(tzd),
				     "failed to register RF thermal zone\n");
	}
	return 0;
}
#else
static int sfa28_rf_thermal_init(struct sfa28_rf *rf)
{
	return 0;
}
#endif

static int sfa28_rf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct sfa28_rf *rf;
	unsigned int band;
	int ret;

	rf = devm_kzalloc(dev, sizeof(*rf), GFP_KERNEL);
	if (!rf)
		return -ENOMEM;

	rf->dev = dev;
	mutex_init(&rf->state_lock);
	mutex_init(&rf->cmd_lock);
	spin_lock_init(&rf->irq_lock);
	platform_set_drvdata(pdev, rf);

	ret = sfa28_rf_parse_dt(rf);
	if (ret)
		return ret;

	ret = sfa28_rf_read_calibration(rf);
	if (ret)
		return ret;

	rf->base = devm_platform_ioremap_resource_byname(pdev, "rf");
	if (IS_ERR(rf->base))
		return dev_err_probe(dev, PTR_ERR(rf->base),
				     "failed to map RF MMIO\n");

	rf->mem_ctrl = devm_platform_ioremap_resource_byname(pdev,
							     "memory-control");
	if (IS_ERR(rf->mem_ctrl))
		return dev_err_probe(dev, PTR_ERR(rf->mem_ctrl),
				     "failed to map RF memory-control\n");

	rf->sysm_reset = devm_platform_ioremap_resource_byname(pdev,
							       "system-reset");
	if (IS_ERR(rf->sysm_reset))
		return dev_err_probe(dev, PTR_ERR(rf->sysm_reset),
				     "failed to map RF system-reset\n");

	rf->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rf->reset))
		return dev_err_probe(dev, PTR_ERR(rf->reset),
				     "failed to get RF reset\n");

	rf->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(rf->bus_clk))
		return dev_err_probe(dev, PTR_ERR(rf->bus_clk),
				     "failed to get RF bus clock\n");

	rf->num_clks = devm_clk_bulk_get_all(dev, &rf->clks);
	if (rf->num_clks < 0)
		return dev_err_probe(dev, rf->num_clks,
				     "failed to get RF clocks\n");

	rf->irq = platform_get_irq(pdev, 0);
	if (rf->irq < 0)
		return rf->irq;

	ret = sfa28_rf_hw_enable(rf);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable RF hardware\n");

	ret = devm_add_action_or_reset(dev, sfa28_rf_hw_disable_action, rf);
	if (ret)
		return ret;

	mutex_lock(&rf->cmd_lock);
	sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, 0);
	ret = sfa28_rf_boot_with_retries_locked(rf);
	if (!ret) {
		rf->booted = true;
		/* Clear any latched boot-time IRQ status before unmasking. */
		(void)sfa28_rf_read(rf, SFA28_RF_REG_IRQ_SOURCE);
	}
	mutex_unlock(&rf->cmd_lock);
	if (ret)
		return dev_err_probe(dev, ret, "Catena Begonia RF boot failed\n");

	ret = devm_request_threaded_irq(dev, rf->irq,
					sfa28_rf_irq_handler,
					sfa28_rf_irq_thread,
					IRQF_ONESHOT, dev_name(dev), rf);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request RF IRQ %d\n",
				     rf->irq);

	ret = devm_add_action_or_reset(dev, sfa28_rf_irq_quiesce_action, rf);
	if (ret)
		return ret;

	mutex_lock(&rf->cmd_lock);
	sfa28_rf_write(rf, SFA28_RF_REG_IRQ_ENABLE, SFA28_RF_IRQ_UNMASK);
	mutex_unlock(&rf->cmd_lock);

	for (band = 0; band < SFA28_RF_NUM_BANDS; band++) {
		struct sfa28_rf_phy *rf_phy = &rf->phys[band];

		rf_phy->rf = rf;
		rf_phy->band = band;
		rf_phy->phy = devm_phy_create(dev, NULL, &sfa28_rf_phy_ops);
		if (IS_ERR(rf_phy->phy))
			return dev_err_probe(dev, PTR_ERR(rf_phy->phy),
					     "failed to create RF PHY %u\n",
					     band);
		phy_set_drvdata(rf_phy->phy, rf_phy);
	}

	provider = devm_of_phy_provider_register(dev, sfa28_rf_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(dev, PTR_ERR(provider),
				     "failed to register RF PHY provider\n");

	ret = sfa28_rf_hwmon_init(rf);
	if (ret)
		return ret;

	ret = sfa28_rf_thermal_init(rf);
	if (ret)
		return ret;

	ret = sfa28_rf_debugfs_init(rf);
	if (ret)
		return ret;

	dev_info(dev,
		 "Catena %s RF ready (hw=0x%04x fw=%u.%u.%u lb=%s hb=%s base=%u/%u trx=0x%02x dual_cal=%u)\n",
		 rf->fw_target == 2 ? "Begonia" : "unknown",
		 rf->hw_version, rf->fw_major, rf->fw_minor, rf->fw_build,
		 rf->ext_pa_lb ? "expa" : "ipa",
		 rf->ext_pa_hb ? "expa" : "ipa",
		 rf->lb_base_gain, rf->hb_base_gain,
		 rf->trx_path_mask, rf->dual_cal);
	return 0;
}

static const struct of_device_id sfa28_rf_of_match[] = {
	{ .compatible = "siflower,sf19a2890-rf" },
	{ }
};
MODULE_DEVICE_TABLE(of, sfa28_rf_of_match);

static struct platform_driver sfa28_rf_driver = {
	.probe = sfa28_rf_probe,
	.driver = {
		.name = "sfa28_rf",
		.of_match_table = sfa28_rf_of_match,
	},
};
module_platform_driver(sfa28_rf_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Chuanhong Guo <gch981213@gmail.com>");
MODULE_DESCRIPTION("Siflower SF19A28 Catena Begonia dual-band RF driver");
