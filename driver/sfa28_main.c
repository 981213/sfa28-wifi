// SPDX-License-Identifier: GPL-2.0-only
/*
 * Siflower SF19A28 open-source WiFi platform driver.
 *
 * Manages M_SFDSP_0 (LB 2.4 GHz) and M_SFDSP_1 (HB 5 GHz) clocks, resets,
 * ELF32 firmware loading, IRAM IPC rings, streaming defmt logs, and crash
 * dump capture over Linux 6.18+.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_net.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <net/mac80211.h>

#include "sfa28_wifi.h"

#define SFA28_RECOVERY_MAX_PER_WINDOW	3U
#define SFA28_RECOVERY_WINDOW_MS	60000U

static bool auto_recovery = true;
module_param(auto_recovery, bool, 0644);
MODULE_PARM_DESC(auto_recovery,
		 "Automatically reset, reload firmware, and restart mac80211 on single-band crash (default=1)");

static DEFINE_SPINLOCK(sfa28_shram_mux_lock);

bool sfa28_auto_recovery_enabled(void)
{
	return READ_ONCE(auto_recovery);
}

void sfa28_schedule_recovery(struct sfa28_dev *sdev)
{
	if (!sfa28_auto_recovery_enabled())
		return;
	if (READ_ONCE(sdev->removing) || READ_ONCE(sdev->closing) ||
	    !READ_ONCE(sdev->hw_registered))
		return;
	/*
	 * Run recovery on system_long_wq (separate from crash_work on system_wq)
	 * so recovery_work can safely cancel_work_sync(&sdev->crash_work).
	 */
	queue_work(system_long_wq, &sdev->recovery_work);
}

static const struct sfa28_band_cfg sfa28_lb_cfg = {
	.band = SFA28_BAND_LB,
	.name = "lb",
	.fw_name = "sfa28_lb_fw.elf",
	.agc_fw_name = "agcram_24g.bin",
	.bus_clk_name = "bus2_clk",
	.iram_phys = SFA28_IRAM_LB_PHYS,
	.ldpc_max_bytes = 980U,
	.rx_page_order = 0,
	.default_freq = 2437U,
};

static const struct sfa28_band_cfg sfa28_hb_cfg = {
	.band = SFA28_BAND_HB,
	.name = "hb",
	.fw_name = "sfa28_hb_fw.elf",
	.agc_fw_name = "agcram.bin",
	.bus_clk_name = "bus3_clk",
	.iram_phys = SFA28_IRAM_HB_PHYS,
	.ldpc_max_bytes = 1500U,
	.rx_page_order = 0,
	.default_freq = 5180U,
};

/*
 * Ensure this band's WiFi SHRAM is routed to normal WiFi mode (not Logic
 * Analyzer capture): bit 1 = 2.4 GHz SHRAM mux, bit 0 = 5 GHz SHRAM mux.
 */
static void sfa28_configure_shram_mux(struct sfa28_dev *sdev)
{
	void __iomem *reg;
	unsigned long flags;
	u8 val;

	reg = ioremap(SFA28_SYSM_SHARE_RAM_SEL_PHYS, 4);
	if (!reg) {
		dev_warn(sdev->dev, "failed to map SHARE_RAM_SEL\n");
		return;
	}

	spin_lock_irqsave(&sfa28_shram_mux_lock, flags);
	val = readb(reg);
	if (sdev->cfg->band == SFA28_BAND_LB)
		val &= ~BIT(1);
	else
		val &= ~BIT(0);
	writeb(val, reg);
	spin_unlock_irqrestore(&sfa28_shram_mux_lock, flags);

	iounmap(reg);
}

static void sfa28_dsp_start(struct sfa28_dev *sdev)
{
	/*
	 * M6251 reset vector is latched from SI_ExceptionBase[28:12] using the
	 * uncached KSEG1 alias of the firmware slot (0xA1F00000 / 0xA2000000).
	 */
	u32 entry_kseg1 = 0xA0000000U | (u32)(sdev->dsp_phys & 0x1FFFFFFFU);

	writel(0, sdev->dsp_ctrl + SFA28_DSP_POR_RESETN);
	wmb();

	writel((entry_kseg1 >> 12) & 0xFFU,
	       sdev->dsp_ctrl + SFA28_DSP_EXC_BASE_12_19);
	writel((entry_kseg1 >> 20) & 0xFFU,
	       sdev->dsp_ctrl + SFA28_DSP_EXC_BASE_20_27);
	writel((entry_kseg1 >> 28) & 0xFFU,
	       sdev->dsp_ctrl + SFA28_DSP_EXC_BASE_28);
	wmb();

	/* Release AXI bus reset then core POR reset. */
	writel(0x2U, sdev->dsp_ctrl + SFA28_DSP_ARESETN);
	wmb();
	writel(0x1U, sdev->dsp_ctrl + SFA28_DSP_POR_RESETN);
	wmb();

	WRITE_ONCE(sdev->dsp_running, true);
}

static void sfa28_dsp_stop(struct sfa28_dev *sdev)
{
	if (!sdev->dsp_ctrl)
		return;

	/*
	 * SF19A28 silicon erratum: stop M6251 strictly by clearing POR_RESETN.
	 * NEVER clear ARESETN alone or the AXI bus bridge will lock up.
	 */
	writel(0, sdev->dsp_ctrl + SFA28_DSP_POR_RESETN);
	wmb();
	udelay(10);

	WRITE_ONCE(sdev->dsp_running, false);
}

static int sfa28_hw_enable(struct sfa28_dev *sdev)
{
	int ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(sdev->iram_clks),
				      sdev->iram_clks);
	if (ret)
		return ret;
	sdev->iram_enabled = true;

	ret = reset_control_deassert(sdev->iram_reset);
	if (ret)
		goto err_iram_clks;

	sfa28_configure_shram_mux(sdev);

	ret = clk_prepare_enable(sdev->system_clk);
	if (ret)
		goto err_iram_rst;

	/* Exit internal SRAM power-down before pulsing SYSM_RESET. */
	writel(0, sdev->mem_ctrl);
	wmb();

	/*
	 * Hardware requirement: pulse SF_WIFI_{1,2}_SYSM_RESET (0 -> 1) after
	 * upstream bus clock enable so M6251 restarts cleanly across reloads.
	 */
	writew(0, sdev->sysm_reset);
	wmb();
	udelay(10);
	writew(1, sdev->sysm_reset);
	wmb();
	udelay(10);

	ret = clk_set_rate(sdev->wlan_clk, 375000000);
	if (ret) {
		dev_err(sdev->dev, "failed to set wlan_clk to 375 MHz: %d\n", ret);
		goto err_sys_clk;
	}
	ret = clk_prepare_enable(sdev->wlan_clk);
	if (ret)
		goto err_sys_clk;

	ret = clk_prepare_enable(sdev->bus_clk);
	if (ret)
		goto err_wlan_clk;

	ret = clk_prepare_enable(sdev->axis_clk);
	if (ret)
		goto err_bus_clk;

	ret = clk_prepare_enable(sdev->dsp_clk);
	if (ret)
		goto err_axis_clk;

	if (sdev->cfg->band == SFA28_BAND_LB) {
		ret = clk_set_rate(sdev->wlan_clk, 300000000);
		if (ret) {
			dev_err(sdev->dev, "failed to set LB wlan_clk: %d\n", ret);
			goto err_dsp_clk;
		}
		ret = clk_set_rate(sdev->bus_clk, 300000000);
		if (ret) {
			dev_err(sdev->dev, "failed to set LB bus_clk: %d\n", ret);
			goto err_dsp_clk;
		}
		ret = clk_set_rate(sdev->dsp_clk, 375000000);
		if (ret) {
			dev_err(sdev->dev, "failed to set LB dsp_clk: %d\n", ret);
			goto err_dsp_clk;
		}
	}

	ret = reset_control_deassert(sdev->wlan_reset);
	if (ret)
		goto err_dsp_clk;

	sdev->hw_enabled = true;
	return 0;

err_dsp_clk:
	clk_disable_unprepare(sdev->dsp_clk);
err_axis_clk:
	clk_disable_unprepare(sdev->axis_clk);
err_bus_clk:
	clk_disable_unprepare(sdev->bus_clk);
err_wlan_clk:
	clk_disable_unprepare(sdev->wlan_clk);
err_sys_clk:
	writel(BIT(1), sdev->mem_ctrl);
	clk_disable_unprepare(sdev->system_clk);
err_iram_rst:
	reset_control_assert(sdev->iram_reset);
err_iram_clks:
	clk_bulk_disable_unprepare(ARRAY_SIZE(sdev->iram_clks),
				   sdev->iram_clks);
	sdev->iram_enabled = false;
	return ret;
}

static void sfa28_hw_disable(struct sfa28_dev *sdev)
{
	if (sdev->hw_enabled) {
		reset_control_assert(sdev->wlan_reset);
		writel(BIT(1), sdev->mem_ctrl);
		clk_disable_unprepare(sdev->dsp_clk);
		clk_disable_unprepare(sdev->axis_clk);
		clk_disable_unprepare(sdev->bus_clk);
		clk_disable_unprepare(sdev->wlan_clk);
		clk_disable_unprepare(sdev->system_clk);
		sdev->hw_enabled = false;
	}

	if (sdev->iram_enabled) {
		reset_control_assert(sdev->iram_reset);
		clk_bulk_disable_unprepare(ARRAY_SIZE(sdev->iram_clks),
					   sdev->iram_clks);
		sdev->iram_enabled = false;
	}
}

/*
 * Cold-reset a single WiFi band (LB or HB) without touching shared IRAM clocks
 * or shared iram_reset so the sibling band stays live during dual-band traffic.
 *
 * SF19A28 hardware detail: pulsing SF_WIFI_{1,2}_SYSM_RESET resets the band's
 * peripheral clock controller (REG_GATE and REG_BOE / Bus Output Enable) back
 * to 0. We must therefore disable and re-enable this band's exclusive clocks
 * around the SYSM_RESET pulse so CCF restores REG_GATE and REG_BOE before any
 * wlan_base MMIO access (reading wlan_base with BOE=0 hangs the CPU bus).
 */
static int sfa28_hw_reset_band(struct sfa28_dev *sdev)
{
	u32 sig;
	int ret;

	/* Stop M6251 strictly via POR_RESETN=0 (never ARESETN alone). */
	sfa28_dsp_stop(sdev);

	/* Assert exclusive WLAN reset and gate per-band clocks before SYSM_RESET. */
	ret = reset_control_assert(sdev->wlan_reset);
	if (ret) {
		dev_err(sdev->dev, "single-band wlan_reset assert failed: %d\n",
			ret);
		return ret;
	}
	writel(BIT(1), sdev->mem_ctrl);
	wmb();
	udelay(20);

	clk_disable_unprepare(sdev->dsp_clk);
	clk_disable_unprepare(sdev->axis_clk);
	clk_disable_unprepare(sdev->bus_clk);
	clk_disable_unprepare(sdev->wlan_clk);
	sdev->hw_enabled = false;

	/* Exit internal SRAM power-down and pulse SYSM_RESET (0 -> 1). */
	writel(0, sdev->mem_ctrl);
	wmb();
	writew(0, sdev->sysm_reset);
	wmb();
	udelay(10);
	writew(1, sdev->sysm_reset);
	wmb();
	udelay(10);
	writel(0, sdev->mem_ctrl);
	wmb();

	/* Re-enable per-band clocks so CCF restores REG_GATE + REG_BOE. */
	ret = clk_set_rate(sdev->wlan_clk, 375000000);
	if (ret) {
		dev_err(sdev->dev, "single-band wlan_clk set_rate failed: %d\n",
			ret);
		goto err_sys_clk;
	}
	ret = clk_prepare_enable(sdev->wlan_clk);
	if (ret)
		goto err_sys_clk;

	ret = clk_prepare_enable(sdev->bus_clk);
	if (ret)
		goto err_wlan_clk;

	ret = clk_prepare_enable(sdev->axis_clk);
	if (ret)
		goto err_bus_clk;

	ret = clk_prepare_enable(sdev->dsp_clk);
	if (ret)
		goto err_axis_clk;

	if (sdev->cfg->band == SFA28_BAND_LB) {
		ret = clk_set_rate(sdev->wlan_clk, 300000000);
		if (ret)
			goto err_dsp_clk;
		ret = clk_set_rate(sdev->bus_clk, 300000000);
		if (ret)
			goto err_dsp_clk;
		ret = clk_set_rate(sdev->dsp_clk, 375000000);
		if (ret)
			goto err_dsp_clk;
	}

	ret = reset_control_deassert(sdev->wlan_reset);
	if (ret) {
		dev_err(sdev->dev,
			"single-band wlan_reset deassert failed: %d\n", ret);
		goto err_dsp_clk;
	}
	udelay(20);

	sdev->hw_enabled = true;
	sfa28_configure_shram_mux(sdev);

	sig = readl(sdev->wlan_base + SFA28_IPC_APP_SIGNATURE);
	if (sig != SFA28_IPC_SIGNATURE_VAL) {
		dev_err(sdev->dev,
			"IPC signature mismatch after single-band reset: 0x%08x\n",
			sig);
		return -ENODEV;
	}
	return 0;

err_dsp_clk:
	clk_disable_unprepare(sdev->dsp_clk);
err_axis_clk:
	clk_disable_unprepare(sdev->axis_clk);
err_bus_clk:
	clk_disable_unprepare(sdev->bus_clk);
err_wlan_clk:
	clk_disable_unprepare(sdev->wlan_clk);
err_sys_clk:
	writel(BIT(1), sdev->mem_ctrl);
	clk_disable_unprepare(sdev->system_clk);
	return ret;
}

static void sfa28_recovery_work_fn(struct work_struct *work)
{
	struct sfa28_dev *sdev = container_of(work, struct sfa28_dev,
					      recovery_work);
	unsigned long now = jiffies;
	bool need_restart;
	int ret;

	if (READ_ONCE(sdev->removing) || READ_ONCE(sdev->closing) ||
	    !READ_ONCE(sdev->hw_registered) || !sfa28_auto_recovery_enabled() ||
	    !READ_ONCE(sdev->crashed))
		return;

	/*
	 * Serialize recovery with mac80211 interface lifecycle under wiphy_lock
	 * (same lock order as mac80211 callbacks: wiphy_lock -> mac_lock) so an
	 * idle PHY cannot open an interface concurrently with restart replay.
	 */
	wiphy_lock(sdev->hw->wiphy);

	if (READ_ONCE(sdev->removing) || READ_ONCE(sdev->closing) ||
	    !READ_ONCE(sdev->hw_registered) || !sfa28_auto_recovery_enabled() ||
	    !READ_ONCE(sdev->crashed)) {
		wiphy_unlock(sdev->hw->wiphy);
		return;
	}

	/* Bound recovery loops to 3 attempts per 60 seconds. */
	if (sdev->recovery_window_count == 0 ||
	    time_after(now, sdev->recovery_window_start +
			    msecs_to_jiffies(SFA28_RECOVERY_WINDOW_MS))) {
		sdev->recovery_window_start = now;
		sdev->recovery_window_count = 0;
	}
	if (sdev->recovery_window_count >= SFA28_RECOVERY_MAX_PER_WINDOW) {
		dev_err(sdev->dev,
			"%s: automatic crash recovery rate-limited (%u crashes in %u ms); halting band\n",
			sdev->cfg->name, sdev->recovery_window_count,
			SFA28_RECOVERY_WINDOW_MS);
		wiphy_unlock(sdev->hw->wiphy);
		return;
	}
	sdev->recovery_window_count++;

	dev_warn(sdev->dev,
		 "%s: starting single-band automatic crash recovery (attempt #%u)\n",
		 sdev->cfg->name, sdev->recovery_count + 1U);

	WRITE_ONCE(sdev->recovering, true);
	WRITE_ONCE(sdev->phy_ready, false);
	cancel_work_sync(&sdev->tim_work);

	mutex_lock(&sdev->mac_lock);

	need_restart = sdev->active_vif != NULL || sdev->mon_count > 0 ||
		       READ_ONCE(sdev->rx.running) ||
		       READ_ONCE(sdev->tx.running);

	/* Quiesce host data plane and mask all IPC IRQs for this band. */
	sfa28_tx_quiesce_submit(sdev);
	sfa28_ipc_tx_irq_disable(sdev);
	sfa28_rx_fini_pre_reset(sdev);
	sfa28_tx_fini_pre_reset(sdev);

	if (sdev->hw_enabled) {
		writel(0xFFFFFFFFU,
		       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
		writel(0xFFFFFFFFU, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);
		wmb();
	}
	if (sdev->irq_requested)
		synchronize_irq(sdev->ipc_irq);

	/*
	 * Drain any pre-reset crash_work (on system_wq) now that IRQs are
	 * masked so a delayed old crash notification cannot fault the new boot.
	 */
	cancel_work_sync(&sdev->crash_work);

	/* Ensure crash dump is captured before resetting DSP/IRAM/crash_buf. */
	sfa28_ipc_capture_crash_and_clear_buf(sdev);

	/* Cold-reset this band only (shared IRAM stays live for sibling band). */
	ret = sfa28_hw_reset_band(sdev);
	if (ret) {
		dev_err(sdev->dev, "%s: single-band reset failed: %d\n",
			sdev->cfg->name, ret);
		goto err_unlock;
	}

	/* M6251 & Host DMA are now quiesced: safe to release deferred DMA rings. */
	sfa28_tx_fini_post_reset(sdev);
	sfa28_rx_fini_post_reset(sdev);
	sfa28_dma_release_quarantine(sdev);

	/*
	 * Reset driver SoftMAC mirrors because ieee80211_restart_hw() replays
	 * start -> add_interface -> config -> sta_state -> set_key -> start_ap
	 * without invoking ops->stop() or remove_interface() first.
	 */
	sdev->active_vif = NULL;
	sdev->vif_role = SFA28_VIF_ROLE_NONE;
	sdev->mon_count = 0;
	sdev->assoc_sta_count = 0;
	sdev->beacon_enabled = false;
	eth_zero_addr(sdev->active_bssid);
	sfa28_sec_clear_all_locked(sdev);

	/*
	 * Reset IRAM IPC rings (preserving fw_boot_count) and advance the host
	 * boot generation BEFORE restarting M6251 so any new-boot crash during
	 * initialization is captured and never discarded.
	 */
	sfa28_ipc_reset_for_recovery(sdev);

	ret = sfa28_elf_load_firmware(sdev);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery ELF load failed: %d\n",
			sdev->cfg->name, ret);
		goto err_dsp_stop;
	}

	sfa28_dsp_start(sdev);

	ret = sfa28_ipc_wait_ready(sdev, SFA28_BOOT_TIMEOUT_MS);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery firmware boot timeout: %d\n",
			sdev->cfg->name, ret);
		goto err_dsp_stop;
	}

	ret = sfa28_phy_load_microcode(sdev);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery PHY microcode load failed: %d\n",
			sdev->cfg->name, ret);
		goto err_dsp_stop;
	}

	ret = sfa28_phy_reinit(sdev);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery PHY/MAC init failed: %d\n",
			sdev->cfg->name, ret);
		goto err_dsp_stop;
	}

	ret = sfa28_rx_init(sdev);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery RX init failed: %d\n",
			sdev->cfg->name, ret);
		goto err_dsp_stop;
	}

	ret = sfa28_tx_init(sdev);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery TX init failed: %d\n",
			sdev->cfg->name, ret);
		sfa28_rx_fini_pre_reset(sdev);
		goto err_dsp_stop;
	}

	/* Verify the newly booted firmware did not crash during init. */
	if (READ_ONCE(sdev->crashed)) {
		dev_err(sdev->dev,
			"%s: firmware crashed during recovery initialization\n",
			sdev->cfg->name);
		sfa28_rx_fini_pre_reset(sdev);
		sfa28_tx_fini_pre_reset(sdev);
		goto err_dsp_stop;
	}

	WRITE_ONCE(sdev->recovery_count, READ_ONCE(sdev->recovery_count) + 1U);
	WRITE_ONCE(sdev->recovering, false);
	mutex_unlock(&sdev->mac_lock);

	if (need_restart && !READ_ONCE(sdev->removing) &&
	    !READ_ONCE(sdev->closing) && READ_ONCE(sdev->hw_registered)) {
		dev_info(sdev->dev,
			 "%s: firmware reloaded (boot_count=%u recoveries=%u), invoking ieee80211_restart_hw\n",
			 sdev->cfg->name, READ_ONCE(sdev->boot_count),
			 READ_ONCE(sdev->recovery_count));
		ieee80211_restart_hw(sdev->hw);
	} else {
		dev_info(sdev->dev,
			 "%s: idle firmware reloaded (boot_count=%u recoveries=%u)\n",
			 sdev->cfg->name, READ_ONCE(sdev->boot_count),
			 READ_ONCE(sdev->recovery_count));
	}
	wiphy_unlock(sdev->hw->wiphy);
	return;

err_dsp_stop:
	sfa28_dsp_stop(sdev);
	sfa28_rx_fini_post_reset(sdev);
	sfa28_tx_fini_post_reset(sdev);
	/* Keep any newly quarantined DMA buffers until a future wlan_reset or remove(). */
err_unlock:
	WRITE_ONCE(sdev->phy_ready, false);
	WRITE_ONCE(sdev->crashed, true);
	WRITE_ONCE(sdev->recovering, false);
	mutex_unlock(&sdev->mac_lock);
	wiphy_unlock(sdev->hw->wiphy);
}

static int sfa28_wifi_probe(struct platform_device *pdev)
{
	const struct sfa28_band_cfg *cfg = of_device_get_match_data(&pdev->dev);
	struct sfa28_dev *sdev;
	struct device_node *mem_node;
	struct resource mem_res;
	int ret;

	if (!cfg)
		return -EINVAL;

	sdev = devm_kzalloc(&pdev->dev, sizeof(*sdev), GFP_KERNEL);
	if (!sdev)
		return -ENOMEM;

	sdev->pdev = pdev;
	sdev->dev = &pdev->dev;
	sdev->cfg = cfg;
	mutex_init(&sdev->mac_lock);
	INIT_WORK(&sdev->recovery_work, sfa28_recovery_work_fn);
	platform_set_drvdata(pdev, sdev);

	if (of_get_mac_address(sdev->dev->of_node, sdev->mac_addr)) {
		sdev->mac_addr[0] = 0x02;
		sdev->mac_addr[1] = 0x53;
		sdev->mac_addr[2] = 0x46;
		sdev->mac_addr[3] = 0x28;
		sdev->mac_addr[4] = 0x00;
		sdev->mac_addr[5] = (u8)(cfg->band + 1);
	} else if (cfg->band == SFA28_BAND_HB) {
		eth_addr_inc(sdev->mac_addr);
	}

	/* Acquire Catena RF PHY (defers probe until sfa28_rf.ko has booted RF). */
	sdev->rf_phy = devm_phy_get(sdev->dev, "rf");
	if (IS_ERR(sdev->rf_phy))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->rf_phy),
				     "failed to acquire RF PHY\n");

	sdev->wlan_base = devm_platform_ioremap_resource_byname(pdev, "wlan");
	if (IS_ERR(sdev->wlan_base))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->wlan_base),
				     "failed to map 'wlan'\n");

	sdev->dsp_ctrl = devm_platform_ioremap_resource_byname(pdev,
							       "dsp-control");
	if (IS_ERR(sdev->dsp_ctrl))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->dsp_ctrl),
				     "failed to map 'dsp-control'\n");

	sdev->mem_ctrl = devm_platform_ioremap_resource_byname(pdev,
							       "memory-control");
	if (IS_ERR(sdev->mem_ctrl))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->mem_ctrl),
				     "failed to map 'memory-control'\n");

	sdev->sysm_reset = devm_platform_ioremap_resource_byname(pdev,
								 "system-reset");
	if (IS_ERR(sdev->sysm_reset))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->sysm_reset),
				     "failed to map 'system-reset'\n");

	mem_node = of_parse_phandle(sdev->dev->of_node, "memory-region", 0);
	if (!mem_node)
		return dev_err_probe(sdev->dev, -ENODEV,
				     "missing 'memory-region'\n");

	ret = of_address_to_resource(mem_node, 0, &mem_res);
	of_node_put(mem_node);
	if (ret)
		return dev_err_probe(sdev->dev, ret,
				     "invalid 'memory-region'\n");

	sdev->dsp_phys = mem_res.start;
	sdev->dsp_mem_size = resource_size(&mem_res);
	sdev->dsp_mem = devm_ioremap(sdev->dev, sdev->dsp_phys,
				     sdev->dsp_mem_size);
	if (!sdev->dsp_mem)
		return dev_err_probe(sdev->dev, -ENOMEM,
				     "failed to map DSP memory-region\n");

	sdev->iram_base = devm_ioremap(sdev->dev, cfg->iram_phys,
				       SFA28_IRAM_BAND_SIZE);
	if (!sdev->iram_base)
		return dev_err_probe(sdev->dev, -ENOMEM,
				     "failed to map IRAM window\n");

	/* interrupts[1] is IPC_HOST (GIC 89 for LB, GIC 185 for HB). */
	sdev->ipc_irq = platform_get_irq(pdev, 1);
	if (sdev->ipc_irq < 0)
		return sdev->ipc_irq;

	sdev->system_clk = devm_clk_get(sdev->dev, "system_clk");
	if (IS_ERR(sdev->system_clk))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->system_clk),
				     "failed to get system_clk\n");

	sdev->wlan_clk = devm_clk_get(sdev->dev, "wlan_clk");
	if (IS_ERR(sdev->wlan_clk))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->wlan_clk),
				     "failed to get wlan_clk\n");

	sdev->bus_clk = devm_clk_get(sdev->dev, cfg->bus_clk_name);
	if (IS_ERR(sdev->bus_clk))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->bus_clk),
				     "failed to get %s\n", cfg->bus_clk_name);

	sdev->axis_clk = devm_clk_get(sdev->dev, "axis_clk");
	if (IS_ERR(sdev->axis_clk))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->axis_clk),
				     "failed to get axis_clk\n");

	sdev->dsp_clk = devm_clk_get(sdev->dev, "m_SFDSPclk");
	if (IS_ERR(sdev->dsp_clk))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->dsp_clk),
				     "failed to get m_SFDSPclk\n");

	sdev->iram_clks[0].id = "iram_cpu";
	sdev->iram_clks[1].id = "iram_bus1";
	sdev->iram_clks[2].id = "iram_bus2";
	sdev->iram_clks[3].id = "iram_bus3";
	ret = devm_clk_bulk_get(sdev->dev, ARRAY_SIZE(sdev->iram_clks),
				sdev->iram_clks);
	if (ret)
		return dev_err_probe(sdev->dev, ret,
				     "failed to get IRAM clocks\n");

	sdev->wlan_reset = devm_reset_control_get_exclusive(sdev->dev,
							    "wlan_reset");
	if (IS_ERR(sdev->wlan_reset))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->wlan_reset),
				     "failed to get wlan_reset\n");

	sdev->iram_reset = devm_reset_control_get_shared(sdev->dev,
							 "iram_reset");
	if (IS_ERR(sdev->iram_reset))
		return dev_err_probe(sdev->dev, PTR_ERR(sdev->iram_reset),
				     "failed to get iram_reset\n");

	/* Ensure M6251 is held in POR reset before touching subsystem clocks/reset. */
	sfa28_dsp_stop(sdev);

	ret = sfa28_hw_enable(sdev);
	if (ret)
		return ret;

	ret = sfa28_ipc_init(sdev);
	if (ret)
		goto err_hw_disable;

	ret = sfa28_elf_load_firmware(sdev);
	if (ret)
		goto err_ipc_fini;

	sfa28_dsp_start(sdev);

	ret = sfa28_ipc_wait_ready(sdev, SFA28_BOOT_TIMEOUT_MS);
	if (ret)
		goto err_dsp_stop;

	ret = sfa28_phy_load_microcode(sdev);
	if (ret)
		goto err_dsp_stop;

	ret = sfa28_phy_init(sdev);
	if (ret)
		goto err_dsp_stop;

	ret = sfa28_rx_init(sdev);
	if (ret)
		goto err_phy_fini;

	ret = sfa28_tx_init(sdev);
	if (ret)
		goto err_rx_fini;

	ret = sfa28_mac80211_register(sdev);
	if (ret)
		goto err_tx_fini;

	sfa28_debugfs_init(sdev);
	return 0;

err_tx_fini:
	sfa28_rx_fini_pre_reset(sdev);
	sfa28_tx_fini_pre_reset(sdev);
	goto err_phy_fini;
err_rx_fini:
	sfa28_rx_fini_pre_reset(sdev);
err_phy_fini:
	sfa28_phy_fini(sdev);
err_dsp_stop:
	sfa28_dsp_stop(sdev);
err_ipc_fini:
	sfa28_ipc_fini(sdev);
err_hw_disable:
	sfa28_hw_disable(sdev);
	sfa28_tx_fini_post_reset(sdev);
	sfa28_rx_fini_post_reset(sdev);
	sfa28_mac80211_free(sdev);
	sfa28_dma_release_quarantine(sdev);
	return ret;
}

static void sfa28_wifi_remove(struct platform_device *pdev)
{
	struct sfa28_dev *sdev = platform_get_drvdata(pdev);

	/*
	 * Block and drain automatic crash recovery before unregistering
	 * mac80211 so ieee80211_restart_hw() can never race with teardown.
	 */
	WRITE_ONCE(sdev->removing, true);
	cancel_work_sync(&sdev->recovery_work);

	sfa28_mac80211_unregister(sdev);
	/* Stop shared NAPI via rx_fini_pre_reset() before tearing down TX state. */
	sfa28_rx_fini_pre_reset(sdev);
	sfa28_tx_fini_pre_reset(sdev);
	sfa28_phy_fini(sdev);

	/*
	 * Signal shutdown and detach the refcounted log_stream BEFORE removing
	 * debugfs entries so debugfs_remove_recursive() cannot deadlock on an
	 * active blocking read(). Open fds/epoll registrations keep log_stream
	 * alive via kref until closed.
	 */
	WRITE_ONCE(sdev->closing, true);
	sfa28_ipc_detach_log_stream(sdev);
	sfa28_debugfs_fini(sdev);

	sfa28_dsp_stop(sdev);
	sfa28_ipc_fini(sdev);
	cancel_work_sync(&sdev->recovery_work);
	sfa28_hw_disable(sdev);
	/* Both M6251 (POR_RESETN=0) and Host DMA (wlan_reset) are now quiesced. */
	sfa28_tx_fini_post_reset(sdev);
	sfa28_rx_fini_post_reset(sdev);
	/* Keep ieee80211_hw alive until deferred TX skbs are freed above. */
	sfa28_mac80211_free(sdev);
	sfa28_dma_release_quarantine(sdev);

	dev_info(sdev->dev, "removed %s\n", sdev->cfg->name);
}

static const struct of_device_id sfa28_wifi_of_match[] = {
	{ .compatible = "siflower,sf19a2890-lb-wmac", .data = &sfa28_lb_cfg },
	{ .compatible = "siflower,sf19a2890-hb-wmac", .data = &sfa28_hb_cfg },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sfa28_wifi_of_match);

static struct platform_driver sfa28_wifi_driver = {
	.probe = sfa28_wifi_probe,
	.remove = sfa28_wifi_remove,
	.driver = {
		.name = "sfa28-wifi",
		.of_match_table = sfa28_wifi_of_match,
	},
};

static int __init sfa28_wifi_init(void)
{
	int ret;

	sfa28_debugfs_global_init();
	ret = platform_driver_register(&sfa28_wifi_driver);
	if (ret)
		sfa28_debugfs_global_exit();
	return ret;
}

static void __exit sfa28_wifi_exit(void)
{
	platform_driver_unregister(&sfa28_wifi_driver);
	sfa28_debugfs_global_exit();
}

module_init(sfa28_wifi_init);
module_exit(sfa28_wifi_exit);

MODULE_DESCRIPTION("Siflower SF19A28 open-source WiFi driver");
MODULE_LICENSE("GPL v2");
