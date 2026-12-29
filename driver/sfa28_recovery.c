// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Per-band crash recovery and mac80211 restart.
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>

#include "sfa28_wifi.h"

#define SFA28_RECOVERY_MAX_PER_WINDOW	3U
#define SFA28_RECOVERY_WINDOW_MS	60000U

static bool auto_recovery = true;
module_param(auto_recovery, bool, 0644);
MODULE_PARM_DESC(auto_recovery,
		 "Automatically reset, reload firmware, and restart mac80211 on single-band crash (default=1)");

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

static bool sfa28_recovery_needed(struct sfa28_dev *sdev)
{
	return !READ_ONCE(sdev->removing) && !READ_ONCE(sdev->closing) &&
	       READ_ONCE(sdev->hw_registered) && sfa28_auto_recovery_enabled() &&
	       READ_ONCE(sdev->crashed);
}

static void sfa28_recovery_work_fn(struct work_struct *work)
{
	struct sfa28_dev *sdev = container_of(work, struct sfa28_dev,
					      recovery_work);
	unsigned long now = jiffies;
	bool need_restart;
	int ret;

	if (!sfa28_recovery_needed(sdev))
		return;

	/*
	 * Serialize recovery with mac80211 interface lifecycle under wiphy_lock
	 * (same lock order as mac80211 callbacks: wiphy_lock -> mac_lock) so an
	 * idle PHY cannot open an interface concurrently with restart replay.
	 */
	wiphy_lock(sdev->hw->wiphy);

	if (!sfa28_recovery_needed(sdev)) {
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
	cancel_delayed_work_sync(&sdev->mesh_bcn_work);

	mutex_lock(&sdev->mac_lock);

	need_restart = sdev->vif_active_mask || sdev->mon_count > 0 ||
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

	sfa28_mac_reset_state_locked(sdev);

	/*
	 * Reset IRAM IPC rings (preserving fw_boot_count) and advance the host
	 * boot generation BEFORE restarting M6251 so any new-boot crash during
	 * initialization is captured and never discarded.
	 */
	sfa28_ipc_reset_for_recovery(sdev);

	ret = sfa28_fw_boot_and_init(sdev, true);
	if (ret) {
		dev_err(sdev->dev, "%s: recovery boot/init failed: %d\n",
			sdev->cfg->name, ret);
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

void sfa28_recovery_init(struct sfa28_dev *sdev)
{
	INIT_WORK(&sdev->recovery_work, sfa28_recovery_work_fn);
}
