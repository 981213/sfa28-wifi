// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Shared polling and DMA ring lifetime across normal operation and reset.
 */

#include "sfa28_datapath.h"

static void sfa28_datapath_fini_rx(struct sfa28_dev *sdev)
{
	if (!sdev->rx.pool)
		return;

	/* The page pool retains a pointer to the shared poll context. */
	sfa28_rx_fini(sdev);
	sfa28_napi_fini(sdev);
}

int sfa28_datapath_init(struct sfa28_dev *sdev)
{
	int ret;

	ret = sfa28_rx_init(sdev);
	if (ret)
		return ret;

	ret = sfa28_napi_init(sdev);
	if (ret)
		return ret;

	ret = sfa28_rx_create_pool(sdev);
	if (ret) {
		sfa28_napi_fini(sdev);
		return ret;
	}

	ret = sfa28_tx_init(sdev);
	if (ret)
		sfa28_datapath_fini_rx(sdev);
	return ret;
}

static void sfa28_datapath_stop_rx(struct sfa28_dev *sdev, bool hw_quiesced)
{
	if (!READ_ONCE(sdev->rx.running))
		return;

	sfa28_rx_quiesce(sdev);
	sfa28_napi_disable(sdev);
	sfa28_rx_stop(sdev, hw_quiesced);
}

void sfa28_datapath_fini_pre_reset(struct sfa28_dev *sdev)
{
	/* Stop shared polling before TX teardown. Keep DMA-owned pages until reset. */
	if (sdev->rx.pool && READ_ONCE(sdev->rx.running))
		sfa28_datapath_stop_rx(sdev, false);
	if (!sdev->rx.deferred_cleanup)
		sfa28_datapath_fini_rx(sdev);
	sfa28_tx_fini_pre_reset(sdev);
}

void sfa28_datapath_fini_post_reset(struct sfa28_dev *sdev)
{
	sfa28_tx_fini_post_reset(sdev);
	sfa28_datapath_fini_rx(sdev);
}

void sfa28_datapath_abort_boot(struct sfa28_dev *sdev)
{
	/* Recovery failed before mac80211 could start either ring. */
	sfa28_datapath_fini_rx(sdev);
	sfa28_tx_fini_post_reset(sdev);
}

static void sfa28_datapath_quiesce_locked(struct sfa28_dev *sdev,
					  bool quiesce_fw_tx)
{
	bool tx_was_running = READ_ONCE(sdev->tx.running);
	bool rx_was_running = READ_ONCE(sdev->rx.running);
	bool fw_live = READ_ONCE(sdev->dsp_running) && !READ_ONCE(sdev->crashed);
	bool tx_quiesced = !quiesce_fw_tx;
	bool rx_quiesced = false;

	lockdep_assert_held(&sdev->mac_lock);

	if (tx_was_running) {
		sfa28_tx_quiesce_submit(sdev);
		if (quiesce_fw_tx && fw_live)
			tx_quiesced = (sfa28_fw_set_tx_config(sdev, false, 0, 0) == 0);
	}
	if (rx_was_running && fw_live)
		rx_quiesced = (sfa28_fw_set_rx_config(sdev, false,
						       sdev->cur_filter_flags) == 0);

	/* Finish shared polling before TX ring teardown. */
	if (tx_was_running)
		sfa28_ipc_tx_irq_disable(sdev);
	if (rx_was_running)
		sfa28_datapath_stop_rx(sdev, rx_quiesced);
	if (tx_was_running)
		sfa28_tx_stop(sdev, tx_quiesced);
}

void sfa28_datapath_stop_locked(struct sfa28_dev *sdev)
{
	sfa28_datapath_quiesce_locked(sdev, true);
}

int sfa28_datapath_start_locked(struct sfa28_dev *sdev)
{
	int ret;

	lockdep_assert_held(&sdev->mac_lock);
	if (!READ_ONCE(sdev->phy_ready) || READ_ONCE(sdev->crashed) ||
	    READ_ONCE(sdev->recovering))
		return -EIO;

	/* Guard against double start (which would BUG_ON in napi_enable). */
	if (READ_ONCE(sdev->rx.running) || READ_ONCE(sdev->tx.running))
		sfa28_datapath_stop_locked(sdev);

	ret = sfa28_tx_start(sdev);
	if (ret)
		return ret;

	ret = sfa28_rx_start(sdev);
	if (ret) {
		sfa28_tx_stop(sdev, true);
		return ret;
	}

	sfa28_napi_enable(sdev);
	sfa28_ipc_rx_irq_enable(sdev);
	sfa28_ipc_trigger_rx_refill(sdev);

	ret = sfa28_fw_set_rx_config(sdev, true, sdev->cur_filter_flags);
	if (ret) {
		/* Firmware TX has not been enabled yet. */
		sfa28_datapath_quiesce_locked(sdev, false);
		return ret;
	}

	ret = sfa28_fw_set_tx_config(sdev, true, READ_ONCE(sdev->tx_power_override),
				      SFA28_TX_DEFAULT_WATCHDOG_US);
	if (ret)
		sfa28_datapath_stop_locked(sdev);
	return ret;
}
