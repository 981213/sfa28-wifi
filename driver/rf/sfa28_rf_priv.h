// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Internal declarations for the SF19A28 Catena Begonia RF driver.
 */

#ifndef _SFA28_RF_PRIV_H_
#define _SFA28_RF_PRIV_H_

#include <linux/clk.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/reset.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include "../sfa28_rf.h"
#include "sfa28_rf_regs.h"

#define SFA28_RF_NUM_BANDS	2
#define SFA28_RF_BAND_LB	0
#define SFA28_RF_BAND_HB	1

/* Catena TRX IDs are inverted relative to DT PHY index (0 = HB, 1 = LB). */
static inline u16 sfa28_rf_band_to_trx_id(unsigned int band)
{
	return band == SFA28_RF_BAND_LB ? 1 : 0;
}

struct sfa28_rf;

struct sfa28_rf_client {
	bool registered;
	bool active;
	sfa28_rf_event_fn cb;
	void *priv;
};

struct sfa28_rf_phy {
	struct phy *phy;
	struct sfa28_rf *rf;
	unsigned int band;
};

struct sfa28_rf_trx_status {
	u16 state;
	u16 freq_100khz;
	u16 chbw;
};

struct sfa28_rf {
	struct device *dev;

	void __iomem *base;
	void __iomem *mem_ctrl;
	void __iomem *sysm_reset;
	struct reset_control *reset;
	struct clk *bus_clk;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq;

	/*
	 * Locking hierarchy: state_lock -> cmd_lock.
	 * - state_lock serializes client registration, recalibration, and
	 *   lifecycle transitions; WMAC callbacks run under state_lock only.
	 * - cmd_lock serializes ML_CMD_IF_p1 command/response transactions and
	 *   gain-table APB updates, and must never be held across WMAC RPCs.
	 * - irq_lock synchronizes hard-IRQ status latching with irq_thread.
	 */
	struct mutex state_lock;
	struct mutex cmd_lock;
	spinlock_t irq_lock;

	bool hw_enabled;
	bool booted;
	bool recalibrating;
	bool removing;
	u16 pending_irq_bits;
	u32 irq_total;
	u32 irq_counts[12];
	u32 recal_count;

	/* Catena firmware version reported by GEN_GET_VERSION */
	u16 hw_version;
	u8 fw_target;
	u8 fw_major;
	u8 fw_minor;
	u8 fw_build;
	u8 fw_test;
	bool fw_debug;

	/* Board configuration parsed from DT + NVMEM */
	bool ext_pa_lb;
	bool ext_pa_hb;
	bool dual_cal;
	u8 trx_path_mask;
	u8 lb_base_gain;
	u8 hb_base_gain;
	u16 xo_config;

	/* Per-chain [idle, rx, tx, pa] x 2 chains */
	u8 lb_fem_ctrl[8];
	u8 hb_fem_ctrl[8];
	bool has_hb_step2;
	u8 hb_rx_step2_val;
	u8 hb_rx_step2_delay;
	u8 hb_tx_step2_delay;

	/* Optional DT TX gain table overrides */
	bool has_dt_hb_gain;
	bool has_dt_lb_gain;
	bool has_dt_lb_dbb_gain;
	u16 dt_hb_gain[SFA28_RF_TX_GAIN_ENTRIES];
	u16 dt_lb_gain[SFA28_RF_TX_GAIN_ENTRIES];
	u16 dt_lb_dbb_gain[SFA28_RF_LB_DBB_ENTRIES];

	/* Silicon default tables snapshotted from rf_default_reg.bin */
	bool def_hb_gain_valid;
	bool def_lb_gain_valid;
	bool def_lb_dbb_valid;
	u16 def_hb_gain[SFA28_RF_TX_GAIN_ENTRIES];
	u16 def_lb_gain[SFA28_RF_TX_GAIN_ENTRIES];
	u16 def_lb_dbb_gain[SFA28_RF_LB_DBB_ENTRIES];

	struct sfa28_rf_client clients[SFA28_RF_NUM_BANDS];
	struct sfa28_rf_phy phys[SFA28_RF_NUM_BANDS];

#ifdef CONFIG_DEBUG_FS
	struct dentry *debugfs;
	u16 dbg_reg_addr;
#endif
};

/* sfa28_rf_catena.c */
u16 sfa28_rf_read(struct sfa28_rf *rf, u16 addr);
void sfa28_rf_write(struct sfa28_rf *rf, u16 addr, u16 val);
int sfa28_rf_rsbus_read(struct sfa28_rf *rf, u16 addr, u16 *val);
int sfa28_rf_get_property_locked(struct sfa28_rf *rf, u8 prop_id, u16 *val,
				 bool quiet);
int sfa28_rf_set_property_locked(struct sfa28_rf *rf, u8 prop_id, u16 val);
int sfa28_rf_load_fw_locked(struct sfa28_rf *rf);
void sfa28_rf_heat_pa_locked(struct sfa28_rf *rf, unsigned int duration_ms);
int sfa28_rf_boot_locked(struct sfa28_rf *rf);
int sfa28_rf_sys_calibrate_locked(struct sfa28_rf *rf);
int sfa28_rf_clk_recalibrate_locked(struct sfa28_rf *rf);
int sfa28_rf_read_temp_locked(struct sfa28_rf *rf, int *temp_mc);
int sfa28_rf_get_trx_status_locked(struct sfa28_rf *rf, unsigned int band,
				   struct sfa28_rf_trx_status *st);

/* sfa28_rf_core.c */
int sfa28_rf_read_strict_u8(struct device *dev, const char *prop,
			    u8 *val, bool *present);
int sfa28_rf_read_temp_dev(struct sfa28_rf *rf, int *temp_mc);
int sfa28_rf_trigger_recal(struct sfa28_rf *rf, u16 irq_bits);

/* sfa28_rf_gain.c */
int sfa28_rf_parse_gain_dt(struct sfa28_rf *rf);
void sfa28_rf_apply_gain_tables_locked(struct sfa28_rf *rf);
void sfa28_rf_restore_def_gain_tables_locked(struct sfa28_rf *rf);

/* sfa28_rf_debugfs.c */
#ifdef CONFIG_DEBUG_FS
int sfa28_rf_debugfs_init(struct sfa28_rf *rf);
#else
static inline int sfa28_rf_debugfs_init(struct sfa28_rf *rf)
{
	return 0;
}
#endif

#endif /* _SFA28_RF_PRIV_H_ */
