// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Catena WFAC2x2 (Begonia) APB register map, ASP command opcodes, and
 * property IDs for Siflower SF19A28 Fullmask.
 */

#ifndef _SFA28_RF_REGS_H_
#define _SFA28_RF_REGS_H_

#include <linux/bitfield.h>
#include <linux/bits.h>

/* APB 16-bit word register addresses (MMIO offset = addr << 1). */
#define SFA28_RF_REG_HB_TX_GAIN_TBL	0x01a0
#define SFA28_RF_REG_LB_TX_GAIN_TBL	0x11a0
#define SFA28_RF_REG_LB_TX_DBB_TBL	0x11d0

#define SFA28_RF_REG_MISC_DEBUG		0x2082
#define SFA28_RF_MISC_DEBUG_PMEM_LOCK	BIT(3)

/* Serial radio-bus (RSBUS) register window requiring inter-write delay. */
#define SFA28_RF_RSBUS_ADDR_MIN		0x2300
#define SFA28_RF_RSBUS_ADDR_MAX		0x23be
#define SFA28_RF_REG_RSBUS_STATUS	0x2400
#define SFA28_RF_RSBUS_STATUS_READY	BIT(2)
#define SFA28_RF_REG_RSBUS_READ		0x2401

/*
 * Management-level Port 1 command interface (ML_CMD_IF_p1), exclusively owned
 * by sfa28_rf on the host CPU and physically isolated from the M6251 per-band
 * Modem RC command ports (HB/LB LL/HL Port 1 at 0x3040..0x31c0).
 */
#define SFA28_RF_CMD_ML_P1		0x3240
#define SFA28_RF_CMD_OFF_HDR		0x0000
#define SFA28_RF_CMD_OFF_ARG(n)		(0x0001 + (n))
#define SFA28_RF_CMD_OFF_RSP_HDR	0x000a
#define SFA28_RF_CMD_OFF_RSP_RTC	0x000b
#define SFA28_RF_CMD_OFF_RSP_DATA(n)	(0x000c + (n))

#define SFA28_RF_RSP_ERR		BIT(15)
#define SFA28_RF_RSP_READY		BIT(14)
#define SFA28_RF_RSP_ID_MASK		GENMASK(13, 4)
#define SFA28_RF_RSP_ARGC_MASK		GENMASK(3, 0)

/* Management Port 1 IRQ registers (read-to-clear source). */
#define SFA28_RF_REG_IRQ_SOURCE		0x3260
#define SFA28_RF_REG_IRQ_ENABLE		0x3261

#define SFA28_RF_IRQ_BOOT_ERROR		BIT(0)
#define SFA28_RF_IRQ_CAL_REQ_SYS_RE	BIT(2)
#define SFA28_RF_IRQ_CAL_REQ_SYS	BIT(3)
#define SFA28_RF_IRQ_CAL_REQ_CLK	BIT(4)
#define SFA28_RF_IRQ_STOP_REQ_LB	BIT(5)
#define SFA28_RF_IRQ_STOP_REQ_HB	BIT(6)
#define SFA28_RF_IRQ_CMD_ERR_HLC_HB	BIT(8)
#define SFA28_RF_IRQ_CMD_ERR_HLC_LB	BIT(9)
#define SFA28_RF_IRQ_CMD_ERR_LLC_HB	BIT(10)
#define SFA28_RF_IRQ_CMD_ERR_LLC_LB	BIT(11)

#define SFA28_RF_IRQ_VALID_MASK		GENMASK(11, 0)
/* Unmask all HK/recalibration and LLC error IRQs; mask noisy HLC errors. */
#define SFA28_RF_IRQ_UNMASK		0x0cff
#define SFA28_RF_IRQ_ACTION_MASK	(SFA28_RF_IRQ_BOOT_ERROR | \
					 SFA28_RF_IRQ_CAL_REQ_SYS | \
					 SFA28_RF_IRQ_CAL_REQ_CLK | \
					 SFA28_RF_IRQ_STOP_REQ_LB | \
					 SFA28_RF_IRQ_STOP_REQ_HB)

/* Program memory loader window. */
#define SFA28_RF_REG_PMEM_PTR		0x3800
#define SFA28_RF_REG_PMEM_CTRL		0x3801
#define SFA28_RF_REG_PMEM_DATA		0x3802
#define SFA28_RF_PMEM_CTRL_LOAD		0x0003

/* Catena WFAC2x2 ASP command headers (low nibble encodes argument count). */
#define SFA28_RF_CMD_GEN_GET_VERSION	0x8010
#define SFA28_RF_CMD_GEN_SET_PROPERTY	0x8042
#define SFA28_RF_CMD_GEN_GET_PROPERTY	0x8052
#define SFA28_RF_CMD_APP_GET_STATUS	0x8070
#define SFA28_RF_CMD_APP_ACTIVATE	0x8090
#define SFA28_RF_CMD_APP_DEACTIVATE	0x80a0
#define SFA28_RF_CMD_APP_GET_TEMP	0x80c0
#define SFA28_RF_CMD_APP_CALIBRATE	0x80d0
#define SFA28_RF_CMD_APP_CONFIG_TRX	0x8101
#define SFA28_RF_CMD_CLK_SET_XO		0x8111
#define SFA28_RF_CMD_TRX_GET_STATUS	0x81e1
#define SFA28_RF_CMD_APP_CONFIG_FEM	0x8368

/* Catena firmware property IDs. */
#define SFA28_RF_PROP_HK_INTERVAL	27
#define SFA28_RF_PROP_HB_BASE_GAIN	44
#define SFA28_RF_PROP_LB_BASE_GAIN	45
#define SFA28_RF_PROP_NEW_TXCMD_API_VER	48
#define SFA28_RF_PROP_HB_RX_STEP2_DELAY	49
#define SFA28_RF_PROP_HB_TX_STEP2_DELAY	50
#define SFA28_RF_PROP_HB_RX_STEP2_VALUE	51
#define SFA28_RF_PROP_MAX_ID		52

/* Catena system states returned by APP_GET_STATUS. */
enum sfa28_rf_sys_state {
	SFA28_RF_SS_BLANK = 0,
	SFA28_RF_SS_STANDBY = 1,
	SFA28_RF_SS_OPERATING = 2,
	SFA28_RF_SS_SLEEP = 3,
};

/* Catena TRX states returned by TRX_GET_STATUS. */
enum sfa28_rf_trx_state {
	SFA28_RF_TS_UNINITIALIZED = 0,
	SFA28_RF_TS_PARKED = 1,
	SFA28_RF_TS_PREPARED = 2,
	SFA28_RF_TS_TRANSMITTING = 3,
	SFA28_RF_TS_RECEIVING = 4,
};

/*
 * SF19A28 Fullmask pad OEN polarity is inverted in silicon: high nibble 0xf
 * disables FEM control pad outputs on a band that has no external FEM.
 */
#define SFA28_RF_FEM_DEFAULT_OFF	0xf0
#define SFA28_RF_FEM_STEP2_DELAY_DEF	0xc8

#define SFA28_RF_TX_GAIN_ENTRIES	32
#define SFA28_RF_LB_DBB_ENTRIES		16
#define SFA28_RF_MAX_GAIN_INDEX		31
#define SFA28_RF_DEFAULT_LB_BASE_GAIN	16
#define SFA28_RF_DEFAULT_HB_BASE_IPA	16
#define SFA28_RF_DEFAULT_HB_BASE_EXPA	10
#define SFA28_RF_HK_INTERVAL_DEFAULT	50

#endif /* _SFA28_RF_REGS_H_ */
