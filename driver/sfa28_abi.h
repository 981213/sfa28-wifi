/* SPDX-License-Identifier: MIT */
/* Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com> */

#ifndef _SFA28_ABI_H
#define _SFA28_ABI_H

/* AUTO-GENERATED from crates/sfa28-abi/src/lib.rs via `make abi`. Do not edit by hand. */

#include <linux/build_bug.h>
#include <linux/types.h>

/**
 * Little-endian ASCII `"SA28"` identifying an initialized IRAM layout.
 */
#define SFA28_ABI_MAGIC 942817619

/**
 * Shared ABI version (`major << 16 | minor`).
 *
 * `0x0007_0C00` expands TX metadata to two cache lines.
 * `0x0007_0D00` selects the VIF for SET_BEACON.
 * `0x0007_0E00` expands the RX ring to 512 slots and moves both TX ring arrays.
 * `0x0007_0F00` adds AP beacon CSA/ECSA countdown metadata and `EVT_CSA_DONE`.
 * `0x0007_1000` adds `TX_FLAG_PS_RESP`, `TX_RES_PS_FILTERED`, and `IramHeader::sta_ps_mask`.
 * `0x0007_1100` adds `PhyMacInitReq::rf_base_gain`.
 * `0x0007_1200` adds `SFA28_VIF_ROLE_MESH` and `SFA28_TSF_OP_OFFSET`.
 */
#define SFA28_ABI_VERSION 463360

/**
 * 32-bit magic constant (`0x43525348`, big-endian ASCII `"CRSH"`) marking a completed crash dump
 * in Coherent DDR.
 */
#define SFA28_CRASH_MAGIC 1129468744

/**
 * Crash dump format version.
 */
#define SFA28_CRASH_VERSION 1

/**
 * Band identifiers.
 */
#define SFA28_BAND_LB 0

#define SFA28_BAND_HB 1

/**
 * Per-band on-chip IRAM physical and uncached KSEG1 base addresses (32 KiB per band).
 */
#define SFA28_IRAM_LB_PHYS 469762048

#define SFA28_IRAM_HB_PHYS 469794816

#define SFA28_IRAM_BAND_SIZE 32768

/**
 * IRAM byte offsets within each band's 32 KiB window.
 */
#define SFA28_IRAM_OFF_HEADER 0

#define SFA28_IRAM_OFF_CMD_RING 256

#define SFA28_IRAM_OFF_RESP_RING 768

#define SFA28_IRAM_OFF_EVT_RING 1280

#define SFA28_IRAM_OFF_RX_RING 1792

#define SFA28_IRAM_OFF_TX_SUB_RINGS 5888

#define SFA28_IRAM_OFF_TX_CFM_RINGS 9984

/**
 * Ring capacities (must be powers of two).
 */
#define SFA28_CMD_RING_SIZE 8

#define SFA28_RESP_RING_SIZE 8

#define SFA28_EVT_RING_SIZE 16

#define SFA28_RX_RING_SIZE 512

#define SFA28_TX_AC_COUNT 4

#define SFA28_TX_RING_SIZE 128

/**
 * Maximum number of host buffers for a raw MPDU, including its first slot.
 */
#define SFA28_RX_MAX_RAW_SLOTS 5

/**
 * Per-TXQ flow-control credit limits shared between host TXQ scheduler and firmware BAW.
 */
#define SFA28_TX_NON_BA_CREDITS 16

#define SFA28_TX_MAX_BA_WIN 64

/**
 * Scatter-gather segment limits for [`TxMetaDesc`].
 */
#define SFA28_TX_FIRST_LINE_SEGS 4

#define SFA28_TX_INLINE_SEGS 12

#define SFA28_TX_MAX_SEGS 20

/**
 * Upper bound on 802.11 MPDU payload bytes (excluding 4-byte hardware FCS) across bands
 * (actual per-band TX/RX MPDU limits are reported in [`PhyMacInitResp`]).
 */
#define SFA28_TX_MAX_MPDU_LEN 7991

/**
 * Maximum AP Beacon template payload bytes (excluding 4-byte hardware FCS) for `SET_BEACON`.
 */
#define SFA28_BCN_MAX_LEN 1536

/**
 * Maximum number of beacon countdown counter offsets (CSA + ECSA, matching
 * Linux `IEEE80211_MAX_CNTDWN_COUNTERS_NUM`).
 */
#define SFA28_BCN_MAX_CSA_COUNTERS 2

/**
 * Flags for [`SetBeaconReq::flags`].
 *
 * When set on a TIM-only refresh, firmware keeps any active or completed CSA countdown
 * state for that VIF instead of reloading `csa_count` from the template.
 */
#define SFA28_BCN_FLAG_PRESERVE_CSA (1 << 0)

/**
 * [`TxSubDesc::ctrl`] ownership, host slot ID, and byte-length bitfields.
 *
 * Host -> FW: `SFA28_TX_SUB_OWN_FW | ((slot_id & 0xFF) << 16) | (total_len & 0xFFFF)`.
 * Firmware clears `OWN_FW` as soon as the submission is ingested into firmware queues.
 */
#define SFA28_TX_SUB_OWN_FW (1 << 31)

#define SFA28_TX_SUB_SLOT_SHIFT 16

#define SFA28_TX_SUB_SLOT_MASK (255 << SFA28_TX_SUB_SLOT_SHIFT)

#define SFA28_TX_SUB_LEN_MASK 65535

/**
 * [`TxCfmDesc::status`] ownership, completion status, and retry bitfields.
 *
 * FW -> Host: `SFA28_TX_CFM_OWN_HOST` set by firmware when writing a completion entry;
 * host clears `OWN_HOST` after reaping.
 */
#define SFA28_TX_CFM_OWN_HOST (1 << 31)

#define SFA28_TX_DONE_ACKED (1 << 30)

#define SFA28_TX_DONE_RETRY_LIMIT (1 << 29)

#define SFA28_TX_DONE_LIFETIME_EXP (1 << 28)

#define SFA28_TX_DONE_BW_SHIFT 26

#define SFA28_TX_DONE_BW_MASK (3 << SFA28_TX_DONE_BW_SHIFT)

#define SFA28_TX_DONE_RESULT_SHIFT 22

#define SFA28_TX_DONE_RESULT_MASK (15 << SFA28_TX_DONE_RESULT_SHIFT)

#define SFA28_TX_DONE_MPDU_RETRIES_SHIFT 8

#define SFA28_TX_DONE_MPDU_RETRIES_MASK (255 << SFA28_TX_DONE_MPDU_RETRIES_SHIFT)

#define SFA28_TX_DONE_RTS_RETRIES_MASK 255

/**
 * [`TxCfmDesc::slot_meta`] bitfields identifying the host slot, peer/TID, and BAW credit release.
 */
#define SFA28_TX_CFM_SLOT_SHIFT 0

#define SFA28_TX_CFM_SLOT_MASK 255

#define SFA28_TX_CFM_STA_SHIFT 8

#define SFA28_TX_CFM_STA_MASK (255 << SFA28_TX_CFM_STA_SHIFT)

#define SFA28_TX_CFM_TID_SHIFT 16

#define SFA28_TX_CFM_TID_MASK (15 << SFA28_TX_CFM_TID_SHIFT)

#define SFA28_TX_CFM_CREDITS_SHIFT 20

#define SFA28_TX_CFM_CREDITS_MASK (127 << SFA28_TX_CFM_CREDITS_SHIFT)

#define SFA28_TX_CFM_FLAG_NON_QOS (1 << 27)

/**
 * Indicates firmware already accounted hardware TX airtime for this frame/PPDU (possibly `0`
 * for non-representative A-MPDU subframes) so the host skips software TX airtime fallback.
 */
#define SFA28_TX_CFM_FLAG_AIRTIME_VALID (1 << 28)

/**
 * [`TxCfmDesc::ampdu_stat`] bitfields carrying A-MPDU feedback (`minstrel_ht`) and 16-bit
 * MAC HW v10 TX airtime (`mediumtimeused` in µs, clamped to `65535`).
 */
#define SFA28_TX_CFM_AMPDU_LEN_SHIFT 0

#define SFA28_TX_CFM_AMPDU_LEN_MASK 127

#define SFA28_TX_CFM_AMPDU_ACK_SHIFT 7

#define SFA28_TX_CFM_AMPDU_ACK_MASK (127 << SFA28_TX_CFM_AMPDU_ACK_SHIFT)

#define SFA28_TX_CFM_AMPDU_VALID (1 << 14)

#define SFA28_TX_CFM_STAGE_TRIES_VALID (1 << 15)

#define SFA28_TX_CFM_AIRTIME_SHIFT 16

#define SFA28_TX_CFM_AIRTIME_MASK (65535 << SFA28_TX_CFM_AIRTIME_SHIFT)

/**
 * TX completion result codes encoded in `TxRingDesc::ctrl_status[25:22]`.
 */
#define SFA28_TX_RES_OK 0

#define SFA28_TX_RES_NO_ACK_OK 1

#define SFA28_TX_RES_RETRY_FAIL 2

#define SFA28_TX_RES_ABORTED 3

#define SFA28_TX_RES_TIMEOUT 4

#define SFA28_TX_RES_INVALID 5

#define SFA28_TX_RES_DMA_ERR 6

/**
 * Frame rejected by firmware PS filter because the target peer is sleeping.
 */
#define SFA28_TX_RES_PS_FILTERED 7

/**
 * Per-frame TX request flags (`TxMetaHeader::tx_flags`, 16-bit).
 */
#define SFA28_TX_FLAG_NO_ACK (1 << 0)

#define SFA28_TX_FLAG_DONT_TOUCH_DUR (1 << 1)

#define SFA28_TX_FLAG_POWER_OVERRIDE (1 << 2)

#define SFA28_TX_FLAG_ASSIGN_SEQ (1 << 3)

#define SFA28_TX_FLAG_FIRST_FRAG (1 << 4)

#define SFA28_TX_FLAG_CCMP (1 << 5)

#define SFA28_TX_FLAG_LDPC (1 << 6)

#define SFA28_TX_FLAG_STBC (1 << 7)

#define SFA28_TX_FLAG_ASSIGN_QOS_SEQ (1 << 8)

#define SFA28_TX_FLAG_KEY_PAIRWISE (1 << 9)

#define SFA28_TX_FLAG_AMPDU (1 << 10)

/**
 * Hold frame in firmware CAB FIFO and chain onto `TxQueue::Bcn` after next DTIM beacon.
 */
#define SFA28_TX_FLAG_CAB (1 << 11)

/**
 * PS-Poll / U-APSD response frame: bypass firmware PS filter and BAW A-MPDU aggregation,
 * transmitting in strict FIFO order on the submitted AC (AC3/VO) while keeping QoS SNs coherent.
 */
#define SFA28_TX_FLAG_PS_RESP (1 << 12)

/**
 * Packed bitfield layout of [`TxMetaHeader::vif_key_tid`].
 */
#define SFA28_TX_VIF_SHIFT 0

#define SFA28_TX_VIF_MASK 3

#define SFA28_TX_KEY_ID_SHIFT 2

#define SFA28_TX_KEY_ID_MASK 12

#define SFA28_TX_TID_SHIFT 4

#define SFA28_TX_TID_MASK 240

/**
 * Default hardware TX queue watchdog timeout in microseconds (`200 ms`).
 */
#define SFA28_TX_DEFAULT_WATCHDOG_US 200000

/**
 * Bitfields inside `SetTxConfigReq::default_power_idx`:
 * - `[7:0]`: explicit TX gain index (`0..=31`) when `OVERRIDE` is set
 * - `bit 8`: explicit power override active (disambiguates gain `0` from auto)
 * - `[10:9]`: TX chain override (`0` = normal/both, `1` = SISO ant0, `2` = SISO ant1)
 */
#define SFA28_TX_PWR_CFG_IDX_MASK 255

#define SFA28_TX_PWR_CFG_OVERRIDE (1 << 8)

#define SFA28_TX_PWR_CFG_CHAIN_SHIFT 9

#define SFA28_TX_PWR_CFG_CHAIN_MASK (3 << SFA28_TX_PWR_CFG_CHAIN_SHIFT)

/**
 * Per-channel TX power calibration table sizes (`V4` dual-antenna format).
 */
#define SFA28_TX_PWR_LB_RATES 28

#define SFA28_TX_PWR_HB_RATES 53

#define SFA28_TX_PWR_TABLE_SLOTS 64

#define SFA28_CAL_V4_SIZE 3382

#define SFA28_CAL_V2_SIZE 1693

/**
 * MAC HW v10 `TxPolicyTbl::ratecntrlinfo[i]` bits shared by host `TxMetaHeader::rate_steps`
 * and firmware HAL (`sfa28_wifi_hal::tx::policy`).
 */
#define SFA28_RCX_MCS_SHIFT 0

#define SFA28_RCX_BW_SHIFT 7

#define SFA28_RCX_SHORT_GI_BIT (1 << 9)

#define SFA28_RCX_PRE_TYPE_LONG_BIT (1 << 10)

#define SFA28_RCX_FORMAT_MOD_SHIFT 11

#define SFA28_RCX_NAV_PROT_SHIFT 14

#define SFA28_RCX_MCS_PROT_SHIFT 17

#define SFA28_RCX_BW_PROT_SHIFT 24

#define SFA28_RCX_FMT_PROT_SHIFT 26

#define SFA28_RCX_N_RETRY_SHIFT 29

/**
 * Modulation format encodings in `ratecntrlinfo[13:11]`.
 */
#define SFA28_FMT_NON_HT 0

#define SFA28_FMT_NON_HT_DUP 1

#define SFA28_FMT_HT_MF 2

#define SFA28_FMT_HT_GF 3

#define SFA28_FMT_VHT 4

/**
 * Byte offset from each 64-byte-aligned RX page base (`RxRingDesc::dma_addr`) to the 802.11
 * MPDU payload written by Host DMA `CH1`/LLI5.
 *
 * Layout per RX page:
 * - `[0 .. 64)`          : M6251 writes 32-byte [`RxDoneDesc`] via KSEG0 + `Hit_Writeback_Inv_D`
 * - `[64 .. 128)`        : extra SKB headroom (Radiotap) never touched by firmware/DMA
 * - `[128 .. 128 + cap)` : Host DMA `CH1`/LLI5 writes 802.11 MPDU payload
 */
#define SFA28_RX_HEADROOM 128

/**
 * Compact [`RxRingDesc::len_flags`] ownership and status bits.
 */
#define SFA28_RX_RING_OWN_FW (1 << 31)

#define SFA28_RX_RING_FLAG_TRUNCATED (1 << 16)

/**
 * More continuation slots follow in the RX ring for this multi-buffer MPDU (`skb_add_rx_frag`).
 */
#define SFA28_RX_RING_FLAG_MORE (1 << 17)

#define SFA28_RX_RING_LEN_MASK 65535

/**
 * Default Coherent DDR diagnostic buffer sizes (per band).
 */
#define SFA28_DEFAULT_LOG_BUF_SIZE (16 * 1024)

#define SFA28_DEFAULT_CRASH_BUF_SIZE (4 * 1024)

/**
 * Maximum inline payload sizes for descriptors.
 */
#define SFA28_CMD_INLINE_MAX 44

#define SFA28_RESP_INLINE_MAX 48

#define SFA28_EVT_INLINE_MAX 24

/**
 * Maximum panic message and stack snapshot sizes inside [`CrashDump`].
 */
#define SFA28_CRASH_PANIC_MSG_MAX 256

#define SFA28_CRASH_STACK_WORDS_MAX 64

/**
 * `APP2EMB` hardware doorbell bitmasks (`IPC +0x000`).
 */
#define SFA28_A2E_BIT_CMD (1 << 0)

#define SFA28_A2E_BIT_RX_REFILL (1 << 1)

#define SFA28_A2E_BIT_TX (1 << 2)

#define SFA28_A2E_MASK_ALL ((SFA28_A2E_BIT_CMD | SFA28_A2E_BIT_RX_REFILL) | SFA28_A2E_BIT_TX)

/**
 * `EMB2APP` hardware doorbell bitmasks (`IPC +0x100`).
 */
#define SFA28_E2A_BIT_READY (1 << 0)

#define SFA28_E2A_BIT_RESP (1 << 1)

#define SFA28_E2A_BIT_EVT (1 << 2)

#define SFA28_E2A_BIT_LOG (1 << 3)

#define SFA28_E2A_BIT_CRASH (1 << 4)

#define SFA28_E2A_BIT_RX (1 << 5)

#define SFA28_E2A_BIT_TX_DONE (1 << 6)

#define SFA28_E2A_MASK_ALL ((((((SFA28_E2A_BIT_READY | SFA28_E2A_BIT_RESP) | SFA28_E2A_BIT_EVT) | SFA28_E2A_BIT_LOG) | SFA28_E2A_BIT_CRASH) | SFA28_E2A_BIT_RX) | SFA28_E2A_BIT_TX_DONE)

/**
 * Firmware lifecycle states (`IramHeader::fw_state`).
 */
#define SFA28_FW_STATE_RESET 0

#define SFA28_FW_STATE_BOOTING 1

#define SFA28_FW_STATE_READY 2

#define SFA28_FW_STATE_CRASHED 3

/**
 * Firmware feature bits (`IramHeader::fw_features`).
 */
#define SFA28_FW_FEAT_DEFMT (1 << 0)

#define SFA28_FW_FEAT_RTICX_ASYNC (1 << 1)

#define SFA28_FW_FEAT_HOST_DMA (1 << 2)

#define SFA28_FW_FEAT_MONITOR_RX (1 << 3)

#define SFA28_FW_FEAT_RAW_TX (1 << 4)

#define SFA28_FW_FEAT_SOFTMAC (1 << 5)

#define SFA28_FW_FEAT_HW_CRYPTO (1 << 6)

#define SFA28_FW_FEAT_PEER_TABLE (1 << 7)

#define SFA28_FW_FEAT_STREAMING_DMA (1 << 8)

#define SFA28_FW_FEAT_AMPDU (1 << 9)

#define SFA28_FW_FEAT_SURVEY (1 << 10)

#define SFA28_SURVEY_TIME (1 << 0)

#define SFA28_SURVEY_BUSY (1 << 1)

#define SFA28_SURVEY_NOISE0 (1 << 2)

#define SFA28_SURVEY_NOISE1 (1 << 3)

/**
 * RPC command opcodes (`CmdDesc::opcode`).
 */
#define SFA28_CMD_NOP 0

#define SFA28_CMD_PING 1

#define SFA28_CMD_FAULT_TEST 2

#define SFA28_CMD_CACHE_TEST 3

#define SFA28_CMD_LOAD_PHY_RAM 5

#define SFA28_CMD_PHY_MAC_INIT 6

#define SFA28_CMD_SET_CHANNEL 7

#define SFA28_CMD_SET_RX_CONFIG 8

#define SFA28_CMD_RF_EVENT 9

#define SFA28_CMD_GET_RX_STATS 10

#define SFA28_CMD_SET_TX_CONFIG 11

#define SFA28_CMD_GET_TX_STATS 12

#define SFA28_CMD_SET_VIF 13

#define SFA28_CMD_SET_BSS_INFO 14

#define SFA28_CMD_SET_EDCA 15

#define SFA28_CMD_SET_BEACON 16

#define SFA28_CMD_TSF_OP 17

#define SFA28_CMD_GET_BCN_STATS 18

#define SFA28_CMD_SET_KEY 19

#define SFA28_CMD_STA_ADD 20

#define SFA28_CMD_STA_UPDATE 21

#define SFA28_CMD_STA_DEL 22

#define SFA28_CMD_GET_PEER_INFO 23

#define SFA28_CMD_BA_ACTION 24

#define SFA28_CMD_GET_PROF_STATS 25

#define SFA28_CMD_SET_CHAN_TX_POWER 26

#define SFA28_CMD_GET_SURVEY 27

/**
 * Profiling array dimensions shared by [`ProfStats`].
 */
#define SFA28_PROF_ISR_COUNT 8

#define SFA28_PROF_AMPDU_BUCKETS 8

#define SFA28_PROF_INGEST_BUCKETS 6

/**
 * ISR slot indices inside [`ProfStats`] (`isr_calls`, `isr_max_cycles`, `isr_total_cycles`).
 */
#define SFA28_PROF_ISR_IPC_TX 0

#define SFA28_PROF_ISR_DMA_TX 1

#define SFA28_PROF_ISR_MAC_TX 2

#define SFA28_PROF_ISR_MAC_RX 3

#define SFA28_PROF_ISR_DMA_RX 4

#define SFA28_PROF_ISR_IPC_RX 5

#define SFA28_PROF_ISR_MAC_GEN 6

#define SFA28_PROF_ISR_RPC 7

/**
 * RPC command flags (`CmdDesc::flags`).
 */
#define SFA28_CMD_FLAG_HAS_DMA_IN (1 << 0)

#define SFA28_CMD_FLAG_HAS_DMA_OUT (1 << 1)

/**
 * Asynchronous firmware event IDs (`EvtDesc::evt_id`).
 */
#define SFA28_EVT_NONE 0

#define SFA28_EVT_BOOT_READY 1

#define SFA28_EVT_CSA_DONE 2

/**
 * Fault test modes (`FaultTestReq::mode`).
 */
#define SFA28_FAULT_MODE_CPU_EXC 0

#define SFA28_FAULT_MODE_RUST_PANIC 1

#define SFA28_FAULT_MODE_MAC_RECOVERY 2

#define SFA28_FAULT_MODE_DMA_FATAL 3

/**
 * Crash reason codes (`IramHeader::crash_reason` / `CrashDump::reason`).
 */
#define SFA28_CRASH_REASON_NONE 0

#define SFA28_CRASH_REASON_CPU_EXC 1

#define SFA28_CRASH_REASON_RUST_PANIC 2

#define SFA28_CRASH_REASON_ABI_MISMATCH 3

/**
 * Target microcode SRAM for [`SFA28_CMD_LOAD_PHY_RAM`].
 */
#define SFA28_PHY_RAM_LDPC 0

#define SFA28_PHY_RAM_AGC 1

/**
 * Channel bandwidth identifiers shared across RPCs and [`RxDoneDesc::bw`].
 */
#define SFA28_BW_20 0

#define SFA28_BW_40 1

#define SFA28_BW_80 2

/**
 * Catena RF hardware feature flags passed in [`PhyMacInitReq::rf_features`].
 */
#define SFA28_RF_FEAT_EXPA_LB (1 << 0)

#define SFA28_RF_FEAT_EXPA_HB (1 << 1)

#define SFA28_RF_FEAT_DUAL_CAL (1 << 2)

/**
 * Encoding of [`PhyMacInitReq::rf_base_gain`]: bit 7 indicates an explicit
 * Catena `{LB,HB}_BASE_GAIN` (`0..=31`); `0` falls back to band/EXPA defaults.
 */
#define SFA28_RF_BASE_GAIN_VALID (1 << 7)

#define SFA28_RF_BASE_GAIN_MASK 31

/**
 * RX filter control flags (`PhyMacInitReq::rx_filter_flags` / `SetRxConfigReq::rx_filter_flags`).
 */
#define SFA28_RX_FILTER_MONITOR (1 << 0)

#define SFA28_RX_FILTER_ACCEPT_FCS_ERR (1 << 1)

#define SFA28_RX_FILTER_ACCEPT_CONTROL (1 << 2)

#define SFA28_RX_FILTER_ACCEPT_OTHER_BSS (1 << 3)

#define SFA28_RX_FILTER_ACCEPT_PS_POLL (1 << 4)

#define SFA28_RX_FILTER_ACCEPT_ALL_BEACON (1 << 5)

#define SFA28_RX_FILTER_ACCEPT_PROBE_REQ (1 << 6)

#define SFA28_RX_FILTER_ACCEPT_UNICAST (1 << 7)

/**
 * Active VIF operational role (`SetVifReq::role`).
 */
#define SFA28_VIF_ROLE_NONE 0

#define SFA28_VIF_ROLE_MONITOR 1

#define SFA28_VIF_ROLE_STA 2

#define SFA28_VIF_ROLE_AP 3

#define SFA28_VIF_ROLE_MESH 4

/**
 * `SetBssInfoReq::changed_mask` bitfield selectors.
 */
#define SFA28_BSS_CHG_BSSID (1 << 0)

#define SFA28_BSS_CHG_AID (1 << 1)

#define SFA28_BSS_CHG_BASIC_RATES (1 << 2)

#define SFA28_BSS_CHG_BEACON_INT (1 << 3)

#define SFA28_BSS_CHG_DTIM_PERIOD (1 << 4)

#define SFA28_BSS_CHG_SLOT_TIME (1 << 5)

#define SFA28_BSS_CHG_FLAGS (1 << 6)

/**
 * `SetBssInfoReq::flags` bitfield values.
 */
#define SFA28_BSS_FLAG_ASSOC (1 << 0)

#define SFA28_BSS_FLAG_SHORT_PREAMBLE (1 << 1)

#define SFA28_BSS_FLAG_CTS_PROT (1 << 2)

#define SFA28_BSS_FLAG_TSF_SYNC (1 << 3)

/**
 * `TsfOpReq::op` selectors.
 */
#define SFA28_TSF_OP_GET 0

#define SFA28_TSF_OP_SET 1

#define SFA28_TSF_OP_RESET 2

#define SFA28_TSF_OP_OFFSET 3

/**
 * Catena RF silent-recalibration event IDs (`RfEventReq::event`).
 */
#define SFA28_RF_EVT_STOP_BUSINESS 0

#define SFA28_RF_EVT_START_BUSINESS 1

#define SFA28_RF_EVT_TRX_RECALI 2

/**
 * Pre-decoded PHY modulation format (`RxDoneDesc::format_mod`).
 */
#define SFA28_RX_FMT_NON_HT 0

#define SFA28_RX_FMT_NON_HT_DUP 1

#define SFA28_RX_FMT_HT_MF 2

#define SFA28_RX_FMT_HT_GF 3

#define SFA28_RX_FMT_VHT 4

/**
 * Pre-decoded per-frame status flags (`RxDoneDesc::rx_flags`).
 */
#define SFA28_RX_FLAG_SGI (1 << 0)

#define SFA28_RX_FLAG_LDPC (1 << 1)

#define SFA28_RX_FLAG_STBC (1 << 2)

#define SFA28_RX_FLAG_SHORT_PREAMBLE (1 << 3)

#define SFA28_RX_FLAG_FCS_ERR (1 << 4)

#define SFA28_RX_FLAG_PHY_ERR (1 << 5)

#define SFA28_RX_FLAG_DECRYPTED (1 << 6)

#define SFA28_RX_FLAG_AMPDU (1 << 7)

#define SFA28_RX_FLAG_BAND_5G (1 << 8)

#define SFA28_RX_FLAG_TRUNCATED (1 << 9)

/**
 * Frame payload is a firmware-decapped 802.3 Ethernet frame (14 B `ethhdr` at
 * `dma_addr + SFA28_RX_HEADROOM - 14`, L3 payload at `dma_addr + SFA28_RX_HEADROOM`).
 */
#define SFA28_RX_FLAG_DECAP_8023 (1 << 10)

/**
 * Decapped subframe came from an A-MSDU (multiple slots share one QoS `sn`).
 */
#define SFA28_RX_FLAG_AMSDU_SUB (1 << 11)

/**
 * Final subframe of a decapped A-MSDU (signals RX BA reorder window advance for `sn`).
 */
#define SFA28_RX_FLAG_AMSDU_LAST (1 << 12)

/**
 * 802.11 Frame Control Retry bit (used for non-BA duplicate filtering on decapped frames).
 */
#define SFA28_RX_FLAG_RETRY (1 << 13)

/**
 * 2-bit wrapping pairwise PTK generation stamped on decrypted unicast frames for exact
 * zero-race CCMP PN replay baseline resets across live PTK0 rekeys.
 */
#define SFA28_RX_FLAG_KEY_GEN_SHIFT 14

#define SFA28_RX_FLAG_KEY_GEN_MASK (3 << SFA28_RX_FLAG_KEY_GEN_SHIFT)

/**
 * Sentinel values for unmatched hardware Key RAM / Peer / VIF indices.
 */
#define SFA28_KEY_IDX_NONE 255

#define SFA28_STA_IDX_NONE 255

#define SFA28_VIF_IDX_NONE 255

/**
 * Firmware Peer Table and VIF capacities aligned with MAC Core v10 Key Storage RAM.
 */
#define SFA28_MAX_PEERS 63

#define SFA28_MAX_VIFS 4

#define SFA28_NUM_QOS_TIDS 8

/**
 * MAC Core v10 Key Storage RAM slot boundaries (`ENCR_RAM_CONFIG = 0x0004_4F10`).
 *
 * - `0..15`: 4 default/GTK keys per VIF (`vif_idx * 4 + keyid`)
 * - `16..78`: 63 pairwise STA slots (`16 + sta_idx`, 1:1 with firmware `PeerTable`)
 * - `79`: permanently `cType = NULL` sentinel slot used for plaintext/SW-encrypted TX frames
 *   so software-encrypted (`Protected=1`) MPDUs never collide with an installed GTK in slot 0.
 */
#define SFA28_KEY_STA_START 16

#define SFA28_KEY_STA_END 78

#define SFA28_KEY_IDX_NULL_SLOT 79

/**
 * Peer capability and lifecycle state flags (`StaAddReq::flags` / `StaUpdateReq::flags`).
 */
#define SFA28_PEER_FLAG_QOS (1 << 0)

#define SFA28_PEER_FLAG_HT (1 << 1)

#define SFA28_PEER_FLAG_VHT (1 << 2)

#define SFA28_PEER_FLAG_MFP (1 << 3)

#define SFA28_PEER_FLAG_ASSOC (1 << 4)

#define SFA28_PEER_FLAG_AUTHORIZED (1 << 5)

#define SFA28_PEER_FLAG_DECAP_OFFLOAD (1 << 6)

#define SFA28_PEER_FLAG_4ADDR (1 << 7)

/**
 * Bit 15 of RxDoneDesc::qos_sn_tid. Decap supports TIDs 0..=7.
 */
#define SFA28_RX_QOS_4ADDR (1 << 15)

/**
 * `StaUpdateReq::changed_mask` bitfield selectors.
 */
#define SFA28_STA_CHG_FLAGS (1 << 0)

#define SFA28_STA_CHG_AID (1 << 1)

#define SFA28_STA_CHG_AMPDU (1 << 2)

#define SFA28_STA_CHG_PHY (1 << 3)

/**
 * Key management RPC operations (`SetKeyReq::op`).
 */
#define SFA28_KEY_OP_DEL 0

#define SFA28_KEY_OP_ADD 1

#define SFA28_KEY_OP_CLEAR_ALL 2

/**
 * Reject new GTK submissions and discard queued CAB, retaining Key RAM until DEL.
 */
#define SFA28_KEY_OP_QUIESCE_GTK 3

/**
 * Key RAM cipher types (`SetKeyReq::cipher`, matching MAC Core v10 `ENCR_CNTRL.C_TYPE_RAM`).
 */
#define SFA28_KEY_CIPHER_NULL 0

#define SFA28_KEY_CIPHER_CCMP_128 3

/**
 * Key management flags (`SetKeyReq::flags`).
 */
#define SFA28_KEY_FLAG_PAIRWISE (1 << 0)

#define SFA28_KEY_FLAG_SPP_AMSDU (1 << 1)

#define SFA28_KEY_FLAG_USE_DEF_KEY (1 << 2)

/**
 * BlockAck session lifecycle actions (`BaActionReq::action`).
 */
#define SFA28_BA_ACTION_RX_START 0

#define SFA28_BA_ACTION_RX_STOP 1

#define SFA28_BA_ACTION_TX_START 2

#define SFA28_BA_ACTION_TX_OPERATIONAL 3

#define SFA28_BA_ACTION_TX_STOP_CONT 4

#define SFA28_BA_ACTION_TX_STOP_FLUSH 5

/**
 * Unified IRAM header at offset `0x0000` of each band's 32 KiB uncached IRAM window (`256 B`).
 */
struct sfa28_iram_header {
  uint32_t magic;
  uint32_t abi_version;
  uint32_t host_band;
  uint32_t fw_band;
  uint32_t fw_abi_version;
  uint32_t fw_state;
  uint32_t fw_boot_count;
  uint32_t fw_features;
  uint32_t cmd_head;
  uint32_t cmd_tail;
  uint32_t resp_head;
  uint32_t resp_tail;
  uint32_t evt_head;
  uint32_t evt_tail;
  uint32_t reserved0[2];
  uint32_t rx_prod;
  uint32_t rx_cons;
  uint32_t rx_reap;
  uint32_t rx_headroom;
  uint32_t rx_buf_size;
  uint32_t rx_active;
  uint32_t rx_frames_ok;
  uint32_t rx_drops_no_buf;
  uint32_t rx_drops_oversize;
  uint32_t rx_drops_decr_err;
  uint32_t rx_hw_errors;
  uint32_t rx_dma_errors;
  uint32_t reserved1[4];
  uint32_t log_dma_addr;
  uint32_t log_size;
  uint32_t log_head;
  uint32_t log_tail;
  uint32_t log_dropped;
  uint32_t reserved2[3];
  uint32_t crash_dma_addr;
  uint32_t crash_size;
  uint32_t crash_valid;
  uint32_t crash_reason;
  uint32_t reserved3[4];
  uint32_t tx_active;
  /**
   * Host-authoritative sleeping-peer bitmask (`bit sta_idx` = peer in AP power-save).
   */
  uint32_t sta_ps_mask[2];
  uint32_t tx_reserved[13];
};

/**
 * Host -> Firmware RPC command descriptor (`64 B`).
 */
struct sfa28_cmd_desc {
  uint32_t seq;
  uint16_t opcode;
  uint16_t flags;
  uint32_t dma_addr;
  uint32_t dma_len;
  uint16_t inline_len;
  uint16_t reserved;
  uint8_t payload[SFA28_CMD_INLINE_MAX];
};

/**
 * Firmware -> Host RPC response descriptor (`64 B`).
 */
struct sfa28_resp_desc {
  uint32_t seq;
  uint16_t opcode;
  int16_t status;
  uint32_t dma_len;
  uint16_t inline_len;
  uint16_t reserved;
  uint8_t payload[SFA28_RESP_INLINE_MAX];
};

/**
 * Firmware -> Host asynchronous event descriptor (`32 B`).
 */
struct sfa28_evt_desc {
  uint16_t evt_id;
  uint16_t inline_len;
  uint32_t seq;
  uint8_t payload[SFA28_EVT_INLINE_MAX];
};

/**
 * Compact single-ring RX descriptor in IRAM (`8 B`).
 *
 * Ownership protocol:
 * - Host posts a 64-byte-aligned DDR page (`dma_addr`) and sets `len_flags = OWN_FW | payload_cap`.
 * - Firmware writes 32-byte [`RxDoneDesc`] to `dma_addr + 0` (KSEG0 + `Hit_Writeback_Inv_D(64 B)`)
 *   in parallel with Host DMA `CH1`/LLI5 writing payload to `dma_addr + SFA28_RX_HEADROOM`, then
 *   clears `OWN_FW` by writing `len_flags = frm_len | flags`.
 */
struct sfa28_rx_ring_desc {
  uint32_t dma_addr;
  uint32_t len_flags;
};

/**
 * Firmware -> Host pre-decoded RX completion metadata record (`40 B`), written by M6251 into the
 * first 64-byte cache line (`dma_addr + 0..40`) of each RX buffer ahead of the DMA payload.
 */
struct sfa28_rx_done_desc {
  uint32_t rx_seq;
  uint32_t tsf_lo;
  uint32_t tsf_hi;
  uint16_t frm_len;
  uint16_t center_freq;
  uint16_t rx_flags;
  uint16_t ampdu_stat;
  int8_t rssi_ant0;
  int8_t rssi_ant1;
  uint8_t format_mod;
  uint8_t bw;
  uint8_t rate_or_mcs;
  uint8_t nss;
  uint8_t key_idx;
  uint8_t decr_status;
  uint8_t sta_idx;
  uint8_t vif_idx;
  uint16_t ampdu_ref;
  /**
   * Decap only: SN [11:0], TID [14:12], four-address frame [15].
   */
  uint16_t qos_sn_tid;
  /**
   * Upper 16 bits of 48-bit CCMP PN for post-BA replay verification on host.
   */
  uint16_t ccmp_pn_hi;
  /**
   * Lower 32 bits of 48-bit CCMP PN for post-BA replay verification on host.
   */
  uint32_t ccmp_pn_lo;
};

/**
 * Host -> Firmware TX submission slot in uncached IRAM (`8 B`, 4 ACs × 128 slots = `4 KiB`).
 *
 * Ownership protocol:
 * - Host allocates a free `slot_id` (`0..127`) from its per-AC pool, populates the pre-mapped
 *   128-byte cached DDR [`TxMetaDesc`] at `meta_dma_addr`, syncs `DMA_TO_DEVICE`, writes
 *   `meta_dma_addr`, then publishes `ctrl = SFA28_TX_SUB_OWN_FW | (slot_id << 16) | total_len`.
 * - Firmware ingests the submission into its internal queue and immediately clears `OWN_FW` so
 *   the submission ring never stalls behind airtime retries.
 */
struct sfa28_tx_sub_desc {
  uint32_t meta_dma_addr;
  uint32_t ctrl;
};

/**
 * Firmware -> Host out-of-order TX completion slot in uncached IRAM (`16 B`, 4 ACs × 128 slots =
 * `8 KiB`).
 *
 * Firmware appends completions strictly in completion order with `SFA28_TX_CFM_OWN_HOST` set in
 * `status`, allowing the host to recycle `slot_id` out-of-order while applying exact BAW-advance
 * `credits_released` (`0..=64`) to `(sta_idx, tid)` and feeding `minstrel_ht` A-MPDU statistics.
 */
struct sfa28_tx_cfm_desc {
  uint32_t status;
  uint32_t slot_meta;
  uint32_t ampdu_stat;
  uint32_t stage_tries;
};

/**
 * One scatter-gather payload segment inside [`TxMetaDesc`] or a chained `ext_segs` table (`8 B`).
 */
struct sfa28_tx_sg_seg {
  uint32_t dma_addr;
  uint16_t len;
  uint16_t reserved;
};

/**
 * Fixed TX policy and length fields, copied independently of the inline SG list.
 */
struct sfa28_tx_meta_header {
  uint16_t total_len;
  uint16_t tx_flags;
  uint8_t nr_segs;
  uint8_t power_idx;
  uint8_t short_retry;
  uint8_t long_retry;
  uint8_t sta_idx;
  uint8_t vif_key_tid;
  uint16_t rts_thresh;
  uint32_t ext_segs_dma_addr;
  uint32_t rate_steps[4];
};

/**
 * Host -> Firmware per-frame TX metadata record (`128 B` = two cache lines).
 *
 * Lives in pre-allocated 64-byte-aligned cached DDR (`TxSubDesc::meta_dma_addr`).
 * The first line holds the header and four segments. Only sync the second line for
 * more than four segments. When `nr_segs > 12` (up to
 * [`SFA28_TX_MAX_SEGS`]), `ext_segs_dma_addr` points to a 64-byte-aligned DDR array of
 * `nr_segs - 12` additional [`TxSgSeg`] entries.
 */
struct sfa28_tx_meta_desc {
  struct sfa28_tx_meta_header header;
  struct sfa28_tx_sg_seg segs[SFA28_TX_INLINE_SEGS];
};

/**
 * Inline payload for [`opcode::PING`] requests (`16 B`).
 */
struct sfa28_ping_req {
  uint32_t cookie;
  uint8_t data[12];
};

/**
 * Inline payload for [`opcode::PING`] responses (`32 B`).
 */
struct sfa28_ping_resp {
  uint32_t cookie;
  uint32_t ping_count;
  uint32_t band;
  uint32_t uptime_ticks;
  uint8_t data[12];
  uint32_t reserved;
};

/**
 * Inline payload for [`opcode::FAULT_TEST`] requests (`4 B`).
 */
struct sfa28_fault_test_req {
  uint32_t mode;
};

/**
 * Inline payload for [`opcode::CACHE_TEST`] requests (`8 B`).
 */
struct sfa28_cache_test_req {
  uint32_t xor_mask;
  uint32_t expected_crc32;
};

/**
 * Inline payload for [`opcode::CACHE_TEST`] responses (`16 B`).
 */
struct sfa28_cache_test_resp {
  uint32_t rx_crc32;
  uint32_t tx_crc32;
  uint32_t elapsed_ticks;
  uint32_t bytes;
};

/**
 * Inline payload for [`opcode::LOAD_PHY_RAM`] requests (`4 B`).
 *
 * `CmdDesc::dma_addr` / `CmdDesc::dma_len` point to the host `DMA_TO_DEVICE` microcode buffer
 * transferred directly into LDPC/AGC SRAM via Host DMA `CH3`/LLI0 (980 B for LB LDPC, 1500 B
 * for HB LDPC, or 2048 B for AGC RAM).
 */
struct sfa28_load_phy_ram_req {
  uint32_t target;
};

/**
 * Inline payload for [`opcode::LOAD_PHY_RAM`] responses (`8 B`).
 */
struct sfa28_load_phy_ram_resp {
  uint32_t bytes_written;
  uint32_t elapsed_ticks;
};

/**
 * Inline payload for [`opcode::PHY_MAC_INIT`] requests (`24 B`).
 */
struct sfa28_phy_mac_init_req {
  uint32_t rf_features;
  uint16_t init_prim20_freq;
  uint16_t init_center1_freq;
  uint8_t init_bw;
  uint8_t mac_addr[6];
  /**
   * Active Catena `{LB,HB}_BASE_GAIN` (`SFA28_RF_BASE_GAIN_VALID | (0..=31)`), or `0` for default.
   */
  uint8_t rf_base_gain;
  uint32_t rx_filter_flags;
  uint32_t reserved1;
};

/**
 * Inline payload for [`opcode::PHY_MAC_INIT`] responses (`32 B`).
 */
struct sfa28_phy_mac_init_resp {
  uint32_t mac_ver1;
  uint32_t mac_ver2;
  uint32_t mdm_hdmconfig;
  uint32_t mdm_hdmversion;
  uint32_t riu_version;
  uint32_t encr_ram_cfg;
  /**
   * Per-band maximum TX MPDU payload bytes (excluding 4-byte hardware FCS).
   */
  uint16_t max_tx_mpdu_len;
  /**
   * Per-band maximum RX MPDU payload bytes (excluding 4-byte hardware FCS).
   */
  uint16_t max_rx_mpdu_len;
  /**
   * Per-band SHRAM TX AC1 (BE) byte-ring capacity in bytes.
   */
  uint32_t shram_tx_be_bytes;
};

/**
 * Inline payload for [`opcode::SET_CHANNEL`] requests (`12 B`).
 */
struct sfa28_set_channel_req {
  uint16_t prim20_freq;
  uint16_t center1_freq;
  uint16_t center2_freq;
  uint8_t bw;
  uint8_t flags;
  uint32_t reserved;
};

/**
 * Completed primary-channel listening intervals since the last successful
 * GET_SURVEY or channel switch. Zero flags indicate no usable sample.
 */
struct sfa28_survey_sample {
  uint16_t prim20_freq;
  uint16_t flags;
  uint32_t time_us;
  uint32_t busy_us;
  int8_t noise0_dbm;
  int8_t noise1_dbm;
  uint16_t reserved;
};

/**
 * Inline payload for [`opcode::SET_CHANNEL`] responses (`24 B`).
 */
struct sfa28_set_channel_resp {
  uint16_t prim20_freq;
  uint16_t center1_freq;
  uint8_t bw;
  uint8_t trx_state;
  uint16_t reserved;
  struct sfa28_survey_sample previous;
};

/**
 * Inline payload for [`opcode::SET_RX_CONFIG`] requests (`12 B`).
 */
struct sfa28_set_rx_config_req {
  uint32_t enable;
  uint32_t rx_filter_flags;
  uint32_t max_rx_len;
};

/**
 * Inline payload for [`opcode::SET_RX_CONFIG`] responses (`8 B`).
 */
struct sfa28_set_rx_config_resp {
  uint32_t rx_cntrl_reg;
  uint32_t rx_active;
};

/**
 * Inline payload for [`opcode::RF_EVENT`] requests (`8 B`).
 */
struct sfa28_rf_event_req {
  uint32_t event;
  uint32_t param;
};

/**
 * Inline payload for [`opcode::RF_EVENT`] responses (`4 B`).
 */
struct sfa28_rf_event_resp {
  uint32_t trx_state;
};

/**
 * Inline payload for [`opcode::GET_RX_STATS`] responses (`48 B`).
 */
struct sfa28_get_rx_stats_resp {
  uint32_t rx_frames_ok;
  uint32_t rx_drops_no_buf;
  uint32_t rx_drops_oversize;
  uint32_t rx_drops_decr_err;
  uint32_t rx_hw_errors;
  uint32_t rx_dma_errors;
  uint32_t mib_fcs_err;
  uint32_t mib_phy_err;
  uint32_t mib_fifo_ovf;
  uint32_t mib_mpif_ovf;
  uint32_t cca_timeouts;
  uint32_t cur_freq_bw_state;
};

/**
 * Inline payload for [`opcode::SET_TX_CONFIG`] requests (`12 B`).
 */
struct sfa28_set_tx_config_req {
  uint32_t enable;
  uint32_t default_power_idx;
  uint32_t watchdog_timeout_us;
};

/**
 * Inline payload for [`opcode::SET_TX_CONFIG`] responses (`8 B`).
 */
struct sfa28_set_tx_config_resp {
  uint32_t tx_active;
  uint32_t flushed_frames;
};

/**
 * Inline payload for [`opcode::GET_TX_STATS`] responses (`48 B`).
 */
struct sfa28_get_tx_stats_resp {
  uint32_t tx_frames_ok;
  uint32_t tx_frames_acked;
  uint32_t tx_frames_retry_fail;
  uint32_t tx_frames_aborted;
  uint32_t tx_frames_timeout;
  uint32_t tx_frames_invalid;
  uint32_t tx_retries_total;
  uint32_t tx_hw_errors;
  uint32_t tx_dma_errors;
  uint32_t mib_tx_underrun;
  uint32_t dma_status_1;
  uint32_t dma_status_2;
};

/**
 * Inline payload for [`opcode::SET_VIF`] requests (`16 B`).
 */
struct sfa28_set_vif_req {
  uint8_t vif_idx;
  uint8_t role;
  uint16_t flags;
  uint8_t mac_addr[6];
  uint8_t mac_mask[6];
};

/**
 * Inline payload for [`opcode::SET_VIF`] responses (`8 B`).
 */
struct sfa28_set_vif_resp {
  uint32_t mac_cntrl_1;
  uint32_t rx_cntrl_reg;
};

/**
 * Inline payload for [`opcode::SET_BSS_INFO`] requests (`24 B`).
 */
struct sfa28_set_bss_info_req {
  uint32_t changed_mask;
  uint8_t vif_idx;
  uint8_t dtim_period;
  uint8_t slot_time_us;
  uint8_t flags;
  uint8_t bssid[6];
  uint16_t aid;
  uint16_t basic_rates_mask;
  uint16_t beacon_int;
  uint32_t reserved;
};

/**
 * Inline payload for [`opcode::SET_BSS_INFO`] responses (`12 B`).
 */
struct sfa28_set_bss_info_resp {
  uint32_t rates_reg;
  uint32_t timings_2_reg;
  uint32_t bcn_cntrl_1_reg;
};

/**
 * Inline payload for [`opcode::SET_EDCA`] requests (`8 B`).
 */
struct sfa28_set_edca_req {
  uint8_t ac;
  uint8_t aifsn;
  uint8_t cw_min_exp;
  uint8_t cw_max_exp;
  uint16_t txop_limit_32us;
  uint16_t reserved;
};

/**
 * Inline payload for [`opcode::SET_EDCA`] responses (`4 B`).
 */
struct sfa28_set_edca_resp {
  uint32_t edca_reg;
};

/**
 * Inline payload for [`opcode::SET_BEACON`] requests (`20 B`).
 *
 * When `enable != 0`, `CmdDesc::flags` must carry `SFA28_CMD_FLAG_HAS_DMA_IN` and
 * `CmdDesc::dma_addr`/`dma_len` point to the 802.11 Beacon MPDU template (`<= 1536 B`).
 * When `csa_count != 0`, firmware decrements the counter at each non-zero byte offset in
 * `csa_offsets` on every TBTT and emits [`evt::CSA_DONE`] after transmitting count `1`.
 */
struct sfa28_set_beacon_req {
  uint8_t enable;
  uint8_t dtim_period;
  uint8_t power_idx;
  uint8_t flags;
  uint16_t tim_offset;
  uint16_t tim_len;
  uint16_t beacon_int;
  uint8_t vif_idx;
  uint8_t csa_count;
  uint32_t rate_ctrl;
  uint16_t csa_offsets[SFA28_BCN_MAX_CSA_COUNTERS];
};

/**
 * Inline payload for [`opcode::SET_BEACON`] responses (`8 B`).
 */
struct sfa28_set_beacon_resp {
  uint32_t active;
  uint32_t bcn_len;
};

/**
 * Inline payload for [`evt::CSA_DONE`] asynchronous events (`4 B`).
 */
struct sfa28_csa_done_evt {
  uint8_t vif_mask;
  uint8_t reserved[3];
};

/**
 * Inline payload for [`opcode::TSF_OP`] requests (`12 B`).
 */
struct sfa28_tsf_op_req {
  uint32_t op;
  uint32_t tsf_lo;
  uint32_t tsf_hi;
};

/**
 * Inline payload for [`opcode::TSF_OP`] responses (`8 B`).
 */
struct sfa28_tsf_op_resp {
  uint32_t tsf_lo;
  uint32_t tsf_hi;
};

/**
 * Inline payload for [`opcode::GET_BCN_STATS`] responses (`24 B`).
 */
struct sfa28_get_bcn_stats_resp {
  uint32_t bcn_active;
  uint32_t bcn_tbtt_count;
  uint32_t bcn_tx_ok;
  uint32_t bcn_tx_fail;
  uint32_t bcn_len;
  uint32_t bcn_dtim_period;
};

/**
 * Inline payload for [`opcode::SET_KEY`] requests (`32 B`, fully inline, zero DMA).
 *
 * Firmware resolves the hardware Key Storage RAM slot exclusively from `(vif_idx, sta_idx, key_id)`:
 * - Pairwise PTK (`flags & PAIRWISE`): slot `16 + sta_idx` (peer must exist; `DEL` reverts to
 *   `cType = NULL` while preserving the peer's MAC / `vlanID` / `spp` entry)
 * - Group GTK (`!(flags & PAIRWISE)`): slot `vif_idx * 4 + key_id` (`0..=15`)
 */
struct sfa28_set_key_req {
  uint8_t op;
  uint8_t vif_idx;
  uint8_t sta_idx;
  uint8_t key_id;
  uint8_t cipher;
  uint8_t flags;
  uint8_t key_len;
  uint8_t reserved0;
  uint8_t key[16];
  uint8_t reserved1[8];
};

/**
 * Inline payload for [`opcode::SET_KEY`] responses (`8 B`).
 */
struct sfa28_set_key_resp {
  uint8_t hw_key_idx;
  uint8_t c_type;
  uint16_t reserved;
  uint32_t encr_cntrl;
};

/**
 * Inline payload for [`opcode::STA_ADD`] requests (`24 B`).
 */
struct sfa28_sta_add_req {
  uint8_t vif_idx;
  uint8_t min_mpdu_spacing;
  uint8_t max_bw;
  uint8_t rx_nss;
  uint8_t mac_addr[6];
  uint16_t aid;
  uint16_t flags;
  uint16_t reserved0;
  uint32_t max_ampdu_len;
  uint32_t reserved1;
};

/**
 * Inline payload for [`opcode::STA_ADD`] responses (`8 B`).
 */
struct sfa28_sta_add_resp {
  uint8_t sta_idx;
  uint8_t hw_key_idx;
  uint16_t reserved;
  uint32_t encr_cntrl;
};

/**
 * Inline payload for [`opcode::STA_UPDATE`] requests (`20 B`).
 */
struct sfa28_sta_update_req {
  uint8_t sta_idx;
  uint8_t min_mpdu_spacing;
  uint8_t max_bw;
  uint8_t rx_nss;
  uint32_t changed_mask;
  uint16_t flags;
  uint16_t aid;
  uint32_t max_ampdu_len;
  uint32_t reserved;
};

/**
 * Inline payload for [`opcode::STA_UPDATE`] responses (`4 B`).
 */
struct sfa28_sta_update_resp {
  uint8_t sta_idx;
  uint8_t reserved[3];
};

/**
 * Inline payload for [`opcode::STA_DEL`] requests (`4 B`).
 *
 * When `sta_idx < SFA28_MAX_PEERS`, deletes that single peer. When `sta_idx == SFA28_STA_IDX_NONE`,
 * clears all peers belonging to `vif_idx` (or every VIF when `vif_idx == SFA28_VIF_IDX_NONE`).
 */
struct sfa28_sta_del_req {
  uint8_t sta_idx;
  uint8_t vif_idx;
  uint16_t reserved;
};

/**
 * Inline payload for [`opcode::STA_DEL`] responses (`4 B`).
 */
struct sfa28_sta_del_resp {
  uint8_t sta_idx;
  uint8_t deleted_count;
  uint16_t reserved;
};

/**
 * Inline payload for [`opcode::GET_PEER_INFO`] requests (`4 B`).
 *
 * - `sta_idx == SFA28_STA_IDX_NONE` (`0xFF`): returns [`GetPeerSummaryResp`] (`28 B`)
 * - `sta_idx < SFA28_MAX_PEERS`: returns [`GetPeerInfoResp`] (`48 B`) for that peer (or `ENOENT`)
 */
struct sfa28_get_peer_info_req {
  uint8_t sta_idx;
  uint8_t vif_idx;
  uint16_t reserved;
};

/**
 * Inline payload for [`opcode::GET_PEER_INFO`] summary responses (`sta_idx == 0xFF`, `28 B`).
 */
struct sfa28_get_peer_summary_resp {
  uint32_t active_mask_lo;
  uint32_t active_mask_hi;
  uint8_t active_peers;
  uint8_t max_peers;
  uint8_t null_slot;
  uint8_t reserved;
  uint8_t vif_gtk_cipher[SFA28_MAX_VIFS][4];
};

/**
 * Inline payload for [`opcode::GET_PEER_INFO`] per-peer responses (`sta_idx < 63`, `48 B`).
 */
struct sfa28_get_peer_info_resp {
  uint8_t sta_idx;
  uint8_t vif_idx;
  uint8_t hw_key_idx;
  uint8_t ptk_cipher;
  uint8_t ptk_key_id;
  uint8_t ptk_spp;
  uint16_t flags;
  uint8_t mac_addr[6];
  uint16_t aid;
  uint32_t max_ampdu_len;
  uint8_t min_mpdu_spacing;
  uint8_t max_bw;
  uint8_t rx_nss;
  uint8_t tx_qos_seq_init;
  uint16_t tx_qos_seq[SFA28_NUM_QOS_TIDS];
  uint32_t tx_frames;
  uint32_t rx_frames;
};

/**
 * Inline payload for [`opcode::BA_ACTION`] requests (`12 B`).
 */
struct sfa28_ba_action_req {
  uint8_t action;
  uint8_t sta_idx;
  uint8_t tid;
  uint8_t win_size;
  uint16_t ssn;
  uint16_t timeout_tu;
  uint32_t reserved;
};

/**
 * Inline payload for [`opcode::BA_ACTION`] responses (`8 B`).
 */
struct sfa28_ba_action_resp {
  uint16_t ssn;
  uint8_t win_size;
  uint8_t active;
  uint32_t reserved;
};

/**
 * Inline payload for [`opcode::GET_PROF_STATS`] requests (`4 B`).
 *
 * `CmdDesc::flags` must carry `SFA28_CMD_FLAG_HAS_DMA_OUT` and `CmdDesc::dma_addr`/`dma_len`
 * point to a 64-byte-aligned DDR [`ProfStats`] buffer (`320 B`). When `reset != 0`, firmware
 * atomically clears all profiling counters after taking the snapshot.
 */
struct sfa28_get_prof_stats_req {
  uint32_t reset;
};

/**
 * Firmware profiling snapshot written via KSEG0 + `Hit_Writeback_Inv_D` into host DDR (`320 B`
 * = exact 5 MIPS32r6 D-Cache lines).
 *
 * Histogram buckets:
 * - `ampdu_len_hist`: `[1(BA singleton), 2..3, 4..7, 8..11, 12..15, 16..23, 24..31, 32]`
 * - `tx_ingest_hist`: `[0, 1, 2..3, 4..7, 8..15, 16+]` per `Ipc2` TX doorbell
 */
struct sfa28_prof_stats {
  uint32_t window_us;
  uint32_t cp0_hz;
  uint32_t ampdu_count;
  uint32_t ampdu_subframes_total;
  uint32_t ampdu_len_hist[SFA28_PROF_AMPDU_BUCKETS];
  uint32_t tx_ingest_hist[SFA28_PROF_INGEST_BUCKETS];
  uint32_t tx_close_baw_empty;
  uint32_t tx_close_idle_singleton;
  uint32_t tx_close_coalesce_skip;
  uint32_t tx_close_hd_limit;
  uint32_t tx_close_shram_full;
  uint32_t tx_close_4ms_cap;
  uint32_t tx_close_key_or_nonagg;
  uint32_t tx_close_max_32;
  uint32_t tx_shram_be_high_water;
  uint32_t tx_ba_full_ack;
  uint32_t tx_ba_partial_ack;
  uint32_t tx_ba_missing;
  uint32_t tx_rts_fallback;
  uint32_t tx_subframe_reaps;
  uint32_t isr_calls[SFA28_PROF_ISR_COUNT];
  uint32_t isr_max_cycles[SFA28_PROF_ISR_COUNT];
  uint64_t isr_total_cycles[SFA28_PROF_ISR_COUNT];
  uint64_t tx_cycles_ingest;
  uint64_t tx_cycles_agg_build;
  uint64_t tx_cycles_shram_dma;
  uint64_t tx_cycles_reap;
  uint64_t rx_cycles_stage1;
  uint64_t rx_cycles_stage2;
  uint32_t tx_meta_loads;
  uint32_t reserved[3];
};

/**
 * Inline payload for [`opcode::SET_CHAN_TX_POWER`] requests (`4 B`).
 *
 * When `enable != 0`, `CmdDesc::flags` must carry `SFA28_CMD_FLAG_HAS_DMA_IN` and
 * `CmdDesc::dma_addr`/`dma_len` point to a 64-byte-aligned [`ChanTxPowerTable`] (`128 B`)
 * holding the active channel's per-rate absolute 5-bit TX gain indices (`0..=31`, plus optional
 * `[7:5]` TX DigGain index) for both antenna chains. When `enable == 0`, firmware clears the
 * per-channel table and falls back to `TxPowerProfile` defaults.
 */
struct sfa28_set_chan_tx_power_req {
  uint8_t enable;
  uint8_t count;
  uint16_t reserved;
};

/**
 * Active-channel dual-antenna TX power calibration slice (`128 B` = 2 MIPS32r6 D-Cache lines).
 *
 * Rate index order matches Siflower `V4` calibration layout:
 * - LB (`count = 28`): `[0..3]` CCK, `[4..11]` OFDM, `[12..19]` HT20 MCS 0..7, `[20..27]` HT40 MCS 0..7
 * - HB (`count = 53`): `[0..7]` OFDM, `[8..15]` HT20, `[16..23]` HT40, `[24..32]` VHT20 MCS 0..8,
 *   `[33..42]` VHT40 MCS 0..9, `[43..52]` VHT80 MCS 0..9
 */
struct sfa28_chan_tx_power_table {
  uint8_t ant0[SFA28_TX_PWR_TABLE_SLOTS];
  uint8_t ant1[SFA28_TX_PWR_TABLE_SLOTS];
};

/**
 * Complete unified IRAM layout mapped at `0x0000..0x4700` (`18176 B`) of each band's 32 KiB window.
 */
struct sfa28_iram_layout {
  struct sfa28_iram_header hdr;
  struct sfa28_cmd_desc cmd_ring[SFA28_CMD_RING_SIZE];
  struct sfa28_resp_desc resp_ring[SFA28_RESP_RING_SIZE];
  struct sfa28_evt_desc evt_ring[SFA28_EVT_RING_SIZE];
  struct sfa28_rx_ring_desc rx_ring[SFA28_RX_RING_SIZE];
  struct sfa28_tx_sub_desc tx_sub_rings[SFA28_TX_AC_COUNT][SFA28_TX_RING_SIZE];
  struct sfa28_tx_cfm_desc tx_cfm_rings[SFA28_TX_AC_COUNT][SFA28_TX_RING_SIZE];
};

/**
 * Crash dump record written via uncached KSEG1 into the Coherent DDR crash slot (`704 B`).
 */
struct sfa28_crash_dump {
  uint32_t magic;
  uint32_t version;
  uint32_t reason;
  uint32_t band;
  uint32_t vector;
  uint32_t cp0_status;
  uint32_t cp0_cause;
  uint32_t cp0_epc;
  uint32_t cp0_badvaddr;
  uint32_t cp0_errorepc;
  uint32_t cp0_prid;
  uint32_t reserved0;
  uint32_t gpr[32];
  uint32_t panic_msg_len;
  uint32_t stack_words_len;
  uint32_t reserved1[2];
  uint8_t panic_msg[SFA28_CRASH_PANIC_MSG_MAX];
  uint32_t stack_words[SFA28_CRASH_STACK_WORDS_MAX];
};

/* Generated struct-size and IRAM offset guards matching crates/sfa28-abi. */
static_assert(sizeof(struct sfa28_iram_header) == 256);
static_assert(sizeof(struct sfa28_cmd_desc) == 64);
static_assert(sizeof(struct sfa28_resp_desc) == 64);
static_assert(sizeof(struct sfa28_evt_desc) == 32);
static_assert(sizeof(struct sfa28_rx_ring_desc) == 8);
static_assert(sizeof(struct sfa28_rx_done_desc) == 40);
static_assert(offsetof(struct sfa28_rx_done_desc, qos_sn_tid) == 32);
static_assert(offsetof(struct sfa28_rx_done_desc, ccmp_pn_hi) == 34);
static_assert(offsetof(struct sfa28_rx_done_desc, ccmp_pn_lo) == 36);
static_assert(sizeof(struct sfa28_tx_sub_desc) == 8);
static_assert(sizeof(struct sfa28_tx_cfm_desc) == 16);
static_assert(sizeof(struct sfa28_tx_sg_seg) == 8);
static_assert(sizeof(struct sfa28_tx_meta_header) == 32);
static_assert(sizeof(struct sfa28_tx_meta_desc) == 128);
static_assert(offsetof(struct sfa28_tx_meta_desc, segs) == 32);
static_assert(sizeof(struct sfa28_ping_req) == 16);
static_assert(sizeof(struct sfa28_ping_resp) == 32);
static_assert(sizeof(struct sfa28_fault_test_req) == 4);
static_assert(sizeof(struct sfa28_cache_test_req) == 8);
static_assert(sizeof(struct sfa28_cache_test_resp) == 16);
static_assert(sizeof(struct sfa28_load_phy_ram_req) == 4);
static_assert(sizeof(struct sfa28_load_phy_ram_resp) == 8);
static_assert(sizeof(struct sfa28_phy_mac_init_req) == 24);
static_assert(offsetof(struct sfa28_phy_mac_init_req, rf_base_gain) == 15);
static_assert(sizeof(struct sfa28_phy_mac_init_resp) == 32);
static_assert(sizeof(struct sfa28_set_channel_req) == 12);
static_assert(sizeof(struct sfa28_set_channel_resp) == 24);
static_assert(sizeof(struct sfa28_set_rx_config_req) == 12);
static_assert(sizeof(struct sfa28_set_rx_config_resp) == 8);
static_assert(sizeof(struct sfa28_rf_event_req) == 8);
static_assert(sizeof(struct sfa28_rf_event_resp) == 4);
static_assert(sizeof(struct sfa28_get_rx_stats_resp) == 48);
static_assert(sizeof(struct sfa28_set_tx_config_req) == 12);
static_assert(sizeof(struct sfa28_set_tx_config_resp) == 8);
static_assert(sizeof(struct sfa28_get_tx_stats_resp) == 48);
static_assert(sizeof(struct sfa28_set_vif_req) == 16);
static_assert(sizeof(struct sfa28_set_vif_resp) == 8);
static_assert(sizeof(struct sfa28_set_bss_info_req) == 24);
static_assert(sizeof(struct sfa28_set_bss_info_resp) == 12);
static_assert(sizeof(struct sfa28_set_edca_req) == 8);
static_assert(sizeof(struct sfa28_set_edca_resp) == 4);
static_assert(sizeof(struct sfa28_set_beacon_req) == 20);
static_assert(offsetof(struct sfa28_set_beacon_req, vif_idx) == 10);
static_assert(offsetof(struct sfa28_set_beacon_req, csa_count) == 11);
static_assert(offsetof(struct sfa28_set_beacon_req, rate_ctrl) == 12);
static_assert(offsetof(struct sfa28_set_beacon_req, csa_offsets) == 16);
static_assert(sizeof(struct sfa28_set_beacon_resp) == 8);
static_assert(sizeof(struct sfa28_csa_done_evt) == 4);
static_assert(sizeof(struct sfa28_tsf_op_req) == 12);
static_assert(sizeof(struct sfa28_tsf_op_resp) == 8);
static_assert(sizeof(struct sfa28_get_bcn_stats_resp) == 24);
static_assert(sizeof(struct sfa28_set_key_req) == 32);
static_assert(sizeof(struct sfa28_set_key_resp) == 8);
static_assert(sizeof(struct sfa28_sta_add_req) == 24);
static_assert(sizeof(struct sfa28_sta_add_resp) == 8);
static_assert(sizeof(struct sfa28_sta_update_req) == 20);
static_assert(sizeof(struct sfa28_sta_update_resp) == 4);
static_assert(sizeof(struct sfa28_sta_del_req) == 4);
static_assert(sizeof(struct sfa28_sta_del_resp) == 4);
static_assert(sizeof(struct sfa28_get_peer_info_req) == 4);
static_assert(sizeof(struct sfa28_get_peer_summary_resp) == 28);
static_assert(sizeof(struct sfa28_get_peer_info_resp) == 48);
static_assert(sizeof(struct sfa28_ba_action_req) == 12);
static_assert(sizeof(struct sfa28_ba_action_resp) == 8);
static_assert(sizeof(struct sfa28_get_prof_stats_req) == 4);
static_assert(sizeof(struct sfa28_prof_stats) == 320);
static_assert(offsetof(struct sfa28_prof_stats, isr_calls) == 128);
static_assert(offsetof(struct sfa28_prof_stats, isr_total_cycles) == 192);
static_assert(offsetof(struct sfa28_prof_stats, tx_cycles_ingest) == 256);
static_assert(sizeof(struct sfa28_iram_layout) == 18176);
static_assert(offsetof(struct sfa28_iram_layout, cmd_ring) == 256);
static_assert(offsetof(struct sfa28_iram_layout, resp_ring) == 768);
static_assert(offsetof(struct sfa28_iram_layout, evt_ring) == 1280);
static_assert(offsetof(struct sfa28_iram_layout, rx_ring) == 1792);
static_assert(offsetof(struct sfa28_iram_layout, tx_sub_rings) == 5888);
static_assert(offsetof(struct sfa28_iram_layout, tx_cfm_rings) == 9984);
static_assert(sizeof(struct sfa28_crash_dump) == 704);

#endif  /* _SFA28_ABI_H */
