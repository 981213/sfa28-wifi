/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef _SFA28_ABI_H
#define _SFA28_ABI_H

/* AUTO-GENERATED from crates/sfa28-abi/src/lib.rs via `make abi`. Do not edit by hand. */

#include <linux/build_bug.h>
#include <linux/types.h>

/**
 * Little-endian ASCII `"SA28"` identifying an initialized IRAM control block.
 */
#define SFA28_ABI_MAGIC 942817619

/**
 * Shared ABI version (`major << 16 | minor`).
 */
#define SFA28_ABI_VERSION 65536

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

#define SFA28_IRAM_OFF_CMD_RING 128

#define SFA28_IRAM_OFF_RESP_RING 640

#define SFA28_IRAM_OFF_EVT_RING 1152

#define SFA28_IRAM_OFF_DATA_RINGS 1664

/**
 * Ring capacities (must be powers of two).
 */
#define SFA28_CMD_RING_SIZE 8

#define SFA28_RESP_RING_SIZE 8

#define SFA28_EVT_RING_SIZE 16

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

#define SFA28_A2E_MASK_ALL SFA28_A2E_BIT_CMD

/**
 * `EMB2APP` hardware doorbell bitmasks (`IPC +0x100`).
 */
#define SFA28_E2A_BIT_READY (1 << 0)

#define SFA28_E2A_BIT_RESP (1 << 1)

#define SFA28_E2A_BIT_EVT (1 << 2)

#define SFA28_E2A_BIT_LOG (1 << 3)

#define SFA28_E2A_BIT_CRASH (1 << 4)

#define SFA28_E2A_MASK_ALL ((((SFA28_E2A_BIT_READY | SFA28_E2A_BIT_RESP) | SFA28_E2A_BIT_EVT) | SFA28_E2A_BIT_LOG) | SFA28_E2A_BIT_CRASH)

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

/**
 * RPC command opcodes (`CmdDesc::opcode`).
 */
#define SFA28_CMD_NOP 0

#define SFA28_CMD_PING 1

#define SFA28_CMD_FAULT_TEST 2

#define SFA28_CMD_CACHE_TEST 3

#define SFA28_CMD_DMA_LOOPBACK 4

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

/**
 * Fault test modes (`FaultTestReq::mode`).
 */
#define SFA28_FAULT_MODE_CPU_EXC 0

#define SFA28_FAULT_MODE_RUST_PANIC 1

/**
 * Crash reason codes (`IramHeader::crash_reason` / `CrashDump::reason`).
 */
#define SFA28_CRASH_REASON_NONE 0

#define SFA28_CRASH_REASON_CPU_EXC 1

#define SFA28_CRASH_REASON_RUST_PANIC 2

#define SFA28_CRASH_REASON_ABI_MISMATCH 3

/**
 * Control block at offset `0x0000` of each band's 32 KiB uncached IRAM window.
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
  uint32_t log_dma_addr;
  uint32_t log_size;
  uint32_t log_head;
  uint32_t log_tail;
  uint32_t log_dropped;
  uint32_t reserved1;
  uint32_t crash_dma_addr;
  uint32_t crash_size;
  uint32_t crash_valid;
  uint32_t crash_reason;
  uint32_t reserved2[6];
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
 *
 * The streaming DDR buffer itself is described by `CmdDesc::dma_addr` / `CmdDesc::dma_len`
 * (must be 64-byte aligned in both address and length).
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
 * Inline payload for [`opcode::DMA_LOOPBACK`] requests (`16 B`).
 *
 * `CmdDesc::dma_addr` / `CmdDesc::dma_len` point to the host source buffer (`DMA_TO_DEVICE`);
 * `dst_dma_addr` points to the host destination buffer (`DMA_FROM_DEVICE` in normal use, or
 * `DMA_BIDIRECTIONAL` when preserving pre-filled poison/guard bytes across the DMA mapping).
 */
struct sfa28_dma_loopback_req {
  uint32_t dst_dma_addr;
  uint32_t chunk_size;
  uint32_t xor_mask;
  uint32_t expected_crc32;
};

/**
 * Inline payload for [`opcode::DMA_LOOPBACK`] responses (`28 B`).
 */
struct sfa28_dma_loopback_resp {
  uint32_t rx_crc32;
  uint32_t tx_crc32;
  uint16_t dl_lli_delta;
  uint16_t ul_lli_delta;
  uint32_t bus_err_count;
  uint32_t dl_ticks;
  uint32_t ul_ticks;
  uint32_t bytes;
};

/**
 * Full IRAM control region mapped at `0x0000..0x0680` of each band's IRAM window.
 */
struct sfa28_iram_ctrl_region {
  struct sfa28_iram_header hdr;
  struct sfa28_cmd_desc cmd_ring[SFA28_CMD_RING_SIZE];
  struct sfa28_resp_desc resp_ring[SFA28_RESP_RING_SIZE];
  struct sfa28_evt_desc evt_ring[SFA28_EVT_RING_SIZE];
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

/* Generated struct-size guards matching crates/sfa28-abi. */
static_assert(sizeof(struct sfa28_iram_header) == 128);
static_assert(sizeof(struct sfa28_cmd_desc) == 64);
static_assert(sizeof(struct sfa28_resp_desc) == 64);
static_assert(sizeof(struct sfa28_evt_desc) == 32);
static_assert(sizeof(struct sfa28_ping_req) == 16);
static_assert(sizeof(struct sfa28_ping_resp) == 32);
static_assert(sizeof(struct sfa28_fault_test_req) == 4);
static_assert(sizeof(struct sfa28_cache_test_req) == 8);
static_assert(sizeof(struct sfa28_cache_test_resp) == 16);
static_assert(sizeof(struct sfa28_dma_loopback_req) == 16);
static_assert(sizeof(struct sfa28_dma_loopback_resp) == 28);
static_assert(sizeof(struct sfa28_iram_ctrl_region) == 1664);
static_assert(sizeof(struct sfa28_crash_dump) == 704);

#endif  /* _SFA28_ABI_H */
