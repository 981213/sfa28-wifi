/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Internal driver declarations for Siflower SF19A28 open-source WiFi driver.
 */

#ifndef _SFA28_WIFI_H
#define _SFA28_WIFI_H

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/if_ether.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/rcupdate.h>
#include <linux/reset.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <net/mac80211.h>

#include "sfa28_abi.h"

struct page;
struct page_pool;
struct seq_file;
struct sfa28_dev;

struct sfa28_mac_priv {
	struct ieee80211_supported_band *sband;
	struct sfa28_survey *survey;
	struct sfa28_dev *sdev;
};

static inline struct sfa28_dev *sfa28_hw_to_dev(struct ieee80211_hw *hw)
{
	struct sfa28_mac_priv *priv = hw->priv;

	return priv->sdev;
}

/*
 * Linux mac80211 queue mapping: 0=VO, 1=VI, 2=BE, 3=BK.
 * CEVA MAC HW v10 AC numbering: 0=BK, 1=BE, 2=VI, 3=VO.
 */
static inline u32 sfa28_linux_to_ceva_ac(u16 linux_q)
{
	u32 q = min_t(u32, linux_q, SFA28_TX_AC_COUNT - 1);

	return (SFA28_TX_AC_COUNT - 1) - q;
}

static inline u16 sfa28_ceva_to_linux_ac(u32 ceva_ac)
{
	return (u16)((SFA28_TX_AC_COUNT - 1) - ceva_ac);
}

/* IPC hardware register offsets relative to WLAN base (`+0x0C0000`). */
#define SFA28_IPC_OFFSET		0x0C0000U
#define SFA28_IPC_APP2EMB_TRIGGER	(SFA28_IPC_OFFSET + 0x000U)
#define SFA28_IPC_EMB2APP_RAWSTATUS	(SFA28_IPC_OFFSET + 0x004U)
#define SFA28_IPC_EMB2APP_ACK		(SFA28_IPC_OFFSET + 0x008U)
#define SFA28_IPC_EMB2APP_UNMASK_SET	(SFA28_IPC_OFFSET + 0x00CU)
#define SFA28_IPC_EMB2APP_UNMASK_CLEAR	(SFA28_IPC_OFFSET + 0x010U)
#define SFA28_IPC_EMB2APP_STATUS	(SFA28_IPC_OFFSET + 0x01CU)
#define SFA28_IPC_APP_SIGNATURE		(SFA28_IPC_OFFSET + 0x040U)
#define SFA28_IPC_SIGNATURE_VAL		0x49504332U /* "IPC2" */

/* M_SFDSP_{0,1} control register offsets relative to `dsp-control` reg. */
#define SFA28_DSP_POR_RESETN		0x00U
#define SFA28_DSP_ARESETN		0x04U
#define SFA28_DSP_EXC_BASE_12_19	0x3CU
#define SFA28_DSP_EXC_BASE_20_27	0x40U
#define SFA28_DSP_EXC_BASE_28		0x44U

/* Syscon Shared RAM / LA mux control register (physical 0x19E08844). */
#define SFA28_SYSM_SHARE_RAM_SEL_PHYS	0x19E08844UL

#define SFA28_RPC_MAX_WAITERS		SFA28_CMD_RING_SIZE
#define SFA28_BUILD_ID_MAX		32U
#define SFA28_BOOT_TIMEOUT_MS		2000U
#define SFA28_RPC_TIMEOUT_MS		2000U

#define SFA28_NUM_RATES_2GHZ		12U
#define SFA28_NUM_RATES_5GHZ		8U

struct sfa28_rx_ba_session {
	struct sk_buff_head slots[SFA28_TX_MAX_BA_WIN];
	unsigned long slot_time[SFA28_TX_MAX_BA_WIN];
	u64 slot_pn[SFA28_TX_MAX_BA_WIN];
	u8 slot_has_pn[SFA28_TX_MAX_BA_WIN];
	u8 slot_closed[SFA28_TX_MAX_BA_WIN];
	u16 head_sn;
	u16 win_size;
	u16 stored;
	bool cur_amsdu_active;
	bool cur_amsdu_pn_ok;
};

struct sfa28_vif {
	u8 vif_idx;
	u8 role;
	u8 bssid[ETH_ALEN];
	bool beacon_enabled;
	bool csa_active;
	bool assoc;
	bool use_short_preamble;
	bool use_cts_prot;
	bool use_short_slot;
	u16 aid;
	u16 basic_rates_mask;
	u16 beacon_int;
	u8 dtim_period;
	const struct ieee80211_key_conf *gtk_conf[4];
};

struct sfa28_sta {
	u8 sta_idx;
	u8 vif_idx;
	u8 ptk_keyidx;
	u8 rx_key_gen;
	u8 rx_ccmp_pn_valid;
	u8 rx_amsdu_active;
	u8 rx_amsdu_pn_ok;
	u8 rx_last_sn_valid;
	bool assoc;
	bool decap_offload;
	bool use_4addr;
	enum ieee80211_sta_state state;
	bool ps_sleeping;
	atomic_t ps_blocked;
	atomic_t ps_requeue_cnt;
	atomic_t ps_filtered_cnt;
	atomic_t tx_in_flight;
	bool ptk_hw_loaded;
	u8 ptk_slot;
	u32 sta_gen;
	u32 ba_rx_start;
	u32 ba_tx_operational;
	u32 ptk_rekeys;
	const struct ieee80211_key_conf *ptk_conf;
	const struct ieee80211_key_conf *mgtk_conf[4];
	u16 rx_last_sn[SFA28_NUM_QOS_TIDS];
	u64 rx_ccmp_pn[SFA28_NUM_QOS_TIDS];
	struct sfa28_rx_ba_session *rx_ba[SFA28_NUM_QOS_TIDS];
};

struct sfa28_txq {
	struct sk_buff_head ps_filtered;
	struct sk_buff_head ps_requeue;
	int credits;
	u16 credit_limit;
	bool initialized;
	bool ba_active;
};

struct sfa28_band_cfg {
	u32 band;
	const char *name;
	const char *fw_name;
	const char *agc_fw_name;
	const char *bus_clk_name;
	phys_addr_t iram_phys;
	size_t ldpc_max_bytes;
	u16 default_freq;
};

enum sfa28_waiter_state {
	SFA28_WAITER_FREE = 0,
	SFA28_WAITER_PENDING,
	SFA28_WAITER_DONE,
};

struct sfa28_rpc_waiter {
	enum sfa28_waiter_state state;
	u32 seq;
	int err;
	struct completion done;
	struct sfa28_resp_desc resp;
};

struct sfa28_rx_slot {
	struct page *page;
	u32 offset;
	dma_addr_t dma;
};

#define SFA28_RX_NAPI_BUDGET 64

struct sfa28_rx_completion {
	struct sfa28_rx_slot buf;
	u32 len_flags;
};

struct sfa28_rx_ring {
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct page_pool *pool;
	struct delayed_work refill_work;
	struct sfa28_rx_slot slots[SFA28_RX_RING_SIZE];
	struct sfa28_rx_completion reap_buf[SFA28_RX_NAPI_BUDGET];
	u32 ring_depth;
	u32 payload_cap;
	u32 cont_cap;
	u32 reap_idx;
	u32 refill_idx;
	bool running;
	bool deferred_cleanup;

	/* In-progress multi-slot RX skb reassembly state (NAPI-only) */
	struct sk_buff *frag_skb;
	u16 frag_rx_flags;
	u8 frag_sta_idx;
	bool frag_drop;

	/* Per-PPDU RX airtime overhead deduplication state (NAPI-only) */
	u16 airtime_last_ampdu_ref;
	bool airtime_last_ampdu_valid;
	bool airtime_last_amsdu_active;

	/* Host-side RX BA reorder state for 802.3 decap offload */
	spinlock_t ba_lock;
	struct timer_list ba_timer;
	u32 ba_stored_total;

	/* Host-side RX telemetry counters */
	u64 host_rx_packets;
	u64 host_rx_bytes;
	u64 host_rx_decrypted;
	u64 host_rx_sta_matched;
	u64 host_rx_multi_frag;
	u64 host_rx_decap_8023;
	u64 host_rx_decap_4addr;
	u64 host_rx_raw_4addr;
	u64 host_rx_airtime_us;
	u32 host_rx_drops_alloc;
	u32 host_rx_drops_trunc;
	u32 host_rx_bad_id;

	/* Single-context NAPI profiling counters (reset via debugfs prof_stats) */
	u64 prof_napi_polls;
	u64 prof_napi_rx_hist[7]; /* 0, 1, 2-3, 4-7, 8-15, 16-31, 32-64 */
	u64 prof_napi_tx_hist[7]; /* 0, 1, 2-3, 4-7, 8-15, 16-31, 32-64 */
	u64 prof_napi_budget_hit;
	u64 prof_napi_resched_race;
};

#define SFA28_TX_EXT_SEGS_MAX	(SFA28_TX_MAX_SEGS - SFA28_TX_INLINE_SEGS)
#define SFA28_TX_EXT_SEG_STRIDE	ALIGN(SFA28_TX_EXT_SEGS_MAX * sizeof(struct sfa28_tx_sg_seg), 64U)

struct sfa28_tx_slot {
	struct sk_buff *skb;
	struct sfa28_tx_meta_desc *meta_va;
	dma_addr_t meta_dma;
	struct sfa28_tx_sg_seg *ext_va;
	dma_addr_t ext_dma;
	dma_addr_t seg_dmas[SFA28_TX_MAX_SEGS];
	u16 seg_lens[SFA28_TX_MAX_SEGS];
	u32 seg_page_mask;
	u8 nr_segs;
	u8 rate_stages;
	u8 rate_tries[4];
	u8 sta_idx;
	u8 tid;
	bool txq_credited;
	u8 hw_key_idx;
	u32 sta_gen;
};

/* Keep the key tag in the existing padding before sta_gen. */
static_assert(ALIGN(offsetof(struct sfa28_tx_slot, hw_key_idx), 4) ==
	      offsetof(struct sfa28_tx_slot, sta_gen));

struct sfa28_tx_ac_ring {
	spinlock_t sched_lock;
	spinlock_t lock;
	struct sfa28_tx_slot slots[SFA28_TX_RING_SIZE];
	u64 free_mask[2];
	u32 sub_prod;
	u32 cfm_cons;
	u32 in_flight;
	u8 stopped_q_mask;
	atomic_t ps_filtered_cnt;

	/* Per-AC host TX counters */
	u64 submitted;
	u64 completed;
	u64 acked;
	u64 no_ack_ok;
	u64 failed;
	u64 encrypted;
	u64 cab_submitted;
	u64 bytes;
	u64 airtime_hw_us;
	u64 airtime_sw_fb;

	/* Per-AC TXQ scheduler profiling (updated under sched_lock / lock) */
	u64 prof_sched_wake;
	u64 prof_sched_poll;
	u64 prof_burst_hist[7]; /* 0, 1, 2-3, 4-7, 8-15, 16-31, 32+ */
	u64 prof_credit_starved;
	u64 prof_ring_full;
	u64 prof_doorbells;
	u64 prof_doorbell_mpdus;
	u64 prof_ext_segs;
	u64 prof_linearized;
};

#define SFA28_TX_REAP_BATCH 32

struct sfa28_tx_completion {
	struct sfa28_tx_slot *slot;
	struct sk_buff *skb;
	struct ieee80211_sta *sta;
	struct ieee80211_txq *wake_txq;
	u32 status;
	u32 ampdu_stat;
	u32 stage_tries;
	u16 airtime_us;
	bool airtime_valid;
	bool requeue_txq;
	bool wake_txq_force;
	u8 tid;
	u8 rate_stages;
	u8 rate_tries[4];
};

struct sfa28_tx_state {
	/* Shared NAPI is the sole consumer across all ACs. */
	struct sfa28_tx_completion batch[SFA28_TX_REAP_BATCH];
	void *meta_pool_raw;
	struct sfa28_tx_meta_desc *meta_pool;
	dma_addr_t meta_pool_dma;
	size_t meta_pool_size;
	void *ext_pool_raw;
	void *ext_pool;
	dma_addr_t ext_pool_dma;
	size_t ext_pool_size;
	struct sfa28_tx_ac_ring ac[SFA28_TX_AC_COUNT];
	spinlock_t ps_mask_lock;
	u64 sta_ps_mask;
	bool locks_inited;
	bool running;
	bool accepting;
	bool deferred_cleanup;
	atomic_t wake_ac_mask;
	atomic_t wake_active;
	struct tasklet_struct wake_tasklet;

	atomic_t host_tx_drops_full;
	atomic_t host_tx_drops_invalid;
	atomic_t host_tx_drops_map;

	/* AP-side client power-save / U-APSD telemetry */
	atomic_t ps_sleep_enter;
	atomic_t ps_sleep_exit;
	atomic_t ps_poll_rx;
	atomic_t uapsd_trigger_rx;
	atomic_t ps_release_calls;
	atomic_t ps_release_frames;
	atomic_t ps_eosp_null;
	atomic_t ps_eosp_unacked;
	atomic_t ps_filtered_fw;
	atomic_t ps_filtered_requeue;
	atomic_t ps_filtered_park;
	atomic_t ps_block_awake;
	atomic_t ps_unblock_awake;
};

/*
 * Reference-counted waitqueue/stream state shared between sfa28_dev and open
 * debugfs `defmt` file descriptors so epoll registrations remain valid across
 * platform device unbind until every fd is closed.
 */
struct sfa28_log_stream {
	struct kref ref;
	struct mutex lock;
	wait_queue_head_t wq;
	struct sfa28_dev *sdev;
	bool closed;
};

enum sfa28_cal_source {
	SFA28_CAL_SRC_NONE = 0,
	SFA28_CAL_SRC_FIRMWARE,
	SFA28_CAL_SRC_NVMEM,
	SFA28_CAL_SRC_DEBUGFS,
};

struct sfa28_cal_state {
	enum sfa28_cal_source source;
	bool dual_ant;
	bool values_are_offsets;
	u16 xo_config;
	u8 n_chans;
	u8 n_rates;
	u8 ant0[25][SFA28_TX_PWR_HB_RATES];
	u8 ant1[25][SFA28_TX_PWR_HB_RATES];
};

struct sfa28_dev {
	struct platform_device *pdev;
	struct device *dev;
	const struct sfa28_band_cfg *cfg;

	/* MMIO regions */
	void __iomem *wlan_base;
	void __iomem *dsp_ctrl;
	void __iomem *mem_ctrl;
	void __iomem *sysm_reset;
	void __iomem *iram_base;
	void __iomem *dsp_mem;
	phys_addr_t dsp_phys;
	resource_size_t dsp_mem_size;

	/* Platform resources */
	struct phy *rf_phy;
	struct clk *system_clk;
	struct clk *wlan_clk;
	struct clk *bus_clk;
	struct clk *axis_clk;
	struct clk *dsp_clk;
	struct clk_bulk_data iram_clks[4];
	struct reset_control *wlan_reset;
	struct reset_control *iram_reset;
	int ipc_irq;
	bool irq_requested;
	bool dsp_running;
	bool removing;
	bool closing;
	bool hw_enabled;
	bool iram_enabled;

	/* Parsed ELF NT_GNU_BUILD_ID (informational only) */
	u8 build_id[SFA28_BUILD_ID_MAX];
	size_t build_id_len;

	/* Coherent DDR diagnostic buffers (always-on defmt ring + crash dump) */
	void *log_buf;
	dma_addr_t log_dma;
	u32 log_size;

	void *crash_buf;
	dma_addr_t crash_dma;
	u32 crash_size;

	/* IPC & RPC synchronization */
	struct completion ready_comp;
	spinlock_t cmd_lock;
	spinlock_t rpc_lock;
	atomic_t next_seq;
	struct sfa28_rpc_waiter waiters[SFA28_RPC_MAX_WAITERS];

	/* Streaming defmt log reader synchronization (refcounted across unbind) */
	struct sfa28_log_stream *log_stream;

	/* Crash dump & single-band automatic recovery state */
	struct mutex crash_lock;
	struct work_struct crash_work;
	struct work_struct recovery_work;
	bool crashed;
	bool recovering;
	u32 boot_count;
	u32 crash_captured_boot;
	u32 last_crash_boot;
	u32 recovery_count;
	unsigned long recovery_window_start;
	u32 recovery_window_count;
	struct sfa28_crash_dump last_crash;
	bool has_crash_dump;

	/* Quarantined host DMA mappings retained until DSP/WLAN reset quiesces HW */
	struct list_head dma_quarantine;

	/* PHY/MAC & mac80211 SoftMAC state (Slices 3–5) */
	struct mutex mac_lock;
	struct ieee80211_hw *hw;
	struct ieee80211_vif __rcu *vifs[SFA28_MAX_VIFS];
	struct mac_address addresses[SFA28_MAX_VIFS];
	u8 vif_active_mask;
	u8 ap_vif_count;
	u8 sta_vif_count;
	u8 mesh_vif_count;
	u8 bcn_vif_mask;
	unsigned long tim_update_mask;
	struct work_struct tim_work;
	struct delayed_work mesh_bcn_work;
	bool hw_registered;
	bool rf_registered;
	bool phy_ready;
	u32 rf_features;
	u8 rf_base_gain;
	u8 mac_addr[ETH_ALEN];
	u32 mon_count;
	u32 assoc_sta_count;
	unsigned int fif_flags;
	u16 cur_prim20;
	u16 cur_center1;
	u8 cur_bw;
	u32 cur_filter_flags;
	struct sfa28_phy_mac_init_resp hw_info;
	u16 max_tx_mpdu_len;
	u16 max_rx_mpdu_len;
	u32 shram_tx_be_bytes;
	u32 tx_power_override;
	struct sfa28_cal_state cal;
	struct ieee80211_sta __rcu *peers[SFA28_MAX_PEERS];
	u32 next_sta_gen;
	struct sfa28_rx_ring rx;
	struct sfa28_tx_state tx;

	/* debugfs */
	struct dentry *dbg_dir;
};

static inline struct sfa28_vif *sfa28_vif_priv(struct ieee80211_vif *vif)
{
	return (struct sfa28_vif *)vif->drv_priv;
}

static inline bool sfa28_vif_active(struct sfa28_dev *sdev,
				    struct ieee80211_vif *vif)
{
	u8 idx = sfa28_vif_priv(vif)->vif_idx;

	return idx < SFA28_MAX_VIFS && rcu_access_pointer(sdev->vifs[idx]) == vif;
}

static inline struct ieee80211_vif *sfa28_vif_locked(struct sfa28_dev *sdev, u8 idx)
{
	return rcu_dereference_protected(sdev->vifs[idx],
					 lockdep_is_held(&sdev->mac_lock));
}

static inline u32 sfa28_iram_rd32(struct sfa28_dev *sdev, u32 off)
{
	return readl(sdev->iram_base + off);
}

static inline void sfa28_iram_wr32(struct sfa28_dev *sdev, u32 off, u32 val)
{
	writel(val, sdev->iram_base + off);
}

/* sfa28_main.c */
void sfa28_dsp_stop(struct sfa28_dev *sdev);
int sfa28_hw_reset_band(struct sfa28_dev *sdev);
int sfa28_fw_boot_and_init(struct sfa28_dev *sdev, bool is_recovery);

/* sfa28_recovery.c */
void sfa28_recovery_init(struct sfa28_dev *sdev);
bool sfa28_auto_recovery_enabled(void);
void sfa28_schedule_recovery(struct sfa28_dev *sdev);

/* sfa28_elf.c */
int sfa28_elf_load_firmware(struct sfa28_dev *sdev);

/* sfa28_ipc.c */
int sfa28_ipc_init(struct sfa28_dev *sdev);
void sfa28_ipc_capture_crash_and_clear_buf(struct sfa28_dev *sdev);
void sfa28_ipc_reset_for_recovery(struct sfa28_dev *sdev);
void sfa28_ipc_detach_log_stream(struct sfa28_dev *sdev);
void sfa28_ipc_fini(struct sfa28_dev *sdev);
int sfa28_ipc_wait_ready(struct sfa28_dev *sdev, unsigned int timeout_ms);
void sfa28_ipc_rx_irq_enable(struct sfa28_dev *sdev);
void sfa28_ipc_rx_irq_disable(struct sfa28_dev *sdev);
void sfa28_ipc_trigger_rx_refill(struct sfa28_dev *sdev);
void sfa28_ipc_tx_irq_enable(struct sfa28_dev *sdev);
void sfa28_ipc_tx_irq_disable(struct sfa28_dev *sdev);
void sfa28_ipc_data_irq_enable(struct sfa28_dev *sdev, u32 mask);
void sfa28_ipc_data_irq_disable(struct sfa28_dev *sdev, u32 mask);
void sfa28_ipc_trigger_tx(struct sfa28_dev *sdev);
struct sfa28_log_stream *sfa28_log_stream_get(struct sfa28_dev *sdev);
void sfa28_log_stream_put(struct sfa28_log_stream *stream);
ssize_t sfa28_log_read(struct sfa28_log_stream *stream, char __user *ubuf,
		       size_t count, bool nonblock);
__poll_t sfa28_log_poll(struct sfa28_log_stream *stream, struct file *file,
			struct poll_table_struct *wait);
u32 sfa28_log_avail(struct sfa28_dev *sdev);

/* sfa28_rpc.c */
int sfa28_rpc_exec(struct sfa28_dev *sdev, u16 opcode,
		   const void *req, size_t req_len,
		   void *out, size_t out_len);
int sfa28_rpc_dma_in(struct sfa28_dev *sdev, u16 opcode,
		     const void *req, size_t req_len,
		     const void *data, size_t data_len,
		     void *out, size_t out_len);
int sfa28_rpc_aligned(struct sfa28_dev *sdev, u16 opcode,
		      const void *req, size_t req_len,
		      const void *in, void *out, size_t len);
int sfa28_rpc_call(struct sfa28_dev *sdev, u16 opcode,
		   const void *req_payload, u16 req_len,
		   struct sfa28_resp_desc *resp_out, unsigned int timeout_ms);
int sfa28_rpc_call_dma(struct sfa28_dev *sdev, u16 opcode, u16 cmd_flags,
		       u32 dma_addr, u32 dma_len,
		       const void *req_payload, u16 req_len,
		       struct sfa28_resp_desc *resp_out,
		       unsigned int timeout_ms, bool *ownership_returned);
void sfa28_dma_quarantine(struct sfa28_dev *sdev, void *buf,
			  dma_addr_t dma, size_t size,
			  enum dma_data_direction dir);
void sfa28_dma_release_quarantine(struct sfa28_dev *sdev);

/* sfa28_phy.c */
int sfa28_phy_load_microcode(struct sfa28_dev *sdev);
int sfa28_phy_init(struct sfa28_dev *sdev);
int sfa28_phy_reinit(struct sfa28_dev *sdev);
void sfa28_phy_fini(struct sfa28_dev *sdev);
int sfa28_phy_set_channel(struct sfa28_dev *sdev, u16 prim20, u16 center1,
			  u16 center2, u8 bw,
			  struct sfa28_survey_sample *previous);

/* sfa28_fw_cmd.c */
int sfa28_fw_set_rx_config(struct sfa28_dev *sdev, bool enable,
			   u32 filter_flags);
int sfa28_fw_set_tx_config(struct sfa28_dev *sdev, bool enable,
			   u32 default_power_idx, u32 watchdog_timeout_us);
int sfa28_fw_get_survey(struct sfa28_dev *sdev,
			struct sfa28_survey_sample *sample);
int sfa28_fw_set_vif(struct sfa28_dev *sdev, u8 vif_idx, u8 role,
		     const u8 *mac_addr, const u8 *mac_mask);
int sfa28_fw_set_bss_info(struct sfa28_dev *sdev,
			  const struct sfa28_set_bss_info_req *req);
int sfa28_fw_set_edca(struct sfa28_dev *sdev, u8 ceva_ac, u8 aifsn,
		      u8 cw_min_exp, u8 cw_max_exp, u16 txop_limit_32us);
int sfa28_fw_set_beacon(struct sfa28_dev *sdev, u8 vif_idx,
			const struct sk_buff *skb,
			u16 tim_offset, u16 tim_len, u16 beacon_int,
			u8 dtim_period, u32 rate_ctrl, u8 csa_count,
			const u16 *csa_offsets, u8 flags);
int sfa28_fw_tsf_op(struct sfa28_dev *sdev, u32 op, u64 tsf_in, u64 *tsf_out);
int sfa28_fw_set_key(struct sfa28_dev *sdev, u8 op, u8 vif_idx, u8 sta_idx,
		     u8 key_id, u8 cipher, u8 flags, const u8 *key_data,
		     u8 key_len, u8 *hw_key_idx_out);
int sfa28_fw_sta_add(struct sfa28_dev *sdev,
		     const struct sfa28_sta_add_req *req,
		     u8 *sta_idx_out, u8 *hw_key_idx_out);
int sfa28_fw_sta_update(struct sfa28_dev *sdev,
			const struct sfa28_sta_update_req *req);
int sfa28_fw_sta_del(struct sfa28_dev *sdev, u8 sta_idx, u8 vif_idx,
		     u8 *deleted_out);
int sfa28_fw_get_peer_summary(struct sfa28_dev *sdev,
			      struct sfa28_get_peer_summary_resp *out);
int sfa28_fw_get_peer_info(struct sfa28_dev *sdev, u8 sta_idx,
			   struct sfa28_get_peer_info_resp *out);
int sfa28_fw_ba_action(struct sfa28_dev *sdev, u8 action, u8 sta_idx, u8 tid,
		       u8 win_size, u16 ssn, u16 timeout_tu,
		       struct sfa28_ba_action_resp *out);
int sfa28_fw_get_prof_stats(struct sfa28_dev *sdev, bool reset,
			    struct sfa28_prof_stats *out);
int sfa28_fw_set_chan_tx_power(struct sfa28_dev *sdev, bool enable, u8 count,
			       const struct sfa28_chan_tx_power_table *tbl);

/* sfa28_cal.c */
void sfa28_cal_init(struct sfa28_dev *sdev);
int sfa28_cal_push_channel_locked(struct sfa28_dev *sdev, u16 prim20_freq);
void sfa28_cal_dump(struct sfa28_dev *sdev, struct seq_file *s);
ssize_t sfa28_cal_write(struct sfa28_dev *sdev, const char __user *ubuf,
			size_t count);

/* sfa28_sec.c */
void sfa28_sec_init(struct sfa28_dev *sdev);
void sfa28_sec_clear_vif_locked(struct sfa28_dev *sdev, struct ieee80211_vif *vif);
void sfa28_sec_clear_all_locked(struct sfa28_dev *sdev);
void sfa28_sec_flush_deferred_ptk_locked(struct sfa28_dev *sdev,
					 struct ieee80211_sta *sta);
int sfa28_sec_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
		      struct ieee80211_vif *vif, struct ieee80211_sta *sta,
		      struct ieee80211_key_conf *key);
void sfa28_sec_dump_keys(struct sfa28_dev *sdev, struct seq_file *s);
void sfa28_sec_dump_peers(struct sfa28_dev *sdev, struct seq_file *s);

/* sfa28_rx.c */
int sfa28_rx_init(struct sfa28_dev *sdev);
void sfa28_rx_fini_pre_reset(struct sfa28_dev *sdev);
void sfa28_rx_fini_post_reset(struct sfa28_dev *sdev);
int sfa28_rx_start(struct sfa28_dev *sdev);
void sfa28_rx_stop(struct sfa28_dev *sdev, bool hw_quiesced);
void sfa28_rx_irq_notify(struct sfa28_dev *sdev);
/* sfa28_rx_ba.c */
int sfa28_rx_ba_start(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		      u8 tid, u16 ssn, u16 win_size);
void sfa28_rx_ba_stop(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		      u8 tid);
void sfa28_rx_ba_stop_sta(struct sfa28_dev *sdev, struct ieee80211_sta *sta);
void sfa28_rx_ba_stop_all(struct sfa28_dev *sdev);
bool sfa28_rx_sync_key_gen_locked(struct sfa28_rx_ring *rx,
				  struct sfa28_sta *ssta, u8 frame_gen);
bool sfa28_rx_ccmp_pn_accept_locked(struct sfa28_sta *ssta, u8 tid, u64 pn);
void sfa28_rx_ba_advance_to_locked(struct sfa28_dev *sdev,
				   struct ieee80211_sta *pubsta,
				   struct sfa28_rx_ba_session *ba,
				   u8 tid, u16 target_sn,
				   struct list_head *rx_list);
void sfa28_rx_ba_reorder_locked(struct sfa28_dev *sdev,
				struct ieee80211_sta *pubsta,
				struct sfa28_sta *ssta,
				struct sfa28_rx_ba_session *ba,
				struct sk_buff *skb, u8 tid, u16 sn,
				bool is_amsdu_sub, bool is_amsdu_last,
				bool has_pn, u64 pn,
				struct list_head *rx_list);
void sfa28_rx_ba_flush_expired(struct sfa28_dev *sdev,
			       struct list_head *rx_list);
void sfa28_rx_ba_timer_fn(struct timer_list *t);

/* sfa28_tx.c */
int sfa28_tx_init(struct sfa28_dev *sdev);
void sfa28_tx_fini_pre_reset(struct sfa28_dev *sdev);
void sfa28_tx_fini_post_reset(struct sfa28_dev *sdev);
int sfa28_tx_start(struct sfa28_dev *sdev);
void sfa28_tx_quiesce_submit(struct sfa28_dev *sdev);
void sfa28_tx_resume_submit(struct sfa28_dev *sdev);
void sfa28_tx_stop(struct sfa28_dev *sdev, bool hw_quiesced);
static inline bool sfa28_sta_ps_paused(const struct sfa28_sta *ssta)
{
	return READ_ONCE(ssta->ps_sleeping) || atomic_read(&ssta->ps_blocked);
}

void sfa28_tx_ps_sleep_enter(struct sfa28_dev *sdev, struct ieee80211_sta *sta);
void sfa28_tx_ps_sleep_exit(struct sfa28_dev *sdev, struct ieee80211_sta *sta);
void sfa28_tx_ps_sta_cleanup(struct sfa28_dev *sdev, struct ieee80211_sta *sta);
void sfa28_tx_purge_sta_filtered(struct sfa28_dev *sdev,
				 struct ieee80211_sta *sta);
void sfa28_tx_submit(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		     struct sk_buff *skb);
void sfa28_tx_release_buffered_frames(struct sfa28_dev *sdev,
				      struct ieee80211_sta *sta,
				      u16 tids, int nframes,
				      enum ieee80211_frame_release_type reason,
				      bool more_data);
void sfa28_tx_wake_tx_queue(struct sfa28_dev *sdev, struct ieee80211_txq *txq);
void sfa28_txq_schedule(struct sfa28_dev *sdev, u32 ceva_ac);
void sfa28_tx_reset_prof(struct sfa28_dev *sdev);
void sfa28_rx_reset_prof(struct sfa28_dev *sdev);
void sfa28_tx_update_ba_credits(struct sfa28_dev *sdev,
				struct ieee80211_txq *txq, u16 new_limit,
				bool ba_active);
void sfa28_tx_reset_sta_txqs(struct sfa28_dev *sdev,
			     struct ieee80211_sta *sta);
int sfa28_tx_poll(struct sfa28_dev *sdev, int budget);
bool sfa28_tx_has_ready_slot(struct sfa28_dev *sdev);
void sfa28_tx_irq_notify(struct sfa28_dev *sdev);
int sfa28_tx_drain_sta(struct sfa28_dev *sdev, const struct sfa28_sta *sta, int tid);
int sfa28_tx_drain_key(struct sfa28_dev *sdev, u8 vif_idx,
		       const struct ieee80211_key_conf *key);
int sfa28_tx_drain_security(struct sfa28_dev *sdev);
void sfa28_tx_retire_failed(struct sfa28_dev *sdev, int err);
void sfa28_tx_flush(struct sfa28_dev *sdev, bool drop);
u32 sfa28_tx_beacon_rate_ctrl(struct sfa28_dev *sdev);

/* sfa28_mac80211.c */
bool sfa28_sta_remove_locked(struct sfa28_dev *sdev, struct ieee80211_sta *sta);
void sfa28_mac80211_csa_done(struct sfa28_dev *sdev, u8 vif_mask);
void sfa28_mac_reset_state_locked(struct sfa28_dev *sdev);
int sfa28_mac80211_register(struct sfa28_dev *sdev);
void sfa28_mac80211_unregister(struct sfa28_dev *sdev);
void sfa28_mac80211_free(struct sfa28_dev *sdev);

/* sfa28_debugfs.c */
void sfa28_debugfs_init(struct sfa28_dev *sdev);
void sfa28_debugfs_fini(struct sfa28_dev *sdev);

#endif /* _SFA28_WIFI_H */
