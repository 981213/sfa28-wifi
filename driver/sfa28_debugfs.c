// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * debugfs interface for SF19A28 WiFi firmware diagnostics:
 *   /sys/kernel/debug/sfa28_wifi/{lb,hb}/
 *     - defmt        : streaming raw rzcobs defmt byte stream (read + poll)
 *     - ping         : read triggers CMD_PING and prints PONG summary
 *     - cache_test : read runs bidirectional 64B D-Cache streaming DDR tests
 *     - rx_stats   : read prints host/IRAM/firmware RX & MAC MIB counters
 *     - tx_stats   : read prints host/firmware per-AC TX & MAC MIB counters
 *     - ps_stats   : read prints AP client power-save / U-APSD counters & peer state
 *     - keys       : read prints firmware-authoritative active Key RAM slots
 *     - peers      : read prints firmware PeerTable entries, capabilities & QoS SNs
 *     - fault_test : write exc, panic, mac or dma to exercise firmware fault paths
 *     - crash_dump : read prints captured CrashDump registers & panic string
 *     - status     : read prints IRAM header & ring counters
 */

#include <linux/crc32.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/poll.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "sfa28_wifi.h"

static struct dentry *sfa28_dbg_root;

static int sfa28_dbg_defmt_open(struct inode *inode, struct file *file)
{
	struct sfa28_dev *sdev = inode->i_private;
	struct sfa28_log_stream *stream;

	if (!sdev)
		return -ENODEV;
	stream = sfa28_log_stream_get(sdev);
	if (!stream)
		return -ENODEV;
	file->private_data = stream;
	return 0;
}

static int sfa28_dbg_defmt_release(struct inode *inode, struct file *file)
{
	sfa28_log_stream_put(file->private_data);
	return 0;
}

static ssize_t sfa28_dbg_defmt_read(struct file *file, char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct sfa28_log_stream *stream = file->private_data;
	bool nonblock = !!(file->f_flags & O_NONBLOCK);

	return sfa28_log_read(stream, ubuf, count, nonblock);
}

static __poll_t sfa28_dbg_defmt_poll(struct file *file,
				     struct poll_table_struct *wait)
{
	struct sfa28_log_stream *stream = file->private_data;

	return sfa28_log_poll(stream, file, wait);
}

static const struct file_operations sfa28_dbg_defmt_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_dbg_defmt_open,
	.release = sfa28_dbg_defmt_release,
	.read = sfa28_dbg_defmt_read,
	.poll = sfa28_dbg_defmt_poll,
};

static int sfa28_dbg_ping_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	struct sfa28_ping_req req;
	struct sfa28_resp_desc resp;
	struct sfa28_ping_resp pr;
	s16 status;
	int ret;

	req.cookie = cpu_to_le32(0x53463238U ^ sdev->cfg->band);
	memcpy(req.data, "sfa28-ping!!", sizeof(req.data));

	ret = sfa28_rpc_call(sdev, SFA28_CMD_PING, &req, sizeof(req),
			     &resp, SFA28_RPC_TIMEOUT_MS);
	if (ret) {
		seq_printf(s, "error=%d\n", ret);
		return 0;
	}

	status = (s16)le16_to_cpu(resp.status);
	if (status != 0 || le16_to_cpu(resp.inline_len) < sizeof(pr)) {
		seq_printf(s, "rpc_status=%d inline_len=%u\n",
			   status, le16_to_cpu(resp.inline_len));
		return 0;
	}

	memcpy(&pr, resp.payload, sizeof(pr));
	seq_printf(s,
		   "PONG seq=%u cookie=0x%08x ping_count=%u band=%u uptime_ticks=%u data=%.12s\n",
		   le32_to_cpu(resp.seq),
		   le32_to_cpu(pr.cookie),
		   le32_to_cpu(pr.ping_count),
		   le32_to_cpu(pr.band),
		   le32_to_cpu(pr.uptime_ticks),
		   pr.data);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_ping);

#define SFA28_CACHE_LINE_BYTES	64U
#define SFA28_GUARD_LEAD_BYTE	0xA5U
#define SFA28_GUARD_TRAIL_BYTE	0x5AU

static u32 sfa28_crc32_ieee(const u8 *buf, size_t len)
{
	return crc32_le(~0U, buf, len) ^ ~0U;
}

static void sfa28_fill_pattern(u8 *buf, size_t len, u32 seed)
{
	size_t i;

	for (i = 0; i < len; i++)
		buf[i] = (u8)(((i * 37U) + ((i >> 8) * 13U) + seed) ^ 0x5CU);
}

static ssize_t sfa28_find_sentinel_mismatch(const u8 *buf, size_t len, u8 want)
{
	size_t i;

	for (i = 0; i < len; i++) {
		if (buf[i] != want)
			return (ssize_t)i;
	}
	return -1;
}

static int sfa28_dbg_cache_test_show(struct seq_file *s, void *unused)
{
	static const size_t sizes[] = { 64, 192, 1536, 4096 };
	struct sfa28_dev *sdev = s->private;
	bool all_ok = true;
	size_t idx;

	for (idx = 0; idx < ARRAY_SIZE(sizes); idx++) {
		size_t len = sizes[idx];
		size_t total_map = len + 2 * SFA28_CACHE_LINE_BYTES;
		u32 seed = 0x10U + (u32)idx * 17U + sdev->cfg->band * 53U;
		u8 xor_mask = (u8)(0xA5U ^ (idx * 0x11U));
		struct sfa28_cache_test_req req;
		struct sfa28_cache_test_resp cr;
		struct sfa28_resp_desc resp;
		u8 *raw, *payload, *lead, *trail;
		dma_addr_t dma, payload_dma;
		bool owner_back = true;
		u32 exp_rx_crc, got_tx_crc;
		ssize_t bad_off;
		size_t i;
		s16 st;
		int ret;

		raw = kzalloc(len + 3 * SFA28_CACHE_LINE_BYTES, GFP_KERNEL);
		if (!raw) {
			seq_printf(s, "cache len=%zu err=-ENOMEM\n", len);
			all_ok = false;
			continue;
		}

		payload = PTR_ALIGN(raw + SFA28_CACHE_LINE_BYTES,
				    SFA28_CACHE_LINE_BYTES);
		lead = payload - SFA28_CACHE_LINE_BYTES;
		trail = payload + len;

		memset(lead, SFA28_GUARD_LEAD_BYTE, SFA28_CACHE_LINE_BYTES);
		memset(trail, SFA28_GUARD_TRAIL_BYTE, SFA28_CACHE_LINE_BYTES);
		sfa28_fill_pattern(payload, len, seed);
		exp_rx_crc = sfa28_crc32_ieee(payload, len);

		/*
		 * Map the entire guarded region [lead .. trail + 64) bidirectionally so
		 * guard bytes are flushed to DDR before the RPC and invalidated on unmap,
		 * guaranteeing any real DDR overrun into guards is observed by the CPU.
		 */
		dma = dma_map_single(sdev->dev, lead, total_map,
				     DMA_BIDIRECTIONAL);
		if (dma_mapping_error(sdev->dev, dma)) {
			seq_printf(s, "cache len=%zu err=dma_map\n", len);
			kfree(raw);
			all_ok = false;
			continue;
		}
		payload_dma = dma + SFA28_CACHE_LINE_BYTES;
		if ((payload_dma & (SFA28_CACHE_LINE_BYTES - 1)) != 0 ||
		    (u64)dma + total_map - 1 > 0x1FFFFFFFULL) {
			dma_unmap_single(sdev->dev, dma, total_map,
					 DMA_BIDIRECTIONAL);
			seq_printf(s, "cache len=%zu err=bad_dma(%pad)\n",
				   len, &payload_dma);
			kfree(raw);
			all_ok = false;
			continue;
		}

		req.xor_mask = cpu_to_le32(xor_mask);
		req.expected_crc32 = cpu_to_le32(exp_rx_crc);
		ret = sfa28_rpc_call_dma(sdev, SFA28_CMD_CACHE_TEST,
					 SFA28_CMD_FLAG_HAS_DMA_IN |
					 SFA28_CMD_FLAG_HAS_DMA_OUT,
					 (u32)payload_dma, (u32)len,
					 &req, sizeof(req), &resp,
					 SFA28_RPC_TIMEOUT_MS, &owner_back);

		if (!owner_back) {
			sfa28_dma_quarantine(sdev, raw, dma, total_map,
					     DMA_BIDIRECTIONAL);
			seq_printf(s, "cache len=%zu rpc_err=%d quarantined=1\n",
				   len, ret);
			all_ok = false;
			break;
		}

		dma_unmap_single(sdev->dev, dma, total_map, DMA_BIDIRECTIONAL);

		if (ret) {
			seq_printf(s, "cache len=%zu rpc_err=%d\n", len, ret);
			kfree(raw);
			all_ok = false;
			continue;
		}

		st = (s16)le16_to_cpu(resp.status);
		if (st != 0 || le16_to_cpu(resp.inline_len) < sizeof(cr)) {
			seq_printf(s, "cache len=%zu fw_status=%d inline=%u\n",
				   len, st, le16_to_cpu(resp.inline_len));
			kfree(raw);
			all_ok = false;
			continue;
		}

		memcpy(&cr, resp.payload, sizeof(cr));
		got_tx_crc = sfa28_crc32_ieee(payload, len);

		bad_off = -1;
		for (i = 0; i < len; i++) {
			u8 want = (u8)(((i * 37U) + ((i >> 8) * 13U) + seed) ^
				       0x5CU) ^ xor_mask;
			if (payload[i] != want) {
				bad_off = (ssize_t)i;
				break;
			}
		}

		if (le32_to_cpu(cr.bytes) != len ||
		    le32_to_cpu(cr.rx_crc32) != exp_rx_crc ||
		    le32_to_cpu(cr.tx_crc32) != got_tx_crc ||
		    bad_off >= 0 ||
		    sfa28_find_sentinel_mismatch(lead, SFA28_CACHE_LINE_BYTES,
						 SFA28_GUARD_LEAD_BYTE) >= 0 ||
		    sfa28_find_sentinel_mismatch(trail, SFA28_CACHE_LINE_BYTES,
						 SFA28_GUARD_TRAIL_BYTE) >= 0) {
			seq_printf(s,
				   "cache len=%zu FAIL rx_crc=0x%08x(exp=0x%08x) tx_crc=0x%08x(got=0x%08x) bad_off=%zd lead=%zd trail=%zd\n",
				   len, le32_to_cpu(cr.rx_crc32), exp_rx_crc,
				   le32_to_cpu(cr.tx_crc32), got_tx_crc, bad_off,
				   sfa28_find_sentinel_mismatch(lead, SFA28_CACHE_LINE_BYTES,
								SFA28_GUARD_LEAD_BYTE),
				   sfa28_find_sentinel_mismatch(trail, SFA28_CACHE_LINE_BYTES,
								SFA28_GUARD_TRAIL_BYTE));
			all_ok = false;
		} else {
			seq_printf(s,
				   "cache len=%zu rx_crc=0x%08x tx_crc=0x%08x ticks=%u ok=1\n",
				   len, le32_to_cpu(cr.rx_crc32),
				   le32_to_cpu(cr.tx_crc32),
				   le32_to_cpu(cr.elapsed_ticks));
		}

		kfree(raw);
	}

	seq_puts(s, all_ok ? "PASS\n" : "FAIL\n");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_cache_test);

static int sfa28_dbg_rx_stats_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	struct sfa28_resp_desc resp;
	struct sfa28_get_rx_stats_resp st;
	struct sfa28_iram_header hdr;
	u32 cur;
	int ret;

	memcpy_fromio(&hdr, sdev->iram_base, sizeof(hdr));
	rmb();

	seq_printf(s, "band=%s phy_ready=%d rx_running=%d freq=%u/%u bw=%u rf_feat=0x%x\n",
		   sdev->cfg->name, sdev->phy_ready, READ_ONCE(sdev->rx.running),
		   sdev->cur_prim20, sdev->cur_center1, sdev->cur_bw,
		   sdev->rf_features);
	seq_printf(s, "iram_rx prod=%u cons=%u reap=%u headroom=%u buf_size=%u active=%u depth=%u\n",
		   le32_to_cpu(hdr.rx_prod), le32_to_cpu(hdr.rx_cons),
		   le32_to_cpu(hdr.rx_reap), le32_to_cpu(hdr.rx_headroom),
		   le32_to_cpu(hdr.rx_buf_size), le32_to_cpu(hdr.rx_active),
		   sdev->rx.ring_depth);
	seq_printf(s, "host_rx pkts=%llu bytes=%llu decrypted=%llu sta_matched=%llu decap_8023=%llu multi_frag=%llu airtime_us=%llu alloc_drops=%u trunc_drops=%u bad_id=%u\n",
		   sdev->rx.host_rx_packets, sdev->rx.host_rx_bytes,
		   sdev->rx.host_rx_decrypted, sdev->rx.host_rx_sta_matched,
		   sdev->rx.host_rx_decap_8023, sdev->rx.host_rx_multi_frag,
		   sdev->rx.host_rx_airtime_us,
		   sdev->rx.host_rx_drops_alloc, sdev->rx.host_rx_drops_trunc,
		   sdev->rx.host_rx_bad_id);
	seq_printf(s, "host_rx_4addr decap_msdu=%llu raw_mpdu=%llu\n",
		   sdev->rx.host_rx_decap_4addr, sdev->rx.host_rx_raw_4addr);

	ret = sfa28_rpc_call(sdev, SFA28_CMD_GET_RX_STATS, NULL, 0, &resp,
			     SFA28_RPC_TIMEOUT_MS);
	if (ret || (s16)le16_to_cpu(resp.status) != 0 ||
	    le16_to_cpu(resp.inline_len) < sizeof(st)) {
		seq_printf(s, "fw_stats_err=%d\n", ret);
		return 0;
	}

	memcpy(&st, resp.payload, sizeof(st));
	cur = le32_to_cpu(st.cur_freq_bw_state);
	seq_printf(s, "fw_rx ok=%u no_buf=%u oversize=%u decr_err=%u hw_err=%u dma_err=%u\n",
		   le32_to_cpu(st.rx_frames_ok), le32_to_cpu(st.rx_drops_no_buf),
		   le32_to_cpu(st.rx_drops_oversize), le32_to_cpu(st.rx_drops_decr_err),
		   le32_to_cpu(st.rx_hw_errors), le32_to_cpu(st.rx_dma_errors));
	seq_printf(s, "mib fcs_err=%u phy_err=%u fifo_ovf=%u mpif_ovf=%u cca_to=%u fw_freq=%u fw_bw=%u mac_state=%u\n",
		   le32_to_cpu(st.mib_fcs_err), le32_to_cpu(st.mib_phy_err),
		   le32_to_cpu(st.mib_fifo_ovf), le32_to_cpu(st.mib_mpif_ovf),
		   le32_to_cpu(st.cca_timeouts),
		   cur & 0xFFFFU, (cur >> 16) & 0xFFU, (cur >> 24) & 0xFFU);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_rx_stats);

static int sfa28_dbg_tx_stats_show(struct seq_file *s, void *unused)
{
	static const char *const ac_names[SFA28_TX_AC_COUNT] = {
		"ac0_bk", "ac1_be", "ac2_vi", "ac3_vo",
	};
	struct sfa28_dev *sdev = s->private;
	struct sfa28_tx_state *tx = &sdev->tx;
	struct sfa28_resp_desc resp;
	struct sfa28_get_tx_stats_resp st;
	struct sfa28_iram_header hdr;
	u32 ac;
	int ret;

	memcpy_fromio(&hdr, sdev->iram_base, sizeof(hdr));
	rmb();

	seq_printf(s, "band=%s phy_ready=%d tx_running=%d tx_active=%u freq=%u/%u bw=%u rf_feat=0x%x\n",
		   sdev->cfg->name, sdev->phy_ready, READ_ONCE(tx->running),
		   le32_to_cpu(hdr.tx_active), sdev->cur_prim20,
		   sdev->cur_center1, sdev->cur_bw, sdev->rf_features);
	seq_printf(s, "host_tx_drops full=%d invalid=%d map=%d\n",
		   atomic_read(&tx->host_tx_drops_full),
		   atomic_read(&tx->host_tx_drops_invalid),
		   atomic_read(&tx->host_tx_drops_map));

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &tx->ac[ac];
		u32 sub_prod, cfm_cons, in_flight;
		bool stopped;
		u64 sub, comp, ack, noack, fail, enc, cab, bytes, at_hw, at_fb;

		spin_lock_bh(&ring->lock);
		sub_prod = ring->sub_prod;
		cfm_cons = ring->cfm_cons;
		in_flight = ring->in_flight;
		stopped = (ring->stopped_q_mask != 0);
		sub = ring->submitted;
		comp = ring->completed;
		ack = ring->acked;
		noack = ring->no_ack_ok;
		fail = ring->failed;
		enc = ring->encrypted;
		cab = ring->cab_submitted;
		bytes = ring->bytes;
		at_hw = ring->airtime_hw_us;
		at_fb = ring->airtime_sw_fb;
		spin_unlock_bh(&ring->lock);

		seq_printf(s,
			   "host_%s prod=%u reap=%u inflight=%u stopped=%d sub=%llu comp=%llu ack=%llu noack=%llu fail=%llu enc=%llu cab=%llu bytes=%llu at_hw=%llu at_fb=%llu\n",
			   ac_names[ac], sub_prod, cfm_cons, in_flight, stopped,
			   sub, comp, ack, noack, fail, enc, cab, bytes, at_hw,
			   at_fb);
	}

	ret = sfa28_rpc_call(sdev, SFA28_CMD_GET_TX_STATS, NULL, 0, &resp,
			     SFA28_RPC_TIMEOUT_MS);
	if (ret || (s16)le16_to_cpu(resp.status) != 0 ||
	    le16_to_cpu(resp.inline_len) < sizeof(st)) {
		seq_printf(s, "fw_stats_err=%d\n", ret);
		return 0;
	}

	memcpy(&st, resp.payload, sizeof(st));
	seq_printf(s,
		   "fw_tx ok=%u acked=%u retry_fail=%u aborted=%u timeout=%u invalid=%u retries=%u hw_err=%u dma_err=%u\n",
		   le32_to_cpu(st.tx_frames_ok), le32_to_cpu(st.tx_frames_acked),
		   le32_to_cpu(st.tx_frames_retry_fail),
		   le32_to_cpu(st.tx_frames_aborted),
		   le32_to_cpu(st.tx_frames_timeout),
		   le32_to_cpu(st.tx_frames_invalid),
		   le32_to_cpu(st.tx_retries_total),
		   le32_to_cpu(st.tx_hw_errors), le32_to_cpu(st.tx_dma_errors));
	seq_printf(s, "mib_tx tx_underrun=%u dma_st1=0x%08x dma_st2=0x%08x\n",
		   le32_to_cpu(st.mib_tx_underrun),
		   le32_to_cpu(st.dma_status_1), le32_to_cpu(st.dma_status_2));

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call(sdev, SFA28_CMD_GET_BCN_STATS, NULL, 0, &resp,
			     SFA28_RPC_TIMEOUT_MS);
	if (ret == 0 && (s16)le16_to_cpu(resp.status) == 0 &&
	    le16_to_cpu(resp.inline_len) >= sizeof(struct sfa28_get_bcn_stats_resp)) {
		struct sfa28_get_bcn_stats_resp bs;

		memcpy(&bs, resp.payload, sizeof(bs));
		seq_printf(s,
			   "fw_bcn active=%u tbtt=%u tx_ok=%u tx_fail=%u len=%u dtim=%u\n",
			   le32_to_cpu(bs.bcn_active),
			   le32_to_cpu(bs.bcn_tbtt_count),
			   le32_to_cpu(bs.bcn_tx_ok),
			   le32_to_cpu(bs.bcn_tx_fail),
			   le32_to_cpu(bs.bcn_len),
			   le32_to_cpu(bs.bcn_dtim_period));
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_tx_stats);

static int sfa28_dbg_ps_stats_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	struct sfa28_tx_state *tx = &sdev->tx;
	u64 host_mask = 0;
	u64 iram_mask = 0;
	u32 filtered_queued = 0;
	u32 ac, i;

	if (tx->locks_inited) {
		spin_lock_bh(&tx->ps_mask_lock);
		host_mask = tx->sta_ps_mask;
		spin_unlock_bh(&tx->ps_mask_lock);
	}
	if (sdev->iram_enabled) {
		u32 lo = sfa28_iram_rd32(sdev,
					 offsetof(struct sfa28_iram_header,
						  sta_ps_mask));
		u32 hi = sfa28_iram_rd32(sdev,
					 offsetof(struct sfa28_iram_header,
						  sta_ps_mask) + sizeof(u32));
		iram_mask = ((u64)hi << 32) | lo;
	}
	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++)
		filtered_queued += (u32)atomic_read(&tx->ac[ac].ps_filtered_cnt);

	seq_printf(s, "band=%s host_ps_mask=0x%016llx iram_ps_mask=0x%016llx filtered_queued=%u\n",
		   sdev->cfg->name, host_mask, iram_mask, filtered_queued);
	seq_printf(s, "transitions sleep_enter=%d sleep_exit=%d pspoll_rx=%d uapsd_trigger_rx=%d\n",
		   atomic_read(&tx->ps_sleep_enter),
		   atomic_read(&tx->ps_sleep_exit),
		   atomic_read(&tx->ps_poll_rx),
		   atomic_read(&tx->uapsd_trigger_rx));
	seq_printf(s, "release calls=%d frames=%d eosp_null=%d eosp_unacked=%d\n",
		   atomic_read(&tx->ps_release_calls),
		   atomic_read(&tx->ps_release_frames),
		   atomic_read(&tx->ps_eosp_null),
		   atomic_read(&tx->ps_eosp_unacked));
	seq_printf(s, "filter fw=%d requeue=%d park=%d block_awake=%d unblock_awake=%d\n",
		   atomic_read(&tx->ps_filtered_fw),
		   atomic_read(&tx->ps_filtered_requeue),
		   atomic_read(&tx->ps_filtered_park),
		   atomic_read(&tx->ps_block_awake),
		   atomic_read(&tx->ps_unblock_awake));

	rcu_read_lock();
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *sta = rcu_dereference(sdev->peers[i]);
		struct sfa28_sta *ssta;

		if (!sta)
			continue;
		ssta = (struct sfa28_sta *)sta->drv_priv;
		seq_printf(s,
			   "sta_idx=%u mac=%pM sleeping=%d blocked=%d inflight=%d filtered=%d requeue=%d uapsd_q=0x%02x max_sp=%u\n",
			   i, sta->addr,
			   READ_ONCE(ssta->ps_sleeping) ? 1 : 0,
			   atomic_read(&ssta->ps_blocked),
			   atomic_read(&ssta->tx_in_flight),
			   atomic_read(&ssta->ps_filtered_cnt),
			   atomic_read(&ssta->ps_requeue_cnt),
			   sta->uapsd_queues, sta->max_sp);
	}
	rcu_read_unlock();
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_ps_stats);

static int sfa28_dbg_keys_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;

	sfa28_sec_dump_keys(sdev, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_keys);

static int sfa28_dbg_peers_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;

	sfa28_sec_dump_peers(sdev, s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_peers);

static ssize_t sfa28_dbg_fault_write(struct file *file,
				     const char __user *ubuf,
				     size_t count, loff_t *ppos)
{
	struct sfa28_dev *sdev = file->private_data;
	struct sfa28_fault_test_req req;
	struct sfa28_resp_desc resp;
	char buf[16];
	char *trimmed;
	u32 mode;
	int ret;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	trimmed = strim(buf);
	if (strcmp(trimmed, "exc") == 0 || strcmp(trimmed, "0") == 0)
		mode = SFA28_FAULT_MODE_CPU_EXC;
	else if (strcmp(trimmed, "panic") == 0 || strcmp(trimmed, "1") == 0)
		mode = SFA28_FAULT_MODE_RUST_PANIC;
	else if (!strcmp(trimmed, "mac"))
		mode = SFA28_FAULT_MODE_MAC_RECOVERY;
	else if (!strcmp(trimmed, "dma"))
		mode = SFA28_FAULT_MODE_DMA_FATAL;
	else
		return -EINVAL;

	req.mode = cpu_to_le32(mode);
	ret = sfa28_rpc_call(sdev, SFA28_CMD_FAULT_TEST, &req, sizeof(req),
			     &resp, SFA28_RPC_TIMEOUT_MS);
	if (ret)
		return ret;

	if (le16_to_cpu(resp.status))
		return -EIO;
	return count;
}

static const struct file_operations sfa28_dbg_fault_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sfa28_dbg_fault_write,
};

static int sfa28_dbg_crash_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	const struct sfa28_crash_dump *d;
	u32 sw_len;
	int i;

	mutex_lock(&sdev->crash_lock);
	if (!smp_load_acquire(&sdev->has_crash_dump)) {
		mutex_unlock(&sdev->crash_lock);
		seq_puts(s, "none\n");
		return 0;
	}
	d = &sdev->last_crash;

	seq_printf(s, "magic=0x%08x version=%u reason=%u band=%u vector=%u boot=%u\n",
		   le32_to_cpu(d->magic), le32_to_cpu(d->version),
		   le32_to_cpu(d->reason), le32_to_cpu(d->band),
		   le32_to_cpu(d->vector), sdev->last_crash_boot);
	seq_printf(s, "Status=0x%08x Cause=0x%08x EPC=0x%08x BadVAddr=0x%08x ErrorEPC=0x%08x PRId=0x%08x\n",
		   le32_to_cpu(d->cp0_status), le32_to_cpu(d->cp0_cause),
		   le32_to_cpu(d->cp0_epc), le32_to_cpu(d->cp0_badvaddr),
		   le32_to_cpu(d->cp0_errorepc), le32_to_cpu(d->cp0_prid));

	for (i = 0; i < 32; i += 4) {
		seq_printf(s, "$%02d..$%02d: %08x %08x %08x %08x\n",
			   i, i + 3,
			   le32_to_cpu(d->gpr[i]),
			   le32_to_cpu(d->gpr[i + 1]),
			   le32_to_cpu(d->gpr[i + 2]),
			   le32_to_cpu(d->gpr[i + 3]));
	}

	if (le32_to_cpu(d->panic_msg_len) > 0) {
		u32 mlen = min_t(u32, le32_to_cpu(d->panic_msg_len),
				 SFA28_CRASH_PANIC_MSG_MAX);

		seq_printf(s, "panic_msg=%.*s\n", (int)mlen, d->panic_msg);
	}

	sw_len = min_t(u32, le32_to_cpu(d->stack_words_len),
		       SFA28_CRASH_STACK_WORDS_MAX);
	if (sw_len > 0) {
		seq_printf(s, "stack_words(%u):", sw_len);
		for (i = 0; i < (int)sw_len; i++) {
			if ((i & 7) == 0)
				seq_puts(s, "\n ");
			seq_printf(s, " %08x", le32_to_cpu(d->stack_words[i]));
		}
		seq_puts(s, "\n");
	}
	mutex_unlock(&sdev->crash_lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_crash);

static int sfa28_dbg_status_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	struct sfa28_iram_header hdr;

	memcpy_fromio(&hdr, sdev->iram_base, sizeof(hdr));
	rmb();

	seq_printf(s, "band=%s fw=%s dsp_running=%d crashed=%d recovering=%d recoveries=%u vif_mask=%#x aps=%u stas=%u assoc_stas=%u bcn_mask=%#x\n",
		   sdev->cfg->name, sdev->cfg->fw_name,
		   READ_ONCE(sdev->dsp_running), READ_ONCE(sdev->crashed),
		   READ_ONCE(sdev->recovering), READ_ONCE(sdev->recovery_count),
		   sdev->vif_active_mask, sdev->ap_vif_count, sdev->sta_vif_count,
		   sdev->assoc_sta_count, sdev->bcn_vif_mask);
	if (sdev->build_id_len > 0)
		seq_printf(s, "build_id=%*phN\n", (int)sdev->build_id_len,
			   sdev->build_id);
	seq_printf(s, "magic=0x%08x host_abi=0x%08x fw_abi=0x%08x fw_state=%u boot_count=%u features=0x%x\n",
		   le32_to_cpu(hdr.magic), le32_to_cpu(hdr.abi_version),
		   le32_to_cpu(hdr.fw_abi_version), le32_to_cpu(hdr.fw_state),
		   le32_to_cpu(hdr.fw_boot_count), le32_to_cpu(hdr.fw_features));
	seq_printf(s, "cmd=%u/%u resp=%u/%u evt=%u/%u\n",
		   le32_to_cpu(hdr.cmd_head), le32_to_cpu(hdr.cmd_tail),
		   le32_to_cpu(hdr.resp_head), le32_to_cpu(hdr.resp_tail),
		   le32_to_cpu(hdr.evt_head), le32_to_cpu(hdr.evt_tail));
	seq_printf(s, "log_dma=0x%08x size=%u head=%u tail=%u dropped=%u\n",
		   le32_to_cpu(hdr.log_dma_addr), le32_to_cpu(hdr.log_size),
		   le32_to_cpu(hdr.log_head), le32_to_cpu(hdr.log_tail),
		   le32_to_cpu(hdr.log_dropped));
	seq_printf(s, "crash_dma=0x%08x size=%u valid=0x%08x reason=%u\n",
		   le32_to_cpu(hdr.crash_dma_addr), le32_to_cpu(hdr.crash_size),
		   le32_to_cpu(hdr.crash_valid), le32_to_cpu(hdr.crash_reason));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_status);

static int sfa28_dbg_prof_show(struct seq_file *s, void *unused)
{
	static const char *const isr_names[SFA28_PROF_ISR_COUNT] = {
		"tx_work", "dma_tx", "mac_tx", "mac_rx",
		"dma_rx", "ipc_rx", "mac_gen", "rpc",
	};
	struct sfa28_dev *sdev = s->private;
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_prof_stats fw;
	u64 wake_calls = 0, poll_calls = 0, starved = 0, ring_full = 0;
	u64 doorbells = 0, db_mpdus = 0, ext_segs = 0, linearized = 0;
	u64 burst_hist[7] = { 0 };
	u32 ac, i;
	int ret;

	for (ac = 0; ac < SFA28_TX_AC_COUNT; ac++) {
		struct sfa28_tx_ac_ring *ring = &sdev->tx.ac[ac];

		spin_lock_bh(&ring->sched_lock);
		spin_lock(&ring->lock);
		wake_calls += ring->prof_sched_wake;
		poll_calls += ring->prof_sched_poll;
		starved += ring->prof_credit_starved;
		ring_full += ring->prof_ring_full;
		doorbells += ring->prof_doorbells;
		db_mpdus += ring->prof_doorbell_mpdus;
		ext_segs += ring->prof_ext_segs;
		linearized += ring->prof_linearized;
		for (i = 0; i < ARRAY_SIZE(burst_hist); i++)
			burst_hist[i] += ring->prof_burst_hist[i];
		spin_unlock(&ring->lock);
		spin_unlock_bh(&ring->sched_lock);
	}

	seq_printf(s, "band=%s\n", sdev->cfg->name);
	seq_printf(s,
		   "host_txq wake=%llu poll=%llu starved=%llu ring_full=%llu doorbells=%llu mpdus=%llu ext_segs=%llu lin=%llu\n",
		   wake_calls, poll_calls, starved, ring_full,
		   doorbells, db_mpdus, ext_segs, linearized);
	seq_printf(s,
		   "host_txq_burst_hist [0,1,2-3,4-7,8-15,16-31,32+]=%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",
		   burst_hist[0], burst_hist[1], burst_hist[2], burst_hist[3],
		   burst_hist[4], burst_hist[5], burst_hist[6]);
	seq_printf(s,
		   "host_napi polls=%llu budget_hit=%llu resched_race=%llu\n",
		   rx->prof_napi_polls, rx->prof_napi_budget_hit,
		   rx->prof_napi_resched_race);
	seq_printf(s,
		   "host_napi_rx_hist [0,1,2-3,4-7,8-15,16-31,32-64]=%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",
		   rx->prof_napi_rx_hist[0], rx->prof_napi_rx_hist[1],
		   rx->prof_napi_rx_hist[2], rx->prof_napi_rx_hist[3],
		   rx->prof_napi_rx_hist[4], rx->prof_napi_rx_hist[5],
		   rx->prof_napi_rx_hist[6]);
	seq_printf(s,
		   "host_napi_tx_hist [0,1,2-3,4-7,8-15,16-31,32-64]=%llu,%llu,%llu,%llu,%llu,%llu,%llu\n",
		   rx->prof_napi_tx_hist[0], rx->prof_napi_tx_hist[1],
		   rx->prof_napi_tx_hist[2], rx->prof_napi_tx_hist[3],
		   rx->prof_napi_tx_hist[4], rx->prof_napi_tx_hist[5],
		   rx->prof_napi_tx_hist[6]);

	ret = sfa28_phy_get_prof_stats(sdev, false, &fw);
	if (ret) {
		seq_printf(s, "fw_prof_err=%d\n", ret);
		return 0;
	}

	seq_printf(s,
		   "fw_window us=%u cp0_hz=%u ampdu_cnt=%u ampdu_subframes=%u meta_loads=%u subframe_reaps=%u shram_be_hwm=%u\n",
		   le32_to_cpu(fw.window_us), le32_to_cpu(fw.cp0_hz),
		   le32_to_cpu(fw.ampdu_count),
		   le32_to_cpu(fw.ampdu_subframes_total),
		   le32_to_cpu(fw.tx_meta_loads),
		   le32_to_cpu(fw.tx_subframe_reaps),
		   le32_to_cpu(fw.tx_shram_be_high_water));
	seq_printf(s,
		   "fw_ampdu_hist [1,2-3,4-7,8-11,12-15,16-23,24-31,32]=%u,%u,%u,%u,%u,%u,%u,%u\n",
		   le32_to_cpu(fw.ampdu_len_hist[0]),
		   le32_to_cpu(fw.ampdu_len_hist[1]),
		   le32_to_cpu(fw.ampdu_len_hist[2]),
		   le32_to_cpu(fw.ampdu_len_hist[3]),
		   le32_to_cpu(fw.ampdu_len_hist[4]),
		   le32_to_cpu(fw.ampdu_len_hist[5]),
		   le32_to_cpu(fw.ampdu_len_hist[6]),
		   le32_to_cpu(fw.ampdu_len_hist[7]));
	seq_printf(s,
		   "fw_ingest_hist [0,1,2-3,4-7,8-15,16+]=%u,%u,%u,%u,%u,%u\n",
		   le32_to_cpu(fw.tx_ingest_hist[0]),
		   le32_to_cpu(fw.tx_ingest_hist[1]),
		   le32_to_cpu(fw.tx_ingest_hist[2]),
		   le32_to_cpu(fw.tx_ingest_hist[3]),
		   le32_to_cpu(fw.tx_ingest_hist[4]),
		   le32_to_cpu(fw.tx_ingest_hist[5]));
	seq_printf(s,
		   "fw_close baw_empty=%u idle_sgl=%u coalesce_skip=%u hd_lim=%u shram_full=%u airtime_or_len_cap=%u key_nonagg=%u ac_mpdu_cap=%u\n",
		   le32_to_cpu(fw.tx_close_baw_empty),
		   le32_to_cpu(fw.tx_close_idle_singleton),
		   le32_to_cpu(fw.tx_close_coalesce_skip),
		   le32_to_cpu(fw.tx_close_hd_limit),
		   le32_to_cpu(fw.tx_close_shram_full),
		   le32_to_cpu(fw.tx_close_4ms_cap),
		   le32_to_cpu(fw.tx_close_key_or_nonagg),
		   le32_to_cpu(fw.tx_close_max_32));
	seq_printf(s,
		   "fw_ba full_ack=%u partial_ack=%u missing=%u rts_fallback=%u\n",
		   le32_to_cpu(fw.tx_ba_full_ack),
		   le32_to_cpu(fw.tx_ba_partial_ack),
		   le32_to_cpu(fw.tx_ba_missing),
		   le32_to_cpu(fw.tx_rts_fallback));
	seq_puts(s, "fw_timing includes_preemption=1\n");
	for (i = 0; i < SFA28_PROF_ISR_COUNT; i++) {
		u32 calls = le32_to_cpu(fw.isr_calls[i]);
		u32 max_c = le32_to_cpu(fw.isr_max_cycles[i]);
		u64 tot_c = le64_to_cpu(fw.isr_total_cycles[i]);

		seq_printf(s,
			   "fw_isr_%s calls=%u total_cyc=%llu max_cyc=%u\n",
			   isr_names[i], calls, tot_c, max_c);
	}
	seq_printf(s,
		   "fw_stage_cyc tx_ingest=%llu tx_agg=%llu tx_shram_dma=%llu tx_reap=%llu rx_s1=%llu rx_s2=%llu\n",
		   le64_to_cpu(fw.tx_cycles_ingest),
		   le64_to_cpu(fw.tx_cycles_agg_build),
		   le64_to_cpu(fw.tx_cycles_shram_dma),
		   le64_to_cpu(fw.tx_cycles_reap),
		   le64_to_cpu(fw.rx_cycles_stage1),
		   le64_to_cpu(fw.rx_cycles_stage2));
	return 0;
}

static int sfa28_dbg_prof_open(struct inode *inode, struct file *file)
{
	return single_open(file, sfa28_dbg_prof_show, inode->i_private);
}

static ssize_t sfa28_dbg_prof_write(struct file *file,
				    const char __user *ubuf,
				    size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sfa28_dev *sdev = s->private;
	int ret;

	sfa28_tx_reset_prof(sdev);
	sfa28_rx_reset_prof(sdev);
	ret = sfa28_phy_get_prof_stats(sdev, true, NULL);
	if (ret)
		return ret;
	return count;
}

static const struct file_operations sfa28_dbg_prof_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_dbg_prof_open,
	.read = seq_read,
	.write = sfa28_dbg_prof_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int sfa28_dbg_tx_power_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	u32 cfg = READ_ONCE(sdev->tx_power_override);

	if (cfg & SFA28_TX_PWR_CFG_OVERRIDE)
		seq_printf(s, "%u\n", cfg & SFA28_TX_PWR_CFG_IDX_MASK);
	else
		seq_puts(s, "auto\n");
	return 0;
}

static int sfa28_dbg_tx_power_open(struct inode *inode, struct file *file)
{
	return single_open(file, sfa28_dbg_tx_power_show, inode->i_private);
}

static ssize_t sfa28_dbg_tx_power_write(struct file *file,
					const char __user *ubuf,
					size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sfa28_dev *sdev = s->private;
	char buf[16];
	char *trimmed;
	u32 cfg;
	s32 sval;
	int ret = 0;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	trimmed = strim(buf);

	mutex_lock(&sdev->mac_lock);
	cfg = READ_ONCE(sdev->tx_power_override) & SFA28_TX_PWR_CFG_CHAIN_MASK;
	if (!strcmp(trimmed, "auto")) {
		/* Keep chain bits, clear explicit power override. */
	} else {
		ret = kstrtos32(trimmed, 0, &sval);
		if (ret || sval < -1 || sval > 31) {
			mutex_unlock(&sdev->mac_lock);
			return -EINVAL;
		}
		if (sval >= 0)
			cfg |= SFA28_TX_PWR_CFG_OVERRIDE | (u32)sval;
	}
	WRITE_ONCE(sdev->tx_power_override, cfg);
	if (READ_ONCE(sdev->tx.running) && !READ_ONCE(sdev->crashed))
		ret = sfa28_phy_set_tx_config(sdev, true, cfg,
					      SFA28_TX_DEFAULT_WATCHDOG_US);
	mutex_unlock(&sdev->mac_lock);
	return ret ? ret : count;
}

static const struct file_operations sfa28_dbg_tx_power_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_dbg_tx_power_open,
	.read = seq_read,
	.write = sfa28_dbg_tx_power_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int sfa28_dbg_tx_chain_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	u32 chain = (READ_ONCE(sdev->tx_power_override) &
		     SFA28_TX_PWR_CFG_CHAIN_MASK) >>
		    SFA28_TX_PWR_CFG_CHAIN_SHIFT;

	if (chain == 1)
		seq_puts(s, "ant0\n");
	else if (chain == 2)
		seq_puts(s, "ant1\n");
	else
		seq_puts(s, "both\n");
	return 0;
}

static int sfa28_dbg_tx_chain_open(struct inode *inode, struct file *file)
{
	return single_open(file, sfa28_dbg_tx_chain_show, inode->i_private);
}

static ssize_t sfa28_dbg_tx_chain_write(struct file *file,
					const char __user *ubuf,
					size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sfa28_dev *sdev = s->private;
	char buf[16];
	char *trimmed;
	u32 chain, cfg;
	int ret = 0;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	trimmed = strim(buf);

	if (!strcmp(trimmed, "both") || !strcmp(trimmed, "0") || !strcmp(trimmed, "3"))
		chain = 0;
	else if (!strcmp(trimmed, "ant0") || !strcmp(trimmed, "1"))
		chain = 1;
	else if (!strcmp(trimmed, "ant1") || !strcmp(trimmed, "2"))
		chain = 2;
	else
		return -EINVAL;

	mutex_lock(&sdev->mac_lock);
	cfg = (READ_ONCE(sdev->tx_power_override) & ~SFA28_TX_PWR_CFG_CHAIN_MASK) |
	      (chain << SFA28_TX_PWR_CFG_CHAIN_SHIFT);
	WRITE_ONCE(sdev->tx_power_override, cfg);
	if (READ_ONCE(sdev->tx.running) && !READ_ONCE(sdev->crashed))
		ret = sfa28_phy_set_tx_config(sdev, true, cfg,
					      SFA28_TX_DEFAULT_WATCHDOG_US);
	mutex_unlock(&sdev->mac_lock);
	return ret ? ret : count;
}

static const struct file_operations sfa28_dbg_tx_chain_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_dbg_tx_chain_open,
	.read = seq_read,
	.write = sfa28_dbg_tx_chain_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int sfa28_dbg_cal_table_show(struct seq_file *s, void *unused)
{
	sfa28_cal_dump(s->private, s);
	return 0;
}

static int sfa28_dbg_cal_table_open(struct inode *inode, struct file *file)
{
	return single_open(file, sfa28_dbg_cal_table_show, inode->i_private);
}

static ssize_t sfa28_dbg_cal_table_write(struct file *file,
					 const char __user *ubuf,
					 size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;

	return sfa28_cal_write(s->private, ubuf, count);
}

static const struct file_operations sfa28_dbg_cal_table_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_dbg_cal_table_open,
	.read = seq_read,
	.write = sfa28_dbg_cal_table_write,
	.llseek = seq_lseek,
	.release = single_release,
};

void sfa28_debugfs_global_init(void)
{
	sfa28_dbg_root = debugfs_create_dir("sfa28_wifi", NULL);
}

void sfa28_debugfs_global_exit(void)
{
	debugfs_remove_recursive(sfa28_dbg_root);
	sfa28_dbg_root = NULL;
}

void sfa28_debugfs_init(struct sfa28_dev *sdev)
{
	if (IS_ERR_OR_NULL(sfa28_dbg_root))
		return;

	sdev->dbg_dir = debugfs_create_dir(sdev->cfg->name, sfa28_dbg_root);
	if (IS_ERR_OR_NULL(sdev->dbg_dir))
		return;

	debugfs_create_file("defmt", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_defmt_fops);
	debugfs_create_file("ping", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_ping_fops);
	debugfs_create_file("cache_test", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_cache_test_fops);
	debugfs_create_file("rx_stats", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_rx_stats_fops);
	debugfs_create_file("tx_stats", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_tx_stats_fops);
	debugfs_create_file("ps_stats", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_ps_stats_fops);
	debugfs_create_file("keys", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_keys_fops);
	debugfs_create_file("peers", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_peers_fops);
	debugfs_create_file("fault_test", 0200, sdev->dbg_dir, sdev,
			    &sfa28_dbg_fault_fops);
	debugfs_create_file("crash_dump", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_crash_fops);
	debugfs_create_file("status", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_status_fops);
	debugfs_create_file("prof_stats", 0644, sdev->dbg_dir, sdev,
			    &sfa28_dbg_prof_fops);
	debugfs_create_file("tx_power", 0644, sdev->dbg_dir, sdev,
			    &sfa28_dbg_tx_power_fops);
	debugfs_create_file("tx_chain", 0644, sdev->dbg_dir, sdev,
			    &sfa28_dbg_tx_chain_fops);
	debugfs_create_file("cal_table", 0644, sdev->dbg_dir, sdev,
			    &sfa28_dbg_cal_table_fops);
}

void sfa28_debugfs_fini(struct sfa28_dev *sdev)
{
	debugfs_remove_recursive(sdev->dbg_dir);
	sdev->dbg_dir = NULL;
}
