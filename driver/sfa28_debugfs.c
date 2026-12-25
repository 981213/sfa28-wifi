// SPDX-License-Identifier: GPL-2.0-only
/*
 * debugfs interface for SF19A28 WiFi firmware diagnostics:
 *   /sys/kernel/debug/sfa28_wifi/{lb,hb}/
 *     - defmt        : streaming raw rzcobs defmt byte stream (read + poll)
 *     - ping         : read triggers CMD_PING and prints PONG summary
 *     - cache_test : read runs bidirectional 64B D-Cache streaming DDR tests
 *     - dma_test   : read runs Host DMA DDR<->SHRAM loopback & LLI chain tests
 *     - rx_stats   : read prints host/IRAM/firmware RX & MAC MIB counters
 *     - fault_test : write "exc"|"0" or "panic"|"1" triggers CMD_FAULT_TEST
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
#define SFA28_DST_POISON_BYTE	0xCCU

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

static int sfa28_dbg_dma_test_show(struct seq_file *s, void *unused)
{
	static const struct {
		size_t len;
		u32 chunk;
	} cases[] = {
		{ 32, 0 },
		{ 63, 0 },
		{ 65, 0 },
		{ 1536, 0 },
		{ 6144, 1536 },
		{ 16384, 4096 },
	};
	struct sfa28_dev *sdev = s->private;
	bool all_ok = true;
	size_t idx;

	for (idx = 0; idx < ARRAY_SIZE(cases); idx++) {
		size_t len = cases[idx].len;
		u32 chunk = cases[idx].chunk;
		size_t padded_len = ALIGN(len, SFA28_CACHE_LINE_BYTES);
		size_t total_map = padded_len + 2 * SFA28_CACHE_LINE_BYTES;
		u16 exp_lli = chunk ? (u16)DIV_ROUND_UP(len, chunk) : 1U;
		u32 seed = 0x40U + (u32)idx * 29U + sdev->cfg->band * 71U;
		u8 xor_mask = (u8)(0x5AU ^ (idx * 0x13U));
		struct sfa28_dma_loopback_req req;
		struct sfa28_dma_loopback_resp dr;
		struct sfa28_resp_desc resp;
		u8 *src_raw, *dst_raw, *src, *dst;
		u8 *src_lead, *dst_lead, *dst_trail;
		dma_addr_t src_dma, dst_dma;
		dma_addr_t src_payload_dma, dst_payload_dma;
		bool owner_back = true;
		u32 exp_rx_crc, got_tx_crc;
		ssize_t bad_off, pad_bad, lead_bad, trail_bad;
		size_t i;
		s16 st;
		int ret;

		src_raw = kzalloc(padded_len + 3 * SFA28_CACHE_LINE_BYTES,
				  GFP_KERNEL);
		dst_raw = kzalloc(padded_len + 3 * SFA28_CACHE_LINE_BYTES,
				  GFP_KERNEL);
		if (!src_raw || !dst_raw) {
			kfree(src_raw);
			kfree(dst_raw);
			seq_printf(s, "dma len=%zu chunk=%u err=-ENOMEM\n",
				   len, chunk);
			all_ok = false;
			continue;
		}

		src = PTR_ALIGN(src_raw + SFA28_CACHE_LINE_BYTES,
				SFA28_CACHE_LINE_BYTES);
		dst = PTR_ALIGN(dst_raw + SFA28_CACHE_LINE_BYTES,
				SFA28_CACHE_LINE_BYTES);
		src_lead = src - SFA28_CACHE_LINE_BYTES;
		dst_lead = dst - SFA28_CACHE_LINE_BYTES;
		dst_trail = dst + padded_len;

		memset(src_lead, SFA28_GUARD_LEAD_BYTE, SFA28_CACHE_LINE_BYTES);
		memset(src + padded_len, SFA28_GUARD_TRAIL_BYTE,
		       SFA28_CACHE_LINE_BYTES);
		sfa28_fill_pattern(src, len, seed);
		if (padded_len > len)
			memset(src + len, 0x33, padded_len - len);

		memset(dst_lead, SFA28_GUARD_LEAD_BYTE, SFA28_CACHE_LINE_BYTES);
		memset(dst_trail, SFA28_GUARD_TRAIL_BYTE,
		       SFA28_CACHE_LINE_BYTES);
		/* Poison dst[0..padded_len] in DDR so any DMA overwrite past `len` is caught. */
		memset(dst, SFA28_DST_POISON_BYTE, padded_len);

		exp_rx_crc = sfa28_crc32_ieee(src, len);

		src_dma = dma_map_single(sdev->dev, src_lead, total_map,
					 DMA_TO_DEVICE);
		if (dma_mapping_error(sdev->dev, src_dma)) {
			kfree(src_raw);
			kfree(dst_raw);
			seq_printf(s, "dma len=%zu chunk=%u err=src_map\n",
				   len, chunk);
			all_ok = false;
			continue;
		}

		/*
		 * Map the entire guarded dst region [dst_lead .. dst_trail + 64)
		 * bidirectionally so guards + poison bytes are flushed to DDR before
		 * UL DMA and invalidated on unmap, catching any real DDR overrun.
		 */
		dst_dma = dma_map_single(sdev->dev, dst_lead, total_map,
					 DMA_BIDIRECTIONAL);
		if (dma_mapping_error(sdev->dev, dst_dma)) {
			dma_unmap_single(sdev->dev, src_dma, total_map,
					 DMA_TO_DEVICE);
			kfree(src_raw);
			kfree(dst_raw);
			seq_printf(s, "dma len=%zu chunk=%u err=dst_map\n",
				   len, chunk);
			all_ok = false;
			continue;
		}

		src_payload_dma = src_dma + SFA28_CACHE_LINE_BYTES;
		dst_payload_dma = dst_dma + SFA28_CACHE_LINE_BYTES;

		req.dst_dma_addr = cpu_to_le32((u32)dst_payload_dma);
		req.chunk_size = cpu_to_le32(chunk);
		req.xor_mask = cpu_to_le32(xor_mask);
		req.expected_crc32 = cpu_to_le32(exp_rx_crc);

		ret = sfa28_rpc_call_dma(sdev, SFA28_CMD_DMA_LOOPBACK,
					 SFA28_CMD_FLAG_HAS_DMA_IN |
					 SFA28_CMD_FLAG_HAS_DMA_OUT,
					 (u32)src_payload_dma, (u32)len,
					 &req, sizeof(req), &resp,
					 SFA28_RPC_TIMEOUT_MS, &owner_back);

		/*
		 * Quarantine both DMA buffers if firmware failed to confirm return
		 * (timeout/crash) or reported a latched Host DMA engine fault (-EIO),
		 * since AXI transactions are only guaranteed quiesced after WLAN reset.
		 */
		if (!owner_back ||
		    (ret == 0 && (s16)le16_to_cpu(resp.status) == -EIO)) {
			sfa28_dma_quarantine(sdev, dst_raw, dst_dma, total_map,
					     DMA_BIDIRECTIONAL);
			sfa28_dma_quarantine(sdev, src_raw, src_dma, total_map,
					     DMA_TO_DEVICE);
			seq_printf(s,
				   "dma len=%zu chunk=%u rpc_err=%d fw_status=%d quarantined=1\n",
				   len, chunk, ret,
				   ret == 0 ? (s16)le16_to_cpu(resp.status) : 0);
			all_ok = false;
			break;
		}

		dma_unmap_single(sdev->dev, dst_dma, total_map,
				 DMA_BIDIRECTIONAL);
		dma_unmap_single(sdev->dev, src_dma, total_map,
				 DMA_TO_DEVICE);

		if (ret) {
			seq_printf(s, "dma len=%zu chunk=%u rpc_err=%d\n",
				   len, chunk, ret);
			kfree(src_raw);
			kfree(dst_raw);
			all_ok = false;
			continue;
		}

		st = (s16)le16_to_cpu(resp.status);
		if (st != 0 || le16_to_cpu(resp.inline_len) < sizeof(dr)) {
			seq_printf(s,
				   "dma len=%zu chunk=%u fw_status=%d inline=%u\n",
				   len, chunk, st, le16_to_cpu(resp.inline_len));
			kfree(src_raw);
			kfree(dst_raw);
			all_ok = false;
			continue;
		}

		memcpy(&dr, resp.payload, sizeof(dr));
		got_tx_crc = sfa28_crc32_ieee(dst, len);

		bad_off = -1;
		for (i = 0; i < len; i++) {
			if (dst[i] != (u8)(src[i] ^ xor_mask)) {
				bad_off = (ssize_t)i;
				break;
			}
		}
		pad_bad = (padded_len > len) ?
			  sfa28_find_sentinel_mismatch(dst + len,
						       padded_len - len,
						       SFA28_DST_POISON_BYTE) :
			  -1;
		lead_bad = sfa28_find_sentinel_mismatch(dst_lead,
							SFA28_CACHE_LINE_BYTES,
							SFA28_GUARD_LEAD_BYTE);
		trail_bad = sfa28_find_sentinel_mismatch(dst_trail,
							 SFA28_CACHE_LINE_BYTES,
							 SFA28_GUARD_TRAIL_BYTE);

		if (le32_to_cpu(dr.bytes) != len ||
		    le32_to_cpu(dr.bus_err_count) != 0 ||
		    le16_to_cpu(dr.dl_lli_delta) != exp_lli ||
		    le16_to_cpu(dr.ul_lli_delta) != exp_lli ||
		    le32_to_cpu(dr.rx_crc32) != exp_rx_crc ||
		    le32_to_cpu(dr.tx_crc32) != got_tx_crc ||
		    bad_off >= 0 || pad_bad >= 0 ||
		    lead_bad >= 0 || trail_bad >= 0) {
			seq_printf(s,
				   "dma len=%zu chunk=%u FAIL dl_lli=%u/%u ul_lli=%u/%u bus_err=%u bad=%zd pad=%zd lead=%zd trail=%zd\n",
				   len, chunk, le16_to_cpu(dr.dl_lli_delta),
				   exp_lli, le16_to_cpu(dr.ul_lli_delta),
				   exp_lli, le32_to_cpu(dr.bus_err_count),
				   bad_off, pad_bad, lead_bad, trail_bad);
			all_ok = false;
		} else {
			seq_printf(s,
				   "dma len=%zu chunk=%u dl_lli=%u ul_lli=%u bus_err=%u dl_ticks=%u ul_ticks=%u rx_crc=0x%08x tx_crc=0x%08x ok=1\n",
				   len, chunk, le16_to_cpu(dr.dl_lli_delta),
				   le16_to_cpu(dr.ul_lli_delta),
				   le32_to_cpu(dr.bus_err_count),
				   le32_to_cpu(dr.dl_ticks),
				   le32_to_cpu(dr.ul_ticks),
				   le32_to_cpu(dr.rx_crc32),
				   le32_to_cpu(dr.tx_crc32));
		}

		kfree(src_raw);
		kfree(dst_raw);
	}

	seq_puts(s, all_ok ? "PASS\n" : "FAIL\n");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_dma_test);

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
	seq_printf(s, "iram_rx prod=%u cons=%u reap=%u headroom=%u buf_size=%u active=%u\n",
		   le32_to_cpu(hdr.rx_prod), le32_to_cpu(hdr.rx_cons),
		   le32_to_cpu(hdr.rx_reap), le32_to_cpu(hdr.rx_headroom),
		   le32_to_cpu(hdr.rx_buf_size), le32_to_cpu(hdr.rx_active));
	seq_printf(s, "host_rx pkts=%llu bytes=%llu alloc_drops=%u trunc_drops=%u bad_id=%u\n",
		   sdev->rx.host_rx_packets, sdev->rx.host_rx_bytes,
		   sdev->rx.host_rx_drops_alloc, sdev->rx.host_rx_drops_trunc,
		   sdev->rx.host_rx_bad_id);

	ret = sfa28_rpc_call(sdev, SFA28_CMD_GET_RX_STATS, NULL, 0, &resp,
			     SFA28_RPC_TIMEOUT_MS);
	if (ret || (s16)le16_to_cpu(resp.status) != 0 ||
	    le16_to_cpu(resp.inline_len) < sizeof(st)) {
		seq_printf(s, "fw_stats_err=%d\n", ret);
		return 0;
	}

	memcpy(&st, resp.payload, sizeof(st));
	cur = le32_to_cpu(st.cur_freq_bw_state);
	seq_printf(s, "fw_rx ok=%u no_buf=%u oversize=%u done_full=%u hw_err=%u dma_err=%u\n",
		   le32_to_cpu(st.rx_frames_ok), le32_to_cpu(st.rx_drops_no_buf),
		   le32_to_cpu(st.rx_drops_oversize), le32_to_cpu(st.rx_drops_done_full),
		   le32_to_cpu(st.rx_hw_errors), le32_to_cpu(st.rx_dma_errors));
	seq_printf(s, "mib fcs_err=%u phy_err=%u fifo_ovf=%u mpif_ovf=%u cca_to=%u fw_freq=%u fw_bw=%u mac_state=%u\n",
		   le32_to_cpu(st.mib_fcs_err), le32_to_cpu(st.mib_phy_err),
		   le32_to_cpu(st.mib_fifo_ovf), le32_to_cpu(st.mib_mpif_ovf),
		   le32_to_cpu(st.cca_timeouts),
		   cur & 0xFFFFU, (cur >> 16) & 0xFFU, (cur >> 24) & 0xFFU);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_rx_stats);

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
	else
		return -EINVAL;

	req.mode = cpu_to_le32(mode);
	ret = sfa28_rpc_call(sdev, SFA28_CMD_FAULT_TEST, &req, sizeof(req),
			     &resp, SFA28_RPC_TIMEOUT_MS);
	if (ret)
		return ret;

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
	const struct sfa28_crash_dump *d = &sdev->last_crash;
	u32 sw_len;
	int i;

	if (!smp_load_acquire(&sdev->has_crash_dump)) {
		seq_puts(s, "none\n");
		return 0;
	}

	seq_printf(s, "magic=0x%08x version=%u reason=%u band=%u vector=%u\n",
		   le32_to_cpu(d->magic), le32_to_cpu(d->version),
		   le32_to_cpu(d->reason), le32_to_cpu(d->band),
		   le32_to_cpu(d->vector));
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

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_dbg_crash);

static int sfa28_dbg_status_show(struct seq_file *s, void *unused)
{
	struct sfa28_dev *sdev = s->private;
	struct sfa28_iram_header hdr;

	memcpy_fromio(&hdr, sdev->iram_base, sizeof(hdr));
	rmb();

	seq_printf(s, "band=%s fw=%s dsp_running=%d crashed=%d\n",
		   sdev->cfg->name, sdev->cfg->fw_name,
		   READ_ONCE(sdev->dsp_running), READ_ONCE(sdev->crashed));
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
	debugfs_create_file("dma_test", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_dma_test_fops);
	debugfs_create_file("rx_stats", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_rx_stats_fops);
	debugfs_create_file("fault_test", 0200, sdev->dbg_dir, sdev,
			    &sfa28_dbg_fault_fops);
	debugfs_create_file("crash_dump", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_crash_fops);
	debugfs_create_file("status", 0444, sdev->dbg_dir, sdev,
			    &sfa28_dbg_status_fops);
}

void sfa28_debugfs_fini(struct sfa28_dev *sdev)
{
	debugfs_remove_recursive(sdev->dbg_dir);
	sdev->dbg_dir = NULL;
}
