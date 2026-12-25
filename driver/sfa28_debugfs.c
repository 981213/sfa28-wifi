// SPDX-License-Identifier: GPL-2.0-only
/*
 * debugfs interface for SF19A28 WiFi firmware diagnostics (Slice 1):
 *   /sys/kernel/debug/sfa28_wifi/{lb,hb}/
 *     - defmt      : streaming raw rzcobs defmt byte stream (read + poll)
 *     - ping       : read triggers CMD_PING and prints PONG summary
 *     - fault_test : write "exc"|"0" or "panic"|"1" triggers CMD_FAULT_TEST
 *     - crash_dump : read prints captured CrashDump registers & panic string
 *     - status     : read prints IRAM header & ring counters
 */

#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/poll.h>
#include <linux/seq_file.h>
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
