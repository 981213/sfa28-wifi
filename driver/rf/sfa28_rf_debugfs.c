// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Safe debugfs diagnostics for the SF19A28 Catena Begonia RF driver.
 */

#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include "sfa28_rf_priv.h"

static const char *sfa28_rf_trx_state_name(u16 state)
{
	switch (state) {
	case SFA28_RF_TS_UNINITIALIZED:
		return "UNINITIALIZED";
	case SFA28_RF_TS_PARKED:
		return "PARKED";
	case SFA28_RF_TS_PREPARED:
		return "PREPARED";
	case SFA28_RF_TS_TRANSMITTING:
		return "TRANSMITTING";
	case SFA28_RF_TS_RECEIVING:
		return "RECEIVING";
	default:
		return "UNKNOWN";
	}
}

static int sfa28_rf_status_show(struct seq_file *s, void *unused)
{
	struct sfa28_rf *rf = s->private;
	struct sfa28_rf_trx_status lb_st = {}, hb_st = {};
	bool lb_ok = false, hb_ok = false;
	u32 irq_counts[12];
	u32 irq_total;
	unsigned long flags;
	bool booted, recal, lb_active, hb_active;
	u32 recal_count;
	int i;

	mutex_lock(&rf->state_lock);
	booted = rf->booted;
	recal = READ_ONCE(rf->recalibrating);
	lb_active = rf->clients[SFA28_RF_BAND_LB].active;
	hb_active = rf->clients[SFA28_RF_BAND_HB].active;
	recal_count = rf->recal_count;
	mutex_unlock(&rf->state_lock);

	spin_lock_irqsave(&rf->irq_lock, flags);
	irq_total = rf->irq_total;
	memcpy(irq_counts, rf->irq_counts, sizeof(irq_counts));
	spin_unlock_irqrestore(&rf->irq_lock, flags);

	if (booted && !recal) {
		mutex_lock(&rf->cmd_lock);
		if (rf->booted && !rf->removing) {
			lb_ok = (sfa28_rf_get_trx_status_locked(rf, SFA28_RF_BAND_LB, &lb_st) == 0);
			hb_ok = (sfa28_rf_get_trx_status_locked(rf, SFA28_RF_BAND_HB, &hb_st) == 0);
		}
		mutex_unlock(&rf->cmd_lock);
	}

	seq_printf(s, "booted=%u recalibrating=%u\n", booted, recal);
	seq_printf(s, "hw_version=0x%04x target=%s fw=%u.%u.%u test=%u debug=%u\n",
		   rf->hw_version, rf->fw_target == 2 ? "Begonia" : "unknown",
		   rf->fw_major, rf->fw_minor, rf->fw_build,
		   rf->fw_test, rf->fw_debug);
	seq_printf(s, "lb_pa=%s hb_pa=%s base_gain=%u/%u trx_path=0x%02x dual_cal=%u xo=0x%04x\n",
		   rf->ext_pa_lb ? "expa" : "ipa",
		   rf->ext_pa_hb ? "expa" : "ipa",
		   rf->lb_base_gain, rf->hb_base_gain,
		   rf->trx_path_mask, rf->dual_cal, rf->xo_config);
	seq_printf(s, "clients=lb:%u,hb:%u irq_total=%u recal_count=%u\n",
		   lb_active, hb_active, irq_total, recal_count);

	if (lb_ok)
		seq_printf(s, "lb_trx=state:%s freq:%u.%uMHz bw:%u\n",
			   sfa28_rf_trx_state_name(lb_st.state),
			   lb_st.freq_100khz / 10, lb_st.freq_100khz % 10,
			   lb_st.chbw);
	if (hb_ok)
		seq_printf(s, "hb_trx=state:%s freq:%u.%uMHz bw:%u\n",
			   sfa28_rf_trx_state_name(hb_st.state),
			   hb_st.freq_100khz / 10, hb_st.freq_100khz % 10,
			   hb_st.chbw);

	seq_puts(s, "irq_counts=");
	for (i = 0; i < ARRAY_SIZE(irq_counts); i++)
		seq_printf(s, "%s%d:%u", i ? " " : "", i, irq_counts[i]);
	seq_putc(s, '\n');

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_rf_status);

static int sfa28_rf_temperature_show(struct seq_file *s, void *unused)
{
	struct sfa28_rf *rf = s->private;
	int temp_mc, ret;

	ret = sfa28_rf_read_temp_dev(rf, &temp_mc);
	if (ret)
		return ret;

	seq_printf(s, "%d\n", temp_mc);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sfa28_rf_temperature);

static ssize_t sfa28_rf_recalibrate_write(struct file *file,
					  const char __user *ubuf,
					  size_t count, loff_t *ppos)
{
	struct sfa28_rf *rf = file->private_data;
	char buf[32];
	char *cmd;
	u16 bits = 0;
	int ret;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';
	cmd = strim(buf);

	if (!strcmp(cmd, "lb"))
		bits = SFA28_RF_IRQ_STOP_REQ_LB;
	else if (!strcmp(cmd, "hb"))
		bits = SFA28_RF_IRQ_STOP_REQ_HB;
	else if (!strcmp(cmd, "sys"))
		bits = SFA28_RF_IRQ_CAL_REQ_SYS;
	else if (!strcmp(cmd, "clk"))
		bits = SFA28_RF_IRQ_CAL_REQ_CLK;
	else if (!strcmp(cmd, "boot_error"))
		bits = SFA28_RF_IRQ_BOOT_ERROR;
	else if (kstrtou16(cmd, 0, &bits))
		return -EINVAL;

	ret = sfa28_rf_trigger_recal(rf, bits);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations sfa28_rf_recalibrate_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sfa28_rf_recalibrate_write,
	.llseek = noop_llseek,
};

static int sfa28_rf_property_show(struct seq_file *s, void *unused)
{
	struct sfa28_rf *rf = s->private;
	u8 id;

	mutex_lock(&rf->cmd_lock);
	if (!rf->booted || rf->removing) {
		mutex_unlock(&rf->cmd_lock);
		return -ENODEV;
	}
	if (READ_ONCE(rf->recalibrating)) {
		mutex_unlock(&rf->cmd_lock);
		return -EAGAIN;
	}

	for (id = 0; id <= SFA28_RF_PROP_MAX_ID; id++) {
		u16 val = 0;

		if (!sfa28_rf_get_property_locked(rf, id, &val, true))
			seq_printf(s, "%u=%u (0x%04x)\n", id, val, val);
	}
	mutex_unlock(&rf->cmd_lock);
	return 0;
}

static int sfa28_rf_property_open(struct inode *inode, struct file *file)
{
	return single_open(file, sfa28_rf_property_show, inode->i_private);
}

static char *sfa28_rf_next_token(char **cursor)
{
	char *p = *cursor;
	char *tok;

	if (!p)
		return NULL;
	p = skip_spaces(p);
	if (!*p) {
		*cursor = p;
		return NULL;
	}
	tok = p;
	while (*p && !isspace(*p))
		p++;
	if (*p)
		*p++ = '\0';
	*cursor = p;
	return tok;
}

static ssize_t sfa28_rf_property_write(struct file *file,
				       const char __user *ubuf,
				       size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sfa28_rf *rf = s->private;
	char buf[48];
	char *cursor, *tok_id, *tok_val;
	u8 id;
	u16 val;
	int ret;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	cursor = buf;
	tok_id = sfa28_rf_next_token(&cursor);
	tok_val = sfa28_rf_next_token(&cursor);
	if (!tok_id || !tok_val || sfa28_rf_next_token(&cursor))
		return -EINVAL;

	if (kstrtou8(tok_id, 10, &id) || kstrtou16(tok_val, 0, &val))
		return -EINVAL;
	if (id > SFA28_RF_PROP_MAX_ID)
		return -EINVAL;

	mutex_lock(&rf->cmd_lock);
	if (!rf->booted || rf->removing) {
		mutex_unlock(&rf->cmd_lock);
		return -ENODEV;
	}
	if (READ_ONCE(rf->recalibrating)) {
		mutex_unlock(&rf->cmd_lock);
		return -EAGAIN;
	}
	ret = sfa28_rf_set_property_locked(rf, id, val);
	mutex_unlock(&rf->cmd_lock);
	return ret ? ret : (ssize_t)count;
}

static const struct file_operations sfa28_rf_property_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_rf_property_open,
	.read = seq_read,
	.write = sfa28_rf_property_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int sfa28_rf_reg_show(struct seq_file *s, void *unused)
{
	struct sfa28_rf *rf = s->private;
	u16 addr, val = 0;
	int ret = 0;

	mutex_lock(&rf->cmd_lock);
	if (!rf->hw_enabled || rf->removing) {
		mutex_unlock(&rf->cmd_lock);
		return -ENODEV;
	}
	addr = rf->dbg_reg_addr;
	if (addr >= SFA28_RF_RSBUS_ADDR_MIN && addr <= SFA28_RF_RSBUS_ADDR_MAX)
		ret = sfa28_rf_rsbus_read(rf, addr, &val);
	else
		val = sfa28_rf_read(rf, addr);
	mutex_unlock(&rf->cmd_lock);

	if (ret)
		return ret;

	seq_printf(s, "0x%04x: 0x%04x\n", addr, val);
	return 0;
}

static int sfa28_rf_reg_open(struct inode *inode, struct file *file)
{
	return single_open(file, sfa28_rf_reg_show, inode->i_private);
}

static ssize_t sfa28_rf_reg_write(struct file *file, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct sfa28_rf *rf = s->private;
	char buf[48];
	char *cursor, *tok_addr, *tok_val;
	u16 addr, val = 0;

	if (count == 0 || count >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, count))
		return -EFAULT;
	buf[count] = '\0';

	cursor = buf;
	tok_addr = sfa28_rf_next_token(&cursor);
	tok_val = sfa28_rf_next_token(&cursor);
	if (!tok_addr || sfa28_rf_next_token(&cursor))
		return -EINVAL;

	if (kstrtou16(tok_addr, 0, &addr))
		return -EINVAL;
	if (tok_val && kstrtou16(tok_val, 0, &val))
		return -EINVAL;

	mutex_lock(&rf->cmd_lock);
	if (!rf->hw_enabled || rf->removing) {
		mutex_unlock(&rf->cmd_lock);
		return -ENODEV;
	}
	rf->dbg_reg_addr = addr;
	if (tok_val)
		sfa28_rf_write(rf, addr, val);
	mutex_unlock(&rf->cmd_lock);
	return (ssize_t)count;
}

static const struct file_operations sfa28_rf_reg_fops = {
	.owner = THIS_MODULE,
	.open = sfa28_rf_reg_open,
	.read = seq_read,
	.write = sfa28_rf_reg_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void sfa28_rf_debugfs_remove_action(void *data)
{
	struct sfa28_rf *rf = data;

	debugfs_remove_recursive(rf->debugfs);
	rf->debugfs = NULL;
}

int sfa28_rf_debugfs_init(struct sfa28_rf *rf)
{
	struct dentry *dir;

	dir = debugfs_create_dir("sfa28_rf", NULL);
	rf->debugfs = dir;

	debugfs_create_file("status", 0400, dir, rf, &sfa28_rf_status_fops);
	debugfs_create_file("temperature", 0400, dir, rf,
			    &sfa28_rf_temperature_fops);
	debugfs_create_file("recalibrate", 0200, dir, rf,
			    &sfa28_rf_recalibrate_fops);
	debugfs_create_file("property", 0600, dir, rf,
			    &sfa28_rf_property_fops);
	debugfs_create_file("reg", 0600, dir, rf, &sfa28_rf_reg_fops);

	return devm_add_action_or_reset(rf->dev,
					sfa28_rf_debugfs_remove_action, rf);
}
