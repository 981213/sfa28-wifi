// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Firmware crash notification, snapshot and devcoredump publication.
 */

#include <linux/devcoredump.h>
#include <linux/io.h>
#include <linux/vmalloc.h>

#include "sfa28_wifi.h"

static void sfa28_capture_crash_dump_locked(struct sfa28_dev *sdev)
{
	struct sfa28_crash_dump dump;
	u32 valid, reason, cur_boot;
	int i;

	lockdep_assert_held(&sdev->crash_lock);

	cur_boot = READ_ONCE(sdev->boot_count);
	if (sdev->crash_captured_boot == cur_boot)
		return;

	rmb();
	valid = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, crash_valid));
	reason = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, crash_reason));
	sdev->crash_captured_boot = cur_boot;

	if (valid != SFA28_CRASH_MAGIC) {
		dev_err(sdev->dev,
			"firmware crashed (reason=%u) without valid crash dump (magic=0x%08x)\n",
			reason, valid);
		return;
	}

	memcpy(&dump, sdev->crash_buf, sizeof(dump));
	if (le32_to_cpu(dump.magic) != SFA28_CRASH_MAGIC) {
		dev_err(sdev->dev, "crash dump buffer magic mismatch: 0x%08x\n",
			le32_to_cpu(dump.magic));
		return;
	}

	sdev->last_crash = dump;
	sdev->last_crash_boot = cur_boot;
	smp_store_release(&sdev->has_crash_dump, true);

	dev_err(sdev->dev,
		"=== M6251 FIRMWARE CRASH (%s): reason=%u vector=%u ===\n",
		sdev->cfg->name, le32_to_cpu(dump.reason),
		le32_to_cpu(dump.vector));
	dev_err(sdev->dev,
		"CP0: Status=0x%08x Cause=0x%08x EPC=0x%08x BadVAddr=0x%08x ErrorEPC=0x%08x PRId=0x%08x\n",
		le32_to_cpu(dump.cp0_status), le32_to_cpu(dump.cp0_cause),
		le32_to_cpu(dump.cp0_epc), le32_to_cpu(dump.cp0_badvaddr),
		le32_to_cpu(dump.cp0_errorepc), le32_to_cpu(dump.cp0_prid));

	for (i = 0; i < 32; i += 4) {
		dev_err(sdev->dev,
			"GPR $%02d..$%02d: %08x %08x %08x %08x\n",
			i, i + 3,
			le32_to_cpu(dump.gpr[i]),
			le32_to_cpu(dump.gpr[i + 1]),
			le32_to_cpu(dump.gpr[i + 2]),
			le32_to_cpu(dump.gpr[i + 3]));
	}

	if (le32_to_cpu(dump.panic_msg_len) > 0) {
		u32 mlen = min_t(u32, le32_to_cpu(dump.panic_msg_len),
				 SFA28_CRASH_PANIC_MSG_MAX);

		dev_err(sdev->dev, "Panic: %.*s\n", (int)mlen, dump.panic_msg);
	}

#if IS_ENABLED(CONFIG_DEV_COREDUMP)
	{
		void *cd = vmalloc(sizeof(dump));

		if (cd) {
			memcpy(cd, &dump, sizeof(dump));
			dev_coredumpv(sdev->dev, cd, sizeof(dump), GFP_KERNEL);
		}
	}
#endif
}

static void sfa28_crash_work_fn(struct work_struct *work)
{
	struct sfa28_dev *sdev = container_of(work, struct sfa28_dev, crash_work);

	if (READ_ONCE(sdev->closing))
		return;

	WRITE_ONCE(sdev->crashed, true);
	complete(&sdev->ready_comp);
	sfa28_rpc_abort(sdev, -EIO);
	sfa28_log_wake(sdev, true);

	mutex_lock(&sdev->crash_lock);
	if (!READ_ONCE(sdev->closing))
		sfa28_capture_crash_dump_locked(sdev);
	mutex_unlock(&sdev->crash_lock);

	if (!READ_ONCE(sdev->recovering))
		sfa28_schedule_recovery(sdev);
}

void sfa28_crash_capture_and_clear(struct sfa28_dev *sdev)
{
	mutex_lock(&sdev->crash_lock);
	if (sdev->iram_enabled && sdev->crash_buf) {
		if (sdev->crash_captured_boot != READ_ONCE(sdev->boot_count)) {
			u32 valid = sfa28_iram_rd32(sdev,
					      offsetof(struct sfa28_iram_header,
						       crash_valid));
			if (valid == SFA28_CRASH_MAGIC)
				sfa28_capture_crash_dump_locked(sdev);
		}
		memset(sdev->crash_buf, 0, sdev->crash_size);
	}
	mutex_unlock(&sdev->crash_lock);
}

void sfa28_crash_init(struct sfa28_dev *sdev)
{
	INIT_WORK(&sdev->crash_work, sfa28_crash_work_fn);
	mutex_init(&sdev->crash_lock);
}
