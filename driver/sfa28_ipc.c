// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * IRAM SPSC RPC rings, Coherent DDR defmt log stream, IPC_HOST IRQ, and crash
 * dump handling for SF19A28 M6251 firmware.
 */

#include <linux/cpumask.h>
#include <linux/devcoredump.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "sfa28_wifi.h"

static void sfa28_log_stream_release(struct kref *ref)
{
	struct sfa28_log_stream *stream =
		container_of(ref, struct sfa28_log_stream, ref);

	mutex_destroy(&stream->lock);
	kfree(stream);
}

struct sfa28_log_stream *sfa28_log_stream_get(struct sfa28_dev *sdev)
{
	struct sfa28_log_stream *stream = READ_ONCE(sdev->log_stream);

	if (!stream)
		return NULL;
	kref_get(&stream->ref);
	return stream;
}

void sfa28_log_stream_put(struct sfa28_log_stream *stream)
{
	if (stream)
		kref_put(&stream->ref, sfa28_log_stream_release);
}

static inline void sfa28_log_wake(struct sfa28_dev *sdev, bool wake_all)
{
	struct sfa28_log_stream *stream = READ_ONCE(sdev->log_stream);

	if (!stream)
		return;
	if (wake_all)
		wake_up_interruptible_all(&stream->wq);
	else
		wake_up_interruptible(&stream->wq);
}

static inline bool sfa28_log_terminal(struct sfa28_log_stream *stream)
{
	struct sfa28_dev *sdev = READ_ONCE(stream->sdev);

	if (READ_ONCE(stream->closed) || !sdev)
		return true;
	return READ_ONCE(sdev->closing) ||
	       !READ_ONCE(sdev->dsp_running) ||
	       READ_ONCE(sdev->crashed);
}

static void sfa28_abort_pending_rpcs(struct sfa28_dev *sdev, int err)
{
	unsigned long flags;
	int i;

	spin_lock_irqsave(&sdev->rpc_lock, flags);
	for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
		struct sfa28_rpc_waiter *w = &sdev->waiters[i];

		/* Only abort waiters not yet completed by a real firmware RESP. */
		if (w->state == SFA28_WAITER_PENDING) {
			w->err = err;
			w->state = SFA28_WAITER_DONE;
			complete(&w->done);
		}
	}
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);
}

static void sfa28_drain_resp_ring(struct sfa28_dev *sdev)
{
	u32 head = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, resp_head));
	u32 tail = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, resp_tail));
	u32 count = head - tail;
	u32 n;

	rmb();

	if (count > SFA28_RESP_RING_SIZE) {
		dev_err_ratelimited(sdev->dev,
				    "corrupt RESP ring counters (head=%u tail=%u)\n",
				    head, tail);
		WRITE_ONCE(sdev->crashed, true);
		sfa28_abort_pending_rpcs(sdev, -EPROTO);
		sfa28_log_wake(sdev, true);
		sfa28_schedule_recovery(sdev);
		return;
	}

	for (n = 0; n < count; n++) {
		u32 slot = tail & (SFA28_RESP_RING_SIZE - 1);
		u32 off = SFA28_IRAM_OFF_RESP_RING +
			  slot * sizeof(struct sfa28_resp_desc);
		struct sfa28_resp_desc resp;
		unsigned long flags;
		u32 seq;
		int i;

		memcpy_fromio(&resp, sdev->iram_base + off, sizeof(resp));
		rmb();
		tail++;
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, resp_tail),
			  tail);
		wmb();

		seq = le32_to_cpu(resp.seq);
		spin_lock_irqsave(&sdev->rpc_lock, flags);
		for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
			struct sfa28_rpc_waiter *w = &sdev->waiters[i];

			if (w->state == SFA28_WAITER_PENDING && w->seq == seq) {
				w->resp = resp;
				w->err = 0;
				w->state = SFA28_WAITER_DONE;
				complete(&w->done);
				break;
			}
		}
		spin_unlock_irqrestore(&sdev->rpc_lock, flags);
	}
}

static void sfa28_drain_evt_ring(struct sfa28_dev *sdev)
{
	u32 head = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, evt_head));
	u32 tail = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, evt_tail));
	u32 count = head - tail;
	u32 n;

	rmb();

	if (count > SFA28_EVT_RING_SIZE) {
		dev_err_ratelimited(sdev->dev,
				    "corrupt EVT ring counters (head=%u tail=%u)\n",
				    head, tail);
		WRITE_ONCE(sdev->crashed, true);
		sfa28_abort_pending_rpcs(sdev, -EPROTO);
		sfa28_log_wake(sdev, true);
		sfa28_schedule_recovery(sdev);
		return;
	}

	for (n = 0; n < count; n++) {
		u32 slot = tail & (SFA28_EVT_RING_SIZE - 1);
		u32 off = SFA28_IRAM_OFF_EVT_RING +
			  slot * sizeof(struct sfa28_evt_desc);
		struct sfa28_evt_desc ev;

		memcpy_fromio(&ev, sdev->iram_base + off, sizeof(ev));
		rmb();
		tail++;
		sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, evt_tail),
			  tail);
		wmb();

		dev_dbg(sdev->dev, "evt id=%u seq=%u len=%u\n",
			le16_to_cpu(ev.evt_id), le32_to_cpu(ev.seq),
			le16_to_cpu(ev.inline_len));

		switch (le16_to_cpu(ev.evt_id)) {
		case SFA28_EVT_CSA_DONE:
			if (le16_to_cpu(ev.inline_len) >=
			    sizeof(struct sfa28_csa_done_evt)) {
				const struct sfa28_csa_done_evt *csa =
					(const struct sfa28_csa_done_evt *)ev.payload;

				sfa28_mac80211_csa_done(sdev, csa->vif_mask);
			}
			break;
		default:
			break;
		}
	}
}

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
	sfa28_abort_pending_rpcs(sdev, -EIO);
	sfa28_log_wake(sdev, true);

	mutex_lock(&sdev->crash_lock);
	if (!READ_ONCE(sdev->closing))
		sfa28_capture_crash_dump_locked(sdev);
	mutex_unlock(&sdev->crash_lock);

	if (!READ_ONCE(sdev->recovering))
		sfa28_schedule_recovery(sdev);
}

void sfa28_ipc_capture_crash_and_clear_buf(struct sfa28_dev *sdev)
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

static irqreturn_t sfa28_ipc_irq_handler(int irq, void *dev_id)
{
	struct sfa28_dev *sdev = dev_id;
	u32 status;

	status = readl(sdev->wlan_base + SFA28_IPC_EMB2APP_STATUS);
	if (!status)
		return IRQ_NONE;

	/* Ack before draining shared rings so concurrent re-triggers are never lost. */
	writel(status, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);

	if (status & SFA28_E2A_BIT_READY)
		complete(&sdev->ready_comp);

	if (status & SFA28_E2A_BIT_RESP)
		sfa28_drain_resp_ring(sdev);

	if (status & SFA28_E2A_BIT_EVT)
		sfa28_drain_evt_ring(sdev);

	if (status & SFA28_E2A_BIT_LOG)
		sfa28_log_wake(sdev, false);

	if (status & SFA28_E2A_BIT_CRASH)
		schedule_work(&sdev->crash_work);

	if (status & SFA28_E2A_BIT_RX) {
		/* Mask RX doorbell until NAPI finishes draining the ring. */
		writel(SFA28_E2A_BIT_RX,
		       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
		sfa28_rx_irq_notify(sdev);
	}

	if (status & SFA28_E2A_BIT_TX_DONE) {
		/* Mask TX completion doorbell until shared NAPI drains all ACs. */
		writel(SFA28_E2A_BIT_TX_DONE,
		       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
		sfa28_tx_irq_notify(sdev);
	}

	return IRQ_HANDLED;
}

void sfa28_ipc_rx_irq_enable(struct sfa28_dev *sdev)
{
	if (!sdev->hw_enabled)
		return;
	writel(SFA28_E2A_BIT_RX,
	       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_SET);
	wmb();
}

void sfa28_ipc_rx_irq_disable(struct sfa28_dev *sdev)
{
	if (!sdev->hw_enabled)
		return;
	writel(SFA28_E2A_BIT_RX,
	       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
	writel(SFA28_E2A_BIT_RX, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);
	wmb();
}

void sfa28_ipc_trigger_rx_refill(struct sfa28_dev *sdev)
{
	if (!sdev->hw_enabled)
		return;
	wmb();
	writel(SFA28_A2E_BIT_RX_REFILL,
	       sdev->wlan_base + SFA28_IPC_APP2EMB_TRIGGER);
}

void sfa28_ipc_tx_irq_enable(struct sfa28_dev *sdev)
{
	if (!sdev->hw_enabled)
		return;
	writel(SFA28_E2A_BIT_TX_DONE,
	       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_SET);
	wmb();
}

void sfa28_ipc_tx_irq_disable(struct sfa28_dev *sdev)
{
	if (!sdev->hw_enabled)
		return;
	writel(SFA28_E2A_BIT_TX_DONE,
	       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
	writel(SFA28_E2A_BIT_TX_DONE, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);
	wmb();
}

void sfa28_ipc_data_irq_enable(struct sfa28_dev *sdev, u32 mask)
{
	if (!sdev->hw_enabled || !mask)
		return;
	writel(mask, sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_SET);
	wmb();
}

void sfa28_ipc_data_irq_disable(struct sfa28_dev *sdev, u32 mask)
{
	if (!sdev->hw_enabled || !mask)
		return;
	writel(mask, sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
	writel(mask, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);
	wmb();
}

void sfa28_ipc_trigger_tx(struct sfa28_dev *sdev)
{
	if (!sdev->hw_enabled)
		return;
	wmb();
	writel(SFA28_A2E_BIT_TX,
	       sdev->wlan_base + SFA28_IPC_APP2EMB_TRIGGER);
}

int sfa28_ipc_init(struct sfa28_dev *sdev)
{
	u32 sig;
	int i, ret;

	init_completion(&sdev->ready_comp);
	spin_lock_init(&sdev->cmd_lock);
	spin_lock_init(&sdev->rpc_lock);
	atomic_set(&sdev->next_seq, 0);
	for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
		sdev->waiters[i].state = SFA28_WAITER_FREE;
		init_completion(&sdev->waiters[i].done);
	}
	sdev->log_stream = kzalloc(sizeof(*sdev->log_stream), GFP_KERNEL);
	if (!sdev->log_stream)
		return -ENOMEM;
	kref_init(&sdev->log_stream->ref);
	mutex_init(&sdev->log_stream->lock);
	init_waitqueue_head(&sdev->log_stream->wq);
	sdev->log_stream->sdev = sdev;
	sdev->log_stream->closed = false;

	INIT_WORK(&sdev->crash_work, sfa28_crash_work_fn);
	INIT_LIST_HEAD(&sdev->dma_quarantine);
	mutex_init(&sdev->crash_lock);
	WRITE_ONCE(sdev->closing, false);
	WRITE_ONCE(sdev->removing, false);
	WRITE_ONCE(sdev->crashed, false);
	WRITE_ONCE(sdev->recovering, false);
	WRITE_ONCE(sdev->boot_count, 1);
	sdev->crash_captured_boot = 0;
	sdev->last_crash_boot = 0;
	smp_store_release(&sdev->has_crash_dump, false);

	ret = dma_set_mask_and_coherent(sdev->dev, DMA_BIT_MASK(29));
	if (ret) {
		dev_err(sdev->dev, "failed to set 29-bit DMA mask: %d\n", ret);
		goto err_free_stream;
	}

	sdev->log_size = SFA28_DEFAULT_LOG_BUF_SIZE;
	sdev->log_buf = dma_alloc_coherent(sdev->dev, sdev->log_size,
					   &sdev->log_dma, GFP_KERNEL);
	if (!sdev->log_buf) {
		ret = -ENOMEM;
		goto err_free_stream;
	}

	sdev->crash_size = SFA28_DEFAULT_CRASH_BUF_SIZE;
	sdev->crash_buf = dma_alloc_coherent(sdev->dev, sdev->crash_size,
					     &sdev->crash_dma, GFP_KERNEL);
	if (!sdev->crash_buf) {
		ret = -ENOMEM;
		goto err_free_log;
	}

	if ((u64)sdev->log_dma > 0x1FFFFFFFULL ||
	    (u64)sdev->crash_dma > 0x1FFFFFFFULL) {
		dev_err(sdev->dev, "coherent DMA exceeds 29-bit KSEG1 window\n");
		ret = -ENOMEM;
		goto err_free_crash;
	}

	memset(sdev->log_buf, 0, sdev->log_size);
	memset(sdev->crash_buf, 0, sdev->crash_size);

	/* Verify IPC v11 hardware signature ("IPC2") before touching doorbells. */
	sig = readl(sdev->wlan_base + SFA28_IPC_APP_SIGNATURE);
	if (sig != SFA28_IPC_SIGNATURE_VAL) {
		dev_err(sdev->dev, "unexpected IPC_APP signature 0x%08x\n", sig);
		ret = -ENODEV;
		goto err_free_crash;
	}

	/* Clear and initialize unified IRAM layout before releasing M6251. */
	memset_io(sdev->iram_base, 0, sizeof(struct sfa28_iram_layout));
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, magic),
		  SFA28_ABI_MAGIC);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, abi_version),
		  SFA28_ABI_VERSION);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, host_band),
		  sdev->cfg->band);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, log_dma_addr),
		  (u32)sdev->log_dma);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, log_size),
		  sdev->log_size);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, crash_dma_addr),
		  (u32)sdev->crash_dma);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, crash_size),
		  sdev->crash_size);
	wmb();

	/* Mask & ack stale EMB2APP doorbells, install IRQ, then unmask. */
	writel(0xFFFFFFFFU, sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
	writel(0xFFFFFFFFU, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);

	ret = request_irq(sdev->ipc_irq, sfa28_ipc_irq_handler,
			  IRQF_TRIGGER_HIGH, dev_name(sdev->dev), sdev);
	if (ret) {
		dev_err(sdev->dev, "request_irq(%d) failed: %d\n",
			sdev->ipc_irq, ret);
		goto err_free_crash;
	}
	sdev->irq_requested = true;

#ifdef CONFIG_SMP
	/*
	 * Place WiFi IPC/NAPI interrupts on Core 1 (CPU 2 for LB, CPU 3 for HB)
	 * so Ethernet GMAC on Core 0 (CPU 0) does not contend with WiFi softirq
	 * processing during bridged/routed forwarding.
	 */
	{
		unsigned int target_cpu =
			(sdev->cfg->band == SFA28_BAND_HB) ? 3U : 2U;

		if (target_cpu < nr_cpu_ids && cpu_online(target_cpu))
			irq_set_affinity(sdev->ipc_irq, cpumask_of(target_cpu));
	}
#endif

	/* Keep RX & TX data-plane doorbells masked until mac80211 start() enables NAPI. */
	writel(SFA28_E2A_MASK_ALL & ~(SFA28_E2A_BIT_RX | SFA28_E2A_BIT_TX_DONE),
	       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_SET);
	wmb();
	return 0;

err_free_crash:
	dma_free_coherent(sdev->dev, sdev->crash_size, sdev->crash_buf,
			  sdev->crash_dma);
	sdev->crash_buf = NULL;
err_free_log:
	dma_free_coherent(sdev->dev, sdev->log_size, sdev->log_buf,
			  sdev->log_dma);
	sdev->log_buf = NULL;
err_free_stream:
	sfa28_log_stream_put(sdev->log_stream);
	sdev->log_stream = NULL;
	return ret;
}

void sfa28_ipc_reset_for_recovery(struct sfa28_dev *sdev)
{
	struct sfa28_log_stream *stream = sdev->log_stream;
	unsigned long flags;
	u32 prev_boots;
	int i;

	/*
	 * Serialize log_buf/IRAM reset with defmt readers, crash dump capture,
	 * pending RPC waiters, and CMD ring publishers. Advance boot_count
	 * BEFORE clearing `crashed` or starting M6251 so stale pre-reset RPC
	 * waiters cannot publish into the new IRAM or fault the new boot.
	 */
	if (stream)
		mutex_lock(&stream->lock);
	mutex_lock(&sdev->crash_lock);

	spin_lock_irqsave(&sdev->rpc_lock, flags);
	for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
		struct sfa28_rpc_waiter *w = &sdev->waiters[i];

		if (w->state == SFA28_WAITER_PENDING) {
			w->err = -EIO;
			w->state = SFA28_WAITER_DONE;
			complete(&w->done);
		}
	}
	WRITE_ONCE(sdev->boot_count, READ_ONCE(sdev->boot_count) + 1U);
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);

	reinit_completion(&sdev->ready_comp);

	spin_lock_irqsave(&sdev->cmd_lock, flags);
	prev_boots = sfa28_iram_rd32(sdev,
			       offsetof(struct sfa28_iram_header, fw_boot_count));
	if (sdev->log_buf)
		memset(sdev->log_buf, 0, sdev->log_size);

	memset_io(sdev->iram_base, 0, sizeof(struct sfa28_iram_layout));
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, magic),
		  SFA28_ABI_MAGIC);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, abi_version),
		  SFA28_ABI_VERSION);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, host_band),
		  sdev->cfg->band);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, fw_boot_count),
		  prev_boots);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, log_dma_addr),
		  (u32)sdev->log_dma);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, log_size),
		  sdev->log_size);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, crash_dma_addr),
		  (u32)sdev->crash_dma);
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, crash_size),
		  sdev->crash_size);
	wmb();

	WRITE_ONCE(sdev->crashed, false);

	/* Clear stale doorbells and unmask control-plane IPC IRQs before M6251 start. */
	writel(0xFFFFFFFFU, sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
	writel(0xFFFFFFFFU, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);
	writel(SFA28_E2A_MASK_ALL & ~(SFA28_E2A_BIT_RX | SFA28_E2A_BIT_TX_DONE),
	       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_SET);
	wmb();
	spin_unlock_irqrestore(&sdev->cmd_lock, flags);

	mutex_unlock(&sdev->crash_lock);
	if (stream)
		mutex_unlock(&stream->lock);
}

void sfa28_ipc_detach_log_stream(struct sfa28_dev *sdev)
{
	struct sfa28_log_stream *stream = sdev->log_stream;

	if (!stream)
		return;

	mutex_lock(&stream->lock);
	WRITE_ONCE(stream->closed, true);
	WRITE_ONCE(stream->sdev, NULL);
	mutex_unlock(&stream->lock);
	wake_up_interruptible_all(&stream->wq);
}

void sfa28_ipc_fini(struct sfa28_dev *sdev)
{
	if (sdev->hw_enabled) {
		writel(0xFFFFFFFFU,
		       sdev->wlan_base + SFA28_IPC_EMB2APP_UNMASK_CLEAR);
		writel(0xFFFFFFFFU, sdev->wlan_base + SFA28_IPC_EMB2APP_ACK);
	}

	if (sdev->irq_requested) {
		free_irq(sdev->ipc_irq, sdev);
		sdev->irq_requested = false;
	}

	cancel_work_sync(&sdev->crash_work);
	sfa28_abort_pending_rpcs(sdev, -ESHUTDOWN);
	sfa28_ipc_detach_log_stream(sdev);

	if (sdev->crash_buf) {
		dma_free_coherent(sdev->dev, sdev->crash_size, sdev->crash_buf,
				  sdev->crash_dma);
		sdev->crash_buf = NULL;
	}
	if (sdev->log_buf) {
		dma_free_coherent(sdev->dev, sdev->log_size, sdev->log_buf,
				  sdev->log_dma);
		sdev->log_buf = NULL;
	}

	if (sdev->log_stream) {
		sfa28_log_stream_put(sdev->log_stream);
		sdev->log_stream = NULL;
	}
}

int sfa28_ipc_wait_ready(struct sfa28_dev *sdev, unsigned int timeout_ms)
{
	unsigned long rem;
	u32 fw_state, fw_abi, fw_band, fw_feat, crash_reason;

	rem = wait_for_completion_timeout(&sdev->ready_comp,
					  msecs_to_jiffies(timeout_ms));
	rmb();
	fw_state = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, fw_state));

	if (fw_state != SFA28_FW_STATE_READY) {
		crash_reason = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header,
							crash_reason));
		dev_err(sdev->dev,
			"firmware boot failed (rem=%lu fw_state=%u crash_reason=%u crash_valid=0x%08x)\n",
			rem, fw_state, crash_reason,
			sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header,
						 crash_valid)));
		if (fw_state == SFA28_FW_STATE_CRASHED)
			return crash_reason == SFA28_CRASH_REASON_ABI_MISMATCH ?
			       -EPROTO : -EIO;
		return -ETIMEDOUT;
	}

	fw_abi = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header,
					  fw_abi_version));
	fw_band = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, fw_band));
	fw_feat = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header,
					   fw_features));

	if (fw_abi != SFA28_ABI_VERSION) {
		dev_err(sdev->dev, "ABI mismatch: fw=0x%08x host=0x%08x\n",
			fw_abi, SFA28_ABI_VERSION);
		return -EPROTO;
	}
	if (fw_band != sdev->cfg->band) {
		dev_err(sdev->dev, "band mismatch: fw=%u host=%u\n",
			fw_band, sdev->cfg->band);
		return -EPROTO;
	}

	dev_info(sdev->dev,
		 "firmware %s READY: abi=0x%08x features=0x%x\n",
		 sdev->cfg->name, fw_abi, fw_feat);
	dev_dbg(sdev->dev, "log_dma=%pad crash_dma=%pad\n",
		&sdev->log_dma, &sdev->crash_dma);
	return 0;
}

struct sfa28_dma_quarantine_entry {
	struct list_head list;
	void *buf;
	dma_addr_t dma;
	size_t size;
	enum dma_data_direction dir;
};

void sfa28_dma_quarantine(struct sfa28_dev *sdev, void *buf,
			  dma_addr_t dma, size_t size,
			  enum dma_data_direction dir)
{
	struct sfa28_dma_quarantine_entry *entry;
	unsigned long flags;

	entry = kmalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry) {
		/*
		 * Better to leak the mapping than unmap/free memory while M6251
		 * or Host DMA may still have an in-flight write targeting it.
		 */
		dev_err(sdev->dev,
			"quarantine alloc failed; retaining DMA mapping %pad (%zu B)\n",
			&dma, size);
		return;
	}

	entry->buf = buf;
	entry->dma = dma;
	entry->size = size;
	entry->dir = dir;

	spin_lock_irqsave(&sdev->rpc_lock, flags);
	list_add_tail(&entry->list, &sdev->dma_quarantine);
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);

	dev_warn(sdev->dev,
		 "quarantined DMA buffer %pad (%zu B) until DSP/WLAN reset\n",
		 &dma, size);
}

void sfa28_dma_release_quarantine(struct sfa28_dev *sdev)
{
	struct sfa28_dma_quarantine_entry *entry, *tmp;
	LIST_HEAD(pending);
	unsigned long flags;

	spin_lock_irqsave(&sdev->rpc_lock, flags);
	list_splice_init(&sdev->dma_quarantine, &pending);
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);

	list_for_each_entry_safe(entry, tmp, &pending, list) {
		list_del(&entry->list);
		dma_unmap_single(sdev->dev, entry->dma, entry->size, entry->dir);
		kfree(entry->buf);
		kfree(entry);
	}
}

int sfa28_rpc_call_dma(struct sfa28_dev *sdev, u16 opcode, u16 cmd_flags,
		       u32 dma_addr, u32 dma_len,
		       const void *req_payload, u16 req_len,
		       struct sfa28_resp_desc *resp_out,
		       unsigned int timeout_ms, bool *ownership_returned)
{
	struct sfa28_rpc_waiter *waiter = NULL;
	struct sfa28_cmd_desc cmd;
	bool has_dma = !!(cmd_flags &
			  (SFA28_CMD_FLAG_HAS_DMA_IN | SFA28_CMD_FLAG_HAS_DMA_OUT));
	unsigned long flags;
	u32 seq, boot_gen, head, tail, slot, off;
	bool sched_recovery = false;
	long rem;
	int i, ret;

	if (ownership_returned)
		*ownership_returned = true;

	if (req_len > SFA28_CMD_INLINE_MAX)
		return -EMSGSIZE;

	seq = (u32)atomic_inc_return(&sdev->next_seq);
	if (seq == 0)
		seq = (u32)atomic_inc_return(&sdev->next_seq);

	/* Allocate waiter and verify lifecycle atomically under rpc_lock. */
	spin_lock_irqsave(&sdev->rpc_lock, flags);
	if (READ_ONCE(sdev->closing) || !READ_ONCE(sdev->dsp_running) ||
	    READ_ONCE(sdev->crashed)) {
		spin_unlock_irqrestore(&sdev->rpc_lock, flags);
		return -EIO;
	}
	boot_gen = READ_ONCE(sdev->boot_count);
	for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
		if (sdev->waiters[i].state == SFA28_WAITER_FREE) {
			waiter = &sdev->waiters[i];
			waiter->state = SFA28_WAITER_PENDING;
			waiter->seq = seq;
			waiter->err = 0;
			reinit_completion(&waiter->done);
			break;
		}
	}
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);

	if (!waiter)
		return -EBUSY;

	memset(&cmd, 0, sizeof(cmd));
	cmd.seq = cpu_to_le32(seq);
	cmd.opcode = cpu_to_le16(opcode);
	cmd.flags = cpu_to_le16(cmd_flags);
	cmd.dma_addr = cpu_to_le32(dma_addr);
	cmd.dma_len = cpu_to_le32(dma_len);
	cmd.inline_len = cpu_to_le16(req_len);
	if (req_payload && req_len > 0)
		memcpy(cmd.payload, req_payload, req_len);

	spin_lock_irqsave(&sdev->cmd_lock, flags);
	if (READ_ONCE(sdev->boot_count) != boot_gen ||
	    READ_ONCE(sdev->closing) || !READ_ONCE(sdev->dsp_running) ||
	    READ_ONCE(sdev->crashed)) {
		spin_unlock_irqrestore(&sdev->cmd_lock, flags);
		ret = -EIO;
		goto out_release_waiter;
	}
	head = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, cmd_head));
	tail = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, cmd_tail));
	if ((u32)(head - tail) >= SFA28_CMD_RING_SIZE) {
		spin_unlock_irqrestore(&sdev->cmd_lock, flags);
		ret = -EBUSY;
		goto out_release_waiter;
	}

	slot = head & (SFA28_CMD_RING_SIZE - 1);
	off = SFA28_IRAM_OFF_CMD_RING + slot * sizeof(struct sfa28_cmd_desc);
	memcpy_toio(sdev->iram_base + off, &cmd, sizeof(cmd));
	wmb();
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, cmd_head), head + 1);
	wmb();
	writel(SFA28_A2E_BIT_CMD, sdev->wlan_base + SFA28_IPC_APP2EMB_TRIGGER);
	spin_unlock_irqrestore(&sdev->cmd_lock, flags);

	/*
	 * Once a command is published in the CMD ring, wait uninterruptibly
	 * (bounded by timeout_ms) so signals cannot abort ownership-changing
	 * RPCs (DMA buffers, RX ring enable/disable, channel/RF state) while
	 * M6251 or Host DMA is still executing them.
	 */
	rem = (long)wait_for_completion_timeout(&waiter->done,
						msecs_to_jiffies(timeout_ms));

	spin_lock_irqsave(&sdev->rpc_lock, flags);
	if (waiter->state == SFA28_WAITER_DONE) {
		ret = waiter->err;
		if (ret == 0 && resp_out)
			*resp_out = waiter->resp;
	} else if (rem == 0) {
		ret = -ETIMEDOUT;
	} else if (rem < 0) {
		ret = (int)rem;
	} else {
		ret = -EIO;
	}
	waiter->state = SFA28_WAITER_FREE;
	if (has_dma && ret != 0) {
		/* Firmware did not acknowledge return of the DMA buffer. */
		if (ownership_returned)
			*ownership_returned = false;
		if (READ_ONCE(sdev->boot_count) == boot_gen) {
			WRITE_ONCE(sdev->crashed, true);
			sched_recovery = true;
		}
	}
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);
	if (sched_recovery)
		sfa28_schedule_recovery(sdev);
	return ret;

out_release_waiter:
	spin_lock_irqsave(&sdev->rpc_lock, flags);
	waiter->state = SFA28_WAITER_FREE;
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);
	return ret;
}

int sfa28_rpc_call(struct sfa28_dev *sdev, u16 opcode,
		   const void *req_payload, u16 req_len,
		   struct sfa28_resp_desc *resp_out, unsigned int timeout_ms)
{
	return sfa28_rpc_call_dma(sdev, opcode, 0, 0, 0, req_payload, req_len,
				  resp_out, timeout_ms, NULL);
}

u32 sfa28_log_avail(struct sfa28_dev *sdev)
{
	u32 head, tail, used;

	if (!sdev->log_buf || !sdev->iram_enabled || READ_ONCE(sdev->closing))
		return 0;

	head = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, log_head));
	tail = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, log_tail));
	used = head - tail;
	if (used > sdev->log_size)
		used = sdev->log_size;
	return used;
}

static u32 sfa28_stream_avail_unlocked(struct sfa28_log_stream *stream)
{
	struct sfa28_dev *sdev = READ_ONCE(stream->sdev);

	if (READ_ONCE(stream->closed) || !sdev)
		return 0;
	return sfa28_log_avail(sdev);
}

ssize_t sfa28_log_read(struct sfa28_log_stream *stream, char __user *ubuf,
		       size_t count, bool nonblock)
{
	struct sfa28_dev *sdev;
	u32 head, tail, avail, first_off, first_len, second_len;
	int ret;

	if (count == 0)
		return 0;

	if (nonblock) {
		if (!mutex_trylock(&stream->lock))
			return -EAGAIN;
	} else {
		ret = mutex_lock_interruptible(&stream->lock);
		if (ret)
			return ret;
	}

	while (sfa28_stream_avail_unlocked(stream) == 0) {
		bool terminal = sfa28_log_terminal(stream);

		mutex_unlock(&stream->lock);
		if (terminal)
			return 0;
		if (nonblock)
			return -EAGAIN;

		ret = wait_event_interruptible(stream->wq,
					       sfa28_stream_avail_unlocked(stream) > 0 ||
					       sfa28_log_terminal(stream));
		if (ret)
			return ret;

		ret = mutex_lock_interruptible(&stream->lock);
		if (ret)
			return ret;
	}

	sdev = READ_ONCE(stream->sdev);
	if (READ_ONCE(stream->closed) || !sdev || !sdev->log_buf) {
		mutex_unlock(&stream->lock);
		return 0;
	}

	head = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, log_head));
	tail = sfa28_iram_rd32(sdev, offsetof(struct sfa28_iram_header, log_tail));
	rmb();

	avail = head - tail;
	if (avail > sdev->log_size) {
		/* Peer counter corruption or overrun recovery: resync to head. */
		avail = sdev->log_size;
		tail = head - sdev->log_size;
	}
	if (avail > count)
		avail = count;

	first_off = tail & (sdev->log_size - 1);
	first_len = min_t(u32, avail, sdev->log_size - first_off);
	second_len = avail - first_len;

	if (copy_to_user(ubuf, (const u8 *)sdev->log_buf + first_off, first_len)) {
		mutex_unlock(&stream->lock);
		return -EFAULT;
	}
	if (second_len > 0 &&
	    copy_to_user(ubuf + first_len, sdev->log_buf, second_len)) {
		mutex_unlock(&stream->lock);
		return -EFAULT;
	}

	tail += avail;
	wmb();
	sfa28_iram_wr32(sdev, offsetof(struct sfa28_iram_header, log_tail), tail);
	wmb();

	mutex_unlock(&stream->lock);
	return (ssize_t)avail;
}

__poll_t sfa28_log_poll(struct sfa28_log_stream *stream, struct file *file,
			struct poll_table_struct *wait)
{
	struct sfa28_dev *sdev;
	__poll_t mask = 0;
	u32 avail = 0;
	bool crashed = false;

	poll_wait(file, &stream->wq, wait);

	mutex_lock(&stream->lock);
	sdev = READ_ONCE(stream->sdev);
	if (!READ_ONCE(stream->closed) && sdev) {
		avail = sfa28_log_avail(sdev);
		crashed = READ_ONCE(sdev->crashed);
	}
	if (avail > 0)
		mask |= EPOLLIN | EPOLLRDNORM;
	if (sfa28_log_terminal(stream)) {
		mask |= EPOLLHUP;
		if (crashed && avail == 0)
			mask |= EPOLLERR;
	}
	mutex_unlock(&stream->lock);
	return mask;
}
