// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Firmware RPC submission, response validation and DMA ownership.
 */

#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/slab.h>

#include "sfa28_wifi.h"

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

void sfa28_rpc_init(struct sfa28_dev *sdev)
{
	int i;

	spin_lock_init(&sdev->cmd_lock);
	spin_lock_init(&sdev->rpc_lock);
	atomic_set(&sdev->next_seq, 0);
	for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
		sdev->waiters[i].state = SFA28_WAITER_FREE;
		init_completion(&sdev->waiters[i].done);
	}
}

static void sfa28_rpc_abort_locked(struct sfa28_dev *sdev, int err)
{
	int i;

	lockdep_assert_held(&sdev->rpc_lock);
	for (i = 0; i < SFA28_RPC_MAX_WAITERS; i++) {
		struct sfa28_rpc_waiter *w = &sdev->waiters[i];

		/* Only abort waiters not yet completed by a real firmware RESP. */
		if (w->state == SFA28_WAITER_PENDING) {
			w->err = err;
			w->state = SFA28_WAITER_DONE;
			complete(&w->done);
		}
	}
}

void sfa28_rpc_abort(struct sfa28_dev *sdev, int err)
{
	unsigned long flags;

	spin_lock_irqsave(&sdev->rpc_lock, flags);
	sfa28_rpc_abort_locked(sdev, err);
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);
}

void sfa28_rpc_reset(struct sfa28_dev *sdev)
{
	unsigned long flags;

	/* Retire waiters and advance their boot generation atomically. */
	spin_lock_irqsave(&sdev->rpc_lock, flags);
	sfa28_rpc_abort_locked(sdev, -EIO);
	WRITE_ONCE(sdev->boot_count, READ_ONCE(sdev->boot_count) + 1U);
	spin_unlock_irqrestore(&sdev->rpc_lock, flags);
}

int sfa28_rpc_drain_responses(struct sfa28_dev *sdev)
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
		return -EPROTO;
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

	return 0;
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

static int sfa28_fw_status_to_errno(s16 st)
{
	switch (st) {
	case 0:
		return 0;
	case -2:
		return -ENOENT;
	case -5:
		return -EIO;
	case -16:
		return -EBUSY;
	case -17:
		return -EEXIST;
	case -22:
		return -EINVAL;
	case -28:
		return -ENOSPC;
	case -71:
		return -EPROTO;
	case -95:
		return -EOPNOTSUPP;
	case -110:
		return -ETIMEDOUT;
	default:
		return -EIO;
	}
}

static int sfa28_rpc_decode(const struct sfa28_resp_desc *resp,
			    void *out, size_t out_len)
{
	s16 st;

	st = (s16)le16_to_cpu(resp->status);
	if (st)
		return sfa28_fw_status_to_errno(st);

	if (out && out_len > 0) {
		if (le16_to_cpu(resp->inline_len) < out_len)
			return -EIO;
		memcpy(out, resp->payload, out_len);
	}
	return 0;
}

/*
 * Executes an inline RPC and validates firmware status plus optional inline
 * response length. When @out is non-NULL and @out_len > 0, copies the inline
 * response payload into @out (or returns -EIO if truncated).
 */
int sfa28_rpc_exec(struct sfa28_dev *sdev, u16 opcode,
		   const void *req, size_t req_len,
		   void *out, size_t out_len)
{
	struct sfa28_resp_desc resp;
	int ret;

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call(sdev, opcode, req, req_len, &resp,
			     SFA28_RPC_TIMEOUT_MS);
	if (ret)
		return ret;

	return sfa28_rpc_decode(&resp, out, out_len);
}

/*
 * Copies @data into a DMA-able buffer within M6251's 29-bit Host DMA window,
 * executes a `HAS_DMA_IN` RPC, and quarantines the buffer (triggering recovery
 * on latched Host DMA fault `-EIO`) if firmware failed to return ownership.
 */
int sfa28_rpc_dma_in(struct sfa28_dev *sdev, u16 opcode,
		     const void *req, size_t req_len,
		     const void *data, size_t data_len,
		     void *out, size_t out_len)
{
	struct sfa28_resp_desc resp;
	bool ownership_returned = false;
	void *buf;
	dma_addr_t dma;
	int ret;

	buf = kmemdup(data, data_len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	dma = dma_map_single(sdev->dev, buf, data_len, DMA_TO_DEVICE);
	if (dma_mapping_error(sdev->dev, dma) ||
	    (u64)dma + data_len - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, dma))
			dma_unmap_single(sdev->dev, dma, data_len,
					 DMA_TO_DEVICE);
		kfree(buf);
		return -ENOMEM;
	}

	memset(&resp, 0, sizeof(resp));
	ret = sfa28_rpc_call_dma(sdev, opcode, SFA28_CMD_FLAG_HAS_DMA_IN,
				 (u32)dma, (u32)data_len, req, req_len, &resp,
				 SFA28_RPC_TIMEOUT_MS, &ownership_returned);

	/*
	 * Quarantine the source DMA buffer if firmware failed to confirm return
	 * or reported a latched Host DMA fault (-EIO), since AXI transactions
	 * are only guaranteed quiesced after WLAN reset.
	 */
	if (!ownership_returned ||
	    (ret == 0 && (s16)le16_to_cpu(resp.status) == -EIO)) {
		sfa28_dma_quarantine(sdev, buf, dma, data_len, DMA_TO_DEVICE);
		if (ret == 0) {
			WRITE_ONCE(sdev->crashed, true);
			sfa28_schedule_recovery(sdev);
		}
	} else {
		dma_unmap_single(sdev->dev, dma, data_len, DMA_TO_DEVICE);
		kfree(buf);
	}

	if (ret)
		return ret;

	return sfa28_rpc_decode(&resp, out, out_len);
}


/* Tables accessed by the M6251 CPU must occupy whole cache lines. Unlike
 * Host DMA transfers, a firmware status error still returns ownership.
 */
int sfa28_rpc_aligned(struct sfa28_dev *sdev, u16 opcode,
		      const void *req, size_t req_len,
		      const void *in, void *out, size_t len)
{
	enum dma_data_direction dir = in ? DMA_TO_DEVICE : DMA_FROM_DEVICE;
	u16 flags = in ? SFA28_CMD_FLAG_HAS_DMA_IN : SFA28_CMD_FLAG_HAS_DMA_OUT;
	struct sfa28_resp_desc resp = {};
	bool owner_back;
	void *raw, *data;
	dma_addr_t dma;
	int ret;

	raw = kmalloc(len + 64U, GFP_KERNEL | (in ? 0 : __GFP_ZERO));
	if (!raw)
		return -ENOMEM;
	data = PTR_ALIGN(raw, 64U);
	if (in)
		memcpy(data, in, len);

	dma = dma_map_single(sdev->dev, data, len, dir);
	if (dma_mapping_error(sdev->dev, dma) ||
	    (dma & 63U) || (u64)dma + len - 1 > 0x1FFFFFFFULL) {
		if (!dma_mapping_error(sdev->dev, dma))
			dma_unmap_single(sdev->dev, dma, len, dir);
		kfree(raw);
		return -ENOMEM;
	}

	ret = sfa28_rpc_call_dma(sdev, opcode, flags, (u32)dma, (u32)len,
				 req, req_len, &resp, SFA28_RPC_TIMEOUT_MS, &owner_back);
	if (!owner_back) {
		sfa28_dma_quarantine(sdev, raw, dma, len, dir);
		return ret ? ret : -EIO;
	}

	dma_unmap_single(sdev->dev, dma, len, dir);
	if (!ret)
		ret = sfa28_fw_status_to_errno((s16)le16_to_cpu(resp.status));
	if (!ret && !in && le32_to_cpu(resp.dma_len) < len)
		ret = -EIO;
	if (!ret && out)
		memcpy(out, data, len);
	kfree(raw);
	return ret;
}
