// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Firmware defmt stream lifetime and debugfs read/poll operations.
 */

#include <linux/io.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "sfa28_wifi.h"

int sfa28_log_stream_init(struct sfa28_dev *sdev)
{
	sdev->log_stream = kzalloc(sizeof(*sdev->log_stream), GFP_KERNEL);
	if (!sdev->log_stream)
		return -ENOMEM;
	kref_init(&sdev->log_stream->ref);
	mutex_init(&sdev->log_stream->lock);
	init_waitqueue_head(&sdev->log_stream->wq);
	sdev->log_stream->sdev = sdev;
	sdev->log_stream->closed = false;
	return 0;
}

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

void sfa28_log_wake(struct sfa28_dev *sdev, bool wake_all)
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

void sfa28_log_stream_detach(struct sfa28_dev *sdev)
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

static u32 sfa28_log_avail(struct sfa28_dev *sdev)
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
