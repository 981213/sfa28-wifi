// SPDX-License-Identifier: GPL-2.0-only
/*
 * Compact ownership-bit IRAM RX ring, page_pool DMA buffer management,
 * 64-byte-aligned DDR headroom RxDoneDesc parsing, and NAPI poll loop
 * for Siflower SF19A28.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <net/mac80211.h>
#include <net/page_pool/helpers.h>

#include "sfa28_wifi.h"

#define SFA28_RX_BA_TIMEOUT_MS	100U

static inline u32 iram_rd32(struct sfa28_dev *sdev, u32 off)
{
	return readl(sdev->iram_base + off);
}

static inline void iram_wr32(struct sfa28_dev *sdev, u32 off, u32 val)
{
	writel(val, sdev->iram_base + off);
}

static inline u32 rx_ring_slot_off(u32 idx)
{
	u32 slot = idx & (SFA28_RX_RING_SIZE - 1);

	return SFA28_IRAM_OFF_RX_RING +
	       slot * sizeof(struct sfa28_rx_ring_desc);
}

/*
 * Allocate a 64-byte-aligned page from page_pool and hand slot `rx->refill_idx`
 * to firmware by publishing `dma_addr` followed by `OWN_FW | payload_cap`.
 */
static int sfa28_rx_post_one(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 idx = rx->refill_idx;
	u32 slot_idx = idx & (SFA28_RX_RING_SIZE - 1);
	struct sfa28_rx_slot *slot = &rx->slots[slot_idx];
	struct page *page;
	dma_addr_t dma;
	u32 off;

	if (WARN_ON(slot->page != NULL))
		return -EBUSY;

	page = page_pool_dev_alloc_pages(rx->pool);
	if (!page) {
		rx->host_rx_drops_alloc++;
		return -ENOMEM;
	}

	dma = page_pool_get_dma_addr(page);
	if (WARN_ON((dma & 63U) != 0) ||
	    (u64)dma + rx->alloc_size - 1 > 0x1FFFFFFFULL) {
		page_pool_put_full_page(rx->pool, page, false);
		rx->host_rx_drops_alloc++;
		return -ENOMEM;
	}

	slot->page = page;
	slot->dma = dma;

	off = rx_ring_slot_off(idx);
	iram_wr32(sdev, off + offsetof(struct sfa28_rx_ring_desc, dma_addr),
		  (u32)dma);
	wmb();
	iram_wr32(sdev, off + offsetof(struct sfa28_rx_ring_desc, len_flags),
		  SFA28_RX_RING_OWN_FW | rx->payload_cap);

	rx->refill_idx = idx + 1;
	return 0;
}

static u32 sfa28_rx_refill_ring(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 posted = 0;

	while ((u32)(rx->refill_idx - rx->reap_idx) < SFA28_RX_RING_SIZE) {
		if (sfa28_rx_post_one(sdev) != 0)
			break;
		posted++;
	}

	if (posted > 0) {
		wmb();
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_prod),
			  rx->refill_idx);
		wmb();
	}
	return posted;
}

static void sfa28_rx_ring_clear_all(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 i;

	if (sdev->iram_enabled) {
		for (i = 0; i < SFA28_RX_RING_SIZE; i++) {
			u32 off = rx_ring_slot_off(i);

			iram_wr32(sdev,
				  off + offsetof(struct sfa28_rx_ring_desc, len_flags),
				  0);
			iram_wr32(sdev,
				  off + offsetof(struct sfa28_rx_ring_desc, dma_addr),
				  0);
		}
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_prod), 0);
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_cons), 0);
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_reap), 0);
		wmb();
	}

	for (i = 0; i < SFA28_RX_RING_SIZE; i++) {
		struct sfa28_rx_slot *slot = &rx->slots[i];

		if (slot->page) {
			page_pool_put_full_page(rx->pool, slot->page, false);
			slot->page = NULL;
			slot->dma = 0;
		}
	}

	if (rx->frag_skb) {
		dev_kfree_skb_any(rx->frag_skb);
		rx->frag_skb = NULL;
	}
	rx->frag_sta_idx = SFA28_STA_IDX_NONE;
	rx->frag_rx_flags = 0;
	rx->frag_drop = false;

	rx->reap_idx = 0;
	rx->refill_idx = 0;
}

static void sfa28_fill_rx_status(struct sfa28_dev *sdev,
				 struct ieee80211_rx_status *st,
				 const struct sfa28_rx_done_desc *d)
{
	u16 flags = le16_to_cpu(d->rx_flags);
	u16 freq = le16_to_cpu(d->center_freq);
	bool is_5g = !!(flags & SFA28_RX_FLAG_BAND_5G);
	s8 r0 = d->rssi_ant0;
	s8 r1 = d->rssi_ant1;

	memset(st, 0, sizeof(*st));
	st->mactime = ((u64)le32_to_cpu(d->tsf_hi) << 32) |
		      le32_to_cpu(d->tsf_lo);
	st->flag |= RX_FLAG_MACTIME_END;
	st->band = is_5g ? NL80211_BAND_5GHZ : NL80211_BAND_2GHZ;
	st->freq = freq ? freq : sdev->cur_prim20;

	st->chains = BIT(0) | BIT(1);
	st->chain_signal[0] = r0;
	st->chain_signal[1] = r1;
	st->signal = max(r0, r1);

	if (flags & SFA28_RX_FLAG_FCS_ERR)
		st->flag |= RX_FLAG_FAILED_FCS_CRC;
	if (flags & SFA28_RX_FLAG_PHY_ERR)
		st->flag |= RX_FLAG_FAILED_PLCP_CRC;
	if (flags & SFA28_RX_FLAG_DECRYPTED) {
		/*
		 * MAC HW v10 strips the 8-byte CCMP MIC (along with 4-byte FCS).
		 * For decapped 802.3 frames firmware also validates the 48-bit
		 * CCMP PN and strips the 8-byte IV; raw 802.11 frames preserve
		 * the IV for mac80211 software PN validation and stripping.
		 */
		st->flag |= RX_FLAG_DECRYPTED | RX_FLAG_MIC_STRIPPED;
		if (flags & SFA28_RX_FLAG_DECAP_8023)
			st->flag |= RX_FLAG_IV_STRIPPED | RX_FLAG_PN_VALIDATED;
		sdev->rx.host_rx_decrypted++;
	}
	if (flags & SFA28_RX_FLAG_DECAP_8023) {
		st->flag |= RX_FLAG_8023 | RX_FLAG_DUP_VALIDATED;
		sdev->rx.host_rx_decap_8023++;
	}
	if (flags & SFA28_RX_FLAG_AMPDU) {
		st->flag |= RX_FLAG_AMPDU_DETAILS;
		st->ampdu_reference = le16_to_cpu(d->ampdu_ref);
	}

	switch (d->bw) {
	case SFA28_BW_40:
		st->bw = RATE_INFO_BW_40;
		break;
	case SFA28_BW_80:
		st->bw = RATE_INFO_BW_80;
		break;
	default:
		st->bw = RATE_INFO_BW_20;
		break;
	}

	switch (d->format_mod) {
	case SFA28_RX_FMT_HT_MF:
	case SFA28_RX_FMT_HT_GF:
		st->encoding = RX_ENC_HT;
		st->rate_idx = min_t(u8, d->rate_or_mcs, 31);
		if (d->format_mod == SFA28_RX_FMT_HT_GF)
			st->enc_flags |= RX_ENC_FLAG_HT_GF;
		if (flags & SFA28_RX_FLAG_SGI)
			st->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		if (flags & SFA28_RX_FLAG_LDPC)
			st->enc_flags |= RX_ENC_FLAG_LDPC;
		if (flags & SFA28_RX_FLAG_STBC)
			st->enc_flags |= 1U << RX_ENC_FLAG_STBC_SHIFT;
		break;
	case SFA28_RX_FMT_VHT:
		st->encoding = RX_ENC_VHT;
		st->rate_idx = min_t(u8, d->rate_or_mcs, 9);
		st->nss = clamp_t(u8, d->nss, 1, 2);
		if (flags & SFA28_RX_FLAG_SGI)
			st->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		if (flags & SFA28_RX_FLAG_LDPC)
			st->enc_flags |= RX_ENC_FLAG_LDPC;
		if (flags & SFA28_RX_FLAG_STBC)
			st->enc_flags |= 1U << RX_ENC_FLAG_STBC_SHIFT;
		break;
	default:
		st->encoding = RX_ENC_LEGACY;
		if (is_5g) {
			u8 idx = d->rate_or_mcs >= 4 ? d->rate_or_mcs - 4 : 0;

			st->rate_idx = min_t(u8, idx, SFA28_NUM_RATES_5GHZ - 1);
		} else {
			u8 idx = d->rate_or_mcs < SFA28_NUM_RATES_2GHZ ?
				 d->rate_or_mcs : 0;

			st->rate_idx = idx;
		}
		if (flags & SFA28_RX_FLAG_SHORT_PREAMBLE)
			st->enc_flags |= RX_ENC_FLAG_SHORTPRE;
		break;
	}
}

static inline u32 sfa28_napi_bucket(int count)
{
	if (count <= 0)
		return 0;
	if (count == 1)
		return 1;
	if (count <= 3)
		return 2;
	if (count <= 7)
		return 3;
	if (count <= 15)
		return 4;
	if (count <= 31)
		return 5;
	return 6;
}

void sfa28_rx_reset_prof(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	rx->prof_napi_polls = 0;
	memset(rx->prof_napi_rx_hist, 0, sizeof(rx->prof_napi_rx_hist));
	memset(rx->prof_napi_tx_hist, 0, sizeof(rx->prof_napi_tx_hist));
	rx->prof_napi_budget_hit = 0;
	rx->prof_napi_resched_race = 0;
}

static inline u16 sfa28_sn_sub(u16 a, u16 b)
{
	return (a - b) & 0x0FFFU;
}

static void sfa28_rx_ba_free_session(struct sfa28_rx_ring *rx,
				     struct sfa28_rx_ba_session *ba)
{
	u32 i;

	if (!ba)
		return;
	if (rx->ba_stored_total >= ba->stored)
		rx->ba_stored_total -= ba->stored;
	else
		rx->ba_stored_total = 0;
	for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++)
		__skb_queue_purge(&ba->slots[i]);
	kfree(ba);
}

int sfa28_rx_ba_start(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		      u8 tid, u16 ssn, u16 win_size)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	struct sfa28_rx_ba_session *ba, *old;
	u32 i;

	if (tid >= SFA28_NUM_QOS_TIDS)
		return -EINVAL;

	ba = kzalloc(sizeof(*ba), GFP_KERNEL);
	if (!ba)
		return -ENOMEM;

	ba->head_sn = ssn & 0x0FFFU;
	ba->win_size = clamp_t(u16, win_size, 1, SFA28_TX_MAX_BA_WIN);
	for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++)
		__skb_queue_head_init(&ba->slots[i]);

	spin_lock_bh(&rx->ba_lock);
	old = ssta->rx_ba[tid];
	ssta->rx_ba[tid] = ba;
	if (old)
		sfa28_rx_ba_free_session(rx, old);
	spin_unlock_bh(&rx->ba_lock);
	return 0;
}

void sfa28_rx_ba_stop(struct sfa28_dev *sdev, struct ieee80211_sta *sta,
		      u8 tid)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	struct sfa28_rx_ba_session *old;

	if (tid >= SFA28_NUM_QOS_TIDS)
		return;

	spin_lock_bh(&rx->ba_lock);
	old = ssta->rx_ba[tid];
	ssta->rx_ba[tid] = NULL;
	if (old)
		sfa28_rx_ba_free_session(rx, old);
	spin_unlock_bh(&rx->ba_lock);
}

void sfa28_rx_ba_stop_sta(struct sfa28_dev *sdev, struct ieee80211_sta *sta)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct sfa28_sta *ssta = (struct sfa28_sta *)sta->drv_priv;
	u8 tid;

	spin_lock_bh(&rx->ba_lock);
	for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
		if (ssta->rx_ba[tid]) {
			sfa28_rx_ba_free_session(rx, ssta->rx_ba[tid]);
			ssta->rx_ba[tid] = NULL;
		}
	}
	spin_unlock_bh(&rx->ba_lock);
}

void sfa28_rx_ba_stop_all(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 i, tid;

	rcu_read_lock();
	spin_lock_bh(&rx->ba_lock);
	for (i = 0; i < SFA28_MAX_PEERS; i++) {
		struct ieee80211_sta *pubsta = rcu_dereference(sdev->peers[i]);
		struct sfa28_sta *ssta;

		if (!pubsta)
			continue;
		ssta = (struct sfa28_sta *)pubsta->drv_priv;
		for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
			if (ssta->rx_ba[tid]) {
				sfa28_rx_ba_free_session(rx, ssta->rx_ba[tid]);
				ssta->rx_ba[tid] = NULL;
			}
		}
	}
	spin_unlock_bh(&rx->ba_lock);
	rcu_read_unlock();
}

/*
 * Synchronizes host CCMP PN state with firmware's 2-bit wrapping PTK
 * generation stamped on decrypted unicast frames. When a frame crosses into a
 * newer key generation, any old-key frames already buffered in BA reorder
 * slots are validated against the outgoing key's PN baseline and stripped of
 * slot_has_pn so they cannot poison the new key's PN sequence when flushed.
 */
static bool sfa28_rx_sync_key_gen_locked(struct sfa28_rx_ring *rx,
					 struct sfa28_sta *ssta, u8 frame_gen)
{
	u8 diff = (frame_gen - ssta->rx_key_gen) & 3U;
	u8 tid;
	u32 i;

	if (likely(diff == 0))
		return true;
	if (unlikely(diff == 3U))
		return false;

	for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
		struct sfa28_rx_ba_session *ba = ssta->rx_ba[tid];
		u8 bit = BIT(tid);

		if (!ba)
			continue;
		for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++) {
			if (skb_queue_empty(&ba->slots[i]) || !ba->slot_has_pn[i])
				continue;
			if ((ssta->rx_ccmp_pn_valid & bit) &&
			    ba->slot_pn[i] <= ssta->rx_ccmp_pn[tid]) {
				__skb_queue_purge(&ba->slots[i]);
				if (ba->stored > 0)
					ba->stored--;
				if (rx->ba_stored_total > 0)
					rx->ba_stored_total--;
				ba->slot_closed[i] = 0;
			}
			ba->slot_has_pn[i] = 0;
		}
	}
	ssta->rx_key_gen = frame_gen;
	ssta->rx_ccmp_pn_valid = 0;
	ssta->rx_amsdu_active = 0;
	return true;
}

static inline bool sfa28_rx_ccmp_pn_accept_locked(struct sfa28_sta *ssta,
						  u8 tid, u64 pn)
{
	u8 bit = BIT(tid);

	if ((ssta->rx_ccmp_pn_valid & bit) && pn <= ssta->rx_ccmp_pn[tid])
		return false;
	ssta->rx_ccmp_pn[tid] = pn;
	ssta->rx_ccmp_pn_valid |= bit;
	return true;
}

static void sfa28_rx_ba_release_slot_locked(struct sfa28_dev *sdev,
					    struct ieee80211_sta *pubsta,
					    struct sfa28_rx_ba_session *ba,
					    u8 tid, u16 sn,
					    struct list_head *rx_list)
{
	u32 idx = sn & (SFA28_TX_MAX_BA_WIN - 1);
	struct sk_buff_head *q = &ba->slots[idx];
	struct sk_buff *queued;
	bool ok = true;

	if (skb_queue_empty(q))
		return;

	if (ba->slot_has_pn[idx]) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)pubsta->drv_priv;

		ok = sfa28_rx_ccmp_pn_accept_locked(ssta, tid,
						    ba->slot_pn[idx]);
	}
	ba->slot_has_pn[idx] = 0;
	ba->slot_closed[idx] = 0;

	if (likely(ok)) {
		while ((queued = __skb_dequeue(q)) != NULL)
			ieee80211_rx_list(sdev->hw, pubsta, queued, rx_list);
	} else {
		__skb_queue_purge(q);
	}
	ba->stored--;
	if (sdev->rx.ba_stored_total > 0)
		sdev->rx.ba_stored_total--;
}

static void sfa28_rx_ba_release_ready_locked(struct sfa28_dev *sdev,
					     struct ieee80211_sta *pubsta,
					     struct sfa28_rx_ba_session *ba,
					     u8 tid, struct list_head *rx_list)
{
	while (ba->stored > 0 &&
	       !skb_queue_empty(&ba->slots[ba->head_sn & (SFA28_TX_MAX_BA_WIN - 1)])) {
		sfa28_rx_ba_release_slot_locked(sdev, pubsta, ba, tid,
						ba->head_sn, rx_list);
		ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
		ba->cur_amsdu_active = false;
	}
}

static void sfa28_rx_ba_advance_to_locked(struct sfa28_dev *sdev,
					  struct ieee80211_sta *pubsta,
					  struct sfa28_rx_ba_session *ba,
					  u8 tid, u16 target_sn,
					  struct list_head *rx_list)
{
	u16 diff = sfa28_sn_sub(target_sn, ba->head_sn);

	if (diff == 0 || diff >= 2048U)
		return;

	ba->cur_amsdu_active = false;
	if (diff >= SFA28_TX_MAX_BA_WIN) {
		u32 i;

		for (i = 0; i < SFA28_TX_MAX_BA_WIN; i++) {
			u16 sn = (ba->head_sn + i) & 0x0FFFU;

			sfa28_rx_ba_release_slot_locked(sdev, pubsta, ba, tid,
							sn, rx_list);
		}
		ba->head_sn = target_sn & 0x0FFFU;
	} else {
		while (ba->head_sn != (target_sn & 0x0FFFU)) {
			sfa28_rx_ba_release_slot_locked(sdev, pubsta, ba, tid,
							ba->head_sn, rx_list);
			ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
		}
	}
	sfa28_rx_ba_release_ready_locked(sdev, pubsta, ba, tid, rx_list);
}

static void sfa28_rx_ba_reorder_locked(struct sfa28_dev *sdev,
				       struct ieee80211_sta *pubsta,
				       struct sfa28_sta *ssta,
				       struct sfa28_rx_ba_session *ba,
				       struct sk_buff *skb, u8 tid, u16 sn,
				       bool is_amsdu_sub, bool is_amsdu_last,
				       bool has_pn, u64 pn,
				       struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (likely(sn == ba->head_sn)) {
		bool ok = true;

		if (has_pn) {
			if (!is_amsdu_sub || !ba->cur_amsdu_active) {
				ok = sfa28_rx_ccmp_pn_accept_locked(ssta, tid,
								    pn);
				if (is_amsdu_sub) {
					ba->cur_amsdu_active = true;
					ba->cur_amsdu_pn_ok = ok;
				}
			} else {
				ok = ba->cur_amsdu_pn_ok;
			}
		}

		if (likely(ok))
			ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
		else
			dev_kfree_skb_any(skb);

		if (!is_amsdu_sub || is_amsdu_last) {
			ba->cur_amsdu_active = false;
			ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
			if (unlikely(ba->stored > 0))
				sfa28_rx_ba_release_ready_locked(sdev, pubsta,
								 ba, tid,
								 rx_list);
		}
		return;
	}

	{
		u16 diff = sfa28_sn_sub(sn, ba->head_sn);

		if (diff >= 2048U) {
			/* Duplicate or stale frame behind BA window. */
			dev_kfree_skb_any(skb);
			return;
		}

		if (diff >= ba->win_size) {
			u16 new_head = (sn - ba->win_size + 1U) & 0x0FFFU;

			sfa28_rx_ba_advance_to_locked(sdev, pubsta, ba, tid,
						      new_head, rx_list);
		}
		if (sn == ba->head_sn) {
			bool ok = true;

			if (has_pn) {
				if (!is_amsdu_sub || !ba->cur_amsdu_active) {
					ok = sfa28_rx_ccmp_pn_accept_locked(
						ssta, tid, pn);
					if (is_amsdu_sub) {
						ba->cur_amsdu_active = true;
						ba->cur_amsdu_pn_ok = ok;
					}
				} else {
					ok = ba->cur_amsdu_pn_ok;
				}
			}
			if (likely(ok))
				ieee80211_rx_list(sdev->hw, pubsta, skb,
						  rx_list);
			else
				dev_kfree_skb_any(skb);

			if (!is_amsdu_sub || is_amsdu_last) {
				ba->cur_amsdu_active = false;
				ba->head_sn = (ba->head_sn + 1U) & 0x0FFFU;
				if (ba->stored > 0)
					sfa28_rx_ba_release_ready_locked(
						sdev, pubsta, ba, tid, rx_list);
			}
		} else {
			u32 idx = sn & (SFA28_TX_MAX_BA_WIN - 1);
			struct sk_buff_head *q = &ba->slots[idx];

			if (skb_queue_empty(q)) {
				ba->stored++;
				rx->ba_stored_total++;
				ba->slot_time[idx] = jiffies;
				ba->slot_pn[idx] = pn;
				ba->slot_has_pn[idx] = has_pn ? 1U : 0U;
				ba->slot_closed[idx] =
					(!is_amsdu_sub || is_amsdu_last) ? 1U : 0U;
				__skb_queue_tail(q, skb);
				if (!timer_pending(&rx->ba_timer))
					mod_timer(&rx->ba_timer,
						  jiffies + msecs_to_jiffies(SFA28_RX_BA_TIMEOUT_MS));
			} else if (is_amsdu_sub && !ba->slot_closed[idx]) {
				__skb_queue_tail(q, skb);
				if (is_amsdu_last)
					ba->slot_closed[idx] = 1U;
			} else {
				/* Duplicate out-of-order frame. */
				dev_kfree_skb_any(skb);
			}
		}
	}
}

static void sfa28_rx_ba_flush_expired(struct sfa28_dev *sdev,
				      struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	unsigned long now = jiffies;
	unsigned long timeout = msecs_to_jiffies(SFA28_RX_BA_TIMEOUT_MS);
	unsigned long next_deadline = 0;
	bool has_next_deadline = false;
	u32 i, tid;

	if (likely(READ_ONCE(rx->ba_stored_total) == 0))
		return;

	rcu_read_lock();
	spin_lock(&rx->ba_lock);
	for (i = 0; i < SFA28_MAX_PEERS && rx->ba_stored_total > 0; i++) {
		struct ieee80211_sta *pubsta = rcu_dereference(sdev->peers[i]);
		struct sfa28_sta *ssta;

		if (!pubsta)
			continue;
		ssta = (struct sfa28_sta *)pubsta->drv_priv;
		for (tid = 0; tid < SFA28_NUM_QOS_TIDS; tid++) {
			struct sfa28_rx_ba_session *ba = ssta->rx_ba[tid];
			u16 step;

			if (!ba || ba->stored == 0)
				continue;
			for (step = 0; step < ba->win_size && ba->stored > 0; step++) {
				u16 sn = (ba->head_sn + step) & 0x0FFFU;
				u32 idx = sn & (SFA28_TX_MAX_BA_WIN - 1);
				unsigned long deadline;

				if (skb_queue_empty(&ba->slots[idx]))
					continue;
				deadline = ba->slot_time[idx] + timeout;
				if (time_after_eq(now, deadline)) {
					sfa28_rx_ba_advance_to_locked(
						sdev, pubsta, ba, (u8)tid,
						(sn + 1U) & 0x0FFFU, rx_list);
					step = 0;
				} else {
					if (!has_next_deadline ||
					    time_before(deadline, next_deadline)) {
						next_deadline = deadline;
						has_next_deadline = true;
					}
					break;
				}
			}
		}
	}
	if (has_next_deadline && READ_ONCE(rx->running))
		mod_timer(&rx->ba_timer, next_deadline);
	spin_unlock(&rx->ba_lock);
	rcu_read_unlock();
}

static void sfa28_rx_ba_timer_fn(struct timer_list *t)
{
	struct sfa28_rx_ring *rx = timer_container_of(rx, t, ba_timer);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);

	if (READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed) && READ_ONCE(rx->ba_stored_total) > 0)
		napi_schedule(&rx->napi);
}

static void sfa28_rx_deliver_decap(struct sfa28_dev *sdev, struct sk_buff *skb,
				   const struct sfa28_rx_done_desc *desc,
				   struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u8 sta_idx = desc->sta_idx;
	u16 flags = le16_to_cpu(desc->rx_flags);
	u16 sn_tid = le16_to_cpu(desc->qos_sn_tid);
	u8 tid = (u8)(sn_tid >> 12);
	u16 sn = sn_tid & 0x0FFFU;
	bool is_amsdu_sub = !!(flags & SFA28_RX_FLAG_AMSDU_SUB);
	bool is_amsdu_last = !!(flags & SFA28_RX_FLAG_AMSDU_LAST);
	bool retry = !!(flags & SFA28_RX_FLAG_RETRY);
	bool has_pn = !!(flags & SFA28_RX_FLAG_DECRYPTED);
	u8 key_gen = (u8)((flags & SFA28_RX_FLAG_KEY_GEN_MASK) >>
			  SFA28_RX_FLAG_KEY_GEN_SHIFT);
	u64 pn = has_pn ? (((u64)le16_to_cpu(desc->ccmp_pn_hi) << 32) |
			   le32_to_cpu(desc->ccmp_pn_lo)) : 0;
	struct ieee80211_sta *pubsta = NULL;
	struct sfa28_sta *ssta;
	struct sfa28_rx_ba_session *ba;

	rx->host_rx_packets++;
	rx->host_rx_bytes += skb->len;

	rcu_read_lock();
	if (likely(sta_idx < SFA28_MAX_PEERS && !READ_ONCE(sdev->mon_count)))
		pubsta = rcu_dereference(sdev->peers[sta_idx]);

	if (unlikely(!pubsta)) {
		rcu_read_unlock();
		dev_kfree_skb_any(skb);
		return;
	}

	rx->host_rx_sta_matched++;
	ssta = (struct sfa28_sta *)pubsta->drv_priv;
	if (unlikely(ssta->ps_sleeping) && sdev->vif_role == SFA28_VIF_ROLE_AP) {
		ssta->ps_sleeping = false;
		ieee80211_sta_ps_transition(pubsta, false);
	}

	spin_lock(&rx->ba_lock);
	if (has_pn && unlikely(!sfa28_rx_sync_key_gen_locked(rx, ssta, key_gen))) {
		spin_unlock(&rx->ba_lock);
		dev_kfree_skb_any(skb);
		rcu_read_unlock();
		return;
	}

	ba = (tid < SFA28_NUM_QOS_TIDS) ? ssta->rx_ba[tid] : NULL;
	if (!ba) {
		bool ok = true;

		if (tid < SFA28_NUM_QOS_TIDS) {
			u8 bit = BIT(tid);
			bool same_amsdu = is_amsdu_sub &&
					  (ssta->rx_amsdu_active & bit) &&
					  ssta->rx_last_sn[tid] == sn;

			if (!same_amsdu && retry &&
			    (ssta->rx_last_sn_valid & bit) &&
			    ssta->rx_last_sn[tid] == sn) {
				ok = false;
			} else if (has_pn) {
				if (!same_amsdu) {
					ok = sfa28_rx_ccmp_pn_accept_locked(
						ssta, tid, pn);
					if (is_amsdu_sub) {
						ssta->rx_amsdu_active |= bit;
						if (ok)
							ssta->rx_amsdu_pn_ok |= bit;
						else
							ssta->rx_amsdu_pn_ok &= ~bit;
					}
				} else {
					ok = !!(ssta->rx_amsdu_pn_ok & bit);
				}
			}
			if (ok && !same_amsdu) {
				ssta->rx_last_sn[tid] = sn;
				ssta->rx_last_sn_valid |= bit;
			}
			if (!is_amsdu_sub || is_amsdu_last)
				ssta->rx_amsdu_active &= ~bit;
		}
		spin_unlock(&rx->ba_lock);
		if (likely(ok))
			ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
		else
			dev_kfree_skb_any(skb);
		rcu_read_unlock();
		return;
	}

	sfa28_rx_ba_reorder_locked(sdev, pubsta, ssta, ba, skb, tid, sn,
				   is_amsdu_sub, is_amsdu_last, has_pn, pn,
				   rx_list);
	spin_unlock(&rx->ba_lock);
	rcu_read_unlock();
}

static bool sfa28_rx_raw_extract_ccmp_pn(struct sk_buff *skb,
					 const struct sfa28_sta *ssta,
					 u64 *pn_out)
{
	struct ieee80211_rx_status *st = IEEE80211_SKB_RXCB(skb);
	const struct ieee80211_hdr *hdr;
	const u8 *iv;
	unsigned int hdrlen;

	if (!(st->flag & RX_FLAG_DECRYPTED) ||
	    skb_headlen(skb) < IEEE80211_QOS_CTL_LEN + 24 + 8)
		return false;

	hdr = (const struct ieee80211_hdr *)skb->data;
	if (!ieee80211_has_protected(hdr->frame_control) ||
	    ieee80211_has_morefrags(hdr->frame_control) ||
	    (le16_to_cpu(hdr->seq_ctrl) & 0x000FU) != 0)
		return false;

	hdrlen = ieee80211_hdrlen(hdr->frame_control);
	if (skb_headlen(skb) < hdrlen + 8)
		return false;

	iv = skb->data + hdrlen;
	if (!(iv[3] & 0x20U) || ((iv[3] >> 6) & 3U) != ssta->ptk_keyidx)
		return false;

	*pn_out = (u64)iv[0] | ((u64)iv[1] << 8) | ((u64)iv[4] << 16) |
		  ((u64)iv[5] << 24) | ((u64)iv[6] << 32) | ((u64)iv[7] << 40);
	return true;
}

static void sfa28_rx_deliver_skb(struct sfa28_dev *sdev, struct sk_buff *skb,
				 u8 sta_idx, u16 rx_flags,
				 struct list_head *rx_list)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	struct ieee80211_sta *pubsta = NULL;
	bool delivered = false;

	rx->host_rx_packets++;
	rx->host_rx_bytes += skb->len;

	rcu_read_lock();
	if (sta_idx < SFA28_MAX_PEERS && !READ_ONCE(sdev->mon_count)) {
		pubsta = rcu_dereference(sdev->peers[sta_idx]);
		/*
		 * Guard against sta_idx slot reuse ABA while this RX completion
		 * was queued in the ring (802.11 header is linear in slot 0).
		 */
		if (pubsta &&
		    (skb_headlen(skb) < offsetofend(struct ieee80211_hdr, addr2) ||
		     !ether_addr_equal(pubsta->addr,
				       ((const struct ieee80211_hdr *)skb->data)->addr2)))
			pubsta = NULL;
	}
	/*
	 * Control frames (such as PS-Poll under AP_LINK_PS) may arrive without
	 * a hardware sta_idx match; fall back to matching TA against active
	 * peers so sleeping legacy STAs always receive buffered frames.
	 */
	if (unlikely(!pubsta && sdev->vif_role == SFA28_VIF_ROLE_AP &&
		     !READ_ONCE(sdev->mon_count) &&
		     skb_headlen(skb) >= sizeof(struct ieee80211_pspoll))) {
		const struct ieee80211_pspoll *psp =
			(const struct ieee80211_pspoll *)skb->data;

		if (ieee80211_is_pspoll(psp->frame_control)) {
			u32 i;

			for (i = 0; i < SFA28_MAX_PEERS; i++) {
				struct ieee80211_sta *cand =
					rcu_dereference(sdev->peers[i]);

				if (cand && ether_addr_equal(cand->addr, psp->ta)) {
					pubsta = cand;
					break;
				}
			}
		}
	}
	if (pubsta) {
		struct sfa28_sta *ssta = (struct sfa28_sta *)pubsta->drv_priv;

		rx->host_rx_sta_matched++;
		if (skb_headlen(skb) >= sizeof(__le16)) {
			const struct ieee80211_hdr *hdr =
				(const struct ieee80211_hdr *)skb->data;
			__le16 fc = hdr->frame_control;

			if (sdev->vif_role == SFA28_VIF_ROLE_AP) {
				if (unlikely(ieee80211_is_pspoll(fc))) {
					if (ssta->ps_sleeping)
						ieee80211_sta_pspoll(pubsta);
					dev_kfree_skb_any(skb);
					rcu_read_unlock();
					return;
				}
				if (!ieee80211_has_morefrags(fc) &&
				    !is_multicast_ether_addr(hdr->addr1) &&
				    (ieee80211_is_data(fc) ||
				     ieee80211_is_mgmt(fc))) {
					bool pm = ieee80211_has_pm(fc);

					if (unlikely(pm != ssta->ps_sleeping)) {
						ssta->ps_sleeping = pm;
						ieee80211_sta_ps_transition(
							pubsta, pm);
					}
					if (unlikely(ssta->ps_sleeping && pm &&
						     (ieee80211_is_data_qos(fc) ||
						      ieee80211_is_qos_nullfunc(fc)) &&
						     skb_headlen(skb) >= 26)) {
						ieee80211_sta_uapsd_trigger(
							pubsta,
							ieee80211_get_tid(
								(struct ieee80211_hdr *)hdr));
					}
				}
			}

			/*
			 * Unify raw 802.11 QoS-Data fallbacks (e.g. EAPOL, PM=1,
			 * non-RFC1042) with both the host RX BA window and the
			 * single per-(sta, tid) CCMP PN replay baseline.
			 */
			if (ieee80211_is_data_qos(fc) &&
			    !ieee80211_is_qos_nullfunc(fc) &&
			    skb_headlen(skb) >= IEEE80211_QOS_CTL_LEN + 24 &&
			    !is_multicast_ether_addr(hdr->addr1)) {
				u8 tid = ieee80211_get_tid((struct ieee80211_hdr *)hdr);
				u16 sn = le16_to_cpu(hdr->seq_ctrl) >> 4;
				u64 pn = 0;
				bool has_pn = sfa28_rx_raw_extract_ccmp_pn(
					skb, ssta, &pn);
				u8 key_gen = (u8)((rx_flags & SFA28_RX_FLAG_KEY_GEN_MASK) >>
						  SFA28_RX_FLAG_KEY_GEN_SHIFT);

				if (tid < SFA28_NUM_QOS_TIDS) {
					spin_lock(&rx->ba_lock);
					if (has_pn) {
						if (unlikely(!sfa28_rx_sync_key_gen_locked(
								rx, ssta, key_gen))) {
							spin_unlock(&rx->ba_lock);
							dev_kfree_skb_any(skb);
							rcu_read_unlock();
							return;
						}
						/* Keep IV intact for mac80211 to strip. */
						IEEE80211_SKB_RXCB(skb)->flag |=
							RX_FLAG_PN_VALIDATED;
					}
					if (ssta->rx_ba[tid]) {
						sfa28_rx_ba_reorder_locked(
							sdev, pubsta, ssta,
							ssta->rx_ba[tid], skb,
							tid, sn, false, false,
							has_pn, pn, rx_list);
						delivered = true;
					} else if (has_pn &&
						   !sfa28_rx_ccmp_pn_accept_locked(
							   ssta, tid, pn)) {
						dev_kfree_skb_any(skb);
						delivered = true;
					}
					spin_unlock(&rx->ba_lock);
				}
			} else if (skb_headlen(skb) >= sizeof(struct ieee80211_bar) &&
				   ieee80211_is_back_req(fc)) {
				const struct ieee80211_bar *bar =
					(const struct ieee80211_bar *)skb->data;
				u16 ctrl = le16_to_cpu(bar->control);
				u8 tid = (u8)((ctrl & IEEE80211_BAR_CTRL_TID_INFO_MASK) >>
					      IEEE80211_BAR_CTRL_TID_INFO_SHIFT);
				u16 ssn = le16_to_cpu(bar->start_seq_num) >> 4;

				if (tid < SFA28_NUM_QOS_TIDS) {
					spin_lock(&rx->ba_lock);
					if (ssta->rx_ba[tid])
						sfa28_rx_ba_advance_to_locked(
							sdev, pubsta,
							ssta->rx_ba[tid], tid,
							ssn, rx_list);
					spin_unlock(&rx->ba_lock);
				}
			}
		}
	}
	if (!delivered)
		ieee80211_rx_list(sdev->hw, pubsta, skb, rx_list);
	rcu_read_unlock();
}

static int sfa28_rx_napi_poll(struct napi_struct *napi, int budget)
{
	struct sfa28_rx_ring *rx = container_of(napi, struct sfa28_rx_ring, napi);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);
	LIST_HEAD(rx_list);
	int tx_done = 0;
	int rx_done = 0;
	int work_done;

	if (unlikely(!budget))
		return 0;

	if (READ_ONCE(sdev->closing) || READ_ONCE(sdev->crashed)) {
		napi_complete_done(napi, 0);
		return 0;
	}

	/*
	 * Share a single NAPI context on Core 1 for TX completions
	 * (ieee80211_tx_status_skb) and RX delivery (ieee80211_rx_list) so
	 * mac80211's BH serialization requirement holds across SMP VPEs.
	 */
	if (READ_ONCE(sdev->tx.running))
		tx_done = sfa28_tx_poll(sdev, budget);

	if (!READ_ONCE(rx->running)) {
		if (tx_done < budget && napi_complete_done(napi, tx_done)) {
			if (READ_ONCE(sdev->tx.running) &&
			    !READ_ONCE(sdev->closing) &&
			    !READ_ONCE(sdev->crashed)) {
				sfa28_ipc_tx_irq_enable(sdev);
				if (sfa28_tx_has_ready_slot(sdev)) {
					sfa28_ipc_tx_irq_disable(sdev);
					napi_schedule(napi);
				}
			}
		}
		return tx_done;
	}

	while (rx_done < budget && rx->reap_idx != rx->refill_idx) {
		u32 idx = rx->reap_idx;
		u32 slot_idx = idx & (SFA28_RX_RING_SIZE - 1);
		u32 off = rx_ring_slot_off(idx);
		u32 len_flags;
		struct sfa28_rx_slot *slot;
		struct page *page;
		dma_addr_t dma;
		u16 seg_len;
		bool more, trunc;

		len_flags = iram_rd32(sdev,
				      off + offsetof(struct sfa28_rx_ring_desc, len_flags));
		if (len_flags & SFA28_RX_RING_OWN_FW)
			break;
		rmb();

		slot = &rx->slots[slot_idx];
		page = slot->page;
		dma = slot->dma;
		slot->page = NULL;
		slot->dma = 0;
		rx->reap_idx = idx + 1;

		seg_len = (u16)(len_flags & SFA28_RX_RING_LEN_MASK);
		more = !!(len_flags & SFA28_RX_RING_FLAG_MORE);
		trunc = !!(len_flags & SFA28_RX_RING_FLAG_TRUNCATED);

		if (unlikely(!page)) {
			rx->host_rx_bad_id++;
			if (rx->frag_skb) {
				dev_kfree_skb_any(rx->frag_skb);
				rx->frag_skb = NULL;
			}
			rx->frag_drop = more;
			continue;
		}

		if (unlikely(rx->frag_drop)) {
			page_pool_recycle_direct(rx->pool, page);
			if (!more)
				rx->frag_drop = false;
			rx_done++;
			continue;
		}

		if (rx->frag_skb) {
			/* Continuation page (offset 0, up to cont_cap bytes). */
			if (unlikely(seg_len == 0 || seg_len > rx->cont_cap ||
				     trunc ||
				     skb_shinfo(rx->frag_skb)->nr_frags >= MAX_SKB_FRAGS)) {
				rx->host_rx_drops_trunc++;
				page_pool_recycle_direct(rx->pool, page);
				dev_kfree_skb_any(rx->frag_skb);
				rx->frag_skb = NULL;
				rx->frag_drop = more;
			} else {
				dma_sync_single_for_cpu(sdev->dev, dma, seg_len,
							DMA_FROM_DEVICE);
				skb_add_rx_frag(rx->frag_skb,
						skb_shinfo(rx->frag_skb)->nr_frags,
						page, 0, seg_len,
						rx->alloc_size);
				if (!more) {
					struct sk_buff *skb = rx->frag_skb;
					u8 sta_idx = rx->frag_sta_idx;
					u16 rx_flags = rx->frag_rx_flags;

					rx->frag_skb = NULL;
					rx->host_rx_multi_frag++;
					sfa28_rx_deliver_skb(sdev, skb, sta_idx,
							     rx_flags, &rx_list);
				}
			}
		} else if (unlikely(seg_len == 0 || seg_len > rx->payload_cap ||
				    trunc)) {
			rx->host_rx_drops_trunc++;
			page_pool_recycle_direct(rx->pool, page);
			rx->frag_drop = more;
		} else {
			struct sfa28_rx_done_desc desc;
			struct sk_buff *skb;
			void *va = page_address(page);
			bool is_decap;

			/* Single DMA cache sync covering RxDoneDesc + ethhdr + payload. */
			dma_sync_single_for_cpu(sdev->dev, dma,
						SFA28_RX_HEADROOM + seg_len,
						DMA_FROM_DEVICE);
			memcpy(&desc, va, sizeof(desc));
			is_decap = !!(le16_to_cpu(desc.rx_flags) &
				      SFA28_RX_FLAG_DECAP_8023);

			skb = napi_build_skb(va, rx->alloc_size);
			if (unlikely(!skb)) {
				rx->host_rx_drops_alloc++;
				page_pool_recycle_direct(rx->pool, page);
				rx->frag_drop = more;
			} else {
				skb_mark_for_recycle(skb);
				if (is_decap && !more) {
					skb_reserve(skb, SFA28_RX_HEADROOM - ETH_HLEN);
					skb_put(skb, ETH_HLEN + seg_len);
					sfa28_fill_rx_status(sdev,
							     IEEE80211_SKB_RXCB(skb),
							     &desc);
					sfa28_rx_deliver_decap(sdev, skb, &desc,
							       &rx_list);
				} else {
					skb_reserve(skb, SFA28_RX_HEADROOM);
					skb_put(skb, seg_len);
					sfa28_fill_rx_status(sdev,
							     IEEE80211_SKB_RXCB(skb),
							     &desc);
					if (more) {
						rx->frag_skb = skb;
						rx->frag_sta_idx = desc.sta_idx;
						rx->frag_rx_flags =
							le16_to_cpu(desc.rx_flags);
					} else {
						sfa28_rx_deliver_skb(
							sdev, skb, desc.sta_idx,
							le16_to_cpu(desc.rx_flags),
							&rx_list);
					}
				}
			}
		}

		rx_done++;
	}

	sfa28_rx_ba_flush_expired(sdev, &rx_list);

	/*
	 * Refill the IRAM RX ring and notify firmware BEFORE handing the batch
	 * to the network stack (br_forward -> stmmac_xmit) so M6251 immediately
	 * gets fresh buffers for the next A-MPDU burst while CPU 3 forwards.
	 */
	if (rx_done > 0) {
		iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_reap),
			  rx->reap_idx);
	}

	if (sfa28_rx_refill_ring(sdev) > 0)
		sfa28_ipc_trigger_rx_refill(sdev);

	/*
	 * Deliver batched RX frames without WiFi-side software GRO: SF19A28's
	 * DWMAC 3.73a lacks hardware TSO, so coalescing into GRO super-SKBs
	 * forces immediate software skb_gso_segment() on WiFi->Eth forwarding.
	 */
	netif_receive_skb_list(&rx_list);

	/*
	 * If allocation failure left the ring completely empty, schedule a
	 * delayed retry via NAPI so RX cannot permanently stall under OOM.
	 */
	if (unlikely(rx->reap_idx == rx->refill_idx) &&
	    READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed))
		schedule_delayed_work(&rx->refill_work, msecs_to_jiffies(20));

	work_done = max(tx_done, rx_done);
	rx->prof_napi_polls++;
	rx->prof_napi_rx_hist[sfa28_napi_bucket(rx_done)]++;
	rx->prof_napi_tx_hist[sfa28_napi_bucket(tx_done)]++;
	if (work_done >= budget)
		rx->prof_napi_budget_hit++;

	if (work_done < budget && napi_complete_done(napi, work_done)) {
		if (!READ_ONCE(sdev->closing) && !READ_ONCE(sdev->crashed)) {
			bool rx_active = READ_ONCE(rx->running);
			bool tx_active = READ_ONCE(sdev->tx.running);
			bool need_resched = false;

			if (rx_active)
				sfa28_ipc_rx_irq_enable(sdev);
			if (tx_active)
				sfa28_ipc_tx_irq_enable(sdev);

			/* Guard against frames completed between drain and unmask. */
			if (rx_active && rx->reap_idx != rx->refill_idx) {
				u32 off = rx_ring_slot_off(rx->reap_idx);
				u32 lf = iram_rd32(sdev,
						   off + offsetof(struct sfa28_rx_ring_desc, len_flags));
				if (!(lf & SFA28_RX_RING_OWN_FW))
					need_resched = true;
			}
			if (tx_active && sfa28_tx_has_ready_slot(sdev))
				need_resched = true;

			if (need_resched) {
				rx->prof_napi_resched_race++;
				if (rx_active)
					sfa28_ipc_rx_irq_disable(sdev);
				if (tx_active)
					sfa28_ipc_tx_irq_disable(sdev);
				napi_schedule(napi);
			}
		}
	}

	return work_done;
}

static void sfa28_rx_refill_work(struct work_struct *work)
{
	struct sfa28_rx_ring *rx = container_of(work, struct sfa28_rx_ring,
						refill_work.work);
	struct sfa28_dev *sdev = container_of(rx, struct sfa28_dev, rx);

	if (READ_ONCE(rx->running) && !READ_ONCE(sdev->closing) &&
	    !READ_ONCE(sdev->crashed))
		napi_schedule(&rx->napi);
}

int sfa28_rx_init(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 alloc_size = PAGE_SIZE << sdev->cfg->rx_page_order;
	u32 tailroom = SKB_DATA_ALIGN(sizeof(struct skb_shared_info));
	struct page_pool_params pp_params = {
		.order = sdev->cfg->rx_page_order,
		.pool_size = SFA28_RX_RING_SIZE,
		.nid = NUMA_NO_NODE,
		.dev = sdev->dev,
		.dma_dir = DMA_FROM_DEVICE,
		.offset = 0,
		.max_len = alloc_size,
		.flags = PP_FLAG_DMA_MAP | PP_FLAG_DMA_SYNC_DEV,
	};
	int ret;

	if (alloc_size <= SFA28_RX_HEADROOM + tailroom + 64U)
		return -EINVAL;

	spin_lock_init(&rx->ba_lock);
	timer_setup(&rx->ba_timer, sfa28_rx_ba_timer_fn, 0);
	rx->ba_stored_total = 0;
	INIT_DELAYED_WORK(&rx->refill_work, sfa28_rx_refill_work);
	rx->deferred_cleanup = false;
	rx->alloc_size = alloc_size;
	rx->payload_cap = round_down(alloc_size - SFA28_RX_HEADROOM - tailroom,
				     64U);
	rx->cont_cap = rx->payload_cap + SFA28_RX_HEADROOM;

	rx->napi_dev = alloc_netdev_dummy(0);
	if (!rx->napi_dev)
		return -ENOMEM;

	netif_napi_add_weight(rx->napi_dev, &rx->napi, sfa28_rx_napi_poll, 64);

	pp_params.napi = &rx->napi;
	rx->pool = page_pool_create(&pp_params);
	if (IS_ERR(rx->pool)) {
		ret = PTR_ERR(rx->pool);
		rx->pool = NULL;
		netif_napi_del(&rx->napi);
		free_netdev(rx->napi_dev);
		rx->napi_dev = NULL;
		return ret;
	}

	return 0;
}

static void sfa28_rx_destroy_resources(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (!rx->napi_dev)
		return;

	timer_delete_sync(&rx->ba_timer);
	sfa28_rx_ba_stop_all(sdev);
	sfa28_rx_ring_clear_all(sdev);
	if (rx->pool) {
		page_pool_destroy(rx->pool);
		rx->pool = NULL;
	}
	netif_napi_del(&rx->napi);
	free_netdev(rx->napi_dev);
	rx->napi_dev = NULL;
	rx->deferred_cleanup = false;
}

void sfa28_rx_fini_pre_reset(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (!rx->napi_dev)
		return;

	if (READ_ONCE(rx->running))
		sfa28_rx_stop(sdev, false);

	/*
	 * If firmware/Host DMA was not confirmed quiesced (crash or failed
	 * disable RPC), retain all posted RX pages and page_pool until
	 * sfa28_rx_fini_post_reset() runs after DSP + WLAN reset.
	 */
	if (rx->deferred_cleanup)
		return;

	sfa28_rx_destroy_resources(sdev);
}

void sfa28_rx_fini_post_reset(struct sfa28_dev *sdev)
{
	if (!sdev->rx.napi_dev)
		return;
	sfa28_rx_destroy_resources(sdev);
}

int sfa28_rx_start(struct sfa28_dev *sdev)
{
	struct sfa28_rx_ring *rx = &sdev->rx;
	u32 posted;

	if (rx->deferred_cleanup)
		return -EIO;

	sfa28_rx_ring_clear_all(sdev);
	iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_headroom),
		  SFA28_RX_HEADROOM);
	iram_wr32(sdev, offsetof(struct sfa28_iram_header, rx_buf_size),
		  min_t(u32, sdev->max_rx_mpdu_len,
			rx->payload_cap + 2U * rx->cont_cap));
	wmb();

	posted = sfa28_rx_refill_ring(sdev);
	if (posted == 0)
		return -ENOMEM;

	WRITE_ONCE(rx->running, true);
	napi_enable(&rx->napi);
	sfa28_ipc_rx_irq_enable(sdev);
	sfa28_ipc_trigger_rx_refill(sdev);
	return 0;
}

void sfa28_rx_stop(struct sfa28_dev *sdev, bool hw_quiesced)
{
	struct sfa28_rx_ring *rx = &sdev->rx;

	if (!READ_ONCE(rx->running))
		return;

	WRITE_ONCE(rx->running, false);
	timer_delete_sync(&rx->ba_timer);
	cancel_delayed_work_sync(&rx->refill_work);
	sfa28_ipc_rx_irq_disable(sdev);
	napi_disable(&rx->napi);
	/* Flush any final refill retry that raced with running=false. */
	cancel_delayed_work_sync(&rx->refill_work);

	if (hw_quiesced) {
		sfa28_rx_ring_clear_all(sdev);
	} else {
		/*
		 * Firmware/Host DMA may still hold ownership of posted RX pages;
		 * fault the device and retain pages until DSP + WLAN reset.
		 */
		WRITE_ONCE(sdev->crashed, true);
		rx->deferred_cleanup = true;
	}
}

void sfa28_rx_irq_notify(struct sfa28_dev *sdev)
{
	if (READ_ONCE(sdev->rx.running))
		napi_schedule(&sdev->rx.napi);
}
