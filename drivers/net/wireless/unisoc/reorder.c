// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025 Otto Pflüger
 */

#include "cmd.h"
#include "txrx.h"

#define SC23XX_BA_TIMEOUT	(HZ / 10)

#define SC23XX_SEQ_INVALID	0xffff
#define SC23XX_SEQ_NUM_MASK	0xfff
#define SC23XX_SEQ_HALF_RANGE	((SC23XX_SEQ_NUM_MASK + 1) >> 1)

/* Upper bound on a firmware-supplied block-ack window (covers HT 64, VHT 256,
 * HE 1024). Guards against a bogus win_size making the reorder buffer index
 * run wild; see sc23xx_rx_addba_req(). */
#define SC23XX_MAX_BA_WIN_SIZE	1024

/*
 * Frames released from the reorder buffer are collected onto @deliver and
 * handed to the stack (sc23xx_rx_now) only after sta_lock is dropped by the
 * caller. Delivering under the lock deadlocks: sc23xx_rx_now() -> netif_rx()
 * runs the NET_RX softirq inline, which can re-enter sc23xx_start_xmit() ->
 * sc23xx_tx_prepare() and take sta_lock again on the same thread.
 */
static void reorder_deliver(struct sc23xx_dev *sdev,
			    struct sk_buff_head *deliver)
{
	struct sk_buff *skb;

	while ((skb = __skb_dequeue(deliver)))
		sc23xx_rx_now(sdev, skb);
}

static u16 reorder_offset(struct sc23xx_reorder_data *r, u16 seq_num)
{
	return (seq_num - r->seq_start) & SC23XX_SEQ_NUM_MASK;
}

static bool reorder_slot_used(struct sc23xx_reorder_slot *slot)
{
	return slot->complete || !list_empty(&slot->frames);
}

/* Release whatever the first slot holds and move the window by one. */
static void reorder_release_head(struct sc23xx_reorder_data *r,
				 struct sk_buff_head *deliver)
{
	struct sc23xx_reorder_slot *slot = &r->buf[r->buf_pos];
	struct sk_buff *skb, *tmp;

	if (reorder_slot_used(slot))
		r->used--;

	list_for_each_entry_safe(skb, tmp, &slot->frames, list) {
		skb_list_del_init(skb);
		__skb_queue_tail(deliver, skb);
	}
	slot->complete = false;

	r->seq_start = (r->seq_start + 1) & SC23XX_SEQ_NUM_MASK;
	r->buf_pos = (r->buf_pos + 1) % r->win_size;
}

static void reorder_release_complete(struct sc23xx_reorder_data *r,
				     struct sk_buff_head *deliver)
{
	while (r->buf[r->buf_pos].complete)
		reorder_release_head(r, deliver);
}

/* Give up on everything before @seq_num, then release what follows. */
static void reorder_skip_to(struct sc23xx_reorder_data *r, u16 seq_num,
			    struct sk_buff_head *deliver)
{
	u16 count = reorder_offset(r, seq_num);

	if (count >= SC23XX_SEQ_HALF_RANGE)
		return;

	while (count-- && r->used)
		reorder_release_head(r, deliver);

	/* The buffer is empty if the loop ended early. */
	if (!r->used)
		r->seq_start = seq_num;

	reorder_release_complete(r, deliver);
}

/*
 * The timer runs from the moment the window got stuck. Frames that queue up
 * behind the hole must not postpone it.
 */
static void reorder_update_timer(struct sc23xx_reorder_data *r, u16 old_start)
{
	if (!r->used)
		timer_delete(&r->timer);
	else if (!timer_pending(&r->timer) || r->seq_start != old_start)
		mod_timer(&r->timer, jiffies + SC23XX_BA_TIMEOUT);
}

/* @skb is NULL for a frame that the firmware consumed by itself. */
static void reorder_insert(struct sc23xx_reorder_data *r, struct sk_buff *skb,
			   u16 seq_num, bool last_msdu,
			   struct sk_buff_head *deliver)
{
	struct sc23xx_reorder_slot *slot;
	u16 offset, old_start;

	if (r->seq_start == SC23XX_SEQ_INVALID) {
		if (!skb)
			return;
		r->seq_start = (seq_num + !!last_msdu) & SC23XX_SEQ_NUM_MASK;
		__skb_queue_tail(deliver, skb);
		return;
	}

	old_start = r->seq_start;

	offset = reorder_offset(r, seq_num);
	if (offset >= SC23XX_SEQ_HALF_RANGE)
		goto drop;

	/* A frame ahead of the window moves it so that it becomes the last. */
	if (offset >= r->win_size) {
		reorder_skip_to(r, (seq_num - r->win_size + 1) &
				   SC23XX_SEQ_NUM_MASK, deliver);
		offset = reorder_offset(r, seq_num);
	}

	slot = &r->buf[(r->buf_pos + offset) % r->win_size];
	if (slot->complete)
		goto drop;

	if (!reorder_slot_used(slot))
		r->used++;
	if (skb) {
		INIT_LIST_HEAD(&skb->list);
		list_add_tail(&skb->list, &slot->frames);
	}
	slot->complete = last_msdu;

	reorder_release_complete(r, deliver);
	reorder_update_timer(r, old_start);
	return;

drop:
	wiphy_dbg(r->sdev->wiphy, "dropping old or duplicate frame 0x%03x\n",
		  seq_num);
	dev_kfree_skb_any(skb);
}

static void reorder_timeout(struct timer_list *t)
{
	struct sc23xx_reorder_data *r = timer_container_of(r, t, timer);
	struct sc23xx_dev *sdev = r->sdev;
	struct sk_buff_head deliver;
	u16 old_start;

	__skb_queue_head_init(&deliver);

	spin_lock_irq(&sdev->sta_lock);

	/* The session may be gone, or the window may have moved meanwhile. */
	if (!r->buf || !r->used || timer_pending(&r->timer))
		goto out;

	wiphy_dbg(sdev->wiphy, "timeout, RX frame 0x%03x lost\n",
		  r->seq_start);

	old_start = r->seq_start;
	while (!reorder_slot_used(&r->buf[r->buf_pos]))
		reorder_release_head(r, &deliver);
	/* This also gives up on the missing part of an incomplete A-MSDU. */
	reorder_release_head(r, &deliver);
	reorder_release_complete(r, &deliver);
	reorder_update_timer(r, old_start);

out:
	spin_unlock_irq(&sdev->sta_lock);

	reorder_deliver(sdev, &deliver);
}

/* End a session and release its frames. Called with sta_lock held. */
static void reorder_stop(struct sc23xx_reorder_data *r,
			 struct sk_buff_head *deliver)
{
	if (!r->buf)
		return;

	while (r->used)
		reorder_release_head(r, deliver);
	timer_shutdown(&r->timer);
	kfree(r->buf);
	r->buf = NULL;
}

/* Forget the sessions of a station that left. Called with sta_lock held. */
void sc23xx_reorder_purge(struct sc23xx_sta *sta)
{
	struct sk_buff_head frames;
	int tid;

	__skb_queue_head_init(&frames);
	for (tid = 0; tid < SC23XX_MAX_TID_NUM; tid++)
		reorder_stop(&sta->r[tid], &frames);
	__skb_queue_purge(&frames);
}

void sc23xx_rx_reorder(struct sc23xx_dev *sdev, struct sk_buff *skb)
{
	struct sc23xx_rx_data_hdr *hdr = (void *)skb->data;
	u16 flags_0, flags_1, seq_info, sta_lut_idx;
	struct sc23xx_reorder_data *r;
	struct sc23xx_sta *sta;
	struct sk_buff_head deliver;
	unsigned long flags;

	__skb_queue_head_init(&deliver);

	if (skb->len < sizeof(*hdr)) {
		wiphy_err(sdev->wiphy, "data packet too short\n");
		goto drop;
	}

	flags_0 = le16_to_cpu(hdr->flags_0);
	flags_1 = le16_to_cpu(hdr->flags_1);
	seq_info = le16_to_cpu(hdr->seq_info);

	wiphy_dbg(sdev->wiphy,
		  "msdu info: tid %d seqno 0x%03x flags 0x%04x%04x\n",
		  u16_get_bits(seq_info, SC23XX_RX_TID),
		  u16_get_bits(seq_info, SC23XX_RX_SEQ_NUM),
		  flags_1, flags_0);

	if ((flags_1 & SC23XX_RX_BROADCAST) ||
	    !(flags_1 & SC23XX_RX_QOS_FLAG)) {
		wiphy_dbg(sdev->wiphy,
			  "rx: broadcast, multicast or non-QoS frame\n");
		goto receive;
	}

	sta_lut_idx = u16_get_bits(flags_0, SC23XX_RX_STA_LUT_IDX);
	if (sta_lut_idx < SC23XX_STA_IDX_MIN ||
	    sta_lut_idx > SC23XX_STA_IDX_MAX) {
		wiphy_err(sdev->wiphy, "rx: STA index %d out of range\n",
			  sta_lut_idx);
		goto drop;
	}

	/*
	 * sta_lock is also taken by the reorder timer (softirq) and other paths
	 * with IRQs disabled; take it the same way here so the timer cannot fire
	 * on this CPU mid-section and self-deadlock. Released frames are queued
	 * on @deliver and pushed to the stack only after the unlock below —
	 * sc23xx_rx_now() must never run under sta_lock (netif_rx() drains the
	 * NET_RX softirq inline and re-enters sc23xx_tx_prepare(), which retakes
	 * sta_lock -> recursive deadlock).
	 */
	spin_lock_irqsave(&sdev->sta_lock, flags);

	sta = &sdev->sta[sta_lut_idx - SC23XX_STA_IDX_MIN];
	if (!sta->valid) {
		wiphy_dbg(sdev->wiphy, "rx: STA %d not found, dropping\n",
			  sta_lut_idx);
		spin_unlock_irqrestore(&sdev->sta_lock, flags);
		goto drop;
	}

	r = &sta->r[u16_get_bits(seq_info, SC23XX_RX_TID)];
	if (!r->buf) {
		wiphy_dbg(sdev->wiphy, "rx: no BA session, receiving\n");
		spin_unlock_irqrestore(&sdev->sta_lock, flags);
		goto receive;
	}

	reorder_insert(r, skb, u16_get_bits(seq_info, SC23XX_RX_SEQ_NUM),
		       u16_get_bits(flags_0, SC23XX_RX_LAST_MSDU), &deliver);

	spin_unlock_irqrestore(&sdev->sta_lock, flags);

	reorder_deliver(sdev, &deliver);

	return;

receive:
	sc23xx_rx_now(sdev, skb);
	return;

drop:
	dev_kfree_skb_any(skb);
}

void sc23xx_rx_addba_req(struct sc23xx_dev *sdev, u8 sta_lut_idx, u8 tid,
			 u16 win_start, u16 win_size)
{
	struct sc23xx_reorder_data *r;
	struct sc23xx_reorder_slot *reorder_buf;
	struct sk_buff_head deliver;
	struct sc23xx_sta *sta;
	int i, ret;

	wiphy_dbg(sdev->wiphy, "rx addba: sta %d tid %d: start 0x%03x size %u\n",
		  sta_lut_idx, tid, win_start, win_size);

	/*
	 * win_size and tid come straight from the firmware event. A zero or
	 * out-of-range win_size is fatal: reorder_buf_advance() does
	 * `buf_pos % win_size` and indexes buf[buf_pos], so win_size == 0 makes
	 * `% 0` (which does not trap on arm64) run the reorder loop off the end
	 * of the buffer forever while holding sta_lock -> hard, IRQs-off, all-
	 * CPU hang. kcalloc(0, ...) also returns ZERO_SIZE_PTR (not NULL), so
	 * the !reorder_buf check below would not catch it. Reject bad values;
	 * frames then take the no-BA path in sc23xx_rx_reorder.
	 */
	if (tid >= SC23XX_MAX_TID_NUM || win_size == 0 ||
	    win_size > SC23XX_MAX_BA_WIN_SIZE) {
		wiphy_err(sdev->wiphy,
			  "rx addba: bad tid %u / win_size %u, ignoring\n",
			  tid, win_size);
		return;
	}

	reorder_buf = kcalloc(win_size, sizeof(*reorder_buf), GFP_KERNEL);
	if (!reorder_buf)
		return;

	for (i = 0; i < win_size; i++)
		INIT_LIST_HEAD(&reorder_buf[i].frames);

	__skb_queue_head_init(&deliver);

	spin_lock_irq(&sdev->sta_lock);

	sta = &sdev->sta[sta_lut_idx - SC23XX_STA_IDX_MIN];
	if (sta->valid) {
		r = &sta->r[tid];
		reorder_stop(r, &deliver);

		/* The firmware provides a starting sequence number in
		 * win_start, but we cannot use it because this function runs
		 * from a delayed event handler. The starting position of the
		 * buffer has to be initialized when the first frame arrives
		 * after this handler is finished.
		 */
		r->seq_start = SC23XX_SEQ_INVALID;
		r->win_size = win_size;
		r->buf_pos = 0;
		r->used = 0;
		r->sdev = sdev;
		timer_setup(&r->timer, reorder_timeout, 0);
		r->buf = reorder_buf;
	} else {
		wiphy_err(sdev->wiphy, "addba for unknown sta %d\n",
			  sta_lut_idx);
		spin_unlock_irq(&sdev->sta_lock);
		kfree(reorder_buf);
		return;
	}

	spin_unlock_irq(&sdev->sta_lock);

	reorder_deliver(sdev, &deliver);

	ret = sc23xx_cmd_addba_rsp(sdev, sta, tid);
	if (ret)
		wiphy_err(sdev->wiphy, "failed to send addba rsp: %d\n", ret);
}

void sc23xx_rx_delba_req(struct sc23xx_dev *sdev, u8 sta_lut_idx, u8 tid)
{
	struct sk_buff_head deliver;

	wiphy_dbg(sdev->wiphy, "rx delba: sta %d tid %d\n", sta_lut_idx, tid);

	if (tid >= SC23XX_MAX_TID_NUM)
		return;

	__skb_queue_head_init(&deliver);

	spin_lock_irq(&sdev->sta_lock);
	reorder_stop(&sdev->sta[sta_lut_idx - SC23XX_STA_IDX_MIN].r[tid],
		     &deliver);
	spin_unlock_irq(&sdev->sta_lock);

	reorder_deliver(sdev, &deliver);
}

/*
 * The firmware reports the frames that the host will never get: the sender
 * gave up on everything before @seq_num (block-ack request), or the firmware
 * consumed the frame @seq_num by itself (@filtered). Without this, each of
 * them leaves a hole that only the timeout closes.
 */
void sc23xx_rx_ba_skip(struct sc23xx_dev *sdev, u8 sta_lut_idx, u8 tid,
		       u16 seq_num, bool filtered)
{
	struct sc23xx_reorder_data *r;
	struct sk_buff_head deliver;
	u16 old_start;

	if (tid >= SC23XX_MAX_TID_NUM)
		return;

	seq_num &= SC23XX_SEQ_NUM_MASK;
	__skb_queue_head_init(&deliver);

	spin_lock_irq(&sdev->sta_lock);
	r = &sdev->sta[sta_lut_idx - SC23XX_STA_IDX_MIN].r[tid];
	if (r->buf && filtered) {
		reorder_insert(r, NULL, seq_num, true, &deliver);
	} else if (r->buf && r->seq_start != SC23XX_SEQ_INVALID) {
		old_start = r->seq_start;
		reorder_skip_to(r, seq_num, &deliver);
		reorder_update_timer(r, old_start);
	}
	spin_unlock_irq(&sdev->sta_lock);

	reorder_deliver(sdev, &deliver);
}
