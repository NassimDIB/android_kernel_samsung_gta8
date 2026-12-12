// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Otto Pflüger
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/of.h>

#include "rpmsg_internal.h"
#include "sprd_sipc.h"

enum {
	SBUF_CMD_INIT = 1,
	SBUF_DONE_INIT = 2,
};

enum {
	SBUF_EVENT_WRPTR = 1,
	SBUF_EVENT_RDPTR = 2,
};

struct sbuf_buffer_info {
	__le32 addr;
	__le32 size;
	__le32 rdptr;
	__le32 wrptr;
} __packed;

struct sbuf_ring_header {
	struct sbuf_buffer_info tx;
	struct sbuf_buffer_info rx;
} __packed;

struct sbuf_smem_header {
	__le32 num_rings;
	struct sbuf_ring_header rings[];
} __packed;

struct sipc_sbuf;

/*
 * One endpoint of the pipe, as described by a sub-node of the channel: the
 * ring it receives from and the ring it sends to. The endpoint state lives
 * here, with the lifetime of the channel, rather than in the rpmsg device
 * registered for the sub-node: an endpoint can then be looked up by name or
 * address whether or not that device is registered yet, which is what the
 * probe of a driver bound to this or to a sibling device does.
 */
struct sipc_sbuf_buffer {
	struct sipc_queued_message rd_event;
	struct sipc_queued_message wr_event;

	struct sipc_sbuf *sbuf;
	struct device_node *node;
	struct rpmsg_device *rpdev;

	char name[RPMSG_NAME_SIZE];
	u32 src;
	u32 dst;

	/* @present, @in_use and the callback of @ept */
	spinlock_t ept_lock;
	bool present;
	bool in_use;
	struct rpmsg_endpoint ept;

	spinlock_t tx_lock;
	wait_queue_head_t tx_wait;
};

struct sipc_sbuf_device {
	struct rpmsg_device rpdev;
	struct sipc_sbuf_buffer *buf;
};

struct sipc_sbuf {
	struct device dev;
	struct sipc_channel *channel;

	struct sipc_sbuf_buffer *buffers;
	u32 num_buffers;

	struct rpmsg_device *ctrldev;

	/* the receive side of all rings, and @rx_bounce */
	spinlock_t rx_lock;
	void *rx_bounce;
	void *smem_virt;
	dma_addr_t smem_addr;
	u32 smem_size;
	u32 tx_buf_size;
	u32 rx_buf_size;
};

#define rpdev_to_sbuf_device(d) container_of(d, struct sipc_sbuf_device, rpdev)
#define ept_to_sbuf_buffer(e) container_of(e, struct sipc_sbuf_buffer, ept)

static void sipc_sbuf_destroy_ept(struct rpmsg_endpoint *ept)
{
	struct sipc_sbuf_buffer *buf = ept_to_sbuf_buffer(ept);
	unsigned long flags;

	spin_lock_irqsave(&buf->ept_lock, flags);
	buf->in_use = false;
	spin_unlock_irqrestore(&buf->ept_lock, flags);
}

static int __sipc_sbuf_send(struct sipc_sbuf_buffer *buf, const void *data,
			    int total, bool wait)
{
	struct sipc_sbuf *sbuf = buf->sbuf;
	struct sipc_channel *channel = sbuf->channel;
	struct sbuf_smem_header *hdr = sbuf->smem_virt;
	struct sbuf_ring_header *ring = &hdr->rings[buf->dst];
	ktime_t timeout = ktime_add_us(ktime_get(), 15000000);
	u32 pos, offset, taillen;
	unsigned long flags;
	void *fifo;

	if (total <= 0 || total > sbuf->tx_buf_size)
		return -EINVAL;

	if (wait) {
		int ret = wait_for_completion_interruptible_timeout(&channel->remote_init,
								    15 * HZ);
		if (ret < 0)
			return ret;
		if (!ret)
			return -ETIMEDOUT;
	} else if (!completion_done(&channel->remote_init)) {
		return -EAGAIN;
	}

	if (!test_bit(SIPC_REMOTE_OPEN, &channel->state))
		return -EPIPE;

	spin_lock_irqsave(&buf->tx_lock, flags);
	pos = readl(&ring->tx.wrptr);
	while (pos - readl(&ring->tx.rdptr) + total > sbuf->tx_buf_size) {
		spin_unlock_irqrestore(&buf->tx_lock, flags);

		if (!wait)
			return -EAGAIN;
		/*
		 * The remote processor only sends RDPTR events when the FIFO
		 * is completely full, so busy-polling is needed here since
		 * the rpmsg API does not allow partial writes.
		 */
		if (ktime_compare(ktime_get(), timeout) > 0)
			return -ETIMEDOUT;

		usleep_range(10000, 100000);

		spin_lock_irqsave(&buf->tx_lock, flags);
		pos = readl(&ring->tx.wrptr);
	}

	fifo = sbuf->smem_virt + readl(&ring->tx.addr) - sbuf->smem_addr;
	offset = pos % sbuf->tx_buf_size;
	taillen = min_t(u32, total, sbuf->tx_buf_size - offset);

	memcpy_toio(fifo + offset, data, taillen);
	memcpy_toio(fifo, data + taillen, total - taillen);

	pos += total;
	writel(pos, &ring->tx.wrptr);

	sipc_queue(channel->sipc, &buf->wr_event);

	spin_unlock_irqrestore(&buf->tx_lock, flags);

	return 0;
}

static int sipc_sbuf_send(struct rpmsg_endpoint *ept, void *data, int len)
{
	return __sipc_sbuf_send(ept_to_sbuf_buffer(ept), data, len, true);
}

static int sipc_sbuf_sendto(struct rpmsg_endpoint *ept, void *data,
			    int len, u32 dst)
{
	return __sipc_sbuf_send(ept_to_sbuf_buffer(ept), data, len, true);
}

static int sipc_sbuf_trysend(struct rpmsg_endpoint *ept, void *data, int len)
{
	return __sipc_sbuf_send(ept_to_sbuf_buffer(ept), data, len, false);
}

static int sipc_sbuf_trysendto(struct rpmsg_endpoint *ept, void *data,
			       int len, u32 dst)
{
	return __sipc_sbuf_send(ept_to_sbuf_buffer(ept), data, len, false);
}

static __poll_t sipc_sbuf_poll(struct rpmsg_endpoint *ept,
			       struct file *filp, poll_table *wait)
{
	struct sipc_sbuf_buffer *buf = ept_to_sbuf_buffer(ept);
	struct sbuf_smem_header *hdr = buf->sbuf->smem_virt;
	struct sbuf_ring_header *ring = &hdr->rings[buf->dst];

	poll_wait(filp, &buf->tx_wait, wait);

	/*
	 * The remote side does not send any RDPTR events when the FIFO is
	 * not full, so we can only check whether the FIFO is full here.
	 * If not enough space is available, trysend() will return -EAGAIN.
	 * Unfortunately, this may cause busy loops if the FIFO is only
	 * partially full.
	 */
	if ((readl(&ring->tx.wrptr) - readl(&ring->tx.rdptr)) < buf->sbuf->tx_buf_size)
		return EPOLLOUT | EPOLLWRNORM;

	return 0;
}

static ssize_t sipc_sbuf_get_mtu(struct rpmsg_endpoint *ept)
{
	return ept_to_sbuf_buffer(ept)->sbuf->tx_buf_size;
}

static const struct rpmsg_endpoint_ops sipc_sbuf_endpoint_ops = {
	.destroy_ept = sipc_sbuf_destroy_ept,
	.send = sipc_sbuf_send,
	.sendto = sipc_sbuf_sendto,
	.trysend = sipc_sbuf_trysend,
	.trysendto = sipc_sbuf_trysendto,
	.poll = sipc_sbuf_poll,
	.get_mtu = sipc_sbuf_get_mtu,
};

/*
 * Hand what the ring of buffer @id holds to its endpoint. Called from the
 * mailbox when the remote reports a write, and from process context when an
 * endpoint comes into use and finds data waiting; @rx_lock keeps the two from
 * consuming the same bytes and from sharing the bounce buffer. The endpoint
 * callback runs in atomic context in both cases.
 */
static bool sipc_sbuf_try_rx(struct sipc_sbuf *sbuf, int id)
{
	struct sipc_channel *channel = sbuf->channel;
	struct sipc_sbuf_buffer *buf = &sbuf->buffers[id];
	struct sbuf_smem_header *hdr = sbuf->smem_virt;
	struct sbuf_ring_header *ring = &hdr->rings[id];
	u32 pos, offset, taillen, total;
	unsigned long flags;
	bool done = false;
	void *fifo;

	spin_lock_irqsave(&sbuf->rx_lock, flags);

	pos = readl(&ring->rx.rdptr);
	total = readl(&ring->rx.wrptr) - pos;
	if (total == 0)
		goto out;

	dev_dbg(&sbuf->dev, "rx %08x len %08x in fifo %d\n", pos, total, id);

	if (total > sbuf->rx_buf_size) {
		dev_err(&sbuf->dev, "FIFO %d overrun\n", id);
		writel(readl(&ring->rx.wrptr), &ring->rx.rdptr);
		sipc_queue(channel->sipc, &buf->rd_event);
		goto out;
	}

	fifo = sbuf->smem_virt + (readl(&ring->rx.addr) - sbuf->smem_addr);
	offset = pos % sbuf->rx_buf_size;
	taillen = min(total, sbuf->rx_buf_size - offset);

	spin_lock(&buf->ept_lock);
	if (!buf->in_use) {
		spin_unlock(&buf->ept_lock);
		dev_dbg(&sbuf->dev, "not ready to receive data from %d\n", id);
		goto out;
	}

	memcpy_fromio(sbuf->rx_bounce, fifo + offset, taillen);
	memcpy_fromio(sbuf->rx_bounce + taillen, fifo, total - taillen);
	buf->ept.cb(buf->ept.rpdev, sbuf->rx_bounce, total, buf->ept.priv, id);
	spin_unlock(&buf->ept_lock);

	writel(pos + total, &ring->rx.rdptr);
	/*
	 * If the remote side has written more data to the FIFO and does not
	 * see the rdptr update, it will not send another wrptr event. Ensure
	 * that the receiving loop may only exit when all writes to rdptr are
	 * seen by the remote side.
	 */
	mb();

	/* If the FIFO was full, tell the remote side to continue writing */
	if (readl(&ring->rx.wrptr) - pos >= sbuf->rx_buf_size)
		sipc_queue(channel->sipc, &buf->rd_event);

	done = true;
out:
	spin_unlock_irqrestore(&sbuf->rx_lock, flags);

	return done;
}

static bool sipc_sbuf_buffer_matches(struct sipc_sbuf_buffer *buf,
				     struct rpmsg_channel_info *chinfo)
{
	return chinfo->dst == buf->dst || chinfo->src == buf->src ||
	       !strncmp(chinfo->name, buf->name, RPMSG_NAME_SIZE);
}

/*
 * @own is the buffer of the device the endpoint is created on, if it has one.
 * It is tried first, so that the default endpoint of a device never depends
 * on a lookup; any other endpoint of the pipe is then found by name or
 * address among the buffers the device tree describes.
 */
static struct rpmsg_endpoint *
__sipc_sbuf_create_ept(struct sipc_sbuf *sbuf, struct sipc_sbuf_buffer *own,
		       struct rpmsg_device *rpdev,
		       rpmsg_rx_cb_t cb, void *priv,
		       struct rpmsg_channel_info *chinfo)
{
	struct rpmsg_driver *rpdrv = to_rpmsg_driver(rpdev->dev.driver);
	struct sipc_sbuf_buffer *buf = NULL;
	struct rpmsg_endpoint *ept;
	unsigned long flags;
	int id;

	if (own && sipc_sbuf_buffer_matches(own, chinfo)) {
		buf = own;
	} else {
		for (id = 0; id < sbuf->num_buffers; id++) {
			if (sbuf->buffers[id].present &&
			    sipc_sbuf_buffer_matches(&sbuf->buffers[id], chinfo)) {
				buf = &sbuf->buffers[id];
				break;
			}
		}
	}

	if (!buf) {
		dev_err(&sbuf->dev, "channel %d/%d/%s not found\n",
			chinfo->dst, chinfo->src, chinfo->name);
		return NULL;
	}

	/* We only allow predefined source/destination combinations. */
	if (chinfo->src == RPMSG_ADDR_ANY)
		chinfo->src = buf->src;
	else if (chinfo->src != buf->src)
		return NULL;

	if (chinfo->dst == RPMSG_ADDR_ANY)
		chinfo->dst = buf->dst;
	else if (chinfo->dst != buf->dst)
		return NULL;

	spin_lock_irqsave(&buf->ept_lock, flags);

	if (!buf->present) {
		spin_unlock_irqrestore(&buf->ept_lock, flags);
		return NULL;
	}

	if (buf->in_use) {
		dev_err(&sbuf->dev, "channel %d is in use\n", chinfo->src);
		spin_unlock_irqrestore(&buf->ept_lock, flags);
		return NULL;
	}

	ept = &buf->ept;
	ept->rpdev = rpdev;
	ept->cb = cb;
	ept->priv = priv;
	ept->ops = &sipc_sbuf_endpoint_ops;
	ept->addr = chinfo->src;
	buf->in_use = true;

	spin_unlock_irqrestore(&buf->ept_lock, flags);

	/*
	 * Detect if announce_create() will be called for this device, which
	 * is the case if this is the default endpoint of the device and the
	 * driver provides a default callback. If not, receive all buffered
	 * data on the endpoint as soon as it is created.
	 */
	if (buf != own || !rpdrv || !rpdrv->callback) {
		while (sipc_sbuf_try_rx(sbuf, buf->src))
			;
	}

	return ept;
}

static struct rpmsg_endpoint *
sipc_sbuf_create_ept(struct rpmsg_device *rpdev,
		     rpmsg_rx_cb_t cb, void *priv,
		     struct rpmsg_channel_info chinfo)
{
	struct sipc_sbuf_device *sdev = rpdev_to_sbuf_device(rpdev);

	return __sipc_sbuf_create_ept(sdev->buf->sbuf, sdev->buf, rpdev, cb,
				      priv, &chinfo);
}

static int sipc_sbuf_announce_create(struct rpmsg_device *rpdev)
{
	struct sipc_sbuf_device *sdev = rpdev_to_sbuf_device(rpdev);

	/* Receive buffered data */
	while (sipc_sbuf_try_rx(sdev->buf->sbuf, sdev->buf->src))
		;

	return 0;
}

static const struct rpmsg_device_ops sipc_sbuf_rpdev_ops = {
	.create_ept = sipc_sbuf_create_ept,
	.announce_create = sipc_sbuf_announce_create,
};

static struct rpmsg_endpoint *
sipc_sbuf_ctrl_create_ept(struct rpmsg_device *rpdev,
			  rpmsg_rx_cb_t cb, void *priv,
			  struct rpmsg_channel_info chinfo)
{
	struct sipc_sbuf *sbuf =
		container_of(rpdev->dev.parent, struct sipc_sbuf, dev);

	return __sipc_sbuf_create_ept(sbuf, NULL, rpdev, cb, priv, &chinfo);
}

static const struct rpmsg_device_ops sipc_sbuf_ctrldev_ops = {
	.create_ept = sipc_sbuf_ctrl_create_ept,
};

static void sipc_sbuf_rpdev_release(struct device *dev)
{
	struct rpmsg_device *rpdev = to_rpmsg_device(dev);
	struct sipc_sbuf_device *sdev = rpdev_to_sbuf_device(rpdev);

	kfree(rpdev->driver_override);
	kfree(sdev);
}

/* @id is the ring the remote has read from, the one endpoints send to */
static void sipc_sbuf_tx_avail_notify(struct sipc_sbuf *sbuf, int id)
{
	int i;

	for (i = 0; i < sbuf->num_buffers; i++)
		if (sbuf->buffers[i].dst == id)
			wake_up_interruptible_all(&sbuf->buffers[i].tx_wait);
}

static void sipc_sbuf_rx_msg(struct sipc_channel *channel, u8 type, u16 cmd, u32 value)
{
	struct sipc_sbuf *sbuf = channel->priv;

	if (type == SMSG_TYPE_CMD) {
		if (cmd != SBUF_CMD_INIT) {
			dev_warn(&sbuf->dev, "unexpected command %04x\n", cmd);
			return;
		}
		sipc_send(channel, SMSG_TYPE_DONE, SBUF_DONE_INIT, sbuf->smem_addr);
		complete_all(&channel->remote_init);
		dev_info(&sbuf->dev, "initialized by remote, %u ring(s) at %pad\n",
			 sbuf->num_buffers, &sbuf->smem_addr);
		return;
	}

	if (type != SMSG_TYPE_EVENT) {
		dev_warn(&sbuf->dev, "unexpected message type %02x\n", type);
		return;
	}

	if (value >= sbuf->num_buffers) {
		dev_warn(&sbuf->dev, "unexpected buffer ID %d\n", value);
		return;
	}

	switch (cmd) {
	case SBUF_EVENT_WRPTR:
		/* Continue receiving until read/write pointers meet */
		while (sipc_sbuf_try_rx(sbuf, value))
			;
		break;
	case SBUF_EVENT_RDPTR:
		sipc_sbuf_tx_avail_notify(sbuf, value);
		break;
	default:
		dev_warn(&sbuf->dev, "unexpected event %04x\n", cmd);
		break;
	}
}

static void sipc_sbuf_release_ctrldev(struct device *dev)
{
	struct rpmsg_device *rpdev = to_rpmsg_device(dev);

	kfree(rpdev);
}

static int sipc_sbuf_create_ctrldev(struct sipc_sbuf *sbuf)
{
	struct rpmsg_device *rpdev;
	int ret;

	rpdev = kzalloc_obj(*rpdev, GFP_KERNEL);
	if (!rpdev)
		return -ENOMEM;

	rpdev->ops = &sipc_sbuf_ctrldev_ops;
	rpdev->dev.parent = &sbuf->dev;
	rpdev->dev.release = sipc_sbuf_release_ctrldev;

	ret = rpmsg_ctrldev_register_device(rpdev);
	if (ret)
		return ret;

	sbuf->ctrldev = rpdev;

	return 0;
}

static void sipc_sbuf_unregister_devs(struct sipc_sbuf *sbuf)
{
	struct sipc_sbuf_buffer *buf;
	unsigned long flags;
	int id;

	/* Unbinding the drivers destroys the endpoints they hold */
	for (id = 0; id < sbuf->num_buffers; id++) {
		buf = &sbuf->buffers[id];
		if (buf->rpdev) {
			device_unregister(&buf->rpdev->dev);
			buf->rpdev = NULL;
		}
	}

	for (id = 0; id < sbuf->num_buffers; id++) {
		buf = &sbuf->buffers[id];

		spin_lock_irqsave(&buf->ept_lock, flags);
		buf->present = false;
		buf->in_use = false;
		spin_unlock_irqrestore(&buf->ept_lock, flags);

		of_node_put(buf->node);
		buf->node = NULL;
	}
}

static int sipc_sbuf_open(struct sipc_channel *channel)
{
	struct sipc_sbuf *sbuf = channel->priv;
	struct sipc_sbuf_device *sdev;
	struct sipc_sbuf_buffer *buf;
	struct rpmsg_device *rpdev;
	struct device_node *child;
	unsigned long flags;
	u32 rx_id, tx_id;
	const char *name;
	int id, ret;

	/*
	 * Describe every endpoint of the pipe before the first device is
	 * registered: registering a device probes its driver at once when
	 * that driver is already there, and the probe creates endpoints.
	 */
	for_each_available_child_of_node(channel->node, child) {
		ret = of_property_read_u32_index(child, "reg", 0, &rx_id);
		if (ret) {
			dev_warn(&sbuf->dev, "%pOF: cannot read reg property\n", child);
			continue;
		}

		ret = of_property_read_u32_index(child, "reg", 1, &tx_id);
		if (ret)
			tx_id = rx_id;

		if (rx_id >= sbuf->num_buffers || tx_id >= sbuf->num_buffers) {
			dev_warn(&sbuf->dev, "%pOF: buffer ID out of range\n", child);
			continue;
		}

		ret = of_property_read_string(child, "sprd,channel-name", &name);
		if (ret) {
			dev_warn(&sbuf->dev, "%pOF: cannot read channel name\n", child);
			continue;
		}

		buf = &sbuf->buffers[rx_id];
		if (buf->present) {
			dev_warn(&sbuf->dev, "%pOF: buffer %u already described\n",
				 child, rx_id);
			continue;
		}

		strscpy_pad(buf->name, name, RPMSG_NAME_SIZE);
		buf->src = rx_id;
		buf->dst = tx_id;
		buf->node = of_node_get(child);

		spin_lock_irqsave(&buf->ept_lock, flags);
		buf->in_use = false;
		buf->present = true;
		spin_unlock_irqrestore(&buf->ept_lock, flags);
	}

	for (id = 0; id < sbuf->num_buffers; id++) {
		buf = &sbuf->buffers[id];
		if (!buf->present)
			continue;

		sdev = kzalloc_obj(*sdev, GFP_KERNEL);
		if (!sdev) {
			ret = -ENOMEM;
			goto unregister;
		}

		sdev->buf = buf;

		rpdev = &sdev->rpdev;
		strscpy_pad(rpdev->id.name, buf->name, RPMSG_NAME_SIZE);
		rpdev->src = buf->src;
		rpdev->dst = buf->dst;
		rpdev->ops = &sipc_sbuf_rpdev_ops;

		rpdev->dev.of_node = buf->node;
		rpdev->dev.parent = &sbuf->dev;
		rpdev->dev.release = sipc_sbuf_rpdev_release;

		ret = rpmsg_register_device(rpdev);
		if (ret) {
			dev_err(&sbuf->dev, "failed to register %u/%u\n",
				buf->src, buf->dst);
			/* rpmsg_register_device calls put_device on error */
			continue;
		}

		buf->rpdev = rpdev;
	}

	ret = sipc_sbuf_create_ctrldev(sbuf);
	if (ret)
		dev_err(&sbuf->dev, "failed to register ctrldev: %d\n", ret);

	return 0;

unregister:
	sipc_sbuf_unregister_devs(sbuf);
	return ret;
}

static void sipc_sbuf_close(struct sipc_channel *channel)
{
	struct sipc_sbuf *sbuf = channel->priv;

	if (sbuf->ctrldev) {
		device_unregister(&sbuf->ctrldev->dev);
		sbuf->ctrldev = NULL;
	}

	sipc_sbuf_unregister_devs(sbuf);
}

static void sipc_sbuf_free(struct sipc_channel *channel)
{
	struct sipc_sbuf *sbuf = channel->priv;
	int id;

	for (id = 0; id < sbuf->num_buffers; id++) {
		sipc_cancel(channel->sipc, &sbuf->buffers[id].rd_event);
		sipc_cancel(channel->sipc, &sbuf->buffers[id].wr_event);
	}

	device_unregister(&sbuf->dev);
}

static void sipc_sbuf_release(struct device *dev)
{
	struct sipc_sbuf *sbuf = container_of(dev, struct sipc_sbuf, dev);

	dma_free_coherent(sbuf->dev.parent, sbuf->smem_size, sbuf->smem_virt, sbuf->smem_addr);
	kfree(sbuf->rx_bounce);
	kfree(sbuf->buffers);
	kfree(sbuf);
}

struct sipc_channel_ops sipc_sbuf_ops = {
	.rx = sipc_sbuf_rx_msg,
	.open = sipc_sbuf_open,
	.close = sipc_sbuf_close,
	.free = sipc_sbuf_free,
};

static ssize_t sbuf_channel_name_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct sipc_sbuf *sbuf = container_of(dev, struct sipc_sbuf, dev);

	return sysfs_emit(buf, "%s\n", sbuf->channel->name);
}
static DEVICE_ATTR_RO(sbuf_channel_name);

static struct attribute *sipc_sbuf_attrs[] = {
	&dev_attr_sbuf_channel_name.attr,
	NULL
};
ATTRIBUTE_GROUPS(sipc_sbuf);

int sipc_sbuf_init(struct sipc_channel *channel)
{
	u32 buf_addr, tx_buf_size, rx_buf_size;
	struct sbuf_ring_header *ring;
	struct sbuf_smem_header *hdr;
	struct sipc_sbuf *sbuf;
	int i, ret;

	sbuf = kzalloc_obj(*sbuf, GFP_KERNEL);
	if (!sbuf)
		return -ENOMEM;

	device_initialize(&sbuf->dev);
	sbuf->dev.parent = channel->parent;
	sbuf->dev.release = sipc_sbuf_release;
	sbuf->dev.of_node = channel->node;
	sbuf->dev.groups = sipc_sbuf_groups;
	dev_set_name(&sbuf->dev, "%s.%d.sbuf", dev_name(sbuf->dev.parent), channel->id);
	sbuf->channel = channel;
	channel->priv = sbuf;

	spin_lock_init(&sbuf->rx_lock);

	ret = of_property_read_u32(channel->node, "sprd,tx-buf-size", &tx_buf_size);
	ret |= of_property_read_u32(channel->node, "sprd,rx-buf-size", &rx_buf_size);
	if (ret) {
		dev_err(&sbuf->dev, "invalid or missing sbuf properties\n");
		put_device(&sbuf->dev);
		return -EINVAL;
	}

	ret = of_property_read_u32(channel->node, "sprd,num-buffers", &sbuf->num_buffers);
	if (ret || !sbuf->num_buffers)
		sbuf->num_buffers = 1;

	sbuf->buffers = kzalloc_objs(*sbuf->buffers, sbuf->num_buffers, GFP_KERNEL);
	if (!sbuf->buffers) {
		put_device(&sbuf->dev);
		return -ENOMEM;
	}

	for (i = 0; i < sbuf->num_buffers; i++) {
		sipc_init_message(&sbuf->buffers[i].rd_event, channel,
				  SMSG_TYPE_EVENT, SBUF_EVENT_RDPTR, i);
		sipc_init_message(&sbuf->buffers[i].wr_event, channel,
				  SMSG_TYPE_EVENT, SBUF_EVENT_WRPTR, i);
		sbuf->buffers[i].sbuf = sbuf;
		sbuf->buffers[i].src = i;
		sbuf->buffers[i].dst = i;
		spin_lock_init(&sbuf->buffers[i].ept_lock);
		spin_lock_init(&sbuf->buffers[i].tx_lock);
		init_waitqueue_head(&sbuf->buffers[i].tx_wait);
	}

	sbuf->rx_bounce = kmalloc(rx_buf_size, GFP_KERNEL);
	if (!sbuf->rx_bounce) {
		put_device(&sbuf->dev);
		return -ENOMEM;
	}

	sbuf->smem_size = sizeof(struct sbuf_smem_header) +
			  sizeof(struct sbuf_ring_header) * sbuf->num_buffers +
			  (tx_buf_size + rx_buf_size) * sbuf->num_buffers;

	sbuf->smem_virt = dma_alloc_coherent(sbuf->dev.parent, sbuf->smem_size,
					     &sbuf->smem_addr, GFP_KERNEL);
	if (!sbuf->smem_virt) {
		put_device(&sbuf->dev);
		return -ENOMEM;
	}

	sbuf->tx_buf_size = tx_buf_size;
	sbuf->rx_buf_size = rx_buf_size;

	hdr = sbuf->smem_virt;
	writel(sbuf->num_buffers, &hdr->num_rings);
	buf_addr = sbuf->smem_addr + sizeof(struct sbuf_smem_header) +
		   sizeof(struct sbuf_ring_header) * sbuf->num_buffers;

	for (i = 0, ring = hdr->rings; i < sbuf->num_buffers; i++, ring++) {
		writel(buf_addr, &ring->tx.addr);
		writel(tx_buf_size, &ring->tx.size);
		writel(0, &ring->tx.rdptr);
		writel(0, &ring->tx.wrptr);
		buf_addr += tx_buf_size;
		writel(buf_addr, &ring->rx.addr);
		writel(rx_buf_size, &ring->rx.size);
		writel(0, &ring->rx.rdptr);
		writel(0, &ring->rx.wrptr);
		buf_addr += rx_buf_size;
	}

	ret = device_add(&sbuf->dev);
	if (ret) {
		put_device(&sbuf->dev);
		return ret;
	}

	channel->ops = &sipc_sbuf_ops;

	return 0;
}
