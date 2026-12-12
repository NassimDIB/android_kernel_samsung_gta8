// SPDX-License-Identifier: GPL-2.0
/*
 * Character device over a Spreadtrum SIPC byte stream
 *
 * Vendor user space reaches some coprocessor streams through a device node
 * named after the stream, which the vendor kernel creates with its "spipe"
 * driver. Here a stream is an rpmsg device; this driver gives the ones listed
 * below the same node, with plain read, write and poll.
 */

#include <linux/kfifo.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/rpmsg.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define SIPC_PIPE_FIFO_SIZE	SZ_128K
#define SIPC_PIPE_TX_CHUNK	SZ_4K

struct sipc_pipe {
	struct kref ref;
	struct miscdevice misc;
	struct device *dev;
	/* rpdev is NULL once the stream is gone; taken for every send */
	struct mutex tx_lock;
	struct rpmsg_device *rpdev;
	/* one reader at a time, the callback is the only writer */
	struct mutex rx_lock;
	spinlock_t fifo_lock;
	struct kfifo fifo;
	wait_queue_head_t rx_wait;
	unsigned long rx_bytes;
	unsigned long rx_dropped;
	unsigned long tx_bytes;
};

static void sipc_pipe_release_ref(struct kref *ref)
{
	struct sipc_pipe *pipe = container_of(ref, struct sipc_pipe, ref);

	kfifo_free(&pipe->fifo);
	kfree(pipe);
}

static int sipc_pipe_cb(struct rpmsg_device *rpdev, void *data, int len,
			void *priv, u32 src)
{
	struct sipc_pipe *pipe = dev_get_drvdata(&rpdev->dev);
	unsigned long flags;
	unsigned int in;

	if (!pipe)
		return 0;

	spin_lock_irqsave(&pipe->fifo_lock, flags);
	in = kfifo_in(&pipe->fifo, data, len);
	pipe->rx_bytes += in;
	pipe->rx_dropped += len - in;
	spin_unlock_irqrestore(&pipe->fifo_lock, flags);

	wake_up_interruptible(&pipe->rx_wait);

	return 0;
}

static struct sipc_pipe *sipc_pipe_from_file(struct file *filp)
{
	return filp->private_data;
}

static int sipc_pipe_open(struct inode *inode, struct file *filp)
{
	/* misc_open() left the miscdevice in private_data */
	struct miscdevice *misc = filp->private_data;
	struct sipc_pipe *pipe = container_of(misc, struct sipc_pipe, misc);

	kref_get(&pipe->ref);
	filp->private_data = pipe;

	return nonseekable_open(inode, filp);
}

static int sipc_pipe_release(struct inode *inode, struct file *filp)
{
	struct sipc_pipe *pipe = sipc_pipe_from_file(filp);

	kref_put(&pipe->ref, sipc_pipe_release_ref);

	return 0;
}

static ssize_t sipc_pipe_read(struct file *filp, char __user *buf,
			      size_t count, loff_t *pos)
{
	struct sipc_pipe *pipe = sipc_pipe_from_file(filp);
	unsigned int copied;
	int ret;

	if (!count)
		return 0;

	while (kfifo_is_empty(&pipe->fifo)) {
		if (filp->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(pipe->rx_wait,
					       !kfifo_is_empty(&pipe->fifo));
		if (ret)
			return ret;
	}

	ret = mutex_lock_interruptible(&pipe->rx_lock);
	if (ret)
		return ret;
	ret = kfifo_to_user(&pipe->fifo, buf, count, &copied);
	mutex_unlock(&pipe->rx_lock);

	return ret ? ret : copied;
}

static ssize_t sipc_pipe_write(struct file *filp, const char __user *buf,
			       size_t count, loff_t *pos)
{
	struct sipc_pipe *pipe = sipc_pipe_from_file(filp);
	size_t done = 0;
	void *chunk;
	int ret = 0;

	chunk = kmalloc(SIPC_PIPE_TX_CHUNK, GFP_KERNEL);
	if (!chunk)
		return -ENOMEM;

	while (done < count) {
		size_t n = min_t(size_t, count - done, SIPC_PIPE_TX_CHUNK);

		if (copy_from_user(chunk, buf + done, n)) {
			ret = -EFAULT;
			break;
		}

		ret = mutex_lock_interruptible(&pipe->tx_lock);
		if (ret)
			break;
		if (!pipe->rpdev)
			ret = -EPIPE;
		else if (filp->f_flags & O_NONBLOCK)
			ret = rpmsg_trysend(pipe->rpdev->ept, chunk, n);
		else
			ret = rpmsg_send(pipe->rpdev->ept, chunk, n);
		if (!ret)
			pipe->tx_bytes += n;
		mutex_unlock(&pipe->tx_lock);
		if (ret)
			break;

		done += n;
	}

	kfree(chunk);

	if (done)
		return done;
	if (ret == -ENOMEM)
		ret = -EAGAIN;

	return ret;
}

static __poll_t sipc_pipe_poll(struct file *filp, poll_table *wait)
{
	struct sipc_pipe *pipe = sipc_pipe_from_file(filp);
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(filp, &pipe->rx_wait, wait);

	if (!kfifo_is_empty(&pipe->fifo))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (!READ_ONCE(pipe->rpdev))
		mask |= EPOLLHUP;

	return mask;
}

static const struct file_operations sipc_pipe_fops = {
	.owner = THIS_MODULE,
	.open = sipc_pipe_open,
	.release = sipc_pipe_release,
	.read = sipc_pipe_read,
	.write = sipc_pipe_write,
	.poll = sipc_pipe_poll,
};

static int sipc_pipe_probe(struct rpmsg_device *rpdev)
{
	struct sipc_pipe *pipe;
	int ret;

	pipe = kzalloc(sizeof(*pipe), GFP_KERNEL);
	if (!pipe)
		return -ENOMEM;

	ret = kfifo_alloc(&pipe->fifo, SIPC_PIPE_FIFO_SIZE, GFP_KERNEL);
	if (ret) {
		kfree(pipe);
		return ret;
	}

	kref_init(&pipe->ref);
	mutex_init(&pipe->tx_lock);
	mutex_init(&pipe->rx_lock);
	spin_lock_init(&pipe->fifo_lock);
	init_waitqueue_head(&pipe->rx_wait);
	pipe->dev = &rpdev->dev;
	pipe->rpdev = rpdev;

	pipe->misc.minor = MISC_DYNAMIC_MINOR;
	pipe->misc.name = rpdev->id.name;
	pipe->misc.fops = &sipc_pipe_fops;
	pipe->misc.parent = &rpdev->dev;

	dev_set_drvdata(&rpdev->dev, pipe);

	ret = misc_register(&pipe->misc);
	if (ret) {
		dev_set_drvdata(&rpdev->dev, NULL);
		kref_put(&pipe->ref, sipc_pipe_release_ref);
		return ret;
	}

	dev_info(&rpdev->dev, "stream available as /dev/%s\n", pipe->misc.name);

	return 0;
}

static void sipc_pipe_remove(struct rpmsg_device *rpdev)
{
	struct sipc_pipe *pipe = dev_get_drvdata(&rpdev->dev);

	dev_info(&rpdev->dev, "stream closed: %lu byte(s) in, %lu dropped, %lu out\n",
		 pipe->rx_bytes, pipe->rx_dropped, pipe->tx_bytes);

	misc_deregister(&pipe->misc);

	mutex_lock(&pipe->tx_lock);
	pipe->rpdev = NULL;
	mutex_unlock(&pipe->tx_lock);
	dev_set_drvdata(&rpdev->dev, NULL);
	wake_up_interruptible(&pipe->rx_wait);

	kref_put(&pipe->ref, sipc_pipe_release_ref);
}

static const struct rpmsg_device_id sipc_pipe_id_table[] = {
	{ .name = "data0_gnss" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, sipc_pipe_id_table);

static struct rpmsg_driver sipc_pipe_driver = {
	.probe = sipc_pipe_probe,
	.remove = sipc_pipe_remove,
	.callback = sipc_pipe_cb,
	.id_table = sipc_pipe_id_table,
	.drv = {
		.name = "sprd_sipc_pipe",
	},
};
module_rpmsg_driver(sipc_pipe_driver);

MODULE_DESCRIPTION("Character device over a Spreadtrum SIPC byte stream");
MODULE_LICENSE("GPL");
