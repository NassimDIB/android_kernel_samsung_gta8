// SPDX-License-Identifier: GPL-2.0
/*
 * File:shub_link.c
 *
 * Transport of the sensor hub driver: the two rings of the SIPC pipe to the
 * hub, each of them an rpmsg endpoint. It stands in for the sbuf_read() and
 * sbuf_write() calls and for the two reader threads of the vendor driver.
 *
 * An rpmsg callback runs in atomic context, while handling a message of the
 * hub may sleep (it takes mutexes, sends commands, reads files). So the
 * callback only copies the bytes into a FIFO, and one worker thread for each
 * ring parses them, in the order they arrived.
 *
 * The endpoints only exist once the hub has opened the pipe, which may be
 * long after this driver and its user space have started.
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/rpmsg.h>
#include <linux/sched.h>

#include "shub_core.h"

/* several times the ring of the pipe, so a busy worker loses nothing */
#define SHUB_RX_FIFO_SIZE	8192
/* how long a wakeup event keeps the system awake for user space to read it */
#define SHUB_WAKEUP_MS		500

struct shub_link_stream {
	enum shub_stream id;
	const char *ept_name;
	const char *thread_name;
	DECLARE_KFIFO(fifo, u8, SHUB_RX_FIFO_SIZE);
	struct kthread_worker *worker;
	struct kthread_work work;
	atomic_t dropped;
	u8 chunk[SERIAL_READ_BUFFER_MAX];
};

static struct {
	struct shub_data *sensor;
	/* @ept, and the order of the bytes of two commands */
	struct mutex tx_lock;
	struct rpmsg_endpoint *ept;
	bool registered;
	struct shub_link_stream stream[SHUB_STREAM_NUM];
} shub_link = {
	.stream = {
		[SHUB_STREAM_MAIN] = {
			.id = SHUB_STREAM_MAIN,
			.ept_name = "shub_main",
			.thread_name = SHUB_RD,
		},
		[SHUB_STREAM_NWU] = {
			.id = SHUB_STREAM_NWU,
			.ept_name = "shub_nowakeup",
			.thread_name = SHUB_RD_NWU,
		},
	},
};

static struct shub_link_stream *shub_link_find_stream(struct rpmsg_device *rpdev)
{
	int i;

	for (i = 0; i < SHUB_STREAM_NUM; i++)
		if (!strncmp(rpdev->id.name, shub_link.stream[i].ept_name,
			     RPMSG_NAME_SIZE))
			return &shub_link.stream[i];

	return NULL;
}

static void shub_link_rx_work(struct kthread_work *work)
{
	struct shub_link_stream *st =
		container_of(work, struct shub_link_stream, work);
	struct shub_data *sensor = shub_link.sensor;
	unsigned int n;
	int dropped;

	dropped = atomic_xchg(&st->dropped, 0);
	if (dropped)
		dev_warn_ratelimited(&sensor->sensor_pdev->dev,
				     "%s: %d byte(s) from the hub dropped, reader too slow\n",
				     st->ept_name, dropped);

	while ((n = kfifo_out(&st->fifo, st->chunk, sizeof(st->chunk))) > 0)
		shub_link_rx(sensor, st->id, st->chunk, n);
}

/* Atomic context. Called before probe() has run for data already waiting. */
static int shub_link_cb(struct rpmsg_device *rpdev, void *data, int len,
			void *priv, u32 src)
{
	struct shub_link_stream *st = shub_link_find_stream(rpdev);
	unsigned int copied;

	if (!st || len <= 0)
		return 0;

	copied = kfifo_in(&st->fifo, (u8 *)data, len);
	if (copied < len)
		atomic_add(len - copied, &st->dropped);

	if (st->id == SHUB_STREAM_MAIN && shub_link.sensor->wake_lock)
		pm_wakeup_ws_event(shub_link.sensor->wake_lock,
				   SHUB_WAKEUP_MS, false);

	kthread_queue_work(st->worker, &st->work);

	return 0;
}

bool shub_link_up(void)
{
	return READ_ONCE(shub_link.ept) != NULL;
}

/**
 * shub_link_write() - send bytes to the hub
 * @buf: one encoded command
 * @len: its length
 * @timeout_ms: how long to wait for the hub to make room
 *
 * A command may be larger than the ring, so it is sent in pieces while the
 * hub consumes them.
 *
 * Return: @len, -ENODEV if the hub has not opened the pipe, or another
 * negative error.
 */
int shub_link_write(const u8 *buf, u32 len, unsigned int timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	u32 sent = 0, n;
	ssize_t mtu;
	int ret = 0;

	mutex_lock(&shub_link.tx_lock);

	if (!shub_link.ept) {
		ret = -ENODEV;
		goto out;
	}

	mtu = rpmsg_get_mtu(shub_link.ept);
	if (mtu <= 0)
		mtu = SERIAL_READ_BUFFER_MAX;

	while (sent < len) {
		n = min_t(u32, len - sent, mtu);

		ret = rpmsg_trysend(shub_link.ept, (void *)(buf + sent), n);
		if (!ret) {
			sent += n;
			continue;
		}
		if (ret != -EAGAIN)
			break;
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		usleep_range(500, 1000);
	}

out:
	mutex_unlock(&shub_link.tx_lock);

	return ret ? ret : sent;
}

static int shub_link_probe(struct rpmsg_device *rpdev)
{
	struct shub_link_stream *st = shub_link_find_stream(rpdev);

	if (!st)
		return -ENODEV;

	dev_info(&rpdev->dev, "sensor hub pipe %s open\n", st->ept_name);

	if (st->id == SHUB_STREAM_MAIN) {
		mutex_lock(&shub_link.tx_lock);
		shub_link.ept = rpdev->ept;
		mutex_unlock(&shub_link.tx_lock);

		shub_link_changed(shub_link.sensor, true);
	}

	return 0;
}

static void shub_link_remove(struct rpmsg_device *rpdev)
{
	struct shub_link_stream *st = shub_link_find_stream(rpdev);

	if (!st)
		return;

	dev_info(&rpdev->dev, "sensor hub pipe %s closed\n", st->ept_name);

	if (st->id == SHUB_STREAM_MAIN) {
		mutex_lock(&shub_link.tx_lock);
		shub_link.ept = NULL;
		mutex_unlock(&shub_link.tx_lock);

		shub_link_changed(shub_link.sensor, false);
	}
}

static const struct rpmsg_device_id shub_link_id_table[] = {
	{ .name = "shub_main" },
	{ .name = "shub_nowakeup" },
	{ }
};

static struct rpmsg_driver shub_link_driver = {
	.probe = shub_link_probe,
	.remove = shub_link_remove,
	.callback = shub_link_cb,
	.id_table = shub_link_id_table,
	.drv = {
		.name = "sprd-sensor-link",
	},
};

void shub_link_exit(void)
{
	int i;

	if (shub_link.registered) {
		unregister_rpmsg_driver(&shub_link_driver);
		shub_link.registered = false;
	}

	for (i = 0; i < SHUB_STREAM_NUM; i++) {
		if (!IS_ERR_OR_NULL(shub_link.stream[i].worker))
			kthread_destroy_worker(shub_link.stream[i].worker);
		shub_link.stream[i].worker = NULL;
	}
}

int shub_link_init(struct shub_data *sensor)
{
	struct shub_link_stream *st;
	int i, ret;

	shub_link.sensor = sensor;
	mutex_init(&shub_link.tx_lock);

	for (i = 0; i < SHUB_STREAM_NUM; i++) {
		st = &shub_link.stream[i];

		INIT_KFIFO(st->fifo);
		atomic_set(&st->dropped, 0);
		kthread_init_work(&st->work, shub_link_rx_work);

		st->worker = kthread_run_worker(0, "%s", st->thread_name);
		if (IS_ERR(st->worker)) {
			ret = PTR_ERR(st->worker);
			st->worker = NULL;
			goto err;
		}
		sched_set_fifo_low(st->worker->task);
	}

	ret = register_rpmsg_driver(&shub_link_driver);
	if (ret)
		goto err;

	shub_link.registered = true;

	return 0;

err:
	shub_link_exit();
	return ret;
}
