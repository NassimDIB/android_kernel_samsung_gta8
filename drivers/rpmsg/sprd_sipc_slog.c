// SPDX-License-Identifier: GPL-2.0-only
/*
 * Kernel log sink for the console output of a Unisoc coprocessor.
 *
 * The pm_sys firmware writes its own log to a receive-only SIPC pipe, the
 * vendor "slog_pm". This driver binds to that pipe and copies what arrives to
 * the kernel log, one line at a time and at a limited rate, so that the
 * coprocessor can be diagnosed without any user space.
 */

#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/rpmsg.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#define SLOG_LINE_MAX	160

static bool enable = true;
module_param(enable, bool, 0644);
MODULE_PARM_DESC(enable, "Copy the coprocessor log to the kernel log");

static unsigned int lines_per_sec = 40;
module_param(lines_per_sec, uint, 0644);
MODULE_PARM_DESC(lines_per_sec,
		 "Lines copied to the kernel log per second, the rest is counted and dropped");

struct sipc_slog {
	struct device *dev;
	spinlock_t lock;
	unsigned long window;
	unsigned int in_window;
	unsigned long dropped;
	unsigned long bytes;
	bool seen;
	unsigned int len;
	char line[SLOG_LINE_MAX + 1];
};

static void sipc_slog_emit(struct sipc_slog *slog)
{
	if (!slog->len)
		return;

	slog->line[slog->len] = '\0';
	slog->len = 0;

	if (time_after(jiffies, slog->window + HZ)) {
		if (slog->dropped)
			dev_info(slog->dev, "CM4 log: %lu line(s) dropped\n",
				 slog->dropped);
		slog->window = jiffies;
		slog->in_window = 0;
		slog->dropped = 0;
	}

	if (slog->in_window >= lines_per_sec) {
		slog->dropped++;
		return;
	}

	slog->in_window++;
	dev_info(slog->dev, "CM4 log: %s\n", slog->line);
}

static int sipc_slog_cb(struct rpmsg_device *rpdev, void *data, int len,
			void *priv, u32 src)
{
	struct sipc_slog *slog = dev_get_drvdata(&rpdev->dev);
	const unsigned char *p = data;
	unsigned long flags;
	int i;

	if (!slog || !enable)
		return 0;

	spin_lock_irqsave(&slog->lock, flags);

	if (!slog->seen) {
		slog->seen = true;
		dev_info(slog->dev, "first %d byte(s) of coprocessor log received\n",
			 len);
	}
	slog->bytes += len;

	for (i = 0; i < len; i++) {
		unsigned char c = p[i];

		if (c == '\n' || c == '\r' || c == '\0') {
			sipc_slog_emit(slog);
			continue;
		}

		slog->line[slog->len++] = (c >= 0x20 && c < 0x7f) ? c : '.';
		if (slog->len == SLOG_LINE_MAX)
			sipc_slog_emit(slog);
	}

	spin_unlock_irqrestore(&slog->lock, flags);

	return 0;
}

static int sipc_slog_probe(struct rpmsg_device *rpdev)
{
	struct sipc_slog *slog;

	slog = devm_kzalloc(&rpdev->dev, sizeof(*slog), GFP_KERNEL);
	if (!slog)
		return -ENOMEM;

	slog->dev = &rpdev->dev;
	slog->window = jiffies;
	spin_lock_init(&slog->lock);
	dev_set_drvdata(&rpdev->dev, slog);

	dev_info(&rpdev->dev,
		 "coprocessor log pipe open, %s to the kernel log (at most %u lines/s)\n",
		 enable ? "copied" : "not copied", lines_per_sec);

	return 0;
}

static void sipc_slog_remove(struct rpmsg_device *rpdev)
{
	struct sipc_slog *slog = dev_get_drvdata(&rpdev->dev);

	dev_info(&rpdev->dev, "coprocessor log pipe closed after %lu byte(s)\n",
		 slog->bytes);
}

static const struct rpmsg_device_id sipc_slog_id_table[] = {
	{ .name = "slog_pm" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, sipc_slog_id_table);

static struct rpmsg_driver sipc_slog_driver = {
	.probe = sipc_slog_probe,
	.remove = sipc_slog_remove,
	.callback = sipc_slog_cb,
	.id_table = sipc_slog_id_table,
	.drv = {
		.name = "sprd_sipc_slog",
	},
};
module_rpmsg_driver(sipc_slog_driver);

MODULE_DESCRIPTION("Spreadtrum coprocessor log to kernel log");
MODULE_LICENSE("GPL");
