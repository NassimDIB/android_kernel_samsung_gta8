/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_MAILBOX_SPRD_MAILBOX_H
#define _LINUX_MAILBOX_SPRD_MAILBOX_H

#include <linux/kconfig.h>

struct device;
struct mbox_chan;

#if IS_REACHABLE(CONFIG_SPRD_MBOX)
void sprd_mbox_log_state(struct mbox_chan *chan, struct device *dev);
#else
static inline void sprd_mbox_log_state(struct mbox_chan *chan,
				       struct device *dev)
{
}
#endif

#endif
