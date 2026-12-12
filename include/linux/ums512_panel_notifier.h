/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Screen on/off notifications from the UMS512 DPU KMS driver, for devices
 * that share the panel IC (in-cell touch controllers).
 */
#ifndef _LINUX_UMS512_PANEL_NOTIFIER_H
#define _LINUX_UMS512_PANEL_NOTIFIER_H

#include <linux/kconfig.h>
#include <linux/notifier.h>

/* Sent before the backlight is cut and the panel is put to sleep. */
#define UMS512_PANEL_PRE_OFF	1
/* Sent once the panel is out of sleep, displaying, with its backlight on. */
#define UMS512_PANEL_POST_ON	2
/*
 * Sent when the panel reset line is released after a deep screen off (the
 * in-cell touch controller has been reset too). POST_ON still follows.
 */
#define UMS512_PANEL_RESET_DONE	3

#if IS_REACHABLE(CONFIG_DRM_UMS512_DPU)
int ums512_panel_notifier_register(struct notifier_block *nb);
int ums512_panel_notifier_unregister(struct notifier_block *nb);
#else
static inline int ums512_panel_notifier_register(struct notifier_block *nb)
{
	return 0;
}

static inline int ums512_panel_notifier_unregister(struct notifier_block *nb)
{
	return 0;
}
#endif

#endif
