/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum SC27xx PMIC Type-C controller: interface shared with the
 * PD and USB controller drivers.
 */
#ifndef __LINUX_USB_SC27XX_TYPEC_H
#define __LINUX_USB_SC27XX_TYPEC_H

#include <linux/types.h>

enum typec_pd_swap {
	TYPEC_NO_SWAP,
	TYPEC_SOURCE_TO_SINK,
	TYPEC_SINK_TO_SOURCE,
	TYPEC_HOST_TO_DEVICE,
	TYPEC_DEVICE_TO_HOST,
};

#if IS_ENABLED(CONFIG_USB_SC27XX_TYPEC)
int sc27xx_set_typec_int_clear(void);
int sc27xx_set_typec_int_disable(void);
int sc27xx_set_typec_int_enable(void);
int sc27xx_typec_set_pd_dr_swap_flag(u8 flag);
int sc27xx_typec_set_pr_swap_flag(u8 flag);
int sc27xx_typec_set_pd_swap_event(u8 pd_swap_flag);
bool sc27xx_get_dr_swap_flag(void);
void sc27xx_set_dr_swap_flag(bool flag);
#else
static inline int sc27xx_set_typec_int_clear(void) { return 0; }
static inline int sc27xx_set_typec_int_disable(void) { return 0; }
static inline int sc27xx_set_typec_int_enable(void) { return 0; }
static inline int sc27xx_typec_set_pd_dr_swap_flag(u8 flag) { return 0; }
static inline int sc27xx_typec_set_pr_swap_flag(u8 flag) { return 0; }
static inline int sc27xx_typec_set_pd_swap_event(u8 pd_swap_flag) { return 0; }
static inline bool sc27xx_get_dr_swap_flag(void) { return false; }
static inline void sc27xx_set_dr_swap_flag(bool flag) { }
#endif

#endif
