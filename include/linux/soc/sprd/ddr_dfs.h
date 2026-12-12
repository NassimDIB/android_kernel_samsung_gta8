/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * DDR frequency scenes of the Unisoc pm_sys firmware.
 */
#ifndef __SOC_SPRD_DDR_DFS_H__
#define __SOC_SPRD_DDR_DFS_H__

#include <linux/errno.h>
#include <linux/kconfig.h>

#if IS_REACHABLE(CONFIG_RPMSG_SPRD_SIPC)
int sprd_ddr_dfs_scene_request(const char *name);
int sprd_ddr_dfs_scene_exit(const char *name);
#else
static inline int sprd_ddr_dfs_scene_request(const char *name)
{
	return -ENODEV;
}

static inline int sprd_ddr_dfs_scene_exit(const char *name)
{
	return -ENODEV;
}
#endif

#endif
