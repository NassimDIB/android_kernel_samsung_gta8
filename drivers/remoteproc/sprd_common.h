// SPDX-License-Identifier: GPL-2.0
#ifndef __RPROC_SPRD_COMMON_H__
#define __RPROC_SPRD_COMMON_H__

#include <linux/remoteproc.h>

#include "remoteproc_internal.h"

struct sprd_sipc;

struct sprd_sipc_subdev {
	struct rproc_subdev subdev;

	struct rproc *rproc;
	struct device *dev;
	struct device_node *node;
	struct sprd_sipc *sipc;
};

int devm_sprd_rproc_add_sipc_subdev(struct rproc *rproc,
				    struct device_node *np,
				    struct sprd_sipc_subdev *subdev);

#if IS_REACHABLE(CONFIG_SPRD_PMSYS_REMOTEPROC)
void sprd_pmsys_log_state_of_node(struct device_node *np);
#else
static inline void sprd_pmsys_log_state_of_node(struct device_node *np)
{
}
#endif

#endif
