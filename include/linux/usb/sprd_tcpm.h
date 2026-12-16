/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum additions to the Type-C port manager used by the charging
 * drivers.
 *
 * The Spreadtrum 4.14 kernel implements these three functions inside
 * drivers/usb/typec/tcpm/tcpm.c, on the private struct tcpm_port. They are
 * NOT implemented in this tree: the versions below are placeholders that
 * only keep the callers building.
 *
 *  - tcpm_get_source_capabilities() reported the source PDOs received from
 *    the adapter (type, min/max voltage, current, power). The placeholder
 *    reports no source capability, which is what the original does when it
 *    is given no port.
 *  - tcpm_update_sink_capabilities() replaced the sink PDOs and restarted
 *    the negotiation. The placeholder fails with -EOPNOTSUPP.
 *  - sprd_tcpm_source_pdo_switch() replaced the first source PDO with a
 *    fixed mv/ma one and advertised it. The placeholder does nothing.
 */

#ifndef __LINUX_USB_SPRD_TCPM_H
#define __LINUX_USB_SPRD_TCPM_H

#include <linux/errno.h>
#include <linux/types.h>
#include <linux/usb/pd.h>

struct tcpm_port;

struct adapter_power_cap {
	uint8_t type[PDO_MAX_OBJECTS];
	int max_mv[PDO_MAX_OBJECTS];
	int min_mv[PDO_MAX_OBJECTS];
	int ma[PDO_MAX_OBJECTS];
	int pwr_mw_limit[PDO_MAX_OBJECTS];
	uint8_t nr_source_caps;
};

#define SPRD_TCPM_HOOKS_NOT_IMPLEMENTED 1

static inline void
tcpm_get_source_capabilities(struct tcpm_port *port,
			     struct adapter_power_cap *pd_source_cap)
{
	pd_source_cap->nr_source_caps = 0;
}

static inline int
tcpm_update_sink_capabilities(struct tcpm_port *port, const u32 *pdo,
			      unsigned int nr_pdo,
			      unsigned int operating_snk_mw)
{
	return -EOPNOTSUPP;
}

static inline void
sprd_tcpm_source_pdo_switch(struct tcpm_port *port, int mv, int ma)
{
}

#endif /* __LINUX_USB_SPRD_TCPM_H */
