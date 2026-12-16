/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Spreadtrum additions to the Type-C port manager, used by the SC27xx PD
 * controller and by the charging drivers.
 *
 * They come from the Spreadtrum 4.14 kernel, which implements them inside
 * drivers/usb/typec/tcpm/tcpm.c on the private struct tcpm_port:
 *
 *  - tcpm_get_source_capabilities() reports the source PDOs received from
 *    the adapter (type, min/max voltage, current, power).
 *  - tcpm_update_sink_capabilities() replaces the sink PDOs and restarts
 *    the negotiation. The PDOs of the firmware node are put back each time
 *    VBUS comes.
 *  - tcpm_update_source_capabilities() replaces the source PDOs and
 *    advertises them again.
 *  - sprd_tcpm_source_pdo_switch() replaces the first source PDO with a
 *    fixed mv/ma one and advertises it.
 *  - tcpm_shutdown() leaves PPS and stops the state machines.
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

#if IS_REACHABLE(CONFIG_TYPEC_TCPM)
void tcpm_get_source_capabilities(struct tcpm_port *port,
				  struct adapter_power_cap *pd_source_cap);
int tcpm_update_source_capabilities(struct tcpm_port *port, const u32 *pdo,
				    unsigned int nr_pdo);
int tcpm_update_sink_capabilities(struct tcpm_port *port, const u32 *pdo,
				  unsigned int nr_pdo,
				  unsigned int operating_snk_mw);
void sprd_tcpm_source_pdo_switch(struct tcpm_port *port, int mv, int ma);
void tcpm_shutdown(struct tcpm_port *port);
#else
static inline void
tcpm_get_source_capabilities(struct tcpm_port *port,
			     struct adapter_power_cap *pd_source_cap)
{
	pd_source_cap->nr_source_caps = 0;
}

static inline int
tcpm_update_source_capabilities(struct tcpm_port *port, const u32 *pdo,
				unsigned int nr_pdo)
{
	return -EOPNOTSUPP;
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

static inline void tcpm_shutdown(struct tcpm_port *port)
{
}
#endif

#endif /* __LINUX_USB_SPRD_TCPM_H */
