/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Battery description read from the device tree by the Spreadtrum charging
 * drivers (charger-manager, sc27xx_fuel_gauge, charger ICs).
 *
 * This is the struct power_supply_battery_info of the Spreadtrum 4.14 kernel
 * and its parser, kept apart from the power supply core whose own
 * power_supply_battery_info has a different layout.
 */

#ifndef _LINUX_POWER_SPRD_BATTERY_INFO_H
#define _LINUX_POWER_SPRD_BATTERY_INFO_H

#include <linux/power_supply.h>

struct power_supply_vol_temp_table {
	int vol;	/* microVolts */
	int temp;	/* celsius */
};

struct power_supply_capacity_temp_table {
	int temp;	/* celsius */
	int cap;	/* capacity percentage */
};

struct power_supply_charge_current {
	int sdp_limit;
	int sdp_cur;
	int dcp_limit;
	int dcp_cur;
	int cdp_limit;
	int cdp_cur;
	int aca_limit;
	int aca_cur;
	int unknown_limit;
	int unknown_cur;
	int fchg_limit;
	int fchg_cur;
	int flash_limit;
	int flash_cur;
	/* Tab A8 code for SR-AX6300-01-5 by wenyaqi at 20210824 start */
	#ifdef CONFIG_AFC
	int afc_limit;
	int afc_cur;
	#endif
	/* Tab A8 code for SR-AX6300-01-5 by wenyaqi at 20210824 end */
	int wl_bpp_cur;
	int wl_bpp_limit;
	int wl_epp_cur;
	int wl_epp_limit;
};

#define SPRD_BATTERY_OCV_TEMP_MAX 20

struct sprd_battery_info {
	int energy_full_design_uwh;	    /* microWatt-hours */
	int charge_full_design_uah;	    /* microAmp-hours */
	int voltage_min_design_uv;	    /* microVolts */
	int precharge_current_ua;	    /* microAmps */
	int charge_term_current_ua;	    /* microAmps */
	int constant_charge_current_max_ua; /* microAmps */
	int constant_charge_voltage_max_uv; /* microVolts */
	int factory_internal_resistance_uohm;   /* microOhms */
	int ocv_temp[SPRD_BATTERY_OCV_TEMP_MAX];/* celsius */
	struct power_supply_battery_ocv_table *ocv_table[SPRD_BATTERY_OCV_TEMP_MAX];
	int ocv_table_size[SPRD_BATTERY_OCV_TEMP_MAX];
	struct power_supply_vol_temp_table *temp_table;
	struct power_supply_capacity_temp_table *cap_table;
	struct power_supply_resistance_temp_table *resistance_table;
	int temp_table_size;
	int cap_table_size;
	int resistance_table_size;
	struct power_supply_charge_current cur;
	int fchg_ocv_threshold;
};

int sprd_battery_get_battery_info(struct power_supply *psy,
				  struct sprd_battery_info *info, int num);
void sprd_battery_put_battery_info(struct power_supply *psy,
				   struct sprd_battery_info *info);
struct power_supply_battery_ocv_table *
sprd_battery_find_ocv2cap_table(struct sprd_battery_info *info,
				int temp, int *table_len);

#endif /* _LINUX_POWER_SPRD_BATTERY_INFO_H */
