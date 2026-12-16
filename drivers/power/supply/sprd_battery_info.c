// SPDX-License-Identifier: GPL-2.0
/*
 * Battery description of the Spreadtrum charging drivers, read from the
 * "monitored-battery" device tree nodes. Taken from power_supply_core.c of
 * the Spreadtrum 4.14 kernel.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/power/sprd_battery_info.h>
#include <linux/slab.h>

int sprd_battery_get_battery_info(struct power_supply *psy,
				  struct sprd_battery_info *info, int num)
{
	struct power_supply_vol_temp_table *temp_table;
	struct power_supply_capacity_temp_table *cap_table;
	struct power_supply_resistance_temp_table *resistance_table;
	struct device_node *battery_np;
	const char *value;
	const __be32 *list;
	int err, len, index, size;

	info->energy_full_design_uwh         = -EINVAL;
	info->charge_full_design_uah         = -EINVAL;
	info->voltage_min_design_uv          = -EINVAL;
	info->precharge_current_ua           = -EINVAL;
	info->charge_term_current_ua         = -EINVAL;
	info->constant_charge_current_max_ua = -EINVAL;
	info->constant_charge_voltage_max_uv = -EINVAL;
	info->factory_internal_resistance_uohm  = -EINVAL;
	info->temp_table = NULL;
	info->cap_table = NULL;
	info->resistance_table = NULL;
	info->temp_table_size = -EINVAL;
	info->cur.sdp_cur = -EINVAL;
	info->cur.sdp_limit = -EINVAL;
	info->cur.dcp_cur = -EINVAL;
	info->cur.dcp_limit = -EINVAL;
	info->cur.cdp_cur = -EINVAL;
	info->cur.cdp_limit = -EINVAL;
	info->cur.aca_cur = -EINVAL;
	info->cur.aca_limit = -EINVAL;
	info->cur.unknown_cur = -EINVAL;
	info->cur.unknown_limit = -EINVAL;
	info->cur.fchg_cur = -EINVAL;
	info->cur.fchg_limit = -EINVAL;
	info->cur.flash_cur = -EINVAL;
	info->cur.flash_limit = -EINVAL;
	info->cur.wl_bpp_cur = -EINVAL;
	info->cur.wl_bpp_limit = -EINVAL;
	info->cur.wl_epp_cur = -EINVAL;
	info->cur.wl_epp_limit = -EINVAL;
	/* Tab A8 code for SR-AX6300-01-5 by wenyaqi at 20210824 start */
	#ifdef CONFIG_AFC
	info->cur.afc_cur = -EINVAL;
	info->cur.afc_limit = -EINVAL;
	#endif
	/* Tab A8 code for SR-AX6300-01-5 by wenyaqi at 20210824 end */

	for (index = 0; index < SPRD_BATTERY_OCV_TEMP_MAX; index++) {
		info->ocv_table[index]       = NULL;
		info->ocv_temp[index]        = -EINVAL;
		info->ocv_table_size[index]  = -EINVAL;
	}

	if (!psy->dev.of_node) {
		dev_warn(&psy->dev, "%s currently only supports devicetree\n",
			 __func__);
		return -ENXIO;
	}

	battery_np = of_parse_phandle(psy->dev.of_node, "monitored-battery", num);
	if (!battery_np)
		return -ENODEV;

	err = of_property_read_string(battery_np, "compatible", &value);
	if (err)
		return err;

	if (strcmp("simple-battery", value))
		return -ENODEV;

	/* The property and field names below must correspond to elements
	 * in enum power_supply_property. For reasoning, see
	 * Documentation/power/power_supply_class.txt.
	 */

	of_property_read_u32(battery_np, "energy-full-design-microwatt-hours",
			     &info->energy_full_design_uwh);
	of_property_read_u32(battery_np, "charge-full-design-microamp-hours",
			     &info->charge_full_design_uah);
	of_property_read_u32(battery_np, "voltage-min-design-microvolt",
			     &info->voltage_min_design_uv);
	of_property_read_u32(battery_np, "precharge-current-microamp",
			     &info->precharge_current_ua);
	of_property_read_u32(battery_np, "charge-term-current-microamp",
			     &info->charge_term_current_ua);
	of_property_read_u32(battery_np, "constant_charge_current_max_microamp",
			     &info->constant_charge_current_max_ua);
	of_property_read_u32(battery_np, "constant_charge_voltage_max_microvolt",
			     &info->constant_charge_voltage_max_uv);
	of_property_read_u32(battery_np, "factory-internal-resistance-micro-ohms",
			     &info->factory_internal_resistance_uohm);
	of_property_read_u32(battery_np, "fast-charge-threshold-microvolt",
			     &info->fchg_ocv_threshold);
	of_property_read_u32_index(battery_np, "charge-sdp-current-microamp", 0,
				   &info->cur.sdp_cur);
	of_property_read_u32_index(battery_np, "charge-sdp-current-microamp", 1,
				   &info->cur.sdp_limit);
	of_property_read_u32_index(battery_np, "charge-dcp-current-microamp", 0,
				   &info->cur.dcp_cur);
	of_property_read_u32_index(battery_np, "charge-dcp-current-microamp", 1,
				   &info->cur.dcp_limit);
	of_property_read_u32_index(battery_np, "charge-cdp-current-microamp", 0,
				   &info->cur.cdp_cur);
	of_property_read_u32_index(battery_np, "charge-cdp-current-microamp", 1,
				   &info->cur.cdp_limit);
	of_property_read_u32_index(battery_np, "charge-aca-current-microamp", 0,
				   &info->cur.aca_cur);
	of_property_read_u32_index(battery_np, "charge-aca-current-microamp", 1,
				   &info->cur.aca_limit);
	of_property_read_u32_index(battery_np, "charge-unknown-current-microamp", 0,
				   &info->cur.unknown_cur);
	of_property_read_u32_index(battery_np, "charge-unknown-current-microamp", 1,
				   &info->cur.unknown_limit);
	of_property_read_u32_index(battery_np, "charge-fchg-current-microamp", 0,
				   &info->cur.fchg_cur);
	of_property_read_u32_index(battery_np, "charge-fchg-current-microamp", 1,
				   &info->cur.fchg_limit);
	of_property_read_u32_index(battery_np, "charge-flash-current-microamp", 0,
				   &info->cur.flash_cur);
	of_property_read_u32_index(battery_np, "charge-flash-current-microamp", 1,
				   &info->cur.flash_limit);
	/* Tab A8 code for SR-AX6300-01-5 by wenyaqi at 20210824 start */
	#ifdef CONFIG_AFC
	of_property_read_u32_index(battery_np, "charge-afc-current-microamp", 0,
				   &info->cur.afc_cur);
	of_property_read_u32_index(battery_np, "charge-afc-current-microamp", 1,
				   &info->cur.afc_limit);
	#endif
	/* Tab A8 code for SR-AX6300-01-5 by wenyaqi at 20210824 end */
	of_property_read_u32_index(battery_np, "charge-wl-bpp-current-microamp", 0,
				   &info->cur.wl_bpp_cur);
	of_property_read_u32_index(battery_np, "charge-wl-bpp-current-microamp", 1,
				   &info->cur.wl_bpp_limit);
	of_property_read_u32_index(battery_np, "charge-wl-epp-current-microamp", 0,
				   &info->cur.wl_epp_cur);
	of_property_read_u32_index(battery_np, "charge-wl-epp-current-microamp", 1,
				   &info->cur.wl_epp_limit);

	len = of_property_count_u32_elems(battery_np, "ocv-capacity-celsius");
	if (len < 0 && len != -EINVAL) {
		return len;
	} else if (len > SPRD_BATTERY_OCV_TEMP_MAX) {
		dev_err(&psy->dev, "Too many temperature values\n");
		return -EINVAL;
	} else if (len > 0) {
		of_property_read_u32_array(battery_np, "ocv-capacity-celsius",
					   info->ocv_temp, len);
	}

	for (index = 0; index < len; index++) {
		struct power_supply_battery_ocv_table *table;
		char *propname;
		const __be32 *list;
		int i, tab_len, size;

		propname = kasprintf(GFP_KERNEL, "ocv-capacity-table-%d", index);
		list = of_get_property(battery_np, propname, &size);
		if (!list || !size) {
			dev_err(&psy->dev, "failed to get %s\n", propname);
			kfree(propname);
			sprd_battery_put_battery_info(psy, info);
			return -EINVAL;
		}

		kfree(propname);
		tab_len = size / (2 * sizeof(__be32));
		info->ocv_table_size[index] = tab_len;

		table = info->ocv_table[index] =
			devm_kzalloc(&psy->dev, tab_len * sizeof(*table),
				     GFP_KERNEL);
		if (!info->ocv_table[index]) {
			sprd_battery_put_battery_info(psy, info);
			return -ENOMEM;
		}

		for (i = 0; i < tab_len; i++) {
			table[i].ocv = be32_to_cpu(*list++);
			table[i].capacity = be32_to_cpu(*list++);
		}
	}

	list = of_get_property(battery_np, "voltage-temp-table", &size);
	if (!list || !size)
		return 0;

	info->temp_table_size = size / (2 * sizeof(__be32));
	temp_table = info->temp_table = devm_kcalloc(&psy->dev,
						     info->temp_table_size,
						     sizeof(*temp_table),
						     GFP_KERNEL);
	if (!info->temp_table) {
		sprd_battery_put_battery_info(psy, info);
		return -ENOMEM;
	}

	for (index = 0; index < info->temp_table_size; index++) {
		temp_table[index].vol = be32_to_cpu(*list++);
		temp_table[index].temp = be32_to_cpu(*list++);
	}

	list = of_get_property(battery_np, "capacity-temp-table", &size);
	if (!list || !size)
		return 0;

	info->cap_table_size = size / (2 * sizeof(__be32));
	cap_table = info->cap_table = devm_kcalloc(&psy->dev,
						   info->cap_table_size,
						   sizeof(*cap_table),
						   GFP_KERNEL);
	if (!info->cap_table) {
		sprd_battery_put_battery_info(psy, info);
		return -ENOMEM;
	}

	for (index = 0; index < info->cap_table_size; index++) {
		cap_table[index].temp = be32_to_cpu(*list++);
		cap_table[index].cap = be32_to_cpu(*list++);
	}

	list = of_get_property(battery_np, "resistance-temp-table", &size);
	if (!list || !size)
		return 0;

	info->resistance_table_size = size / (2 * sizeof(__be32));
	resistance_table = info->resistance_table = devm_kcalloc(&psy->dev,
								 info->resistance_table_size,
								 sizeof(*resistance_table),
								 GFP_KERNEL);
	if (!info->resistance_table) {
		sprd_battery_put_battery_info(psy, info);
		return -ENOMEM;
	}

	for (index = 0; index < info->resistance_table_size; index++) {
		resistance_table[index].temp = be32_to_cpu(*list++);
		resistance_table[index].resistance = be32_to_cpu(*list++);
	}

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_battery_get_battery_info);

void sprd_battery_put_battery_info(struct power_supply *psy,
				   struct sprd_battery_info *info)
{
	int i;

	for (i = 0; i < SPRD_BATTERY_OCV_TEMP_MAX; i++) {
		if (info->ocv_table[i])
			devm_kfree(&psy->dev, info->ocv_table[i]);
	}

	if (info->temp_table)
		devm_kfree(&psy->dev, info->temp_table);
	if (info->cap_table)
		devm_kfree(&psy->dev, info->cap_table);
	if (info->resistance_table)
		devm_kfree(&psy->dev, info->resistance_table);
}
EXPORT_SYMBOL_GPL(sprd_battery_put_battery_info);

struct power_supply_battery_ocv_table *
sprd_battery_find_ocv2cap_table(struct sprd_battery_info *info,
				int temp, int *table_len)
{
	int best_temp_diff = INT_MAX, best_index = 0, temp_diff, i;

	if (!info->ocv_table[0])
		return NULL;

	for (i = 0; i < SPRD_BATTERY_OCV_TEMP_MAX; i++) {
		temp_diff = abs(info->ocv_temp[i] - temp);

		if (temp_diff < best_temp_diff) {
			best_temp_diff = temp_diff;
			best_index = i;
		}
	}

	*table_len = info->ocv_table_size[best_index];
	return info->ocv_table[best_index];
}
EXPORT_SYMBOL_GPL(sprd_battery_find_ocv2cap_table);
