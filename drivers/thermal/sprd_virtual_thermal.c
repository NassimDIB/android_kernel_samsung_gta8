// SPDX-License-Identifier: GPL-2.0
/*
 * Unisoc virtual thermal sensor
 *
 * Reports the hottest of a set of thermal zones, so that one zone can run
 * the power allocator over the whole SoC the way the vendor kernels do
 * ("soc-thmzone" on top of "virtual-thermal").
 */

#include <linux/err.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/string.h>
#include <linux/thermal.h>

#include "thermal_core.h"

struct sprd_virtual_thm {
	struct device *dev;
	unsigned int nr_zones;
	struct thermal_zone_device *zones[] __counted_by(nr_zones);
};

static int sprd_virtual_thm_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct sprd_virtual_thm *thm = thermal_zone_device_priv(tz);
	int max_temp = INT_MIN;
	unsigned int i, valid = 0;

	for (i = 0; i < thm->nr_zones; i++) {
		int t;

		/* a sensor which cannot be read must not hide the others */
		if (thermal_zone_get_temp(thm->zones[i], &t))
			continue;

		max_temp = max(max_temp, t);
		valid++;
	}

	if (!valid)
		return -EAGAIN;

	*temp = max_temp;

	return 0;
}

static const struct thermal_zone_device_ops sprd_virtual_thm_ops = {
	.get_temp = sprd_virtual_thm_get_temp,
};

static int sprd_virtual_thm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct thermal_zone_device *tz;
	struct sprd_virtual_thm *thm;
	const char *governor;
	int count, i, ret;

	count = of_count_phandle_with_args(np, "thmzone-cells", NULL);
	if (count <= 0)
		return dev_err_probe(dev, -EINVAL, "no thmzone-cells\n");

	thm = devm_kzalloc(dev, struct_size(thm, zones, count), GFP_KERNEL);
	if (!thm)
		return -ENOMEM;

	thm->dev = dev;
	thm->nr_zones = count;

	for (i = 0; i < count; i++) {
		struct device_node *zone_np;

		zone_np = of_parse_phandle(np, "thmzone-cells", i);
		if (!zone_np)
			return dev_err_probe(dev, -EINVAL,
					     "thmzone-cells %d not found\n", i);

		thm->zones[i] = thermal_zone_get_zone_by_name(zone_np->name);
		of_node_put(zone_np);
		/* the zones show up as their own sensors get probed */
		if (IS_ERR(thm->zones[i]))
			return -EPROBE_DEFER;
	}

	tz = devm_thermal_of_zone_register(dev, 0, thm, &sprd_virtual_thm_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz),
				     "failed to register the thermal zone\n");

	if (!of_property_read_string(np, "sprd,governor", &governor)) {
		char name[THERMAL_NAME_LENGTH];

		/*
		 * thermal_zone_device_set_policy() trims its argument in
		 * place and the device tree is mapped read-only: hand it a
		 * copy.
		 */
		strscpy(name, governor, sizeof(name));
		ret = thermal_zone_device_set_policy(tz, name);
		if (ret)
			dev_warn(dev, "governor %s not set: %d\n", governor,
				 ret);
	}

	dev_info(dev, "hottest of %d zones\n", count);

	return 0;
}

static const struct of_device_id sprd_virtual_thm_of_match[] = {
	{ .compatible = "sprd,virtual-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_virtual_thm_of_match);

static struct platform_driver sprd_virtual_thm_driver = {
	.probe = sprd_virtual_thm_probe,
	.driver = {
		.name = "sprd-virtual-thermal",
		.of_match_table = sprd_virtual_thm_of_match,
	},
};
builtin_platform_driver(sprd_virtual_thm_driver);
