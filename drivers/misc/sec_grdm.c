// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power switch of the Samsung Guardian secure element
 *
 * The secure world talks to the chip over SPI by itself. The normal world
 * only has to keep the supply on, which it does while /dev/grdm is open.
 *
 * Based on the driver of the Samsung gta8wifi kernel sources
 * (drivers/misc/grdm/grdm.c).
 */

#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

struct sec_grdm {
	struct miscdevice misc;
	struct regulator *vdd;
};

static int sec_grdm_open(struct inode *inode, struct file *file)
{
	struct sec_grdm *grdm = container_of(file->private_data,
					     struct sec_grdm, misc);

	return regulator_enable(grdm->vdd);
}

static int sec_grdm_release(struct inode *inode, struct file *file)
{
	struct sec_grdm *grdm = container_of(file->private_data,
					     struct sec_grdm, misc);

	return regulator_disable(grdm->vdd);
}

static const struct file_operations sec_grdm_fops = {
	.owner = THIS_MODULE,
	.open = sec_grdm_open,
	.release = sec_grdm_release,
};

static int sec_grdm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sec_grdm *grdm;

	grdm = devm_kzalloc(dev, sizeof(*grdm), GFP_KERNEL);
	if (!grdm)
		return -ENOMEM;

	grdm->vdd = devm_regulator_get(dev, "vddldo1");
	if (IS_ERR(grdm->vdd))
		return dev_err_probe(dev, PTR_ERR(grdm->vdd),
				     "failed to get the supply\n");

	grdm->misc.minor = MISC_DYNAMIC_MINOR;
	grdm->misc.name = "grdm";
	grdm->misc.fops = &sec_grdm_fops;
	grdm->misc.parent = dev;

	return misc_register(&grdm->misc);
}

static const struct of_device_id sec_grdm_of_match[] = {
	{ .compatible = "sec,guardianm" },
	{ }
};
MODULE_DEVICE_TABLE(of, sec_grdm_of_match);

static struct platform_driver sec_grdm_driver = {
	.probe = sec_grdm_probe,
	.driver = {
		.name = "sec-grdm",
		.of_match_table = sec_grdm_of_match,
		/* the device node holds a pointer to the driver data */
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(sec_grdm_driver);

MODULE_DESCRIPTION("Samsung Guardian secure element power switch");
MODULE_LICENSE("GPL");
