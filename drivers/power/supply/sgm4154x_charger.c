// SPDX-License-Identifier: GPL-2.0
/*
 * SG Micro SGM4154x battery charger: OTG boost output.
 *
 * Only the VBUS boost regulator used to power USB accessories is handled
 * here. Register layout and the enable sequence follow the vendor driver
 * shipped for the Samsung Galaxy Tab A8.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/workqueue.h>

#define SGM4154X_REG_01			0x01
#define SGM4154X_REG_09			0x09
#define SGM4154X_REG_0B			0x0b
#define SGM4154X_REG_MAX		0x0f

#define SGM4154X_REG01_WDT_RST		BIT(6)
#define SGM4154X_REG01_OTG_CONFIG	BIT(5)
#define SGM4154X_REG09_BOOST_FAULT	BIT(6)
#define SGM4154X_REG0B_PN		GENMASK(6, 3)
#define SGM4154X_PN_ID			13

#define SGM4154X_WDT_VALID_MS		50
#define SGM4154X_WDT_FEED_MS		15000
#define SGM4154X_OTG_VALID_MS		500
#define SGM4154X_OTG_CHECK_MS		1500
#define SGM4154X_OTG_RETRIES		10

struct sgm4154x {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	struct delayed_work wdt_work;
	struct delayed_work otg_work;
	bool otg_enabled;
};

static const struct regmap_config sgm4154x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM4154X_REG_MAX,
};

static void sgm4154x_dump(struct sgm4154x *chip, const char *when)
{
	u8 regs[SGM4154X_REG_0B + 1];

	if (regmap_bulk_read(chip->regmap, 0, regs, sizeof(regs)))
		return;

	dev_info(chip->dev, "%s: %*ph\n", when, (int)sizeof(regs), regs);
}

static void sgm4154x_wdt_work(struct work_struct *work)
{
	struct sgm4154x *chip = container_of(to_delayed_work(work),
					     struct sgm4154x, wdt_work);
	int ret;

	ret = regmap_set_bits(chip->regmap, SGM4154X_REG_01,
			      SGM4154X_REG01_WDT_RST);
	if (ret) {
		dev_err(chip->dev, "failed to feed the watchdog: %d\n", ret);
		return;
	}

	schedule_delayed_work(&chip->wdt_work,
			      msecs_to_jiffies(SGM4154X_WDT_FEED_MS));
}

static bool sgm4154x_otg_valid(struct sgm4154x *chip)
{
	unsigned int val;

	if (regmap_read(chip->regmap, SGM4154X_REG_01, &val))
		return false;

	return val & SGM4154X_REG01_OTG_CONFIG;
}

/* The chip drops OTG_CONFIG on a boost fault; put it back once it clears. */
static void sgm4154x_otg_work(struct work_struct *work)
{
	struct sgm4154x *chip = container_of(to_delayed_work(work),
					     struct sgm4154x, otg_work);
	unsigned int val;
	int retry = 0;

	while (!sgm4154x_otg_valid(chip)) {
		if (retry++ >= SGM4154X_OTG_RETRIES) {
			dev_err(chip->dev, "failed to restart the OTG boost\n");
			return;
		}

		if (regmap_read(chip->regmap, SGM4154X_REG_09, &val) ||
		    (val & SGM4154X_REG09_BOOST_FAULT)) {
			dev_err(chip->dev, "boost fault, REG09 = %#x\n", val);
			continue;
		}

		regmap_set_bits(chip->regmap, SGM4154X_REG_01,
				SGM4154X_REG01_OTG_CONFIG);
	}

	schedule_delayed_work(&chip->otg_work,
			      msecs_to_jiffies(SGM4154X_OTG_CHECK_MS));
}

static int sgm4154x_otg_enable(struct regulator_dev *rdev)
{
	struct sgm4154x *chip = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chip->lock);
	sgm4154x_dump(chip, "before OTG enable");
	ret = regmap_set_bits(chip->regmap, SGM4154X_REG_01,
			      SGM4154X_REG01_OTG_CONFIG);
	if (ret) {
		dev_err(chip->dev, "failed to enable the OTG boost: %d\n", ret);
		goto out;
	}

	chip->otg_enabled = true;
	schedule_delayed_work(&chip->wdt_work,
			      msecs_to_jiffies(SGM4154X_WDT_VALID_MS));
	schedule_delayed_work(&chip->otg_work,
			      msecs_to_jiffies(SGM4154X_OTG_VALID_MS));
	sgm4154x_dump(chip, "after OTG enable");
out:
	mutex_unlock(&chip->lock);

	return ret;
}

static int sgm4154x_otg_disable(struct regulator_dev *rdev)
{
	struct sgm4154x *chip = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chip->lock);
	chip->otg_enabled = false;
	cancel_delayed_work_sync(&chip->wdt_work);
	cancel_delayed_work_sync(&chip->otg_work);
	ret = regmap_clear_bits(chip->regmap, SGM4154X_REG_01,
				SGM4154X_REG01_OTG_CONFIG);
	if (ret)
		dev_err(chip->dev, "failed to disable the OTG boost: %d\n", ret);
	sgm4154x_dump(chip, "after OTG disable");
	mutex_unlock(&chip->lock);

	return ret;
}

static int sgm4154x_otg_is_enabled(struct regulator_dev *rdev)
{
	struct sgm4154x *chip = rdev_get_drvdata(rdev);

	return sgm4154x_otg_valid(chip);
}

static const struct regulator_ops sgm4154x_vbus_ops = {
	.enable = sgm4154x_otg_enable,
	.disable = sgm4154x_otg_disable,
	.is_enabled = sgm4154x_otg_is_enabled,
};

static const struct regulator_desc sgm4154x_vbus_desc = {
	.name = "otg-vbus",
	.of_match = "otg-vbus",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &sgm4154x_vbus_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static void sgm4154x_stop(void *data)
{
	struct sgm4154x *chip = data;

	cancel_delayed_work_sync(&chip->wdt_work);
	cancel_delayed_work_sync(&chip->otg_work);
	if (chip->otg_enabled)
		regmap_clear_bits(chip->regmap, SGM4154X_REG_01,
				  SGM4154X_REG01_OTG_CONFIG);
}

static int sgm4154x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config cfg = { };
	struct regulator_dev *rdev;
	struct sgm4154x *chip;
	unsigned int val;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;
	i2c_set_clientdata(client, chip);
	mutex_init(&chip->lock);
	INIT_DELAYED_WORK(&chip->wdt_work, sgm4154x_wdt_work);
	INIT_DELAYED_WORK(&chip->otg_work, sgm4154x_otg_work);

	chip->regmap = devm_regmap_init_i2c(client, &sgm4154x_regmap_config);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	ret = regmap_read(chip->regmap, SGM4154X_REG_0B, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the part ID\n");

	if (FIELD_GET(SGM4154X_REG0B_PN, val) != SGM4154X_PN_ID)
		return dev_err_probe(dev, -ENODEV, "unexpected part ID %#x\n",
				     val);

	sgm4154x_dump(chip, "probe");

	ret = devm_add_action_or_reset(dev, sgm4154x_stop, chip);
	if (ret)
		return ret;

	cfg.dev = dev;
	cfg.driver_data = chip;
	rdev = devm_regulator_register(dev, &sgm4154x_vbus_desc, &cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register the VBUS regulator\n");

	return 0;
}

static void sgm4154x_shutdown(struct i2c_client *client)
{
	sgm4154x_stop(i2c_get_clientdata(client));
}

static const struct of_device_id sgm4154x_of_match[] = {
	{ .compatible = "sgmicro,sgm4154x" },
	{ }
};
MODULE_DEVICE_TABLE(of, sgm4154x_of_match);

static struct i2c_driver sgm4154x_driver = {
	.driver = {
		.name = "sgm4154x_chg",
		.of_match_table = sgm4154x_of_match,
	},
	.probe = sgm4154x_probe,
	.shutdown = sgm4154x_shutdown,
};
module_i2c_driver(sgm4154x_driver);

MODULE_DESCRIPTION("SG Micro SGM4154x charger OTG boost driver");
MODULE_LICENSE("GPL");
