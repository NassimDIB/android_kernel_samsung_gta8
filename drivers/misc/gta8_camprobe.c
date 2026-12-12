// SPDX-License-Identifier: GPL-2.0
/*
 * gta8 camera sensor identification (bring-up diagnostic).
 *
 * Powers each image sensor in turn (I/O, analog and digital rails, MCLK,
 * reset and power-down lines), checks which sensor and EEPROM addresses
 * answer on its I2C bus, reads the chip ID, then powers everything off again.
 * Results go to the kernel log. Writing to the "scan" attribute runs it again.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#define CAMPROBE_NR	3
#define CAMPROBE_MCLK	24000000

struct camprobe_sensor {
	struct i2c_adapter *adap;
	struct clk *mclk;
	struct clk *eb;
	struct regulator *avdd;
	struct regulator *dvdd;
	struct gpio_desc *reset;
	struct gpio_desc *pwdn;
};

struct camprobe {
	struct device *dev;
	struct regulator *vddio;
	struct camprobe_sensor s[CAMPROBE_NR];
	struct mutex lock;
};

static int camprobe_rd8(struct i2c_adapter *adap, u16 addr, u8 reg, u8 *val)
{
	struct i2c_msg msg[2] = {
		{ .addr = addr, .len = 1, .buf = &reg },
		{ .addr = addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return i2c_transfer(adap, msg, 2) == 2 ? 0 : -EIO;
}

/*
 * Only addresses used by image sensors and their EEPROMs are touched, and
 * registers are only read with 8-bit addressing at the GalaxyCore address:
 * other chips share these buses (grip sensor at 0x28 on i2c-1).
 */
static int camprobe_scan(struct camprobe *cp, int idx, int pwdn_level)
{
	struct camprobe_sensor *s = &cp->s[idx];
	static const u16 addrs[] = { 0x10, 0x1a, 0x20, 0x21, 0x31, 0x36, 0x37,
				     0x3c, 0x3d, 0x3f, 0x50, 0x51, 0x52, 0x53, 0x54 };
	int found = 0, i;

	for (i = 0; i < ARRAY_SIZE(addrs); i++) {
		struct i2c_msg msg;
		u8 dummy, id[2] = { 0xee, 0xee };

		msg.addr = addrs[i];
		msg.flags = I2C_M_RD;
		msg.len = 1;
		msg.buf = &dummy;
		if (i2c_transfer(s->adap, &msg, 1) != 1)
			continue;
		found++;
		if (addrs[i] == 0x37 || addrs[i] == 0x3f) {
			camprobe_rd8(s->adap, addrs[i], 0xf0, &id[0]);
			camprobe_rd8(s->adap, addrs[i], 0xf1, &id[1]);
			dev_info(cp->dev, "cam%d pwdn=%d: i2c 0x%02x acks, chip id %02x%02x\n",
				 idx, pwdn_level, addrs[i], id[0], id[1]);
		} else {
			dev_info(cp->dev, "cam%d pwdn=%d: i2c 0x%02x acks\n",
				 idx, pwdn_level, addrs[i]);
		}
	}

	return found;
}

static int camprobe_set_voltage(struct device *dev, struct regulator *reg,
				int uv, const char *name)
{
	int ret = regulator_set_voltage(reg, uv, uv);

	if (ret)
		dev_err(dev, "%s: set %d uV failed: %d\n", name, uv, ret);
	else
		dev_info(dev, "%s: asked %d uV, reads %d uV\n", name, uv,
			 regulator_get_voltage(reg));
	return ret;
}

static void camprobe_one(struct camprobe *cp, int idx)
{
	struct camprobe_sensor *s = &cp->s[idx];
	int ret, level, found = 0;

	gpiod_set_value_cansleep(s->reset, 0);
	gpiod_set_value_cansleep(s->pwdn, 0);

	camprobe_set_voltage(cp->dev, cp->vddio, 1800000, "vddio");
	camprobe_set_voltage(cp->dev, s->avdd, 2800000, "avdd");
	camprobe_set_voltage(cp->dev, s->dvdd, 1200000, "dvdd");

	ret = regulator_enable(cp->vddio);
	if (ret) {
		dev_err(cp->dev, "cam%d: vddio enable failed: %d\n", idx, ret);
		return;
	}
	ret = regulator_enable(s->avdd);
	if (ret) {
		dev_err(cp->dev, "cam%d: avdd enable failed: %d\n", idx, ret);
		goto off_io;
	}
	ret = regulator_enable(s->dvdd);
	if (ret) {
		dev_err(cp->dev, "cam%d: dvdd enable failed: %d\n", idx, ret);
		goto off_avdd;
	}
	usleep_range(5000, 6000);

	ret = clk_prepare_enable(s->eb);
	if (ret) {
		dev_err(cp->dev, "cam%d: gate enable failed: %d\n", idx, ret);
		goto off_dvdd;
	}
	ret = clk_set_rate(s->mclk, CAMPROBE_MCLK);
	if (ret)
		dev_warn(cp->dev, "cam%d: mclk set_rate failed: %d\n", idx, ret);
	ret = clk_prepare_enable(s->mclk);
	if (ret) {
		dev_err(cp->dev, "cam%d: mclk enable failed: %d\n", idx, ret);
		goto off_eb;
	}
	dev_info(cp->dev,
		 "cam%d: powered, vddio=%d avdd=%d dvdd=%d uV, mclk=%lu Hz, bus %s\n",
		 idx, regulator_get_voltage(cp->vddio),
		 regulator_get_voltage(s->avdd), regulator_get_voltage(s->dvdd),
		 clk_get_rate(s->mclk), dev_name(&s->adap->dev));
	usleep_range(5000, 6000);

	for (level = 1; level >= 0; level--) {
		gpiod_set_value_cansleep(s->reset, 0);
		gpiod_set_value_cansleep(s->pwdn, level);
		usleep_range(5000, 6000);
		gpiod_set_value_cansleep(s->reset, 1);
		msleep(20);
		found = camprobe_scan(cp, idx, level);
		dev_info(cp->dev, "cam%d pwdn=%d: %d device(s) answered\n",
			 idx, level, found);
	}

	gpiod_set_value_cansleep(s->reset, 0);
	gpiod_set_value_cansleep(s->pwdn, 0);
	usleep_range(2000, 3000);
	clk_disable_unprepare(s->mclk);
off_eb:
	clk_disable_unprepare(s->eb);
off_dvdd:
	regulator_disable(s->dvdd);
off_avdd:
	regulator_disable(s->avdd);
off_io:
	regulator_disable(cp->vddio);
}

static void camprobe_run(struct camprobe *cp)
{
	int i, ret;

	mutex_lock(&cp->lock);
	ret = pm_runtime_resume_and_get(cp->dev);
	if (ret < 0) {
		dev_err(cp->dev, "power domain on failed: %d\n", ret);
		goto out;
	}
	for (i = 0; i < CAMPROBE_NR; i++)
		camprobe_one(cp, i);
	pm_runtime_put_sync(cp->dev);
	dev_info(cp->dev, "scan done, all rails off\n");
out:
	mutex_unlock(&cp->lock);
}

static ssize_t scan_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	camprobe_run(dev_get_drvdata(dev));
	return count;
}
static DEVICE_ATTR_WO(scan);

static int camprobe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camprobe *cp;
	char name[16];
	int i, ret;

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;
	cp->dev = dev;
	mutex_init(&cp->lock);

	cp->vddio = devm_regulator_get(dev, "vddio");
	if (IS_ERR(cp->vddio))
		return dev_err_probe(dev, PTR_ERR(cp->vddio), "vddio\n");
	ret = camprobe_set_voltage(dev, cp->vddio, 1800000, "vddio");
	if (ret)
		return ret;

	for (i = 0; i < CAMPROBE_NR; i++) {
		struct camprobe_sensor *s = &cp->s[i];
		struct device_node *np;

		snprintf(name, sizeof(name), "avdd%d", i);
		s->avdd = devm_regulator_get(dev, name);
		if (IS_ERR(s->avdd))
			return dev_err_probe(dev, PTR_ERR(s->avdd), "%s\n", name);
		ret = camprobe_set_voltage(dev, s->avdd, 2800000, name);
		if (ret)
			return ret;

		snprintf(name, sizeof(name), "dvdd%d", i);
		s->dvdd = devm_regulator_get(dev, name);
		if (IS_ERR(s->dvdd))
			return dev_err_probe(dev, PTR_ERR(s->dvdd), "%s\n", name);
		ret = camprobe_set_voltage(dev, s->dvdd, 1200000, name);
		if (ret)
			return ret;

		snprintf(name, sizeof(name), "mclk%d", i);
		s->mclk = devm_clk_get(dev, name);
		if (IS_ERR(s->mclk))
			return dev_err_probe(dev, PTR_ERR(s->mclk), "%s\n", name);
		snprintf(name, sizeof(name), "eb%d", i);
		s->eb = devm_clk_get(dev, name);
		if (IS_ERR(s->eb))
			return dev_err_probe(dev, PTR_ERR(s->eb), "%s\n", name);

		s->reset = devm_gpiod_get_index(dev, "reset", i, GPIOD_OUT_LOW);
		if (IS_ERR(s->reset))
			return dev_err_probe(dev, PTR_ERR(s->reset), "reset%d\n", i);
		s->pwdn = devm_gpiod_get_index_optional(dev, "pwdn", i, GPIOD_OUT_LOW);
		if (IS_ERR(s->pwdn))
			return dev_err_probe(dev, PTR_ERR(s->pwdn), "pwdn%d\n", i);

		np = of_parse_phandle(dev->of_node, "i2c-buses", i);
		if (!np)
			return dev_err_probe(dev, -EINVAL, "i2c-buses[%d]\n", i);
		s->adap = of_get_i2c_adapter_by_node(np);
		of_node_put(np);
		if (!s->adap)
			return -EPROBE_DEFER;
	}

	platform_set_drvdata(pdev, cp);
	pm_runtime_enable(dev);
	ret = device_create_file(dev, &dev_attr_scan);
	if (ret)
		dev_warn(dev, "scan attribute: %d\n", ret);

	camprobe_run(cp);
	return 0;
}

static const struct of_device_id camprobe_of_match[] = {
	{ .compatible = "samsung,gta8-camprobe" },
	{ }
};

static struct platform_driver camprobe_driver = {
	.probe = camprobe_probe,
	.driver = {
		.name = "gta8-camprobe",
		.of_match_table = camprobe_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(camprobe_driver);
