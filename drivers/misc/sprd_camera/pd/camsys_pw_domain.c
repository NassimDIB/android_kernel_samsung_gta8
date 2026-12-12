// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc camera system power helper (sharkl5pro / UMS512).
 *
 * Provides the sprd_cam_pw_on/off and sprd_cam_domain_eb/disable interface
 * expected by the vendor camera drivers. The MM power island itself is
 * owned by the generic power domain provider; this driver only holds a
 * runtime PM reference on it and sequences the MM bus clocks and QoS.
 */

#define pr_fmt(fmt) "cam_sys_pw: " fmt

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <video/sprd_mmsys_pw_domain.h>

#define MM_AHB_MM_QOS		0x000c
#define MM_QOS_AR_MASK		GENMASK(7, 4)
#define MM_QOS_AW_MASK		GENMASK(3, 0)
#define QOS_THRESHOLD_DEFAULT	0x0d

struct camsys_power_info {
	struct device *dev;
	struct mutex mlock;
	unsigned int users_pw;
	unsigned int users_clk;
	u32 qos_ar;
	u32 qos_aw;

	struct clk *mm_eb;
	struct clk *mm_ahb_eb;
	struct clk *ahb_clk;
	struct clk *ahb_clk_parent;
	struct clk *ahb_clk_default;
	struct clk *mtx_clk;
	struct clk *mtx_clk_parent;
	struct clk *mtx_clk_default;
	struct clk *isppll_clk;

	struct regmap *mm_ahb;
};

static struct camsys_power_info *pw_info;
static BLOCKING_NOTIFIER_HEAD(mmsys_chain);

int sprd_mm_pw_notify_register(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&mmsys_chain, nb);
}
EXPORT_SYMBOL(sprd_mm_pw_notify_register);

int sprd_mm_pw_notify_unregister(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&mmsys_chain, nb);
}
EXPORT_SYMBOL(sprd_mm_pw_notify_unregister);

int sprd_cam_pw_on(void)
{
	int ret = 0;

	if (!pw_info)
		return -ENODEV;

	mutex_lock(&pw_info->mlock);
	if (pw_info->users_pw == 0) {
		ret = pm_runtime_resume_and_get(pw_info->dev);
		if (ret) {
			dev_err(pw_info->dev, "MM domain power on failed: %d\n", ret);
			goto out;
		}
	}
	pw_info->users_pw++;
out:
	mutex_unlock(&pw_info->mlock);
	return ret;
}
EXPORT_SYMBOL(sprd_cam_pw_on);

int sprd_cam_pw_off(void)
{
	int ret = 0;

	if (!pw_info)
		return -ENODEV;

	mutex_lock(&pw_info->mlock);
	if (pw_info->users_pw == 0) {
		dev_warn(pw_info->dev, "unbalanced power off\n");
		ret = -EINVAL;
	} else if (--pw_info->users_pw == 0) {
		pm_runtime_put_sync(pw_info->dev);
	}
	mutex_unlock(&pw_info->mlock);
	return ret;
}
EXPORT_SYMBOL(sprd_cam_pw_off);

int sprd_cam_domain_eb(void)
{
	int ret = 0;

	if (!pw_info)
		return -ENODEV;

	mutex_lock(&pw_info->mlock);
	if (pw_info->users_clk++ == 0) {
		ret = clk_prepare_enable(pw_info->mm_eb);
		if (ret)
			goto err_count;
		ret = clk_prepare_enable(pw_info->mm_ahb_eb);
		if (ret)
			goto err_mm_eb;

		clk_set_parent(pw_info->ahb_clk, pw_info->ahb_clk_parent);
		ret = clk_prepare_enable(pw_info->ahb_clk);
		if (ret)
			goto err_ahb_eb;

		clk_set_parent(pw_info->mtx_clk, pw_info->mtx_clk_parent);
		ret = clk_prepare_enable(pw_info->mtx_clk);
		if (ret)
			goto err_ahb;

		ret = clk_prepare_enable(pw_info->isppll_clk);
		if (ret)
			goto err_mtx;

		regmap_update_bits(pw_info->mm_ahb, MM_AHB_MM_QOS,
				   MM_QOS_AR_MASK | MM_QOS_AW_MASK,
				   FIELD_PREP(MM_QOS_AR_MASK, pw_info->qos_ar) |
				   FIELD_PREP(MM_QOS_AW_MASK, pw_info->qos_aw));

		blocking_notifier_call_chain(&mmsys_chain, _E_PW_ON, NULL);
	}
	mutex_unlock(&pw_info->mlock);
	return 0;

err_mtx:
	clk_disable_unprepare(pw_info->mtx_clk);
err_ahb:
	clk_disable_unprepare(pw_info->ahb_clk);
err_ahb_eb:
	clk_disable_unprepare(pw_info->mm_ahb_eb);
err_mm_eb:
	clk_disable_unprepare(pw_info->mm_eb);
err_count:
	pw_info->users_clk--;
	mutex_unlock(&pw_info->mlock);
	dev_err(pw_info->dev, "MM bus clocks enable failed: %d\n", ret);
	return ret;
}
EXPORT_SYMBOL(sprd_cam_domain_eb);

int sprd_cam_domain_disable(void)
{
	int ret = 0;

	if (!pw_info)
		return -ENODEV;

	mutex_lock(&pw_info->mlock);
	if (pw_info->users_clk == 0) {
		dev_warn(pw_info->dev, "unbalanced domain disable\n");
		ret = -EINVAL;
	} else if (--pw_info->users_clk == 0) {
		blocking_notifier_call_chain(&mmsys_chain, _E_PW_OFF, NULL);

		clk_disable_unprepare(pw_info->isppll_clk);
		clk_set_parent(pw_info->mtx_clk, pw_info->mtx_clk_default);
		clk_disable_unprepare(pw_info->mtx_clk);
		clk_set_parent(pw_info->ahb_clk, pw_info->ahb_clk_default);
		clk_disable_unprepare(pw_info->ahb_clk);
		clk_disable_unprepare(pw_info->mm_ahb_eb);
		clk_disable_unprepare(pw_info->mm_eb);
	}
	mutex_unlock(&pw_info->mlock);
	return ret;
}
EXPORT_SYMBOL(sprd_cam_domain_disable);

static int sprd_campw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct camsys_power_info *info;
	int ret;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = dev;
	mutex_init(&info->mlock);

	info->mm_eb = devm_clk_get(dev, "clk_mm_eb");
	if (IS_ERR(info->mm_eb))
		return dev_err_probe(dev, PTR_ERR(info->mm_eb), "clk_mm_eb\n");
	info->mm_ahb_eb = devm_clk_get(dev, "clk_mm_ahb_eb");
	if (IS_ERR(info->mm_ahb_eb))
		return dev_err_probe(dev, PTR_ERR(info->mm_ahb_eb), "clk_mm_ahb_eb\n");
	info->ahb_clk = devm_clk_get(dev, "clk_mm_ahb");
	if (IS_ERR(info->ahb_clk))
		return dev_err_probe(dev, PTR_ERR(info->ahb_clk), "clk_mm_ahb\n");
	info->ahb_clk_parent = devm_clk_get(dev, "clk_mm_ahb_parent");
	if (IS_ERR(info->ahb_clk_parent))
		return dev_err_probe(dev, PTR_ERR(info->ahb_clk_parent), "clk_mm_ahb_parent\n");
	info->mtx_clk = devm_clk_get(dev, "clk_mm_mtx");
	if (IS_ERR(info->mtx_clk))
		return dev_err_probe(dev, PTR_ERR(info->mtx_clk), "clk_mm_mtx\n");
	info->mtx_clk_parent = devm_clk_get(dev, "clk_mm_mtx_parent");
	if (IS_ERR(info->mtx_clk_parent))
		return dev_err_probe(dev, PTR_ERR(info->mtx_clk_parent), "clk_mm_mtx_parent\n");
	info->isppll_clk = devm_clk_get(dev, "clk_isppll");
	if (IS_ERR(info->isppll_clk))
		return dev_err_probe(dev, PTR_ERR(info->isppll_clk), "clk_isppll\n");

	info->mm_ahb = syscon_regmap_lookup_by_phandle(dev->of_node, "sprd,mm-ahb-syscon");
	if (IS_ERR(info->mm_ahb))
		return dev_err_probe(dev, PTR_ERR(info->mm_ahb), "mm ahb syscon\n");

	info->qos_ar = QOS_THRESHOLD_DEFAULT;
	info->qos_aw = QOS_THRESHOLD_DEFAULT;
	of_property_read_u32(dev->of_node, "sprd,arqos-threshold", &info->qos_ar);
	of_property_read_u32(dev->of_node, "sprd,awqos-threshold", &info->qos_aw);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/* Default parents are read with the MM island powered */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "MM domain power on\n");
	ret = clk_prepare_enable(info->mm_eb);
	if (!ret) {
		ret = clk_prepare_enable(info->mm_ahb_eb);
		if (!ret) {
			info->ahb_clk_default = clk_get_parent(info->ahb_clk);
			info->mtx_clk_default = clk_get_parent(info->mtx_clk);
			clk_disable_unprepare(info->mm_ahb_eb);
		}
		clk_disable_unprepare(info->mm_eb);
	}
	pm_runtime_put_sync(dev);
	if (ret)
		return dev_err_probe(dev, ret, "MM bus clocks\n");

	platform_set_drvdata(pdev, info);
	pw_info = info;
	dev_info(dev, "ready, qos ar %#x aw %#x\n", info->qos_ar, info->qos_aw);
	return 0;
}

static void sprd_campw_remove(struct platform_device *pdev)
{
	pw_info = NULL;
}

static const struct of_device_id sprd_campw_match_table[] = {
	{ .compatible = "sprd,mm-domain", },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_campw_match_table);

static struct platform_driver sprd_campw_driver = {
	.probe = sprd_campw_probe,
	.remove = sprd_campw_remove,
	.driver = {
		.name = "camsys-power",
		.of_match_table = sprd_campw_match_table,
	},
};

static int __init sprd_campw_init(void)
{
	return platform_driver_register(&sprd_campw_driver);
}
subsys_initcall(sprd_campw_init);

MODULE_DESCRIPTION("Unisoc camera system power helper");
MODULE_LICENSE("GPL");
