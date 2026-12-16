// SPDX-License-Identifier: GPL-2.0
/*
 * Unisoc USB2 PHY driver
 *
 * Copyright (C) 2024 Otto Pflüger
 */

#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/usb/otg.h>
#include <linux/usb/phy.h>

/*
 * USB charger detection (BC1.2 result of the PMIC and second detection on
 * DP/DM), taken from the vendor phy-sprd-sharkl5 driver. It needs the legacy
 * usb_phy interface, which the charger drivers use.
 */
#if IS_ENABLED(CONFIG_USB_PHY) && IS_REACHABLE(CONFIG_IIO)
#define SPRD_HSPHY_CHARGER_DETECT
#include <linux/power/sc2730-usb-charger.h>
#endif

/* otg_test_reg */
#define BIT_AON_USB2_PHY_IDDIG		BIT(3)
#define BIT_AON_OTG_VBUS_VALID_PHYREG	BIT(24)

/* otg_ctrl_reg */
#define BIT_AON_UTMI_WIDTH_SEL		BIT(30)

/* pll_reg */
#define BIT_ANLG_USB20_ISO_SW_EN	BIT(0)

/* pd_reg */
#define BIT_ANLG_USB20_PS_PD_L		BIT(3)
#define BIT_ANLG_USB20_PS_PD_S		BIT(4)

/* utmi_ctl1_reg */
#define BIT_ANLG_USB20_RESERVED		GENMASK(15, 0) /* undocumented */
#define BIT_ANLG_USB20_VBUSVLDEXT	BIT(16)
#define BIT_ANLG_USB20_DATABUS16_8	BIT(28)

/* utmi_ctl2_reg */
#define BIT_ANLG_USB20_DMPULLDOWN	BIT(3)
#define BIT_ANLG_USB20_DPPULLDOWN	BIT(4)

#define DEFAULT_EYE_PATTERN	0x04f3d1c0

/* AON APB APB_EB1: module enables */
#define BIT_AON_APB_ANA_EB		BIT(12)	/* analog PHY block clock */

/* AON APB CGM_REG1: USB reference-clock gates */
#define BIT_AON_APB_CGM_OTG_REF_EN	BIT(12)
#define BIT_AON_APB_CGM_DPHY_REF_EN	BIT(10)

/* AON APB APB_RST1: PHY/UTMI soft reset */
#define BIT_AON_APB_OTG_PHY_SOFT_RST	BIT(9)
#define BIT_AON_APB_OTG_UTMI_SOFT_RST	BIT(8)

struct sprd_hsphy_data {
	/* AON APB regs */
	u32 otg_test_reg;
	u32 otg_ctrl_reg;
	u32 apb_eb1;	/* module enables (ANA_EB); 0 = not wired */
	u32 cgm_reg1;	/* USB ref-clock gates; 0 = not wired */
	u32 apb_rst1;	/* PHY soft-reset; 0 = not wired */

	/* analog regs */
	u32 pll_reg;
	u32 pd_reg;
	u32 utmi_ctl1_reg;
	u32 utmi_ctl2_reg;
	u32 trimming_reg;
	u32 reg_sel_cfg_reg;
	u32 reg_sel_mask;
};

struct sprd_hsphy {
	struct device *dev;
	struct regmap *aon_apb;
	struct regmap *ana_regs;
	const struct sprd_hsphy_data *data;

	/* charger detection, ums512 only */
	struct usb_phy usb_phy;
	struct regmap *pmic;
	struct iio_channel *dp;
	struct iio_channel *dm;
	struct work_struct vbus_work;
	bool vbus_present;
};

static int sprd_hsphy_init(struct phy *phy)
{
	struct sprd_hsphy *hsphy = phy_get_drvdata(phy);

	dev_dbg(hsphy->dev, "%s()\n", __func__);

	/*
	 * Enable the USB reference-clock gates. On a USB-plug boot U-Boot sets
	 * these, which is why mainline got away without it; on a cold
	 * (power-button) boot nothing does, leaving the PHY reference clock
	 * dead so the gadget's EP0 never answers and the host fails every
	 * descriptor read with -71. Mirror the vendor BSP and assert them here.
	 */
	if (hsphy->data->cgm_reg1)
		regmap_set_bits(hsphy->aon_apb, hsphy->data->cgm_reg1,
				BIT_AON_APB_CGM_OTG_REF_EN |
				BIT_AON_APB_CGM_DPHY_REF_EN);

	regmap_set_bits(hsphy->aon_apb, hsphy->data->otg_ctrl_reg,
			BIT_AON_UTMI_WIDTH_SEL);
	regmap_set_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
			BIT_ANLG_USB20_DATABUS16_8);

	/*
	 * Soft-reset the PHY/UTMI once, as the vendor BSP does, so a cold boot
	 * starts from a known state instead of inheriting whatever U-Boot left
	 * (or didn't leave). The vendor delay is 20-30ms.
	 */
	if (hsphy->data->apb_rst1) {
		regmap_set_bits(hsphy->aon_apb, hsphy->data->apb_rst1,
				BIT_AON_APB_OTG_PHY_SOFT_RST |
				BIT_AON_APB_OTG_UTMI_SOFT_RST);
		usleep_range(20000, 30000);
		regmap_clear_bits(hsphy->aon_apb, hsphy->data->apb_rst1,
				  BIT_AON_APB_OTG_PHY_SOFT_RST |
				  BIT_AON_APB_OTG_UTMI_SOFT_RST);
	}

	return 0;
}

static int sprd_hsphy_power_on(struct phy *phy)
{
	struct sprd_hsphy *hsphy = phy_get_drvdata(phy);

	dev_dbg(hsphy->dev, "%s()\n", __func__);

	regmap_clear_bits(hsphy->ana_regs, hsphy->data->pll_reg,
			  BIT_ANLG_USB20_ISO_SW_EN);
	regmap_clear_bits(hsphy->ana_regs, hsphy->data->pd_reg,
			  BIT_ANLG_USB20_PS_PD_L | BIT_ANLG_USB20_PS_PD_S);

	/*
	 * Enable the analog PHY block clock (APB_EB1.ANA_EB). Nothing else in our
	 * USB path enables it; U-Boot does it first thing. Without the analog
	 * clock the PHY can't drive HS signalling and EP0 answers garbage (-71).
	 */
	if (hsphy->data->apb_eb1)
		regmap_set_bits(hsphy->aon_apb, hsphy->data->apb_eb1,
				BIT_AON_APB_ANA_EB);

	/* VBUS-valid (both the AON test reg and the analog VBUSVLDEXT), early. */
	regmap_set_bits(hsphy->aon_apb, hsphy->data->otg_test_reg,
			BIT_AON_OTG_VBUS_VALID_PHYREG);
	regmap_set_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
			BIT_ANLG_USB20_VBUSVLDEXT);

	/* 16-bit UTMI width. */
	regmap_set_bits(hsphy->aon_apb, hsphy->data->otg_ctrl_reg,
			BIT_AON_UTMI_WIDTH_SEL);
	regmap_set_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
			BIT_ANLG_USB20_DATABUS16_8);

	return 0;
}

static int sprd_hsphy_power_off(struct phy *phy)
{
	struct sprd_hsphy *hsphy = phy_get_drvdata(phy);

	dev_dbg(hsphy->dev, "%s()\n", __func__);

	regmap_clear_bits(hsphy->aon_apb, hsphy->data->otg_test_reg,
			  BIT_AON_OTG_VBUS_VALID_PHYREG);
	regmap_clear_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
			  BIT_ANLG_USB20_VBUSVLDEXT);

	regmap_set_bits(hsphy->ana_regs, hsphy->data->pll_reg,
			BIT_ANLG_USB20_ISO_SW_EN);
	regmap_set_bits(hsphy->ana_regs, hsphy->data->pd_reg,
			BIT_ANLG_USB20_PS_PD_L | BIT_ANLG_USB20_PS_PD_S);

	return 0;
}

static int sprd_hsphy_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct sprd_hsphy *hsphy = phy_get_drvdata(phy);

	switch (mode) {
	case PHY_MODE_USB_HOST:
		dev_dbg(hsphy->dev, "%s(host)\n", __func__);
		regmap_clear_bits(hsphy->aon_apb, hsphy->data->otg_ctrl_reg,
				  BIT_AON_USB2_PHY_IDDIG);
		regmap_set_bits(hsphy->ana_regs, hsphy->data->reg_sel_cfg_reg,
				hsphy->data->reg_sel_mask);
		regmap_set_bits(hsphy->ana_regs, hsphy->data->utmi_ctl2_reg,
				BIT_ANLG_USB20_DMPULLDOWN |
				BIT_ANLG_USB20_DPPULLDOWN);
		regmap_update_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
				   BIT_ANLG_USB20_RESERVED, 0x200);
		break;

	case PHY_MODE_USB_DEVICE:
		dev_dbg(hsphy->dev, "%s(device)\n", __func__);
		regmap_set_bits(hsphy->aon_apb, hsphy->data->otg_ctrl_reg,
				BIT_AON_USB2_PHY_IDDIG);
		regmap_set_bits(hsphy->ana_regs, hsphy->data->reg_sel_cfg_reg,
				hsphy->data->reg_sel_mask);
		regmap_clear_bits(hsphy->ana_regs, hsphy->data->utmi_ctl2_reg,
				  BIT_ANLG_USB20_DMPULLDOWN |
				  BIT_ANLG_USB20_DPPULLDOWN);
		regmap_update_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
				   BIT_ANLG_USB20_RESERVED, 0);
		break;

	default:
		dev_dbg(hsphy->dev, "%s(other)\n", __func__);
		break;
	}

	/* enable to activate mode */
	regmap_set_bits(hsphy->aon_apb, hsphy->data->otg_test_reg,
			BIT_AON_OTG_VBUS_VALID_PHYREG);
	regmap_set_bits(hsphy->ana_regs, hsphy->data->utmi_ctl1_reg,
			BIT_ANLG_USB20_VBUSVLDEXT);

	return 0;
}

static const struct phy_ops sprd_hsphy_ops = {
	.init = sprd_hsphy_init,
	.power_on = sprd_hsphy_power_on,
	.power_off = sprd_hsphy_power_off,
	.set_mode = sprd_hsphy_set_mode,
	.owner = THIS_MODULE,
};

#ifdef SPRD_HSPHY_CHARGER_DETECT

#define SC2730_CHARGE_DET_FGU_CTRL      0x3A0
#define SC2730_ADC_OFFSET               0x1800
#define BIT_DP_DM_AUX_EN                BIT(1)
#define BIT_DP_DM_BC_ENB                BIT(0)
#define VOLT_LO_LIMIT                   1200
#define VOLT_HI_LIMIT                   600

/*
 * The VBUS-valid bits the vendor notifier also drives are left to the
 * generic phy callbacks above.
 */
static int sprd_hsphy_vbus_notify(struct notifier_block *nb,
				  unsigned long event, void *data)
{
	struct usb_phy *usb_phy = container_of(nb, struct usb_phy, vbus_nb);
	struct sprd_hsphy *phy = container_of(usb_phy, struct sprd_hsphy, usb_phy);

	/*
	 * usb_phy_set_charger_state() runs the charger detection, which
	 * sleeps for up to two seconds. This notifier is called from the
	 * Type-C interrupt handler, itself nested in the PMIC interrupt
	 * thread: detecting here would hold back every other PMIC interrupt,
	 * the ones of the PD controller included. The vendor kernel does not
	 * detect in this path either.
	 */
	phy->vbus_present = event;
	schedule_work(&phy->vbus_work);

	return 0;
}

static void sprd_hsphy_vbus_work(struct work_struct *work)
{
	struct sprd_hsphy *phy = container_of(work, struct sprd_hsphy, vbus_work);

	usb_phy_set_charger_state(&phy->usb_phy, phy->vbus_present ?
				  USB_CHARGER_PRESENT : USB_CHARGER_ABSENT);
}

static enum usb_charger_type sprd_hsphy_charger_detect(struct usb_phy *x)
{
	struct sprd_hsphy *phy = container_of(x, struct sprd_hsphy, usb_phy);

	return sc27xx_charger_detect(phy->pmic);
}

static void sprd_hsphy_dpdm_switch_to_phy(struct usb_phy *x, bool enable)
{
	struct sprd_hsphy *phy = container_of(x, struct sprd_hsphy, usb_phy);

	sc27xx_dpdm_switch_to_phy(phy->pmic, enable);
}

static int sc2730_voltage_cali(int voltage)
{
	return voltage*3/2;
}

static enum usb_charger_type sprd_hsphy_retry_charger_detect(struct usb_phy *x)
{
	struct sprd_hsphy *phy = container_of(x, struct sprd_hsphy, usb_phy);
	enum usb_charger_type type = UNKNOWN_TYPE;
	int dm_voltage = 0, dp_voltage = 0;
	int cnt = 20;

	if (!phy->dm || !phy->dp) {
		dev_info(x->dev, "iio resource is not ready, try again\n");
		phy->dp = devm_iio_channel_get(x->dev, "dp");
		phy->dm = devm_iio_channel_get(x->dev, "dm");
		if (IS_ERR(phy->dp))
			phy->dp = NULL;
		if (IS_ERR(phy->dm))
			phy->dm = NULL;
		if (!phy->dm || !phy->dp) {
			dev_err(x->dev, "phy->dp:%p, phy->dm:%p\n", phy->dp, phy->dm);
			return UNKNOWN_TYPE;
		}
	}

	regmap_update_bits(phy->pmic,
		SC2730_ADC_OFFSET | SC2730_CHARGE_DET_FGU_CTRL,
		BIT_DP_DM_AUX_EN | BIT_DP_DM_BC_ENB,
		BIT_DP_DM_AUX_EN);

	msleep(300);
	iio_read_channel_processed(phy->dp, &dp_voltage);
	dp_voltage = sc2730_voltage_cali(dp_voltage);
	pr_err("[%s]: dp_voltage = %d\n", __func__, dp_voltage);

	if (dp_voltage > VOLT_LO_LIMIT) {
		do {
			iio_read_channel_processed(phy->dm, &dm_voltage);
			dm_voltage = sc2730_voltage_cali(dm_voltage);
			pr_err("[%s]: dm_voltage = %d, cnt = %d\n", __func__, dm_voltage, cnt);

			if (dm_voltage > VOLT_LO_LIMIT) {
				type = DCP_TYPE;
				break;
			}
			msleep(100);
			cnt--;
			iio_read_channel_processed(phy->dp, &dp_voltage);
			dp_voltage = sc2730_voltage_cali(dp_voltage);
			pr_err("[%s]: dp_voltage = %d, cnt = %d\n", __func__, dp_voltage, cnt);

			if (dp_voltage  < VOLT_HI_LIMIT) {
				type = SDP_TYPE;
				break;
			}
		} while ((x->chg_state == USB_CHARGER_PRESENT) && cnt > 0);
	}

	if ((x->chg_state == USB_CHARGER_PRESENT) && (type == UNKNOWN_TYPE)) {
		type = FLOAT_TYPE;
	}

	regmap_update_bits(phy->pmic,
		SC2730_ADC_OFFSET | SC2730_CHARGE_DET_FGU_CTRL,
		BIT_DP_DM_AUX_EN | BIT_DP_DM_BC_ENB, 0);

	dev_dbg(x->dev, "correct type is %x\n", type);
	if (type != UNKNOWN_TYPE) {
		x->chg_type = type;
		schedule_work(&x->chg_work);
	}
	return type;
}

static void sprd_hsphy_usb_phy_remove(void *data)
{
	struct sprd_hsphy *phy = container_of(data, struct sprd_hsphy, usb_phy);

	usb_remove_phy(data);
	cancel_work_sync(&phy->vbus_work);
}

/*
 * Register the usb_phy carrying the charger detection. The PMIC regmap is
 * found the way the vendor driver finds it; without the PMIC syscon node
 * there is no charger detection and only the generic phy is provided.
 */
static int sprd_hsphy_usb_phy_add(struct sprd_hsphy *phy)
{
	struct device_node *regmap_np;
	struct platform_device *regmap_pdev;
	struct device *dev = phy->dev;
	struct usb_otg *otg;
	int ret;

	if (!of_device_is_compatible(dev->of_node, "sprd,ums512-hsphy"))
		return 0;

	regmap_np = of_find_compatible_node(NULL, NULL, "sprd,sc27xx-syscon");
	if (!regmap_np) {
		dev_dbg(dev, "unable to get syscon node\n");
		return 0;
	}

	regmap_pdev = of_find_device_by_node(regmap_np);
	of_node_put(regmap_np);
	if (!regmap_pdev)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "unable to get syscon platform device\n");

	phy->pmic = dev_get_regmap(regmap_pdev->dev.parent, NULL);
	put_device(&regmap_pdev->dev);
	if (!phy->pmic)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "unable to get pmic regmap device\n");

	otg = devm_kzalloc(dev, sizeof(*otg), GFP_KERNEL);
	if (!otg) {
		phy->pmic = NULL;
		return -ENOMEM;
	}

	phy->dp = devm_iio_channel_get(dev, "dp");
	phy->dm = devm_iio_channel_get(dev, "dm");
	if (IS_ERR(phy->dp)) {
		phy->dp = NULL;
		dev_warn(dev, "failed to get dp or dm channel\n");
	}
	if (IS_ERR(phy->dm)) {
		phy->dm = NULL;
		dev_warn(dev, "failed to get dp or dm channel\n");
	}

	phy->usb_phy.dev = dev;
	phy->usb_phy.label = "sprd-hsphy";
	phy->usb_phy.otg = otg;
	phy->usb_phy.type = USB_PHY_TYPE_USB2;
	INIT_WORK(&phy->vbus_work, sprd_hsphy_vbus_work);
	phy->usb_phy.vbus_nb.notifier_call = sprd_hsphy_vbus_notify;
	phy->usb_phy.charger_detect = sprd_hsphy_charger_detect;
	phy->usb_phy.dpdm_switch_to_phy = sprd_hsphy_dpdm_switch_to_phy;
	phy->usb_phy.retry_charger_detect = sprd_hsphy_retry_charger_detect;
	otg->usb_phy = &phy->usb_phy;

	ret = usb_add_phy_dev(&phy->usb_phy);
	if (ret) {
		phy->pmic = NULL;
		return dev_err_probe(dev, ret, "fail to add phy\n");
	}

	return devm_add_action_or_reset(dev, sprd_hsphy_usb_phy_remove,
					&phy->usb_phy);
}

static void sprd_hsphy_usb_phy_start(struct sprd_hsphy *phy)
{
	if (!phy->pmic)
		return;

	if (extcon_get_state(phy->usb_phy.edev, EXTCON_USB) > 0)
		usb_phy_set_charger_state(&phy->usb_phy, USB_CHARGER_PRESENT);
}

#else

static inline int sprd_hsphy_usb_phy_add(struct sprd_hsphy *phy)
{
	return 0;
}

static inline void sprd_hsphy_usb_phy_start(struct sprd_hsphy *phy)
{
}

#endif

static int sprd_hsphy_probe(struct platform_device *pdev)
{
	struct sprd_hsphy *hsphy;
	struct phy_provider *provider;
	struct phy *phy;
	int ret;

	hsphy = devm_kzalloc(&pdev->dev, sizeof(*hsphy), GFP_KERNEL);
	if (!hsphy)
		return -ENOMEM;

	hsphy->dev = &pdev->dev;

	hsphy->data = of_device_get_match_data(hsphy->dev);
	if (!hsphy->data)
		return -EINVAL;

	hsphy->aon_apb = syscon_regmap_lookup_by_phandle(hsphy->dev->of_node,
							 "sprd,syscon-aon-apb");
	if (IS_ERR(hsphy->aon_apb))
		return dev_err_probe(hsphy->dev, PTR_ERR(hsphy->aon_apb),
				     "failed to get AON APB syscon\n");

	hsphy->ana_regs = syscon_node_to_regmap(hsphy->dev->of_node->parent);
	if (IS_ERR(hsphy->ana_regs))
		return dev_err_probe(hsphy->dev, PTR_ERR(hsphy->ana_regs),
				     "failed to get ANLG_PHY_G2 syscon\n");

	ret = sprd_hsphy_usb_phy_add(hsphy);
	if (ret)
		return ret;

	phy = devm_phy_create(hsphy->dev, NULL, &sprd_hsphy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(hsphy->dev, PTR_ERR(phy),
				     "failed to create phy\n");

	phy_set_drvdata(phy, hsphy);

	provider = devm_of_phy_provider_register(hsphy->dev,
						 of_phy_simple_xlate);
	if (IS_ERR(provider))
		return dev_err_probe(hsphy->dev, PTR_ERR(provider),
				     "failed to register phy provider\n");

	sprd_hsphy_usb_phy_start(hsphy);

	return 0;
}

static const struct sprd_hsphy_data ums9230_data = {
	/* AON APB regs */
	.otg_test_reg		= 0x0204,
	.otg_ctrl_reg		= 0x0208,

	/* analog g2 regs */
	.pll_reg		= 0x001c,
	.pd_reg			= 0x0008,
	.utmi_ctl1_reg		= 0x0004,
	.utmi_ctl2_reg		= 0x000c,
	.trimming_reg		= 0x0010,
	.reg_sel_cfg_reg	= 0x0020,
	.reg_sel_mask		= BIT(2) | BIT(1),
};

static const struct sprd_hsphy_data ums512_data = {
	/* AON APB regs */
	.otg_test_reg		= 0x0204,
	.otg_ctrl_reg		= 0x0208,
	.apb_eb1		= 0x0004,
	.cgm_reg1		= 0x0138,
	.apb_rst1		= 0x0010,

	/* analog g2 regs (offsets from anlg_phy_g2 syscon base 0x323b0000) */
	.pll_reg		= 0x0070,	/* ISO_SW */
	.pd_reg			= 0x005c,	/* BATTER_PLL (PS_PD_L/S) */
	.utmi_ctl1_reg		= 0x0058,	/* UTMI_CTL1 */
	.utmi_ctl2_reg		= 0x0060,	/* UTMI_CTL2 */
	.trimming_reg		= 0x0064,	/* TRIMMING */
	.reg_sel_cfg_reg	= 0x0074,	/* REG_SEL_CFG_0 */
	.reg_sel_mask		= BIT(2) | BIT(1),
};

static const struct of_device_id sprd_hsphy_of_match[] = {
	{ .compatible = "sprd,ums512-hsphy", .data = &ums512_data },
	{ .compatible = "sprd,ums9230-hsphy", .data = &ums9230_data },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_hsphy_of_match);

static struct platform_driver sprd_hsphy_driver = {
	.probe	= sprd_hsphy_probe,
	.driver	= {
		.name		= "sprd-usb2-phy",
		.of_match_table	= sprd_hsphy_of_match,
	},
};

module_platform_driver(sprd_hsphy_driver);

MODULE_AUTHOR("Otto Pflüger <otto.pflueger@abscue.de>");
MODULE_DESCRIPTION("Unisoc USB2 PHY driver");
MODULE_LICENSE("GPL");
