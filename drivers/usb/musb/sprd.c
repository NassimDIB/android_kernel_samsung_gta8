// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2024 Otto Pflüger
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/extcon.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/usb/phy.h>
#include <linux/usb/role.h>
#include <linux/usb/sc27xx_typec.h>
#include "musb_core.h"
#include "sprd_dma.h"

struct sprd_glue {
	struct device *dev;
	struct musb *musb;
	struct platform_device *musb_pdev;
	struct phy *phy;
	struct clk *clk;
	enum usb_role role;
	enum usb_role role_suspended;
	struct usb_role_switch *role_sw;
	struct regulator *vbus;
	struct extcon_dev *edev;
	struct notifier_block extcon_nb;
	struct work_struct extcon_work;
	struct wakeup_source *wake_lock;

	/*
	 * Charger detection of the vendor glue. All of it is unused unless
	 * the node has a "usb-phy".
	 */
	struct usb_phy *xceiv;
	struct mutex cable_lock;
	spinlock_t lock;
	bool retry_charger_detect;
	bool charging_mode;
	bool use_pdhub_c2c;
};

static int boot_charging;

static int sprd_otg_switch_set(struct sprd_glue *glue, enum usb_role role)
{
	struct musb *musb = glue->musb;
	unsigned long flags;
	u8 devctl;
	int ret;

	if (role == glue->role)
		return 0;

	devctl = musb_readb(musb->mregs, MUSB_DEVCTL);

	if (glue->role != USB_ROLE_NONE) {
		/*
		 * Leaving host role: tell the root hub the port lost its
		 * connection. Detach is signalled out of band by the TCPM (no ID
		 * pin on this board), so the controller never raises a disconnect
		 * interrupt of its own and usbcore would otherwise keep the
		 * enumerated device around forever.
		 */
		if (glue->role == USB_ROLE_HOST) {
			spin_lock_irqsave(&musb->lock, flags);
			if (musb->port1_status & USB_PORT_STAT_ENABLE)
				musb_root_disconnect(musb);
			spin_unlock_irqrestore(&musb->lock, flags);
		}

		/* force disconnect */
		musb->is_active = 0;
		devctl &= ~MUSB_DEVCTL_SESSION;
		musb_writeb(musb->mregs, MUSB_DEVCTL, devctl);
		phy_power_off(glue->phy);
		/* wait for disconnect event */
		msleep(20);
		/* drop VBUS if we were sourcing it as host */
		if (glue->role == USB_ROLE_HOST && glue->vbus)
			regulator_disable(glue->vbus);
	}

	switch (role) {
	case USB_ROLE_HOST:
		/*
		 * The TCPM only resolves the data/power role; sourcing VBUS is
		 * ours to do, via the charger's OTG boost regulator.
		 */
		if (glue->vbus) {
			ret = regulator_enable(glue->vbus);
			if (ret)
				dev_err(glue->dev,
					"failed to enable vbus: %d\n", ret);
		}
		musb_set_state(musb, OTG_STATE_A_IDLE);
		MUSB_HST_MODE(musb);
		phy_power_on(glue->phy);
		phy_set_mode(glue->phy, PHY_MODE_USB_HOST);
		/*
		 * Nothing else starts the controller in host role: port_mode is
		 * MUSB_OTG, so musb_has_gadget() is false and the root hub's
		 * SetPortFeature(POWER) path skips musb_start(). Without it the
		 * USB interrupts are never enabled and no attach is ever seen,
		 * even though VBUS is live. Start it here, as the peripheral
		 * branch below does, then assert the session: musb_start() reads
		 * DEVCTL itself and would drop a session bit set beforehand.
		 */
		musb_start(musb);
		musb->is_active = 1;
		musb_writeb(musb->mregs, MUSB_DEVCTL,
			    musb_readb(musb->mregs, MUSB_DEVCTL) |
			    MUSB_DEVCTL_SESSION);
		break;
	case USB_ROLE_DEVICE:
		MUSB_DEV_MODE(musb);
		phy_power_on(glue->phy);
		phy_set_mode(glue->phy, PHY_MODE_USB_DEVICE);
		/* This SoC's phy force-asserts VBUS with no session edge, so
		 * start the controller and assert a peripheral session + D+
		 * pullup ourselves so the host enumerates.
		 */
		musb_start(musb);
		musb->is_active = 1;
		musb_set_state(musb, OTG_STATE_B_PERIPHERAL);
		musb_writeb(musb->mregs, MUSB_DEVCTL,
			    musb_readb(musb->mregs, MUSB_DEVCTL) |
			    MUSB_DEVCTL_SESSION);
		musb_writeb(musb->mregs, MUSB_POWER,
			    musb_readb(musb->mregs, MUSB_POWER) |
			    MUSB_POWER_HSENAB | MUSB_POWER_SOFTCONN);
		break;
	case USB_ROLE_NONE:
	default:
		/* keep phy turned off */
		break;
	}

	glue->role = role;

	return 0;
}

static enum usb_charger_type
musb_sprd_retry_charger_detect(struct sprd_glue *glue)
{
	enum usb_charger_type type = UNKNOWN_TYPE;
	struct usb_phy *usb_phy = glue->xceiv;
	struct musb *musb = glue->musb;
	unsigned long flags = 0;
	u8 pwr;

	dev_info(glue->dev, "%s enter\n", __func__);
	spin_lock_irqsave(&glue->lock, flags);
	glue->retry_charger_detect = true;
	spin_unlock_irqrestore(&glue->lock, flags);
	if (!clk_prepare_enable(glue->clk)) {
		/* the vendor glue powers the phy with usb_phy_init() here */
		phy_power_on(glue->phy);
		musb_writeb(musb->mregs, MUSB_INTRUSBE, 0);
		musb_writeb(musb->mregs, MUSB_INTRTXE, 0);
		musb_writeb(musb->mregs, MUSB_INTRRXE, 0);
		pwr = musb_readb(musb->mregs, MUSB_POWER);
		pwr |= MUSB_POWER_SOFTCONN;
		musb_writeb(musb->mregs, MUSB_POWER, pwr);

		type = usb_phy->retry_charger_detect(glue->xceiv);

		pwr = musb_readb(musb->mregs, MUSB_POWER);
		pwr &= ~MUSB_POWER_SOFTCONN;
		musb_writeb(musb->mregs, MUSB_POWER, pwr);
		/*  flush pending interrupts */
		spin_lock_irqsave(&glue->lock, flags);
		glue->retry_charger_detect = false;
		spin_unlock_irqrestore(&glue->lock, flags);
		musb_readb(musb->mregs, MUSB_INTRUSB);
		musb_readw(musb->mregs, MUSB_INTRTXE);
		/* and usb_phy_shutdown() here */
		phy_power_off(glue->phy);
		clk_disable_unprepare(glue->clk);
	}
	return type;
}

static bool musb_sprd_is_connect_host(struct sprd_glue *glue)
{
	struct usb_phy *usb_phy = glue->xceiv;
	enum usb_charger_type type = usb_phy->charger_detect(usb_phy);

	dev_info(glue->dev, "%s type = %d\n", __func__, type);
	if ((type == UNKNOWN_TYPE) &&
		 usb_phy->retry_charger_detect) {
		if (extcon_get_state(glue->edev, EXTCON_USB) > 0) {
			dev_info(glue->dev,
			 "%s, start unisoc second charger detect\n",
			 __func__);
			type = musb_sprd_retry_charger_detect(glue);
		}
	}
	if (type == SDP_TYPE || type == CDP_TYPE)
		return true;

	return false;
}

#ifndef MODULE
static __init int musb_sprd_charger_mode(char *str)
{
	if (strcmp(str, "charger"))
		boot_charging = 0;
	else
		boot_charging = 1;

	return 0;
}
__setup("androidboot.mode=", musb_sprd_charger_mode);
#endif

static void sprd_musb_switch_dpdm_to_usb(struct sprd_glue *glue, bool enable)
{
	struct usb_phy *usb_phy = glue->xceiv;

	if (usb_phy->dpdm_switch_to_phy)
		usb_phy->dpdm_switch_to_phy(usb_phy, enable);
}

/*
 * Like the vendor glue, stay awake while the controller runs: suspending would
 * drop the link under adb or a file transfer. A charger leaves it stopped.
 */
static void sprd_musb_update_wake_lock(struct sprd_glue *glue)
{
	if (glue->role != USB_ROLE_NONE)
		__pm_stay_awake(glue->wake_lock);
	else
		__pm_relax(glue->wake_lock);
}

/*
 * Cable handling of the vendor glue's work, around the role switching of
 * this glue: a cable in device role only gets the controller when the
 * charger detection finds a host on the other end (SDP or CDP), otherwise
 * the port stays off and only charges.
 */
static int sprd_musb_cable_set(struct sprd_glue *glue, enum usb_role role)
{
	struct usb_phy *usb_phy = glue->xceiv;
	enum usb_role old_role;
	unsigned long flags;
	bool charging;
	int ret = 0;

	if (!usb_phy) {
		ret = sprd_otg_switch_set(glue, role);
		sprd_musb_update_wake_lock(glue);
		return ret;
	}

	mutex_lock(&glue->cable_lock);

	if (role == glue->role && role != USB_ROLE_NONE)
		goto out;

	switch (role) {
	case USB_ROLE_HOST:
		usb_phy_set_event(usb_phy, USB_EVENT_ID);
		break;
	case USB_ROLE_DEVICE:
		usb_phy_set_event(usb_phy, USB_EVENT_VBUS);
		break;
	default:
		usb_phy_set_event(usb_phy, USB_EVENT_NONE);
		break;
	}

	old_role = glue->role;
	if (old_role != USB_ROLE_NONE) {
		/* disconnect of the running role */
		if (glue->use_pdhub_c2c && old_role == USB_ROLE_HOST)
			usb_phy->chg_type = UNKNOWN_TYPE;

		ret = sprd_otg_switch_set(glue, USB_ROLE_NONE);
		if (ret)
			goto out;

		if (glue->use_pdhub_c2c && !sc27xx_get_dr_swap_flag())
			sprd_musb_switch_dpdm_to_usb(glue, 0);
	}

	if (role == USB_ROLE_NONE) {
		spin_lock_irqsave(&glue->lock, flags);
		glue->charging_mode = false;
		spin_unlock_irqrestore(&glue->lock, flags);
		goto out;
	}

	if (glue->charging_mode) {
		if (role == USB_ROLE_DEVICE)
			goto out;

		spin_lock_irqsave(&glue->lock, flags);
		glue->charging_mode = false;
		spin_unlock_irqrestore(&glue->lock, flags);
	}

	/*
	 * If the charger type is not SDP or CDP type, it does
	 * not need to resume the device, just charging.
	 */
	if (glue->use_pdhub_c2c)
		charging = (role == USB_ROLE_DEVICE &&
			    !sc27xx_get_dr_swap_flag() &&
			    !musb_sprd_is_connect_host(glue)) || boot_charging;
	else
		charging = (role == USB_ROLE_DEVICE &&
			    !musb_sprd_is_connect_host(glue)) || boot_charging;

	if (charging) {
		spin_lock_irqsave(&glue->lock, flags);
		glue->charging_mode = true;
		spin_unlock_irqrestore(&glue->lock, flags);

		dev_info(glue->dev,
			 "Don't need resume musb device in charging mode!\n");
		goto out;
	}

	if (glue->use_pdhub_c2c)
		sprd_musb_switch_dpdm_to_usb(glue, 1);

	ret = sprd_otg_switch_set(glue, role);

out:
	sprd_musb_update_wake_lock(glue);
	mutex_unlock(&glue->cable_lock);

	return ret;
}

static int musb_usb_role_sx_set(struct usb_role_switch *sw, enum usb_role role)
{
	return sprd_musb_cable_set(usb_role_switch_get_drvdata(sw), role);
}

static enum usb_role musb_usb_role_sx_get(struct usb_role_switch *sw)
{
	struct sprd_glue *glue = usb_role_switch_get_drvdata(sw);

	return glue->role;
}

/*
 * Cable detection from the PMIC Type-C controller, as the vendor glue does:
 * EXTCON_USB_HOST means an accessory to power and enumerate, EXTCON_USB a
 * host or charger on the other end.
 */
static enum usb_role sprd_extcon_role(struct sprd_glue *glue)
{
	if (extcon_get_state(glue->edev, EXTCON_USB_HOST) > 0)
		return USB_ROLE_HOST;
	if (extcon_get_state(glue->edev, EXTCON_USB) > 0)
		return USB_ROLE_DEVICE;

	return USB_ROLE_NONE;
}

static void sprd_extcon_work(struct work_struct *work)
{
	struct sprd_glue *glue = container_of(work, struct sprd_glue,
					      extcon_work);
	enum usb_role role = sprd_extcon_role(glue);

	if (!glue->role_sw)
		return;

	dev_info(glue->dev, "cable detection: %s\n", usb_role_string(role));
	usb_role_switch_set_role(glue->role_sw, role);
}

static int sprd_extcon_notifier(struct notifier_block *nb,
				unsigned long event, void *data)
{
	struct sprd_glue *glue = container_of(nb, struct sprd_glue, extcon_nb);

	schedule_work(&glue->extcon_work);

	return NOTIFY_DONE;
}

static int sprd_otg_switch_init(struct sprd_glue *glue)
{
	struct usb_role_switch_desc role_sx_desc = { 0 };

	role_sx_desc.set = musb_usb_role_sx_set;
	role_sx_desc.get = musb_usb_role_sx_get;
	role_sx_desc.allow_userspace_control = true;
	role_sx_desc.fwnode = dev_fwnode(glue->dev);
	role_sx_desc.driver_data = glue;
	glue->role_sw = usb_role_switch_register(glue->dev, &role_sx_desc);

	return PTR_ERR_OR_ZERO(glue->role_sw);
}

static void sprd_otg_switch_exit(struct sprd_glue *glue)
{
	return usb_role_switch_unregister(glue->role_sw);
}

static irqreturn_t sprd_musb_interrupt(int irq, void *__hci)
{
	unsigned long flags;
	irqreturn_t retval = IRQ_NONE;
	struct musb *musb = __hci;
	struct sprd_glue *glue = dev_get_drvdata(musb->controller->parent);
	u32 int_dma;
	u8 mask8;

	/* In order to implement 2nd charger detection
	 * initialize musb controller, so musb IRQ may
	 * happen during 2nd charger detection flow.
	 * In this case: USB handler clear IRQ & SOFT_CONN.
	 */
	if (glue->xceiv) {
		spin_lock(&glue->lock);
		if (glue->retry_charger_detect) {
			spin_unlock(&glue->lock);
			mask8 = musb_readb(musb->mregs, MUSB_POWER);
			mask8 &= ~MUSB_POWER_SOFTCONN;
			musb_writeb(musb->mregs, MUSB_POWER, mask8);
			dev_err(musb->controller,
				"interrupt status: 0x%x 0x%x - 0x%x 0x%x - 0x%x 0%x\n",
				 musb_readb(musb->mregs, MUSB_INTRUSBE),
				 musb_readb(musb->mregs, MUSB_INTRUSB),
				 musb_readw(musb->mregs, MUSB_INTRTXE),
				 musb_readw(musb->mregs, MUSB_INTRTX),
				 musb_readw(musb->mregs, MUSB_INTRRXE),
				 musb_readw(musb->mregs, MUSB_INTRRX));
			return retval;
		}
		spin_unlock(&glue->lock);
	}

	spin_lock_irqsave(&musb->lock, flags);
	musb->int_usb = musb_readb(musb->mregs, MUSB_INTRUSB);
	musb->int_rx = musb_readw(musb->mregs, MUSB_INTRRX);
	musb->int_tx = musb_readw(musb->mregs, MUSB_INTRTX);

	int_dma = musb_readl(musb->mregs, MUSB_DMA_INTR_MASK_STATUS);

	if (musb->int_usb || musb->int_tx || musb->int_rx)
		retval = musb_interrupt(musb);

	if (int_dma)
		retval |= sprd_musb_dma_interrupt(musb, int_dma);

	spin_unlock_irqrestore(&musb->lock, flags);

	return retval;
}

static int sprd_musb_set_mode(struct musb *musb, u8 mode)
{
	struct device *dev = musb->controller;
	struct sprd_glue *glue = dev_get_drvdata(dev->parent);
	enum usb_role new_role;

	switch (mode) {
	case MUSB_HOST:
		new_role = USB_ROLE_HOST;
		break;
	case MUSB_PERIPHERAL:
		new_role = USB_ROLE_DEVICE;
		break;
	case MUSB_OTG:
		/* no role source yet: start in the board's default role */
		new_role = glue->edev ? sprd_extcon_role(glue) : USB_ROLE_NONE;
		if (new_role == USB_ROLE_NONE &&
		    usb_get_role_switch_default_mode(glue->dev) ==
		    USB_DR_MODE_PERIPHERAL)
			new_role = USB_ROLE_DEVICE;
		/* cable present at boot: same path as a later plug */
		if (glue->xceiv) {
			sprd_musb_cable_set(glue, new_role);
			return 0;
		}
		break;
	default:
		dev_err(glue->dev, "Invalid mode request\n");
		return -EINVAL;
	}

	sprd_otg_switch_set(glue, new_role);

	return 0;
}

static int sprd_musb_init(struct musb *musb)
{
	struct device *dev = musb->controller;
	struct sprd_glue *glue = dev_get_drvdata(dev->parent);
	int ret;

	glue->musb = musb;
	musb->phy = glue->phy;
	musb->is_host = false;
	musb->isr = sprd_musb_interrupt;

	ret = phy_init(glue->phy);
	if (ret)
		return ret;

	if (musb->port_mode == MUSB_OTG) {
		ret = sprd_otg_switch_init(glue);
		if (ret)
			goto err_otg_switch_init;
	}

	return 0;

err_otg_switch_init:
	phy_exit(glue->phy);

	return ret;
}

static int sprd_musb_exit(struct musb *musb)
{
	struct device *dev = musb->controller;
	struct sprd_glue *glue = dev_get_drvdata(dev->parent);

	sprd_otg_switch_set(glue, USB_ROLE_NONE);
	sprd_otg_switch_exit(glue);
	phy_exit(glue->phy);
	clk_disable_unprepare(glue->clk);

	return 0;
}

static const struct musb_platform_ops sprd_musb_ops = {
	.quirks = MUSB_DMA_SPRD,
	.init = sprd_musb_init,
	.exit = sprd_musb_exit,
	.dma_init = sprd_musb_dma_controller_create,
	.dma_exit = sprd_musb_dma_controller_destroy,
	.set_mode = sprd_musb_set_mode,
};

#define SPRD_MUSB_MAX_EP_NUM	16
#define SPRD_MUSB_RAM_BITS	13

static struct musb_fifo_cfg sprd_musb_mode_cfg[] = {
	MUSB_EP_FIFO_DOUBLE(1, FIFO_TX, 512),
	MUSB_EP_FIFO_SINGLE(1, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(2, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(2, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(3, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(3, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(4, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(4, FIFO_RX, 512),
	MUSB_EP_FIFO_SINGLE(5, FIFO_TX, 1024),
	MUSB_EP_FIFO_SINGLE(5, FIFO_RX, 4096),
	MUSB_EP_FIFO_DOUBLE(6, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(6, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(7, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(7, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(8, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(8, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(9, FIFO_TX, 1024),
	MUSB_EP_FIFO_DOUBLE(9, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(10, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(10, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(11, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(11, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(12, FIFO_TX, 512),
	MUSB_EP_FIFO_DOUBLE(12, FIFO_RX, 512),
	MUSB_EP_FIFO_DOUBLE(13, FIFO_TX, 8),
	MUSB_EP_FIFO_DOUBLE(13, FIFO_RX, 8),
	MUSB_EP_FIFO_DOUBLE(14, FIFO_TX, 8),
	MUSB_EP_FIFO_DOUBLE(14, FIFO_RX, 8),
	MUSB_EP_FIFO_DOUBLE(15, FIFO_TX, 8),
	MUSB_EP_FIFO_DOUBLE(15, FIFO_RX, 8),
};

static const struct musb_hdrc_config sprd_musb_hdrc_config = {
	.fifo_cfg = sprd_musb_mode_cfg,
	.fifo_cfg_size = ARRAY_SIZE(sprd_musb_mode_cfg),
	.multipoint = true,
	.dyn_fifo = true,
	.num_eps = SPRD_MUSB_MAX_EP_NUM,
	.ram_bits = SPRD_MUSB_RAM_BITS,
};

static const struct platform_device_info sprd_dev_info = {
	.name = "musb-hdrc",
	.id = PLATFORM_DEVID_AUTO,
	.dma_mask = DMA_BIT_MASK(32),
};

static int sprd_musb_probe(struct platform_device *pdev)
{
	struct musb_hdrc_platform_data *pdata;
	struct sprd_glue *glue;
	struct platform_device_info pinfo;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	int ret;

	glue = devm_kzalloc(dev, sizeof(*glue), GFP_KERNEL);
	if (!glue)
		return -ENOMEM;

	glue->dev = dev;
	pdata = devm_kzalloc(dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return -ENOMEM;

	ret = of_platform_populate(np, NULL, NULL, dev);
	if (ret)
		return dev_err_probe(dev, ret,
				"failed to create child devices at %p\n", np);

	glue->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(glue->clk))
		return dev_err_probe(dev, PTR_ERR(glue->clk),
				"failed to get clock\n");

	pdata->config = &sprd_musb_hdrc_config;
	pdata->platform_ops = &sprd_musb_ops;
	pdata->mode = usb_get_dr_mode(dev);

	if (IS_ENABLED(CONFIG_USB_MUSB_HOST))
		pdata->mode = USB_DR_MODE_HOST;
	else if (IS_ENABLED(CONFIG_USB_MUSB_GADGET))
		pdata->mode = USB_DR_MODE_PERIPHERAL;

	glue->role = USB_ROLE_NONE;

	glue->phy = devm_of_phy_get_by_index(dev, dev->of_node, 0);
	if (IS_ERR(glue->phy)) {
		return dev_err_probe(dev, PTR_ERR(glue->phy),
			"failed to get phy\n");
	}

	/*
	 * Optional usb_phy doing the charger detection ("usb-phy" as in the
	 * vendor device tree). Without it nothing of the detection runs.
	 */
	spin_lock_init(&glue->lock);
	mutex_init(&glue->cable_lock);
	if (of_property_present(np, "usb-phy")) {
		glue->xceiv = devm_usb_get_phy_by_phandle(dev, "usb-phy", 0);
		if (IS_ERR(glue->xceiv))
			return dev_err_probe(dev, PTR_ERR(glue->xceiv),
					     "Error getting usb-phy\n");
	}
	glue->use_pdhub_c2c = of_property_read_bool(np, "use_pdhub_c2c");

	/*
	 * Optional VBUS supply for host mode. On boards with a TCPM the PD
	 * block drives VBUS instead, so absence is not an error.
	 */
	glue->vbus = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(glue->vbus)) {
		ret = PTR_ERR(glue->vbus);
		if (ret == -EPROBE_DEFER)
			return dev_err_probe(dev, ret, "failed to get vbus\n");
		glue->vbus = NULL;
	}

	INIT_WORK(&glue->extcon_work, sprd_extcon_work);
	if (of_property_present(np, "extcon")) {
		glue->edev = extcon_get_edev_by_phandle(dev, 0);
		if (IS_ERR(glue->edev))
			return dev_err_probe(dev, PTR_ERR(glue->edev),
					     "failed to get extcon\n");

		glue->extcon_nb.notifier_call = sprd_extcon_notifier;
		ret = devm_extcon_register_notifier_all(dev, glue->edev,
							&glue->extcon_nb);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register extcon notifier\n");
	}

	platform_set_drvdata(pdev, glue);

	glue->wake_lock = wakeup_source_register(dev, "musb-sprd");
	if (!glue->wake_lock)
		return -ENOMEM;

	ret = clk_prepare_enable(glue->clk);
	if (ret)
		goto err_clk;

	pinfo = sprd_dev_info;
	pinfo.parent = dev;
	pinfo.res = pdev->resource;
	pinfo.num_res = pdev->num_resources;
	pinfo.data = pdata;
	pinfo.size_data = sizeof(*pdata);
	pinfo.fwnode = of_fwnode_handle(np);
	pinfo.of_node_reused = true;

	glue->musb_pdev = platform_device_register_full(&pinfo);
	if (IS_ERR(glue->musb_pdev)) {
		ret = PTR_ERR(glue->musb_pdev);
		dev_err(dev, "failed to register musb device: %d\n", ret);
		goto err_device_register;
	}

	return 0;

err_device_register:
	clk_disable_unprepare(glue->clk);
err_clk:
	wakeup_source_unregister(glue->wake_lock);

	return ret;
}

static void sprd_musb_remove(struct platform_device *pdev)
{
	struct sprd_glue *glue = platform_get_drvdata(pdev);

	platform_device_unregister(glue->musb_pdev);
	wakeup_source_unregister(glue->wake_lock);
}

/*
 * Leaving the phy powered and the session asserted across suspend keeps the SoC
 * out of deep sleep: the PSCI call returns immediately without ever sleeping, no
 * device suspend fails and no Linux IRQ is reported as the wakeup, so this is
 * invisible from the usual PM debugging. It only bites once the audio subsystem
 * has also run since boot -- either condition alone still sleeps -- which is why
 * it took so long to pin on USB. Drop the role for the duration of suspend and
 * put it back on resume; that is exactly what writing "none" to the role switch
 * does, which is how this was confirmed on hardware.
 */
static int sprd_musb_suspend(struct device *dev)
{
	struct sprd_glue *glue = dev_get_drvdata(dev);

	/* No musb yet means no phy powered and nothing to tear down. */
	if (!glue->musb || glue->role == USB_ROLE_NONE)
		return 0;

	glue->role_suspended = glue->role;

	return sprd_otg_switch_set(glue, USB_ROLE_NONE);
}

static int sprd_musb_resume(struct device *dev)
{
	struct sprd_glue *glue = dev_get_drvdata(dev);
	enum usb_role role = glue->role_suspended;

	if (role == USB_ROLE_NONE)
		return 0;

	glue->role_suspended = USB_ROLE_NONE;

	/*
	 * The TCPM only notifies on a role *change*, so it will not re-assert
	 * the role it already believes is current -- restoring it here is what
	 * keeps a cable that stayed plugged in across suspend working.
	 */
	return sprd_otg_switch_set(glue, role);
}

static DEFINE_SIMPLE_DEV_PM_OPS(sprd_musb_pm_ops, sprd_musb_suspend,
				sprd_musb_resume);

#ifdef CONFIG_OF
static const struct of_device_id sprd_musb_match[] = {
	{ .compatible = "sprd,musb" },
	{ }
};
MODULE_DEVICE_TABLE(of, sprd_musb_match);
#endif

static struct platform_driver sprd_musb_driver = {
	.probe = sprd_musb_probe,
	.remove = sprd_musb_remove,
	.driver = {
		   .name = "musb-sprd",
		   .pm = pm_sleep_ptr(&sprd_musb_pm_ops),
		   .of_match_table = of_match_ptr(sprd_musb_match),
	},
};

module_platform_driver(sprd_musb_driver);

MODULE_DESCRIPTION("Unisoc MUSB Glue Layer");
MODULE_LICENSE("GPL v2");
