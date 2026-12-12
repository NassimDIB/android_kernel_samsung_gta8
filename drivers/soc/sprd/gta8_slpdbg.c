// SPDX-License-Identifier: GPL-2.0-only
/*
 * UMS512 sleep diagnostics: snapshot the registers that condition AP deep
 * sleep at the very end of suspend (syscore stage) and report them on resume.
 * Strictly read-only. Register list follows the vendor power debug log.
 */
#define pr_fmt(fmt) "gta8-slpdbg: " fmt

#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/suspend.h>
#include <linux/syscore_ops.h>

static bool slpdbg_enable = true;
module_param_named(enable, slpdbg_enable, bool, 0644);
MODULE_PARM_DESC(enable, "Report sleep-condition registers around system suspend");

enum { BLK_AP_AHB, BLK_AP_APB, BLK_AON_APB, BLK_PMU_APB, BLK_NUM };

static const phys_addr_t slpdbg_base[BLK_NUM] = {
	[BLK_AP_AHB] = 0x20100000,
	[BLK_AP_APB] = 0x71000000,
	[BLK_AON_APB] = 0x327d0000,
	[BLK_PMU_APB] = 0x327e0000,
};

static const struct {
	u8 blk;
	u16 off;
	const char *name;
} slpdbg_regs[] = {
	{ BLK_AP_AHB, 0x000, "AP_AHB.AHB_EB" },
	{ BLK_AP_AHB, 0x00c, "AP_AHB.AP_SYS_FORCE_SLEEP_CFG" },
	{ BLK_AP_APB, 0x000, "AP_APB.APB_EB" },
	{ BLK_AON_APB, 0x000, "AON_APB.APB_EB0" },
	{ BLK_AON_APB, 0x004, "AON_APB.APB_EB1" },
	{ BLK_AON_APB, 0x008, "AON_APB.APB_EB2" },
	{ BLK_AON_APB, 0x124, "AON_APB.SP_CFG_BUS" },
	{ BLK_AON_APB, 0x14c, "AON_APB.AUDCP_CTRL" },
	{ BLK_PMU_APB, 0x024, "PMU_APB.PD_MM_TOP_CFG" },
	{ BLK_PMU_APB, 0x030, "PMU_APB.PD_GPU_TOP_CFG0" },
	{ BLK_PMU_APB, 0x05c, "PMU_APB.PD_AUDCP_AUDDSP_CFG" },
	{ BLK_PMU_APB, 0x060, "PMU_APB.PD_AUDCP_SYS_CFG" },
	{ BLK_PMU_APB, 0x0b8, "PMU_APB.PWR_STATUS4_DBG" },
	{ BLK_PMU_APB, 0x0bc, "PMU_APB.PWR_STATUS0_DBG" },
	{ BLK_PMU_APB, 0x0c0, "PMU_APB.PWR_STATUS1_DBG" },
	{ BLK_PMU_APB, 0x0c4, "PMU_APB.PWR_STATUS2_DBG" },
	{ BLK_PMU_APB, 0x10c, "PMU_APB.PWR_STATUS3_DBG" },
	{ BLK_PMU_APB, 0x0cc, "PMU_APB.SLEEP_CTRL" },
	{ BLK_PMU_APB, 0x0d4, "PMU_APB.SLEEP_STATUS" },
	{ BLK_PMU_APB, 0x234, "PMU_APB.LIGHT_SLEEP_MON" },
	{ BLK_PMU_APB, 0x378, "PMU_APB.APCPU_PWR_STATE0" },
	{ BLK_PMU_APB, 0x37c, "PMU_APB.APCPU_PWR_STATE1" },
	{ BLK_PMU_APB, 0x3d8, "PMU_APB.APCPU_MODE_STATE0" },
	{ BLK_PMU_APB, 0x3dc, "PMU_APB.APCPU_MODE_STATE1" },
};

static void __iomem *slpdbg_map[BLK_NUM];
static u32 slpdbg_before[ARRAY_SIZE(slpdbg_regs)];
static unsigned int slpdbg_count;

static int slpdbg_suspend(void)
{
	unsigned int i;

	if (!slpdbg_enable)
		return 0;
	for (i = 0; i < ARRAY_SIZE(slpdbg_regs); i++)
		slpdbg_before[i] = readl(slpdbg_map[slpdbg_regs[i].blk] +
					 slpdbg_regs[i].off);
	return 0;
}

static void slpdbg_resume(void)
{
	unsigned int i;

	if (!slpdbg_enable)
		return;
	slpdbg_count++;
	for (i = 0; i < ARRAY_SIZE(slpdbg_regs); i++)
		pr_info("#%u %-30s suspend=%08x resume=%08x\n", slpdbg_count,
			slpdbg_regs[i].name, slpdbg_before[i],
			readl(slpdbg_map[slpdbg_regs[i].blk] + slpdbg_regs[i].off));
}

static struct syscore_ops slpdbg_ops = {
	.suspend = slpdbg_suspend,
	.resume = slpdbg_resume,
};

static int slpdbg_pm_notify(struct notifier_block *nb, unsigned long event,
			    void *unused)
{
	if (slpdbg_enable)
		pr_info("notifier %lu: PWR_STATUS3=%08x PWR_STATUS4=%08x MM_CFG=%08x GPU_CFG0=%08x AON_EB0=%08x\n",
			event, readl(slpdbg_map[BLK_PMU_APB] + 0x10c),
			readl(slpdbg_map[BLK_PMU_APB] + 0x0b8),
			readl(slpdbg_map[BLK_PMU_APB] + 0x024),
			readl(slpdbg_map[BLK_PMU_APB] + 0x030),
			readl(slpdbg_map[BLK_AON_APB] + 0x000));
	return NOTIFY_DONE;
}

static struct notifier_block slpdbg_nb = {
	.notifier_call = slpdbg_pm_notify,
};

static int __init slpdbg_init(void)
{
	unsigned int i;

	if (!of_machine_is_compatible("sprd,ums512"))
		return 0;
	for (i = 0; i < BLK_NUM; i++) {
		slpdbg_map[i] = ioremap(slpdbg_base[i], 0x1000);
		if (!slpdbg_map[i]) {
			while (i--)
				iounmap(slpdbg_map[i]);
			return -ENOMEM;
		}
	}
	register_syscore_ops(&slpdbg_ops);
	register_pm_notifier(&slpdbg_nb);
	pr_info("ready, %zu registers\n", ARRAY_SIZE(slpdbg_regs));
	return 0;
}
late_initcall(slpdbg_init);
