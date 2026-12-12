// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc CPP (scaler / rotation block), lite_r6p0 of sharkl5pro (UMS512).
 *
 * Copyright (C) 2020-2021 UNISOC Communications Inc.
 *
 * SoC side of the block: clocks, resets, QoS and the registers of its IOMMU.
 * Everything here but cpphw_probe() and the capability getters needs the
 * multimedia domain on and its bus clocks running.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sprd_iommu.h>

#include "cpp_drv.h"
#include "cpp_reg.h"
#include "cpp_block.h"
#include "cpp_hw.h"

#ifdef pr_fmt
#undef pr_fmt
#endif
#define pr_fmt(fmt) "CPP_HW: %d %d %s : "\
	fmt, current->pid, __LINE__, __func__

static int cpphw_bypass_path_support(void *cpp_handle)
{
	return CPP_BP_SUPPORT;
}

static int cpphw_slice_support(void *cpp_handle)
{
	return CPP_SLICE_SUPPORT;
}

static int cpphw_zoom_up_support(void *cpp_handle)
{
	return CPP_ZOOM_UP_SUPPORT;
}

static int cpphw_qos_set(void *cpp_soc_handle)
{
	struct cpp_hw_soc_info *soc_cpp = cpp_soc_handle;

	if (!soc_cpp) {
		pr_err("fail to get valid input ptr\n");
		return -EINVAL;
	}
	CPP_REG_MWR(CPP_AXIM_CHN_SET, CPP_AXIM_CHN_SET_QOS_MASK,
		    soc_cpp->awrqos);
	return 0;
}

static int cpphw_mmu_set(void *cpp_soc_handle)
{
	if (!cpp_soc_handle) {
		pr_err("fail to get valid input ptr\n");
		return -EINVAL;
	}
	CPP_REG_AWR(CPP_MMU_EN, (0xfffffffe));
	CPP_REG_OWR(MMU_PPN_RANGE1, (0xfff));
	CPP_REG_OWR(MMU_PPN_RANGE2, (0xfff));
	return 0;
}

/*
 * The vendor IOMMU driver programs its registers again at every first mapping,
 * that is for every job of this block. Here they are written by
 * sprd_iommu_restore() only, so it follows every reset.
 */
static int cpphw_reset(struct cpp_hw_soc_info *soc_cpp, unsigned int mask)
{
	struct device *dev;
	int ret;

	if (!soc_cpp) {
		pr_err("fail to get valid input ptr\n");
		return -EINVAL;
	}
	dev = &soc_cpp->pdev->dev;

	ret = regmap_update_bits(soc_cpp->mm_ahb_gpr, MM_AHB_RESET, mask, mask);
	if (ret)
		return ret;
	udelay(2);
	ret = regmap_update_bits(soc_cpp->mm_ahb_gpr, MM_AHB_RESET, mask, 0);
	if (ret)
		return ret;

	if (!sprd_iommu_attach_device(dev))
		sprd_iommu_restore(dev);

	return 0;
}

static int cpphw_module_reset(void *cpp_soc_handle)
{
	return cpphw_reset(cpp_soc_handle, CPP_PATH_RESET_MASK);
}

static int cpphw_scale_reset(void *cpp_soc_handle)
{
	return cpphw_reset(cpp_soc_handle, CPP_PATH0_AHB_RESET_BIT);
}

static int cpphw_rot_reset(void *cpp_soc_handle)
{
	return cpphw_reset(cpp_soc_handle, CPP_PATH1_AHB_RESET_BIT);
}

static int cpphw_clk_enable(void *cpp_soc_handle)
{
	struct cpp_hw_soc_info *soc_cpp = cpp_soc_handle;
	int ret;

	if (!soc_cpp) {
		pr_err("fail to get valid input ptr\n");
		return -EINVAL;
	}

	ret = clk_prepare_enable(soc_cpp->cpp_eb);
	if (ret) {
		pr_err("fail to enable cpp eb\n");
		return ret;
	}
	ret = clk_set_parent(soc_cpp->cpp_clk, soc_cpp->cpp_clk_parent);
	if (ret) {
		pr_err("fail to set cpp clk parent\n");
		clk_disable_unprepare(soc_cpp->cpp_eb);
		return ret;
	}

	ret = clk_prepare_enable(soc_cpp->cpp_clk);
	if (ret) {
		pr_err("fail to enable cpp clk\n");
		clk_disable_unprepare(soc_cpp->cpp_eb);
		return ret;
	}

	return 0;
}

static int cpphw_clk_disable(void *cpp_soc_handle)
{
	struct cpp_hw_soc_info *soc_cpp = cpp_soc_handle;

	if (!soc_cpp) {
		pr_err("fail to get valid input ptr\n");
		return -EINVAL;
	}

	/* The registers of the IOMMU are out of reach from now on. */
	sprd_iommu_hw_off(&soc_cpp->pdev->dev);

	clk_set_parent(soc_cpp->cpp_clk, soc_cpp->cpp_clk_default);
	clk_disable_unprepare(soc_cpp->cpp_clk);
	clk_disable_unprepare(soc_cpp->cpp_eb);
	return 0;
}

static struct hw_ioctrl_fun cpphw_ioctl_fun_tab[] = {
	{CPP_HW_CFG_BP_SUPPORT,                 cpphw_bypass_path_support},
	{CPP_HW_CFG_SLICE_SUPPORT,              cpphw_slice_support},
	{CPP_HW_CFG_ZOOMUP_SUPPORT,             cpphw_zoom_up_support},
	{CPP_HW_CFG_QOS_SET,                    cpphw_qos_set},
	{CPP_HW_CFG_MMU_SET,                    cpphw_mmu_set},
	{CPP_HW_CFG_MODULE_RESET,               cpphw_module_reset},
	{CPP_HW_CFG_SCALE_RESET,                cpphw_scale_reset},
	{CPP_HW_CFG_ROT_RESET,                  cpphw_rot_reset},
	{CPP_HW_CFG_CLK_EB,                     cpphw_clk_enable},
	{CPP_HW_CFG_CLK_DIS,                    cpphw_clk_disable},
	{CPP_HW_CFG_SC_REG_TRACE,               cpp_k_scale_reg_trace},
	{CPP_HW_CFG_ROT_REG_TRACE,              cpp_k_rot_reg_trace},
	{CPP_HW_CFG_ROT_EB,                     cpp_k_rot_dev_enable},
	{CPP_HW_CFG_ROT_DISABLE,                cpp_k_rot_dev_disable},
	{CPP_HW_CFG_ROT_START,                  cpp_k_rot_dev_start},
	{CPP_HW_CFG_ROT_STOP,                   cpp_k_rot_dev_stop},
	{CPP_HW_CFG_ROT_PARM_SET,               cpp_k_rot_parm_set},
	{CPP_HW_CFG_SCL_EB,                     cpp_k_scale_dev_enable},
	{CPP_HW_CFG_SCL_DISABLE,                cpp_k_scale_dev_disable},
	{CPP_HW_CFG_SCL_START,                  cpp_k_scale_dev_start},
	{CPP_HW_CFG_SCL_STOP,                   cpp_k_scale_dev_stop},
	{CPP_HW_CFG_SCL_CLK_SWITCH,             cpp_k_scale_clk_switch},
	{CPP_HW_CFG_SCL_DES_PITCH_SET,          cpp_k_scale_des_pitch_set},
	{CPP_HW_CFG_SCL_SRC_PITCH_SET,          cpp_k_scale_src_pitch_set},
	{CPP_HW_CFG_SCL_IN_RECT_SET,            cpp_k_scale_input_rect_set},
	{CPP_HW_CFG_SCL_OUT_RECT_SET,           cpp_k_scale_output_rect_set},
	{CPP_HW_CFG_SCL_IN_FORMAT_SET,          cpp_k_scale_input_format_set},
	{CPP_HW_CFG_SCL_OUT_FORMAT_SET,         cpp_k_scale_output_format_set},
	{CPP_HW_CFG_SCL_DECI_SET,               cpp_k_scale_deci_set},
	{CPP_HW_CFG_SCL_IN_ENDIAN_SET,          cpp_k_scale_input_endian_set},
	{CPP_HW_CFG_SCL_OUT_ENDIAN_SET,         cpp_k_scale_output_endian_set},
	{CPP_HW_CFG_SCL_BURST_GAP_SET,          cpp_k_scale_burst_gap_set},
	{CPP_HW_CFG_SCL_BPEN_SET,               cpp_k_scale_bpen_set},
	{CPP_HW_CFG_SCL_INI_PHASE_SET,          cpp_k_scale_ini_phase_set},
	{CPP_HW_CFG_SCL_TAP_SET,                cpp_k_scale_tap_set},
	{CPP_HW_CFG_SCL_OFFSET_SIZE_SET,        cpp_k_scale_offset_size_set},
	{CPP_HW_CFG_SCL_ADDR_SET,               cpp_k_scale_addr_set},
	{CPP_HW_CFG_SCL_LUMA_HCOEFF_SET,        cpp_k_scale_luma_hcoeff_set},
	{CPP_HW_CFG_SCL_CHRIMA_HCOEF_SET,       cpp_k_scale_chrima_hcoeff_set},
	{CPP_HW_CFG_SCL_VCOEF_SET,              cpp_k_scale_vcoeff_set}
};

static cpp_hw_ioctl_fun cpphw_ioctl_fun_get(enum cpp_hw_cfg_cmd cmd)
{
	uint32_t i;

	for (i = 0; i < ARRAY_SIZE(cpphw_ioctl_fun_tab); i++) {
		if (cmd == cpphw_ioctl_fun_tab[i].cmd)
			return cpphw_ioctl_fun_tab[i].hw_ctrl;
	}

	return NULL;
}

static int cpphw_ioctl(enum cpp_hw_cfg_cmd cmd, void *arg)
{
	cpp_hw_ioctl_fun hw_ctrl = cpphw_ioctl_fun_get(cmd);

	if (!hw_ctrl) {
		pr_err("cpp_hw_core_ctrl_fun is null, cmd %d", cmd);
		return 0;
	}

	return hw_ctrl(arg);
}

unsigned long g_cpp_base;

/* No register of the block is accessed here: it is neither on nor clocked. */
static int cpphw_probe(struct platform_device *pdev,
		       struct cpp_hw_info *hw_info)
{
	struct device *dev = &pdev->dev;
	struct cpp_hw_soc_info *soc_cpp = hw_info->soc_cpp;
	struct cpp_hw_ip_info *ip_cpp = hw_info->ip_cpp;
	struct device_node *qos_node;
	void __iomem *reg_base;
	u8 val = 0x1;
	int irq;

	soc_cpp->pdev = pdev;

	soc_cpp->cpp_eb = devm_clk_get(dev, "cpp_eb");
	if (IS_ERR(soc_cpp->cpp_eb))
		return dev_err_probe(dev, PTR_ERR(soc_cpp->cpp_eb), "cpp_eb\n");

	soc_cpp->cpp_clk = devm_clk_get(dev, "cpp_clk");
	if (IS_ERR(soc_cpp->cpp_clk))
		return dev_err_probe(dev, PTR_ERR(soc_cpp->cpp_clk),
				     "cpp_clk\n");

	soc_cpp->cpp_clk_parent = devm_clk_get(dev, "cpp_clk_parent");
	if (IS_ERR(soc_cpp->cpp_clk_parent))
		return dev_err_probe(dev, PTR_ERR(soc_cpp->cpp_clk_parent),
				     "cpp_clk_parent\n");

	soc_cpp->cpp_clk_default = clk_get_parent(soc_cpp->cpp_clk);
	if (IS_ERR_OR_NULL(soc_cpp->cpp_clk_default))
		return dev_err_probe(dev, -EINVAL, "cpp_clk has no parent\n");

	soc_cpp->mm_ahb_gpr = syscon_regmap_lookup_by_phandle(dev->of_node,
							     "sprd,cam-ahb-syscon");
	if (IS_ERR(soc_cpp->mm_ahb_gpr))
		return dev_err_probe(dev, PTR_ERR(soc_cpp->mm_ahb_gpr),
				     "mm ahb syscon\n");

	reg_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(reg_base))
		return PTR_ERR(reg_base);
	g_cpp_base = (unsigned long)reg_base;

	qos_node = of_parse_phandle(dev->of_node, "cpp_qos", 0);
	if (qos_node) {
		if (of_property_read_u8(qos_node, "awrqos", &val)) {
			dev_warn(dev, "no awrqos, using 1\n");
			val = 0x1;
		}
		of_node_put(qos_node);
	}
	soc_cpp->awrqos = val;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ip_cpp->pdev = pdev;
	ip_cpp->io_base = reg_base;
	ip_cpp->irq = irq;

	return 0;
}

static struct cpp_hw_soc_info cpp_soc_info;
static struct cpp_hw_ip_info cpp_ip_info;

struct cpp_hw_info lite_r6p0_cpp_hw_info = {
	.prj_id = CPP_R6P0,
	.pdev = NULL,
	.soc_cpp = &cpp_soc_info,
	.ip_cpp = &cpp_ip_info,
	.cpp_hw_ioctl = cpphw_ioctl,
	.cpp_probe = cpphw_probe,
};
