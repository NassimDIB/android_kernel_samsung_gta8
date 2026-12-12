// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc CPP (scaler / rotation block), lite_r6p0 of sharkl5pro (UMS512),
 * with the vendor interface.
 *
 * Copyright (C) 2020-2021 UNISOC Communications Inc.
 *
 * /dev/sprd_cpp: scaling and rotation of YUV images for the vendor camera HAL
 * (libcppdrv.so), which gives the buffers as dma-buf descriptors.
 *
 * The registers of the block and of its IOMMU may only be accessed while the
 * multimedia domain is powered and the clocks of the block are running: this
 * holds from the first open to the last release, and nowhere else.
 */

#include <linux/compat.h>
#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <video/sprd_mmsys_pw_domain.h>

#include "sprd_cpp.h"
#include "cpp_drv.h"
#include "cpp_reg.h"
#include "cpp_int.h"
#include "cpp_hw.h"

#ifdef pr_fmt
#undef pr_fmt
#endif
#define pr_fmt(fmt) "CPP_CORE: %d %d %s : "\
	fmt, current->pid, __LINE__, __func__

#define CPP_DEVICE_NAME             "sprd_cpp"
#define ROT_TIMEOUT                 5000
#define SCALE_TIMEOUT               5000

struct cpp_device {
	struct platform_device *pdev;
	struct miscdevice md;
	struct mutex lock;		/* users, power and clocks */
	struct mutex job_lock;		/* one job at a time in the block */
	unsigned int users;
	struct cpp_pipe_dev *cppif;
	struct cpp_hw_info *hw_info;
};

/*
 * Multimedia domain, its bus clocks, then the gate and the clock of the block:
 * only then the reset, which also programs the IOMMU, and the registers.
 */
static int cppcore_module_enable(struct cpp_device *dev)
{
	struct cpp_hw_info *hw = dev->hw_info;
	struct cpp_hw_soc_info *soc_cpp = hw->soc_cpp;
	struct cpp_pipe_dev *cppif = dev->cppif;
	int ret;

	ret = sprd_cam_pw_on();
	if (ret) {
		pr_err("fail to power on cpp\n");
		return ret;
	}
	ret = sprd_cam_domain_eb();
	if (ret) {
		pr_err("fail to enable the mm clocks\n");
		goto fail_pw;
	}
	ret = cppif->cppdrv_ops->ioctl(CPP_DRV_CLK_EB, hw, soc_cpp);
	if (ret)
		goto fail_domain;
	ret = cppif->cppdrv_ops->ioctl(CPP_DRV_MODULE_RESET, hw, soc_cpp);
	if (ret)
		goto fail_clk;
	ret = cppif->cppdrv_ops->ioctl(CPP_DRV_QOS_SET, hw, soc_cpp);
	if (ret)
		goto fail_clk;
	ret = cppif->cppdrv_ops->ioctl(CPP_DRV_MMU_SET, hw, soc_cpp);
	if (ret)
		goto fail_clk;

	return 0;

fail_clk:
	cppif->cppdrv_ops->ioctl(CPP_DRV_CLK_DIS, hw, soc_cpp);
fail_domain:
	sprd_cam_domain_disable();
fail_pw:
	sprd_cam_pw_off();
	return ret;
}

static void cppcore_module_disable(struct cpp_device *dev)
{
	struct cpp_hw_info *hw = dev->hw_info;

	dev->cppif->cppdrv_ops->ioctl(CPP_DRV_CLK_DIS, hw, hw->soc_cpp);
	sprd_cam_domain_disable();
	sprd_cam_pw_off();
}

static int cppcore_ioctl_open_rot(struct cpp_device *dev, void __user *arg)
{
	int val = 0;

	if (arg && copy_to_user(arg, &val, sizeof(val))) {
		pr_err("fail to open rot drv");
		return -EFAULT;
	}

	return 0;
}

/* Runs a pass of the rotation and waits for its end. */
static int cppcore_rot_pass(struct cpp_device *dev, const char *name)
{
	struct cpp_pipe_dev *cppif = dev->cppif;
	struct rotif_device *rotif = cppif->rotif;

	reinit_completion(&rotif->done_com);
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_START, cppif, NULL)) {
		pr_err("fail to start rot\n");
		return -EFAULT;
	}
	cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_REG_TRACE, cppif, NULL);

	if (!wait_for_completion_timeout(&rotif->done_com,
					 msecs_to_jiffies(ROT_TIMEOUT))) {
		pr_err("fail to wait for rot path %s int\n", name);
		return -EBUSY;
	}

	return 0;
}

static int cppcore_ioctl_start_rot(struct cpp_device *dev, void __user *arg)
{
	struct cpp_pipe_dev *cppif = dev->cppif;
	struct cpp_hw_soc_info *soc_cpp = dev->hw_info->soc_cpp;
	struct rotif_device *rotif = cppif->rotif;
	struct sprd_cpp_rot_cfg_parm rot_parm;
	int ret;

	if (copy_from_user(&rot_parm, arg, sizeof(rot_parm))) {
		pr_err("fail to get rot param form user\n");
		return -EFAULT;
	}

	mutex_lock(&dev->job_lock);

	if (cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_PARM_CHECK, &rot_parm, NULL)) {
		pr_err("fail to check rot parm\n");
		ret = -EFAULT;
		goto unlock;
	}
	rotif->drv_priv.iommu_src.dev = &dev->pdev->dev;
	rotif->drv_priv.iommu_dst.dev = &dev->pdev->dev;

	if (cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_Y_PARM_SET, &rot_parm, cppif)) {
		pr_err("fail to set rot y parm\n");
		ret = -EFAULT;
		goto unlock;
	}

	ret = cppcore_rot_pass(dev, "y");
	if (!ret &&
	    !cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_END, &rot_parm, NULL)) {
		cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_UV_PARM_SET, cppif, NULL);
		ret = cppcore_rot_pass(dev, "uv");
	}
	if (ret)
		cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_REG_TRACE, cppif, NULL);

	/* Stops the path and unmaps the buffers, then leaves it in reset state. */
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_STOP, cppif, NULL)) {
		pr_err("fail to stop rot\n");
		cpp_drv_release_bufs(cppif);
		if (!ret)
			ret = -EFAULT;
	}
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_ROT_RESET, dev->hw_info,
				     soc_cpp)) {
		pr_err("fail to reset rot\n");
		if (!ret)
			ret = -EFAULT;
	}

unlock:
	mutex_unlock(&dev->job_lock);
	CPP_TRACE("cpp rotation ret %d\n", ret);

	return ret;
}

static int cppcore_ioctl_open_scale(struct cpp_device *dev, void __user *arg)
{
	struct sprd_cpp_size s_sc_cap = { };
	int cpp_dimension;

	if (dev->cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_MAX_SIZE_GET,
					  &s_sc_cap.w, &s_sc_cap.h)) {
		pr_err("fail to get scl max size\n");
		return -EFAULT;
	}
	cpp_dimension = (s_sc_cap.h << 16) | s_sc_cap.w;
	if (arg && copy_to_user(arg, &cpp_dimension, sizeof(cpp_dimension))) {
		pr_err("fail to get max size form user");
		return -EFAULT;
	}

	return 0;
}

/* Programs and runs one slice of a scaling job. */
static int cppcore_scale_slice(struct cpp_device *dev,
			       struct sprd_cpp_scale_cfg_parm *sc_parm,
			       unsigned int slice)
{
	struct cpp_pipe_dev *cppif = dev->cppif;
	struct scif_device *scif = cppif->scif;

	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_CFG_PARAM_SET, cppif,
				     sc_parm)) {
		pr_err("fail to set scl param\n");
		return -EFAULT;
	}
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_SLICE_PARAM_SET, cppif,
			&sc_parm->slice_param_1.output.hw_slice_param[slice])) {
		pr_err("fail to set scl slice param\n");
		return -EFAULT;
	}
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_SLICE_PARAM_CHECK,
				     &scif->drv_priv, NULL)) {
		pr_err("fail to check slice param\n");
		return -EFAULT;
	}
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_REG_SET, cppif, sc_parm)) {
		pr_err("fail to set slice param\n");
		return -EINVAL;
	}

	CPP_TRACE("Start scale drv\n");
	reinit_completion(&scif->done_com);
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_START, cppif, NULL)) {
		pr_err("fail to start scl\n");
		return -EFAULT;
	}
	if (!wait_for_completion_timeout(&scif->done_com,
					 msecs_to_jiffies(SCALE_TIMEOUT))) {
		cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_REG_TRACE, cppif, NULL);
		pr_err("fail to get scaling done com\n");
		return -EBUSY;
	}

	return 0;
}

static int cppcore_ioctl_start_scale(struct cpp_device *dev, void __user *arg)
{
	struct cpp_pipe_dev *cppif = dev->cppif;
	struct cpp_hw_soc_info *soc_cpp = dev->hw_info->soc_cpp;
	struct scif_device *scif = cppif->scif;
	struct sprd_cpp_scale_cfg_parm *sc_parm;
	unsigned int slices, i;
	int ret;

	sc_parm = memdup_user(arg, sizeof(*sc_parm));
	if (IS_ERR(sc_parm)) {
		pr_err("fail to get parm form user\n");
		return PTR_ERR(sc_parm);
	}

	slices = sc_parm->slice_param_1.output.slice_count;
	if (!slices || slices > CPP_MAX_SLICE_NUM) {
		pr_err("fail to get valid slice count %u\n", slices);
		kfree(sc_parm);
		return -EINVAL;
	}

	mutex_lock(&dev->job_lock);

	cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_SUPPORT_INFO_GET, cppif, NULL);
	scif->drv_priv.iommu_src.dev = &dev->pdev->dev;
	scif->drv_priv.iommu_dst.dev = &dev->pdev->dev;
	scif->drv_priv.iommu_dst_bp.dev = &dev->pdev->dev;

	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_SL_STOP, cppif, NULL) ||
	    cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_EB, cppif, NULL)) {
		pr_err("fail to eb scl\n");
		ret = -EFAULT;
		goto unlock;
	}

	/*
	 * The buffers are mapped with the first slice, told by the two counts
	 * being equal; the second one is counted down.
	 */
	sc_parm->slice_param.output.slice_count = slices;
	for (i = 0; i < slices; i++) {
		ret = cppcore_scale_slice(dev, sc_parm, i);
		if (ret)
			break;
		sc_parm->slice_param_1.output.slice_count--;
	}

	/* Stops the path and unmaps the buffers, then leaves it in reset state. */
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_STOP, cppif, NULL)) {
		pr_err("fail to stop scl\n");
		cpp_drv_release_bufs(cppif);
		if (!ret)
			ret = -EFAULT;
	}
	if (cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_RESET, dev->hw_info,
				     soc_cpp)) {
		pr_err("fail to reset scl\n");
		if (!ret)
			ret = -EFAULT;
	}

unlock:
	mutex_unlock(&dev->job_lock);
	kfree(sc_parm);
	CPP_TRACE("cpp scale ret %d\n", ret);

	return ret;
}

static int cppcore_ioctl_get_scale_cap(struct cpp_device *dev,
				       void __user *arg)
{
	struct sprd_cpp_scale_capability sc_cap_param;

	if (!arg || copy_from_user(&sc_cap_param, arg, sizeof(sc_cap_param))) {
		pr_err("fail to copy from user\n");
		return -EFAULT;
	}

	sc_cap_param.is_supported =
		!dev->cppif->cppdrv_ops->ioctl(CPP_DRV_SCL_CAPABILITY_GET,
					       dev->cppif, &sc_cap_param);

	if (copy_to_user(arg, &sc_cap_param, sizeof(sc_cap_param))) {
		pr_err("fail to copy TO user\n");
		return -EFAULT;
	}

	return 0;
}

/*
 * The structures of the interface are made of 32 bit integers only: the
 * commands and their layout are the same for 32 and 64 bit callers.
 */
static long cppcore_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct cpp_device *dev = file->private_data;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case SPRD_CPP_IO_OPEN_ROT:
		return cppcore_ioctl_open_rot(dev, argp);
	case SPRD_CPP_IO_START_ROT:
		return cppcore_ioctl_start_rot(dev, argp);
	case SPRD_CPP_IO_OPEN_SCALE:
		return cppcore_ioctl_open_scale(dev, argp);
	case SPRD_CPP_IO_START_SCALE:
		return cppcore_ioctl_start_scale(dev, argp);
	case SPRD_CPP_IO_SCALE_CAPABILITY:
		return cppcore_ioctl_get_scale_cap(dev, argp);
	case SPRD_CPP_IO_START_DMA:
		/* Accepted and ignored, as the vendor driver of this SoC does. */
		pr_warn_once("SPRD_CPP_IO_START_DMA is not implemented\n");
		return 0;
	case SPRD_CPP_IO_CLOSE_ROT:
	case SPRD_CPP_IO_STOP_SCALE:
	case SPRD_CPP_IO_OPEN_DMA:
		return 0;
	default:
		pr_debug("unknown cmd 0x%x\n", cmd);
		return -ENOTTY;
	}
}

static int cppcore_open(struct inode *node, struct file *file)
{
	struct cpp_device *dev = container_of(file->private_data,
					      struct cpp_device, md);
	struct cpp_pipe_dev *cppif;
	int ret = 0;

	mutex_lock(&dev->lock);
	if (dev->users)
		goto done;

	cppif = vzalloc(sizeof(*cppif));
	if (!cppif) {
		ret = -ENOMEM;
		goto unlock;
	}
	ret = cpp_drv_get_cpp_res(cppif, dev->hw_info);
	if (ret) {
		pr_err("fail to get cpp res\n");
		goto fail_free;
	}
	dev->cppif = cppif;

	ret = cppcore_module_enable(dev);
	if (ret) {
		pr_err("fail to enable cpp module\n");
		goto fail_free;
	}

	ret = cpp_int_irq_request(cppif);
	if (ret < 0) {
		pr_err("fail to install IRQ %d\n", ret);
		goto fail_disable;
	}

done:
	dev->users++;
	file->private_data = dev;
	mutex_unlock(&dev->lock);
	CPP_TRACE("open sprd_cpp success\n");

	return 0;

fail_disable:
	cppcore_module_disable(dev);
fail_free:
	dev->cppif = NULL;
	vfree(cppif);
unlock:
	mutex_unlock(&dev->lock);
	return ret;
}

static int cppcore_release(struct inode *node, struct file *file)
{
	struct cpp_device *dev = file->private_data;
	struct cpp_pipe_dev *cppif;

	mutex_lock(&dev->lock);
	if (--dev->users)
		goto unlock;

	cppif = dev->cppif;

	/* Still clocked: an unmap may write to the IOMMU. */
	cpp_drv_release_bufs(cppif);
	cpp_int_irq_free(cppif);
	cppcore_module_disable(dev);

	dev->cppif = NULL;
	vfree(cppif->rotif);
	vfree(cppif->scif);
	vfree(cppif);
	CPP_TRACE("cpp release success\n");

unlock:
	mutex_unlock(&dev->lock);

	return 0;
}

static const struct file_operations cpp_fops = {
	.owner = THIS_MODULE,
	.open = cppcore_open,
	.unlocked_ioctl = cppcore_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
	.release = cppcore_release,
};

/* No register of the block is accessed here: it is neither on nor clocked. */
static int cppcore_probe(struct platform_device *pdev)
{
	struct device *device = &pdev->dev;
	struct cpp_hw_info *hw_info;
	struct cpp_device *dev;
	int ret;

	dev = devm_kzalloc(device, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	hw_info = (struct cpp_hw_info *)of_device_get_match_data(device);
	if (!hw_info)
		return -ENODEV;

	dev->pdev = pdev;
	dev->hw_info = hw_info;
	mutex_init(&dev->lock);
	mutex_init(&dev->job_lock);

	hw_info->pdev = pdev;
	ret = hw_info->cpp_probe(pdev, hw_info);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, dev);

	dev->md.minor = MISC_DYNAMIC_MINOR;
	dev->md.name = CPP_DEVICE_NAME;
	dev->md.fops = &cpp_fops;
	dev->md.parent = device;
	ret = misc_register(&dev->md);
	if (ret)
		return dev_err_probe(device, ret, "misc device\n");

	dev_info(device, "ready, irq %u, awrqos %u\n", hw_info->ip_cpp->irq,
		 hw_info->soc_cpp->awrqos);

	return 0;
}

static const struct of_device_id of_match_table[] = {
	{ .compatible = "sprd,cpp", .data = &lite_r6p0_cpp_hw_info },
	{ }
};

static struct platform_driver sprd_cpp_driver = {
	.probe = cppcore_probe,
	.driver = {
		.name = CPP_DEVICE_NAME,
		.of_match_table = of_match_table,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(sprd_cpp_driver);

MODULE_DESCRIPTION("Unisoc CPP scaler and rotation with the vendor interface");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
