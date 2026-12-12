// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc CPP (scaler / rotation block), lite_r6p0: interrupts.
 *
 * Copyright (C) 2020-2021 UNISOC Communications Inc.
 *
 * The handler is installed once the block is clocked and removed before the
 * clocks are turned off: it reads the registers of the block.
 */

#include <linux/delay.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/vmalloc.h>

#include "cpp_drv.h"
#include "cpp_reg.h"
#include "cpp_int.h"

#ifdef pr_fmt
#undef pr_fmt
#endif
#define pr_fmt(fmt) "CPP_INT: %d %d %s : "\
	fmt, current->pid, __LINE__, __func__

#define CPP_IRQ_LINE_MASK           CPP_PATH_DONE
#define CPP_MMU_IRQ_LINE_MASK       CPP_MMU_ERROR_INT
typedef void (*cpp_isr) (struct cpp_pipe_dev *dev);
typedef void (*cpp_isr_func) (void *);
static cpp_isr_func isr_func[CPP_IRQ_NUMBER];
static void *isr_data[CPP_IRQ_NUMBER];

static void cppint_scale_done(struct cpp_pipe_dev *dev)
{
	cpp_isr_func user_func = isr_func[CPP_SCALE_DONE];
	void *priv = isr_data[CPP_SCALE_DONE];

	if (user_func)
		(*user_func) (priv);
}

static void cppint_rot_done(struct cpp_pipe_dev *dev)
{
	cpp_isr_func user_func = isr_func[CPP_ROT_DONE];
	void *priv = isr_data[CPP_ROT_DONE];

	if (user_func)
		(*user_func) (priv);
}

static const cpp_isr cpp_isr_list[CPP_IRQ_NUMBER] = {
	cppint_scale_done,
	cppint_rot_done,
};

static void cppint_iommu_reg_trace(void)
{
	unsigned long addr = 0;

	for (addr = 0x200; addr <= 0x264 ; addr += 16) {
		pr_err("0x%lx: 0x%x 0x%x 0x%x 0x%x\n", addr,
			CPP_REG_RD(addr), CPP_REG_RD(addr + 4),
			CPP_REG_RD(addr + 8), CPP_REG_RD(addr + 12));
	}
}

static irqreturn_t cppint_isr_root(int irq, void *priv)
{
	static DEFINE_RATELIMIT_STATE(mmu_rs, 5 * HZ, 2);
	struct cpp_pipe_dev *dev = priv;
	unsigned int path_irq_line = 0;
	unsigned int mmu_irq_line = 0;
	unsigned int mmu_raw = 0;
	unsigned int status = 0;
	unsigned long flag = 0;
	int i = 0;

	status = CPP_REG_RD(CPP_INT_STS);
	mmu_irq_line = status & CPP_MMU_IRQ_LINE_MASK;
	CPP_REG_WR(CPP_INT_CLR, status);

	/* The IOMMU keeps its own status besides the one of the block. */
	mmu_raw = CPP_REG_RD(CPP_MMU_INT_RAW);
	if (mmu_raw)
		CPP_REG_WR(CPP_MMU_INT_CLR, mmu_raw);

	if (unlikely(mmu_irq_line || mmu_raw) && __ratelimit(&mmu_rs)) {
		pr_err("fail to run iommu, int 0x%x raw 0x%x\n",
		       mmu_irq_line, mmu_raw);
		cppint_iommu_reg_trace();
	}

	path_irq_line = status & CPP_IRQ_LINE_MASK;
	if (unlikely(path_irq_line == 0))
		return (mmu_irq_line || mmu_raw) ? IRQ_HANDLED : IRQ_NONE;

	spin_lock_irqsave(&dev->slock, flag);
	for (i = 0; i < CPP_IRQ_NUMBER; i++) {
		if (path_irq_line & (1 << (unsigned int)i)) {
			if (cpp_isr_list[i])
				cpp_isr_list[i](dev);
		}
		path_irq_line &= ~(unsigned int)(1 << (unsigned int)i);
		if (!path_irq_line)
			break;
	}
	spin_unlock_irqrestore(&dev->slock, flag);

	return IRQ_HANDLED;
}

static void cppint_register_isr(struct cpp_pipe_dev *dev,
	enum cpp_irq_id id, cpp_isr_func user_func, void *priv)
{
	unsigned long flag = 0;

	if (id >= CPP_IRQ_NUMBER) {
		pr_err("fail to get valid cpp isr irq\n");
		return;
	}

	spin_lock_irqsave(&dev->slock, flag);
	isr_func[id] = user_func;
	isr_data[id] = priv;
	if (user_func)
		CPP_REG_MWR(CPP_INT_MASK, (1 << id), ~(1 << id));
	else
		CPP_REG_MWR(CPP_INT_MASK, (1 << id), (1 << id));
	spin_unlock_irqrestore(&dev->slock, flag);
}

static void cppint_rot_isr(void *priv)
{
	struct rotif_device *rotif = (struct rotif_device *)priv;

	if (!rotif) {
		pr_err("fail to get valid input ptr\n");
		return;
	}

	complete(&rotif->done_com);
}

static void cppint_scale_isr(void *priv)
{
	struct scif_device *scif = (struct scif_device *)priv;

	if (!scif) {
		pr_err("fail to get valid input ptr\n");
		return;
	}

	complete(&scif->done_com);
}

/* To be called with the block clocked and out of reset. */
int cpp_int_irq_request(void *cpp_handle)
{
	int ret = 0;
	struct rotif_device *rotif = NULL;
	struct scif_device *scif = NULL;
	struct cpp_pipe_dev *dev = cpp_handle;

	if (!dev) {
		pr_err("fail to get valid input ptr\n");
		return -EFAULT;
	}

	rotif = vzalloc(sizeof(*rotif));
	scif = vzalloc(sizeof(*scif));
	if (unlikely(!rotif || !scif)) {
		ret = -ENOMEM;
		goto fail;
	}

	spin_lock_init(&dev->hw_lock);

	rotif->drv_priv.io_base = dev->io_base;
	rotif->drv_priv.priv = (void *)rotif;
	rotif->drv_priv.hw_lock = &dev->hw_lock;
	init_completion(&rotif->done_com);
	mutex_init(&rotif->rot_mutex);

	scif->drv_priv.io_base = dev->io_base;
	scif->drv_priv.pdev = dev->pdev;
	scif->drv_priv.hw_lock = &dev->hw_lock;
	scif->drv_priv.priv = (void *)scif;
	init_completion(&scif->done_com);
	mutex_init(&scif->sc_mutex);

	dev->rotif = rotif;
	dev->scif = scif;
	cppint_register_isr(dev, CPP_ROT_DONE, cppint_rot_isr, (void *)rotif);
	cppint_register_isr(dev, CPP_SCALE_DONE, cppint_scale_isr,
			    (void *)scif);

	ret = request_irq(dev->irq, cppint_isr_root, 0, "CPP", (void *)dev);
	if (ret < 0) {
		pr_err("fail to install IRQ %d\n", ret);
		goto fail_isr;
	}
	return 0;

fail_isr:
	dev->rotif = NULL;
	dev->scif = NULL;
fail:
	vfree(scif);
	vfree(rotif);
	return ret;
}

/* To be called before the clocks of the block are turned off. */
void cpp_int_irq_free(void *cpp_handle)
{
	struct cpp_pipe_dev *dev = cpp_handle;

	if (!dev) {
		pr_err("fail to get valid input ptr\n");
		return;
	}

	free_irq(dev->irq, (void *)dev);
}
