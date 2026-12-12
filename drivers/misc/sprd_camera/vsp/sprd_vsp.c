// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc video codec "VSP" (sharkl5pro / UMS512) with the vendor interface.
 *
 * Copyright (C) 2012--2016 Spreadtrum Communications Inc.
 *
 * /dev/sprd_vsp: the vendor userspace maps the registers of the codec and
 * drives the hardware by itself. This driver arbitrates the access to the
 * block, powers and clocks it, maps the buffers in its IOMMU and reports the
 * interrupts.
 *
 * The codec has its own power domain (PD_AP_VSP), switched through the PMU,
 * and is clocked through the AP AHB gates; it does not belong to the
 * multimedia domain of the camera blocks. The registers of the codec and of
 * its IOMMU may only be accessed while the domain is on and the gate is open.
 */

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sprd_iommu.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "sprd_vsp.h"

#define VSP_ACQUIRE_TIMEOUT_MS	500
#define VSP_COMPLETE_TIMEOUT_MS	200

/* Registers of the IOMMU interrupts, from the base of the codec. */
#define VSP_MMU_INT_CLR		0x64
#define VSP_MMU_INT_RAW		0x68
#define VSP_MMU_INT_MASK	0x6c
#define VSP_MMU_INT_ALL		GENMASK(7, 0)
#define VSP_MMU_INT_READ	0x55
#define VSP_MMU_INT_WRITE	0xaa

/* Global registers of the codec. */
#define VSP_GLB_OFFSET		0x1000
#define VSP_INT_MASK		0x04
#define VSP_INT_CLR		0x08
#define VSP_INT_RAW		0x0c
#define VSP_AXI_QOS		0x194
#define VSP_AXI_QOS_AW(x)	(((x) & 0x7) << 29)
#define VSP_AXI_QOS_AR(x)	(((x) & 0x7) << 23)

#define VSP_INT_ALL		GENMASK(12, 0)
#define VSP_INT_BSM_OVF		BIT(0)
#define VSP_INT_VLD_ERR		BIT(4)
#define VSP_INT_TIMEOUT		BIT(5)

/* Reported by VSP_COMPLETE along with the interrupts. */
#define VSP_STATUS_INTERRUPTED	BIT(30)
#define VSP_STATUS_TIMEOUT	BIT(31)

/* Enable register of the AP AHB bus, in the syscon of the reset. */
#define AP_AHB_EB		0x0000
#define AP_AHB_EB_SET		0x1000
#define AP_AHB_EB_VSP		BIT(2)
#define AP_AHB_EB_CKG		BIT(7)

#define VSP_PD_POLL_US		300
#define VSP_PD_POLL_COUNT	100

#define VSP_FREQ_LEVELS		3
/* Highest level the 0.70 V operating point of the AP supply allows. */
#define VSP_FREQ_LEVEL_LOW_VOLT	1

/*
 * The vendor kernel raises the AP supply to 0.75 V for the 384 MHz level
 * through the hardware DVFS of the AP subsystem, which has no driver here.
 */
static bool vsp_allow_384m;
module_param_named(allow_384m, vsp_allow_384m, bool, 0644);
MODULE_PARM_DESC(allow_384m, "Allow the 384 MHz clock level, which needs the AP supply at 0.75 V");

static const char * const vsp_clk_src_names[VSP_FREQ_LEVELS] = {
	"clk_src_256m",
	"clk_src_307m2",
	"clk_src_384m",
};

struct vsp_syscon {
	struct regmap *map;
	u32 reg;
	u32 mask;
};

struct vsp_fh;

struct vsp_dev {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *base;
	void __iomem *glb;
	phys_addr_t phys;
	int irq;

	struct vsp_syscon rst;
	struct vsp_syscon pd_force;
	struct vsp_syscon pd_auto;
	struct vsp_syscon pd_state;
	struct vsp_syscon domain_eb;

	struct clk *eb;
	struct clk *clk;
	struct clk *clk_src[VSP_FREQ_LEVELS];
	unsigned long clk_src_rate[VSP_FREQ_LEVELS];
	unsigned int freq_level;
	int scene_mode;

	bool has_qos;
	u8 awqos;
	u8 arqos_low;

	struct semaphore lock;		/* VSP_ACQUAIRE / VSP_RELEASE */
	spinlock_t owner_lock;		/* owner and its interrupt status */
	struct vsp_fh *owner;

	struct mutex hw_lock;		/* power and clocks */
	unsigned int pw_users;		/* files holding the domain on */
	unsigned int clk_users;		/* users of the clocks */
	bool suspended;
	bool irq_parked;
	atomic_t clk_on;		/* registers reachable by the handler */
	atomic_t instances;

	struct wakeup_source *ws;

	struct mutex map_lock;		/* map_list */
	struct list_head map_list;
};

struct vsp_fh {
	struct vsp_dev *vsp;
	bool acquired;
	bool clk_enabled;
	wait_queue_head_t wait;
	bool done;
	u32 int_status;
	int codec_id;
};

struct vsp_iommu_map_entry {
	struct list_head list;
	struct vsp_fh *owner;
	unsigned long iova_addr;
	size_t iova_size;
};

/* The state is only meaningful once three reads in a row agree. */
static int vsp_domain_state(struct vsp_dev *vsp, u32 *state)
{
	u32 val[3];
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(val); i++) {
		ret = regmap_read(vsp->pd_state.map, vsp->pd_state.reg,
				  &val[i]);
		if (ret)
			return ret;
		val[i] &= vsp->pd_state.mask;
	}

	if (val[0] != val[1] || val[1] != val[2])
		return -EAGAIN;

	*state = val[0];

	return 0;
}

static int vsp_domain_shutdown(struct vsp_dev *vsp)
{
	int ret;

	ret = regmap_update_bits(vsp->pd_auto.map, vsp->pd_auto.reg,
				 vsp->pd_auto.mask, 0);
	if (ret)
		return ret;

	return regmap_update_bits(vsp->pd_force.map, vsp->pd_force.reg,
				  vsp->pd_force.mask, vsp->pd_force.mask);
}

static int vsp_domain_on(struct vsp_dev *vsp)
{
	u32 state = ~0;
	unsigned int i;
	int ret;

	ret = regmap_update_bits(vsp->pd_auto.map, vsp->pd_auto.reg,
				 vsp->pd_auto.mask, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(vsp->pd_force.map, vsp->pd_force.reg,
				 vsp->pd_force.mask, 0);
	if (ret)
		return ret;

	for (i = 0; i < VSP_PD_POLL_COUNT; i++) {
		usleep_range(VSP_PD_POLL_US, 2 * VSP_PD_POLL_US);
		if (!vsp_domain_state(vsp, &state) && !state)
			return 0;
	}

	dev_err(vsp->dev, "power domain not on, state 0x%x\n", state);
	vsp_domain_shutdown(vsp);

	return -ETIMEDOUT;
}

static int vsp_power_get(struct vsp_dev *vsp)
{
	int ret;

	lockdep_assert_held(&vsp->hw_lock);

	if (vsp->suspended)
		return -EBUSY;

	if (!vsp->pw_users) {
		ret = vsp_domain_on(vsp);
		if (ret)
			return ret;
	}
	vsp->pw_users++;

	return 0;
}

static void vsp_power_put(struct vsp_dev *vsp)
{
	lockdep_assert_held(&vsp->hw_lock);

	if (WARN_ON(!vsp->pw_users))
		return;

	if (!--vsp->pw_users && vsp_domain_shutdown(vsp))
		dev_err(vsp->dev, "power domain shutdown failed\n");
}

/*
 * To be passed before any access to the registers of the block: the domain
 * has to be on and both the gate of the codec and the clock generator of the
 * AP AHB bus have to be enabled.
 */
static int vsp_check_reachable(struct vsp_dev *vsp)
{
	u32 state = 0, eb;
	int ret;

	ret = vsp_domain_state(vsp, &state);
	if (ret || state) {
		dev_err(vsp->dev, "power domain is not on (%d, state 0x%x)\n",
			ret, state);
		return -EIO;
	}

	ret = regmap_read(vsp->rst.map, AP_AHB_EB, &eb);
	if (ret)
		return ret;

	if (!(eb & AP_AHB_EB_VSP)) {
		dev_err(vsp->dev, "gate is closed, AP AHB enable 0x%x\n", eb);
		return -EIO;
	}

	if (!(eb & AP_AHB_EB_CKG)) {
		dev_info(vsp->dev, "AP AHB enable 0x%x, enabling CKG\n", eb);
		ret = regmap_write(vsp->rst.map, AP_AHB_EB + AP_AHB_EB_SET,
				   AP_AHB_EB_CKG);
	}

	return ret;
}

/*
 * The registers of the IOMMU are lost when the domain is turned off and when
 * the codec is reset. To be called with the clocks running.
 */
static void vsp_iommu_restore(struct vsp_dev *vsp)
{
	if (!sprd_iommu_attach_device(vsp->dev))
		sprd_iommu_restore(vsp->dev);
}

static void vsp_clear_interrupts(struct vsp_dev *vsp)
{
	writel_relaxed(0, vsp->glb + VSP_INT_MASK);
	writel_relaxed(0, vsp->base + VSP_MMU_INT_MASK);
	writel_relaxed(VSP_INT_ALL, vsp->glb + VSP_INT_CLR);
	writel_relaxed(VSP_MMU_INT_ALL, vsp->base + VSP_MMU_INT_CLR);
}

static int vsp_clk_get(struct vsp_dev *vsp)
{
	unsigned int level;
	int ret;

	lockdep_assert_held(&vsp->hw_lock);

	if (vsp->clk_users) {
		vsp->clk_users++;
		return 0;
	}

	if (!vsp->pw_users || vsp->suspended)
		return -ENODEV;

	ret = clk_prepare_enable(vsp->eb);
	if (ret)
		goto err;

	level = vsp->freq_level;
	if (!vsp_allow_384m && level > VSP_FREQ_LEVEL_LOW_VOLT)
		level = VSP_FREQ_LEVEL_LOW_VOLT;

	ret = clk_set_parent(vsp->clk, vsp->clk_src[level]);
	if (ret)
		goto err_eb;

	ret = clk_prepare_enable(vsp->clk);
	if (ret)
		goto err_eb;

	ret = vsp_check_reachable(vsp);
	if (ret)
		goto err_clk;

	vsp_iommu_restore(vsp);
	atomic_set(&vsp->clk_on, 1);
	__pm_stay_awake(vsp->ws);
	vsp->clk_users = 1;

	if (vsp->irq_parked) {
		vsp->irq_parked = false;
		enable_irq(vsp->irq);
	}

	return 0;

err_clk:
	clk_disable_unprepare(vsp->clk);
err_eb:
	clk_disable_unprepare(vsp->eb);
err:
	dev_err(vsp->dev, "clocks enable failed: %d\n", ret);
	return ret;
}

static void vsp_clk_put(struct vsp_dev *vsp)
{
	lockdep_assert_held(&vsp->hw_lock);

	if (WARN_ON(!vsp->clk_users) || --vsp->clk_users)
		return;

	/* The interrupt handler reads the registers while they are on. */
	atomic_set(&vsp->clk_on, 0);
	synchronize_hardirq(vsp->irq);
	sprd_iommu_hw_off(vsp->dev);
	clk_disable_unprepare(vsp->clk);
	clk_disable_unprepare(vsp->eb);
	__pm_relax(vsp->ws);
}

static int vsp_fh_enable(struct vsp_fh *fh)
{
	struct vsp_dev *vsp = fh->vsp;
	int ret = 0;

	mutex_lock(&vsp->hw_lock);
	if (!fh->clk_enabled) {
		ret = vsp_clk_get(vsp);
		if (!ret)
			fh->clk_enabled = true;
	}
	mutex_unlock(&vsp->hw_lock);

	return ret;
}

static void vsp_fh_disable(struct vsp_fh *fh)
{
	struct vsp_dev *vsp = fh->vsp;

	mutex_lock(&vsp->hw_lock);
	if (fh->clk_enabled) {
		vsp_clear_interrupts(vsp);
		fh->clk_enabled = false;
		vsp_clk_put(vsp);
	}
	mutex_unlock(&vsp->hw_lock);
}

static irqreturn_t vsp_isr(int irq, void *data)
{
	struct vsp_dev *vsp = data;
	u32 int_status, mmu_status;
	struct vsp_fh *fh;
	unsigned int i;

	/* The clocks are off: the registers are left to the thread. */
	if (!atomic_read(&vsp->clk_on)) {
		disable_irq_nosync(irq);
		return IRQ_WAKE_THREAD;
	}

	int_status = readl_relaxed(vsp->glb + VSP_INT_RAW);
	mmu_status = readl_relaxed(vsp->base + VSP_MMU_INT_RAW);
	if (!(int_status & VSP_INT_ALL) && !(mmu_status & VSP_MMU_INT_ALL))
		return IRQ_NONE;

	if (int_status & VSP_INT_BSM_OVF)
		dev_err_ratelimited(vsp->dev, "bitstream buffer overflow\n");
	if (int_status & VSP_INT_VLD_ERR)
		dev_err_ratelimited(vsp->dev, "VLD error\n");
	if (int_status & VSP_INT_TIMEOUT)
		dev_err_ratelimited(vsp->dev, "hardware timeout\n");

	if (mmu_status & VSP_MMU_INT_ALL) {
		dev_err(vsp->dev, "iommu interrupt 0x%x (%s%s)\n", mmu_status,
			mmu_status & VSP_MMU_INT_READ ? "read " : "",
			mmu_status & VSP_MMU_INT_WRITE ? "write" : "");
		for (i = 0x18; i <= 0x2c; i += 4)
			dev_err(vsp->dev, "iommu 0x%02x: 0x%08x\n", i,
				readl_relaxed(vsp->base + i));
		for (i = 0x4c; i <= 0x58; i += 4)
			dev_err(vsp->dev, "iommu 0x%02x: 0x%08x\n", i,
				readl_relaxed(vsp->base + i));
	}

	vsp_clear_interrupts(vsp);

	spin_lock(&vsp->owner_lock);
	fh = vsp->owner;
	if (fh) {
		fh->int_status = int_status | (mmu_status << 16);
		fh->done = true;
		wake_up_interruptible(&fh->wait);
	}
	spin_unlock(&vsp->owner_lock);

	return IRQ_HANDLED;
}

/* Interrupt raised while the clocks are off: turn them on to clear it. */
static irqreturn_t vsp_isr_thread(int irq, void *data)
{
	struct vsp_dev *vsp = data;

	mutex_lock(&vsp->hw_lock);
	if (vsp->pw_users && !vsp_clk_get(vsp)) {
		dev_warn(vsp->dev,
			 "interrupt with the clocks off, raw 0x%x, iommu 0x%x\n",
			 readl_relaxed(vsp->glb + VSP_INT_RAW),
			 readl_relaxed(vsp->base + VSP_MMU_INT_RAW));
		vsp_clear_interrupts(vsp);
		vsp_clk_put(vsp);
		enable_irq(irq);
	} else {
		/* Enabled again the next time the clocks are turned on. */
		vsp->irq_parked = true;
		dev_err(vsp->dev,
			"interrupt with the block off, left disabled\n");
	}
	mutex_unlock(&vsp->hw_lock);

	return IRQ_HANDLED;
}

/*
 * The page table of the IOMMU is kept in memory and loaded each time the
 * clocks are turned on, so buffers are mapped and unmapped whatever the state
 * of the block.
 */
static int vsp_get_iova(struct vsp_fh *fh, struct vsp_iommu_map_data *data)
{
	struct vsp_dev *vsp = fh->vsp;
	struct sprd_iommu_map_data map = { };
	struct vsp_iommu_map_entry *entry;
	struct dma_buf *dmabuf;
	int ret;

	if (sprd_iommu_attach_device(vsp->dev))
		return -ENODEV;

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return -ENOMEM;

	dmabuf = dma_buf_get(data->fd);
	if (IS_ERR(dmabuf)) {
		dev_err(vsp->dev, "no dma-buf for fd %d\n", data->fd);
		kfree(entry);
		return PTR_ERR(dmabuf);
	}

	map.buf = dmabuf;
	map.iova_size = dmabuf->size;
	map.ch_type = SPRD_IOMMU_FM_CH_RW;
	ret = sprd_iommu_map(vsp->dev, &map);
	/* The IOMMU holds its own reference for as long as it is mapped. */
	dma_buf_put(dmabuf);
	if (ret) {
		dev_err(vsp->dev, "iommu map of %zu bytes failed: %d\n",
			map.iova_size, ret);
		kfree(entry);
		return ret;
	}

	entry->owner = fh;
	entry->iova_addr = map.iova_addr;
	entry->iova_size = map.iova_size;
	mutex_lock(&vsp->map_lock);
	list_add(&entry->list, &vsp->map_list);
	mutex_unlock(&vsp->map_lock);

	data->iova_addr = map.iova_addr;
	data->size = map.iova_size;

	return 0;
}

static int vsp_iommu_unmap(struct vsp_dev *vsp,
			   struct vsp_iommu_map_entry *entry)
{
	struct sprd_iommu_unmap_data unmap = {
		.iova_addr = entry->iova_addr,
		.iova_size = entry->iova_size,
		.ch_type = SPRD_IOMMU_FM_CH_RW,
	};
	int ret;

	ret = sprd_iommu_unmap(vsp->dev, &unmap);
	if (ret)
		dev_err(vsp->dev, "iommu unmap of 0x%lx+0x%zx failed: %d\n",
			entry->iova_addr, entry->iova_size, ret);

	return ret;
}

static int vsp_free_iova(struct vsp_fh *fh, struct vsp_iommu_map_data *data)
{
	struct vsp_dev *vsp = fh->vsp;
	struct vsp_iommu_map_entry *entry = NULL, *tmp;
	int ret;

	mutex_lock(&vsp->map_lock);
	list_for_each_entry(tmp, &vsp->map_list, list) {
		if (tmp->iova_addr == data->iova_addr) {
			entry = tmp;
			list_del(&entry->list);
			break;
		}
	}
	mutex_unlock(&vsp->map_lock);

	if (!entry) {
		dev_err(vsp->dev, "no mapping at iova 0x%lx\n",
			data->iova_addr);
		return -EFAULT;
	}

	ret = vsp_iommu_unmap(vsp, entry);
	kfree(entry);

	return ret;
}

/* Buffers left mapped by a file that is being closed. */
static void vsp_release_mappings(struct vsp_fh *fh)
{
	struct vsp_dev *vsp = fh->vsp;
	struct vsp_iommu_map_entry *entry, *tmp;
	LIST_HEAD(stale);

	mutex_lock(&vsp->map_lock);
	list_for_each_entry_safe(entry, tmp, &vsp->map_list, list)
		if (entry->owner == fh)
			list_move(&entry->list, &stale);
	mutex_unlock(&vsp->map_lock);

	list_for_each_entry_safe(entry, tmp, &stale, list) {
		vsp_iommu_unmap(vsp, entry);
		kfree(entry);
	}
}

static int vsp_acquire(struct vsp_fh *fh)
{
	struct vsp_dev *vsp = fh->vsp;
	int ret;

	ret = down_timeout(&vsp->lock,
			   msecs_to_jiffies(VSP_ACQUIRE_TIMEOUT_MS));
	if (ret) {
		dev_err(vsp->dev, "acquire timeout\n");
		return ret;
	}

	spin_lock_irq(&vsp->owner_lock);
	vsp->owner = fh;
	spin_unlock_irq(&vsp->owner_lock);
	fh->acquired = true;

	return 0;
}

static void vsp_release_lock(struct vsp_fh *fh)
{
	struct vsp_dev *vsp = fh->vsp;

	if (!fh->acquired)
		return;

	fh->acquired = false;
	spin_lock_irq(&vsp->owner_lock);
	if (vsp->owner == fh)
		vsp->owner = NULL;
	spin_unlock_irq(&vsp->owner_lock);
	up(&vsp->lock);
}

static int vsp_complete(struct vsp_fh *fh, int __user *argp)
{
	struct vsp_dev *vsp = fh->vsp;
	u32 status;
	long left;
	int ret = 0;

	left = wait_event_interruptible_timeout(fh->wait, fh->done,
				msecs_to_jiffies(VSP_COMPLETE_TIMEOUT_MS));
	if (left == -ERESTARTSYS) {
		spin_lock_irq(&vsp->owner_lock);
		fh->int_status |= VSP_STATUS_INTERRUPTED;
		status = fh->int_status;
		spin_unlock_irq(&vsp->owner_lock);
		put_user(status, argp);
		return -EINVAL;
	}

	if (!left) {
		ret = -ETIMEDOUT;
		mutex_lock(&vsp->hw_lock);
		if (fh->clk_enabled) {
			dev_err(vsp->dev, "complete timeout, raw 0x%x\n",
				readl_relaxed(vsp->glb + VSP_INT_RAW));
			vsp_clear_interrupts(vsp);
		} else {
			dev_err(vsp->dev,
				"complete timeout with the clocks off\n");
		}
		mutex_unlock(&vsp->hw_lock);
	}

	spin_lock_irq(&vsp->owner_lock);
	status = fh->int_status & ~VSP_STATUS_INTERRUPTED;
	if (ret)
		status |= VSP_STATUS_TIMEOUT;
	fh->int_status = 0;
	fh->done = false;
	spin_unlock_irq(&vsp->owner_lock);

	/* The status is optional for the caller, as in the vendor driver. */
	put_user(status, argp);

	return ret;
}

static int vsp_reset(struct vsp_fh *fh)
{
	struct vsp_dev *vsp = fh->vsp;
	int ret;

	mutex_lock(&vsp->hw_lock);
	if (!fh->clk_enabled) {
		dev_err(vsp->dev, "can not RESET with the clocks off\n");
		ret = -EINVAL;
		goto out;
	}

	ret = regmap_update_bits(vsp->rst.map, vsp->rst.reg, vsp->rst.mask,
				 vsp->rst.mask);
	if (ret)
		goto out;

	ret = regmap_update_bits(vsp->rst.map, vsp->rst.reg, vsp->rst.mask, 0);
	if (ret)
		goto out;

	ret = vsp_check_reachable(vsp);
	if (ret)
		goto out;

	vsp_iommu_restore(vsp);
	if (vsp->has_qos)
		writel_relaxed(VSP_AXI_QOS_AW(vsp->awqos) |
			       VSP_AXI_QOS_AR(vsp->arqos_low),
			       vsp->glb + VSP_AXI_QOS);
out:
	mutex_unlock(&vsp->hw_lock);

	return ret;
}

static long vsp_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct vsp_fh *fh = filp->private_data;
	struct vsp_dev *vsp = fh->vsp;
	int __user *argp = (int __user *)arg;
	struct vsp_iommu_map_data data;
	unsigned long rate;
	unsigned int level;
	u32 val;
	int id;
	int ret = 0;

	switch (cmd) {
	case VSP_CONFIG_FREQ:
		if (get_user(level, (unsigned int __user *)arg))
			return -EFAULT;
		if (level >= VSP_FREQ_LEVELS)
			level = VSP_FREQ_LEVELS - 1;
		/* Applied the next time the clocks are turned on. */
		vsp->freq_level = level;
		break;

	case VSP_GET_FREQ:
		rate = clk_get_rate(vsp->clk);
		for (level = VSP_FREQ_LEVELS - 1; level; level--)
			if (vsp->clk_src_rate[level] == rate)
				break;
		if (put_user(level, (unsigned int __user *)arg))
			return -EFAULT;
		/* The level is the return value as well. */
		ret = level;
		break;

	case VSP_ENABLE:
		ret = vsp_fh_enable(fh);
		break;

	case VSP_DISABLE:
		vsp_fh_disable(fh);
		break;

	case VSP_ACQUAIRE:
		ret = vsp_acquire(fh);
		break;

	case VSP_RELEASE:
		vsp_release_lock(fh);
		break;

	case VSP_COMPLETE:
		ret = vsp_complete(fh, argp);
		break;

	case VSP_RESET:
		ret = vsp_reset(fh);
		break;

	case VSP_HW_INFO:
		if (regmap_read(vsp->domain_eb.map, vsp->domain_eb.reg, &val))
			return -EFAULT;
		if (put_user(val & vsp->domain_eb.mask, argp))
			return -EFAULT;
		break;

	case VSP_VERSION:
		if (put_user(VSP_VERSION_SHARKL5PRO, argp))
			return -EFAULT;
		break;

	case VSP_GET_IOMMU_STATUS:
		ret = sprd_iommu_attach_device(vsp->dev);
		break;

	case VSP_GET_IOVA:
		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		ret = vsp_get_iova(fh, &data);
		if (ret)
			break;
		if (copy_to_user((void __user *)arg, &data, sizeof(data))) {
			vsp_free_iova(fh, &data);
			ret = -EFAULT;
		}
		break;

	case VSP_FREE_IOVA:
		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		ret = vsp_free_iova(fh, &data);
		break;

	case VSP_SET_CODEC_ID:
		if (get_user(id, argp))
			return -EFAULT;
		if (id < VSP_H264_DEC || id > VSP_ENC) {
			dev_err(vsp->dev, "invalid codec id %d\n", id);
			return -EINVAL;
		}
		fh->codec_id = id;
		break;

	case VSP_GET_CODEC_COUNTER:
		if (put_user(atomic_read(&vsp->instances), argp))
			return -EFAULT;
		break;

	case VSP_SET_SCENE:
		if (get_user(id, argp))
			return -EFAULT;
		vsp->scene_mode = id;
		break;

	case VSP_GET_SCENE:
		if (put_user(vsp->scene_mode, argp))
			return -EFAULT;
		break;

	case VSP_SYNC_GSP:
		break;

	default:
		dev_err(vsp->dev, "unknown ioctl 0x%x\n", cmd);
		return -EINVAL;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
struct compat_vsp_iommu_map_data {
	compat_int_t fd;
	compat_size_t size;
	compat_ulong_t iova_addr;
};

#define COMPAT_VSP_GET_IOVA \
	_IOWR(SPRD_VSP_IOCTL_MAGIC, 11, struct compat_vsp_iommu_map_data)
#define COMPAT_VSP_FREE_IOVA \
	_IOW(SPRD_VSP_IOCTL_MAGIC, 12, struct compat_vsp_iommu_map_data)

static long vsp_compat_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct compat_vsp_iommu_map_data __user *argp = compat_ptr(arg);
	struct vsp_fh *fh = filp->private_data;
	struct compat_vsp_iommu_map_data data32;
	struct vsp_iommu_map_data data;
	int ret;

	switch (cmd) {
	case COMPAT_VSP_GET_IOVA:
	case COMPAT_VSP_FREE_IOVA:
		if (copy_from_user(&data32, argp, sizeof(data32)))
			return -EFAULT;
		data.fd = data32.fd;
		data.size = data32.size;
		data.iova_addr = data32.iova_addr;

		if (cmd == COMPAT_VSP_FREE_IOVA)
			return vsp_free_iova(fh, &data);

		ret = vsp_get_iova(fh, &data);
		if (ret)
			return ret;
		data32.size = data.size;
		data32.iova_addr = data.iova_addr;
		if (copy_to_user(argp, &data32, sizeof(data32))) {
			vsp_free_iova(fh, &data);
			return -EFAULT;
		}
		return 0;

	default:
		return vsp_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
	}
}
#endif

static int vsp_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct vsp_fh *fh = filp->private_data;
	struct vsp_dev *vsp = fh->vsp;
	size_t size = vma->vm_end - vma->vm_start;

	if (size > SPRD_VSP_MAP_SIZE) {
		dev_err(vsp->dev, "mmap of 0x%zx bytes, at most 0x%x\n", size,
			SPRD_VSP_MAP_SIZE);
		return -EINVAL;
	}

	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	if (remap_pfn_range(vma, vma->vm_start, vsp->phys >> PAGE_SHIFT, size,
			    vma->vm_page_prot))
		return -EAGAIN;

	return 0;
}

static int vsp_open(struct inode *inode, struct file *filp)
{
	struct vsp_dev *vsp = container_of(filp->private_data, struct vsp_dev,
					   misc);
	struct vsp_fh *fh;
	int ret;

	fh = kzalloc(sizeof(*fh), GFP_KERNEL);
	if (!fh)
		return -ENOMEM;

	fh->vsp = vsp;
	init_waitqueue_head(&fh->wait);

	mutex_lock(&vsp->hw_lock);
	ret = vsp_power_get(vsp);
	mutex_unlock(&vsp->hw_lock);
	if (ret) {
		dev_err(vsp->dev, "power on failed: %d\n", ret);
		kfree(fh);
		return ret;
	}

	atomic_inc(&vsp->instances);
	filp->private_data = fh;

	return 0;
}

static int vsp_release(struct inode *inode, struct file *filp)
{
	struct vsp_fh *fh = filp->private_data;
	struct vsp_dev *vsp = fh->vsp;

	atomic_dec(&vsp->instances);
	vsp_release_mappings(fh);

	if (fh->clk_enabled) {
		dev_warn(vsp->dev, "closed with the clocks enabled\n");
		vsp_fh_disable(fh);
	}

	if (fh->acquired) {
		dev_warn(vsp->dev, "closed with the codec acquired\n");
		vsp_release_lock(fh);
	}

	/* The interrupt handler may still hold the file it has just read. */
	synchronize_irq(vsp->irq);

	mutex_lock(&vsp->hw_lock);
	vsp_power_put(vsp);
	mutex_unlock(&vsp->hw_lock);
	kfree(fh);

	return 0;
}

static const struct file_operations vsp_fops = {
	.owner = THIS_MODULE,
	.open = vsp_open,
	.release = vsp_release,
	.mmap = vsp_mmap,
	.unlocked_ioctl = vsp_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = vsp_compat_ioctl,
#endif
};

static void vsp_wakeup_source_unregister(void *ws)
{
	wakeup_source_unregister(ws);
}

static int vsp_get_syscon(struct vsp_dev *vsp, const char *name,
			  struct vsp_syscon *syscon)
{
	u32 args[2];

	syscon->map = syscon_regmap_lookup_by_phandle_args(vsp->dev->of_node,
							   name, 2, args);
	if (IS_ERR(syscon->map))
		return dev_err_probe(vsp->dev, PTR_ERR(syscon->map),
				     "%s syscon\n", name);
	syscon->reg = args[0];
	syscon->mask = args[1];

	return 0;
}

static int vsp_get_clocks(struct vsp_dev *vsp)
{
	struct device *dev = vsp->dev;
	unsigned int i;

	vsp->eb = devm_clk_get(dev, "clk_ahb_gate_vsp_eb");
	if (IS_ERR(vsp->eb))
		return dev_err_probe(dev, PTR_ERR(vsp->eb),
				     "clk_ahb_gate_vsp_eb\n");

	vsp->clk = devm_clk_get(dev, "clk_vsp");
	if (IS_ERR(vsp->clk))
		return dev_err_probe(dev, PTR_ERR(vsp->clk), "clk_vsp\n");

	for (i = 0; i < VSP_FREQ_LEVELS; i++) {
		vsp->clk_src[i] = devm_clk_get(dev, vsp_clk_src_names[i]);
		if (IS_ERR(vsp->clk_src[i]))
			return dev_err_probe(dev, PTR_ERR(vsp->clk_src[i]),
					     "%s\n", vsp_clk_src_names[i]);
		vsp->clk_src_rate[i] = clk_get_rate(vsp->clk_src[i]);
	}
	vsp->freq_level = VSP_FREQ_LEVELS - 1;

	return 0;
}

static void vsp_get_qos(struct vsp_dev *vsp)
{
	struct device_node *np;

	np = of_parse_phandle(vsp->dev->of_node, "sprd,qos", 0);
	if (!np)
		return;

	vsp->has_qos = !of_property_read_u8(np, "awqos", &vsp->awqos) &&
		       !of_property_read_u8(np, "arqos-low", &vsp->arqos_low);
	of_node_put(np);
}

/* No register of the codec is accessed here: it is neither on nor clocked. */
static int vsp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct vsp_dev *vsp;
	int ret;

	vsp = devm_kzalloc(dev, sizeof(*vsp), GFP_KERNEL);
	if (!vsp)
		return -ENOMEM;

	vsp->dev = dev;
	sema_init(&vsp->lock, 1);
	spin_lock_init(&vsp->owner_lock);
	mutex_init(&vsp->hw_lock);
	mutex_init(&vsp->map_lock);
	INIT_LIST_HEAD(&vsp->map_list);

	vsp->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(vsp->base))
		return PTR_ERR(vsp->base);
	if (resource_size(res) < VSP_GLB_OFFSET + VSP_AXI_QOS + 4)
		return dev_err_probe(dev, -EINVAL, "registers too short\n");
	vsp->phys = res->start;
	vsp->glb = vsp->base + VSP_GLB_OFFSET;

	vsp->irq = platform_get_irq(pdev, 0);
	if (vsp->irq < 0)
		return vsp->irq;

	ret = vsp_get_syscon(vsp, "reset", &vsp->rst);
	if (ret)
		return ret;
	ret = vsp_get_syscon(vsp, "pmu-vsp-force-shutdown", &vsp->pd_force);
	if (ret)
		return ret;
	ret = vsp_get_syscon(vsp, "pmu-vsp-auto-shutdown", &vsp->pd_auto);
	if (ret)
		return ret;
	ret = vsp_get_syscon(vsp, "pmu-pwr-status", &vsp->pd_state);
	if (ret)
		return ret;
	ret = vsp_get_syscon(vsp, "vsp-domain-eb", &vsp->domain_eb);
	if (ret)
		return ret;

	ret = vsp_get_clocks(vsp);
	if (ret)
		return ret;

	vsp_get_qos(vsp);

	vsp->ws = wakeup_source_register(dev, "sprd_vsp");
	if (!vsp->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, vsp_wakeup_source_unregister,
				       vsp->ws);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, vsp->irq, vsp_isr, vsp_isr_thread,
					0, "VSP", vsp);
	if (ret)
		return dev_err_probe(dev, ret, "irq %d\n", vsp->irq);

	platform_set_drvdata(pdev, vsp);

	vsp->misc.minor = MISC_DYNAMIC_MINOR;
	vsp->misc.name = "sprd_vsp";
	vsp->misc.fops = &vsp_fops;
	vsp->misc.parent = dev;
	ret = misc_register(&vsp->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc device\n");

	dev_info(dev,
		 "ready, irq %d, clock sources %lu/%lu/%lu Hz, iommu %d, qos %d (aw %u, ar %u)\n",
		 vsp->irq, vsp->clk_src_rate[0], vsp->clk_src_rate[1],
		 vsp->clk_src_rate[2], !sprd_iommu_attach_device(dev),
		 vsp->has_qos, vsp->awqos, vsp->arqos_low);

	return 0;
}

/*
 * As the vendor driver does, the domain is shut down over a suspend and
 * turned on again for the files that are still open.
 */
static int vsp_suspend(struct device *dev)
{
	struct vsp_dev *vsp = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&vsp->hw_lock);
	if (vsp->clk_users) {
		ret = -EBUSY;
	} else {
		vsp->suspended = true;
		if (vsp->pw_users)
			ret = vsp_domain_shutdown(vsp);
	}
	mutex_unlock(&vsp->hw_lock);

	return ret;
}

static int vsp_resume(struct device *dev)
{
	struct vsp_dev *vsp = dev_get_drvdata(dev);

	mutex_lock(&vsp->hw_lock);
	vsp->suspended = false;
	/* On a failure, the clocks are refused until the domain is back on. */
	if (vsp->pw_users)
		vsp_domain_on(vsp);
	mutex_unlock(&vsp->hw_lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(vsp_pm_ops, vsp_suspend, vsp_resume);

static const struct of_device_id vsp_of_match[] = {
	{ .compatible = "sprd,sharkl5pro-vsp" },
	{ }
};

static struct platform_driver vsp_driver = {
	.probe = vsp_probe,
	.driver = {
		.name = "sprd-vsp",
		.of_match_table = vsp_of_match,
		.pm = pm_sleep_ptr(&vsp_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(vsp_driver);

MODULE_DESCRIPTION("Unisoc video codec (VSP) with the vendor interface");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
