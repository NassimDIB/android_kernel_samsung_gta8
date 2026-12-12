// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc JPEG codec (sharkl5pro / UMS512) with the vendor interface.
 *
 * Copyright (C) 2012--2015 Spreadtrum Communications Inc.
 *
 * /dev/sprd_jpg: the vendor userspace maps the registers of the codec and
 * drives the hardware by itself. This driver arbitrates the access to the
 * block, clocks it, maps the buffers in its IOMMU and reports the interrupts.
 *
 * The registers of the codec and of its IOMMU may only be accessed while the
 * multimedia domain is powered and the clocks of the block are running.
 */

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/compat.h>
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
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/semaphore.h>
#include <linux/slab.h>
#include <linux/sprd_iommu.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <video/sprd_mmsys_pw_domain.h>

#include "sprd_jpg.h"

#define JPG_TIMEOUT_MS		1000

#define GLB_INT_STS		0x20
#define GLB_INT_CLR		0x28
#define GLB_INT_RAW		0x2c
#define IOMMU_INT_CLR		0x3a4
#define IOMMU_INT_RAW		0x3ac

#define JPG_INT_BSM		BIT(INTS_BSM)
#define JPG_INT_VLC		BIT(INTS_VLC)
#define JPG_INT_MBIO		BIT(INTS_MBIO)
#define JPG_INT_ALL		GENMASK(3, 0)

/* Reported by JPG_START along with the interrupts. */
#define JPG_STATUS_INTERRUPTED	BIT(30)
#define JPG_STATUS_TIMEOUT	BIT(31)

#define JPG_FREQ_LEVELS		4

static const char * const jpg_clk_src_names[JPG_FREQ_LEVELS] = {
	"clk_src_76m8",
	"clk_src_128m",
	"clk_src_256m",
	"clk_src_384m",
};

struct jpg_dev {
	struct device *dev;
	struct miscdevice misc;
	void __iomem *base;
	phys_addr_t phys;
	int irq;

	struct regmap *rst_map;
	u32 rst_reg;
	u32 rst_mask;

	struct clk *domain_eb;
	struct clk *dev_eb;
	struct clk *ckg_eb;
	struct clk *clk;
	struct clk *clk_src[JPG_FREQ_LEVELS];
	unsigned long clk_src_rate[JPG_FREQ_LEVELS];
	struct clk *clk_parent;

	struct semaphore lock;		/* JPG_ACQUAIRE / JPG_RELEASE */
	atomic_t clk_users;		/* files with the clocks enabled */

	wait_queue_head_t wait_mbio;
	bool done_mbio;
	wait_queue_head_t wait_vlc;
	bool done_vlc;
	wait_queue_head_t wait_bsm;
	bool done_bsm;
	u32 int_status;

	struct wakeup_source *ws;

	struct mutex map_lock;		/* map_list */
	struct list_head map_list;
};

struct jpg_fh {
	struct jpg_dev *jpg;
	bool acquired;
	bool clk_enabled;
};

struct jpg_iommu_map_entry {
	struct list_head list;
	struct jpg_fh *owner;
	unsigned long iova_addr;
	size_t iova_size;
};

/* Multimedia bus clocks, then the gates and the clock of the codec. */
static int jpg_clk_enable(struct jpg_dev *jpg, struct clk *parent)
{
	int ret;

	ret = sprd_cam_domain_eb();
	if (ret)
		return ret;

	ret = clk_prepare_enable(jpg->domain_eb);
	if (ret)
		goto err_domain;

	ret = clk_prepare_enable(jpg->dev_eb);
	if (ret)
		goto err_domain_eb;

	ret = clk_prepare_enable(jpg->ckg_eb);
	if (ret)
		goto err_dev_eb;

	if (parent) {
		/* As the vendor driver does: through the default source. */
		ret = clk_set_parent(jpg->clk, jpg->clk_src[0]);
		if (!ret)
			ret = clk_set_parent(jpg->clk, parent);
		if (ret)
			goto err_ckg_eb;
	}

	ret = clk_prepare_enable(jpg->clk);
	if (ret)
		goto err_ckg_eb;

	return 0;

err_ckg_eb:
	clk_disable_unprepare(jpg->ckg_eb);
err_dev_eb:
	clk_disable_unprepare(jpg->dev_eb);
err_domain_eb:
	clk_disable_unprepare(jpg->domain_eb);
err_domain:
	sprd_cam_domain_disable();
	dev_err(jpg->dev, "clocks enable failed: %d\n", ret);
	return ret;
}

static void jpg_clk_disable(struct jpg_dev *jpg)
{
	clk_disable_unprepare(jpg->clk);
	clk_disable_unprepare(jpg->ckg_eb);
	clk_disable_unprepare(jpg->dev_eb);
	clk_disable_unprepare(jpg->domain_eb);
	sprd_cam_domain_disable();
}

/*
 * The registers of the IOMMU are lost when the multimedia domain is turned
 * off and when the codec is reset. To be called with the clocks running.
 */
static void jpg_iommu_restore(struct jpg_dev *jpg)
{
	if (!sprd_iommu_attach_device(jpg->dev))
		sprd_iommu_restore(jpg->dev);
}

static int jpg_fh_enable(struct jpg_fh *fh)
{
	struct jpg_dev *jpg = fh->jpg;
	int ret;

	ret = jpg_clk_enable(jpg, jpg->clk_parent);
	if (ret)
		return ret;

	jpg_iommu_restore(jpg);
	atomic_inc(&jpg->clk_users);
	fh->clk_enabled = true;

	return 0;
}

static void jpg_fh_disable(struct jpg_fh *fh)
{
	struct jpg_dev *jpg = fh->jpg;

	if (!fh->clk_enabled)
		return;

	fh->clk_enabled = false;
	/* The interrupt handler reads the registers while there are users. */
	atomic_dec(&jpg->clk_users);
	synchronize_hardirq(jpg->irq);
	jpg_clk_disable(jpg);
}

static irqreturn_t jpg_isr(int irq, void *data)
{
	struct jpg_dev *jpg = data;
	u32 status;

	/* The clocks are off: the registers are left to the thread. */
	if (!atomic_read(&jpg->clk_users)) {
		__pm_stay_awake(jpg->ws);
		disable_irq_nosync(irq);
		return IRQ_WAKE_THREAD;
	}

	status = readl_relaxed(jpg->base + GLB_INT_RAW);
	if (status & JPG_INT_MBIO) {
		writel_relaxed(JPG_INT_MBIO, jpg->base + GLB_INT_CLR);
		jpg->int_status |= JPG_INT_MBIO;
		jpg->done_mbio = true;
		wake_up_interruptible(&jpg->wait_mbio);
	}
	if (status & JPG_INT_BSM) {
		writel_relaxed(JPG_INT_BSM, jpg->base + GLB_INT_CLR);
		jpg->int_status |= JPG_INT_BSM;
		jpg->done_bsm = true;
		wake_up_interruptible(&jpg->wait_bsm);
		dev_err_ratelimited(jpg->dev, "BSM interrupt\n");
	}
	if (status & JPG_INT_VLC) {
		writel_relaxed(JPG_INT_VLC, jpg->base + GLB_INT_CLR);
		jpg->int_status |= JPG_INT_VLC;
		jpg->done_vlc = true;
		wake_up_interruptible(&jpg->wait_vlc);
	}

	status = readl_relaxed(jpg->base + IOMMU_INT_RAW);
	if (status) {
		writel_relaxed(status, jpg->base + IOMMU_INT_CLR);
		dev_err_ratelimited(jpg->dev, "iommu interrupt 0x%x\n", status);
	}

	return IRQ_HANDLED;
}

/* Interrupt raised while the clocks are off: turn them on to clear it. */
static irqreturn_t jpg_isr_thread(int irq, void *data)
{
	struct jpg_dev *jpg = data;
	u32 status;
	int ret;

	ret = sprd_cam_pw_on();
	if (!ret) {
		ret = jpg_clk_enable(jpg, NULL);
		if (!ret) {
			status = readl_relaxed(jpg->base + GLB_INT_RAW);
			if (status)
				writel_relaxed(status,
					       jpg->base + GLB_INT_CLR);

			status = readl_relaxed(jpg->base + IOMMU_INT_RAW);
			if (status)
				writel_relaxed(status,
					       jpg->base + IOMMU_INT_CLR);

			jpg_clk_disable(jpg);
		}
		sprd_cam_pw_off();
	}

	if (ret)
		dev_err(jpg->dev,
			"interrupt with the clocks off not cleared (%d), left disabled\n",
			ret);
	else
		enable_irq(irq);

	__pm_relax(jpg->ws);

	return IRQ_HANDLED;
}

static bool jpg_fh_busy(struct jpg_fh *fh, const char *what)
{
	if (fh->acquired && fh->clk_enabled)
		return true;

	dev_err(fh->jpg->dev, "can not %s (acquired %d, clocks enabled %d)\n",
		what, fh->acquired, fh->clk_enabled);
	return false;
}

static int jpg_get_iova(struct jpg_fh *fh, struct jpg_iommu_map_data *data)
{
	struct jpg_dev *jpg = fh->jpg;
	struct sprd_iommu_map_data map = { };
	struct jpg_iommu_map_entry *entry;
	struct dma_buf *dmabuf;
	int ret;

	if (!jpg_fh_busy(fh, "GET_IOVA"))
		return -EINVAL;

	if (sprd_iommu_attach_device(jpg->dev))
		return 0;

	entry = kzalloc(sizeof(*entry), GFP_KERNEL);
	if (!entry)
		return -ENOMEM;

	dmabuf = dma_buf_get(data->fd);
	if (IS_ERR(dmabuf)) {
		dev_err(jpg->dev, "no dma-buf for fd %d\n", data->fd);
		kfree(entry);
		return PTR_ERR(dmabuf);
	}

	map.buf = dmabuf;
	map.iova_size = dmabuf->size;
	map.ch_type = SPRD_IOMMU_FM_CH_RW;
	ret = sprd_iommu_map(jpg->dev, &map);
	/* The IOMMU holds its own reference for as long as it is mapped. */
	dma_buf_put(dmabuf);
	if (ret) {
		dev_err(jpg->dev, "iommu map of %zu bytes failed: %d\n",
			map.iova_size, ret);
		kfree(entry);
		return ret;
	}

	entry->owner = fh;
	entry->iova_addr = map.iova_addr;
	entry->iova_size = map.iova_size;
	mutex_lock(&jpg->map_lock);
	list_add(&entry->list, &jpg->map_list);
	mutex_unlock(&jpg->map_lock);

	data->iova_addr = map.iova_addr;
	data->size = map.iova_size;

	return 0;
}

static int jpg_iommu_unmap(struct jpg_dev *jpg,
			   struct jpg_iommu_map_entry *entry)
{
	struct sprd_iommu_unmap_data unmap = {
		.iova_addr = entry->iova_addr,
		.iova_size = entry->iova_size,
		.ch_type = SPRD_IOMMU_FM_CH_RW,
	};
	int ret;

	ret = sprd_iommu_unmap(jpg->dev, &unmap);
	if (ret)
		dev_err(jpg->dev, "iommu unmap of 0x%lx+0x%zx failed: %d\n",
			entry->iova_addr, entry->iova_size, ret);

	return ret;
}

static int jpg_free_iova(struct jpg_fh *fh, struct jpg_iommu_map_data *data)
{
	struct jpg_dev *jpg = fh->jpg;
	struct jpg_iommu_map_entry *entry = NULL, *tmp;
	int ret;

	if (!jpg_fh_busy(fh, "FREE_IOVA"))
		return -EINVAL;

	if (sprd_iommu_attach_device(jpg->dev))
		return 0;

	mutex_lock(&jpg->map_lock);
	list_for_each_entry(tmp, &jpg->map_list, list) {
		if (tmp->iova_addr == data->iova_addr) {
			entry = tmp;
			list_del(&entry->list);
			break;
		}
	}
	mutex_unlock(&jpg->map_lock);

	if (!entry) {
		dev_err(jpg->dev, "no mapping at iova 0x%lx\n",
			data->iova_addr);
		return -EFAULT;
	}

	ret = jpg_iommu_unmap(jpg, entry);
	kfree(entry);

	return ret;
}

/* Buffers left mapped by a file that is being closed. */
static void jpg_release_mappings(struct jpg_fh *fh)
{
	struct jpg_dev *jpg = fh->jpg;
	struct jpg_iommu_map_entry *entry, *tmp;
	LIST_HEAD(stale);
	bool clocked;

	mutex_lock(&jpg->map_lock);
	list_for_each_entry_safe(entry, tmp, &jpg->map_list, list)
		if (entry->owner == fh)
			list_move(&entry->list, &stale);
	mutex_unlock(&jpg->map_lock);

	if (list_empty(&stale))
		return;

	/* An unmap may write to the IOMMU: it needs the clocks. */
	clocked = fh->clk_enabled || !jpg_clk_enable(jpg, NULL);

	list_for_each_entry_safe(entry, tmp, &stale, list) {
		if (clocked)
			jpg_iommu_unmap(jpg, entry);
		else
			dev_err(jpg->dev, "mapping at iova 0x%lx is lost\n",
				entry->iova_addr);
		kfree(entry);
	}

	if (clocked && !fh->clk_enabled)
		jpg_clk_disable(jpg);
}

/* Returns 0 once the event has been seen, 1 otherwise. */
static int jpg_wait_done(struct jpg_fh *fh, wait_queue_head_t *wq, bool *done,
			 u32 event)
{
	struct jpg_dev *jpg = fh->jpg;
	long ret;

	ret = wait_event_interruptible_timeout(*wq, *done,
					       msecs_to_jiffies(JPG_TIMEOUT_MS));
	if (ret <= 0 && fh->clk_enabled) {
		if (!ret)
			dev_err(jpg->dev, "timeout, interrupt status 0x%x\n",
				readl_relaxed(jpg->base + GLB_INT_STS));
		writel_relaxed(JPG_INT_ALL, jpg->base + GLB_INT_CLR);
	}

	jpg->int_status &= ~event;
	*done = false;

	return ret <= 0;
}

static int jpg_poll_done(struct jpg_fh *fh, int event)
{
	struct jpg_dev *jpg = fh->jpg;

	switch (event) {
	case INTS_MBIO:
		return jpg_wait_done(fh, &jpg->wait_mbio, &jpg->done_mbio,
				     JPG_INT_MBIO);
	case INTS_VLC:
		return jpg_wait_done(fh, &jpg->wait_vlc, &jpg->done_vlc,
				     JPG_INT_VLC) ? 1 : 4;
	default:
		dev_err(jpg->dev, "invalid event %d\n", event);
		return -EPERM;
	}
}

static int jpg_start(struct jpg_fh *fh, int __user *status)
{
	struct jpg_dev *jpg = fh->jpg;
	long left;
	int ret = 0;

	left = wait_event_interruptible_timeout(jpg->wait_vlc, jpg->done_vlc,
						msecs_to_jiffies(JPG_TIMEOUT_MS));
	if (left == -ERESTARTSYS) {
		jpg->int_status |= JPG_STATUS_INTERRUPTED;
		ret = -EINVAL;
	} else if (!left) {
		dev_err(jpg->dev, "start timeout\n");
		jpg->int_status |= JPG_STATUS_TIMEOUT;
		ret = -ETIMEDOUT;
	}
	if (ret)
		writel_relaxed(JPG_INT_ALL, jpg->base + GLB_INT_CLR);

	/* The status is optional for the caller, as in the vendor driver. */
	put_user(jpg->int_status, status);
	jpg->done_mbio = false;
	jpg->done_vlc = false;
	jpg->done_bsm = false;
	jpg->int_status = 0;

	return ret;
}

static long jpg_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct jpg_fh *fh = filp->private_data;
	struct jpg_dev *jpg = fh->jpg;
	struct jpg_iommu_map_data data;
	unsigned long rate;
	unsigned int level;
	int ret = 0;

	switch (cmd) {
	case JPG_CONFIG_FREQ:
		if (get_user(level, (unsigned int __user *)arg))
			return -EFAULT;
		if (level >= JPG_FREQ_LEVELS)
			level = 0;
		jpg->clk_parent = jpg->clk_src[level];
		break;

	case JPG_GET_FREQ:
		rate = clk_get_rate(jpg->clk);
		for (level = JPG_FREQ_LEVELS - 1; level; level--)
			if (jpg->clk_src_rate[level] == rate)
				break;
		if (put_user(level, (unsigned int __user *)arg))
			return -EFAULT;
		/* The level is the return value as well. */
		ret = level;
		break;

	case JPG_ENABLE:
		if (!fh->acquired || fh->clk_enabled) {
			dev_err(jpg->dev,
				"can not ENABLE (acquired %d, clocks enabled %d)\n",
				fh->acquired, fh->clk_enabled);
			return -EINVAL;
		}
		ret = jpg_fh_enable(fh);
		break;

	case JPG_DISABLE:
		jpg_fh_disable(fh);
		break;

	case JPG_ACQUAIRE:
		ret = down_timeout(&jpg->lock,
				   msecs_to_jiffies(JPG_TIMEOUT_MS));
		if (ret) {
			dev_err(jpg->dev, "acquire timeout\n");
			return ret;
		}
		if (fh->acquired || fh->clk_enabled) {
			dev_err(jpg->dev,
				"can not ACQUIRE (acquired %d, clocks enabled %d)\n",
				fh->acquired, fh->clk_enabled);
			up(&jpg->lock);
			return -EINVAL;
		}
		fh->acquired = true;
		break;

	case JPG_RELEASE:
		if (fh->acquired) {
			fh->acquired = false;
			up(&jpg->lock);
		}
		break;

	case JPG_START:
		if (!jpg_fh_busy(fh, "START"))
			return -EINVAL;
		ret = jpg_start(fh, (int __user *)arg);
		break;

	case JPG_RESET:
		if (!jpg_fh_busy(fh, "RESET"))
			return -EINVAL;
		regmap_update_bits(jpg->rst_map, jpg->rst_reg, jpg->rst_mask,
				   jpg->rst_mask);
		regmap_update_bits(jpg->rst_map, jpg->rst_reg, jpg->rst_mask,
				   0);
		jpg_iommu_restore(jpg);
		break;

	case JPG_ACQUAIRE_MBIO_VLC_DONE:
		ret = jpg_poll_done(fh, (int)arg);
		break;

	case JPG_GET_IOMMU_STATUS:
		ret = sprd_iommu_attach_device(jpg->dev);
		break;

	case JPG_GET_IOVA:
		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		ret = jpg_get_iova(fh, &data);
		if (ret)
			break;
		if (copy_to_user((void __user *)arg, &data, sizeof(data))) {
			jpg_free_iova(fh, &data);
			ret = -EFAULT;
		}
		break;

	case JPG_FREE_IOVA:
		if (copy_from_user(&data, (void __user *)arg, sizeof(data)))
			return -EFAULT;
		ret = jpg_free_iova(fh, &data);
		break;

	case JPG_VERSION:
		put_user(SHARKL5PRO, (int __user *)arg);
		break;

	default:
		return -EINVAL;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
struct compat_jpg_iommu_map_data {
	compat_int_t fd;
	compat_size_t size;
	compat_ulong_t iova_addr;
};

#define COMPAT_JPG_GET_IOVA \
	_IOWR(SPRD_JPG_IOCTL_MAGIC, 11, struct compat_jpg_iommu_map_data)
#define COMPAT_JPG_FREE_IOVA \
	_IOW(SPRD_JPG_IOCTL_MAGIC, 12, struct compat_jpg_iommu_map_data)

static long jpg_compat_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct compat_jpg_iommu_map_data __user *argp = compat_ptr(arg);
	struct jpg_fh *fh = filp->private_data;
	struct compat_jpg_iommu_map_data data32;
	struct jpg_iommu_map_data data;
	int ret;

	switch (cmd) {
	case COMPAT_JPG_GET_IOVA:
	case COMPAT_JPG_FREE_IOVA:
		if (copy_from_user(&data32, argp, sizeof(data32)))
			return -EFAULT;
		data.fd = data32.fd;
		data.size = data32.size;
		data.iova_addr = data32.iova_addr;

		if (cmd == COMPAT_JPG_FREE_IOVA)
			return jpg_free_iova(fh, &data);

		ret = jpg_get_iova(fh, &data);
		if (ret)
			return ret;
		data32.size = data.size;
		data32.iova_addr = data.iova_addr;
		if (copy_to_user(argp, &data32, sizeof(data32))) {
			jpg_free_iova(fh, &data);
			return -EFAULT;
		}
		return 0;

	default:
		return jpg_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
	}
}
#endif

static int jpg_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct jpg_fh *fh = filp->private_data;
	struct jpg_dev *jpg = fh->jpg;
	size_t size = vma->vm_end - vma->vm_start;

	if (size > SPRD_JPG_MAP_SIZE) {
		dev_err(jpg->dev, "mmap of 0x%zx bytes, at most 0x%x\n", size,
			SPRD_JPG_MAP_SIZE);
		return -EINVAL;
	}

	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	if (remap_pfn_range(vma, vma->vm_start, jpg->phys >> PAGE_SHIFT, size,
			    vma->vm_page_prot))
		return -EAGAIN;

	return 0;
}

static int jpg_open(struct inode *inode, struct file *filp)
{
	struct jpg_dev *jpg = container_of(filp->private_data, struct jpg_dev,
					   misc);
	struct jpg_fh *fh;
	int ret;

	fh = kzalloc(sizeof(*fh), GFP_KERNEL);
	if (!fh)
		return -ENOMEM;

	ret = sprd_cam_pw_on();
	if (ret) {
		dev_err(jpg->dev, "multimedia domain power on failed: %d\n",
			ret);
		kfree(fh);
		return ret;
	}

	fh->jpg = jpg;
	filp->private_data = fh;

	jpg->done_mbio = false;
	jpg->done_vlc = false;
	jpg->done_bsm = false;
	jpg->int_status = 0;

	return 0;
}

static int jpg_release(struct inode *inode, struct file *filp)
{
	struct jpg_fh *fh = filp->private_data;
	struct jpg_dev *jpg = fh->jpg;

	jpg_release_mappings(fh);

	if (fh->clk_enabled) {
		dev_warn(jpg->dev, "closed with the clocks enabled\n");
		jpg_fh_disable(fh);
	}

	if (fh->acquired) {
		dev_warn(jpg->dev, "closed with the codec acquired\n");
		up(&jpg->lock);
	}

	sprd_cam_pw_off();
	kfree(fh);

	return 0;
}

static const struct file_operations jpg_fops = {
	.owner = THIS_MODULE,
	.open = jpg_open,
	.release = jpg_release,
	.mmap = jpg_mmap,
	.unlocked_ioctl = jpg_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = jpg_compat_ioctl,
#endif
};

static void jpg_wakeup_source_unregister(void *ws)
{
	wakeup_source_unregister(ws);
}

static int jpg_get_clocks(struct jpg_dev *jpg)
{
	struct device *dev = jpg->dev;
	unsigned int i;

	jpg->domain_eb = devm_clk_get(dev, "jpg_domain_eb");
	if (IS_ERR(jpg->domain_eb))
		return dev_err_probe(dev, PTR_ERR(jpg->domain_eb),
				     "jpg_domain_eb\n");

	jpg->dev_eb = devm_clk_get(dev, "jpg_dev_eb");
	if (IS_ERR(jpg->dev_eb))
		return dev_err_probe(dev, PTR_ERR(jpg->dev_eb),
				     "jpg_dev_eb\n");

	jpg->ckg_eb = devm_clk_get(dev, "jpg_ckg_eb");
	if (IS_ERR(jpg->ckg_eb))
		return dev_err_probe(dev, PTR_ERR(jpg->ckg_eb),
				     "jpg_ckg_eb\n");

	jpg->clk = devm_clk_get(dev, "jpg_clk");
	if (IS_ERR(jpg->clk))
		return dev_err_probe(dev, PTR_ERR(jpg->clk), "jpg_clk\n");

	for (i = 0; i < JPG_FREQ_LEVELS; i++) {
		jpg->clk_src[i] = devm_clk_get(dev, jpg_clk_src_names[i]);
		if (IS_ERR(jpg->clk_src[i]))
			return dev_err_probe(dev, PTR_ERR(jpg->clk_src[i]),
					     "%s\n", jpg_clk_src_names[i]);
		jpg->clk_src_rate[i] = clk_get_rate(jpg->clk_src[i]);
	}
	jpg->clk_parent = jpg->clk_src[0];

	return 0;
}

/* No register of the codec is accessed here: it is neither on nor clocked. */
static int jpg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct jpg_dev *jpg;
	u32 args[2];
	int ret;

	jpg = devm_kzalloc(dev, sizeof(*jpg), GFP_KERNEL);
	if (!jpg)
		return -ENOMEM;

	jpg->dev = dev;
	sema_init(&jpg->lock, 1);
	init_waitqueue_head(&jpg->wait_mbio);
	init_waitqueue_head(&jpg->wait_vlc);
	init_waitqueue_head(&jpg->wait_bsm);
	mutex_init(&jpg->map_lock);
	INIT_LIST_HEAD(&jpg->map_list);

	jpg->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(jpg->base))
		return PTR_ERR(jpg->base);
	jpg->phys = res->start;

	jpg->irq = platform_get_irq(pdev, 0);
	if (jpg->irq < 0)
		return jpg->irq;

	jpg->rst_map = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							    "reset", 2, args);
	if (IS_ERR(jpg->rst_map))
		return dev_err_probe(dev, PTR_ERR(jpg->rst_map),
				     "reset syscon\n");
	jpg->rst_reg = args[0];
	jpg->rst_mask = args[1];

	ret = jpg_get_clocks(jpg);
	if (ret)
		return ret;

	jpg->ws = wakeup_source_register(dev, "sprd_jpg");
	if (!jpg->ws)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, jpg_wakeup_source_unregister,
				       jpg->ws);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, jpg->irq, jpg_isr, jpg_isr_thread,
					0, "JPG", jpg);
	if (ret)
		return dev_err_probe(dev, ret, "irq %d\n", jpg->irq);

	jpg->misc.minor = MISC_DYNAMIC_MINOR;
	jpg->misc.name = "sprd_jpg";
	jpg->misc.fops = &jpg_fops;
	jpg->misc.parent = dev;
	ret = misc_register(&jpg->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc device\n");

	dev_info(dev, "ready, irq %d, clock sources %lu/%lu/%lu/%lu Hz\n",
		 jpg->irq, jpg->clk_src_rate[0], jpg->clk_src_rate[1],
		 jpg->clk_src_rate[2], jpg->clk_src_rate[3]);

	return 0;
}

static const struct of_device_id jpg_of_match[] = {
	{ .compatible = "sprd,sharkl5pro-jpg" },
	{ }
};

static struct platform_driver jpg_driver = {
	.probe = jpg_probe,
	.driver = {
		.name = "sprd-jpg",
		.of_match_table = jpg_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(jpg_driver);

MODULE_DESCRIPTION("Unisoc JPEG codec with the vendor interface");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
