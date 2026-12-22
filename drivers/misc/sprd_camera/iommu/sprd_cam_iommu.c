// SPDX-License-Identifier: GPL-2.0-only
/*
 * Unisoc multimedia IOMMU (VAU type) for the camera blocks.
 *
 * Each camera block (DCAM, ISP, CPP, FD) has its own single level IOMMU whose
 * registers live inside the block, so they are only reachable while the block
 * is powered and clocked. The camera drivers drive it through the vendor
 * interface: buffers are mapped and unmapped explicitly and the hardware is
 * (re)programmed with sprd_iommu_restore() once the block has been turned on.
 *
 * The page table is kept in memory at all times; the registers are touched
 * only between a restore and the next power off of the multimedia domain.
 *
 * The IOMMU of the video codec (VSP) is of the same type but sits in the power
 * domain of the codec: its driver tells when the registers are out of reach
 * with sprd_iommu_hw_off().
 */

#define pr_fmt(fmt) "sprd_cam_iommu: " fmt

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/sprd_iommu.h>
#include <video/sprd_mmsys_pw_domain.h>


#define VAU_CFG			0x04
#define VAU_CFG_EN		BIT(0)
#define VAU_CFG_GATE_EN		BIT(1)
#define VAU_CFG_VAOR_BYPASS	BIT(4)
#define VAU_UPDATE		0x08
#define VAU_FIRST_PPN		0x10
#define VAU_DEFAULT_PPN		0x14
#define VAU_FIRST_VPN		0x1c
#define VAU_PT_UPDATE_QOS	0x34
#define VAU_INT_EN		0xa0

#define VAU_PAGE_SHIFT		12
#define VAU_PAGE_SIZE		BIT(VAU_PAGE_SHIFT)
#define VAU_PTE_INVALID		0xffffffff

struct cam_iommu_mapping {
	struct list_head list;
	struct dma_buf *dmabuf;
	struct sg_table *sgt;
	unsigned long iova;
	size_t size;
	unsigned int users;
};

struct cam_iommu {
	struct list_head list;
	struct device *dev;
	void __iomem *base;
	u32 iova_base;
	u32 iova_size;
	u32 *pgt;
	dma_addr_t pgt_dma;
	size_t pgt_size;
	struct page *fault_page;
	struct gen_pool *pool;
	spinlock_t lock;		/* mappings, page table and registers */
	struct list_head mappings;
	unsigned int map_count;
	bool hw_on;
	bool bypass;
	bool mm_domain;			/* powered by the multimedia domain */
};

static LIST_HEAD(cam_iommus);
static DEFINE_SPINLOCK(cam_iommus_lock);

static struct cam_iommu *cam_iommu_get(struct device *dev)
{
	unsigned long gflags;
	struct cam_iommu *iommu, *found = NULL;
	struct device_node *np;

	if (!dev || !dev->of_node)
		return NULL;

	np = of_parse_phandle(dev->of_node, "sprd,iommu", 0);
	if (!np)
		return NULL;

	spin_lock_irqsave(&cam_iommus_lock, gflags);
	list_for_each_entry(iommu, &cam_iommus, list) {
		if (iommu->dev->of_node == np) {
			found = iommu;
			break;
		}
	}
	spin_unlock_irqrestore(&cam_iommus_lock, gflags);
	of_node_put(np);

	return found;
}

static void cam_iommu_update(struct cam_iommu *iommu)
{
	/* The page table has to reach the memory before it is loaded again. */
	if (iommu->hw_on)
		writel(0xffffffff, iommu->base + VAU_UPDATE);
}

static void cam_iommu_hw_program(struct cam_iommu *iommu)
{
	u32 val;

	writel_relaxed(iommu->iova_base >> VAU_PAGE_SHIFT,
		       iommu->base + VAU_FIRST_VPN);
	writel_relaxed(iommu->pgt_dma >> VAU_PAGE_SHIFT,
		       iommu->base + VAU_FIRST_PPN);
	writel_relaxed(page_to_phys(iommu->fault_page) >> VAU_PAGE_SHIFT,
		       iommu->base + VAU_DEFAULT_PPN);
	writel_relaxed(7, iommu->base + VAU_PT_UPDATE_QOS);
	writel_relaxed(0xff, iommu->base + VAU_INT_EN);

	val = readl_relaxed(iommu->base + VAU_CFG);
	val |= VAU_CFG_EN | VAU_CFG_GATE_EN;
	if (iommu->bypass)
		val |= VAU_CFG_VAOR_BYPASS;
	else
		val &= ~VAU_CFG_VAOR_BYPASS;
	writel_relaxed(val, iommu->base + VAU_CFG);

	writel(0xffffffff, iommu->base + VAU_UPDATE);
}

int sprd_iommu_attach_device(struct device *dev)
{
	return cam_iommu_get(dev) ? 0 : -EPERM;
}
EXPORT_SYMBOL_GPL(sprd_iommu_attach_device);

static struct cam_iommu_mapping *
cam_iommu_find_buf(struct cam_iommu *iommu, void *buf)
{
	struct cam_iommu_mapping *m;

	list_for_each_entry(m, &iommu->mappings, list)
		if (m->dmabuf == buf)
			return m;

	return NULL;
}

static struct cam_iommu_mapping *
cam_iommu_find_iova(struct cam_iommu *iommu, unsigned long iova)
{
	struct cam_iommu_mapping *m;

	list_for_each_entry(m, &iommu->mappings, list)
		if (iova >= m->iova && iova < m->iova + m->size)
			return m;

	return NULL;
}

static int cam_iommu_fill(struct cam_iommu *iommu,
			  struct cam_iommu_mapping *m)
{
	u32 *pte = iommu->pgt + ((m->iova - iommu->iova_base) >> VAU_PAGE_SHIFT);
	size_t left = m->size >> VAU_PAGE_SHIFT;
	struct scatterlist *sg;
	unsigned int i;

	if (!m->sgt) {
		memset32(pte, page_to_phys(iommu->fault_page) >> VAU_PAGE_SHIFT,
			 left);
		return 0;
	}

	for_each_sgtable_sg(m->sgt, sg, i) {
		phys_addr_t phys = sg_phys(sg);
		size_t pages = PAGE_ALIGN(sg->length) >> VAU_PAGE_SHIFT;

		if (!sg_page(sg) || sg->offset)
			return -EINVAL;

		for (; pages && left; pages--, left--, phys += VAU_PAGE_SIZE)
			*pte++ = phys >> VAU_PAGE_SHIFT;
	}

	return left ? -EINVAL : 0;
}

static void cam_iommu_clear(struct cam_iommu *iommu,
			    struct cam_iommu_mapping *m)
{
	memset32(iommu->pgt + ((m->iova - iommu->iova_base) >> VAU_PAGE_SHIFT),
		 VAU_PTE_INVALID, m->size >> VAU_PAGE_SHIFT);
}

/*
 * Scatter lists of the buffers handed to the camera blocks. They are built in
 * process context, when a buffer enters the driver, so that the interrupt
 * handlers can map it without sleeping.
 */
struct cam_iommu_buf {
	struct list_head list;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	unsigned int refs;
	struct work_struct release_work;
};

static LIST_HEAD(cam_iommu_bufs);
static DEFINE_SPINLOCK(cam_iommu_bufs_lock);

static struct cam_iommu_buf *cam_iommu_buf_find(struct dma_buf *dmabuf)
{
	struct cam_iommu_buf *b;

	list_for_each_entry(b, &cam_iommu_bufs, list)
		if (b->dmabuf == dmabuf)
			return b;

	return NULL;
}

static void cam_iommu_buf_release(struct cam_iommu_buf *b)
{
	if (b->sgt)
		dma_buf_unmap_attachment_unlocked(b->attach, b->sgt,
						  DMA_BIDIRECTIONAL);
	if (b->attach)
		dma_buf_detach(b->dmabuf, b->attach);
	dma_buf_put(b->dmabuf);
	kfree(b);
}

static void cam_iommu_buf_release_work(struct work_struct *work)
{
	cam_iommu_buf_release(container_of(work, struct cam_iommu_buf,
					   release_work));
}

int sprd_cam_iommu_buf_get(struct dma_buf *dmabuf)
{
	struct cam_iommu_buf *b, *old;
	struct cam_iommu *iommu;
	unsigned long flags;
	int ret;

	if (IS_ERR_OR_NULL(dmabuf))
		return -EINVAL;

	spin_lock_irqsave(&cam_iommu_bufs_lock, flags);
	b = cam_iommu_buf_find(dmabuf);
	if (b)
		b->refs++;
	spin_unlock_irqrestore(&cam_iommu_bufs_lock, flags);
	if (b)
		return 0;

	if (in_interrupt() || irqs_disabled())
		return -EAGAIN;

	spin_lock_irqsave(&cam_iommus_lock, flags);
	iommu = list_first_entry_or_null(&cam_iommus, struct cam_iommu, list);
	spin_unlock_irqrestore(&cam_iommus_lock, flags);
	if (!iommu)
		return -ENODEV;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	get_dma_buf(dmabuf);
	b->dmabuf = dmabuf;
	b->refs = 1;
	INIT_WORK(&b->release_work, cam_iommu_buf_release_work);

	b->attach = dma_buf_attach(dmabuf, iommu->dev);
	if (IS_ERR(b->attach)) {
		ret = PTR_ERR(b->attach);
		b->attach = NULL;
		goto err;
	}

	b->sgt = dma_buf_map_attachment_unlocked(b->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(b->sgt)) {
		ret = PTR_ERR(b->sgt);
		b->sgt = NULL;
		goto err;
	}

	spin_lock_irqsave(&cam_iommu_bufs_lock, flags);
	old = cam_iommu_buf_find(dmabuf);
	if (old)
		old->refs++;
	else
		list_add(&b->list, &cam_iommu_bufs);
	spin_unlock_irqrestore(&cam_iommu_bufs_lock, flags);
	if (old)
		cam_iommu_buf_release(b);

	return 0;

err:
	cam_iommu_buf_release(b);
	return ret;
}
EXPORT_SYMBOL_GPL(sprd_cam_iommu_buf_get);

void sprd_cam_iommu_buf_put(struct dma_buf *dmabuf)
{
	struct cam_iommu_buf *b;
	unsigned long flags;

	spin_lock_irqsave(&cam_iommu_bufs_lock, flags);
	b = cam_iommu_buf_find(dmabuf);
	if (b && --b->refs)
		b = NULL;
	if (b)
		list_del(&b->list);
	spin_unlock_irqrestore(&cam_iommu_bufs_lock, flags);
	if (!b)
		return;

	if (in_interrupt() || irqs_disabled())
		schedule_work(&b->release_work);
	else
		cam_iommu_buf_release(b);
}
EXPORT_SYMBOL_GPL(sprd_cam_iommu_buf_put);

static void cam_iommu_release(struct cam_iommu_mapping *m)
{
	if (m->sgt)
		sprd_cam_iommu_buf_put(m->dmabuf);
	kfree(m);
}

/*
 * The camera core maps and unmaps from its interrupt handlers as well, mostly
 * buffers that are already mapped: the lookup and the page table are under a
 * spinlock, and whatever may sleep is done outside of it.
 */
static int cam_iommu_do_map(struct device *dev,
			    struct sprd_iommu_map_data *data, bool single)
{
	struct cam_iommu *iommu = cam_iommu_get(dev);
	struct cam_iommu_mapping *m, *old;
	bool atomic = in_interrupt() || irqs_disabled();
	struct dma_buf *dmabuf;
	unsigned long flags;
	int ret;

	if (!iommu || !data || !data->buf || !data->iova_size)
		return -EINVAL;

	dmabuf = data->buf;

	spin_lock_irqsave(&iommu->lock, flags);
	m = cam_iommu_find_buf(iommu, dmabuf);
	if (m) {
		m->users++;
		data->iova_addr = m->iova;
		spin_unlock_irqrestore(&iommu->lock, flags);
		return 0;
	}
	spin_unlock_irqrestore(&iommu->lock, flags);

	m = kzalloc(sizeof(*m), atomic ? GFP_ATOMIC : GFP_KERNEL);
	if (!m) {
		ret = -ENOMEM;
		goto err;
	}

	m->dmabuf = dmabuf;
	m->size = PAGE_ALIGN(data->iova_size);
	m->users = 1;

	if (!single) {
		if (m->size > PAGE_ALIGN(dmabuf->size)) {
			ret = -EINVAL;
			goto err_free;
		}

		ret = sprd_cam_iommu_buf_get(dmabuf);
		if (ret) {
			if (ret == -EAGAIN)
				dev_err_ratelimited(iommu->dev,
						    "buffer not prepared for a mapping in atomic context\n");
			goto err_free;
		}

		spin_lock_irqsave(&cam_iommu_bufs_lock, flags);
		m->sgt = cam_iommu_buf_find(dmabuf)->sgt;
		spin_unlock_irqrestore(&cam_iommu_bufs_lock, flags);
	}

	m->iova = gen_pool_alloc(iommu->pool, m->size);
	if (!m->iova) {
		ret = -ENOMEM;
		goto err_release;
	}

	spin_lock_irqsave(&iommu->lock, flags);
	old = cam_iommu_find_buf(iommu, dmabuf);
	if (old) {
		old->users++;
		data->iova_addr = old->iova;
		spin_unlock_irqrestore(&iommu->lock, flags);
		gen_pool_free(iommu->pool, m->iova, m->size);
		cam_iommu_release(m);
		return 0;
	}

	ret = cam_iommu_fill(iommu, m);
	if (ret) {
		cam_iommu_clear(iommu, m);
		spin_unlock_irqrestore(&iommu->lock, flags);
		gen_pool_free(iommu->pool, m->iova, m->size);
		goto err_release;
	}

	cam_iommu_update(iommu);
	list_add(&m->list, &iommu->mappings);
	iommu->map_count++;
	data->iova_addr = m->iova;
	spin_unlock_irqrestore(&iommu->lock, flags);

	return 0;

err_release:
	cam_iommu_release(m);
	m = NULL;
err_free:
	kfree(m);
err:
	data->iova_addr = 0;
	dev_err(iommu->dev, "map of %zu bytes failed: %d\n", data->iova_size,
		ret);
	return ret;
}

int sprd_iommu_map(struct device *dev, struct sprd_iommu_map_data *data)
{
	return cam_iommu_do_map(dev, data, false);
}
EXPORT_SYMBOL_GPL(sprd_iommu_map);

/* Every page of the range is backed by the fault page of the IOMMU. */
int sprd_iommu_map_single_page(struct device *dev,
			       struct sprd_iommu_map_data *data)
{
	return cam_iommu_do_map(dev, data, true);
}
EXPORT_SYMBOL_GPL(sprd_iommu_map_single_page);

int sprd_iommu_unmap(struct device *dev, struct sprd_iommu_unmap_data *data)
{
	unsigned long flags;
	struct cam_iommu *iommu = cam_iommu_get(dev);
	struct cam_iommu_mapping *m;

	if (!iommu || !data)
		return -EINVAL;


	spin_lock_irqsave(&iommu->lock, flags);

	m = cam_iommu_find_iova(iommu, data->iova_addr);
	if (!m && data->buf)
		m = cam_iommu_find_buf(iommu, data->buf);
	if (!m) {
		spin_unlock_irqrestore(&iommu->lock, flags);
		dev_err(iommu->dev, "unmap of unknown iova 0x%lx size 0x%zx\n",
			data->iova_addr, data->iova_size);
		return -EINVAL;
	}

	if (--m->users) {
		spin_unlock_irqrestore(&iommu->lock, flags);
		return 0;
	}

	cam_iommu_clear(iommu, m);
	cam_iommu_update(iommu);
	gen_pool_free(iommu->pool, m->iova, m->size);
	list_del(&m->list);
	iommu->map_count--;
	spin_unlock_irqrestore(&iommu->lock, flags);

	cam_iommu_release(m);

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_iommu_unmap);

/* To be called once the master block is powered and clocked. */
int sprd_iommu_restore(struct device *dev)
{
	unsigned long flags;
	struct cam_iommu *iommu = cam_iommu_get(dev);

	if (!iommu)
		return -EINVAL;

	spin_lock_irqsave(&iommu->lock, flags);
	cam_iommu_hw_program(iommu);
	iommu->hw_on = true;
	dev_dbg(iommu->dev, "restore, %u mappings\n", iommu->map_count);
	spin_unlock_irqrestore(&iommu->lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_iommu_restore);

/* To be called before the master block is unclocked or powered off. */
int sprd_iommu_hw_off(struct device *dev)
{
	unsigned long flags;
	struct cam_iommu *iommu = cam_iommu_get(dev);

	if (!iommu)
		return -EINVAL;

	spin_lock_irqsave(&iommu->lock, flags);
	iommu->hw_on = false;
	spin_unlock_irqrestore(&iommu->lock, flags);

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_iommu_hw_off);

int sprd_iommu_set_cam_bypass(bool vaor_bp_en)
{
	unsigned long flags, gflags;
	struct cam_iommu *iommu;
	u32 val;

	spin_lock_irqsave(&cam_iommus_lock, gflags);
	list_for_each_entry(iommu, &cam_iommus, list) {
		if (!of_device_is_compatible(iommu->dev->of_node,
					     "sprd,iommuvau-dcam") &&
		    !of_device_is_compatible(iommu->dev->of_node,
					     "sprd,iommuvau-isp"))
			continue;

		spin_lock_irqsave(&iommu->lock, flags);
		iommu->bypass = vaor_bp_en;
		if (iommu->hw_on) {
			val = readl_relaxed(iommu->base + VAU_CFG);
			if (vaor_bp_en)
				val |= VAU_CFG_VAOR_BYPASS;
			else
				val &= ~VAU_CFG_VAOR_BYPASS;
			writel_relaxed(val, iommu->base + VAU_CFG);
		}
		spin_unlock_irqrestore(&iommu->lock, flags);
	}
	spin_unlock_irqrestore(&cam_iommus_lock, gflags);

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_iommu_set_cam_bypass);

static int cam_iommu_pw_notify(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	unsigned long flags, gflags;
	struct cam_iommu *iommu;

	if (event != _E_PW_OFF)
		return NOTIFY_OK;

	spin_lock_irqsave(&cam_iommus_lock, gflags);
	list_for_each_entry(iommu, &cam_iommus, list) {
		if (!iommu->mm_domain)
			continue;

		spin_lock_irqsave(&iommu->lock, flags);
		iommu->hw_on = false;
		spin_unlock_irqrestore(&iommu->lock, flags);
	}
	spin_unlock_irqrestore(&cam_iommus_lock, gflags);

	return NOTIFY_OK;
}

static struct notifier_block cam_iommu_pw_nb = {
	.notifier_call = cam_iommu_pw_notify,
};

static int cam_iommu_probe(struct platform_device *pdev)
{
	unsigned long gflags;
	struct device *dev = &pdev->dev;
	struct cam_iommu *iommu;
	struct resource *res;
	int ret;

	iommu = devm_kzalloc(dev, sizeof(*iommu), GFP_KERNEL);
	if (!iommu)
		return -ENOMEM;

	iommu->dev = dev;
	spin_lock_init(&iommu->lock);
	INIT_LIST_HEAD(&iommu->mappings);

	/*
	 * The codec is outside of the multimedia domain and, as in the vendor
	 * driver, lets the addresses out of the range of its IOMMU through.
	 */
	if (of_device_is_compatible(dev->of_node, "sprd,iommuvau-vsp"))
		iommu->bypass = true;
	else
		iommu->mm_domain = true;

	/* Not requested: the range may sit inside the registers of the master. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	iommu->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!iommu->base)
		return -ENOMEM;

	if (of_property_read_u32(dev->of_node, "sprd,iova-base",
				 &iommu->iova_base) ||
	    of_property_read_u32(dev->of_node, "sprd,iova-size",
				 &iommu->iova_size) ||
	    !iommu->iova_base || !iommu->iova_size ||
	    !IS_ALIGNED(iommu->iova_base | iommu->iova_size, VAU_PAGE_SIZE))
		return dev_err_probe(dev, -EINVAL, "invalid iova range\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		return ret;

	iommu->pgt_size = (iommu->iova_size >> VAU_PAGE_SHIFT) * sizeof(u32);
	iommu->pgt = dmam_alloc_coherent(dev, iommu->pgt_size, &iommu->pgt_dma,
					 GFP_KERNEL);
	if (!iommu->pgt)
		return -ENOMEM;
	memset32(iommu->pgt, VAU_PTE_INVALID, iommu->pgt_size / sizeof(u32));

	iommu->fault_page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!iommu->fault_page)
		return -ENOMEM;

	iommu->pool = devm_gen_pool_create(dev, VAU_PAGE_SHIFT, -1, NULL);
	if (IS_ERR(iommu->pool)) {
		ret = PTR_ERR(iommu->pool);
		goto err_page;
	}
	gen_pool_set_algo(iommu->pool, gen_pool_best_fit, NULL);
	ret = gen_pool_add(iommu->pool, iommu->iova_base, iommu->iova_size, -1);
	if (ret)
		goto err_page;

	platform_set_drvdata(pdev, iommu);

	spin_lock_irqsave(&cam_iommus_lock, gflags);
	list_add_tail(&iommu->list, &cam_iommus);
	spin_unlock_irqrestore(&cam_iommus_lock, gflags);

	dev_info(dev, "iova 0x%x+0x%x, page table %zu KiB at %pad\n",
		 iommu->iova_base, iommu->iova_size, iommu->pgt_size >> 10,
		 &iommu->pgt_dma);

	return 0;

err_page:
	__free_page(iommu->fault_page);

	return ret;
}

static const struct of_device_id cam_iommu_of_match[] = {
	{ .compatible = "sprd,iommuvau-dcam" },
	{ .compatible = "sprd,iommuvau-isp" },
	{ .compatible = "sprd,iommuvau-cpp" },
	{ .compatible = "sprd,iommuvau-fd" },
	{ .compatible = "sprd,iommuvau-jpg" },
	{ .compatible = "sprd,iommuvau-vsp" },
	{ }
};

static struct platform_driver cam_iommu_driver = {
	.probe = cam_iommu_probe,
	.driver = {
		.name = "sprd-cam-iommu",
		.of_match_table = cam_iommu_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init cam_iommu_init(void)
{
	int ret;

	ret = platform_driver_register(&cam_iommu_driver);
	if (ret)
		return ret;

	return sprd_mm_pw_notify_register(&cam_iommu_pw_nb);
}
subsys_initcall(cam_iommu_init);

MODULE_DESCRIPTION("Unisoc camera IOMMU (VAU) with the vendor interface");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
