// SPDX-License-Identifier: GPL-2.0-only
/*
 * Legacy ION interface (/dev/ion, 4.14 ABI) on top of dma-buf heaps.
 *
 * The vendor multimedia userspace allocates its buffers through /dev/ion and
 * the Unisoc multimedia drivers use the sprd_ion_*() helpers. Buffers are
 * plain dma-bufs taken from the "system" heap, or from the default CMA heap
 * when one of the former carveout heaps is requested. The kernel helpers work
 * on any dma-buf, whoever exported it.
 */

#define pr_fmt(fmt) "sprd_ion: " fmt

#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/iosys-map.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/sprd_ion.h>
#include <linux/uaccess.h>

#define ION_SYSTEM_HEAP_NAME	"system"
#define ION_UNCACHED_HEAP_NAME	"system-uncached"
#define ION_CONTIG_HEAP_NAME	"default_cma_region"

struct ion_allocation_data {
	__u64 len;
	__u32 heap_id_mask;
	__u32 flags;
	__u32 fd;
	__u32 unused;
};

struct ion_phy_data {
	__u32 fd;
	__u64 len;
	__u64 addr;
};

#define MAX_HEAP_NAME	32

struct ion_heap_data {
	char name[MAX_HEAP_NAME];
	__u32 type;
	__u32 heap_id;
	__u32 reserved0;
	__u32 reserved1;
	__u32 reserved2;
};

struct ion_heap_query {
	__u32 cnt;
	__u32 reserved0;
	__u64 heaps;
	__u32 reserved1;
	__u32 reserved2;
};

#define ION_IOC_MAGIC		'I'
#define ION_IOC_ALLOC		_IOWR(ION_IOC_MAGIC, 0, struct ion_allocation_data)
#define ION_IOC_HEAP_QUERY	_IOWR(ION_IOC_MAGIC, 8, struct ion_heap_query)
#define ION_IOC_PHY		_IOWR(ION_IOC_MAGIC, 9, struct ion_phy_data)
#define ION_IOC_VERSION		_IOWR(ION_IOC_MAGIC, 10, struct ion_allocation_data)

union ion_ioctl_arg {
	struct ion_allocation_data allocation;
	struct ion_heap_query query;
	struct ion_phy_data phy;
};

struct sprd_ion_heap_desc {
	const char *name;
	u32 type;
	u32 id;
};

/* Same heaps, in the same order, as the vendor kernel reports them. */
static const struct sprd_ion_heap_desc sprd_ion_heaps[] = {
	{ "ion_protected_heap", ION_HEAP_TYPE_CARVEOUT, ION_HEAP_ID_ISEMED },
	{ "carveout_vdsp", ION_HEAP_TYPE_CARVEOUT, ION_HEAP_ID_VDSP },
	{ "carveout_fd", ION_HEAP_TYPE_CARVEOUT, ION_HEAP_ID_CAM },
	{ "carveout_fb", ION_HEAP_TYPE_CARVEOUT, ION_HEAP_ID_FB },
	{ "carveout_mm", ION_HEAP_TYPE_CARVEOUT, ION_HEAP_ID_MM },
	{ "system", ION_HEAP_TYPE_SYSTEM, ION_HEAP_ID_SYSTEM },
};

struct sprd_ion_kmap {
	struct list_head list;
	struct dma_buf *dmabuf;
	struct iosys_map map;
	unsigned int count;
};

static struct platform_device *sprd_ion_pdev;
static LIST_HEAD(sprd_ion_kmaps);
static DEFINE_MUTEX(sprd_ion_kmap_lock);

static struct dma_buf *sprd_ion_buf_get(int fd, struct dma_buf *dmabuf)
{
	if (fd < 0 && !dmabuf)
		return ERR_PTR(-EINVAL);

	if (fd >= 0)
		return dma_buf_get(fd);

	get_dma_buf(dmabuf);
	return dmabuf;
}

struct dma_buf *sprd_ion_alloc(size_t len, unsigned int heap_id_mask,
			       unsigned int flags)
{
	const char *heap = ION_SYSTEM_HEAP_NAME;
	struct dma_buf *dmabuf;

	len = PAGE_ALIGN(len);
	if (!len)
		return ERR_PTR(-EINVAL);

	if (heap_id_mask != ~0U && !(heap_id_mask & ION_HEAP_ID_MASK_SYSTEM)) {
		if (!heap_id_mask)
			return ERR_PTR(-ENODEV);
		heap = ION_CONTIG_HEAP_NAME;
	} else if (!(flags & ION_FLAG_CACHED)) {
		/*
		 * The vendor libraries do no cache maintenance on the buffers
		 * they allocate without this flag, e.g. the bitstream buffer
		 * of the video decoders.
		 */
		heap = ION_UNCACHED_HEAP_NAME;
	}

	dmabuf = dma_heap_kernel_alloc(heap, len, O_RDWR | O_CLOEXEC, 0);
	if (IS_ERR(dmabuf))
		pr_warn_ratelimited("alloc %zu from %s (mask 0x%x flags 0x%x) failed: %ld\n",
				    len, heap, heap_id_mask, flags,
				    PTR_ERR(dmabuf));
	else
		pr_debug("alloc %zu from %s (mask 0x%x flags 0x%x) by %s\n",
			 len, heap, heap_id_mask, flags, current->comm);

	return dmabuf;
}
EXPORT_SYMBOL_GPL(sprd_ion_alloc);

int sprd_ion_is_reserved(int fd, struct dma_buf *dmabuf, bool *reserved)
{
	dmabuf = sprd_ion_buf_get(fd, dmabuf);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	/* No carveout heap here: every buffer is ordinary system memory. */
	*reserved = false;
	dma_buf_put(dmabuf);

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_ion_is_reserved);

int sprd_ion_get_buffer(int fd, struct dma_buf *dmabuf, void **buf,
			size_t *size)
{
	dmabuf = sprd_ion_buf_get(fd, dmabuf);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	*buf = dmabuf;
	*size = dmabuf->size;
	dma_buf_put(dmabuf);

	return 0;
}
EXPORT_SYMBOL_GPL(sprd_ion_get_buffer);

/*
 * Physical address of the first segment of a buffer. With @need_contig the
 * buffer must be made of a single segment, otherwise -EPERM is returned as
 * the original interface did for buffers that have to go through an IOMMU.
 */
static int sprd_ion_phys(struct dma_buf *dmabuf, bool need_contig,
			 unsigned long *phys_addr, size_t *size)
{
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	int ret = 0;

	attach = dma_buf_attach(dmabuf, &sprd_ion_pdev->dev);
	if (IS_ERR(attach))
		return PTR_ERR(attach);

	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto detach;
	}

	if (!sgt->sgl || !sg_page(sgt->sgl)) {
		ret = -EINVAL;
	} else if (need_contig && sgt->orig_nents != 1 &&
		   dmabuf->size != PAGE_SIZE) {
		ret = -EPERM;
	} else {
		*phys_addr = sg_phys(sgt->sgl);
		*size = dmabuf->size;
	}

	dma_buf_unmap_attachment_unlocked(attach, sgt, DMA_BIDIRECTIONAL);
detach:
	dma_buf_detach(dmabuf, attach);

	return ret;
}

int sprd_ion_get_phys_addr(int fd, struct dma_buf *dmabuf,
			   unsigned long *phys_addr, size_t *size)
{
	int ret;

	dmabuf = sprd_ion_buf_get(fd, dmabuf);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);

	ret = sprd_ion_phys(dmabuf, true, phys_addr, size);
	dma_buf_put(dmabuf);

	return ret;
}
EXPORT_SYMBOL_GPL(sprd_ion_get_phys_addr);

int sprd_ion_get_phys_addr_by_db(struct dma_buf *dmabuf,
				 unsigned long *phys_addr, size_t *size)
{
	if (!dmabuf)
		return -EINVAL;

	return sprd_ion_phys(dmabuf, true, phys_addr, size);
}
EXPORT_SYMBOL_GPL(sprd_ion_get_phys_addr_by_db);

void *sprd_ion_map_kernel(struct dma_buf *dmabuf, unsigned long offset)
{
	struct sprd_ion_kmap *kmap;
	void *vaddr;
	int ret;

	if (!dmabuf)
		return ERR_PTR(-EINVAL);
	if (offset >= dmabuf->size)
		return ERR_PTR(-EINVAL);

	mutex_lock(&sprd_ion_kmap_lock);
	list_for_each_entry(kmap, &sprd_ion_kmaps, list) {
		if (kmap->dmabuf == dmabuf) {
			kmap->count++;
			goto out;
		}
	}

	kmap = kzalloc(sizeof(*kmap), GFP_KERNEL);
	if (!kmap) {
		ret = -ENOMEM;
		goto err_unlock;
	}

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
	if (ret)
		goto err_free;

	ret = dma_buf_vmap_unlocked(dmabuf, &kmap->map);
	if (ret)
		goto err_end;

	if (kmap->map.is_iomem) {
		ret = -EINVAL;
		goto err_vunmap;
	}

	kmap->dmabuf = dmabuf;
	kmap->count = 1;
	list_add(&kmap->list, &sprd_ion_kmaps);
out:
	vaddr = kmap->map.vaddr + offset;
	mutex_unlock(&sprd_ion_kmap_lock);

	return vaddr;

err_vunmap:
	dma_buf_vunmap_unlocked(dmabuf, &kmap->map);
err_end:
	dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
err_free:
	kfree(kmap);
err_unlock:
	mutex_unlock(&sprd_ion_kmap_lock);

	return ERR_PTR(ret);
}
EXPORT_SYMBOL_GPL(sprd_ion_map_kernel);

int sprd_ion_unmap_kernel(struct dma_buf *dmabuf, unsigned long offset)
{
	struct sprd_ion_kmap *kmap;
	int ret = -ENOENT;

	if (!dmabuf)
		return -EINVAL;

	mutex_lock(&sprd_ion_kmap_lock);
	list_for_each_entry(kmap, &sprd_ion_kmaps, list) {
		if (kmap->dmabuf != dmabuf)
			continue;

		ret = 0;
		if (--kmap->count)
			break;

		dma_buf_vunmap_unlocked(dmabuf, &kmap->map);
		dma_buf_end_cpu_access(dmabuf, DMA_BIDIRECTIONAL);
		list_del(&kmap->list);
		kfree(kmap);
		break;
	}
	mutex_unlock(&sprd_ion_kmap_lock);

	if (ret)
		pr_warn("unmap of a buffer that is not mapped\n");

	return ret;
}
EXPORT_SYMBOL_GPL(sprd_ion_unmap_kernel);

static int sprd_ion_query_heaps(struct ion_heap_query *query)
{
	struct ion_heap_data __user *buffer = u64_to_user_ptr(query->heaps);
	struct ion_heap_data hdata;
	unsigned int cnt;

	if (!buffer) {
		query->cnt = ARRAY_SIZE(sprd_ion_heaps);
		return 0;
	}

	if (!query->cnt)
		return -EINVAL;

	for (cnt = 0; cnt < ARRAY_SIZE(sprd_ion_heaps) && cnt < query->cnt;
	     cnt++) {
		memset(&hdata, 0, sizeof(hdata));
		strscpy(hdata.name, sprd_ion_heaps[cnt].name,
			sizeof(hdata.name));
		hdata.type = sprd_ion_heaps[cnt].type;
		hdata.heap_id = sprd_ion_heaps[cnt].id;

		if (copy_to_user(&buffer[cnt], &hdata, sizeof(hdata)))
			return -EFAULT;
	}

	query->cnt = cnt;

	return 0;
}

static long sprd_ion_ioctl(struct file *filp, unsigned int cmd,
			   unsigned long arg)
{
	union ion_ioctl_arg data;
	long ret = 0;

	if (_IOC_SIZE(cmd) > sizeof(data))
		return -EINVAL;

	if (copy_from_user(&data, (void __user *)arg, _IOC_SIZE(cmd)))
		return -EFAULT;

	if (cmd == ION_IOC_HEAP_QUERY &&
	    (data.query.reserved0 || data.query.reserved1 ||
	     data.query.reserved2))
		return -EINVAL;

	if (!(_IOC_DIR(cmd) & _IOC_WRITE))
		memset(&data, 0, sizeof(data));

	switch (cmd) {
	case ION_IOC_ALLOC:
	{
		struct dma_buf *dmabuf;
		int fd;

		dmabuf = sprd_ion_alloc(data.allocation.len,
					data.allocation.heap_id_mask,
					data.allocation.flags);
		if (IS_ERR(dmabuf))
			return PTR_ERR(dmabuf);

		fd = dma_buf_fd(dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(dmabuf);
			return fd;
		}

		data.allocation.fd = fd;
		break;
	}
	case ION_IOC_PHY:
	{
		struct dma_buf *dmabuf;
		unsigned long phys = 0;
		size_t size = 0;

		dmabuf = dma_buf_get(data.phy.fd);
		if (IS_ERR(dmabuf))
			return -EPERM;

		ret = sprd_ion_phys(dmabuf, false, &phys, &size);
		dma_buf_put(dmabuf);
		if (ret)
			return ret;

		data.phy.addr = phys;
		data.phy.len = size;
		break;
	}
	case ION_IOC_HEAP_QUERY:
		ret = sprd_ion_query_heaps(&data.query);
		break;
	case ION_IOC_VERSION:
		break;
	default:
		return -ENOTTY;
	}

	if (_IOC_DIR(cmd) & _IOC_READ) {
		if (copy_to_user((void __user *)arg, &data, _IOC_SIZE(cmd)))
			return -EFAULT;
	}

	return ret;
}

static const struct file_operations sprd_ion_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= sprd_ion_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl	= sprd_ion_ioctl,
#endif
};

static struct miscdevice sprd_ion_misc = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "ion",
	.fops	= &sprd_ion_fops,
};

static int __init sprd_ion_init(void)
{
	int ret;

	sprd_ion_pdev = platform_device_register_simple("sprd-ion", -1, NULL, 0);
	if (IS_ERR(sprd_ion_pdev))
		return PTR_ERR(sprd_ion_pdev);

	ret = dma_coerce_mask_and_coherent(&sprd_ion_pdev->dev,
					   DMA_BIT_MASK(64));
	if (ret)
		goto err_pdev;

	ret = misc_register(&sprd_ion_misc);
	if (ret)
		goto err_pdev;

	pr_info("legacy interface ready (%zu heaps)\n",
		ARRAY_SIZE(sprd_ion_heaps));

	return 0;

err_pdev:
	platform_device_unregister(sprd_ion_pdev);

	return ret;
}
subsys_initcall(sprd_ion_init);

MODULE_DESCRIPTION("Legacy ION interface on top of dma-buf heaps");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
MODULE_IMPORT_NS("DMA_BUF_HEAP");
