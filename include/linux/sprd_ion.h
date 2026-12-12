/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Legacy ION interface used by the Unisoc multimedia drivers and the vendor
 * userspace, provided on top of dma-buf heaps.
 */
#ifndef _SPRD_ION_H
#define _SPRD_ION_H

#include <linux/dma-buf.h>
#include <linux/scatterlist.h>
#include <linux/types.h>

enum ion_heap_type {
	ION_HEAP_TYPE_SYSTEM,
	ION_HEAP_TYPE_SYSTEM_CONTIG,
	ION_HEAP_TYPE_CARVEOUT,
	ION_HEAP_TYPE_CHUNK,
	ION_HEAP_TYPE_DMA,
	ION_HEAP_TYPE_CUSTOM,
};

enum sprd_ion_heap_ids {
	ION_HEAP_ID_SYSTEM = 0,
	ION_HEAP_ID_MM,
	ION_HEAP_ID_OVERLAY,
	ION_HEAP_ID_FB,
	ION_HEAP_ID_CAM,
	ION_HEAP_ID_VDSP,
	ION_HEAP_ID_ISEMED,
};

#define ION_HEAP_ID_MASK_SYSTEM		(1 << ION_HEAP_ID_SYSTEM)
#define ION_HEAP_ID_MASK_MM		(1 << ION_HEAP_ID_MM)
#define ION_HEAP_ID_MASK_OVERLAY	(1 << ION_HEAP_ID_OVERLAY)
#define ION_HEAP_ID_MASK_FB		(1 << ION_HEAP_ID_FB)
#define ION_HEAP_ID_MASK_CAM		(1 << ION_HEAP_ID_CAM)
#define ION_HEAP_ID_MASK_VDSP		(1 << ION_HEAP_ID_VDSP)
#define ION_HEAP_ID_MASK_ISEMED		(1 << ION_HEAP_ID_ISEMED)

#define ION_FLAG_CACHED		1
#define ION_FLAG_NO_CLEAR	(1 << 16)
#define ION_FLAG_SECURE		(1 << 31)

/*
 * The opaque buffer handle returned through @buf is the dma_buf itself; no
 * reference is taken on it, as with the original interface.
 */
int sprd_ion_is_reserved(int fd, struct dma_buf *dmabuf, bool *reserved);
int sprd_ion_get_buffer(int fd, struct dma_buf *dmabuf, void **buf,
			size_t *size);
int sprd_ion_get_phys_addr(int fd, struct dma_buf *dmabuf,
			   unsigned long *phys_addr, size_t *size);
int sprd_ion_get_phys_addr_by_db(struct dma_buf *dmabuf,
				 unsigned long *phys_addr, size_t *size);
void *sprd_ion_map_kernel(struct dma_buf *dmabuf, unsigned long offset);
int sprd_ion_unmap_kernel(struct dma_buf *dmabuf, unsigned long offset);

struct dma_buf *sprd_ion_alloc(size_t len, unsigned int heap_id_mask,
			       unsigned int flags);

#endif /* _SPRD_ION_H */
