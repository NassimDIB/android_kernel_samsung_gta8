/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Unisoc multimedia IOMMU interface used by the camera drivers.
 */
#ifndef _SPRD_IOMMU_H
#define _SPRD_IOMMU_H

#include <linux/device.h>
#include <linux/scatterlist.h>
#include <linux/types.h>

enum sprd_iommu_chtype {
	SPRD_IOMMU_PF_CH_READ = 0x100,
	SPRD_IOMMU_PF_CH_WRITE,
	SPRD_IOMMU_FM_CH_RW,
	SPRD_IOMMU_EX_CH_READ,
	SPRD_IOMMU_EX_CH_WRITE,
	SPRD_IOMMU_CH_TYPE_INVALID,
};

/*
 * @buf is the handle returned by sprd_ion_get_buffer(), that is the dma_buf.
 * @table and @sg_offset are unused.
 */
struct sprd_iommu_map_data {
	struct sg_table *table;
	void *buf;
	size_t iova_size;
	enum sprd_iommu_chtype ch_type;
	unsigned int sg_offset;
	unsigned long iova_addr;
};

struct sprd_iommu_unmap_data {
	unsigned long iova_addr;
	size_t iova_size;
	enum sprd_iommu_chtype ch_type;
	struct sg_table *table;
	void *buf;
	u32 channel_id;
};

struct dma_buf;

#if IS_ENABLED(CONFIG_SPRD_CAMERA_IOMMU)
int sprd_iommu_attach_device(struct device *dev);
int sprd_iommu_map(struct device *dev, struct sprd_iommu_map_data *data);
int sprd_iommu_map_single_page(struct device *dev,
			       struct sprd_iommu_map_data *data);
int sprd_iommu_unmap(struct device *dev, struct sprd_iommu_unmap_data *data);
int sprd_iommu_restore(struct device *dev);
int sprd_iommu_hw_off(struct device *dev);
int sprd_cam_iommu_buf_get(struct dma_buf *dmabuf);
void sprd_cam_iommu_buf_put(struct dma_buf *dmabuf);
int sprd_iommu_set_cam_bypass(bool vaor_bp_en);
#else
static inline int sprd_iommu_attach_device(struct device *dev)
{
	return -ENODEV;
}

static inline int sprd_iommu_map(struct device *dev,
				 struct sprd_iommu_map_data *data)
{
	return -ENODEV;
}

static inline int sprd_iommu_map_single_page(struct device *dev,
					     struct sprd_iommu_map_data *data)
{
	return -ENODEV;
}

static inline int sprd_iommu_unmap(struct device *dev,
				   struct sprd_iommu_unmap_data *data)
{
	return -ENODEV;
}

static inline int sprd_iommu_restore(struct device *dev)
{
	return -ENODEV;
}

static inline int sprd_iommu_hw_off(struct device *dev)
{
	return -ENODEV;
}

static inline int sprd_cam_iommu_buf_get(struct dma_buf *dmabuf)
{
	return -ENODEV;
}

static inline void sprd_cam_iommu_buf_put(struct dma_buf *dmabuf)
{
}

static inline int sprd_iommu_set_cam_bypass(bool vaor_bp_en)
{
	return -ENODEV;
}
#endif

#endif /* _SPRD_IOMMU_H */
