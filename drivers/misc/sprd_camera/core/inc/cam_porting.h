/*
 * Copyright (C) 2020-2021 UNISOC Communications Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

#ifndef _CAM_PORT_H_
#define _CAM_PORT_H_

#include <linux/version.h>

#include <linux/dma-buf.h>
#include <linux/fs.h>
#include <linux/of.h>
#include <linux/ktime.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/timer.h>
#include <linux/vmalloc.h>
#include <linux/sprd_ion.h>
#include <linux/time64.h>
#include <video/sprd_mmsys_pw_domain.h>

/* Layout of the time values shared with the camera HAL. */
struct timespec {
	long tv_sec;
	long tv_nsec;
};

struct timeval {
	long tv_sec;
	long tv_usec;
};

static inline void ktime_get_ts(struct timespec *ts)
{
	struct timespec64 ts64;

	ktime_get_ts64(&ts64);
	ts->tv_sec = ts64.tv_sec;
	ts->tv_nsec = ts64.tv_nsec;
}

static inline struct timeval ktime_to_timeval(ktime_t kt)
{
	struct timespec64 ts64 = ktime_to_timespec64(kt);
	struct timeval tv = {
		.tv_sec = ts64.tv_sec,
		.tv_usec = ts64.tv_nsec / NSEC_PER_USEC,
	};

	return tv;
}

struct dma_buf * cam_ion_alloc(size_t len, unsigned int heap_id_mask,
					unsigned int flags);
void cam_ion_free(struct dma_buf *dmabuf);

struct file *cam_filp_open(const char *, int, umode_t);
int cam_filp_close(struct file *, fl_owner_t id);
ssize_t cam_kernel_read(struct file *, void *, size_t, loff_t *);
ssize_t cam_kernel_write(struct file *, void *, size_t, loff_t *);

void cam_kproperty_get(const char *key, char *value,
	const char *default_value);

int cam_syscon_get_args_by_name(struct device_node *np,
				const char *name,
				int arg_count,
				unsigned int *out_args);
struct regmap *cam_syscon_regmap_lookup_by_name(
					struct device_node *np,
					const char *name);
struct timespec cam_timespec_sub(struct timespec lhs,
					struct timespec rhs);


#endif
