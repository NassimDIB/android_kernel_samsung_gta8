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

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/uaccess.h>

#include <sprd_mm.h>
#include <isp_hw.h>
#include "sprd_img.h"

#include "compat_cam_drv.h"

#ifdef pr_fmt
#undef pr_fmt
#endif
#define pr_fmt(fmt) "compat_cam_drv: %d %d %s : "\
	fmt, current->pid, __LINE__, __func__

/*
 * Only SPRD_ISP_IO_CFG_PARAM differs between the 32-bit and 64-bit layouts
 * (it carries a user pointer). Its handler reads the 32-bit layout itself
 * when called from a compat task, see cam_isp_io_param_get().
 */
int cam_isp_io_param_get(struct isp_io_param *param, unsigned long arg)
{
	struct compat_isp_io_param param32;

	if (!in_compat_syscall()) {
		if (copy_from_user(param, (void __user *)arg, sizeof(*param)))
			return -EFAULT;
		return 0;
	}

	if (copy_from_user(&param32, compat_ptr(arg), sizeof(param32)))
		return -EFAULT;

	param->scene_id = param32.scene_id;
	param->sub_block = param32.sub_block;
	param->property = param32.property;
	param->property_param = compat_ptr(param32.property_param);

	return 0;
}

long compat_sprd_img_ioctl(struct file *file,
	unsigned int cmd, unsigned long param)
{
	long ret = 0L;
	void __user *data32 = compat_ptr(param);

	if (!file->f_op || !file->f_op->unlocked_ioctl)
		return -ENOTTY;

	pr_debug("cmd [0x%x][%d]\n", cmd, _IOC_NR(cmd));

	switch (cmd) {
	case COMPAT_SPRD_ISP_IO_CFG_PARAM:
		ret = file->f_op->unlocked_ioctl(file, SPRD_ISP_IO_CFG_PARAM,
						 (unsigned long)data32);
		break;
	default:
		ret = file->f_op->unlocked_ioctl(file, cmd, (unsigned long)data32);
		break;
	}

	return ret;
}
