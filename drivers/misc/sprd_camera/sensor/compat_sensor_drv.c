/*
 * Copyright (C) 2012 Spreadtrum Communications Inc.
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
#include "sprd_sensor.h"
#include "compat_sensor_drv.h"

struct compat_sensor_reg_tab_tag {
	compat_caddr_t sensor_reg_tab_ptr;
	uint32_t reg_count;
	uint32_t reg_bits;
	uint32_t burst_mode;
};

struct compat_sensor_i2c_tag {
	compat_caddr_t i2c_data;
	uint16_t i2c_count;
	uint16_t slave_addr;
	uint16_t read_len;
};

struct compat_sensor_otp_data_info_tag {
	uint32_t size;
	compat_caddr_t data_ptr;
};

struct compat_sensor_otp_param_tag {
	uint32_t type;
	uint32_t start_addr;
	uint32_t len;
	compat_caddr_t buff;
	struct compat_sensor_otp_data_info_tag golden;
	struct compat_sensor_otp_data_info_tag awb;
	struct compat_sensor_otp_data_info_tag lsc;
};

struct compat_sensor_muti_aec_i2c_tag {
	compat_caddr_t sensor_id;
	uint16_t id_size;
	compat_caddr_t i2c_slave_addr;
	uint16_t i2c_slave_len;
	compat_caddr_t addr_bits_type;
	uint16_t addr_bits_type_len;
	compat_caddr_t data_bits_type;
	uint16_t data_bits_type_len;
	compat_caddr_t master_i2c_tab;
	uint16_t msize;
	compat_caddr_t slave_i2c_tab;
	uint16_t ssize;
	compat_caddr_t slave_i2c_tab_2;
	uint16_t ssize_2;
};

#define COMPAT_SENSOR_IO_I2C_WRITE_REGS \
	_IOW(SENSOR_IOC_MAGIC,  14, struct compat_sensor_reg_tab_tag)
#define COMPAT_SENSOR_IO_GRC_I2C_WRITE \
	_IOW(SENSOR_IOC_MAGIC,  19, struct compat_sensor_i2c_tag)
#define COMPAT_SENSOR_IO_GRC_I2C_READ \
	_IOWR(SENSOR_IOC_MAGIC, 20, struct compat_sensor_i2c_tag)
#define COMPAT_SENSOR_IO_MUTI_I2C_WRITE \
	_IOW(SENSOR_IOC_MAGIC,  23, struct compat_sensor_muti_aec_i2c_tag)
#define COMPAT_SENSOR_IO_READ_OTPDATA \
	_IOWR(SENSOR_IOC_MAGIC, 254, struct compat_sensor_otp_param_tag)

/*
 * compat_alloc_user_space() no longer exists: the 32-bit layouts are
 * converted into kernel copies of the native structures (which still carry
 * user pointers) and handed to the core through sprd_sensor_k_ioctl_karg().
 */
long compat_sensor_k_ioctl(struct file *filp,
			unsigned int cmd, unsigned long arg)
{
	void __user *uarg = compat_ptr(arg);

	if (!filp->f_op || !filp->f_op->unlocked_ioctl)
		return -ENOTTY;

	switch (cmd) {
	case COMPAT_SENSOR_IO_I2C_WRITE_REGS:
	{
		struct compat_sensor_reg_tab_tag d32;
		struct sensor_reg_tab_tag d = { 0 };

		if (copy_from_user(&d32, uarg, sizeof(d32)))
			return -EFAULT;
		d.sensor_reg_tab_ptr = compat_ptr(d32.sensor_reg_tab_ptr);
		d.reg_count = d32.reg_count;
		d.reg_bits = d32.reg_bits;
		d.burst_mode = d32.burst_mode;
		return sprd_sensor_k_ioctl_karg(filp, SENSOR_IO_I2C_WRITE_REGS, &d);
	}

	case COMPAT_SENSOR_IO_GRC_I2C_WRITE:
	case COMPAT_SENSOR_IO_GRC_I2C_READ:
	{
		struct compat_sensor_i2c_tag d32;
		struct sensor_i2c_tag d = { 0 };

		if (copy_from_user(&d32, uarg, sizeof(d32)))
			return -EFAULT;
		d.i2c_data = compat_ptr(d32.i2c_data);
		d.i2c_count = d32.i2c_count;
		d.slave_addr = d32.slave_addr;
		d.read_len = d32.read_len;
		return sprd_sensor_k_ioctl_karg(filp,
				cmd == COMPAT_SENSOR_IO_GRC_I2C_WRITE ?
				SENSOR_IO_GRC_I2C_WRITE : SENSOR_IO_GRC_I2C_READ,
				&d);
	}

	case COMPAT_SENSOR_IO_MUTI_I2C_WRITE:
	{
		struct compat_sensor_muti_aec_i2c_tag d32;
		struct sensor_muti_aec_i2c_tag d = { 0 };

		if (copy_from_user(&d32, uarg, sizeof(d32)))
			return -EFAULT;
		d.sensor_id = compat_ptr(d32.sensor_id);
		d.id_size = d32.id_size;
		d.i2c_slave_addr = compat_ptr(d32.i2c_slave_addr);
		d.i2c_slave_len = d32.i2c_slave_len;
		d.addr_bits_type = compat_ptr(d32.addr_bits_type);
		d.addr_bits_type_len = d32.addr_bits_type_len;
		d.data_bits_type = compat_ptr(d32.data_bits_type);
		d.data_bits_type_len = d32.data_bits_type_len;
		d.master_i2c_tab = compat_ptr(d32.master_i2c_tab);
		d.msize = d32.msize;
		d.slave_i2c_tab = compat_ptr(d32.slave_i2c_tab);
		d.ssize = d32.ssize;
		d.slave_i2c_tab_2 = compat_ptr(d32.slave_i2c_tab_2);
		d.ssize_2 = d32.ssize_2;
		return sprd_sensor_k_ioctl_karg(filp, SENSOR_IO_MUTI_I2C_WRITE, &d);
	}

	case COMPAT_SENSOR_IO_READ_OTPDATA:
		/* not handled by the native ioctl either */
		return 0;

	default:
		return filp->f_op->unlocked_ioctl(filp, cmd,
				(unsigned long)uarg);
	}
}
