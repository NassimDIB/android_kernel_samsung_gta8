// SPDX-License-Identifier: GPL-2.0
/*
 * File:shub_systimer.c
 *
 * The two always-on counters the sensor hub stamps its events with, taken
 * from the vendor drivers/soc/sprd/sprd_systimer.c and reduced to what the
 * sensor hub driver uses: the counters are only read, and the scale factors
 * which turn a counter difference into nanoseconds are handed to the hub
 * together with a snapshot of both counters and of the boot time.
 *
 * Copyright (C) 2018 Spreadtrum Communications Inc.
 */

#include <linux/clocksource.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/time64.h>

#include "shub_core.h"

#define SYSTIMER_CNT_SHDW	0xc

#define SYSFRT_CNT_SHDW		0x4
#define SYSFRT_CNT_SHDW_EXT	0xc

/* the system timer counts milliseconds, the free running timer the 32k clock */
#define SYSTIMER_HZ		1000
#define SYSFRT_HZ		32768

static struct cnter_to_boottime cnter_to_boottime;

static void __iomem *sprd_systimer_addr_base;
static void __iomem *sprd_sysfrt_addr_base;

void get_convert_para(struct cnter_to_boottime *convert_para)
{
	memcpy(convert_para, &cnter_to_boottime, sizeof(*convert_para));
}

u64 sprd_systimer_read(void)
{
	if (!sprd_systimer_addr_base)
		return 0;

	return readl_relaxed(sprd_systimer_addr_base + SYSTIMER_CNT_SHDW);
}

u64 sprd_sysfrt_read(void)
{
	u32 val_lo, val_hi;

	if (!sprd_sysfrt_addr_base)
		return 0;

	val_lo = readl_relaxed(sprd_sysfrt_addr_base + SYSFRT_CNT_SHDW);
	val_hi = readl_relaxed(sprd_sysfrt_addr_base + SYSFRT_CNT_SHDW_EXT);

	return (((u64)val_hi) << 32 | val_lo);
}

static void __iomem *shub_systimer_map(const char *compatible)
{
	struct device_node *np;
	void __iomem *base;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np)
		return NULL;

	base = of_iomap(np, 0);
	of_node_put(np);

	return base;
}

/**
 * shub_systimer_init() - map the counters and compute the scale factors
 * @dev: device to log for
 *
 * Return: 0 if at least one counter is there, -ENODEV otherwise. Without
 * the counters the hub is still usable, but it cannot relate its event
 * time stamps to the boot time of this side.
 */
int shub_systimer_init(struct device *dev)
{
	u64 t0, f0, t1, f1;

	if (sprd_systimer_addr_base || sprd_sysfrt_addr_base)
		return 0;

	sprd_systimer_addr_base = shub_systimer_map("sprd,syst-timer");
	if (sprd_systimer_addr_base)
		clocks_calc_mult_shift(&cnter_to_boottime.systimer_mult,
				       &cnter_to_boottime.systimer_shift,
				       SYSTIMER_HZ, NSEC_PER_SEC, 10);

	sprd_sysfrt_addr_base = shub_systimer_map("sprd,sysfrt-timer");
	if (sprd_sysfrt_addr_base)
		clocks_calc_mult_shift(&cnter_to_boottime.sysfrt_mult,
				       &cnter_to_boottime.sysfrt_shift,
				       SYSFRT_HZ, NSEC_PER_SEC, 10);

	if (!sprd_systimer_addr_base && !sprd_sysfrt_addr_base) {
		dev_warn(dev, "no system timer described, hub time stamps will not be synchronized\n");
		return -ENODEV;
	}

	/* A counter which stands still would freeze every event time stamp */
	t0 = sprd_systimer_read();
	f0 = sprd_sysfrt_read();
	msleep(20);
	t1 = sprd_systimer_read();
	f1 = sprd_sysfrt_read();

	dev_info(dev,
		 "systimer %s (%llu ticks in 20 ms, mult %u shift %u), sysfrt %s (%llu ticks in 20 ms, mult %u shift %u)\n",
		 !sprd_systimer_addr_base ? "absent" : t1 != t0 ? "running" : "STOPPED",
		 t1 - t0, cnter_to_boottime.systimer_mult,
		 cnter_to_boottime.systimer_shift,
		 !sprd_sysfrt_addr_base ? "absent" : f1 != f0 ? "running" : "STOPPED",
		 f1 - f0, cnter_to_boottime.sysfrt_mult,
		 cnter_to_boottime.sysfrt_shift);

	return 0;
}
