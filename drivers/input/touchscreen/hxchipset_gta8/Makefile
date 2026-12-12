# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -D__HIMAX_HX83102_MOD__ -DCONFIG_TOUCHSCREEN_HIMAX_INCELL=1 -DCONFIG_TOUCHSCREEN_HIMAX_IC_HX83102=1 -Wno-error -Wno-missing-prototypes
obj-$(CONFIG_TOUCHSCREEN_HIMAX_HX83102_GTA8) += himax_gta8.o
himax_gta8-y := himax_common.o himax_platform.o himax_ic_incell_core.o himax_ic_HX83102.o
