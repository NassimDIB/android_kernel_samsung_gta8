# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(src)/interface -I$(src)/common -I$(src)/sensor -I$(src)/sensor/csi2
ccflags-y += -Wno-error

obj-$(CONFIG_SPRD_ION_COMPAT) += ion/sprd_ion.o
obj-$(CONFIG_SPRD_CAMERA_IOMMU) += iommu/sprd_cam_iommu.o
obj-$(CONFIG_SPRD_CAM_PW_DOMAIN_R7P0) += pd/camsys_pw_domain.o
obj-$(CONFIG_SPRD_JPG) += jpg/sprd_jpg.o
obj-$(CONFIG_SPRD_VSP) += vsp/sprd_vsp.o

sprd_cpp-y := cpp/cpp_core.o cpp/cpp_drv.o cpp/cpp_hw.o cpp/cpp_int.o \
	      cpp/cpp_k_scale.o cpp/cpp_k_rot.o
obj-$(CONFIG_SPRD_CPP) += sprd_cpp.o

sprd_sensor-y := sensor/sprd_sensor_core.o sensor/sprd_sensor_drv.o \
		 sensor/csi2/csi_api.o sensor/csi2/csi_driver.o
sprd_sensor-$(CONFIG_COMPAT) += sensor/compat_sensor_drv.o
obj-$(CONFIG_SPRD_CAMERA_SENSOR) += sprd_sensor.o

CAM_CORE := $(src)/core
ccflags-$(CONFIG_SPRD_CAMERA_ISP) += -I$(src)/core/inc -I$(src)/core/adpt/inc \
	-I$(src)/core/test -I$(src)/core/alg_calc -I$(src)/flash -DPROJ_SHARKL5PRO
sprd_camera-y := $(patsubst $(src)/%.c,%.o,$(wildcard $(CAM_CORE)/src/*.c) \
	$(wildcard $(CAM_CORE)/adpt/*.c) $(wildcard $(CAM_CORE)/adpt/block/*.c) \
	$(wildcard $(CAM_CORE)/alg_calc/*.c) $(wildcard $(CAM_CORE)/test/*.c))
sprd_camera-$(CONFIG_COMPAT) += $(patsubst $(src)/%.c,%.o,$(wildcard $(CAM_CORE)/compat/*.c))
obj-$(CONFIG_SPRD_CAMERA_ISP) += flash/flash_drv.o sprd_camera.o
