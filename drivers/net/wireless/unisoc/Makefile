sc23xx_wlan-y			+= cmd.o hw_param.o main.o reorder.o txrx.o vif.o
ifneq ($(CONFIG_SC23XX_SDIO),m)
obj-$(CONFIG_SC23XX_CORE)	+= sc23xx_wlan.o
endif
sc23xx_wlan_sipc-y		+= sipc.o
obj-$(CONFIG_SC23XX_SIPC)	+= sc23xx_wlan_sipc.o
# When modular, Android's Wi-Fi HAL on this board loads and tracks a single
# module called sprdwl_ng: build core and SDIO transport into one object.
ifeq ($(CONFIG_SC23XX_SDIO),m)
sprdwl_ng-y			+= cmd.o hw_param.o main.o reorder.o txrx.o vif.o sdio.o
obj-m				+= sprdwl_ng.o
else
sc23xx_wlan_sdio-y		+= sdio.o
obj-$(CONFIG_SC23XX_SDIO)	+= sc23xx_wlan_sdio.o
endif

# the SDIO transport rides the BSP sprdwcn bus (sdiohal); its public
# headers live in that module's private include directory
CFLAGS_sdio.o			+= -I$(srctree)/drivers/net/wireless/sprdwcn/include
