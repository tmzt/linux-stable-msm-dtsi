# SPDX-License-Identifier: GPL-2.0-only

obj-$(CONFIG_DRM_ARCPGU)		+= arcpgu.o
obj-$(CONFIG_DRM_BOCHS)			+= bochs.o
obj-$(CONFIG_DRM_CIRRUS_QEMU)		+= cirrus.o
obj-$(CONFIG_DRM_GM12U320)		+= gm12u320.o
msm7x30_mddi-y				:= msm7x30_mddi_hw.o msm7x30_mddi_update.o
msm7x30_mddi-$(CONFIG_DRM_MSM7X30_MDDI)	+= msm7x30_mddi_drv.o
# Early-only platform driver, no DRM. Built when MSM7X30_MDDI_EARLY=y
# AND DRM_MSM7X30_MDDI=n (msm7x30_mddi_drv.c registers its own driver
# bound to the same DT compatible when DRM is enabled, so they're
# mutually exclusive).
ifeq ($(CONFIG_DRM_MSM7X30_MDDI),)
msm7x30_mddi-$(CONFIG_MSM7X30_MDDI_EARLY) += msm7x30_mddi_core.o
obj-$(CONFIG_MSM7X30_MDDI_EARLY)	+= msm7x30_mddi.o
else
obj-$(CONFIG_DRM_MSM7X30_MDDI)		+= msm7x30_mddi.o
endif
obj-$(CONFIG_DRM_OFDRM)			+= ofdrm.o
obj-$(CONFIG_DRM_PANEL_MIPI_DBI)	+= panel-mipi-dbi.o
obj-$(CONFIG_DRM_SIMPLEDRM)		+= simpledrm.o
obj-$(CONFIG_TINYDRM_HX8357D)		+= hx8357d.o
obj-$(CONFIG_TINYDRM_ILI9163)		+= ili9163.o
obj-$(CONFIG_TINYDRM_ILI9225)		+= ili9225.o
obj-$(CONFIG_TINYDRM_ILI9341)		+= ili9341.o
obj-$(CONFIG_TINYDRM_ILI9486)		+= ili9486.o
obj-$(CONFIG_TINYDRM_MI0283QT)		+= mi0283qt.o
obj-$(CONFIG_TINYDRM_REPAPER)		+= repaper.o
obj-$(CONFIG_TINYDRM_ST7586)		+= st7586.o
obj-$(CONFIG_TINYDRM_ST7735R)		+= st7735r.o
