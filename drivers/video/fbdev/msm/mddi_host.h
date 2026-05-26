/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MSM7x30 MDDI host driver — register definitions and host API.
 *
 * Register offsets and CMD/STAT bit values derived from
 * drivers/video/msm/mddi_hw.h in the downstream MSM7x30 kernel:
 *   Copyright (C) 2007 QUALCOMM Incorporated
 * Subset covers what the bring-up path actually touches (CMD, STAT,
 * link-state polling).
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */
#ifndef _MSM_MDDI_HOST_H_
#define _MSM_MDDI_HOST_H_

#include <linux/io.h>

struct device;

struct mddi_host {
	struct device		*dev;
	void __iomem		*base;
};

/* mddi_host.c API */
struct mddi_host *mddi_host_from_dev(struct device *dev);

/* Register offsets (from cyanogen mddi_hw.h) */
#define MDDI_CMD		0x0000
#define MDDI_VERSION		0x0004
#define MDDI_STAT		0x0028
#define MDDI_PAD_CTL		0x0068

/* MDDI_CMD values */
#define MDDI_CMD_POWERUP	0x0200
#define MDDI_CMD_HIBERNATE	0x0300
#define MDDI_CMD_LINK_ACTIVE	0x0900

/* MDDI_STAT bits */
#define MDDI_STAT_LINK_ACTIVE	0x0001
#define MDDI_STAT_IN_HIBERNATION 0x0010

static inline u32 mddi_read(struct mddi_host *h, u32 reg)
{
	return readl(h->base + reg);
}

static inline void mddi_write(struct mddi_host *h, u32 reg, u32 val)
{
	writel(val, h->base + reg);
}

#endif /* _MSM_MDDI_HOST_H_ */
