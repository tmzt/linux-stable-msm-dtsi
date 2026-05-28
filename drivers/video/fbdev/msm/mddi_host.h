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
#define MDDI_PRI_PTR		0x0008
#define MDDI_BPS		0x0010
#define MDDI_SPM		0x0014
#define MDDI_INT		0x0018
#define MDDI_REV_PTR		0x0020
#define MDDI_REV_SIZE		0x0024
#define MDDI_STAT		0x0028
#define MDDI_REV_RATE_DIV	0x002c
#define MDDI_TA1_LEN		0x0034
#define MDDI_TA2_LEN		0x0038
#define MDDI_DRIVE_HI		0x0048
#define MDDI_DRIVE_LO		0x004c
#define MDDI_DISP_WAKE		0x0050
#define MDDI_REV_ENCAP_SZ	0x0054
#define MDDI_PAD_CTL		0x0068
#define MDDI_DRIVER_START_CNT	0x006c
#define MDDI_CORE_VER		0x008c
#define MDDI_PAD_IO_CTL		0x00a0
#define MDDI_PAD_CAL		0x00a4

/* MDDI_CMD values */
#define MDDI_CMD_POWERDOWN		0x0100
#define MDDI_CMD_POWERUP		0x0200
#define MDDI_CMD_HIBERNATE		0x0300
#define MDDI_CMD_RESET			0x0400
#define MDDI_CMD_DISP_IGNORE		0x0501
#define MDDI_CMD_DISP_LISTEN		0x0500
#define MDDI_CMD_LINK_ACTIVE		0x0900
#define MDDI_CMD_PERIODIC_REV_ENCAP	0x0a00

/* MDDI_STAT bits */
#define MDDI_STAT_LINK_ACTIVE		0x0001
#define MDDI_STAT_PRI_LINK_LIST_DONE	0x0020
#define MDDI_STAT_IN_HIBERNATION	0x0010

/* MDDI_INT bits (write-1-to-clear). Note PRI_LINK_LIST_DONE has a DIFFERENT
 * value here than in MDDI_STAT — the completion event is latched in INT and
 * must be cleared before the next PRI_PTR submit is accepted. */
#define MDDI_INT_PRI_LINK_LIST_DONE	0x8000

/* MDDI packet types */
#define MDDI_TYPE_REGISTER_ACCESS	146
#define MDDI_TYPE_VIDEO_STREAM		16
#define MDDI_RW_WRITE			(0 << 14)

/* RGB565 video stream descriptor + attributes (from downstream MDP VDO) */
#define MDDI_VDO_FMT_RGB565		0x5565
#define MDDI_VDO_ATTR_PRIM		0x00c3

/*
 * Link-list entry carrying a VIDEO_STREAM packet header. Pixel data
 * lives in a separate DMA buffer referenced by @data; the host appends
 * it after this header. CRC fields are computed by the host (leave 0).
 */
struct mddi_vstream_llentry {
	u16	flags;
	u16	header_count;
	u16	data_count;
	u32	data;			/* DMA addr of pixel data */
	u32	next;
	u16	reserved;
	/* video-stream packet header */
	u16	length;
	u16	type;
	u16	client_id;
	u16	video_data_format_descriptor;
	u16	pixel_data_attributes;
	u16	x_left_edge;
	u16	y_top_edge;
	u16	x_right_edge;
	u16	y_bottom_edge;
	u16	x_start;
	u16	y_start;
	u16	pixel_count;
	u16	parameter_crc;
} __packed;

/*
 * Host DMA "link list" entry followed by a register-access packet
 * (downstream mddi_hw.h struct mddi_llentry / mddi_register_access).
 * The host reads this from memory when PRI_PTR is written. Layout is
 * fixed by hardware — keep it packed and in this exact order.
 */
struct mddi_llentry {
	u16	flags;
	u16	header_count;
	u16	data_count;
	u32	data;			/* DMA addr of data field */
	u32	next;			/* DMA addr of next llentry, 0 = end */
	u16	reserved;
	/* register-access packet */
	u16	length;
	u16	type;
	u16	client_id;
	u16	read_write_info;
	u32	register_address;
	u16	crc16;
	u32	reg_data;
	u16	crc_data;
} __packed;

/* Tunable parameters (from cyanogen) */
#define MDDI_HOST_BYTES_PER_SUBFRAME	0x3C00
#define MDDI_HOST_TA2_LEN		0x000c	/* TYPE_I */
#define MDDI_HOST_REV_RATE_DIV		0x0010	/* MSM7x30 */
#define MDDI_MAX_REV_PKT_SIZE		0x60
#define MDDI_REV_BUFFER_SIZE		(MDDI_MAX_REV_PKT_SIZE * 4)

static inline u32 mddi_read(struct mddi_host *h, u32 reg)
{
	return readl(h->base + reg);
}

static inline void mddi_write(struct mddi_host *h, u32 reg, u32 val)
{
	writel(val, h->base + reg);
}

#endif /* _MSM_MDDI_HOST_H_ */
