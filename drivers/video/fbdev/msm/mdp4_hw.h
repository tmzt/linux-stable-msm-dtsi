/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MDP4 hardware register definitions for MSM7x30.
 *
 * Register layout matches mainline drivers/gpu/drm/msm/registers/display/mdp4.xml
 * for naming consistency. Subset focuses on what the MDDI command-mode path
 * needs: RGB pipe 1, OVLP0 mixer, DMA_P, and the MDDI parameter window.
 *
 * Register offsets derived from drivers/video/msm/mdp_hw.h in the downstream
 * MSM7x30 kernel:
 *   Copyright (C) 2007 QUALCOMM Incorporated
 *   Copyright (C) 2007 Google Incorporated
 * Canonical names follow mainline mdp4.xml.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */
#ifndef _MSM_MDP4_HW_H_
#define _MSM_MDP4_HW_H_

/* -- top level -------------------------------------------------------- */

#define REG_MDP4_VERSION		0x00000
#define REG_MDP4_OVLP0_KICK		0x00004
#define REG_MDP4_OVLP1_KICK		0x00008
#define REG_MDP4_DMA_P_KICK		0x0000c
#define REG_MDP4_DMA_S_KICK		0x00010
#define REG_MDP4_DMA_E_KICK		0x00014
#define REG_MDP4_DISP_STATUS		0x00018
#define REG_MDP4_DISP_INTF_SEL		0x00038
#define REG_MDP4_INTR_ENABLE		0x00050
#define REG_MDP4_INTR_STATUS		0x00054
#define REG_MDP4_INTR_CLEAR		0x00058
#define REG_MDP4_PORTMAP_MODE		0x00070

/* MDDI param window — used to push the video packet descriptor to MDDI */
#define REG_MDP4_MDDI_PARAM_WR_SEL	0x00090
#define REG_MDP4_MDDI_PARAM		0x00094
#define REG_MDP4_MDDI_DATA_XFR		0x00098

/* DISP_INTF_SEL field values (per cyanogen mdp.c) */
#define MDP4_DISP_INTF_MDDI_PRIMARY	0x00000002

/* -- DMA_P (primary display DMA) ------------------------------------- */

#define REG_MDP4_DMA_P_CONFIG		0x90000
#define REG_MDP4_DMA_P_SIZE		0x90004
#define REG_MDP4_DMA_P_IBUF_ADDR	0x90008
#define REG_MDP4_DMA_P_IBUF_Y_STRIDE	0x9000c
#define REG_MDP4_DMA_P_OUT_XY		0x90010
#define REG_MDP4_DMA_P_OP_MODE		0x90070

/* DMA_P_CONFIG bits */
#define MDP4_DMA_P_CONFIG_SRC_BPP_RGB565	(0 << 25)
#define MDP4_DMA_P_CONFIG_SRC_BPP_RGB888	(1 << 25)
#define MDP4_DMA_P_CONFIG_SRC_BPP_ARGB8888	(3 << 25)
#define MDP4_DMA_P_CONFIG_OUT_SEL_MDDI		(0 << 19)
#define MDP4_DMA_P_CONFIG_OUT_SEL_LCDC		(1 << 19)
#define MDP4_DMA_P_CONFIG_DST_FMT_RGB565	(0 << 26)
#define MDP4_DMA_P_CONFIG_DITHER_EN		BIT(24)

/* -- DMA_S (secondary DMA) ------------------------------------------- */

#define REG_MDP4_DMA_S_CONFIG		0xa0000
#define REG_MDP4_DMA_S_SIZE		0xa0004
#define REG_MDP4_DMA_S_IBUF_ADDR	0xa0008
#define REG_MDP4_DMA_S_IBUF_Y_STRIDE	0xa000c
#define REG_MDP4_DMA_S_OUT_XY		0xa0010
#define REG_MDP4_DMA_S_OP_MODE		0xa0070

/* -- Overlay processor 0 (the mixer feeding DMA_P) ------------------- */

#define REG_MDP4_OVLP0_BASE		0x10000
#define REG_MDP4_OVLP0_CFG		(REG_MDP4_OVLP0_BASE + 0x004)
#define REG_MDP4_OVLP0_SIZE		(REG_MDP4_OVLP0_BASE + 0x008)
#define REG_MDP4_OVLP0_BASE_ADDR	(REG_MDP4_OVLP0_BASE + 0x00c)
#define REG_MDP4_OVLP0_STRIDE		(REG_MDP4_OVLP0_BASE + 0x010)
#define REG_MDP4_OVLP0_OPMODE		(REG_MDP4_OVLP0_BASE + 0x014)
#define REG_MDP4_LAYERMIXER_IN_CFG	0x10100

/* OVLP0_CFG: just enable overlay direct-output to DMA_P (no BLT FIFO) */
#define MDP4_OVLP_CFG_DIRECT_OUT	0x00000001

/* Per-stage block (4 stages: base, fg1, fg2, fg3) */
#define REG_MDP4_OVLP0_STAGE(n)		(REG_MDP4_OVLP0_BASE + 0x100 + (n) * 0x40)
#define REG_MDP4_OVLP0_STAGE_OP(n)	(REG_MDP4_OVLP0_STAGE(n) + 0x00)
#define REG_MDP4_OVLP0_STAGE_FG_ALPHA(n)	(REG_MDP4_OVLP0_STAGE(n) + 0x04)
#define REG_MDP4_OVLP0_STAGE_BG_ALPHA(n)	(REG_MDP4_OVLP0_STAGE(n) + 0x08)
#define REG_MDP4_OVLP0_STAGE_TRANSP_LOW0(n)	(REG_MDP4_OVLP0_STAGE(n) + 0x0c)

/* LAYERMIXER_IN_CFG: 3-bit field per pipe, slot = pipe * 4 (or 3 with shift) */
#define MDP4_LAYERMIXER_IN_CFG_PIPE_STAGE_BASE	0
#define MDP4_LAYERMIXER_IN_CFG_PIPE_STAGE_FG1	1
#define MDP4_LAYERMIXER_IN_CFG_PIPE_STAGE_FG2	2
#define MDP4_LAYERMIXER_IN_CFG_PIPE_STAGE_FG3	3

/* -- RGB pipe 1 (the source we feed from our framebuffer) ----------- */

#define REG_MDP4_RGB1_BASE		0x40000
#define REG_MDP4_RGB1_SRC_SIZE		(REG_MDP4_RGB1_BASE + 0x000)
#define REG_MDP4_RGB1_SRC_XY		(REG_MDP4_RGB1_BASE + 0x004)
#define REG_MDP4_RGB1_DST_SIZE		(REG_MDP4_RGB1_BASE + 0x008)
#define REG_MDP4_RGB1_DST_XY		(REG_MDP4_RGB1_BASE + 0x00c)
#define REG_MDP4_RGB1_SRCP0_BASE	(REG_MDP4_RGB1_BASE + 0x010)
#define REG_MDP4_RGB1_SRC_YSTRIDE	(REG_MDP4_RGB1_BASE + 0x040)
#define REG_MDP4_RGB1_SRC_FORMAT	(REG_MDP4_RGB1_BASE + 0x050)
#define REG_MDP4_RGB1_SRC_UNPACK_PATTERN	(REG_MDP4_RGB1_BASE + 0x054)
#define REG_MDP4_RGB1_OP_MODE		(REG_MDP4_RGB1_BASE + 0x058)

/* SRC_FORMAT bits (per cyanogen mdp4_overlay.c & mdp4.xml) */
#define MDP4_RGB_SRC_FORMAT_RGB565		(0x53 << 0)
#define MDP4_RGB_SRC_FORMAT_RGB888		(0xa7 << 0)
#define MDP4_RGB_SRC_FORMAT_XRGB8888		(0xeb << 0)
#define MDP4_RGB_SRC_FORMAT_ARGB8888		(0xfb << 0)
/* unpack pattern field — bytes per pixel and component order */
#define MDP4_RGB_UNPACK_RGB565			0x00010204
#define MDP4_RGB_UNPACK_XRGB8888		0x03020001

/* helpers — pack X/Y into a 32-bit word (low half = X, high half = Y) */
#define MDP4_REG_XY(x, y)	(((y) & 0xffff) << 16 | ((x) & 0xffff))
#define MDP4_REG_WH(w, h)	MDP4_REG_XY(w, h)

/* -- MDDI video packet descriptor (cyanogen mdp4_overlay_mddi.c) ----- */

#define MDDI_VDO_PACKET_PRIM		0xc3
#define MDDI_VDO_PACKET_DESC_RGB565	0x5565

#endif /* _MSM_MDP4_HW_H_ */
