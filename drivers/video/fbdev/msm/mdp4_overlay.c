// SPDX-License-Identifier: GPL-2.0
/*
 * MDP4 overlay-pipe register programming for MSM7x30.
 *
 * One-pipe one-mixer one-output specialization: feeds RGB pipe 1 into
 * overlay processor 0 (mixer 0) base stage, then into DMA_P, which is
 * routed to MDDI.
 *
 * Ported from drivers/video/msm/mdp4_overlay.c in the downstream
 * MSM7x30 kernel:
 *   Copyright (c) 2008-2009, Code Aurora Forum. All rights reserved.
 *   - mdp4_overlay_rgb_setup()      line 317
 *   - mdp4_overlayproc_cfg()        line 844
 *   - mdp4_mixer_stage_up()         line 893
 *   - mdp4_overlay_dmap_xy()        line 195
 *   - mdp4_overlay_dmap_cfg()       line 165
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include "mdp4.h"
#include "mdp4_hw.h"

/*
 * Layer-mixer slot layout (LAYERMIXER_IN_CFG):
 *   bits  0..3  VG1   stage
 *   bits  4..7  VG2   stage
 *   bits  8..11 RGB1  stage  <-- ours
 *   bits 12..15 RGB2  stage
 *   bits 16..19 RGB3  stage (mdp4 v2+)
 * Stage values: 0 unused, 1 base, 2 stage0, 3 stage1, 4 stage2.
 */
#define LAYERMIXER_RGB1_SHIFT		8
#define LAYERMIXER_SLOT_MASK		0xf
#define LAYERMIXER_STAGE_BASE		1

void mdp4_overlay_rgb_setup(struct msm_mdp4 *mdp)
{
	struct mdp4_pipe *p = &mdp->pipe;
	u32 src_size, src_xy, dst_size, dst_xy;
	u32 format, unpack;

	src_size = MDP4_REG_WH(p->src_w, p->src_h);
	src_xy   = MDP4_REG_XY(p->src_x, p->src_y);
	dst_size = MDP4_REG_WH(p->dst_w, p->dst_h);
	dst_xy   = MDP4_REG_XY(p->dst_x, p->dst_y);

	if (p->bpp == 2) {
		format = MDP4_RGB_SRC_FORMAT_RGB565;
		unpack = MDP4_RGB_UNPACK_RGB565;
	} else {
		format = MDP4_RGB_SRC_FORMAT_XRGB8888;
		unpack = MDP4_RGB_UNPACK_XRGB8888;
	}

	mdp4_write(mdp, REG_MDP4_RGB1_SRC_SIZE,           src_size);
	mdp4_write(mdp, REG_MDP4_RGB1_SRC_XY,             src_xy);
	mdp4_write(mdp, REG_MDP4_RGB1_DST_SIZE,           dst_size);
	mdp4_write(mdp, REG_MDP4_RGB1_DST_XY,             dst_xy);
	mdp4_write(mdp, REG_MDP4_RGB1_SRCP0_BASE,         p->fb_phys);
	mdp4_write(mdp, REG_MDP4_RGB1_SRC_YSTRIDE,        p->stride);
	mdp4_write(mdp, REG_MDP4_RGB1_SRC_FORMAT,         format);
	mdp4_write(mdp, REG_MDP4_RGB1_SRC_UNPACK_PATTERN, unpack);
	mdp4_write(mdp, REG_MDP4_RGB1_OP_MODE,            0);
}

void mdp4_overlayproc_cfg(struct msm_mdp4 *mdp)
{
	struct mdp4_pipe *p = &mdp->pipe;

	mdp4_write(mdp, REG_MDP4_OVLP0_CFG,       MDP4_OVLP_CFG_DIRECT_OUT);
	mdp4_write(mdp, REG_MDP4_OVLP0_SIZE,      MDP4_REG_WH(p->src_w, p->src_h));
	mdp4_write(mdp, REG_MDP4_OVLP0_BASE_ADDR, p->fb_phys);
	mdp4_write(mdp, REG_MDP4_OVLP0_STRIDE,    p->stride);
}

void mdp4_mixer_stage_up(struct msm_mdp4 *mdp)
{
	u32 reg = mdp4_read(mdp, REG_MDP4_LAYERMIXER_IN_CFG);

	reg &= ~(LAYERMIXER_SLOT_MASK << LAYERMIXER_RGB1_SHIFT);
	reg |=  (LAYERMIXER_STAGE_BASE << LAYERMIXER_RGB1_SHIFT);
	mdp4_write(mdp, REG_MDP4_LAYERMIXER_IN_CFG, reg);
}

void mdp4_overlay_dmap_xy(struct msm_mdp4 *mdp)
{
	struct mdp4_pipe *p = &mdp->pipe;

	mdp4_write(mdp, REG_MDP4_DMA_P_SIZE,         MDP4_REG_WH(p->src_w, p->src_h));
	mdp4_write(mdp, REG_MDP4_DMA_P_IBUF_ADDR,    p->fb_phys);
	mdp4_write(mdp, REG_MDP4_DMA_P_IBUF_Y_STRIDE, p->stride);
	mdp4_write(mdp, REG_MDP4_DMA_P_OUT_XY,       MDP4_REG_XY(p->dst_x, p->dst_y));
}

void mdp4_overlay_dmap_cfg(struct msm_mdp4 *mdp)
{
	u32 cfg;

	/*
	 * DMA_P out to MDDI (RGB565): set the per-component bit depths
	 * (G=6, B=5, R=5) plus dither. Earlier this only set DITHER_EN,
	 * leaving BPC fields 0 (= 0 bits per component) so no pixels were
	 * emitted — that was why the panel never updated.
	 */
	cfg = MDP4_DMA_CONFIG_RGB565;
	mdp4_write(mdp, REG_MDP4_DMA_P_CONFIG, cfg);
}

/*
 * DMA_S (secondary DMA) path — used for a single full-screen layer
 * without the overlay processor. Downstream mdp4_overlay_mddi.c uses
 * this whenever only one mixer-0 layer is active, which is exactly
 * our framebuffer-only case. The DMA block register layout (0xa0000)
 * is identical to DMA_P (0x90000).
 */
void mdp4_overlay_dmas_xy(struct msm_mdp4 *mdp)
{
	struct mdp4_pipe *p = &mdp->pipe;

	mdp4_write(mdp, REG_MDP4_DMA_S_SIZE,          MDP4_REG_WH(p->src_w, p->src_h));
	mdp4_write(mdp, REG_MDP4_DMA_S_IBUF_ADDR,     p->fb_phys);
	mdp4_write(mdp, REG_MDP4_DMA_S_IBUF_Y_STRIDE, p->stride);
	mdp4_write(mdp, REG_MDP4_DMA_S_OUT_XY,        MDP4_REG_XY(p->dst_x, p->dst_y));
}

void mdp4_overlay_dmas_cfg(struct msm_mdp4 *mdp)
{
	mdp4_write(mdp, REG_MDP4_DMA_S_CONFIG, MDP4_DMA_CONFIG_RGB565);
}
