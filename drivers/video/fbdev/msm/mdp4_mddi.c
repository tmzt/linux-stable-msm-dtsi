// SPDX-License-Identifier: GPL-2.0
/*
 * MDP4 MDDI command-mode glue for MSM7x30.
 *
 * Updates the overlay pipe descriptor for our framebuffer, programs the
 * full pipe -> OVLP0 -> DMA_P -> MDDI register chain, then kicks the
 * overlay processor. With MDP4 OVLP_KICK the kick is "write 0 to commit".
 *
 * Ported from drivers/video/msm/mdp4_overlay_mddi.c in the downstream
 * MSM7x30 kernel:
 *   Copyright (c) 2009-2010, Code Aurora Forum. All rights reserved.
 *   - mdp4_overlay_update_lcd()     line  87
 *   - mdp4_mddi_overlay_kickoff()   line 164
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include "mdp4.h"
#include "mdp4_hw.h"

void mdp4_overlay_update_lcd(struct msm_mdp4 *mdp, dma_addr_t fb,
			     u32 stride, u32 width, u32 height)
{
	struct mdp4_pipe *p = &mdp->pipe;

	p->fb_phys = fb;
	p->stride  = stride;
	p->src_w   = width;
	p->src_h   = height;
	p->src_x   = 0;
	p->src_y   = 0;
	p->dst_w   = width;
	p->dst_h   = height;
	p->dst_x   = 0;
	p->dst_y   = 0;
	p->bpp     = 2;	/* RGB565 — what HBOOT leaves the panel scanning */

	/* First-time setup: route MDDI primary path and seed the MDDI VDO descriptor. */
	if (!mdp->pipe_configured) {
		mdp4_write(mdp, REG_MDP4_DISP_INTF_SEL,     MDP4_DISP_INTF_MDDI_PRIMARY);
		mdp4_write(mdp, REG_MDP4_MDDI_PARAM_WR_SEL, 0);
		mdp4_write(mdp, REG_MDP4_MDDI_PARAM,
			   (MDDI_VDO_PACKET_DESC_RGB565 << 16) | MDDI_VDO_PACKET_PRIM);
		mdp4_write(mdp, REG_MDP4_MDDI_DATA_XFR, 0x01);
		mdp->pipe_configured = true;
	}

	mdp4_overlay_rgb_setup(mdp);
	mdp4_mixer_stage_up(mdp);
	mdp4_overlayproc_cfg(mdp);
	mdp4_overlay_dmap_xy(mdp);
	mdp4_overlay_dmap_cfg(mdp);
}

void mdp4_mddi_overlay_kickoff(struct msm_mdp4 *mdp)
{
	/* MDP4 overlay processor commit: writing 0 to OVLP0_KICK is the kick.
	 * The processor blends mixer-0 layers into DMA_P which streams
	 * pixels out the MDDI link to the panel internal RAM.
	 */
	mdp4_write(mdp, REG_MDP4_OVLP0_KICK, 0);
}
