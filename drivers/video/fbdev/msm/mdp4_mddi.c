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

#include <linux/delay.h>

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

	/* First-time setup: seed the MDDI VDO descriptor.
	 * DISP_INTF_SEL is programmed once in msm_fb_probe (mdp4_hw_init equivalent). */
	if (!mdp->pipe_configured) {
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
	u32 done = MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE;
	int t;

	/* Clear any stale per-frame DONE before kicking. */
	mdp4_write(mdp, REG_MDP4_INTR_CLEAR, done);

	/* Commit the overlay shadow registers for mixer0 + RGB1 before the
	 * kick (downstream mdp4_overlay_reg_flush). Without re-flushing, the
	 * MDP can treat its state machine as finished and ignore later kicks. */
	mdp4_write(mdp, REG_MDP4_OVERLAY_FLUSH,
		   MDP4_FLUSH_MIXER0 | MDP4_FLUSH_RGB1);

	/* MDP4 overlay processor commit: writing 0 to OVLP0_KICK is the kick.
	 * The processor blends mixer-0 layers into DMA_P which streams
	 * pixels out the MDDI link to the panel internal RAM.
	 */
	mdp4_write(mdp, REG_MDP4_OVLP0_KICK, 0);

	/* Wait for the frame to finish, then CLEAR the DONE status. INTR_STATUS
	 * latches regardless of INTR_ENABLE; write-1-to-clear via INTR_CLEAR.
	 * Without clearing, DONE accumulates and the engine stalls after a few
	 * unacked frames (~6). Bounded so a missing DONE can't hang us. */
	for (t = 0; t < 5000; t++) {
		if (mdp4_read(mdp, REG_MDP4_INTR_STATUS) & done)
			break;
		udelay(20);
	}
	mdp4_write(mdp, REG_MDP4_INTR_CLEAR, done);
}

/*
 * DMA_S direct path — single full-screen layer, no overlay processor.
 * This mirrors downstream mdp4_dma_s_update_lcd(): configure DMA_S to
 * read our framebuffer, seed the MDDI VDO packet descriptor with
 * ld_param=1, then the caller kicks DMA_S.
 */
void mdp4_dma_s_update_lcd(struct msm_mdp4 *mdp, dma_addr_t fb,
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
	p->bpp     = 2;

	mdp4_overlay_dmas_xy(mdp);
	mdp4_overlay_dmas_cfg(mdp);

	/* MDDI VDO packet descriptor for DMA_S: ld_param = 1. */
	mdp4_write(mdp, REG_MDP4_MDDI_PARAM_WR_SEL, 1);
	mdp4_write(mdp, REG_MDP4_MDDI_PARAM,
		   (MDDI_VDO_PACKET_DESC_RGB565 << 16) | MDDI_VDO_PACKET_PRIM);
	mdp4_write(mdp, REG_MDP4_MDDI_DATA_XFR, 0x01);
}

void mdp4_mddi_dma_s_kickoff(struct msm_mdp4 *mdp)
{
	/* Writing 0 to DMA_S_KICK starts the secondary DMA streaming the
	 * framebuffer out the MDDI link to the panel internal RAM. */
	mdp4_write(mdp, REG_MDP4_DMA_S_KICK, 0);
}
