// SPDX-License-Identifier: GPL-2.0
/*
 * MDP4 MDDI command-mode helpers for MSM7x30.
 *
 * Skeleton — actual sequence lands in a follow-on commit porting
 * cyanogen's mdp4_overlay_update_lcd() and mdp4_mddi_overlay_kickoff().
 */

#include "mdp4.h"
#include "mdp4_hw.h"

void mdp4_overlay_update_lcd(struct msm_mdp4 *mdp, dma_addr_t fb,
			     u32 stride, u32 width, u32 height)
{
	mdp->pipe.fb_phys = fb;
	mdp->pipe.stride = stride;
	mdp->pipe.src_w = width;
	mdp->pipe.src_h = height;
	mdp->pipe.dst_w = width;
	mdp->pipe.dst_h = height;
	mdp->pipe.bpp = 2;	/* RGB565 for now */
	/* TODO: call mdp4_overlay_rgb_setup / proc_cfg / mixer / dmap_xy / dmap_cfg */
}

void mdp4_mddi_overlay_kickoff(struct msm_mdp4 *mdp)
{
	/* MDP4 MDDI overlay commit — kicks OVLP0 → DMA_P → MDDI */
	mdp4_write(mdp, REG_MDP4_OVLP0_KICK, 0);
}
