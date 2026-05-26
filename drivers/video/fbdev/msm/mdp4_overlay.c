// SPDX-License-Identifier: GPL-2.0
/*
 * MDP4 overlay-pipe register programming for MSM7x30.
 *
 * Skeleton — actual register sequences land in a follow-on commit
 * porting cyanogen's mdp4_overlay_rgb_setup() / _overlayproc_cfg() /
 * _mixer_stage_up() / _overlay_dmap_xy() / _overlay_dmap_cfg().
 */

#include "mdp4.h"
#include "mdp4_hw.h"

void mdp4_overlay_rgb_setup(struct msm_mdp4 *mdp)
{
	/* TODO: program REG_MDP4_RGB1_* from mdp->pipe */
}

void mdp4_overlayproc_cfg(struct msm_mdp4 *mdp)
{
	/* TODO: program REG_MDP4_OVLP0_CFG / SIZE / BASE / STRIDE / OPMODE */
}

void mdp4_mixer_stage_up(struct msm_mdp4 *mdp)
{
	/* TODO: program REG_MDP4_LAYERMIXER_IN_CFG to route pipe to mixer */
}

void mdp4_overlay_dmap_xy(struct msm_mdp4 *mdp)
{
	/* TODO: program REG_MDP4_DMA_P_SIZE / IBUF_ADDR / IBUF_Y_STRIDE / OUT_XY */
}

void mdp4_overlay_dmap_cfg(struct msm_mdp4 *mdp)
{
	/* TODO: program REG_MDP4_DMA_P_CONFIG */
}
