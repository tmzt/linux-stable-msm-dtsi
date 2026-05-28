/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MSM7x30 MDP4 + MDDI framebuffer driver — private definitions.
 */
#ifndef _MSM_MDP4_H_
#define _MSM_MDP4_H_

#include <linux/io.h>
#include <linux/types.h>

struct device;
struct fb_info;
struct mddi_host;

/*
 * One RGB pipe + DMA_P + OVLP0 mixer is all this driver uses for now.
 * Modeled on cyanogen's struct mdp4_overlay_pipe but trimmed to the
 * single-pipe single-mixer single-output case.
 */
struct mdp4_pipe {
	u32	src_w, src_h;
	u32	dst_w, dst_h;
	u32	src_x, src_y;
	u32	dst_x, dst_y;
	dma_addr_t	fb_phys;
	u32	stride;
	u8	bpp;	/* bytes per pixel — 2 (RGB565) or 4 (XRGB8888) */
};

struct msm_mdp4 {
	struct device		*dev;
	void __iomem		*base;		/* MDP register block, MDP_BASE */
	struct mddi_host	*mddi;		/* MDDI host this MDP drives */
	struct fb_info		*fb;
	struct mdp4_pipe	pipe;
	bool			pipe_configured;
};

static inline u32 mdp4_read(struct msm_mdp4 *mdp, u32 reg)
{
	return readl(mdp->base + reg);
}

static inline void mdp4_write(struct msm_mdp4 *mdp, u32 reg, u32 val)
{
	writel(val, mdp->base + reg);
}

/* mdp4_overlay.c */
void mdp4_overlay_rgb_setup(struct msm_mdp4 *mdp);
void mdp4_overlayproc_cfg(struct msm_mdp4 *mdp);
void mdp4_mixer_stage_up(struct msm_mdp4 *mdp);
void mdp4_overlay_dmap_xy(struct msm_mdp4 *mdp);
void mdp4_overlay_dmap_cfg(struct msm_mdp4 *mdp);
void mdp4_overlay_dmas_xy(struct msm_mdp4 *mdp);
void mdp4_overlay_dmas_cfg(struct msm_mdp4 *mdp);

/* mdp4_mddi.c */
void mdp4_overlay_update_lcd(struct msm_mdp4 *mdp, dma_addr_t fb,
			     u32 stride, u32 width, u32 height);
void mdp4_mddi_overlay_kickoff(struct msm_mdp4 *mdp);
void mdp4_dma_s_update_lcd(struct msm_mdp4 *mdp, dma_addr_t fb,
			   u32 stride, u32 width, u32 height);
void mdp4_mddi_dma_s_kickoff(struct msm_mdp4 *mdp);

#endif /* _MSM_MDP4_H_ */
