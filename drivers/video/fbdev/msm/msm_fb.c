// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDP4 + MDDI framebuffer driver — top-level platform driver.
 *
 * Probes the MDP4 register block, allocates a write-combine DMA buffer
 * sized for the attached MDDI panel, registers a standard fbdev surface
 * (so fbcon can render kernel boot text into it), and runs a 30 Hz
 * hrtimer that pushes the buffer to the panel internal RAM via the
 * MDP4 overlay pipe -> DMA_P -> MDDI host -> panel chain.
 *
 * Assumes the bootloader (HBOOT) has already brought up clocks,
 * regulators, the MDDI link and the panel init sequence; this driver
 * only programs the MDP4 overlay pipe and kicks DMA periodically.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/hrtimer.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "mdp4.h"
#include "mdp4_hw.h"

#define MSM_FB_KICK_HZ		30
#define MSM_FB_KICK_PERIOD_NS	(NSEC_PER_SEC / MSM_FB_KICK_HZ)

#define MSM_FB_DEFAULT_WIDTH	480
#define MSM_FB_DEFAULT_HEIGHT	800
#define MSM_FB_BPP		2	/* RGB565 */

struct msm_fb {
	struct msm_mdp4		mdp4;
	struct fb_info		*info;
	void			*fb_cpu;
	dma_addr_t		fb_dma;
	size_t			fb_size;
	u32			width, height, stride;
	struct hrtimer		kick_timer;
};

static enum hrtimer_restart msm_fb_kick_timer(struct hrtimer *t)
{
	struct msm_fb *fb = container_of(t, struct msm_fb, kick_timer);

	/* Single full-screen layer → DMA_S direct path (no overlay proc). */
	mdp4_dma_s_update_lcd(&fb->mdp4, fb->fb_dma, fb->stride,
			      fb->width, fb->height);
	mdp4_mddi_dma_s_kickoff(&fb->mdp4);

	hrtimer_forward_now(t, ns_to_ktime(MSM_FB_KICK_PERIOD_NS));
	return HRTIMER_RESTART;
}

static const struct fb_fix_screeninfo msm_fb_fix = {
	.id		= "msm7x30-mdp",
	.type		= FB_TYPE_PACKED_PIXELS,
	.visual		= FB_VISUAL_TRUECOLOR,
	.accel		= FB_ACCEL_NONE,
};

static const struct fb_var_screeninfo msm_fb_var = {
	.bits_per_pixel	= 16,
	.red		= { .offset = 11, .length = 5, },
	.green		= { .offset =  5, .length = 6, },
	.blue		= { .offset =  0, .length = 5, },
	.activate	= FB_ACTIVATE_NOW,
	.height		= -1,
	.width		= -1,
	.vmode		= FB_VMODE_NONINTERLACED,
};

static const struct fb_ops msm_fb_ops = {
	.owner		= THIS_MODULE,
	FB_DEFAULT_IOMEM_OPS,
};

/*
 * Read framebuffer geometry from the MDP DT node's "width"/"height"
 * properties. Optional — defaults to 480x800 RGB565 if not present.
 */
static void msm_fb_geometry_from_dt(struct device *dev, u32 *w, u32 *h)
{
	*w = MSM_FB_DEFAULT_WIDTH;
	*h = MSM_FB_DEFAULT_HEIGHT;
	of_property_read_u32(dev->of_node, "width",  w);
	of_property_read_u32(dev->of_node, "height", h);
}

static int msm_fb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm_fb *fb;
	int ret;

	fb = devm_kzalloc(dev, sizeof(*fb), GFP_KERNEL);
	if (!fb)
		return -ENOMEM;

	fb->mdp4.dev  = dev;
	fb->mdp4.base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(fb->mdp4.base))
		return dev_err_probe(dev, PTR_ERR(fb->mdp4.base),
				     "failed to map MDP register block\n");


	/*
	 * Touch NO clock registers (same lesson as the MDDI host): on
	 * MSM7x30 clock ownership is modem-granted and only readable by
	 * the apps; writing an enable for a modem-owned clock AXI-faults.
	 * HBOOT had the MDP running to paint the splash and clk_ignore_unused
	 * keeps its clocks alive, so just read VERSION and see if the block
	 * is accessible.
	 */
	dev_info(dev, "MDP4 HW_VERSION = 0x%08x\n",
		 mdp4_read(&fb->mdp4, REG_MDP4_VERSION));

	/*
	 * Minimum MDP4 hw_init — port of cyanogen mdp4_hw_init():
	 *   - EBI2 portmap mode (so MDP can DMA out of EBI-mapped RAM)
	 *   - DISP_INTF_SEL = MDDI primary (0xa, MSM7x30-specific encoding)
	 *   - Max read pending = 3 (recommended when MDP clk < AXI clk)
	 * The downstream also programs blend/CSC/LUT/IGC, but those are
	 * either reset defaults or only used by features we don't enable
	 * (overlay scaling, RGB-YUV conversion, gamma).
	 */
	mdp4_write(&fb->mdp4, REG_MDP4_PORTMAP_MODE,   MDP4_PORTMAP_MODE_EBI2);
	mdp4_write(&fb->mdp4, REG_MDP4_DISP_INTF_SEL,  MDP4_DISP_INTF_MDDI_PRIMARY);
	mdp4_write(&fb->mdp4, REG_MDP4_RD_REQ,         MDP4_RD_REQ_3PENDING);

	/* MSM7x30 BRING-UP — DO NOT COMMIT: wake the MDDI link and disable
	 * auto-hibernate directly (we run standalone, no mddi_host), so the
	 * MDP's stream reaches the panel. CMD=0x0000: LINK_ACTIVE=0x0900,
	 * HIBERNATE|0=0x0300 (auto-hib off). */
	{
		void __iomem *m = ioremap(0xAD600000, 0x1000);

		if (m) {
			writel(0x0900, m + 0x0000);	/* LINK_ACTIVE */
			udelay(100);
			writel(0x0300, m + 0x0000);	/* auto-hib OFF */
			udelay(100);
		}
	}

	msm_fb_geometry_from_dt(dev, &fb->width, &fb->height);
	fb->stride  = fb->width * MSM_FB_BPP;
	fb->fb_size = fb->stride * fb->height;

	ret = dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "32-bit DMA mask not supported\n");

	fb->fb_cpu = dma_alloc_wc(dev, fb->fb_size, &fb->fb_dma, GFP_KERNEL);
	if (!fb->fb_cpu)
		return dev_err_probe(dev, -ENOMEM, "%zu-byte FB alloc failed\n",
				     fb->fb_size);

	/*
	 * Power-on self-test: render full-screen RED, GREEN, BLUE through the
	 * MDP4 overlay pipe -> OVLP0 kick -> DMA_P -> MDDI -> panel. Proves the
	 * downstream pixel path works full-screen (the RGB pipe SRC_FORMAT must
	 * carry the correct bpp or the fill stops at ~1/3). fbcon integration
	 * builds on this.
	 */
	{
		static const u16 colors[] = { 0xf800, 0x07e0, 0x001f };
		int i;

		for (i = 0; i < 3; i++) {
			memset16(fb->fb_cpu, colors[i], fb->width * fb->height);
			wmb();	/* drain the WC buffer so the MDP DMA sees our fill */
			mdp4_overlay_update_lcd(&fb->mdp4, fb->fb_dma, fb->stride,
						fb->width, fb->height);
			mdp4_mddi_overlay_kickoff(&fb->mdp4);
			mdelay(1500);
		}
	}

	return 0;
}

static void msm_fb_remove(struct platform_device *pdev)
{
	struct msm_fb *fb = platform_get_drvdata(pdev);

	hrtimer_cancel(&fb->kick_timer);
	unregister_framebuffer(fb->info);
	framebuffer_release(fb->info);
	dma_free_wc(&pdev->dev, fb->fb_size, fb->fb_cpu, fb->fb_dma);
}

static const struct of_device_id msm_fb_of_match[] = {
	{ .compatible = "qcom,msm7x30-mdp4" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_fb_of_match);

static struct platform_driver msm_fb_driver = {
	.probe	= msm_fb_probe,
	.remove	= msm_fb_remove,
	.driver	= {
		.name		= "msm7x30-mdp4",
		.of_match_table	= msm_fb_of_match,
	},
};

module_platform_driver(msm_fb_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDP4 + MDDI framebuffer driver");
MODULE_LICENSE("GPL");
