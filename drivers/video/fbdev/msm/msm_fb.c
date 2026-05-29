// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDP4 + MDDI framebuffer driver — top-level platform driver.
 *
 * Probes the MDP4 register block, allocates a write-combine DMA buffer
 * sized for the attached MDDI command-mode panel, and registers a standard
 * fbdev surface so fbcon can render kernel boot text into it. fbcon's draws
 * are coalesced and pushed to the panel internal RAM through the MDP4
 * overlay pipe -> OVLP0 kick -> DMA_P -> MDDI host -> panel chain.
 *
 * Assumes the bootloader (HBOOT) has already brought up clocks, regulators,
 * the MDDI link and the panel init sequence; this driver only programs the
 * MDP4 overlay pipe and kicks the overlay processor on damage.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

#include "mdp4.h"
#include "mdp4_hw.h"

#define MSM_FB_DEFAULT_WIDTH	480
#define MSM_FB_DEFAULT_HEIGHT	800
#define MSM_FB_BPP		2	/* RGB565 */
#define MSM_FB_FLUSH_MS		20	/* damage coalescing window */

struct msm_fb {
	struct msm_mdp4		mdp4;
	struct fb_info		*info;
	void			*fb_cpu;
	dma_addr_t		fb_dma;
	size_t			fb_size;
	u32			width, height, stride;
	struct delayed_work	push_work;
};

/* Push the framebuffer to the panel: re-assert the overlay pipe config and
 * kick OVLP0. Coalesced — fbcon's burst of per-cell draws collapses to one
 * full-frame push per window. */
static void msm_fb_push_work(struct work_struct *w)
{
	struct msm_fb *fb = container_of(to_delayed_work(w), struct msm_fb,
					 push_work);

	wmb();	/* drain the WC framebuffer before the MDP DMA reads it */
	mdp4_overlay_update_lcd(&fb->mdp4, fb->fb_dma, fb->stride,
				fb->width, fb->height);
	mdp4_mddi_overlay_kickoff(&fb->mdp4);
}

static void msm_fb_damage(struct fb_info *info)
{
	struct msm_fb *fb = info->par;

	schedule_delayed_work(&fb->push_work, msecs_to_jiffies(MSM_FB_FLUSH_MS));
}

static void msm_fb_fillrect(struct fb_info *info, const struct fb_fillrect *r)
{
	cfb_fillrect(info, r);
	msm_fb_damage(info);
}

static void msm_fb_copyarea(struct fb_info *info, const struct fb_copyarea *a)
{
	cfb_copyarea(info, a);
	msm_fb_damage(info);
}

static void msm_fb_imageblit(struct fb_info *info, const struct fb_image *img)
{
	cfb_imageblit(info, img);
	msm_fb_damage(info);
}

/* No hardware cursor — returning success makes bit_cursor() skip the generic
 * soft_cursor() blit, which otherwise hangs the fbcon console-switch redraw. */
static int msm_fb_cursor(struct fb_info *info, struct fb_cursor *cursor)
{
	return 0;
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
	__FB_DEFAULT_IOMEM_OPS_RDWR,
	.fb_fillrect	= msm_fb_fillrect,
	.fb_copyarea	= msm_fb_copyarea,
	.fb_imageblit	= msm_fb_imageblit,
	.fb_cursor	= msm_fb_cursor,
	__FB_DEFAULT_IOMEM_OPS_MMAP,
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

	/* Enable the per-frame DONE interrupts so INTR_STATUS latches them for
	 * the kickoff's poll-and-clear (we never request the MDP GIC line, so
	 * this only latches status — it won't deliver an IRQ). Without enabling,
	 * STATUS stays clear, frames aren't serialised, and the engine stalls
	 * after a few queued kicks. */
	mdp4_write(&fb->mdp4, REG_MDP4_INTR_ENABLE,
		   MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE);

	/*
	 * Wake the MDDI link and disable auto-hibernation. The link sleeps
	 * during idle gaps and the MDP stream lands only partially on a
	 * hibernated link; keeping it active makes every overlay kick reach
	 * the panel. (CMD reg 0x0000: LINK_ACTIVE=0x0900, HIBERNATE|0=0x0300.)
	 * TODO: route through the MDDI host driver instead of poking it here.
	 */
	{
		void __iomem *m = ioremap(0xAD600000, 0x1000);

		if (m) {
			writel(0x0900, m + 0x0000);	/* LINK_ACTIVE */
			udelay(100);
			writel(0x0300, m + 0x0000);	/* auto-hibernate OFF */
			udelay(100);
			iounmap(m);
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
	memset(fb->fb_cpu, 0, fb->fb_size);

	INIT_DELAYED_WORK(&fb->push_work, msm_fb_push_work);

	fb->info = framebuffer_alloc(0, dev);
	if (!fb->info) {
		ret = -ENOMEM;
		goto err_free_dma;
	}

	fb->info->screen_base     = fb->fb_cpu;
	fb->info->screen_size     = fb->fb_size;
	fb->info->fbops           = &msm_fb_ops;
	fb->info->fix             = msm_fb_fix;
	fb->info->fix.smem_start  = fb->fb_dma;
	fb->info->fix.smem_len    = fb->fb_size;
	fb->info->fix.line_length = fb->stride;
	fb->info->var             = msm_fb_var;
	fb->info->var.xres = fb->info->var.xres_virtual = fb->width;
	fb->info->var.yres = fb->info->var.yres_virtual = fb->height;
	fb->info->flags           = FBINFO_VIRTFB;
	fb->info->par             = fb;

	ret = register_framebuffer(fb->info);
	if (ret < 0) {
		dev_err(dev, "register_framebuffer failed: %d\n", ret);
		goto err_release_info;
	}

	platform_set_drvdata(pdev, fb);

	/* Push the (cleared) framebuffer once so the panel shows our surface;
	 * thereafter fbcon's draws drive the coalesced push worker. */
	msm_fb_damage(fb->info);

	dev_info(dev, "fb%d: %ux%u RGB565 @ %pad over MDP4/MDDI\n",
		 fb->info->node, fb->width, fb->height, &fb->fb_dma);

	return 0;

err_release_info:
	framebuffer_release(fb->info);
err_free_dma:
	dma_free_wc(dev, fb->fb_size, fb->fb_cpu, fb->fb_dma);
	return ret;
}

static void msm_fb_remove(struct platform_device *pdev)
{
	struct msm_fb *fb = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&fb->push_work);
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
