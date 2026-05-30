// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDP4/MDDI kmsg placeholder console.
 *
 * Pure-initcall kmsg-to-panel renderer for early bring-up. Reads recent
 * records out of the printk ring and pushes one frame to the MDDI
 * command-mode panel through MDP4 OVLP0 -> DMA_P. Used during boot to
 * trace where the init thread is, especially via the pr_info_flush()
 * hook called from the do_initcall_level() L6 trace. Once the real DRM
 * driver (drivers/gpu/drm/tiny/msm7x30_mddi_*) reaches its .enable
 * hook, it calls msm7x30_kmsg_console_yield() and this driver goes
 * quiet -- the DRM pipe owns the panel from there on.
 *
 * Critically this driver does NOT register a platform_driver and does
 * NOT consume the "qcom,msm7x30-mdp4" DT node -- the DRM driver does
 * that. We ioremap the MDP4 and MDDI register windows directly from
 * their known physical addresses and register a stub platform_device
 * solely to satisfy dma_alloc_wc()'s struct-device requirement for
 * the framebuffer backing store. The MDP and DRM pipes therefore each
 * have their own virtual mapping of the same MMIO -- this is fine; the
 * yield handshake ensures only one of them is writing at any moment.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/font.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kmsg_dump.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "mdp4.h"
#include "mdp4_hw.h"

#define MSM_FB_W		480
#define MSM_FB_H		800
#define MSM_FB_BPP		2	/* RGB565 */
#define MSM_FB_SIZE		(MSM_FB_W * MSM_FB_H * MSM_FB_BPP)

/* Hardware physical bases (out of /tmp/cm-msm7x30 + our DT). */
#define MDP4_PHYS		0xA3F00000
#define MDDI_PHYS		0xAD600000

static struct msm_mdp4		g_mdp;
static void __iomem		*g_mddi;
static struct platform_device	*g_pdev;	/* stub for dma_alloc_wc() */
static void			*g_fb_cpu;
static dma_addr_t		 g_fb_dma;
static bool			 g_active;

/* Draw one string at *cyp, wrapping. White VGA-8x16 glyphs on black. */
static void msm_fb_draw_str(const struct font_desc *font, int cols, int rows,
			    int *cyp, const char *s)
{
	u16 *fbp = g_fb_cpu;
	int cx, col = 0;

	for (cx = 0; s[cx] && *cyp < rows; cx++) {
		const u8 *g = (const u8 *)font->data + (u8)s[cx] * font->height;
		int px = col * font->width;
		int py = *cyp * font->height;
		int r, c;

		for (r = 0; r < font->height; r++)
			for (c = 0; c < font->width; c++)
				fbp[(py + r) * MSM_FB_W + px + c] =
					(g[r] & (0x80 >> c)) ? 0xffff : 0;
		if (++col >= cols) {
			col = 0;
			(*cyp)++;
		}
	}
	if (col)
		(*cyp)++;
}

/*
 * Dump the TAIL of the kernel log to the panel as a single MDP4 kick.
 * We keep the most-recent screen-full of kmsg lines (walking the buffer
 * backwards) so the printks emitted just before the call -- including
 * the per-L6 trace line from init/main.c -- land at the bottom of the
 * page where the L6 wedge name will appear.
 */
static void msm_fb_console_dump(const char *header)
{
	const struct font_desc *font = &font_vga_8x16;
	static char buf[4096];
	static int off[512];
	struct kmsg_dump_iter iter;
	size_t buflen = 0;
	int cols, rows, cy = 0;
	int nlines = 0, start, used, i;

	if (!g_fb_cpu)
		return;

	memset(g_fb_cpu, 0, MSM_FB_SIZE);
	cols = MSM_FB_W / font->width;
	rows = MSM_FB_H / font->height;

	kmsg_dump_rewind(&iter);
	kmsg_dump_get_buffer(&iter, false, buf, sizeof(buf), &buflen);
	if (buflen >= sizeof(buf))
		buflen = sizeof(buf) - 1;
	buf[buflen] = '\0';

	off[nlines++] = 0;
	for (i = 0; i < (int)buflen && nlines < (int)ARRAY_SIZE(off); i++) {
		if (buf[i] == '\n') {
			buf[i] = '\0';
			if (i + 1 < (int)buflen)
				off[nlines++] = i + 1;
		}
	}

	/* Backward walk to keep only what fits in (rows - 1) screen lines;
	 * row 0 is the header. */
	start = nlines;
	used = 0;
	while (start > 0) {
		int slen = strlen(buf + off[start - 1]);
		int srows = slen ? (slen + cols - 1) / cols : 1;

		if (used + srows > rows - 1)
			break;
		used += srows;
		start--;
	}

	msm_fb_draw_str(font, cols, rows, &cy, header);
	for (i = start; i < nlines && cy < rows; i++)
		msm_fb_draw_str(font, cols, rows, &cy, buf + off[i]);

	wmb();
	mdp4_overlay_update_lcd(&g_mdp, g_fb_dma,
				MSM_FB_W * MSM_FB_BPP, MSM_FB_W, MSM_FB_H);
	mdp4_mddi_overlay_kickoff(&g_mdp);
}

/*
 * Strong override of init/main.c's weak panel-flush hook. Called from
 * pr_info_flush(); we render the current kmsg tail right after each L6
 * initcall print so a wedging probe names itself on the panel.
 */
void msm_fb_flush_panel(void)
{
	if (g_active)
		msm_fb_console_dump("MSM7x30 boot log (L6 trace):");
}

/*
 * Called by the DRM driver in its .enable hook just before it programs
 * the panel itself. After this returns, msm_fb_flush_panel() and the
 * late-initcall render are no-ops; the DRM pipe owns the panel.
 */
void msm7x30_kmsg_console_yield(void)
{
	g_active = false;
}
EXPORT_SYMBOL_GPL(msm7x30_kmsg_console_yield);

static int __init msm_fb_kmsg_init(void)
{
	int ret;

	g_mdp.base = ioremap(MDP4_PHYS, 0x1000);
	if (!g_mdp.base)
		return -ENOMEM;
	g_mddi = ioremap(MDDI_PHYS, 0x1000);
	if (!g_mddi) {
		ret = -ENOMEM;
		goto err_mdp;
	}

	/*
	 * Minimum MDP4 hw_init -- port of cyanogen mdp4_hw_init(). HBOOT left
	 * the MDP clocks running, so we touch NO clock registers (those are
	 * modem-owned and AXI-fault if poked).
	 */
	writel(MDP4_PORTMAP_MODE_EBI2,
	       g_mdp.base + REG_MDP4_PORTMAP_MODE);
	writel(MDP4_DISP_INTF_MDDI_PRIMARY,
	       g_mdp.base + REG_MDP4_DISP_INTF_SEL);
	writel(MDP4_RD_REQ_3PENDING, g_mdp.base + REG_MDP4_RD_REQ);
	writel(MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE,
	       g_mdp.base + REG_MDP4_INTR_ENABLE);

	/*
	 * Wake MDDI and disable auto-hibernation. CMD reg 0x0000:
	 * LINK_ACTIVE=0x0900, HIBERNATE|0=0x0300.
	 */
	writel(0x0900, g_mddi + 0x0000);
	udelay(100);
	writel(0x0300, g_mddi + 0x0000);
	udelay(100);

	/*
	 * Stub platform_device gives us a struct device for dma_alloc_wc().
	 * The name doesn't match any compatible -- there's no auto-bind. The
	 * DRM driver consumes the "qcom,msm7x30-mdp4" DT node separately.
	 */
	g_pdev = platform_device_register_simple("msm7x30-kmsg-console",
						 -1, NULL, 0);
	if (IS_ERR(g_pdev)) {
		ret = PTR_ERR(g_pdev);
		goto err_mddi;
	}
	ret = dma_set_coherent_mask(&g_pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_pdev;

	g_fb_cpu = dma_alloc_wc(&g_pdev->dev, MSM_FB_SIZE, &g_fb_dma,
				GFP_KERNEL);
	if (!g_fb_cpu) {
		ret = -ENOMEM;
		goto err_pdev;
	}
	memset(g_fb_cpu, 0, MSM_FB_SIZE);

	g_active = true;
	pr_info("msm7x30-kmsg-console: ready (fb %zu bytes @ %pad)\n",
		(size_t)MSM_FB_SIZE, &g_fb_dma);
	return 0;

err_pdev:
	platform_device_unregister(g_pdev);
err_mddi:
	iounmap(g_mddi);
err_mdp:
	iounmap(g_mdp.base);
	return ret;
}
subsys_initcall(msm_fb_kmsg_init);

/*
 * Render once at level 7 with a distinct header so we know late_initcall
 * actually ran. Yielding before this point keeps it silent.
 */
static int __init msm_fb_kmsg_late_render(void)
{
	if (g_active)
		msm_fb_console_dump("MSM7x30 boot log (late_initcall):");
	return 0;
}
late_initcall(msm_fb_kmsg_late_render);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDP4/MDDI kmsg placeholder console");
MODULE_LICENSE("GPL");
