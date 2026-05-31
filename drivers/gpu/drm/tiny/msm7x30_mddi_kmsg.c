// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDDI early-boot kmsg console.
 *
 * Renders the kmsg tail to a private DMA-coherent framebuffer and pushes
 * it through the MDP4 -> MDDI pipeline. Lives in the same driver module
 * as the DRM-tiny msm7x30_mddi pipe so we share one platform_device,
 * one set of DT resources, one set of register windows. No separate
 * placeholder console driver, no hand-off dance.
 *
 * Lifecycle:
 *   - msm7x30_mddi_kmsg_init() called from msm7x30_mddi_probe() after
 *     msm7x30_mddi_hw_init() brings up MDP4/MDDI. Allocates a kmsg
 *     framebuffer, points MDP4 at it, paints the current kmsg tail.
 *   - msm_fb_flush_panel() (strong override of init/main.c's weak stub)
 *     re-renders the tail on each printk via the autoflush hook in
 *     kernel/printk/printk.c. Atomic re-entry guard + bail in
 *     IRQ/NMI context.
 *   - msm7x30_mddi_kmsg_release() called when the DRM pipe is about to
 *     commit its first frame; flips the readout pointer back to the
 *     DRM GEM buffer and frees the kmsg buffer.
 *
 * Substring allow-list filter on the rendered text -- bring-up-grade
 * grep keeping the panel focused on the lines we actually care about.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/atomic.h>
#include <linux/dma-mapping.h>
#include <linux/font.h>
#include <linux/hardirq.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kmsg_dump.h>
#include <linux/kernel.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "msm7x30_mddi.h"
#include "msm7x30_mddi_hw.h"

#define MSM7X30_KMSG_BPP	2	/* RGB565 */

/*
 * Single live kmsg framebuffer pointer. msm_fb_flush_panel() looks it up
 * locklessly; init/release update it under the same atomic-xchg used to
 * guard against re-entry from autoflush.
 */
static struct msm7x30_mddi *g_kmsg_owner;

/*
 * Draw one string starting at row *cyp, wrapping across rows. White
 * 8x16 VGA glyphs on black -- enough for a bring-up console.
 */
static void msm7x30_kmsg_draw_str(struct msm7x30_mddi *m,
				  const struct font_desc *font,
				  int cols, int rows, int *cyp, const char *s)
{
	u16 *fbp = m->kmsg_fb_cpu;
	int cx, col = 0;

	for (cx = 0; s[cx] && *cyp < rows; cx++) {
		const u8 *g = (const u8 *)font->data + (u8)s[cx] * font->height;
		int x = col * font->width;
		int y = *cyp * font->height;
		int gy;

		if (col >= cols) {
			col = 0;
			(*cyp)++;
			x = 0;
			y = *cyp * font->height;
			if (*cyp >= rows)
				return;
		}

		for (gy = 0; gy < font->height; gy++) {
			u8 row = g[gy];
			int gx;

			for (gx = 0; gx < font->width; gx++) {
				u16 pix = (row & (0x80 >> gx)) ? 0xffff : 0x0000;

				fbp[(y + gy) * m->width + (x + gx)] = pix;
			}
		}
		col++;
	}
	(*cyp)++;
}

/*
 * Render the kmsg tail to the kmsg framebuffer and kick MDP4 to push it.
 * Caller has verified that we are not in atomic context.
 */
static void msm7x30_kmsg_render(struct msm7x30_mddi *m, const char *header)
{
	const struct font_desc *font = &font_vga_8x16;
	static char buf[16384];
	static int  off[2048];
	struct kmsg_dump_iter iter;
	size_t buflen = 0;
	int cols, rows, cy = 0;
	int nlines = 0, i;

	if (!font || !m->kmsg_fb_cpu)
		return;

	memset(m->kmsg_fb_cpu, 0, m->kmsg_fb_size);
	cols = m->width / font->width;
	rows = m->height / font->height;

	kmsg_dump_rewind(&iter);
	kmsg_dump_get_buffer(&iter, false, buf, sizeof(buf), &buflen);
	if (buflen >= sizeof(buf))
		buflen = sizeof(buf) - 1;
	buf[buflen] = '\0';

	{
		/*
		 * Substring allow-list -- keep this list short and focused on
		 * the subsystems that are wedging during this bring-up cycle.
		 * The kmsg snapshot is bounded to 16 KiB / 2048 line offsets,
		 * so filtering buys signal-to-noise.
		 */
		static const char * const keep[] = {
			"msm7x30-status",
			"qconcrpc",
			"hsusb",
			"ci_hdrc",
			"gadget",
			"udc",
			"g_serial",
			"MDDI",
			"msm7x30_mddi",
			"msm7x30-mddi",
			"fail", "FAIL",
			"WARN", "WARNING",
			"BUG", "panic",
		};
		size_t line_start = 0;
		size_t k;

		for (i = 0; i <= (int)buflen &&
			    nlines < (int)ARRAY_SIZE(off); i++) {
			if (i < (int)buflen && buf[i] != '\n')
				continue;
			if (i < (int)buflen)
				buf[i] = '\0';
			for (k = 0; k < ARRAY_SIZE(keep); k++) {
				if (strstr(buf + line_start, keep[k])) {
					off[nlines++] = line_start;
					break;
				}
			}
			line_start = i + 1;
		}
	}

	/* Tail-fit: walk backward from the newest matched line until we've
	 * used (rows - 1) rows. The header gets the remaining row. */
	{
		int start = nlines;
		int used = 0;

		while (start > 0) {
			int slen = strlen(buf + off[start - 1]);
			int srows = slen ? (slen + cols - 1) / cols : 1;

			if (used + srows > rows - 1)
				break;
			used += srows;
			start--;
		}

		msm7x30_kmsg_draw_str(m, font, cols, rows, &cy, header);
		for (i = start; i < nlines && cy < rows; i++)
			msm7x30_kmsg_draw_str(m, font, cols, rows, &cy,
					      buf + off[i]);
	}

	wmb();

	/*
	 * Soft handover: once userspace flips drm_takeover, DRM's pipe
	 * update is what kicks MDP4 (with the GEM framebuffer as source).
	 * Don't reprogram the readout pointer back to our kmsg buffer
	 * here -- the autoflush path becomes a "paint into stale buffer"
	 * no-op (cheap; kept armed in case userspace flips the gate
	 * back).
	 */
	if (msm7x30_mddi_drm_in_charge(m))
		return;

	/*
	 * Mirror what the DRM .update does: send DCS_WRITE_MEMORY_START
	 * before the MDP4 readout reprogram + DMA_P kick. The MDDI panel
	 * ignores incoming pixels until this DCS sets its memory-write
	 * cursor; without it the DMA bursts the right bytes onto the wire
	 * but the panel never accepts them, so the splash stays.
	 */
	(void)msm7x30_mddi_send_dcs(m, DCS_WRITE_MEMORY_START);
	msm7x30_mdp4_setup_full_frame(m, m->kmsg_fb_dma);
	(void)msm7x30_mdp4_kickoff_on_te(m);
}

/*
 * Strong override of init/main.c's weak msm_fb_flush_panel(). Called by
 * the autoflush hook in vprintk_emit() (kernel/printk/printk.c) and by
 * any pr_info_flush() helper. Renders one snapshot of the current kmsg
 * tail to the kmsg framebuffer and kicks the MDP4.
 *
 * Safety contract:
 *   - in_interrupt() / NMI / IRQs-disabled: bail. The MDP4 kickoff polls
 *     OVERLAY0_DONE for up to ~100 ms, lethal in IRQ context.
 *   - Re-entrancy: msm7x30_kmsg_render() may dev_dbg() or printk() which
 *     would reenter through autoflush. atomic_xchg() turns that into a
 *     "already rendering, drop this one" no-op.
 *   - Once msm7x30_mddi_kmsg_release() runs, g_kmsg_owner is NULL and
 *     this becomes a pure no-op.
 */
void msm_fb_flush_panel(void)
{
	static atomic_t rendering = ATOMIC_INIT(0);
	struct msm7x30_mddi *m = READ_ONCE(g_kmsg_owner);

	if (!m)
		return;

	if (in_interrupt() || irqs_disabled() || in_nmi())
		return;

	if (atomic_xchg(&rendering, 1))
		return;

	msm7x30_kmsg_render(m, "MSM7x30 boot log (kmsg):");

	atomic_set(&rendering, 0);
}

/*
 * Allocate the kmsg framebuffer, paint the current kmsg tail, and arm
 * the autoflush hook. Caller has already finished msm7x30_mddi_hw_init.
 * Returns 0 on success; negative errno keeps things working without the
 * kmsg surface (DRM probe will still try to come up).
 */
int msm7x30_mddi_kmsg_init(struct msm7x30_mddi *m)
{
	struct device *dev = m->dev;

	if (g_kmsg_owner)
		return -EBUSY;	/* already initialised */

	m->kmsg_fb_size = (size_t)m->stride * m->height;
	m->kmsg_fb_cpu  = dma_alloc_wc(dev, m->kmsg_fb_size,
				       &m->kmsg_fb_dma, GFP_KERNEL);
	if (!m->kmsg_fb_cpu)
		return -ENOMEM;
	memset(m->kmsg_fb_cpu, 0, m->kmsg_fb_size);

	dev_info(dev, "msm7x30_mddi kmsg fb %u x %u RGB565 @ %pad (%zu B)\n",
		 m->width, m->height, &m->kmsg_fb_dma, m->kmsg_fb_size);

	/* Arm autoflush. After this any printk() from process context
	 * paints into the kmsg fb. */
	WRITE_ONCE(g_kmsg_owner, m);

	/* Initial paint -- captures everything in the kmsg ring up to now. */
	msm_fb_flush_panel();
	return 0;
}

/*
 * Disarm the autoflush hook and free the kmsg framebuffer. Called from
 * the DRM pipe just before it commits its first frame -- after this
 * point the panel scans from the DRM GEM buffer instead of ours.
 */
void msm7x30_mddi_kmsg_release(struct msm7x30_mddi *m)
{
	struct device *dev = m->dev;

	if (READ_ONCE(g_kmsg_owner) != m)
		return;
	WRITE_ONCE(g_kmsg_owner, NULL);

	if (m->kmsg_fb_cpu) {
		dma_free_wc(dev, m->kmsg_fb_size,
			    m->kmsg_fb_cpu, m->kmsg_fb_dma);
		m->kmsg_fb_cpu = NULL;
		m->kmsg_fb_size = 0;
		m->kmsg_fb_dma = 0;
	}
	dev_info(dev, "msm7x30_mddi kmsg console released\n");
}
