// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDP4 + MDDI placeholder console driver.
 *
 * Probes the MDP4 register block, programs the overlay pipe for the attached
 * MDDI command-mode panel, and allocates a write-combine DMA buffer. A
 * standalone late_initcall then renders the tail of the kernel log into that
 * buffer and pushes one frame to the panel through the MDP4 overlay pipe ->
 * OVLP0 kick -> DMA_P -> MDDI host -> panel chain. The same render is also
 * exported through msm_fb_flush_panel() so the L6 initcall trace in
 * init/main.c can refresh the panel after each device_initcall -- on a hang,
 * the bottom line names the wedging driver.
 *
 * We deliberately do NOT register an fbdev surface. fbcon's takeover during
 * register_framebuffer() wedges the single-core init thread, which blocks
 * every later initcall; the whole boot stalls before late_initcall ever runs.
 * Rendering from a late_initcall instead is enough for a kmsg console while we
 * bring up the rest of the platform.
 *
 * Assumes the bootloader (HBOOT) has already brought up clocks, regulators,
 * the MDDI link and the panel init sequence; this driver only programs the
 * MDP4 overlay pipe and kicks the overlay processor.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/font.h>
#include <linux/hardirq.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/io.h>
#include <linux/kmsg_dump.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "mdp4.h"
#include "mdp4_hw.h"

#define MSM_FB_DEFAULT_WIDTH	480
#define MSM_FB_DEFAULT_HEIGHT	800
#define MSM_FB_BPP		2	/* RGB565 */

struct msm_fb {
	struct msm_mdp4		mdp4;
	void			*fb_cpu;
	dma_addr_t		fb_dma;
	size_t			fb_size;
	u32			width, height, stride;
};

/* The probed device, rendered by the late_initcall and the L6 flush hook. */
static struct msm_fb *g_msm_fb;

/*
 * Current paging position in the rendered tail, measured in lines back from
 * the newest entry. 0 = live tail; increment on VOLUMEUP, decrement on
 * VOLUMEDOWN. Persists across autoflush renders so the user's view sticks
 * until they explicitly page back to the tail.
 */
static atomic_t g_msm_fb_scroll = ATOMIC_INIT(0);
#define MSM_FB_PAGE_LINES	20

/*
 * Draw one string at *cyp (advancing rows), wrapping across rows. White
 * VGA-8x16 glyphs on black -- enough for a bring-up kmsg console.
 */
static void msm_fb_draw_str(struct msm_fb *fb, const struct font_desc *font,
			    int cols, int rows, int *cyp, const char *s)
{
	u16 *fbp = fb->fb_cpu;
	int cx, col = 0;

	for (cx = 0; s[cx] && *cyp < rows; cx++) {
		const u8 *g = (const u8 *)font->data + (u8)s[cx] * font->height;
		int px = col * font->width;
		int py = *cyp * font->height;
		int r, c;

		for (r = 0; r < font->height; r++)
			for (c = 0; c < font->width; c++)
				fbp[(py + r) * fb->width + px + c] =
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
 * Dump the TAIL of the kernel log (the most recent records) to the panel in
 * a single MDP4 kick, line-wrapped. Rendering the tail rather than the head
 * means the printks emitted just before this call -- including the per-L6
 * trace lines from init/main.c -- land on the page.
 */
static void msm_fb_console_dump(struct msm_fb *fb, const char *header)
{
	const struct font_desc *font = &font_vga_8x16;
	/*
	 * Larger snapshot window so the tail can carry prints from earlier
	 * initcall levels (L4 subsys_initcall prints from qcom_smem /
	 * qcom_smd live for noticeably longer here). off[] grows proportionally
	 * because each line is typically 30-80 bytes; 2048 entries comfortably
	 * accommodates 16 KiB of formatted records.
	 */
	static char buf[16384];
	static int off[2048];
	struct kmsg_dump_iter iter;
	size_t buflen = 0;
	int cols, rows, cy = 0;
	int nlines = 0, start, used, i;

	if (!fb->fb_cpu)
		return;

	memset(fb->fb_cpu, 0, fb->fb_size);
	cols = fb->width / font->width;
	rows = fb->height / font->height;

	kmsg_dump_rewind(&iter);
	kmsg_dump_get_buffer(&iter, false, buf, sizeof(buf), &buflen);
	if (buflen >= sizeof(buf))
		buflen = sizeof(buf) - 1;
	buf[buflen] = '\0';

	/*
	 * Substring allow-list -- a grep-like filter that keeps the panel
	 * focused on the lines we actually care about during bring-up. The
	 * autoflush kmsg snapshot is bounded (16 KiB / 2048 line offsets) so
	 * filtering buys us a much higher signal-to-noise ratio than
	 * just rendering everything.
	 *
	 * Edit this list as the bisection focus shifts. To temporarily get
	 * every line back, comment out the keep-check in the splitter loop
	 * below.
	 */
	{
		static const char * const keep[] = {
			/*
			 * Diagnostic mode: widen the keep-list to surface USB
			 * stack progress and MDDI host probe traces on the
			 * panel so we can see what's happening between
			 * "qconcrpc bound" and chipidea/g_serial coming up.
			 * Narrow back to msm7x30-status only once the
			 * placeholder+DRM coexistence is stable.
			 */
			"msm7x30-status",
			"qconcrpc",
			"hsusb",
			"ci_hdrc",
			"gadget",
			"udc",
			"g_serial",
			"MDDI",
			"mddi_host",
			"msm_fb",
			"fail", "FAIL",
			"WARN", "WARNING",
			"BUG", "panic",
		};
		static const char * const drop[] = {
		};
		size_t line_start = 0;
		size_t k;

		for (i = 0; i <= (int)buflen &&
			    nlines < (int)ARRAY_SIZE(off); i++) {
			bool dropped = false;

			if (i < (int)buflen && buf[i] != '\n')
				continue;
			if (i < (int)buflen)
				buf[i] = '\0';
			for (k = 0; k < ARRAY_SIZE(drop); k++) {
				if (strstr(buf + line_start, drop[k])) {
					dropped = true;
					break;
				}
			}
			if (!dropped) {
				for (k = 0; k < ARRAY_SIZE(keep); k++) {
					if (strstr(buf + line_start, keep[k])) {
						off[nlines++] = line_start;
						break;
					}
				}
			}
			line_start = i + 1;
		}
	}

	/*
	 * Apply the user-controlled scroll offset (vol up = older, vol down =
	 * newer). When > 0 we shift the virtual "newest" line back by
	 * @scroll, then run the same tail walk -- so paging keeps showing one
	 * screen-full at a time, just earlier in the log.
	 *
	 * Auto-flush keeps re-rendering at the SAME offset, so a paged view
	 * doesn't snap back to the live tail when fresh prints come in. The
	 * header has "[+N]" appended below so the operator knows they're off
	 * the live view.
	 */
	{
		int scroll = atomic_read(&g_msm_fb_scroll);
		int newest = nlines - scroll;

		if (newest < 1)
			newest = 1;

		start = newest;
		used = 0;
		while (start > 0) {
			int slen = strlen(buf + off[start - 1]);
			int srows = slen ? (slen + cols - 1) / cols : 1;

			if (used + srows > rows - 1)
				break;
			used += srows;
			start--;
		}

		if (scroll > 0) {
			static char header_paged[80];

			scnprintf(header_paged, sizeof(header_paged),
				  "%s [+%d]", header, scroll);
			msm_fb_draw_str(fb, font, cols, rows, &cy, header_paged);
		} else {
			msm_fb_draw_str(fb, font, cols, rows, &cy, header);
		}
		for (i = start; i < newest && cy < rows; i++)
			msm_fb_draw_str(fb, font, cols, rows, &cy, buf + off[i]);
	}

	wmb();
	mdp4_overlay_update_lcd(&fb->mdp4, fb->fb_dma, fb->stride,
				fb->width, fb->height);
	mdp4_mddi_overlay_kickoff(&fb->mdp4);
}

/*
 * Strong override of init/main.c's weak panel-flush hook. pr_info_flush() in
 * <linux/pr_info_flush.h> calls this after each printk, and the L6 initcall
 * trace in do_initcall_level() invokes pr_info_flush() before every
 * device_initcall -- so the last successfully-traced symbol name remains on
 * the panel when the init thread hangs inside a probe.
 *
 * When CONFIG_MSM7X30_PRINTK_AUTOFLUSH=y this is also called from the tail of
 * vprintk_emit() so every kmsg line is mirrored to the panel. Safety contract:
 *   - in_interrupt() / NMI / IRQs-disabled: bail. The MDP4 kickoff polls
 *     OVERLAY0_DONE for up to ~100 ms, which is lethal in an IRQ handler.
 *   - Recursion: dev_dbg() calls inside the dump path would otherwise
 *     re-enter (with autoflush=y). atomic_xchg() turns that into a fast
 *     "already rendering, drop this one" no-op.
 */
void msm_fb_flush_panel(void)
{
	static atomic_t rendering = ATOMIC_INIT(0);

	if (!g_msm_fb)
		return;

	if (in_interrupt() || irqs_disabled() || in_nmi())
		return;

	if (atomic_xchg(&rendering, 1))
		return;
	msm_fb_console_dump(g_msm_fb, "MSM7x30 boot log (L6 trace):");
	atomic_set(&rendering, 0);
}

/*
 * Read framebuffer geometry from the MDP DT node's "width"/"height"
 * properties. Optional -- defaults to 480x800 RGB565 if not present.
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
	 * Touch NO clock registers: on MSM7x30 clock ownership is modem-granted
	 * and only readable by the apps; writing an enable for a modem-owned
	 * clock AXI-faults. HBOOT had the MDP running to paint the splash and
	 * clk_ignore_unused keeps its clocks alive, so just read VERSION.
	 */
	dev_info(dev, "MDP4 HW_VERSION = 0x%08x\n",
		 mdp4_read(&fb->mdp4, REG_MDP4_VERSION));

	/*
	 * Minimum MDP4 hw_init -- port of cyanogen mdp4_hw_init(): EBI2 portmap
	 * (so MDP can DMA out of EBI-mapped RAM), DISP_INTF_SEL = MDDI primary,
	 * max read pending = 3. Enable the per-frame DONE interrupts so
	 * INTR_STATUS latches them for the kickoff's poll-and-clear.
	 */
	mdp4_write(&fb->mdp4, REG_MDP4_PORTMAP_MODE,   MDP4_PORTMAP_MODE_EBI2);
	mdp4_write(&fb->mdp4, REG_MDP4_DISP_INTF_SEL,  MDP4_DISP_INTF_MDDI_PRIMARY);
	mdp4_write(&fb->mdp4, REG_MDP4_RD_REQ,         MDP4_RD_REQ_3PENDING);
	mdp4_write(&fb->mdp4, REG_MDP4_INTR_ENABLE,
		   MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE);

	/*
	 * Wake the MDDI link and disable auto-hibernation. (CMD reg 0x0000:
	 * LINK_ACTIVE=0x0900, HIBERNATE|0=0x0300.)
	 *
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

	platform_set_drvdata(pdev, fb);
	g_msm_fb = fb;

	dev_info(dev, "%ux%u RGB565 @ %pad over MDP4/MDDI (no fbdev)\n",
		 fb->width, fb->height, &fb->fb_dma);

	return 0;
}

static void msm_fb_remove(struct platform_device *pdev)
{
	struct msm_fb *fb = platform_get_drvdata(pdev);

	g_msm_fb = NULL;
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

/*
 * Hand-off to a real display driver. The placeholder console claims the
 * MDP register window + a CMA framebuffer at subsys_initcall time; a real
 * display driver (DRM-tiny msm7x30_mddi) probing at late_initcall calls
 * msm_fb_unload() so the placeholder releases those resources before the
 * real driver claims them and reprograms the MDP4 readout pointer.
 *
 * Implemented via platform_driver_unregister(): walking the registered
 * platform_driver back off the bus invokes msm_fb_remove() on the bound
 * platform_device, which runs the devm cleanup chain (devm_ioremap
 * release, request_mem_region release, dma_free_wc on the CMA buffer).
 * Idempotent -- safe to call when no placeholder probe ever happened.
 *
 * Strong override of the weak no-op in init/main.c so DRM-tiny can call
 * it unconditionally without depending on CONFIG_FB_MSM7X30.
 */
static atomic_t msm_fb_unloaded = ATOMIC_INIT(0);

void mddi_host_unload(void);	/* drivers/video/fbdev/msm/mddi_host.c */

void msm_fb_unload(void)
{
	if (atomic_xchg(&msm_fb_unloaded, 1))
		return;	/* already torn down */

	pr_info("msm_fb: handing off to real display driver\n");

	/*
	 * One last snapshot of the kmsg tail to the panel before we tear
	 * down. After this point g_msm_fb goes NULL and msm_fb_flush_panel()
	 * becomes a no-op -- if the real display driver's probe hangs after
	 * msm_fb_unload(), the last frame we painted here is what stays on
	 * screen. msm_fb_flush_panel() handles its own atomic re-entry
	 * guard and is safe to call here from process context.
	 */
	msm_fb_flush_panel();

	platform_driver_unregister(&msm_fb_driver);
	/* g_msm_fb cleared by msm_fb_remove() during the unregister. */

	/* Also release the MDDI host's claim so DRM can map mddi@ad600000. */
	mddi_host_unload();

	pr_info("msm_fb: unload complete (placeholder MDP/MDDI released)\n");
}
EXPORT_SYMBOL_GPL(msm_fb_unload);

/*
 * Register at subsys_initcall (level 4) so the MDP hardware is set up early --
 * the late_initcall render below depends on g_msm_fb being populated by then.
 */
static int __init msm_fb_driver_init(void)
{
	return platform_driver_register(&msm_fb_driver);
}
subsys_initcall(msm_fb_driver_init);

/*
 * late_initcall (level 7) render: with the VIC delivering the tick and the
 * device_initcall trace flushing on each L6 driver, the boot now reaches L7
 * and this writes the current kmsg tail to the panel as a kmsg console.
 */
static int __init msm_fb_late_render(void)
{
	if (g_msm_fb)
		msm_fb_console_dump(g_msm_fb, "MSM7x30 boot log (late_initcall):");
	return 0;
}
late_initcall(msm_fb_late_render);

/*
 * Vol up/down pager input glue. Listens on every input device exposing
 * EV_KEY and reacts only to KEY_VOLUMEUP / KEY_VOLUMEDOWN. The input
 * handler runs in process or softirq context depending on the source;
 * defer the render to a workqueue so msm_fb_console_dump (which can
 * busy-poll OVERLAY0_DONE for up to 100 ms) always runs in safe context.
 */
static struct work_struct g_msm_fb_pager_work;

static void msm_fb_pager_work_fn(struct work_struct *w)
{
	if (g_msm_fb)
		msm_fb_console_dump(g_msm_fb,
				    "MSM7x30 boot log (L6 trace):");
}

static void msm_fb_input_event(struct input_handle *handle, unsigned int type,
			       unsigned int code, int value)
{
	int v;

	/* Only react on key-down; ignore repeats and releases. */
	if (type != EV_KEY || value != 1)
		return;

	if (code == KEY_VOLUMEUP) {
		atomic_add(MSM_FB_PAGE_LINES, &g_msm_fb_scroll);
	} else if (code == KEY_VOLUMEDOWN) {
		v = atomic_read(&g_msm_fb_scroll) - MSM_FB_PAGE_LINES;
		if (v < 0)
			v = 0;
		atomic_set(&g_msm_fb_scroll, v);
	} else {
		return;
	}

	schedule_work(&g_msm_fb_pager_work);
}

static int msm_fb_input_connect(struct input_handler *handler,
				struct input_dev *dev,
				const struct input_device_id *id)
{
	struct input_handle *handle;
	int err;

	handle = kzalloc(sizeof(*handle), GFP_KERNEL);
	if (!handle)
		return -ENOMEM;

	handle->dev = dev;
	handle->handler = handler;
	handle->name = "msm_fb_pager";

	err = input_register_handle(handle);
	if (err)
		goto err_free;
	err = input_open_device(handle);
	if (err)
		goto err_unregister;

	pr_info("msm_fb_pager: bound to input device '%s' (phys=%s)\n",
		dev->name ?: "(unnamed)", dev->phys ?: "(no phys)");
	return 0;

err_unregister:
	input_unregister_handle(handle);
err_free:
	kfree(handle);
	return err;
}

static void msm_fb_input_disconnect(struct input_handle *handle)
{
	input_close_device(handle);
	input_unregister_handle(handle);
	kfree(handle);
}

static const struct input_device_id msm_fb_input_ids[] = {
	{
		.flags = INPUT_DEVICE_ID_MATCH_EVBIT,
		.evbit = { BIT_MASK(EV_KEY) },
	},
	{ },
};

static struct input_handler msm_fb_input_handler = {
	.event		= msm_fb_input_event,
	.connect	= msm_fb_input_connect,
	.disconnect	= msm_fb_input_disconnect,
	.name		= "msm_fb_pager",
	.id_table	= msm_fb_input_ids,
};

static int __init msm_fb_pager_init(void)
{
	INIT_WORK(&g_msm_fb_pager_work, msm_fb_pager_work_fn);
	return input_register_handler(&msm_fb_input_handler);
}
late_initcall(msm_fb_pager_init);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDP4 + MDDI placeholder console driver");
MODULE_LICENSE("GPL");
