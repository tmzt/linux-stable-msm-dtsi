// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDDI host driver — bring-up minimum.
 *
 * Trusts HBOOT to have brought the MDDI link, PAD/drive registers, RTD
 * calibration and panel init up. This driver just maps the MDDI register
 * window, optionally re-pokes LINK_ACTIVE in case the link auto-hibernated,
 * and spawns child panel platform devices via of_platform_populate().
 *
 * Full link reinit, command-FIFO-based remote_write/remote_read and
 * IRQ handling are deliberately out of scope for v1 and land in
 * follow-on commits as needed.
 *
 * The LINK_ACTIVE / hibernation handling and register layout follow
 * drivers/video/msm/mddi.c in the downstream MSM7x30 kernel:
 *   Copyright (C) 2007 Google Incorporated
 *   Copyright (C) 2007 QUALCOMM Incorporated
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fb.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include "mddi_host.h"

#define MDDI_FB_W	480
#define MDDI_FB_H	800
#define MDDI_FB_BPP	2			/* RGB565 */
#define MDDI_FB_CHUNK	64			/* rows per VIDEO_STREAM packet */
#define MDDI_FB_FLUSH_MS 20			/* coalescing window */

struct mddi_fb {
	struct mddi_host	*host;
	struct fb_info		*info;
	void			*cpu;		/* fbcon writes here (WC) */
	dma_addr_t		dma;		/* bus addr of @cpu */
	struct mddi_vstream_llentry *ll;	/* reused per chunk */
	dma_addr_t		ll_dma;

	/* Coalesced flush: draw ops mark a dirty row range; one deferred
	 * worker pushes the union. fbcon's full-screen redraw fires dozens
	 * of per-row draws, and pushing each one synchronously floods/wedges
	 * the MDDI link-list engine — coalescing collapses that to a single
	 * push per refresh window, which is the access pattern we know works. */
	struct delayed_work	flush_work;
	spinlock_t		dirty_lock;
	u32			dirty_y0, dirty_y1;	/* [y0, y1) */
	bool			dirty;
};

/*
 * MSM7x30 BRING-UP — DO NOT COMMIT
 * Minimal CPU-driven MDDI register-access write: build a single
 * link-list entry + register-access packet in coherent memory, point
 * PRI_PTR at it, poll for PRI_LINK_LIST_DONE. @reg is the panel MDDI
 * register address (DCS command << 8); @val is the one-dword payload.
 * Used to send DCS 0x21 (INVON) as a proof the command path works.
 */
static int mddi_cmd_write(struct mddi_host *host, u32 reg, u32 val)
{
	struct mddi_llentry *ll;
	dma_addr_t ll_dma;
	int timeout;

	ll = dma_alloc_coherent(host->dev, sizeof(*ll), &ll_dma, GFP_KERNEL);
	if (!ll)
		return -ENOMEM;

	memset(ll, 0, sizeof(*ll));
	ll->flags		= 1;
	ll->header_count	= 14;
	ll->data_count		= 4;
	ll->data		= ll_dma + offsetof(struct mddi_llentry, reg_data);
	ll->next		= 0;
	ll->length		= 14 + 4;
	ll->type		= MDDI_TYPE_REGISTER_ACCESS;
	ll->client_id		= 0;
	ll->read_write_info	= MDDI_RW_WRITE | 1;	/* 1 dword */
	ll->register_address	= reg;
	ll->reg_data		= val;
	wmb();

	mddi_write(host, MDDI_PRI_PTR, ll_dma);

	for (timeout = 0; timeout < 2000; timeout++) {
		if (mddi_read(host, MDDI_STAT) & MDDI_STAT_PRI_LINK_LIST_DONE)
			break;
		udelay(50);
	}

	dev_info(host->dev, "mddi_cmd_write reg=0x%04x val=0x%02x STAT=0x%08x %s\n",
		 reg, val, mddi_read(host, MDDI_STAT),
		 timeout < 2000 ? "done" : "TIMEOUT");

	dma_free_coherent(host->dev, sizeof(*ll), ll, ll_dma);
	return 0;
}

/*
 * MSM7x30 BRING-UP — DO NOT COMMIT
 * Bulk register write: register-access packet whose data field points
 * at a separate DMA buffer of @nr_bytes. Used for the panel memory
 * write (DCS 0x2C => reg 0x2C00) to push pixel data into panel RAM.
 * @data must be a DMA-coherent buffer; @data_dma its bus address.
 */
static int mddi_cmd_write_buf(struct mddi_host *host, u32 reg,
			      dma_addr_t data_dma, u32 nr_bytes)
{
	struct mddi_llentry *ll;
	dma_addr_t ll_dma;
	int timeout;

	ll = dma_alloc_coherent(host->dev, sizeof(*ll), &ll_dma, GFP_KERNEL);
	if (!ll)
		return -ENOMEM;

	memset(ll, 0, sizeof(*ll));
	ll->flags		= 1;
	ll->header_count	= 14;
	ll->data_count		= nr_bytes;
	ll->data		= data_dma;
	ll->next		= 0;
	ll->length		= 14 + nr_bytes;
	ll->type		= MDDI_TYPE_REGISTER_ACCESS;
	ll->client_id		= 0;
	ll->read_write_info	= MDDI_RW_WRITE | (nr_bytes / 4);
	ll->register_address	= reg;
	wmb();

	mddi_write(host, MDDI_PRI_PTR, ll_dma);

	for (timeout = 0; timeout < 100000; timeout++) {
		if (mddi_read(host, MDDI_STAT) & MDDI_STAT_PRI_LINK_LIST_DONE)
			break;
		udelay(50);
	}

	dev_info(host->dev, "mddi_cmd_write_buf reg=0x%04x %u bytes STAT=0x%08x %s\n",
		 reg, nr_bytes, mddi_read(host, MDDI_STAT),
		 timeout < 100000 ? "done" : "TIMEOUT");

	dma_free_coherent(host->dev, sizeof(*ll), ll, ll_dma);
	return 0;
}

struct mddi_host *mddi_host_from_dev(struct device *dev)
{
	return dev_get_drvdata(dev);
}

/*
 * Port of downstream mddi_init_registers() — programs MDDI host
 * timing/PAD/drive registers, kicks the link active. Mirrors
 * drivers/video/msm/mddi.c mddi_init_registers() (Code Aurora Forum).
 *
 * We skip the interrupt-based completion waits (the downstream uses
 * MDDI_INT_NO_CMD_PKTS_PEND) and just udelay() small amounts; that's
 * enough for a one-shot init on the boot path.
 */
static void mddi_host_init_registers(struct mddi_host *host)
{
	mddi_write(host, MDDI_VERSION, 0x0001);
	mddi_write(host, MDDI_BPS, MDDI_HOST_BYTES_PER_SUBFRAME);
	mddi_write(host, MDDI_SPM, 0x0003);
	mddi_write(host, MDDI_TA1_LEN, 0x0005);
	mddi_write(host, MDDI_TA2_LEN, MDDI_HOST_TA2_LEN);
	mddi_write(host, MDDI_DISP_WAKE, 0x003c);
	mddi_write(host, MDDI_REV_RATE_DIV, MDDI_HOST_REV_RATE_DIV);

	mddi_write(host, MDDI_REV_SIZE, MDDI_REV_BUFFER_SIZE);
	mddi_write(host, MDDI_REV_ENCAP_SZ, MDDI_MAX_REV_PKT_SIZE);

	/* Disable periodic rev encap */
	mddi_write(host, MDDI_CMD, MDDI_CMD_PERIODIC_REV_ENCAP);
	udelay(50);

	if (mddi_read(host, MDDI_PAD_CTL) == 0) {
		/* Turn on band gap first, wait 5us, then full PAD */
		mddi_write(host, MDDI_PAD_CTL, 0x08000);
		udelay(5);
	}
	mddi_write(host, MDDI_PAD_CTL, 0xa850f);

	/* MSM7x30-specific PAD / drive tuning (HBOOT may have set these
	 * already, but reasserting is harmless). */
	mddi_write(host, MDDI_DRIVE_HI, 0x00c8);
	mddi_write(host, MDDI_DRIVE_LO, 0x0050);
	mddi_write(host, MDDI_PAD_IO_CTL, 0x00320000);
	mddi_write(host, MDDI_PAD_CAL, 0x00220020);

	mddi_write(host, MDDI_DRIVER_START_CNT, 0x60006);

	mddi_write(host, MDDI_CMD, MDDI_CMD_DISP_IGNORE);
	udelay(50);
}

/*
 * MSM7x30 BRING-UP — DO NOT COMMIT
 * Push @npix RGB565 pixels (from coherent buffer @data_dma) to the
 * panel window [0,@y0]..[479,@y1] via a VIDEO_STREAM packet. This is
 * the packet type the MDP normally generates in hardware; the panel
 * writes the pixels straight into its RAM at the given window.
 */
static int mddi_video_write(struct mddi_host *host, dma_addr_t data_dma,
			    u32 npix, u16 y0, u16 y1)
{
	struct mddi_vstream_llentry *ll;
	dma_addr_t ll_dma;
	int timeout;

	ll = dma_alloc_coherent(host->dev, sizeof(*ll), &ll_dma, GFP_KERNEL);
	if (!ll)
		return -ENOMEM;

	memset(ll, 0, sizeof(*ll));
	ll->flags		= 1;
	ll->header_count	= 26;		/* length..parameter_crc */
	ll->data_count		= npix * 2;	/* RGB565 */
	ll->data		= data_dma;
	ll->next		= 0;
	ll->length		= 26 + npix * 2;
	ll->type		= MDDI_TYPE_VIDEO_STREAM;
	ll->client_id		= 0;
	ll->video_data_format_descriptor = MDDI_VDO_FMT_RGB565;
	ll->pixel_data_attributes	 = MDDI_VDO_ATTR_PRIM;
	ll->x_left_edge		= 0;
	ll->y_top_edge		= y0;
	ll->x_right_edge	= 479;
	ll->y_bottom_edge	= y1;
	ll->x_start		= 0;
	ll->y_start		= y0;
	ll->pixel_count		= npix;
	ll->parameter_crc	= 0;	/* host computes */
	wmb();

	mddi_write(host, MDDI_PRI_PTR, ll_dma);

	for (timeout = 0; timeout < 100000; timeout++) {
		if (mddi_read(host, MDDI_STAT) & MDDI_STAT_PRI_LINK_LIST_DONE)
			break;
		udelay(50);
	}

	dev_info(host->dev, "mddi_video_write %u px rows %u..%u STAT=0x%08x %s\n",
		 npix, y0, y1, mddi_read(host, MDDI_STAT),
		 timeout < 100000 ? "done" : "TIMEOUT");

	dma_free_coherent(host->dev, sizeof(*ll), ll, ll_dma);
	return 0;
}

/* Push one chunk (rows y0..y1) of the framebuffer via a VIDEO_STREAM
 * packet, reusing the pre-allocated llentry. The pixel data is the
 * framebuffer itself (WC-coherent), so we just point at the row offset. */
static void mddi_fb_push_chunk(struct mddi_fb *fb, u16 y0, u16 rows)
{
	struct mddi_vstream_llentry *ll = fb->ll;
	u32 npix = rows * MDDI_FB_W;
	int timeout;

	ll->flags		= 1;
	ll->header_count	= 26;
	ll->data_count		= npix * MDDI_FB_BPP;
	ll->data		= fb->dma + (u32)y0 * MDDI_FB_W * MDDI_FB_BPP;
	ll->next		= 0;
	ll->reserved		= 0;
	ll->length		= 26 + npix * MDDI_FB_BPP;
	ll->type		= MDDI_TYPE_VIDEO_STREAM;
	ll->client_id		= 0;
	ll->video_data_format_descriptor = MDDI_VDO_FMT_RGB565;
	ll->pixel_data_attributes	 = MDDI_VDO_ATTR_PRIM;
	ll->x_left_edge		= 0;
	ll->y_top_edge		= y0;
	ll->x_right_edge	= MDDI_FB_W - 1;
	ll->y_bottom_edge	= y0 + rows - 1;
	ll->x_start		= 0;
	ll->y_start		= y0;
	ll->pixel_count		= npix;
	ll->parameter_crc	= 0;
	wmb();

	mddi_write(fb->host, MDDI_PRI_PTR, fb->ll_dma);
	/* Wait for the link-list DMA to finish before the next push reuses the
	 * llentry / rewrites PRI_PTR. DONE latches in ~1-2ms; bound at ~200ms. */
	for (timeout = 0; timeout < 10000; timeout++) {
		if (mddi_read(fb->host, MDDI_STAT) & MDDI_STAT_PRI_LINK_LIST_DONE)
			break;
		udelay(20);
	}
	/* Re-arm: clear the latched done interrupt (write-1-to-clear), matching
	 * the downstream IRQ handler. Without this the completion stays latched
	 * and the NEXT PRI_PTR submit isn't accepted — only the first push after
	 * HBOOT lands fully and every later push lands a fragment. */
	mddi_write(fb->host, MDDI_INT, MDDI_INT_PRI_LINK_LIST_DONE);
}

/* Push a span of full-width rows [y0, y0+rows) to the panel, split into
 * VIDEO_STREAM packets of at most MDDI_FB_CHUNK rows (the 16-bit pixel/
 * byte-count fields in the packet header cap how many fit at once). The
 * pixel data is contiguous in the framebuffer because we always push full
 * rows, so each chunk just points at the right row offset. */
static void mddi_fb_flush_rows(struct mddi_fb *fb, u32 y0, u32 rows)
{
	u32 y, end;

	if (y0 >= MDDI_FB_H)
		return;
	end = min_t(u32, y0 + rows, MDDI_FB_H);

	for (y = y0; y < end; y += MDDI_FB_CHUNK)
		mddi_fb_push_chunk(fb, y, min_t(u32, MDDI_FB_CHUNK, end - y));
}

/* Push the accumulated dirty row range as a single coalesced flush. */
static void mddi_fb_flush_work(struct work_struct *w)
{
	struct mddi_fb *fb = container_of(to_delayed_work(w),
					  struct mddi_fb, flush_work);
	unsigned long flags;
	u32 y0, y1;

	spin_lock_irqsave(&fb->dirty_lock, flags);
	if (!fb->dirty) {
		spin_unlock_irqrestore(&fb->dirty_lock, flags);
		return;
	}
	y0 = fb->dirty_y0;
	y1 = fb->dirty_y1;
	fb->dirty = false;
	spin_unlock_irqrestore(&fb->dirty_lock, flags);

	mddi_fb_flush_rows(fb, y0, y1 - y0);
}

/* Expand the dirty row range and (re)arm the coalescing worker. */
static void mddi_fb_mark_dirty(struct mddi_fb *fb, u32 y0, u32 rows)
{
	u32 y1 = min_t(u32, y0 + rows, MDDI_FB_H);
	unsigned long flags;

	if (y0 >= MDDI_FB_H)
		return;

	spin_lock_irqsave(&fb->dirty_lock, flags);
	if (!fb->dirty || y0 < fb->dirty_y0)
		fb->dirty_y0 = y0;
	if (!fb->dirty || y1 > fb->dirty_y1)
		fb->dirty_y1 = y1;
	fb->dirty = true;
	spin_unlock_irqrestore(&fb->dirty_lock, flags);

	schedule_delayed_work(&fb->flush_work,
			      msecs_to_jiffies(MDDI_FB_FLUSH_MS));
}

/*
 * fbcon draws by calling these ops on the fb_info. We let the standard
 * cfb_* helpers render into our buffer, then mark the touched rows dirty.
 * A deferred worker coalesces a burst of draws into one MDDI push.
 */
static void mddi_fb_fillrect(struct fb_info *info, const struct fb_fillrect *r)
{
	cfb_fillrect(info, r);
	mddi_fb_mark_dirty(info->par, r->dy, r->height);
}

static void mddi_fb_copyarea(struct fb_info *info, const struct fb_copyarea *a)
{
	cfb_copyarea(info, a);
	mddi_fb_mark_dirty(info->par, a->dy, a->height);
}

static void mddi_fb_imageblit(struct fb_info *info, const struct fb_image *img)
{
	cfb_imageblit(info, img);
	mddi_fb_mark_dirty(info->par, img->dy, img->height);
}

static const struct fb_fix_screeninfo mddi_fb_fix = {
	.id		= "msm7x30-mddi",
	.type		= FB_TYPE_PACKED_PIXELS,
	.visual		= FB_VISUAL_TRUECOLOR,
	.accel		= FB_ACCEL_NONE,
	.line_length	= MDDI_FB_W * MDDI_FB_BPP,
};

static const struct fb_var_screeninfo mddi_fb_var = {
	.xres = MDDI_FB_W, .yres = MDDI_FB_H,
	.xres_virtual = MDDI_FB_W, .yres_virtual = MDDI_FB_H,
	.bits_per_pixel = 16,
	.red   = { .offset = 11, .length = 5 },
	.green = { .offset =  5, .length = 6 },
	.blue  = { .offset =  0, .length = 5 },
	.activate = FB_ACTIVATE_NOW,
	.vmode = FB_VMODE_NONINTERLACED,
};

/* No hardware cursor. Returning success here makes bit_cursor() skip the
 * generic soft_cursor() blit (and the flush it would trigger) — we don't
 * need a cursor for a boot console, and it keeps the console-switch redraw
 * out of our push path. */
static int mddi_fb_cursor(struct fb_info *info, struct fb_cursor *cursor)
{
	return 0;
}

static const struct fb_ops mddi_fb_ops = {
	.owner = THIS_MODULE,
	__FB_DEFAULT_IOMEM_OPS_RDWR,
	.fb_fillrect	= mddi_fb_fillrect,
	.fb_copyarea	= mddi_fb_copyarea,
	.fb_imageblit	= mddi_fb_imageblit,
	.fb_cursor	= mddi_fb_cursor,
	__FB_DEFAULT_IOMEM_OPS_MMAP,
};

/* Allocate the framebuffer, register it for fbcon, start the push thread. */
static int mddi_fb_init(struct mddi_host *host)
{
	struct device *dev = host->dev;
	size_t size = MDDI_FB_W * MDDI_FB_H * MDDI_FB_BPP;
	struct mddi_fb *fb;

	fb = devm_kzalloc(dev, sizeof(*fb), GFP_KERNEL);
	if (!fb)
		return -ENOMEM;
	fb->host = host;
	spin_lock_init(&fb->dirty_lock);
	INIT_DELAYED_WORK(&fb->flush_work, mddi_fb_flush_work);

	dma_set_coherent_mask(dev, DMA_BIT_MASK(32));
	fb->cpu = dma_alloc_wc(dev, size, &fb->dma, GFP_KERNEL);
	if (!fb->cpu)
		return -ENOMEM;

	fb->ll = dma_alloc_coherent(dev, sizeof(*fb->ll), &fb->ll_dma, GFP_KERNEL);
	if (!fb->ll)
		return -ENOMEM;

	/*
	 * NOTE: pixel push does NOT go through the MDDI host PRI_PTR link-list.
	 * PRI_PTR is a command channel (register read/write) — it lands exactly
	 * one pixel frame after HBOOT init and nothing after. Pixels go through
	 * the MDP4 (msm_fb.c: overlay pipe -> OVLP0 kick -> DMA_P -> MDDI). The
	 * push helpers / fb_ops below are retained for the fbcon damage path.
	 */
	return 0;
}

static int mddi_host_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mddi_host *host;
	u32 stat;
	int ret;

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->dev = dev;
	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return dev_err_probe(dev, PTR_ERR(host->base),
				     "failed to map MDDI register block\n");


	platform_set_drvdata(pdev, host);

	/* MSM7x30 BRING-UP — DO NOT COMMIT
	 * Touch NO clock registers. On MSM7x30, clock ownership is
	 * granted by HBOOT/modem and merely *read* by the apps; writing
	 * an enable for a clock the modem owns faults the AXI bus. The
	 * MDDI link was driving the splash at hand-off and clk_ignore_unused
	 * keeps HBOOT's clocks running, so just read the VERSION register
	 * and see whether the block is accessible.
	 */
	stat = mddi_read(host, MDDI_VERSION);

	dev_info(dev, "MDDI VERSION = 0x%08x\n", stat);

	/* Wake the link and DISABLE auto-hibernation. Downstream's
	 * mddi_set_auto_hibernate(.., 0) writes MDDI_CMD_HIBERNATE|0 (0x0300):
	 * with auto-hibernate on, the link sleeps during idle gaps and a later
	 * VIDEO_STREAM DMA lands only partially. Keeping it active makes every
	 * push (the fbcon redraw, console updates) land fully. */
	mddi_write(host, MDDI_CMD, MDDI_CMD_LINK_ACTIVE);
	udelay(100);
	mddi_write(host, MDDI_CMD, MDDI_CMD_HIBERNATE);	/* |0 => auto-hib OFF */
	udelay(100);
	dev_info(dev, "MDDI STAT = 0x%08x\n", mddi_read(host, MDDI_STAT));

	ret = mddi_fb_init(host);
	if (ret)
		dev_err(dev, "mddi_fb_init failed: %d\n", ret);

	/* Spawn child panel platform devices declared in the DT subtree. */
	return devm_of_platform_populate(dev);
}

static const struct of_device_id mddi_host_of_match[] = {
	{ .compatible = "qcom,msm7x30-mddi" },
	{ }
};
MODULE_DEVICE_TABLE(of, mddi_host_of_match);

static struct platform_driver mddi_host_driver = {
	.probe	= mddi_host_probe,
	.driver	= {
		.name		= "msm7x30-mddi",
		.of_match_table	= mddi_host_of_match,
	},
};
module_platform_driver(mddi_host_driver);

/*
 * Companion of msm_fb_unload(): release the MDDI host's claim on its
 * register window so a real display driver can devm_of_iomap mddi@ad600000
 * for itself. Idempotent. Called from msm_fb_unload() in msm_fb.c.
 */
static atomic_t mddi_host_unloaded = ATOMIC_INIT(0);

void mddi_host_unload(void)
{
	if (atomic_xchg(&mddi_host_unloaded, 1))
		return;
	platform_driver_unregister(&mddi_host_driver);
}
EXPORT_SYMBOL_GPL(mddi_host_unload);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDDI host driver");
MODULE_LICENSE("GPL");
