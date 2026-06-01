// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDDI simplefb pusher -- single-file background worker.
 *
 * Treats a DT node shaped like a simple-framebuffer (reg + width + height +
 * stride + format) as an unmoving RGB565 surface in memory. On MSM7x30 the
 * MDDI panel is command-mode: pixels live in the panel's internal RAM, NOT
 * in a continuously-scanned framebuffer, so writes to that surface produce
 * no visible change until the MDP4 overlay processor is kicked to push the
 * buffer out the MDDI link.
 *
 * This driver does exactly that and nothing else:
 *   - ioremap MDP4 (0xA3F00000), MDDI host (0xAD600000), and the FB region
 *     described by the DT node.
 *   - Trust HBOOT for the panel/clock/regulator state. Touch no clock
 *     registers (modem-owned, would AXI-fault). HBOOT already painted the
 *     splash at the FB address.
 *   - Wake the MDDI link (LINK_ACTIVE=0x0900, no auto-hibernate=0x0300).
 *   - Program MDP4 once: PORTMAP_MODE EBI2, DISP_INTF_SEL MDDI primary,
 *     RD_REQ=3pending, RGB pipe 1 sourcing from the FB phys address,
 *     OVLP0 mixer pulling RGB1 into stage 0, DMA_P RGB565 + dither.
 *   - Kick the overlay processor periodically from a delayed_work. After
 *     each kick poll OVERLAY0_DONE+DMA_P_DONE then write-1-to-clear.
 *
 * No fbdev surface, no fbcon, no input handler, no panel init -- writers
 * to the FB phys address (either via /dev/mem, an earlier-initialised
 * earlycon-fb, or any other driver that ioremaps it) just see their
 * pixels appear on the panel within ~PUSH_MS.
 *
 * DT shape: a regular simple-framebuffer node lives in /chosen so the
 * mainline simplefb driver and earlycon-fb both bind to it. A separate
 * pusher node under /soc holds a phandle to that framebuffer; this
 * driver matches the pusher node and pulls geometry from the simplefb
 * node it references.
 *
 *   chosen {
 *       stdout-path = &fb0;
 *       fb0: framebuffer@2fd00000 {
 *           compatible = "simple-framebuffer";
 *           reg = <0x2fd00000 (480 * 800 * 2)>;
 *           width = <480>;
 *           height = <800>;
 *           stride = <(480 * 2)>;
 *           format = "r5g6b5";
 *       };
 *   };
 *
 *   soc {
 *       mddi-pusher {
 *           compatible = "qcom,msm7x30-mddi-pusher";
 *           framebuffer = <&fb0>;
 *       };
 *   };
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>

/* MDP4 register block @ 0xA3F00000 ------------------------------------- */
#define MDP4_PHYS			0xA3F00000
#define MDP4_SIZE			0x100000

#define MDP4_VERSION			0x00000
#define MDP4_OVLP0_KICK			0x00004
#define MDP4_DISP_INTF_SEL		0x00038
#define MDP4_INTR_ENABLE		0x00050
#define MDP4_INTR_STATUS		0x00054
#define MDP4_INTR_CLEAR			0x00058
#define MDP4_RD_REQ			0x0004c
#define MDP4_PORTMAP_MODE		0x00070
#define MDP4_MDDI_PARAM_WR_SEL		0x00090
#define MDP4_MDDI_PARAM			0x00094
#define MDP4_MDDI_DATA_XFR		0x00098
#define MDP4_OVERLAY_FLUSH		0x18000

/* OVLP0 mixer */
#define MDP4_OVLP0_CFG			0x10004
#define MDP4_OVLP0_SIZE			0x10008
#define MDP4_OVLP0_BASE_ADDR		0x1000c
#define MDP4_OVLP0_STRIDE		0x10010
#define MDP4_OVLP0_OPMODE		0x10014
#define MDP4_LAYERMIXER_IN_CFG		0x10100

/* DMA_P (primary -> MDDI) */
#define MDP4_DMA_P_CONFIG		0x90000
#define MDP4_DMA_P_SIZE			0x90004
#define MDP4_DMA_P_IBUF_ADDR		0x90008
#define MDP4_DMA_P_IBUF_Y_STRIDE	0x9000c
#define MDP4_DMA_P_OUT_XY		0x90010
#define MDP4_DMA_P_OP_MODE		0x90070

/* RGB pipe 1 */
#define MDP4_RGB1_SRC_SIZE		0x40000
#define MDP4_RGB1_SRC_XY		0x40004
#define MDP4_RGB1_DST_SIZE		0x40008
#define MDP4_RGB1_DST_XY		0x4000c
#define MDP4_RGB1_SRCP0_BASE		0x40010
#define MDP4_RGB1_SRC_YSTRIDE		0x40040
#define MDP4_RGB1_SRC_FORMAT		0x40050
#define MDP4_RGB1_SRC_UNPACK_PATTERN	0x40054
#define MDP4_RGB1_OP_MODE		0x40058

/* Magic values lifted from the downstream MSM7x30 mdp4 driver and the
 * existing in-tree drivers/video/fbdev/msm/ port. See mdp4_hw.h there for
 * derivations. */
#define MDP4_INTR_OVERLAY0_DONE		0x00000001
#define MDP4_INTR_DMA_P_DONE		0x00000010
#define MDP4_DISP_INTF_MDDI_PRIMARY	0x0000000a
#define MDP4_RD_REQ_3PENDING		0x02222
#define MDP4_PORTMAP_MODE_EBI2		0x00000003
#define MDP4_OVLP_CFG_DIRECT_OUT	0x00000001
#define MDP4_FLUSH_MIXER0_RGB1		0x00000011
/* SRC_FORMAT encodes per-component bit depths (5/6/5 + 2 bytes/pixel +
 * 3 unpack elements + no alpha) and is the same value for RGB565 and
 * BGR565 -- only UNPACK_PATTERN distinguishes byte order. */
#define MDP4_RGB_SRC_FORMAT_565		0x4216
/* UNPACK_PATTERN: from mainline drivers/gpu/drm/msm/disp/mdp_format.c
 * (the MDP4 plane code). The 8-bit ELEM0..ELEM3 fields hold component
 * codes: C0_G=0, C1_B=1, C2_R=2, C3_A=3.
 *
 *   DRM_FORMAT_RGB565  -- memory: GGGBBBBB / RRRRRGGG
 *       elements (B, G, R, 0)  ->  0x00020001
 *   DRM_FORMAT_BGR565  -- memory: GGGRRRRR / BBBBBGGG
 *       elements (R, G, B, 0)  ->  0x00010002
 *
 * The legacy downstream value 0x00010204 had 0x04 in ELEM0 which is
 * NOT a valid component code (max 3) -- it was always misencoded; in
 * practice MDP either treats it as "skip" or zeroes the byte. With
 * HBOOT's splash buffer that value produced visibly R<->B-swapped
 * colours, and 0x00010002 (BGR565) produced a B->G channel swap.
 * 0x00020001 (mainline RGB565) is the one that matches the in-memory
 * byte order HBOOT actually writes the splash in.
 */
#define MDP4_RGB_UNPACK_RGB565		0x00020001
/* DMA_P CONFIG: G=6b, B=5b, R=5b + dither (RGB565 to MDDI primary). The
 * common bug is leaving the BPC fields at 0, which emits no pixels. */
#define MDP4_DMA_CONFIG_RGB565		((2 << 0) | (1 << 2) | (1 << 4) | BIT(24))

/* MDDI video-packet descriptor (DT for DMA_P, ld_param=0). */
#define MDDI_VDO_PACKET_PRIM		0xc3
#define MDDI_VDO_PACKET_DESC_RGB565	0x5565

/* MDDI host @ 0xAD600000 ----------------------------------------------- */
#define MDDI_PHYS			0xAD600000
#define MDDI_SIZE			0x1000
#define MDDI_CMD			0x0000
#define MDDI_CMD_LINK_ACTIVE		0x0900
#define MDDI_CMD_HIBERNATE_OFF		0x0300

/* Worker cadence. 33 ms ~= 30 fps. Pixels are pushed only when the worker
 * runs; raise the rate to push faster, lower it to reduce AXI burn. */
#define PUSH_MS				33

#define XY32(x, y)			((((y) & 0xffff) << 16) | ((x) & 0xffff))

struct mddi_push {
	struct device		*dev;
	void __iomem		*mdp4;
	void __iomem		*mddi;
	phys_addr_t		fb_phys;
	resource_size_t		fb_size;
	u32			width, height, stride;
	struct delayed_work	push_work;
};

static inline void mdpw(struct mddi_push *p, u32 reg, u32 val)
{
	writel(val, p->mdp4 + reg);
}

static inline u32 mdpr(struct mddi_push *p, u32 reg)
{
	return readl(p->mdp4 + reg);
}

static void mddi_link_wake(struct mddi_push *p)
{
	/* HBOOT may have left the link in PWR_DOWN or HIBERNATE. Two short
	 * pokes (LINK_ACTIVE then HIBERNATE_OFF) bring it back to a state
	 * where the MDP DMA can stream pixels through it. */
	writel(MDDI_CMD_LINK_ACTIVE,   p->mddi + MDDI_CMD);
	udelay(100);
	writel(MDDI_CMD_HIBERNATE_OFF, p->mddi + MDDI_CMD);
	udelay(100);
}

static void mdp_hw_init(struct mddi_push *p)
{
	/* MDP4 minimum init for the MDDI-primary path. HBOOT already turned
	 * on MDP/MDDI clocks (we never call clk_*, modem owns those). Read
	 * VERSION as a smoke test that the apps-side mapping works. */
	dev_info(p->dev, "MDP4 HW_VERSION = 0x%08x\n", mdpr(p, MDP4_VERSION));

	mdpw(p, MDP4_PORTMAP_MODE,  MDP4_PORTMAP_MODE_EBI2);
	mdpw(p, MDP4_DISP_INTF_SEL, MDP4_DISP_INTF_MDDI_PRIMARY);
	mdpw(p, MDP4_RD_REQ,        MDP4_RD_REQ_3PENDING);
	mdpw(p, MDP4_INTR_ENABLE,
	     MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE);
}

static void overlay_pipe_setup(struct mddi_push *p)
{
	const u32 size = XY32(p->width, p->height);
	const u32 zero = XY32(0, 0);

	/* RGB pipe 1 -- sources from our FB phys address. */
	mdpw(p, MDP4_RGB1_SRC_SIZE,            size);
	mdpw(p, MDP4_RGB1_SRC_XY,              zero);
	mdpw(p, MDP4_RGB1_DST_SIZE,            size);
	mdpw(p, MDP4_RGB1_DST_XY,              zero);
	mdpw(p, MDP4_RGB1_SRCP0_BASE,          p->fb_phys);
	mdpw(p, MDP4_RGB1_SRC_YSTRIDE,         p->stride);
	mdpw(p, MDP4_RGB1_SRC_FORMAT,          MDP4_RGB_SRC_FORMAT_565);
	mdpw(p, MDP4_RGB1_SRC_UNPACK_PATTERN,  MDP4_RGB_UNPACK_RGB565);
	mdpw(p, MDP4_RGB1_OP_MODE,             0);

	/* OVLP0 mixer -- direct out to DMA_P, RGB1 at stage BASE.
	 * Explicit OPMODE=0: HBOOT may leave component-reverse / flip /
	 * scale enable bits set; clearing them ensures the mixer just
	 * pass-through-blends our one RGB1 layer to DMA_P. */
	mdpw(p, MDP4_OVLP0_CFG,        MDP4_OVLP_CFG_DIRECT_OUT);
	mdpw(p, MDP4_OVLP0_OPMODE,     0);
	mdpw(p, MDP4_OVLP0_SIZE,       size);
	mdpw(p, MDP4_OVLP0_BASE_ADDR,  p->fb_phys);
	mdpw(p, MDP4_OVLP0_STRIDE,     p->stride);
	/* LAYERMIXER_IN_CFG: 3-bit slot at bit 8 selects which stage RGB1
	 * lands in. Stage 1 = base. */
	mdpw(p, MDP4_LAYERMIXER_IN_CFG, 0x1 << 8);

	/* DMA_P -- consumes mixer-0 output and pushes pixels out MDDI.
	 *
	 * OP_MODE = 0: explicitly disable:
	 *   - TEAR_UPDATE_EN (tearing-effect sync): the panel's TE GPIO
	 *     isn't wired to us, so any TE wait would stall the kick
	 *     indefinitely (one of the symptoms of a black screen after
	 *     a previously-rendering boot left TE armed).
	 *   - any component-reverse / format-byteswap bit that HBOOT
	 *     might have left set; component order is owned by
	 *     RGB1_SRC_UNPACK_PATTERN alone.
	 * Set this BEFORE programming CONFIG so the engine sees a clean
	 * OP_MODE on the first kick. */
	mdpw(p, MDP4_DMA_P_OP_MODE,       0);
	mdpw(p, MDP4_DMA_P_CONFIG,        MDP4_DMA_CONFIG_RGB565);
	mdpw(p, MDP4_DMA_P_SIZE,          size);
	mdpw(p, MDP4_DMA_P_IBUF_ADDR,     p->fb_phys);
	mdpw(p, MDP4_DMA_P_IBUF_Y_STRIDE, p->stride);
	mdpw(p, MDP4_DMA_P_OUT_XY,        zero);

	/* Seed the MDDI video-packet descriptor for DMA_P (ld_param=0). */
	mdpw(p, MDP4_MDDI_PARAM_WR_SEL, 0);
	mdpw(p, MDP4_MDDI_PARAM,
	     (MDDI_VDO_PACKET_DESC_RGB565 << 16) | MDDI_VDO_PACKET_PRIM);
	mdpw(p, MDP4_MDDI_DATA_XFR, 0x01);
}

static void push_one_frame(struct mddi_push *p)
{
	const u32 done = MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE;
	int t;

	/* The framebuffer surface is typically write-combined (HBOOT + the
	 * mainline simplefb / earlycon-fb path map it WC). Drain pending
	 * writes before the MDP DMA reads from physical memory. */
	wmb();

	/* Re-assert the pipe registers each kick. The shadow latch holds the
	 * previous frame's values without this, but the downstream driver
	 * re-programs every push and the engine is happiest with that. */
	overlay_pipe_setup(p);

	mdpw(p, MDP4_INTR_CLEAR,    done);
	mdpw(p, MDP4_OVERLAY_FLUSH, MDP4_FLUSH_MIXER0_RGB1);

	/* "Kick" is a write of 0 to the OVLP0_KICK register. */
	mdpw(p, MDP4_OVLP0_KICK, 0);

	/* Wait up to ~100 ms for the per-frame DONE bits. The engine stalls
	 * after ~6 unacked frames so we MUST clear here even on timeout. */
	for (t = 0; t < 5000; t++) {
		if (mdpr(p, MDP4_INTR_STATUS) & done)
			break;
		udelay(20);
	}
	mdpw(p, MDP4_INTR_CLEAR, done);
}

static void push_work_fn(struct work_struct *w)
{
	struct mddi_push *p = container_of(to_delayed_work(w),
					   struct mddi_push, push_work);

	push_one_frame(p);
	schedule_delayed_work(&p->push_work, msecs_to_jiffies(PUSH_MS));
}

static int read_fb_geometry(struct device *dev, struct mddi_push *p)
{
	struct device_node *fb_np;
	struct resource res;
	int ret;

	/* Resolve the framebuffer = <&fb0> phandle to the simple-framebuffer
	 * node and read its standard properties. */
	fb_np = of_parse_phandle(dev->of_node, "framebuffer", 0);
	if (!fb_np)
		return dev_err_probe(dev, -EINVAL,
				     "missing 'framebuffer' phandle\n");

	ret = of_address_to_resource(fb_np, 0, &res);
	if (ret) {
		of_node_put(fb_np);
		return dev_err_probe(dev, ret,
				     "no reg in referenced framebuffer node\n");
	}

	p->fb_phys = res.start;
	p->fb_size = resource_size(&res);

	if (of_property_read_u32(fb_np, "width",  &p->width) ||
	    of_property_read_u32(fb_np, "height", &p->height)) {
		of_node_put(fb_np);
		return dev_err_probe(dev, -EINVAL,
				     "framebuffer node missing width/height\n");
	}
	if (of_property_read_u32(fb_np, "stride", &p->stride))
		p->stride = p->width * 2;

	of_node_put(fb_np);

	if (p->fb_size < (resource_size_t)p->stride * p->height)
		return dev_err_probe(dev, -EINVAL,
				     "reg too small: %pa < %u*%u\n",
				     &p->fb_size, p->stride, p->height);
	return 0;
}

static int msm7x30_mddi_pusher_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mddi_push *p;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;

	ret = read_fb_geometry(dev, p);
	if (ret)
		return ret;

	p->mdp4 = devm_ioremap(dev, MDP4_PHYS, MDP4_SIZE);
	if (!p->mdp4)
		return dev_err_probe(dev, -ENOMEM, "MDP4 ioremap failed\n");

	p->mddi = devm_ioremap(dev, MDDI_PHYS, MDDI_SIZE);
	if (!p->mddi)
		return dev_err_probe(dev, -ENOMEM, "MDDI ioremap failed\n");

	dev_info(dev, "fb@%pa %ux%u stride=%u (size %pa)\n",
		 &p->fb_phys, p->width, p->height, p->stride, &p->fb_size);

	mddi_link_wake(p);
	mdp_hw_init(p);

	platform_set_drvdata(pdev, p);
	INIT_DELAYED_WORK(&p->push_work, push_work_fn);

	/* Push an initial frame immediately so the HBOOT splash is visibly
	 * "owned" by us, not waiting on the first delayed_work tick. */
	push_one_frame(p);
	schedule_delayed_work(&p->push_work, msecs_to_jiffies(PUSH_MS));

	dev_info(dev, "MDDI background push worker running at %u ms cadence\n",
		 PUSH_MS);
	return 0;
}

static void msm7x30_mddi_pusher_remove(struct platform_device *pdev)
{
	struct mddi_push *p = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&p->push_work);
}

static const struct of_device_id msm7x30_mddi_pusher_match[] = {
	{ .compatible = "qcom,msm7x30-mddi-pusher" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_mddi_pusher_match);

static struct platform_driver msm7x30_mddi_pusher_driver = {
	.probe	= msm7x30_mddi_pusher_probe,
	.remove	= msm7x30_mddi_pusher_remove,
	.driver	= {
		.name		= "msm7x30-mddi-pusher",
		.of_match_table	= msm7x30_mddi_pusher_match,
	},
};

/*
 * Register at subsys_initcall (level 4) -- one initcall level EARLIER than
 * the default device_initcall (level 6) that module_platform_driver would
 * select. The historical FB_MSM7X30 placeholder also probed at L4 and that
 * timing is empirically load-bearing for the MSM7x30 USB-enumeration
 * coupling: chipidea + the qconcrpc PHY both probe at L6, and they want
 * MDP/MDDI activity to be running by then (memory note:
 * msm7x30-fb-msm7x30-usb-coupling).
 */
static int __init msm7x30_mddi_pusher_init(void)
{
	return platform_driver_register(&msm7x30_mddi_pusher_driver);
}
subsys_initcall(msm7x30_mddi_pusher_init);

static void __exit msm7x30_mddi_pusher_exit(void)
{
	platform_driver_unregister(&msm7x30_mddi_pusher_driver);
}
module_exit(msm7x30_mddi_pusher_exit);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("MSM7x30 MDDI simplefb background pusher");
MODULE_LICENSE("GPL");
