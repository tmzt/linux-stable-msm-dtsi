// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM7x30 ChipIdea HDRC glue driver.
 *
 * The MSM7x30 has an EHCI/ChipIdea USB controller at 0xA3600000 fed by
 * an internal ULPI HS-USB transceiver. Unlike newer Qualcomm chipidea
 * variants there is no vendor-PHY register window mapped beyond the
 * standard CI registers, so we deliberately stay out of the
 * controller-private register space and let ci_hdrc_add_device() do
 * everything else.
 *
 * HBOOT brings the PHY out of reset and configures it for fastboot/usb
 * peripheral mode before handing off to Linux. We trust that state: the
 * driver only prepares the two AHB-side clocks the apps CPU owns
 * (USB_HS_CORE / USB_HS_AHB) and then registers the chipidea instance.
 * The PHY itself is described as a usb-nop-xceiv shim in the DT, which
 * the chipidea core attaches automatically.
 *
 * On MSM7x30 the lower-level PHY configuration (slave-select, suspend,
 * vbus, ID) is owned by the modem and the apps-side cannot poke ULPI
 * registers without going through PCOM RPC. That part lives outside
 * this driver -- a follow-on can wire an RPC-backed phy driver when the
 * qconcrpc transport is in place.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/usb/chipidea.h>

#include "ci.h"

/*
 * Register layout for the early-disconnect path.
 *
 * The DT reg = <0xa3600000 0x400> covers the whole controller window;
 * the caps block sits 0x100 bytes into it (matches chipidea
 * DEF_CAPOFFSET, which is what ci_hdrc_msm7x30_probe also passes via
 * pdata.capoffset). Within caps, CAPLENGTH (byte 0) tells us how far
 * past the caps base the operational registers begin.
 *
 * Caps base   = abs_base + 0x100
 * CAPLENGTH   = readb(caps_base + 0)        -- e.g. 0x40 on Qualcomm
 * Op base     = caps_base + CAPLENGTH
 *
 * Op-register offsets are EHCI-standard:
 *   USBCMD    = 0x00 (u32)
 *   USBSTS    = 0x04 (u32)
 *   PORTSC0   = 0x44 (u32)
 *   USBMODE   = 0x68 (u32, bits 1:0 = CM)
 *
 * USBCMD bits we touch:
 *   bit 0 = RS   (Run/Stop)
 *   bit 1 = RST  (controller reset; self-clearing -- also asserts UTMI
 *                 reset to the PHY, which drops the D+ pullup at the
 *                 PHY end. That last bit is why clearing RS alone isn't
 *                 enough on this SoC: the pullup lives on the modem-side
 *                 PHY and isn't gated on the apps-side RS bit.)
 */
#define MSM7X30_CI_CAPS_OFFSET		0x100
#define MSM7X30_CI_CAPLENGTH		0x00
#define MSM7X30_CI_USBCMD		0x00
#define MSM7X30_CI_USBSTS		0x04
#define MSM7X30_CI_PORTSC0		0x44
#define MSM7X30_CI_USBMODE		0x68
#define MSM7X30_CI_USBCMD_RS		BIT(0)
#define MSM7X30_CI_USBCMD_RST		BIT(1)

/*
 * Post-USBCMD.RST PHY-interface re-config (no phy_init).
 *
 * The chipidea core drives USBCMD.RST in hw_device_reset() before
 * starting peripheral mode. That reset clears PORTSC.PTS back to UTMI
 * default (we want ULPI for the integrated MSM7x30 transceiver), so we
 * have to re-write PORTSC.PTS here or chipidea drives UTMI while the
 * PHY is in ULPI mode.
 *
 * We deliberately do NOT call phy_init() from this notify_event path
 * any more. The PHY init is done eagerly at oncrpc PHY probe time
 * (phy-qcom-msm7x30-hsusb.c calls HSUSB_API init_phy via qconcrpc once
 * the modem service is advertised), and that single init "sticks"
 * across chipidea's controller reset on this SoC -- the modem-side PHY
 * does not get torn down by the apps-side UTMI reset signal the way a
 * directly-mapped ULPI PHY would. Re-issuing init_phy here was costing
 * a full RPC round-trip (and a fallback retry / timeout if the modem
 * was busy with chipidea's reset traffic) for nothing.
 *
 * ktime trace below catches any future regression where the wall delta
 * climbs back up.
 */
static int ci_hdrc_msm7x30_notify_event(struct ci_hdrc *ci, unsigned int event)
{
	ktime_t t0;
	s64 us;

	if (event != CI_HDRC_CONTROLLER_RESET_EVENT)
		return 0;

	t0 = ktime_get();
	hw_phymode_configure(ci);
	us = ktime_us_delta(ktime_get(), t0);
	dev_info(ci->dev,
		 "post-USBCMD.RST at t=%llu ms: PORTSC.PTS re-applied (phy_init skipped, took %lld us)\n",
		 ktime_to_ms(ktime_get_boottime()), us);
	return 0;
}

struct ci_hdrc_msm7x30 {
	struct platform_device		*ci;
	struct clk			*core_clk;
	struct clk			*iface_clk;
	struct ci_hdrc_platform_data	 pdata;
};

/*
 * Early port disconnect via USBCMD.RST -- runs at subsys_initcall.
 *
 * HBOOT leaves the HS-USB controller running and enumerated as the
 * fastboot peripheral: USBCMD.RS=1, USBMODE.CM=device, host sees a
 * configured device with HBOOT's descriptor table. We want the host
 * to see the device drop as early as possible in Linux boot so the
 * subsequent gadget-driven re-enumeration is clean.
 *
 * subsys_initcall fires well before device_initcall, so this runs
 * long before ci_hdrc_msm7x30_probe() / the qconcrpc bus binding /
 * chipidea-core. We don't touch clocks here: HBOOT left both
 * USB_HS_CORE and USB_HS_AHB enabled (otherwise the controller
 * wouldn't be running) so the register window is live without
 * needing the clock framework, which isn't fully wired this early.
 *
 * Clearing USBCMD.RS alone isn't enough on MSM7x30: the D+ pullup is
 * on the modem-side PHY and isn't gated on the apps-side run/stop
 * bit. Asserting USBCMD.RST resets controller logic AND pulses UTMI
 * reset to the PHY, which drops the PHY's pullup. The bit is
 * self-clearing once the reset completes. chipidea-core's later
 * hw_device_reset() does the exact same RST cycle; the two are
 * idempotent.
 */
static int __init ci_hdrc_msm7x30_early_disconnect_init(void)
{
	struct device_node *np;
	struct resource r;
	void __iomem *base;
	void __iomem *op;
	u8 caplen;
	u32 cmd_before, mode_before, portsc_before, sts_before;
	u32 cmd_after, mode_after, portsc_after, sts_after;
	int i, ret;

	np = of_find_compatible_node(NULL, NULL, "qcom,ci-hdrc-msm7x30");
	if (!np)
		return 0;

	ret = of_address_to_resource(np, 0, &r);
	of_node_put(np);
	if (ret) {
		pr_warn("msm7x30-hsusb: early disconnect: no reg in DT (%d)\n",
			ret);
		return 0;
	}

	base = ioremap(r.start, resource_size(&r));
	if (!base) {
		pr_warn("msm7x30-hsusb: early disconnect: ioremap %pR failed\n",
			&r);
		return 0;
	}

	/* Caps block lives at +0x100 (DEF_CAPOFFSET); USBCMD's low byte
	 * would otherwise alias as a bogus CAPLENGTH if read at +0. */
	caplen = readb(base + MSM7X30_CI_CAPS_OFFSET + MSM7X30_CI_CAPLENGTH);
	op = base + MSM7X30_CI_CAPS_OFFSET + caplen;

	cmd_before    = readl(op + MSM7X30_CI_USBCMD);
	sts_before    = readl(op + MSM7X30_CI_USBSTS);
	mode_before   = readl(op + MSM7X30_CI_USBMODE);
	portsc_before = readl(op + MSM7X30_CI_PORTSC0);
	pr_info("msm7x30-hsusb: early disconnect: HBOOT state caplen=0x%02x USBCMD=%08x USBSTS=%08x USBMODE=%08x PORTSC0=%08x\n",
		caplen, cmd_before, sts_before, mode_before, portsc_before);

	writel(MSM7X30_CI_USBCMD_RST, op + MSM7X30_CI_USBCMD);

	/* EHCI spec: RST self-clears within 250 ms; on this controller
	 * it normally clears in under 1 ms. Poll for up to ~50 ms. */
	for (i = 0; i < 500; i++) {
		if (!(readl(op + MSM7X30_CI_USBCMD) & MSM7X30_CI_USBCMD_RST))
			break;
		udelay(100);
	}

	cmd_after    = readl(op + MSM7X30_CI_USBCMD);
	sts_after    = readl(op + MSM7X30_CI_USBSTS);
	mode_after   = readl(op + MSM7X30_CI_USBMODE);
	portsc_after = readl(op + MSM7X30_CI_PORTSC0);
	pr_info("msm7x30-hsusb: early disconnect: post-RST  USBCMD=%08x USBSTS=%08x USBMODE=%08x PORTSC0=%08x (waited %d * 100us)\n",
		cmd_after, sts_after, mode_after, portsc_after, i);
	if (cmd_after & MSM7X30_CI_USBCMD_RST)
		pr_warn("msm7x30-hsusb: early disconnect: USBCMD.RST did not self-clear within 50 ms\n");

	iounmap(base);
	return 0;
}
subsys_initcall(ci_hdrc_msm7x30_early_disconnect_init);

static int ci_hdrc_msm7x30_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ci_hdrc_msm7x30 *ci;
	int ret;

	ci = devm_kzalloc(dev, sizeof(*ci), GFP_KERNEL);
	if (!ci)
		return -ENOMEM;
	platform_set_drvdata(pdev, ci);

	ci->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(ci->core_clk))
		return dev_err_probe(dev, PTR_ERR(ci->core_clk),
				     "failed to get core clk\n");

	ci->iface_clk = devm_clk_get(dev, "iface");
	if (IS_ERR(ci->iface_clk))
		return dev_err_probe(dev, PTR_ERR(ci->iface_clk),
				     "failed to get iface clk\n");

	ret = clk_prepare_enable(ci->core_clk);
	if (ret)
		return dev_err_probe(dev, ret, "core clk enable failed\n");

	ret = clk_prepare_enable(ci->iface_clk);
	if (ret) {
		dev_err(dev, "iface clk enable failed: %d\n", ret);
		goto err_core;
	}

	/*
	 * Early port disconnect is handled by a subsys_initcall above
	 * (ci_hdrc_msm7x30_early_disconnect_init) -- by the time we get
	 * here HBOOT's fastboot enumeration is already dropped and the
	 * controller is in clean post-RST state.
	 */

	/*
	 * Minimal platform data: parent of_node so the chipidea core picks
	 * up dr_mode / phy_type / phys phandle / etc. straight from our DT
	 * node; no flags, no notify_event callback.
	 */
	ci->pdata.name		= "msm7x30_hsusb";
	ci->pdata.capoffset	= DEF_CAPOFFSET;
	ci->pdata.flags		= CI_HDRC_FORCE_VBUS_ACTIVE_ALWAYS;
	ci->pdata.notify_event	= ci_hdrc_msm7x30_notify_event;

	ci->ci = ci_hdrc_add_device(dev, pdev->resource, pdev->num_resources,
				    &ci->pdata);
	if (IS_ERR(ci->ci)) {
		ret = PTR_ERR(ci->ci);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "ci_hdrc_add_device failed: %d\n", ret);
		goto err_iface;
	}

	pm_runtime_set_active(dev);
	pm_runtime_no_callbacks(dev);
	pm_runtime_enable(dev);

	dev_info(dev, "ci_hdrc_msm7x30: HSUSB controller ready at t=%llu ms\n",
		 ktime_to_ms(ktime_get_boottime()));
	return 0;

err_iface:
	clk_disable_unprepare(ci->iface_clk);
err_core:
	clk_disable_unprepare(ci->core_clk);
	return ret;
}

static void ci_hdrc_msm7x30_remove(struct platform_device *pdev)
{
	struct ci_hdrc_msm7x30 *ci = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	ci_hdrc_remove_device(ci->ci);
	clk_disable_unprepare(ci->iface_clk);
	clk_disable_unprepare(ci->core_clk);
}

static const struct of_device_id ci_hdrc_msm7x30_of_match[] = {
	{ .compatible = "qcom,ci-hdrc-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, ci_hdrc_msm7x30_of_match);

static struct platform_driver ci_hdrc_msm7x30_driver = {
	.probe		= ci_hdrc_msm7x30_probe,
	.remove_new	= ci_hdrc_msm7x30_remove,
	.driver = {
		.name		= "msm7x30_hsusb",
		.of_match_table	= ci_hdrc_msm7x30_of_match,
	},
};
module_platform_driver(ci_hdrc_msm7x30_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 ChipIdea HSUSB glue");
MODULE_LICENSE("GPL");
