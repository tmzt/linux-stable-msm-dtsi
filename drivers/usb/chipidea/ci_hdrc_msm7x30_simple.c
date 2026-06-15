// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM7x30 ChipIdea HDRC glue driver -- simple variant.
 *
 * Sibling of ci_hdrc_msm7x30.c that drops the qconcrpc PHY dependency.
 *
 * Background: the original driver routes PHY .init through a generic-PHY
 * shim (phy-qcom-msm7x30-hsusb.c) which issues an HSUSB_API.init_phy
 * RPC (prog 0x30000064 proc 2) to the modem via the AF_QCONCRPC kernel
 * client. That works but ties USB bring-up to the qconcrpc bus and its
 * subsys_initcall ordering.
 *
 * LK2nd ports of MSM7x30 (target/htcspeedy) prove a much simpler path:
 *
 *   1. Three USB clocks come up via PCOM_CLKCTL_RPC_ENABLE on the
 *      modem (USB_HS_PCLK / USB_HS_CLK / P_USB_HS_CORE_CLK). Our kernel
 *      handles that for free: gcc-msm7x30 manages the same physical
 *      gates from the apps side via direct MMIO, and the two USB
 *      clocks we acquire here (CLK_IS_CRITICAL) stay on regardless.
 *
 *   2. Apps writes USBCMD.RST=1 and polls for self-clear. That resets
 *      the controller AND pulses UTMI reset to the PHY, which is what
 *      actually drops the modem-held D+ pullup.
 *
 *   3. Apps writes PORTSC.PTS to ULPI mode so subsequent traffic uses
 *      the right transceiver interface.
 *
 *   4. Later, the gadget stack (chipidea core here) sets USBCMD.RS|
 *      ATTACH=1, re-asserting D+ for re-enumeration.
 *
 * No HSUSB_API RPC anywhere in LK. The PHY just works once the AP-side
 * controller has been bounced, because HBOOT left the modem PHY
 * configured and clocked, and USBCMD.RST does the only thing the apps
 * side needs to do to it.
 *
 * This driver replicates that path:
 *   - Compatible: "qcom,ci-hdrc-msm7x30-simple"
 *   - Two clocks ("core", "iface") via CCF, same as the original
 *   - subsys_initcall does USBCMD.RST + post-RST register dump
 *   - notify_event reapplies PORTSC.PTS after chipidea-core's own
 *     hw_device_reset (still required: that reset wipes PTS to UTMI
 *     default and we want ULPI)
 *   - No phys= reference -- a usb-nop-xceiv shim in DT registers as a
 *     usb_phy via the legacy framework and chipidea picks it up via
 *     usb_get_phy_by_phandle / fallback path with no qconcrpc involved
 *
 * Coexists with the original driver via a distinct compatible string so
 * boards that need the qconcrpc PHY path can keep using it; Speedy
 * overrides usb0's compatible to opt into the simple variant.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/usb/chipidea.h>

#include "ci.h"

/*
 * Register layout for the early-disconnect path.
 *
 * DT reg = <0xa3600000 0x400> covers the whole controller window;
 * the caps block sits 0x100 into it (matches chipidea DEF_CAPOFFSET).
 * CAPLENGTH (byte 0 of caps) is the offset from caps to op registers.
 *
 * Caps base   = abs_base + 0x100
 * Op base     = caps_base + CAPLENGTH (0x40 on Qualcomm)
 *
 * Op-register offsets (EHCI-standard):
 *   USBCMD    0x00
 *   USBSTS    0x04
 *   PORTSC0   0x44
 *   USBMODE   0x68
 *
 * USBCMD bits we touch: RS (bit 0), RST (bit 1, self-clearing, also
 * pulses UTMI reset to the PHY -- which is what drops the modem-held
 * D+ pullup).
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
 * Post-USBCMD.RST PHY-interface re-config.
 *
 * chipidea-core's hw_device_reset() asserts USBCMD.RST before starting
 * peripheral mode. The reset clears PORTSC.PTS back to UTMI default;
 * we want ULPI for the integrated MSM7x30 transceiver, so reapply
 * PORTSC.PTS here. Without this chipidea drives UTMI while the PHY is
 * in ULPI mode and nothing enumerates.
 *
 * No phy_init() call here -- the simple variant has no qconcrpc PHY
 * to initialise. HBOOT brought up the modem-side PHY before handing
 * off, USBCMD.RST bounces it (per LK), and that's enough.
 */
static int ci_hdrc_msm7x30_simple_notify_event(struct ci_hdrc *ci,
					       unsigned int event)
{
	if (event != CI_HDRC_CONTROLLER_RESET_EVENT)
		return 0;

	hw_phymode_configure(ci);
	dev_info(ci->dev,
		 "post-USBCMD.RST at t=%llu ms: PORTSC.PTS re-applied (ULPI)\n",
		 ktime_to_ms(ktime_get_boottime()));
	return 0;
}

struct ci_hdrc_msm7x30_simple {
	struct platform_device		*ci;
	struct clk			*core_clk;
	struct clk			*iface_clk;
	struct ci_hdrc_platform_data	 pdata;
};

/*
 * Early port disconnect via USBCMD.RST -- runs at subsys_initcall.
 *
 * HBOOT leaves HS-USB running with fastboot enumerated. We want the
 * host to see the device drop before the gadget stack re-enumerates.
 *
 * subsys_initcall fires well before device_initcall and well before
 * ci_hdrc_msm7x30_simple_probe(). HBOOT left core + AHB clocks on, so
 * the register window is live without going through the clock
 * framework (which isn't fully wired this early either).
 *
 * USBCMD.RST resets controller logic and pulses UTMI reset to the
 * PHY; the bit self-clears. chipidea-core's later hw_device_reset()
 * does the exact same RST cycle, so the two are idempotent.
 */
static int __init ci_hdrc_msm7x30_simple_early_disconnect_init(void)
{
	struct device_node *np;
	struct resource r;
	void __iomem *base;
	void __iomem *op;
	u8 caplen;
	u32 cmd_before, mode_before, portsc_before, sts_before;
	u32 cmd_after, mode_after, portsc_after, sts_after;
	int i, ret;

	np = of_find_compatible_node(NULL, NULL,
				     "qcom,ci-hdrc-msm7x30-simple");
	if (!np)
		return 0;

	ret = of_address_to_resource(np, 0, &r);
	of_node_put(np);
	if (ret) {
		pr_warn("msm7x30-hsusb-simple: early disconnect: no reg in DT (%d)\n",
			ret);
		return 0;
	}

	base = ioremap(r.start, resource_size(&r));
	if (!base) {
		pr_warn("msm7x30-hsusb-simple: early disconnect: ioremap %pR failed\n",
			&r);
		return 0;
	}

	caplen = readb(base + MSM7X30_CI_CAPS_OFFSET + MSM7X30_CI_CAPLENGTH);
	op = base + MSM7X30_CI_CAPS_OFFSET + caplen;

	cmd_before    = readl(op + MSM7X30_CI_USBCMD);
	sts_before    = readl(op + MSM7X30_CI_USBSTS);
	mode_before   = readl(op + MSM7X30_CI_USBMODE);
	portsc_before = readl(op + MSM7X30_CI_PORTSC0);
	pr_info("msm7x30-hsusb-simple: early disconnect: HBOOT state caplen=0x%02x USBCMD=%08x USBSTS=%08x USBMODE=%08x PORTSC0=%08x\n",
		caplen, cmd_before, sts_before, mode_before, portsc_before);

	writel(MSM7X30_CI_USBCMD_RST, op + MSM7X30_CI_USBCMD);

	/* EHCI spec: RST self-clears within 250 ms; on this controller it
	 * clears in under 1 ms. Poll up to ~50 ms. */
	for (i = 0; i < 500; i++) {
		if (!(readl(op + MSM7X30_CI_USBCMD) & MSM7X30_CI_USBCMD_RST))
			break;
		udelay(100);
	}

	cmd_after    = readl(op + MSM7X30_CI_USBCMD);
	sts_after    = readl(op + MSM7X30_CI_USBSTS);
	mode_after   = readl(op + MSM7X30_CI_USBMODE);
	portsc_after = readl(op + MSM7X30_CI_PORTSC0);
	pr_info("msm7x30-hsusb-simple: early disconnect: post-RST  USBCMD=%08x USBSTS=%08x USBMODE=%08x PORTSC0=%08x (waited %d * 100us)\n",
		cmd_after, sts_after, mode_after, portsc_after, i);
	if (cmd_after & MSM7X30_CI_USBCMD_RST)
		pr_warn("msm7x30-hsusb-simple: early disconnect: USBCMD.RST did not self-clear within 50 ms\n");

	iounmap(base);
	return 0;
}
subsys_initcall(ci_hdrc_msm7x30_simple_early_disconnect_init);

static int ci_hdrc_msm7x30_simple_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ci_hdrc_msm7x30_simple *ci;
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
	 * (ci_hdrc_msm7x30_simple_early_disconnect_init).
	 */

	ci->pdata.name		= "msm7x30_hsusb_simple";
	ci->pdata.capoffset	= DEF_CAPOFFSET;
	ci->pdata.flags		= CI_HDRC_FORCE_VBUS_ACTIVE_ALWAYS;
	ci->pdata.notify_event	= ci_hdrc_msm7x30_simple_notify_event;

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

	dev_info(dev, "ci_hdrc_msm7x30_simple: HSUSB controller ready at t=%llu ms\n",
		 ktime_to_ms(ktime_get_boottime()));
	return 0;

err_iface:
	clk_disable_unprepare(ci->iface_clk);
err_core:
	clk_disable_unprepare(ci->core_clk);
	return ret;
}

static void ci_hdrc_msm7x30_simple_remove(struct platform_device *pdev)
{
	struct ci_hdrc_msm7x30_simple *ci = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	ci_hdrc_remove_device(ci->ci);
	clk_disable_unprepare(ci->iface_clk);
	clk_disable_unprepare(ci->core_clk);
}

static const struct of_device_id ci_hdrc_msm7x30_simple_of_match[] = {
	{ .compatible = "qcom,ci-hdrc-msm7x30-simple" },
	{ }
};
MODULE_DEVICE_TABLE(of, ci_hdrc_msm7x30_simple_of_match);

static struct platform_driver ci_hdrc_msm7x30_simple_driver = {
	.probe		= ci_hdrc_msm7x30_simple_probe,
	.remove_new	= ci_hdrc_msm7x30_simple_remove,
	.driver = {
		.name		= "msm7x30_hsusb_simple",
		.of_match_table	= ci_hdrc_msm7x30_simple_of_match,
	},
};
module_platform_driver(ci_hdrc_msm7x30_simple_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 ChipIdea HSUSB glue, qconcrpc-free");
MODULE_LICENSE("GPL");
