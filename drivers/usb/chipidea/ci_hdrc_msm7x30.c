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
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/pr_info_flush.h>
#include <linux/usb/chipidea.h>

#include "ci.h"

struct ci_hdrc_msm7x30 {
	struct platform_device		*ci;
	struct clk			*core_clk;
	struct clk			*iface_clk;
	struct ci_hdrc_platform_data	 pdata;
};

static int ci_hdrc_msm7x30_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ci_hdrc_msm7x30 *ci;
	int ret;

	pr_info_flush("ci_hdrc_msm7x30: probe entry\n");

	ci = devm_kzalloc(dev, sizeof(*ci), GFP_KERNEL);
	if (!ci)
		return -ENOMEM;
	platform_set_drvdata(pdev, ci);

	pr_info_flush("ci_hdrc_msm7x30: devm_clk_get(core)\n");
	ci->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(ci->core_clk))
		return dev_err_probe(dev, PTR_ERR(ci->core_clk),
				     "failed to get core clk\n");

	pr_info_flush("ci_hdrc_msm7x30: devm_clk_get(iface)\n");
	ci->iface_clk = devm_clk_get(dev, "iface");
	if (IS_ERR(ci->iface_clk))
		return dev_err_probe(dev, PTR_ERR(ci->iface_clk),
				     "failed to get iface clk\n");

	pr_info_flush("ci_hdrc_msm7x30: clk_prepare_enable(core)\n");
	ret = clk_prepare_enable(ci->core_clk);
	if (ret)
		return dev_err_probe(dev, ret, "core clk enable failed\n");

	pr_info_flush("ci_hdrc_msm7x30: clk_prepare_enable(iface)\n");
	ret = clk_prepare_enable(ci->iface_clk);
	if (ret) {
		dev_err(dev, "iface clk enable failed: %d\n", ret);
		goto err_core;
	}
	pr_info_flush("ci_hdrc_msm7x30: USB clocks enabled\n");

	/*
	 * Minimal platform data: parent of_node so the chipidea core picks
	 * up dr_mode / phy_type / phys phandle / etc. straight from our DT
	 * node; no flags, no notify_event callback. Anything fancier (PHY
	 * reset, OTG state machine, vbus mux) can be wired later by adding
	 * fields here.
	 */
	ci->pdata.name		= "msm7x30_hsusb";
	ci->pdata.capoffset	= DEF_CAPOFFSET;
	ci->pdata.flags		= 0;

	pr_info_flush("ci_hdrc_msm7x30: calling ci_hdrc_add_device\n");
	ci->ci = ci_hdrc_add_device(dev, pdev->resource, pdev->num_resources,
				    &ci->pdata);
	if (IS_ERR(ci->ci)) {
		ret = PTR_ERR(ci->ci);
		if (ret != -EPROBE_DEFER)
			dev_err(dev, "ci_hdrc_add_device failed: %d\n", ret);
		goto err_iface;
	}
	pr_info_flush("ci_hdrc_msm7x30: ci_hdrc_add_device returned ok\n");

	pm_runtime_set_active(dev);
	pm_runtime_no_callbacks(dev);
	pm_runtime_enable(dev);

	pr_info_flush("ci_hdrc_msm7x30: probe done -- HSUSB controller ready\n");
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
