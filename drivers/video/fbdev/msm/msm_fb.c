// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDP4 + MDDI framebuffer driver — top-level platform driver.
 *
 * Probes the MDP4 register block, ioremaps it, and (later) wires the
 * RGB pipe + OVLP0 mixer + DMA_P + MDDI parameter window to push pixels
 * from a memory framebuffer to a command-mode MDDI panel.
 *
 * Assumes the bootloader (HBOOT) has already brought up clocks, regulators,
 * the MDDI link and the panel; this driver only programs the overlay pipe
 * and kicks DMA periodically.
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "mdp4.h"
#include "mdp4_hw.h"

static int msm_fb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm_mdp4 *mdp;

	mdp = devm_kzalloc(dev, sizeof(*mdp), GFP_KERNEL);
	if (!mdp)
		return -ENOMEM;

	mdp->dev = dev;
	mdp->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mdp->base))
		return dev_err_probe(dev, PTR_ERR(mdp->base),
				     "failed to map MDP register block\n");

	platform_set_drvdata(pdev, mdp);

	dev_info(dev, "MDP4 HW_VERSION = 0x%08x\n",
		 mdp4_read(mdp, REG_MDP4_VERSION));

	return 0;
}

static const struct of_device_id msm_fb_of_match[] = {
	{ .compatible = "qcom,msm7x30-mdp4" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_fb_of_match);

static struct platform_driver msm_fb_driver = {
	.probe	= msm_fb_probe,
	.driver	= {
		.name		= "msm7x30-mdp4",
		.of_match_table	= msm_fb_of_match,
	},
};
module_platform_driver(msm_fb_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDP4 + MDDI framebuffer driver");
MODULE_LICENSE("GPL");
