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

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "mddi_host.h"

struct mddi_host *mddi_host_from_dev(struct device *dev)
{
	return dev_get_drvdata(dev);
}

static int mddi_host_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mddi_host *host;
	u32 stat;

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->dev = dev;
	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return dev_err_probe(dev, PTR_ERR(host->base),
				     "failed to map MDDI register block\n");

	platform_set_drvdata(pdev, host);

	dev_info(dev, "MDDI VERSION = 0x%08x, STAT = 0x%08x\n",
		 mddi_read(host, MDDI_VERSION), mddi_read(host, MDDI_STAT));

	/*
	 * Best-effort link wake: if HBOOT left the link hibernating, kick it
	 * back to active. If it was already active, this is a no-op.
	 */
	stat = mddi_read(host, MDDI_STAT);
	if (stat & MDDI_STAT_IN_HIBERNATION) {
		dev_info(dev, "MDDI link hibernating, requesting LINK_ACTIVE\n");
		mddi_write(host, MDDI_CMD, MDDI_CMD_LINK_ACTIVE);
	}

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

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDDI host driver");
MODULE_LICENSE("GPL");
