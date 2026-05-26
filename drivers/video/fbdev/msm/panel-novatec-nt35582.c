// SPDX-License-Identifier: GPL-2.0
/*
 * Novatec NT35582 MDDI command-mode panel driver.
 *
 * Used on HTC Speedy (HTC EVO Shift 4G) and other MSM7x30 devices that
 * pair an NT35582 controller with the on-chip MDDI host. The panel is
 * command-mode: framebuffer pixels live in the panel's internal RAM and
 * are pushed there over MDDI when MDP fires DMA_P.
 *
 * v1 scope: assume HBOOT (the HTC bootloader) has already performed the
 * full 165-write init sequence and turned the backlight on. Our probe
 * just claims the OF node and exposes the panel geometry so the MDP-side
 * driver can program the overlay pipe. Active backlight / brightness
 * control via the panel's CABC register (0x5100) lands in a follow-on
 * commit once the MDDI host's remote_write path is wired.
 *
 * Init sequence reference (not currently sent — HBOOT already did it)
 * lives in arch/arm/mach-msm/board-speedy-panel.c (sharp_init_seq[]) in
 * the downstream MSM7x30 kernel:
 *   Copyright (C) 2008 HTC Corporation
 *   Copyright (C) 2007 QUALCOMM Incorporated
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

struct nt35582_panel {
	struct device		*dev;
	u32			width;
	u32			height;
};

static int nt35582_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nt35582_panel *panel;
	int ret;

	panel = devm_kzalloc(dev, sizeof(*panel), GFP_KERNEL);
	if (!panel)
		return -ENOMEM;

	panel->dev = dev;

	/*
	 * Speedy and other NT35582 boards are 480x800 portrait. Allow the DT
	 * to override in case a variant ships a different mode.
	 */
	panel->width  = 480;
	panel->height = 800;
	ret = of_property_read_u32(dev->of_node, "width", &panel->width);
	if (ret && ret != -EINVAL)
		return dev_err_probe(dev, ret, "invalid 'width' property\n");
	ret = of_property_read_u32(dev->of_node, "height", &panel->height);
	if (ret && ret != -EINVAL)
		return dev_err_probe(dev, ret, "invalid 'height' property\n");

	platform_set_drvdata(pdev, panel);

	dev_info(dev, "NT35582 panel ready (%ux%u, HBOOT-initialised)\n",
		 panel->width, panel->height);

	return 0;
}

static const struct of_device_id nt35582_of_match[] = {
	{ .compatible = "novatec,nt35582" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt35582_of_match);

static struct platform_driver nt35582_driver = {
	.probe	= nt35582_probe,
	.driver	= {
		.name		= "panel-novatec-nt35582",
		.of_match_table	= nt35582_of_match,
	},
};
module_platform_driver(nt35582_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Novatec NT35582 MDDI command-mode panel driver");
MODULE_LICENSE("GPL");
