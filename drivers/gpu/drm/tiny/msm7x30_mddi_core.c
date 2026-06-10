// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDP4/MDDI early-only core driver.
 *
 * Mirror of msm7x30_mddi_drv.c's probe path, minus everything DRM. Bound
 * by CONFIG_MSM7X30_MDDI_EARLY when CONFIG_DRM_MSM7X30_MDDI is NOT set.
 *
 * Sequence in probe:
 *   - of_parse_phandle qcom,mdp / qcom,mddi from the aggregator node
 *   - devm_of_iomap MDP4 + MDDI register windows
 *   - of_irq_get for both nodes
 *   - bulk_get clocks from each child platform_device
 *   - msm7x30_mddi_hw_init (clocks on, MDP4 init, MDDI link wake)
 *   - simplefb_dma = chosen/framebuffer phys (hard-coded for now)
 *   - schedule the refresh worker
 *
 * No drm_device, no simple-display pipe, no fbdev emulation. The worker
 * just kicks MDP4 to push the simplefb buffer to the panel; earlycon-fb
 * fills it. Mutually exclusive with CONFIG_FB_MSM7X30 and
 * CONFIG_DRM_MSM7X30_MDDI -- all three claim the same DT compatibles.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "msm7x30_mddi.h"
#include "msm7x30_mddi_hw.h"

#define MSM7X30_MDDI_PANEL_WIDTH	480
#define MSM7X30_MDDI_PANEL_HEIGHT	800

/* devm_of_iomap() would request_mem_region too, clashing with the
 * FB_MSM7X30 placeholder which already owns MDP4/MDDI. Do the two-step
 * mapping by hand (of_address_to_resource + devm_ioremap, no exclusive
 * request) so the two drivers can coexist. */
static void __iomem *msm7x30_core_iomap(struct device *dev,
					struct device_node *np,
					const char *what)
{
	struct resource res;
	void __iomem *base;
	int ret;

	ret = of_address_to_resource(np, 0, &res);
	if (ret) {
		dev_err(dev, "failed to resolve %s regs from %pOF: %d\n",
			what, np, ret);
		return ERR_PTR(ret);
	}

	base = devm_ioremap(dev, res.start, resource_size(&res));
	if (!base) {
		dev_err(dev, "failed to map %s regs from %pOF (%pR)\n",
			what, np, &res);
		return ERR_PTR(-ENOMEM);
	}
	return base;
}

static int msm7x30_core_get_child_clocks(struct device *agg_dev,
					 struct device_node *child_np,
					 struct clk_bulk_data **bulk)
{
	struct platform_device *child_pdev;
	int n;

	child_pdev = of_find_device_by_node(child_np);
	if (!child_pdev)
		return -EPROBE_DEFER;
	n = devm_clk_bulk_get_all(&child_pdev->dev, bulk);
	put_device(&child_pdev->dev);
	return n;
}

static int msm7x30_mddi_core_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mdp_np, *mddi_np;
	struct msm7x30_mddi *m;
	int n_mdp_clks, n_mddi_clks;
	struct clk_bulk_data *mdp_clks = NULL, *mddi_clks = NULL;
	int ret;

	dev_info(dev, "msm7x30-mddi-core: probe (early-only, no DRM)\n");

	mdp_np = of_parse_phandle(dev->of_node, "qcom,mdp", 0);
	if (!mdp_np)
		return dev_err_probe(dev, -EINVAL,
				     "missing qcom,mdp phandle\n");
	mddi_np = of_parse_phandle(dev->of_node, "qcom,mddi", 0);
	if (!mddi_np) {
		of_node_put(mdp_np);
		return dev_err_probe(dev, -EINVAL,
				     "missing qcom,mddi phandle\n");
	}

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m) {
		ret = -ENOMEM;
		goto err_put_nodes;
	}
	m->dev    = dev;
	m->width  = MSM7X30_MDDI_PANEL_WIDTH;
	m->height = MSM7X30_MDDI_PANEL_HEIGHT;
	m->stride = m->width * 2;	/* RGB565 */
	platform_set_drvdata(pdev, m);

	m->mdp_irq = of_irq_get(mdp_np, 0);
	if (m->mdp_irq < 0) {
		ret = dev_err_probe(dev, m->mdp_irq, "missing MDP IRQ\n");
		goto err_put_nodes;
	}
	m->mddi_irq = of_irq_get(mddi_np, 0);
	if (m->mddi_irq < 0) {
		ret = dev_err_probe(dev, m->mddi_irq, "missing MDDI IRQ\n");
		goto err_put_nodes;
	}

	n_mdp_clks = msm7x30_core_get_child_clocks(dev, mdp_np, &mdp_clks);
	if (n_mdp_clks < 0) {
		ret = dev_err_probe(dev, n_mdp_clks, "MDP clocks\n");
		goto err_put_nodes;
	}
	n_mddi_clks = msm7x30_core_get_child_clocks(dev, mddi_np, &mddi_clks);
	if (n_mddi_clks < 0) {
		ret = dev_err_probe(dev, n_mddi_clks, "MDDI clocks\n");
		goto err_put_nodes;
	}
	m->n_clks = n_mdp_clks + n_mddi_clks;
	m->clks = devm_kcalloc(dev, m->n_clks, sizeof(*m->clks), GFP_KERNEL);
	if (!m->clks) {
		ret = -ENOMEM;
		goto err_put_nodes;
	}
	memcpy(m->clks,              mdp_clks,  n_mdp_clks  * sizeof(*m->clks));
	memcpy(m->clks + n_mdp_clks, mddi_clks, n_mddi_clks * sizeof(*m->clks));

	m->mdp_base  = msm7x30_core_iomap(dev, mdp_np,  "MDP4");
	if (IS_ERR(m->mdp_base)) {
		ret = PTR_ERR(m->mdp_base);
		goto err_put_nodes;
	}
	m->mddi_base = msm7x30_core_iomap(dev, mddi_np, "MDDI");
	if (IS_ERR(m->mddi_base)) {
		ret = PTR_ERR(m->mddi_base);
		goto err_put_nodes;
	}

	/*
	 * Optional MSM rotator block. Only needed for 90/270 DRM rotation;
	 * absent on the early-only path normally, but parsed here too so
	 * the core driver can match the DRM driver's behaviour if the DT
	 * supplies it.
	 */
	{
		struct device_node *rot_np;

		rot_np = of_parse_phandle(dev->of_node, "qcom,rotator", 0);
		if (rot_np) {
			m->rotator_base = msm7x30_core_iomap(dev, rot_np,
							     "ROTATOR");
			if (IS_ERR(m->rotator_base)) {
				ret = PTR_ERR(m->rotator_base);
				m->rotator_base = NULL;
			} else {
				m->rotator_irq = of_irq_get(rot_np, 0);
				if (m->rotator_irq < 0)
					m->rotator_irq = 0;
			}
			of_node_put(rot_np);
			if (ret)
				goto err_put_nodes;
		}
	}

	of_node_put(mddi_np);
	of_node_put(mdp_np);
	mdp_np = mddi_np = NULL;

	ret = msm7x30_mddi_hw_init(m);
	if (ret) {
		ret = dev_err_probe(dev, ret, "hw_init failed\n");
		goto err_put_nodes;
	}

	/*
	 * simplefb buffer the refresh worker pushes. earlycon-fb /
	 * simpledrm fbdev fill it. Hard-coded for now -- matches the
	 * chosen { stdout-path = &fb0; fb0 = framebuffer@2fd00000; }
	 * region declared in the speedy DTS.
	 */
	m->simplefb_dma = 0x2fd00000;

	ret = msm7x30_mddi_refresh_start(m);
	if (ret) {
		dev_err(dev, "refresh_start failed: %d\n", ret);
		msm7x30_mddi_hw_fini(m);
		return ret;
	}

	dev_info(dev,
		 "msm7x30-mddi-core ready: panel %ux%u, pushing %pad every %u ms\n",
		 m->width, m->height, &m->simplefb_dma,
		 m->refresh_interval_ms);
	return 0;

err_put_nodes:
	of_node_put(mddi_np);
	of_node_put(mdp_np);
	return ret;
}

static void msm7x30_mddi_core_remove(struct platform_device *pdev)
{
	struct msm7x30_mddi *m = platform_get_drvdata(pdev);

	msm7x30_mddi_refresh_stop(m);
	msm7x30_mddi_hw_fini(m);
}

static const struct of_device_id msm7x30_mddi_core_of_match[] = {
	{ .compatible = "qcom,msm7x30-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_mddi_core_of_match);

static struct platform_driver msm7x30_mddi_core_driver = {
	.probe	= msm7x30_mddi_core_probe,
	.remove	= msm7x30_mddi_core_remove,
	.driver = {
		.name		= "msm7x30-mddi-core",
		.of_match_table	= msm7x30_mddi_core_of_match,
	},
};
module_platform_driver(msm7x30_mddi_core_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDP4/MDDI early-only core driver");
MODULE_LICENSE("GPL");
