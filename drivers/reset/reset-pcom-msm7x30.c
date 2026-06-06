// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 PCOM-backed reset controller.
 *
 * MSM7x30 GCC owns a per-clock-domain RST_N line for each modem-owned
 * clock (SDC core, USB HS, audio, camera, ...). Toggling RST_N puts
 * the entire IP block into reset: every register, state machine, and
 * FIFO returns to power-on defaults -- which is the only reliable way
 * to recover an SDC controller wedged after a data CRC fail, where
 * MCICLEAR doesn't clear the latched STATUS bits.
 *
 * Like the rest of the GCC controls on this SoC, RST_N is modem-owned.
 * Apps-side writes go nowhere; the modem must be asked via PCOM:
 *
 *   PCOM_CLKCTL_RPC_RESET_ASSERT   (cmd 110) -- assert RST_N
 *   PCOM_CLKCTL_RPC_RESET_DEASSERT (cmd 111) -- deassert RST_N
 *
 * Mirrors downstream's pc_clk_reset() in arch/arm/mach-msm/clock-pcom.c,
 * exposed here as a reset-controller so consumers (msm7x30-sdcc's
 * reset_and_restore, future audio/camera recovery paths) use the
 * standard reset_control_assert / _deassert API:
 *
 *   resets = <&pcom_reset PCOM_CLK_SDC4>;
 *   reset-names = "core";
 *
 *   rstc = devm_reset_control_get(dev, "core");
 *   reset_control_assert(rstc); udelay(20); reset_control_deassert(rstc);
 *
 * The reset id passed across the DT cell is the PCOM clock id from
 * <dt-bindings/clock/qcom,pcom-msm7x30.h> -- same value the clk-pcom
 * provider uses, so the binding stays self-consistent.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset-controller.h>
#include <linux/soc/qcom/pcom.h>

#define PCOM_RESET_MAX	256	/* PCOM ids are small; matches clk-pcom. */

static int pcom_reset_assert(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	unsigned int pcom_id = id;

	return qcom_pcom_call(PCOM_CLKCTL_RPC_RESET_ASSERT, &pcom_id, NULL);
}

static int pcom_reset_deassert(struct reset_controller_dev *rcdev,
			       unsigned long id)
{
	unsigned int pcom_id = id;

	return qcom_pcom_call(PCOM_CLKCTL_RPC_RESET_DEASSERT, &pcom_id, NULL);
}

static const struct reset_control_ops pcom_reset_ops = {
	.assert		= pcom_reset_assert,
	.deassert	= pcom_reset_deassert,
};

static int pcom_reset_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_controller_dev *rcdev;

	rcdev = devm_kzalloc(dev, sizeof(*rcdev), GFP_KERNEL);
	if (!rcdev)
		return -ENOMEM;

	rcdev->owner = THIS_MODULE;
	rcdev->ops = &pcom_reset_ops;
	rcdev->of_node = dev->of_node;
	rcdev->nr_resets = PCOM_RESET_MAX;

	dev_info(dev, "ready: PCOM-backed reset controller (up to %u ids)\n",
		 PCOM_RESET_MAX);
	return devm_reset_controller_register(dev, rcdev);
}

static const struct of_device_id pcom_reset_of_match[] = {
	{ .compatible = "qcom,pcom-reset-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, pcom_reset_of_match);

static struct platform_driver pcom_reset_driver = {
	.probe	= pcom_reset_probe,
	.driver	= {
		.name		= "pcom-reset-msm7x30",
		.of_match_table	= pcom_reset_of_match,
	},
};
module_platform_driver(pcom_reset_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM-backed reset controller");
MODULE_LICENSE("GPL");
