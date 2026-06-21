// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 PCOM-backed regulator provider.
 *
 * MSM7x30 PMIC LDOs / SMPS rails are controlled by the modem ARM9, not
 * directly accessible from the apps CPU. Downstream HTC kernels reach
 * them via the bespoke vreg_*() API that wraps PCOM_VREG_SWITCH (cmd
 * 30) and PCOM_VREG_SET_LEVEL (cmd 31). This driver wraps the same
 * RPCs behind the mainline regulator framework so consumers do
 * regulator_enable() like any other ARM SoC.
 *
 * DT binding:
 *
 *   pcom_vreg: pcom-vreg {
 *       compatible = "qcom,pcom-vreg-msm7x30";
 *
 *       pcom_vreg_gp10: gp10 {
 *           qcom,pcom-vreg-id = <35>;
 *           regulator-name = "gp10";
 *           regulator-min-microvolt = <1800000>;
 *           regulator-max-microvolt = <3300000>;
 *       };
 *   };
 *
 *   &sdcc4 { vmmc-supply = <&pcom_vreg_gp10>; };
 *
 * The regulator framework calls our .enable hook before the consumer
 * driver's set_ios writes any controller register, matching
 * downstream's translate_vdd() ordering.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pcom.h>

struct pcom_vreg {
	struct regulator_desc	desc;
	struct regulator_dev	*rdev;
	u32			pcom_id;
	/*
	 * Cached set-voltage. The PCOM_VREG_RATE-style query isn't
	 * supported (downstream doesn't expose one), so we return the
	 * last value we asked the modem for. Initialised to the rail's
	 * constraint minimum at register time so the framework's
	 * mandatory get_voltage at probe has something sensible to
	 * return.
	 */
	int			last_uV;
};

static int pcom_vreg_enable(struct regulator_dev *rdev)
{
	struct pcom_vreg *v = rdev_get_drvdata(rdev);
	unsigned int id = v->pcom_id;
	unsigned int enable = 1;
	int ret;

	dev_info(&rdev->dev, "enable '%s' (PCOM id=%u)\n",
		 v->desc.name, v->pcom_id);
	ret = qcom_pcom_call(PCOM_VREG_SWITCH, &id, &enable);
	if (ret)
		dev_warn(&rdev->dev,
			 "enable '%s' (id=%u) failed: %d\n",
			 v->desc.name, v->pcom_id, ret);
	return ret;
}

static int pcom_vreg_disable(struct regulator_dev *rdev)
{
	struct pcom_vreg *v = rdev_get_drvdata(rdev);
	unsigned int id = v->pcom_id;
	unsigned int enable = 0;
	int ret;

	dev_info(&rdev->dev, "disable '%s' (PCOM id=%u)\n",
		 v->desc.name, v->pcom_id);
	ret = qcom_pcom_call(PCOM_VREG_SWITCH, &id, &enable);
	if (ret)
		dev_warn(&rdev->dev,
			 "disable '%s' (id=%u) failed: %d\n",
			 v->desc.name, v->pcom_id, ret);
	return ret;
}

static int pcom_vreg_set_voltage(struct regulator_dev *rdev,
				 int min_uV, int max_uV, unsigned int *selector)
{
	struct pcom_vreg *v = rdev_get_drvdata(rdev);
	unsigned int id = v->pcom_id;
	unsigned int mv = max_uV / 1000;	/* PCOM takes millivolts. */
	int ret;

	/*
	 * always-on guard: when the regulator is marked
	 * regulator-always-on in DT, mmc-core's
	 * mmc_regulator_set_ocr still calls regulator_set_voltage
	 * on every MMC_POWER_UP with the *current consumer's*
	 * desired voltage. On the BCM4329 setup, gp10 is shared
	 * between sdcc4 (microSD) and sdcc3 (WiFi); a microSD
	 * rescan would otherwise glitch the WiFi chip's VDD as
	 * mmc-core retunes the rail to whatever the new consumer
	 * asked for. The regulator framework guards enable/disable
	 * on always-on rails but not set_voltage, so we have to
	 * gate it ourselves.
	 *
	 * Log the call so we can see it land in dmesg, then
	 * return early without touching the PCOM. v->last_uV
	 * remains whatever the rail was set to at startup.
	 */
	if (rdev->constraints && rdev->constraints->always_on) {
		dev_info(&rdev->dev,
			 "set_voltage '%s' SKIPPED (always-on); requested %d..%d uV (would have written %u mV); rail stays at %d uV\n",
			 v->desc.name, min_uV, max_uV, mv, v->last_uV);
		return 0;
	}

	dev_info(&rdev->dev,
		 "set_voltage '%s' (PCOM id=%u) range=%d..%d uV -> %u mV\n",
		 v->desc.name, v->pcom_id, min_uV, max_uV, mv);
	ret = qcom_pcom_call(PCOM_VREG_SET_LEVEL, &id, &mv);
	if (ret) {
		dev_warn(&rdev->dev,
			 "set_voltage '%s' to %u mV failed: %d\n",
			 v->desc.name, mv, ret);
		return ret;
	}
	v->last_uV = max_uV;
	return 0;
}

static int pcom_vreg_get_voltage(struct regulator_dev *rdev)
{
	struct pcom_vreg *v = rdev_get_drvdata(rdev);

	return v->last_uV;
}

static const struct regulator_ops pcom_vreg_ops = {
	.enable		= pcom_vreg_enable,
	.disable	= pcom_vreg_disable,
	/*
	 * No .is_enabled: PCOM has no reliable query cmd. Omitting the op
	 * lets _regulator_is_enabled fall back to rdev->use_count, which
	 * the framework maintains internally from enable/disable calls.
	 * Returning -ENOSYS from the op propagates back through
	 * regulator_enable -> mmc_regulator_set_ocr as a spurious failure
	 * (LDO is actually programmed, but mmc-core reports "could not
	 * set regulator OCR (-38)" on every set_ios).
	 */
	.set_voltage	= pcom_vreg_set_voltage,
	.get_voltage	= pcom_vreg_get_voltage,
	/*
	 * regulator_list_voltage_linear maps selector -> uV using
	 * desc.min_uV + sel * desc.uV_step. Required for mmc-core's
	 * mmc_regulator_get_ocrmask path: it calls regulator_count_voltages
	 * (which returns -EINVAL when n_voltages == 0) and then iterates
	 * list_voltage to build the OCR-bit mask. Without these, the SDC
	 * driver's vmmc-supply consumer never gets a usable mask and every
	 * subsequent set_ios calls regulator_set_voltage with a vdd outside
	 * the DT min/max constraint window -> -EINVAL -> LDO stuck at the
	 * constraints.min_uV seed (e.g. 2.7 V on Speedy gp10 instead of the
	 * negotiated 3.0 V).
	 */
	.list_voltage	= regulator_list_voltage_linear,
};

static int pcom_vreg_probe_child(struct device *dev, struct device_node *np,
				 unsigned int *count)
{
	struct pcom_vreg *v;
	struct regulator_init_data *init_data;
	struct regulator_config cfg = { 0 };
	u32 id;
	int ret;

	ret = of_property_read_u32(np, "qcom,pcom-vreg-id", &id);
	if (ret) {
		dev_warn(dev, "%pOFn: missing qcom,pcom-vreg-id\n", np);
		return ret;
	}

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;

	v->pcom_id = id;
	v->desc.name		= devm_kstrdup(dev, np->name, GFP_KERNEL);
	v->desc.id		= id;
	v->desc.type		= REGULATOR_VOLTAGE;
	v->desc.owner		= THIS_MODULE;
	v->desc.ops		= &pcom_vreg_ops;
	v->desc.continuous_voltage_range = true;
	v->desc.of_match	= np->name;

	init_data = of_get_regulator_init_data(dev, np, &v->desc);
	if (!init_data)
		return -ENOMEM;

	/*
	 * Linear voltage range derived from the DT regulator-min /
	 * regulator-max-microvolt constraints. 100 mV step covers the
	 * granularity downstream's PCOM_VREG_SET_LEVEL actually honours
	 * (millivolts, not microvolts). n_voltages must be non-zero or
	 * regulator_count_voltages returns -EINVAL.
	 */
	v->desc.min_uV		= init_data->constraints.min_uV;
	v->desc.uV_step		= 100000;
	v->desc.linear_min_sel	= 0;
	v->desc.n_voltages	=
		(init_data->constraints.max_uV - init_data->constraints.min_uV)
		/ v->desc.uV_step + 1;

	/* Seed the cached voltage from the constraint min so the
	 * framework's get_voltage at probe has a sensible value before
	 * any explicit set_voltage runs. */
	v->last_uV = init_data->constraints.min_uV;

	cfg.dev		= dev;
	cfg.init_data	= init_data;
	cfg.of_node	= np;
	cfg.driver_data	= v;

	v->rdev = devm_regulator_register(dev, &v->desc, &cfg);
	if (IS_ERR(v->rdev))
		return dev_err_probe(dev, PTR_ERR(v->rdev),
				     "register '%s'\n", v->desc.name);

	dev_info(dev, "registered '%s' (PCOM id=%u)\n", v->desc.name, id);
	(*count)++;
	return 0;
}

static int pcom_vreg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *child;
	unsigned int count = 0;
	int ret;

	for_each_available_child_of_node(dev->of_node, child) {
		ret = pcom_vreg_probe_child(dev, child, &count);
		if (ret) {
			of_node_put(child);
			return ret;
		}
	}

	if (!count) {
		dev_err(dev, "no regulator child nodes\n");
		return -EINVAL;
	}

	dev_info(dev, "ready: %u PMIC vregs via PCOM RPC\n", count);
	return 0;
}

static const struct of_device_id pcom_vreg_of_match[] = {
	{ .compatible = "qcom,pcom-vreg-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, pcom_vreg_of_match);

static struct platform_driver pcom_vreg_driver = {
	.probe	= pcom_vreg_probe,
	.driver	= {
		.name		= "pcom-vreg-msm7x30",
		.of_match_table	= pcom_vreg_of_match,
	},
};
module_platform_driver(pcom_vreg_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM-backed regulator provider");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: qcom-pcom-msm7x30");
