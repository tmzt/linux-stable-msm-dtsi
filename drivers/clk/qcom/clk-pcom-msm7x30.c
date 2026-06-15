// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 PCOM-backed clock provider.
 *
 * On MSM7x30 a number of clocks (SDC core + AHB, audio, camera, USB
 * HS for certain board variants) are owned by the modem ARM9. Apps-
 * side writes to the GCC NS register are silently dropped by the
 * modem ownership arbiter; the only working path is to ask the modem
 * via PCOM_CLKCTL_RPC_ENABLE / _DISABLE / _SET_RATE.
 *
 * This driver registers one struct clk per modem-owned PCOM id and
 * routes the standard clk_ops operations through qcom_pcom_call().
 * Consumers (msm7x30-sdcc, future audio/camera drivers) just call
 * clk_prepare_enable() like any other clk consumer; the PCOM
 * round-trip is invisible.
 *
 * DT binding:
 *
 *   pcom_clk: pcom-clk {
 *       compatible = "qcom,pcom-clk-msm7x30";
 *       #clock-cells = <1>;
 *   };
 *
 *   &sdcc4 {
 *       clocks = <&pcom_clk PCOM_CLK_SDC4>, <&pcom_clk PCOM_CLK_SDC4_P>;
 *       clock-names = "mclk", "apb_pclk";
 *   };
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pcom.h>

#include <dt-bindings/clock/qcom,pcom-msm7x30.h>

/*
 * Table of every modem-owned PCOM clock we expose. Add audio / camera
 * entries here as their consumers come online. The name is what shows
 * up in /sys/kernel/debug/clk/.
 */
struct pcom_clk_def {
	unsigned int	id;		/* PCOM clock id (PCOM_CLK_*) */
	const char	*name;
	unsigned long	default_rate;	/* applied on first enable when the
					 * consumer never called set_rate -- 0
					 * means "leave whatever the modem
					 * defaults to". */
};

static const struct pcom_clk_def pcom_clks_msm7x30[] = {
	{ PCOM_CLK_SDC1,    "pcom_sdc1"    },
	{ PCOM_CLK_SDC1_P,  "pcom_sdc1_p"  },
	{ PCOM_CLK_SDC2,    "pcom_sdc2"    },
	{ PCOM_CLK_SDC2_P,  "pcom_sdc2_p"  },
	{ PCOM_CLK_SDC3,    "pcom_sdc3"    },
	{ PCOM_CLK_SDC3_P,  "pcom_sdc3_p"  },
	{ PCOM_CLK_SDC4,    "pcom_sdc4"    },
	{ PCOM_CLK_SDC4_P,  "pcom_sdc4_p"  },
	/*
	 * Both I2C controller blocks (legacy MSM @ 0xACD00000 and the GSBI
	 * QUP @ 0xA8300000) run from a fixed 19.2 MHz input clock; the
	 * controllers internally divide it down to the requested SCL
	 * frequency. The modem's clk-rate table won't auto-pick this rate
	 * on at least one Speedy AMSS build, so set it explicitly at first
	 * enable -- otherwise the controller wakes up with a 0 Hz input
	 * and the SCL clock never ticks (status reads back stuck-BUSY
	 * forever).
	 */
	{ PCOM_CLK_QUP_I2C, "pcom_qup_i2c", 19200000 },
	{ PCOM_CLK_I2C,     "pcom_i2c",     19200000 },
};

#define PCOM_CLK_MAX	256	/* PCOM ids are small; bound for OF lookup. */

struct pcom_clk {
	struct clk_hw		hw;
	unsigned int		pcom_id;
	unsigned long		cached_rate;	/* last set_rate value, for recalc */
	unsigned long		default_rate;	/* table default; applied on first
						 * enable if nobody set_rate. */
};

#define to_pcom_clk(_hw) container_of(_hw, struct pcom_clk, hw)

static int pcom_clk_enable(struct clk_hw *hw)
{
	struct pcom_clk *c = to_pcom_clk(hw);
	unsigned int id = c->pcom_id;

	/*
	 * Apply the table-declared default rate on first enable. We can't
	 * do this from probe because pcom-clk-msm7x30 typically races
	 * qcom-pcom-msm7x30's transport init and SET_RATE returns
	 * -EPROBE_DEFER. By enable time the transport is up and the
	 * modem responds.  pr_warn_once keeps the log quiet on retries.
	 */
	if (c->default_rate && !c->cached_rate) {
		unsigned int r = c->default_rate;
		int ret = qcom_pcom_call(PCOM_CLKCTL_RPC_SET_RATE, &id, &r);

		if (!ret)
			c->cached_rate = c->default_rate;
		else
			pr_warn_once("pcom-clk id=%u (%s): SET_RATE %lu failed: %d\n",
				     c->pcom_id, clk_hw_get_name(hw),
				     c->default_rate, ret);
	}

	return qcom_pcom_call(PCOM_CLKCTL_RPC_ENABLE, &id, NULL);
}

static void pcom_clk_disable(struct clk_hw *hw)
{
	struct pcom_clk *c = to_pcom_clk(hw);
	unsigned int id = c->pcom_id;

	qcom_pcom_call(PCOM_CLKCTL_RPC_DISABLE, &id, NULL);
}

static int pcom_clk_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct pcom_clk *c = to_pcom_clk(hw);
	unsigned int id = c->pcom_id;
	unsigned int r = rate;
	int ret;

	ret = qcom_pcom_call(PCOM_CLKCTL_RPC_SET_RATE, &id, &r);
	if (ret)
		return ret;
	c->cached_rate = rate;
	return 0;
}

static long pcom_clk_round_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long *parent_rate)
{
	/* Modem decides the actual rate; we accept whatever the consumer
	 * asks for and trust the modem to pick the nearest available. */
	return rate;
}

static unsigned long pcom_clk_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct pcom_clk *c = to_pcom_clk(hw);

	/*
	 * The PCOM_CLKCTL_RPC_RATE query is unreliable on at least one
	 * baseband (modem doesn't always reply). Prefer the last
	 * set_rate value if we have one; fall back to the table-declared
	 * default so consumers + clk_summary see something sensible
	 * even before the first enable triggers a SET_RATE.
	 */
	if (c->cached_rate)
		return c->cached_rate;
	return c->default_rate;
}

static const struct clk_ops pcom_clk_ops = {
	.enable		= pcom_clk_enable,
	.disable	= pcom_clk_disable,
	.set_rate	= pcom_clk_set_rate,
	.round_rate	= pcom_clk_round_rate,
	.recalc_rate	= pcom_clk_recalc_rate,
};

struct pcom_clk_data {
	struct device		*dev;
	struct pcom_clk		*clks[PCOM_CLK_MAX];
};

static struct clk_hw *pcom_clk_of_xlate(struct of_phandle_args *spec,
					void *data)
{
	struct pcom_clk_data *d = data;
	u32 id;

	if (spec->args_count < 1)
		return ERR_PTR(-EINVAL);
	id = spec->args[0];
	if (id >= PCOM_CLK_MAX || !d->clks[id]) {
		dev_warn(d->dev, "no clock at id=%u\n", id);
		return ERR_PTR(-EINVAL);
	}
	return &d->clks[id]->hw;
}

static int pcom_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pcom_clk_data *d;
	unsigned int i;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;
	d->dev = dev;

	for (i = 0; i < ARRAY_SIZE(pcom_clks_msm7x30); i++) {
		const struct pcom_clk_def *def = &pcom_clks_msm7x30[i];
		struct clk_init_data init = {
			.name		= def->name,
			.ops		= &pcom_clk_ops,
			.flags		= 0,
		};
		struct pcom_clk *c;

		if (def->id >= PCOM_CLK_MAX) {
			dev_warn(dev,
				 "clock '%s' id=%u out of range (%u), skipping\n",
				 def->name, def->id, PCOM_CLK_MAX);
			continue;
		}

		c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
		if (!c)
			return -ENOMEM;
		c->pcom_id = def->id;
		c->default_rate = def->default_rate;
		c->hw.init = &init;

		/*
		 * If the table declared a default rate, apply it now --
		 * before the clk is registered with CCF -- so cached_rate
		 * is populated when the framework calls .recalc_rate at
		 * registration time. Some basebands default the rate to 0
		 * (gate ungated but no clock source) which would leave the
		 * consumer IP block clocked at 0 Hz; setting a known input
		 * rate upfront avoids that. PCOM call failure is non-fatal:
		 * we keep cached_rate at 0 and the consumer can still
		 * clk_set_rate later.
		 */
		if (c->default_rate) {
			unsigned int r = c->default_rate;
			int rret = qcom_pcom_call(PCOM_CLKCTL_RPC_SET_RATE,
						  &c->pcom_id, &r);

			if (!rret) {
				c->cached_rate = c->default_rate;
				dev_info(dev,
					 "%s: set initial rate %lu Hz via PCOM\n",
					 def->name, c->default_rate);
			} else {
				dev_warn(dev,
					 "%s: SET_RATE %lu Hz failed: %d (continuing)\n",
					 def->name, c->default_rate, rret);
			}
		}

		ret = devm_clk_hw_register(dev, &c->hw);
		if (ret)
			return dev_err_probe(dev, ret,
					     "register '%s'\n", def->name);

		d->clks[def->id] = c;
	}

	ret = devm_of_clk_add_hw_provider(dev, pcom_clk_of_xlate, d);
	if (ret)
		return dev_err_probe(dev, ret,
				     "add clk provider\n");

	dev_info(dev, "ready: %zu modem-owned clocks via PCOM\n",
		 ARRAY_SIZE(pcom_clks_msm7x30));
	return 0;
}

static const struct of_device_id pcom_clk_of_match[] = {
	{ .compatible = "qcom,pcom-clk-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, pcom_clk_of_match);

static struct platform_driver pcom_clk_driver = {
	.probe	= pcom_clk_probe,
	.driver	= {
		.name		= "pcom-clk-msm7x30",
		.of_match_table	= pcom_clk_of_match,
	},
};
module_platform_driver(pcom_clk_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM-backed clock provider");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: qcom-pcom-msm7x30");
