// SPDX-License-Identifier: GPL-2.0-only
/*
 * Staged power sequencer for Broadcom WLAN chips on SDIO.
 *
 * Implements the bring-up shape the BCM4329 datasheet documents:
 *
 *   pre_power_on (cold-boot):
 *     1. assert WL_REG_ON LOW                 (chip off)
 *     2. gate LPO buffer off                  (PMU has no clock)
 *     3. sleep @drain-delay-us                (chip drains: internal LDOs
 *                                              collapse, PMU state machine
 *                                              halts -- no LPO to step it)
 *     4. enable LPO buffer                    (32 kHz starts flowing)
 *     5. sleep @lpo-settle-delay-ms           (LPO stabilises before the
 *                                              chip's PMU samples it on
 *                                              WL_REG_ON deassert)
 *
 *   post_power_on:
 *     1. deassert WL_REG_ON HIGH              (chip enters POR sequence)
 *     2. sleep @chip-startup-delay-ms         (internal xtal startup +
 *                                              PMU sequencing before
 *                                              mmc-core probes the SDIO
 *                                              bus)
 *
 *   power_off:
 *     1. assert WL_REG_ON LOW
 *     2. sleep @power-off-drain-delay-us      (let chip drain again)
 *     3. gate LPO buffer off
 *
 * The key differentiator from mmc-pwrseq-simple is step 2 of pre_power_on:
 * pwrseq-simple keeps the LPO running for the entire WL_REG_ON-low window,
 * so the chip's PMU sleep-state machine keeps stepping through whatever
 * (possibly wedged) state it inherited. With LPO gated off during the
 * drain, the PMU genuinely halts, and the next LPO enable + reset deassert
 * is closer to a true cold POR.
 *
 * Per the BCM4329 datasheet, LPO must be present and stable ≥50 ms before
 * WL_REG_ON deasserts; that's what @lpo-settle-delay-ms gates.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>

#include <linux/mmc/host.h>

#include "pwrseq.h"

struct mmc_pwrseq_brcm {
	struct mmc_pwrseq	pwrseq;
	struct clk		*lpo;
	struct gpio_desc	*reset;
	struct pinctrl		*pinctrl;
	struct pinctrl_state	*pinctrl_default;
	struct pinctrl_state	*pinctrl_off;
	u32			drain_delay_us;
	u32			lpo_settle_delay_ms;
	u32			chip_startup_delay_ms;
	u32			power_off_drain_delay_us;
};

#define to_pwrseq_brcm(p) container_of(p, struct mmc_pwrseq_brcm, pwrseq)

/*
 * The LPO buffer (clk-pm8058 CLK_BUF_A0) is held CLK_IS_CRITICAL by
 * the clock framework, so its enable bit (SSBI 0x196 bit 7) stays at
 * 1 from registration onwards. We deliberately do NOT toggle the
 * clk_disable/enable refcount in the drain cycle -- instead we gate
 * the route via pinctrl state changes on the pad (gpio38 func2 ->
 * normal output-low). That keeps HBOOT's clock state intact in case
 * any other consumer (modem, RF buffer, future PWM) shares the
 * source.
 */
static void pwrseq_brcm_lpo_gate_from_chip(struct mmc_pwrseq_brcm *pwrseq)
{
	int ret;

	if (IS_ERR_OR_NULL(pwrseq->pinctrl) || !pwrseq->pinctrl_off)
		return;

	ret = pinctrl_select_state(pwrseq->pinctrl, pwrseq->pinctrl_off);
	if (ret)
		dev_warn(pwrseq->pwrseq.dev,
			 "pwrseq-brcm: pinctrl 'off' select failed: %d\n",
			 ret);
}

static void pwrseq_brcm_lpo_route_to_chip(struct mmc_pwrseq_brcm *pwrseq)
{
	int ret;

	if (IS_ERR_OR_NULL(pwrseq->pinctrl) || !pwrseq->pinctrl_default)
		return;

	ret = pinctrl_select_state(pwrseq->pinctrl, pwrseq->pinctrl_default);
	if (ret)
		dev_warn(pwrseq->pwrseq.dev,
			 "pwrseq-brcm: pinctrl 'default' select failed: %d\n",
			 ret);
}

static void pwrseq_brcm_set_reset(struct mmc_pwrseq_brcm *pwrseq, int value)
{
	if (!IS_ERR_OR_NULL(pwrseq->reset))
		gpiod_set_value_cansleep(pwrseq->reset, value);
}

static void pwrseq_brcm_pre_power_on(struct mmc_host *host)
{
	struct mmc_pwrseq_brcm *pwrseq = to_pwrseq_brcm(host->pwrseq);

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: pre_power_on: assert WL_REG_ON LOW + gate LPO route from chip (pinctrl 'off')\n");
	pwrseq_brcm_set_reset(pwrseq, 1);
	pwrseq_brcm_lpo_gate_from_chip(pwrseq);

	if (pwrseq->drain_delay_us) {
		dev_info(pwrseq->pwrseq.dev,
			 "pwrseq-brcm: pre_power_on: drain msleep %u ms\n",
			 DIV_ROUND_UP(pwrseq->drain_delay_us, 1000));
		msleep(DIV_ROUND_UP(pwrseq->drain_delay_us, 1000));
	}

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: pre_power_on: route LPO to chip (pinctrl 'default')\n");
	pwrseq_brcm_lpo_route_to_chip(pwrseq);

	if (pwrseq->lpo_settle_delay_ms) {
		dev_info(pwrseq->pwrseq.dev,
			 "pwrseq-brcm: pre_power_on: lpo settle msleep %u ms\n",
			 pwrseq->lpo_settle_delay_ms);
		msleep(pwrseq->lpo_settle_delay_ms);
	}

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: pre_power_on: done (WL_REG_ON still LOW for mmc-core voltage ramp)\n");
}

static void pwrseq_brcm_post_power_on(struct mmc_host *host)
{
	struct mmc_pwrseq_brcm *pwrseq = to_pwrseq_brcm(host->pwrseq);

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: post_power_on: deassert WL_REG_ON HIGH\n");
	pwrseq_brcm_set_reset(pwrseq, 0);

	if (pwrseq->chip_startup_delay_ms) {
		dev_info(pwrseq->pwrseq.dev,
			 "pwrseq-brcm: post_power_on: chip startup msleep %u ms\n",
			 pwrseq->chip_startup_delay_ms);
		msleep(pwrseq->chip_startup_delay_ms);
	}

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: post_power_on: done (chip ready for SDIO enumeration)\n");
}

static void pwrseq_brcm_power_off(struct mmc_host *host)
{
	struct mmc_pwrseq_brcm *pwrseq = to_pwrseq_brcm(host->pwrseq);

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: power_off: assert WL_REG_ON LOW\n");
	pwrseq_brcm_set_reset(pwrseq, 1);

	if (pwrseq->power_off_drain_delay_us) {
		dev_info(pwrseq->pwrseq.dev,
			 "pwrseq-brcm: power_off: drain msleep %u ms\n",
			 DIV_ROUND_UP(pwrseq->power_off_drain_delay_us, 1000));
		msleep(DIV_ROUND_UP(pwrseq->power_off_drain_delay_us, 1000));
	}

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: power_off: gate LPO route from chip (pinctrl 'off')\n");
	pwrseq_brcm_lpo_gate_from_chip(pwrseq);

	dev_info(pwrseq->pwrseq.dev,
		 "pwrseq-brcm: power_off: done (chip held off)\n");
}

static const struct mmc_pwrseq_ops mmc_pwrseq_brcm_ops = {
	.pre_power_on	= pwrseq_brcm_pre_power_on,
	.post_power_on	= pwrseq_brcm_post_power_on,
	.power_off	= pwrseq_brcm_power_off,
};

static const struct of_device_id mmc_pwrseq_brcm_of_match[] = {
	{ .compatible = "brcm,bcm4329-pwrseq" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmc_pwrseq_brcm_of_match);

static int mmc_pwrseq_brcm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mmc_pwrseq_brcm *pwrseq;

	pwrseq = devm_kzalloc(dev, sizeof(*pwrseq), GFP_KERNEL);
	if (!pwrseq)
		return -ENOMEM;

	/*
	 * The "lpo" clk reference is kept as an OF dependency declaration
	 * (probe deferral until the PMIC clk provider is ready), but the
	 * driver never toggles its prepare/enable state at runtime --
	 * the buffer is held on by CLK_IS_CRITICAL in the provider.
	 * Gating happens via pinctrl on the pad route, not via the clk.
	 */
	pwrseq->lpo = devm_clk_get_optional(dev, "lpo");
	if (IS_ERR(pwrseq->lpo))
		return dev_err_probe(dev, PTR_ERR(pwrseq->lpo),
				     "failed to get lpo clock\n");

	pwrseq->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pwrseq->reset))
		return dev_err_probe(dev, PTR_ERR(pwrseq->reset),
				     "failed to get reset gpio\n");

	/*
	 * Pinctrl states for the LPO route. "default" routes the PMIC's
	 * LPO buffer output to the chip's LPO_IN pad; "off" puts the pad
	 * in a non-clock state (typically normal-output-low). Both are
	 * optional -- if either is missing, the gating call is a no-op
	 * and the chip sees LPO continuously.
	 */
	pwrseq->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pwrseq->pinctrl)) {
		dev_warn(dev, "pwrseq-brcm: no pinctrl: %ld\n",
			 PTR_ERR(pwrseq->pinctrl));
		pwrseq->pinctrl = NULL;
	} else {
		pwrseq->pinctrl_default = pinctrl_lookup_state(pwrseq->pinctrl,
							       "default");
		if (IS_ERR(pwrseq->pinctrl_default))
			pwrseq->pinctrl_default = NULL;

		pwrseq->pinctrl_off = pinctrl_lookup_state(pwrseq->pinctrl,
							   "off");
		if (IS_ERR(pwrseq->pinctrl_off))
			pwrseq->pinctrl_off = NULL;

		dev_info(dev,
			 "pwrseq-brcm: pinctrl states default=%s off=%s\n",
			 pwrseq->pinctrl_default ? "ok" : "missing",
			 pwrseq->pinctrl_off ? "ok" : "missing");
	}

	device_property_read_u32(dev, "drain-delay-us",
				 &pwrseq->drain_delay_us);
	device_property_read_u32(dev, "lpo-settle-delay-ms",
				 &pwrseq->lpo_settle_delay_ms);
	device_property_read_u32(dev, "chip-startup-delay-ms",
				 &pwrseq->chip_startup_delay_ms);
	device_property_read_u32(dev, "power-off-drain-delay-us",
				 &pwrseq->power_off_drain_delay_us);

	pwrseq->pwrseq.dev = dev;
	pwrseq->pwrseq.ops = &mmc_pwrseq_brcm_ops;
	pwrseq->pwrseq.owner = THIS_MODULE;
	platform_set_drvdata(pdev, pwrseq);

	return mmc_pwrseq_register(&pwrseq->pwrseq);
}

static void mmc_pwrseq_brcm_remove(struct platform_device *pdev)
{
	struct mmc_pwrseq_brcm *pwrseq = platform_get_drvdata(pdev);

	mmc_pwrseq_unregister(&pwrseq->pwrseq);
}

static struct platform_driver mmc_pwrseq_brcm_driver = {
	.probe = mmc_pwrseq_brcm_probe,
	.remove = mmc_pwrseq_brcm_remove,
	.driver = {
		.name = "pwrseq_brcm",
		.of_match_table = mmc_pwrseq_brcm_of_match,
	},
};

module_platform_driver(mmc_pwrseq_brcm_driver);
MODULE_DESCRIPTION("Staged power sequencer for Broadcom WLAN chips");
MODULE_LICENSE("GPL");
