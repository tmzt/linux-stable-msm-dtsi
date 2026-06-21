// SPDX-License-Identifier: GPL-2.0-only
/*
 *  Copyright (C) 2014 Linaro Ltd
 *
 * Author: Ulf Hansson <ulf.hansson@linaro.org>
 *
 *  Simple MMC power sequence management
 */
#include <linux/clk.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/platform_device.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/pinctrl/consumer.h>
#include <linux/property.h>

#include <linux/mmc/host.h>

#include "pwrseq.h"

struct mmc_pwrseq_simple {
	struct mmc_pwrseq pwrseq;
	bool clk_enabled;
	u32 post_power_on_delay_ms;
	u32 power_off_delay_us;
	/* Hold reset asserted for @reset_assert_delay_ms (ms) in pre_power_on,
	 * before mmc-core ramps voltage. Lets the chip's PMU discharge so a
	 * probe after a previous attempt sees a cold-started device.
	 */
	u32 reset_assert_delay_ms;
	/* Settle window (ms) right after reset is deasserted in post_power_on,
	 * before @post_power_on_delay_ms. Distinct from the latter, which is
	 * the "ready for bus traffic" pad after PMU/PLL have settled.
	 */
	u32 post_deassert_delay_ms;
	struct clk *ext_clk;
	struct gpio_descs *reset_gpios;
};

#define to_pwrseq_simple(p) container_of(p, struct mmc_pwrseq_simple, pwrseq)

static void mmc_pwrseq_simple_set_gpios_value(struct mmc_pwrseq_simple *pwrseq,
					      int value)
{
	struct gpio_descs *reset_gpios = pwrseq->reset_gpios;

	if (!IS_ERR(reset_gpios)) {
		unsigned long *values;
		int nvalues = reset_gpios->ndescs;

		values = bitmap_alloc(nvalues, GFP_KERNEL);
		if (!values)
			return;

		if (value)
			bitmap_fill(values, nvalues);
		else
			bitmap_zero(values, nvalues);

		gpiod_set_array_value_cansleep(nvalues, reset_gpios->desc,
					       reset_gpios->info, values);

		bitmap_free(values);
	}
}

static void mmc_pwrseq_simple_pre_power_on(struct mmc_host *host)
{
	struct mmc_pwrseq_simple *pwrseq = to_pwrseq_simple(host->pwrseq);

	if (!IS_ERR(pwrseq->ext_clk) && !pwrseq->clk_enabled) {
		clk_prepare_enable(pwrseq->ext_clk);
		pwrseq->clk_enabled = true;
	}

	mmc_pwrseq_simple_set_gpios_value(pwrseq, 1);

	/*
	 * Mirror power_off()'s drain hold here so the chip's internal LDO
	 * actually collapses before deassert. Without this, the first
	 * mmc_power_up after probe (no preceding mmc_power_off) is just a
	 * brief reset pulse over whatever state the bootloader left, and
	 * chips that need a full power cycle (e.g. BCM4329 on HTC Speedy)
	 * come up half-stuck. Subsequent unbind/rescan cycles already get
	 * the hold via power_off; running it here too is harmless (the GPIO
	 * is already asserted, the sleep just stacks) and removes the
	 * first-vs-rest asymmetry.
	 */
	if (pwrseq->power_off_delay_us)
		usleep_range(pwrseq->power_off_delay_us,
			2 * pwrseq->power_off_delay_us);

	if (pwrseq->reset_assert_delay_ms)
		msleep(pwrseq->reset_assert_delay_ms);
}

static void mmc_pwrseq_simple_post_power_on(struct mmc_host *host)
{
	struct mmc_pwrseq_simple *pwrseq = to_pwrseq_simple(host->pwrseq);
	struct device *dev = pwrseq->pwrseq.dev;
	int rc;

	mmc_pwrseq_simple_set_gpios_value(pwrseq, 0);

	if (pwrseq->post_deassert_delay_ms)
		msleep(pwrseq->post_deassert_delay_ms);

	if (pwrseq->post_power_on_delay_ms)
		msleep(pwrseq->post_power_on_delay_ms);

	/*
	 * Re-select the "default" pinctrl state once the chip is
	 * powered up so the muxing required during normal operation
	 * (e.g. PM8058 GPIO 38 in func2 for the 32 kHz LPO on the
	 * BCM4329 setup) is guaranteed to be in effect after pwrseq
	 * completes, regardless of what happened in between
	 * mmc_power_off and mmc_power_on. Then verify and log the
	 * ext_clock state so dmesg shows whether the 32 kHz buffer
	 * is enabled.
	 *
	 * pinctrl_pm_select_default_state is a no-op if the device
	 * has no pinctrl handle, so this is safe for non-pinctrl
	 * configurations.
	 */
	if (dev) {
		rc = pinctrl_pm_select_default_state(dev);
		if (rc && rc != -ENODEV)
			dev_warn(dev,
				 "pwrseq post_power_on: pinctrl default re-select failed: %d\n",
				 rc);
		else
			dev_info(dev,
				 "pwrseq post_power_on: pinctrl default re-selected (rc=%d)\n",
				 rc);
	}

	if (!IS_ERR(pwrseq->ext_clk)) {
		unsigned long rate = clk_get_rate(pwrseq->ext_clk);

		dev_info(dev,
			 "pwrseq post_power_on: ext_clock rate=%lu Hz refcount-bumped-by-pwrseq=%d\n",
			 rate, pwrseq->clk_enabled);
	} else {
		dev_info(dev,
			 "pwrseq post_power_on: ext_clock not configured\n");
	}
}

static void mmc_pwrseq_simple_power_off(struct mmc_host *host)
{
	struct mmc_pwrseq_simple *pwrseq = to_pwrseq_simple(host->pwrseq);

	mmc_pwrseq_simple_set_gpios_value(pwrseq, 1);

	if (pwrseq->power_off_delay_us)
		usleep_range(pwrseq->power_off_delay_us,
			2 * pwrseq->power_off_delay_us);

	if (!IS_ERR(pwrseq->ext_clk) && pwrseq->clk_enabled) {
		clk_disable_unprepare(pwrseq->ext_clk);
		pwrseq->clk_enabled = false;
	}
}

static const struct mmc_pwrseq_ops mmc_pwrseq_simple_ops = {
	.pre_power_on = mmc_pwrseq_simple_pre_power_on,
	.post_power_on = mmc_pwrseq_simple_post_power_on,
	.power_off = mmc_pwrseq_simple_power_off,
};

static const struct of_device_id mmc_pwrseq_simple_of_match[] = {
	{ .compatible = "mmc-pwrseq-simple",},
	{/* sentinel */},
};
MODULE_DEVICE_TABLE(of, mmc_pwrseq_simple_of_match);

static int mmc_pwrseq_simple_probe(struct platform_device *pdev)
{
	struct mmc_pwrseq_simple *pwrseq;
	struct device *dev = &pdev->dev;

	pwrseq = devm_kzalloc(dev, sizeof(*pwrseq), GFP_KERNEL);
	if (!pwrseq)
		return -ENOMEM;

	pwrseq->ext_clk = devm_clk_get(dev, "ext_clock");
	if (IS_ERR(pwrseq->ext_clk) && PTR_ERR(pwrseq->ext_clk) != -ENOENT)
		return dev_err_probe(dev, PTR_ERR(pwrseq->ext_clk), "external clock not ready\n");

	pwrseq->reset_gpios = devm_gpiod_get_array(dev, "reset",
							GPIOD_OUT_HIGH);
	if (IS_ERR(pwrseq->reset_gpios) &&
	    PTR_ERR(pwrseq->reset_gpios) != -ENOENT &&
	    PTR_ERR(pwrseq->reset_gpios) != -ENOSYS) {
		return dev_err_probe(dev, PTR_ERR(pwrseq->reset_gpios), "reset GPIOs not ready\n");
	}

	device_property_read_u32(dev, "post-power-on-delay-ms",
				 &pwrseq->post_power_on_delay_ms);
	device_property_read_u32(dev, "power-off-delay-us",
				 &pwrseq->power_off_delay_us);
	device_property_read_u32(dev, "reset-assert-delay-ms",
				 &pwrseq->reset_assert_delay_ms);
	device_property_read_u32(dev, "post-deassert-delay-ms",
				 &pwrseq->post_deassert_delay_ms);

	pwrseq->pwrseq.dev = dev;
	pwrseq->pwrseq.ops = &mmc_pwrseq_simple_ops;
	pwrseq->pwrseq.owner = THIS_MODULE;
	platform_set_drvdata(pdev, pwrseq);

	return mmc_pwrseq_register(&pwrseq->pwrseq);
}

static void mmc_pwrseq_simple_remove(struct platform_device *pdev)
{
	struct mmc_pwrseq_simple *pwrseq = platform_get_drvdata(pdev);

	mmc_pwrseq_unregister(&pwrseq->pwrseq);
}

static struct platform_driver mmc_pwrseq_simple_driver = {
	.probe = mmc_pwrseq_simple_probe,
	.remove_new = mmc_pwrseq_simple_remove,
	.driver = {
		.name = "pwrseq_simple",
		.of_match_table = mmc_pwrseq_simple_of_match,
	},
};

module_platform_driver(mmc_pwrseq_simple_driver);
MODULE_DESCRIPTION("Simple power sequence management for MMC");
MODULE_LICENSE("GPL v2");
