// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCOM-backed GPIO controller for MSM7x30.
 *
 * The MSM7x30 TLMM has a peculiar split: pin MUX/PULL/DRIVE config is
 * owned by the modem (PCOM RPC 37, exposed by pinctrl-pcom-msm7x30),
 * AND on some GPIOs the value-out/value-in registers are modem-owned
 * too. Apps CPU can't drive those directly via the TLMM block at
 * 0xAC001000/0xAC101000 (handled by gpio-msm7x30.c) -- writes are
 * silently dropped, reads return stale data.
 *
 * For those modem-owned GPIOs we go through PCOM:
 *   PCOM_GPIO_IN  (59): data1 = gpio, returns data1 = value
 *   PCOM_GPIO_OUT (60): data1 = gpio, data2 = value
 *
 * Direction setting is delegated to pinctrl (pinctrl-pcom-msm7x30
 * via PCOM RPC 37). This driver exposes only get/set/get_direction
 * via gpiochip; direction_input/output return -ENOTSUPP since they
 * require the pinctrl mux config that's outside our scope.
 *
 * DT example:
 *   pcom_gpio: pcom-gpio {
 *           compatible = "qcom,pcom-gpio-msm7x30";
 *           gpio-controller;
 *           #gpio-cells = <2>;
 *           ngpios = <182>;
 *   };
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/gpio/driver.h>
#include <linux/init.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/pcom.h>

#define DRIVER_NAME		"qcom-pcom-gpio-msm7x30"
#define PCOM_GPIO_NGPIO_DEFAULT	182		/* MSM7x30 TLMM max */

struct pcom_gpio {
	struct device		*dev;
	struct gpio_chip	chip;
};

static int pcom_gpio_get(struct gpio_chip *chip, unsigned int offset)
{
	unsigned int gpio = offset, val = 0;
	int err;

	err = qcom_pcom_call(PCOM_GPIO_IN, &gpio, &val);
	if (err) {
		dev_dbg(chip->parent, "GPIO_IN %u failed: %d\n", offset, err);
		return err;
	}
	return val & 1;
}

static void pcom_gpio_set(struct gpio_chip *chip, unsigned int offset, int value)
{
	unsigned int gpio = offset, val = value ? 1 : 0;
	int err;

	err = qcom_pcom_call(PCOM_GPIO_OUT, &gpio, &val);
	if (err)
		dev_dbg(chip->parent, "GPIO_OUT %u=%d failed: %d\n",
			offset, value, err);
}

/*
 * Direction config is owned by pinctrl-pcom-msm7x30 (PCOM RPC 37).
 * Return -ENOTSUPP so callers know to drive direction via pinctrl_*
 * helpers (gpiod_direction_* will see ENOTSUPP and either give up or
 * use the pinmux path). Reading direction back from PCOM has no
 * defined command, so report 0 (output) as a sane default -- the
 * gpiolib direction-querying paths aren't critical for our consumers.
 */
static int pcom_gpio_direction_input(struct gpio_chip *chip,
				     unsigned int offset)
{
	return -ENOTSUPP;
}

static int pcom_gpio_direction_output(struct gpio_chip *chip,
				      unsigned int offset, int value)
{
	/*
	 * Best-effort: drive the value via PCOM_GPIO_OUT and let the
	 * caller / pinctrl set the direction. Returning success so a
	 * gpiod_set_value() that comes after a request still does the
	 * write; callers needing actual direction control should bind
	 * a pinctrl state instead.
	 */
	pcom_gpio_set(chip, offset, value);
	return 0;
}

static int pcom_gpio_get_direction(struct gpio_chip *chip, unsigned int offset)
{
	return GPIO_LINE_DIRECTION_OUT;
}

static int qcom_pcom_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pcom_gpio *pg;
	u32 ngpios = PCOM_GPIO_NGPIO_DEFAULT;
	int ret;

	pg = devm_kzalloc(dev, sizeof(*pg), GFP_KERNEL);
	if (!pg)
		return -ENOMEM;
	pg->dev = dev;

	of_property_read_u32(dev->of_node, "ngpios", &ngpios);

	pg->chip.label		= DRIVER_NAME;
	pg->chip.parent		= dev;
	pg->chip.owner		= THIS_MODULE;
	pg->chip.base		= -1;		/* dynamic */
	pg->chip.ngpio		= ngpios;
	pg->chip.get		= pcom_gpio_get;
	pg->chip.set		= pcom_gpio_set;
	pg->chip.direction_input  = pcom_gpio_direction_input;
	pg->chip.direction_output = pcom_gpio_direction_output;
	pg->chip.get_direction	  = pcom_gpio_get_direction;
	pg->chip.can_sleep	= true; /* qcom_pcom_call sleeps */

	/*
	 * Forward request/free to pinctrl so requesting a GPIO via this
	 * chip flips the alt-function back to GPIO (func=0) via
	 * pinctrl-pcom-msm7x30. Without this, a pin previously muxed
	 * to e.g. SDIO would stay on SDIO mux when accessed as GPIO,
	 * and our PCOM_GPIO_IN/OUT would target an inactive function.
	 */
	pg->chip.request	= gpiochip_generic_request;
	pg->chip.free		= gpiochip_generic_free;

	ret = devm_gpiochip_add_data(dev, &pg->chip, pg);
	if (ret)
		return dev_err_probe(dev, ret, "gpiochip add failed\n");

	dev_info(dev, "registered: %u modem-owned GPIOs via PCOM (cmd %u/%u)\n",
		 ngpios, PCOM_GPIO_IN, PCOM_GPIO_OUT);
	return 0;
}

static const struct of_device_id qcom_pcom_gpio_of_match[] = {
	{ .compatible = "qcom,pcom-gpio-msm7x30" },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_pcom_gpio_of_match);

static struct platform_driver qcom_pcom_gpio_driver = {
	.probe	= qcom_pcom_gpio_probe,
	.driver	= {
		.name		= DRIVER_NAME,
		.of_match_table	= qcom_pcom_gpio_of_match,
	},
};
module_platform_driver(qcom_pcom_gpio_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM-backed GPIO controller");
MODULE_LICENSE("GPL");
