// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2010, 2011, 2016 The Linux Foundation. All rights reserved.
 */
#include <linux/bits.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>

#define PM8058_LED_TYPE_COMMON	0x00
#define PM8058_LED_TYPE_KEYPAD	0x01
#define PM8058_LED_TYPE_FLASH	0x02
#define PM8058_LED_TYPE_LPG	0x03

#define PM8058_LED_TYPE_COMMON_MASK	0xf8
#define PM8058_LED_TYPE_KEYPAD_MASK	0xf0
#define PM8058_LED_TYPE_COMMON_SHIFT	3
#define PM8058_LED_TYPE_KEYPAD_SHIFT	4

/*
 * Light Pulse Generator (LPG) -- a set of PWM channels independent of
 * the LED_DRV outputs. PM8058 exposes eight LPG channels; each has
 * seven control registers (CTL0..CTL6) addressed indirectly by
 * writing the channel number to BANK_SEL first. BANK_EN bit N enables
 * channel N's output.
 *
 * Per-channel control register layout:
 *   CTL0 - OUTPUT_EN / PWM_EN / RAMP_GEN_EN / RAMP_START + LUT 1KHz count
 *   CTL1 - BYPASS_LUT flag + LUT high-index
 *   CTL2 - LOOP_EN / RAMP_UP + LUT low-index
 *   CTL3 - PWM value (8 bits LSB)
 *   CTL4 - clock select / pre-divide / M exponent (+ PWM value bit 8)
 *   CTL5 - SIZE_9_BIT flag + pause-count-high
 *   CTL6 - pause-count-low (LUT pause feature)
 *
 * Only the fixed-duty (BYPASS_LUT) backlight use case is implemented:
 * 32 kHz clock, pre-divide 2, exponent 0, 6-bit PWM size.  The driver
 * leaves the LUT / ramp / RGB-routing facilities of LPG alone.
 */
#define PM8058_LPG_CTL_BASE		0x13c
#define PM8058_LPG_CTL(n)		(PM8058_LPG_CTL_BASE + (n))
#define PM8058_LPG_BANK_SEL		0x143
#define PM8058_LPG_BANK_EN		0x144

#define PM8058_LPG_CHANNELS		8

/* CTL0: PWM enable bits (OR'd over the LUT 1KHz-count field). */
#define PM8058_LPG_CTL0_OUTPUT_EN	BIT(3)
#define PM8058_LPG_CTL0_PWM_EN		BIT(2)
#define PM8058_LPG_CTL0_PWM_START \
	(PM8058_LPG_CTL0_OUTPUT_EN | PM8058_LPG_CTL0_PWM_EN)

/* CTL1: skip the LUT, take the PWM value directly from CTL3 (+ CTL4 bit 7). */
#define PM8058_LPG_CTL1_BYPASS_LUT	BIT(6)
/* CTL1 bit 7: hardware PWM-polarity inversion. With this set, the PWM
 * compare-match outputs LOW where it would otherwise be HIGH and vice
 * versa, which is exactly what active-low LED wiring (anode to VLED,
 * cathode to pad) wants -- cdev brightness still scales linearly with
 * PWM duty, but pad LOW fraction = LED-on fraction. Avoids the
 * software-side trick of writing CTL3=(max-value), which puts CTL3 at
 * 0 for max brightness and appears to leave the pad un-driven (Hi-Z)
 * on this silicon. */
#define PM8058_LPG_CTL1_REVERSE_EN	BIT(7)

/* CTL4: clock + pre-divide + M, plus high bit of PWM value when 9-bit. */
#define PM8058_LPG_CTL4_CLK_32KHZ	(2 << 5)
#define PM8058_LPG_CTL4_PREDIV_2	(0 << 3)

#define PM8058_LPG_PWM_6BIT_MAX		0x3f

struct pm8058_led {
	struct regmap *map;
	u32 reg;
	u32 ledtype;
	struct led_classdev cdev;
};

static void pm8058_led_set(struct led_classdev *cled,
	enum led_brightness value)
{
	struct pm8058_led *led;
	int ret = 0;
	unsigned int mask = 0;
	unsigned int val = 0;

	led = container_of(cled, struct pm8058_led, cdev);
	switch (led->ledtype) {
	case PM8058_LED_TYPE_COMMON:
		mask = PM8058_LED_TYPE_COMMON_MASK;
		val = value << PM8058_LED_TYPE_COMMON_SHIFT;
		break;
	case PM8058_LED_TYPE_KEYPAD:
	case PM8058_LED_TYPE_FLASH:
		mask = PM8058_LED_TYPE_KEYPAD_MASK;
		val = value << PM8058_LED_TYPE_KEYPAD_SHIFT;
		break;
	default:
		break;
	}

	ret = regmap_update_bits(led->map, led->reg, mask, val);
	if (ret)
		pr_err("Failed to set LED brightness\n");
}

static enum led_brightness pm8058_led_get(struct led_classdev *cled)
{
	struct pm8058_led *led;
	int ret;
	unsigned int val;

	led = container_of(cled, struct pm8058_led, cdev);

	ret = regmap_read(led->map, led->reg, &val);
	if (ret) {
		pr_err("Failed to get LED brightness\n");
		return LED_OFF;
	}

	switch (led->ledtype) {
	case PM8058_LED_TYPE_COMMON:
		val &= PM8058_LED_TYPE_COMMON_MASK;
		val >>= PM8058_LED_TYPE_COMMON_SHIFT;
		break;
	case PM8058_LED_TYPE_KEYPAD:
	case PM8058_LED_TYPE_FLASH:
		val &= PM8058_LED_TYPE_KEYPAD_MASK;
		val >>= PM8058_LED_TYPE_KEYPAD_SHIFT;
		break;
	default:
		val = LED_OFF;
		break;
	}

	return val;
}

struct pm8058_lpg_led {
	struct regmap *map;
	u32 channel;
	bool active_low;	/* board wires anode to VLED, cathode to pad */
	struct led_classdev cdev;
};

static void pm8058_lpg_set(struct led_classdev *cled,
			   enum led_brightness value)
{
	struct pm8058_lpg_led *led =
		container_of(cled, struct pm8058_lpg_led, cdev);
	int ret;

	ret = regmap_write(led->map, PM8058_LPG_BANK_SEL, led->channel);
	if (ret)
		goto err;
	/* Per-channel duty cycle (CTL3). Polarity inversion for active-low
	 * LEDs is done by the chip via CTL1.REVERSE_EN (set in
	 * pm8058_lpg_setup_channel), not by inverting the duty here, so
	 * brightness scales linearly regardless of wiring polarity. */
	ret = regmap_write(led->map, PM8058_LPG_CTL(3),
			   value & PM8058_LPG_PWM_6BIT_MAX);
	if (ret)
		goto err;
	/* CTL0 holds the per-channel PWM start bits; both must be set
	 * for the channel to drive its output. Clear to stop.
	 */
	ret = regmap_write(led->map, PM8058_LPG_CTL(0),
			   value ? PM8058_LPG_CTL0_PWM_START : 0);
	if (ret)
		goto err;
	/* BANK_EN is the global gate -- one bit per channel. */
	ret = regmap_update_bits(led->map, PM8058_LPG_BANK_EN,
				 BIT(led->channel),
				 value ? BIT(led->channel) : 0);
	if (ret)
		goto err;
	return;
err:
	pr_err("PM8058 LPG ch %u: brightness write failed (%d)\n",
	       led->channel, ret);
}

static int pm8058_lpg_setup_channel(struct pm8058_lpg_led *led)
{
	int ret;

	ret = regmap_write(led->map, PM8058_LPG_BANK_SEL, led->channel);
	if (ret)
		return ret;

	/* Configure all per-channel control registers up front so the
	 * fast path in pm8058_lpg_set() only has to touch CTL0/CTL3 and
	 * BANK_EN. Bypass the LUT (CTL1) so CTL3 is taken as the direct
	 * PWM value, run the 32 kHz clock with pre-divide 2 and M=0
	 * (CTL4) for ~256 Hz with a 6-bit PWM size (CTL5 = 0).
	 */
	ret = regmap_write(led->map, PM8058_LPG_CTL(0), 0);
	if (ret)
		return ret;
	ret = regmap_write(led->map, PM8058_LPG_CTL(1),
			   PM8058_LPG_CTL1_BYPASS_LUT |
			   (led->active_low ? PM8058_LPG_CTL1_REVERSE_EN : 0));
	if (ret)
		return ret;
	ret = regmap_write(led->map, PM8058_LPG_CTL(2), 0);
	if (ret)
		return ret;
	ret = regmap_write(led->map, PM8058_LPG_CTL(3), 0);
	if (ret)
		return ret;
	ret = regmap_write(led->map, PM8058_LPG_CTL(4),
			   PM8058_LPG_CTL4_CLK_32KHZ |
			   PM8058_LPG_CTL4_PREDIV_2);
	if (ret)
		return ret;
	ret = regmap_write(led->map, PM8058_LPG_CTL(5), 0);
	if (ret)
		return ret;
	return regmap_write(led->map, PM8058_LPG_CTL(6), 0);
}

static int pm8058_lpg_probe_child(struct device *dev, struct regmap *map,
				  struct device_node *child)
{
	struct led_init_data init_data = {};
	struct pm8058_lpg_led *led;
	enum led_default_state state;
	u32 channel;
	int ret;

	ret = of_property_read_u32(child, "reg", &channel);
	if (ret) {
		dev_err(dev, "LPG LED %pOF: missing reg\n", child);
		return ret;
	}
	if (channel >= PM8058_LPG_CHANNELS) {
		dev_err(dev, "LPG LED %pOF: invalid channel %u\n",
			child, channel);
		return -EINVAL;
	}

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;
	led->map = map;
	led->channel = channel;
	led->active_low = of_property_read_bool(child, "active-low");
	led->cdev.brightness_set = pm8058_lpg_set;
	led->cdev.max_brightness = PM8058_LPG_PWM_6BIT_MAX;

	ret = pm8058_lpg_setup_channel(led);
	if (ret) {
		dev_err(dev, "LPG ch %u setup failed: %d\n", channel, ret);
		return ret;
	}

	init_data.fwnode = of_fwnode_handle(child);

	state = led_init_default_state_get(init_data.fwnode);
	if (state == LEDS_DEFSTATE_ON) {
		led->cdev.brightness = led->cdev.max_brightness;
		pm8058_lpg_set(&led->cdev, led->cdev.max_brightness);
	} else {
		led->cdev.brightness = LED_OFF;
		pm8058_lpg_set(&led->cdev, LED_OFF);
	}

	return devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
}

static int pm8058_lpg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev_of_node(dev);
	struct device_node *child;
	struct regmap *map;
	int ret = 0;

	map = dev_get_regmap(dev->parent, NULL);
	if (!map) {
		dev_err(dev, "Parent regmap unavailable.\n");
		return -ENXIO;
	}

	for_each_available_child_of_node(np, child) {
		ret = pm8058_lpg_probe_child(dev, map, child);
		if (ret)
			dev_warn(dev, "LPG child %pOF probe failed: %d\n",
				 child, ret);
	}
	return 0;
}

static int pm8058_led_probe(struct platform_device *pdev)
{
	struct led_init_data init_data = {};
	struct device *dev = &pdev->dev;
	struct pm8058_led *led;
	struct device_node *np;
	int ret;
	struct regmap *map;
	enum led_brightness maxbright;
	enum led_default_state state;

	if ((u32)(unsigned long)of_device_get_match_data(dev) ==
	    PM8058_LED_TYPE_LPG)
		return pm8058_lpg_probe(pdev);

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->ledtype = (u32)(unsigned long)of_device_get_match_data(dev);

	map = dev_get_regmap(dev->parent, NULL);
	if (!map) {
		dev_err(dev, "Parent regmap unavailable.\n");
		return -ENXIO;
	}
	led->map = map;

	np = dev_of_node(dev);

	ret = of_property_read_u32(np, "reg", &led->reg);
	if (ret) {
		dev_err(dev, "no register offset specified\n");
		return -EINVAL;
	}

	led->cdev.brightness_set = pm8058_led_set;
	led->cdev.brightness_get = pm8058_led_get;
	if (led->ledtype == PM8058_LED_TYPE_COMMON)
		maxbright = 31; /* 5 bits */
	else
		maxbright = 15; /* 4 bits */
	led->cdev.max_brightness = maxbright;

	init_data.fwnode = of_fwnode_handle(np);

	state = led_init_default_state_get(init_data.fwnode);
	switch (state) {
	case LEDS_DEFSTATE_ON:
		led->cdev.brightness = maxbright;
		pm8058_led_set(&led->cdev, maxbright);
		break;
	case LEDS_DEFSTATE_KEEP:
		led->cdev.brightness = pm8058_led_get(&led->cdev);
		break;
	default:
		led->cdev.brightness = LED_OFF;
		pm8058_led_set(&led->cdev, LED_OFF);
	}

	if (led->ledtype == PM8058_LED_TYPE_KEYPAD ||
	    led->ledtype == PM8058_LED_TYPE_FLASH)
		led->cdev.flags	= LED_CORE_SUSPENDRESUME;

	ret = devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
	if (ret)
		dev_err(dev, "Failed to register LED for %pOF\n", np);

	return ret;
}

static const struct of_device_id pm8058_leds_id_table[] = {
	{
		.compatible = "qcom,pm8058-led",
		.data = (void *)PM8058_LED_TYPE_COMMON
	},
	{
		.compatible = "qcom,pm8058-keypad-led",
		.data = (void *)PM8058_LED_TYPE_KEYPAD
	},
	{
		.compatible = "qcom,pm8058-flash-led",
		.data = (void *)PM8058_LED_TYPE_FLASH
	},
	{
		.compatible = "qcom,pm8058-lpg",
		.data = (void *)PM8058_LED_TYPE_LPG
	},
	{ },
};
MODULE_DEVICE_TABLE(of, pm8058_leds_id_table);

static struct platform_driver pm8058_led_driver = {
	.probe		= pm8058_led_probe,
	.driver		= {
		.name	= "pm8058-leds",
		.of_match_table = pm8058_leds_id_table,
	},
};
module_platform_driver(pm8058_led_driver);

MODULE_DESCRIPTION("PM8058 LEDs driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:pm8058-leds");
