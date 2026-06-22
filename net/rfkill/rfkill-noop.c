// SPDX-License-Identifier: GPL-2.0-only
/*
 * No-op rfkill driver.
 *
 * Registers a single wlan-type rfkill switch that's always unblocked
 * and whose set_block callback is a no-op. Exists purely so userspace
 * tooling (iwd, NetworkManager, ...) that probes /sys/class/rfkill/
 * sees at least one wlan switch and doesn't fall back to its
 * "rfkill subsystem absent" code path.
 *
 * No DT binding: the driver self-registers as a platform device at
 * module init. Built into the kernel so it's available before any
 * wifi-userspace daemons start.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/rfkill.h>
#include <linux/slab.h>

struct rfkill_noop {
	struct rfkill *rfkill;
};

static int rfkill_noop_set_block(void *data, bool blocked)
{
	/* Accept any state, do nothing. */
	return 0;
}

static const struct rfkill_ops rfkill_noop_ops = {
	.set_block = rfkill_noop_set_block,
};

static int rfkill_noop_probe(struct platform_device *pdev)
{
	struct rfkill_noop *r;
	int ret;

	r = devm_kzalloc(&pdev->dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;

	r->rfkill = rfkill_alloc("noop-wlan", &pdev->dev, RFKILL_TYPE_WLAN,
				 &rfkill_noop_ops, r);
	if (!r->rfkill)
		return -ENOMEM;

	/* Default unblocked: hw and sw both off (= not blocked). */
	rfkill_init_sw_state(r->rfkill, false);
	rfkill_set_hw_state(r->rfkill, false);

	ret = rfkill_register(r->rfkill);
	if (ret) {
		rfkill_destroy(r->rfkill);
		return ret;
	}

	platform_set_drvdata(pdev, r);
	dev_info(&pdev->dev, "no-op wlan rfkill switch registered\n");
	return 0;
}

static void rfkill_noop_remove(struct platform_device *pdev)
{
	struct rfkill_noop *r = platform_get_drvdata(pdev);

	rfkill_unregister(r->rfkill);
	rfkill_destroy(r->rfkill);
}

static struct platform_driver rfkill_noop_driver = {
	.probe	= rfkill_noop_probe,
	.remove_new = rfkill_noop_remove,
	.driver = {
		.name = "rfkill-noop",
	},
};

static struct platform_device *rfkill_noop_pdev;

static int __init rfkill_noop_init(void)
{
	int ret;

	ret = platform_driver_register(&rfkill_noop_driver);
	if (ret)
		return ret;

	rfkill_noop_pdev = platform_device_register_simple("rfkill-noop", -1,
							   NULL, 0);
	if (IS_ERR(rfkill_noop_pdev)) {
		platform_driver_unregister(&rfkill_noop_driver);
		return PTR_ERR(rfkill_noop_pdev);
	}
	return 0;
}

static void __exit rfkill_noop_exit(void)
{
	platform_device_unregister(rfkill_noop_pdev);
	platform_driver_unregister(&rfkill_noop_driver);
}

module_init(rfkill_noop_init);
module_exit(rfkill_noop_exit);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("No-op rfkill switch (wlan, always unblocked)");
MODULE_LICENSE("GPL");
