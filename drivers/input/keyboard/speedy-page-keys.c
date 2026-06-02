// SPDX-License-Identifier: GPL-2.0
/*
 * speedy-page-keys: IRQ-only KEY_PAGEUP / KEY_PAGEDOWN emitter for the
 * HTC Speedy volume rocker, used as a console-paging input device while
 * the gpio-keys workqueue path is unreliable on this SoC (timer +
 * sched_clock work in phase 1 will eventually let us go back to the
 * normal gpio-keys gpios= route).
 *
 * The driver does not own any GPIO descriptor -- it takes the IRQ that
 * the parent pinctrl/gpiochip exposes for each line (via DT
 * "interrupts-extended") and emits one input_report_key() press + one
 * release pair inline in the ISR. That bypasses system_wq entirely and
 * survives a starved workqueue. The release is emitted synchronously
 * right after the press to keep the ISR self-contained -- treating
 * each falling edge as a one-shot tap is fine for console paging.
 *
 * Coexists with the regular gpio-keys node on the same GPIO -- pin is
 * referenced as gpio there, irq here. As long as gpio-keys is loaded
 * the gpio is held by it; this driver only takes the IRQ.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>

struct speedy_page_keys {
	struct input_dev	*input;
	unsigned int		nirqs;
	struct {
		int		irq;
		unsigned int	code;
		struct speedy_page_keys *parent;
	} keys[2];
};

static irqreturn_t speedy_page_keys_isr(int irq, void *data)
{
	struct {
		int irq;
		unsigned int code;
		struct speedy_page_keys *parent;
	} *k = data;
	struct input_dev *input = k->parent->input;

	/*
	 * Emit a plain PageUp / PageDown press + release. fbcon's softback
	 * scrollback was removed upstream in 5.10, so Shift+PgUp would just
	 * fall through to a no-op con_scrolldelta callback. Plain PgUp goes
	 * to the foreground tty as the standard escape sequence, which a
	 * userspace pager (e.g. `dmesg | less` running on tty0/tty1) reads
	 * and translates to its own page-up / page-down action.
	 */
	input_report_key(input, k->code, 1);
	input_sync(input);
	input_report_key(input, k->code, 0);
	input_sync(input);
	return IRQ_HANDLED;
}

static int speedy_page_keys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct speedy_page_keys *kp;
	struct fwnode_handle *child;
	int ret;
	unsigned int i = 0;

	kp = devm_kzalloc(dev, sizeof(*kp), GFP_KERNEL);
	if (!kp)
		return -ENOMEM;

	kp->input = devm_input_allocate_device(dev);
	if (!kp->input)
		return -ENOMEM;

	kp->input->name		= "speedy-page-keys";
	kp->input->phys		= "speedy-page-keys/input0";
	kp->input->id.bustype	= BUS_HOST;

	device_for_each_child_node(dev, child) {
		u32 code;
		int irq;

		if (i >= ARRAY_SIZE(kp->keys)) {
			dev_warn(dev, "too many keys; ignoring rest\n");
			break;
		}

		ret = fwnode_property_read_u32(child, "linux,code", &code);
		if (ret) {
			dev_err(dev, "child missing linux,code\n");
			fwnode_handle_put(child);
			return ret;
		}

		irq = fwnode_irq_get(child, 0);
		if (irq < 0) {
			dev_err(dev, "child missing interrupt\n");
			fwnode_handle_put(child);
			return irq;
		}

		kp->keys[i].irq = irq;
		kp->keys[i].code = code;
		kp->keys[i].parent = kp;
		input_set_capability(kp->input, EV_KEY, code);
		i++;
	}

	kp->nirqs = i;
	if (!kp->nirqs) {
		dev_err(dev, "no key children\n");
		return -ENODEV;
	}

	ret = input_register_device(kp->input);
	if (ret) {
		dev_err(dev, "input_register_device failed: %d\n", ret);
		return ret;
	}

	for (i = 0; i < kp->nirqs; i++) {
		ret = devm_request_irq(dev, kp->keys[i].irq,
				       speedy_page_keys_isr,
				       IRQF_TRIGGER_FALLING,
				       "speedy-page-keys",
				       &kp->keys[i]);
		if (ret) {
			dev_err(dev,
				"request_irq(%d) for code=%u failed: %d\n",
				kp->keys[i].irq, kp->keys[i].code, ret);
			return ret;
		}
		dev_info(dev, "key code=%u on irq=%d ready\n",
			 kp->keys[i].code, kp->keys[i].irq);
	}

	platform_set_drvdata(pdev, kp);
	return 0;
}

static const struct of_device_id speedy_page_keys_match[] = {
	{ .compatible = "htc,speedy-page-keys" },
	{ }
};
MODULE_DEVICE_TABLE(of, speedy_page_keys_match);

static struct platform_driver speedy_page_keys_driver = {
	.probe	= speedy_page_keys_probe,
	.driver	= {
		.name		= "speedy-page-keys",
		.of_match_table	= speedy_page_keys_match,
	},
};
module_platform_driver(speedy_page_keys_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("HTC Speedy vol-rocker -> PageUp/PageDown for console paging");
MODULE_LICENSE("GPL");
