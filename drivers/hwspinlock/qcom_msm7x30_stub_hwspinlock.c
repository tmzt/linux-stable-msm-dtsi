// SPDX-License-Identifier: GPL-2.0
/*
 * Bring-up stub hwspinlock provider for MSM7x30.
 *
 * qcom_smem requires a hwspinlock, but MSM7x30 has no register-based
 * hardware mutex -- the downstream kernel implements remote spinlocks as
 * ldrex/strex over an SMEM-resident lock array (SMEM_SPINLOCK_ARRAY). That
 * software scheme has no mainline hwspinlock driver yet.
 *
 * This stub registers a bank of no-op locks so qcom_smem can probe and the
 * SMEM/SMD bring-up can proceed. It provides NO actual cross-processor
 * mutual exclusion: it is only safe while the apps processor is not racing
 * the modem on SMEM allocation. Replace it with a real SMEM-array remote
 * spinlock provider before relying on concurrent SMEM access.
 */

#include <linux/hwspinlock.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "hwspinlock_internal.h"

#define STUB_NUM_LOCKS	8

static int stub_trylock(struct hwspinlock *lock)
{
	/* Always grant: no real remote arbitration (see file comment). */
	return 1;
}

static void stub_unlock(struct hwspinlock *lock)
{
}

static const struct hwspinlock_ops stub_ops = {
	.trylock	= stub_trylock,
	.unlock		= stub_unlock,
};

static int stub_hwspinlock_probe(struct platform_device *pdev)
{
	struct hwspinlock_device *bank;
	size_t array_size;

	array_size = STUB_NUM_LOCKS * sizeof(struct hwspinlock);
	bank = devm_kzalloc(&pdev->dev, sizeof(*bank) + array_size, GFP_KERNEL);
	if (!bank)
		return -ENOMEM;

	platform_set_drvdata(pdev, bank);

	dev_info(&pdev->dev,
		 "registering %d no-op remote spinlocks (bring-up stub)\n",
		 STUB_NUM_LOCKS);

	return devm_hwspin_lock_register(&pdev->dev, bank, &stub_ops,
					 0, STUB_NUM_LOCKS);
}

static const struct of_device_id stub_hwspinlock_of_match[] = {
	{ .compatible = "qcom,msm7x30-stub-hwmutex" },
	{ }
};
MODULE_DEVICE_TABLE(of, stub_hwspinlock_of_match);

static struct platform_driver stub_hwspinlock_driver = {
	.probe	= stub_hwspinlock_probe,
	.driver	= {
		.name		= "msm7x30_stub_hwspinlock",
		.of_match_table	= stub_hwspinlock_of_match,
	},
};

static int __init stub_hwspinlock_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&stub_hwspinlock_driver);
	if (ret)
		return ret;

	/*
	 * Create + probe the hwlock device NOW, at postcore_initcall, before
	 * qcom_smem probes at of_platform (arch_initcall_sync) and calls
	 * of_hwspin_lock_get_id(). If we waited for of_platform to probe this
	 * device, SMEM would query the hwlock first, get -EPROBE_DEFER, and
	 * never recover (the deferred-probe retry runs on a workqueue that is
	 * starved on this single-core boot). of_platform_device_create() marks
	 * the node OF_POPULATED so the later populate pass skips it.
	 */
	np = of_find_compatible_node(NULL, NULL, "qcom,msm7x30-stub-hwmutex");
	if (np) {
		of_platform_device_create(np, NULL, NULL);
		of_node_put(np);
	}

	return 0;
}
postcore_initcall(stub_hwspinlock_init);

static void __exit stub_hwspinlock_exit(void)
{
	platform_driver_unregister(&stub_hwspinlock_driver);
}
module_exit(stub_hwspinlock_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("MSM7x30 bring-up stub hwspinlock provider");
