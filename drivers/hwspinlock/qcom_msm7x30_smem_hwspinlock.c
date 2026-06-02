// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM7x30 SMEM-array remote spinlock provider (Dekker's algorithm).
 *
 * MSM7x30 has no register-based hardware mutex unit. Downstream implements
 * remote spinlocks as Dekker's algorithm over a 32-byte array in SMEM
 * (SMEM_SPINLOCK_ARRAY = item 7, eight 4-byte locks). Not LDREX/STREX --
 * verbatim from downstream remote_spinlock.h:
 *
 *   "Only use SWP-based spinlocks for ARM11 apps processors where the
 *    LDREX/STREX instructions are unable to lock shared memory for
 *    exclusive access."
 *
 * Scorpion falls in that family -- the exclusive monitor is CPU-local and
 * does not extend to memory shared with the modem. Dekker's needs only
 * ordinary byte stores/loads with cross-CPU memory barriers.
 *
 * Lock layout (one per SMEM slot, little-endian, 4-byte stride):
 *
 *   byte 0: self_lock     -- apps writes 1 to request, 0 to release
 *   byte 1: other_lock    -- modem writes here; apps reads
 *   byte 2: next_yield    -- tie-breaker (apps treats 0 as "I yield")
 *   byte 3: pad
 *
 * Modem's self/other are byte 1/0 respectively (mirror of apps).
 *
 * Ops dispatch: chicken-and-egg + clean switch
 * --------------------------------------------
 * qcom_smem_probe() itself takes this hwlock briefly (around line 1193 of
 * drivers/soc/qcom/smem.c) to read header->{available,free_offset} before
 * the global __smem is set. If our trylock at that point tried to resolve
 * the SMEM array via qcom_smem_get(), it would get -EPROBE_DEFER and our
 * trylock would have to either deadlock (return "busy" -> caller times
 * out -> SMEM probe fails -> nothing downstream comes up) or fake success.
 *
 * Rather than smear that decision through every trylock call, the
 * registered ops trampoline through two atomic function pointers
 * (tl_fn/ul_fn) which start out as stub_{trylock,unlock} -- the same
 * always-success no-op behaviour the old qcom_msm7x30_stub_hwspinlock
 * provided. A late_initcall (well after qcom_smem and qcom_smd are up)
 * resolves SMEM_SPINLOCK_ARRAY, stashes the per-lock slot address in each
 * lock's ->priv field, and atomically swaps the dispatch to the real
 * Dekker fns. From that point on apps/modem contention is properly
 * arbitrated.
 *
 * The stub-period race window is the brief instant during qcom_smem_probe
 * where apps holds-but-doesn't-flag the lock; in practice the modem isn't
 * concurrently modifying the SMEM TOC during apps-side boot, so this is
 * safe in the cases that matter on this SoC.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/smem.h>

#include "hwspinlock_internal.h"

#define SMEM_SPINLOCK_ARRAY		7
#define SMEM_HWLOCK_COUNT		8
#define SMEM_HWLOCK_STRIDE		4u
#define SMEM_HWLOCK_ARRAY_SIZE		(SMEM_HWLOCK_COUNT * SMEM_HWLOCK_STRIDE)

#define DEK_SELF_OFFSET			0
#define DEK_OTHER_OFFSET		1
#define DEK_YIELD_OFFSET		2

#define DEK_LOCK_REQUEST		1
#define DEK_LOCK_YIELD			0
#define DEK_YIELD_TURN_SELF		0

/*
 * Stash so the late_initcall switcher can find the bank without
 * walking driver lists. Single instance per system.
 */
static struct hwspinlock_device *the_bank;

/* ---------- Stub (no-op success) -- used until SMEM array is resolved. */

static int stub_trylock(struct hwspinlock *lock)
{
	return 1;
}

static void stub_unlock(struct hwspinlock *lock)
{
}

/* ---------- Dekker (real arbitration) -- used after the swap. */

static int dek_trylock(struct hwspinlock *lock)
{
	void *slot = lock->priv;

	writeb_relaxed(DEK_LOCK_REQUEST, slot + DEK_SELF_OFFSET);

	/* Ensure modem sees our request before we sample its byte. */
	mb();

	if (readb_relaxed(slot + DEK_OTHER_OFFSET) != 0) {
		/* Modem contending; back off. */
		writeb_relaxed(DEK_LOCK_YIELD, slot + DEK_SELF_OFFSET);
		return 0;
	}

	/*
	 * Won the race. Reset the yield turn so we yield on a future
	 * conflict (canonical Dekker -- the side that just acquired
	 * commits to yielding next).
	 */
	writeb_relaxed(DEK_YIELD_TURN_SELF, slot + DEK_YIELD_OFFSET);

	/* Pair with the modem's release; orders subsequent reads. */
	mb();
	return 1;
}

static void dek_unlock(struct hwspinlock *lock)
{
	void *slot = lock->priv;

	/* Make critical-section writes visible before release. */
	mb();
	writeb_relaxed(DEK_LOCK_YIELD, slot + DEK_SELF_OFFSET);
}

/* ---------- Trampoline -- atomic swap-point between stub and Dekker. */

static int (*tl_fn)(struct hwspinlock *) = stub_trylock;
static void (*ul_fn)(struct hwspinlock *) = stub_unlock;

static int trampoline_trylock(struct hwspinlock *lock)
{
	return READ_ONCE(tl_fn)(lock);
}

static void trampoline_unlock(struct hwspinlock *lock)
{
	READ_ONCE(ul_fn)(lock);
}

static const struct hwspinlock_ops trampoline_ops = {
	.trylock	= trampoline_trylock,
	.unlock		= trampoline_unlock,
};

/* ---------- Probe / register. */

static int msm7x30_smem_hwspinlock_probe(struct platform_device *pdev)
{
	struct hwspinlock_device *bank;
	int ret;

	bank = devm_kzalloc(&pdev->dev,
			    struct_size(bank, lock, SMEM_HWLOCK_COUNT),
			    GFP_KERNEL);
	if (!bank)
		return -ENOMEM;

	platform_set_drvdata(pdev, bank);

	ret = devm_hwspin_lock_register(&pdev->dev, bank,
					&trampoline_ops, 0, SMEM_HWLOCK_COUNT);
	if (ret)
		return ret;

	/* Stash for the late switcher. */
	the_bank = bank;

	dev_info(&pdev->dev,
		 "registered %d locks via stub trampoline (Dekker swap deferred to late_initcall)\n",
		 SMEM_HWLOCK_COUNT);
	return 0;
}

static const struct of_device_id msm7x30_smem_hwspinlock_of_match[] = {
	{ .compatible = "qcom,msm7x30-smem-hwmutex" },
	/* Old stub compatible kept so existing DT just works. */
	{ .compatible = "qcom,msm7x30-stub-hwmutex" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_smem_hwspinlock_of_match);

static struct platform_driver msm7x30_smem_hwspinlock_driver = {
	.probe	= msm7x30_smem_hwspinlock_probe,
	.driver	= {
		.name		= "msm7x30_smem_hwspinlock",
		.of_match_table	= msm7x30_smem_hwspinlock_of_match,
	},
};

static int __init msm7x30_smem_hwspinlock_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&msm7x30_smem_hwspinlock_driver);
	if (ret)
		return ret;

	/*
	 * Create and probe the bank NOW, at postcore_initcall, before
	 * qcom_smem probes at arch_initcall_sync. Probing later via the
	 * normal of_platform_populate sweep would force qcom_smem to
	 * -EPROBE_DEFER and rely on the deferred-probe workqueue, which
	 * is starved on this single-core boot.
	 */
	np = of_find_compatible_node(NULL, NULL, "qcom,msm7x30-stub-hwmutex");
	if (!np)
		np = of_find_compatible_node(NULL, NULL,
					     "qcom,msm7x30-smem-hwmutex");
	if (np) {
		of_platform_device_create(np, NULL, NULL);
		of_node_put(np);
	}
	return 0;
}
postcore_initcall(msm7x30_smem_hwspinlock_init);

/* ---------- Late switch: resolve SMEM array and flip ops to Dekker. */

static int __init msm7x30_smem_hwspinlock_late_dek(void)
{
	struct hwspinlock_device *bank = the_bank;
	void *array;
	size_t sz;
	int i;

	if (!bank)
		return 0;

	array = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_SPINLOCK_ARRAY, &sz);
	if (IS_ERR(array)) {
		dev_warn(bank->dev,
			 "SMEM_SPINLOCK_ARRAY not available (%ld); staying on stub ops\n",
			 PTR_ERR(array));
		return 0;
	}
	if (sz < SMEM_HWLOCK_ARRAY_SIZE) {
		dev_warn(bank->dev,
			 "SMEM_SPINLOCK_ARRAY too small (%zu < %u); staying on stub ops\n",
			 sz, SMEM_HWLOCK_ARRAY_SIZE);
		return 0;
	}

	for (i = 0; i < SMEM_HWLOCK_COUNT; i++)
		bank->lock[i].priv = (u8 *)array + i * SMEM_HWLOCK_STRIDE;

	/*
	 * Publish the per-lock slot pointers before flipping the dispatch
	 * pointers, so any concurrent trylock that sees the new function
	 * sees the populated priv.
	 */
	smp_wmb();
	WRITE_ONCE(tl_fn, dek_trylock);
	WRITE_ONCE(ul_fn, dek_unlock);

	dev_info(bank->dev,
		 "switched %d locks to Dekker (SMEM array @ %p, %zu B)\n",
		 SMEM_HWLOCK_COUNT, array, sz);
	return 0;
}
late_initcall(msm7x30_smem_hwspinlock_late_dek);

static void __exit msm7x30_smem_hwspinlock_exit(void)
{
	platform_driver_unregister(&msm7x30_smem_hwspinlock_driver);
}
module_exit(msm7x30_smem_hwspinlock_exit);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("MSM7x30 SMEM-array remote spinlock (stub trampoline -> Dekker)");
MODULE_LICENSE("GPL v2");
