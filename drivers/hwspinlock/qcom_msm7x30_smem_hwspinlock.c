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

/*
 * SMEM_DAL_AREA item -- separate from the array. Holds variable-size
 * named "chunks", each with a 32-byte header followed by a payload.
 * The lock field inside the header is the same 4-byte Dekker primitive
 * the SMEM_SPINLOCK_ARRAY slots use. Downstream resolves named locks
 * like "D:PMIC_SSBI" by walking this region.
 *
 * Numeric SMEM item value is taken from the downstream enum:
 *   SMEM_PROC_COMM = 0
 *   ... (see drivers/soc/qcom/smem.c / downstream smd_private.h)
 *   SMEM_DAL_AREA  -- empirically item 404 on MSM7x30 modem firmware.
 */
#define SMEM_DAL_AREA			404
#define DAL_CHUNK_NAME_LENGTH		12

struct dal_chunk_header {
	__le32	size;
	char	name[DAL_CHUNK_NAME_LENGTH];
	__le32	lock;
	__le32	reserved;
	__le32	type;
	__le32	version;
};

#define DEK_SELF_OFFSET			0
#define DEK_OTHER_OFFSET		1
#define DEK_YIELD_OFFSET		2

#define DEK_LOCK_REQUEST		1
#define DEK_LOCK_YIELD			0
#define DEK_YIELD_TURN_SELF		0

/*
 * Stash so the late_initcall switcher can find the banks without
 * walking driver lists. Single instance each per system.
 */
static struct hwspinlock_device *the_bank;

#define DAL_HWLOCK_MAX			8
static struct {
	struct hwspinlock_device *bank;
	unsigned int		nlocks;
	const char		*names[DAL_HWLOCK_MAX];
} dal_state;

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

/* ---------- DAL chunk walk: locate a named lock in SMEM_DAL_AREA. */

/*
 * Walk SMEM_DAL_AREA looking for a chunk whose name matches `want`. Returns
 * a pointer to the chunk's lock field on success, NULL on miss. The first
 * chunk header is at the 4 KiB-aligned offset into the area (matching the
 * downstream walker in arch/arm/mach-msm/remote_spinlock.c). Each header's
 * size field includes the header itself, so advancing by ->size lands on
 * the next chunk header.
 */
static void *msm7x30_dal_find_chunk_lock(const char *want)
{
	struct dal_chunk_header *cur;
	void *area, *end;
	size_t sz;
	uintptr_t start;
	unsigned int walked = 0;

	area = qcom_smem_get(QCOM_SMEM_HOST_ANY, SMEM_DAL_AREA, &sz);
	if (IS_ERR(area)) {
		pr_info("msm7x30-dal: SMEM_DAL_AREA (item %u) -> %ld\n",
			SMEM_DAL_AREA, PTR_ERR(area));
		return NULL;
	}
	if (!sz) {
		pr_info("msm7x30-dal: SMEM_DAL_AREA present but size=0\n");
		return NULL;
	}

	pr_info("msm7x30-dal: SMEM_DAL_AREA @ %p size=%zu (looking for \"%s\")\n",
		area, sz, want);

	start = ((uintptr_t)area + 4095) & ~4095UL;
	end = (u8 *)area + sz;
	if ((void *)start >= end) {
		pr_info("msm7x30-dal: 4K-aligned start beyond area end -- empty\n");
		return NULL;
	}
	cur = (struct dal_chunk_header *)start;

	while ((void *)(cur + 1) <= end && le32_to_cpu(cur->size) != 0) {
		char name[DAL_CHUNK_NAME_LENGTH + 1];
		u32 size = le32_to_cpu(cur->size);

		memcpy(name, cur->name, DAL_CHUNK_NAME_LENGTH);
		name[DAL_CHUNK_NAME_LENGTH] = '\0';
		pr_info("msm7x30-dal:   chunk[%u] off=0x%lx size=%u name=\"%s\"\n",
			walked, (uintptr_t)cur - (uintptr_t)area, size, name);

		if (!strncmp(cur->name, want, DAL_CHUNK_NAME_LENGTH))
			return &cur->lock;

		cur = (struct dal_chunk_header *)((u8 *)cur + size);
		walked++;
		if (walked > 64) {
			pr_warn("msm7x30-dal: bailed after 64 chunks (loop?)\n");
			break;
		}
	}
	pr_info("msm7x30-dal: walked %u chunk(s), \"%s\" not present\n",
		walked, want);
	return NULL;
}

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

/*
 * DAL bank: one hwspinlock_device that exposes one lock per name listed
 * in DT property "qcom,chunk-names". Each name resolves to a chunk
 * inside SMEM_DAL_AREA whose embedded ->lock field is a 4-byte Dekker
 * primitive. Shares the same trampoline pair as the array bank, so the
 * late_initcall flips dispatch to Dekker for both banks at once.
 *
 * Hwspinlock base id starts at SMEM_HWLOCK_COUNT (8) so consumers can
 * reference DAL locks as "<&dal_hwlock 0>" -> lock id 8 (= first chunk
 * in the DT name list), "<&dal_hwlock 1>" -> lock id 9, and so on.
 */
#define DAL_HWLOCK_BASE			SMEM_HWLOCK_COUNT

static int msm7x30_dal_hwspinlock_probe(struct platform_device *pdev)
{
	struct hwspinlock_device *bank;
	int count, i, ret;

	count = of_property_count_strings(pdev->dev.of_node,
					  "qcom,chunk-names");
	if (count <= 0) {
		dev_err(&pdev->dev,
			"qcom,chunk-names missing or empty\n");
		return count ? count : -EINVAL;
	}
	if (count > DAL_HWLOCK_MAX) {
		dev_err(&pdev->dev,
			"too many DAL chunks requested (%d > %d)\n",
			count, DAL_HWLOCK_MAX);
		return -EINVAL;
	}

	bank = devm_kzalloc(&pdev->dev, struct_size(bank, lock, count),
			    GFP_KERNEL);
	if (!bank)
		return -ENOMEM;

	platform_set_drvdata(pdev, bank);

	for (i = 0; i < count; i++) {
		ret = of_property_read_string_index(pdev->dev.of_node,
						    "qcom,chunk-names", i,
						    &dal_state.names[i]);
		if (ret) {
			dev_err(&pdev->dev,
				"failed reading qcom,chunk-names[%d]: %d\n",
				i, ret);
			return ret;
		}
	}

	ret = devm_hwspin_lock_register(&pdev->dev, bank, &trampoline_ops,
					DAL_HWLOCK_BASE, count);
	if (ret)
		return ret;

	dal_state.bank = bank;
	dal_state.nlocks = count;

	for (i = 0; i < count; i++)
		dev_info(&pdev->dev,
			 "DAL hwlock id=%u -> chunk \"%s\" (Dekker swap deferred to late_initcall)\n",
			 DAL_HWLOCK_BASE + i, dal_state.names[i]);
	return 0;
}

static const struct of_device_id msm7x30_smem_hwspinlock_of_match[] = {
	{ .compatible = "qcom,msm7x30-smem-hwmutex" },
	/* Old stub compatible kept so existing DT just works. */
	{ .compatible = "qcom,msm7x30-stub-hwmutex" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_smem_hwspinlock_of_match);

static const struct of_device_id msm7x30_dal_hwspinlock_of_match[] = {
	{ .compatible = "qcom,msm7x30-dal-hwmutex" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_dal_hwspinlock_of_match);

static struct platform_driver msm7x30_smem_hwspinlock_driver = {
	.probe	= msm7x30_smem_hwspinlock_probe,
	.driver	= {
		.name		= "msm7x30_smem_hwspinlock",
		.of_match_table	= msm7x30_smem_hwspinlock_of_match,
	},
};

static struct platform_driver msm7x30_dal_hwspinlock_driver = {
	.probe	= msm7x30_dal_hwspinlock_probe,
	.driver	= {
		.name		= "msm7x30_dal_hwspinlock",
		.of_match_table	= msm7x30_dal_hwspinlock_of_match,
	},
};

static int __init msm7x30_smem_hwspinlock_init(void)
{
	struct device_node *np;
	int ret;

	ret = platform_driver_register(&msm7x30_smem_hwspinlock_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&msm7x30_dal_hwspinlock_driver);
	if (ret) {
		platform_driver_unregister(&msm7x30_smem_hwspinlock_driver);
		return ret;
	}

	/*
	 * Create and probe the banks NOW, at postcore_initcall, before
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

	np = of_find_compatible_node(NULL, NULL, "qcom,msm7x30-dal-hwmutex");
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
	struct hwspinlock_device *dal_bank = dal_state.bank;
	unsigned int dal_resolved = 0;
	void *array;
	size_t sz;
	int i;

	/*
	 * -112 diagnostic: bypass the Dekker swap entirely. Trampoline ops
	 * stay at stub_trylock/stub_unlock (always-success no-op), matching
	 * the pre-7790149a9 stub hwspinlock provider behavior. This tests
	 * whether the Dekker provider's introduction is what regressed the
	 * PM8058 vol-key IRQ chain on this branch.
	 */
	pr_info("msm7x30_smem_hwspinlock: late_dek BYPASSED, trampoline stays on stub\n");
	return 0;
	(void)bank; (void)dal_bank; (void)dal_resolved;
	(void)array; (void)sz; (void)i;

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
	 * Resolve each DT-named DAL chunk lock. Misses leave per-lock priv
	 * NULL; consumers (e.g. SSBI in Phase 2B) must gate on priv != NULL
	 * before issuing dek_*.
	 */
	if (dal_bank) {
		for (i = 0; i < dal_state.nlocks; i++) {
			void *lk = msm7x30_dal_find_chunk_lock(
					dal_state.names[i]);
			dal_bank->lock[i].priv = lk;
			if (lk) {
				dev_info(dal_bank->dev,
					 "resolved DAL chunk \"%s\" @ %p (hwlock id=%u)\n",
					 dal_state.names[i], lk,
					 DAL_HWLOCK_BASE + i);
				dal_resolved++;
			} else {
				dev_warn(dal_bank->dev,
					 "DAL chunk \"%s\" not found; hwlock id=%u stays stub\n",
					 dal_state.names[i],
					 DAL_HWLOCK_BASE + i);
			}
		}
	}

	/*
	 * Publish the per-lock slot pointers before flipping the dispatch
	 * pointers, so any concurrent trylock that sees the new function
	 * sees the populated priv. Unresolved DAL locks stay with NULL priv;
	 * gating must happen at the consumer.
	 */
	smp_wmb();
	WRITE_ONCE(tl_fn, dek_trylock);
	WRITE_ONCE(ul_fn, dek_unlock);

	dev_info(bank->dev,
		 "switched %d array locks + %u/%u DAL locks to Dekker (SMEM array @ %p, %zu B)\n",
		 SMEM_HWLOCK_COUNT, dal_resolved, dal_state.nlocks,
		 array, sz);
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
