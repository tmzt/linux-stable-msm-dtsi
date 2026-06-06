// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 proc_comm (PCOM) driver.
 *
 * PCOM is the lowest-level shared-memory mailbox between the apps CPU
 * and the modem ARM9 on MSM7x30. The modem owns most clock-control
 * and PMIC voltage regulators -- the apps CPU can't enable them by
 * direct register writes because the modem-side arbiter silently
 * drops the writes (confirmed at MSM7x30 SDC2: every attempt to set
 * SDC2_NS BIT(9) reads back as 0; SH2_OWN_ROW1 ownership claims are
 * dropped too). To enable a modem-owned resource the apps must ask
 * the modem via PCOM.
 *
 * Protocol (per downstream arch/arm/mach-msm/proc_comm.c):
 *
 *   1. Wait for MDM_STATUS == PCOM_READY -- the modem is idle and
 *      willing to accept a new command.
 *   2. Write cmd / data1 / data2 to APP_COMMAND / APP_DATA1 / APP_DATA2.
 *   3. Trigger the A2M interrupt that wakes the modem PCOM handler:
 *      writel(BIT(6), gcc_ipc + 0x08).
 *   4. Poll APP_COMMAND until the modem flips it to PCOM_CMD_DONE
 *      (which is APP_COMMAND-side; MDM_COMMAND remains the modem's
 *      working register).
 *   5. APP_STATUS reflects success or PCOM_CMD_FAIL.
 *   6. data1 / data2 may be updated in-place with a return value.
 *   7. Write PCOM_CMD_IDLE back into APP_COMMAND to release.
 *
 * SMEM layout: PCOM lives at offset 0 of the qcom,smem region (the
 * SMEM table proper starts after these 32 bytes). On Speedy the SMEM
 * region is at physical 0x00400000.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/qcom/pcom.h>

/*
 * Faithful port of downstream arch/arm/mach-msm/proc_comm.c, matching
 * the inline-PCOM port in msm7x30-sdcc that we know works on hardware:
 * tight udelay(1) busy poll, 15-second per-attempt timeout, 8 outer
 * retries (downstream's for(;;) bounded for kernel safety).
 *
 * Locking is a mutex, not spin_lock_irqsave: a single round-trip can
 * take milliseconds (vs microseconds downstream) and disabling IRQs
 * for that long wedges USB / network. The mutex still serializes
 * callers, and the udelay busy-wait inside still runs with IRQs
 * enabled so timer / USB IRQ handlers fire.
 */
#define PCOM_WAIT_BUDGET_US	15000000U
#define PCOM_MAX_ATTEMPTS	8

struct qcom_pcom {
	struct device		*dev;
	void __iomem		*base;
	struct regmap		*ipc_regmap;
	u32			ipc_offset;
	u32			ipc_bit;
	struct mutex		lock;	/* serialize concurrent callers */
};

/* Single global -- PCOM is a singleton on this SoC, and exporting a
 * file-scope function pointer is cleaner than threading a struct through
 * every caller. */
static struct qcom_pcom *the_pcom;

/*
 * Tight udelay(1) busy poll. No yield: empirically a sleeping poll
 * (usleep_range) makes calls go missed -- either modem responses are
 * too brief to catch at 50-100 us granularity, or scheduling jitter
 * creates windows the modem can't reach us in. Mirrors the inline
 * port in msm7x30-sdcc and downstream proc_comm_wait_for exactly.
 */
static int pcom_wait_for(void __iomem *addr, u32 value)
{
	unsigned int timeout = PCOM_WAIT_BUDGET_US;

	for (;;) {
		if (readl(addr) == value)
			return 0;
		udelay(1);
		if (timeout-- == 0)
			return -ETIMEDOUT;
	}
}

int qcom_pcom_call(unsigned int cmd, unsigned int *d1, unsigned int *d2)
{
	struct qcom_pcom *p = the_pcom;
	int ret = -ETIMEDOUT;
	int attempts;

	if (!p)
		return -EPROBE_DEFER;

	mutex_lock(&p->lock);

	for (attempts = 0; attempts < PCOM_MAX_ATTEMPTS; attempts++) {
		if (pcom_wait_for(p->base + PCOM_MDM_STATUS, PCOM_READY))
			continue;

		writel(cmd,            p->base + PCOM_APP_COMMAND);
		writel(d1 ? *d1 : 0,   p->base + PCOM_APP_DATA1);
		writel(d2 ? *d2 : 0,   p->base + PCOM_APP_DATA2);

		regmap_write(p->ipc_regmap, p->ipc_offset, BIT(p->ipc_bit));

		if (pcom_wait_for(p->base + PCOM_APP_COMMAND, PCOM_CMD_DONE))
			continue;

		if (readl(p->base + PCOM_APP_STATUS) != PCOM_CMD_FAIL) {
			if (d1)
				*d1 = readl(p->base + PCOM_APP_DATA1);
			if (d2)
				*d2 = readl(p->base + PCOM_APP_DATA2);
			ret = 0;
		} else {
			ret = -EIO;
		}
		break;
	}

	writel(PCOM_CMD_IDLE, p->base + PCOM_APP_COMMAND);

	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(qcom_pcom_call);

static int qcom_pcom_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_pcom *p;
	struct device_node *np = dev->of_node;
	struct device_node *smem_np;
	struct device_node *ipc_np;
	struct resource res;
	int ret;

	if (the_pcom)
		return -EBUSY;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;

	p->dev = dev;
	mutex_init(&p->lock);

	smem_np = of_parse_phandle(np, "qcom,smem-region", 0);
	if (!smem_np)
		return dev_err_probe(dev, -EINVAL,
				     "missing qcom,smem-region\n");
	ret = of_address_to_resource(smem_np, 0, &res);
	of_node_put(smem_np);
	if (ret)
		return dev_err_probe(dev, ret,
				     "smem-region address resolve failed\n");

	/*
	 * PROC_COMM lives at offset 0 of the SMEM region; we only need
	 * 32 bytes for the APP_xxx and MDM_xxx fields.
	 *
	 * CRITICAL: uncached (devm_ioremap, not devm_memremap WB). The
	 * modem ARM9 reads SMEM straight from physical DRAM without
	 * snooping the apps CPU L1 cache; with a write-back mapping the
	 * APP_COMMAND / APP_DATA writes sit in cache and never reach
	 * physical RAM. Modem sees stale data, never dispatches our
	 * command, we hit the 15s timeout. Matches downstream's
	 * MT_DEVICE mapping for SHARED_RAM and the inline-PCOM port in
	 * msm7x30-sdcc.
	 */
	p->base = devm_ioremap(dev, res.start, PCOM_REGION_SZ);
	if (!p->base)
		return dev_err_probe(dev, -ENOMEM,
				     "ioremap PROC_COMM @ 0x%llx failed\n",
				     (u64)res.start);

	/* qcom,ipc = <&syscon offset bit>; phandle parsed via
	 * syscon_node_to_regmap, offset/bit read by index. Pattern
	 * mirrors drivers/soc/qcom/smsm.c smsm_parse_ipc(). */
	ipc_np = of_parse_phandle(np, "qcom,ipc", 0);
	if (!ipc_np)
		return dev_err_probe(dev, -EINVAL,
				     "missing qcom,ipc\n");
	p->ipc_regmap = syscon_node_to_regmap(ipc_np);
	of_node_put(ipc_np);
	if (IS_ERR(p->ipc_regmap))
		return dev_err_probe(dev, PTR_ERR(p->ipc_regmap),
				     "qcom,ipc syscon\n");

	ret = of_property_read_u32_index(np, "qcom,ipc", 1, &p->ipc_offset);
	if (ret)
		return dev_err_probe(dev, ret, "qcom,ipc offset cell\n");
	ret = of_property_read_u32_index(np, "qcom,ipc", 2, &p->ipc_bit);
	if (ret)
		return dev_err_probe(dev, ret, "qcom,ipc bit cell\n");

	dev_info(dev,
		 "ready: smem@0x%llx ipc=<offset=0x%x bit=%u>, MDM_STATUS=0x%x\n",
		 (u64)res.start, p->ipc_offset, p->ipc_bit,
		 readl(p->base + PCOM_MDM_STATUS));

	the_pcom = p;
	platform_set_drvdata(pdev, p);
	return 0;
}

static void qcom_pcom_remove(struct platform_device *pdev)
{
	if (the_pcom == platform_get_drvdata(pdev))
		the_pcom = NULL;
}

static const struct of_device_id qcom_pcom_of_match[] = {
	{ .compatible = "qcom,pcom-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_pcom_of_match);

static struct platform_driver qcom_pcom_driver = {
	.probe	= qcom_pcom_probe,
	.remove	= qcom_pcom_remove,
	.driver	= {
		.name		= "qcom-pcom-msm7x30",
		.of_match_table	= qcom_pcom_of_match,
	},
};
module_platform_driver(qcom_pcom_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 proc_comm (PCOM) driver");
MODULE_LICENSE("GPL");
