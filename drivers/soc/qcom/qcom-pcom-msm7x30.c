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

/* PROC_COMM register offsets within the SMEM PCOM slot. */
#define APP_COMMAND	0x00
#define APP_STATUS	0x04
#define APP_DATA1	0x08
#define APP_DATA2	0x0c
#define MDM_COMMAND	0x10
#define MDM_STATUS	0x14
#define MDM_DATA1	0x18
#define MDM_DATA2	0x1c
#define PCOM_REGION_SZ	0x20

/* Sentinel values for APP_COMMAND / MDM_STATUS. */
#define PCOM_CMD_IDLE	0
#define PCOM_CMD_DONE	1
#define PCOM_READY	1
#define PCOM_CMD_FAIL	4

/* Round-trip timeout per call. Downstream uses 15s; we keep it tight
 * since a modem that doesn't reply quickly is wedged. 500 ms is enough
 * for any in-flight clock or vreg op even with PMIC SSBI latency. */
#define PCOM_TIMEOUT_MS	500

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

static int pcom_wait_for(struct qcom_pcom *p, unsigned int off, u32 val)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(PCOM_TIMEOUT_MS);

	while (readl_relaxed(p->base + off) != val) {
		if (time_after(jiffies, deadline)) {
			dev_warn(p->dev,
				 "timeout waiting for [0x%02x] == 0x%x (was 0x%x)\n",
				 off, val, readl_relaxed(p->base + off));
			return -ETIMEDOUT;
		}
		/* Sleep ~50us between polls. PCOM round-trip latency is on
		 * the order of a few ms (modem has to RPC into the PMIC for
		 * vreg ops, internal AXI for clock ops) so polling much
		 * faster just burns CPU under the mutex. */
		usleep_range(50, 100);
	}
	return 0;
}

int qcom_pcom_call(unsigned int cmd, unsigned int *d1, unsigned int *d2)
{
	struct qcom_pcom *p = the_pcom;
	u32 status;
	int ret;

	might_sleep();
	if (!p)
		return -EPROBE_DEFER;

	mutex_lock(&p->lock);

	dev_info(p->dev,
		 "call cmd=%u d1=0x%x d2=0x%x (pre: MDM_STATUS=0x%x APP_COMMAND=0x%x APP_STATUS=0x%x)\n",
		 cmd, d1 ? *d1 : 0, d2 ? *d2 : 0,
		 readl_relaxed(p->base + MDM_STATUS),
		 readl_relaxed(p->base + APP_COMMAND),
		 readl_relaxed(p->base + APP_STATUS));

	ret = pcom_wait_for(p, MDM_STATUS, PCOM_READY);
	if (ret) {
		dev_warn(p->dev, "cmd %u: MDM_STATUS not READY -> %d\n",
			 cmd, ret);
		goto out_unlock;
	}

	writel_relaxed(cmd,           p->base + APP_COMMAND);
	writel_relaxed(d1 ? *d1 : 0,  p->base + APP_DATA1);
	writel_relaxed(d2 ? *d2 : 0,  p->base + APP_DATA2);
	/* Order the SMEM writes before the doorbell kick. */
	wmb();

	regmap_write(p->ipc_regmap, p->ipc_offset, BIT(p->ipc_bit));

	ret = pcom_wait_for(p, APP_COMMAND, PCOM_CMD_DONE);
	if (ret) {
		dev_warn(p->dev,
			 "cmd %u: no DONE response (APP_COMMAND=0x%x APP_STATUS=0x%x MDM_STATUS=0x%x) -> %d\n",
			 cmd,
			 readl_relaxed(p->base + APP_COMMAND),
			 readl_relaxed(p->base + APP_STATUS),
			 readl_relaxed(p->base + MDM_STATUS),
			 ret);
		goto out_release;
	}

	status = readl_relaxed(p->base + APP_STATUS);
	if (status == PCOM_CMD_FAIL) {
		dev_warn(p->dev, "cmd %u failed (APP_STATUS=PCOM_CMD_FAIL)\n",
			 cmd);
		ret = -EIO;
	} else {
		if (d1)
			*d1 = readl_relaxed(p->base + APP_DATA1);
		if (d2)
			*d2 = readl_relaxed(p->base + APP_DATA2);
		ret = 0;
		dev_info(p->dev, "cmd %u -> OK (STATUS=0x%x)\n", cmd, status);
	}

out_release:
	writel_relaxed(PCOM_CMD_IDLE, p->base + APP_COMMAND);
out_unlock:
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

	/* PROC_COMM lives at offset 0 of the SMEM region; we only need
	 * 32 bytes for the APP_xxx and MDM_xxx fields. */
	p->base = devm_memremap(dev, res.start, PCOM_REGION_SZ, MEMREMAP_WB);
	if (!p->base)
		return dev_err_probe(dev, -ENOMEM,
				     "memremap PROC_COMM @ 0x%llx failed\n",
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
		 readl_relaxed(p->base + MDM_STATUS));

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
