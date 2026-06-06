// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 PCOM-backed restart handler.
 *
 * The hardware reset on this SoC is owned by the ARM9 baseband. The
 * Apps processor asks the modem to assert RST_N via a PCOM call:
 *
 *   PCOM_RESET_CHIP      (cmd  17) -- standard reset, modem coordinates
 *                                     teardown (saves NV, etc.) then resets.
 *   PCOM_RESET_CHIP_IMM  (cmd  78) -- immediate reset, no coordination.
 *
 * Before issuing the call we write a 32-bit "restart reason" magic
 * number that HBOOT reads on the next boot. HBOOT branches based on
 * the value:
 *
 *   0x77665500  -- boot into fastboot (the "bootloader" reboot mode)
 *   0x77665501  -- normal reboot (default)
 *   0x77665502  -- boot into recovery
 *   0x776655AA  -- force-hard cold reset
 *   0x776655EF  -- erase-flash mode
 *
 * Userspace selects the reason via `reboot -f <mode>` or the
 * sys_reboot(LINUX_REBOOT_CMD_RESTART2, cmd) syscall.  Standard
 * Android-style strings: "bootloader", "recovery", etc.
 *
 * The PCOM call mechanism itself (busy-wait on SMEM PROC_COMM record +
 * GCC doorbell) mirrors the implementation already inlined into
 * msm7x30-sdcc and the MSM7x30 hwspinlock / regulator drivers; it is
 * duplicated here rather than refactored to a shared header until
 * there's a third or fourth consumer that justifies the central
 * include.
 */

#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/delay.h>

/* PCOM SMEM record layout (offset from base). */
#define PCOM_APP_COMMAND	0x00
#define PCOM_APP_STATUS		0x04
#define PCOM_APP_DATA1		0x08
#define PCOM_APP_DATA2		0x0C
#define PCOM_MDM_COMMAND	0x10
#define PCOM_MDM_STATUS		0x14
#define PCOM_MDM_DATA1		0x18
#define PCOM_MDM_DATA2		0x1C

#define PCOM_READY		1
#define PCOM_CMD_DONE		1
#define PCOM_CMD_FAIL		4

/*
 * Command IDs from downstream arch/arm/mach-msm/proc_comm.h enum,
 * counted from PCOM_CMD_IDLE = 0:
 *   PCOM_RESET_CHIP     -- position 3
 *   PCOM_RESET_CHIP_IMM -- position 42
 */
#define PCOM_RESET_CHIP		3
#define PCOM_RESET_CHIP_IMM	42

#define PCOM_DOORBELL_BIT	6
#define PCOM_TIMEOUT_US		15000000U

/* Restart-reason magic numbers; mirror downstream HTC msm_reboot_call. */
#define REASON_BOOTLOADER	0x77665500
#define REASON_NORMAL		0x77665501
#define REASON_RECOVERY		0x77665502
#define REASON_ERASEFLASH	0x776655EFU
#define REASON_FORCE_HARD	0x776655AAU
/*
 * 0x6f656d99 is a sentinel: when this reason is set, downstream's
 * msm_pm_restart uses PCOM_RESET_CHIP_IMM rather than PCOM_RESET_CHIP.
 * We don't honour the imm flow from userspace, but we keep the
 * constant so the comparison in restart() stays self-documenting.
 */
#define REASON_OEM_IMM		0x6f656d99

struct msm7x30_restart {
	struct device *dev;
	void __iomem *smem;	/* PROC_COMM record at SMEM 0x00400000 */
	void __iomem *gcc;	/* GCC doorbell window (A2M_INT at +0x8) */
	struct notifier_block restart_nb;
	u32 reason;		/* updated by reboot notifier from cmd= */
	struct notifier_block reboot_nb;
};

static int pcom_wait_for(void __iomem *reg, u32 want)
{
	unsigned int n = PCOM_TIMEOUT_US;

	while (readl(reg) != want) {
		if (n-- == 0)
			return -ETIMEDOUT;
		udelay(1);
	}
	return 0;
}

static int pcom_call(struct msm7x30_restart *r, u32 cmd, u32 data1, u32 data2)
{
	int ret;

	ret = pcom_wait_for(r->smem + PCOM_MDM_STATUS, PCOM_READY);
	if (ret)
		return ret;

	writel(cmd,   r->smem + PCOM_APP_COMMAND);
	writel(data1, r->smem + PCOM_APP_DATA1);
	writel(data2, r->smem + PCOM_APP_DATA2);

	writel(1U << PCOM_DOORBELL_BIT, r->gcc + 0x8);

	ret = pcom_wait_for(r->smem + PCOM_APP_COMMAND, PCOM_CMD_DONE);
	if (ret)
		return ret;

	if (readl(r->smem + PCOM_APP_STATUS) != PCOM_CMD_DONE)
		return -EIO;

	return 0;
}

static int msm7x30_reboot_notify(struct notifier_block *nb,
				 unsigned long code, void *_cmd)
{
	struct msm7x30_restart *r =
		container_of(nb, struct msm7x30_restart, reboot_nb);
	const char *cmd = _cmd;

	if (code != SYS_RESTART)
		return NOTIFY_DONE;

	if (cmd && cmd[0]) {
		if (!strcmp(cmd, "bootloader"))
			r->reason = REASON_BOOTLOADER;
		else if (!strcmp(cmd, "recovery"))
			r->reason = REASON_RECOVERY;
		else if (!strcmp(cmd, "eraseflash"))
			r->reason = REASON_ERASEFLASH;
		else if (!strcmp(cmd, "force-hard"))
			r->reason = REASON_FORCE_HARD;
		else
			r->reason = REASON_NORMAL;
	} else {
		r->reason = REASON_NORMAL;
	}

	dev_info(r->dev, "reboot reason: cmd=%s reason=0x%08x\n",
		 cmd ? cmd : "(none)", r->reason);
	return NOTIFY_DONE;
}

static int msm7x30_restart_handler(struct notifier_block *nb,
				   unsigned long mode, void *cmd)
{
	struct msm7x30_restart *r =
		container_of(nb, struct msm7x30_restart, restart_nb);
	u32 pcom_cmd = (r->reason == REASON_OEM_IMM) ?
		PCOM_RESET_CHIP_IMM : PCOM_RESET_CHIP;
	int ret;

	dev_info(r->dev, "issuing PCOM cmd=%u reason=0x%08x\n",
		 pcom_cmd, r->reason);

	ret = pcom_call(r, pcom_cmd, r->reason, 0);
	if (ret)
		dev_err(r->dev, "PCOM reset call failed: %d\n", ret);

	/*
	 * The modem-side reset may take a moment to assert RST_N. If we
	 * return now the kernel falls through to its emergency_restart
	 * path which may try a watchdog or just spin. Either way, spin
	 * here so the printk above is the last thing in the log.
	 */
	mdelay(5000);
	for (;;)
		cpu_relax();

	return NOTIFY_DONE;
}

static int msm7x30_restart_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm7x30_restart *r;
	int ret;

	r = devm_kzalloc(dev, sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	r->dev = dev;
	r->reason = REASON_NORMAL;

	/*
	 * Direct ioremap, not DT reg + devm_ioremap_resource(), because:
	 *   - SMEM at 0x00400000 is the 1 MiB reserved-memory window
	 *     owned by qcom_smem. A child reg would conflict with the
	 *     reserved-memory carve-out.
	 *   - GCC at 0xC0182000 is a single-MMIO doorbell window we
	 *     poke just to ring A2M; no other driver wants it.
	 * Matches the inline-PCOM pattern already used by msm7x30-sdcc
	 * and the MSM7x30 hwspinlock/regulator drivers.
	 */
	r->smem = devm_ioremap(dev, 0x00400000U, 0x20);
	r->gcc  = devm_ioremap(dev, 0xC0182000U, 0x10);
	if (!r->smem || !r->gcc)
		return -ENOMEM;

	r->reboot_nb.notifier_call = msm7x30_reboot_notify;
	ret = devm_register_reboot_notifier(dev, &r->reboot_nb);
	if (ret)
		return ret;

	r->restart_nb.notifier_call = msm7x30_restart_handler;
	r->restart_nb.priority = 128;
	ret = register_restart_handler(&r->restart_nb);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, r);
	dev_info(dev, "MSM7x30 PCOM restart handler ready\n");
	return 0;
}

static void msm7x30_restart_remove(struct platform_device *pdev)
{
	struct msm7x30_restart *r = platform_get_drvdata(pdev);

	unregister_restart_handler(&r->restart_nb);
}

static const struct of_device_id msm7x30_restart_of_match[] = {
	{ .compatible = "qcom,msm7x30-restart" },
	{}
};
MODULE_DEVICE_TABLE(of, msm7x30_restart_of_match);

static struct platform_driver msm7x30_restart_driver = {
	.probe	= msm7x30_restart_probe,
	.remove_new = msm7x30_restart_remove,
	.driver = {
		.name = "msm7x30-restart",
		.of_match_table = msm7x30_restart_of_match,
	},
};
module_platform_driver(msm7x30_restart_driver);

MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM restart / fastboot reboot handler");
MODULE_LICENSE("GPL");
