// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 PCOM-backed restart handler.
 *
 * The hardware reset on this SoC is owned by the ARM9 baseband. The
 * Apps processor asks the modem to assert RST_N via a PCOM call:
 *
 *   PCOM_RESET_CHIP      (cmd  3) -- standard reset, modem coordinates
 *                                    teardown (saves NV, etc.) then resets.
 *   PCOM_RESET_CHIP_IMM  (cmd 42) -- immediate reset, no coordination.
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
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/soc/qcom/pcom.h>
#include <linux/workqueue.h>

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
	struct notifier_block restart_nb;
	u32 reason;		/* updated by reboot notifier from cmd= */
	struct notifier_block reboot_nb;
	struct delayed_work heartbeat_work;
};

/*
 * Period between modem-aliveness pings. Downstream MSM7x30 documentation
 * isn't conclusive about a 15-minute apps-CPU inactivity timeout in AMSS
 * firmware (PCOM_SET_SW_WATCHDOG_STATE cmd=98 exists in the downstream
 * proc_comm.h enum but no Linux caller exercises it). Pinging the modem
 * with a lightweight PCOM call every ~5 minutes is cheap insurance: if a
 * modem-side timeout exists, this resets it; if not, the only cost is a
 * few RPC round-trips per hour. PCOM_GET_BATT_LEVEL was chosen because
 * it's read-only and already known to round-trip cleanly on Speedy.
 */
#define HEARTBEAT_PERIOD_MS (5 * 60 * 1000)

static int msm7x30_reboot_notify(struct notifier_block *nb,
				 unsigned long code, void *_cmd)
{
	struct msm7x30_restart *r =
		container_of(nb, struct msm7x30_restart, reboot_nb);
	const char *cmd = _cmd;

	if (code != SYS_RESTART)
		return NOTIFY_DONE;

	/*
	 * Default for an orderly reboot is REASON_NORMAL -- bare `reboot`
	 * (or a Debian init-script issuing reboot(2) for any reason) should
	 * boot back into Linux, NOT into fastboot. Fastboot is only for
	 * the explicit `reboot -f bootloader` / `reboot bootloader` path.
	 * Panics still default to BOOTLOADER because the panic path doesn't
	 * fire this notifier; see r->reason init at probe time below.
	 */
	if (cmd && cmd[0]) {
		if (!strcmp(cmd, "bootloader"))
			r->reason = REASON_BOOTLOADER;
		else if (!strcmp(cmd, "recovery"))
			r->reason = REASON_RECOVERY;
		else if (!strcmp(cmd, "eraseflash"))
			r->reason = REASON_ERASEFLASH;
		else if (!strcmp(cmd, "force-hard"))
			r->reason = REASON_FORCE_HARD;
		else if (!strcmp(cmd, "normal"))
			r->reason = REASON_NORMAL;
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
	unsigned int data1 = r->reason;
	unsigned int data2 = 0;
	int ret;

	dev_info(r->dev, "issuing PCOM cmd=%u reason=0x%08x\n",
		 pcom_cmd, r->reason);

	ret = qcom_pcom_call(pcom_cmd, &data1, &data2);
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

/*
 * Power-off handler. Issues PCOM_POWER_DOWN so the modem coordinates a
 * real power-down (saves NV, drops PMIC rails). Only a hold-power-key
 * boots back up after this -- distinct from the restart path which
 * always lands in fastboot. Returns NOTIFY_DONE; if the PCOM call
 * fails, the spin-forever below is no worse than the previous default
 * "halt" behaviour.
 */
static int msm7x30_power_off_handler(struct sys_off_data *data)
{
	struct msm7x30_restart *r = data->cb_data;
	unsigned int data1 = 0;
	unsigned int data2 = 0;
	int ret;

	dev_info(r->dev, "power-off: issuing PCOM_POWER_DOWN\n");
	ret = qcom_pcom_call(PCOM_POWER_DOWN, &data1, &data2);
	if (ret)
		dev_err(r->dev, "PCOM power-down call failed: %d\n", ret);

	mdelay(5000);
	for (;;)
		cpu_relax();

	return NOTIFY_DONE;
}

static void msm7x30_heartbeat_work(struct work_struct *work)
{
	struct msm7x30_restart *r =
		container_of(to_delayed_work(work), struct msm7x30_restart,
			     heartbeat_work);
	unsigned int data1 = 0;
	unsigned int data2 = 0;
	int ret;

	/*
	 * Read-only PCOM call. Return value (battery percentage) is
	 * discarded -- the point is the RPC round-trip itself, not the
	 * data. Failure just means the modem is busy; reschedule and
	 * try again next interval.
	 */
	ret = qcom_pcom_call(PCOM_GET_BATT_LEVEL, &data1, &data2);
	if (ret)
		dev_dbg(r->dev,
			"heartbeat ping failed: %d (will retry next interval)\n",
			ret);

	schedule_delayed_work(&r->heartbeat_work,
			      msecs_to_jiffies(HEARTBEAT_PERIOD_MS));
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
	/*
	 * Initial value applies to unattended resets where the reboot
	 * notifier hasn't fired -- panics from BUG(), sysrq-c, kernel-
	 * triggered emergency_restart, etc. Those land in fastboot so the
	 * user has an obvious recovery path. Orderly userspace reboots
	 * go through msm7x30_reboot_notify first, which overrides this
	 * to REASON_NORMAL unless an explicit "bootloader" / "recovery"
	 * cmd was passed (`reboot -f bootloader`).
	 */
	r->reason = REASON_BOOTLOADER;

	r->reboot_nb.notifier_call = msm7x30_reboot_notify;
	ret = devm_register_reboot_notifier(dev, &r->reboot_nb);
	if (ret)
		return ret;

	r->restart_nb.notifier_call = msm7x30_restart_handler;
	r->restart_nb.priority = 128;
	ret = register_restart_handler(&r->restart_nb);
	if (ret)
		return ret;

	/*
	 * Also intercept SYS_POWER_OFF. Without this, a kernel-driven
	 * power-off (systemd-shutdown's poweroff, sysrq-o, ...) leaves
	 * the SoC running until PMIC UVLO trips, which on Speedy looks
	 * like "the device just died silently". Route through
	 * PCOM_POWER_DOWN so the modem coordinates a real power-down
	 * (saves NV, drops rails). Only a hold-power-key wakes the SoC
	 * after that.
	 */
	ret = devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
					    SYS_OFF_PRIO_DEFAULT,
					    msm7x30_power_off_handler, r);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&r->heartbeat_work, msm7x30_heartbeat_work);
	schedule_delayed_work(&r->heartbeat_work,
			      msecs_to_jiffies(HEARTBEAT_PERIOD_MS));

	platform_set_drvdata(pdev, r);
	dev_info(dev,
		 "MSM7x30 PCOM restart handler ready (heartbeat every %d ms)\n",
		 HEARTBEAT_PERIOD_MS);
	return 0;
}

static void msm7x30_restart_remove(struct platform_device *pdev)
{
	struct msm7x30_restart *r = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&r->heartbeat_work);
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
