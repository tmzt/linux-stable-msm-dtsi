// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 vibrator over qconcrpc.
 *
 * Drives the PMIC vibrator through the modem-side pm_lib ONC RPC
 * service (program 0x30000061). Procedure 21 (SET_VIB_ON_OFF) takes a
 * single big-endian u32 argument: 0 disables the motor, any non-zero
 * value enables it at that drive level (downstream uses 3000 for the
 * HTC Speedy vibrator).
 *
 * On probe the driver fires a short boot-beacon pattern -- three 80 ms
 * pulses with 80 ms gaps -- so we can confirm "kernel reached here" on
 * a board with no other diagnostic output (no UART, no display yet, no
 * USB serial). Subsequent pulses can be triggered from userspace via
 *   echo <ms> > /sys/bus/qconcrpc/devices/<dev>/driver_pulse
 *
 * Sourced from downstream HTC kernel:
 *   arch/arm/mach-msm/msm_vibrator.c          (set_pmic_vibrator())
 *   arch/arm/mach-msm/include/mach/msm_rpc_version.h
 *     PM_LIBVERS                       0xfb837d0b  (AMSS 6210/6220/6225)
 *     PM_LIBVERS                       0x10001     (AMSS 6355/1355)
 *     HTC_PROCEDURE_SET_VIB_ON_OFF     21
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/types.h>
#include <linux/qconcrpc.h>
#include <linux/sysfs.h>
#include <asm/byteorder.h>

#define PM_LIBPROG			0x30000061u

/*
 * SET_VIB_ON_OFF procedure number varies by AMSS / pm_lib version. The
 * (program, version) pair is what the modem advertises on the qconcrpc
 * bus and is exactly what we want to key on -- it embodies the AMSS
 * baseband enough to pick the right proc number without parsing
 * androidboot.baseband or reading SMSM diagnostics.
 *
 * Table sourced from arch/arm/mach-msm/include/mach/msm_rpc_version.h
 * in the downstream HTC msm7x30 kernel plus on-target observation:
 *   PM_LIBVERS = 0xfb837d0b  (AMSS 6210/6220/6225)  -> proc 21
 *   PM_LIBVERS = 0x00010001  (AMSS 6355/1355 older) -> proc 21
 *   PM_LIBVERS = 0x00030001  (AMSS 1.08.01.0111,
 *                             HTC Speedy modern)    -> proc 22  *confirmed*
 *
 * Unknown versions fall back to MSM7X30_VIB_PROC_DEFAULT (22, the newer
 * convention; modern AMSS variants are more likely than the old set on
 * any device still booting Linux today). The proc_override module param
 * is the escape hatch when neither matches.
 */
struct msm7x30_vib_variant {
	u32 program;
	u32 version;
	u8  proc;
};

static const struct msm7x30_vib_variant msm7x30_vib_variants[] = {
	{ 0x30000061, 0xfb837d0b, 21 },
	{ 0x30000061, 0x00010001, 21 },
	{ 0x30000061, 0x00030001, 22 },
	{ 0 }
};

#define MSM7X30_VIB_PROC_DEFAULT	22u

static int proc_override = -1;
module_param(proc_override, int, 0644);
MODULE_PARM_DESC(proc_override,
		 "Force SET_VIB_ON_OFF proc number (default -1 = pick from AMSS table)");

static u8 msm7x30_vib_pick_proc(u32 prog, u32 vers)
{
	const struct msm7x30_vib_variant *v;

	if (proc_override >= 0 && proc_override <= 255)
		return (u8)proc_override;
	for (v = msm7x30_vib_variants; v->program; v++) {
		if (v->program == prog && v->version == vers)
			return v->proc;
	}
	return MSM7X30_VIB_PROC_DEFAULT;
}

/* Drive-level used by downstream HTC Speedy for "full strength". */
#define MSM7X30_VIB_LEVEL_DEFAULT	3000u

/* Boot beacon pattern: N short pulses to confirm the modem-side RPC
 * path is alive and the driver has bound. Disabled by default because
 * on AMSS 1.08.x the OFF half of each pulse doesn't always stick when
 * the cadence is faster than the modem's vibrator state machine can
 * handle, and the motor ends up buzzing continuously. Opt in for a
 * specific bring-up debug session via the cmdline:
 *
 *   msm7x30_vibrator_rpc.beacon=3
 *
 * Or at runtime (effect is per-future-probe; the probe-time beacon
 * has already happened by the time you write this):
 *
 *   echo 3 > /sys/module/msm7x30_vibrator_rpc/parameters/beacon
 *
 * Pulse cadence at 150 ms / 150 ms with an explicit final OFF.
 */
static unsigned int beacon;
module_param(beacon, uint, 0644);
MODULE_PARM_DESC(beacon,
		 "Boot-beacon pulse count (default 0 = disabled). Opt in to a 150 ms-on / 150 ms-off motor pattern at probe time.");

#define MSM7X30_VIB_BEACON_ON_MS	150u
#define MSM7X30_VIB_BEACON_OFF_MS	150u
#define MSM7X30_VIB_FINAL_OFF_MS	30u	/* slack before the explicit final OFF */

#define MSM7X30_VIB_RPC_TIMEOUT_MS	500u

/* Per-device state. @proc is resolved once at probe from the (program,
 * version) pair via the AMSS variant table.
 *
 * The boot beacon runs as a self-rescheduling delayed_work state
 * machine rather than inline in probe: probe returns immediately,
 * the beacon ticks fire later from kworker context when the rest of
 * boot has settled (rpmsg transport stable, scheduler happy). The
 * state machine is just ON -> OFF -> ON -> OFF -> ... -> final OFF,
 * driven by @beacon_pulses_left and @beacon_on. */
struct msm7x30_vib {
	struct qconcrpc_device *qd;
	u8 proc;
	struct delayed_work beacon_work;
	unsigned int beacon_pulses_left;	/* ON transitions still to come */
	bool beacon_on;				/* current state of the motor */
};

static int msm7x30_vib_set(struct qconcrpc_device *qd, u32 level)
{
	struct msm7x30_vib *v = dev_get_drvdata(&qd->dev);
	__be32 arg = cpu_to_be32(level);
	int ret;

	ret = qconcrpc_call(qd, v->proc,
			    &arg, sizeof(arg),
			    NULL, 0, NULL,
			    MSM7X30_VIB_RPC_TIMEOUT_MS);
	/* Trace every call so we can see in dmesg whether ON/OFF really
	 * reached the modem and what it returned. Drop to dev_dbg once
	 * the OFF-doesn't-stick mystery is resolved. */
	dev_info(&qd->dev,
		 "vib_set proc=%u level=%u -> ret=%d\n",
		 v->proc, level, ret);
	return ret;
}

static int msm7x30_vib_pulse(struct qconcrpc_device *qd, u32 ms)
{
	int ret;

	ret = msm7x30_vib_set(qd, MSM7X30_VIB_LEVEL_DEFAULT);
	if (ret)
		return ret;

	msleep(ms);

	return msm7x30_vib_set(qd, 0);
}

static ssize_t pulse_store(struct device *dev,
			   struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 10, &ms);
	if (ret)
		return ret;
	if (ms == 0 || ms > 5000)
		return -EINVAL;

	ret = msm7x30_vib_pulse(qd, ms);
	if (ret)
		return ret;
	return count;
}
static DEVICE_ATTR_WO(pulse);

static struct attribute *msm7x30_vib_attrs[] = {
	&dev_attr_pulse.attr,
	NULL,
};

static const struct attribute_group msm7x30_vib_attr_group = {
	.attrs = msm7x30_vib_attrs,
};

/*
 * Beacon state-machine tick. Reschedules itself between transitions:
 *
 *   start         -> set ON,  delay BEACON_ON_MS,  state=on
 *   from on       -> set OFF, delay BEACON_OFF_MS, state=off, pulses--
 *   from off      -> set ON,  delay BEACON_ON_MS,  state=on
 *   pulses == 0   -> final unconditional OFF, return
 *
 * Runs from kworker context so probe doesn't block on msleep + RPC
 * round-trips. Means the beacon fires a fraction of a second after
 * probe completes rather than during it, which on this hardware also
 * lines up better with the kernel having finished its early init
 * burst (qconcrpc bus quiet, rpmsg settled).
 */
static void msm7x30_vib_beacon_step(struct work_struct *w)
{
	struct msm7x30_vib *v = container_of(to_delayed_work(w),
					     struct msm7x30_vib, beacon_work);
	unsigned int next_ms;

	if (v->beacon_on) {
		/* Currently ON -- turn off, count this pulse as done. */
		(void)msm7x30_vib_set(v->qd, 0);
		v->beacon_on = false;
		if (v->beacon_pulses_left == 0) {
			/* Sequence complete. The OFF we just sent is the
			 * tail of the last pulse; one more unconditional
			 * OFF after a short slack period protects against
			 * the modem dropping it. */
			schedule_delayed_work(&v->beacon_work,
					      msecs_to_jiffies(MSM7X30_VIB_FINAL_OFF_MS));
			return;
		}
		next_ms = MSM7X30_VIB_BEACON_OFF_MS;
	} else if (v->beacon_pulses_left > 0) {
		/* Currently OFF, still pulses to fire -- turn on. */
		(void)msm7x30_vib_set(v->qd, MSM7X30_VIB_LEVEL_DEFAULT);
		v->beacon_on = true;
		v->beacon_pulses_left--;
		next_ms = MSM7X30_VIB_BEACON_ON_MS;
	} else {
		/* OFF with no pulses left -- this is the final-OFF
		 * cleanup tick. Send one more level=0 and stop. */
		(void)msm7x30_vib_set(v->qd, 0);
		return;
	}
	schedule_delayed_work(&v->beacon_work, msecs_to_jiffies(next_ms));
}

static int msm7x30_vib_probe(struct qconcrpc_device *qd)
{
	struct msm7x30_vib *v;
	int ret;

	v = devm_kzalloc(&qd->dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return -ENOMEM;
	v->qd = qd;
	v->proc = msm7x30_vib_pick_proc(qd->program, qd->version);
	INIT_DELAYED_WORK(&v->beacon_work, msm7x30_vib_beacon_step);
	dev_set_drvdata(&qd->dev, v);

	ret = sysfs_create_group(&qd->dev.kobj, &msm7x30_vib_attr_group);
	if (ret)
		dev_warn(&qd->dev,
			 "sysfs group create failed (%d); beacon will still fire\n",
			 ret);

	dev_info(&qd->dev,
		 "bound (prog=0x%08x vers=0x%08x); using SET_VIB_ON_OFF proc=%u; boot beacon=%u\n",
		 qd->program, qd->version, v->proc, beacon);

	if (beacon) {
		v->beacon_pulses_left = beacon;
		v->beacon_on = false;
		schedule_delayed_work(&v->beacon_work, 0);
	}
	return 0;
}

static void msm7x30_vib_remove(struct qconcrpc_device *qd)
{
	struct msm7x30_vib *v = dev_get_drvdata(&qd->dev);

	/* Stop the beacon state machine before tearing down sysfs so a
	 * tick can't fire a level=N call after the device is gone. */
	if (v)
		cancel_delayed_work_sync(&v->beacon_work);
	sysfs_remove_group(&qd->dev.kobj, &msm7x30_vib_attr_group);
	/* Best-effort: make sure the motor is off when we go away. */
	msm7x30_vib_set(qd, 0);
}

/*
 * pm_lib lives at program 0x30000061; downstream HTC and Codeaurora
 * trees document several versions in the wild and observed builds add
 * more (saw 0x00030001 on a Speedy on AMSS 1.08.01.0111). The SET_VIB_
 * ON_OFF procedure (21) appears stable across all of them, so match
 * the program with a wildcard version (version=0 + mask=0). If a
 * specific build later breaks the protocol, narrow this to an explicit
 * list -- the known-good values include:
 *   0xfb837d0b  (HTC AMSS 6210/6220/6225)
 *   0x00010001  (downstream AMSS 6355/1355)
 *   0x00030001  (HTC Speedy AMSS 1.08.01.0111)
 */
static const struct qconcrpc_device_id msm7x30_vib_id_table[] = {
	{ .program = PM_LIBPROG },
	{ }
};

static struct qconcrpc_driver msm7x30_vib_driver = {
	.driver = {
		.name = "msm7x30-vibrator-rpc",
	},
	.id_table = msm7x30_vib_id_table,
	.probe	  = msm7x30_vib_probe,
	.remove	  = msm7x30_vib_remove,
};
module_qconcrpc_driver(msm7x30_vib_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("MSM7x30 PMIC vibrator over qconcrpc (pm_lib SET_VIB_ON_OFF)");
MODULE_LICENSE("GPL");
