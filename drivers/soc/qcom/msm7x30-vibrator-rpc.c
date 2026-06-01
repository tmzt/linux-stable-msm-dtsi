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

#define PM_LIBVERS_HTC_HASHED		0xfb837d0bu
#define PM_LIBVERS_GENERIC		0x10001u

#define HTC_PROCEDURE_SET_VIB_ON_OFF	21u

/* Drive-level used by downstream HTC Speedy for "full strength". */
#define MSM7X30_VIB_LEVEL_DEFAULT	3000u

/* Boot beacon pattern: three short pulses to confirm the modem-side RPC
 * path is alive and the driver has bound. Cheap and unmistakable. */
#define MSM7X30_VIB_BEACON_ON_MS	80u
#define MSM7X30_VIB_BEACON_OFF_MS	80u
#define MSM7X30_VIB_BEACON_COUNT	3u

#define MSM7X30_VIB_RPC_TIMEOUT_MS	500u

static int msm7x30_vib_set(struct qconcrpc_device *qd, u32 level)
{
	__be32 arg = cpu_to_be32(level);

	return qconcrpc_call(qd, HTC_PROCEDURE_SET_VIB_ON_OFF,
			     &arg, sizeof(arg),
			     NULL, 0, NULL,
			     MSM7X30_VIB_RPC_TIMEOUT_MS);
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

static int msm7x30_vib_probe(struct qconcrpc_device *qd)
{
	int ret, i;

	ret = sysfs_create_group(&qd->dev.kobj, &msm7x30_vib_attr_group);
	if (ret)
		dev_warn(&qd->dev,
			 "sysfs group create failed (%d); beacon will still fire\n",
			 ret);

	dev_info(&qd->dev,
		 "msm7x30-vibrator-rpc: bound; firing %u-pulse boot beacon\n",
		 MSM7X30_VIB_BEACON_COUNT);

	for (i = 0; i < MSM7X30_VIB_BEACON_COUNT; i++) {
		ret = msm7x30_vib_pulse(qd, MSM7X30_VIB_BEACON_ON_MS);
		if (ret) {
			dev_err(&qd->dev,
				"beacon pulse %d/%u failed: %d\n",
				i + 1, MSM7X30_VIB_BEACON_COUNT, ret);
			break;
		}
		if (i + 1 < MSM7X30_VIB_BEACON_COUNT)
			msleep(MSM7X30_VIB_BEACON_OFF_MS);
	}
	return 0;
}

static void msm7x30_vib_remove(struct qconcrpc_device *qd)
{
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
