// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 PCOM-backed battery + USB charger driver.
 *
 * The modem ARM9 owns the PMIC charger (PM8058 SMBB) and the analog
 * fuel-gauge readout (XOADC). Apps CPU has no direct access on this
 * SoC -- everything goes through PCOM (proc_comm shared-memory
 * mailbox). This driver wraps the PCOM battery/charger queries as a
 * standard Linux power_supply class device, exposing:
 *
 *   /sys/class/power_supply/battery/{capacity,voltage_now,status,
 *                                    present,technology}
 *   /sys/class/power_supply/usb/online
 *
 * Polled (default 30s) since the modem doesn't push notifications to
 * the apps side over PCOM. Userspace can change the poll interval via
 * the `poll_interval_ms` module param.
 *
 * Refs: downstream htc_battery_vivo.c (modem RPC procedure path) for
 * comparison, but we use the simpler direct PCOM commands instead --
 * those return raw values the modem maintains in shared state, no RPC
 * negotiation.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/soc/qcom/pcom.h>
#include <linux/soc/qcom/smem.h>
#include <linux/workqueue.h>

#define DRIVER_NAME		"qcom-pcom-battery-msm7x30"

/*
 * SMEM_BATT_INFO -- the modem ARM9 publishes a struct of battery
 * telemetry at this SMEM slot after the first A2M RPC (which the
 * PCOM_GET_BATT_LEVEL call satisfies, since PCOM rides the same
 * SMEM mailbox). The slot ID is taken from downstream
 * htc-kernel-msm7x30/arch/arm/mach-msm/smd_private.h: counting the
 * enum positions including the SMEM_SMD_BASE_ID + 64-channel gap,
 * SMEM_BATT_INFO lands at 105. Struct layout below mirrors
 * downstream's `htc_batt_info_full` from htc_battery_vivo.c, kept
 * verbatim (with fewer comments) so future field reads line up
 * without re-deriving offsets.
 */
#define MSM7X30_SMEM_BATT_INFO	105

struct htc_batt_info_full {
	u32 batt_id;
	u32 batt_vol;
	u32 batt_vol_last;
	u32 batt_temp;
	s32 batt_current;
	s32 batt_current_last;
	u32 batt_discharge_current;

	u32 VREF_2;
	u32 VREF;
	u32 ADC4096_VREF;

	u32 Rtemp;
	s32 Temp;
	s32 Temp_last;

	u32 pd_M;
	u32 MBAT_pd;
	s32 I_MBAT;

	u32 pd_temp;
	u32 percent_last;
	u32 percent_update;
	u32 dis_percent;

	u32 vbus;
	u32 usbid;
	u32 charging_source;

	u32 MBAT_IN;
	u32 full_bat;

	u32 eval_current;
	u32 eval_current_last;
	u32 charging_enabled;

	u32 timeout;
	u32 fullcharge;
	u32 level;
	u32 delta;

	u32 chg_time;
	s32 level_change;
	u32 sleep_timer_count;
	u32 OT_led_on;
	u32 overloading_charge;

	u32 a2m_cable_type;
	u32 vchg;
	u32 over_vchg;
	u32 reserve4;
	u32 reserve5;
};

static unsigned int poll_interval_ms = 30000;
module_param(poll_interval_ms, uint, 0644);
MODULE_PARM_DESC(poll_interval_ms,
		 "battery/charger poll interval in ms (default 30000)");

struct qcom_pcom_battery {
	struct device		*dev;
	struct power_supply	*batt;
	struct power_supply	*usb;
	struct delayed_work	poll_work;

	/* Cached values; updated each poll only on plausible readings.
	 * `*_valid` distinguishes "no data yet / modem returned bogus
	 * value" from "we got a real reading". sysfs reports UNKNOWN /
	 * 0 when invalid. PCOM commands on some modem firmwares ACK with
	 * PCOM_CMD_DONE but leave data1 set to 0 or 0xFFFFFFFF when the
	 * command isn't implemented; the sanity ranges below distinguish
	 * those from real values. */
	bool			charging;
	bool			usb_online;
	bool			voltage_valid;
	bool			capacity_valid;
	bool			charging_valid;
	bool			usb_valid;
	unsigned int		voltage_mv;
	unsigned int		capacity_pct;

	/*
	 * SMEM_BATT_INFO pointer + the richer fields we read from it.
	 * Pointer is NULL until the modem allocates the slot (which
	 * happens after the first A2M RPC -- our PCOM calls trigger
	 * it). We poll for it each refresh cycle until it shows up,
	 * then keep it cached. If the slot never appears, the SMEM-
	 * sourced props just stay invalid.
	 */
	struct htc_batt_info_full *smem;
	bool			temp_valid;
	bool			current_valid;
	bool			full_bat_valid;
	int			temp_dc;	/* deci-degrees Celsius */
	int			current_ma;	/* signed; +ve = discharge */
	unsigned int		full_bat_mah;
};

/* Sanity ranges. Anything outside = treat as "no data", don't update. */
#define CAPACITY_MAX	100U			/* % */
#define VOLTAGE_MIN_MV	2000U			/* Li-Ion deep-discharge */
#define VOLTAGE_MAX_MV	5000U			/* well above any plausible VBAT */

static int pcom_read(unsigned int cmd, unsigned int *out)
{
	unsigned int data1 = 0, data2 = 0;
	int err = qcom_pcom_call(cmd, &data1, &data2);

	if (err)
		return err;
	if (out)
		*out = data1;
	return 0;
}

static void qcom_pcom_battery_refresh(struct qcom_pcom_battery *b)
{
	unsigned int v_lvl = 0, v_mv = 0, v_chg = 0, v_usb = 0;
	int err_lvl, err_mv, err_chg, err_usb;

	err_lvl = pcom_read(PCOM_GET_BATT_LEVEL, &v_lvl);
	err_mv  = pcom_read(PCOM_GET_BATT_MV_LEVEL, &v_mv);
	err_chg = pcom_read(PCOM_CHG_IS_CHARGING, &v_chg);
	err_usb = pcom_read(PCOM_CHG_USB_IS_CHARGER_CONNECTED, &v_usb);

	dev_dbg(b->dev,
		"refresh: lvl=%u(%d) mv=%u(%d) chg=%u(%d) usb=%u(%d)\n",
		v_lvl, err_lvl, v_mv, err_mv,
		v_chg, err_chg, v_usb, err_usb);

	/*
	 * PCOM_GET_BATT_LEVEL: accept 0-100. Some modem firmwares ACK
	 * the command without implementing it, leaving data1 at 0 or
	 * 0xFFFFFFFF; we mark those as invalid rather than reporting
	 * "Full" from a 0xFFFFFFFF clamp. A real 0% Li-Ion would be
	 * already-cut-off so the device wouldn't be running -- treat
	 * 0 as suspicious too.
	 */
	if (!err_lvl && v_lvl > 0 && v_lvl <= CAPACITY_MAX) {
		b->capacity_pct = v_lvl;
		b->capacity_valid = true;
	}

	/* PCOM_GET_BATT_MV_LEVEL: accept 2000-5000 mV. */
	if (!err_mv && v_mv >= VOLTAGE_MIN_MV && v_mv <= VOLTAGE_MAX_MV) {
		b->voltage_mv = v_mv;
		b->voltage_valid = true;
	}

	/* Booleans accept either 0 or 1 (anything else means unimpl). */
	if (!err_chg && v_chg <= 1) {
		b->charging = !!v_chg;
		b->charging_valid = true;
	}
	if (!err_usb && v_usb <= 1) {
		b->usb_online = !!v_usb;
		b->usb_valid = true;
	}

	/*
	 * SMEM_BATT_INFO: the modem populates a struct of richer
	 * telemetry (temp, current, full-cap) after the first A2M RPC.
	 * Lazy-look-up the pointer each cycle until it's non-NULL. The
	 * PCOM_GET_BATT_LEVEL reads above are themselves A2M RPCs from
	 * the modem's perspective, so the slot is typically allocated
	 * by the time we poll one cycle later.
	 *
	 * Sanity ranges follow the same "treat 0 / 0xFFFFFFFF as
	 * unimplemented" pattern as the PCOM reads. Battery temp is
	 * reported by the modem in deci-Celsius (10*C), batt_current
	 * in mA with sign denoting direction (downstream's per-bug
	 * sign convention is not documented; expose as-is and let
	 * userspace agree on polarity), full_bat in mAh.
	 */
	if (!b->smem) {
		static int log_throttle;
		size_t sz = 0;
		void *p = qcom_smem_get(QCOM_SMEM_HOST_ANY,
					MSM7X30_SMEM_BATT_INFO, &sz);
		if (IS_ERR(p)) {
			if (log_throttle < 3) {
				dev_info(b->dev,
					 "SMEM_BATT_INFO lookup failed: %ld (item=%d, host=ANY)\n",
					 PTR_ERR(p), MSM7X30_SMEM_BATT_INFO);
				log_throttle++;
			}
		} else if (!p) {
			if (log_throttle < 3) {
				dev_info(b->dev,
					 "SMEM_BATT_INFO returned NULL (item=%d not yet allocated by modem)\n",
					 MSM7X30_SMEM_BATT_INFO);
				log_throttle++;
			}
		} else if (sz < sizeof(struct htc_batt_info_full)) {
			dev_warn(b->dev,
				 "SMEM_BATT_INFO at %p too small: %zu < %zu\n",
				 p, sz, sizeof(struct htc_batt_info_full));
		} else {
			b->smem = p;
			dev_info(b->dev,
				 "SMEM_BATT_INFO acquired at %p (%zu bytes)\n",
				 p, sz);
		}
	}
	if (b->smem) {
		struct htc_batt_info_full *s = b->smem;

		if (s->batt_temp != 0 && s->batt_temp != 0xFFFFFFFFu) {
			b->temp_dc = (int)s->batt_temp;
			b->temp_valid = true;
		}
		/* 0 mA is a legitimate idle reading; only -1/sentinel
		 * means "not implemented". The full 0xFFFFFFFF pattern
		 * could also legitimately mean -1 mA (1 mA discharge),
		 * but in practice that's indistinguishable; let it
		 * through as -1 since the magnitude is right. */
		b->current_ma = (int)s->batt_current;
		b->current_valid = true;
		if (s->full_bat != 0 && s->full_bat != 0xFFFFFFFFu) {
			b->full_bat_mah = s->full_bat;
			b->full_bat_valid = true;
		}
		dev_dbg(b->dev,
			"smem: temp=%u(%d) current=%d(%d) full=%u(%d) vbus=%u chgsrc=%u\n",
			s->batt_temp, b->temp_valid,
			(int)s->batt_current, b->current_valid,
			s->full_bat, b->full_bat_valid,
			s->vbus, s->charging_source);
	}
}

static void qcom_pcom_battery_poll(struct work_struct *work)
{
	struct qcom_pcom_battery *b = container_of(to_delayed_work(work),
						   struct qcom_pcom_battery,
						   poll_work);

	qcom_pcom_battery_refresh(b);
	power_supply_changed(b->batt);
	power_supply_changed(b->usb);

	if (poll_interval_ms)
		schedule_delayed_work(&b->poll_work,
				      msecs_to_jiffies(poll_interval_ms));
}

static int qcom_pcom_battery_get_property(struct power_supply *psy,
					  enum power_supply_property psp,
					  union power_supply_propval *val)
{
	struct qcom_pcom_battery *b = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		/*
		 * Only assert Charging / Full when we trust the underlying
		 * data. Without a valid charging signal or a valid capacity
		 * reading, report UNKNOWN -- we don't have enough info to
		 * call it Discharging (battery might be just fine; we just
		 * can't see the value).
		 */
		if (b->charging_valid && b->charging)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (b->charging_valid && !b->charging &&
			 b->capacity_valid && b->capacity_pct >= 100)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (b->charging_valid && !b->charging)
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		/* sysfs reports microvolts; PCOM returns mV. */
		if (!b->voltage_valid)
			return -ENODATA;
		val->intval = b->voltage_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (!b->capacity_valid)
			return -ENODATA;
		val->intval = b->capacity_pct;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (!b->temp_valid)
			return -ENODATA;
		val->intval = b->temp_dc;	/* deci-Celsius, spec match */
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!b->current_valid)
			return -ENODATA;
		val->intval = b->current_ma * 1000;	/* mA -> uA */
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		if (!b->full_bat_valid)
			return -ENODATA;
		val->intval = b->full_bat_mah * 1000;	/* mAh -> uAh */
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int qcom_pcom_usb_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct qcom_pcom_battery *b = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		if (!b->usb_valid)
			return -ENODATA;
		val->intval = b->usb_online;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static enum power_supply_property qcom_pcom_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
};

static enum power_supply_property qcom_pcom_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc batt_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= qcom_pcom_battery_props,
	.num_properties	= ARRAY_SIZE(qcom_pcom_battery_props),
	.get_property	= qcom_pcom_battery_get_property,
};

static const struct power_supply_desc usb_desc = {
	.name		= "usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= qcom_pcom_usb_props,
	.num_properties	= ARRAY_SIZE(qcom_pcom_usb_props),
	.get_property	= qcom_pcom_usb_get_property,
};

static int qcom_pcom_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_pcom_battery *b;
	struct power_supply_config cfg = {};

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->dev = dev;
	platform_set_drvdata(pdev, b);

	cfg.drv_data = b;
	cfg.of_node = dev->of_node;

	b->batt = devm_power_supply_register(dev, &batt_desc, &cfg);
	if (IS_ERR(b->batt))
		return dev_err_probe(dev, PTR_ERR(b->batt),
				     "battery power_supply register failed\n");

	b->usb = devm_power_supply_register(dev, &usb_desc, &cfg);
	if (IS_ERR(b->usb))
		return dev_err_probe(dev, PTR_ERR(b->usb),
				     "usb power_supply register failed\n");

	/*
	 * Synchronous first refresh so userspace doesn't see "Unknown"
	 * status the first time it reads sysfs before the work runs.
	 */
	qcom_pcom_battery_refresh(b);

	INIT_DELAYED_WORK(&b->poll_work, qcom_pcom_battery_poll);
	if (poll_interval_ms)
		schedule_delayed_work(&b->poll_work,
				      msecs_to_jiffies(poll_interval_ms));

	dev_info(dev,
		 "registered: %u%% %u mV %s usb=%s (poll=%u ms)\n",
		 b->capacity_pct, b->voltage_mv,
		 b->charging ? "charging" : "discharging",
		 b->usb_online ? "online" : "offline",
		 poll_interval_ms);
	return 0;
}

static void qcom_pcom_battery_remove(struct platform_device *pdev)
{
	struct qcom_pcom_battery *b = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&b->poll_work);
}

static const struct of_device_id qcom_pcom_battery_of_match[] = {
	{ .compatible = "qcom,pcom-battery-msm7x30" },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_pcom_battery_of_match);

static struct platform_driver qcom_pcom_battery_driver = {
	.probe	= qcom_pcom_battery_probe,
	.remove	= qcom_pcom_battery_remove,
	.driver	= {
		.name		= DRIVER_NAME,
		.of_match_table	= qcom_pcom_battery_of_match,
	},
};
module_platform_driver(qcom_pcom_battery_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 PCOM-backed battery + USB charger");
MODULE_LICENSE("GPL");
