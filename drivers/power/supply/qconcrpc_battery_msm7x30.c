// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 qconcrpc-backed battery / charger driver.
 *
 * Binds to the modem's HTC BATT RPC server (APP_BATT_PROG=0x30100001,
 * vers 0) via the qconcrpc bus. Each refresh:
 *
 *   1. Sends HTC_PROCEDURE_GET_BATT_INFO (proc 2). The reply carries a
 *      compact battery summary AND -- per downstream htc_battery.c
 *      comment "SMEM_BATT_INFO is allocated by A9 after first A2M RPC
 *      is sent" -- this same call is what triggers the modem to
 *      allocate the richer SMEM_BATT_INFO struct at slot 105.
 *   2. Lazy-looks up SMEM slot 105 (qcom_smem_get with HOST_ANY). Once
 *      acquired, the cached pointer feeds temp / current / full_bat
 *      back into the power_supply class with finer fidelity than the
 *      RPC reply alone.
 *
 * Capacity (POWER_SUPPLY_PROP_CAPACITY) currently comes from the RPC
 * reply's `level` field. The downstream comment at htc_battery.c:789
 * notes that the SMEM `level` is "for A9 internal use" and the
 * canonical SOC is pushed via the M2A LEVEL_UPDATE_PROC callback
 * (prog 0x30100000 vers 0 proc 3). Wiring that callback requires
 * qconcrpc server-mode (Phase B); for now the polled RPC value is the
 * best signal we have.
 *
 * CHARGER_SWITCH (proc 6) is wired up as a write-only A2M RPC, exposed
 * on the battery psy device as `charger_switch` (RW; read returns last
 * written value). Single __be32 arg; downstream passes charger_type
 * (0 = battery / no charge, 1 = USB, 2 = AC) so the modem can route
 * the charge path accordingly. Misuse caveat: this writes a register on
 * the modem-side charger; setting an unsupported mode could end charge
 * mid-cycle. Default is "untouched" until userspace writes the attr.
 *
 * SET_BATT_DELTA (proc 4) is still unimplemented -- it controls the
 * modem's level-update push cadence and is only useful once Phase B
 * (qconcrpc server-mode + M2A LEVEL_UPDATE_PROC handler) is wired.
 *
 * Polled (default 30 s) for the GET_BATT_INFO refresh + SMEM scan.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/types.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/qconcrpc.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <linux/workqueue.h>
#include <asm/byteorder.h>

#define DRIVER_NAME		"qconcrpc-battery-msm7x30"

#define APP_BATT_PROG			0x30100001U
#define APP_BATT_VERS			0x00000000U
#define HTC_PROCEDURE_GET_BATT_INFO	2
#define HTC_PROCEDURE_SET_BATT_DELTA	4
#define HTC_PROCEDURE_CHARGER_SWITCH	6

/*
 * BATT_MTOA (Modem-to-Apps) server -- prog 0x30100000, vers 0. The
 * modem CALLs into apps with these procs to push battery state
 * transitions out-of-band from the polled GET_BATT_INFO path. Apps
 * registers a handler for the program; SET_BATT_DELTA(1) tells the
 * modem to start pushing level updates whenever the SOC changes by
 * >= 1%.
 */
#define BATT_MTOA_PROG			0x30100000U
#define BATT_MTOA_VERS			0x00000000U
#define RPC_BATT_MTOA_SET_CHARGING	1
#define RPC_BATT_MTOA_CABLE_STATUS	2
#define RPC_BATT_MTOA_LEVEL_UPDATE	3

/*
 * SMEM_BATT_INFO -- slot ID 105 (from downstream
 * htc-kernel-msm7x30/arch/arm/mach-msm/smd_private.h enum). The modem
 * publishes a `htc_batt_info_full` struct here after the first A2M
 * battery RPC. Layout is verbatim from downstream htc_battery_vivo.c
 * so field offsets line up byte-for-byte with the modem's writer.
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

/* 48-byte reply, big-endian on the wire. */
struct batt_info_wire {
	__be32	batt_id;
	__be32	batt_vol;	/* mV */
	__be32	batt_temp;	/* signed 1/10 °C */
	__be32	batt_current;	/* signed mA */
	__be32	level;		/* 0-100 % */
	__be32	charging_source;/* 0=none, 1=USB, 2=AC */
	__be32	charging_enabled;
	__be32	full_bat;	/* mAh */
	__be32	full_level;
	__be32	over_vchg;
	__be32	eval_current;
	__be32	pad;
};

/*
 * 2 s default poll. Drops the cable-detect latency to <= ~2 s + 1 hw-
 * daemon poll without thrashing the modem -- one GET_BATT_INFO + one
 * SMEM struct read per cycle, ~500 us round-trip on Speedy. Raise via
 * the module parameter if you want lower wakeups during charging.
 */
static unsigned int poll_interval_ms = 2000;
module_param(poll_interval_ms, uint, 0644);
MODULE_PARM_DESC(poll_interval_ms, "poll interval in ms (default 2000)");

static unsigned int rpc_timeout_ms = 250;
module_param(rpc_timeout_ms, uint, 0644);
MODULE_PARM_DESC(rpc_timeout_ms, "qconcrpc round-trip timeout per refresh in ms");

struct qrpc_battery {
	struct qconcrpc_device	*qd;
	struct device		*dev;
	struct power_supply	*batt;
	struct power_supply	*usb;
	struct power_supply	*ac;
	struct delayed_work	poll_work;

	bool			valid;
	bool			charging_enabled;
	u32			batt_id;
	u32			batt_vol_mv;
	s32			batt_temp_dc;
	s32			batt_current_ma;
	u32			level_pct;
	u32			charging_source;
	u32			full_bat_uah;
	u32			over_vchg;
	s32			eval_current_ma;

	/*
	 * SMEM_BATT_INFO -- cached after first successful lookup. The
	 * modem allocates slot 105 only after we send GET_BATT_INFO, so
	 * the first refresh() typically gets ENXIO and the next cycle
	 * picks it up. Per-field validity flags below distinguish "we
	 * read the SMEM struct and the field carries a real value" from
	 * "field is sentinel 0 / 0xFFFFFFFF (modem hasn't filled it)".
	 */
	struct htc_batt_info_full *smem;
	bool			smem_temp_valid;
	bool			smem_current_valid;
	bool			smem_full_bat_valid;
	bool			smem_voltage_valid;

	/*
	 * Last value userspace wrote to /sys/.../battery/charger_switch.
	 * `_valid` lets the read path say "never written" by returning
	 * -ENODATA instead of an implicit 0. The actual modem-side state
	 * isn't observable via this proc -- it's a write-only register --
	 * so the cached value is documentation of intent, not truth.
	 */
	bool			charger_switch_valid;
	u32			charger_switch_last;

	/*
	 * M2A re-arm: re-announce the server + re-send SET_BATT_DELTA(1)
	 * after each push. Deferred to a workqueue because qconcrpc_call
	 * takes a sleeping mutex and the M2A handler runs in IRQ context.
	 * schedule_work is idempotent so coalesces back-to-back events.
	 */
	struct work_struct	rearm_work;
};

#define BATT_VOLTAGE_MIN_MV	2000U	/* Li-Ion deep-discharge */
#define BATT_VOLTAGE_MAX_MV	5000U	/* well above any plausible VBAT */

/*
 * GET_BATT_INFO takes zero procedure args.
 *
 * Downstream htc_battery.c looks like it's passing a 40-byte struct,
 * but msm_rpc_call_reply (smd_rpcrouter.c) uses the caller's buffer as
 * scratch for the rpc_request_hdr it builds and writes to the wire --
 * `memset(req, 0, sizeof(*req)); req->xid=...; req->prog=...;`. The
 * downstream call site passes sizeof(req)=40 meaning "header only, no
 * procedure args".
 *
 * qconcrpc_call already builds its own onc_rpc_call_hdr internally, so
 * we pass NULL/0 here. Sending 40 zero bytes as procedure args triggers
 * the modem's GARBAGE_ARGS reject (-EREMOTEIO from the kcall.c path).
 */
static int qrpc_battery_refresh(struct qrpc_battery *b)
{
	struct batt_info_wire wire = {};
	size_t actual = 0;
	int err;

	err = qconcrpc_call(b->qd, HTC_PROCEDURE_GET_BATT_INFO,
			    NULL, 0,
			    &wire, sizeof(wire), &actual,
			    rpc_timeout_ms);
	if (err) {
		dev_dbg(b->dev, "GET_BATT_INFO failed: %d\n", err);
		return err;
	}
	/*
	 * Reply size varies by firmware variant. Need at least 5 u32 to
	 * cover batt_id..level (the fields we actually expose). Anything
	 * past that is best-effort -- parse what's there, leave the rest
	 * at the struct's zero default.
	 */
	if (actual < 5 * sizeof(__be32)) {
		dev_warn_once(b->dev,
			      "GET_BATT_INFO short reply: %zu bytes (need >=20). Modem may be sending an error tuple; check first bytes\n",
			      actual);
		print_hex_dump_bytes("qrpc-batt reply: ", DUMP_PREFIX_OFFSET,
				     &wire, min_t(size_t, actual, 32));
		return -EBADMSG;
	}
	dev_info_once(b->dev, "GET_BATT_INFO first reply: %zu bytes\n",
		      actual);

	b->batt_id          = be32_to_cpu(wire.batt_id);
	b->batt_vol_mv      = be32_to_cpu(wire.batt_vol);
	b->batt_temp_dc     = (s32)be32_to_cpu(wire.batt_temp);
	b->batt_current_ma  = (s32)be32_to_cpu(wire.batt_current);
	b->level_pct        = be32_to_cpu(wire.level);
	if (actual >= 7 * sizeof(__be32)) {
		b->charging_source  = be32_to_cpu(wire.charging_source);
		b->charging_enabled = !!be32_to_cpu(wire.charging_enabled);
	}
	if (actual >= 9 * sizeof(__be32))
		b->full_bat_uah     = be32_to_cpu(wire.full_bat);
	if (actual >= 10 * sizeof(__be32))
		b->over_vchg        = be32_to_cpu(wire.over_vchg);
	if (actual >= 11 * sizeof(__be32))
		b->eval_current_ma  = (s32)be32_to_cpu(wire.eval_current);

	if (b->level_pct > 100)
		b->level_pct = 100;
	b->valid = true;

	/*
	 * GET_BATT_INFO is itself the A2M trigger that asks the modem to
	 * allocate SMEM slot 105. Lazy-look up each refresh until non-NULL.
	 * Once acquired, fields are live; SMEM publishers update in place,
	 * so we re-read every poll without taking the pointer again.
	 */
	if (!b->smem) {
		size_t sz = 0;
		void *p = qcom_smem_get(QCOM_SMEM_HOST_ANY,
					MSM7X30_SMEM_BATT_INFO, &sz);

		if (IS_ERR(p)) {
			dev_dbg(b->dev,
				"SMEM_BATT_INFO lookup: %ld (item=%d)\n",
				PTR_ERR(p), MSM7X30_SMEM_BATT_INFO);
		} else if (!p) {
			dev_dbg(b->dev,
				"SMEM_BATT_INFO not yet allocated (item=%d)\n",
				MSM7X30_SMEM_BATT_INFO);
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

		/* Sentinel-filter sentinels: 0 / 0xFFFFFFFF mean "modem
		 * hasn't filled this slot". Real values pass through. */
		if (s->Temp != 0 && s->Temp != (s32)0xFFFFFFFF) {
			b->batt_temp_dc = s->Temp;	/* deci-Celsius */
			b->smem_temp_valid = true;
		}
		/* batt_current: 0 mA is a legit idle reading; only
		 * 0xFFFFFFFF as raw bits means "unimplemented". The full
		 * sentinel pattern could indistinguishably mean -1 mA;
		 * accept it -- magnitude is right. */
		b->batt_current_ma = s->batt_current;
		b->smem_current_valid = true;
		/* SMEM stores full_bat in µAh on this firmware (observed
		 * 1,450,000 on Speedy's 1450 mAh pack). Cache as-is and
		 * report as-is to power_supply_class (which already uses
		 * µAh units for CHARGE_FULL). */
		if (s->full_bat != 0 && s->full_bat != 0xFFFFFFFFu) {
			b->full_bat_uah = s->full_bat;
			b->smem_full_bat_valid = true;
		}
		if (s->batt_vol >= BATT_VOLTAGE_MIN_MV &&
		    s->batt_vol <= BATT_VOLTAGE_MAX_MV) {
			b->batt_vol_mv = s->batt_vol;
			b->smem_voltage_valid = true;
		}
		/*
		 * Cable-state fields. The RPC reply's charging_source is a
		 * snapshot at the time the modem assembled the reply -- it
		 * lags real cable transitions by however long the modem's
		 * own poll cycle is. SMEM, by contrast, is touched by the
		 * modem's charger-management ISR on every plug/unplug event
		 * (per downstream htc_battery_smem -- the same struct backs
		 * the M2A CABLE_STATUS_UPDATE callback). Override the cached
		 * RPC values with the SMEM view so /sys/class/power_supply/
		 * usb/online and battery/status track plug events at the
		 * speed of our poll cadence rather than the modem's internal
		 * status-publication interval.
		 */
		b->charging_source = s->charging_source;
		b->charging_enabled = !!s->charging_enabled;
		dev_dbg(b->dev,
			"smem: vol=%u temp=%d current=%d full=%u src=%u chg=%u vbus=%u\n",
			s->batt_vol, s->Temp, s->batt_current,
			s->full_bat, s->charging_source,
			s->charging_enabled, s->vbus);
	}
	return 0;
}

/*
 * Send HTC_PROCEDURE_CHARGER_SWITCH to the modem with a single __be32
 * argument. Downstream htc_battery.c (htc_rpc_charger_switch) sends
 * charger_type values: 0 = battery / no charge, 1 = USB, 2 = AC. The
 * proc has no return data of interest -- we pass NULL/0 for the reply
 * buffer and discard whatever the modem sends back.
 *
 * Returns 0 on success, or a negative errno (propagated from the
 * qconcrpc transport). The cached `charger_switch_last` is updated
 * only on successful send.
 */
/*
 * Generous timeout: CHARGER_SWITCH is a state change, not a read --
 * the modem actually toggles charger hardware before replying. Observed
 * round-trip on Speedy is ~450 ms, well above the 250 ms refresh
 * timeout, so use 5 s (matching downstream htc_battery.c's 5*HZ).
 */
#define CHARGER_SWITCH_TIMEOUT_MS	5000

static int qrpc_charger_switch(struct qrpc_battery *b, u32 mode)
{
	__be32 arg = cpu_to_be32(mode);
	size_t actual = 0;
	int err;

	err = qconcrpc_call(b->qd, HTC_PROCEDURE_CHARGER_SWITCH,
			    &arg, sizeof(arg),
			    NULL, 0, &actual,
			    CHARGER_SWITCH_TIMEOUT_MS);
	if (err) {
		dev_warn(b->dev, "CHARGER_SWITCH(%u) failed: %d\n", mode, err);
		return err;
	}
	dev_info(b->dev, "CHARGER_SWITCH(%u): ok\n", mode);
	b->charger_switch_last = mode;
	b->charger_switch_valid = true;
	return 0;
}

static ssize_t charger_switch_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qrpc_battery *b = power_supply_get_drvdata(psy);

	if (!b->charger_switch_valid)
		return -ENODATA;
	return sysfs_emit(buf, "%u\n", b->charger_switch_last);
}

static ssize_t charger_switch_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct power_supply *psy = dev_get_drvdata(dev);
	struct qrpc_battery *b = power_supply_get_drvdata(psy);
	u32 mode;
	int err;

	err = kstrtou32(buf, 0, &mode);
	if (err)
		return err;
	err = qrpc_charger_switch(b, mode);
	if (err)
		return err;
	return count;
}
static DEVICE_ATTR_RW(charger_switch);

static struct attribute *qrpc_batt_extra_attrs[] = {
	&dev_attr_charger_switch.attr,
	NULL,
};
static const struct attribute_group qrpc_batt_extra_group = {
	.attrs = qrpc_batt_extra_attrs,
};
static const struct attribute_group *qrpc_batt_extra_groups[] = {
	&qrpc_batt_extra_group,
	NULL,
};

static void qrpc_battery_poll(struct work_struct *work)
{
	struct qrpc_battery *b = container_of(to_delayed_work(work),
					      struct qrpc_battery, poll_work);

	if (!qrpc_battery_refresh(b))
		dev_dbg(b->dev, "refresh: %u%% %u mV %dmA %d.%d°C src=%u chg=%d\n",
			b->level_pct, b->batt_vol_mv, b->batt_current_ma,
			b->batt_temp_dc / 10, abs(b->batt_temp_dc % 10),
			b->charging_source, b->charging_enabled);

	if (b->batt) power_supply_changed(b->batt);
	if (b->usb)  power_supply_changed(b->usb);
	if (b->ac)   power_supply_changed(b->ac);

	if (poll_interval_ms)
		schedule_delayed_work(&b->poll_work,
				      msecs_to_jiffies(poll_interval_ms));
}

static int qrpc_batt_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct qrpc_battery *b = power_supply_get_drvdata(psy);

	if (!b->valid)
		return -ENODATA;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (b->charging_enabled && b->charging_source)
			val->intval = (b->level_pct >= 100) ?
				POWER_SUPPLY_STATUS_FULL :
				POWER_SUPPLY_STATUS_CHARGING;
		else if (b->level_pct >= 100)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = b->over_vchg ?
			POWER_SUPPLY_HEALTH_OVERVOLTAGE :
			POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		/* RPC reply usually carries voltage; SMEM read just refines
		 * it. Report whichever we have. */
		val->intval = b->batt_vol_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		/* SMEM-only -- the RPC reply doesn't carry batt_current on
		 * MSM7x30 firmware (different proc on downstream). */
		if (!b->smem_current_valid)
			return -ENODATA;
		val->intval = b->batt_current_ma * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (!b->smem_temp_valid)
			return -ENODATA;
		val->intval = b->batt_temp_dc;	/* deci-Celsius */
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		/* RPC `level` field. Downstream marks SMEM `level` as modem-
		 * internal; canonical SOC comes from M2A LEVEL_UPDATE_PROC
		 * callbacks. Until Phase B (qconcrpc server mode) is in,
		 * the polled RPC value is the best we have. */
		val->intval = b->level_pct;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		if (!b->smem_full_bat_valid)
			return -ENODATA;
		val->intval = b->full_bat_uah;	/* already µAh */
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int qrpc_chg_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct qrpc_battery *b = power_supply_get_drvdata(psy);

	if (!b->valid)
		return -ENODATA;
	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	if (psy == b->usb)
		val->intval = (b->charging_source == 1);
	else
		val->intval = (b->charging_source == 2);
	return 0;
}

static enum power_supply_property qrpc_batt_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_FULL,
};

static enum power_supply_property qrpc_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

/* Canonical names. The PCOM-backed sibling driver registers the same
 * names; defconfig builds both as modules so only one is loaded at a
 * time (rmmod one, modprobe the other to swap). */
static const struct power_supply_desc batt_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= qrpc_batt_props,
	.num_properties	= ARRAY_SIZE(qrpc_batt_props),
	.get_property	= qrpc_batt_get_property,
};

static const struct power_supply_desc usb_desc = {
	.name		= "usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= qrpc_chg_props,
	.num_properties	= ARRAY_SIZE(qrpc_chg_props),
	.get_property	= qrpc_chg_get_property,
};

static const struct power_supply_desc ac_desc = {
	.name		= "ac",
	.type		= POWER_SUPPLY_TYPE_MAINS,
	.properties	= qrpc_chg_props,
	.num_properties	= ARRAY_SIZE(qrpc_chg_props),
	.get_property	= qrpc_chg_get_property,
};

/*
 * SET_BATT_DELTA tells the modem to push LEVEL_UPDATE M2A callbacks
 * whenever the SOC moves by >= `delta` percent. Per downstream
 * htc_battery.c::htc_rpc_set_delta, called once after the apps-side
 * M2A server is registered. The reply is void.
 */
static int qrpc_set_batt_delta(struct qrpc_battery *b, u32 delta)
{
	__be32 arg = cpu_to_be32(delta);
	size_t actual = 0;
	int err;

	err = qconcrpc_call(b->qd, HTC_PROCEDURE_SET_BATT_DELTA,
			    &arg, sizeof(arg),
			    NULL, 0, &actual,
			    CHARGER_SWITCH_TIMEOUT_MS);
	if (err) {
		dev_warn(b->dev, "SET_BATT_DELTA(%u) failed: %d\n",
			 delta, err);
		return err;
	}
	dev_info(b->dev, "SET_BATT_DELTA(%u): ok\n", delta);
	return 0;
}

/*
 * M2A re-arm worker. After each push, re-announce our BATT_MTOA server
 * (some modem firmwares appear to drop the routing entry after a CALL
 * is acknowledged) and re-send SET_BATT_DELTA so the next state
 * transition is forwarded. Runs in process context so the underlying
 * qconcrpc transport mutex is safe.
 */
static void qrpc_battery_rearm_work(struct work_struct *w)
{
	struct qrpc_battery *b = container_of(w, struct qrpc_battery,
					      rearm_work);
	(void)qconcrpc_kserver_reannounce(BATT_MTOA_PROG, BATT_MTOA_VERS);
	(void)qrpc_set_batt_delta(b, 1);
}

/*
 * BATT_MTOA handler. Called from kserver_rx (IRQ context) when the
 * modem CALLs into prog 0x30100000. Each downstream proc carries a
 * single big-endian u32:
 *
 *   1 SET_CHARGING       -- modem-side enable flag (stash, don't loop
 *                           CHARGER_SWITCH back from here)
 *   2 CABLE_STATUS       -- 0=none, 1=USB, 2=AC -> b->charging_source
 *   3 LEVEL_UPDATE       -- canonical SOC %, overrides polled value
 *
 * Updates cached state and kicks power_supply_changed() so userspace
 * uevents fire within one rpmsg round-trip instead of the next polled
 * GET_BATT_INFO. REPLY is sent by kserver.c.
 */
static int qrpc_battery_m2a(u32 xid, u32 proc, const void *args,
			    size_t args_len, void *ctx)
{
	struct qrpc_battery *b = ctx;
	const __be32 *a = args;
	u32 v;

	if (args_len < sizeof(__be32)) {
		dev_warn(b->dev,
			 "BATT_MTOA: short args (proc=%u len=%zu, need 4)\n",
			 proc, args_len);
		return -EINVAL;
	}
	v = be32_to_cpu(*a);

	switch (proc) {
	case RPC_BATT_MTOA_SET_CHARGING:
		b->charging_enabled = !!v;
		dev_dbg(b->dev, "M2A SET_CHARGING: %u\n", v);
		break;
	case RPC_BATT_MTOA_CABLE_STATUS:
		b->charging_source = v;
		dev_info(b->dev, "M2A CABLE_STATUS: src=%u (%s)\n",
			 v, v == 1 ? "USB" : v == 2 ? "AC" : "battery");
		break;
	case RPC_BATT_MTOA_LEVEL_UPDATE:
		if (v <= 100) {
			b->level_pct = v;
			dev_dbg(b->dev, "M2A LEVEL_UPDATE: %u%%\n", v);
		}
		break;
	default:
		dev_warn(b->dev, "BATT_MTOA: unknown proc %u\n", proc);
		return -ENOSYS;
	}

	/* Push uevents so userspace (hwdaemon, etc) sees the change within
	 * the latency of one rpmsg round-trip (~ms) rather than waiting for
	 * the next polled GET_BATT_INFO refresh. */
	if (b->batt)
		power_supply_changed(b->batt);
	if (b->usb)
		power_supply_changed(b->usb);
	if (b->ac)
		power_supply_changed(b->ac);

	/* Re-arm the modem's push subscription. Idempotent if multiple M2A
	 * events fire before the worker runs -- schedule_work() coalesces. */
	schedule_work(&b->rearm_work);
	return 0;
}

static int qrpc_battery_probe(struct qconcrpc_device *qd)
{
	struct device *dev = &qd->dev;
	struct qrpc_battery *b;
	struct power_supply_config cfg = {};
	int err;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->qd  = qd;
	b->dev = dev;
	dev_set_drvdata(dev, b);
	cfg.drv_data = b;

	/* Extra sysfs attrs (charger_switch) live on the battery psy only.
	 * Clear before usb/ac registration so they don't inherit the group. */
	cfg.attr_grp = qrpc_batt_extra_groups;
	b->batt = devm_power_supply_register(dev, &batt_desc, &cfg);
	if (IS_ERR(b->batt))
		return dev_err_probe(dev, PTR_ERR(b->batt),
				     "battery register failed\n");
	cfg.attr_grp = NULL;
	b->usb = devm_power_supply_register(dev, &usb_desc, &cfg);
	if (IS_ERR(b->usb))
		return dev_err_probe(dev, PTR_ERR(b->usb),
				     "usb register failed\n");
	b->ac = devm_power_supply_register(dev, &ac_desc, &cfg);
	if (IS_ERR(b->ac))
		return dev_err_probe(dev, PTR_ERR(b->ac),
				     "ac register failed\n");

	err = qrpc_battery_refresh(b);
	if (err)
		dev_info(dev, "initial RPC failed (%d); retry every %u ms\n",
			 err, poll_interval_ms);

	INIT_WORK(&b->rearm_work, qrpc_battery_rearm_work);

	/*
	 * Phase B: register the apps-side M2A server for BATT_MTOA_PROG
	 * and tell the modem to push level updates. Order matters --
	 * register the handler first so we're ready when the modem starts
	 * pushing in response to SET_BATT_DELTA. Failure to register is
	 * a warning rather than a probe-failure: polled GET_BATT_INFO
	 * still works without push, just with the modem's own update
	 * cadence (~10-15 s) bounding cable-change latency.
	 */
	err = qconcrpc_kserver_register(BATT_MTOA_PROG, BATT_MTOA_VERS,
					qrpc_battery_m2a, b);
	if (err) {
		dev_warn(dev,
			 "BATT_MTOA register failed: %d (falling back to polled-only)\n",
			 err);
	} else {
		/* Nudge the modem to start pushing on 1%-SOC granularity.
		 * Errors here aren't fatal -- the modem may already be set
		 * to push from a prior boot. */
		(void)qrpc_set_batt_delta(b, 1);
	}

	INIT_DELAYED_WORK(&b->poll_work, qrpc_battery_poll);
	if (poll_interval_ms)
		schedule_delayed_work(&b->poll_work,
				      msecs_to_jiffies(poll_interval_ms));

	dev_info(dev,
		 "bound prog=0x%08x vers=0x%08x (pid=%u cid=0x%x) poll=%ums%s\n",
		 qd->program, qd->version, qd->pid, qd->cid,
		 poll_interval_ms, b->valid ? "" : " (waiting for modem)");
	if (b->valid)
		dev_info(dev,
			 "  state: %u%% %umV %dmA %d.%d°C src=%u full=%umAh%s%s\n",
			 b->level_pct, b->batt_vol_mv, b->batt_current_ma,
			 b->batt_temp_dc / 10, abs(b->batt_temp_dc % 10),
			 b->charging_source, b->full_bat_uah / 1000,
			 b->charging_enabled ? " charging" : "",
			 b->over_vchg ? " OVERVOLTAGE" : "");
	return 0;
}

static void qrpc_battery_remove(struct qconcrpc_device *qd)
{
	struct qrpc_battery *b = dev_get_drvdata(&qd->dev);

	qconcrpc_kserver_unregister(BATT_MTOA_PROG, BATT_MTOA_VERS);
	if (b) {
		cancel_work_sync(&b->rearm_work);
		cancel_delayed_work_sync(&b->poll_work);
	}
}

static const struct qconcrpc_device_id qrpc_battery_id_table[] = {
	{ .program = APP_BATT_PROG, .version = APP_BATT_VERS,
	  .version_mask = 0xffff0000 },
	{},
};
MODULE_DEVICE_TABLE(qconcrpc, qrpc_battery_id_table);

static struct qconcrpc_driver qrpc_battery_driver = {
	.driver   = { .name = DRIVER_NAME },
	.id_table = qrpc_battery_id_table,
	.probe    = qrpc_battery_probe,
	.remove   = qrpc_battery_remove,
};
module_qconcrpc_driver(qrpc_battery_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 qconcrpc-backed battery + charger (HTC APP_BATT_PROG)");
MODULE_LICENSE("GPL");
