// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TPS65200 switching charger -- minimal read-only Linux driver.
 *
 * Speedy hardware: I2C address 0x6A on the legacy MSM I2C bus.
 * Downstream HTC drivers/i2c/chips/tps65200.c is the source of the
 * register decoding we use here -- it writes a LOT of registers to
 * configure charging modes, but on Speedy HBOOT has already done that
 * for us (registers 0x00..0x0E are non-zero on boot and the chip is
 * in a working "slow-charge enabled" state). This driver just
 * observes; no writes are issued. State-of-charge proper still
 * requires PM8058 XOADC battery telemetry (separate driver).
 *
 * Exposed properties on /sys/class/power_supply/tps65200-charger/:
 *   online                 -- VBUS source detected (STATUS_A bit 5)
 *   status                 -- charging / not-charging / unknown
 *                             (STATUS_A bits 7:6 + bit 4 power-good)
 *   present                -- always 1 when probed
 *   type                   -- POWER_SUPPLY_TYPE_USB (best fit for a USB
 *                             charger IC; not strictly Mains since the
 *                             input source detection is via USB-D+/D-)
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* TPS65200 register map (downstream htc kernel) */
#define TPS65200_REG_CONTROL		0x00
#define TPS65200_REG_FLAG		0x01
#define TPS65200_REG_ICL		0x02
#define TPS65200_REG_CHARGE		0x03
#define TPS65200_REG_DQ_BATT		0x04
#define TPS65200_REG_STATUS_A		0x06
#define TPS65200_REG_STATUS_B		0x07
#define TPS65200_REG_INT1		0x08
#define TPS65200_REG_INT2		0x09

/* STATUS_A bit decoding (educated guess, refined by observation) */
#define STATUS_A_CHG_STATE_MASK		(3 << 6)	/* bits 7:6 */
#define STATUS_A_CHG_STATE_IDLE		(0 << 6)
#define STATUS_A_CHG_STATE_PRECHG	(1 << 6)
#define STATUS_A_CHG_STATE_FAST		(2 << 6)
#define STATUS_A_CHG_STATE_TOPOFF	(3 << 6)
#define STATUS_A_VBUS_DETECT		BIT(5)		/* input source seen */
#define STATUS_A_POWER_GOOD		BIT(4)		/* input PG */
#define STATUS_A_THERMAL_OK		BIT(3)

#define TPS65200_POLL_INTERVAL_MS	30000

struct tps65200_chg {
	struct device		*dev;
	struct regmap		*regmap;
	struct power_supply	*psy;
	struct delayed_work	poll_work;

	u8			status_a;
	u8			status_b;
	u8			icl;
	u8			charge;
};

static const struct regmap_config tps65200_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= 0x0E,
};

static void tps65200_refresh(struct tps65200_chg *c)
{
	unsigned int v;

	if (!regmap_read(c->regmap, TPS65200_REG_STATUS_A, &v))
		c->status_a = v;
	if (!regmap_read(c->regmap, TPS65200_REG_STATUS_B, &v))
		c->status_b = v;
	if (!regmap_read(c->regmap, TPS65200_REG_ICL, &v))
		c->icl = v;
	if (!regmap_read(c->regmap, TPS65200_REG_CHARGE, &v))
		c->charge = v;

	dev_dbg(c->dev,
		"refresh: STATUS_A=0x%02x STATUS_B=0x%02x ICL=0x%02x CHARGE=0x%02x\n",
		c->status_a, c->status_b, c->icl, c->charge);
}

static void tps65200_poll_work(struct work_struct *w)
{
	struct tps65200_chg *c = container_of(to_delayed_work(w),
					      struct tps65200_chg, poll_work);

	tps65200_refresh(c);
	power_supply_changed(c->psy);
	schedule_delayed_work(&c->poll_work,
			      msecs_to_jiffies(TPS65200_POLL_INTERVAL_MS));
}

static int tps65200_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct tps65200_chg *c = power_supply_get_drvdata(psy);
	u8 state;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!(c->status_a & STATUS_A_VBUS_DETECT);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		state = c->status_a & STATUS_A_CHG_STATE_MASK;
		if (!(c->status_a & STATUS_A_VBUS_DETECT))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (state == STATUS_A_CHG_STATE_TOPOFF)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (state == STATUS_A_CHG_STATE_FAST ||
			 state == STATUS_A_CHG_STATE_PRECHG)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (c->status_a & STATUS_A_POWER_GOOD)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static enum power_supply_property tps65200_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
};

static const struct power_supply_desc tps65200_desc = {
	.name		= "tps65200-charger",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= tps65200_props,
	.num_properties	= ARRAY_SIZE(tps65200_props),
	.get_property	= tps65200_get_property,
};

static int tps65200_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct tps65200_chg *c;
	struct power_supply_config cfg = {};

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	i2c_set_clientdata(client, c);

	c->regmap = devm_regmap_init_i2c(client, &tps65200_regmap_config);
	if (IS_ERR(c->regmap))
		return dev_err_probe(dev, PTR_ERR(c->regmap),
				     "regmap init failed\n");

	tps65200_refresh(c);
	dev_info(dev,
		 "TPS65200 found: STATUS_A=0x%02x STATUS_B=0x%02x ICL=0x%02x CHARGE=0x%02x\n",
		 c->status_a, c->status_b, c->icl, c->charge);

	cfg.drv_data = c;
	cfg.of_node = dev->of_node;
	c->psy = devm_power_supply_register(dev, &tps65200_desc, &cfg);
	if (IS_ERR(c->psy))
		return dev_err_probe(dev, PTR_ERR(c->psy),
				     "power_supply register failed\n");

	INIT_DELAYED_WORK(&c->poll_work, tps65200_poll_work);
	schedule_delayed_work(&c->poll_work,
			      msecs_to_jiffies(TPS65200_POLL_INTERVAL_MS));
	return 0;
}

static void tps65200_remove(struct i2c_client *client)
{
	struct tps65200_chg *c = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&c->poll_work);
}

static const struct of_device_id tps65200_of_match[] = {
	{ .compatible = "ti,tps65200" },
	{ }
};
MODULE_DEVICE_TABLE(of, tps65200_of_match);

static const struct i2c_device_id tps65200_i2c_id[] = {
	{ "tps65200", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tps65200_i2c_id);

static struct i2c_driver tps65200_driver = {
	.driver = {
		.name		= "tps65200-charger",
		.of_match_table	= tps65200_of_match,
	},
	.probe		= tps65200_probe,
	.remove		= tps65200_remove,
	.id_table	= tps65200_i2c_id,
};
module_i2c_driver(tps65200_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("TI TPS65200 switching charger (read-only observer)");
MODULE_LICENSE("GPL");
