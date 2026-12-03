// SPDX-License-Identifier: GPL-2.0
/*
 * Retroid Pocket 4 Pro: battery capacity from the MT6359 BATADC voltage.
 *
 * The stock kernel runs MediaTek's closed "gauge 3.0" stack (MT6359 coulomb
 * counter + the fuelgauged daemon).  Mainline has no MT6359 gauge driver, but
 * the MT6359 AUXADC BATADC channel works (mt6359-auxadc), so this driver
 * estimates the state of charge from the battery voltage with the stock
 * battery profile (open-circuit voltage vs. capacity) taken from the device
 * tree (simple-battery, ocv-capacity-table-0).  The charge state comes from
 * the MT6360 charger status registers, read only: no charger register is ever
 * written, so loading this module cannot change how the board charges.
 *
 * A voltage estimate moves with the load (IR drop) and with the charger, so
 * the reported capacity is filtered:
 *  - BATADC is sampled every poll_ms and averaged over the last 6 samples;
 *  - while discharging the reported value only goes down, while charging it
 *    only goes up, and it moves by at most one percent per poll;
 *  - fixed offsets compensate the typical IR drop (DT, microvolts; the module
 *    parameters charge_offset_uv / discharge_offset_uv override them at run
 *    time for calibration).
 *
 * It is an estimate, not coulomb counting.  Values are only read from the
 * cache in get_property(), so userspace polling never touches the PMIC.
 */
#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

/* MT6360 PMU registers (drivers/power/supply/mt6360_charger.c) */
#define MT6360_PMU_CHG_STAT		0x34A
#define MT6360_CHG_STAT_MASK		GENMASK(7, 6)
#define MT6360_PMU_FOD_STAT		0x3E7
#define MT6360_CHRDET_EXT_MASK		BIT(4)

#define RP4_BAT_SAMPLES			6
#define RP4_BAT_STEP			1	/* percent per poll */
/* mt6359-auxadc reports "scale" as full-scale millivolts of a 15-bit value */
#define RP4_BATADC_BITS			15

static unsigned int poll_ms = 10000;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "BATADC sampling period in ms (default 10000)");

/* calibration without a rebuild; -1 = use the DT value */
static int charge_offset_uv = -1;
module_param(charge_offset_uv, int, 0644);
MODULE_PARM_DESC(charge_offset_uv, "IR drop subtracted while charging, uV (-1 = DT)");
static int discharge_offset_uv = -1;
module_param(discharge_offset_uv, int, 0644);
MODULE_PARM_DESC(discharge_offset_uv, "IR drop added while discharging, uV (-1 = DT)");

struct rp4_bat {
	struct device *dev;
	struct iio_channel *vbat;
	struct regmap *chg;		/* MT6360 regmap, read only; NULL if absent */
	struct power_supply *bat_psy;
	struct power_supply *usb_psy;
	struct power_supply_battery_info *info;
	struct delayed_work work;
	struct mutex lock;

	int chg_offset_uv;
	int dischg_offset_uv;

	int samples[RP4_BAT_SAMPLES];
	int nsamples;
	int idx;

	int vbat_uv;		/* last sample */
	int vavg_uv;		/* average of the ring */
	int est;		/* capacity estimate from the average */
	int cap;		/* reported capacity, -1 = none yet */
	int status;
	bool online;
};

static int rp4_bat_read_uv(struct rp4_bat *bat, int *uv)
{
	int raw, num, den, type;
	s64 mv_x1000;

	type = iio_read_channel_scale(bat->vbat, &num, &den);
	if (type < 0)
		return type;
	if (iio_read_channel_raw(bat->vbat, &raw) < 0)
		return -EIO;

	/* scale = num / den millivolts at full scale (2^15) */
	if (type != IIO_VAL_FRACTIONAL)
		den = 1;
	mv_x1000 = (s64)raw * num * 1000;
	mv_x1000 = div_s64(mv_x1000, den);
	*uv = (int)(mv_x1000 >> RP4_BATADC_BITS);
	return 0;
}

static void rp4_bat_read_charger(struct rp4_bat *bat)
{
	unsigned int fod, stat;

	if (!bat->chg) {
		bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		return;
	}

	if (regmap_read(bat->chg, MT6360_PMU_FOD_STAT, &fod) ||
	    regmap_read(bat->chg, MT6360_PMU_CHG_STAT, &stat)) {
		bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
		return;
	}

	bat->online = !!(fod & MT6360_CHRDET_EXT_MASK);
	if (!bat->online) {
		bat->status = POWER_SUPPLY_STATUS_DISCHARGING;
		return;
	}

	switch (FIELD_GET(MT6360_CHG_STAT_MASK, stat)) {
	case 1:
		bat->status = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case 2:
		bat->status = POWER_SUPPLY_STATUS_FULL;
		break;
	case 0:
		bat->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	default:	/* 3 = charger fault */
		bat->status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	}
}

static int rp4_bat_estimate(struct rp4_bat *bat)
{
	int uv = bat->vavg_uv;
	int chg = READ_ONCE(charge_offset_uv), dis = READ_ONCE(discharge_offset_uv);

	if (bat->status == POWER_SUPPLY_STATUS_CHARGING)
		uv -= chg >= 0 ? chg : bat->chg_offset_uv;
	else if (bat->status == POWER_SUPPLY_STATUS_DISCHARGING)
		uv += dis >= 0 ? dis : bat->dischg_offset_uv;

	return clamp(power_supply_batinfo_ocv2cap(bat->info, uv, 25), 0, 100);
}

static void rp4_bat_push(struct rp4_bat *bat, int uv)
{
	s64 sum = 0;
	int i;

	bat->vbat_uv = uv;
	bat->samples[bat->idx] = uv;
	bat->idx = (bat->idx + 1) % RP4_BAT_SAMPLES;
	if (bat->nsamples < RP4_BAT_SAMPLES)
		bat->nsamples++;
	for (i = 0; i < bat->nsamples; i++)
		sum += bat->samples[i];
	bat->vavg_uv = div_s64(sum, bat->nsamples);
}

/* Move the reported value toward the estimate; see the header comment. */
static int rp4_bat_filter(struct rp4_bat *bat, int cap, int est)
{
	switch (bat->status) {
	case POWER_SUPPLY_STATUS_FULL:
		return min(cap + RP4_BAT_STEP, 100);
	case POWER_SUPPLY_STATUS_DISCHARGING:
		return est < cap ? max(cap - RP4_BAT_STEP, est) : cap;
	case POWER_SUPPLY_STATUS_CHARGING:
		return est > cap ? min(cap + RP4_BAT_STEP, est) : cap;
	default:
		if (est > cap)
			return min(cap + RP4_BAT_STEP, est);
		if (est < cap)
			return max(cap - RP4_BAT_STEP, est);
		return cap;
	}
}

static void rp4_bat_update(struct rp4_bat *bat, bool initial)
{
	int uv, old_status, old_cap, i, ret;
	bool old_online, changed;

	mutex_lock(&bat->lock);
	old_status = bat->status;
	old_online = bat->online;
	old_cap = bat->cap;

	rp4_bat_read_charger(bat);
	/* a plug/unplug shifts the terminal voltage: start the average over */
	if (!initial && bat->status != old_status)
		bat->nsamples = bat->idx = 0;

	for (i = 0; i < (initial ? RP4_BAT_SAMPLES : 1); i++) {
		ret = rp4_bat_read_uv(bat, &uv);
		if (ret) {
			dev_warn_ratelimited(bat->dev, "BATADC read failed: %d\n", ret);
			break;
		}
		rp4_bat_push(bat, uv);
	}

	if (bat->nsamples) {
		bat->est = rp4_bat_estimate(bat);
		if (bat->cap < 0)
			bat->cap = bat->est;
		else
			bat->cap = rp4_bat_filter(bat, bat->cap, bat->est);
	}

	changed = bat->cap != old_cap || bat->status != old_status ||
		  bat->online != old_online;
	mutex_unlock(&bat->lock);

	if (changed && !initial) {
		power_supply_changed(bat->bat_psy);
		if (bat->usb_psy && bat->online != old_online)
			power_supply_changed(bat->usb_psy);
	}
}

static void rp4_bat_work(struct work_struct *work)
{
	struct rp4_bat *bat = container_of(work, struct rp4_bat, work.work);

	rp4_bat_update(bat, false);
	schedule_delayed_work(&bat->work,
			      msecs_to_jiffies(clamp(poll_ms, 1000U, 600000U)));
}

static int rp4_bat_capacity_level(int cap)
{
	if (cap >= 100)
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	if (cap <= 3)
		return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
	if (cap <= 15)
		return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
}

static int rp4_bat_info_val(int v, union power_supply_propval *val)
{
	if (v < 0)
		return -ENODATA;
	val->intval = v;
	return 0;
}

static int rp4_bat_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct rp4_bat *bat = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&bat->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = bat->status;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (bat->cap < 0)
			ret = -ENODATA;
		else
			val->intval = bat->cap;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		if (bat->cap < 0)
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_UNKNOWN;
		else
			val->intval = rp4_bat_capacity_level(bat->cap);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!bat->vbat_uv)
			ret = -ENODATA;
		else
			val->intval = bat->vbat_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		if (!bat->nsamples)
			ret = -ENODATA;
		else
			val->intval = bat->vavg_uv;
		break;
	/* battery node values; -EINVAL in info = not given in the DT */
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		ret = rp4_bat_info_val(bat->info ? bat->info->charge_full_design_uah : -1, val);
		break;
	case POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN:
		ret = rp4_bat_info_val(bat->info ? bat->info->energy_full_design_uwh : -1, val);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		ret = rp4_bat_info_val(bat->info ? bat->info->voltage_min_design_uv : -1, val);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		ret = rp4_bat_info_val(bat->info ? bat->info->voltage_max_design_uv : -1, val);
		break;
	default:
		ret = -EINVAL;
	}
	mutex_unlock(&bat->lock);

	return ret;
}

static const enum power_supply_property rp4_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_ENERGY_FULL_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
};

static const struct power_supply_desc rp4_bat_desc = {
	.name		= "battery",
	.type		= POWER_SUPPLY_TYPE_BATTERY,
	.properties	= rp4_bat_props,
	.num_properties	= ARRAY_SIZE(rp4_bat_props),
	.get_property	= rp4_bat_get_property,
};

static int rp4_usb_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct rp4_bat *bat = power_supply_get_drvdata(psy);

	if (psp != POWER_SUPPLY_PROP_ONLINE)
		return -EINVAL;
	mutex_lock(&bat->lock);
	val->intval = bat->online;
	mutex_unlock(&bat->lock);
	return 0;
}

static const enum power_supply_property rp4_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

static const struct power_supply_desc rp4_usb_desc = {
	.name		= "rp4pro-usb",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= rp4_usb_props,
	.num_properties	= ARRAY_SIZE(rp4_usb_props),
	.get_property	= rp4_usb_get_property,
};

static void rp4_bat_put_dev(void *data)
{
	put_device(data);
}

static int rp4_bat_get_charger(struct rp4_bat *bat)
{
	struct device_node *np;
	struct i2c_client *client;
	int ret;

	np = of_parse_phandle(bat->dev->of_node, "retroid,charger", 0);
	if (!np)
		return 0;	/* status unknown, capacity still works */

	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return dev_err_probe(bat->dev, -EPROBE_DEFER,
				     "MT6360 not registered yet\n");
	ret = devm_add_action_or_reset(bat->dev, rp4_bat_put_dev, &client->dev);
	if (ret)
		return ret;

	bat->chg = dev_get_regmap(&client->dev, NULL);
	if (!bat->chg)
		return dev_err_probe(bat->dev, -EPROBE_DEFER,
				     "MT6360 regmap not ready\n");
	return 0;
}

static void rp4_bat_cancel(void *data)
{
	struct rp4_bat *bat = data;

	cancel_delayed_work_sync(&bat->work);
}

static int rp4_bat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config cfg = {};
	struct rp4_bat *bat;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;
	bat->dev = dev;
	bat->cap = -1;
	bat->status = POWER_SUPPLY_STATUS_UNKNOWN;
	mutex_init(&bat->lock);
	INIT_DELAYED_WORK(&bat->work, rp4_bat_work);

	bat->vbat = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(bat->vbat))
		return dev_err_probe(dev, PTR_ERR(bat->vbat),
				     "no vbat (MT6359 BATADC) channel\n");

	ret = rp4_bat_get_charger(bat);
	if (ret)
		return ret;

	of_property_read_u32(dev->of_node, "retroid,charge-offset-microvolt",
			     &bat->chg_offset_uv);
	of_property_read_u32(dev->of_node, "retroid,discharge-offset-microvolt",
			     &bat->dischg_offset_uv);

	cfg.drv_data = bat;
	cfg.fwnode = dev_fwnode(dev);

	if (bat->chg) {
		bat->usb_psy = devm_power_supply_register(dev, &rp4_usb_desc, &cfg);
		if (IS_ERR(bat->usb_psy))
			return dev_err_probe(dev, PTR_ERR(bat->usb_psy),
					     "cannot register the usb supply\n");
	}

	/* the battery node (monitored-battery) is read after registration */
	bat->bat_psy = devm_power_supply_register(dev, &rp4_bat_desc, &cfg);
	if (IS_ERR(bat->bat_psy))
		return dev_err_probe(dev, PTR_ERR(bat->bat_psy),
				     "cannot register the battery supply\n");

	ret = power_supply_get_battery_info(bat->bat_psy, &bat->info);
	if (ret)
		return dev_err_probe(dev, ret, "no monitored-battery node\n");
	if (!bat->info->ocv_table[0])
		return dev_err_probe(dev, -EINVAL,
				     "monitored-battery has no ocv-capacity-table-0\n");

	ret = devm_add_action_or_reset(dev, rp4_bat_cancel, bat);
	if (ret)
		return ret;

	rp4_bat_update(bat, true);
	dev_info(dev, "%d mV avg, estimate %d%%, %s, charger %s\n",
		 bat->vavg_uv / 1000, bat->cap,
		 bat->online ? "external power" : "on battery",
		 bat->chg ? "MT6360 (read only)" : "none");
	power_supply_changed(bat->bat_psy);
	schedule_delayed_work(&bat->work, msecs_to_jiffies(poll_ms));
	return 0;
}

static const struct of_device_id rp4_bat_of_match[] = {
	{ .compatible = "retroid,rp4pro-adc-battery" },
	{}
};
MODULE_DEVICE_TABLE(of, rp4_bat_of_match);

static struct platform_driver rp4_bat_driver = {
	.driver = {
		.name = "rp4pro-adc-battery",
		.of_match_table = rp4_bat_of_match,
	},
	.probe = rp4_bat_probe,
};
module_platform_driver(rp4_bat_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro battery capacity from the MT6359 BATADC");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
