// SPDX-License-Identifier: GPL-2.0
/*
 * sec_battery hub - Samsung "battery" power_supply aggregating the
 * S2MU106 fuel gauge and charger.
 *
 * Mainline port of downstream drivers/battery_v2/sec_battery.c
 * (8970 lines: cable/USB-PD policy, AFC, step/SWELLING, sysfs, ADC
 * temp tables). Only the hub itself is ported: capacity/voltage/
 * current/temp pass through to the fuel gauge, charge control
 * forwards to the charger. Cable detection stays with the Type-C
 * port driver; charge limits come from DT defaults below.
 *
 * ponytail: direct-charge (sec-direct-charger / PCA9468 on A71) is
 * deferred - every property call tries the direct charger first and
 * falls back to the main s2mu106-charger until it appears. No SMB5
 * (unused on A71). Add direct-charge policy when that psy exists.
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/iio/consumer.h>
#include <linux/workqueue.h>

/* DS sec_battery_ttf.h:23-27 slope triple: fg_current mA, soc 0-1000, time s */
struct sec_cv_slope {
	int fg_current;
	int soc;
	int time;
};

#define SEC_BAT_THERMAL_POLL_MS	10000
static void sec_bat_thermal_work(struct work_struct *work);

struct sec_battery_data {
	struct device *dev;
	struct power_supply *psy_bat;

	const char *fuelgauge_name;
	const char *main_charger_name;
	const char *direct_charger_name;

	int float_voltage_mv;
	int input_limit_ma;
	int charging_limit_ma;
	int technology;
	int cable_type;

	struct sec_cv_slope *cv_data;
	int cv_data_length;
	unsigned int ttf_capacity;
	struct iio_channel *iio_temp;
	struct delayed_work thermal_work;
	bool thermal_stopping;
	int swell_block_deci, swell_recov_deci;
	int temp_high_deci, temp_high_recov_deci;
	int temp_low_deci, temp_low_recov_deci;
	bool swelling_latched, overheat_latched, cold_latched;
	bool thermal_inhibited, user_inhibited;
};

static struct power_supply *sec_bat_fg(struct sec_battery_data *bat)
{
	return power_supply_get_by_name(bat->fuelgauge_name);
}

/*
 * Deferred direct-charge: prefer sec-direct-charger when it has
 * registered, otherwise drive the main charger directly.
 */
static struct power_supply *sec_bat_charger(struct sec_battery_data *bat)
{
	struct power_supply *psy;

	psy = power_supply_get_by_name(bat->direct_charger_name);
	if (psy)
		return psy;
	return power_supply_get_by_name(bat->main_charger_name);
}

static int sec_bat_fg_get(struct sec_battery_data *bat,
			  enum power_supply_property psp,
			  union power_supply_propval *val)
{
	struct power_supply *fg = sec_bat_fg(bat);

	if (!fg)
		return -EAGAIN;
	return power_supply_get_property(fg, psp, val);
}

static int sec_bat_chg_get(struct sec_battery_data *bat,
			   enum power_supply_property psp,
			   union power_supply_propval *val)
{
	struct power_supply *chg = sec_bat_charger(bat);

	if (!chg)
		return -EAGAIN;
	return power_supply_get_property(chg, psp, val);
}

static int sec_bat_chg_set(struct sec_battery_data *bat,
			   enum power_supply_property psp,
			   const union power_supply_propval *val)
{
	struct power_supply *chg = sec_bat_charger(bat);

	if (!chg)
		return -EAGAIN;
	return power_supply_set_property(chg, psp, val);
}

static enum power_supply_property sec_battery_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_TIME_TO_FULL_NOW,
};

/*
 * ponytail: simplified DS sec_calc_ttf (sec_battery_ttf.c:16-64) +
 * ttf_display gate (:330-341), recomputed per get - no worker/cache.
 * Add caching only if polling cost is shown. Guards DS lacks:
 * bracket/interp out-of-range and zero denom (DS reads OOB),
 * s64 CC math (DS int order can overflow at small currents).
 * Returns seconds (>=60), or -ENODATA (ML core convention,
 * bq27xxx/rn5t618): never the DS -1 leak.
 */
static int sec_bat_calc_ttf(struct sec_battery_data *bat, int soc, int curr_ma)
{
	struct sec_cv_slope *cv = bat->cv_data;
	int i, j, cc_time = 0, cv_time = 0;

	if (!cv || !bat->cv_data_length || curr_ma <= 0 || !bat->ttf_capacity)
		return -ENODATA;

	for (i = 0; i < bat->cv_data_length; i++)
		if (curr_ma >= cv[i].fg_current)
			break;
	if (i >= bat->cv_data_length)
		i = bat->cv_data_length - 1;

	if (cv[i].soc < soc) {	/* CV: interp between bracketing slopes */
		for (j = 0; j < bat->cv_data_length; j++)
			if (soc <= cv[j].soc)
				break;
		if (j == 0 || j >= bat->cv_data_length ||
		    cv[j].soc == cv[j - 1].soc)
			cv_time = cv[j < bat->cv_data_length ? j :
				     bat->cv_data_length - 1].time;
		else
			cv_time = ((cv[j - 1].time - cv[j].time) *
				   (cv[j].soc - soc) /
				   (cv[j].soc - cv[j - 1].soc)) + cv[j].time;
	} else {		/* CC: linear charge to CV entry */
		cv_time = cv[i].time;
		cc_time = (int)((s64)bat->ttf_capacity * (cv[i].soc - soc) * 3600 /
				((s64)curr_ma * 1000));
		if (cc_time < 0)
			cc_time = 0;
	}

	if (cv_time + cc_time < 0)
		return 60;
	return cv_time + cc_time + 60;
}

/* Stock sec_bat_temperature_check + sec_bat_swelling_check
 * (sec_battery.c:2403-2746,:2107-2256): cell NTC PM6150L ADC5
 * BAT_THERM (thermal_source=ADC), NOT FG temp (JEITA sensor).
 * Ponytail: 10s poll like charger JEITA; no suspend wakeup
 * until overheat-in-suspend demonstrated. Read error keeps
 * latches (stock zeroes temp = fail-open; deliberate). */

static int sec_bat_cell_temp_deci(struct sec_battery_data *bat, int *out_deci)
{
	int mc, ret;

	if (!bat->iio_temp)
		return -ENODEV;
	ret = iio_read_channel_processed(bat->iio_temp, &mc);
	if (ret)
		return ret;
	*out_deci = mc / 100;
	return 0;
}

static void sec_bat_thermal_work(struct work_struct *work)
{
	struct sec_battery_data *bat =
		container_of(work, struct sec_battery_data, thermal_work.work);
	union power_supply_propval val = {};
	bool stop, changed = false;
	int temp, ret;

	ret = sec_bat_cell_temp_deci(bat, &temp);
	if (ret) {
		dev_warn_ratelimited(bat->dev, "cell temp read err %d\n", ret);
		goto resched;
	}
	if (temp >= bat->temp_high_deci && !bat->overheat_latched) {
		bat->overheat_latched = true; changed = true;
		dev_warn_ratelimited(bat->dev,
			"thermal stop overheat temp=%d\n", temp);
	} else if (temp <= bat->temp_high_recov_deci && bat->overheat_latched) {
		bat->overheat_latched = false; changed = true;
		dev_warn_ratelimited(bat->dev,
			"thermal recover overheat temp=%d\n", temp);
	}
	if (temp >= bat->swell_block_deci && !bat->swelling_latched) {
		bat->swelling_latched = true; changed = true;
		dev_warn_ratelimited(bat->dev,
			"thermal stop swelling temp=%d\n", temp);
	} else if (temp <= bat->swell_recov_deci && bat->swelling_latched) {
		bat->swelling_latched = false; changed = true;
		dev_warn_ratelimited(bat->dev,
			"thermal recover swelling temp=%d\n", temp);
	}
	if (temp <= bat->temp_low_deci && !bat->cold_latched) {
		bat->cold_latched = true; changed = true;
		dev_warn_ratelimited(bat->dev,
			"thermal stop cold temp=%d\n", temp);
	} else if (temp >= bat->temp_low_recov_deci && bat->cold_latched) {
		bat->cold_latched = false; changed = true;
		dev_warn_ratelimited(bat->dev,
			"thermal recover cold temp=%d\n", temp);
	}
	stop = bat->overheat_latched || bat->swelling_latched || bat->cold_latched;
	/* reassert every poll: user AUTO writes must not undo a stop */
	if (stop) {
		val.intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		ret = sec_bat_chg_set(bat, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
		if (!ret)
			bat->thermal_inhibited = true;
		else
			dev_warn_ratelimited(bat->dev,
				"thermal inhibit set err %d\n", ret);
	} else if (bat->thermal_inhibited && !bat->user_inhibited) {
		val.intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		ret = sec_bat_chg_set(bat, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &val);
		if (!ret)
			bat->thermal_inhibited = false;
		else
			dev_warn_ratelimited(bat->dev,
				"thermal inhibit clear err %d\n", ret);
	}
	if (changed)
		power_supply_changed(bat->psy_bat);
resched:
	if (!bat->thermal_stopping)
		schedule_delayed_work(&bat->thermal_work,
			msecs_to_jiffies(SEC_BAT_THERMAL_POLL_MS));
}

static int sec_battery_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct sec_battery_data *bat = power_supply_get_drvdata(psy);
	union power_supply_propval v;
	int ret, soc;

	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		ret = sec_bat_fg_get(bat, psp, val);
		if (ret == -EAGAIN) {
			val->intval = 1; /* pack present, FG not probed yet */
			return 0;
		}
		return ret;
	case POWER_SUPPLY_PROP_CAPACITY:
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
	case POWER_SUPPLY_PROP_CURRENT_AVG:
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		return sec_bat_fg_get(bat, psp, val);
	case POWER_SUPPLY_PROP_TEMP: {
		int temp;

		if (!sec_bat_cell_temp_deci(bat, &temp)) {
			val->intval = temp;
			return 0;
		}
		return sec_bat_fg_get(bat, psp, val);
	}
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = sec_bat_fg_get(bat, POWER_SUPPLY_PROP_CURRENT_AVG, val);
		if (ret != -EAGAIN)
			return ret;
		return sec_bat_chg_get(bat, psp, val);
	case POWER_SUPPLY_PROP_ONLINE:
		ret = sec_bat_chg_get(bat, POWER_SUPPLY_PROP_STATUS, &v);
		if (ret == -EAGAIN) {
			val->intval = 0;
			return 0;
		}
		if (ret < 0)
			return ret;
		val->intval = v.intval == POWER_SUPPLY_STATUS_CHARGING ||
			      v.intval == POWER_SUPPLY_STATUS_FULL;
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		if (bat->swelling_latched || bat->overheat_latched || bat->cold_latched) {
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
			return 0;
		}
		/* charger psy absent (name lookup -EAGAIN): fall back to FG
		 * STATUS (cached current sign) instead of erroring UPower.
		 * Other charger errors propagate (charger stays authoritative).
		 */
		ret = sec_bat_chg_get(bat, psp, val);
		if (ret == -EAGAIN)
			return sec_bat_fg_get(bat, psp, val);
		return ret;
	case POWER_SUPPLY_PROP_HEALTH:
		if (bat->cold_latched && !bat->overheat_latched) {
			val->intval = POWER_SUPPLY_HEALTH_COLD;
			return 0;
		}
		if (bat->overheat_latched) {
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
			return 0;
		}
		return sec_bat_chg_get(bat, psp, val);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return sec_bat_chg_get(bat, psp, val);
	case POWER_SUPPLY_PROP_TIME_TO_FULL_NOW:
		/* DS ttf_display gate: cap==100 or not charging -> 0.
		 * Engine input soc: FG CAPACITY % x10 (DS dynamic 0-1000
		 * scale; FG raw_capacity is driver-private, its CAPACITY
		 * get sets it as a side effect). Current: charger
		 * CURRENT_NOW setpoint (min(aicr, fast), uA -> mA), not
		 * FG CURRENT_AVG (DS avg is log-only, sec_battery_ttf.c:58).
		 */
		ret = sec_bat_fg_get(bat, POWER_SUPPLY_PROP_CAPACITY, val);
		if (ret)
			return ret;
		if (val->intval >= 100) {
			val->intval = 0;
			return 0;
		}
		if (bat->swelling_latched || bat->overheat_latched || bat->cold_latched) {
			val->intval = 0;
			return 0;
		}
		soc = val->intval * 10;
		ret = sec_bat_chg_get(bat, POWER_SUPPLY_PROP_STATUS, &v);
		if (ret)
			return ret;
		if (v.intval != POWER_SUPPLY_STATUS_CHARGING &&
		    v.intval != POWER_SUPPLY_STATUS_FULL) {
			val->intval = 0;
			return 0;
		}
		ret = sec_bat_chg_get(bat, POWER_SUPPLY_PROP_CURRENT_NOW, &v);
		if (ret)
			return ret;
		ret = sec_bat_calc_ttf(bat, soc, v.intval / 1000);
		if (ret < 0)
			return ret;
		val->intval = ret;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		ret = sec_bat_chg_get(bat, psp, val);
		if (ret == -EAGAIN) {
			val->intval = bat->input_limit_ma * 1000;
			return 0;
		}
		return ret;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sec_bat_chg_get(bat, psp, val);
		if (ret == -EAGAIN) {
			val->intval = bat->input_limit_ma * 1000;
			return 0;
		}
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sec_bat_chg_get(bat, psp, val);
		if (ret == -EAGAIN) {
			val->intval = bat->charging_limit_ma * 1000;
			return 0;
		}
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		ret = sec_bat_chg_get(bat,
				      POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
				      val);
		if (ret == -EAGAIN) {
			val->intval = bat->charging_limit_ma * 1000;
			return 0;
		}
		return ret;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = sec_bat_chg_get(bat, psp, val);
		if (ret == -EAGAIN) {
			val->intval = bat->float_voltage_mv * 1000;
			return 0;
		}
		return ret;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = bat->technology;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		ret = sec_bat_chg_get(bat, psp, &v);
		if (ret == -EAGAIN) {
			val->intval = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
			return 0;
		}
		if (ret < 0)
			return ret;
		val->intval = v.intval;
		return 0;
	default:
		return -EINVAL;
	}
}

static int sec_battery_set_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct sec_battery_data *bat = power_supply_get_drvdata(psy);
	union power_supply_propval v;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* Thermal latch owns AUTO while latched: reject user AUTO
		 * (worker reasserts INHIBIT every poll anyway). User
		 * INHIBIT is tracked so latch recovery won't undo it. */
		if ((bat->overheat_latched || bat->swelling_latched || bat->cold_latched) &&
		    val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
			return -EBUSY;
		bat->user_inhibited =
			val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE ||
			val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE_AWAKE;
		/* charger maps behaviour to SEC_BAT_CHG_MODE_* */
		v = *val;
		ret = sec_bat_chg_set(bat, psp, &v);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		bat->input_limit_ma = val->intval / 1000;
		ret = sec_bat_chg_set(bat, POWER_SUPPLY_PROP_CURRENT_MAX, val);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		bat->charging_limit_ma = val->intval / 1000;
		ret = sec_bat_chg_set(bat, POWER_SUPPLY_PROP_CURRENT_NOW, val);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		bat->float_voltage_mv = val->intval / 1000;
		ret = sec_bat_chg_set(bat, psp, val);
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		/* downstream cable-type channel to the charger */
		bat->cable_type = val->intval;
		ret = sec_bat_chg_set(bat, psp, val);
		break;
	default:
		return -EINVAL;
	}
	if (!ret)
		power_supply_changed(bat->psy_bat);
	return ret;
}

static void sec_battery_parse_dt(struct platform_device *pdev,
				 struct sec_battery_data *bat)
{
	struct device_node *np = pdev->dev.of_node;
	const char *name;
	u32 val;

	bat->fuelgauge_name = "s2mu106-fuelgauge";
	if (np && !of_property_read_string(np, "battery,fuelgauge_name", &name))
		bat->fuelgauge_name = name;

	bat->main_charger_name = "s2mu106-charger";
	if (np && !of_property_read_string(np, "battery,main_charger_name", &name))
		bat->main_charger_name = name;

	bat->direct_charger_name = "sec-direct-charger";
	if (np && !of_property_read_string(np, "battery,charger_name", &name))
		bat->direct_charger_name = name;

	bat->float_voltage_mv = 4350;
	if (np && !of_property_read_u32(np, "battery,chg_float_voltage", &val))
		bat->float_voltage_mv = val;

	bat->input_limit_ma = 1000;
	if (np && !of_property_read_u32(np, "battery,chg_input_limit_current", &val))
		bat->input_limit_ma = val;

	bat->charging_limit_ma = 1800;
	if (np && !of_property_read_u32(np, "battery,chg_charging_limit_current", &val))
		bat->charging_limit_ma = val;

	bat->technology = POWER_SUPPLY_TECHNOLOGY_LION;
	if (np && !of_property_read_u32(np, "battery,technology", &val))
		bat->technology = val;

	bat->ttf_capacity = 0;
	if (np && !of_property_read_u32(np, "battery,ttf_capacity", &val))
		bat->ttf_capacity = val;

	bat->swell_block_deci = 410;
	if (np && !of_property_read_u32(np, "battery,swelling_high_temp_block", &val))
		bat->swell_block_deci = val;

	bat->swell_recov_deci = 390;
	if (np && !of_property_read_u32(np, "battery,swelling_high_temp_recov", &val))
		bat->swell_recov_deci = val;

	bat->temp_high_deci = 500;
	if (np && !of_property_read_u32(np, "battery,temp_high_threshold_normal", &val))
		bat->temp_high_deci = val;

	bat->temp_high_recov_deci = 480;
	if (np && !of_property_read_u32(np, "battery,temp_high_recovery_normal", &val))
		bat->temp_high_recov_deci = val;

	bat->temp_low_deci = 0;
	if (np && !of_property_read_u32(np, "battery,temp_low_threshold_normal", &val))
		bat->temp_low_deci = val;

	bat->temp_low_recov_deci = 20;
	if (np && !of_property_read_u32(np, "battery,temp_low_recovery_normal", &val))
		bat->temp_low_recov_deci = val;

	bat->cv_data = NULL;
	bat->cv_data_length = 0;
	if (np) {
		int sz = of_property_count_u32_elems(np, "battery,cv_data");

		if (sz >= 3) {
			bat->cv_data_length = sz / 3;
			bat->cv_data = devm_kzalloc(&pdev->dev,
				bat->cv_data_length * sizeof(*bat->cv_data),
				GFP_KERNEL);
			if (!bat->cv_data ||
			    of_property_read_u32_array(np, "battery,cv_data",
					(u32 *)bat->cv_data,
					bat->cv_data_length * 3)) {
				bat->cv_data = NULL;
				bat->cv_data_length = 0;
			}
		}
	}
}

static int sec_battery_is_writeable(struct power_supply *psy,
				    enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

static const struct power_supply_desc sec_battery_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = sec_battery_props,
	.num_properties = ARRAY_SIZE(sec_battery_props),
	.get_property = sec_battery_get_property,
	.set_property = sec_battery_set_property,
	.property_is_writeable = sec_battery_is_writeable,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
		BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
		BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE_AWAKE),
};

static int sec_battery_probe(struct platform_device *pdev)
{
	struct sec_battery_data *bat;
	struct power_supply_config psy_cfg = {};

	bat = devm_kzalloc(&pdev->dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = &pdev->dev;
	sec_battery_parse_dt(pdev, bat);

	/* Single-threaded get: no devm_iio_channel_get from worker/sysfs.
	 * -EPROBE_DEFER propagates (ADC5 not probed yet); -ENODEV (old
	 * DTB without adc-temp) continues with FG TEMP fallback. */
	bat->iio_temp = devm_iio_channel_get(&pdev->dev, "adc-temp");
	if (PTR_ERR(bat->iio_temp) == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (IS_ERR(bat->iio_temp)) {
		dev_warn(&pdev->dev, "no adc-temp channel (%ld), thermal stops disabled\n",
			 PTR_ERR(bat->iio_temp));
		bat->iio_temp = NULL;
	}
	INIT_DELAYED_WORK(&bat->thermal_work, sec_bat_thermal_work);

	psy_cfg.drv_data = bat;
	bat->psy_bat = devm_power_supply_register(&pdev->dev,
						  &sec_battery_desc, &psy_cfg);
	if (IS_ERR(bat->psy_bat))
		return dev_err_probe(&pdev->dev, PTR_ERR(bat->psy_bat),
				     "failed to register battery psy\n");

	platform_set_drvdata(pdev, bat);
	schedule_delayed_work(&bat->thermal_work,
		msecs_to_jiffies(SEC_BAT_THERMAL_POLL_MS));
	dev_info(&pdev->dev, "sec-battery hub: fg=%s main=%s direct=%s (deferred)\n",
		 bat->fuelgauge_name, bat->main_charger_name,
		 bat->direct_charger_name);
	return 0;
}

static const struct of_device_id sec_battery_match_table[] = {
	{ .compatible = "samsung,sec-battery", },
	{ }
};
MODULE_DEVICE_TABLE(of, sec_battery_match_table);

static void sec_battery_remove(struct platform_device *pdev)
{
	struct sec_battery_data *bat = platform_get_drvdata(pdev);

	bat->thermal_stopping = true;
	cancel_delayed_work_sync(&bat->thermal_work);
}

static struct platform_driver sec_battery_driver = {
	.driver = {
		.name = "sec-battery",
		.of_match_table = sec_battery_match_table,
	},
	.probe = sec_battery_probe,
	.remove = sec_battery_remove,
};
module_platform_driver(sec_battery_driver);

MODULE_DESCRIPTION("Samsung sec-battery hub (s2mu106 fg + charger)");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
