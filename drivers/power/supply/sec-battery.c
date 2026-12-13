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

/* DS sec_battery_ttf.h:23-27 slope triple: fg_current mA, soc 0-1000, time s */
struct sec_cv_slope {
	int fg_current;
	int soc;
	int time;
};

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
	case POWER_SUPPLY_PROP_TEMP:
		return sec_bat_fg_get(bat, psp, val);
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
		/* charger psy absent (name lookup -EAGAIN): fall back to FG
		 * STATUS (cached current sign) instead of erroring UPower.
		 * Other charger errors propagate (charger stays authoritative).
		 */
		ret = sec_bat_chg_get(bat, psp, val);
		if (ret == -EAGAIN)
			return sec_bat_fg_get(bat, psp, val);
		return ret;
	case POWER_SUPPLY_PROP_HEALTH:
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

	psy_cfg.drv_data = bat;
	bat->psy_bat = devm_power_supply_register(&pdev->dev,
						  &sec_battery_desc, &psy_cfg);
	if (IS_ERR(bat->psy_bat))
		return dev_err_probe(&pdev->dev, PTR_ERR(bat->psy_bat),
				     "failed to register battery psy\n");

	platform_set_drvdata(pdev, bat);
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

static struct platform_driver sec_battery_driver = {
	.driver = {
		.name = "sec-battery",
		.of_match_table = sec_battery_match_table,
	},
	.probe = sec_battery_probe,
};
module_platform_driver(sec_battery_driver);

MODULE_DESCRIPTION("Samsung sec-battery hub (s2mu106 fg + charger)");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
