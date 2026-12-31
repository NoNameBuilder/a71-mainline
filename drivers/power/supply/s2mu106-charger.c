// SPDX-License-Identifier: GPL-2.0
/*
 * s2mu106_charger.c - S2MU106 Charger Driver
 *
 * Copyright (C) 2016 Samsung Electronics Co.Ltd
 *
 * Mainline port: platform child of the s2mu106 MFD (@0x3D parent
 * client, drivers/mfd/s2mu106.c), no MUIC/CCIC/wireless-tx/
 * factory-mode helpers. Currents in mA and float voltage in mV
 * internally (downstream units); power_supply properties use uA/uV.
 * The charger polls status through workqueues; CTRL0 mode bits are
 * written directly.
 */
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/mfd/samsung/s2mu106.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define MASK(width, shift)	(((0x1 << (width)) - 1) << shift)
#define ENABLE	1
#define DISABLE	0

/* downstream sec_charging_common.h subset */
#define SEC_BATTERY_CABLE_NONE	1
#define SEC_BATTERY_CABLE_PDIC	19

#define SEC_BAT_CHG_MODE_CHARGING		0
#define SEC_BAT_CHG_MODE_CHARGING_OFF	1
#define SEC_BAT_CHG_MODE_BUCK_OFF		2

#define is_wireless_type(c) (((c) >= 10 && (c) <= 16) || (c) == 27 || (c) == 28 || (c) == 34 || (c) == 35 || (c) == 37)
#define is_nocharge_type(c) ((c) == SEC_BATTERY_CABLE_NONE || (c) == 0)

#define S2MU106_REG_PMICID		0xF5
#define S2MU106_CHG_STATUS0		0x0E
#define S2MU106_CHG_STATUS1		0x0F
#define S2MU106_CHG_STATUS2		0x10
#define S2MU106_CHG_STATUS3		0x11
#define S2MU106_CHG_CTRL0		0x18
#define S2MU106_CHG_CTRL1		0x19
#define S2MU106_CHG_CTRL2		0x1A
#define S2MU106_CHG_CTRL3		0x1B
#define S2MU106_CHG_CTRL5		0x1D
#define S2MU106_CHG_CTRL7		0x1F
#define S2MU106_CHG_CTRL8		0x20
#define S2MU106_CHG_CTRL9		0x21
#define S2MU106_CHG_CTRL10		0x22
#define S2MU106_CHG_CTRL12		0x24
#define S2MU106_CHG_CTRL13		0x25
#define S2MU106_CHG_CTRL14		0x26

#define REG_MODE_MASK		MASK(4, 0)
#define REG_MODE_BUCK		BIT(0)
#define REG_MODE_CHG		BIT(1)
#define REG_MODE_OTG		BIT(2)
#define REG_MODE_OTG_BOOST	(REG_MODE_OTG | REG_MODE_CHG)

#define CHGIN_STATUS_MASK	MASK(3, 0)
#define BAT_STATUS_MASK		MASK(3, 1)
#define DET_BAT_STATUS_MASK	BIT(0)

/* STATUS1 fault field. DN s2mu106_charger.h:119-126. */
#define CHG_FAULT_STATUS_SHIFT	4
#define CHG_FAULT_STATUS_MASK	MASK(4, 4)
#define CHG_STATUS_WD_SUSPEND	1
#define CHG_STATUS_WD_RST	2

#define INPUT_CURRENT_LIMIT_MASK	MASK(7, 0)
#define FAST_CHARGING_CURRENT_MASK	MASK(6, 0)
#define SET_VF_VBAT_MASK		MASK(7, 0)
#define FIRST_TOPOFF_CURRENT_MASK	MASK(4, 4)
#define SET_OTG_OCP_MASK		MASK(2, 2)
#define SET_TX_OCP_SHIFT		0
#define SET_BAT_OCP_MASK		MASK(3, 0)
#define TOP_OFF_TIME_MASK		MASK(3, 0)
#define WDT_TIME_MASK			MASK(3, 1)
#define WDT_CLR_MASK			BIT(0)
#define SET_EN_WDT_MASK			BIT(4)
#define SET_EN_WDT_AP_RESET_MASK	BIT(5)

/* Watchdog timer encoding: 80s=5, 90s=6, 100s=7. */
#define S2MU106_WDT_TIMER_80s		5
#define S2MU106_TOPOFF_TIMER_90m	6
#define S2MU106_FC_CHG_TIMER_16hr	7
#define S2MU106_SET_OTG_TX_OCP_1200mA	2
#define S2MU106_SET_OTG_TX_OCP_1500mA	3
#define S2MU106_SET_BAT_OCP_5500mA	4
#define SLOW_CHARGING_CURRENT_STANDARD	400

struct s2mu106_charger_data {
	struct i2c_client *i2c;
	struct mutex lock;

	struct power_supply *psy_chg;
	struct power_supply *psy_otg;
	struct power_supply *psy_fg;

	int input_current;	/* mA */
	int charging_current;
	int topoff_current;
	int cable_type;		/* sec_battery_cable */
	int charge_mode;	/* SEC_BAT_CHG_MODE_* */
	int float_voltage;	/* mV */
	bool is_charging;
	bool otg_on;
	bool flash_active;
	unsigned char reg_0x9E;
	struct delayed_work wdt_work;
	struct delayed_work jeita_work;
	bool wdt_stopping;
	bool jeita_stopping;
	bool jeita_tapered;
};

static char *s2mu106_supplied_to[] = { "battery", };

/* s2mu106_read_reg/write_reg/update_reg: MFD core exports
 * (drivers/mfd/s2mu106.c), same signatures, locked on the shared
 * parent @0x3D client. Local copies deleted.
 */
static int s2mu106_set_mode(struct s2mu106_charger_data *charger, u8 mode)
{
	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL0, mode,
				  REG_MODE_MASK);
}

static int s2mu106_enable_charger_switch(struct s2mu106_charger_data *charger,
					 int onoff)
{
	int ret;

	if (charger->flash_active)
		return 0;

	if (charger->otg_on)
		return s2mu106_set_mode(charger, REG_MODE_OTG_BOOST);

	if (onoff > 0) {
		ret = s2mu106_set_mode(charger, REG_MODE_CHG | REG_MODE_BUCK);
		if (ret)
			return ret;
		/* timer fault set 16hr (max) */
		return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL13,
					  S2MU106_FC_CHG_TIMER_16hr << 3,
					  MASK(3, 3));
	}

	return s2mu106_set_mode(charger, REG_MODE_BUCK);
}

static int s2mu106_set_flash_mode(struct s2mu106_charger_data *charger,
				  bool enable)
{
	u8 mode;
	int ret;

	mutex_lock(&charger->lock);
	if (charger->flash_active == enable) {
		mutex_unlock(&charger->lock);
		return 0;
	}

	if (enable) {
		ret = s2mu106_update_reg(charger->i2c, 0x3A, 0x03, 0x03);
		if (ret)
			goto out;
		usleep_range(1000, 1100);
		ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL0, 0,
					 REG_MODE_MASK);
		if (ret)
			goto out;
		ret = s2mu106_update_reg(charger->i2c, 0x3A, 0x01, 0x03);
		if (ret)
			goto out;
		charger->flash_active = true;
	} else {
		ret = s2mu106_update_reg(charger->i2c, 0x3A, 0x01, 0x03);
		if (ret)
			goto out;
		if (charger->otg_on)
			mode = REG_MODE_OTG_BOOST;
		else
			mode = REG_MODE_BUCK |
			       (charger->is_charging ? REG_MODE_CHG : 0);
		ret = s2mu106_set_mode(charger, mode);
		if (ret)
			goto out;
		charger->flash_active = false;
	}
out:
	mutex_unlock(&charger->lock);
	return ret;
}

static int s2mu106_set_chgin_input_current(struct s2mu106_charger_data *charger,
					   int input_current)
{
	u8 data;

	if (input_current <= 100)
		data = 0x02;
	else if (input_current >= 3000)
		data = 0x76;
	else
		data = (input_current - 50) / 25;

	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL1, data,
				  INPUT_CURRENT_LIMIT_MASK);
}

static int s2mu106_set_wcin_input_current(struct s2mu106_charger_data *charger,
					  int input_current)
{
	u8 data;

	if (input_current <= 100)
		data = 0x02;
	else if (input_current >= 2000)
		data = 0x4E;
	else
		data = ((input_current - 125) / 25) + 3;

	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL2, data,
				  INPUT_CURRENT_LIMIT_MASK);
}

static int s2mu106_set_input_current_limit(struct s2mu106_charger_data *charger,
					   int input_current)
{
	if (is_wireless_type(charger->cable_type))
		return s2mu106_set_wcin_input_current(charger, input_current);

	return s2mu106_set_chgin_input_current(charger, input_current);
}

static int s2mu106_get_input_current_limit(struct s2mu106_charger_data *charger)
{
	u8 reg = is_wireless_type(charger->cable_type) ?
		S2MU106_CHG_CTRL2 : S2MU106_CHG_CTRL1;
	u8 data;
	int ret, input_current;

	ret = s2mu106_read_reg(charger->i2c, reg, &data);
	if (ret < 0)
		return ret;
	data &= INPUT_CURRENT_LIMIT_MASK;

	if (is_wireless_type(charger->cable_type)) {
		if (data > 0x4E)
			data = 0x4E;
		input_current = ((data - 3) * 25) + 125;
	} else {
		if (data > 0x76)
			data = 0x76;
		input_current = (data * 25) + 50;
	}
	return input_current;
}

static int s2mu106_set_fast_charging_current(struct s2mu106_charger_data *charger,
					     int charging_current)
{
	u8 data;

	if (charging_current <= 100)
		data = 0x01;
	else if (charging_current <= 3200)
		data = (charging_current / 50) - 1;
	else
		data = 0x3D;

	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL7, data,
				  FAST_CHARGING_CURRENT_MASK);
}

static int s2mu106_get_fast_charging_current(struct s2mu106_charger_data *charger)
{
	u8 data;
	int ret;

	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL7, &data);
	if (ret < 0)
		return ret;
	data &= FAST_CHARGING_CURRENT_MASK;
	if (data > 0x3F)
		data = 0x3F;
	return (data + 1) * 50;
}

static int s2mu106_set_topoff_current(struct s2mu106_charger_data *charger,
				      int eoc_1st_2nd, int current_limit)
{
	int data;

	if (current_limit <= 100)
		data = 0;
	else if (current_limit <= 475)
		data = (current_limit - 100) / 25;
	else
		data = 0x0F;

	if (eoc_1st_2nd == 1)
		return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL10,
					  data << 4, FIRST_TOPOFF_CURRENT_MASK);

	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL10, data,
				  MASK(4, 0));
}

static int s2mu106_get_topoff_setting(struct s2mu106_charger_data *charger)
{
	u8 data;
	int ret;

	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL10, &data);
	if (ret < 0)
		return ret;
	data &= FIRST_TOPOFF_CURRENT_MASK;
	data >>= 4;
	if (data > 0x0F)
		data = 0x0F;
	return data * 25 + 100;
}

static int s2mu106_set_regulation_voltage(struct s2mu106_charger_data *charger,
					  int float_voltage)
{
	u8 data;

	if (float_voltage <= 3900)
		data = 0;
	else if (float_voltage <= 4530)
		data = (float_voltage - 3900) / 5;
	else
		data = 0x7f;

	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL5, data,
				  SET_VF_VBAT_MASK);
}

static int s2mu106_get_regulation_voltage(struct s2mu106_charger_data *charger)
{
	u8 reg_data = 0;
	int ret;

	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL5, &reg_data);
	if (ret < 0)
		return ret;
	reg_data &= 0x7F;
	return reg_data * 5 + 3900;
}

/* WDT kick + downstream fault recovery (DN s2mu106_charger.c:932-953):
 * if STATUS1 fault field shows WD_SUSPEND/WD_RST while charging,
 * toggle the charger switch off->on to recover.
 */
static int s2mu106_wdt_clear(struct s2mu106_charger_data *charger)
{
	u8 reg_data, chg_fault_status;
	int ret;

	ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12, 1,
				 WDT_CLR_MASK);
	if (ret < 0)
		return ret;
	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS1, &reg_data);
	if (ret < 0)
		return ret;
	chg_fault_status = (reg_data & CHG_FAULT_STATUS_MASK) >>
		CHG_FAULT_STATUS_SHIFT;

	if ((chg_fault_status == CHG_STATUS_WD_SUSPEND ||
	     chg_fault_status == CHG_STATUS_WD_RST) && charger->is_charging) {
		dev_warn(&charger->i2c->dev,
			 "watchdog fault status(0x%02x,%d), toggle charger\n",
			 reg_data, chg_fault_status);
		ret = s2mu106_enable_charger_switch(charger, false);
		if (!ret)
			ret = s2mu106_enable_charger_switch(charger, true);
	}
	return ret;
}

/* Kick the 80s charger watchdog every 25s while charging. */
#define S2MU106_WDT_KICK_MS	25000

static void s2mu106_wdt_work(struct work_struct *work)
{
	struct s2mu106_charger_data *charger =
		container_of(work, struct s2mu106_charger_data, wdt_work.work);

	if (charger->is_charging) {
		int ret = s2mu106_wdt_clear(charger);

		if (ret < 0)
			dev_err(&charger->i2c->dev, "watchdog clear failed: %d\n",
				ret);
	}

	if (!charger->wdt_stopping)
		schedule_delayed_work(&charger->wdt_work,
				      msecs_to_jiffies(S2MU106_WDT_KICK_MS));
}

/* JEITA software taper: above 47.0C limit input to 1000mA and
 * charging current to 1800mA until temperature falls to 43.0C.
 */
#define S2MU106_JEITA_ENTER_DECI	470
#define S2MU106_JEITA_EXIT_DECI		430
#define S2MU106_JEITA_INPUT_MA		1000
#define S2MU106_JEITA_CHARGING_MA	1800
#define S2MU106_JEITA_POLL_MS		10000

static int s2mu106_jeita_fg_temp(struct s2mu106_charger_data *charger)
{
	union power_supply_propval val;
	int ret;

	if (!charger->psy_fg)
		charger->psy_fg = power_supply_get_by_name("s2mu106-fuelgauge");
	if (!charger->psy_fg)
		return -ENODEV;
	ret = power_supply_get_property(charger->psy_fg,
					POWER_SUPPLY_PROP_TEMP, &val);
	if (ret < 0)
		return ret;
	return val.intval;
}

static void s2mu106_jeita_work(struct work_struct *work)
{
	struct s2mu106_charger_data *charger =
		container_of(work, struct s2mu106_charger_data, jeita_work.work);
	int temp, want_in, want_chg;
	bool taper;

	if (charger->is_charging) {
		temp = s2mu106_jeita_fg_temp(charger);
		if (temp < 0) {
			/* Telemetry loss: fall back to the conservative taper. */
			dev_warn_ratelimited(&charger->i2c->dev,
				"JEITA battery temperature unavailable (%d), tapering\n",
				temp);
			taper = true;
			want_in = S2MU106_JEITA_INPUT_MA;
			if (charger->input_current > 0)
				want_in = min(want_in, charger->input_current);
			want_chg = S2MU106_JEITA_CHARGING_MA;
			if (charger->charging_current > 0)
				want_chg = min(want_chg, charger->charging_current);
		} else if (charger->jeita_tapered ?
			   temp > S2MU106_JEITA_EXIT_DECI :
			   temp >= S2MU106_JEITA_ENTER_DECI) {
			taper = true;
			want_in = S2MU106_JEITA_INPUT_MA;
			if (charger->input_current > 0)
				want_in = min(want_in, charger->input_current);
			want_chg = S2MU106_JEITA_CHARGING_MA;
			if (charger->charging_current > 0)
				want_chg = min(want_chg, charger->charging_current);
		} else {
			taper = false;
			want_in = charger->input_current;
			want_chg = charger->charging_current;
		}

		if (taper != charger->jeita_tapered)
			dev_warn_ratelimited(&charger->i2c->dev,
				"JEITA taper %s temp=%d in=%d chg=%d\n",
				taper ? "on" : "off", temp, want_in, want_chg);
		/* reassert every poll: external psy writes must not undo it */
		if (s2mu106_set_input_current_limit(charger, want_in) ||
		    (!is_wireless_type(charger->cable_type) &&
		     s2mu106_set_fast_charging_current(charger, want_chg)))
			dev_warn_ratelimited(&charger->i2c->dev,
				"JEITA taper write failed\n");
		else
			charger->jeita_tapered = taper;
	}

	if (!charger->jeita_stopping)
		schedule_delayed_work(&charger->jeita_work,
				      msecs_to_jiffies(S2MU106_JEITA_POLL_MS));
}

static int s2mu106_chg_init(struct s2mu106_charger_data *charger)
{
	u8 temp;
	int ret;

	ret = s2mu106_update_reg(charger->i2c, 0x8b, 0x00, 0x01 << 4);
	if (ret)
		return ret;
	/* watchdog timer to 80s, enable, charging-off only */
	ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12, 0x00, WDT_CLR_MASK);
	if (ret)
		return ret;
	ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12,
				 S2MU106_WDT_TIMER_80s << 1, WDT_TIME_MASK);
	if (ret)
		return ret;
	ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12,
				 ENABLE << 4 | DISABLE << 5,
				 SET_EN_WDT_MASK | SET_EN_WDT_AP_RESET_MASK);
	if (ret)
		return ret;
	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL12, &temp);
	if (ret)
		return ret;
	dev_dbg(&charger->i2c->dev, "WDT CTRL12: 0x%x\n", temp);

	/* VSSH LDO enable even if vbusdet vol drop */
	ret = s2mu106_update_reg(charger->i2c, 0x3C, 0x30, 0x30);
	if (ret)
		return ret;
	/* ICR disable */
	ret = s2mu106_update_reg(charger->i2c, 0x7D, 0x02, 0x02);
	if (ret)
		return ret;
	/* 9V charging efficiency register save */
	ret = s2mu106_read_reg(charger->i2c, 0x9E, &charger->reg_0x9E);
	if (ret)
		return ret;
	/* Type-C reset off */
	ret = s2mu106_update_reg(charger->i2c, 0xEC, 0x00, 0x80);
	if (ret)
		return ret;
	/* 3 level buck OCP current */
	ret = s2mu106_update_reg(charger->i2c, 0x82, 0xF0, 0xF0);
	if (ret)
		return ret;
	ret = s2mu106_write_reg(charger->i2c, 0xA3, 0x72);
	if (ret)
		return ret;
	ret = s2mu106_write_reg(charger->i2c, 0xA4, 0x32);
	if (ret)
		return ret;
	/* ramp delay 128usec */
	ret = s2mu106_update_reg(charger->i2c, 0x92, 0x05, 0x0F);
	if (ret)
		return ret;
	/* OTG OCP 1200mA, TX OCP 1500mA */
	ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3,
				 (S2MU106_SET_OTG_TX_OCP_1500mA << SET_TX_OCP_SHIFT) |
				 (S2MU106_SET_OTG_TX_OCP_1200mA << 2),
				 MASK(2, 0) | SET_OTG_OCP_MASK);
	if (ret)
		return ret;
	/* topoff timer 90mins */
	ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL14,
				 S2MU106_TOPOFF_TIMER_90m, TOP_OFF_TIME_MASK);
	if (ret)
		return ret;
	/* vbat ocp 5.5A */
	ret = s2mu106_update_reg(charger->i2c, 0x21, S2MU106_SET_BAT_OCP_5500mA,
				 SET_BAT_OCP_MASK);
	if (ret)
		return ret;
	/* ivr debounce time 30ms */
	ret = s2mu106_update_reg(charger->i2c, 0x95, 0x03, 0x03);
	if (ret)
		return ret;
	ret = s2mu106_write_reg(charger->i2c, 0x23, 0x16);
	if (ret)
		return ret;
	/* OTG fault debounce 15ms */
	ret = s2mu106_update_reg(charger->i2c, 0x94, 0x0C, 0x0C);
	if (ret)
		return ret;

	return 0;
}

static int s2mu106_get_charging_status(struct s2mu106_charger_data *charger)
{
	int status = POWER_SUPPLY_STATUS_UNKNOWN;
	u8 chg_sts0, chg_sts1;
	union power_supply_propval value;
	int ret;

	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS0, &chg_sts0);
	if (ret < 0)
		return ret;
	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS1, &chg_sts1);
	if (ret < 0)
		return ret;

	if (!charger->psy_fg)
		charger->psy_fg = power_supply_get_by_name("s2mu106-fuelgauge");
	if (!charger->psy_fg)
		return -ENODEV;

	/* FG CURRENT_AVG is uA in the mainline FG port (mA downstream). */
	ret = power_supply_get_property(charger->psy_fg,
					POWER_SUPPLY_PROP_CURRENT_AVG, &value);
	if (ret < 0)
		return ret;

	if (chg_sts1 & 0x80)
		status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (chg_sts1 & 0x02 || chg_sts1 & 0x01) {
		if (charger->topoff_current &&
		    value.intval < charger->topoff_current * 1000)
			status = POWER_SUPPLY_STATUS_FULL;
		else
			status = POWER_SUPPLY_STATUS_CHARGING;
	} else if ((chg_sts0 & 0xE0) == 0xA0 || (chg_sts0 & 0xE0) == 0x60)
		status = POWER_SUPPLY_STATUS_CHARGING;
	else
		status = POWER_SUPPLY_STATUS_NOT_CHARGING;

	return status;
}

static int s2mu106_get_charge_type(struct s2mu106_charger_data *charger)
{
	u8 data;
	int status = POWER_SUPPLY_CHARGE_TYPE_UNKNOWN;
	int ret;

	ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS3, &data);
	if (ret < 0)
		return ret;
	switch ((data & BAT_STATUS_MASK) >> 1) {
	case 0x6:
		status = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case 0x2:
	case 0x3:
		status = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	default:
		break;
	}
	if (!charger->charging_current)
		status = POWER_SUPPLY_CHARGE_TYPE_NONE;
	return status;
}

static int s2mu106_get_batt_present(struct s2mu106_charger_data *charger)
{
	u8 ret;
	int err;

	err = s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS3, &ret);
	if (err < 0)
		return err;
	return (ret & DET_BAT_STATUS_MASK) ? 1 : 0;
}

static int s2mu106_get_charging_health(struct s2mu106_charger_data *charger)
{
	u8 ret;
	int err;

	if (charger->is_charging) {
		err = s2mu106_wdt_clear(charger);
		if (err < 0)
			return err;
	}

	err = s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS0, &ret);
	if (err < 0)
		return err;

	ret &= CHGIN_STATUS_MASK;
	switch (ret) {
	case 0x03:
	case 0x05:
		return POWER_SUPPLY_HEALTH_GOOD;
	default:
		break;
	}
	if (charger->cable_type == SEC_BATTERY_CABLE_PDIC)
		return POWER_SUPPLY_HEALTH_UNDERVOLTAGE;
	return POWER_SUPPLY_HEALTH_GOOD;
}

static int s2mu106_change_charge_path(struct s2mu106_charger_data *charger,
				      int path)
{
	u8 reg = is_wireless_type(path) ? BIT(6) : 0;

	return s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3, reg, BIT(6));
}

static int s2mu106_set_buck(struct s2mu106_charger_data *charger, int enable)
{
	int prev_current, ret;

	if (enable)
		return s2mu106_enable_charger_switch(charger, charger->is_charging);

	prev_current = s2mu106_get_input_current_limit(charger);
	if (prev_current < 0)
		return prev_current;

	ret = s2mu106_set_input_current_limit(charger, 50);
	if (ret)
		return ret;
	msleep(50);
	ret = s2mu106_update_reg(charger->i2c, 0x3A, 0x03, 0x03);
	if (ret)
		return ret;
	msleep(50);
	ret = s2mu106_set_mode(charger, 0);
	if (ret)
		return ret;
	ret = s2mu106_update_reg(charger->i2c, 0x3A, 0x01, 0x03);
	if (ret)
		return ret;
	return s2mu106_set_input_current_limit(charger, prev_current);
}

/* Standard OTG path via CTRL0 mode bits and OCP. */
static int s2mu106_charger_otg_control(struct s2mu106_charger_data *charger,
				       int enable)
{
	u8 ctrl0, mode;
	int ret;

	mutex_lock(&charger->lock);
	if (charger->otg_on == enable) {
		ret = 0;
		goto unlock;
	}

	if (enable) {
		/* 1. OCP 1.2A */
		ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3,
					 S2MU106_SET_OTG_TX_OCP_1200mA << 2,
					 SET_OTG_OCP_MASK);
		if (ret)
			goto unlock;
		/* 2. Keep OTG switches on */
		ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3,
					 0x20, 0x30);
		if (ret)
			goto unlock;
		/* 3. Input current sense off */
		ret = s2mu106_update_reg(charger->i2c, 0x3B, 0x00, 0x0C);
		if (ret)
			goto unlock;
		msleep(30);
		/* 4. Keep QBAT on even on BAT OCP */
		ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL9,
					 0x00, 0x10);
		if (ret)
			goto unlock;
		msleep(10);
		/* 5. OTG boost enable */
		ret = s2mu106_set_mode(charger, REG_MODE_OTG_BOOST);
		if (ret)
			goto unlock;
		msleep(20);
		/* 6. OTG fault debounce 15ms */
		ret = s2mu106_update_reg(charger->i2c, 0x94, 0x0C, 0x0C);
		if (ret)
			goto err_disable;
		/* 7. Restore OTG switch defaults */
		ret = s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3,
					 0x10, 0x30);
		if (ret)
			goto err_disable;
		/* 8. Input current sense on */
		ret = s2mu106_update_reg(charger->i2c, 0x3B, 0x04, 0x0C);
		if (ret)
			goto err_disable;
		charger->otg_on = true;
		goto unlock;

err_disable:
		s2mu106_set_mode(charger, REG_MODE_BUCK |
				 (charger->is_charging ? REG_MODE_CHG : 0));
		s2mu106_update_reg(charger->i2c, 0x94, 0x08, 0x0C);
		goto unlock;
	}

	mode = REG_MODE_BUCK | (charger->is_charging ? REG_MODE_CHG : 0);
	ret = s2mu106_set_mode(charger, mode);
	if (!ret) {
		/*
		 * Leaving OTG boost mode only sets BUCK on this PMIC;
		 * re-issue the mode if the CHG bit did not stick.
		 */
		ret = s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL0, &ctrl0);
		if (!ret && (ctrl0 & REG_MODE_MASK) != mode)
			ret = s2mu106_set_mode(charger, mode);
	}
	if (!ret)
		charger->otg_on = false;
	/* OTG fault debounce 100us */
	s2mu106_update_reg(charger->i2c, 0x94, 0x08, 0x0C);

unlock:
	mutex_unlock(&charger->lock);

	if (!ret && charger->psy_otg)
		power_supply_changed(charger->psy_otg);
	return ret;
}

static enum power_supply_property s2mu106_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_ENERGY_AVG,
};

static int s2mu106_chg_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct s2mu106_charger_data *charger = power_supply_get_drvdata(psy);
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = charger->is_charging ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		ret = s2mu106_get_charging_status(charger);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		ret = s2mu106_get_charging_health(charger);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = s2mu106_get_input_current_limit(charger);
		if (ret < 0)
			return ret;
		val->intval = ret * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (charger->charging_current) {
			int aicr = s2mu106_get_input_current_limit(charger);
			int chg_curr = s2mu106_get_fast_charging_current(charger);

			if (aicr < 0)
				return aicr;
			if (chg_curr < 0)
				return chg_curr;
			val->intval = min(aicr, chg_curr) * 1000;
		} else {
			val->intval = 0;
		}
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = s2mu106_get_fast_charging_current(charger);
		if (ret < 0)
			return ret;
		val->intval = ret * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = s2mu106_get_charge_type(charger);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = s2mu106_get_regulation_voltage(charger);
		if (ret < 0)
			return ret;
		val->intval = ret * 1000;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		ret = s2mu106_get_batt_present(charger);
		if (ret < 0)
			return ret;
		val->intval = ret;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* replaces removed CHARGING_ENABLED */
		val->intval = charger->charge_mode == SEC_BAT_CHG_MODE_CHARGING ?
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
			POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		break;
	case POWER_SUPPLY_PROP_ENERGY_AVG:
		val->intval = charger->flash_active;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int s2mu106_chg_set_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct s2mu106_charger_data *charger = power_supply_get_drvdata(psy);
	int buck_state = ENABLE;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE: {
		int new_type = val->intval;

		ret = s2mu106_change_charge_path(charger, new_type);
		if (ret)
			return ret;
		if (charger->input_current > 0) {
			ret = s2mu106_set_input_current_limit(charger,
							      charger->input_current);
			if (ret)
				return ret;
		}
		if (is_wireless_type(new_type)) {
			ret = s2mu106_update_reg(charger->i2c, 0x75, 0x1, 0x0F);
			if (ret)
				return ret;
			ret = s2mu106_update_reg(charger->i2c, 0x98, 0x0, 0x07);
		} else {
			ret = s2mu106_update_reg(charger->i2c, 0x75, 0x0A, 0x0F);
			if (ret)
				return ret;
			ret = s2mu106_update_reg(charger->i2c, 0x98, 0x03, 0x07);
		}
		if (ret)
			return ret;
		if (is_nocharge_type(new_type)) {
			ret = s2mu106_set_mode(charger, 0);
			if (ret)
				return ret;
		}
		charger->cable_type = new_type;
		break;
	}
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = s2mu106_set_input_current_limit(charger,
						      val->intval / 1000);
		if (ret)
			return ret;
		charger->input_current = val->intval / 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!is_wireless_type(charger->cable_type)) {
			ret = s2mu106_set_fast_charging_current(charger,
								val->intval / 1000);
			if (ret)
				return ret;
		}
		charger->charging_current = val->intval / 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		ret = s2mu106_set_regulation_voltage(charger,
						     val->intval / 1000);
		if (ret)
			return ret;
		charger->float_voltage = val->intval / 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* replaces removed CHARGING_ENABLED (SEC mode) */
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			ret = s2mu106_enable_charger_switch(charger, true);
			if (ret)
				return ret;
			charger->charge_mode = SEC_BAT_CHG_MODE_CHARGING;
			charger->is_charging = true;
			break;
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE_AWAKE:
			ret = buck_state ?
				s2mu106_enable_charger_switch(charger, false) :
				s2mu106_set_buck(charger, buck_state);
			if (ret)
				return ret;
			charger->charge_mode = SEC_BAT_CHG_MODE_CHARGING_OFF;
			charger->is_charging = false;
			break;
		default:
			return -EINVAL;
		}
		break;
	case POWER_SUPPLY_PROP_ENERGY_AVG:
		ret = s2mu106_set_flash_mode(charger, val->intval != 0);
		if (ret)
			return ret;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int s2mu106_charger_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_ENERGY_AVG;
}

static enum power_supply_property s2mu106_otg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int s2mu106_otg_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct s2mu106_charger_data *charger = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = charger->otg_on;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int s2mu106_otg_set_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    const union power_supply_propval *val)
{
	struct s2mu106_charger_data *charger = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return s2mu106_charger_otg_control(charger, val->intval);
	default:
		return -EINVAL;
	}
}

static int s2mu106_charger_parse_dt(struct device *dev,
				    struct s2mu106_charger_data *charger)
{
	struct device_node *np = dev->of_node;
	u32 val;

	charger->float_voltage = 4200;
	if (np && !of_property_read_u32(np, "battery,chg_float_voltage", &val))
		charger->float_voltage = val;

	charger->input_current = SLOW_CHARGING_CURRENT_STANDARD;
	if (np && !of_property_read_u32(np, "charger,slow_charging_current", &val))
		charger->input_current = val;

	return 0;
}

int s2mu106_charger_update_reg(struct power_supply *psy, u8 reg, u8 val, u8 mask)
{
	struct s2mu106_charger_data *charger;
	int ret;

	if (!psy)
		return -ENODEV;
	charger = power_supply_get_drvdata(psy);
	if (!charger || !charger->i2c)
		return -ENODEV;

	mutex_lock(&charger->lock);
	ret = s2mu106_update_reg(charger->i2c, reg, val, mask);
	mutex_unlock(&charger->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(s2mu106_charger_update_reg);

static int s2mu106_charger_probe(struct platform_device *pdev)
{
	struct s2mu106_dev *s2mu106;
	struct i2c_client *client;
	struct s2mu106_charger_data *charger;
	struct power_supply_config psy_cfg = {};
	static const struct power_supply_desc chg_desc = {
		.name = "s2mu106-charger",
		.type = POWER_SUPPLY_TYPE_MAINS,
		.get_property = s2mu106_chg_get_property,
		.set_property = s2mu106_chg_set_property,
		.property_is_writeable = s2mu106_charger_is_writeable,
		.properties = s2mu106_charger_props,
		.num_properties = ARRAY_SIZE(s2mu106_charger_props),
		.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE_AWAKE),
	};
	static const struct power_supply_desc otg_desc = {
		.name = "otg",
		.type = POWER_SUPPLY_TYPE_USB,
		.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP),
		.get_property = s2mu106_otg_get_property,
		.set_property = s2mu106_otg_set_property,
		.properties = s2mu106_otg_props,
		.num_properties = ARRAY_SIZE(s2mu106_otg_props),
	};
	int ret;
	u8 data;

	/* Platform child of the MFD core: parent client is the
	 * shared @0x3D i2c client (DN pattern, s2mu106_charger.c
	 * probe via s2mu106->i2c). Its clientdata is the MFD dev,
	 * which the core SMBus helpers lock through.
	 */
	if (!pdev->dev.parent)
		return -ENODEV;
	s2mu106 = dev_get_drvdata(pdev->dev.parent);
	if (!s2mu106 || !s2mu106->i2c)
		return -EPROBE_DEFER;
	client = s2mu106->i2c;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EIO;

	charger = devm_kzalloc(&pdev->dev, sizeof(*charger), GFP_KERNEL);
	if (!charger)
		return -ENOMEM;

	mutex_init(&charger->lock);
	charger->i2c = client;
	platform_set_drvdata(pdev, charger);
	INIT_DELAYED_WORK(&charger->wdt_work, s2mu106_wdt_work);
	INIT_DELAYED_WORK(&charger->jeita_work, s2mu106_jeita_work);

	ret = s2mu106_charger_parse_dt(&pdev->dev, charger);
	if (ret)
		return ret;

	/* sanity on the shared @0x3D client */
	ret = s2mu106_read_reg(client, S2MU106_REG_PMICID, &data);
	if (ret < 0) {
		dev_err(&pdev->dev, "PMICID read failed: %d\n", ret);
		/* Fail fast like fuelgauge: the MFD already read PMICID
		 * on this client, so an I/O error here is not a missing
		 * supplier. Do not park the child in deferred probe. */
		return ret;
	}
	dev_dbg(&pdev->dev, "S2MU106 charger PMICID 0x%x\n", data);

	ret = s2mu106_chg_init(charger);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "charger init failed\n");
	/* topoff (full-check) current: register value, else A71 650 mA */
	ret = s2mu106_get_topoff_setting(charger);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "topoff read failed\n");
	charger->topoff_current = ret;
	ret = s2mu106_set_topoff_current(charger, 1, charger->topoff_current);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "topoff write failed\n");
	ret = s2mu106_get_input_current_limit(charger);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "input limit read failed\n");
	charger->input_current = ret;
	ret = s2mu106_get_fast_charging_current(charger);
	if (ret < 0)
		return dev_err_probe(&pdev->dev, ret, "charge current read failed\n");
	charger->charging_current = ret;
	charger->cable_type = SEC_BATTERY_CABLE_NONE;

	psy_cfg.drv_data = charger;
	psy_cfg.supplied_to = s2mu106_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(s2mu106_supplied_to);

	charger->psy_chg = devm_power_supply_register(&pdev->dev, &chg_desc,
						      &psy_cfg);
	if (IS_ERR(charger->psy_chg))
		return dev_err_probe(&pdev->dev, PTR_ERR(charger->psy_chg),
				     "failed to register psy_chg\n");

	charger->psy_otg = devm_power_supply_register(&pdev->dev, &otg_desc,
						      &psy_cfg);
	if (IS_ERR(charger->psy_otg))
		return dev_err_probe(&pdev->dev, PTR_ERR(charger->psy_otg),
				     "failed to register psy_otg");

	charger->charge_mode = SEC_BAT_CHG_MODE_CHARGING;
	charger->is_charging = true;
	ret = s2mu106_enable_charger_switch(charger, true);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "charger enable failed\n");

	schedule_delayed_work(&charger->wdt_work,
			      msecs_to_jiffies(S2MU106_WDT_KICK_MS));
	schedule_delayed_work(&charger->jeita_work,
			      msecs_to_jiffies(S2MU106_JEITA_POLL_MS));

	return 0;
}

static void s2mu106_charger_remove(struct platform_device *pdev)
{
	struct s2mu106_charger_data *charger = platform_get_drvdata(pdev);

	charger->wdt_stopping = true;
	cancel_delayed_work_sync(&charger->wdt_work);
	charger->jeita_stopping = true;
	cancel_delayed_work_sync(&charger->jeita_work);
	if (charger->psy_fg)
		power_supply_put(charger->psy_fg);
}

static void s2mu106_charger_shutdown(struct platform_device *pdev)
{
	struct s2mu106_charger_data *charger = platform_get_drvdata(pdev);
	u8 reg_data = 0;

	if (!charger)
		return;
	charger->wdt_stopping = true;
	cancel_delayed_work_sync(&charger->wdt_work);
	charger->jeita_stopping = true;
	cancel_delayed_work_sync(&charger->jeita_work);
	s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL0, &reg_data);
	if (!(reg_data & 0x30)) {
		s2mu106_write_reg(charger->i2c, S2MU106_CHG_CTRL0, REG_MODE_BUCK);
		s2mu106_write_reg(charger->i2c, S2MU106_CHG_CTRL1, 0x12);
		s2mu106_write_reg(charger->i2c, S2MU106_CHG_CTRL2, 0x12);
		s2mu106_write_reg(charger->i2c, S2MU106_CHG_CTRL3, 0x10);
		s2mu106_write_reg(charger->i2c, S2MU106_CHG_CTRL5, 0x3C);
		s2mu106_write_reg(charger->i2c, 0x23, 0x16);
	}
}

static const struct of_device_id s2mu106_charger_match_table[] = {
	{ .compatible = "samsung,s2mu106-charger", },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mu106_charger_match_table);

static struct platform_driver s2mu106_charger_driver = {
	.driver = {
		.name = "s2mu106-charger",
		.of_match_table = s2mu106_charger_match_table,
	},
	.probe = s2mu106_charger_probe,
	.remove = s2mu106_charger_remove,
	.shutdown = s2mu106_charger_shutdown,
};
module_platform_driver(s2mu106_charger_driver);

MODULE_DESCRIPTION("Charger driver for S2MU106");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
