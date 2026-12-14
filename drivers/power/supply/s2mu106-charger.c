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
 * ponytail: polling only - MFD irq chip registers masked in
 * Tier-B and no regmode voting, CTRL0 mode bits written directly.
 * Add CHG IRQ consumer when TLMM68 drain is hw-verified.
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
#define S2MU106_CHG_CTRL10		0x22
#define S2MU106_CHG_CTRL12		0x24
#define S2MU106_CHG_CTRL13		0x25
#define S2MU106_CHG_CTRL14		0x26

#define REG_MODE_MASK		MASK(4, 0)
#define REG_MODE_BUCK		BIT(0)
#define REG_MODE_CHG		BIT(1)
#define REG_MODE_OTG		BIT(2)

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

/* DN enum: 80s=0x5, 90s=0x6, 100s=0x7 (lane_s2mu proven). */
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
	unsigned char reg_0x9E;
	struct delayed_work wdt_work;
	struct delayed_work jeita_work;
	bool wdt_stopping;
	bool jeita_stopping;
	bool jeita_tapered;
};

static char *s2mu106_supplied_to[] = { "battery", };

/* s2mu106_read_reg/write_reg/update_reg: MFD core exports
 * (drivers/mfd/s2mu106.c), same signatures, now locked + retried
 * on the shared parent @0x3D client. Local copies deleted.
 */
static void s2mu106_set_mode(struct s2mu106_charger_data *charger, u8 mode)
{
	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL0, mode, REG_MODE_MASK);
}

static void s2mu106_enable_charger_switch(struct s2mu106_charger_data *charger,
					  int onoff)
{
	if (onoff > 0) {
		s2mu106_set_mode(charger, REG_MODE_CHG | REG_MODE_BUCK);
		/* timer fault set 16hr (max) */
		s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL13,
				   S2MU106_FC_CHG_TIMER_16hr << 3,
				   MASK(3, 3));
	} else {
		s2mu106_set_mode(charger, REG_MODE_BUCK);
	}
}

static void s2mu106_set_chgin_input_current(struct s2mu106_charger_data *charger,
					    int input_current)
{
	u8 data;

	if (input_current <= 100)
		data = 0x02;
	else if (input_current >= 3000)
		data = 0x76;
	else
		data = (input_current - 50) / 25;

	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL1, data,
			   INPUT_CURRENT_LIMIT_MASK);
}

static void s2mu106_set_wcin_input_current(struct s2mu106_charger_data *charger,
					   int input_current)
{
	u8 data;

	if (input_current <= 100)
		data = 0x02;
	else if (input_current >= 2000)
		data = 0x4E;
	else
		data = ((input_current - 125) / 25) + 3;

	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL2, data,
			   INPUT_CURRENT_LIMIT_MASK);
}

static void s2mu106_set_input_current_limit(struct s2mu106_charger_data *charger,
					    int input_current)
{
	if (is_wireless_type(charger->cable_type))
		s2mu106_set_wcin_input_current(charger, input_current);
	else
		s2mu106_set_chgin_input_current(charger, input_current);
}

static int s2mu106_get_input_current_limit(struct s2mu106_charger_data *charger)
{
	u8 reg = is_wireless_type(charger->cable_type) ?
		S2MU106_CHG_CTRL2 : S2MU106_CHG_CTRL1;
	u8 data;
	int input_current;

	if (s2mu106_read_reg(charger->i2c, reg, &data) < 0)
		return 0;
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

static void s2mu106_set_fast_charging_current(struct s2mu106_charger_data *charger,
					      int charging_current)
{
	u8 data;

	if (charging_current <= 100)
		data = 0x01;
	else if (charging_current <= 3200)
		data = (charging_current / 50) - 1;
	else
		data = 0x3D;

	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL7, data,
			   FAST_CHARGING_CURRENT_MASK);
}

static int s2mu106_get_fast_charging_current(struct s2mu106_charger_data *charger)
{
	u8 data;

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL7, &data) < 0)
		return 0;
	data &= FAST_CHARGING_CURRENT_MASK;
	if (data > 0x3F)
		data = 0x3F;
	return (data + 1) * 50;
}

static void s2mu106_set_topoff_current(struct s2mu106_charger_data *charger,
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
		s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL10, data << 4,
				   FIRST_TOPOFF_CURRENT_MASK);
	else
		s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL10, data,
				   MASK(4, 0));
}

static int s2mu106_get_topoff_setting(struct s2mu106_charger_data *charger)
{
	u8 data;

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL10, &data) < 0)
		return 0;
	data &= FIRST_TOPOFF_CURRENT_MASK;
	data >>= 4;
	if (data > 0x0F)
		data = 0x0F;
	return data * 25 + 100;
}

static void s2mu106_set_regulation_voltage(struct s2mu106_charger_data *charger,
					   int float_voltage)
{
	u8 data;

	if (float_voltage <= 3900)
		data = 0;
	else if (float_voltage <= 4530)
		data = (float_voltage - 3900) / 5;
	else
		data = 0x7f;

	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL5, data,
			   SET_VF_VBAT_MASK);
}

static int s2mu106_get_regulation_voltage(struct s2mu106_charger_data *charger)
{
	u8 reg_data = 0;

	s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL5, &reg_data);
	reg_data &= 0x7F;
	return reg_data * 5 + 3900;
}

/* WDT kick + downstream fault recovery (DN s2mu106_charger.c:932-953):
 * if STATUS1 fault field shows WD_SUSPEND/WD_RST while charging,
 * toggle the charger switch off->on to recover.
 */
static void s2mu106_wdt_clear(struct s2mu106_charger_data *charger)
{
	u8 reg_data, chg_fault_status;

	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12, 1, WDT_CLR_MASK);

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS1, &reg_data) < 0)
		return;
	chg_fault_status = (reg_data & CHG_FAULT_STATUS_MASK) >>
		CHG_FAULT_STATUS_SHIFT;

	if ((chg_fault_status == CHG_STATUS_WD_SUSPEND ||
	     chg_fault_status == CHG_STATUS_WD_RST) && charger->is_charging) {
		dev_warn(&charger->i2c->dev,
			 "watchdog fault status(0x%02x,%d), toggle charger\n",
			 reg_data, chg_fault_status);
		s2mu106_enable_charger_switch(charger, false);
		s2mu106_enable_charger_switch(charger, true);
	}
}

/* 80s WDT (CTRL12 timer=5) needs a guaranteed kick duty: the
 * sec-battery hub only forwards HEALTH polls, it has no timer.
 * Kick every 25s while charging. AP_RESET bit is off, so expiry
 * in suspend only sets the fault status above, recovered on the
 * next kick after resume. ponytail: no PM hooks needed for that.
 */
#define S2MU106_WDT_KICK_MS	25000

static void s2mu106_wdt_work(struct work_struct *work)
{
	struct s2mu106_charger_data *charger =
		container_of(work, struct s2mu106_charger_data, wdt_work.work);

	if (charger->is_charging)
		s2mu106_wdt_clear(charger);

	if (!charger->wdt_stopping)
		schedule_delayed_work(&charger->wdt_work,
				      msecs_to_jiffies(S2MU106_WDT_KICK_MS));
}

/* JEITA software taper (stock sec_battery.c chg-temp layer): FG
 * chg_temp >= 47.0C latches input <=1000mA / charging <=1800mA until
 * <= 43.0C. Stock health (50C) / swelling (41C) cutoffs read the ADC
 * bat-thermistor, not FG temp, so they are not ported here.
 * ponytail: FG error or negative temp (SINGLE_BYTE dead-bus garbage
 * reads cold) tapers to the register floor instead of trusting it.
 * Add ADC-temp health/swelling when quiet_therm is consumable here.
 */
#define S2MU106_JEITA_ENTER_DECI	470
#define S2MU106_JEITA_EXIT_DECI		430
#define S2MU106_JEITA_INPUT_MA		1000
#define S2MU106_JEITA_CHARGING_MA	1800
#define S2MU106_JEITA_FAILSAFE_MA	100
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
	/* negative == dead-bus garbage / error sentinel, never trust */
	if (val.intval < 0)
		return -ERANGE;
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
		if (temp == -ENODEV)
			goto skip_poll; /* FG absent: don't taper on missing sensor */
		if (temp < 0) {
			taper = true;
			want_in = S2MU106_JEITA_FAILSAFE_MA;
			want_chg = S2MU106_JEITA_FAILSAFE_MA;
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
		s2mu106_set_input_current_limit(charger, want_in);
		if (!is_wireless_type(charger->cable_type))
			s2mu106_set_fast_charging_current(charger, want_chg);
		charger->jeita_tapered = taper;
	}

skip_poll:
	if (!charger->jeita_stopping)
		schedule_delayed_work(&charger->jeita_work,
				      msecs_to_jiffies(S2MU106_JEITA_POLL_MS));
}

static bool s2mu106_chg_init(struct s2mu106_charger_data *charger)
{
	u8 temp;

	s2mu106_update_reg(charger->i2c, 0x8b, 0x00, 0x01 << 4);
	/* watchdog timer to 80s, enable, charging-off only */
	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12, 0x00, WDT_CLR_MASK);
	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12,
			   S2MU106_WDT_TIMER_80s << 1, WDT_TIME_MASK);
	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL12,
			   ENABLE << 4 | DISABLE << 5,
			   SET_EN_WDT_MASK | SET_EN_WDT_AP_RESET_MASK);
	s2mu106_read_reg(charger->i2c, S2MU106_CHG_CTRL12, &temp);
	dev_dbg(&charger->i2c->dev, "WDT CTRL12: 0x%x\n", temp);

	/* VSSH LDO enable even if vbusdet vol drop */
	s2mu106_update_reg(charger->i2c, 0x3C, 0x30, 0x30);
	/* ICR disable */
	s2mu106_update_reg(charger->i2c, 0x7D, 0x02, 0x02);
	/* 9V charging efficiency register save */
	s2mu106_read_reg(charger->i2c, 0x9E, &charger->reg_0x9E);
	/* Type-C reset off */
	s2mu106_update_reg(charger->i2c, 0xEC, 0x00, 0x80);
	/* 3 level buck OCP current */
	s2mu106_update_reg(charger->i2c, 0x82, 0xF0, 0xF0);
	s2mu106_write_reg(charger->i2c, 0xA3, 0x72);
	s2mu106_write_reg(charger->i2c, 0xA4, 0x32);
	/* ramp delay 128usec */
	s2mu106_update_reg(charger->i2c, 0x92, 0x05, 0x0F);
	/* OTG OCP 1200mA, TX OCP 1500mA */
	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3,
			   (S2MU106_SET_OTG_TX_OCP_1500mA << SET_TX_OCP_SHIFT) |
			   (S2MU106_SET_OTG_TX_OCP_1200mA << 2),
			   MASK(2, 0) | SET_OTG_OCP_MASK);
	/* topoff timer 90mins */
	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL14,
			   S2MU106_TOPOFF_TIMER_90m, TOP_OFF_TIME_MASK);
	/* vbat ocp 5.5A */
	s2mu106_update_reg(charger->i2c, 0x21, S2MU106_SET_BAT_OCP_5500mA,
			   SET_BAT_OCP_MASK);
	/* ivr debounce time 30ms */
	s2mu106_update_reg(charger->i2c, 0x95, 0x03, 0x03);
	s2mu106_write_reg(charger->i2c, 0x23, 0x16);
	/* OTG fault debounce 15ms */
	s2mu106_update_reg(charger->i2c, 0x94, 0x0C, 0x0C);

	return true;
}

static int s2mu106_get_charging_status(struct s2mu106_charger_data *charger)
{
	int status = POWER_SUPPLY_STATUS_UNKNOWN;
	u8 chg_sts0, chg_sts1;
	union power_supply_propval value;
	int ret;

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS0, &chg_sts0) < 0 ||
	    s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS1, &chg_sts1) < 0)
		return status;

	if (!charger->psy_fg)
		charger->psy_fg = power_supply_get_by_name("s2mu106-fuelgauge");

	/* FG CURRENT_AVG is uA in the mainline FG port (mA downstream). */
	value.intval = charger->charging_current * 1000;
	if (charger->psy_fg)
		ret = power_supply_get_property(charger->psy_fg,
						POWER_SUPPLY_PROP_CURRENT_AVG, &value);
	else
		ret = -ENODEV;
	if (ret >= 0 && value.intval <= 0)
		value.intval = charger->charging_current * 1000;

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

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS3, &data) >= 0) {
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
	}
	if (!charger->charging_current)
		status = POWER_SUPPLY_CHARGE_TYPE_NONE;
	return status;
}

static bool s2mu106_get_batt_present(struct s2mu106_charger_data *charger)
{
	u8 ret;

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS3, &ret) < 0)
		return false;
	return (ret & DET_BAT_STATUS_MASK) ? true : false;
}

static int s2mu106_get_charging_health(struct s2mu106_charger_data *charger)
{
	u8 ret;

	if (charger->is_charging)
		s2mu106_wdt_clear(charger);

	if (s2mu106_read_reg(charger->i2c, S2MU106_CHG_STATUS0, &ret) < 0)
		return POWER_SUPPLY_HEALTH_UNKNOWN;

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

static void s2mu106_change_charge_path(struct s2mu106_charger_data *charger,
				       int path)
{
	u8 reg = is_wireless_type(path) ? BIT(6) : 0;

	s2mu106_update_reg(charger->i2c, S2MU106_CHG_CTRL3, reg, BIT(6));
}

static void s2mu106_set_buck(struct s2mu106_charger_data *charger, int enable)
{
	int prev_current;

	if (enable) {
		s2mu106_enable_charger_switch(charger, charger->is_charging);
	} else {
		prev_current = s2mu106_get_input_current_limit(charger);
		s2mu106_set_input_current_limit(charger, 50);
		msleep(50);
		s2mu106_update_reg(charger->i2c, 0x3A, 0x03, 0x03);
		msleep(50);
		s2mu106_set_mode(charger, 0);
		s2mu106_update_reg(charger->i2c, 0x3A, 0x01, 0x03);
		s2mu106_set_input_current_limit(charger, prev_current);
	}
}

/* ponytail: downstream OTG path sequencing (OCP/VBUS works) dropped;
 * only CTRL0 OTG mode + OCP bits. Add when OTG use is proven on A71.
 */
static int s2mu106_charger_otg_control(struct s2mu106_charger_data *charger,
				       int enable)
{
	mutex_lock(&charger->lock);
	charger->otg_on = enable != 0;
	if (enable)
		s2mu106_set_mode(charger, REG_MODE_OTG | REG_MODE_BUCK);
	else
		s2mu106_set_mode(charger, 0);
	mutex_unlock(&charger->lock);

	if (charger->psy_otg)
		power_supply_changed(charger->psy_otg);
	return enable;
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
};

static int s2mu106_chg_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct s2mu106_charger_data *charger = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = charger->is_charging ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = s2mu106_get_charging_status(charger);
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = s2mu106_get_charging_health(charger);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = s2mu106_get_input_current_limit(charger) * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (charger->charging_current) {
			int aicr = s2mu106_get_input_current_limit(charger);
			int chg_curr = s2mu106_get_fast_charging_current(charger);

			val->intval = min(aicr, chg_curr) * 1000;
		} else {
			val->intval = 0;
		}
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		val->intval = s2mu106_get_fast_charging_current(charger) * 1000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = s2mu106_get_charge_type(charger);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = s2mu106_get_regulation_voltage(charger) * 1000;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = s2mu106_get_batt_present(charger);
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* replaces removed CHARGING_ENABLED */
		val->intval = charger->charge_mode == SEC_BAT_CHG_MODE_CHARGING ?
			POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
			POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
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

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		/* sec_battery cable type (downstream), from sec-battery hub */
		charger->cable_type = val->intval;
		s2mu106_change_charge_path(charger, charger->cable_type);
		if (charger->input_current > 0)
			s2mu106_set_input_current_limit(charger,
						       charger->input_current);
		if (is_wireless_type(charger->cable_type)) {
			s2mu106_update_reg(charger->i2c, 0x75, 0x1, 0x0F);
			s2mu106_update_reg(charger->i2c, 0x98, 0x0, 0x07);
		} else {
			s2mu106_update_reg(charger->i2c, 0x75, 0x0A, 0x0F);
			s2mu106_update_reg(charger->i2c, 0x98, 0x03, 0x07);
		}
		if (is_nocharge_type(charger->cable_type))
			s2mu106_set_mode(charger, 0);
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		charger->input_current = val->intval / 1000;
		s2mu106_set_input_current_limit(charger, charger->input_current);
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		charger->charging_current = val->intval / 1000;
		if (!is_wireless_type(charger->cable_type))
			s2mu106_set_fast_charging_current(charger,
							  charger->charging_current);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		charger->float_voltage = val->intval / 1000;
		s2mu106_set_regulation_voltage(charger, charger->float_voltage);
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		/* replaces removed CHARGING_ENABLED (SEC mode) */
		switch (val->intval) {
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
			charger->charge_mode = SEC_BAT_CHG_MODE_CHARGING;
			charger->is_charging = true;
			break;
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE_AWAKE:
			charger->charge_mode = SEC_BAT_CHG_MODE_CHARGING_OFF;
			charger->is_charging = false;
			break;
		default:
			return -EINVAL;
		}
		if (buck_state)
			s2mu106_enable_charger_switch(charger, charger->is_charging);
		else
			s2mu106_set_buck(charger, buck_state);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int s2mu106_charger_is_writeable(struct power_supply *psy,
					enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR;
}

static enum power_supply_property s2mu106_otg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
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
		s2mu106_charger_otg_control(charger, val->intval);
		break;
	default:
		return -EINVAL;
	}
	return 0;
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

static int s2mu106_charger_probe(struct platform_device *pdev)
{
	struct s2mu106_dev *s2mu106;
	struct i2c_client *client;
	struct s2mu106_charger_data *charger;
	struct power_supply_config psy_cfg = {};
	static const struct power_supply_desc chg_desc = {
		.name = "s2mu106-charger",
		.type = POWER_SUPPLY_TYPE_UNKNOWN,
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
		.type = POWER_SUPPLY_TYPE_USB_PD_DRP,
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
		return -EPROBE_DEFER;
	}
	dev_info(&pdev->dev, "S2MU106 charger PMICID 0x%x\n", data);

	s2mu106_chg_init(charger);
	/* topoff (full-check) current: register value, else A71 650 mA */
	charger->topoff_current = s2mu106_get_topoff_setting(charger);
	if (!charger->topoff_current)
		charger->topoff_current = 650;
	s2mu106_set_topoff_current(charger, 1, charger->topoff_current);
	charger->input_current = s2mu106_get_input_current_limit(charger);
	charger->charging_current = s2mu106_get_fast_charging_current(charger);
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

	/* Boot-on only after successful registration (LOS parity:
	 * LOS never enables at probe; FG/sec drive it after). */
	charger->charge_mode = SEC_BAT_CHG_MODE_CHARGING;
	charger->is_charging = true;
	s2mu106_enable_charger_switch(charger, true);

	/* Guaranteed WDT kick duty (25s << 80s timer), started only
	 * after successful registration so probe error paths never
	 * leave a queued work item behind.
	 */
	schedule_delayed_work(&charger->wdt_work,
			      msecs_to_jiffies(S2MU106_WDT_KICK_MS));
	schedule_delayed_work(&charger->jeita_work,
			      msecs_to_jiffies(S2MU106_JEITA_POLL_MS));

	dev_info(&pdev->dev, "S2MU106 charger driver loaded\n");
	return 0;
}

static void s2mu106_charger_remove(struct platform_device *pdev)
{
	struct s2mu106_charger_data *charger = platform_get_drvdata(pdev);

	charger->wdt_stopping = true;
	cancel_delayed_work_sync(&charger->wdt_work);
	charger->jeita_stopping = true;
	cancel_delayed_work_sync(&charger->jeita_work);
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
