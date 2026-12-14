/*
 * s2mu106_fuelgauge.c - S2MU106 Fuel Gauge Driver
 *
 * Copyright (C) 2018 Samsung Electronics, Inc.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 *
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/jiffies.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>

#define SINGLE_BYTE	1
#define S2MU106_FG_I2C_TIMEOUT_MS	100
#define TABLE_SIZE	22

#define TEMP_COMPEN		1
#define BATCAP_LEARN	1

#define S2MU106_REG_STATUS		0x00
#define S2MU106_REG_IRQ			0x02
#define S2MU106_REG_RVBAT		0x04
#define S2MU106_REG_RCUR_CC		0x06
#define S2MU106_REG_RSOC		0x08
#define S2MU106_REG_MONOUT		0x0A
#define S2MU106_REG_MONOUT_SEL		0x0C
#define S2MU106_REG_RBATCAP		0x0E
#define S2MU106_REG_BATCAP		0x10
#define S2MU106_REG_CAPCC		0x3E
#define S2MU106_REG_RSOC_R		0x2A

#define S2MU106_REG_RZADJ		0x12
#define S2MU106_REG_RBATZ0		0x16
#define S2MU106_REG_RBATZ1		0x18
#define S2MU106_REG_IRQ_LVL		0x1A
#define S2MU106_REG_START		0x1E
#define S2MU106_REG_FG_ID		0x48

#define S2MU106_REG_VM			0x67

/* Needed defines inlined from downstream Samsung header. */
#define SEC_BATTERY_CABLE_NONE		1
#define SEC_BATTERY_CABLE_USB		4
#define SEC_FUELGAUGE_CAPACITY_TYPE_SCALE		2
#define SEC_FUELGAUGE_CAPACITY_TYPE_DYNAMIC_SCALE	4
#define SEC_FUELGAUGE_CAPACITY_TYPE_ATOMIC	8
#define SEC_FUELGAUGE_CAPACITY_TYPE_SKIP_ABNORMAL	16

enum {
	CURRENT_MODE = 0,
	LOW_SOC_VOLTAGE_MODE,
	HIGH_SOC_VOLTAGE_MODE,
	END_MODE,
};

static const char *const mode_to_str[] = {
	"CC_MODE",
	"VOLTAGE_MODE",	// not used
	"VOLTAGE_MODE",
	"END",
};

struct fg_info {
	int soc;
};

struct fg_age_data_info {
	int battery_table3[88]; // evt2
	int battery_table4[22]; // evt2
	int batcap[4];
	int accum[2];
	int soc_arr_val[22];
	int ocv_arr_val[22];
	int volt_mode_tunning;
};

#define	fg_age_data_info_t \
	struct fg_age_data_info

struct s2mu106_fuelgauge_platform_data {
	int fuel_alert_soc;
	int fuel_alert_vol;

	unsigned int capacity_full;

	int capacity_max;
	int capacity_max_margin;
	int capacity_min;
	int capacity_calculation_type;
	int fullsocthr;
};

struct s2mu106_fuelgauge_data {
	struct device           *dev;
	struct i2c_client       *i2c;
	struct s2mu106_fuelgauge_platform_data *pdata;
	struct power_supply	*psy_fg;

	int cable_type;
	bool is_charging; /* charging is enabled */
	int rsoc;
	int mode;
	u8 revision;

	struct fg_info info;
	struct fg_age_data_info *age_data_info;
	int fg_num_age_step;
	struct mutex fg_reset_lock;
	bool is_fuel_alerted;

	unsigned int ui_soc;

	unsigned int capacity_old;      /* only for atomic calculation */
	unsigned int capacity_max;      /* only for dynamic calculation */
	unsigned int standard_capacity;
	int raw_capacity;
	int current_avg;
	int factory_internal_resistance_uohm; /* -EINVAL if no battery info */

	bool initial_update_of_soc;
	bool sleep_initial_update_of_soc;
	struct mutex fg_lock;
	struct delayed_work isr_work;

	/* register programming */
	int reg_addr;
	u8 reg_data[2];
	u8 reg_OTP_53;
	u8 reg_OTP_52;

	int low_voltage_limit_lowtemp;
	int low_voltage_recover_lowtemp;
	int low_voltage_limit;
	int low_temp_limit;
	int temperature;

	bool probe_done;
#if (TEMP_COMPEN) || (BATCAP_LEARN)
	bool bat_charging; /* battery is charging */
#endif
#if (TEMP_COMPEN) && (BATCAP_LEARN)
	int fcc;
	int rmc;
#endif
#if (TEMP_COMPEN)
	bool vm_status; /* Now voltage mode or not */
	bool pre_vm_status;
	bool pre_is_charging;
	bool pre_bat_charging;
	bool flag_mapping;

	int socni;
	int soc0i;
	int comp_socr; /* 1% unit */
	int pre_comp_socr; /* 1% unit */
	int init_start;
	int soc_r;
	int avg_curr;
	int topoff_current;

	int i_socr_coeff;
	int t_socr_coeff;

#endif
#if (BATCAP_LEARN)
	bool learn_start;
	bool cond1_ok;
	int c1_count;
	int c2_count;
	int capcc;
	int batcap_ocv;
	int batcap_ocv_fin;
	int cycle;
	int soh;
	u8 batcap_0x0E;
	u8 batcap_0x0F;
#endif
	int val_0x5C;
	int low_voltage_limit_cnt;
};

#if (BATCAP_LEARN)
/* cycle, rLOW_EN, rC1_num, rC2_num, rC1_CURR, rWide_lrn_EN, Fast_lrn_EN, Auto_lrn_EN */
static const int BAT_L_CON[8] = {20, 0, 10, 10, 500, 0, 0, 1};
#endif

static const enum power_supply_property s2mu106_fuelgauge_props[] = {
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_AMBIENT,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_SCOPE,
};
static void s2mu106_set_trim_5mohm(struct s2mu106_fuelgauge_data *fuelgauge);
static int s2mu106_get_vbat(struct s2mu106_fuelgauge_data *fuelgauge);
static int s2mu106_get_ocv(struct s2mu106_fuelgauge_data *fuelgauge);
static int s2mu106_get_current(struct s2mu106_fuelgauge_data *fuelgauge);
static int s2mu106_get_avgcurrent(struct s2mu106_fuelgauge_data *fuelgauge);
static int s2mu106_get_avgvbat(struct s2mu106_fuelgauge_data *fuelgauge);

/*
 * Deadline checked between attempts only (cnt<5 loop bound remains
 * the tick-independent fallback if jiffies is frozen); cannot abort
 * a txn already inside i2c_smbus_* (adapter timeout owns that).
 */
static int s2mu106_read_reg_byte_until(struct i2c_client *client, int reg,
				       void *data, unsigned long deadline)
{
	int ret = 0;
	int cnt = 0;

	if (time_after(jiffies, deadline)) {
		*(u8 *)data = (u8)-ETIMEDOUT;
		return -ETIMEDOUT;
	}
	ret = i2c_smbus_read_byte_data(client, reg);
	if (ret < 0) {
		while (ret < 0 && cnt < 5) {
			if (time_after(jiffies, deadline)) {
				ret = -ETIMEDOUT;
				break;
			}
			ret = i2c_smbus_read_byte_data(client, reg);
			cnt++;
			/* dev_dbg (build144): per-retry dev_err flooded pstore
			 * in build143 (2297 lines), eating the boot head. */
			dev_dbg(&client->dev,
					"%s: I2C read Incorrect! reg:0x%x, data:0x%x, cnt:%d\n",
					__func__, reg, *(u8 *)data, cnt);
		}
		if (cnt == 5)
			dev_err_ratelimited(&client->dev,
				"%s: I2C read Failed reg:0x%x, data:0x%x\n",
				__func__, reg, *(u8 *)data);
	}
	*(u8 *)data = (u8)ret;

	return ret;
}

static int s2mu106_read_reg_byte(struct i2c_client *client, int reg, void *data)
{
	return s2mu106_read_reg_byte_until(client, reg, data,
		jiffies + msecs_to_jiffies(S2MU106_FG_I2C_TIMEOUT_MS));
}

static int s2mu106_write_and_verify_reg_byte(struct i2c_client *client, int reg, u8 data)
{
	int ret, i = 0;
	int i2c_corrupted_cnt = 0;
	unsigned long deadline;
	u8 temp = 0;

	/* One deadline across write retries + verify loop below. */
	deadline = jiffies + msecs_to_jiffies(S2MU106_FG_I2C_TIMEOUT_MS);
	ret = i2c_smbus_write_byte_data(client, reg, data);
	if (ret < 0) {
		for (i = 0; i < 3; i++) {
			if (time_after(jiffies, deadline)) {
				ret = -ETIMEDOUT;
				break;
			}
			ret = i2c_smbus_write_byte_data(client, reg, data);
			if (ret >= 0)
				break;
		}

		if (i >= 3)
			dev_err(&client->dev, "%s: Error(%d)\n", __func__, ret);
	}

	/* Skip non-writable registers */
	if ((reg == 0xee) || (reg == 0xef) || (reg == 0xf2) || (reg == 0xf3) ||
		(reg == 0x0C) || (reg == 0x1e) || (reg == 0x1f) || (reg == 0x27)) {
		return ret;
	}

	s2mu106_read_reg_byte_until(client, reg, &temp, deadline);
	while ((temp != data) && (i2c_corrupted_cnt < 5)) {
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		dev_dbg(&client->dev,
			"%s: I2C write Incorrect! REG: 0x%x Expected: 0x%x Real-Value: 0x%x\n",
			__func__, reg, data, temp);
		ret = i2c_smbus_write_byte_data(client, reg, data);
		s2mu106_read_reg_byte_until(client, reg, &temp, deadline);
		i2c_corrupted_cnt++;
	}

	if (i2c_corrupted_cnt == 5)
		dev_err(&client->dev,
			"%s: I2C write failed REG: 0x%x Expected: 0x%x\n",
			__func__, reg, data);

	return ret;
}

static int s2mu106_write_reg(struct i2c_client *client, int reg, u8 *buf)
{
#if SINGLE_BYTE
	int ret = 0;

	ret = s2mu106_write_and_verify_reg_byte(client, reg, buf[0]);
	if (ret < 0)
		return ret;
	ret = s2mu106_write_and_verify_reg_byte(client, reg+1, buf[1]);
	if (ret < 0)
		return ret;
#else
	int ret, i = 0;

	ret = i2c_smbus_write_i2c_block_data(client, reg, 2, buf);
	if (ret < 0) {
		for (i = 0; i < 3; i++) {
			ret = i2c_smbus_write_i2c_block_data(client, reg, 2, buf);
			if (ret >= 0)
				break;
		}

		if (i >= 3)
			dev_err(&client->dev, "%s: Error(%d)\n", __func__, ret);
	}
#endif
	return ret;
}

static int s2mu106_read_reg(struct i2c_client *client, int reg, u8 *buf)
{

#if SINGLE_BYTE
	int ret = 0;
	u8 data1 = 0, data2 = 0;

	ret = s2mu106_read_reg_byte(client, reg, &data1);
	if (ret < 0)
		return ret;
	ret = s2mu106_read_reg_byte(client, reg+1, &data2);
	if (ret < 0)
		return ret;
	buf[0] = data1;
	buf[1] = data2;
#else
	int ret = 0, i = 0;

	ret = i2c_smbus_read_i2c_block_data(client, reg, 2, buf);
	if (ret < 0) {
		for (i = 0; i < 3; i++) {
			ret = i2c_smbus_read_i2c_block_data(client, reg, 2, buf);
			if (ret >= 0)
				break;
		}

		if (i >= 3)
			dev_err(&client->dev, "%s: Error(%d)\n", __func__, ret);
	}
#endif
	return ret;
}

static int s2mu106_fg_check_current_level(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int ret_val = 500;
	int temp = 0;

	if (fuelgauge->cable_type == SEC_BATTERY_CABLE_USB) {
		return ret_val;
	}

	/* topoff current * 1.6 except USB */
	temp = fuelgauge->topoff_current * 16;
	ret_val = temp / 10;

	return ret_val;
}

/*
 * Tick-independent replacement for msleep(ms): sleep in <=10ms
 * hrtimer (usleep_range) chunks against a monotonic ktime
 * deadline (s6sy761_ktime_msleep landed pattern), so a stalled
 * jiffies tick cannot park the caller and the total sleep stays
 * >= ms even if a chunk returns early.
 */
static void s2mu106_ktime_msleep(unsigned int ms)
{
	u64 deadline, now, remain_us;

	deadline = ktime_get_mono_fast_ns() + (u64)ms * NSEC_PER_MSEC;
	now = ktime_get_mono_fast_ns();
	while ((s64)(deadline - now) > 0) {
		remain_us = DIV_ROUND_UP(deadline - now, NSEC_PER_USEC);
		usleep_range(min_t(u64, remain_us, 10000),
			     min_t(u64, remain_us, 10000));
		now = ktime_get_mono_fast_ns();
	}
}

static void s2mu106_reset_fg(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int i;
	u8 temp = 0;

	mutex_lock(&fuelgauge->fg_reset_lock);
	mutex_lock(&fuelgauge->fg_lock);

	/* step 0: [Surge test] initialize register of FG */
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x0E,
		fuelgauge->age_data_info[0].batcap[0]);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x0F,
		fuelgauge->age_data_info[0].batcap[1]);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x10,
		fuelgauge->age_data_info[0].batcap[2]);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x11,
		fuelgauge->age_data_info[0].batcap[3]);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x13,
		fuelgauge->age_data_info[0].volt_mode_tunning);
	fuelgauge->batcap_0x0E = fuelgauge->age_data_info[0].batcap[0];
	fuelgauge->batcap_0x0F = fuelgauge->age_data_info[0].batcap[1];
	/* After battery capacity update, set BATCAP_OCV_EN(0x0C[6]=1) */
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x0C, &temp);
	temp |= 0x40;
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x0C, temp);
	for(i = 0x92; i <= 0xe9; i++) {
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, i,
			fuelgauge->age_data_info[0].battery_table3[i - 0x92]);
	}
	for(i = 0xea; i <= 0xff; i++) {
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, i,
			fuelgauge->age_data_info[0].battery_table4[i - 0xea]);
	}

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x14, 0x67);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x44,
		fuelgauge->age_data_info[0].accum[0]);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x45, &temp);
	temp &= 0xF0;
	temp |= fuelgauge->age_data_info[0].accum[1];
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x45, temp);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x4B, &temp);
	temp &= 0x8F;
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4B, temp);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4A, 0x10);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x40, 0x08);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x41, 0x04);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x5C, fuelgauge->val_0x5C);

	/* Dumpdone. Re-calculate SOC */
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1E, 0x0F);
	/*
	 * Table programming above is done; recalc runs in HW. Drop
	 * fg_lock across the wait so MONOUT getters are not parked
	 * 300ms. fg_reset_lock (held from entry) serializes resets
	 * and dumpdone sequences against each other; mode is re-read
	 * under fg_lock after the wait.
	 */
	mutex_unlock(&fuelgauge->fg_lock);
	s2mu106_ktime_msleep(300);
	mutex_lock(&fuelgauge->fg_lock);

	/* If it was voltage mode, recover it */
	if (fuelgauge->mode == HIGH_SOC_VOLTAGE_MODE) {
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4A, 0xFF);
		s2mu106_read_reg_byte(fuelgauge->i2c, 0x4B, &temp);
		temp |= 0x70;
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4B, temp);
	}

	mutex_unlock(&fuelgauge->fg_lock);
	mutex_unlock(&fuelgauge->fg_reset_lock);

	pr_debug("%s: Reset FG completed\n", __func__);
}

static void s2mu106_init_regs(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 temp = 0;
	pr_debug("%s: s2mu106 fuelgauge initialize\n", __func__);

	/* Save register values for surge check */
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x53, &temp);
	fuelgauge->reg_OTP_53 = temp;
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x52, &temp);
	fuelgauge->reg_OTP_52 = temp;

	/* Disable VM3_flag_EN */
	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_VM, &temp);
	temp = temp & 0xFB;
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_VM, temp);

	fuelgauge->batcap_0x0E = fuelgauge->age_data_info[0].batcap[0];
	fuelgauge->batcap_0x0F = fuelgauge->age_data_info[0].batcap[1];
}

static void s2mu106_alert_init(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];

	/* VBAT Threshold setting: 3.55V */
	data[0] = 0x00 & 0x0f;

	/* SOC Threshold setting */
	data[0] = data[0] | (fuelgauge->pdata->fuel_alert_soc << 4);

	data[1] = 0x00;
	s2mu106_write_reg(fuelgauge->i2c, S2MU106_REG_IRQ_LVL, data);
}

static int s2mu106_get_temperature(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u16 compliment;
	int temperature = 0;

	mutex_lock(&fuelgauge->fg_lock);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x18);
	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_MONOUT, data) < 0)
		goto err;
/*	pr_debug("%s temp data = 0x%x 0x%x\n", __func__, data[0], data[1]); */

	mutex_unlock(&fuelgauge->fg_lock);
	compliment = (data[1] << 8) | (data[0]);

	/* data[] store 2's compliment format number */
	if (compliment & (0x1 << 15)) {
		/* Negative */
		temperature = -1 * ((~compliment & 0xFFFF) + 1);
	} else {
		temperature = compliment & 0x7FFF;
	}
	temperature = ((temperature * 100) >> 8)/10;

	pr_debug("%s: temperature (%d)\n", __func__, temperature);

	return temperature;
err:
	mutex_unlock(&fuelgauge->fg_lock);
	return -ERANGE;
}

#if (TEMP_COMPEN)
static bool s2mu106_get_vm_status(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_STATUS, &data);

	return (data & (1 << 6)) ? true : false;
}

static int s2mu106_get_comp_socr(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int comp_socr = 0;
	int t_socr = 0;
	int i_socr = (-1) * fuelgauge->i_socr_coeff * fuelgauge->avg_curr;

	if (fuelgauge->temperature <= 0)
		t_socr = ((-223) * fuelgauge->temperature + fuelgauge->t_socr_coeff) / 1000;
	else if (fuelgauge->temperature <= 200)
		t_socr = ((-75) * fuelgauge->temperature + fuelgauge->t_socr_coeff) / 1000;

	comp_socr = ((t_socr + 1) * i_socr) / 100000;

	comp_socr = comp_socr - (comp_socr % 5);

	if (comp_socr > 80)
		comp_socr = 80;
	else if (comp_socr < 0)
		comp_socr = 0;

	pr_debug("%s: SOCr = %d, T_SOCr = %d, I_SOCr = %d\n", __func__,
		comp_socr, t_socr, i_socr / 100000);

	return comp_socr;
}

static int s2mu106_get_soc_map(struct s2mu106_fuelgauge_data *fuelgauge,
		bool bat_charging, int comp_socr)
{
	int soc_map = 0;
	int curr = s2mu106_get_current(fuelgauge);
	
	if (bat_charging || (fuelgauge->is_charging && curr >= 30)) {
		if (fuelgauge->soc0i >= 9950)
			soc_map = 10000;
		else
			soc_map =
				((10040 - fuelgauge->socni) * (fuelgauge->rsoc - fuelgauge->soc0i)) /
				(10000 - fuelgauge->soc0i) + fuelgauge->socni;
	} else {
		if (fuelgauge->soc0i < ((100 * comp_socr) + 50))
			soc_map = 0;
		else
			soc_map =
				(fuelgauge->socni * (fuelgauge->rsoc - fuelgauge->soc0i)) /
				(fuelgauge->soc0i - (100 * comp_socr)) + fuelgauge->socni;
	}

	if (soc_map > 10000)
		soc_map = 10000;
	else if (soc_map < 0)
		soc_map = 0;

	return soc_map;
}

static void s2mu106_temperature_compensation(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int soc_map = 0;
	int ui_soc = 0;
	u8 data[2];

	fuelgauge->comp_socr = s2mu106_get_comp_socr(fuelgauge);

	if (fuelgauge->init_start) {
		fuelgauge->flag_mapping = true;
		fuelgauge->pre_comp_socr = fuelgauge->comp_socr;
		fuelgauge->pre_vm_status = fuelgauge->vm_status;
	}

	if ((fuelgauge->pre_comp_socr != fuelgauge->comp_socr) ||
			(fuelgauge->pre_bat_charging != fuelgauge->bat_charging) ||
			(fuelgauge->pre_vm_status != fuelgauge->vm_status) ||
			(fuelgauge->pre_is_charging != fuelgauge->is_charging))
		fuelgauge->flag_mapping = true;

	if (fuelgauge->flag_mapping == true) {
		if (fuelgauge->init_start) {
			if (fuelgauge->temperature < fuelgauge->low_temp_limit) {
				s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_RSOC_R, data);

				if (data[1] == 0) {
					ui_soc = (data[1] << 8) | (data[0]);

					pr_debug("%s: temperature is low. use saved UI SOC(%d)"
							" for mapping, data[1] = 0x%02x, data[0] = 0x%02x\n",
							__func__, ui_soc, data[1], data[0]);

					fuelgauge->ui_soc = ui_soc;
					fuelgauge->capacity_old = ui_soc;
					if (fuelgauge->temperature < fuelgauge->low_temp_limit)
						fuelgauge->initial_update_of_soc = false;

					/* UI SOC unit is 1% */
					ui_soc = ui_soc * 100;

					fuelgauge->socni = ui_soc;
					fuelgauge->soc0i = fuelgauge->rsoc;
				} else {
					pr_debug("%s: temperature is low. but UI SOC is not saved\n",
							__func__);

					fuelgauge->socni = fuelgauge->rsoc;
					fuelgauge->soc0i = fuelgauge->rsoc;
				}
			} else {
				fuelgauge->socni = fuelgauge->rsoc;
				fuelgauge->soc0i = fuelgauge->rsoc;
			}
		} else {
			/* If the difference between SOC_M and SOC_R is 1% or more,
			SOC_R is mapped to follow SOC_M
			*/
			pr_debug("%s: socni updated - SOC_M(%d), SOC_R(%d)\n",
						__func__, fuelgauge->rsoc, fuelgauge->soc_r);
			if (fuelgauge->rsoc > fuelgauge->soc_r + 100)
				fuelgauge->soc_r += 10;
			else if (fuelgauge->soc_r > fuelgauge->rsoc + 100)
				fuelgauge->soc_r -= 10;

			fuelgauge->socni = fuelgauge->soc_r;
			fuelgauge->soc0i = fuelgauge->rsoc;
		}
	}

	soc_map =  s2mu106_get_soc_map(fuelgauge,
			fuelgauge->bat_charging, fuelgauge->comp_socr);

	if (fuelgauge->flag_mapping == true) {
		if (fuelgauge->init_start) {
			if (fuelgauge->temperature >= fuelgauge->low_temp_limit ||
				((fuelgauge->temperature < fuelgauge->low_temp_limit) && (data[1] != 0))) {
				fuelgauge->soc_r = soc_map;
				pr_debug("%s: When Initial Mapping, UI SOC = soc_r = soc_map\n", __func__);
				fuelgauge->ui_soc = fuelgauge->soc_r / 100;
				fuelgauge->capacity_old = fuelgauge->ui_soc;
			}
		}
	}

#if !defined(INC_OK_EN)
	/* Use is_charging flag for prevent SOC increase when not charging */
	if ((fuelgauge->is_charging == false) && (soc_map > fuelgauge->soc_r)) {
		if(fuelgauge->init_start)
			fuelgauge->soc_r = soc_map;
		else
			pr_debug("%s: Not charging, do not reflect SOC increase. soc_map = %d, soc_r = %d\n",
					__func__, soc_map, fuelgauge->soc_r);
	}
	else
		fuelgauge->soc_r = soc_map;
#else
	fuelgauge->soc_r = soc_map;
#endif

	if (fuelgauge->vm_status && (fuelgauge->soc_r > fuelgauge->rsoc) &&
			(fuelgauge->temperature <= fuelgauge->low_temp_limit))
		fuelgauge->soc_r = fuelgauge->rsoc;

#if !(BATCAP_LEARN)
	pr_debug("%s: SOC_M = %d, Chg_stat = %d, VM = %d, flag_mapping = %d, avgCURR = %d, avgTEMP = %d, "
			"SOCni = %d, SOC0i = %d, SOCr = %d, SOC_R = %d\n",
			__func__, fuelgauge->rsoc, fuelgauge->bat_charging, fuelgauge->vm_status,
			fuelgauge->flag_mapping, fuelgauge->avg_curr, fuelgauge->temperature,
			fuelgauge->socni, fuelgauge->soc0i, fuelgauge->comp_socr, fuelgauge->soc_r);
#endif
	fuelgauge->init_start = 0;
	fuelgauge->pre_comp_socr = fuelgauge->comp_socr;
	fuelgauge->pre_vm_status = fuelgauge->vm_status;
	fuelgauge->pre_is_charging = fuelgauge->is_charging;
	fuelgauge->pre_bat_charging = fuelgauge->bat_charging;
	fuelgauge->flag_mapping = false;

	/* Save UI SOC for maintain SOC, after low temperature reset */
	data[0] = fuelgauge->ui_soc;
	data[1] = 0;
	s2mu106_write_reg(fuelgauge->i2c, S2MU106_REG_RSOC_R, data);

	/* TODO: Print UI SOC & saved value for debugging */
	s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_RSOC_R, data);
	ui_soc = (data[1] << 8) | (data[0]);
	pr_debug("%s: saved UI SOC = %d, data[1] = 0x%02x, data[0] = 0x%02x\n",
			__func__, ui_soc, data[1], data[0]);
}
#endif

#if (BATCAP_LEARN)
static int s2mu106_get_batcap_ocv(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u32 batcap_ocv = 0;

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_RBATCAP, data) < 0)
		return -EINVAL;

	dev_dbg(&fuelgauge->i2c->dev, "%s: data0 (%d) data1 (%d) \n", __func__, data[0], data[1]);
	batcap_ocv = (data[0] + (data[1] << 8)) >> 2;

	return batcap_ocv;
}

static int s2mu106_get_cycle(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u16 compliment, cycle;

	mutex_lock(&fuelgauge->fg_lock);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x27);

	/* fg_lock stays held across the settle: MONOUT_SEL is a shared
	 * mux (0x16/0x17/0x18/0x27 getters); dropping it would let a
	 * concurrent getter steal MONOUT and corrupt this read. */
	s2mu106_ktime_msleep(50);

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_MONOUT, data) < 0)
		goto err;
	compliment = (data[1] << 8) | (data[0]);

	cycle = compliment;

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x10);

	mutex_unlock(&fuelgauge->fg_lock);

	return cycle;

err:
	mutex_unlock(&fuelgauge->fg_lock);
	return -EINVAL;
}

static void s2mu106_batcap_learning(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int bat_w = 0;
	u8 data[2], temp = 0;
	int range = (BAT_L_CON[5] == 0) ? 900:800;
	int gap_cap = 0;

	gap_cap = (fuelgauge->capcc * 1000) / fuelgauge->batcap_ocv;

	if ((gap_cap > range) && (gap_cap < 1100)) {
		if (BAT_L_CON[6])
			bat_w = ((fuelgauge->batcap_ocv * 75) + (fuelgauge->capcc * 25)) / 100;
		else
			bat_w = ((fuelgauge->batcap_ocv * 90) + (fuelgauge->capcc * 10)) / 100;

		if (BAT_L_CON[7]) {
			fuelgauge->batcap_ocv_fin = bat_w;
			bat_w = bat_w << 2;
			data[1] = (u8)((bat_w >> 8) & 0x00ff);
			data[0] = (u8)(bat_w & 0x00ff);

			mutex_lock(&fuelgauge->fg_lock);

			s2mu106_write_reg(fuelgauge->i2c, S2MU106_REG_RBATCAP, data);
			/* After battery capacity update, set BATCAP_OCV_EN(0x0C[6]=1) */
			s2mu106_read_reg_byte(fuelgauge->i2c, 0x0C, &temp);
			temp |= 0x40;
			s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x0C, temp);

			mutex_unlock(&fuelgauge->fg_lock);
		}
	}

	pr_debug("%s: gap_cap = %d, capcc = %d, batcap_ocv = %d, bat_w = %d\n",
			__func__, gap_cap, fuelgauge->capcc, fuelgauge->batcap_ocv, bat_w);
}

static int s2mu106_get_cap_cc(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data1 = 0, data0 = 0;
	int cap_cc = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_CAPCC + 1, &data1);
	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_CAPCC, &data0);
	cap_cc = (data1 << 8) | data0;
	if (cap_cc & (1 << 15)) {
		cap_cc = (~cap_cc) + 1;
		cap_cc = cap_cc / 2;
		cap_cc = cap_cc * (-1);
	}
	else
		cap_cc /= 2;

	return cap_cc;
}

static int s2mu106_get_soh(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data1 = 0, data0 = 0;
	int original = 0, ret = -1;
	int batcap_ocv = s2mu106_get_batcap_ocv(fuelgauge);

	data0 = fuelgauge->batcap_0x0E;
	data1 = fuelgauge->batcap_0x0F;
	original = (data1 << 8) | data0;
	original = original >> 2;

	if (original != 0) {
		ret = (batcap_ocv * 100) / original;

		if (ret > 100)
			ret = 100;
	} else
		ret = 100;

	pr_debug("%s: original batcap = %d, new_batcap = %d, soh = %d\n",
			__func__, original, batcap_ocv, ret);

	return ret;
}
#endif

#if (BATCAP_LEARN) || (TEMP_COMPEN)
static bool s2mu106_get_bat_charging(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_STATUS, &data);

	return (data & (1 << 5)) ? true : false;
}
#endif

#if (BATCAP_LEARN) && (TEMP_COMPEN)
static int s2mu106_get_fullcharge_cap(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int ret = -1;
	int batcap_ocv = s2mu106_get_batcap_ocv(fuelgauge);

	ret = ((100 - fuelgauge->comp_socr) * batcap_ocv) / 100;

	return ret;
}

static int s2mu106_get_remaining_cap(struct s2mu106_fuelgauge_data *fuelgauge)
{
	int ret = -1;
	int fcc = s2mu106_get_fullcharge_cap(fuelgauge);

	ret = (fuelgauge->soc_r) * fcc / 10000;

	pr_debug("%s: fcc = %d, remaining_cap = %d\n", __func__, fcc, ret);

	return ret;
}
#endif

static void s2mu106_set_trim_5mohm(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 temp_58 = 0, temp_59 = 0, temp_5a = 0, temp_5b = 0, temp = 0;
	u32 cslope = 0, coffset = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, 0x58, &temp_58);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x59, &temp_59);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x5A, &temp_5a);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x5B, &temp_5b);

	cslope = ((temp_5b & 0xF0) << 12) | (temp_59 << 8) | temp_58;
	coffset = ((temp_5b & 0x0F) << 8) | temp_5a;

	pr_debug("%s: before cslope = 0x%x, coffset = 0x%x", __func__,
		cslope, coffset);

	cslope = (cslope ^ 0xFFFFF) + 1;
	cslope = cslope * 2;
	cslope = (cslope ^ 0xFFFFF) + 1;

	if (coffset & (1 << 11)) {
		coffset = (coffset ^ 0xFFF) + 1;
		coffset = coffset * 2;
		coffset = (coffset ^ 0xFFF) + 1;
	} else {
		coffset = coffset * 2;
	}

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c,
		0x58, (cslope & 0xFF));
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c,
		0x59, (cslope & 0xFF00) >> 8);

	temp = ((cslope & 0xF0000) >> 12) | ((coffset & 0xF00) >> 8);
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c,
		0x5B, temp);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c,
		0x5A, (coffset & 0xFF));

	/* Check written value */
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x58, &temp_58);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x59, &temp_59);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x5A, &temp_5a);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x5B, &temp_5b);

	cslope = ((temp_5b & 0xF0) << 12) | (temp_59 << 8) | temp_58;
	coffset = ((temp_5b & 0x0F) << 8) | temp_5a;

	pr_debug("%s: after cslope = 0x%x, coffset = 0x%x", __func__,
		cslope, coffset);
}

static int s2mu106_get_rawsoc(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2], temp = 0;
	u16 compliment;
	u8 por_state = 0;
	u8 reg_1E = 0;
	u8 reg_OTP_52 = 0, reg_OTP_53 = 0;
	u8 reg_0x67 = 0;
	int ret = 0;
	int float_voltage = 0;
	int avg_current = 0, avg_vbat = 0, vbat = 0, curr = 0;
	bool prev_is_charging;
	u8 fg_mode_reg = 0;
#if (BATCAP_LEARN)
	int BATCAP_L_VBAT;
#endif
	int is_swelling_status = 0;
	static int touch_low_voltage = false;
	static int low_voltage_limit_cnt = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, 0x1F, &por_state);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x53, &reg_OTP_53);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x52, &reg_OTP_52);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x1E, &reg_1E);

	dev_dbg(&fuelgauge->i2c->dev, "%s: OTP 52(%02x) 53(%02x), current 52(%02x) 53(%02x), "
			"0x1F(%02x), 0x1E(%02x)\n", __func__, fuelgauge->reg_OTP_52, fuelgauge->reg_OTP_53,
			reg_OTP_52, reg_OTP_53, por_state, reg_1E);

	/* LOS probe-tail short-circuit: during probe the charger psy
	 * may not exist yet; skip the full tail (avg reads etc.) that
	 * mainline used to run unconditionally here. */
	if (!fuelgauge->probe_done &&
	    !power_supply_get_by_name("s2mu106-charger"))
		return -EINVAL;

	if(((por_state != 0x00) || (reg_1E != 0x03)) ||
		(fuelgauge->probe_done == true &&
		(fuelgauge->reg_OTP_52 != reg_OTP_52 || fuelgauge->reg_OTP_53 != reg_OTP_53))) {
		if (fuelgauge->reg_OTP_52 != reg_OTP_52 || fuelgauge->reg_OTP_53 != reg_OTP_53) {

			s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1F, 0x40);
			s2mu106_ktime_msleep(50);
			s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1F, 0x01);

			s2mu106_read_reg_byte(fuelgauge->i2c, 0x53, &reg_OTP_53);
			s2mu106_read_reg_byte(fuelgauge->i2c, 0x52, &reg_OTP_52);

			dev_err(&fuelgauge->i2c->dev, "1st reset after %s: OTP 52(%02x) 53(%02x) "
					"current 52(%02x) 53(%02x)\n", __func__,
					fuelgauge->reg_OTP_52, fuelgauge->reg_OTP_53, reg_OTP_52, reg_OTP_53);

			if (fuelgauge->reg_OTP_52 != reg_OTP_52 || fuelgauge->reg_OTP_53 != reg_OTP_53) {
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1F, 0x40);
				s2mu106_ktime_msleep(50);
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1F, 0x01);
				dev_err(&fuelgauge->i2c->dev, "%s : 2nd reset\n", __func__);
			}
		}

		dev_info(&fuelgauge->i2c->dev, "%s: FG reset\n", __func__);
		s2mu106_reset_fg(fuelgauge);
		por_state = 0x00;
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1F, por_state);

		s2mu106_set_trim_5mohm(fuelgauge);

	}

	mutex_lock(&fuelgauge->fg_lock);

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_RSOC, data) < 0)
		goto err;

	mutex_unlock(&fuelgauge->fg_lock);

	compliment = (data[1] << 8) | (data[0]);

	/* data[] store 2's compliment format number */
	if (compliment & (0x1 << 15)) {
		/* Negative */
		fuelgauge->rsoc = ((~compliment) & 0xFFFF) + 1;
		fuelgauge->rsoc = (fuelgauge->rsoc * (-10000)) / (0x1 << 14);
	} else {
		fuelgauge->rsoc = compliment & 0x7FFF;
		fuelgauge->rsoc = ((fuelgauge->rsoc * 10000) / (0x1 << 14));
	}
	fuelgauge->ui_soc = fuelgauge->rsoc / 100;

	avg_current = s2mu106_get_avgcurrent(fuelgauge);
	if (avg_current == -EINVAL)
		return -EINVAL;
	avg_vbat = s2mu106_get_avgvbat(fuelgauge);
	vbat = s2mu106_get_vbat(fuelgauge);
	curr = s2mu106_get_current(fuelgauge);
	prev_is_charging = fuelgauge->is_charging;
	fuelgauge->is_charging = (curr > 0);
	if (prev_is_charging != fuelgauge->is_charging && fuelgauge->psy_fg)
		power_supply_changed(fuelgauge->psy_fg);


	ret = s2mu106_read_reg_byte(fuelgauge->i2c, 0x46, &temp);
	if ((temp != 0) && (ret >= 0)) {
		fuelgauge->temperature = (temp & (0x1 << 7)) ? (-1 * ((~temp & 0xFF) + 1)) : (temp & 0x7F);
		fuelgauge->temperature *= 10;
		/* recover default value */
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x46, 0x0);
	} else {
		fuelgauge->temperature = 300;
	}



#if (BATCAP_LEARN) || (TEMP_COMPEN)
	fuelgauge->bat_charging = s2mu106_get_bat_charging(fuelgauge);
#endif

#if (TEMP_COMPEN)
	fuelgauge->vm_status = s2mu106_get_vm_status(fuelgauge);
	fuelgauge->avg_curr = avg_current;
	s2mu106_temperature_compensation(fuelgauge);

	dev_dbg(&fuelgauge->i2c->dev, "%s: current_soc (%d), compen_soc (%d), "
			"previous_soc (%d), FG_mode(%s)\n",
			__func__, fuelgauge->rsoc, fuelgauge->soc_r,
			fuelgauge->info.soc, mode_to_str[fuelgauge->mode]);

	fuelgauge->info.soc = fuelgauge->soc_r;
#else
	dev_dbg(&fuelgauge->i2c->dev, "%s: current_soc (%d), previous_soc (%d), FG_mode(%s)\n",
		 __func__, fuelgauge->rsoc, fuelgauge->info.soc, mode_to_str[fuelgauge->mode]);

	fuelgauge->info.soc = fuelgauge->rsoc;
#endif

	float_voltage = 4350;

	float_voltage = (float_voltage * 996) / 1000;

	s2mu106_read_reg_byte(fuelgauge->i2c, 0x4A, &fg_mode_reg);

	dev_dbg(&fuelgauge->i2c->dev, "%s: UI SOC = %d, is_charging = %d, avg_vbat = %d, "
		"float_voltage = %d, avg_current = %d, 0x4A = 0x%02x\n", __func__,
		fuelgauge->ui_soc, fuelgauge->is_charging, avg_vbat,
		float_voltage, avg_current, fg_mode_reg);

	if (is_swelling_status) {
		if (fuelgauge->mode == HIGH_SOC_VOLTAGE_MODE) {
			fuelgauge->mode = CURRENT_MODE;

			s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4A, 0x10);
			s2mu106_read_reg_byte(fuelgauge->i2c, 0x4B, &temp);
			temp &= 0x8F;
			s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4B, temp);

			dev_dbg(&fuelgauge->i2c->dev, "%s: FG is in current mode\n", __func__);
		}
	} else {
		if (((fuelgauge->is_charging == true) && (fuelgauge->ui_soc >= 98) && (avg_current > 50)) ||
				((fuelgauge->is_charging == true) && (avg_vbat > float_voltage) &&
				 (avg_current < s2mu106_fg_check_current_level(fuelgauge) && (avg_current > 50)))) {
			if (fuelgauge->mode == CURRENT_MODE) { /* switch to VOLTAGE_MODE */
				fuelgauge->mode = HIGH_SOC_VOLTAGE_MODE;

				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4A, 0xFF);
				s2mu106_read_reg_byte(fuelgauge->i2c, 0x4B, &temp);
				temp |= 0x70;
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4B, temp);

				dev_dbg(&fuelgauge->i2c->dev, "%s: FG is in high soc voltage mode\n", __func__);
			}
		} else if (avg_current < -50 || avg_current >= s2mu106_fg_check_current_level(fuelgauge)) {
			if (fuelgauge->mode == HIGH_SOC_VOLTAGE_MODE) {
				fuelgauge->mode = CURRENT_MODE;

				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4A, 0x10);
				s2mu106_read_reg_byte(fuelgauge->i2c, 0x4B, &temp);
				temp &= 0x8F;
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4B, temp);

				dev_dbg(&fuelgauge->i2c->dev, "%s: FG is in current mode\n", __func__);
			}
		}
	}

	s2mu106_read_reg_byte(fuelgauge->i2c, 0x67, &reg_0x67);

	if ((avg_vbat > 3400) && (fuelgauge->is_charging == true) &&
			(fuelgauge->rsoc < 400) && ((reg_0x67 & 0x02) == 0x02)) {
		reg_0x67 &= 0xFD;
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x67, reg_0x67);
		pr_debug("%s: 0x67[1] = 0", __func__);
	} else if ((fuelgauge->rsoc > 450) && ((reg_0x67 & 0x02) == 0x00)) {
		reg_0x67 |= 0x02;
		s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x67, reg_0x67);
		pr_debug("%s: 0x67[1] = 1", __func__);
	}

#if (BATCAP_LEARN)
	fuelgauge->capcc = s2mu106_get_cap_cc(fuelgauge);
	fuelgauge->batcap_ocv = s2mu106_get_batcap_ocv(fuelgauge); // CC mode capacity
	fuelgauge->cycle = s2mu106_get_cycle(fuelgauge);
	BATCAP_L_VBAT = (BAT_L_CON[1] == 0) ? 4200:4100;

	if (fuelgauge->temperature >= 200) {
		if (fuelgauge->learn_start == false) {
			if ((fuelgauge->rsoc < 1000) && (fuelgauge->cycle >= BAT_L_CON[0]))
				fuelgauge->learn_start = true;
		} else {
			if ((fuelgauge->cond1_ok == false) && (fuelgauge->bat_charging == false))
				goto batcap_learn_init;

			if (fuelgauge->cond1_ok == false) {
				if (fuelgauge->c1_count >= BAT_L_CON[2]) {
					fuelgauge->cond1_ok = true;
					fuelgauge->c1_count = 0;
				} else {
					if ((vbat >= BATCAP_L_VBAT) && (avg_current < BAT_L_CON[4]) &&
							(fuelgauge->rsoc >= 9700)) {
						fuelgauge->c1_count++;
					} else {
						fuelgauge->c1_count = 0;
					}
				}
			} else {
				if (fuelgauge->c2_count >= BAT_L_CON[3]) {
					s2mu106_batcap_learning(fuelgauge);
					goto batcap_learn_init;
				} else {
					if ((vbat >= (BATCAP_L_VBAT - 100)) && (avg_current > -30) &&
							(avg_current < 30) && (fuelgauge->rsoc >= 9800)) {
						fuelgauge->c2_count++;
					} else {
						fuelgauge->c2_count = 0;

						if (avg_current <= -30)
							goto batcap_learn_init;
					}
				}
			}
		}
	} else {
batcap_learn_init:
		fuelgauge->learn_start = false;
		fuelgauge->cond1_ok  = false;
		fuelgauge->c1_count = 0;
		fuelgauge->c2_count = 0;
	}
#endif

#if (TEMP_COMPEN) && (BATCAP_LEARN)
	fuelgauge->soh = s2mu106_get_soh(fuelgauge);
	fuelgauge->capcc = s2mu106_get_cap_cc(fuelgauge);
	fuelgauge->fcc = s2mu106_get_fullcharge_cap(fuelgauge);
	fuelgauge->rmc = s2mu106_get_remaining_cap(fuelgauge);

	pr_debug("%s: SOC_M = %d, Chg_stat = %d, VM = %d, avbVBAT = %d, avgCURR = %d, avgTEMP = %d, "
			"SOCni = %d, SOC0i = %d, SOCr = %d, SOC_R = %d, "
			"Learning_start = %d, C1_count = %d/%d, C2_count = %d/%d, "
			"BATCAP_OCV_new = %d, SOH = %d, CAP_CC = %d, FCC = %d, RM = %d\n",
			__func__,
			fuelgauge->rsoc, fuelgauge->bat_charging, fuelgauge->vm_status, avg_vbat, avg_current, fuelgauge->temperature,
			fuelgauge->socni, fuelgauge->soc0i, fuelgauge->comp_socr, fuelgauge->soc_r,
			fuelgauge->learn_start, fuelgauge->c1_count, BAT_L_CON[2], fuelgauge->c2_count, BAT_L_CON[3],
			fuelgauge->batcap_ocv_fin, fuelgauge->soh, fuelgauge->capcc, fuelgauge->fcc, fuelgauge->rmc);
#endif

	/* Low voltage W/A, make 0% */
	if (fuelgauge->temperature > fuelgauge->low_temp_limit) {
		if ((avg_vbat < fuelgauge->low_voltage_limit) &&
			(avg_current < -50) && (fuelgauge->rsoc > 300)) {
			low_voltage_limit_cnt++;

			if (low_voltage_limit_cnt >= fuelgauge->low_voltage_limit_cnt) {
				dev_dbg(&fuelgauge->i2c->dev, "%s: Low voltage WA in normal temperature.\n", __func__);

				mutex_lock(&fuelgauge->fg_reset_lock);
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x29, 0x07);

				/* Dumpdone. Re-calculate SOC */
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x1E, 0x0F);
				s2mu106_ktime_msleep(300);

				s2mu106_read_reg_byte(fuelgauge->i2c, 0x29, &temp);
				temp &= 0xFE;
				s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x29, temp);
				mutex_unlock(&fuelgauge->fg_reset_lock);

				low_voltage_limit_cnt = 0;
			}
		} else { 
			low_voltage_limit_cnt = 0;
#if (TEMP_COMPEN)
				fuelgauge->flag_mapping = false;
#endif
		}
	} else {
		if ((avg_vbat < fuelgauge->low_voltage_limit_lowtemp) &&
				(avg_current < -50) && (fuelgauge->info.soc > 100)) {
			dev_dbg(&fuelgauge->i2c->dev, "%s: Low voltage WA in Low temperature. Make UI SOC 0\n", __func__);

			/* Make report SOC 0% */
			fuelgauge->info.soc = 0;
#if (TEMP_COMPEN)
			fuelgauge->soc_r = 0;
#endif
			touch_low_voltage = true;
		}
	}

	/* Low voltage W/A, Maintain UI SOC if battery is relaxing */
	if (touch_low_voltage &&
				(fuelgauge->soc_r == 0) && (fuelgauge->ui_soc > 5)
				&& (avg_vbat > fuelgauge->low_voltage_recover_lowtemp)) {
		fuelgauge->soc_r = fuelgauge->ui_soc * 100;
		fuelgauge->info.soc = fuelgauge->soc_r;
		fuelgauge->init_start = 1;
		touch_low_voltage = false;

		dev_dbg(&fuelgauge->i2c->dev,
				"%s:  Maintain UI SOC by Volt if battery is relaxing SOC_R = %d, info.soc = %d\n",
				__func__, fuelgauge->soc_r, fuelgauge->info.soc);
	}
#if (TEMP_COMPEN)
	/* Low temperature W/A, Maintain UI SOC if battery is relaxing */
	if (((fuelgauge->temperature < fuelgauge->low_temp_limit) &&
				(fuelgauge->soc_r == 0) && (fuelgauge->ui_soc > 10)) &&
			(((avg_current > -60) && (avg_current < 50)) || ((curr > -100) && (curr < 50)))) {
		fuelgauge->soc_r = fuelgauge->ui_soc * 100;
		fuelgauge->info.soc = fuelgauge->soc_r;
		fuelgauge->init_start = 1;

		dev_dbg(&fuelgauge->i2c->dev,
				"%s:  Maintain UI SOC if battery is relaxing SOC_R = %d, info.soc = %d\n",
				__func__, fuelgauge->soc_r, fuelgauge->info.soc);
	}
#endif


	return min(fuelgauge->info.soc, 10000);

err:
	mutex_unlock(&fuelgauge->fg_lock);
	return -EINVAL;
}

static int s2mu106_get_current(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u16 compliment;
	int curr = 0;

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_RCUR_CC, data) < 0)
		return -EINVAL;
	compliment = (data[1] << 8) | (data[0]);
	dev_dbg(&fuelgauge->i2c->dev, "%s: rCUR_CC(0x%4x)\n", __func__, compliment);

	if (compliment & (0x1 << 15)) { /* Charging */
		curr = ((~compliment) & 0xFFFF) + 1;
		curr = (curr * 1000) >> 12;
	} else { /* dischaging */
		curr = compliment & 0x7FFF;
		curr = (curr * (-1000)) >> 12;
	}

	dev_dbg(&fuelgauge->i2c->dev, "%s: current (%d)mA\n", __func__, curr);

	return curr;
}

static int s2mu106_get_ocv(struct s2mu106_fuelgauge_data *fuelgauge)
{
	/* 22 values of mapping table for EVT1*/
	int *soc_arr;
	int *ocv_arr;

	int soc = fuelgauge->info.soc;
	int ocv = 0;

	int high_index = TABLE_SIZE - 1;
	int low_index = 0;
	int mid_index = 0;

	soc_arr = fuelgauge->age_data_info[0].soc_arr_val;
	ocv_arr = fuelgauge->age_data_info[0].ocv_arr_val;

	dev_dbg(&fuelgauge->i2c->dev,
		"%s: soc (%d) soc_arr[TABLE_SIZE-1] (%d) ocv_arr[TABLE_SIZE-1) (%d)\n",
		__func__, soc, soc_arr[TABLE_SIZE-1], ocv_arr[TABLE_SIZE-1]);
	if (soc <= soc_arr[high_index]) {
		ocv = ocv_arr[high_index];
		goto ocv_soc_mapping;
	} else if (soc >= soc_arr[low_index]) {
		ocv = ocv_arr[low_index];
		goto ocv_soc_mapping;
	}
	while (low_index <= high_index) {
		mid_index = (low_index + high_index) >> 1;
		if (soc_arr[mid_index] > soc)
			low_index = mid_index + 1;
		else if (soc_arr[mid_index] < soc)
			high_index = mid_index - 1;
		else {
			ocv = ocv_arr[mid_index];
			goto ocv_soc_mapping;
		}
	}
	high_index = (high_index < 0) ? 0 : high_index;
	low_index = (low_index > TABLE_SIZE - 1) ? TABLE_SIZE - 1 : low_index;
	ocv = ocv_arr[high_index];
	ocv += ((ocv_arr[low_index] - ocv_arr[high_index]) *
					(soc - soc_arr[high_index])) /
					(soc_arr[low_index] - soc_arr[high_index]);

ocv_soc_mapping:

	dev_dbg(&fuelgauge->i2c->dev, "%s: soc (%d), ocv (%d)\n", __func__, soc, ocv);
	return ocv;
}

static int s2mu106_get_avgcurrent(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u16 compliment;
	int curr = 0;

	mutex_lock(&fuelgauge->fg_lock);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x17);

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_MONOUT, data) < 0)
		goto err;
	compliment = (data[1] << 8) | (data[0]);
	dev_dbg(&fuelgauge->i2c->dev, "%s: MONOUT(0x%4x)\n", __func__, compliment);

	if (compliment & (0x1 << 15)) { /* Charging */
		curr = ((~compliment) & 0xFFFF) + 1;
		curr = (curr * 1000) >> 12;
	} else { /* dischaging */
		curr = compliment & 0x7FFF;
		curr = (curr * (-1000)) >> 12;
	}
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x10);

	mutex_unlock(&fuelgauge->fg_lock);

	dev_dbg(&fuelgauge->i2c->dev, "%s: avg current (%d)mA\n", __func__, curr);

	return curr;

err:
	mutex_unlock(&fuelgauge->fg_lock);
	return -EINVAL;
}

static int s2mu106_maintain_avgcurrent(
	struct s2mu106_fuelgauge_data *fuelgauge)
{
	static int cnt;
	int vcell = 0;
	int curr = 0;

	curr = s2mu106_get_avgcurrent(fuelgauge);

	vcell = s2mu106_get_vbat(fuelgauge);
	if ((cnt < 10) && (curr < 0) && (fuelgauge->is_charging) &&
		(vcell < 3500)) {
		curr = 1;
		cnt++;
		dev_dbg(&fuelgauge->i2c->dev, "%s: vcell (%d)mV, modified avg current (%d)mA\n",
				 __func__, vcell, curr);
	}

	return curr;
}

static int s2mu106_get_vbat(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u32 vbat = 0;

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_RVBAT, data) < 0)
		return -EINVAL;

	dev_dbg(&fuelgauge->i2c->dev, "%s: data0 (%d) data1 (%d)\n", __func__, data[0], data[1]);
	vbat = ((data[0] + (data[1] << 8)) * 1000) >> 13;

	dev_dbg(&fuelgauge->i2c->dev, "%s: vbat (%d)\n", __func__, vbat);

	return vbat;
}

static int s2mu106_get_avgvbat(struct s2mu106_fuelgauge_data *fuelgauge)
{
	u8 data[2];
	u16 compliment, avg_vbat;

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x40, 0x08);
	mutex_lock(&fuelgauge->fg_lock);

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x16);

	/* fg_lock stays held across the settle: MONOUT_SEL is a shared
	 * mux (0x16/0x17/0x18/0x27 getters); dropping it would let a
	 * concurrent getter steal MONOUT and corrupt this read. */
	s2mu106_ktime_msleep(50);

	if (s2mu106_read_reg(fuelgauge->i2c, S2MU106_REG_MONOUT, data) < 0)
		goto err;
	compliment = (data[1] << 8) | (data[0]);

	avg_vbat = (compliment * 1000) >> 12;

	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, S2MU106_REG_MONOUT_SEL, 0x10);

	mutex_unlock(&fuelgauge->fg_lock);

	dev_dbg(&fuelgauge->i2c->dev, "%s: avgvbat (%d)\n", __func__, avg_vbat);

	return avg_vbat;

err:
	mutex_unlock(&fuelgauge->fg_lock);
	return -EINVAL;
}

static bool s2mu106_fuelgauge_fuelalert_init(struct i2c_client *client, int soc)
{
	struct s2mu106_fuelgauge_data *fuelgauge = i2c_get_clientdata(client);
	u8 data[2];

	fuelgauge->is_fuel_alerted = false;

	/* 1. Set s2mu106 alert configuration. */
	s2mu106_alert_init(fuelgauge);

	if (s2mu106_read_reg(client, S2MU106_REG_IRQ, data) < 0)
		return -1;

	/*Enable VBAT, SOC */
	data[1] &= 0xfc;

	/*Disable IDLE_ST, INIT)ST */
	data[1] |= 0x0c;

	s2mu106_write_reg(client, S2MU106_REG_IRQ, data);

	dev_dbg(&client->dev, "%s: irq_reg(%02x%02x) irq(%d)\n",
			__func__, data[1], data[0], client->irq);

	return true;
}
/* capacity is 0.1% unit */
static void s2mu106_fg_get_scaled_capacity(
		struct s2mu106_fuelgauge_data *fuelgauge,
		union power_supply_propval *val)
{
	int rawsoc = val->intval;

	val->intval = (val->intval < fuelgauge->pdata->capacity_min) ?
		0 : ((val->intval - fuelgauge->pdata->capacity_min) * 1000 /
		(fuelgauge->capacity_max - fuelgauge->pdata->capacity_min));

	dev_dbg(&fuelgauge->i2c->dev,
			"%s: capacity_max(%d) scaled capacity(%d.%d), raw_soc(%d.%d)\n",
			__func__, fuelgauge->capacity_max,
			val->intval/10, val->intval%10, rawsoc/10, rawsoc%10);
}

/* capacity is integer */
static void s2mu106_fg_get_atomic_capacity(
        struct s2mu106_fuelgauge_data *fuelgauge,
        union power_supply_propval *val)
{
    if (fuelgauge->pdata->capacity_calculation_type &
            SEC_FUELGAUGE_CAPACITY_TYPE_ATOMIC) {
        if (fuelgauge->capacity_old < val->intval)
            val->intval = fuelgauge->capacity_old + 1;
        else if (fuelgauge->capacity_old > val->intval)
            val->intval = fuelgauge->capacity_old - 1;
    }

    /* keep SOC stable in abnormal status */
    if (fuelgauge->pdata->capacity_calculation_type &
            SEC_FUELGAUGE_CAPACITY_TYPE_SKIP_ABNORMAL) {
        if (!fuelgauge->is_charging &&
                fuelgauge->capacity_old < val->intval) {
            dev_err(&fuelgauge->i2c->dev,
                    "%s: capacity (old %d : new %d)\n",
                    __func__, fuelgauge->capacity_old, val->intval);
            val->intval = fuelgauge->capacity_old;
        }
    }

    /* updated old capacity */
    fuelgauge->capacity_old = val->intval;
}

static int s2mu106_fg_check_capacity_max(
		struct s2mu106_fuelgauge_data *fuelgauge, int capacity_max)
{
	int new_capacity_max = capacity_max;

	if (new_capacity_max < (fuelgauge->pdata->capacity_max -
				fuelgauge->pdata->capacity_max_margin - 10)) {
		new_capacity_max =
			(fuelgauge->pdata->capacity_max -
			 fuelgauge->pdata->capacity_max_margin);

		dev_dbg(&fuelgauge->i2c->dev, "%s: set capacity max(%d --> %d)\n",
				__func__, capacity_max, new_capacity_max);
	} else if (new_capacity_max > (fuelgauge->pdata->capacity_max +
				fuelgauge->pdata->capacity_max_margin)) {
		new_capacity_max =
			(fuelgauge->pdata->capacity_max +
			 fuelgauge->pdata->capacity_max_margin);

		dev_dbg(&fuelgauge->i2c->dev, "%s: set capacity max(%d --> %d)\n",
				__func__, capacity_max, new_capacity_max);
	}

	return new_capacity_max;
}

static int s2mu106_fg_calculate_dynamic_scale(
		struct s2mu106_fuelgauge_data *fuelgauge, int capacity)
{
	union power_supply_propval raw_soc_val;
	raw_soc_val.intval = s2mu106_get_rawsoc(fuelgauge) / 10;

	if (raw_soc_val.intval <
		fuelgauge->pdata->capacity_max -
		fuelgauge->pdata->capacity_max_margin) {
		pr_debug("%s: raw soc(%d) is very low, skip routine\n",
			__func__, raw_soc_val.intval);
	} else {
		fuelgauge->capacity_max =
			(raw_soc_val.intval * 100 / (capacity + 1));
		fuelgauge->capacity_old = capacity;

		fuelgauge->capacity_max =
			s2mu106_fg_check_capacity_max(fuelgauge,
			fuelgauge->capacity_max);

		pr_debug("%s: %d is used for capacity_max, capacity(%d)\n",
			__func__, fuelgauge->capacity_max, capacity);
	}

	return fuelgauge->capacity_max;
}

static int s2mu106_fg_get_property(struct power_supply *psy,
	enum power_supply_property psp,
	union power_supply_propval *val)
{
	struct s2mu106_fuelgauge_data *fuelgauge =
		power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = s2mu106_get_vbat(fuelgauge) * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		val->intval = s2mu106_get_avgvbat(fuelgauge) * 1000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = s2mu106_get_ocv(fuelgauge) * 100;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = s2mu106_get_current(fuelgauge) * 1000;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		fuelgauge->current_avg = val->intval =
			s2mu106_maintain_avgcurrent(fuelgauge) * 1000;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = s2mu106_get_rawsoc(fuelgauge) / 10;

		if (fuelgauge->pdata->capacity_calculation_type &
			(SEC_FUELGAUGE_CAPACITY_TYPE_SCALE |
			SEC_FUELGAUGE_CAPACITY_TYPE_DYNAMIC_SCALE)) {
			s2mu106_fg_get_scaled_capacity(fuelgauge, val);

			if (val->intval > 1010) {
				pr_debug("%s : scaled capacity (%d)\n", __func__, val->intval);
				s2mu106_fg_calculate_dynamic_scale(fuelgauge, 100);
			}
		}

		if (val->intval > 1000)
			val->intval = 1000;
		if (val->intval < 0)
			val->intval = 0;
		fuelgauge->raw_capacity = val->intval;

		/* get only integer part */
		val->intval /= 10;

		if ((val->intval > fuelgauge->pdata->fuel_alert_soc) &&
			fuelgauge->is_fuel_alerted) {
			s2mu106_fuelgauge_fuelalert_init(fuelgauge->i2c,
				fuelgauge->pdata->fuel_alert_soc);
		}

		if (fuelgauge->initial_update_of_soc &&
			(fuelgauge->temperature > fuelgauge->low_temp_limit)) {
			fuelgauge->capacity_old = val->intval;
			fuelgauge->initial_update_of_soc = false;
			break;
		}

		if (fuelgauge->sleep_initial_update_of_soc) {
			if (fuelgauge->is_charging) {
				fuelgauge->capacity_old = val->intval;
				fuelgauge->sleep_initial_update_of_soc = false;
				break;
			} else if ((!fuelgauge->is_charging) &&
				(fuelgauge->capacity_old >= val->intval)) {
				fuelgauge->capacity_old = val->intval;
				fuelgauge->sleep_initial_update_of_soc = false;
				break;
			}
		}

		if (fuelgauge->pdata->capacity_calculation_type &
			(SEC_FUELGAUGE_CAPACITY_TYPE_ATOMIC |
			SEC_FUELGAUGE_CAPACITY_TYPE_SKIP_ABNORMAL))
			s2mu106_fg_get_atomic_capacity(fuelgauge, val);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = s2mu106_get_temperature(fuelgauge);
		break;
	case POWER_SUPPLY_PROP_TEMP_AMBIENT:
		val->intval = s2mu106_get_temperature(fuelgauge);
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		/* constant: DS fuelgauge->mode is FG calc mode, not scope enum */
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = fuelgauge->pdata->capacity_full * 1000;
		break;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		fuelgauge->soh = s2mu106_get_soh(fuelgauge);
		val->intval = fuelgauge->soh;
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		val->intval = s2mu106_get_cycle(fuelgauge);
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = fuelgauge->pdata->capacity_full * fuelgauge->raw_capacity;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		/* ponytail: cached-flag STATUS, zero extra I2C; is_charging/ui_soc
		 * refresh on every get_rawsoc (probe + capacity reads). curr==0
		 * reads DISCHARGING not NOT_CHARGING; taper reads CHARGING until
		 * ui_soc hits 100. Refine only with a fresh read after a distinct
		 * read-fail sentinel exists (-EINVAL == -22 mA legit today). */
		if (fuelgauge->is_charging)
			val->intval = fuelgauge->ui_soc >= 100 ?
				POWER_SUPPLY_STATUS_FULL :
				POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void s2mu106_fg_isr_work(struct work_struct *work)
{
	struct s2mu106_fuelgauge_data *fuelgauge =
		container_of(work, struct s2mu106_fuelgauge_data, isr_work.work);
	u8 fg_alert_status = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_STATUS, &fg_alert_status);
	dev_dbg(&fuelgauge->i2c->dev, "%s : fg_alert_status(0x%x)\n",
		__func__, fg_alert_status);

	fg_alert_status &= 0x03;
	if (fg_alert_status & 0x01)
		pr_debug("%s : Battery Level(SOC) is very Low!\n", __func__);

	if (fg_alert_status & 0x02) {
		int voltage = s2mu106_get_vbat(fuelgauge);

		pr_debug("%s : Battery Votage is very Low! (%dmV)\n",
				__func__, voltage);
	}

	if (!fg_alert_status) {
		fuelgauge->is_fuel_alerted = false;
		pr_debug("%s : SOC or Voltage is Good!\n", __func__);
	}
}

static irqreturn_t s2mu106_fg_irq_thread(int irq, void *irq_data)
{
	struct s2mu106_fuelgauge_data *fuelgauge = irq_data;
	u8 fg_irq = 0;

	s2mu106_read_reg_byte(fuelgauge->i2c, S2MU106_REG_IRQ, &fg_irq);
	dev_dbg(&fuelgauge->i2c->dev, "%s: fg_irq(0x%x)\n",
		__func__, fg_irq);

	if (fuelgauge->is_fuel_alerted) {
		return IRQ_HANDLED;
	} else {
		fuelgauge->is_fuel_alerted = true;
		schedule_delayed_work(&fuelgauge->isr_work, 0);
	}

	return IRQ_HANDLED;
}

static int s2mu106_fuelgauge_parse_dt(struct s2mu106_fuelgauge_data *fuelgauge,
			struct device_node *np)
{
	int ret;
	int len, i;
	const __be32 *p;

	ret = of_property_read_u32(np, "fuelgauge,fuel_alert_vol",
		(u32 *)&fuelgauge->pdata->fuel_alert_vol);
	if (ret < 0) {
		fuelgauge->pdata->fuel_alert_vol = 3300;
		pr_err("%s Default value of fuel_alert_vol : %d\n",
			__func__, fuelgauge->pdata->fuel_alert_vol);
	}

	ret = of_property_read_u32(np, "fuelgauge,fuel_alert_soc",
		(u32 *)&fuelgauge->pdata->fuel_alert_soc);
	if (ret < 0)
		pr_err("%s error reading pdata->fuel_alert_soc %d\n", __func__, ret);

	ret = of_property_read_u32(np, "fuelgauge,capacity_max",
		(u32 *)&fuelgauge->pdata->capacity_max);
	if (ret < 0) {
		pr_err("%s error reading capacity_max %d\n", __func__, ret);
		return -EINVAL;
	}

	ret = of_property_read_u32(np, "fuelgauge,capacity_max_margin",
		(u32 *)&fuelgauge->pdata->capacity_max_margin);
	if (ret < 0)
		pr_err("%s error reading capacity_max_margin %d\n", __func__, ret);

	ret = of_property_read_u32(np, "fuelgauge,capacity_min",
		(u32 *)&fuelgauge->pdata->capacity_min);
	if (ret < 0)
		pr_err("%s error reading capacity_min %d\n", __func__, ret);

	ret = of_property_read_u32(np, "fuelgauge,capacity_calculation_type",
		(u32 *)&fuelgauge->pdata->capacity_calculation_type);
	if (ret < 0)
		pr_err("%s error reading capacity_calculation_type %d\n",
			__func__, ret);

	ret = of_property_read_u32(np, "fuelgauge,capacity_full",
		(u32 *)&fuelgauge->pdata->capacity_full);
	if (ret < 0) {
		pr_err("%s error reading pdata->capacity_full %d\n", __func__, ret);
		return -EINVAL;
	}

	ret = of_property_read_u32(np, "fuelgauge,low_temp_limit", (u32 *)&(fuelgauge->low_temp_limit));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,low_temp_limit, use default(100)\n", __func__);
		fuelgauge->low_temp_limit = 100;
	}

	ret = of_property_read_u32(np, "fuelgauge,low_voltage_limit", (u32 *)&(fuelgauge->low_voltage_limit));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,low_voltage_limit, use default(3450)\n", __func__);
		fuelgauge->low_voltage_limit = 3450;
	}

	ret = of_property_read_u32(np, "fuelgauge,low_voltage_limit_lowtemp", (u32 *)&(fuelgauge->low_voltage_limit_lowtemp));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,low_voltage_limit_lowtemp, use default(3450)\n", __func__);
		fuelgauge->low_voltage_limit_lowtemp = 3450;
	}

	ret = of_property_read_u32(np, "fuelgauge,low_voltage_recover_lowtemp", (u32 *)&(fuelgauge->low_voltage_recover_lowtemp));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,low_voltage_recover_lowtemp, use default(3600)\n", __func__);
		fuelgauge->low_voltage_recover_lowtemp = 3600;
	}
	pr_err("%s fuelgauge,low_voltage_limit_lowtemp: %d, recover: %d\n",
		__func__, fuelgauge->low_voltage_limit_lowtemp,
		fuelgauge->low_voltage_recover_lowtemp);

	ret = of_property_read_u32(np, "fuelgauge,i_socr_coeff", (u32 *)&(fuelgauge->i_socr_coeff));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,i_socr_coeff, use default(333)\n", __func__);
		fuelgauge->i_socr_coeff = 333;
	}

	ret = of_property_read_u32(np, "fuelgauge,t_socr_coeff", (u32 *)&(fuelgauge->t_socr_coeff));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,t_socr_coeff, use default(15500)\n", __func__);
		fuelgauge->t_socr_coeff = 15500;
	}

	ret = of_property_read_u32(np, "fuelgauge,val_0x5C", (u32 *)&(fuelgauge->val_0x5C));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,val_0x5C, use default(0x1A)\n", __func__);
		fuelgauge->val_0x5C = 0x1A;
	}

	ret = of_property_read_u32(np, "fuelgauge,low_voltage_limit_cnt", (u32 *)&(fuelgauge->low_voltage_limit_cnt));
	if (ret < 0) {
		pr_err("%s error reading fuelgauge,low_voltage_limit_cnt, use default(1)\n", __func__);
		fuelgauge->low_voltage_limit_cnt = 1;
	}

	/* downstream cable-info full_check_current_1st on A71 */
	fuelgauge->topoff_current = 650;

	p = of_get_property(np, "battery,battery_data", &len);
	if (!p || len < (int)sizeof(fg_age_data_info_t)) {
		pr_warn("%s: missing battery,battery_data, zeroed default\n", __func__);
		len = sizeof(fg_age_data_info_t);
		p = NULL;
	}
	fuelgauge->fg_num_age_step = len / sizeof(fg_age_data_info_t);
	fuelgauge->age_data_info = devm_kzalloc(fuelgauge->dev, len, GFP_KERNEL);
	if (!fuelgauge->age_data_info)
		return -ENOMEM;
	ret = of_property_read_u32_array(np, "battery,battery_data",
		(u32 *)fuelgauge->age_data_info, len / sizeof(u32));
	if (ret && p) {
		pr_err("%s: failed to read battery,battery_data: %d\n", __func__, ret);
		return -EINVAL;
	}

	pr_err("%s: [Long life] fuelgauge->fg_num_age_step %d \n",
		__func__, fuelgauge->fg_num_age_step);

	for (i = 0; i < fuelgauge->fg_num_age_step; i++) {
		pr_err("%s: [Long life] age_step = %d, table3[0] %d, table4[0] %d, batcap[0] %02x, accum[0] %02x, soc_arr[0] %d, ocv_arr[0] %d, volt_tun : %02x\n",
			__func__, i,
			fuelgauge->age_data_info[i].battery_table3[0],
			fuelgauge->age_data_info[i].battery_table4[0],
			fuelgauge->age_data_info[i].batcap[0],
			fuelgauge->age_data_info[i].accum[0],
			fuelgauge->age_data_info[i].soc_arr_val[0],
			fuelgauge->age_data_info[i].ocv_arr_val[0],
			fuelgauge->age_data_info[i].volt_mode_tunning);
	}

	return 0;
}

static const struct of_device_id s2mu106_fuelgauge_match_table[] = {
	{ .compatible = "samsung,s2mu106-fuelgauge", },
	{}
};

static const struct power_supply_desc s2mu106_fuelgauge_power_supply_desc = {
	.name = "s2mu106-fuelgauge",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = s2mu106_fuelgauge_props,
	.num_properties = ARRAY_SIZE(s2mu106_fuelgauge_props),
	.get_property = s2mu106_fg_get_property,
};

static int s2mu106_fuelgauge_probe(struct i2c_client *client)
{
	struct s2mu106_fuelgauge_data *fuelgauge;
	struct power_supply_battery_info *bat_info = NULL;
	union power_supply_propval raw_soc_val;
	struct power_supply_config fuelgauge_cfg = {};
	int ret = 0;
	u8 temp = 0;

	pr_debug("%s: S2MU106 Fuelgauge Driver Loading\n", __func__);

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE))
		return -EIO;

	fuelgauge = devm_kzalloc(&client->dev, sizeof(*fuelgauge), GFP_KERNEL);
	if (!fuelgauge)
		return -ENOMEM;

	mutex_init(&fuelgauge->fg_lock);
	mutex_init(&fuelgauge->fg_reset_lock);
	fuelgauge->factory_internal_resistance_uohm = -EINVAL;

	fuelgauge->i2c = client;
	fuelgauge->dev = &client->dev;
	i2c_set_clientdata(client, fuelgauge);

	fuelgauge->pdata = devm_kzalloc(&client->dev,
		sizeof(*(fuelgauge->pdata)), GFP_KERNEL);
	if (!fuelgauge->pdata)
		return -ENOMEM;

	ret = s2mu106_fuelgauge_parse_dt(fuelgauge, client->dev.of_node);
	if (ret < 0)
		return ret;

	fuelgauge->capacity_max = fuelgauge->pdata->capacity_max;

	fuelgauge_cfg.drv_data = fuelgauge;

	fuelgauge->revision = 0;
	ret = s2mu106_read_reg_byte(fuelgauge->i2c, 0x48, &temp);
	if (ret < 0)
		return ret; /* build150: chip NAKs (-ENXIO); fail fast, do not block deferred probe queue (display) for seconds */
	fuelgauge->revision = (temp & 0xF0) >> 4;

	pr_debug("%s: S2MU106 Fuelgauge revision: 0x%x, reg 0x48 = 0x%x\n",
		__func__, fuelgauge->revision, temp);

	fuelgauge->info.soc = 0;

	/* default CURRENT_MODE setting */
	fuelgauge->mode = CURRENT_MODE;
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4A, 0x10);
	s2mu106_read_reg_byte(fuelgauge->i2c, 0x4B, &temp);
	temp &= 0x8F;
	s2mu106_write_and_verify_reg_byte(fuelgauge->i2c, 0x4B, temp);

	raw_soc_val.intval = s2mu106_get_rawsoc(fuelgauge);
	raw_soc_val.intval = raw_soc_val.intval / 10;

	if (raw_soc_val.intval > fuelgauge->capacity_max)
		s2mu106_fg_calculate_dynamic_scale(fuelgauge, 100);

#if (TEMP_COMPEN)
	fuelgauge->init_start = 1;
	fuelgauge->flag_mapping = false;
#endif
#if (BATCAP_LEARN)
	fuelgauge->learn_start = false;
	fuelgauge->cond1_ok = false;
	fuelgauge->c1_count = 0;
	fuelgauge->c2_count = 0;
#endif

	s2mu106_init_regs(fuelgauge);

	fuelgauge->psy_fg = devm_power_supply_register(&client->dev,
		&s2mu106_fuelgauge_power_supply_desc, &fuelgauge_cfg);
	if (IS_ERR(fuelgauge->psy_fg)) {
		pr_err("%s: Failed to Register psy_fg\n", __func__);
		return PTR_ERR(fuelgauge->psy_fg);
	}

	/* Cache optional monitored-battery info. Core already parsed
	 * psy->battery_info at register (BATTERY type); this second
	 * call follows the stc3117/bq27xxx idiom so the driver can
	 * use charge/resistance directly. Absent phandle (-ENODEV)
	 * keeps parse_dt defaults; hub name-string link untouched.
	 */
	ret = power_supply_get_battery_info(fuelgauge->psy_fg, &bat_info);
	if (!ret && bat_info) {
		if (bat_info->charge_full_design_uah > 0)
			fuelgauge->pdata->capacity_full =
				bat_info->charge_full_design_uah / 1000;
		if (bat_info->factory_internal_resistance_uohm >= 0)
			fuelgauge->factory_internal_resistance_uohm =
				bat_info->factory_internal_resistance_uohm;
		dev_info(&client->dev,
			 "battery info: charge_full_design=%d uAh, "
			 "voltage_max_design=%d uV, factory_resistance=%d uohm\n",
			 bat_info->charge_full_design_uah,
			 bat_info->voltage_max_design_uv,
			 fuelgauge->factory_internal_resistance_uohm);
	}

	fuelgauge->is_fuel_alerted = false;
	if (fuelgauge->pdata->fuel_alert_soc >= 0) {
		s2mu106_fuelgauge_fuelalert_init(fuelgauge->i2c,
			fuelgauge->pdata->fuel_alert_soc);

		if (client->irq > 0) {
			INIT_DELAYED_WORK(&fuelgauge->isr_work, s2mu106_fg_isr_work);

			ret = devm_request_threaded_irq(&client->dev, client->irq,
				NULL, s2mu106_fg_irq_thread, IRQF_ONESHOT,
				"fuelgauge-irq", fuelgauge);
			if (ret) {
				/* Fail-soft: fuel alerts are log-only; never
				 * abort FG probe (deferred-requeue stall) for IRQ.
				 * Matches fuelalert_init-ignored severity above. */
				dev_warn(&client->dev,
					 "%s: Request IRQ failed (%d), continuing without fuel alerts\n",
					 __func__, ret);
			} else {
				ret = enable_irq_wake(client->irq);
				if (ret < 0)
					dev_err(&client->dev,
						"%s: Failed to Enable Wakeup Source(%d)\n",
						__func__, ret);
			}
		}
	}

	fuelgauge->cable_type = SEC_BATTERY_CABLE_NONE;
	fuelgauge->sleep_initial_update_of_soc = false;
	fuelgauge->initial_update_of_soc = true;
#if (TEMP_COMPEN) || (BATCAP_LEARN)
	fuelgauge->bat_charging = false;
#endif
	fuelgauge->probe_done = true;

	pr_debug("%s: S2MU106 Fuelgauge Driver Loaded\n", __func__);
	return 0;
}

static const struct i2c_device_id s2mu106_fuelgauge_id[] = {
	{"s2mu106-fuelgauge", 0},
	{}
};

static int s2mu106_fuelgauge_suspend(struct device *dev)
{
	return 0;
}

static int s2mu106_fuelgauge_resume(struct device *dev)
{
	struct s2mu106_fuelgauge_data *fuelgauge = dev_get_drvdata(dev);

	fuelgauge->sleep_initial_update_of_soc = true;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mu106_fuelgauge_pm_ops,
	s2mu106_fuelgauge_suspend, s2mu106_fuelgauge_resume);

static struct i2c_driver s2mu106_fuelgauge_driver = {
	.driver = {
		.name = "s2mu106-fuelgauge",
		.pm = &s2mu106_fuelgauge_pm_ops,
		.of_match_table = s2mu106_fuelgauge_match_table,
	},
	.probe = s2mu106_fuelgauge_probe,
	.id_table = s2mu106_fuelgauge_id,
};

module_i2c_driver(s2mu106_fuelgauge_driver);

MODULE_DESCRIPTION("Samsung S2MU106 Fuel Gauge Driver");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");

