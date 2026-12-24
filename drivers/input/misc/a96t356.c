// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOV A96T356 grip sensor (Samsung Galaxy A71, two chips at 0x21/0x20
 * on one i2c-gpio bus).
 *
 * Minimal mainline port of the downstream Samsung A96T3X6 driver
 * (drivers/sensors/a96t3x6{,_sub}.c). Register map, command values,
 * timings and the REL_MISC press/release encoding are copied 1:1 from
 * downstream a96t3x6.h / a96t3x6.c. Dropped for v1: firmware download
 * (stock A71 defconfig has CONFIG_SENSORS_FW_VENDOR off), the Samsung
 * sensors class / sysfs symlink plumbing, the wakelock API, and the
 * muic/pdic/vbus/earjack notifiers. One parametrised driver serves
 * both chips; the only per-chip differences are the I2C address,
 * IRQ GPIO, dvdd rail and the input device name.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

/* Registers (downstream a96t3x6.h, values unchanged). */
#define A96_REG_FW_VER		0x01
#define A96_REG_BTNSTATUS	0x07
#define A96_REG_MODEL_NO	0x14
#define A96_REG_SAR_MODE	0x17
#define A96_REG_SAR_ENABLE	0x24
#define A96_REG_SAR_NOISE_THRESHOLD	0x26
#define A96_REG_SAR_DIFFDATA	0x2a
#define A96_REG_SAR_RAWDATA	0x2e
#define A96_REG_SAR_THRESHOLD	0x32

#define A96_REG_GRIP_ALWAYS_ACTIVE	0x20
#define A96_GRIP_ALWAYS_ACTIVE_READY	0x21

/* Commands (downstream a96t3x6.h). */
#define A96_CMD_ON		0x20
#define A96_CMD_OFF		0x10

#define A96_RESET_DELAY_MS	150	/* downstream RESET_DELAY 150000 us */
#define A96_POWER_CYCLE_MS	50	/* downstream reset_for_bootmode */

struct a96_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct regulator *regulator;	/* optional dvdd rail */
	struct mutex lock;
	struct mutex state_lock;

	u16 diff;
	u16 diff_d;
	u16 grip_raw;
	u16 grip_raw_d;
	u16 grip_event;
	bool enabled;
	bool irq_active;
	bool irq_wake_enabled;
	bool skip_event;
	bool sar_mode;
	bool sar_only_suspend_set;
	unsigned int recovery_retries;
};

#define A96_MAX_RECOVERY_RETRIES	3

static int a96_i2c_read(struct a96_data *data, u8 reg, u8 *val, unsigned int len)
{
	struct i2c_client *client = data->client;
	struct i2c_msg msgs[2] = {
		{ .addr = client->addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = len, .buf = val },
	};
	int ret;

	mutex_lock(&data->lock);
	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	mutex_unlock(&data->lock);
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

static int a96_i2c_write(struct a96_data *data, u8 reg, u8 val)
{
	struct i2c_client *client = data->client;
	u8 buf[2] = { reg, val };
	int ret;

	mutex_lock(&data->lock);
	ret = i2c_master_send(client, buf, sizeof(buf));
	mutex_unlock(&data->lock);
	if (ret < 0)
		return ret;

	return ret == sizeof(buf) ? 0 : -EIO;
}

static int a96_power_cycle(struct a96_data *data)
{
	int ret;

	if (!data->regulator)
		return 0;
	regulator_disable(data->regulator);
	usleep_range(A96_POWER_CYCLE_MS * 1000, A96_POWER_CYCLE_MS * 1000);
	ret = regulator_enable(data->regulator);
	if (ret)
		dev_err(&data->client->dev, "grip regulator re-enable failed: %d\n",
			ret);
	return ret;
}

static int a96_diff_getdata(struct a96_data *data)
{
	u8 r_buf[4] = {0};
	int ret;

	ret = a96_i2c_read(data, A96_REG_SAR_DIFFDATA, r_buf, sizeof(r_buf));
	if (ret < 0) {
		dev_err(&data->client->dev, "diff read failed (%d)\n", ret);
		return ret;
	}

	data->diff = (r_buf[0] << 8) | r_buf[1];
	data->diff_d = (r_buf[2] << 8) | r_buf[3];
	return 0;
}

static int a96_check_first_status(struct a96_data *data)
{
	u8 r_buf[4];
	u16 grip_thd;
	int ret;

	if (data->skip_event)
		return 0;

	ret = a96_i2c_read(data, A96_REG_SAR_THRESHOLD, r_buf, sizeof(r_buf));
	if (ret < 0)
		return ret;
	grip_thd = (r_buf[0] << 8) | r_buf[1];

	ret = a96_diff_getdata(data);
	if (ret < 0)
		return ret;

	if (grip_thd < data->diff)
		input_report_rel(data->input, REL_MISC, 1);
	else
		input_report_rel(data->input, REL_MISC, 2);
	input_sync(data->input);
	return 0;
}

static int __a96_sar_only_mode(struct a96_data *data, bool on);

static int __a96_set_enable(struct a96_data *data, bool enable, bool force)
{
	struct device *dev = &data->client->dev;
	int ret;

	if (!force && data->enabled == enable)
		return 0;

	if (enable) {
		ret = a96_i2c_write(data, A96_REG_SAR_ENABLE, A96_CMD_ON);
		if (ret < 0) {
			dev_err(dev, "failed to enable grip irq\n");
			return ret;
		}
		ret = a96_check_first_status(data);
		if (ret < 0)
			goto err_off;

		if (device_may_wakeup(dev) && !data->irq_wake_enabled) {
			ret = enable_irq_wake(data->client->irq);
			if (ret) {
				dev_err(dev, "failed to enable IRQ wake: %d\n", ret);
				goto err_off;
			}
			data->irq_wake_enabled = true;
		}

		if (!data->irq_active) {
			enable_irq(data->client->irq);
			data->irq_active = true;
		}
		data->enabled = true;
		data->recovery_retries = 0;
		return 0;

err_off:
		a96_i2c_write(data, A96_REG_SAR_ENABLE, A96_CMD_OFF);
		if (data->irq_wake_enabled) {
			disable_irq_wake(data->client->irq);
			data->irq_wake_enabled = false;
		}
		return ret;
	}

	if (data->sar_mode) {
		ret = __a96_sar_only_mode(data, false);
		if (ret)
			return ret;
	}

	ret = a96_i2c_write(data, A96_REG_SAR_ENABLE, A96_CMD_OFF);
	if (ret < 0) {
		dev_err(dev, "failed to disable grip irq\n");
		return ret;
	}

	if (data->irq_wake_enabled) {
		disable_irq_wake(data->client->irq);
		data->irq_wake_enabled = false;
	}
	if (data->irq_active) {
		disable_irq(data->client->irq);
		data->irq_active = false;
	}
	data->enabled = false;
	return 0;
}

static int a96_set_enable(struct a96_data *data, bool enable, bool force)
{
	int ret;

	mutex_lock(&data->state_lock);
	ret = __a96_set_enable(data, enable, force);
	mutex_unlock(&data->state_lock);
	return ret;
}

static int __a96_sar_only_mode(struct a96_data *data, bool on)
{
	u8 cmd = on ? A96_CMD_ON : A96_CMD_OFF;
	u8 r_buf = 0;
	int ret;

	if (data->sar_mode == on)
		return 0;

	ret = a96_i2c_write(data, A96_REG_SAR_MODE, cmd);
	if (ret < 0) {
		dev_err(&data->client->dev, "sar mode write fail\n");
		return ret;
	}
	usleep_range(40000, 40000);
	ret = a96_i2c_read(data, A96_REG_SAR_MODE, &r_buf, 1);
	if (ret < 0) {
		dev_err(&data->client->dev, "sar mode read fail\n");
		return ret;
	}
	if (r_buf != cmd)
		return -EIO;

	data->sar_mode = on;
	return 0;
}

static int a96_reset(struct a96_data *data)
{
	struct device *dev = &data->client->dev;
	int ret;

	mutex_lock(&data->state_lock);
	if (!data->enabled) {
		mutex_unlock(&data->state_lock);
		return 0;
	}

	if (data->recovery_retries >= A96_MAX_RECOVERY_RETRIES) {
		if (data->irq_active) {
			disable_irq_nosync(data->client->irq);
			data->irq_active = false;
		}
		data->enabled = false;
		mutex_unlock(&data->state_lock);
		dev_err_ratelimited(dev,
			"grip sensor recovery failed %u times, disabling until re-enabled\n",
			data->recovery_retries);
		return -EIO;
	}
	data->recovery_retries++;

	if (data->irq_active) {
		disable_irq_nosync(data->client->irq);
		data->irq_active = false;
	}
	data->enabled = false;
	/*
	 * The power cycle resets the controller, including SAR-only mode.
	 * Reapply the previously requested mode after re-enabling.
	 */
	ret = a96_power_cycle(data);
	if (ret)
		goto unlock;
	usleep_range(A96_RESET_DELAY_MS * 1000, A96_RESET_DELAY_MS * 1000);
	{
		bool sar_mode = data->sar_mode;

		data->sar_mode = false;
		ret = __a96_set_enable(data, true, true);
		if (!ret && sar_mode)
			ret = __a96_sar_only_mode(data, true);
	}
unlock:
	mutex_unlock(&data->state_lock);
	if (ret)
		dev_err(dev, "grip sensor reset failed: %d\n", ret);
	return ret;
}

static int a96_sar_only_mode(struct a96_data *data, bool on)
{
	int ret;

	mutex_lock(&data->state_lock);
	ret = __a96_sar_only_mode(data, on);
	mutex_unlock(&data->state_lock);
	return ret;
}

static int a96_always_active(struct a96_data *data, bool on)
{
	u8 cmd = on ? A96_CMD_ON : A96_CMD_OFF;
	u8 r_buf = 0;
	int ret;

	ret = a96_i2c_write(data, A96_REG_GRIP_ALWAYS_ACTIVE, cmd);
	if (ret < 0)
		return ret;
	msleep(20);
	ret = a96_i2c_read(data, A96_REG_GRIP_ALWAYS_ACTIVE, &r_buf, 1);
	if (ret < 0)
		return ret;
	if ((cmd == A96_CMD_ON && r_buf == A96_GRIP_ALWAYS_ACTIVE_READY) ||
	    (cmd == A96_CMD_OFF && r_buf == A96_CMD_OFF))
		return 0;
	return -EIO;
}

/*
 * Reliability check only (v1 has no firmware download): the chip must
 * answer REG_MODEL_NO, as in downstream's non-FW_VENDOR probe path.
 */
static int a96_read_versions(struct a96_data *data, u8 *fw_ver, u8 *md_ver)
{
	int ret;

	ret = a96_always_active(data, true);
	if (ret < 0)
		return ret;
	ret = a96_i2c_read(data, A96_REG_MODEL_NO, md_ver, 1);
	if (!ret)
		ret = a96_i2c_read(data, A96_REG_FW_VER, fw_ver, 1);
	{
		int ret2 = a96_always_active(data, false);

		if (!ret)
			ret = ret2;
	}
	return ret;
}

static irqreturn_t a96_interrupt(int irq, void *dev_id)
{
	struct a96_data *data = dev_id;
	u8 buf = 0;
	unsigned int grip_data;
	bool grip_press;
	int ret;

	pm_wakeup_event(&data->client->dev, 0);

	ret = a96_i2c_read(data, A96_REG_BTNSTATUS, &buf, 1);
	if (ret < 0) {
		dev_err(&data->client->dev, "btnstatus read fail (%d)\n", ret);
		a96_reset(data);
		return IRQ_HANDLED;
	}

	data->recovery_retries = 0;
	grip_data = (buf >> 4) & 0x03;
	grip_press = !(grip_data % 2);

	if (grip_data && !data->skip_event) {
		input_report_rel(data->input, REL_MISC, grip_press ? 1 : 2);
		input_sync(data->input);
		data->grip_event = grip_press;
	}
	a96_diff_getdata(data);

	return IRQ_HANDLED;
}

/* --- sysfs subset (downstream attribute semantics, plain device) --- */

static ssize_t grip_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct a96_data *data = dev_get_drvdata(dev);
	int ret;

	ret = a96_diff_getdata(data);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%u,%u\n", data->diff, data->diff_d);
}
static DEVICE_ATTR_RO(grip);

static ssize_t grip_raw_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct a96_data *data = dev_get_drvdata(dev);
	u8 r_buf[4];
	int ret;

	ret = a96_i2c_read(data, A96_REG_SAR_RAWDATA, r_buf, sizeof(r_buf));
	if (ret < 0)
		return ret;
	data->grip_raw = (r_buf[0] << 8) | r_buf[1];
	data->grip_raw_d = (r_buf[2] << 8) | r_buf[3];
	return sysfs_emit(buf, "%u,%u\n", data->grip_raw, data->grip_raw_d);
}
static DEVICE_ATTR_RO(grip_raw);

static ssize_t grip_threshold_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct a96_data *data = dev_get_drvdata(dev);
	u8 r_buf[4];
	u16 press, release, noise;
	int ret;

	ret = a96_i2c_read(data, A96_REG_SAR_THRESHOLD, r_buf, sizeof(r_buf));
	if (ret < 0)
		return ret;
	press = (r_buf[0] << 8) | r_buf[1];
	release = (r_buf[2] << 8) | r_buf[3];
	ret = a96_i2c_read(data, A96_REG_SAR_NOISE_THRESHOLD, r_buf, 2);
	if (ret < 0)
		return ret;
	noise = (r_buf[0] << 8) | r_buf[1];
	return sysfs_emit(buf, "%u,%u,%u\n", press, release, noise);
}
static DEVICE_ATTR_RO(grip_threshold);

static ssize_t grip_check_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct a96_data *data = dev_get_drvdata(dev);
	int ret;

	ret = a96_diff_getdata(data);
	if (ret < 0)
		return ret;
	return sysfs_emit(buf, "%d\n", data->grip_event);
}
static DEVICE_ATTR_RO(grip_check);

/* Downstream grip_sar_enable semantics: 0=off, 1=on, 2=skip, 3=cancel skip. */
static ssize_t grip_sar_enable_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct a96_data *data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", !data->skip_event);
}

static ssize_t grip_sar_enable_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct a96_data *data = dev_get_drvdata(dev);
	unsigned int enable;
	int ret;

	ret = kstrtouint(buf, 10, &enable);
	if (ret < 0 || enable > 3)
		return -EINVAL;

	switch (enable) {
	case 2:
		data->skip_event = true;
		input_report_rel(data->input, REL_MISC, 2);
		input_sync(data->input);
		break;
	case 3:
		data->skip_event = false;
		break;
	default:
		ret = a96_set_enable(data, enable == 1, false);
		if (ret < 0)
			return ret;
		break;
	}
	return count;
}
static DEVICE_ATTR_RW(grip_sar_enable);

static ssize_t grip_sar_only_mode_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct a96_data *data = dev_get_drvdata(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret < 0 || mode > 1)
		return -EINVAL;
	ret = a96_sar_only_mode(data, mode == 1);
	if (ret < 0)
		return ret;
	return count;
}
static DEVICE_ATTR_WO(grip_sar_only_mode);

static struct attribute *a96_attrs[] = {
	&dev_attr_grip.attr,
	&dev_attr_grip_raw.attr,
	&dev_attr_grip_threshold.attr,
	&dev_attr_grip_check.attr,
	&dev_attr_grip_sar_enable.attr,
	&dev_attr_grip_sar_only_mode.attr,
	NULL,
};

static const struct attribute_group a96_attr_group = {
	.attrs = a96_attrs,
};

static int a96_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct a96_data *data;
	struct input_dev *input;
	const char *input_name;
	u8 fw_ver = 0, md_ver = 0;
	bool input_registered = false;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;
	if (client->irq <= 0)
		return -ENXIO;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->client = client;
	mutex_init(&data->lock);
	mutex_init(&data->state_lock);
	i2c_set_clientdata(client, data);

	data->regulator = devm_regulator_get_optional(dev, "dvdd");
	if (IS_ERR(data->regulator)) {
		if (PTR_ERR(data->regulator) == -ENODEV)
			data->regulator = NULL;
		else
			return PTR_ERR(data->regulator);
	}
	if (data->regulator) {
		ret = regulator_enable(data->regulator);
		if (ret)
			return ret;
	}
	/* Downstream probe powers the chip, then waits RESET_DELAY. */
	usleep_range(A96_RESET_DELAY_MS * 1000, A96_RESET_DELAY_MS * 1000);

	ret = a96_read_versions(data, &fw_ver, &md_ver);
	if (ret) {
		dev_err(dev, "i2c read of model_no failed (%d)\n", ret);
		goto err_regulator;
	}
	dev_dbg(dev, "model_no=0x%02x fw_ver=0x%02x addr=0x%02x\n",
		md_ver, fw_ver, client->addr);

	input_name = (uintptr_t)i2c_get_match_data(client) ?
			"grip_sensor_sub" : "grip_sensor";

	input = devm_input_allocate_device(dev);
	if (!input) {
		ret = -ENOMEM;
		goto err_regulator;
	}
	data->input = input;
	input->name = input_name;
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_REL, REL_MISC);
	input_set_drvdata(input, data);

	ret = input_register_device(input);
	if (ret)
		goto err_regulator;
	input_registered = true;

	ret = devm_device_add_group(dev, &a96_attr_group);
	if (ret)
		goto err_input;

	ret = devm_request_threaded_irq(dev, client->irq, NULL, a96_interrupt,
			IRQF_TRIGGER_LOW | IRQF_ONESHOT, input_name, data);
	if (ret < 0) {
		dev_err(dev, "failed to register interrupt (%d)\n", ret);
		goto err_input;
	}
	disable_irq(client->irq);

	device_init_wakeup(dev, true);

	/* Start sensing (downstream leaves this to the HAL via sysfs). */
	ret = a96_set_enable(data, true, false);
	if (ret)
		goto err_input;
	return 0;

err_input:
	device_init_wakeup(dev, false);
	if (input_registered)
		input_unregister_device(input);
err_regulator:
	if (data->regulator)
		regulator_disable(data->regulator);
	return ret;
}

static void a96_remove(struct i2c_client *client)
{
	struct a96_data *data = i2c_get_clientdata(client);

	if (data->enabled)
		a96_set_enable(data, false, false);
	device_init_wakeup(&client->dev, false);
	if (data->regulator)
		regulator_disable(data->regulator);
	mutex_destroy(&data->state_lock);
	mutex_destroy(&data->lock);
}

static int a96_suspend(struct device *dev)
{
	struct a96_data *data = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&data->state_lock);
	data->sar_only_suspend_set = false;
	if (data->enabled && !data->sar_mode) {
		ret = __a96_sar_only_mode(data, true);
		if (!ret)
			data->sar_only_suspend_set = true;
	}
	mutex_unlock(&data->state_lock);
	return ret;
}

static int a96_resume(struct device *dev)
{
	struct a96_data *data = dev_get_drvdata(dev);
	int ret = 0;

	mutex_lock(&data->state_lock);
	if (data->enabled && data->sar_only_suspend_set) {
		ret = __a96_sar_only_mode(data, false);
		if (!ret)
			data->sar_only_suspend_set = false;
	}
	mutex_unlock(&data->state_lock);
	return ret;
}

static const struct i2c_device_id a96_id[] = {
	{ "a96t356", 0 },
	{ "a96t356-sub", 1 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, a96_id);

static const struct of_device_id a96_of_match[] = {
	{ .compatible = "abov,a96t356", .data = (void *)0 },
	{ .compatible = "abov,a96t356-sub", .data = (void *)1 },
	{ }
};
MODULE_DEVICE_TABLE(of, a96_of_match);

static DEFINE_SIMPLE_DEV_PM_OPS(a96_pm_ops, a96_suspend, a96_resume);

static struct i2c_driver a96_driver = {
	.driver = {
		.name = "a96t356",
		.of_match_table = a96_of_match,
		.pm = &a96_pm_ops,
	},
	.probe = a96_probe,
	.remove = a96_remove,
	.id_table = a96_id,
};
module_i2c_driver(a96_driver);

MODULE_AUTHOR("Samsung Electronics");
MODULE_DESCRIPTION("ABOV A96T356 grip sensor driver");
MODULE_LICENSE("GPL");
