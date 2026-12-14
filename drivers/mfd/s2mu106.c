// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/mfd/s2mu106.c - MFD core driver for the Samsung S2MU106
 *
 * Trimmed mainline import of downstream s2mu106_core.c (451 lines):
 * shared SMBus helpers (retry x3, i2c_lock), PMICID sanity read and
 * cell registration. Dropped vs downstream:
 *  - MUIC dummy client @0x3E ((0x7C)>>1) and haptic dummy @0x3A:
 *    their cells (MUIC/haptic) are deferred; phantom clients also
 *    collide with the unresolved FLED addressing question.
 *  - powermeter/AFC/MST/regulator cells (deferred tiers).
 *  - PM suspend/resume enable/disable_irq: IRQ chip is masked in
 *    Tier-B (see s2mu106-irq.c), nothing to quiesce.
 *  - downstream remove bug i2c_unregister_device(own client):
 *    devm_mfd_add_devices() removes children; remove only frees IRQ.
 *  - bulk_write/read_word/write_word helpers: no Tier-B/B+ caller
 *    (FLED platform mode uses read_reg/update_reg only).
 * ponytail: raw SMBus helpers, no regmap (downstream never uses
 * regmap either; a regmap rewrite touches every call site for
 * zero functional gain).
 *
 * Copyright (C) 2018 Samsung Electronics
 */
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kconfig.h>
#include <linux/mfd/core.h>
#include <linux/mfd/samsung/s2mu106.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define I2C_RETRY_CNT	3
#define S2MU106_I2C_TIMEOUT_MS	100

/*
 * Deadline is checked between attempts only: it cannot abort a txn
 * already inside i2c_smbus_* (the adapter timeout owns that). The
 * I2C_RETRY_CNT loop bound stays as the tick-independent fallback
 * if jiffies is frozen (cf. sclhi max_loops in i2c-algo-bit.c).
 */

/* Charger cell (Tier-B) + FLED cell (Tier-B+ platform mode of
 * leds-s2mu107.c). The FLED cell carries .of_compatible so mfd-core
 * assigns the child's of_node itself (and skips the cell entirely
 * while the DT child is disabled - scan gate, see board DTS).
 */
static const struct mfd_cell s2mu106_devs[] = {
#if IS_ENABLED(CONFIG_CHARGER_S2MU106)
	{ .name = "s2mu106-charger",
	  .of_compatible = "samsung,s2mu106-charger" },
#endif
#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
	{ .name = "leds-s2mu106",
	  .of_compatible = "qcom,s2mu106-fled" },
#endif
};

int s2mu106_read_reg(struct i2c_client *i2c, u8 reg, u8 *dest)
{
	struct s2mu106_dev *s2mu106 = i2c_get_clientdata(i2c);
	unsigned long deadline;
	int ret, i;

	mutex_lock(&s2mu106->i2c_lock);
	deadline = jiffies + msecs_to_jiffies(S2MU106_I2C_TIMEOUT_MS);
	for (i = 0; i < I2C_RETRY_CNT; ++i) {
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		ret = i2c_smbus_read_byte_data(i2c, reg);
		if (ret >= 0)
			break;
	}
	mutex_unlock(&s2mu106->i2c_lock);
	if (ret < 0) {
		dev_err(&i2c->dev, "%s: reg 0x%x ret %d\n", __func__, reg, ret);
		return ret;
	}

	*dest = ret & 0xff;
	return 0;
}
EXPORT_SYMBOL_GPL(s2mu106_read_reg);

int s2mu106_bulk_read(struct i2c_client *i2c, u8 reg, int count, u8 *buf)
{
	struct s2mu106_dev *s2mu106 = i2c_get_clientdata(i2c);
	unsigned long deadline;
	int ret, i;

	mutex_lock(&s2mu106->i2c_lock);
	deadline = jiffies + msecs_to_jiffies(S2MU106_I2C_TIMEOUT_MS);
	for (i = 0; i < I2C_RETRY_CNT; ++i) {
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		ret = i2c_smbus_read_i2c_block_data(i2c, reg, count, buf);
		if (ret >= 0)
			break;
	}
	mutex_unlock(&s2mu106->i2c_lock);
	if (ret < 0)
		return ret;

	return 0;
}
EXPORT_SYMBOL_GPL(s2mu106_bulk_read);

int s2mu106_write_reg(struct i2c_client *i2c, u8 reg, u8 value)
{
	struct s2mu106_dev *s2mu106 = i2c_get_clientdata(i2c);
	unsigned long deadline;
	int ret, i;

	mutex_lock(&s2mu106->i2c_lock);
	deadline = jiffies + msecs_to_jiffies(S2MU106_I2C_TIMEOUT_MS);
	for (i = 0; i < I2C_RETRY_CNT; ++i) {
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		ret = i2c_smbus_write_byte_data(i2c, reg, value);
		if (ret >= 0)
			break;
	}
	mutex_unlock(&s2mu106->i2c_lock);
	if (ret < 0)
		dev_err(&i2c->dev, "%s: reg 0x%x ret %d\n", __func__, reg, ret);

	return ret;
}
EXPORT_SYMBOL_GPL(s2mu106_write_reg);

/* Lock held across read+modify+write (downstream semantics): the
 * @0x3D client is shared, RMW must be atomic vs other cells.
 */
int s2mu106_update_reg(struct i2c_client *i2c, u8 reg, u8 val, u8 mask)
{
	struct s2mu106_dev *s2mu106 = i2c_get_clientdata(i2c);
	unsigned long deadline;
	int ret, i;
	u8 old_val, new_val;

	mutex_lock(&s2mu106->i2c_lock);
	/* One deadline across both phases: no write if the read
	 * phase already consumed the budget.
	 */
	deadline = jiffies + msecs_to_jiffies(S2MU106_I2C_TIMEOUT_MS);
	for (i = 0; i < I2C_RETRY_CNT; ++i) {
		if (time_after(jiffies, deadline)) {
			ret = -ETIMEDOUT;
			break;
		}
		ret = i2c_smbus_read_byte_data(i2c, reg);
		if (ret >= 0)
			break;
	}
	if (ret >= 0) {
		old_val = ret & 0xff;
		new_val = (val & mask) | (old_val & (~mask));
		for (i = 0; i < I2C_RETRY_CNT; ++i) {
			if (time_after(jiffies, deadline)) {
				ret = -ETIMEDOUT;
				break;
			}
			ret = i2c_smbus_write_byte_data(i2c, reg, new_val);
			if (ret >= 0)
				break;
		}
	}
	mutex_unlock(&s2mu106->i2c_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(s2mu106_update_reg);

static int s2mu106_i2c_probe(struct i2c_client *i2c)
{
	struct s2mu106_dev *s2mu106;
	u8 temp;
	int ret;

	if (!i2c_check_functionality(i2c->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EIO;

	s2mu106 = devm_kzalloc(&i2c->dev, sizeof(*s2mu106), GFP_KERNEL);
	if (!s2mu106)
		return -ENOMEM;

	s2mu106->dev = &i2c->dev;
	s2mu106->i2c = i2c;
	mutex_init(&s2mu106->i2c_lock);
	i2c_set_clientdata(i2c, s2mu106);

	/* Optional: charger is polling-only in Tier-B, IRQ chip
	 * registers masked (s2mu106-irq.c). DT prop pairs with
	 * "s2mu106,irq-gpios" (gpiod naming), not downstream's
	 * legacy "s2mu106,irq-gpio" + gpio_to_irq().
	 */
	s2mu106->irq_gpio = devm_gpiod_get_optional(&i2c->dev, "s2mu106,irq",
						    GPIOD_IN);
	if (IS_ERR(s2mu106->irq_gpio))
		return dev_err_probe(&i2c->dev, PTR_ERR(s2mu106->irq_gpio),
				     "failed to get irq gpio\n");
	if (s2mu106->irq_gpio) {
		s2mu106->irq = gpiod_to_irq(s2mu106->irq_gpio);
		if (s2mu106->irq < 0) {
			dev_warn(&i2c->dev, "irq gpio has no irq: %d\n",
				 s2mu106->irq);
			s2mu106->irq = 0;
		}
	}

	s2mu106->wakeup = device_property_read_bool(&i2c->dev,
						    "s2mu106,wakeup");

	ret = s2mu106_read_reg(i2c, S2MU106_REG_PMICID, &temp);
	if (ret < 0)
		return dev_err_probe(&i2c->dev, ret, "PMICID read failed\n");

	s2mu106->pmic_ver = temp & S2MU106_REG_PMICID_MASK;
	dev_info(&i2c->dev, "S2MU106 PMIC version 0x%x\n", s2mu106->pmic_ver);

	ret = s2mu106_irq_init(s2mu106);
	if (ret)
		return dev_err_probe(&i2c->dev, ret, "failed to init irq\n");

	ret = devm_mfd_add_devices(&i2c->dev, PLATFORM_DEVID_NONE,
				   s2mu106_devs, ARRAY_SIZE(s2mu106_devs),
				   NULL, 0, NULL);
	if (ret) {
		s2mu106_irq_exit(s2mu106);
		return dev_err_probe(&i2c->dev, ret,
				     "failed to add mfd devices\n");
	}

	if (s2mu106->wakeup)
		device_init_wakeup(&i2c->dev, true);

	return 0;
}

static void s2mu106_i2c_remove(struct i2c_client *i2c)
{
	struct s2mu106_dev *s2mu106 = i2c_get_clientdata(i2c);

	/* Children are devm-removed by the driver core after this.
	 * Downstream also unregistered its own client here - bug,
	 * deliberately not ported.
	 */
	s2mu106_irq_exit(s2mu106);
}

static const struct i2c_device_id s2mu106_i2c_id[] = {
	{ MFD_DEV_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mu106_i2c_id);

static const struct of_device_id s2mu106_i2c_dt_ids[] = {
	{ .compatible = "samsung,s2mu106mfd" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mu106_i2c_dt_ids);

static struct i2c_driver s2mu106_i2c_driver = {
	.driver = {
		.name = MFD_DEV_NAME,
		.of_match_table = s2mu106_i2c_dt_ids,
	},
	.probe = s2mu106_i2c_probe,
	.remove = s2mu106_i2c_remove,
	.id_table = s2mu106_i2c_id,
};
module_i2c_driver(s2mu106_i2c_driver);

MODULE_DESCRIPTION("s2mu106 multi-function core driver");
MODULE_AUTHOR("Samsung Electronics");
MODULE_LICENSE("GPL");
