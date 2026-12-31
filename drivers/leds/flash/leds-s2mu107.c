// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MU106/S2MU107 flash LED driver (GPIO control mode).
 *
 * Flash/torch currents are programmed over I2C, while firing is done
 * through the CAM_FLASH_EN/CAM_TORCH_EN GPIOs (the CTRL1 bits select
 * GPIO control). The two chips use different register layouts, selected
 * by compatible: S2MU107 uses the 0x12..0x1F FLED block, S2MU106 uses
 * the 0x53..0x67 FLED block in the shared MFD @0x3D register space.
 * S2MU106 flash operations request the charger's flash mode before
 * asserting the flash GPIO so the charger output is off during the
 * high-current pulse; S2MU107 uses its companion switching charger.
 *
 * The driver supports a standalone i2c client and a platform child of
 * the s2mu106 MFD; the A71 board uses the MFD child with the parent
 * @0x3D i2c client and the core SMBus helpers, which serialize charger
 * and FLED register updates on the shared bus.
 */

#include <linux/bits.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kconfig.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/property.h>

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH) || IS_ENABLED(CONFIG_CHARGER_S2MU106)
#include <linux/mfd/samsung/s2mu106.h>
#endif
#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
#include <linux/platform_device.h>
#endif

#define S2MU107_REG_FLASH_CURR		0x12
#define S2MU107_REG_TORCH_CURR		0x13
#define S2MU107_REG_CTRL0		0x15
#define S2MU107_REG_CTRL1		0x16
#define S2MU107_REG_TEST2		0x1d
#define S2MU107_REG_TEST_CTRL		0x25

#define S2MU106_REG_FLASH_CURR_CH1	0x53
#define S2MU106_REG_TORCH_CURR_CH1	0x54
#define S2MU106_REG_CTRL0		0x5c
#define S2MU106_REG_CTRL1		0x5d
#define S2MU106_REG_TEST3		0x66
#define S2MU106_REG_TEST4		0x67
#define S2MU106_REG_BOOST_FREQ		0x99
#define S2MU106_REG_SMPL_WA		0x21
#define S2MU106_REG_FLED_WA		0x89

#define S2MU107_CURR_MASK		GENMASK(5, 0)
#define S2MU107_MODE_MASK		GENMASK(7, 6)
#define S2MU107_MODE_SHIFT		6
#define S2MU107_MODE_AUTO		0
#define S2MU107_MODE_SYS		3
#define S2MU107_EN_FLED_PRE		BIT(5)
#define S2MU107_FLASH_EN_MASK		GENMASK(5, 4)
#define S2MU107_FLASH_EN_GPIO		BIT(4)
#define S2MU107_TORCH_EN_MASK		GENMASK(1, 0)
#define S2MU107_TORCH_EN_GPIO		BIT(1)

#define S2MU106_FLASH_EN_MASK		GENMASK(5, 3)
#define S2MU106_FLASH_EN_GPIO		BIT(3)
#define S2MU106_TORCH_EN_MASK		GENMASK(2, 0)
#define S2MU106_TORCH_EN_GPIO		BIT(1)
#define S2MU106_BOOST_FREQ_VAL		0x7
#define S2MU106_BOOST_FREQ_MASK		GENMASK(3, 1)
#define S2MU106_AUTO_BOOST_TEST3	BIT(5)
#define S2MU106_AUTO_BOOST_TEST4	BIT(6)
#define S2MU106_SMPL_WA_VAL		BIT(2)
#define S2MU106_SMPL_WA_MASK		GENMASK(2, 0)
#define S2MU106_FLED_WA_MASK		GENMASK(1, 0)
#define S2MU106_CHANNELS		3
#define S2MU107_TEST_CTRL_VAL		0x06
#define S2MU107_TEST_CTRL_MASK		GENMASK(2, 1)
#define S2MU107_AUTO_BOOST_TEST2	GENMASK(6, 5)

#define S2MU107_FLASH_CURR_MIN_MA	50
#define S2MU107_FLASH_CURR_MAX_MA	1500
#define S2MU106_FLASH_CURR_MAX_MA	1600
#define S2MU107_FLASH_CURR_STEP_MA	50
#define S2MU107_TORCH_CURR_MIN_MA	10
#define S2MU107_TORCH_CURR_MAX_MA	320
#define S2MU107_TORCH_CURR_STEP_MA	10

#define UA_PER_MA			1000

enum s2mu107_variant {
	S2MU107_VARIANT_107,
	S2MU107_VARIANT_106,
};

struct s2mu107_priv {
	struct i2c_client *client;
	bool shared;	/* client is parent MFD @0x3D: use core helpers */
	enum s2mu107_variant variant;
	struct mutex lock;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pinctrl_default;
	struct pinctrl_state *pinctrl_sleep;
	struct gpio_desc *flash_gpio;
	struct gpio_desc *torch_gpio;
	struct power_supply *psy_chg;
	struct led_classdev_flash flash;
	u32 flash_max_ma;
	u32 torch_max_ma;
	enum led_brightness torch_level;
	bool flash_on;
};

/* The helpers below must be called with priv->lock held. */

static int s2mu107_read_reg(struct s2mu107_priv *priv, u8 reg, u8 *val)
{
#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
	/* Shared @0x3D client: use the MFD helpers. */
	if (priv->shared)
		return s2mu106_read_reg(priv->client, reg, val);
#endif
	int ret = i2c_smbus_read_byte_data(priv->client, reg);

	if (ret < 0)
		return ret;

	*val = ret;
	return 0;
}

static int s2mu107_update_reg(struct s2mu107_priv *priv, u8 reg, u8 val, u8 mask)
{
#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
	/* Atomic RMW under the core lock (charger shares this client). */
	if (priv->shared)
		return s2mu106_update_reg(priv->client, reg, val, mask);
#endif
	u8 old;
	int ret;

	ret = s2mu107_read_reg(priv, reg, &old);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(priv->client, reg,
					(old & ~mask) | (val & mask));
	return ret < 0 ? ret : 0;
}

static int s2mu107_charger_update_reg(struct s2mu107_priv *priv, u8 reg,
				      u8 val, u8 mask)
{
#if IS_ENABLED(CONFIG_CHARGER_S2MU106)
	if (!priv->psy_chg)
		return -ENODEV;
	return s2mu106_charger_update_reg(priv->psy_chg, reg, val, mask);
#else
	return 0;
#endif
}

static int s2mu107_set_flash_curr(struct s2mu107_priv *priv, u32 ma)
{
	u8 reg = priv->variant == S2MU107_VARIANT_106 ?
		 S2MU106_REG_FLASH_CURR_CH1 : S2MU107_REG_FLASH_CURR;
	u8 data;

	ma = clamp(ma, (u32)S2MU107_FLASH_CURR_MIN_MA, priv->flash_max_ma);
	data = (ma - S2MU107_FLASH_CURR_MIN_MA) / S2MU107_FLASH_CURR_STEP_MA;

	return s2mu107_update_reg(priv, reg, data, S2MU107_CURR_MASK);
}

static int s2mu107_set_torch_curr(struct s2mu107_priv *priv, u32 ma)
{
	u8 reg = priv->variant == S2MU107_VARIANT_106 ?
		 S2MU106_REG_TORCH_CURR_CH1 : S2MU107_REG_TORCH_CURR;
	u8 data;

	ma = clamp(ma, (u32)S2MU107_TORCH_CURR_MIN_MA, priv->torch_max_ma);
	data = (ma - S2MU107_TORCH_CURR_MIN_MA) / S2MU107_TORCH_CURR_STEP_MA;

	return s2mu107_update_reg(priv, reg, data, S2MU107_CURR_MASK);
}

static int s2mu107_set_operating_mode(struct s2mu107_priv *priv, u8 mode)
{
	u8 reg = priv->variant == S2MU107_VARIANT_106 ?
		 S2MU106_REG_CTRL0 : S2MU107_REG_CTRL0;
	int ret;

	ret = s2mu107_update_reg(priv, reg, mode << S2MU107_MODE_SHIFT,
				 S2MU107_MODE_MASK);
	if (!ret && priv->variant == S2MU107_VARIANT_106)
		ret = s2mu107_update_reg(priv, S2MU106_REG_BOOST_FREQ,
					 S2MU106_BOOST_FREQ_VAL,
					 S2MU106_BOOST_FREQ_MASK);
	return ret;
}

static int s2mu107_set_flash_boost(struct s2mu107_priv *priv, bool enable)
{
	union power_supply_propval val = { .intval = enable };

	if (priv->variant != S2MU107_VARIANT_106)
		return 0;
	if (!priv->psy_chg)
		return -ENODEV;

	return power_supply_set_property(priv->psy_chg,
					 POWER_SUPPLY_PROP_ENERGY_AVG, &val);
}

static int s2mu107_torch_brightness_set(struct led_classdev *lcdev,
					enum led_brightness brightness)
{
	struct s2mu107_priv *priv =
		container_of(lcdev, struct s2mu107_priv, flash.led_cdev);
	int ret = 0;

	mutex_lock(&priv->lock);

	if (brightness == LED_OFF) {
		gpiod_set_value_cansleep(priv->torch_gpio, 0);
		if (priv->variant == S2MU107_VARIANT_107 &&
		    priv->torch_level != LED_OFF)
			s2mu107_charger_update_reg(priv, 0x3C, 0x01, 0x03);
		priv->torch_level = LED_OFF;
		ret = s2mu107_set_operating_mode(priv,
				priv->variant == S2MU107_VARIANT_106 ?
				S2MU107_MODE_SYS : S2MU107_MODE_AUTO);
	} else if (priv->torch_level != LED_OFF) {
		ret = s2mu107_set_torch_curr(priv,
					     brightness * S2MU107_TORCH_CURR_STEP_MA);
		if (!ret && priv->variant == S2MU107_VARIANT_107)
			ret = s2mu107_charger_update_reg(priv, 0x3C, 0x03, 0x03);
		if (!ret)
			ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_SYS);
		if (!ret) {
			gpiod_set_value_cansleep(priv->torch_gpio, 1);
			priv->torch_level = brightness;
		}
	} else {
		ret = s2mu107_set_torch_curr(priv,
					     brightness * S2MU107_TORCH_CURR_STEP_MA);
		if (!ret && priv->variant == S2MU107_VARIANT_107)
			ret = s2mu107_charger_update_reg(priv, 0x3C, 0x03, 0x03);
		if (!ret)
			ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_SYS);
		if (!ret) {
			gpiod_set_value_cansleep(priv->torch_gpio, 1);
			priv->torch_level = brightness;
		}
	}

	mutex_unlock(&priv->lock);
	return ret;
}

static enum led_brightness s2mu107_torch_brightness_get(struct led_classdev *lcdev)
{
	struct s2mu107_priv *priv =
		container_of(lcdev, struct s2mu107_priv, flash.led_cdev);
	enum led_brightness brightness;

	mutex_lock(&priv->lock);
	brightness = priv->torch_level;
	mutex_unlock(&priv->lock);

	return brightness;
}

static int s2mu107_flash_brightness_set(struct led_classdev_flash *fled_cdev,
					u32 brightness)
{
	struct s2mu107_priv *priv =
		container_of(fled_cdev, struct s2mu107_priv, flash);
	int ret;

	mutex_lock(&priv->lock);
	ret = s2mu107_set_flash_curr(priv, brightness / UA_PER_MA);
	mutex_unlock(&priv->lock);

	return ret;
}

static int s2mu107_strobe_set(struct led_classdev_flash *fled_cdev, bool state)
{
	struct s2mu107_priv *priv =
		container_of(fled_cdev, struct s2mu107_priv, flash);
	int ret = 0;

	mutex_lock(&priv->lock);

	if (state) {
		if (priv->variant == S2MU107_VARIANT_106)
			ret = s2mu107_set_flash_boost(priv, true);
		else
			ret = s2mu107_charger_update_reg(priv, 0x8C, 0xF0, 0xF0);
		if (!ret)
			ret = s2mu107_set_flash_curr(priv,
						     fled_cdev->brightness.val / UA_PER_MA);
		if (!ret)
			ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_AUTO);
		if (!ret && priv->variant == S2MU107_VARIANT_107)
			ret = s2mu107_charger_update_reg(priv, 0x8C, 0xA0, 0xF0);
		if (!ret) {
			gpiod_set_value_cansleep(priv->flash_gpio, 1);
			priv->flash_on = true;
		} else {
			s2mu107_set_flash_boost(priv, false);
		}
	} else {
		gpiod_set_value_cansleep(priv->flash_gpio, 0);
		priv->flash_on = false;
		ret = s2mu107_set_flash_boost(priv, false);
		if (!ret && priv->variant == S2MU107_VARIANT_106)
			ret = s2mu107_set_operating_mode(priv,
							 S2MU107_MODE_SYS);
	}

	mutex_unlock(&priv->lock);
	return ret;
}

static int s2mu107_strobe_get(struct led_classdev_flash *fled_cdev, bool *state)
{
	struct s2mu107_priv *priv =
		container_of(fled_cdev, struct s2mu107_priv, flash);

	mutex_lock(&priv->lock);
	*state = priv->flash_on;
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct led_flash_ops s2mu107_flash_ops = {
	.flash_brightness_set = s2mu107_flash_brightness_set,
	.strobe_set = s2mu107_strobe_set,
	.strobe_get = s2mu107_strobe_get,
};

/* Caller holds priv->lock. Mirrors the downstream S2MU106 GPIO-mode setup. */
static int s2mu106_init_locked(struct s2mu107_priv *priv)
{
	static const u8 flash_curr_regs[S2MU106_CHANNELS] = {
		S2MU106_REG_FLASH_CURR_CH1, 0x56, 0x59,
	};
	static const u8 torch_curr_regs[S2MU106_CHANNELS] = {
		S2MU106_REG_TORCH_CURR_CH1, 0x57, 0x5a,
	};
	int ret;
	int i;

	/* CH1 CAM_FLASH_EN -> GPIO control, pre-enable FLED. */
	ret = s2mu107_update_reg(priv, S2MU106_REG_CTRL0,
				 S2MU107_EN_FLED_PRE, S2MU107_EN_FLED_PRE);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_CTRL1,
					 S2MU106_FLASH_EN_GPIO,
					 S2MU106_FLASH_EN_MASK);
	if (!ret)
		ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_SYS);
	/* CH1 CAM_TORCH_EN -> GPIO control. */
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_CTRL0,
					 S2MU107_EN_FLED_PRE,
					 S2MU107_EN_FLED_PRE);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_CTRL1,
					 S2MU106_TORCH_EN_GPIO,
					 S2MU106_TORCH_EN_MASK);
	/* Enable flash auto-boost. */
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_TEST3,
					 S2MU106_AUTO_BOOST_TEST3,
					 S2MU106_AUTO_BOOST_TEST3);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_TEST4,
					 S2MU106_AUTO_BOOST_TEST4,
					 S2MU106_AUTO_BOOST_TEST4);
	/* All channels start at minimum current. */
	for (i = 0; !ret && i < S2MU106_CHANNELS; i++) {
		ret = s2mu107_update_reg(priv, flash_curr_regs[i], 0,
					 S2MU107_CURR_MASK);
		if (!ret)
			ret = s2mu107_update_reg(priv, torch_curr_regs[i], 0,
						 S2MU107_CURR_MASK);
	}
	if (!ret)
		ret = s2mu107_set_flash_curr(priv, priv->flash_max_ma);
	if (!ret)
		ret = s2mu107_set_torch_curr(priv, priv->torch_max_ma);
	/* Mask SMPL event during flash; clear FLED IRQ mask. */
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_SMPL_WA,
					 S2MU106_SMPL_WA_VAL,
					 S2MU106_SMPL_WA_MASK);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU106_REG_FLED_WA, 0,
					 S2MU106_FLED_WA_MASK);

	return ret;
}

/* Caller holds priv->lock. Mirrors the downstream S2MU107 GPIO-mode setup. */
static int s2mu107_init_107_locked(struct s2mu107_priv *priv)
{
	int ret;

	ret = s2mu107_charger_update_reg(priv, 0x8C, 0xA0, 0xF0);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_TEST_CTRL,
					 S2MU107_TEST_CTRL_VAL,
					 S2MU107_TEST_CTRL_MASK);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL0,
					 S2MU107_EN_FLED_PRE,
					 S2MU107_EN_FLED_PRE);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL1,
					 S2MU107_FLASH_EN_GPIO,
					 S2MU107_FLASH_EN_MASK);
	if (!ret)
		ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_SYS);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL0,
					 S2MU107_EN_FLED_PRE,
					 S2MU107_EN_FLED_PRE);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL1,
					 S2MU107_TORCH_EN_GPIO,
					 S2MU107_TORCH_EN_MASK);
	if (!ret)
		ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_AUTO);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_TEST2,
					 S2MU107_AUTO_BOOST_TEST2,
					 S2MU107_AUTO_BOOST_TEST2);
	if (!ret)
		ret = s2mu107_set_flash_curr(priv, priv->flash_max_ma);
	if (!ret)
		ret = s2mu107_set_torch_curr(priv, priv->torch_max_ma);

	return ret;
}

static int s2mu107_init_locked(struct s2mu107_priv *priv)
{
	if (priv->variant == S2MU107_VARIANT_106)
		return s2mu106_init_locked(priv);
	return s2mu107_init_107_locked(priv);
}

static void s2mu107_put_psy(void *psy)
{
	power_supply_put(psy);
}

static int s2mu107_probe_common(struct device *dev, struct i2c_client *client,
				  bool shared)
{
	struct fwnode_handle *child;
	struct led_classdev *lcdev;
	struct led_flash_setting *s;
	struct s2mu107_priv *priv;
	struct led_init_data init_data = {};
	u32 val;
	u32 flash_hw_max_ma;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->client = client;
	priv->shared = shared;
	priv->variant = device_is_compatible(dev, "qcom,s2mu106-fled") ?
			S2MU107_VARIANT_106 : S2MU107_VARIANT_107;
	flash_hw_max_ma = priv->variant == S2MU107_VARIANT_106 ?
			  S2MU106_FLASH_CURR_MAX_MA :
			  S2MU107_FLASH_CURR_MAX_MA;
	if (shared)
		dev_set_drvdata(dev, priv);
	else
		i2c_set_clientdata(client, priv);
	mutex_init(&priv->lock);

	priv->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(priv->pinctrl))
		return dev_err_probe(dev, PTR_ERR(priv->pinctrl),
				     "Failed to get pinctrl\n");
	if (priv->pinctrl) {
		priv->pinctrl_default =
			pinctrl_lookup_state(priv->pinctrl, PINCTRL_STATE_DEFAULT);
		if (IS_ERR(priv->pinctrl_default))
			priv->pinctrl_default = NULL;
		priv->pinctrl_sleep =
			pinctrl_lookup_state(priv->pinctrl, PINCTRL_STATE_SLEEP);
		if (IS_ERR(priv->pinctrl_sleep))
			priv->pinctrl_sleep = NULL;
	}

	priv->flash_gpio = devm_gpiod_get(dev, "flash", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->flash_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get flash gpio\n");

	priv->torch_gpio = devm_gpiod_get(dev, "torch", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->torch_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get torch gpio\n");

	priv->psy_chg = power_supply_get_by_name("s2mu106-charger");
	if (!priv->psy_chg)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "s2mu106-charger not available\n");
	ret = devm_add_action_or_reset(dev, s2mu107_put_psy, priv->psy_chg);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to track charger supply\n");

	child = fwnode_get_next_available_child_node(dev->fwnode, NULL);
	if (!child)
		return dev_err_probe(dev, -ENODEV, "No led-0 child node\n");
	init_data.fwnode = child;

	/* Standard LED properties are required by the binding. */
	ret = fwnode_property_read_u32(child, "led-max-microamp", &val);
	if (ret)
		return dev_err_probe(dev, ret, "led-max-microamp missing\n");
	priv->torch_max_ma = clamp_val(val, S2MU107_TORCH_CURR_MIN_MA * UA_PER_MA,
				       S2MU107_TORCH_CURR_MAX_MA * UA_PER_MA) / UA_PER_MA;

	ret = fwnode_property_read_u32(child, "flash-max-microamp", &val);
	if (ret)
		return dev_err_probe(dev, ret, "flash-max-microamp missing\n");
	priv->flash_max_ma = clamp_val(val, S2MU107_FLASH_CURR_MIN_MA * UA_PER_MA,
				       flash_hw_max_ma * UA_PER_MA) / UA_PER_MA;

	lcdev = &priv->flash.led_cdev;
	lcdev->max_brightness = priv->torch_max_ma / S2MU107_TORCH_CURR_STEP_MA;
	lcdev->brightness_set_blocking = s2mu107_torch_brightness_set;
	lcdev->brightness_get = s2mu107_torch_brightness_get;
	lcdev->flags |= LED_DEV_CAP_FLASH;

	s = &priv->flash.brightness;
	s->min = S2MU107_FLASH_CURR_MIN_MA * UA_PER_MA;
	s->step = S2MU107_FLASH_CURR_STEP_MA * UA_PER_MA;
	s->max = s->val = priv->flash_max_ma * UA_PER_MA;

	priv->flash.ops = &s2mu107_flash_ops;

	mutex_lock(&priv->lock);
	ret = s2mu107_init_locked(priv);
	mutex_unlock(&priv->lock);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize FLED\n");

	ret = devm_led_classdev_flash_register_ext(dev, &priv->flash, &init_data);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register flash LED\n");

	return 0;
}

static int s2mu107_probe(struct i2c_client *client)
{
	/* The stock A71 DTBO adds a non-ACKing flash_led node at 0x74;
	 * the real FLED lives on the S2MU106 MFD @0x3D.
	 */
	if (client->addr == 0x74)
		return -ENODEV;

	return s2mu107_probe_common(&client->dev, client, false);
}

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
static int s2mu107_platform_probe(struct platform_device *pdev)
{
	struct s2mu106_dev *s2mu106;

	/* Platform child of the MFD core; the parent drvdata holds the
	 * struct s2mu106_dev with the shared @0x3D i2c client.
	 */
	if (!pdev->dev.parent)
		return -ENODEV;
	s2mu106 = dev_get_drvdata(pdev->dev.parent);
	if (!s2mu106 || !s2mu106->i2c)
		return -EPROBE_DEFER;

	if (!i2c_check_functionality(s2mu106->i2c->adapter,
					  I2C_FUNC_SMBUS_BYTE_DATA))
		return -EIO;

	return s2mu107_probe_common(&pdev->dev, s2mu106->i2c, true);
}
#endif

static void s2mu107_shutdown_common(struct s2mu107_priv *priv)
{
	if (!priv)
		return;

	gpiod_set_value_cansleep(priv->flash_gpio, 0);
	gpiod_set_value_cansleep(priv->torch_gpio, 0);
}

static void s2mu107_shutdown(struct i2c_client *client)
{
	s2mu107_shutdown_common(i2c_get_clientdata(client));
}

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
static void s2mu107_platform_shutdown(struct platform_device *pdev)
{
	s2mu107_shutdown_common(platform_get_drvdata(pdev));
}
#endif

static int s2mu107_suspend(struct device *dev)
{
	struct s2mu107_priv *priv = dev_get_drvdata(dev);

	if (!priv || !priv->pinctrl || !priv->pinctrl_sleep)
		return 0;

	return pinctrl_select_state(priv->pinctrl, priv->pinctrl_sleep);
}

static int s2mu107_resume(struct device *dev)
{
	struct s2mu107_priv *priv = dev_get_drvdata(dev);

	if (!priv || !priv->pinctrl || !priv->pinctrl_default)
		return 0;

	return pinctrl_select_state(priv->pinctrl, priv->pinctrl_default);
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mu107_pm_ops, s2mu107_suspend,
				s2mu107_resume);

static const struct of_device_id __maybe_unused s2mu107_match[] = {
	{ .compatible = "qcom,s2mu107-fled" },
	{ .compatible = "qcom,s2mu106-fled" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mu107_match);

static struct i2c_driver s2mu107_driver = {
	.driver = {
		.name = "leds-s2mu107",
		.of_match_table = of_match_ptr(s2mu107_match),
		.pm = pm_ptr(&s2mu107_pm_ops),
	},
	.probe = s2mu107_probe,
	.shutdown = s2mu107_shutdown,
};

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
static struct platform_driver s2mu107_platform_driver = {
	.driver = {
		.name = "leds-s2mu106",
		.of_match_table = of_match_ptr(s2mu107_match),
		.pm = pm_ptr(&s2mu107_pm_ops),
	},
	.probe = s2mu107_platform_probe,
	.shutdown = s2mu107_platform_shutdown,
};
#endif

static int __init s2mu107_init(void)
{
	int ret = i2c_add_driver(&s2mu107_driver);

	if (ret)
		return ret;

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
	ret = platform_driver_register(&s2mu107_platform_driver);
	if (ret)
		i2c_del_driver(&s2mu107_driver);
#endif
	return ret;
}
module_init(s2mu107_init);

static void __exit s2mu107_exit(void)
{
#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
	platform_driver_unregister(&s2mu107_platform_driver);
#endif
	i2c_del_driver(&s2mu107_driver);
}
module_exit(s2mu107_exit);

MODULE_AUTHOR("Keunho Hwang <keunho.hwang@samsung.com>");
MODULE_DESCRIPTION("Samsung S2MU107/S2MU106 flash LED driver");
MODULE_LICENSE("GPL");
