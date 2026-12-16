// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MU107 flash LED driver (single channel, GPIO control mode).
 *
 * Ported from the downstream "leds-s2mu107" driver: flash/torch
 * currents are programmed over I2C, while firing is done through the
 * CAM_FLASH_EN/CAM_TORCH_EN GPIOs (the CTRL1 bits select GPIO control).
 * The downstream charger-side boost handling (charger regs 0x3C/0x8C),
 * the TEST2 auto-boost bit and the reg 0x25 init write are skipped in
 * v1; add them only after the flash path is verified on device.
 *
 * Two probe modes share this file:
 *  - standalone i2c client ("qcom,s2mu107-fled", S2MU107 population);
 *  - platform/MFD child ("qcom,s2mu106-fled", CONFIG_LEDS_S2MU106_FLASH):
 *    registers go through the parent s2mu106 MFD client (@0x3D shared
 *    slave, Tier-B), using the core SMBus helpers so charger+FLED
 *    RMWs serialize on the core i2c_lock. DT enables exactly one mode
 *    (both fled nodes ship disabled pending the bus13 address scan).
 */

#include <linux/bits.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/kconfig.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
#include <linux/mfd/samsung/s2mu106.h>
#include <linux/platform_device.h>
#endif

#define S2MU107_REG_FLASH_CURR		0x12
#define S2MU107_REG_TORCH_CURR		0x13
#define S2MU107_REG_CTRL0		0x15
#define S2MU107_REG_CTRL1		0x16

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

#define S2MU107_FLASH_CURR_MIN_MA	50
#define S2MU107_FLASH_CURR_MAX_MA	1500
#define S2MU107_FLASH_CURR_STEP_MA	50
#define S2MU107_TORCH_CURR_MIN_MA	10
#define S2MU107_TORCH_CURR_MAX_MA	320
#define S2MU107_TORCH_CURR_STEP_MA	10

#define UA_PER_MA			1000

struct s2mu107_priv {
	struct i2c_client *client;
	bool shared;	/* client is parent MFD @0x3D: use core helpers */
	struct mutex lock;
	struct gpio_desc *flash_gpio;
	struct gpio_desc *torch_gpio;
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
	/* Shared @0x3D client: core helper (retry x3, core i2c_lock). */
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

static int s2mu107_set_flash_curr(struct s2mu107_priv *priv, u32 ma)
{
	u8 data;

	ma = clamp(ma, (u32)S2MU107_FLASH_CURR_MIN_MA, priv->flash_max_ma);
	data = (ma - S2MU107_FLASH_CURR_MIN_MA) / S2MU107_FLASH_CURR_STEP_MA;

	return s2mu107_update_reg(priv, S2MU107_REG_FLASH_CURR, data,
				  S2MU107_CURR_MASK);
}

static int s2mu107_set_torch_curr(struct s2mu107_priv *priv, u32 ma)
{
	u8 data;

	ma = clamp(ma, (u32)S2MU107_TORCH_CURR_MIN_MA, priv->torch_max_ma);
	data = (ma - S2MU107_TORCH_CURR_MIN_MA) / S2MU107_TORCH_CURR_STEP_MA;

	return s2mu107_update_reg(priv, S2MU107_REG_TORCH_CURR, data,
				  S2MU107_CURR_MASK);
}

static int s2mu107_set_operating_mode(struct s2mu107_priv *priv, u8 mode)
{
	return s2mu107_update_reg(priv, S2MU107_REG_CTRL0,
				  mode << S2MU107_MODE_SHIFT,
				  S2MU107_MODE_MASK);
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
		priv->torch_level = LED_OFF;
		ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_AUTO);
	} else {
		ret = s2mu107_set_torch_curr(priv,
					     brightness * S2MU107_TORCH_CURR_STEP_MA);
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
		ret = s2mu107_set_flash_curr(priv,
					     fled_cdev->brightness.val / UA_PER_MA);
		if (!ret)
			ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_AUTO);
		if (!ret) {
			gpiod_set_value_cansleep(priv->flash_gpio, 1);
			priv->flash_on = true;
		}
	} else {
		gpiod_set_value_cansleep(priv->flash_gpio, 0);
		priv->flash_on = false;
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

/* Caller holds priv->lock. Mirrors the downstream GPIO-mode setup. */
static int s2mu107_init_locked(struct s2mu107_priv *priv)
{
	int ret;

	ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL0, S2MU107_EN_FLED_PRE,
				 S2MU107_EN_FLED_PRE);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL1,
					 S2MU107_FLASH_EN_GPIO,
					 S2MU107_FLASH_EN_MASK);
	if (!ret)
		ret = s2mu107_update_reg(priv, S2MU107_REG_CTRL1,
					 S2MU107_TORCH_EN_GPIO,
					 S2MU107_TORCH_EN_MASK);
	if (!ret)
		ret = s2mu107_set_operating_mode(priv, S2MU107_MODE_AUTO);
	if (!ret)
		ret = s2mu107_set_flash_curr(priv, priv->flash_max_ma);
	if (!ret)
		ret = s2mu107_set_torch_curr(priv, priv->torch_max_ma);

	return ret;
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
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->client = client;
	priv->shared = shared;
	if (shared)
		dev_set_drvdata(dev, priv);
	else
		i2c_set_clientdata(client, priv);
	mutex_init(&priv->lock);

	priv->flash_gpio = devm_gpiod_get(dev, "flash", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->flash_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get flash gpio\n");

	priv->torch_gpio = devm_gpiod_get(dev, "torch", GPIOD_OUT_LOW);
	ret = PTR_ERR_OR_ZERO(priv->torch_gpio);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get torch gpio\n");

	child = fwnode_get_next_available_child_node(dev->fwnode, NULL);
	if (!child)
		return dev_err_probe(dev, -ENODEV, "No led-0 child node\n");
	init_data.fwnode = child;

	ret = fwnode_property_read_u32(child, "led-max-microamp", &val);
	if (ret) {
		dev_warn(dev, "led-max-microamp missing, using hardware max\n");
		val = S2MU107_TORCH_CURR_MAX_MA * UA_PER_MA;
	}
	priv->torch_max_ma = clamp_val(val, S2MU107_TORCH_CURR_MIN_MA * UA_PER_MA,
				       S2MU107_TORCH_CURR_MAX_MA * UA_PER_MA) / UA_PER_MA;

	ret = fwnode_property_read_u32(child, "flash-max-microamp", &val);
	if (ret) {
		dev_warn(dev, "flash-max-microamp missing, using hardware max\n");
		val = S2MU107_FLASH_CURR_MAX_MA * UA_PER_MA;
	}
	priv->flash_max_ma = clamp_val(val, S2MU107_FLASH_CURR_MIN_MA * UA_PER_MA,
				       S2MU107_FLASH_CURR_MAX_MA * UA_PER_MA) / UA_PER_MA;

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

	/* Fail soft on I2C errors (e.g. wrong slave address): no hang. */
	mutex_lock(&priv->lock);
	ret = s2mu107_init_locked(priv);
	mutex_unlock(&priv->lock);
	if (ret == -ENXIO && !shared) {
		/*
		 * The bootloader overlay carries the stock container node
		 * (i2c address 0x74) for the FLED block that actually
		 * lives behind the S2MU106 MFD at 0x3D.  Nothing ACKs at
		 * 0x74, so report the absent chip once and unbind instead
		 * of leaving a probe error on the boot log.
		 */
		dev_info(dev, "no FLED at 0x%02x, treated as absent\n",
			 client->addr);
		return -ENODEV;
	}
	if (ret)
		return dev_err_probe(dev, ret, "Failed to initialize FLED\n");

	ret = devm_led_classdev_flash_register_ext(dev, &priv->flash, &init_data);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register flash LED\n");

	return 0;
}

static int s2mu107_probe(struct i2c_client *client)
{
	return s2mu107_probe_common(&client->dev, client, false);
}

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
static int s2mu107_platform_probe(struct platform_device *pdev)
{
	struct s2mu106_dev *s2mu106;

	/* The ABL dtbo redirects the stock flash_led fragment onto an
	 * inert /soc stub that carries the same compatible. Never probe
	 * that stub: its parent is not the MFD core, and the fragment's
	 * pinctrl/gpio payload has no hardware behind it.
	 */
	if (pdev->dev.of_node &&
	    of_node_name_eq(pdev->dev.of_node, "flash-led-stub"))
		return -ENODEV;

	/* Platform child of the MFD core, mirroring s2mu106-charger:
	 * parent drvdata is struct s2mu106_dev, its client is the
	 * shared @0x3D i2c client (clientdata = MFD dev, which the
	 * core SMBus helpers lock through). No second i2c client.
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
	},
	.probe = s2mu107_probe,
	.shutdown = s2mu107_shutdown,
};

#if IS_ENABLED(CONFIG_LEDS_S2MU106_FLASH)
static struct platform_driver s2mu107_platform_driver = {
	.driver = {
		.name = "leds-s2mu106",
		.of_match_table = of_match_ptr(s2mu107_match),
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
