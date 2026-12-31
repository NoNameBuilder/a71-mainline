// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S2MU106/S2MU107 USB-PD/Type-C controller driver.
 *
 * The A71 wires the S2MU106 CC controller (on the fuel-gauge I2C bus,
 * 0x3c, IRQ on TLMM32) to the USB connector and uses the separate
 * S2MU106 charger block ("otg" power supply) for 5 V VBUS boost.  The
 * PM6150 Type-C block is not wired to the connector on this board.
 *
 * This driver only needs the Type-C role and OTG path: it puts the CC
 * block into DRP mode, polls PLUG_MON2 for source (OTG device) attach,
 * enables the charger OTG boost and switches the DWC3 role switch to
 * HOST.  On detach it turns VBUS off and returns DWC3 to DEVICE.
 *
 * Register definitions are from the vendor kernel header
 * include/linux/usb/typec/s2mu107/s2mu106_typec.h.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

#define S2MU106_REG_PD_CTRL		0x01
#define S2MU106_REG_PD_CTRL_2		0x02
#define S2MU106_REG_ANALOG_OTP_0A	0x0a
#define S2MU106_REG_PHY_CTRL_00		0x10
#define S2MU106_REG_PHY_CTRL_IFG	0x13
#define S2MU106_REG_BMC_CTRL		0x14
#define S2MU106_REG_PLUG_CTRL_PORT	0x18
#define S2MU106_REG_PLUG_CTRL_VBUS_MUX	0x1b
#define S2MU106_REG_PLUG_CTRL_SET_RD_2	0x1c
#define S2MU106_REG_PLUG_CTRL_SET_RP_2	0x1d
#define S2MU106_REG_PLUG_CTRL_SET_RD	0x1e
#define S2MU106_REG_PLUG_CTRL_SET_RP	0x1f
#define S2MU106_REG_PLUG_CTRL_CC_TIMER1	0x20
#define S2MU106_REG_PLUG_CTRL_CC_TIMER2	0x21
#define S2MU106_REG_PLUG_CTRL_SET_MON	0x22
#define S2MU106_REG_PLUG_CTRL_CC_HOLD	0x26
#define S2MU106_REG_PLUG_CTRL_RPRD	0x27
#define S2MU106_REG_PLUG_CTRL_CC12	0x28
#define S2MU106_REG_PLUG_CTRL		0x2e
#define S2MU106_REG_INT_MASK0		0x3e
#define S2MU106_REG_MSG_SEND_CON	0x90
#define S2MU106_REG_PLUG_MON2		0xb4
#define S2MU106_REG_INT_STATUS0		0xe0

#define S2MU106_NUM_INT_MASKS		7
#define S2MU106_NUM_INT_STATUS		6

#define S2MU106_LPM_EN			BIT(1)

#define S2MU106_PLUG_MODE_MASK		GENMASK(1, 0)
#define S2MU106_PLUG_RP_SEL_MASK	GENMASK(5, 4)
#define S2MU106_PLUG_DRP		3
#define S2MU106_PLUG_RP80		BIT(4)

#define S2MU106_PR_MASK			GENMASK(3, 1)
#define S2MU106_PR_SOURCE		0x0a

#define S2MU106_POLL_MS			250
#define S2MU106_DEBOUNCE_POLLS		2

struct s2mu106_usbpd {
	struct i2c_client *client;
	struct delayed_work work;
	struct usb_role_switch *role_sw;
	struct power_supply *otg_psy;
	bool host_active;
	bool last_source;
	unsigned int stable_count;
};

static int s2mu106_update_bits(struct i2c_client *client, u8 reg, u8 mask,
			       u8 val)
{
	int old;

	old = i2c_smbus_read_byte_data(client, reg);
	if (old < 0)
		return old;

	return i2c_smbus_write_byte_data(client, reg,
					 (old & ~mask) | (val & mask));
}

static int s2mu106_read_status(struct i2c_client *client)
{
	u8 status[S2MU106_NUM_INT_STATUS];
	int ret, i;

	ret = i2c_smbus_read_i2c_block_data(client, S2MU106_REG_INT_STATUS0,
					    S2MU106_NUM_INT_STATUS, status);
	if (ret == S2MU106_NUM_INT_STATUS)
		return 0;
	if (ret >= 0)
		return -EIO;

	for (i = 0; i < S2MU106_NUM_INT_STATUS; i++) {
		ret = i2c_smbus_read_byte_data(client,
					       S2MU106_REG_INT_STATUS0 + i);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/*
 * Put the CC block in the same known state as the vendor driver: enable
 * the PD PHY/thresholds, disable SSM/VDM, then select DRP with Rp80 and
 * leave low-power mode.  Interrupts stay masked; this driver polls the
 * live PLUG_MON2 state instead, which also avoids the always-on WAKEUP
 * status bit holding the level-low IRQ line asserted.
 */
static int s2mu106_hw_init(struct i2c_client *client)
{
	int ret, i;

	ret = s2mu106_update_bits(client, S2MU106_REG_PHY_CTRL_IFG,
				  GENMASK(7, 4), 2 << 4);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_MSG_SEND_CON,
				  BIT(6), BIT(6));
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PLUG_CTRL_VBUS_MUX,
				  BIT(4), 0);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_ANALOG_OTP_0A,
				  BIT(7), BIT(7));
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PD_CTRL_2,
				  GENMASK(7, 4), 0xf0);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PLUG_CTRL_SET_MON,
				  BIT(3), BIT(3));
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client, S2MU106_REG_PHY_CTRL_00,
					0x80);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_BMC_CTRL, BIT(2), BIT(2));
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client,
					S2MU106_REG_PLUG_CTRL_CC_TIMER1, 0x3c);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client,
					S2MU106_REG_PLUG_CTRL_CC_TIMER2, 0x0f);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PLUG_CTRL_CC_HOLD,
				  BIT(7), BIT(7));
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client, S2MU106_REG_PLUG_CTRL, 0x23);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PLUG_CTRL_CC12,
				  GENMASK(6, 4), 0);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client,
					S2MU106_REG_PLUG_CTRL_SET_RD_2, 0x11);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client,
					S2MU106_REG_PLUG_CTRL_SET_RP_2, 0x20);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client,
					S2MU106_REG_PLUG_CTRL_SET_RD, 0x44);
	if (ret)
		return ret;

	ret = i2c_smbus_write_byte_data(client,
					S2MU106_REG_PLUG_CTRL_SET_RP, 0x3f);
	if (ret)
		return ret;

	/* Clear manual FSM/CC control, keep VCONN manual enabled. */
	ret = s2mu106_update_bits(client, S2MU106_REG_PLUG_CTRL_RPRD,
				  GENMASK(7, 2), BIT(4));
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PLUG_CTRL_PORT,
				  S2MU106_PLUG_MODE_MASK |
				  S2MU106_PLUG_RP_SEL_MASK,
				  S2MU106_PLUG_DRP |
				  S2MU106_PLUG_RP80);
	if (ret)
		return ret;

	ret = s2mu106_update_bits(client, S2MU106_REG_PD_CTRL,
				  S2MU106_LPM_EN, 0);
	if (ret)
		return ret;

	for (i = 0; i < S2MU106_NUM_INT_MASKS; i++) {
		ret = i2c_smbus_write_byte_data(client,
						S2MU106_REG_INT_MASK0 + i, 0xff);
		if (ret)
			return ret;
	}

	return s2mu106_read_status(client);
}

static int s2mu106_set_host(struct s2mu106_usbpd *usbpd, bool enable)
{
	struct device *dev = &usbpd->client->dev;
	union power_supply_propval val;
	int ret;

	if (enable == usbpd->host_active)
		return 0;

	val.intval = enable;
	ret = power_supply_set_property(usbpd->otg_psy,
					POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret) {
		dev_err_ratelimited(dev, "failed to set OTG supply %d: %d\n",
				    enable, ret);
		return ret;
	}

	ret = usb_role_switch_set_role(usbpd->role_sw,
				       enable ? USB_ROLE_HOST :
						USB_ROLE_DEVICE);
	if (ret) {
		dev_err_ratelimited(dev, "failed to set USB role %s: %d\n",
				    enable ? "host" : "device", ret);
		if (enable) {
			val.intval = 0;
			power_supply_set_property(usbpd->otg_psy,
						  POWER_SUPPLY_PROP_ONLINE,
						  &val);
		}
		return ret;
	}

	usbpd->host_active = enable;
	dev_info(dev, "OTG %s\n", enable ? "host mode enabled" :
					      "host mode disabled");
	return 0;
}

static void s2mu106_poll(struct work_struct *work)
{
	struct s2mu106_usbpd *usbpd = container_of(work, struct s2mu106_usbpd,
						   work.work);
	struct i2c_client *client = usbpd->client;
	bool source;
	int ret;

	ret = s2mu106_read_status(client);
	if (ret)
		goto reschedule;

	ret = i2c_smbus_read_byte_data(client, S2MU106_REG_PLUG_MON2);
	if (ret < 0) {
		dev_err_ratelimited(&client->dev,
				    "failed to read PLUG_MON2: %d\n", ret);
		goto reschedule;
	}

	source = (ret & S2MU106_PR_MASK) == S2MU106_PR_SOURCE;

	if (source == usbpd->host_active) {
		usbpd->stable_count = 0;
	} else if (source == usbpd->last_source) {
		usbpd->stable_count++;
	} else {
		usbpd->last_source = source;
		usbpd->stable_count = 1;
	}

	if (usbpd->stable_count >= S2MU106_DEBOUNCE_POLLS) {
		ret = s2mu106_set_host(usbpd, source);
		if (!ret)
			usbpd->stable_count = 0;
	}

reschedule:
	schedule_delayed_work(&usbpd->work, msecs_to_jiffies(S2MU106_POLL_MS));
}

static int s2mu106_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s2mu106_usbpd *usbpd;
	int ret;

	if (!i2c_check_functionality(client->adapter,
				     I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	usbpd = devm_kzalloc(dev, sizeof(*usbpd), GFP_KERNEL);
	if (!usbpd)
		return -ENOMEM;

	usbpd->client = client;
	i2c_set_clientdata(client, usbpd);

	usbpd->role_sw = fwnode_usb_role_switch_get(dev_fwnode(dev));
	if (!usbpd->role_sw)
		return dev_err_probe(dev, -ENODEV,
				     "missing usb-role-switch link\n");
	if (IS_ERR(usbpd->role_sw))
		return dev_err_probe(dev, PTR_ERR(usbpd->role_sw),
				     "failed to get USB role switch\n");

	usbpd->otg_psy = power_supply_get_by_name("otg");
	if (!usbpd->otg_psy) {
		ret = -EPROBE_DEFER;
		goto err_put_role;
	}

	ret = s2mu106_hw_init(client);
	if (ret) {
		dev_err_probe(dev, ret, "S2MU106 init failed\n");
		goto err_put_psy;
	}

	INIT_DELAYED_WORK(&usbpd->work, s2mu106_poll);
	schedule_delayed_work(&usbpd->work, msecs_to_jiffies(S2MU106_POLL_MS));

	dev_info(dev, "S2MU106 Type-C/OTG ready (DRP, polling)\n");
	return 0;

err_put_psy:
	power_supply_put(usbpd->otg_psy);
err_put_role:
	usb_role_switch_put(usbpd->role_sw);
	return ret;
}

static void s2mu106_remove(struct i2c_client *client)
{
	struct s2mu106_usbpd *usbpd = i2c_get_clientdata(client);
	union power_supply_propval val = { .intval = 0 };

	cancel_delayed_work_sync(&usbpd->work);
	if (usbpd->host_active) {
		power_supply_set_property(usbpd->otg_psy,
					  POWER_SUPPLY_PROP_ONLINE, &val);
		usb_role_switch_set_role(usbpd->role_sw, USB_ROLE_DEVICE);
	}
	power_supply_put(usbpd->otg_psy);
	usb_role_switch_put(usbpd->role_sw);
}

static const struct of_device_id s2mu106_of_match[] = {
	{ .compatible = "samsung,s2mu106-usbpd" },
	{ .compatible = "s2mu106-usbpd" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mu106_of_match);

static struct i2c_driver s2mu106_driver = {
	.driver = {
		.name = "s2mu106-usbpd",
		.of_match_table = s2mu106_of_match,
	},
	.probe = s2mu106_probe,
	.remove = s2mu106_remove,
};
module_i2c_driver(s2mu106_driver);

MODULE_AUTHOR("Samsung S2MU106 contributors");
MODULE_DESCRIPTION("Samsung S2MU106 USB-PD/Type-C role and OTG driver");
MODULE_LICENSE("GPL");
