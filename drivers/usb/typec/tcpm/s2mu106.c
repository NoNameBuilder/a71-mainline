// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S2MU106 USB-PD controller probe driver (phase 1).
 *
 * Read-only probe only: reads INT_STATUS0-5 and logs IRQ activity.
 * No register writes (no reg_init, no INT_MASK programming) and no
 * TCPM registration. The PM6150 Type-C/PD block (TYPEC_QCOM_PMIC)
 * remains the sole CC owner.
 *
 * Register definitions from the downstream header at
 * include/linux/usb/typec/s2mu107/s2mu106_typec.h in the vendor
 * kernel ("enum s2mu106_usbpd_reg"): S2MU106_REG_INT_STATUS0 = 0xe0
 * through S2MU106_REG_INT_STATUS4 = 0xe4, with STATUS5 at 0xe5
 * (S2MU106_REG_INT_STATUS5_HARD_RESET; the vendor driver bulk-reads
 * S2MU106_MAX_NUM_INT_STATUS status registers starting at 0xe0).
 * That header defines no chip-id register, so none is read here.
 */

#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>

#define S2MU106_REG_INT_STATUS0	0xe0
#define S2MU106_NUM_INT_STATUS	6	/* INT_STATUS0..5 */

struct s2mu106_usbpd {
	struct i2c_client *client;
};

static int s2mu106_read_status(struct i2c_client *client, u8 status[])
{
	int ret;

	ret = i2c_smbus_read_i2c_block_data(client, S2MU106_REG_INT_STATUS0,
					    S2MU106_NUM_INT_STATUS, status);
	if (ret < 0)
		return ret;
	if (ret != S2MU106_NUM_INT_STATUS)
		return -EIO;

	return 0;
}

static irqreturn_t s2mu106_irq_thread(int irq, void *data)
{
	struct s2mu106_usbpd *usbpd = data;
	u8 status[S2MU106_NUM_INT_STATUS];
	int ret;

	ret = s2mu106_read_status(usbpd->client, status);
	if (ret) {
		dev_err(&usbpd->client->dev,
			"failed to read INT_STATUS0..5: %d\n", ret);
		return IRQ_NONE;
	}

	dev_info(&usbpd->client->dev,
		 "irq: INT_STATUS0..5 = %02x %02x %02x %02x %02x %02x\n",
		 status[0], status[1], status[2], status[3], status[4],
		 status[5]);

	return IRQ_HANDLED;
}

static int s2mu106_probe(struct i2c_client *client)
{
	struct s2mu106_usbpd *usbpd;
	u8 status[S2MU106_NUM_INT_STATUS];
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE))
		return -ENODEV;

	usbpd = devm_kzalloc(&client->dev, sizeof(*usbpd), GFP_KERNEL);
	if (!usbpd)
		return -ENOMEM;

	usbpd->client = client;
	i2c_set_clientdata(client, usbpd);

	ret = s2mu106_read_status(client, status);
	if (ret) {
		dev_err(&client->dev,
			"failed to read INT_STATUS0..5: %d\n", ret);
		return ret;
	}

	dev_info(&client->dev,
		 "INT_STATUS0..5 = %02x %02x %02x %02x %02x %02x\n",
		 status[0], status[1], status[2], status[3], status[4],
		 status[5]);

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(&client->dev, client->irq,
						NULL, s2mu106_irq_thread,
						IRQF_TRIGGER_LOW | IRQF_ONESHOT,
						"s2mu106-usbpd", usbpd);
		if (ret) {
			dev_err(&client->dev,
				"failed to request irq %d: %d\n",
				client->irq, ret);
			return ret;
		}
	} else {
		dev_warn(&client->dev, "no IRQ specified, probe only\n");
	}

	dev_info(&client->dev, "probe ok (read-only, no register writes)\n");

	return 0;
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
};
module_i2c_driver(s2mu106_driver);

MODULE_AUTHOR("Samsung S2MU106 contributors");
MODULE_DESCRIPTION("Samsung S2MU106 USB-PD controller probe driver (read-only)");
MODULE_LICENSE("GPL");
