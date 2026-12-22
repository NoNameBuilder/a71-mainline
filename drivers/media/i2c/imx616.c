// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Sony IMX616 front sensor (A71).
 *
 * DRAFT (lane_camportfix): modeled on drivers/media/i2c/gc08a3.c
 * structure (v4l2-cci regmap, PM runtime, async subdev), same shape
 * as lane_camport s5kgw1.c/hi1336.c drafts. No IMX616 driver or
 * binding exists in the mainline tree (bounded grep, camportfix
 * lane), so this skeleton exists only to carry the sourced node
 * facts below; the DTS node alone would bind nothing.
 * Chip-ID register address and full init table are HAL slave_info
 * values absent from every downstream kernel tree checked (gw1id
 * lane); streamon fails loudly until the HAL harvest lands.
 * Do not invent the missing values.
 */

#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/units.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/videodev2.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Chip ID: SM7125 cam_sensor_util.h:43 (SENSOR_ID_IMX616 0x0616).
 * Front slave-addr 0x34 (8-bit, clean dtsi:144) >> 1 = 0x1a reg.
 * Chip-ID register address itself: UNKNOWN-HAL (probe_info only,
 * cam_sensor_core.c:464-470). No value is invented for it here. */
#define IMX616_CHIP_ID	0x0616

/* Bayer pattern UNKNOWN (HAL-only). */
#define IMX616_MBUS_CODE	MEDIA_BUS_FMT_SRGGB10_1X10
#define IMX616_DEFAULT_CLK_FREQ	(24 * HZ_PER_MHZ)

/* Supplies: clean dtsi sm7150-camera-sensor-a71-r00.dtsi:153-156
 * (vio s2mpb03_l3 1.8V, vana s2mpb03_l6 2.9V, vdig s2mpb03_l1 1.05V,
 * custom1 pm6150_l13 1.8V; voltages :160). Reset tlmm23 (:171). */
static const char *const imx616_supply_names[] = {
	"vio",
	"vana",
	"vdig",
	"custom1",
};

struct imx616 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct mutex lock;
	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx616_supply_names)];
	struct gpio_desc *reset_gpio;
	struct regmap *regmap;
};

static inline struct imx616 *to_imx616(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx616, sd);
}

static int imx616_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx616 *imx616 = to_imx616(sd);
	int ret;

	/* LOS IMX616 setfile: VANA,VDIG,VIO,CREG1 (1ms each), MCLK 1ms,
	 * RESET release 10ms, +5ms A71 guard. */
	ret = regulator_enable(imx616->supplies[1].consumer); /* vana */
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	ret = regulator_enable(imx616->supplies[2].consumer); /* vdig */
	if (ret)
		goto err_vana;
	usleep_range(1000, 2000);
	ret = regulator_enable(imx616->supplies[0].consumer); /* vio */
	if (ret)
		goto err_vdig;
	usleep_range(1000, 2000);
	ret = regulator_enable(imx616->supplies[3].consumer); /* custom1/CREG1 */
	if (ret)
		goto err_vio;
	usleep_range(1000, 2000);
	ret = clk_prepare_enable(imx616->xclk);
	if (ret)
		goto err_creg;
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(imx616->reset_gpio, 0);
	usleep_range(10000, 11000);
	msleep(5); /* A71 guard */
	return 0;

err_creg:
	regulator_disable(imx616->supplies[3].consumer);
err_vio:
	regulator_disable(imx616->supplies[0].consumer);
err_vdig:
	regulator_disable(imx616->supplies[2].consumer);
err_vana:
	regulator_disable(imx616->supplies[1].consumer);
	return ret;
}

static int imx616_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx616 *imx616 = to_imx616(sd);

	usleep_range(200, 300);
	gpiod_set_value_cansleep(imx616->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(imx616->xclk);
	usleep_range(1000, 2000);
	regulator_disable(imx616->supplies[3].consumer); /* custom1 */
	regulator_disable(imx616->supplies[0].consumer); /* vio */
	regulator_disable(imx616->supplies[2].consumer); /* vdig */
	regulator_disable(imx616->supplies[1].consumer); /* vana */
	return 0;
}


static int imx616_parse_fwnode(struct imx616 *imx616)
{
	struct fwnode_handle *endpoint;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(imx616->dev), 0, 0,
						   FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!endpoint) {
		dev_err(imx616->dev, "endpoint node not found\n");
		return -EINVAL;
	}
	fwnode_handle_put(endpoint);
	return 0;
}

static int imx616_identify_module(struct imx616 *imx616)
{
	/* Chip-ID register UNKNOWN-HAL (gw1id lane): log the sourced
	 * expected ID only; no register read/compare is invented. */
	dev_warn(imx616->dev, "imx616 chip-id reg UNKNOWN (TODO-HAL) expect_id=0x%04x\n",
		 IMX616_CHIP_ID);
	return 0;
}

static int imx616_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = IMX616_MBUS_CODE;
	return 0;
}

static int imx616_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx616 *imx616 = to_imx616(sd);
	int ret;

	if (!enable)
		return 0;
	ret = pm_runtime_resume_and_get(imx616->dev);
	if (ret < 0)
		return ret;
	/* ponytail: full init table UNKNOWN (DS applies the HAL packet at
	 * cam_sensor_core.c cam_sensor_apply_settings). No init fragment
	 * for IMX616 exists in bounds. Upgrade: apply harvested init
	 * table + chip-id reg check here. */
	dev_err(imx616->dev, "streamon blocked: init table UNKNOWN (TODO-HAL)\n");
	pm_runtime_put(imx616->dev);
	return -EINVAL;
}

static const struct v4l2_subdev_video_ops imx616_video_ops = {
	.s_stream = imx616_s_stream,
};

static const struct v4l2_subdev_pad_ops imx616_pad_ops = {
	.enum_mbus_code = imx616_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
};

static const struct v4l2_subdev_ops imx616_subdev_ops = {
	.video = &imx616_video_ops,
	.pad = &imx616_pad_ops,
};

static int imx616_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx616 *imx616;
	unsigned int i;
	int ret;

	imx616 = devm_kzalloc(dev, sizeof(*imx616), GFP_KERNEL);
	if (!imx616)
		return -ENOMEM;
	imx616->dev = dev;
	mutex_init(&imx616->lock);

	ret = imx616_parse_fwnode(imx616);
	if (ret)
		return ret;

	imx616->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx616->regmap))
		return dev_err_probe(dev, PTR_ERR(imx616->regmap),
				     "failed to init CCI\n");

	imx616->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       IMX616_DEFAULT_CLK_FREQ);
	if (IS_ERR(imx616->xclk))
		return dev_err_probe(dev, PTR_ERR(imx616->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(imx616_supply_names); i++)
		imx616->supplies[i].supply = imx616_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx616_supply_names),
				      imx616->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	imx616->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx616->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx616->reset_gpio),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&imx616->sd, client, &imx616_subdev_ops);
	imx616->sd.state_lock = &imx616->lock;

	ret = imx616_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = imx616_identify_module(imx616);
	if (ret) {
		dev_err(dev, "failed to find sensor: %d\n", ret);
		imx616_power_off(dev);
		return ret;
	}

	imx616->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx616->pad.flags = MEDIA_PAD_FL_SOURCE;
	imx616->sd.dev = &client->dev;
	imx616->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&imx616->sd.entity, 1, &imx616->pad);
	if (ret < 0)
		return dev_err_probe(dev, ret, "media entity init failed\n");

	ret = v4l2_subdev_init_finalize(&imx616->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "subdev init failed\n");

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&imx616->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "async register failed\n");
	return 0;
}

static void imx616_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx616 *imx616 = to_imx616(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&imx616->sd.entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx616_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id imx616_of_match[] = {
	{ .compatible = "sony,imx616" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx616_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(imx616_pm_ops,
				 imx616_power_off,
				 imx616_power_on,
				 NULL);

static struct i2c_driver imx616_i2c_driver = {
	.driver = {
		.of_match_table = imx616_of_match,
		.pm = pm_ptr(&imx616_pm_ops),
		.name = "imx616",
	},
	.probe = imx616_probe,
	.remove = imx616_remove,
};
module_i2c_driver(imx616_i2c_driver);

MODULE_DESCRIPTION("Sony IMX616 camera driver (A71 front)");
MODULE_LICENSE("GPL");
