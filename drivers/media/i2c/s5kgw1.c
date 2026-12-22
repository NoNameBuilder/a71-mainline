// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Samsung S5KGW1 / Sony IMX682 rear main sensor (A71).
 *
 * DRAFT (lane_camport): modeled on drivers/media/i2c/gc08a3.c structure
 * (v4l2-cci regmap, PM runtime, async subdev). Dual-source slot:
 * GW1 IDs {0x0971, 0xf971} XOR IMX682 ID 0x0682, never both
 * (CAMFULL lane; accept-both per gw1id lane, see ID block below).
 * Chip-ID register address and full init table are HAL slave_info
 * values absent from every downstream kernel tree checked; see
 * camport_report.md search evidence. Probe logs the sourced GW1
 * version register; streamon fails loudly until the HAL init
 * table is harvested. Do not invent the missing values.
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

/* GW1 IDs: LA/UN1CA-camera cam_sensor_util.h:44 (A71) = 0x0971;
 * SM7125 cam_sensor_util.h:34,41 (GW1P) = 0xf971. Accept both (gw1id lane):
 * masked-variant (mask 0x0fff) unproven, per-tree conventions proven.
 * Probe: accept (raw == 0x0971 || raw == 0xf971) for GW1 slot; log raw.
 * GW1 version reg 0x0002 read (>>8) stays a log/falsifier, not ID reg.
 * Chip-ID reg addr + sensor_id_mask: UNKNOWN-HAL (probe_info only). */
#define S5KGW1_CHIP_ID_GW1	0x0971
#define S5KGW1_CHIP_ID_GW1P	0xf971
#define S5KGW1_CHIP_ID_IMX682	0x0682	/* unchanged, both trees */
/* GW1 version register read by DS core before ID match:
 * linux-android/.../cam_sensor_core.c:1114 (addr 0x0002, >>8).
 * Chip-ID register address itself: UNKNOWN (HAL slave_info only,
 * cam_sensor_core.c:464-470). No value is invented for it here. */
#define S5KGW1_VERSION_REG	CCI_REG16_LE(0x0002)

/* Bayer pattern UNKNOWN (HAL-only). */
#define S5KGW1_MBUS_CODE	MEDIA_BUS_FMT_SRGGB10_1X10
#define S5KGW1_DEFAULT_CLK_FREQ	(24 * HZ_PER_MHZ)

/*
 * Adaptive-MIPI fragments only (single register each, NOT a full
 * init table). Sources (pascua28 SM7125, CAMCAL fetch):
 * GW1P 1664MHz {0x0310,0x0104} WORD/WORD:
 *   cam_sensor_adaptive_mipi_gw1p.h:30 (array :29-31)
 * GW1P 2124.8MHz {0x0310,0x014C} WORD/WORD: gw1p.h:34 (array :33-35)
 * IMX682 1708.8MHz {0x030F,0x0B} WORD/BYTE:
 *   cam_sensor_adaptive_mipi_imx682.h:33 (array :32-34)
 * IMX682 1849.6MHz {0x030F,0x21} WORD/BYTE: imx682.h:37 (array :36-38)
 * Encoding note: CCI_REG16_LE value endianness for the GW1 WORD
 * writes follows the v4l2-cci LE convention; DS WORD serialization
 * endianness is unverified on-device (see report build risks).
 */
static const struct cci_reg_sequence s5kgw1_mipi_gw1_1664mhz[] __maybe_unused = {
	{ CCI_REG16_LE(0x0310), 0x0104 },
};
static const struct cci_reg_sequence s5kgw1_mipi_gw1_2124mhz[] __maybe_unused = {
	{ CCI_REG16_LE(0x0310), 0x014c },
};
static const struct cci_reg_sequence s5kgw1_mipi_imx682_1708mhz[] __maybe_unused = {
	{ CCI_REG8(0x030f), 0x0b },
};
static const struct cci_reg_sequence s5kgw1_mipi_imx682_1849mhz[] __maybe_unused = {
	{ CCI_REG8(0x030f), 0x21 },
};

/* Supplies: clean dtsi sm7150-camera-sensor-a71-r00.dtsi:92-96
 * (vio pm6150_l13 1.8V, vaf s2mpb03_l7 2.8V, vana s2mpb03_l5 2.8V,
 * custom1 s2mpb03_l3 1.8V, vdig pm6150_l6 1.05V). */
static const char *const s5kgw1_supply_names[] = {
	"vio",
	"vaf",
	"vana",
	"custom1",
	"vdig",
};

enum s5kgw1_chip {
	S5KGW1_CHIP_GW1,
	S5KGW1_CHIP_IMX682,
};

struct s5kgw1 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct mutex lock;
	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5kgw1_supply_names)];
	struct gpio_desc *reset_gpio;
	struct regmap *regmap;
	enum s5kgw1_chip chip;
};

static inline struct s5kgw1 *to_s5kgw1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kgw1, sd);
}

static int s5kgw1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgw1 *s5kgw1 = to_s5kgw1(sd);
	int ret;

	/* LOS GW1 setfile order: VANA,VDIG,VIO,VAF (1ms each), RESET
	 * release (10ms), MCLK (2ms), +5ms A71 guard. custom1 has no
	 * setfile step on GW1 (flagged follow-up). */
	ret = regulator_enable(s5kgw1->supplies[2].consumer); /* vana */
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	ret = regulator_enable(s5kgw1->supplies[4].consumer); /* vdig */
	if (ret)
		goto err_vana;
	usleep_range(1000, 2000);
	ret = regulator_enable(s5kgw1->supplies[0].consumer); /* vio */
	if (ret)
		goto err_vdig;
	usleep_range(1000, 2000);
	ret = regulator_enable(s5kgw1->supplies[1].consumer); /* vaf */
	if (ret)
		goto err_vio;
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(s5kgw1->reset_gpio, 0);
	usleep_range(10000, 11000);

	ret = clk_prepare_enable(s5kgw1->xclk);
	if (ret)
		goto err_vaf;
	usleep_range(2000, 3000);
	msleep(5); /* A71 MCLK-I2C timing guard (LOS cam_sensor_core) */
	return 0;

err_vaf:
	regulator_disable(s5kgw1->supplies[1].consumer);
err_vio:
	regulator_disable(s5kgw1->supplies[0].consumer);
err_vdig:
	regulator_disable(s5kgw1->supplies[4].consumer);
err_vana:
	regulator_disable(s5kgw1->supplies[2].consumer);
	return ret;
}

static int s5kgw1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgw1 *s5kgw1 = to_s5kgw1(sd);

	usleep_range(200, 300);
	clk_disable_unprepare(s5kgw1->xclk);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(s5kgw1->reset_gpio, 1);
	usleep_range(1000, 2000);
	regulator_disable(s5kgw1->supplies[1].consumer); /* vaf */
	usleep_range(1000, 2000);
	regulator_disable(s5kgw1->supplies[0].consumer); /* vio */
	regulator_disable(s5kgw1->supplies[4].consumer); /* vdig */
	regulator_disable(s5kgw1->supplies[2].consumer); /* vana */
	return 0;
}


static int s5kgw1_parse_fwnode(struct s5kgw1 *s5kgw1)
{
	struct fwnode_handle *endpoint;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(s5kgw1->dev), 0, 0,
						   FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!endpoint) {
		dev_err(s5kgw1->dev, "endpoint node not found\n");
		return -EINVAL;
	}
	fwnode_handle_put(endpoint);
	return 0;
}

static int s5kgw1_identify_module(struct s5kgw1 *s5kgw1)
{
	u64 val;
	int ret;

	/* Chip-ID register UNKNOWN-HAL (HAL slave_info, cam_sensor_core.c:464):
	 * no raw ID read/compare until the HAL harvest lands; accept-list
	 * {0x0971, 0xf971} is logged. GW1-only sourced read: version reg
	 * 0x0002 (core.c:1114), logged raw as the bind falsifier. */
	if (s5kgw1->chip == S5KGW1_CHIP_GW1) {
		ret = cci_read(s5kgw1->regmap, S5KGW1_VERSION_REG, &val, NULL);
		if (ret)
			return ret;
		dev_info(s5kgw1->dev, "s5kgw1 raw version reg0x0002=0x%llx accept_ids={0x%04x,0x%04x}\n",
			 val, S5KGW1_CHIP_ID_GW1, S5KGW1_CHIP_ID_GW1P);
	} else {
		dev_warn(s5kgw1->dev, "imx682 chip-id reg UNKNOWN (TODO-HAL) expect_id=0x%04x\n",
			 S5KGW1_CHIP_ID_IMX682);
	}
	return 0;
}

static int s5kgw1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = S5KGW1_MBUS_CODE;
	return 0;
}

static int s5kgw1_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5kgw1 *s5kgw1 = to_s5kgw1(sd);
	int ret;

	if (!enable)
		return 0;
	ret = pm_runtime_resume_and_get(s5kgw1->dev);
	if (ret < 0)
		return ret;
	/* ponytail: full init table UNKNOWN (DS applies the HAL packet at
	 * cam_sensor_core.c cam_sensor_apply_settings). The four 1-reg
	 * MIPI fragments above are baked but are NOT a stream init.
	 * Upgrade: apply fragments + harvested init table here. */
	dev_err(s5kgw1->dev, "streamon blocked: init table UNKNOWN (TODO-HAL)\n");
	pm_runtime_put(s5kgw1->dev);
	return -EINVAL;
}

static const struct v4l2_subdev_video_ops s5kgw1_video_ops = {
	.s_stream = s5kgw1_s_stream,
};

static const struct v4l2_subdev_pad_ops s5kgw1_pad_ops = {
	.enum_mbus_code = s5kgw1_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
};

static const struct v4l2_subdev_ops s5kgw1_subdev_ops = {
	.video = &s5kgw1_video_ops,
	.pad = &s5kgw1_pad_ops,
};

static int s5kgw1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kgw1 *s5kgw1;
	unsigned int i;
	int ret;

	s5kgw1 = devm_kzalloc(dev, sizeof(*s5kgw1), GFP_KERNEL);
	if (!s5kgw1)
		return -ENOMEM;
	s5kgw1->dev = dev;
	s5kgw1->chip = (enum s5kgw1_chip)(uintptr_t)
		device_get_match_data(dev);
	mutex_init(&s5kgw1->lock);

	ret = s5kgw1_parse_fwnode(s5kgw1);
	if (ret)
		return ret;

	s5kgw1->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5kgw1->regmap))
		return dev_err_probe(dev, PTR_ERR(s5kgw1->regmap),
				     "failed to init CCI\n");

	s5kgw1->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       S5KGW1_DEFAULT_CLK_FREQ);
	if (IS_ERR(s5kgw1->xclk))
		return dev_err_probe(dev, PTR_ERR(s5kgw1->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(s5kgw1_supply_names); i++)
		s5kgw1->supplies[i].supply = s5kgw1_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5kgw1_supply_names),
				      s5kgw1->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	s5kgw1->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s5kgw1->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5kgw1->reset_gpio),
				     "failed to get reset gpio\n");

	v4l2_i2c_subdev_init(&s5kgw1->sd, client, &s5kgw1_subdev_ops);
	s5kgw1->sd.state_lock = &s5kgw1->lock;

	ret = s5kgw1_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = s5kgw1_identify_module(s5kgw1);
	if (ret) {
		dev_err(dev, "failed to find sensor: %d\n", ret);
		s5kgw1_power_off(dev);
		return ret;
	}

	s5kgw1->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5kgw1->pad.flags = MEDIA_PAD_FL_SOURCE;
	s5kgw1->sd.dev = &client->dev;
	s5kgw1->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&s5kgw1->sd.entity, 1, &s5kgw1->pad);
	if (ret < 0)
		return dev_err_probe(dev, ret, "media entity init failed\n");

	ret = v4l2_subdev_init_finalize(&s5kgw1->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "subdev init failed\n");

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&s5kgw1->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "async register failed\n");
	return 0;
}

static void s5kgw1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kgw1 *s5kgw1 = to_s5kgw1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&s5kgw1->sd.entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5kgw1_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id s5kgw1_of_match[] = {
	{ .compatible = "samsung,s5kgw1", .data = (void *)S5KGW1_CHIP_GW1 },
	{ .compatible = "sony,imx682", .data = (void *)S5KGW1_CHIP_IMX682 },
	{ }
};
MODULE_DEVICE_TABLE(of, s5kgw1_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(s5kgw1_pm_ops,
				 s5kgw1_power_off,
				 s5kgw1_power_on,
				 NULL);

static struct i2c_driver s5kgw1_i2c_driver = {
	.driver = {
		.of_match_table = s5kgw1_of_match,
		.pm = pm_ptr(&s5kgw1_pm_ops),
		.name = "s5kgw1",
	},
	.probe = s5kgw1_probe,
	.remove = s5kgw1_remove,
};
module_i2c_driver(s5kgw1_i2c_driver);

MODULE_DESCRIPTION("Samsung S5KGW1 / Sony IMX682 camera driver (A71 main)");
MODULE_LICENSE("GPL");
