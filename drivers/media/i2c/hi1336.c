// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Hynix HI1336 / H11336 rear ultra-wide sensor (A71).
 *
 * Register sequences are the A71 stock Chromatix module tables
 * (com.samsung.sensormodule.2_hynix_hi1336.bin).
 */

#include <linux/clk.h>
#include <linux/delay.h>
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
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

#include "hi1336-regs.h"

#define HI1336_REG_STREAM	CCI_REG16(0x0808)
#define HI1336_MBUS_CODE	MEDIA_BUS_FMT_SGBRG10_1X10
#define HI1336_DEFAULT_CLK_FREQ	(24 * HZ_PER_MHZ)
#define HI1336_LINK_FREQ	732000000LL
#define HI1336_LINK_FREQ_120FPS	915000000LL
#define HI1336_LANES		4
#define HI1336_REG_EXPOSURE	CCI_REG16(0x020a)
#define HI1336_REG_ANALOGUE_GAIN	CCI_REG16(0x0212)
#define HI1336_REG_VTS		CCI_REG16(0x020e)
#define HI1336_VTS_MAX		0x7fff
#define HI1336_EXPOSURE_MIN	4
#define HI1336_EXPOSURE_MARGIN	4
#define HI1336_GAIN_MIN		0
#define HI1336_GAIN_MAX		240
#define HI1336_GAIN_DEF		0

static const char *const hi1336_supply_names[] = {
	"vio",
	"vdig",
};

struct hi1336_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u32 fps;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
	unsigned int link_freq_index;
	s64 pixel_rate;
};

static const s64 hi1336_link_freq_menu[] = {
	HI1336_LINK_FREQ,
	HI1336_LINK_FREQ_120FPS,
};

static const struct hi1336_mode hi1336_modes[] = {
	{
		.width = 4000, .height = 3000,
		.hts = 5860, .vts_def = 3316, .fps = 30,
		.regs = hi1336_mode_regs_0,
		.num_regs = ARRAY_SIZE(hi1336_mode_regs_0),
		.link_freq_index = 0,
		.pixel_rate = 585600000,
	},
	{
		.width = 4000, .height = 2256,
		.hts = 5860, .vts_def = 3316, .fps = 30,
		.regs = hi1336_mode_regs_1,
		.num_regs = ARRAY_SIZE(hi1336_mode_regs_1),
		.link_freq_index = 0,
		.pixel_rate = 585600000,
	},
	{
		.width = 992, .height = 744,
		.hts = 7324, .vts_def = 829, .fps = 120,
		.regs = hi1336_mode_regs_2,
		.num_regs = ARRAY_SIZE(hi1336_mode_regs_2),
		.link_freq_index = 1,
		.pixel_rate = 732000000,
	},
};

struct hi1336 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct mutex lock;
	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(hi1336_supply_names)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vana_gpio;
	struct regmap *regmap;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	const struct hi1336_mode *mode;
};

static int hi1336_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hi1336 *hi1336 = container_of(ctrl->handler, struct hi1336, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		__v4l2_ctrl_modify_range(hi1336->exposure, HI1336_EXPOSURE_MIN,
					 hi1336->mode->height + ctrl->val - HI1336_EXPOSURE_MARGIN,
					 1, hi1336->mode->height + ctrl->val - HI1336_EXPOSURE_MARGIN);

	if (!pm_runtime_get_if_in_use(hi1336->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(hi1336->regmap, HI1336_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(hi1336->regmap, HI1336_REG_ANALOGUE_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(hi1336->regmap, HI1336_REG_VTS,
			  hi1336->mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(hi1336->dev);
	return ret;
}

static const struct v4l2_ctrl_ops hi1336_ctrl_ops = {
	.s_ctrl = hi1336_s_ctrl,
};

static inline struct hi1336 *to_hi1336(struct v4l2_subdev *sd)
{
	return container_of(sd, struct hi1336, sd);
}

static int hi1336_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi1336 *hi1336 = to_hi1336(sd);
	int ret;

	if (hi1336->vana_gpio)
		gpiod_set_value_cansleep(hi1336->vana_gpio, 1);
	usleep_range(1000, 2000);
	ret = regulator_enable(hi1336->supplies[1].consumer); /* vdig */
	if (ret)
		goto err_vana;
	usleep_range(1000, 2000);
	ret = regulator_enable(hi1336->supplies[0].consumer); /* vio */
	if (ret)
		goto err_vdig;
	ret = clk_prepare_enable(hi1336->xclk);
	if (ret)
		goto err_vio;
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(hi1336->reset_gpio, 0);
	usleep_range(1000, 2000);
	msleep(5);
	return 0;

err_vio:
	regulator_disable(hi1336->supplies[0].consumer);
err_vdig:
	regulator_disable(hi1336->supplies[1].consumer);
err_vana:
	if (hi1336->vana_gpio)
		gpiod_set_value_cansleep(hi1336->vana_gpio, 0);
	return ret;
}

static int hi1336_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi1336 *hi1336 = to_hi1336(sd);

	usleep_range(200, 300);
	gpiod_set_value_cansleep(hi1336->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(hi1336->xclk);
	usleep_range(1000, 2000);
	regulator_disable(hi1336->supplies[0].consumer); /* vio */
	regulator_disable(hi1336->supplies[1].consumer); /* vdig */
	if (hi1336->vana_gpio)
		gpiod_set_value_cansleep(hi1336->vana_gpio, 0);
	return 0;
}

static void hi1336_fill_format(struct v4l2_mbus_framefmt *fmt,
			       const struct hi1336_mode *mode)
{
	fmt->code = HI1336_MBUS_CODE;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int hi1336_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	hi1336_fill_format(v4l2_subdev_state_get_format(state, 0),
			   &hi1336_modes[0]);
	*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect){
		.width = hi1336_modes[0].width,
		.height = hi1336_modes[0].height,
	};
	return 0;
}

static int hi1336_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct hi1336 *hi1336 = to_hi1336(sd);
	const struct hi1336_mode *mode;

	mode = v4l2_find_nearest_size(hi1336_modes, ARRAY_SIZE(hi1336_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	hi1336_fill_format(&fmt->format, mode);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect){
		.width = mode->width,
		.height = mode->height,
	};

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && hi1336->mode != mode) {
		u32 hblank = mode->hts - mode->width;

		hi1336->mode = mode;
		__v4l2_ctrl_s_ctrl_int64(hi1336->pixel_rate, mode->pixel_rate);
		__v4l2_ctrl_s_ctrl(hi1336->link_freq, mode->link_freq_index);
		__v4l2_ctrl_modify_range(hi1336->hblank, hblank, hblank, 1, hblank);
		__v4l2_ctrl_modify_range(hi1336->vblank, mode->vts_def - mode->height,
					 HI1336_VTS_MAX - mode->height, 1,
					 mode->vts_def - mode->height);
		__v4l2_ctrl_s_ctrl(hi1336->vblank, mode->vts_def - mode->height);
		__v4l2_ctrl_modify_range(hi1336->exposure, HI1336_EXPOSURE_MIN,
					 mode->vts_def - HI1336_EXPOSURE_MARGIN, 1,
					 min_t(s32, hi1336->exposure->val,
					       mode->vts_def - HI1336_EXPOSURE_MARGIN));
	}
	return 0;
}

static int hi1336_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = HI1336_MBUS_CODE;
	return 0;
}

static int hi1336_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(hi1336_modes) ||
	    fse->code != HI1336_MBUS_CODE)
		return -EINVAL;
	fse->min_width = fse->max_width = hi1336_modes[fse->index].width;
	fse->min_height = fse->max_height = hi1336_modes[fse->index].height;
	return 0;
}

static int hi1336_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = (struct v4l2_rect){
			.width = hi1336_modes[0].width,
			.height = hi1336_modes[0].height,
		};
		return 0;
	}
	return -EINVAL;
}

static int hi1336_apply_tables(struct hi1336 *hi1336)
{
	int ret = 0;

	ret = cci_multi_reg_write(hi1336->regmap, hi1336_init_regs, 1, &ret);
	if (ret)
		return ret;
	udelay(16);
	ret = cci_multi_reg_write(hi1336->regmap, hi1336_init_regs + 1,
				  ARRAY_SIZE(hi1336_init_regs) - 1, &ret);
	if (ret)
		return ret;
	return cci_multi_reg_write(hi1336->regmap, hi1336->mode->regs,
				   hi1336->mode->num_regs, &ret);
}

static int hi1336_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct hi1336 *hi1336 = to_hi1336(sd);
	int ret = 0;


	if (!enable) {
		cci_write(hi1336->regmap, HI1336_REG_STREAM, 0, &ret);
		pm_runtime_put_autosuspend(hi1336->dev);
		return ret;
	}

	ret = pm_runtime_resume_and_get(hi1336->dev);
	if (ret < 0)
		return ret;

	ret = hi1336_apply_tables(hi1336);
	if (ret) {
		dev_err(hi1336->dev, "failed to apply mode tables (%d)\n", ret);
		goto err_put;
	}

	ret = __v4l2_ctrl_handler_setup(&hi1336->ctrls);
	if (ret)
		goto err_put;

	cci_write(hi1336->regmap, HI1336_REG_STREAM, 1, &ret);
	if (ret)
		goto err_put;
	return 0;

err_put:
	pm_runtime_put_autosuspend(hi1336->dev);
	return ret;
}

static int hi1336_init_controls(struct hi1336 *hi1336)
{
	struct v4l2_ctrl_handler *hdl = &hi1336->ctrls;
	struct v4l2_fwnode_device_properties props;
	s64 min_rate = hi1336_modes[0].pixel_rate;
	s64 max_rate = hi1336_modes[0].pixel_rate;
	unsigned int i;
	int ret;

	for (i = 1; i < ARRAY_SIZE(hi1336_modes); i++) {
		min_rate = min(min_rate, hi1336_modes[i].pixel_rate);
		max_rate = max(max_rate, hi1336_modes[i].pixel_rate);
	}

	v4l2_ctrl_handler_init(hdl, 8);

	hi1336->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       min_rate, max_rate, 1,
					       hi1336_modes[0].pixel_rate);
	if (hi1336->pixel_rate)
		hi1336->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi1336->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(hi1336_link_freq_menu) - 1,
						   0, hi1336_link_freq_menu);
	if (hi1336->link_freq)
		hi1336->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi1336->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hi1336_modes[0].hts - hi1336_modes[0].width,
					   hi1336_modes[0].hts - hi1336_modes[0].width, 1,
					   hi1336_modes[0].hts - hi1336_modes[0].width);
	if (hi1336->hblank)
		hi1336->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	hi1336->vblank = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_VBLANK,
					   hi1336_modes[0].vts_def - hi1336_modes[0].height,
					   HI1336_VTS_MAX - hi1336_modes[0].height, 1,
					   hi1336_modes[0].vts_def - hi1336_modes[0].height);
	hi1336->exposure = v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_EXPOSURE,
					     HI1336_EXPOSURE_MIN,
					     hi1336_modes[0].vts_def - HI1336_EXPOSURE_MARGIN,
					     1, hi1336_modes[0].vts_def - HI1336_EXPOSURE_MARGIN);
	v4l2_ctrl_new_std(hdl, &hi1336_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  HI1336_GAIN_MIN, HI1336_GAIN_MAX, 1, HI1336_GAIN_DEF);

	if (hdl->error) {
		ret = hdl->error;
		goto err;
	}

	ret = v4l2_fwnode_device_parse(hi1336->dev, &props);
	if (ret)
		goto err;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &hi1336_ctrl_ops, &props);
	if (ret)
		goto err;

	hi1336->sd.ctrl_handler = hdl;
	return 0;

err:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static const struct v4l2_subdev_video_ops hi1336_video_ops = {
	.s_stream = hi1336_s_stream,
};

static const struct v4l2_subdev_pad_ops hi1336_pad_ops = {
	.enum_mbus_code = hi1336_enum_mbus_code,
	.enum_frame_size = hi1336_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = hi1336_set_fmt,
	.get_selection = hi1336_get_selection,
};

static const struct v4l2_subdev_ops hi1336_subdev_ops = {
	.video = &hi1336_video_ops,
	.pad = &hi1336_pad_ops,
};

static const struct v4l2_subdev_internal_ops hi1336_internal_ops = {
	.init_state = hi1336_init_state,
};

static int hi1336_check_hwcfg(struct device *dev)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *endpoint;
	int ret;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint)
		return dev_err_probe(dev, -EINVAL, "endpoint node not found\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret)
		return ret;

	if (ep.bus.mipi_csi2.num_data_lanes != HI1336_LANES) {
		dev_err(dev, "only %d data lanes are supported\n", HI1336_LANES);
		ret = -EINVAL;
	} else if (ep.nr_of_link_frequencies < 1 ||
		   ep.link_frequencies[0] != HI1336_LINK_FREQ) {
		dev_err(dev, "link-frequencies must start with %lld\n",
			HI1336_LINK_FREQ);
		ret = -EINVAL;
	}

	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int hi1336_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct hi1336 *hi1336;
	unsigned int i;
	int ret;

	hi1336 = devm_kzalloc(dev, sizeof(*hi1336), GFP_KERNEL);
	if (!hi1336)
		return -ENOMEM;
	hi1336->dev = dev;
	hi1336->mode = &hi1336_modes[0];
	mutex_init(&hi1336->lock);

	ret = hi1336_check_hwcfg(dev);
	if (ret)
		return ret;

	hi1336->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(hi1336->regmap))
		return dev_err_probe(dev, PTR_ERR(hi1336->regmap),
				     "failed to init CCI\n");

	hi1336->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       HI1336_DEFAULT_CLK_FREQ);
	if (IS_ERR(hi1336->xclk))
		return dev_err_probe(dev, PTR_ERR(hi1336->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(hi1336_supply_names); i++)
		hi1336->supplies[i].supply = hi1336_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(hi1336_supply_names),
				      hi1336->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	hi1336->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(hi1336->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(hi1336->reset_gpio),
				     "failed to get reset gpio\n");

	hi1336->vana_gpio = devm_gpiod_get_optional(dev, "vana",
						    GPIOD_OUT_LOW);
	if (IS_ERR(hi1336->vana_gpio))
		return dev_err_probe(dev, PTR_ERR(hi1336->vana_gpio),
				     "failed to get vana gpio\n");

	v4l2_i2c_subdev_init(&hi1336->sd, client, &hi1336_subdev_ops);
	hi1336->sd.internal_ops = &hi1336_internal_ops;

	ret = hi1336_init_controls(hi1336);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init controls\n");
	hi1336->sd.state_lock = hi1336->ctrls.lock;

	ret = hi1336_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	hi1336->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	hi1336->pad.flags = MEDIA_PAD_FL_SOURCE;
	hi1336->sd.dev = &client->dev;
	hi1336->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&hi1336->sd.entity, 1, &hi1336->pad);
	if (ret < 0)
		return dev_err_probe(dev, ret, "media entity init failed\n");

	ret = v4l2_subdev_init_finalize(&hi1336->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "subdev init failed\n");

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&hi1336->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "async register failed\n");
	return 0;
}

static void hi1336_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi1336 *hi1336 = to_hi1336(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&hi1336->sd.entity);
	v4l2_ctrl_handler_free(&hi1336->ctrls);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		hi1336_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id hi1336_of_match[] = {
	{ .compatible = "hynix,hi1336" },
	{ .compatible = "hynix,h11336" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi1336_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(hi1336_pm_ops,
				 hi1336_power_off,
				 hi1336_power_on,
				 NULL);

static struct i2c_driver hi1336_i2c_driver = {
	.driver = {
		.of_match_table = hi1336_of_match,
		.pm = pm_ptr(&hi1336_pm_ops),
		.name = "hi1336",
	},
	.probe = hi1336_probe,
	.remove = hi1336_remove,
};
module_i2c_driver(hi1336_i2c_driver);

MODULE_DESCRIPTION("Hynix HI1336/H11336 camera driver (A71 UW)");
MODULE_LICENSE("GPL");
