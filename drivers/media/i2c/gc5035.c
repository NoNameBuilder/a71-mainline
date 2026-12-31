// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for the GalaxyCore GC5035 5 MP rear macro/depth sensor (A71).
 *
 * Register sequences are the A71 stock Chromatix module tables
 * (com.samsung.sensormodule.3_lsi_gc5035.bin and
 * com.samsung.sensormodule.4_lsi_gc5035_macro.bin).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/units.h>
#include <linux/videodev2.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>

#include "gc5035-regs.h"

#define GC5035_REG_CHIP_ID_H		CCI_REG8(0xf0)
#define GC5035_REG_CHIP_ID_L		CCI_REG8(0xf1)
#define GC5035_REG_PAGE			CCI_REG8(0xfe)
#define GC5035_REG_STREAM		CCI_REG8(0x3e)
#define GC5035_REG_EXPOSURE		CCI_REG16(0x03)
#define GC5035_REG_VTS			CCI_REG16(0x41)
#define GC5035_REG_ANALOGUE_GAIN	CCI_REG8(0xb6)
#define GC5035_REG_DIGITAL_GAIN_H	CCI_REG8(0xb1)
#define GC5035_REG_DIGITAL_GAIN_L	CCI_REG8(0xb2)

#define GC5035_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10
#define GC5035_DEFAULT_CLK_FREQ		(24 * HZ_PER_MHZ)
#define GC5035_LINK_FREQ		438000000LL
#define GC5035_LANES			2
#define GC5035_WIDTH			2576
#define GC5035_HEIGHT			1932
#define GC5035_HTS			2912
#define GC5035_VTS_DEF			2004
#define GC5035_VTS_MAX			16383
#define GC5035_EXPOSURE_MIN		4
#define GC5035_EXPOSURE_MARGIN		16
#define GC5035_EXPOSURE_DEF		1800
#define GC5035_GAIN_MIN			256
#define GC5035_GAIN_MAX			4096
#define GC5035_GAIN_DEF			256

static const u16 gc5035_agc_gain[][2] = {
	{ 256, 0 },
	{ 302, 1 },
	{ 358, 2 },
	{ 425, 3 },
	{ 502, 8 },
	{ 599, 9 },
	{ 717, 10 },
	{ 845, 11 },
	{ 998, 12 },
	{ 1203, 13 },
	{ 1434, 14 },
	{ 1710, 15 },
	{ 1997, 16 },
	{ 2355, 17 },
	{ 2816, 18 },
	{ 3318, 19 },
	{ 3994, 20 },
};

struct gc5035_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u32 fps;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
	s64 pixel_rate;
};

static const s64 gc5035_link_freq_menu[] = {
	GC5035_LINK_FREQ,
};

static const struct gc5035_mode gc5035_modes[] = {
	{
		.width = GC5035_WIDTH, .height = GC5035_HEIGHT,
		.hts = GC5035_HTS, .vts_def = GC5035_VTS_DEF, .fps = 30,
		.regs = gc5035_mode_regs,
		.num_regs = ARRAY_SIZE(gc5035_mode_regs),
		.pixel_rate = 175200000,
	},
};

struct gc5035 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct mutex lock;
	struct clk *xclk;
	struct regulator *vio;
	struct regulator *vdig;
	struct regulator *vana;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vana_gpio;
	struct gpio_desc *vdig_gpio;
	struct gpio_desc *custom1_gpio;
	struct regmap *regmap;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	const struct gc5035_mode *mode;
};

static inline struct gc5035 *to_gc5035(struct v4l2_subdev *sd)
{
	return container_of(sd, struct gc5035, sd);
}

static int gc5035_write_gain(struct gc5035 *gc5035, u32 gain)
{
	unsigned int i;
	u32 base, fine;
	int ret = 0;

	for (i = ARRAY_SIZE(gc5035_agc_gain) - 1; i > 0; i--) {
		if (gain >= gc5035_agc_gain[i][0])
			break;
	}

	base = gc5035_agc_gain[i][0];
	fine = gain * 256 / base;

	cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
	cci_write(gc5035->regmap, GC5035_REG_ANALOGUE_GAIN,
		  gc5035_agc_gain[i][1], &ret);
	cci_write(gc5035->regmap, GC5035_REG_DIGITAL_GAIN_H,
		  (fine >> 8) & 0x0f, &ret);
	cci_write(gc5035->regmap, GC5035_REG_DIGITAL_GAIN_L,
		  fine & 0xfc, &ret);
	return ret;
}

static int gc5035_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc5035 *gc5035 = container_of(ctrl->handler, struct gc5035, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		__v4l2_ctrl_modify_range(gc5035->exposure, GC5035_EXPOSURE_MIN,
					 gc5035->mode->height + ctrl->val - GC5035_EXPOSURE_MARGIN,
					 1, min_t(s32, gc5035->exposure->val,
						  gc5035->mode->height + ctrl->val - GC5035_EXPOSURE_MARGIN));

	if (!pm_runtime_get_if_in_use(gc5035->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
		cci_write(gc5035->regmap, GC5035_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc5035_write_gain(gc5035, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
		cci_write(gc5035->regmap, GC5035_REG_VTS,
			  gc5035->mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(gc5035->dev);
	return ret;
}

static const struct v4l2_ctrl_ops gc5035_ctrl_ops = {
	.s_ctrl = gc5035_s_ctrl,
};

static struct regulator *gc5035_get_regulator(struct device *dev, const char *name)
{
	struct regulator *reg;

	reg = devm_regulator_get_optional(dev, name);
	if (IS_ERR(reg)) {
		if (PTR_ERR(reg) == -ENODEV)
			return NULL;
		return reg;
	}
	return reg;
}

static int gc5035_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5035 *gc5035 = to_gc5035(sd);
	int ret;

	if (gc5035->vio) {
		ret = regulator_enable(gc5035->vio);
		if (ret)
			return ret;
		usleep_range(1000, 2000);
	}

	if (gc5035->vdig) {
		ret = regulator_enable(gc5035->vdig);
		if (ret)
			goto err_vio;
		usleep_range(1000, 2000);
	} else if (gc5035->vdig_gpio) {
		gpiod_set_value_cansleep(gc5035->vdig_gpio, 1);
		usleep_range(1000, 2000);
	}

	if (gc5035->vana) {
		ret = regulator_enable(gc5035->vana);
		if (ret)
			goto err_vdig;
		usleep_range(1000, 2000);
	} else if (gc5035->vana_gpio) {
		gpiod_set_value_cansleep(gc5035->vana_gpio, 1);
		usleep_range(1000, 2000);
	}

	if (gc5035->custom1_gpio) {
		gpiod_set_value_cansleep(gc5035->custom1_gpio, 1);
		usleep_range(1000, 2000);
	}

	ret = clk_prepare_enable(gc5035->xclk);
	if (ret)
		goto err_vana;
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(gc5035->reset_gpio, 0);
	usleep_range(1000, 2000);
	msleep(5);
	return 0;

err_vana:
	if (gc5035->vana)
		regulator_disable(gc5035->vana);
	else if (gc5035->vana_gpio)
		gpiod_set_value_cansleep(gc5035->vana_gpio, 0);
err_vdig:
	if (gc5035->vdig)
		regulator_disable(gc5035->vdig);
	else if (gc5035->vdig_gpio)
		gpiod_set_value_cansleep(gc5035->vdig_gpio, 0);
err_vio:
	if (gc5035->vio)
		regulator_disable(gc5035->vio);
	if (gc5035->custom1_gpio)
		gpiod_set_value_cansleep(gc5035->custom1_gpio, 0);
	return ret;
}

static int gc5035_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct gc5035 *gc5035 = to_gc5035(sd);

	usleep_range(200, 300);
	gpiod_set_value_cansleep(gc5035->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(gc5035->xclk);
	usleep_range(1000, 2000);
	if (gc5035->custom1_gpio)
		gpiod_set_value_cansleep(gc5035->custom1_gpio, 0);
	if (gc5035->vana)
		regulator_disable(gc5035->vana);
	else if (gc5035->vana_gpio)
		gpiod_set_value_cansleep(gc5035->vana_gpio, 0);
	if (gc5035->vdig)
		regulator_disable(gc5035->vdig);
	else if (gc5035->vdig_gpio)
		gpiod_set_value_cansleep(gc5035->vdig_gpio, 0);
	if (gc5035->vio)
		regulator_disable(gc5035->vio);
	return 0;
}

static void gc5035_fill_format(struct v4l2_mbus_framefmt *fmt,
			       const struct gc5035_mode *mode)
{
	fmt->code = GC5035_MBUS_CODE;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int gc5035_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	gc5035_fill_format(v4l2_subdev_state_get_format(state, 0),
			   &gc5035_modes[0]);
	*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect){
		.width = gc5035_modes[0].width,
		.height = gc5035_modes[0].height,
	};
	return 0;
}

static int gc5035_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct gc5035 *gc5035 = to_gc5035(sd);
	const struct gc5035_mode *mode;

	mode = v4l2_find_nearest_size(gc5035_modes, ARRAY_SIZE(gc5035_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	gc5035_fill_format(&fmt->format, mode);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect){
		.width = mode->width,
		.height = mode->height,
	};

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && gc5035->mode != mode) {
		u32 hblank = mode->hts - mode->width;

		gc5035->mode = mode;
		__v4l2_ctrl_s_ctrl_int64(gc5035->pixel_rate, mode->pixel_rate);
		__v4l2_ctrl_modify_range(gc5035->hblank, hblank, hblank, 1, hblank);
		__v4l2_ctrl_modify_range(gc5035->vblank, mode->vts_def - mode->height,
					 GC5035_VTS_MAX - mode->height, 1,
					 mode->vts_def - mode->height);
		__v4l2_ctrl_s_ctrl(gc5035->vblank, mode->vts_def - mode->height);
		__v4l2_ctrl_modify_range(gc5035->exposure, GC5035_EXPOSURE_MIN,
					 mode->vts_def - GC5035_EXPOSURE_MARGIN, 1,
					 min_t(s32, gc5035->exposure->val,
					       mode->vts_def - GC5035_EXPOSURE_MARGIN));
	}
	return 0;
}

static int gc5035_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = GC5035_MBUS_CODE;
	return 0;
}

static int gc5035_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(gc5035_modes) ||
	    fse->code != GC5035_MBUS_CODE)
		return -EINVAL;
	fse->min_width = fse->max_width = gc5035_modes[fse->index].width;
	fse->min_height = fse->max_height = gc5035_modes[fse->index].height;
	return 0;
}

static int gc5035_get_selection(struct v4l2_subdev *sd,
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
			.width = gc5035_modes[0].width,
			.height = gc5035_modes[0].height,
		};
		return 0;
	}
	return -EINVAL;
}

static int gc5035_apply_tables(struct gc5035 *gc5035)
{
	int ret = 0;

	cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
	if (ret)
		return ret;
	ret = cci_multi_reg_write(gc5035->regmap, gc5035_init_regs,
				  ARRAY_SIZE(gc5035_init_regs), &ret);
	if (ret)
		return ret;
	udelay(100);
	return cci_multi_reg_write(gc5035->regmap, gc5035_modes[0].regs,
				   gc5035_modes[0].num_regs, &ret);
}

static int gc5035_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct gc5035 *gc5035 = to_gc5035(sd);
	int ret = 0;


	if (!enable) {
		cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
		cci_write(gc5035->regmap, GC5035_REG_STREAM, 0x00, &ret);
		if (gc5035->custom1_gpio)
			gpiod_set_value_cansleep(gc5035->custom1_gpio, 0);
		pm_runtime_put_autosuspend(gc5035->dev);
		return ret;
	}

	ret = pm_runtime_resume_and_get(gc5035->dev);
	if (ret < 0)
		return ret;

	ret = gc5035_apply_tables(gc5035);
	if (ret) {
		dev_err(gc5035->dev, "failed to apply mode tables (%d)\n", ret);
		goto err_put;
	}

	ret = __v4l2_ctrl_handler_setup(&gc5035->ctrls);
	if (ret)
		goto err_put;

	cci_write(gc5035->regmap, GC5035_REG_PAGE, 0, &ret);
	cci_write(gc5035->regmap, GC5035_REG_STREAM, 0x91, &ret);
	if (ret)
		goto err_put;
	return 0;

err_put:
	pm_runtime_put_autosuspend(gc5035->dev);
	return ret;
}

static int gc5035_init_controls(struct gc5035 *gc5035)
{
	struct v4l2_ctrl_handler *hdl = &gc5035->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 hblank = gc5035_modes[0].hts - gc5035_modes[0].width;
	u32 vblank = gc5035_modes[0].vts_def - gc5035_modes[0].height;
	int ret;

	v4l2_ctrl_handler_init(hdl, 8);

	gc5035->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       gc5035_modes[0].pixel_rate,
					       gc5035_modes[0].pixel_rate, 1,
					       gc5035_modes[0].pixel_rate);
	if (gc5035->pixel_rate)
		gc5035->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5035->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(gc5035_link_freq_menu) - 1,
						   0, gc5035_link_freq_menu);
	if (gc5035->link_freq)
		gc5035->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5035->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (gc5035->hblank)
		gc5035->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	gc5035->vblank = v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_VBLANK,
					   vblank, GC5035_VTS_MAX - gc5035_modes[0].height,
					   1, vblank);
	gc5035->exposure = v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_EXPOSURE,
					     GC5035_EXPOSURE_MIN,
					     gc5035_modes[0].vts_def - GC5035_EXPOSURE_MARGIN,
					     1, GC5035_EXPOSURE_DEF);
	v4l2_ctrl_new_std(hdl, &gc5035_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  GC5035_GAIN_MIN, GC5035_GAIN_MAX, 1, GC5035_GAIN_DEF);

	if (hdl->error) {
		ret = hdl->error;
		goto err;
	}

	ret = v4l2_fwnode_device_parse(gc5035->dev, &props);
	if (ret)
		goto err;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &gc5035_ctrl_ops, &props);
	if (ret)
		goto err;

	gc5035->sd.ctrl_handler = hdl;
	return 0;

err:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static const struct v4l2_subdev_video_ops gc5035_video_ops = {
	.s_stream = gc5035_s_stream,
};

static const struct v4l2_subdev_pad_ops gc5035_pad_ops = {
	.enum_mbus_code = gc5035_enum_mbus_code,
	.enum_frame_size = gc5035_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = gc5035_set_fmt,
	.get_selection = gc5035_get_selection,
};

static const struct v4l2_subdev_ops gc5035_subdev_ops = {
	.video = &gc5035_video_ops,
	.pad = &gc5035_pad_ops,
};

static const struct v4l2_subdev_internal_ops gc5035_internal_ops = {
	.init_state = gc5035_init_state,
};

static int gc5035_check_hwcfg(struct device *dev)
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

	if (ep.bus.mipi_csi2.num_data_lanes != GC5035_LANES) {
		dev_err(dev, "only %d data lanes are supported\n", GC5035_LANES);
		ret = -EINVAL;
	} else if (ep.nr_of_link_frequencies < 1 ||
		   ep.link_frequencies[0] != GC5035_LINK_FREQ) {
		dev_err(dev, "link-frequencies must start with %lld\n",
			GC5035_LINK_FREQ);
		ret = -EINVAL;
	}

	v4l2_fwnode_endpoint_free(&ep);
	return ret;
}

static int gc5035_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gc5035 *gc5035;
	u64 id_h = 0, id_l = 0;
	int ret;

	gc5035 = devm_kzalloc(dev, sizeof(*gc5035), GFP_KERNEL);
	if (!gc5035)
		return -ENOMEM;
	gc5035->dev = dev;
	gc5035->mode = &gc5035_modes[0];
	mutex_init(&gc5035->lock);

	ret = gc5035_check_hwcfg(dev);
	if (ret)
		return ret;

	gc5035->regmap = devm_cci_regmap_init_i2c(client, 8);
	if (IS_ERR(gc5035->regmap))
		return dev_err_probe(dev, PTR_ERR(gc5035->regmap),
				     "failed to init CCI\n");

	gc5035->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       GC5035_DEFAULT_CLK_FREQ);
	if (IS_ERR(gc5035->xclk))
		return dev_err_probe(dev, PTR_ERR(gc5035->xclk),
				     "failed to get xclk\n");

	gc5035->vio = gc5035_get_regulator(dev, "vio");
	if (IS_ERR(gc5035->vio))
		return dev_err_probe(dev, PTR_ERR(gc5035->vio), "failed to get vio\n");
	gc5035->vdig = gc5035_get_regulator(dev, "vdig");
	if (IS_ERR(gc5035->vdig))
		return dev_err_probe(dev, PTR_ERR(gc5035->vdig), "failed to get vdig\n");
	gc5035->vana = gc5035_get_regulator(dev, "vana");
	if (IS_ERR(gc5035->vana))
		return dev_err_probe(dev, PTR_ERR(gc5035->vana), "failed to get vana\n");

	gc5035->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gc5035->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5035->reset_gpio),
				     "failed to get reset gpio\n");

	gc5035->vana_gpio = devm_gpiod_get_optional(dev, "vana", GPIOD_OUT_LOW);
	if (IS_ERR(gc5035->vana_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5035->vana_gpio),
				     "failed to get vana gpio\n");
	gc5035->vdig_gpio = devm_gpiod_get_optional(dev, "vdig", GPIOD_OUT_LOW);
	if (IS_ERR(gc5035->vdig_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5035->vdig_gpio),
				     "failed to get vdig gpio\n");
	gc5035->custom1_gpio = devm_gpiod_get_optional(dev, "custom1", GPIOD_OUT_LOW);
	if (IS_ERR(gc5035->custom1_gpio))
		return dev_err_probe(dev, PTR_ERR(gc5035->custom1_gpio),
				     "failed to get custom1 gpio\n");

	v4l2_i2c_subdev_init(&gc5035->sd, client, &gc5035_subdev_ops);
	gc5035->sd.internal_ops = &gc5035_internal_ops;

	ret = gc5035_init_controls(gc5035);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init controls\n");
	gc5035->sd.state_lock = gc5035->ctrls.lock;

	ret = gc5035_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = 0;
	cci_read(gc5035->regmap, GC5035_REG_CHIP_ID_H, &id_h, &ret);
	if (!ret)
		cci_read(gc5035->regmap, GC5035_REG_CHIP_ID_L, &id_l, &ret);
	if (ret)
		dev_warn(dev, "failed to read chip ID (%d)\n", ret);
	else
		dev_info(dev, "chip ID 0x%02llx%02llx\n", id_h, id_l);

	gc5035->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	gc5035->pad.flags = MEDIA_PAD_FL_SOURCE;
	gc5035->sd.dev = &client->dev;
	gc5035->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&gc5035->sd.entity, 1, &gc5035->pad);
	if (ret < 0)
		return dev_err_probe(dev, ret, "media entity init failed\n");

	ret = v4l2_subdev_init_finalize(&gc5035->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "subdev init failed\n");

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&gc5035->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "async register failed\n");
	return 0;
}

static void gc5035_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc5035 *gc5035 = to_gc5035(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&gc5035->sd.entity);
	v4l2_ctrl_handler_free(&gc5035->ctrls);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		gc5035_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id gc5035_of_match[] = {
	{ .compatible = "galaxycore,gc5035" },
	{ }
};
MODULE_DEVICE_TABLE(of, gc5035_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(gc5035_pm_ops,
				 gc5035_power_off,
				 gc5035_power_on,
				 NULL);

static struct i2c_driver gc5035_i2c_driver = {
	.driver = {
		.of_match_table = gc5035_of_match,
		.pm = pm_ptr(&gc5035_pm_ops),
		.name = "gc5035",
	},
	.probe = gc5035_probe,
	.remove = gc5035_remove,
};
module_i2c_driver(gc5035_i2c_driver);

MODULE_DESCRIPTION("GalaxyCore GC5035 camera driver (A71 macro/depth)");
MODULE_LICENSE("GPL");
