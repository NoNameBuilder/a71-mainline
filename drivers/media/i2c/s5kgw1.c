// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Samsung S5KGW1 (A71 rear main sensor).
 *
 * Register sequences are the A71 stock Chromatix module tables
 * (com.samsung.sensormodule.0_0_lsi_s5kgw1s_new.bin).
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

#include "s5kgw1-regs.h"

#define S5KGW1_CHIP_ID_GW1	0x0971
#define S5KGW1_CHIP_ID_GW1P	0xf971
#define S5KGW1_CHIP_ID_IMX682	0x0682
#define S5KGW1_VERSION_REG	CCI_REG16(0x0002)
#define S5KGW1_REG_STREAM	CCI_REG16(0x0100)
#define S5KGW1_STREAM_ON	0x0100
#define S5KGW1_REG_EXPOSURE	CCI_REG16(0x0202)
#define S5KGW1_REG_ANALOGUE_GAIN	CCI_REG16(0x0204)
#define S5KGW1_REG_VTS		CCI_REG16(0x0340)
#define S5KGW1_VTS_MAX		0xffff
#define S5KGW1_EXPOSURE_MIN	5
#define S5KGW1_EXPOSURE_MARGIN	4
#define S5KGW1_GAIN_MIN		0x20
#define S5KGW1_GAIN_MAX		0x200
#define S5KGW1_GAIN_DEF		0x20

#define S5KGW1_MBUS_CODE	MEDIA_BUS_FMT_SGRBG10_1X10
#define S5KGW1_DEFAULT_CLK_FREQ	(24 * HZ_PER_MHZ)
#define S5KGW1_LINK_FREQ	1062400000LL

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

struct s5kgw1_mode {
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

static const s64 s5kgw1_link_freq_menu[] = {
	S5KGW1_LINK_FREQ,
};

static const struct s5kgw1_mode s5kgw1_modes[] = {
	{
		.width = 4624, .height = 3468,
		.hts = 15360, .vts_def = 4164, .fps = 30,
		.regs = s5kgw1_mode_regs_1,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_1),
		.link_freq_index = 0,
		.pixel_rate = (s64)15360 * 4164 * 30,
	},
	{
		.width = 4624, .height = 3468,
		.hts = 21056, .vts_def = 3796, .fps = 24,
		.regs = s5kgw1_mode_regs_2,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_2),
		.link_freq_index = 0,
		.pixel_rate = (s64)21056 * 3796 * 24,
	},
	{
		.width = 9248, .height = 6936,
		.hts = 20704, .vts_def = 7132, .fps = 13,
		.regs = s5kgw1_mode_regs_0,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_0),
		.link_freq_index = 0,
		.pixel_rate = (s64)20704 * 7132 * 13,
	},
	{
		.width = 4000, .height = 3000,
		.hts = 16448, .vts_def = 3890, .fps = 30,
		.regs = s5kgw1_mode_regs_9,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_9),
		.link_freq_index = 0,
		.pixel_rate = (s64)16448 * 3890 * 30,
	},
	{
		.width = 4624, .height = 2604,
		.hts = 21056, .vts_def = 3036, .fps = 30,
		.regs = s5kgw1_mode_regs_8,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_8),
		.link_freq_index = 0,
		.pixel_rate = (s64)21056 * 3036 * 30,
	},
	{
		.width = 3664, .height = 2748,
		.hts = 15360, .vts_def = 4164, .fps = 30,
		.regs = s5kgw1_mode_regs_7,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_7),
		.link_freq_index = 0,
		.pixel_rate = (s64)15360 * 4164 * 30,
	},
	{
		.width = 2320, .height = 1736,
		.hts = 7744, .vts_def = 2066, .fps = 120,
		.regs = s5kgw1_mode_regs_5,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_5),
		.link_freq_index = 0,
		.pixel_rate = (s64)7744 * 2066 * 120,
	},
	{
		.width = 2312, .height = 1304,
		.hts = 7744, .vts_def = 4132, .fps = 60,
		.regs = s5kgw1_mode_regs_6,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_6),
		.link_freq_index = 0,
		.pixel_rate = (s64)7744 * 4132 * 60,
	},
	{
		.width = 2000, .height = 1128,
		.hts = 6176, .vts_def = 1292, .fps = 240,
		.regs = s5kgw1_mode_regs_3,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_3),
		.link_freq_index = 0,
		.pixel_rate = (s64)6176 * 1292 * 240,
	},
	{
		.width = 864, .height = 488,
		.hts = 7744, .vts_def = 576, .fps = 430,
		.regs = s5kgw1_mode_regs_4,
		.num_regs = ARRAY_SIZE(s5kgw1_mode_regs_4),
		.link_freq_index = 0,
		.pixel_rate = (s64)7744 * 576 * 430,
	},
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

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	const struct s5kgw1_mode *mode;
};

static int s5kgw1_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgw1 *s5kgw1 = container_of(ctrl->handler, struct s5kgw1, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		__v4l2_ctrl_modify_range(s5kgw1->exposure, S5KGW1_EXPOSURE_MIN,
					 s5kgw1->mode->height + ctrl->val - S5KGW1_EXPOSURE_MARGIN,
					 1, s5kgw1->mode->height + ctrl->val - S5KGW1_EXPOSURE_MARGIN);

	if (!pm_runtime_get_if_in_use(s5kgw1->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s5kgw1->regmap, S5KGW1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s5kgw1->regmap, S5KGW1_REG_ANALOGUE_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s5kgw1->regmap, S5KGW1_REG_VTS,
			  s5kgw1->mode->height + ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(s5kgw1->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5kgw1_ctrl_ops = {
	.s_ctrl = s5kgw1_s_ctrl,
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
	msleep(5);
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

static void s5kgw1_fill_format(struct v4l2_mbus_framefmt *fmt,
			       const struct s5kgw1_mode *mode)
{
	fmt->code = S5KGW1_MBUS_CODE;
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5kgw1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5kgw1_fill_format(v4l2_subdev_state_get_format(state, 0),
			   &s5kgw1_modes[0]);
	*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect){
		.width = s5kgw1_modes[0].width,
		.height = s5kgw1_modes[0].height,
	};
	return 0;
}

static int s5kgw1_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5kgw1 *s5kgw1 = to_s5kgw1(sd);
	const struct s5kgw1_mode *mode;

	mode = v4l2_find_nearest_size(s5kgw1_modes, ARRAY_SIZE(s5kgw1_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	s5kgw1_fill_format(&fmt->format, mode);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = (struct v4l2_rect){
		.width = mode->width,
		.height = mode->height,
	};

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && s5kgw1->mode != mode) {
		u32 hblank = mode->hts - mode->width;

		s5kgw1->mode = mode;
		__v4l2_ctrl_s_ctrl_int64(s5kgw1->pixel_rate, mode->pixel_rate);
		__v4l2_ctrl_s_ctrl(s5kgw1->link_freq, mode->link_freq_index);
		__v4l2_ctrl_modify_range(s5kgw1->hblank, hblank, hblank, 1, hblank);
		__v4l2_ctrl_modify_range(s5kgw1->vblank, mode->vts_def - mode->height,
					 S5KGW1_VTS_MAX - mode->height, 1,
					 mode->vts_def - mode->height);
		__v4l2_ctrl_s_ctrl(s5kgw1->vblank, mode->vts_def - mode->height);
		__v4l2_ctrl_modify_range(s5kgw1->exposure, S5KGW1_EXPOSURE_MIN,
					 mode->vts_def - S5KGW1_EXPOSURE_MARGIN, 1,
					 min_t(s32, s5kgw1->exposure->val,
					       mode->vts_def - S5KGW1_EXPOSURE_MARGIN));
	}
	return 0;
}

static int s5kgw1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = S5KGW1_MBUS_CODE;
	return 0;
}

static int s5kgw1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(s5kgw1_modes) ||
	    fse->code != S5KGW1_MBUS_CODE)
		return -EINVAL;
	fse->min_width = fse->max_width = s5kgw1_modes[fse->index].width;
	fse->min_height = fse->max_height = s5kgw1_modes[fse->index].height;
	return 0;
}

static int s5kgw1_get_selection(struct v4l2_subdev *sd,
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
			.width = s5kgw1_modes[2].width,
			.height = s5kgw1_modes[2].height,
		};
		return 0;
	}
	return -EINVAL;
}

static int s5kgw1_apply_tables(struct s5kgw1 *s5kgw1)
{
	int ret = 0;

	ret = cci_multi_reg_write(s5kgw1->regmap, s5kgw1_init_regs, 2, &ret);
	if (ret)
		return ret;
	usleep_range(100, 200);
	ret = cci_multi_reg_write(s5kgw1->regmap, s5kgw1_init_regs + 2,
				  ARRAY_SIZE(s5kgw1_init_regs) - 2, &ret);
	if (ret)
		return ret;
	return cci_multi_reg_write(s5kgw1->regmap, s5kgw1->mode->regs,
				   s5kgw1->mode->num_regs, &ret);
}

static int s5kgw1_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5kgw1 *s5kgw1 = to_s5kgw1(sd);
	int ret = 0;

	if (!enable) {
		cci_write(s5kgw1->regmap, S5KGW1_REG_STREAM, 0, &ret);
		pm_runtime_put_autosuspend(s5kgw1->dev);
		return ret;
	}

	ret = pm_runtime_resume_and_get(s5kgw1->dev);
	if (ret < 0)
		return ret;

	ret = s5kgw1_apply_tables(s5kgw1);
	if (ret) {
		dev_err(s5kgw1->dev, "failed to apply mode tables (%d)\n", ret);
		goto err_put;
	}

	ret = __v4l2_ctrl_handler_setup(&s5kgw1->ctrls);
	if (ret)
		goto err_put;

	cci_write(s5kgw1->regmap, S5KGW1_REG_STREAM, S5KGW1_STREAM_ON, &ret);
	if (ret)
		goto err_put;
	return 0;

err_put:
	pm_runtime_put_autosuspend(s5kgw1->dev);
	return ret;
}

static int s5kgw1_init_controls(struct s5kgw1 *s5kgw1)
{
	struct v4l2_ctrl_handler *hdl = &s5kgw1->ctrls;
	struct v4l2_fwnode_device_properties props;
	s64 min_rate = s5kgw1_modes[0].pixel_rate;
	s64 max_rate = s5kgw1_modes[0].pixel_rate;
	unsigned int i;
	int ret;

	for (i = 1; i < ARRAY_SIZE(s5kgw1_modes); i++) {
		min_rate = min(min_rate, s5kgw1_modes[i].pixel_rate);
		max_rate = max(max_rate, s5kgw1_modes[i].pixel_rate);
	}

	v4l2_ctrl_handler_init(hdl, 8);

	s5kgw1->pixel_rate = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_PIXEL_RATE,
					       min_rate, max_rate, 1,
					       s5kgw1_modes[0].pixel_rate);
	if (s5kgw1->pixel_rate)
		s5kgw1->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5kgw1->link_freq = v4l2_ctrl_new_int_menu(hdl, NULL,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5kgw1_link_freq_menu) - 1,
						   0, s5kgw1_link_freq_menu);
	if (s5kgw1->link_freq)
		s5kgw1->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5kgw1->hblank = v4l2_ctrl_new_std(hdl, NULL, V4L2_CID_HBLANK,
					   s5kgw1_modes[0].hts - s5kgw1_modes[0].width,
					   s5kgw1_modes[0].hts - s5kgw1_modes[0].width, 1,
					   s5kgw1_modes[0].hts - s5kgw1_modes[0].width);
	if (s5kgw1->hblank)
		s5kgw1->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5kgw1->vblank = v4l2_ctrl_new_std(hdl, &s5kgw1_ctrl_ops, V4L2_CID_VBLANK,
					   s5kgw1_modes[0].vts_def - s5kgw1_modes[0].height,
					   S5KGW1_VTS_MAX - s5kgw1_modes[0].height, 1,
					   s5kgw1_modes[0].vts_def - s5kgw1_modes[0].height);
	s5kgw1->exposure = v4l2_ctrl_new_std(hdl, &s5kgw1_ctrl_ops, V4L2_CID_EXPOSURE,
					     S5KGW1_EXPOSURE_MIN,
					     s5kgw1_modes[0].vts_def - S5KGW1_EXPOSURE_MARGIN,
					     1, s5kgw1_modes[0].vts_def - S5KGW1_EXPOSURE_MARGIN);
	v4l2_ctrl_new_std(hdl, &s5kgw1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5KGW1_GAIN_MIN, S5KGW1_GAIN_MAX, 1, S5KGW1_GAIN_DEF);

	if (hdl->error) {
		ret = hdl->error;
		goto err;
	}

	ret = v4l2_fwnode_device_parse(s5kgw1->dev, &props);
	if (ret)
		goto err;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5kgw1_ctrl_ops, &props);
	if (ret)
		goto err;

	s5kgw1->sd.ctrl_handler = hdl;
	return 0;

err:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static const struct v4l2_subdev_video_ops s5kgw1_video_ops = {
	.s_stream = s5kgw1_s_stream,
};

static const struct v4l2_subdev_pad_ops s5kgw1_pad_ops = {
	.enum_mbus_code = s5kgw1_enum_mbus_code,
	.enum_frame_size = s5kgw1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kgw1_set_fmt,
	.get_selection = s5kgw1_get_selection,
};

static const struct v4l2_subdev_ops s5kgw1_subdev_ops = {
	.video = &s5kgw1_video_ops,
	.pad = &s5kgw1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kgw1_internal_ops = {
	.init_state = s5kgw1_init_state,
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
	s5kgw1->mode = &s5kgw1_modes[0];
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
	s5kgw1->sd.internal_ops = &s5kgw1_internal_ops;

	ret = s5kgw1_init_controls(s5kgw1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init controls\n");
	s5kgw1->sd.state_lock = s5kgw1->ctrls.lock;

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
	v4l2_ctrl_handler_free(&s5kgw1->ctrls);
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

MODULE_DESCRIPTION("Samsung S5KGW1 camera driver (A71 main)");
MODULE_LICENSE("GPL");
