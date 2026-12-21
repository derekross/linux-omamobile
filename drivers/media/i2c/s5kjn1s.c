// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5KJNS image sensor driver
 *
 * Supports the Samsung S5KJNS front camera (4080x3060) and the S5KJNS-UW
 * ultra-wide camera (3840x2880) of the Motorola Edge 2025 (oulu, MT6878).
 * Both use a 16-bit register address/data I2C protocol, a 4-lane MIPI
 * D-PHY link and 24 MHz MCLK. The initialisation and 30 fps mode register
 * tables come from Motorola's GPL-2.0 mtkcam sensor sources; the control
 * register layout and gain/exposure formulas come from the same files.
 *
 * Facts from Motorola's GPL driver (mot_oulu_s5kjnsmipiraw_Sensor.c and
 * mot_oulu_s5kjnsuwmipiraw_Sensor.c, GPL-2.0, MediaTek copyright):
 *   chip ID at 0x0000 reads 0x38ee, power sequence reset/MCLK/DO VDD/DVDD/AVDD,
 *   streaming at 0x0100, exposure at 0x0202, analogue gain at 0x0204,
 *   frame length 0x0340, test pattern 0x0600.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/swab.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#include "s5kjns-regs.h"

#define S5KJNS_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5KJNS_CHIP_ID_RAW		0x38ee
#define S5KJNS_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5KJNS_MODE_STREAMING		0x01
#define S5KJNS_MODE_STANDBY		0x00
#define S5KJNS_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5KJNS_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5KJNS_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5KJNS_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5KJNS_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define S5KJNS_EXPOSURE_MIN		4
#define S5KJNS_EXPOSURE_MARGIN		10
#define S5KJNS_EXPOSURE_DEFAULT		0x03d0
#define S5KJNS_AGAIN_MIN		0x0020
#define S5KJNS_AGAIN_MAX		0x0800	/* 64x * 32 */
#define S5KJNS_AGAIN_DEFAULT		0x0080	/* 4x * 32 */
#define S5KJNS_VTS_MAX			0xffff

struct s5kjns_variant {
	const char *name;
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 pclk;
	u64 link_freq;
	const u16 (*init_regs)[2];
	unsigned int num_init_regs;
	const u16 (*mode_regs)[2];
	unsigned int num_mode_regs;
};

static const struct s5kjns_variant s5kjns_front = {
	.name = "s5kjns",
	.width = 4080,
	.height = 3060,
	.hts = 4224,
	.vts = 4416,
	.pclk = 560000000,
	.link_freq = 700000000,
	.init_regs = s5kjns_front_init_regs,
	.num_init_regs = ARRAY_SIZE(s5kjns_front_init_regs),
	.mode_regs = s5kjns_front_mode_regs,
	.num_mode_regs = ARRAY_SIZE(s5kjns_front_mode_regs),
};

static const struct s5kjns_variant s5kjns_uw = {
	.name = "s5kjns-uw",
	.width = 3840,
	.height = 2880,
	.hts = 4416,
	.vts = 4224,
	.pclk = 560000000,
	.link_freq = 700000000,
	.init_regs = s5kjns_uw_init_regs,
	.num_init_regs = ARRAY_SIZE(s5kjns_uw_init_regs),
	.mode_regs = s5kjns_uw_mode_regs,
	.num_mode_regs = ARRAY_SIZE(s5kjns_uw_mode_regs),
};

static const char * const s5kjns_supplies[] = {
	"dovdd", "dvdd", "avdd",
};

static const u32 s5kjns_supply_voltages_uv[] = {
	1800000, 1050000, 2800000,
};

struct s5kjns {
	struct device *dev;
	const struct s5kjns_variant *var;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	s64 link_freq_val;	/* stable storage for V4L2_CID_LINK_FREQ qmenu_int */
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *again;
	struct clk *mclk;
	struct gpio_desc *reset;
	struct regulator *supplies[ARRAY_SIZE(s5kjns_supplies)];
};

static inline struct s5kjns *to_s5kjns(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kjns, sd);
}

static int s5kjns_write_table(struct s5kjns *s, const u16 (*table)[2],
			      unsigned int num)
{
	int ret = 0;
	unsigned int i;

	for (i = 0; i < num && !ret; i++)
		cci_write(s->regmap, CCI_REG16(table[i][0]), table[i][1], &ret);

	return ret;
}

static int s5kjns_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kjns *s = to_s5kjns(sd);
	int ret;

	gpiod_set_value_cansleep(s->reset, 1);	/* assert reset (active low pin) */

	ret = clk_prepare_enable(s->mclk);
	if (ret)
		goto err_reset;

	ret = regulator_set_voltage(s->supplies[0],
				    s5kjns_supply_voltages_uv[0],
				    s5kjns_supply_voltages_uv[0]);
	if (ret)
		goto err_clk;
	ret = regulator_enable(s->supplies[0]);	/* DOVDD 1.8 V */
	if (ret)
		goto err_clk;
	usleep_range(1000, 1500);

	ret = regulator_set_voltage(s->supplies[1],
				    s5kjns_supply_voltages_uv[1],
				    s5kjns_supply_voltages_uv[1]);
	if (ret)
		goto err_dovdd;
	ret = regulator_enable(s->supplies[1]);	/* DVDD 1.05 V */
	if (ret)
		goto err_dovdd;
	usleep_range(8000, 9000);

	ret = regulator_set_voltage(s->supplies[2],
				    s5kjns_supply_voltages_uv[2],
				    s5kjns_supply_voltages_uv[2]);
	if (ret)
		goto err_dvdd;
	ret = regulator_enable(s->supplies[2]);	/* AVDD 2.8 V */
	if (ret)
		goto err_dvdd;
	usleep_range(6000, 7000);

	gpiod_set_value_cansleep(s->reset, 0);	/* release reset */
	usleep_range(17000, 18000);
	return 0;

err_dvdd:
	regulator_disable(s->supplies[1]);
err_dovdd:
	regulator_disable(s->supplies[0]);
err_clk:
	clk_disable_unprepare(s->mclk);
err_reset:
	gpiod_set_value_cansleep(s->reset, 1);
	return ret;
}

static int s5kjns_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kjns *s = to_s5kjns(sd);
	int i;

	gpiod_set_value_cansleep(s->reset, 1);
	clk_disable_unprepare(s->mclk);
	for (i = ARRAY_SIZE(s5kjns_supplies) - 1; i >= 0; i--)
		regulator_disable(s->supplies[i]);

	return 0;
}

static int s5kjns_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kjns *s = container_of(ctrl->handler, struct s5kjns, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int max = s->var->height + ctrl->val -
			  S5KJNS_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(s->exposure,
					 s->exposure->minimum, max,
					 s->exposure->step,
					 min(s->exposure->val, max));
	}

	if (pm_runtime_get_if_in_use(s->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s->regmap, S5KJNS_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s->regmap, S5KJNS_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s->regmap, S5KJNS_REG_FRAME_LENGTH,
			  s->var->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(s->regmap, S5KJNS_REG_TEST_PATTERN,
			  ctrl->val ? 1 : 0, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5kjns_ctrl_ops = {
	.s_ctrl = s5kjns_set_ctrl,
};

static const char * const s5kjns_test_pattern_menu[] = {
	"Disabled", "Solid Black",
};

static int s5kjns_init_controls(struct s5kjns *s)
{
	const struct s5kjns_variant *v = s->var;
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 hblank = v->hts - v->width;
	u32 vblank = v->vts - v->height;
	u32 exp_max = v->vts - S5KJNS_EXPOSURE_MARGIN;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	/*
	 * v4l2_ctrl_new_int_menu() keeps the qmenu_int pointer for the life of
	 * the control (v4l2_querymenu reads it later), so it must not point at
	 * a stack local; keep the value in the device struct.
	 */
	s->link_freq_val = v->link_freq;
	s->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5kjns_ctrl_ops,
					      V4L2_CID_LINK_FREQ, 0, 0,
					      &s->link_freq_val);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->pixel_rate = v4l2_ctrl_new_std(hdl, &s5kjns_ctrl_ops,
					  V4L2_CID_PIXEL_RATE, 1, S64_MAX, 1,
					  v->pclk);
	if (s->pixel_rate)
		s->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->hblank = v4l2_ctrl_new_std(hdl, &s5kjns_ctrl_ops, V4L2_CID_HBLANK,
				      hblank, hblank, 1, hblank);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->vblank = v4l2_ctrl_new_std(hdl, &s5kjns_ctrl_ops, V4L2_CID_VBLANK,
				      vblank, S5KJNS_VTS_MAX - v->height, 1,
				      vblank);
	s->exposure = v4l2_ctrl_new_std(hdl, &s5kjns_ctrl_ops,
					V4L2_CID_EXPOSURE, S5KJNS_EXPOSURE_MIN,
					exp_max, 1, S5KJNS_EXPOSURE_DEFAULT);
	s->again = v4l2_ctrl_new_std(hdl, &s5kjns_ctrl_ops,
				     V4L2_CID_ANALOGUE_GAIN,
				     S5KJNS_AGAIN_MIN, S5KJNS_AGAIN_MAX, 1,
				     S5KJNS_AGAIN_DEFAULT);
	v4l2_ctrl_new_std_menu_items(hdl, &s5kjns_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5kjns_test_pattern_menu) - 1,
				     0, 0, s5kjns_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(s->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(hdl, &s5kjns_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	s->sd.ctrl_handler = hdl;
	return 0;
}

static int s5kjns_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5kjns *s = to_s5kjns(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s->dev);
	if (ret)
		return ret;

	cci_write(s->regmap, CCI_REG16(0x6028), 0x4000, &ret);
	cci_write(s->regmap, CCI_REG16(0x0000), 0x0001, &ret);
	cci_write(s->regmap, CCI_REG16(0x0000), S5KJNS_CHIP_ID_RAW, &ret);
	cci_write(s->regmap, CCI_REG16(0x001e), 0x000b, &ret);
	cci_write(s->regmap, CCI_REG16(0x6028), 0x4000, &ret);
	cci_write(s->regmap, CCI_REG16(0x6010), 0x0001, &ret);
	if (ret)
		goto err_power;

	usleep_range(13000, 14000);
	cci_write(s->regmap, CCI_REG16(0x6226), 0x0001, &ret);
	if (ret)
		goto err_power;

	ret = s5kjns_write_table(s, s->var->init_regs, s->var->num_init_regs);
	if (!ret)
		ret = s5kjns_write_table(s, s->var->mode_regs,
					 s->var->num_mode_regs);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (!ret)
		cci_write(s->regmap, S5KJNS_REG_MODE_SELECT,
			  S5KJNS_MODE_STREAMING, &ret);
	if (!ret)
		return 0;

err_power:
	dev_err(s->dev, "stream on failed: %d\n", ret);
	pm_runtime_put(s->dev);
	return ret;
}

static int s5kjns_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5kjns *s = to_s5kjns(sd);

	cci_write(s->regmap, S5KJNS_REG_MODE_SELECT, S5KJNS_MODE_STANDBY, NULL);
	pm_runtime_put(s->dev);
	return 0;
}

static void s5kjns_fill_fmt(struct s5kjns *s, struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = s->var->width;
	fmt->height = s->var->height;
	fmt->code = MEDIA_BUS_FMT_SGBRG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int s5kjns_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SGBRG10_1X10;
	return 0;
}

static int s5kjns_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct s5kjns *s = to_s5kjns(sd);

	if (fse->pad || fse->index || fse->code != MEDIA_BUS_FMT_SGBRG10_1X10)
		return -EINVAL;
	fse->min_width = s->var->width;
	fse->max_width = s->var->width;
	fse->min_height = s->var->height;
	fse->max_height = s->var->height;
	return 0;
}

static int s5kjns_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct s5kjns *s = to_s5kjns(sd);

	if (fmt->pad)
		return -EINVAL;
	s5kjns_fill_fmt(s, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	return 0;
}

static int s5kjns_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct s5kjns *s = to_s5kjns(sd);

	if (sel->pad)
		return -EINVAL;
	if (sel->target != V4L2_SEL_TGT_CROP &&
	    sel->target != V4L2_SEL_TGT_CROP_BOUNDS &&
	    sel->target != V4L2_SEL_TGT_NATIVE_SIZE &&
	    sel->target != V4L2_SEL_TGT_CROP_DEFAULT)
		return -EINVAL;
	sel->r = (struct v4l2_rect){ 0, 0, s->var->width, s->var->height };
	return 0;
}

static int s5kjns_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct s5kjns *s = to_s5kjns(sd);

	s5kjns_fill_fmt(s, v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops s5kjns_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5kjns_pad_ops = {
	.enum_mbus_code = s5kjns_enum_mbus_code,
	.enum_frame_size = s5kjns_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kjns_set_fmt,
	.get_selection = s5kjns_get_selection,
	.enable_streams = s5kjns_enable_streams,
	.disable_streams = s5kjns_disable_streams,
};

static const struct v4l2_subdev_ops s5kjns_subdev_ops = {
	.video = &s5kjns_video_ops,
	.pad = &s5kjns_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kjns_internal_ops = {
	.init_state = s5kjns_init_state,
};

static int s5kjns_identify(struct s5kjns *s)
{
	u64 id;
	int ret;

	ret = cci_read(s->regmap, S5KJNS_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(s->dev, ret, "chip ID read failed\n");
	if ((id & 0xffff) != S5KJNS_CHIP_ID_RAW &&
	    (id & 0xffff) != swab16(S5KJNS_CHIP_ID_RAW))
		return dev_err_probe(s->dev, -ENODEV,
				     "chip ID 0x%04llx, expected 0x%04x\n",
				     id, S5KJNS_CHIP_ID_RAW);
	dev_info(s->dev, "%s chip ID 0x%04llx\n", s->var->name, id);
	return 0;
}

static int s5kjns_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kjns *s;
	unsigned int i;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->var = of_device_get_match_data(dev);
	if (!s->var)
		return -ENODEV;

	v4l2_i2c_subdev_init(&s->sd, client, &s5kjns_subdev_ops);
	v4l2_i2c_subdev_set_name(&s->sd, client, s->var->name, NULL);
	s->sd.internal_ops = &s5kjns_internal_ops;

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return PTR_ERR(s->regmap);

	for (i = 0; i < ARRAY_SIZE(s5kjns_supplies); i++) {
		s->supplies[i] = devm_regulator_get(dev, s5kjns_supplies[i]);
		if (IS_ERR(s->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(s->supplies[i]),
					     "%s supply\n", s5kjns_supplies[i]);
	}

	s->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->mclk))
		return dev_err_probe(dev, PTR_ERR(s->mclk), "mclk\n");
	ret = clk_set_rate(s->mclk, S5KJNS_MCLK_FREQ);
	if (ret)
		return dev_err_probe(dev, ret, "mclk rate\n");

	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "reset GPIO\n");

	ret = s5kjns_power_on(dev);
	if (ret)
		return ret;
	ret = s5kjns_identify(s);
	if (ret)
		goto err_power;

	ret = s5kjns_init_controls(s);
	if (ret)
		goto err_power;

	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrls;

	s->sd.state_lock = s->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_pm;
	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s->sd);
err_entity:
	media_entity_cleanup(&s->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
err_power:
	s5kjns_power_off(dev);
	return ret;
}

static void s5kjns_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kjns *s = to_s5kjns(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	pm_runtime_disable(s->dev);
	if (!pm_runtime_status_suspended(s->dev))
		s5kjns_power_off(s->dev);
	pm_runtime_set_suspended(s->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5kjns_pm_ops, s5kjns_power_off,
				 s5kjns_power_on, NULL);

static const struct of_device_id s5kjns_of_match[] = {
	{ .compatible = "samsung,s5kjn1s", .data = &s5kjns_front },
	{ .compatible = "samsung,s5kjns-uw", .data = &s5kjns_uw },
	{ }
};
MODULE_DEVICE_TABLE(of, s5kjns_of_match);

static struct i2c_driver s5kjns_driver = {
	.probe = s5kjns_probe,
	.remove = s5kjns_remove,
	.driver = {
		.name = "s5kjn1s",
		.of_match_table = s5kjns_of_match,
		.pm = pm_ptr(&s5kjns_pm_ops),
	},
};
module_i2c_driver(s5kjns_driver);

MODULE_DESCRIPTION("Samsung S5KJNS/S5KJNS-UW image sensor driver");
MODULE_LICENSE("GPL");
