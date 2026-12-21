// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K3K1 image sensor driver
 *
 * The S5K3K1 is the telephoto camera of the Motorola Edge 2025 (oulu,
 * MT6878): 3648x2736 RAW10, 4-lane MIPI D-PHY, 24 MHz MCLK, 16-bit
 * register address/data I2C protocol. The initialisation (including the
 * firmware-like 0x6f12 burst) and 30 fps mode tables come from Motorola's
 * GPL-2.0 mtkcam sensor source (mot_oulu_s5k3k1_mipi_raw), together with
 * the chip ID, register addresses and gain/exposure formulas.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/swab.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#include "s5k3k1-regs.h"

#define S5K3K1_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K3K1_CHIP_ID_RAW		0x30b1
#define S5K3K1_REG_MODE_SELECT		CCI_REG8(0x0100)
#define S5K3K1_MODE_STREAMING		0x01
#define S5K3K1_MODE_STANDBY		0x00
#define S5K3K1_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K3K1_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K3K1_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define S5K3K1_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define S5K3K1_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define S5K3K1_LINK_FREQ		(995ULL * HZ_PER_MHZ)
#define S5K3K1_WIDTH			3648
#define S5K3K1_HEIGHT			2736
#define S5K3K1_HTS			5760
#define S5K3K1_VTS			4602
#define S5K3K1_PCLK			796000000
#define S5K3K1_EXPOSURE_MIN		9
#define S5K3K1_EXPOSURE_MARGIN		20
#define S5K3K1_EXPOSURE_DEFAULT		0x03d0
#define S5K3K1_AGAIN_MIN		0x0020
#define S5K3K1_AGAIN_MAX		0x0200	/* 16x * 32 */
#define S5K3K1_AGAIN_DEFAULT		0x0080	/* 4x * 32 */
#define S5K3K1_VTS_MAX			0xffff
#define S5K3K1_BURST_REG		0x6f12

static const char * const s5k3k1_supplies[] = {
	"dovdd", "avdd", "dvdd",
};

static const u32 s5k3k1_supply_voltages_uv[] = {
	1800000, 2800000, 1050000,
};

struct s5k3k1 {
	struct device *dev;
	struct i2c_client *client;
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
	struct regulator *supplies[ARRAY_SIZE(s5k3k1_supplies)];
};

static inline struct s5k3k1 *to_s5k3k1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k3k1, sd);
}

static int s5k3k1_write_table(struct s5k3k1 *s, const u16 (*table)[2],
			      unsigned int num)
{
	int ret = 0;
	unsigned int i;

	for (i = 0; i < num && !ret; i++)
		cci_write(s->regmap, CCI_REG16(table[i][0]), table[i][1], &ret);

	return ret;
}

/* The vendor writes the 0x6f12 init payload as up to 126 16-bit values per
 * I2C message, each message starting with the 2-byte register address.
 */
static int s5k3k1_write_burst(struct s5k3k1 *s, u16 reg,
			      const u16 *vals, unsigned int count)
{
	const unsigned int max_vals = 126;
	unsigned int sent = 0;
	u8 *buf;
	int ret = 0;

	buf = kmalloc(2 + max_vals * 2, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	while (sent < count && !ret) {
		unsigned int n = min(count - sent, max_vals);
		struct i2c_msg msg = {
			.addr = s->client->addr,
			.flags = s->client->flags,
			.buf = buf,
			.len = 2 + n * 2,
		};
		unsigned int i;

		buf[0] = reg >> 8;
		buf[1] = reg & 0xff;
		for (i = 0; i < n; i++) {
			buf[2 + i * 2] = vals[sent + i] >> 8;
			buf[3 + i * 2] = vals[sent + i] & 0xff;
		}
		ret = i2c_transfer(s->client->adapter, &msg, 1);
		if (ret < 0) {
			dev_err(s->dev, "0x%04x burst write failed: %d\n",
				reg, ret);
			break;
		}
		if (ret != 1) {
			ret = -EIO;
			break;
		}
		ret = 0;
		sent += n;
	}

	kfree(buf);
	return ret;
}

static int s5k3k1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3k1 *s = to_s5k3k1(sd);
	int ret;

	gpiod_set_value_cansleep(s->reset, 1);
	usleep_range(1000, 1500);

	ret = clk_prepare_enable(s->mclk);
	if (ret)
		goto err_reset;

	ret = regulator_set_voltage(s->supplies[0],
				    s5k3k1_supply_voltages_uv[0],
				    s5k3k1_supply_voltages_uv[0]);
	if (ret)
		goto err_clk;
	ret = regulator_enable(s->supplies[0]);	/* DOVDD 1.8 V */
	if (ret)
		goto err_clk;
	usleep_range(1000, 1500);

	ret = regulator_set_voltage(s->supplies[1],
				    s5k3k1_supply_voltages_uv[1],
				    s5k3k1_supply_voltages_uv[1]);
	if (ret)
		goto err_dovdd;
	ret = regulator_enable(s->supplies[1]);	/* AVDD 2.8 V */
	if (ret)
		goto err_dovdd;
	usleep_range(3000, 3500);

	ret = regulator_set_voltage(s->supplies[2],
				    s5k3k1_supply_voltages_uv[2],
				    s5k3k1_supply_voltages_uv[2]);
	if (ret)
		goto err_avdd;
	ret = regulator_enable(s->supplies[2]);	/* DVDD 1.05 V */
	if (ret)
		goto err_avdd;
	usleep_range(8000, 9000);

	gpiod_set_value_cansleep(s->reset, 0);
	usleep_range(5000, 5500);
	return 0;

err_avdd:
	regulator_disable(s->supplies[1]);
err_dovdd:
	regulator_disable(s->supplies[0]);
err_clk:
	clk_disable_unprepare(s->mclk);
err_reset:
	gpiod_set_value_cansleep(s->reset, 1);
	return ret;
}

static int s5k3k1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3k1 *s = to_s5k3k1(sd);
	int i;

	gpiod_set_value_cansleep(s->reset, 1);
	clk_disable_unprepare(s->mclk);
	for (i = ARRAY_SIZE(s5k3k1_supplies) - 1; i >= 0; i--)
		regulator_disable(s->supplies[i]);

	return 0;
}

static int s5k3k1_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3k1 *s = container_of(ctrl->handler, struct s5k3k1, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int max = S5K3K1_HEIGHT + ctrl->val -
			  S5K3K1_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(s->exposure,
					 s->exposure->minimum, max,
					 s->exposure->step,
					 min(s->exposure->val, max));
	}

	if (pm_runtime_get_if_in_use(s->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s->regmap, S5K3K1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s->regmap, S5K3K1_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s->regmap, S5K3K1_REG_FRAME_LENGTH,
			  S5K3K1_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(s->regmap, S5K3K1_REG_TEST_PATTERN,
			  ctrl->val ? 1 : 0, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3k1_ctrl_ops = {
	.s_ctrl = s5k3k1_set_ctrl,
};

static const char * const s5k3k1_test_pattern_menu[] = {
	"Disabled", "Solid Black",
};

static int s5k3k1_init_controls(struct s5k3k1 *s)
{
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	struct v4l2_fwnode_device_properties props;
	u32 hblank = S5K3K1_HTS - S5K3K1_WIDTH;
	u32 vblank = S5K3K1_VTS - S5K3K1_HEIGHT;
	u32 exp_max = S5K3K1_VTS - S5K3K1_EXPOSURE_MARGIN;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	/*
	 * v4l2_ctrl_new_int_menu() keeps the qmenu_int pointer for the life of
	 * the control (v4l2_querymenu reads it later), so it must not point at
	 * a stack local; keep the value in the device struct.
	 */
	s->link_freq_val = S5K3K1_LINK_FREQ;
	s->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k3k1_ctrl_ops,
					      V4L2_CID_LINK_FREQ, 0, 0,
					      &s->link_freq_val);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->pixel_rate = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
					  V4L2_CID_PIXEL_RATE, 1, S64_MAX, 1,
					  S5K3K1_PCLK);
	if (s->pixel_rate)
		s->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->hblank = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops, V4L2_CID_HBLANK,
				      hblank, hblank, 1, hblank);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->vblank = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops, V4L2_CID_VBLANK,
				      vblank, S5K3K1_VTS_MAX - S5K3K1_HEIGHT, 1,
				      vblank);
	s->exposure = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
					V4L2_CID_EXPOSURE, S5K3K1_EXPOSURE_MIN,
					exp_max, 1, S5K3K1_EXPOSURE_DEFAULT);
	s->again = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
				     V4L2_CID_ANALOGUE_GAIN,
				     S5K3K1_AGAIN_MIN, S5K3K1_AGAIN_MAX, 1,
				     S5K3K1_AGAIN_DEFAULT);
	v4l2_ctrl_new_std_menu_items(hdl, &s5k3k1_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3k1_test_pattern_menu) - 1,
				     0, 0, s5k3k1_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(s->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(hdl, &s5k3k1_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	s->sd.ctrl_handler = hdl;
	return 0;
}

static int s5k3k1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3k1 *s = to_s5k3k1(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s->dev);
	if (ret)
		return ret;

	usleep_range(20000, 21000);
	ret = s5k3k1_write_table(s, s5k3k1_init_regs1,
				 ARRAY_SIZE(s5k3k1_init_regs1));
	if (ret)
		goto err_power;
	usleep_range(5000, 6000);
	ret = s5k3k1_write_table(s, s5k3k1_init_regs2,
				 ARRAY_SIZE(s5k3k1_init_regs2));
	if (!ret)
		ret = s5k3k1_write_burst(s, S5K3K1_BURST_REG,
					 s5k3k1_init_burst3_vals,
					 ARRAY_SIZE(s5k3k1_init_burst3_vals));
	if (!ret)
		ret = s5k3k1_write_table(s, s5k3k1_init_regs4,
					 ARRAY_SIZE(s5k3k1_init_regs4));
	if (!ret)
		ret = s5k3k1_write_table(s, s5k3k1_mode_regs,
					 ARRAY_SIZE(s5k3k1_mode_regs));
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (!ret)
		cci_write(s->regmap, S5K3K1_REG_MODE_SELECT,
			  S5K3K1_MODE_STREAMING, &ret);
	if (!ret)
		return 0;

err_power:
	dev_err(s->dev, "stream on failed: %d\n", ret);
	pm_runtime_put(s->dev);
	return ret;
}

static int s5k3k1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3k1 *s = to_s5k3k1(sd);

	cci_write(s->regmap, S5K3K1_REG_MODE_SELECT, S5K3K1_MODE_STANDBY, NULL);
	pm_runtime_put(s->dev);
	return 0;
}

static void s5k3k1_fill_fmt(struct v4l2_subdev *sd,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = S5K3K1_WIDTH;
	fmt->height = S5K3K1_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SGBRG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int s5k3k1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_SGBRG10_1X10;
	return 0;
}

static int s5k3k1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->pad || fse->index || fse->code != MEDIA_BUS_FMT_SGBRG10_1X10)
		return -EINVAL;
	fse->min_width = S5K3K1_WIDTH;
	fse->max_width = S5K3K1_WIDTH;
	fse->min_height = S5K3K1_HEIGHT;
	fse->max_height = S5K3K1_HEIGHT;
	return 0;
}

static int s5k3k1_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	if (fmt->pad)
		return -EINVAL;
	s5k3k1_fill_fmt(sd, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	return 0;
}

static int s5k3k1_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	if (sel->pad)
		return -EINVAL;
	if (sel->target != V4L2_SEL_TGT_CROP &&
	    sel->target != V4L2_SEL_TGT_CROP_BOUNDS &&
	    sel->target != V4L2_SEL_TGT_NATIVE_SIZE &&
	    sel->target != V4L2_SEL_TGT_CROP_DEFAULT)
		return -EINVAL;
	sel->r = (struct v4l2_rect){ 0, 0, S5K3K1_WIDTH, S5K3K1_HEIGHT };
	return 0;
}

static int s5k3k1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5k3k1_fill_fmt(sd, v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_video_ops s5k3k1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3k1_pad_ops = {
	.enum_mbus_code = s5k3k1_enum_mbus_code,
	.enum_frame_size = s5k3k1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3k1_set_fmt,
	.get_selection = s5k3k1_get_selection,
	.enable_streams = s5k3k1_enable_streams,
	.disable_streams = s5k3k1_disable_streams,
};

static const struct v4l2_subdev_ops s5k3k1_subdev_ops = {
	.video = &s5k3k1_video_ops,
	.pad = &s5k3k1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3k1_internal_ops = {
	.init_state = s5k3k1_init_state,
};

static int s5k3k1_identify(struct s5k3k1 *s)
{
	u64 id;
	int ret;

	ret = cci_read(s->regmap, S5K3K1_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(s->dev, ret, "chip ID read failed\n");
	if ((id & 0xffff) != S5K3K1_CHIP_ID_RAW &&
	    (id & 0xffff) != (S5K3K1_CHIP_ID_RAW + 2) &&
	    (id & 0xffff) != swab16(S5K3K1_CHIP_ID_RAW))
		return dev_err_probe(s->dev, -ENODEV,
				     "chip ID 0x%04llx, expected 0x%04x\n",
				     id, S5K3K1_CHIP_ID_RAW);
	dev_info(s->dev, "Samsung S5K3K1 chip ID 0x%04llx\n", id);
	return 0;
}

static int s5k3k1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3k1 *s;
	unsigned int i;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	s->client = client;

	v4l2_i2c_subdev_init(&s->sd, client, &s5k3k1_subdev_ops);
	v4l2_i2c_subdev_set_name(&s->sd, client, "s5k3k1", NULL);
	s->sd.internal_ops = &s5k3k1_internal_ops;

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return PTR_ERR(s->regmap);

	for (i = 0; i < ARRAY_SIZE(s5k3k1_supplies); i++) {
		s->supplies[i] = devm_regulator_get(dev, s5k3k1_supplies[i]);
		if (IS_ERR(s->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(s->supplies[i]),
					     "%s supply\n", s5k3k1_supplies[i]);
	}

	s->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->mclk))
		return dev_err_probe(dev, PTR_ERR(s->mclk), "mclk\n");
	ret = clk_set_rate(s->mclk, S5K3K1_MCLK_FREQ);
	if (ret)
		return dev_err_probe(dev, ret, "mclk rate\n");

	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "reset GPIO\n");

	ret = s5k3k1_power_on(dev);
	if (ret)
		return ret;
	ret = s5k3k1_identify(s);
	if (ret)
		goto err_power;

	ret = s5k3k1_init_controls(s);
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
	s5k3k1_power_off(dev);
	return ret;
}

static void s5k3k1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3k1 *s = to_s5k3k1(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	pm_runtime_disable(s->dev);
	if (!pm_runtime_status_suspended(s->dev))
		s5k3k1_power_off(s->dev);
	pm_runtime_set_suspended(s->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k3k1_pm_ops, s5k3k1_power_off,
				 s5k3k1_power_on, NULL);

static const struct of_device_id s5k3k1_of_match[] = {
	{ .compatible = "samsung,s5k3k1" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3k1_of_match);

static struct i2c_driver s5k3k1_driver = {
	.probe = s5k3k1_probe,
	.remove = s5k3k1_remove,
	.driver = {
		.name = "s5k3k1",
		.of_match_table = s5k3k1_of_match,
		.pm = pm_ptr(&s5k3k1_pm_ops),
	},
};
module_i2c_driver(s5k3k1_driver);

MODULE_DESCRIPTION("Samsung S5K3K1 image sensor driver");
MODULE_LICENSE("GPL");
