// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K3K1 image sensor driver (probe stub)
 *
 * This is the bring-up stub for Samsung S5K3K1 on the Moto Edge 2025 (oulu,
 * MT6878): it powers the sensor, reads its chip ID, exposes one readout
 * format and its exposure/gain controls, and registers the V4L2 subdev so
 * the SENINF/CAMSV media graph can be linked. Register initialisation
 * tables are not implemented yet: streaming returns -EOPNOTSUPP until the
 * register-list loader (the version 2 "OSCS" data file pattern used by
 * s5kgn1.c, generated from the user's own firmware) is added.
 *
 * Facts from Motorola's GPL driver
 * (mot_oulu_s5k3k1_mipi_raw/mot_s5k3k1mipiraw_Sensor.c, GPL-2.0, MediaTek copyright):
 *   chip ID raw register value 0x0000 = 0x30b1 (MediaTek ID
 *   0x30b3 after the vendor's +2 adjustment), I2C address 0x10,
 *   24 MHz MCLK, 4-lane MIPI D-PHY, 3648x2736 30 fps,
 *   exposure at 0x0202, analogue gain at 0x0204, frame length 0x0340.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#define s5k3k1_REG_CHIP_ID		CCI_REG16(0x0000)
#define s5k3k1_CHIP_ID		0x30b1
#define s5k3k1_REG_MODE_SELECT	CCI_REG8(0x0100)
#define s5k3k1_MODE_STREAMING	0x01
#define s5k3k1_REG_EXPOSURE	CCI_REG16(0x0202)
#define s5k3k1_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define s5k3k1_REG_FRAME_LENGTH	CCI_REG16(0x0340)
#define s5k3k1_REG_TEST_PATTERN	CCI_REG16(0x0600)

#define s5k3k1_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define s5k3k1_LINK_FREQ		(995ULL * HZ_PER_MHZ)
#define s5k3k1_WIDTH		3648
#define s5k3k1_HEIGHT		2736
#define s5k3k1_HTS			5760
#define s5k3k1_VTS			4602
#define s5k3k1_EXPOSURE_MARGIN	20
#define s5k3k1_AGAIN_MIN		0x0020
#define s5k3k1_AGAIN_MAX		0x0200

#define s5k3k1_FLL_MAX		0xffff

static const char * const s5k3k1_supplies[] = {
	"avdd", "dvdd", "dovdd",
};

struct s5k3k1 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrls;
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

static int s5k3k1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3k1 *s = to_s5k3k1(sd);
	int i, ret;

	gpiod_set_value_cansleep(s->reset, 1);
	for (i = 0; i < ARRAY_SIZE(s5k3k1_supplies); i++) {
		ret = regulator_enable(s->supplies[i]);
		if (ret)
			goto err_supplies;
	}
	ret = clk_prepare_enable(s->mclk);
	if (ret)
		goto err_supplies;
	fsleep(1000);
	gpiod_set_value_cansleep(s->reset, 0);
	fsleep(5000);
	return 0;

err_supplies:
	while (--i >= 0)
		regulator_disable(s->supplies[i]);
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

	if (pm_runtime_get_if_in_use(s->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s->regmap, s5k3k1_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s->regmap, s5k3k1_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
	}
	pm_runtime_put(s->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k3k1_ctrl_ops = {
	.s_ctrl = s5k3k1_set_ctrl,
};

static int s5k3k1_enable_streams(struct v4l2_subdev *sd,
				    struct v4l2_subdev_state *state, u32 pad,
				    u64 streams_mask)
{
	struct s5k3k1 *s = to_s5k3k1(sd);

	/*
	 * Stub: no initialisation table yet. Writing only the streaming bit
	 * would produce frames in the power-on default state, which is not
	 * a supported mode. Load the register list from a user-generated
	 * data file first (see camera.md test plan).
	 */
	dev_warn_once(s->dev, "%s: streaming not implemented yet (probe stub)\n",
		      "s5k3k1");
	return -EOPNOTSUPP;
}

static int s5k3k1_disable_streams(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state, u32 pad,
				     u64 streams_mask)
{
	return 0;
}

static void s5k3k1_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = s5k3k1_WIDTH;
	fmt->height = s5k3k1_HEIGHT;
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
	fse->min_width = fse->max_width = s5k3k1_WIDTH;
	fse->min_height = fse->max_height = s5k3k1_HEIGHT;
	return 0;
}

static int s5k3k1_set_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	if (fmt->pad)
		return -EINVAL;
	s5k3k1_fill_fmt(&fmt->format);
	return 0;
}

static int s5k3k1_init_state(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state)
{
	s5k3k1_fill_fmt(v4l2_subdev_state_get_format(state, 0));
	return 0;
}

static const struct v4l2_subdev_pad_ops s5k3k1_pad_ops = {
	.enum_mbus_code = s5k3k1_enum_mbus_code,
	.enum_frame_size = s5k3k1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3k1_set_fmt,
	.enable_streams = s5k3k1_enable_streams,
	.disable_streams = s5k3k1_disable_streams,
};

static const struct v4l2_subdev_ops s5k3k1_subdev_ops = {
	.pad = &s5k3k1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3k1_internal_ops = {
	.init_state = s5k3k1_init_state,
};

static int s5k3k1_init_controls(struct s5k3k1 *s)
{
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	int ret;

	v4l2_ctrl_handler_init(hdl, 4);
	s->exposure = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
					V4L2_CID_EXPOSURE, 1,
					s5k3k1_VTS - s5k3k1_EXPOSURE_MARGIN,
					1, s5k3k1_VTS / 2);
	s->again = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
				     V4L2_CID_ANALOGUE_GAIN,
				     s5k3k1_AGAIN_MIN, s5k3k1_AGAIN_MAX,
				     1, s5k3k1_AGAIN_MIN);
	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}
	s->sd.ctrl_handler = hdl;
	return 0;
}

static int s5k3k1_identify(struct s5k3k1 *s)
{
	u64 id;
	int ret;

	ret = cci_read(s->regmap, s5k3k1_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(s->dev, ret, "chip ID read failed\n");
	if (id != s5k3k1_CHIP_ID)
		return dev_err_probe(s->dev, -ENODEV,
				     "chip ID 0x%04llx, expected 0x%04x\n",
				     id, s5k3k1_CHIP_ID);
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
	ret = clk_set_rate(s->mclk, s5k3k1_MCLK_FREQ);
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
	struct v4l2_subdev *sd = i2c_get_subdevdata(client);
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

MODULE_DESCRIPTION("Samsung S5K3K1 image sensor driver (probe stub)");
MODULE_LICENSE("GPL");
