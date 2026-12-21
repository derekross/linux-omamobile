// SPDX-License-Identifier: GPL-2.0
// Copyright (C) 2018 Intel Corporation

#include <linux/acpi.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

enum ak73xx_proto {
	/* AK7345/AK7375: 16-bit big-endian at reg_position, val << shift_pos */
	AK73XX_PROTO_SHIFTED16,
	AK73XX_PROTO_SPLIT10,	/* AK7377: reg 0x00 = val >> 2, reg 0x01 = (val & 3) << 6 */
	AK73XX_PROTO_DUAL8,	/* DW9800W/GT9764: reg 0x03 = val >> 8, reg 0x04 = val & 0xff */
};

/* One entry of a chip's init/release write sequence; reg 0xff is a delay (ms). */
struct ak73xx_reg {
	u8 reg;
	u8 val;
	u8 delay_ms;
};

struct ak73xx_chipdef {
	enum ak73xx_proto proto;
	u8 reg_position;
	u8 reg_cont;
	u8 shift_pos;
	u8 mode_active;
	u8 mode_standby;
	bool has_standby;	/* Some chips may not have standby mode */
	u16 focus_pos_max;
	u16 focus_pos_default;
	/*
	 * This sets the minimum granularity for the focus positions.
	 * A value of 1 gives maximum accuracy for a desired focus position
	 */
	u16 focus_steps;
	/*
	 * This acts as the minimum granularity of lens movement.
	 * Keep this value power of 2, so the control steps can be
	 * uniformly adjusted for gradual lens movement, with desired
	 * number of control steps.
	 */
	u16 ctrl_steps;
	u16 ctrl_delay_us;
	/*
	 * The vcm may take time (tDELAY) to power on and start taking
	 * I2C messages.
	 */
	u16 power_delay_us;
	/* Optional init/release write sequences (used instead of mode reg) */
	const struct ak73xx_reg *init_seq;
	unsigned int init_len;
	const struct ak73xx_reg *release_seq;
	unsigned int release_len;
	/* Position parked to on suspend, or 0xffff for none */
	u16 park_pos;
};

static const struct ak73xx_chipdef ak7345_cdef = {
	.proto		= AK73XX_PROTO_SHIFTED16,
	.reg_position	= 0x0,
	.reg_cont	= 0x2,
	.shift_pos	= 7,	/* 9 bits position values, need to << 7 */
	.mode_active	= 0x0,
	.has_standby	= false,
	.focus_pos_max	= 511,
	.focus_pos_default = 0,
	.focus_steps	= 1,
	.ctrl_steps	= 16,
	.ctrl_delay_us	= 1000,
	.power_delay_us	= 20000,
	.park_pos	= 0xffff,
};

static const struct ak73xx_chipdef ak7375_cdef = {
	.proto		= AK73XX_PROTO_SHIFTED16,
	.reg_position	= 0x0,
	.reg_cont	= 0x2,
	.shift_pos	= 4,	/* 12 bits position values, need to << 4 */
	.mode_active	= 0x0,
	.mode_standby	= 0x40,
	.has_standby	= true,
	.focus_pos_max	= 4095,
	.focus_pos_default = 0,
	.focus_steps	= 1,
	.ctrl_steps	= 64,
	.ctrl_delay_us	= 1000,
	.power_delay_us	= 10000,
	.park_pos	= 0xffff,
};

/*
 * AK7377 (oulu main camera VCM, sensor 0x0898). Motorola's GPL main_vcm
 * configuration (libcameracustom.lens.so table, 10-bit DAC): active
 * sequence writes reg 0x02 = 0x00, release writes reg 0x02 = 0x20; focus
 * position is split over reg 0x00 (val >> 2) and reg 0x01 ((val & 3) << 6).
 */
static const struct ak73xx_chipdef ak7377_cdef = {
	.proto		= AK73XX_PROTO_SPLIT10,
	.reg_position	= 0x00,
	.reg_cont	= 0x02,
	.mode_active	= 0x00,
	.mode_standby	= 0x20,
	.has_standby	= true,
	.focus_pos_max	= 1023,
	.focus_pos_default = 512,
	.focus_steps	= 1,
	.ctrl_steps	= 64,
	.ctrl_delay_us	= 10000,
	.power_delay_us	= 10000,
	.park_pos	= 0xffff,
};

/*
 * GT9764 (oulu front camera VCM, sensor 0x38f0): init reg 0x02=2,
 * 0x06=0x40, 0x07=0x69; position reg 0x03 (high) / 0x04 (low); parks at
 * origin 0x200 on release; no standby sequence.
 */
static const struct ak73xx_reg gt9764_init[] = {
	{ 0x02, 0x02, 0 },
	{ 0x06, 0x40, 0 },
	{ 0x07, 0x69, 0 },
};

static const struct ak73xx_chipdef gt9764_cdef = {
	.proto		= AK73XX_PROTO_DUAL8,
	.reg_position	= 0x03,
	.reg_cont	= 0x02,
	.mode_active	= 0x02,
	.focus_pos_max	= 1023,
	.focus_pos_default = 512,
	.focus_steps	= 1,
	.ctrl_steps	= 64,
	.ctrl_delay_us	= 6000,
	.power_delay_us	= 10000,
	.init_seq	= gt9764_init,
	.init_len	= ARRAY_SIZE(gt9764_init),
	.park_pos	= 0x200,
};

/*
 * DW9800W (oulu ultra-wide camera VCM, sensor 0x38f1): init delay 2 ms,
 * reg 0x02=0, delay 1 ms, reg 0x02=2, 0x06=0x40, 0x07=0x5f; release
 * reg 0x02=1; position reg 0x03 (high) / 0x04 (low).
 */
static const struct ak73xx_reg dw9800w_init[] = {
	{ 0xff, 2, 0 },	/* delay 2 ms */
	{ 0x02, 0x00, 0 },
	{ 0xff, 1, 0 },	/* delay 1 ms */
	{ 0x02, 0x02, 0 },
	{ 0x06, 0x40, 0 },
	{ 0x07, 0x5f, 0 },
};

static const struct ak73xx_reg dw9800w_release[] = {
	{ 0x02, 0x01, 0 },
};

static const struct ak73xx_chipdef dw9800w_cdef = {
	.proto		= AK73XX_PROTO_DUAL8,
	.reg_position	= 0x03,
	.reg_cont	= 0x02,
	.mode_active	= 0x02,
	.mode_standby	= 0x01,
	.has_standby	= true,
	.focus_pos_max	= 1023,
	.focus_pos_default = 512,
	.focus_steps	= 1,
	.ctrl_steps	= 64,
	.ctrl_delay_us	= 10000,
	.power_delay_us	= 10000,
	.init_seq	= dw9800w_init,
	.init_len	= ARRAY_SIZE(dw9800w_init),
	.release_seq	= dw9800w_release,
	.release_len	= ARRAY_SIZE(dw9800w_release),
	.park_pos	= 0xffff,
};

/* about 250 ms in all: a camera PMIC's first enable after probe is slow */
#define AK7375_RESUME_TRIES	12
#define AK7375_RESUME_RETRY_US	20000

static const char * const ak7375_supply_names[] = {
	"vdd",
	"vio",
};

/*
 * Optional 7-bit I2C address overrides (0 = use the DT reg).  The stock
 * drivers overwrite client->addr at runtime from the lens configuration;
 * these parameters let the same DT test candidate addresses without a
 * rebuild (main-only DT: modprobe ak7375 ak7377_addr=0x0b).
 */
static unsigned int ak7377_addr;
static unsigned int gt9764_addr;
static unsigned int dw9800w_addr;
module_param_named(ak7377_addr, ak7377_addr, uint, 0444);
module_param_named(gt9764_addr, gt9764_addr, uint, 0444);
module_param_named(dw9800w_addr, dw9800w_addr, uint, 0444);
MODULE_PARM_DESC(ak7377_addr, "7-bit I2C address override for AK7377 (0=DT)");
MODULE_PARM_DESC(gt9764_addr, "7-bit I2C address override for GT9764 (0=DT)");
MODULE_PARM_DESC(dw9800w_addr, "7-bit I2C address override for DW9800W (0=DT)");

/* ak7375 device structure */
struct ak7375_device {
	const struct ak73xx_chipdef *cdef;
	struct v4l2_ctrl_handler ctrls_vcm;
	struct v4l2_subdev sd;
	struct v4l2_ctrl *focus;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ak7375_supply_names)];

	/* active or standby mode */
	bool active;
	bool ready;	/* the VCM answered and is in active mode */
};

static inline struct ak7375_device *to_ak7375_vcm(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct ak7375_device, ctrls_vcm);
}

static inline struct ak7375_device *sd_to_ak7375_vcm(struct v4l2_subdev *subdev)
{
	return container_of(subdev, struct ak7375_device, sd);
}

static int ak7375_i2c_write(struct ak7375_device *ak7375,
	u8 addr, u16 data, u8 size)
{
	struct i2c_client *client = v4l2_get_subdevdata(&ak7375->sd);
	u8 buf[3];
	int ret;

	if (size != 1 && size != 2)
		return -EINVAL;
	buf[0] = addr;
	buf[size] = data & 0xff;
	if (size == 2)
		buf[1] = (data >> 8) & 0xff;
	ret = i2c_master_send(client, (const char *)buf, size + 1);
	if (ret < 0)
		return ret;
	if (ret != size + 1)
		return -EIO;

	return 0;
}

static int ak7375_write_seq(struct ak7375_device *dev_vcm,
			    const struct ak73xx_reg *seq, unsigned int len)
{
	unsigned int i;
	int ret;

	for (i = 0; i < len; i++) {
		if (seq[i].reg == 0xff) {
			msleep(seq[i].val);
			continue;
		}
		ret = ak7375_i2c_write(dev_vcm, seq[i].reg, seq[i].val, 1);
		if (ret)
			return ret;
		if (seq[i].delay_ms)
			msleep(seq[i].delay_ms);
	}

	return 0;
}

static int ak7375_write_active(struct ak7375_device *dev_vcm)
{
	const struct ak73xx_chipdef *cdef = dev_vcm->cdef;
	int ret;

	if (cdef->init_seq)
		ret = ak7375_write_seq(dev_vcm, cdef->init_seq, cdef->init_len);
	else
		ret = ak7375_i2c_write(dev_vcm, cdef->reg_cont,
				       cdef->mode_active, 1);
	if (!ret)
		usleep_range(cdef->ctrl_delay_us, cdef->ctrl_delay_us + 100);

	return ret;
}

static int ak7375_write_release(struct ak7375_device *dev_vcm)
{
	const struct ak73xx_chipdef *cdef = dev_vcm->cdef;

	if (cdef->release_seq)
		return ak7375_write_seq(dev_vcm, cdef->release_seq,
					cdef->release_len);
	if (!cdef->has_standby)
		return 0;

	return ak7375_i2c_write(dev_vcm, cdef->reg_cont, cdef->mode_standby, 1);
}

static int ak7375_write_position(struct ak7375_device *dev_vcm, u16 val)
{
	const struct ak73xx_chipdef *cdef = dev_vcm->cdef;
	int ret, try;

	for (try = 0; try < 3; try++) {
		switch (cdef->proto) {
		case AK73XX_PROTO_SHIFTED16:
			ret = ak7375_i2c_write(dev_vcm, cdef->reg_position,
					       val << cdef->shift_pos, 2);
			break;
		case AK73XX_PROTO_SPLIT10:
			ret = ak7375_i2c_write(dev_vcm, cdef->reg_position,
					       (val >> 2) & 0xff, 1);
			if (ret)
				break;
			ret = ak7375_i2c_write(dev_vcm, cdef->reg_position + 1,
					       (val & 0x3) << 6, 1);
			break;
		case AK73XX_PROTO_DUAL8:
			ret = ak7375_i2c_write(dev_vcm, cdef->reg_position,
					       (val >> 8) & 0xff, 1);
			if (ret)
				break;
			ret = ak7375_i2c_write(dev_vcm, cdef->reg_position + 1,
					       val & 0xff, 1);
			break;
		default:
			return -EINVAL;
		}
		if (!ret)
			return 0;
		if (try < 2)
			usleep_range(1000, 1500);
	}

	return ret;
}

static int ak7375_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ak7375_device *dev_vcm = to_ak7375_vcm(ctrl);
	int ret;

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE && dev_vcm->active &&
	    !dev_vcm->ready) {
		ret = ak7375_write_active(dev_vcm);
		if (ret)
			return ret;
		dev_vcm->ready = true;
	}

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE)
		return ak7375_write_position(dev_vcm, ctrl->val);

	return -EINVAL;
}

static const struct v4l2_ctrl_ops ak7375_vcm_ctrl_ops = {
	.s_ctrl = ak7375_set_ctrl,
};

static int ak7375_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int ak7375_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops ak7375_int_ops = {
	.open = ak7375_open,
	.close = ak7375_close,
};

static const struct v4l2_subdev_ops ak7375_ops = { };

static void ak7375_subdev_cleanup(struct ak7375_device *ak7375_dev)
{
	v4l2_async_unregister_subdev(&ak7375_dev->sd);
	v4l2_ctrl_handler_free(&ak7375_dev->ctrls_vcm);
	media_entity_cleanup(&ak7375_dev->sd.entity);
}

static int ak7375_init_controls(struct ak7375_device *dev_vcm)
{
	struct v4l2_ctrl_handler *hdl = &dev_vcm->ctrls_vcm;
	const struct v4l2_ctrl_ops *ops = &ak7375_vcm_ctrl_ops;
	const struct ak73xx_chipdef *cdef = dev_vcm->cdef;

	v4l2_ctrl_handler_init(hdl, 1);

	dev_vcm->focus = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FOCUS_ABSOLUTE,
		0, cdef->focus_pos_max, cdef->focus_steps,
		cdef->focus_pos_default);

	if (hdl->error)
		dev_err(dev_vcm->sd.dev, "%s fail error: 0x%x\n",
			__func__, hdl->error);
	dev_vcm->sd.ctrl_handler = hdl;

	return hdl->error;
}

static int ak7375_probe(struct i2c_client *client)
{
	struct ak7375_device *ak7375_dev;
	int ret;
	unsigned int i;

	ak7375_dev = devm_kzalloc(&client->dev, sizeof(*ak7375_dev),
				  GFP_KERNEL);
	if (!ak7375_dev)
		return -ENOMEM;

	ak7375_dev->cdef = device_get_match_data(&client->dev);

	if ((ak7375_dev->cdef == &ak7377_cdef && ak7377_addr) ||
	    (ak7375_dev->cdef == &gt9764_cdef && gt9764_addr) ||
	    (ak7375_dev->cdef == &dw9800w_cdef && dw9800w_addr)) {
		u32 a = ak7375_dev->cdef == &ak7377_cdef ? ak7377_addr :
			ak7375_dev->cdef == &gt9764_cdef ? gt9764_addr :
			dw9800w_addr;

		if (a > 0x7f) {
			dev_err(&client->dev, "invalid address override 0x%x\n",
				a);
			return -EINVAL;
		}
		dev_info(&client->dev, "I2C address override: 7-bit 0x%02x (DT 0x%02x)\n",
			 a, client->addr);
		client->addr = a;
	}

	for (i = 0; i < ARRAY_SIZE(ak7375_supply_names); i++)
		ak7375_dev->supplies[i].supply = ak7375_supply_names[i];

	ret = devm_regulator_bulk_get(&client->dev,
				      ARRAY_SIZE(ak7375_supply_names),
				      ak7375_dev->supplies);
	if (ret) {
		dev_err_probe(&client->dev, ret, "Failed to get regulators\n");
		return ret;
	}

	v4l2_i2c_subdev_init(&ak7375_dev->sd, client, &ak7375_ops);
	ak7375_dev->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ak7375_dev->sd.internal_ops = &ak7375_int_ops;
	ak7375_dev->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = ak7375_init_controls(ak7375_dev);
	if (ret)
		goto err_cleanup;

	ret = media_entity_pads_init(&ak7375_dev->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_cleanup;

	ret = v4l2_async_register_subdev(&ak7375_dev->sd);
	if (ret < 0)
		goto err_cleanup;

	pm_runtime_set_active(&client->dev);
	pm_runtime_enable(&client->dev);
	pm_runtime_idle(&client->dev);

	return 0;

err_cleanup:
	v4l2_ctrl_handler_free(&ak7375_dev->ctrls_vcm);
	media_entity_cleanup(&ak7375_dev->sd.entity);

	return ret;
}

static void ak7375_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ak7375_device *ak7375_dev = sd_to_ak7375_vcm(sd);

	ak7375_subdev_cleanup(ak7375_dev);
	pm_runtime_disable(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

/*
 * This function sets the vcm position, so it consumes least current
 * The lens position is gradually moved in units of ctrl_steps,
 * to make the movements smoothly.
 */
static int __maybe_unused ak7375_vcm_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ak7375_device *ak7375_dev = sd_to_ak7375_vcm(sd);
	const struct ak73xx_chipdef *cdef = ak7375_dev->cdef;
	int ret, val;

	if (!ak7375_dev->active)
		return 0;

	if (!ak7375_dev->ready)
		goto power_off;

	if (cdef->proto == AK73XX_PROTO_SHIFTED16) {
		for (val = ak7375_dev->focus->val & ~(cdef->ctrl_steps - 1);
		     val >= 0; val -= cdef->ctrl_steps) {
			ret = ak7375_write_position(ak7375_dev, val);
			if (ret)
				dev_err_once(dev, "%s I2C failure: %d\n",
					     __func__, ret);
			usleep_range(cdef->ctrl_delay_us,
				     cdef->ctrl_delay_us + 10);
		}
	} else if (cdef->park_pos != 0xffff) {
		ret = ak7375_write_position(ak7375_dev, cdef->park_pos);
		if (ret)
			dev_err_once(dev, "%s park I2C failure: %d\n",
				     __func__, ret);
		usleep_range(cdef->ctrl_delay_us, cdef->ctrl_delay_us + 10);
	}

	ret = ak7375_write_release(ak7375_dev);
	if (ret)
		dev_err(dev, "%s I2C failure: %d\n", __func__, ret);

power_off:
	ret = regulator_bulk_disable(ARRAY_SIZE(ak7375_supply_names),
				     ak7375_dev->supplies);
	if (ret)
		return ret;

	ak7375_dev->active = false;
	ak7375_dev->ready = false;

	return 0;
}

/*
 * This function sets the vcm position to the value set by the user
 * through v4l2_ctrl_ops s_ctrl handler
 * The lens position is gradually moved in units of ctrl_steps,
 * to make the movements smoothly.
 */
static int __maybe_unused ak7375_vcm_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ak7375_device *ak7375_dev = sd_to_ak7375_vcm(sd);
	const struct ak73xx_chipdef *cdef = ak7375_dev->cdef;
	unsigned int tries;
	int ret, val;

	if (ak7375_dev->active)
		return 0;

	ret = regulator_bulk_enable(ARRAY_SIZE(ak7375_supply_names),
				    ak7375_dev->supplies);
	if (ret)
		return ret;

	/*
	 * Wait for vcm to become ready. A VCM whose supply comes from a
	 * camera PMIC can take much longer than the nominal delay to answer
	 * (on the Pixel 7 Pro, seconds after the camera drivers load): retry
	 * for a while, and if it still doesn't answer, keep it powered and
	 * set it up at the first move instead of failing the open, which
	 * makes applications drop the lens altogether.
	 */
	for (tries = 0; tries < AK7375_RESUME_TRIES; tries++) {
		if (tries)
			usleep_range(AK7375_RESUME_RETRY_US, AK7375_RESUME_RETRY_US + 500);
		else
			usleep_range(cdef->power_delay_us, cdef->power_delay_us + 500);
		ret = ak7375_write_active(ak7375_dev);
		if (!ret)
			break;
	}
	ak7375_dev->active = true;
	ak7375_dev->ready = !ret;
	if (ret) {
		dev_warn(dev, "VCM not answering yet (%d): set up at the first move\n", ret);
		return 0;
	}
	if (tries)
		dev_info(dev, "answered after %u retries\n", tries);

	if (cdef->proto == AK73XX_PROTO_SHIFTED16) {
		for (val = ak7375_dev->focus->val % cdef->ctrl_steps;
		     val <= ak7375_dev->focus->val;
		     val += cdef->ctrl_steps) {
			ret = ak7375_write_position(ak7375_dev, val);
			if (ret)
				dev_err_ratelimited(dev, "%s I2C failure: %d\n", __func__, ret);
			usleep_range(cdef->ctrl_delay_us,
				     cdef->ctrl_delay_us + 10);
		}
	} else {
		ret = ak7375_write_position(ak7375_dev,
					    ak7375_dev->focus->val);
		if (ret)
			dev_err_ratelimited(dev, "%s I2C failure: %d\n",
					    __func__, ret);
	}

	ak7375_dev->active = true;

	return 0;
}

static const struct of_device_id ak7375_of_table[] = {
	{ .compatible = "asahi-kasei,ak7345", .data = &ak7345_cdef, },
	{ .compatible = "asahi-kasei,ak7375", .data = &ak7375_cdef, },
	{ .compatible = "asahi-kasei,ak7377", .data = &ak7377_cdef, },
	{ .compatible = "giantec,gt9764", .data = &gt9764_cdef, },
	{ .compatible = "dongwoon,dw9800w", .data = &dw9800w_cdef, },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ak7375_of_table);

static const struct dev_pm_ops ak7375_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(ak7375_vcm_suspend, ak7375_vcm_resume)
	SET_RUNTIME_PM_OPS(ak7375_vcm_suspend, ak7375_vcm_resume, NULL)
};

static struct i2c_driver ak7375_i2c_driver = {
	.driver = {
		.name = "ak7375",
		.pm = &ak7375_pm_ops,
		.of_match_table = ak7375_of_table,
	},
	.probe = ak7375_probe,
	.remove = ak7375_remove,
};
module_i2c_driver(ak7375_i2c_driver);

MODULE_AUTHOR("Tianshu Qiu <tian.shu.qiu@intel.com>");
MODULE_AUTHOR("Bingbu Cao <bingbu.cao@intel.com>");
MODULE_DESCRIPTION("AK7375 VCM driver");
MODULE_LICENSE("GPL v2");
