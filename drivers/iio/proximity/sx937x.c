// SPDX-License-Identifier: GPL-2.0-only
/*
 * Semtech SX937x capacitive proximity/SAR sensor driver.
 *
 * Register map facts were taken from the mainline SX9310/SX9324 Semtech
 * drivers (GPL-2.0, Google LLC) and the oulu stock DT register table plus
 * the vendor sx937x_sar.ko register accesses (16-bit big-endian address,
 * 32-bit big-endian value; status 0x4000, phase proximity status 0x8000).
 * No vendor code is copied; the raw initialization table comes from the
 * board device tree.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <linux/iio/events.h>
#include <linux/iio/iio.h>

#define SX937X_REG_STATUS		0x4000
#define SX937X_REG_PROX_STATUS		0x8000
#define SX937X_REG_PROX_STATUS_MASK	GENMASK(7, 0)

#define SX937X_NEAR_RAW			100
#define SX937X_FAR_RAW			0
#define SX937X_NEAR_LEVEL		50

struct sx937x_data {
	struct i2c_client *client;
	struct regmap *regmap;
	struct regulator *vdd;
	struct iio_dev *indio;
	u32 ref_phases[3];
	u32 button_flag;
	bool near;
	bool events_enabled;
};

static const struct regmap_config sx937x_regmap_config = {
	.reg_bits = 16,
	.val_bits = 32,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0xffff,
	.cache_type = REGCACHE_NONE,
};

static int sx937x_read_status(struct sx937x_data *data, u32 *status)
{
	return regmap_read(data->regmap, SX937X_REG_STATUS, status);
}

static int sx937x_read_prox_status(struct sx937x_data *data, u32 *prox)
{
	int ret;

	ret = regmap_read(data->regmap, SX937X_REG_PROX_STATUS, prox);
	if (ret)
		return ret;

	*prox &= SX937X_REG_PROX_STATUS_MASK;
	return 0;
}

static int sx937x_update_near(struct sx937x_data *data)
{
	u32 prox;
	int ret;

	ret = sx937x_read_prox_status(data, &prox);
	if (ret)
		return ret;

	data->near = (prox & data->button_flag) != 0;
	return 0;
}

static int sx937x_apply_init_table(struct sx937x_data *data)
{
	struct device *dev = &data->client->dev;
	struct device_node *np = dev->of_node;
	u32 reg_num, i, count;
	u32 *table;
	int ret;

	ret = of_property_read_u32(np, "semtech,reg-num", &reg_num);
	if (ret)
		return dev_err_probe(dev, ret, "missing semtech,reg-num\n");

	count = of_property_count_u32_elems(np, "semtech,reg-init");
	if (count < 0)
		return dev_err_probe(dev, count, "missing semtech,reg-init\n");
	if (!reg_num || count != reg_num * 2 || reg_num > 256)
		return dev_err_probe(dev, -EINVAL,
				     "semtech,reg-init has %u entries, expected %u\n",
				     count, reg_num * 2);

	table = devm_kcalloc(dev, count, sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	ret = of_property_read_u32_array(np, "semtech,reg-init", table, count);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read semtech,reg-init\n");

	for (i = 0; i < count; i += 2) {
		ret = regmap_write(data->regmap, table[i], table[i + 1]);
		if (ret)
			return dev_err_probe(dev, ret,
					     "reg 0x%04x write failed\n", table[i]);
	}

	return 0;
}

static int sx937x_read_raw(struct iio_dev *indio_dev,
			   const struct iio_chan_spec *chan,
			   int *val, int *val2, long mask)
{
	struct sx937x_data *data = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
		ret = sx937x_update_near(data);
		if (ret)
			return ret;
		*val = data->near ? SX937X_NEAR_RAW : SX937X_FAR_RAW;
		return IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int sx937x_read_event_config(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir)
{
	struct sx937x_data *data = iio_priv(indio_dev);

	return data->events_enabled;
}

static int sx937x_write_event_config(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir, bool state)
{
	struct sx937x_data *data = iio_priv(indio_dev);

	data->events_enabled = state;
	return 0;
}

static const struct iio_info sx937x_info = {
	.read_raw = sx937x_read_raw,
	.read_event_config = sx937x_read_event_config,
	.write_event_config = sx937x_write_event_config,
};

static ssize_t sx937x_nearlevel_show(struct iio_dev *indio_dev,
				     uintptr_t private,
				     const struct iio_chan_spec *chan,
				     char *buf)
{
	return sysfs_emit(buf, "%u\n", SX937X_NEAR_LEVEL);
}

static const struct iio_chan_spec_ext_info sx937x_ext_info[] = {
	{
		.name = "nearlevel",
		.shared = IIO_SEPARATE,
		.read = sx937x_nearlevel_show,
	},
	{ }
};

static const struct iio_event_spec sx937x_event = {
	.type = IIO_EV_TYPE_THRESH,
	.dir = IIO_EV_DIR_EITHER,
	.mask_separate = BIT(IIO_EV_INFO_ENABLE),
};

static const struct iio_chan_spec sx937x_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_PROCESSED),
		.ext_info = sx937x_ext_info,
		.event_spec = &sx937x_event,
		.num_event_specs = 1,
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 32,
			.storagebits = 32,
			.endianness = IIO_CPU,
		},
	},
};

static irqreturn_t sx937x_irq_handler(int irq, void *priv)
{
	struct sx937x_data *data = priv;
	u32 status;
	bool was_near = data->near;
	u64 code;
	int ret;

	ret = sx937x_read_status(data, &status);
	if (ret)
		return IRQ_HANDLED;

	ret = sx937x_update_near(data);
	if (ret)
		return IRQ_HANDLED;

	if (data->near != was_near && data->events_enabled) {
		code = IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH,
					    (data->near ? IIO_EV_DIR_RISING :
						  IIO_EV_DIR_FALLING));
		iio_push_event(data->indio, code, iio_get_time_ns(data->indio));
	}

	return IRQ_HANDLED;
}

static int sx937x_power_on(struct sx937x_data *data)
{
	int ret;

	if (!data->vdd)
		return 0;

	ret = regulator_enable(data->vdd);
	if (ret)
		return ret;
	usleep_range(1000, 2000);
	return 0;
}

static void sx937x_power_off(struct sx937x_data *data)
{
	if (data->vdd)
		regulator_disable(data->vdd);
}

static int sx937x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sx937x_data *data;
	struct iio_dev *indio_dev;
	unsigned int i;
	int ret;
	static const char * const ref_props[3] = {
		"semtech,ref-phases-a",
		"semtech,ref-phases-b",
		"semtech,ref-phases-c",
	};

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	data->indio = indio_dev;

	data->regmap = devm_regmap_init_i2c(client, &sx937x_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "cannot initialise regmap\n");

	data->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(data->vdd) && PTR_ERR(data->vdd) == -ENODEV)
		data->vdd = devm_regulator_get_optional(dev, "cap_vdd");
	if (IS_ERR(data->vdd)) {
		if (PTR_ERR(data->vdd) == -ENODEV)
			data->vdd = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(data->vdd),
					     "cannot get vdd supply\n");
	}

	ret = sx937x_power_on(data);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable vdd\n");

	for (i = 0; i < ARRAY_SIZE(ref_props); i++) {
		ret = device_property_read_u32(dev, ref_props[i],
					       &data->ref_phases[i]);
		if (ret) {
			dev_err_probe(dev, ret, "missing %s\n", ref_props[i]);
			goto err_power_off;
		}
	}

	ret = device_property_read_u32(dev, "semtech,button-flag",
				       &data->button_flag);
	if (ret) {
		dev_err_probe(dev, ret, "missing semtech,button-flag\n");
		goto err_power_off;
	}

	ret = sx937x_apply_init_table(data);
	if (ret)
		goto err_power_off;

	ret = sx937x_update_near(data);
	if (ret) {
		dev_err_probe(dev, ret, "sensor does not respond\n");
		goto err_power_off;
	}

	if (client->irq <= 0) {
		ret = -EINVAL;
		dev_err_probe(dev, ret, "missing interrupt\n");
		goto err_power_off;
	}

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					sx937x_irq_handler,
					IRQF_ONESHOT | IRQF_NO_SUSPEND,
					dev_name(dev), data);
	if (ret) {
		dev_err_probe(dev, ret, "cannot request irq %d\n",
			      client->irq);
		goto err_power_off;
	}

	indio_dev->name = "sx937x";
	indio_dev->info = &sx937x_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = sx937x_channels;
	indio_dev->num_channels = ARRAY_SIZE(sx937x_channels);

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		goto err_power_off;

	dev_info(dev, "SX937x SAR/proximity sensor registered (near=%d)\n",
		 data->near);
	return 0;

err_power_off:
	sx937x_power_off(data);
	return ret;
}

static int sx937x_suspend(struct device *dev)
{
	struct sx937x_data *data = dev_get_drvdata(dev);

	disable_irq(data->client->irq);
	sx937x_power_off(data);
	return 0;
}

static int sx937x_resume(struct device *dev)
{
	struct sx937x_data *data = dev_get_drvdata(dev);
	int ret;

	ret = sx937x_power_on(data);
	if (!ret)
		ret = sx937x_apply_init_table(data);
	if (ret)
		sx937x_power_off(data);

	enable_irq(data->client->irq);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sx937x_pm_ops, sx937x_suspend, sx937x_resume);

static const struct of_device_id sx937x_of_match[] = {
	{ .compatible = "semtech,sx937x" },
	{ .compatible = "Semtech,sx937x" }, /* vendor DT spelling */
	{ }
};
MODULE_DEVICE_TABLE(of, sx937x_of_match);

static const struct i2c_device_id sx937x_id[] = {
	{ "sx937x", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sx937x_id);

static struct i2c_driver sx937x_driver = {
	.driver = {
		.name = "sx937x",
		.of_match_table = sx937x_of_match,
		.pm = pm_sleep_ptr(&sx937x_pm_ops),
	},
	.probe = sx937x_probe,
	.id_table = sx937x_id,
};
module_i2c_driver(sx937x_driver);

MODULE_AUTHOR("Oulu sensors port");
MODULE_DESCRIPTION("Semtech SX937x capacitive proximity/SAR sensor");
MODULE_LICENSE("GPL");
