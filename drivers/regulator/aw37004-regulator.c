// SPDX-License-Identifier: GPL-2.0+
/*
 * AW37004 four-channel camera LDO regulator driver
 *
 * Register layout, voltage steps and chip-ID values are from Motorola's
 * GPL-2.0+ driver drivers/regulator/aw37004-regulator.c (Copyright (C)
 * 2024 Motorola Mobility LLC, author Chen Zhiming) in
 * MotorolaMobilityLLC/kernel-kernel_device_modules-6.1 at commit
 * e247395aa6017b7c7ed19ab7d3ffaa107075e9f2. This is a mainline-regulator
 * rewrite: four LDOs, one I2C address (0x28 on oulu), no vendor sysfs.
 *
 * LDO1/LDO2: 0.6 V + sel * 6 mV   (0x64 = 1.2 V)
 * LDO3/LDO4: 1.2 V + sel * 12.5 mV (0x80 = 2.8 V)
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>

#define AW37004_REG_CHIP_REV		0x00
#define AW37004_REG_CURRENT_LIMIT	0x01
#define AW37004_REG_DISCHARGE		0x02
#define AW37004_REG_LDO1_VOUT		0x03
#define AW37004_REG_LDO2_VOUT		0x04
#define AW37004_REG_LDO3_VOUT		0x05
#define AW37004_REG_LDO4_VOUT		0x06
#define AW37004_REG_LDO1_LDO2_SEQ	0x0a
#define AW37004_REG_LDO3_LDO4_SEQ	0x0b
#define AW37004_REG_LDO_EN		0x0e
#define AW37004_REG_SEQ_STATUS		0x0f
#define AW37004_REG_CHIP_REV2		0x19

#define AW37004_CHIP_REV_AW37004	0x00
#define AW37004_CHIP_REV_WL28661D	0x33
#define AW37004_CHIP_REV2_ID		0x04
#define AW37004_N_VOLTAGES		256
#define AW37004_NUM_LDOS		4
#define AW37004_MAX_REG			AW37004_REG_CHIP_REV2

static const struct regmap_range aw37004_writeable_ranges[] = {
	regmap_reg_range(AW37004_REG_CURRENT_LIMIT, AW37004_REG_SEQ_STATUS),
};

static const struct regmap_range aw37004_readable_ranges[] = {
	regmap_reg_range(AW37004_REG_CHIP_REV, AW37004_REG_CHIP_REV2),
};

static const struct regmap_range aw37004_volatile_ranges[] = {
	regmap_reg_range(AW37004_REG_CURRENT_LIMIT, AW37004_REG_SEQ_STATUS),
};

static const struct regmap_access_table aw37004_writeable_table = {
	.yes_ranges = aw37004_writeable_ranges,
	.n_yes_ranges = ARRAY_SIZE(aw37004_writeable_ranges),
};

static const struct regmap_access_table aw37004_readable_table = {
	.yes_ranges = aw37004_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(aw37004_readable_ranges),
};

static const struct regmap_access_table aw37004_volatile_table = {
	.yes_ranges = aw37004_volatile_ranges,
	.n_yes_ranges = ARRAY_SIZE(aw37004_volatile_ranges),
};

static const struct regmap_config aw37004_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = AW37004_MAX_REG,
	.wr_table = &aw37004_writeable_table,
	.rd_table = &aw37004_readable_table,
	.volatile_table = &aw37004_volatile_table,
	.cache_type = REGCACHE_NONE,
};

static const struct regulator_ops aw37004_ldo_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define AW37004_LDO(_id, _name, _min, _step)				\
	[(_id) - 1] = {							\
		.name = _name,						\
		.of_match = _name,					\
		.regulators_node = "regulators",			\
		.supply_name = "vin1",					\
		.id = (_id) - 1,					\
		.ops = &aw37004_ldo_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.n_voltages = AW37004_N_VOLTAGES,			\
		.min_uV = (_min),					\
		.uV_step = (_step),					\
		.linear_min_sel = 0,					\
		.vsel_reg = AW37004_REG_LDO##_id##_VOUT,		\
		.vsel_mask = 0xff,					\
		.enable_reg = AW37004_REG_LDO_EN,			\
		.enable_mask = BIT((_id) - 1),				\
		.owner = THIS_MODULE,					\
	}

static const struct regulator_desc aw37004_regulators[] = {
	AW37004_LDO(1, "ldo1", 600000, 6000),
	AW37004_LDO(2, "ldo2", 600000, 6000),
	AW37004_LDO(3, "ldo3", 1200000, 12500),
	AW37004_LDO(4, "ldo4", 1200000, 12500),
};

static int aw37004_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *enable;
	struct regmap *regmap;
	unsigned int rev, rev2, init = 0;
	int i, ret;

	regmap = devm_regmap_init_i2c(client, &aw37004_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap), "regmap\n");

	/*
	 * CE/CS pin: on oulu the DT describes it active low, so asserting the
	 * logical line drives the pin low, as the vendor driver's
	 * GPIOF_OUT_INIT_LOW does.
	 */
	enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(enable))
		return dev_err_probe(dev, PTR_ERR(enable), "enable GPIO\n");

	fsleep(1000);

	ret = regmap_read(regmap, AW37004_REG_CHIP_REV, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "chip ID read\n");
	if (rev != AW37004_CHIP_REV_AW37004 && rev != AW37004_CHIP_REV_WL28661D)
		return dev_err_probe(dev, -ENODEV, "unknown chip ID 0x%02x\n", rev);
	if (rev == AW37004_CHIP_REV_AW37004) {
		ret = regmap_read(regmap, AW37004_REG_CHIP_REV2, &rev2);
		if (ret)
			return dev_err_probe(dev, ret, "chip ID2 read\n");
		if (rev2 != AW37004_CHIP_REV2_ID)
			return dev_err_probe(dev, -ENODEV,
					     "unknown chip ID2 0x%02x\n", rev2);
	}

	device_property_read_u32(dev, "init-value", &init);

	/* Same safe defaults as the vendor driver: all LDOs off, discharge on */
	ret = regmap_write(regmap, AW37004_REG_CURRENT_LIMIT, 0);
	if (!ret)
		ret = regmap_write(regmap, AW37004_REG_DISCHARGE, 0x8f);
	if (!ret)
		ret = regmap_write(regmap, AW37004_REG_LDO1_LDO2_SEQ, 0);
	if (!ret)
		ret = regmap_write(regmap, AW37004_REG_LDO3_LDO4_SEQ, 0);
	if (!ret)
		ret = regmap_write(regmap, AW37004_REG_LDO_EN, init);
	if (ret)
		return dev_err_probe(dev, ret, "init registers\n");

	/* Preload 1.2 V on LDO1/2 and 2.8 V on LDO3/4 (vendor defaults) */
	regmap_write(regmap, AW37004_REG_LDO1_VOUT, 0x64);
	regmap_write(regmap, AW37004_REG_LDO2_VOUT, 0x64);
	regmap_write(regmap, AW37004_REG_LDO3_VOUT, 0x80);
	regmap_write(regmap, AW37004_REG_LDO4_VOUT, 0x80);

	for (i = 0; i < AW37004_NUM_LDOS; i++) {
		struct regulator_config config = {
			.dev = dev,
			.regmap = regmap,
		};
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &aw37004_regulators[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "ldo%d registration\n", i + 1);
	}

	dev_info(dev, "AW37004 rev 0x%02x ready\n", rev);
	return 0;
}

static const struct of_device_id aw37004_of_match[] = {
	{ .compatible = "awinic,aw37004" },
	{ .compatible = "awinic,aw37004-2nd" },
	{ .compatible = "aw37004" },
	{ .compatible = "aw37004-2nd" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw37004_of_match);

static const struct i2c_device_id aw37004_i2c_id[] = {
	{ "aw37004" },
	{ "aw37004-2nd" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw37004_i2c_id);

static struct i2c_driver aw37004_driver = {
	.driver = {
		.name = "aw37004-regulator",
		.of_match_table = aw37004_of_match,
	},
	.probe = aw37004_probe,
	.id_table = aw37004_i2c_id,
};
module_i2c_driver(aw37004_driver);

MODULE_DESCRIPTION("AW37004 camera LDO regulator driver");
MODULE_LICENSE("GPL");
