// SPDX-License-Identifier: GPL-2.0-only
/*
 * Dongwoon DW9784 OIS driver (probe/identify foundation)
 *
 * Oulu's telephoto camera has a DW9784 OIS controller on I2C7 at 0x2a,
 * with a 16-bit register address and 16-bit big-endian data. The chip ID
 * is at 0x7000 and reads 0x9784. The vendor driver (Motorola GPL-2.0
 * drivers/misc/mediatek/lens/ois/mot_tele_dw9784/) also uploads a firmware
 * program (/firmware/mot_tele_dw9784.prog, 10496 16-bit words) to the
 * chip's MTP flash and exposes OIS mode/target/gyro registers; the firmware
 * download and the OIS controls are not implemented here yet.
 *
 * This driver powers the three module supplies, reads the chip ID and
 * binds the device so the bus, GPIO and supply wiring can be validated on
 * the phone without writing to the chip's flash.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define DW9784_REG_CHIP_ID		0x7000
#define DW9784_CHIP_ID			0x9784

static const struct regmap_config dw9784_regmap = {
	.reg_bits = 16,
	.val_bits = 16,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0xffff,
	.cache_type = REGCACHE_NONE,
};

static const char * const dw9784_supplies[] = {
	"rst", "vdd", "vin",
};

struct dw9784 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *supplies[ARRAY_SIZE(dw9784_supplies)];
};

static int dw9784_power_on(struct device *dev)
{
	struct dw9784 *ois = dev_get_drvdata(dev);
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(dw9784_supplies); i++) {
		ret = regulator_enable(ois->supplies[i]);
		if (ret)
			goto err_off;
		fsleep(1000);
	}
	fsleep(5000);
	return 0;

err_off:
	while (--i >= 0)
		regulator_disable(ois->supplies[i]);
	return ret;
}

static int dw9784_power_off(struct device *dev)
{
	struct dw9784 *ois = dev_get_drvdata(dev);
	int i;

	for (i = ARRAY_SIZE(dw9784_supplies) - 1; i >= 0; i--)
		regulator_disable(ois->supplies[i]);
	return 0;
}

static int dw9784_identify(struct dw9784 *ois)
{
	unsigned int id;
	int ret;

	ret = regmap_read(ois->regmap, DW9784_REG_CHIP_ID, &id);
	if (ret)
		return dev_err_probe(ois->dev, ret, "chip ID read\n");
	if (id != DW9784_CHIP_ID)
		return dev_err_probe(ois->dev, -ENODEV,
				     "chip ID 0x%04x, expected 0x%04x\n",
				     id, DW9784_CHIP_ID);
	dev_info(ois->dev, "DW9784 OIS chip ID 0x%04x\n", id);
	return 0;
}

static int dw9784_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dw9784 *ois;
	unsigned int i;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;
	ois->dev = dev;
	i2c_set_clientdata(client, ois);

	ois->regmap = devm_regmap_init_i2c(client, &dw9784_regmap);
	if (IS_ERR(ois->regmap))
		return PTR_ERR(ois->regmap);

	for (i = 0; i < ARRAY_SIZE(dw9784_supplies); i++) {
		ois->supplies[i] = devm_regulator_get(dev, dw9784_supplies[i]);
		if (IS_ERR(ois->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(ois->supplies[i]),
					     "%s supply\n", dw9784_supplies[i]);
	}

	ret = dw9784_power_on(dev);
	if (ret)
		return ret;
	ret = dw9784_identify(ois);
	if (ret) {
		dw9784_power_off(dev);
		return ret;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);
	return 0;
}

static void dw9784_remove(struct i2c_client *client)
{
	struct device *dev = &client->dev;

	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		dw9784_power_off(dev);
	pm_runtime_set_suspended(dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(dw9784_pm_ops, dw9784_power_off,
				 dw9784_power_on, NULL);

static const struct of_device_id dw9784_of_match[] = {
	{ .compatible = "mediatek,mot-tele-dw9784" },
	{ .compatible = "mediatek,mot_tele_dw9784" },
	{ .compatible = "dongwoon,dw9784" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw9784_of_match);

static struct i2c_driver dw9784_driver = {
	.driver = {
		.name = "dw9784-ois",
		.of_match_table = dw9784_of_match,
		.pm = pm_ptr(&dw9784_pm_ops),
	},
	.probe = dw9784_probe,
	.remove = dw9784_remove,
};
module_i2c_driver(dw9784_driver);

MODULE_DESCRIPTION("Dongwoon DW9784 OIS probe driver");
MODULE_LICENSE("GPL");
