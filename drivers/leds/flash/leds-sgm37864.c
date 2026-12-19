// SPDX-License-Identifier: GPL-2.0
/*
 * SGM37864 single-channel flash LED driver, torch mode only
 *
 * Register map, current scales and the HWEN power sequence are taken from
 * Motorola's GPL-2.0 driver:
 *   Copyright (c) 2019 MediaTek Inc.
 *   kernel-kernel_device_modules-6.1 commit
 *   e247395aa6017b7c7ed19ab7d3ffaa107075e9f2,
 *   drivers/misc/mediatek/flashlight/v4l2/sgm37864.c
 *
 * The chip is held in shutdown while its HWEN pin is low. This driver raises
 * HWEN only while the torch is lit and never enters flash (strobe) mode, so
 * no flash timeout or thermal cooling device is involved. Brightness steps
 * are the chip's torch current codes, capped by the board's
 * led-max-microamp.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define SGM37864_REG_ENABLE		0x01
#define SGM37864_REG_LED0_FLASH_BR	0x03
#define SGM37864_REG_LED0_TORCH_BR	0x05
#define SGM37864_REG_BOOST_CFG		0x07
#define SGM37864_REG_FLASH_TOUT		0x08
#define SGM37864_REG_FLAG1		0x0a
#define SGM37864_REG_FLAG2		0x0b
#define SGM37864_REG_DEVICE_ID		0x0c

#define SGM37864_ENABLE_MODE_MASK	GENMASK(3, 2)
#define SGM37864_ENABLE_MODE_SHDN	(0 << 2)
#define SGM37864_ENABLE_MODE_TORCH	(2 << 2)
#define SGM37864_ENABLE_LED0		BIT(0)

#define SGM37864_DEVICE_ID		0x11

#define SGM37864_TORCH_BRT_MIN_UA	7330
#define SGM37864_TORCH_BRT_STEP_UA	1970
#define SGM37864_TORCH_BRT_MAX_UA	510000
#define SGM37864_TORCH_CODE_MAX		0xff

/* HWEN high to I2C ready; the vendor driver waits 1 ms */
#define SGM37864_STARTUP_US		1000

struct sgm37864 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *hwen;
	struct led_classdev cdev;
	struct mutex lock;	/* serializes power and register updates */
	unsigned int max_code;
	bool lit;
};

static const struct regmap_config sgm37864_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM37864_REG_DEVICE_ID,
	.cache_type = REGCACHE_NONE,
};

static void sgm37864_power(struct sgm37864 *led, bool on)
{
	gpiod_set_value_cansleep(led->hwen, on);
	if (on)
		usleep_range(SGM37864_STARTUP_US, SGM37864_STARTUP_US + 500);
}

/* Reading FLAG1 acknowledges and clears latched faults */
static void sgm37864_clear_faults(struct sgm37864 *led)
{
	unsigned int flag;

	if (!regmap_read(led->regmap, SGM37864_REG_FLAG1, &flag) && flag)
		dev_warn(led->dev, "fault flags %#04x\n", flag);
}

static int sgm37864_torch_on(struct sgm37864 *led, unsigned int code)
{
	int ret;

	if (!led->lit)
		sgm37864_power(led, true);

	sgm37864_clear_faults(led);

	ret = regmap_update_bits(led->regmap, SGM37864_REG_LED0_TORCH_BR,
				 SGM37864_TORCH_CODE_MAX, code);
	if (ret)
		goto err_power;

	ret = regmap_update_bits(led->regmap, SGM37864_REG_ENABLE,
				 SGM37864_ENABLE_MODE_MASK,
				 SGM37864_ENABLE_MODE_TORCH);
	if (ret)
		goto err_power;

	ret = regmap_update_bits(led->regmap, SGM37864_REG_ENABLE,
				 SGM37864_ENABLE_LED0, SGM37864_ENABLE_LED0);
	if (ret)
		goto err_power;

	led->lit = true;
	sgm37864_clear_faults(led);

	return 0;

err_power:
	regmap_update_bits(led->regmap, SGM37864_REG_ENABLE,
			   SGM37864_ENABLE_MODE_MASK | SGM37864_ENABLE_LED0,
			   SGM37864_ENABLE_MODE_SHDN);
	sgm37864_power(led, false);
	led->lit = false;
	return ret;
}

static void sgm37864_torch_off(struct sgm37864 *led)
{
	if (!led->lit)
		return;

	sgm37864_clear_faults(led);
	regmap_update_bits(led->regmap, SGM37864_REG_ENABLE,
			   SGM37864_ENABLE_MODE_MASK | SGM37864_ENABLE_LED0,
			   SGM37864_ENABLE_MODE_SHDN);
	sgm37864_power(led, false);
	led->lit = false;
}

static int sgm37864_brightness_set(struct led_classdev *cdev,
				   enum led_brightness brightness)
{
	struct sgm37864 *led = container_of(cdev, struct sgm37864, cdev);
	int ret = 0;

	mutex_lock(&led->lock);
	if (brightness)
		ret = sgm37864_torch_on(led, brightness - 1);
	else
		sgm37864_torch_off(led);
	mutex_unlock(&led->lock);

	return ret;
}

static void sgm37864_shutdown(void *data)
{
	struct sgm37864 *led = data;

	mutex_lock(&led->lock);
	sgm37864_torch_off(led);
	mutex_unlock(&led->lock);
}

static int sgm37864_identify(struct sgm37864 *led)
{
	unsigned int id;
	int ret;

	sgm37864_power(led, true);

	ret = regmap_read(led->regmap, SGM37864_REG_DEVICE_ID, &id);
	if (ret) {
		dev_err(led->dev, "no answer with HWEN high: %d\n", ret);
	} else if (id != SGM37864_DEVICE_ID) {
		dev_err(led->dev, "unknown device ID %#04x\n", id);
		ret = -ENODEV;
	} else {
		dev_info(led->dev, "SGM37864 (ID %#04x)\n", id);
	}

	sgm37864_power(led, false);

	return ret;
}

static int sgm37864_probe(struct i2c_client *client)
{
	struct led_init_data init_data = {};
	struct device *dev = &client->dev;
	struct fwnode_handle *child;
	u32 max_ua, max_code;
	struct sgm37864 *led;
	int ret;

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	led->dev = dev;
	i2c_set_clientdata(client, led);
	ret = devm_mutex_init(dev, &led->lock);
	if (ret)
		return ret;

	led->regmap = devm_regmap_init_i2c(client, &sgm37864_regmap);
	if (IS_ERR(led->regmap))
		return PTR_ERR(led->regmap);

	led->hwen = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(led->hwen))
		return dev_err_probe(dev, PTR_ERR(led->hwen), "HWEN GPIO\n");

	child = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL, "no LED node\n");

	ret = fwnode_property_read_u32(child, "led-max-microamp", &max_ua);
	if (ret) {
		dev_err_probe(dev, ret, "led-max-microamp is required\n");
		goto put;
	}

	if (max_ua < SGM37864_TORCH_BRT_MIN_UA) {
		ret = dev_err_probe(dev, -EINVAL,
				    "led-max-microamp below %u\n",
				    SGM37864_TORCH_BRT_MIN_UA);
		goto put;
	}

	ret = sgm37864_identify(led);
	if (ret)
		goto put;

	max_code = min((max_ua - SGM37864_TORCH_BRT_MIN_UA) /
		       SGM37864_TORCH_BRT_STEP_UA, SGM37864_TORCH_CODE_MAX);
	led->max_code = max_code;

	led->cdev.max_brightness = max_code + 1;
	led->cdev.brightness_set_blocking = sgm37864_brightness_set;
	led->cdev.flags = LED_CORE_SUSPENDRESUME;
	init_data.fwnode = child;
	init_data.devicename = NULL;
	init_data.default_label = "torch";

	ret = devm_add_action_or_reset(dev, sgm37864_shutdown, led);
	if (ret)
		goto put;

	ret = devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
	if (ret) {
		dev_err_probe(dev, ret, "LED registration\n");
		goto put;
	}

	dev_info(dev, "torch: %u steps, %u-%u uA\n", max_code + 1,
		 SGM37864_TORCH_BRT_MIN_UA,
		 SGM37864_TORCH_BRT_MIN_UA + max_code * SGM37864_TORCH_BRT_STEP_UA);
put:
	fwnode_handle_put(child);

	return ret;
}

static void sgm37864_i2c_shutdown(struct i2c_client *client)
{
	struct sgm37864 *led = i2c_get_clientdata(client);

	if (led)
		sgm37864_shutdown(led);
}

static const struct of_device_id sgm37864_of_match[] = {
	{ .compatible = "mediatek,sgm37864" },
	{ }
};
MODULE_DEVICE_TABLE(of, sgm37864_of_match);

static const struct i2c_device_id sgm37864_id[] = {
	{ "sgm37864" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sgm37864_id);

static struct i2c_driver sgm37864_driver = {
	.driver = {
		.name = "sgm37864",
		.of_match_table = sgm37864_of_match,
	},
	.probe = sgm37864_probe,
	.shutdown = sgm37864_i2c_shutdown,
	.id_table = sgm37864_id,
};
module_i2c_driver(sgm37864_driver);

MODULE_AUTHOR("MediaTek Inc.");
MODULE_DESCRIPTION("SGM37864 flash LED driver (torch mode)");
MODULE_LICENSE("GPL");
