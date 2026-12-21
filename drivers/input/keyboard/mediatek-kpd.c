// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MTK keypad (KPD) controller driver
 *
 * Copyright (C) 2019 MediaTek Inc.
 * Author: Terry Chang <terry.chang@mediatek.com>
 *
 * Rewritten for mainline from Motorola's GPL-2.0 mtk-kpd.c
 * (kernel-kernel_device_modules-6.1 commit
 * e247395aa6017b7c7ed19ab7d3ffaa107075e9f2): devm resources, threaded IRQ,
 * no tasklet or sysfs test hooks. Used by the Motorola Edge 2025 (oulu)
 * keypad@1c00e000 with the "mediatek,kp" compatible.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>

#define KPD_NAME		"mtk-kpd"

#define KP_STA			0x0000
#define KP_MEM1			0x0004
#define KP_DEBOUNCE		0x0018
#define KP_SEL			0x0020
#define KP_EN			0x0024

#define KPD_DEBOUNCE_MASK	GENMASK(13, 0)
#define KPD_DOUBLE_KEY_MASK	BIT(0)

#define KPD_NUM_MEMS		5
#define KPD_NUM_KEYS		72	/* 4 * 16 + 8 in MEM5 */

struct mtk_keypad {
	struct device *dev;
	void __iomem *base;
	struct input_dev *input_dev;
	u32 key_debounce;
	unsigned int hw_map_num;
	unsigned int hw_init_map[KPD_NUM_KEYS];
	bool use_extend_type;
	u16 keymap_state[KPD_NUM_MEMS];
};

static void kpd_get_keymap_state(struct mtk_keypad *keypad, u16 state[])
{
	int i;

	for (i = 0; i < KPD_NUM_MEMS; i++)
		state[i] = readw(keypad->base + KP_MEM1 + i * 4);
}

static unsigned int kpd_read_keycode(struct mtk_keypad *keypad, unsigned int hw)
{
	if (hw >= KPD_NUM_KEYS)
		return 0;

	return keypad->hw_init_map[hw];
}

static irqreturn_t kpd_irq_thread(int irq, void *data)
{
	struct mtk_keypad *keypad = data;
	u16 new_state[KPD_NUM_MEMS];
	int i, j;

	kpd_get_keymap_state(keypad, new_state);

	for (i = 0; i < KPD_NUM_MEMS; i++) {
		u16 change = new_state[i] ^ keypad->keymap_state[i];

		if (!change)
			continue;

		for (j = 0; j < 16; j++) {
			unsigned int hw, keycode;
			u16 mask = BIT(j);
			bool pressed;

			if (!(change & mask))
				continue;

			hw = i * 16 + j;
			keycode = kpd_read_keycode(keypad, hw);
			if (!keycode)
				continue;

			/* bit is 0 when pressed */
			pressed = !(new_state[i] & mask);
			input_report_key(keypad->input_dev, keycode, pressed);
			input_sync(keypad->input_dev);
			dev_dbg(keypad->dev, "hw key %u -> %u %s\n", hw, keycode,
				pressed ? "pressed" : "released");
		}
	}

	memcpy(keypad->keymap_state, new_state, sizeof(new_state));

	return IRQ_HANDLED;
}

static int kpd_parse_dt(struct mtk_keypad *keypad)
{
	unsigned int i;
	u32 extend_type;
	int ret;

	ret = device_property_read_u32(keypad->dev, "mediatek,key-debounce-ms",
				       &keypad->key_debounce);
	if (ret)
		return dev_err_probe(keypad->dev, ret,
				     "missing mediatek,key-debounce-ms\n");

	ret = device_property_read_u32(keypad->dev, "mediatek,hw-map-num",
				       &keypad->hw_map_num);
	if (ret)
		return dev_err_probe(keypad->dev, ret,
				     "missing mediatek,hw-map-num\n");
	if (!keypad->hw_map_num || keypad->hw_map_num > KPD_NUM_KEYS)
		return dev_err_probe(keypad->dev, -EINVAL,
				     "mediatek,hw-map-num must be 1..%d\n",
				     KPD_NUM_KEYS);

	ret = device_property_read_u32_array(keypad->dev,
					     "mediatek,hw-init-map",
					     keypad->hw_init_map,
					     keypad->hw_map_num);
	if (ret)
		return dev_err_probe(keypad->dev, ret,
				     "missing mediatek,hw-init-map\n");

	keypad->use_extend_type =
		!device_property_read_u32(keypad->dev,
					  "mediatek,use-extend-type",
					  &extend_type) && extend_type;

	/* Keep the unused matrix positions silent when multi-key mode is off */
	if (!keypad->use_extend_type) {
		for (i = 17; i < KPD_NUM_KEYS; i += 9)
			keypad->hw_init_map[i] = 0;
	}

	return 0;
}

static void kpd_disable(void *data)
{
	struct mtk_keypad *keypad = data;

	writew(0, keypad->base + KP_EN);
}

static int kpd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_keypad *keypad;
	struct clk *clk;
	unsigned int i;
	int irq, ret;

	keypad = devm_kzalloc(dev, sizeof(*keypad), GFP_KERNEL);
	if (!keypad)
		return -ENOMEM;
	keypad->dev = dev;

	keypad->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(keypad->base))
		return PTR_ERR(keypad->base);

	clk = devm_clk_get_enabled(dev, "kpd");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "kpd clock\n");

	ret = kpd_parse_dt(keypad);
	if (ret)
		return ret;

	keypad->input_dev = devm_input_allocate_device(dev);
	if (!keypad->input_dev)
		return -ENOMEM;

	keypad->input_dev->name = KPD_NAME;
	keypad->input_dev->id.bustype = BUS_HOST;
	keypad->input_dev->dev.parent = dev;

	__set_bit(EV_KEY, keypad->input_dev->evbit);
	for (i = 0; i < KPD_NUM_KEYS; i++)
		if (keypad->hw_init_map[i])
			input_set_capability(keypad->input_dev, EV_KEY,
					     keypad->hw_init_map[i]);

	memset(keypad->keymap_state, 0xff, sizeof(keypad->keymap_state));

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(dev, irq, NULL, kpd_irq_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_RISING,
					dev_name(dev), keypad);
	if (ret)
		return dev_err_probe(dev, ret, "IRQ %d\n", irq);

	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = device_init_wakeup(dev, true);
		if (ret)
			return dev_err_probe(dev, ret, "wakeup init\n");
		ret = devm_pm_set_wake_irq(dev, irq);
		if (ret)
			return dev_err_probe(dev, ret, "wake IRQ\n");
	}

	writew(keypad->key_debounce & KPD_DEBOUNCE_MASK,
	       keypad->base + KP_DEBOUNCE);
	if (keypad->use_extend_type)
		writew(readw(keypad->base + KP_SEL) | KPD_DOUBLE_KEY_MASK,
		       keypad->base + KP_SEL);

	ret = devm_add_action_or_reset(dev, kpd_disable, keypad);
	if (ret)
		return ret;

	ret = input_register_device(keypad->input_dev);
	if (ret)
		return dev_err_probe(dev, ret, "register input device\n");

	writew(1, keypad->base + KP_EN);

	return 0;
}

static const struct of_device_id kpd_of_match[] = {
	{ .compatible = "mediatek,kp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, kpd_of_match);

static struct platform_driver kpd_driver = {
	.probe = kpd_probe,
	.driver = {
		.name = KPD_NAME,
		.of_match_table = kpd_of_match,
	},
};
module_platform_driver(kpd_driver);

MODULE_AUTHOR("MediaTek Inc.");
MODULE_DESCRIPTION("MediaTek MTK keypad (KPD) driver");
MODULE_LICENSE("GPL");
