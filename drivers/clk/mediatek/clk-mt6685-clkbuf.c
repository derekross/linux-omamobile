// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6685 clock buffer outputs
 *
 * The MT6685 provides 13 buffered 26 MHz XO clock outputs to the
 * connectivity subsystem and other PMIC clients. The register map and
 * enable sequencing of the vendor clkbuf driver are not modelled yet:
 * this driver registers the outputs as fixed 26 MHz clocks, relying on
 * the bootloader-programmed buffer configuration.
 *
 * The output numbering follows the downstream mt6685-clkbuf DT binding:
 * 0..4 BBCK1..BBCK5, 5..10 RFCK1A..RFCK2C, 11..12 CONCK1..CONCK2.
 *
 * Copyright (c) 2026 Omamobile contributors
 */

#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#define MT6685_CLKBUF_XO_HZ	26000000
#define MT6685_CLKBUF_NUM	13

static const char * const mt6685_clkbuf_names[MT6685_CLKBUF_NUM] = {
	"xo_bbck1", "xo_bbck2", "xo_bbck3", "xo_bbck4", "xo_bbck5",
	"xo_rfck1a", "xo_rfck1b", "xo_rfck1c",
	"xo_rfck2a", "xo_rfck2b", "xo_rfck2c",
	"xo_conck1", "xo_conck2",
};

static int mt6685_clkbuf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct clk_hw *hw;
	int i;

	data = devm_kzalloc(dev, struct_size(data, hws, MT6685_CLKBUF_NUM),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	data->num = MT6685_CLKBUF_NUM;
	for (i = 0; i < MT6685_CLKBUF_NUM; i++) {
		hw = devm_clk_hw_register_fixed_rate(dev, mt6685_clkbuf_names[i],
						     NULL, 0, MT6685_CLKBUF_XO_HZ);
		if (IS_ERR(hw))
			return dev_err_probe(dev, PTR_ERR(hw),
					     "failed to register %s\n",
					     mt6685_clkbuf_names[i]);
		data->hws[i] = hw;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id mt6685_clkbuf_of_match[] = {
	{ .compatible = "mediatek,mt6685-clkbuf" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6685_clkbuf_of_match);

static struct platform_driver mt6685_clkbuf_driver = {
	.probe = mt6685_clkbuf_probe,
	.driver = {
		.name = "mt6685-clkbuf",
		.of_match_table = mt6685_clkbuf_of_match,
	},
};
module_platform_driver(mt6685_clkbuf_driver);

MODULE_DESCRIPTION("MediaTek MT6685 clock buffer outputs");
MODULE_LICENSE("GPL");
