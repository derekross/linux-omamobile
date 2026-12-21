// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 * Author: Chuan-wen Chen <chuan-wen.chen@mediatek.com>
 *
 * MT6878 CCU gate clocks. Adapted from the Motorola GPL
 * kernel-kernel_device_modules-6.1 clk-mt6878-ccu.c (tag
 * MMI-W1V35.63-38-4-1-2) to mainline clk-mtk helpers.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mediatek,mt6878-clock.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs ccu_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_CCU(_id, _name, _parent, _shift)			\
	GATE_MTK(_id, _name, _parent, &ccu_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate ccu_clks[] = {
	GATE_CCU(CLK_CCU_LARB30_CON, "ccu_larb30_con", "ccusys_ck", 0),
	GATE_CCU(CLK_CCU_AHB_CON, "ccu_ahb_con", "ccu_ahb_ck", 1),
	GATE_CCU(CLK_CCUSYS_CCU0_CON, "ccusys_ccu0_con", "ccusys_ck", 2),
	GATE_CCU(CLK_CCU2MM0_GALS_CON, "ccu2mm0_gals_con", "ccusys_ck", 4),
};

static const struct mtk_clk_desc ccu_desc = {
	.clks = ccu_clks,
	.num_clks = ARRAY_SIZE(ccu_clks),
};

static const struct of_device_id of_match_clk_mt6878_ccu[] = {
	{
		.compatible = "mediatek,mt6878-ccu",
		.data = &ccu_desc,
	}, {
		/* sentinel */
	}
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_ccu);

static struct platform_driver clk_mt6878_ccu_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-ccu",
		.of_match_table = of_match_clk_mt6878_ccu,
	},
};
module_platform_driver(clk_mt6878_ccu_drv);

MODULE_DESCRIPTION("MediaTek MT6878 CCU clocks driver");
MODULE_LICENSE("GPL");
