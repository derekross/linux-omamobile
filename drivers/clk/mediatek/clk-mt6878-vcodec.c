// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 * Author: Chuan-wen Chen <chuan-wen.chen@mediatek.com>
 *
 * MT6878 VDEC/VENC gate clocks. Adapted from the Motorola GPL
 * kernel-kernel_device_modules-6.1 clk-mt6878-vcodec.c (tag
 * MMI-W1V35.63-38-4-1-2) to the mainline clk-mtk gate helpers and the
 * parent clock names of the mainline MT6878 topckgen driver.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mediatek,mt6878-clock.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs vde20_cg_regs = {
	.set_ofs = 0x0,
	.clr_ofs = 0x4,
	.sta_ofs = 0x0,
};

static const struct mtk_gate_regs vde21_cg_regs = {
	.set_ofs = 0x8,
	.clr_ofs = 0xc,
	.sta_ofs = 0x8,
};

#define GATE_VDE20(_id, _name, _parent, _shift)			\
	GATE_MTK(_id, _name, _parent, &vde20_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_setclr_inv)

#define GATE_VDE21(_id, _name, _parent, _shift)			\
	GATE_MTK(_id, _name, _parent, &vde21_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_setclr_inv)

static const struct mtk_gate vde2_clks[] = {
	/* VDE20 */
	GATE_VDE20(CLK_VDE2_VDEC_CKEN, "vde2_vdec_cken", "vdec_ck", 0),
	GATE_VDE20(CLK_VDE2_VDEC_ACTIVE, "vde2_vdec_active", "vdec_ck", 4),
	/* VDE21 */
	GATE_VDE21(CLK_VDE2_LARB_CKEN, "vde2_larb_cken", "vdec_ck", 0),
};

static const struct mtk_clk_desc vde2_desc = {
	.clks = vde2_clks,
	.num_clks = ARRAY_SIZE(vde2_clks),
};

static const struct mtk_gate_regs ven1_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_VEN1(_id, _name, _parent, _shift)			\
	GATE_MTK(_id, _name, _parent, &ven1_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_setclr_inv)

static const struct mtk_gate ven1_clks[] = {
	GATE_VEN1(CLK_VEN1_CKE0_LARB, "ven1_larb", "venc_ck", 0),
	GATE_VEN1(CLK_VEN1_CKE1_VENC, "ven1_venc", "venc_ck", 4),
	GATE_VEN1(CLK_VEN1_CKE2_JPGENC, "ven1_jpgenc", "venc_ck", 8),
	GATE_VEN1(CLK_VEN1_CKE5_GALS, "ven1_gals", "venc_ck", 28),
};

static const struct mtk_clk_desc ven1_desc = {
	.clks = ven1_clks,
	.num_clks = ARRAY_SIZE(ven1_clks),
};

static const struct of_device_id of_match_clk_mt6878_vcodec[] = {
	{
		.compatible = "mediatek,mt6878-vdecsys",
		.data = &vde2_desc,
	}, {
		.compatible = "mediatek,mt6878-vencsys",
		.data = &ven1_desc,
	}, {
		/* sentinel */
	}
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_vcodec);

static struct platform_driver clk_mt6878_vcodec_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-vcodec",
		.of_match_table = of_match_clk_mt6878_vcodec,
	},
};
module_platform_driver(clk_mt6878_vcodec_drv);

MODULE_DESCRIPTION("MediaTek MT6878 Video Codec clocks driver");
MODULE_LICENSE("GPL");
