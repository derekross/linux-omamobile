// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2023 MediaTek Inc.
 * Author: Chuan-wen Chen <chuan-wen.chen@mediatek.com>
 *
 * MT6878 MDP/MML gate clocks. Adapted from the Motorola GPL
 * kernel-kernel_device_modules-6.1 clk-mt6878-mdpsys.c (tag
 * MMI-W1V35.63-38-4-1-2) to mainline clk-mtk helpers.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mediatek,mt6878-clock.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs mdp_cg_regs = {
	.set_ofs = 0x104,
	.clr_ofs = 0x108,
	.sta_ofs = 0x100,
};

#define GATE_MDP(_id, _name, _parent, _shift)			\
	GATE_MTK(_id, _name, _parent, &mdp_cg_regs, _shift,	\
		 &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mdp_clks[] = {
	GATE_MDP(CLK_MDP_MUTEX0, "mdp_mutex0", "disp0_ck", 0),
	GATE_MDP(CLK_MDP_APB_BUS, "mdp_apb_bus", "disp0_ck", 1),
	GATE_MDP(CLK_MDP_SMI0, "mdp_smi0", "disp0_ck", 2),
	GATE_MDP(CLK_MDP_RDMA0, "mdp_rdma0", "disp0_ck", 3),
	GATE_MDP(CLK_MDP_HDR0, "mdp_hdr0", "disp0_ck", 5),
	GATE_MDP(CLK_MDP_AAL0, "mdp_aal0", "disp0_ck", 6),
	GATE_MDP(CLK_MDP_RSZ0, "mdp_rsz0", "disp0_ck", 7),
	GATE_MDP(CLK_MDP_TDSHP0, "mdp_tdshp0", "disp0_ck", 8),
	GATE_MDP(CLK_MDP_WROT0, "mdp_wrot0", "disp0_ck", 10),
	GATE_MDP(CLK_MDP_RDMA1, "mdp_rdma1", "disp0_ck", 15),
	GATE_MDP(CLK_MDP_RSZ1, "mdp_rsz1", "disp0_ck", 19),
	GATE_MDP(CLK_MDP_WROT1, "mdp_wrot1", "disp0_ck", 22),
};

static const struct mtk_clk_desc mdp_desc = {
	.clks = mdp_clks,
	.num_clks = ARRAY_SIZE(mdp_clks),
};

static const struct of_device_id of_match_clk_mt6878_mdpsys[] = {
	{
		.compatible = "mediatek,mt6878-mdpsys",
		.data = &mdp_desc,
	}, {
		/* sentinel */
	}
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6878_mdpsys);

static struct platform_driver clk_mt6878_mdpsys_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6878-mdpsys",
		.of_match_table = of_match_clk_mt6878_mdpsys,
	},
};
module_platform_driver(clk_mt6878_mdpsys_drv);

MODULE_DESCRIPTION("MediaTek MT6878 MDP/MML clocks driver");
MODULE_LICENSE("GPL");
