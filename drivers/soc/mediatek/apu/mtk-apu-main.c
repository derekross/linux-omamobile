// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU (APUSYS) initial port module.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0)
 * drivers/misc/mediatek/apusys/ (Copyright (c) 2019-2022 MediaTek Inc.).
 * The vendor stack is split into many interacting drivers registered from
 * apusys_core.c; this initial port registers the three foundations in
 * dependency order: APU top, RV33 controller/mailbox/rpmsg and MDLA
 * controller. The APU IOMMU node is owned by mainline mtk_iommu
 * (mediatek,mt6878-apu-iommu) in the integration branch.
 */
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>

#include "mtk-apu.h"

static int __init mtk_apusys_init(void)
{
	int ret;

	ret = mtk_apu_top_init();
	if (ret)
		return ret;
	ret = mtk_apu_rv_init();
	if (ret)
		goto err_top;
	ret = mtk_apu_mdw_rpmsg_register();
	if (ret)
		goto err_rv;
	ret = mtk_mdla_init();
	if (ret)
		goto err_mdw;

	pr_info("mtk_apusys: MT6878 APU/MDLA stack loaded\n");
	return 0;

err_mdw:
	mtk_apu_mdw_rpmsg_unregister();
err_rv:
	mtk_apu_rv_exit();
err_top:
	mtk_apu_top_exit();
	return ret;
}

static void __exit mtk_apusys_exit(void)
{
	mtk_mdla_exit();
	mtk_apu_mdw_rpmsg_unregister();
	mtk_apu_rv_exit();
	mtk_apu_top_exit();
}

module_init(mtk_apusys_init);
module_exit(mtk_apusys_exit);

MODULE_DESCRIPTION("MediaTek MT6878 APU (APUSYS) initial port");
MODULE_LICENSE("GPL");
