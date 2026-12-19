// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU (APUSYS) initial port module.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0)
 * drivers/misc/mediatek/apusys/ (Copyright (c) 2019-2022 MediaTek Inc.).
 * The vendor stack is split into many interacting drivers registered from
 * apusys_core.c; this initial port registers the four foundations in
 * dependency order: APU top, APU IOMMU, RV33 controller/mailbox/rpmsg and
 * MDLA controller.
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
	ret = mtk_apu_iommu_init();
	if (ret)
		goto err_top;
	ret = mtk_apu_rv_init();
	if (ret)
		goto err_iommu;
	ret = mtk_mdla_init();
	if (ret)
		goto err_rv;

	pr_info("mtk_apusys: initial MT6878 APU/MDLA port loaded\n");
	return 0;

err_rv:
	mtk_apu_rv_exit();
err_iommu:
	mtk_apu_iommu_exit();
err_top:
	mtk_apu_top_exit();
	return ret;
}

static void __exit mtk_apusys_exit(void)
{
	mtk_mdla_exit();
	mtk_apu_rv_exit();
	mtk_apu_iommu_exit();
	mtk_apu_top_exit();
}

module_init(mtk_apusys_init);
module_exit(mtk_apusys_exit);

MODULE_DESCRIPTION("MediaTek MT6878 APU (APUSYS) initial port");
MODULE_LICENSE("GPL");
