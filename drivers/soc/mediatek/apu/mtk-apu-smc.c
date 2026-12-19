// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU secure monitor helpers.
 *
 * SMC call convention and operation numbers from Motorola Mobility
 * kernel-kernel_device_modules-6.1 (GPL-2.0), files
 * drivers/misc/mediatek/apusys/include/apusys_secure.h and
 * drivers/misc/mediatek/apusys/apusys_rv/2.0/mt6878_plat.c
 * (Copyright (c) 2020-2022 MediaTek Inc.).
 */
#include <linux/arm-smccc.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#include "mtk-apu.h"

int mtk_apu_smc(unsigned int op, unsigned int arg, int *raw_ret)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_APUSYS_CONTROL, op, arg, 0, 0, 0, 0, 0, &res);
	if (raw_ret)
		*raw_ret = (int)res.a0;

	return (int)res.a0;
}

int mtk_apu_rv_smc(struct mtk_apu_dev *apu, unsigned int op,
		   unsigned int arg, bool quiet)
{
	int ret = mtk_apu_smc(op, arg, NULL);

	if (ret < 0 && !quiet)
		dev_warn_ratelimited(apu->dev,
				     "APUSYS SMC op %u arg %u returned %d\n",
				     op, arg, ret);

	return ret;
}
