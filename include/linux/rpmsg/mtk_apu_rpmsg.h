/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek APU tinysys rpmsg transport, ported from
 * drivers/misc/mediatek/apusys/ipi/mtk_apu_rpmsg.c
 * (Copyright (c) 2020 MediaTek Inc., GPL-2.0)
 * from Motorola Mobility kernel-kernel_device_modules-6.1, adapted to the
 * mainline rpmsg API without remoteproc.
 */
#ifndef __LINUX_RPMSG_MTK_APU_RPMSG_H
#define __LINUX_RPMSG_MTK_APU_RPMSG_H

#include <linux/platform_device.h>

typedef void (*mtk_apu_ipi_handler_t)(void *data, unsigned int len,
				      void *priv);

struct mtk_apu_rpmsg_info {
	int (*register_ipi)(struct platform_device *pdev, u32 id,
			    mtk_apu_ipi_handler_t handler, void *priv);
	void (*unregister_ipi)(struct platform_device *pdev, u32 id);
	int (*send_ipi)(struct platform_device *pdev, u32 id,
			const void *buf, unsigned int len, unsigned int wait);
	int (*power_on_off)(struct platform_device *pdev, u32 id,
			    u32 on, u32 off);
	int ns_ipi_id;
};

struct mtk_apu_rpmsg;

struct mtk_apu_rpmsg *
mtk_apu_rpmsg_start(struct platform_device *pdev,
		    struct mtk_apu_rpmsg_info *info);
void mtk_apu_rpmsg_stop(struct mtk_apu_rpmsg *arp);

#endif /* __LINUX_RPMSG_MTK_APU_RPMSG_H */
