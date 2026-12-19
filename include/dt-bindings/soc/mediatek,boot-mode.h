/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) 2019 MediaTek Inc.
 *
 * Boot mode values written to the MT6878 watchdog reboot-mode register.
 * Taken from the Motorola GPL kernel-kernel_device_modules-6.1 tree
 * (tag MMI-W1VDS36H.50-38-10, arch/arm64/boot/include/dt-bindings/soc/
 * mediatek,boot-mode.h) and the stock mt6878.dts reboot-mode node.
 */
#ifndef __MEDIATEK_BOOT_MODE_H
#define __MEDIATEK_BOOT_MODE_H

#define BOOT_CHARGER	1
#define BOOT_RECOVERY	2
#define BOOT_BOOTLOADER	3
#define BOOT_DM_VERITY	4
#define BOOT_KPOC	5
#define BOOT_DDR_RSVD	6
#define BOOT_META	7
#define BOOT_RPMBPK	8

#endif
