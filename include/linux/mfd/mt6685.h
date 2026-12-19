/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6685 clock-buffer / RTC companion PMIC
 *
 * Copyright (c) 2026 Jan Benedikt <karagos01@gmail.com>
 */

#ifndef __MFD_MT6685_H
#define __MFD_MT6685_H

#include <linux/kconfig.h>
#include <linux/types.h>

/*
 * Audio 26 MHz DCXO buffer control. The MT6369 codec downlink needs this
 * buffer running to clock its sigma-delta DAC.
 *
 * The helpers are provided by the MT6685 SPMI MFD driver. When that driver
 * is not enabled the codec still works for register access, but the DCXO
 * stays as the bootloader left it, so the inline stubs below keep the codec
 * buildable and document the dependency.
 */
#if IS_REACHABLE(CONFIG_MFD_MT6685)
void mt6685_set_dcxo(bool enable);
void mt6685_set_dcxo_mode(u8 mode);
#else
static inline void mt6685_set_dcxo(bool enable) { }
static inline void mt6685_set_dcxo_mode(u8 mode) { }
#endif

#endif /* __MFD_MT6685_H */
