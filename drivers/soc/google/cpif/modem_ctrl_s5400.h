/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Modem control header for Samsung S5400i on Google Laguna.
 *
 * Copyright (C) 2010-2021 Samsung Electronics.
 * Copyright (C) 2023-2025 Google LLC.
 */

#ifndef __MODEM_CTRL_S5400_H__
#define __MODEM_CTRL_S5400_H__

#include <linux/errno.h>
#include "modem_prj.h"

#if (IS_REACHABLE(CONFIG_PCIE_GOOGLE_LGA) && IS_ENABLED(CONFIG_SEC_MODEM_S5100)) || \
	defined(__MODEM_CTRL_S5400_IMPL)
int s5400_init_modemctl_device(struct modem_ctl *mc, struct modem_data *pdata);
void s5400_uninit_modemctl_device(struct modem_ctl *mc, struct modem_data *pdata);
void s5400_free_pcie_int(struct modem_ctl *mc);
#else
static inline int s5400_init_modemctl_device(struct modem_ctl *mc,
					     struct modem_data *pdata)
{
	return -ENODEV;
}

static inline void s5400_uninit_modemctl_device(struct modem_ctl *mc,
						struct modem_data *pdata) {}

static inline void s5400_free_pcie_int(struct modem_ctl *mc) {}
#endif

#endif /* __MODEM_CTRL_S5400_H__ */
