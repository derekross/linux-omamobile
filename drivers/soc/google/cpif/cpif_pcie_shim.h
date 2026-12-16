/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google SoC PCIe shim definitions for Laguna (S5400i) CPIF.
 *
 * Copyright (C) 2023-2025 Google LLC.
 */

#ifndef __CPIF_PCIE_SHIM_H__
#define __CPIF_PCIE_SHIM_H__

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/pcie_google_if.h>
#include <linux/types.h>

struct modem_ctl;
struct pci_dev;

enum cpif_pcie_event {
	PCIE_EVENT_INVALID = 0,
	PCIE_EVENT_LINKDOWN = BIT(0),
	PCIE_EVENT_CPL_TIMEOUT = BIT(5),
	PCIE_EVENT_LINKDOWN_RECOVERY_FAIL = BIT(6),
};

enum cpif_pcie_trigger {
	PCIE_TRIGGER_CALLBACK,
	PCIE_TRIGGER_COMPLETION,
};

struct cpif_pcie_notify {
	enum cpif_pcie_event event;
	void *user;
	void *data;
	u32 options;
};

struct cpif_pcie_register_event {
	u32 events;
	struct pci_dev *user;
	enum cpif_pcie_trigger mode;
	void (*callback)(struct cpif_pcie_notify *notify);
	struct cpif_pcie_notify notify;
	struct completion *completion;
	u32 options;
};

#if IS_REACHABLE(CONFIG_PCIE_GOOGLE_LGA) || defined(__CPIF_PCIE_GOOGLE_IMPL)
int cpif_google_pcie_register_event(struct cpif_pcie_register_event *reg);
int cpif_google_pcie_deregister_event(struct cpif_pcie_register_event *reg);
int cpif_google_pcie_l1ss_ctrl(int aspm_state, int ch_num);
void cpif_google_pcie_check_pending_msi(struct modem_ctl *mc);
#else
static inline int cpif_google_pcie_register_event(struct cpif_pcie_register_event *reg)
{
	return -ENODEV;
}

static inline int cpif_google_pcie_deregister_event(struct cpif_pcie_register_event *reg)
{
	return -ENODEV;
}

static inline int cpif_google_pcie_l1ss_ctrl(int aspm_state, int ch_num)
{
	return -ENODEV;
}

static inline void cpif_google_pcie_check_pending_msi(struct modem_ctl *mc) {}
#endif

static inline bool pcie_is_sysmmu_enabled(int ch_num)
{
	return false;
}

static inline void cpif_iommu_tlb_invalidate_all(struct modem_ctl *mc) {}

static inline int cpif_iommu_map(unsigned long iova, phys_addr_t paddr,
				 size_t size, int prot, struct modem_ctl *mc)
{
	return 0;
}

static inline size_t cpif_iommu_unmap(unsigned long iova, size_t size,
				      struct modem_ctl *mc)
{
	return 0;
}

#endif /* __CPIF_PCIE_SHIM_H__ */
