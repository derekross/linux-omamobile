/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PCIe modem control header for Samsung S5400i on Google Laguna.
 *
 * Copyright (C) 2019 Samsung Electronics.
 * Copyright (C) 2023-2025 Google LLC.
 */

#ifndef __S51XX_PCIE_S5400_H__
#define __S51XX_PCIE_S5400_H__

#include <linux/errno.h>
#include <linux/types.h>
#include "cpif_pcie_shim.h"

#define S5400_DEFAULT_MSI_VEC_NUM	2

struct modem_ctl;
struct pci_dev;
struct pci_saved_state;

struct s5400_pcie {
	int pcie_channel_num;
	struct pci_dev *pdev;
	int irq_num_base;
	void __iomem *doorbell_addr;
	u64 dbaddr_base;

	u32 link_status;

	struct cpif_pcie_register_event pcie_event;
	struct pci_saved_state *pci_saved_configs;
	struct pci_saved_state *first_pci_saved_configs;

	bool l1ss_force;
	bool l11_enable;
	bool l12_enable;
};

#if (IS_REACHABLE(CONFIG_PCIE_GOOGLE_LGA) && IS_ENABLED(CONFIG_LINK_DEVICE_PCIE)) || \
	defined(__S51XX_PCIE_S5400_IMPL)
int s5400_pcie_init(struct modem_ctl *mc);
int s5400_pcie_request_msi_int(struct pci_dev *pdev, int int_num,
			       bool use_exclusive_irq);
int s5400_pcie_send_doorbell_int(struct pci_dev *pdev, int int_num);
void s5400_first_save_status(struct pci_dev *pdev);
void s5400_pcie_save_state(struct pci_dev *pdev);
void s5400_pcie_restore_state(struct pci_dev *pdev, bool boot_on);
void s5400_pcie_l1ss_ctrl(int enable, struct s5400_pcie *s5400_pcie);
void s5400_print_msi_register(struct pci_dev *pdev);
int s5400_setup_iommu_mapping(struct modem_ctl *mc, bool boot_on);
int s5400_reset_iommu_mapping(struct modem_ctl *mc);
#else
static inline int s5400_pcie_init(struct modem_ctl *mc)
{
	return -ENODEV;
}

static inline int s5400_pcie_request_msi_int(struct pci_dev *pdev, int int_num,
					     bool use_exclusive_irq)
{
	return -ENODEV;
}

static inline int s5400_pcie_send_doorbell_int(struct pci_dev *pdev, int int_num)
{
	return -ENODEV;
}

static inline void s5400_first_save_status(struct pci_dev *pdev) {}
static inline void s5400_pcie_save_state(struct pci_dev *pdev) {}
static inline void s5400_pcie_restore_state(struct pci_dev *pdev, bool boot_on) {}
static inline void s5400_pcie_l1ss_ctrl(int enable, struct s5400_pcie *s5400_pcie) {}
static inline void s5400_print_msi_register(struct pci_dev *pdev) {}

static inline int s5400_setup_iommu_mapping(struct modem_ctl *mc, bool boot_on)
{
	return 0;
}

static inline int s5400_reset_iommu_mapping(struct modem_ctl *mc)
{
	return 0;
}
#endif

#endif /* __S51XX_PCIE_S5400_H__ */
