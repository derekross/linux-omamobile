// SPDX-License-Identifier: GPL-2.0-only
/*
 * PCIe endpoint driver for Samsung S5400i on Google Laguna.
 *
 * Copyright (C) 2019 Samsung Electronics.
 * Copyright (C) 2023-2025 Google LLC.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-map-ops.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/pcie_google_if.h>
#include <linux/shm_ipc.h>
#include <linux/slab.h>

#include "modem_prj.h"
#include "modem_utils.h"
#include "modem_ctrl.h"
#include "modem_ctrl_s5400.h"
#include "s51xx_pcie.h"
#define __S51XX_PCIE_S5400_IMPL
#include "s51xx_pcie_s5400.h"

#define PCIE_ACK_F_ASPM_CONTROL		0x70c
#define PCIE_L1_ENTRANCE_LATENCY	(0x7 << 27)
#define PCIE_L1_ENTRANCE_LATENCY_64US	(0x7 << 27)

static void s5400_pcie_chk_ep_conf(struct pci_dev *pdev)
{
	u32 val1, val2, val3, val4;
	int i;

	for (i = 0x0; i < 0x50; i += 0x10) {
		pci_read_config_dword(pdev, i, &val1);
		pci_read_config_dword(pdev, i + 0x4, &val2);
		pci_read_config_dword(pdev, i + 0x8, &val3);
		pci_read_config_dword(pdev, i + 0xc, &val4);
		dev_dbg(&pdev->dev, "0x%02x:  %08x  %08x  %08x  %08x\n",
			i, val1, val2, val3, val4);
	}
}

int s5400_pcie_send_doorbell_int(struct pci_dev *pdev, int int_num)
{
	struct s5400_pcie *s5400_pcie = pci_get_drvdata(pdev);
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	u32 reg, count = 0;
	int cnt = 0;
	u16 cmd;

	if (!s5400_pcie || s5400_pcie->link_status == 0) {
		mif_err_limited("Can't send Interrupt(not enabled)!!!\n");
		return -EAGAIN;
	}

	if (google_pcie_is_cpl_timeout(s5400_pcie->pcie_channel_num)) {
		mif_err_limited("Can't send Interrupt(cto_retry_cnt: %d)!!!\n",
				mc->pcie_cto_retry_cnt);
		return 0;
	}

	if (google_pcie_link_status(s5400_pcie->pcie_channel_num) == 0) {
		mif_err_limited("Can't send Interrupt(not linked)!!!\n");
		goto check_cpl_timeout;
	}

	pci_read_config_word(pdev, PCI_COMMAND, &cmd);
	if ((cmd & PCI_COMMAND_MEMORY) == 0 ||
	    (cmd & PCI_COMMAND_MASTER) == 0 || cmd == 0xffff) {
		mif_err_limited("Can't send Interrupt(not setted bme_en, 0x%04x)!!!\n", cmd);

		do {
			cnt++;
			pci_set_master(pdev);

			pci_read_config_word(pdev, PCI_COMMAND, &cmd);
			mif_info("cmd reg = 0x%04x\n", cmd);

			cmd |= PCI_COMMAND_MEMORY;
			pci_write_config_word(pdev, PCI_COMMAND, cmd);

			pci_read_config_word(pdev, PCI_COMMAND, &cmd);
			mif_info("cmd reg = 0x%04x\n", cmd);

			if ((cmd & PCI_COMMAND_MEMORY) &&
			    (cmd & PCI_COMMAND_MASTER) && cmd != 0xffff)
				break;
		} while (cnt < 10);

		if (cnt >= 10) {
			mif_err_limited("BME is not set(cnt=%d)\n", cnt);
			google_pcie_dump_debug(s5400_pcie->pcie_channel_num);
			goto check_cpl_timeout;
		}
	}

send_doorbell_again:
	iowrite32(int_num, s5400_pcie->doorbell_addr);
	reg = ioread32(s5400_pcie->doorbell_addr);

	if (reg == 0xffffffff) {
		count++;
		if (count < 100) {
			if (!in_interrupt()) {
				udelay(1000);
			} else {
				mif_err_limited("Can't send doorbell in interrupt mode (0x%08X)\n",
						reg);
				return 0;
			}

			goto send_doorbell_again;
		}
		mif_err("[Need to CHECK] Can't send doorbell int (0x%x)\n", reg);
		pci_read_config_dword(pdev, PCI_BASE_ADDRESS_0, &reg);
		mif_err("Check BAR0 register : %#x\n", reg);
		google_pcie_dump_debug(s5400_pcie->pcie_channel_num);

		goto check_cpl_timeout;
	}

	return 0;

check_cpl_timeout:
	if (google_pcie_is_cpl_timeout(s5400_pcie->pcie_channel_num) ||
	    google_pcie_is_link_down(s5400_pcie->pcie_channel_num))
		mif_err_limited("Can't send irq (link_down: %d, cto: %d)\n",
				mc->pcie_linkdown_retry_cnt, mc->pcie_cto_retry_cnt);

	return 0;
}

void s5400_first_save_status(struct pci_dev *pdev)
{
	struct s5400_pcie *s5400_pcie = pci_get_drvdata(pdev);

	if (google_pcie_link_status(s5400_pcie->pcie_channel_num) == 0) {
		mif_err("It's not Linked - Ignore saving the s5400\n");
		return;
	}

	pci_save_state(pdev);
	s5400_pcie->first_pci_saved_configs = pci_store_saved_state(pdev);
	if (!s5400_pcie->first_pci_saved_configs)
		mif_err("MSI-DBG: s5400 first_pci_saved_configs is NULL\n");
	else
		mif_info("first s5400 config status save: done\n");
}

void s5400_pcie_save_state(struct pci_dev *pdev)
{
	struct s5400_pcie *s5400_pcie = pci_get_drvdata(pdev);

	dev_dbg(&pdev->dev, "[%s]\n", __func__);

	if (google_pcie_link_status(s5400_pcie->pcie_channel_num) == 0) {
		mif_err("It's not Linked - Ignore save state!!!\n");
		return;
	}

	s5400_pcie_l1ss_ctrl(0, s5400_pcie);

	pci_clear_master(pdev);

	kfree(s5400_pcie->pci_saved_configs);

	pci_save_state(pdev);
	s5400_pcie->pci_saved_configs = pci_store_saved_state(pdev);

	s5400_pcie_chk_ep_conf(pdev);

	s5400_pcie->link_status = 0;

	pci_disable_device(pdev);

	pci_wake_from_d3(pdev, false);
	if (pci_set_power_state(pdev, PCI_D3hot))
		mif_err("Can't set D3 state!!!!\n");
}

void s5400_pcie_restore_state(struct pci_dev *pdev, bool boot_on)
{
	struct s5400_pcie *s5400_pcie = pci_get_drvdata(pdev);
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	int ret;

	dev_dbg(&pdev->dev, "[%s]\n", __func__);

	if (google_pcie_link_status(s5400_pcie->pcie_channel_num) == 0) {
		mif_err("It's not Linked - Ignore restore state!!!\n");
		return;
	}

	if (pci_set_power_state(pdev, PCI_D0))
		mif_err("Can't set D0 state!!!!\n");

	if (!s5400_pcie->pci_saved_configs &&
	    !s5400_pcie->first_pci_saved_configs)
		dev_err(&pdev->dev, "[%s] s5400 pcie saved configs is NULL\n", __func__);

	if (boot_on || !s5400_pcie->pci_saved_configs)
		pci_load_saved_state(pdev, s5400_pcie->first_pci_saved_configs);
	else
		pci_load_saved_state(pdev, s5400_pcie->pci_saved_configs);
	pci_restore_state(pdev);

	pci_enable_wake(pdev, PCI_D0, 0);

	ret = pci_enable_device(pdev);
	if (ret)
		mif_err("Can't enable PCIe Device after linkup!\n");

	dev_dbg(&pdev->dev, "[%s] PCIe RC bme bit setting\n", __func__);
	pci_set_master(pdev);

	s5400_pcie_chk_ep_conf(pdev);

	if (mc->l1ss_disable)
		s5400_pcie_l1ss_ctrl(0, s5400_pcie);
	else
		s5400_pcie_l1ss_ctrl(1, s5400_pcie);

	s5400_pcie->link_status = 1;
}

void s5400_pcie_l1ss_ctrl(int enable, struct s5400_pcie *s5400_pcie)
{
	int aspm_state = 0;
	u32 val;

	if (enable) {
		if (s5400_pcie->l1ss_force) {
			aspm_state = PCIE_LINK_STATE_L1;
			if (s5400_pcie->l11_enable)
				aspm_state |= PCIE_LINK_STATE_L1_1;
			if (s5400_pcie->l12_enable)
				aspm_state |= PCIE_LINK_STATE_L1_2;
			dev_dbg(&s5400_pcie->pdev->dev,
				"force l1ss_enable=%#x\n", aspm_state);
		} else {
			aspm_state = PCIE_LINK_STATE_L1 | PCIE_LINK_STATE_CLKPM |
				     PCIE_LINK_STATE_L1_2;
		}
		pci_read_config_dword(s5400_pcie->pdev,
				      PCIE_ACK_F_ASPM_CONTROL, &val);
		val &= ~PCIE_L1_ENTRANCE_LATENCY;
		val |= PCIE_L1_ENTRANCE_LATENCY_64US;
		pci_write_config_dword(s5400_pcie->pdev,
				       PCIE_ACK_F_ASPM_CONTROL, val);
	}

	cpif_google_pcie_l1ss_ctrl(aspm_state, s5400_pcie->pcie_channel_num);
}

int s5400_pcie_request_msi_int(struct pci_dev *pdev, int int_num,
			       bool use_exclusive_irq)
{
	struct irq_affinity irq_affinity = {
		.pre_vectors = S5400_DEFAULT_MSI_VEC_NUM,
		.post_vectors = 0,
	};
	struct irq_affinity *irq_affinity_ptr = NULL;
	unsigned int flags = PCI_IRQ_MSI;
	int err;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
	if (use_exclusive_irq) {
		irq_affinity_ptr = &irq_affinity;
		flags |= PCI_IRQ_AFFINITY;
	}
#else
	(void)use_exclusive_irq;
#endif

	if (int_num > MAX_MSI_NUM) {
		mif_err("Too many MSI interrupts are requested(<=16)!!!\n");
		return -EFAULT;
	}

	err = pci_alloc_irq_vectors_affinity(pdev, int_num, int_num,
					     flags, irq_affinity_ptr);
	if (err < int_num) {
		mif_err("Can't get msi IRQ!!!!! err %d\n", err);
		return -EFAULT;
	}

	return pdev->irq;
}

#if IS_ENABLED(CONFIG_ARM_SMMU_V3)
int s5400_setup_iommu_mapping(struct modem_ctl *mc, bool boot_on)
{
	struct iommu_domain *domain;
	unsigned long long phys_addr;
	u32 size, id, aoc_addr;
	int rc, prot;
	int atu_entry = 0;

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct pktproc_adaptor *ppa = &mld->pktproc;
#endif

	if (!mc->s51xx_pdev || mc->variant != MODEM_SEC_5400)
		return 0;

	domain = iommu_get_domain_for_dev(&mc->s51xx_pdev->dev);
	if (!domain) {
		mif_err("no IOMMU domain for s5400_pdev\n");
		return -ENODEV;
	}

	for (id = 0; id < MAX_CP_SHMEM; id++) {
		phys_addr = cp_shmem_get_base(mc->mdm_data->cp_num, id);
		size = cp_shmem_get_size(mc->mdm_data->cp_num, id);
		if (!phys_addr)
			continue;

		/* Skip MSI region after BL2 stage to receive interrupts */
		if (!boot_on && id == SHMEM_MSI)
			continue;

		/*
		 * Skip GNSS_FW ATU mapping during boot, since we only have
		 * limited ATU entries. GNSS is loaded after modem boot.
		 */
		if (boot_on && id == SHMEM_GNSS_FW)
			continue;

		/* AoC SRAM needs an inbound ATU entry rather than IOMMU map */
		if (id == SHMEM_VSS) {
			if (of_property_read_u32(mc->dev->of_node,
						 "pci_aoc_addr", &aoc_addr)) {
				mif_err("CP AoC base address is not defined in dts!\n");
				continue;
			}
			rc = google_pcie_inbound_atu_cfg(mc->pcie_ch_num, aoc_addr,
							 phys_addr, size, atu_entry++);
			if (rc)
				mif_err("RC ATU mapping failed for %#x -> %#llx (rc: %d)\n",
					aoc_addr, phys_addr, rc);
			continue;
		}

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
		if (pcie_is_sysmmu_enabled(mc->pcie_ch_num) && id == SHMEM_PKTPROC)
			size = ppa->buff_rgn_offset;
#endif
		if (iommu_iova_to_phys(domain, phys_addr)) {
			mif_info("Region %#llx (sz: %#x) already mapped!\n",
				 phys_addr, size);
			continue;
		}

		if (dev_is_dma_coherent(&mc->s51xx_pdev->dev))
			prot = IOMMU_READ | IOMMU_WRITE | IOMMU_CACHE;
		else
			prot = IOMMU_READ | IOMMU_WRITE;

		rc = iommu_map(domain, phys_addr, phys_addr, size, prot, GFP_KERNEL);
		if (rc) {
			mif_err("iommu_map failed for %#llx (sz: %#x, rc: %d)\n",
				phys_addr, size, rc);
			return rc;
		}
	}

	return 0;
}

int s5400_reset_iommu_mapping(struct modem_ctl *mc)
{
	struct iommu_domain *domain;
	unsigned long long phys_addr;
	u32 size, id;
	size_t rc;

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct pktproc_adaptor *ppa = &mld->pktproc;
#endif

	if (!mc->s51xx_pdev || mc->variant != MODEM_SEC_5400)
		return 0;

	domain = iommu_get_domain_for_dev(&mc->s51xx_pdev->dev);
	if (!domain)
		return 0;

	for (id = 0; id < MAX_CP_SHMEM; id++) {
		phys_addr = cp_shmem_get_base(mc->mdm_data->cp_num, id);
		size = cp_shmem_get_size(mc->mdm_data->cp_num, id);

		if (!phys_addr || id == SHMEM_VSS)
			continue;

		if (!iommu_iova_to_phys(domain, phys_addr))
			continue;

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
		if (pcie_is_sysmmu_enabled(mc->pcie_ch_num) && id == SHMEM_PKTPROC)
			size = ppa->buff_rgn_offset;
#endif
		rc = iommu_unmap(domain, phys_addr, size);
		if (rc != size)
			mif_err("iommu_unmap failed: %#llx, sz:%#x, rc:%#zx\n",
				phys_addr, size, rc);
	}

	return 0;
}
#else
int s5400_setup_iommu_mapping(struct modem_ctl *mc, bool boot_on)
{
	return 0;
}

int s5400_reset_iommu_mapping(struct modem_ctl *mc)
{
	return 0;
}
#endif

static void s5400_pcie_event_cb(struct cpif_pcie_notify *noti)
{
	struct pci_dev *pdev = noti->user;
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	enum cpif_pcie_event event = noti->event;

	mif_err("0x%X pcie event received!\n", event);

	if (event & PCIE_EVENT_LINKDOWN) {
		if (!mc->pcie_powered_on) {
			mif_info("skip cp crash during dislink sequence\n");
			return;
		}

		mif_err("s5400 LINK_DOWN notification callback function!!!\n");
		mif_err("LINK_DOWN: a=%d c=%d\n", mc->pcie_linkdown_retry_cnt_all++,
			mc->pcie_linkdown_retry_cnt);

		if (mc->pcie_linkdown_retry_cnt++ < 10) {
			mif_err("[%d] retry pcie poweron !!!\n", mc->pcie_linkdown_retry_cnt);
			queue_work_on(2, mc->wakeup_wq, &mc->wakeup_work);
		} else {
			mif_err("[%d] force crash !!!\n", mc->pcie_linkdown_retry_cnt);
			google_pcie_dump_debug(mc->pcie_ch_num);
			s5100_force_crash_exit_ext(CRASH_REASON_PCIE_LINKDOWN_ERROR);
		}
	} else if (event & PCIE_EVENT_CPL_TIMEOUT) {
		mif_err("s5400 CPL_TIMEOUT notification callback function!!!\n");
		mif_err("CPL: a=%d c=%d\n", mc->pcie_cto_retry_cnt_all++, mc->pcie_cto_retry_cnt);

		if (mc->pcie_cto_retry_cnt++ < 10) {
			mif_err("[%d] retry pcie poweron !!!\n", mc->pcie_cto_retry_cnt);
			queue_work_on(2, mc->wakeup_wq, &mc->wakeup_work);
		} else {
			mif_err("[%d] force crash !!!\n", mc->pcie_cto_retry_cnt);
			google_pcie_dump_debug(mc->pcie_ch_num);
			s5100_force_crash_exit_ext(CRASH_REASON_PCIE_CPL_TIMEOUT_ERROR);
		}
	} else if (event & PCIE_EVENT_LINKDOWN_RECOVERY_FAIL) {
		mif_err("Link Down recovery fail force crash !!!\n");
		s5100_force_crash_exit_ext(CRASH_REASON_PCIE_LINKDOWN_RECOVERY_FAILURE);
	}
}

static ssize_t l1ss_force_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct s5400_pcie *s5400_pcie = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", s5400_pcie->l1ss_force);
}

static ssize_t l1ss_force_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct s5400_pcie *s5400_pcie = dev_get_drvdata(dev);
	int ret;

	if (!buf)
		return -EINVAL;

	ret = kstrtobool(buf, &s5400_pcie->l1ss_force);
	if (ret < 0)
		return ret;

	return count;
}

static DEVICE_ATTR_RW(l1ss_force);

static ssize_t l11_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct s5400_pcie *s5400_pcie = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", s5400_pcie->l11_enable);
}

static ssize_t l11_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct s5400_pcie *s5400_pcie = dev_get_drvdata(dev);
	int ret;

	if (!buf)
		return -EINVAL;

	ret = kstrtobool(buf, &s5400_pcie->l11_enable);
	if (ret < 0)
		return ret;

	return count;
}

static DEVICE_ATTR_RW(l11_enable);

static ssize_t l12_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct s5400_pcie *s5400_pcie = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", s5400_pcie->l12_enable);
}

static ssize_t l12_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct s5400_pcie *s5400_pcie = dev_get_drvdata(dev);
	int ret;

	if (!buf)
		return -EINVAL;

	ret = kstrtobool(buf, &s5400_pcie->l12_enable);
	if (ret < 0)
		return ret;

	return count;
}

static DEVICE_ATTR_RW(l12_enable);

static struct attribute *s5400_l1ss_attrs[] = {
	&dev_attr_l1ss_force.attr,
	&dev_attr_l11_enable.attr,
	&dev_attr_l12_enable.attr,
	NULL,
};

static const struct attribute_group s5400_l1ss_group = {
	.attrs = s5400_l1ss_attrs,
	.name = "l1ss",
};

static int s5400_pcie_probe(struct pci_dev *pdev, const struct pci_device_id *ent)
{
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);
	struct s5400_pcie *s5400_pcie;
	struct device *dev = &pdev->dev;
	resource_size_t db_len;
	struct resource *bar0;
	int ret;

	if (pci_is_bridge(pdev))
		return -ENODEV;

	dev_info(dev, "%s EP driver Probe(%s), chNum: %d\n",
		 driver->name, __func__, mc->pcie_ch_num);

	s5400_pcie = devm_kzalloc(dev, sizeof(*s5400_pcie), GFP_KERNEL);
	if (!s5400_pcie)
		return -ENOMEM;

	s5400_pcie->pdev = pdev;
	s5400_pcie->irq_num_base = pdev->irq;
	s5400_pcie->link_status = 1;
	s5400_pcie->pcie_channel_num = mc->pcie_ch_num;
	pci_set_drvdata(pdev, s5400_pcie);

	ret = sysfs_create_group(&pdev->dev.kobj, &s5400_l1ss_group);
	if (ret) {
		dev_err(dev, "couldn't create sysfs group for l1ss(%d)\n", ret);
		return ret;
	}

	mc->s51xx_pdev = pdev;

	ret = s5400_setup_iommu_mapping(mc, true);
	if (ret) {
		dev_err(dev, "setup_iommu_mapping failed: %d\n", ret);
		goto err_rm_sysfs;
	}

	bar0 = &pdev->resource[0];
	if (resource_type(bar0) != IORESOURCE_MEM || !resource_assigned(bar0)) {
		dev_err(dev, "BAR0 %pR not assigned: no doorbell\n", bar0);
		ret = -ENODEV;
		goto err_reset_iommu;
	}

	db_len = min_t(resource_size_t, resource_size(bar0), SZ_64K);
	s5400_pcie->dbaddr_base = bar0->start;
	s5400_pcie->doorbell_addr = devm_ioremap(&pdev->dev,
						 s5400_pcie->dbaddr_base, db_len);
	if (!s5400_pcie->doorbell_addr) {
		mif_err("Can't ioremap doorbell address!!!\n");
		ret = -ENOMEM;
		goto err_reset_iommu;
	}
	dev_info(dev, "s5400_pcie.doorbell_addr = %p (phys %#llx, size %#llx)\n",
		 s5400_pcie->doorbell_addr,
		 (unsigned long long)s5400_pcie->dbaddr_base,
		 (unsigned long long)db_len);

	s5400_pcie->pcie_event.events = PCIE_EVENT_LINKDOWN |
					PCIE_EVENT_CPL_TIMEOUT |
					PCIE_EVENT_LINKDOWN_RECOVERY_FAIL;
	s5400_pcie->pcie_event.user = pdev;
	s5400_pcie->pcie_event.mode = PCIE_TRIGGER_CALLBACK;
	s5400_pcie->pcie_event.callback = s5400_pcie_event_cb;
	cpif_google_pcie_register_event(&s5400_pcie->pcie_event);

	ret = pci_enable_device(pdev);
	if (ret < 0) {
		mif_err("pci_enable_device() failed, rc:%d\n", ret);
		cpif_google_pcie_deregister_event(&s5400_pcie->pcie_event);
		goto err_reset_iommu;
	}

	pci_set_master(pdev);

	return 0;

err_reset_iommu:
	s5400_reset_iommu_mapping(mc);
	mc->s51xx_pdev = NULL;
err_rm_sysfs:
	sysfs_remove_group(&pdev->dev.kobj, &s5400_l1ss_group);
	return ret;
}

void s5400_print_msi_register(struct pci_dev *pdev)
{
	struct s5400_pcie *s5400_pcie = pci_get_drvdata(pdev);
	u32 msi_val;

	pci_read_config_dword(pdev, 0x50, &msi_val);
	mif_debug("MSI Control Reg(0x50) : 0x%x\n", msi_val);
	pci_read_config_dword(pdev, 0x54, &msi_val);
	mif_debug("MSI Message Reg(0x54) : 0x%x\n", msi_val);
	pci_read_config_dword(pdev, 0x58, &msi_val);
	mif_debug("MSI MsgData Reg(0x58) : 0x%x\n", msi_val);

	if (msi_val == 0x0) {
		if (s5400_pcie->pci_saved_configs)
			pci_restore_msi_state(pdev);
		pci_read_config_dword(pdev, 0x50, &msi_val);
		mif_debug("Recheck - MSI Control Reg : 0x%x (0x50)\n", msi_val);
		pci_read_config_dword(pdev, 0x54, &msi_val);
		mif_debug("Recheck - MSI Message Reg : 0x%x (0x54)\n", msi_val);
		pci_read_config_dword(pdev, 0x58, &msi_val);
		mif_debug("Recheck - MSI MsgData Reg : 0x%x (0x58)\n", msi_val);
	}
}

static void s5400_pcie_remove(struct pci_dev *pdev)
{
	struct s5400_pcie *s5400_pcie = pci_get_drvdata(pdev);
	struct pci_driver *driver = pdev->driver;
	struct modem_ctl *mc = container_of(driver, struct modem_ctl, pci_driver);

	mif_err("s5400 PCIe Remove!!!\n");

	cpif_google_pcie_deregister_event(&s5400_pcie->pcie_event);
	s5400_free_pcie_int(mc);
	pci_free_irq_vectors(pdev);

	mc->s51xx_pdev = NULL;

	kfree(s5400_pcie->first_pci_saved_configs);
	kfree(s5400_pcie->pci_saved_configs);
	sysfs_remove_group(&pdev->dev.kobj, &s5400_l1ss_group);
}

/*
 * Match Samsung modem endpoints on Laguna; s5400_pcie_probe() rejects PCIe Root
 * Port bridges (such as 144d:ecec).
 */
static const struct pci_device_id s5400_pci_id_tbl[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_SAMSUNG, PCI_ANY_ID) },
	{ }
};

MODULE_DEVICE_TABLE(pci, s5400_pci_id_tbl);

static struct pci_driver s5400_pcie_driver = {
	.name = "s5400_pcie",
	.id_table = s5400_pci_id_tbl,
	.probe = s5400_pcie_probe,
	.remove = s5400_pcie_remove,
};

int s5400_pcie_init(struct modem_ctl *mc)
{
	int ch_num = mc->pcie_ch_num;
	int ret;

	mif_info("Register PCIE driver for s5400.(chNum: %d, mc: %p)\n",
		 ch_num, mc);

	mc->pci_driver = s5400_pcie_driver;

	ret = pci_register_driver(&mc->pci_driver);
	if (ret < 0) {
		mif_err("pci_register_driver() failed, rc:%d\n", ret);
		return ret;
	}

	if (!mc->s51xx_pdev) {
		mif_err("no s5400 endpoint bound; driver unregistered\n");
		pci_unregister_driver(&mc->pci_driver);
		return -ENODEV;
	}

	return 0;
}
