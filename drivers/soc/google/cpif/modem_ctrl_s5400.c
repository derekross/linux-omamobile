// SPDX-License-Identifier: GPL-2.0-only
/*
 * Modem control driver for Samsung S5400i on Google Laguna.
 *
 * Copyright (C) 2010-2021 Samsung Electronics.
 * Copyright (C) 2023-2025 Google LLC.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/hardirq.h>
#include <linux/init.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/panic_notifier.h>
#include <linux/pci.h>
#include <linux/pcie_google_if.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/rtc.h>
#include <linux/shm_ipc.h>
#include <linux/suspend.h>
#include <linux/time.h>
#include <linux/timer.h>
#if IS_ENABLED(CONFIG_S5910)
#include <linux/s5910.h>
#endif
#if IS_REACHABLE(CONFIG_CP_PMIC)
#include <soc/google/cp_pmic.h>
#endif
#include <soc/google/modem_notifier.h>

#include "modem_prj.h"
#include "modem_utils.h"
#include "modem_ctrl.h"
#define __MODEM_CTRL_S5400_IMPL
#include "modem_ctrl_s5400.h"
#include "link_device.h"
#include "link_device_memory.h"
#include "s51xx_pcie.h"
#include "s51xx_pcie_s5400.h"
#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
#include "link_device_pcie_iommu.h"
#endif

#define RUNTIME_PM_AFFINITY_CORE	2
#define CRASH_WAKELOCK_TIMEOUT_MS	10000
#define DEFAULT_TP_THRESHOLD		500 /* Mbps */
#define DEFAULT_TP_HYSTERESIS		200 /* Mbps */
#define PCIE_TIMEOUT_MS			1000
#define LINK_SPEED_GEN1			1
#define MAX_PCIE_EVENT_HISTORY		10
#define DOORBELL_INT_MASK(x)		((x) | 0x10000)

#define CPIF_TIME_AND_CHECK(op_name, timeout_ms, code_block)			\
	do {									\
		s64 _limit_ms = (timeout_ms);				\
		ktime_t start_time, end_time;				\
		s64 duration_ns;					\
		start_time = ktime_get();				\
		code_block;						\
		end_time = ktime_get();					\
		duration_ns = ktime_to_ns(ktime_sub(end_time, start_time)); \
		if (duration_ns > _limit_ms * NSEC_PER_MSEC)		\
			mif_err("%s time %lld ms exceeded %lld ms\n",	\
				(op_name), duration_ns / NSEC_PER_MSEC,	\
				_limit_ms);				\
	} while (0)

static int pcie_linkdown_history[MAX_PCIE_EVENT_HISTORY];
static int pcie_linkdown_count;
static int pcie_cto_history[MAX_PCIE_EVENT_HISTORY];
static int pcie_cto_count;

/* Initial GPIO level prior to first CP2AP wakeup edge. */
static int check_link_order = 1;

static int s5400_poweroff_pcie(struct modem_ctl *mc, bool force_off);
static int s5400_poweron_pcie(struct modem_ctl *mc, enum link_mode mode);

static int s5400_reboot_handler(struct notifier_block *nb,
				unsigned long l, void *p)
{
	struct modem_ctl *mc = container_of(nb, struct modem_ctl, reboot_nb);

	mif_info("Now is device rebooting..\n");

	mutex_lock(&mc->pcie_check_lock);
	mc->device_reboot = true;
	mutex_unlock(&mc->pcie_check_lock);

	return 0;
}

static void print_mc_state(struct modem_ctl *mc)
{
	int pwr = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], false);
	int reset = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], false);
	int pshold = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_PS_HOLD], false);
	int ap_wakeup = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false);
	int dump = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], false);
	int ap_status = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], false);
	int phone_active = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], false);
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	int wrst = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], false);
#endif
	struct rtc_time rt;
	int cp_wakeup;

	if (in_hardirq())
		cp_wakeup = -1;
	else
		cp_wakeup = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], false);

	rt = rtc_ktime_to_tm(ktime_get_real());
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	logbuffer_log(mc->log,
		"%ptRs %s: %ps: pwr:%d rst:%d psh:%d c2aw:%d a2cw:%d dmp:%d apa:%d cpa:%d wrst:%d",
		&rt, mc->name, CALLER, pwr, reset, pshold, ap_wakeup, cp_wakeup, dump,
		ap_status, phone_active, wrst);
#else
	logbuffer_log(mc->log,
		"%ptRs %s: %ps: pwr:%d rst:%d psh:%d c2aw:%d a2cw:%d dmp:%d apa:%d cpa:%d",
		&rt, mc->name, CALLER, pwr, reset, pshold, ap_wakeup, cp_wakeup, dump,
		ap_status, phone_active);
#endif
}

static void print_msi_space(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	void __iomem *msi_address = mld->msi_reg_base;
	int i;

	if (!msi_address)
		return;

	logbuffer_log(mc->log, "<%ps> offset: 0 4 8 C\n", CALLER);
	for (i = 0x30; i < 0x50; i += 0x10) {
		logbuffer_log(mc->log,
			"MSI %04x: %08x %08x %08x %08x\n",
			i,
			ioread32(msi_address + i + 0x0),
			ioread32(msi_address + i + 0x4),
			ioread32(msi_address + i + 0x8),
			ioread32(msi_address + i + 0xc));
	}
}

static void print_ep_config_space(struct modem_ctl *mc)
{
	u32 val1, val2, val3, val4;
	int i;

	if (!mc->s51xx_pdev)
		return;

	logbuffer_log(mc->log, "<%ps> offset: 0 4 8 C\n", CALLER);
	for (i = 0x100; i < 0x120; i += 0x10) {
		pci_read_config_dword(mc->s51xx_pdev, i, &val1);
		pci_read_config_dword(mc->s51xx_pdev, i + 0x4, &val2);
		pci_read_config_dword(mc->s51xx_pdev, i + 0x8, &val3);
		pci_read_config_dword(mc->s51xx_pdev, i + 0xc, &val4);
		logbuffer_log(mc->log, "EP_CFG %04x: %08x %08x %08x %08x\n",
			i, val1, val2, val3, val4);
	}
}

static void print_doorbell_region(struct modem_ctl *mc)
{
	struct s5400_pcie *s5400_pcie;
	u32 i;

	if (!mc->s51xx_pdev)
		return;

	s5400_pcie = pci_get_drvdata(mc->s51xx_pdev);
	if (!s5400_pcie || !s5400_pcie->doorbell_addr)
		return;

	logbuffer_log(mc->log, "doorbell_addr = %#lx (PHYSICAL %#lx)\n",
		(unsigned long)s5400_pcie->doorbell_addr,
		(unsigned long)s5400_pcie->dbaddr_base);

	logbuffer_log(mc->log, "<%ps> offset: 0 4 8 C\n", CALLER);
	for (i = 0x9200; i < 0x9280; i += 0x10) {
		logbuffer_log(mc->log,
			"DB %04x: %08x %08x %08x %08x\n",
			i,
			ioread32(s5400_pcie->doorbell_addr + i + 0x0),
			ioread32(s5400_pcie->doorbell_addr + i + 0x4),
			ioread32(s5400_pcie->doorbell_addr + i + 0x8),
			ioread32(s5400_pcie->doorbell_addr + i + 0xc));
	}
}

static int s5400_try_gpio_cp_wakeup(struct modem_ctl *mc)
{
	if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], false) == 0 &&
	    mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false) == 0 &&
	    google_pcie_link_status(mc->pcie_ch_num) == 0) {
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 0);
		print_mc_state(mc);
		return 0;
	}
	return -EPERM;
}

static void ap2cp_wakeup_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, ap2cp_wakeup_work);

	s5400_try_gpio_cp_wakeup(mc);
}

static void pcie_clean_dislink(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	if (mc->pcie_voice_call_on) {
		modem_notify_event(MODEM_EVENT_RESET, mc);
		mc->pcie_voice_call_on = false;
	} else {
		modem_notify_event(MODEM_EVENT_OFFLINE, mc);
	}
#endif

	if (mc->pcie_powered_on)
		s5400_poweroff_pcie(mc, true);

	if (!mc->pcie_powered_on)
		mif_err("Link is disconnected!!!\n");
}

static void cp2ap_wakeup_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, wakeup_work);
	static ktime_t cp2ap_wakeup_time;
	unsigned long flags;

	if (mc->phone_state == STATE_CRASH_EXIT)
		return;

	cp2ap_wakeup_time = ktime_get_boottime();

	spin_lock_irqsave(&mc->power_stats_lock, flags);
	if (mc->cp_power_stats.suspended) {
		mc->cp_power_stats.last_exit_timestamp_usec = ktime_to_us(cp2ap_wakeup_time);
		mc->cp_power_stats.duration_usec +=
			mc->cp_power_stats.last_exit_timestamp_usec -
			mc->cp_power_stats.last_entry_timestamp_usec;
	}
	mc->cp_power_stats.suspended = false;
	spin_unlock_irqrestore(&mc->power_stats_lock, flags);

	s5400_poweron_pcie(mc, LINK_MODE_ADAPTIVE_SPEED_BOOTED);
}

static void cp2ap_suspend_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, suspend_work);
	static ktime_t cp2ap_suspend_time;
	unsigned long flags;

	if (mc->phone_state == STATE_CRASH_EXIT)
		return;

	cp2ap_suspend_time = ktime_get_boottime();

	spin_lock_irqsave(&mc->power_stats_lock, flags);
	if (!mc->cp_power_stats.suspended) {
		mc->cp_power_stats.last_entry_timestamp_usec = ktime_to_us(cp2ap_suspend_time);
		mc->cp_power_stats.count++;
	}
	mc->cp_power_stats.suspended = true;
	spin_unlock_irqrestore(&mc->power_stats_lock, flags);

	s5400_poweroff_pcie(mc, false);
}

static ssize_t power_stats_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	u64 adjusted_duration_usec = mc->cp_power_stats.duration_usec;
	unsigned long flags;
	ssize_t count = 0;

	spin_lock_irqsave(&mc->power_stats_lock, flags);
	if (mc->cp_power_stats.suspended) {
		u64 now_usec = ktime_to_us(ktime_get_boottime());

		adjusted_duration_usec += now_usec -
			mc->cp_power_stats.last_entry_timestamp_usec;
	}

	count += scnprintf(&buf[count], PAGE_SIZE - count, "SLEEP:\n");
	count += scnprintf(&buf[count], PAGE_SIZE - count, " count: 0x%llx\n",
			   mc->cp_power_stats.count);
	count += scnprintf(&buf[count], PAGE_SIZE - count, " duration_usec: 0x%llx\n",
			   adjusted_duration_usec);
	count += scnprintf(&buf[count], PAGE_SIZE - count, " last_entry_timestamp_usec: 0x%llx\n",
			   mc->cp_power_stats.last_entry_timestamp_usec);
	count += scnprintf(&buf[count], PAGE_SIZE - count, " last_exit_timestamp_usec: 0x%llx\n",
			   mc->cp_power_stats.last_exit_timestamp_usec);
	spin_unlock_irqrestore(&mc->power_stats_lock, flags);

	return count;
}

static ssize_t pcie_event_stats_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	ssize_t count = 0;
	size_t i;

	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "Total linkdown retries: %d\n",
			   mc->pcie_linkdown_retry_cnt_all);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "Total CPL timeout retries: %d\n",
			   mc->pcie_cto_retry_cnt_all);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "Previous linkdown retries: %d\n",
			   mc->pcie_linkdown_retry_cnt);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "Previous CPL timeout retries: %d\n",
			   mc->pcie_cto_retry_cnt);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "Previous %d linkdown retries:",
			   MAX_PCIE_EVENT_HISTORY);
	for (i = 0; i < MAX_PCIE_EVENT_HISTORY; i++)
		count += scnprintf(&buf[count], PAGE_SIZE - count, " %d",
				   pcie_linkdown_history[i]);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "\nTotal linkdown retries recorded: %d\n",
			   pcie_linkdown_count);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "Previous %d CPL timeout retries:", MAX_PCIE_EVENT_HISTORY);
	for (i = 0; i < MAX_PCIE_EVENT_HISTORY; i++)
		count += scnprintf(&buf[count], PAGE_SIZE - count, " %d",
				   pcie_cto_history[i]);
	count += scnprintf(&buf[count], PAGE_SIZE - count,
			   "\nTotal CPL timeout retries recorded: %d\n",
			   pcie_cto_count);

	for (i = 0; i < NUM_ENABLED_MSI; i++)
		count += scnprintf(&buf[count], PAGE_SIZE - count,
				   "MSI%zu missed: %d\n", i, mc->msi_missed[i]);

	return count;
}

static DEVICE_ATTR_RO(power_stats);
static DEVICE_ATTR_RO(pcie_event_stats);

static struct attribute *s5400_modem_attrs[] = {
	&dev_attr_power_stats.attr,
	&dev_attr_pcie_event_stats.attr,
	NULL,
};

static const struct attribute_group s5400_modem_group = {
	.attrs = s5400_modem_attrs,
	.name = "modem",
};

static ssize_t tp_threshold_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", mc->tp_threshold);
}

static ssize_t tp_threshold_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	u32 threshold;

	if (kstrtou32(buf, 10, &threshold))
		return -EINVAL;

	dev_info(dev, "Dynamic PCIe link speed: Change threshold to %uMbps\n",
		 threshold);
	mc->tp_threshold = threshold;

	return count;
}

static ssize_t tp_hysteresis_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", mc->tp_hysteresis);
}

static ssize_t tp_hysteresis_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	u32 hysteresis;

	if (kstrtou32(buf, 10, &hysteresis))
		return -EINVAL;

	dev_info(dev, "Dynamic PCIe link speed: Change hysteresis to %uMbps\n",
		 hysteresis);
	mc->tp_hysteresis = hysteresis;

	return count;
}

static ssize_t dynamic_spd_enable_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", mc->pcie_dynamic_spd_enabled);
}

static ssize_t dynamic_spd_enable_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	struct modem_ctl *mc = dev_get_drvdata(dev);
	u32 enable;

	if (kstrtou32(buf, 10, &enable))
		return -EINVAL;

	dev_info(dev, "Dynamic PCIe link speed is %s\n",
		 enable ? "enabled" : "not enabled");
	mc->pcie_dynamic_spd_enabled = enable;

	return count;
}

static DEVICE_ATTR_RW(tp_threshold);
static DEVICE_ATTR_RW(tp_hysteresis);
static DEVICE_ATTR_RW(dynamic_spd_enable);

static struct attribute *dynamic_pcie_spd_attrs[] = {
	&dev_attr_tp_threshold.attr,
	&dev_attr_tp_hysteresis.attr,
	&dev_attr_dynamic_spd_enable.attr,
	NULL,
};

static const struct attribute_group dynamic_pcie_spd_group = {
	.attrs = dynamic_pcie_spd_attrs,
	.name = "dynamic_pcie_spd",
};

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
static void voice_call_on_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, call_on_work);

	mutex_lock(&mc->pcie_check_lock);
	if (!mc->pcie_voice_call_on)
		goto exit;

	if (mc->pcie_powered_on &&
	    google_pcie_link_status(mc->pcie_ch_num) != 0) {
		if (cpif_wake_lock_active(mc->ws)) {
			mif_info("voice call on release wakelock\n");
			cpif_wake_unlock(mc->ws);
		}
	}

exit:
	mif_info("wakelock active = %d, voice status = %d\n",
		 cpif_wake_lock_active(mc->ws), mc->pcie_voice_call_on);
	mutex_unlock(&mc->pcie_check_lock);
}

static void voice_call_off_work(struct work_struct *work)
{
	struct modem_ctl *mc = container_of(work, struct modem_ctl, call_off_work);

	mutex_lock(&mc->pcie_check_lock);
	if (mc->pcie_voice_call_on)
		goto exit;

	if (mc->pcie_powered_on &&
	    google_pcie_link_status(mc->pcie_ch_num) != 0) {
		if (!cpif_wake_lock_active(mc->ws)) {
			mif_info("voice call off acquire wakelock\n");
			cpif_wake_lock(mc->ws);
		}
	}

exit:
	mif_info("wakelock active = %d, voice status = %d\n",
		 cpif_wake_lock_active(mc->ws), mc->pcie_voice_call_on);
	mutex_unlock(&mc->pcie_check_lock);
}
#endif

static irqreturn_t ap_wakeup_handler(int irq, void *data)
{
	struct modem_ctl *mc = data;
	int gpio_val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true);
	unsigned long flags;

	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	if (mc->mdm_data->mif_off_during_volte) {
		int wrst_gpio_val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], true);
		bool unlock = !!wrst_gpio_val;

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
		unlock = unlock || !mc->pcie_voice_call_on;
#endif
		if (unlock)
			cpif_wake_unlock(mc->ws_wrst);
	}
#endif

	if (mc->device_reboot) {
		mif_err("skip : device is rebooting..!!!\n");
		return IRQ_HANDLED;
	}

	if (gpio_val == check_link_order)
		mif_err("cp2ap_wakeup val is the same with before : %d\n", gpio_val);
	check_link_order = gpio_val;

	spin_lock_irqsave(&mc->pcie_pm_lock, flags);
	if (mc->pcie_pm_suspended) {
		if (gpio_val == 1 && !cpif_wake_lock_active(mc->ws))
			cpif_wake_lock(mc->ws);

		mif_err("cp2ap_wakeup work pending. gpio_val : %d\n", gpio_val);
		mc->pcie_pm_resume_wait = true;
		mc->pcie_pm_resume_gpio_val = gpio_val;

		spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);
		return IRQ_HANDLED;
	}
	spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);

	mc->apwake_irq_chip->irq_set_type(
		irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num),
		gpio_val == 1 ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH);
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
		      gpio_val == 1 ? &mc->wakeup_work : &mc->suspend_work);

	return IRQ_HANDLED;
}

static irqreturn_t cp_active_handler(int irq, void *data)
{
	struct modem_ctl *mc = data;
	struct legacy_ipc_device *ipc_dev;
	struct legacy_link_device *bl;
	struct mem_link_device *mld;
	enum modem_state old_state;
	enum modem_state new_state;
	struct link_device *ld;
	int cp_active;
	int i;

	if (!mc) {
		mif_err_limited("modem_ctl is NOT initialized - IGNORING interrupt\n");
		return IRQ_HANDLED;
	}

	ld = get_current_link(mc->iod);
	mld = to_mem_link_device(ld);

	if (!mc->s51xx_pdev) {
		mif_err_limited("S5400 is NOT initialized - IGNORING interrupt\n");
		goto irq_done;
	}

	if (mc->phone_state != STATE_ONLINE) {
		mif_err_limited("Phone_state is NOT ONLINE - IGNORING interrupt\n");
		goto irq_done;
	}

	print_mc_state(mc);

	cp_active = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], true);
	mif_err("[PHONE_ACTIVE Handler] state:%s cp_active:%d\n",
		cp_state_str(mc->phone_state), cp_active);

	if (cp_active == 1)
		mif_err("ERROR - cp_active is not low, state:%s cp_active:%d\n",
			cp_state_str(mc->phone_state), cp_active);

	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);

	mif_stop_logging();

	old_state = mc->phone_state;
	new_state = STATE_CRASH_EXIT;

	if (ld->crash_reason.type == CRASH_REASON_NONE)
		ld->crash_reason.type = CRASH_REASON_CP_ACT_CRASH;

	mc->s5100_cp_reset_required = false;
	mif_info("Set s5100_cp_reset_required to 0\n");

	if (old_state != new_state) {
		mif_err("new_state = %s\n", cp_state_str(new_state));

		if (old_state == STATE_ONLINE)
			modem_notify_event(MODEM_EVENT_EXIT, mc);

		change_modem_state(mc, new_state);
	}

	bl = &mld->legacy_link_dev;

	for (i = 0; i < IPC_MAP_MAX; i++) {
		ipc_dev = bl->dev[i];
		mif_info("%s TX: head:%d tail:%d, RX: head: %d tail:%d\n",
			ipc_dev->name, get_txq_head(ipc_dev), get_txq_tail(ipc_dev),
			get_rxq_head(ipc_dev), get_rxq_tail(ipc_dev));
	}

	atomic_set(&mld->forced_cp_crash, 0);

irq_done:
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	return IRQ_HANDLED;
}

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
static irqreturn_t cp_wrst_handler(int irq, void *data)
{
	struct modem_ctl *mc = data;
	int gpio_val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], true);

	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);

	if (gpio_val == 0) {
		logbuffer_log(mc->log, "acquire wrst lock\n");
		cpif_wake_lock(mc->ws_wrst);
	} else {
		logbuffer_log(mc->log, "release wrst lock\n");
		cpif_wake_unlock(mc->ws_wrst);
	}

	mc->cp_wrst_irq_chip->irq_set_type(
		irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num),
		gpio_val == 1 ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH);
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);

	return IRQ_HANDLED;
}

static int register_cp_wrst_interrupt(struct modem_ctl *mc)
{
	int ret;

	if (mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].registered)
		return 0;

	mif_info("Register CP_WRST interrupt.\n");
	mif_init_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N],
		     mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num,
		     "cp_wrst", IRQF_TRIGGER_LOW);

	ret = mif_request_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N],
			      cp_wrst_handler, mc);
	if (ret)
		mif_err("%s: ERR! request_irq(%s#%d) fail (%d)\n",
			mc->name, mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].name,
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num, ret);

	return ret;
}
#endif

static int register_phone_active_interrupt(struct modem_ctl *mc)
{
	int ret;

	if (!mc)
		return -EINVAL;

	if (mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].registered)
		return 0;

	mif_info("Register PHONE ACTIVE interrupt.\n");
	mif_init_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE],
		     mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].num,
		     "phone_active", IRQF_TRIGGER_LOW);

	ret = mif_request_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE],
			      cp_active_handler, mc);
	if (ret)
		mif_err("%s: ERR! request_irq(%s#%d) fail (%d)\n",
			mc->name, mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].name,
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE].num, ret);

	return ret;
}

static int register_cp2ap_wakeup_interrupt(struct modem_ctl *mc)
{
	int ret;

	if (!mc)
		return -EINVAL;

	if (mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].registered) {
		mif_info("Set IRQF_TRIGGER_LOW to cp2ap_wakeup gpio\n");
		check_link_order = 1;
		return mc->apwake_irq_chip->irq_set_type(
			irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num),
			IRQF_TRIGGER_LOW);
	}

	mif_info("Register CP2AP WAKEUP interrupt.\n");
	mif_init_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP],
		     mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num,
		     "cp2ap_wakeup", IRQF_TRIGGER_LOW);

	ret = mif_request_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP],
			      ap_wakeup_handler, mc);
	if (ret)
		mif_err("%s: ERR! request_irq(%s#%d) fail (%d)\n",
			mc->name, mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].name,
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num, ret);

	return ret;
}

static int init_control_messages(struct modem_ctl *mc)
{
	struct modem_data *modem = mc->mdm_data;
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ds_det;

	if (modem->offset_cmsg_offset)
		iowrite32(modem->cmsg_offset, mld->cmsg_offset);
	if (modem->offset_srinfo_offset)
		iowrite32(modem->srinfo_offset, mld->srinfo_offset);
	if (ld->capability_check && modem->offset_capability_offset)
		iowrite32(modem->capability_offset, mld->capability_offset);

	set_ctrl_msg(&mld->ap2cp_united_status, 0);
	set_ctrl_msg(&mld->cp2ap_united_status, 0);

	if (ld->capability_check) {
		int part;

		for (part = 0; part < AP_CP_CAP_PARTS; part++) {
			iowrite32(0, mld->ap_capability_offset[part]);
			iowrite32(0, mld->cp_capability_offset[part]);
		}
	}

	ds_det = s5100_get_ds_detect();
	if (ds_det < 0) {
		mif_err("ds_det error:%d\n", ds_det);
		return -EINVAL;
	}

	update_ctrl_msg(&mld->ap2cp_united_status, ds_det, mc->sbi_ds_det_mask,
			mc->sbi_ds_det_pos);
	mif_info("ds_det:%d\n", ds_det);

	return 0;
}

static void set_pcie_msi_int(struct link_device *ld, bool enabled)
{
	struct mem_link_device *mld = to_mem_link_device(ld);
	bool *irq_wake;
	int irq;
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct pktproc_adaptor *ppa = &mld->pktproc;
	unsigned int q_idx = 0;
#endif

	if (!mld->msi_irq_base)
		return;

	irq = mld->msi_irq_base;
	irq_wake = &mld->msi_irq_base_wake;

	do {
		if (enabled) {
			int err;

			if (!mld->msi_irq_enabled)
				enable_irq(irq);

			if (!*irq_wake) {
				err = enable_irq_wake(irq);
				*irq_wake = !err;
			}
		} else {
			if (mld->msi_irq_enabled)
				disable_irq(irq);

			if (*irq_wake) {
				disable_irq_wake(irq);
				*irq_wake = false;
			}
		}

#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (ppa->use_exclusive_irq && q_idx < ppa->num_queue &&
		    ppa->q[q_idx]) {
			irq = ppa->q[q_idx]->irq;
			irq_wake = &ppa->q[q_idx]->msi_irq_wake;
			q_idx++;
		} else {
			irq = 0;
		}
#else
		irq = 0;
#endif
	} while (irq);

	mld->msi_irq_enabled = enabled;
}

static void pktproc_kick_rx_queues(struct mem_link_device *mld)
{
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct pktproc_adaptor *ppa = &mld->pktproc;
	unsigned int i;

	if (!pktproc_check_support(ppa) || !ppa->use_exclusive_irq)
		return;

	local_bh_disable();
	for (i = 0; i < ppa->num_queue; i++) {
		struct pktproc_queue *q = ppa->q[i];

		if (q && q->irq && pktproc_check_active(ppa, i))
			q->irq_handler(q->irq, q);
	}
	local_bh_enable();
#endif
}

static void s5400_pci_free_irq(struct link_device *ld)
{
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct modem_ctl *mc = ld->mc;

	if (!mc->s51xx_pdev)
		return;

	while (mc->irq_offset > 0) {
		mc->irq_offset--;
#if IS_ENABLED(CONFIG_CP_PKTPROC)
		if (mld->pktproc.use_exclusive_irq &&
		    mc->irq_offset >= S5400_DEFAULT_MSI_VEC_NUM) {
			int idx = mc->irq_offset - S5400_DEFAULT_MSI_VEC_NUM;

			pci_free_irq(mc->s51xx_pdev, mc->irq_offset,
				     mld->pktproc.q[idx]);
			if (mld->pktproc.q[idx])
				mld->pktproc.q[idx]->irq = 0;
			continue;
		}
#endif
		pci_free_irq(mc->s51xx_pdev, mc->irq_offset, mld);
	}
	pci_free_irq_vectors(mc->s51xx_pdev);
}

static int request_pcie_int(struct link_device *ld, struct platform_device *pdev)
{
	struct mem_link_device *mld = to_mem_link_device(ld);
	int int_num = S5400_DEFAULT_MSI_VEC_NUM;
	struct modem_ctl *mc = ld->mc;
	struct modem_data *modem = mc->mdm_data;
	int ret, base_irq;

	mld->intval_ap2cp_msg = DOORBELL_INT_MASK(modem->mbx->int_ap2cp_msg);
	mld->intval_ap2cp_pcie_link_ack = DOORBELL_INT_MASK(modem->mbx->int_ap2cp_pcie_link_ack);

#if IS_ENABLED(CONFIG_CP_PKTPROC)
	if (mld->pktproc.use_exclusive_irq)
		int_num += mld->pktproc.num_queue;
#endif
	base_irq = s5400_pcie_request_msi_int(mc->s51xx_pdev, int_num,
					      mld->pktproc.use_exclusive_irq);
	if (base_irq <= 0) {
		mc->irq_offset = -1;
		mif_err("Can't get MSI IRQ!!!\n");
		return -EFAULT;
	}
	base_irq = pci_irq_vector(mc->s51xx_pdev, 0);
	mif_info("MSI base_irq(%d) vectors(%d)\n", base_irq, int_num);

	mc->irq_offset = 0;
	ret = pci_request_irq(mc->s51xx_pdev, mc->irq_offset,
			      shmem_irq_handler, NULL, mld, "mif_cp2ap_msg");
	if (ret) {
		mif_err("Can't request cp2ap_msg interrupt!!!\n");
		goto err_free_irq;
	}
	mc->irq_offset++;

	ret = pci_request_irq(mc->s51xx_pdev, mc->irq_offset,
			      shmem_tx_state_handler, NULL, mld, "mif_cp2ap_status");
	if (ret) {
		mif_err("Can't request cp2ap_status interrupt!!!\n");
		goto err_free_irq;
	}
	mc->irq_offset++;

#if IS_ENABLED(CONFIG_CP_PKTPROC)
	if (mld->pktproc.use_exclusive_irq) {
		struct pktproc_adaptor *ppa = &mld->pktproc;
		unsigned int i;

		for (i = 0; i < ppa->num_queue; i++) {
			struct pktproc_queue *q = ppa->q[i];

			q->irq = pci_irq_vector(mc->s51xx_pdev, mc->irq_offset);
			ret = pci_request_irq(mc->s51xx_pdev, mc->irq_offset,
					      q->irq_handler, NULL, q,
					      "google-pcie-msi%u", i + 1);
			if (ret) {
				mif_err("pci_request_irq pktproc q[%u] err:%d\n", i, ret);
				q->irq = 0;
				goto err_free_irq;
			}
			mc->irq_offset++;
		}
	}
#endif

	mld->msi_irq_base = base_irq;
	mld->msi_irq_enabled = true;
	set_pcie_msi_int(ld, true);

	return base_irq;

err_free_irq:
	s5400_pci_free_irq(ld);
	mc->irq_offset = -1;
	return -EIO;
}

void s5400_free_pcie_int(struct modem_ctl *mc)
{
	struct link_device *ld = mc->iod ? get_current_link(mc->iod) : NULL;
	struct mem_link_device *mld;
	int irq;

	if (!ld)
		return;
	mld = to_mem_link_device(ld);
	irq = mld->msi_irq_base;
	if (!irq)
		return;

	if (mld->msi_irq_base_wake) {
		disable_irq_wake(irq);
		mld->msi_irq_base_wake = false;
	}
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	if (mld->pktproc.use_exclusive_irq) {
		unsigned int i;

		for (i = 0; i < mld->pktproc.num_queue; i++) {
			struct pktproc_queue *q = mld->pktproc.q[i];

			if (q && q->msi_irq_wake && q->irq) {
				disable_irq_wake(q->irq);
				q->msi_irq_wake = false;
			}
		}
	}
#endif
	s5400_pci_free_irq(ld);
	mld->msi_irq_base = 0;
}

static int register_pcie(struct link_device *ld)
{
	struct modem_ctl *mc = ld->mc;
	struct platform_device *pdev = to_platform_device(mc->dev);
	struct mem_link_device *mld = to_mem_link_device(ld);
	u32 cp_num = ld->mdm_data->cp_num;
	static int is_registered;
	int err;

	mif_info("CP EP driver initialization start.\n");

	if (!mld->msi_reg_base && (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE))
		mld->msi_reg_base = cp_shmem_get_region(cp_num, SHMEM_MSI);

#if IS_ENABLED(CONFIG_LINK_DEVICE_PCIE_IOMMU)
	cpif_pcie_iommu_enable_regions(mld);
#endif

	msleep(200);

	s5400_poweron_pcie(mc, LINK_MODE_MIN_SPEED_BOOTING);

	if (is_registered == 0) {
		mif_info("s5400_pcie_init start\n");
		err = s5400_pcie_init(mc);
		if (err || !mc->s51xx_pdev) {
			mif_err("s51xx_pdev is NULL. Check if CP wake up is done.\n");
			return err ?: -ENODEV;
		}

		err = request_pcie_int(ld, pdev);
		if (err < 0) {
			mif_err("request_pcie_int fail (%d)\n", err);
			return err;
		}
		s5400_first_save_status(mc->s51xx_pdev);

		is_registered = 1;
	} else {
		if (mc->phone_state == STATE_CRASH_RESET) {
			s5400_print_msi_register(mc->s51xx_pdev);
			enable_irq(mld->msi_irq_base);
		}
	}

	s5400_print_msi_register(mc->s51xx_pdev);
	mc->pcie_registered = true;

	mif_info("CP EP driver initialization end.\n");

	return 0;
}

#if IS_REACHABLE(CONFIG_S5910)
static void gpio_power_off_cp_with_s5910_on(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 0);
#else
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 0);

	/* Turn on S5910 clock buffer after AP resets CP */
	if (mc->cp_ever_powered_on && mc->s5910_dev) {
		udelay(10);
		s5910_check_lpm_mode(mc->s5910_dev);
		s5910_turn_on_sequence(mc->s5910_dev);
		udelay(200);
		s5910_check_lpm_mode(mc->s5910_dev);
	}
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 30);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 0, 50);
#endif
}
#endif

static void gpio_power_off_cp(struct modem_ctl *mc)
{
#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 0);
#else
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 0, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 0, 30);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 0, 50);
#endif
}

static void gpio_power_offon_cp(struct modem_ctl *mc)
{
#if IS_REACHABLE(CONFIG_S5910)
	if (mc->s5910_dev)
		gpio_power_off_cp_with_s5910_on(mc);
	else
		gpio_power_off_cp(mc);
#else
	gpio_power_off_cp(mc);
#endif

#if IS_ENABLED(CONFIG_CP_WRESET_WA)
	udelay(50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 1, 50);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 1, 50);
#else
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 1, 10);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 1, 0);
#endif
}

static void gpio_power_wreset_cp(struct modem_ctl *mc)
{
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	int i = 0, val;

	mif_info("warm reset sequence start\n");
	val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], false);
	if (!val)
		mif_err("cp2ap_cp_wrst level is low before warm reset\n");

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 1, 5);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 0, 0);
	if (!val)
		udelay(1000);

	while (i++ < 20) {
		if (!mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N], false))
			break;
		mif_info("Wait for cp2ap_cp_wrst pulled to low\n");
		usleep_range(1000, 1100);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N], 0, 5);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N], 1, 45);

	mif_info("warm reset sequence end\n");
#endif
}

static void gpio_power_preset_cp(struct modem_ctl *mc)
{
	print_mc_state(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N], 0, 50);
	print_mc_state(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N], 1, 50);
	print_mc_state(mc);
}

static void clear_boot_stage(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	u32 boot_stage, sub_boot_stage;

	if (!(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE))
		return;

	if (!mld->msi_reg_base) {
		mld->msi_reg_base = cp_shmem_get_region(mc->mdm_data->cp_num,
							SHMEM_MSI);
		if (!mld->msi_reg_base) {
			mif_err("Failed to get valid msi_reg_base\n");
			return;
		}
	}

	CLEAR_MSI_REG_FIELD(mld, boot_stage);
	boot_stage = ioread32(mld->msi_reg_base +
			      offsetof(struct msi_reg_type, boot_stage));
	CLEAR_MSI_REG_FIELD(mld, sub_boot_stage);
	sub_boot_stage = ioread32(mld->msi_reg_base +
				  offsetof(struct msi_reg_type, sub_boot_stage));

	CLEAR_MSI_REG_FIELD(mld, flag_cafe);
	CLEAR_MSI_REG_FIELD(mld, otp_version);
	CLEAR_MSI_REG_FIELD(mld, db_loop_cnt);
	CLEAR_MSI_REG_FIELD(mld, db_received);
	CLEAR_MSI_REG_FIELD(mld, boot_size);

	mif_info("Clear boot_stage, sub_boot_stage to %X, %X\n",
		 boot_stage, sub_boot_stage);
}

static int power_on_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);

	mif_info("%s: +++\n", mc->name);

	clear_boot_stage(mc);

	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	drain_workqueue(mc->wakeup_wq);

	print_mc_state(mc);

	if (!cpif_wake_lock_active(mc->ws))
		cpif_wake_lock(mc->ws);

	if (mc->phone_state != STATE_OFFLINE) {
		change_modem_state(mc, STATE_RESET);
		msleep(STATE_RESET_INTERVAL_MS);
	}
	change_modem_state(mc, STATE_OFFLINE);

	pcie_clean_dislink(mc);

	mc->pcie_registered = false;

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	init_ctrl_msg(&mld->ap2cp_msg);
	init_ctrl_msg(&mld->cp2ap_msg);

	print_mc_state(mc);
	gpio_power_offon_cp(mc);
	mif_info("GPIO status after S5400 Power on\n");
	print_mc_state(mc);

	mif_info("---\n");

	return 0;
}

static int power_off_cp(struct modem_ctl *mc)
{
	mif_info("%s: +++\n", mc->name);

	if (mc->phone_state == STATE_OFFLINE)
		goto exit;

	change_modem_state(mc, STATE_OFFLINE);
	pcie_clean_dislink(mc);
	gpio_power_off_cp(mc);
	print_mc_state(mc);

exit:
	mif_info("---\n");
	return 0;
}

static int power_shutdown_cp(struct modem_ctl *mc)
{
	int i;

	mif_err("%s: +++\n", mc->name);

	if (mc->phone_state == STATE_OFFLINE)
		goto exit;

	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	drain_workqueue(mc->wakeup_wq);

	for (i = 0; i < 150; i++) {
		if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], false) == 1) {
			mif_err("PHONE_ACTIVE pin is HIGH...\n");
			break;
		}
		msleep(20);
	}

#if IS_REACHABLE(CONFIG_S5910)
	if (mc->s5910_dev) {
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 50);
		s5910_shutdown_sequence(mc->s5910_dev);
	}
#endif

	CPIF_TIME_AND_CHECK("pcie_poweroff", PCIE_TIMEOUT_MS,
			    google_pcie_rc_poweroff(mc->pcie_ch_num));

	gpio_power_off_cp(mc);
	print_mc_state(mc);

exit:
	mif_err("---\n");
	return 0;
}

static int power_reset_partial_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct s5400_pcie *s5400_pcie = NULL;

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mif_info("%s: +++\n", mc->name);

	mc->phone_state = STATE_CRASH_EXIT;
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);
	drain_workqueue(mc->wakeup_wq);
	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev)
		s5400_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s5400_pcie && s5400_pcie->link_status == 1) {
		mif_info("link_status:%d\n", s5400_pcie->link_status);
		s5400_pcie_save_state(mc->s51xx_pdev);
		pcie_clean_dislink(mc);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	mif_info("s5100_cp_reset_required:%d\n", mc->s5100_cp_reset_required);
	if (mc->s5100_cp_reset_required)
		gpio_power_offon_cp(mc);
	else
		gpio_power_preset_cp(mc);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	print_mc_state(mc);

	mif_info("---\n");
	return 0;
}

static void s5400_pmic_warm_reset(struct modem_ctl *mc)
{
#if IS_REACHABLE(CONFIG_CP_PMIC)
	int otp_version;

	if (!mc->pmic_dev)
		return;

	otp_version = pmic_get_otp(mc->pmic_dev);
	if (otp_version < 0)
		mif_info("PMIC OTP Version read fail\n");
	else
		mif_info("PMIC OTP Version %#x\n", otp_version);

	pmic_warm_reset_sequence(mc->pmic_dev);
#endif
}

static int power_reset_dump_cp(struct modem_ctl *mc, bool silent)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct s5400_pcie *s5400_pcie = NULL;

	mif_info("%s: +++\n", mc->name);

	clear_boot_stage(mc);

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mc->phone_state = STATE_CRASH_EXIT;
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem crash, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	drain_workqueue(mc->wakeup_wq);
	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev)
		s5400_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s5400_pcie && s5400_pcie->link_status == 1) {
		mif_info("link_status:%d\n", s5400_pcie->link_status);
		s5400_pcie_save_state(mc->s51xx_pdev);
		pcie_clean_dislink(mc);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI],
			   silent ? 0 : 1, 0);

	mif_info("s5100_cp_reset_required:%d\n", mc->s5100_cp_reset_required);
	if (mc->s5100_cp_reset_required)
		gpio_power_offon_cp(mc);
	else
		gpio_power_wreset_cp(mc);

	s5400_pmic_warm_reset(mc);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	print_mc_state(mc);

	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem crash\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_info("---\n");
	return 0;
}

static int power_reset_warm_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct s5400_pcie *s5400_pcie = NULL;

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mif_info("%s: +++\n", mc->name);

	mc->phone_state = STATE_CRASH_EXIT;
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem power reset, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	drain_workqueue(mc->wakeup_wq);

	if (mc->phone_state != STATE_OFFLINE) {
		change_modem_state(mc, STATE_RESET);
		msleep(STATE_RESET_INTERVAL_MS);
	}
	change_modem_state(mc, STATE_OFFLINE);

	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev)
		s5400_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s5400_pcie && s5400_pcie->link_status == 1) {
		mif_info("link_status:%d\n", s5400_pcie->link_status);
		s5400_pcie_save_state(mc->s51xx_pdev);
		pcie_clean_dislink(mc);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	mif_info("s5100_cp_reset_required:%d\n", mc->s5100_cp_reset_required);
	if (mc->s5100_cp_reset_required)
		gpio_power_offon_cp(mc);
	else
		gpio_power_wreset_cp(mc);

	s5400_pmic_warm_reset(mc);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	print_mc_state(mc);

	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem power reset!\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_info("---\n");
	return 0;
}

static int power_reset_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	struct s5400_pcie *s5400_pcie = NULL;

	mif_info("%s: +++\n", mc->name);

	if (ld->sbd_ipc && hrtimer_active(&mld->sbd_print_timer))
		hrtimer_cancel(&mld->sbd_print_timer);

	mc->phone_state = STATE_OFFLINE;
	pcie_clean_dislink(mc);

	if (mc->s51xx_pdev)
		s5400_pcie = pci_get_drvdata(mc->s51xx_pdev);

	if (s5400_pcie && s5400_pcie->link_status == 1) {
		mif_info("link_status:%d\n", s5400_pcie->link_status);
		pcie_clean_dislink(mc);
	}

	gpio_power_offon_cp(mc);
	print_mc_state(mc);

	mif_info("---\n");
	return 0;
}

static int silent_reset_cp(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret;

	mif_info("%s: +++\n", mc->name);

	if (!cpif_wake_lock_active(mc->ws))
		cpif_wake_lock(mc->ws);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 0, 0);

	init_ctrl_msg(&mld->ap2cp_msg);
	init_ctrl_msg(&mld->cp2ap_msg);

	if (init_control_messages(mc))
		mif_err("Failed to initialize control messages\n");

	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);
	atomic_set(&mld->forced_cp_crash, 0);

	mif_info("Set link mode to LINK_MODE_BOOT.\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);
	mc->phone_state = STATE_BOOTING;

	if (ld->link_start_normal_boot) {
		mif_info("link_start_normal_boot\n");
		ld->link_start_normal_boot(ld, mc->iod);
	}

	ret = modem_ctrl_check_offset_data(mc);
	if (ret) {
		mif_err("modem_ctrl_check_offset_data() error:%d\n", ret);
		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int check_cp_status(struct modem_ctl *mc, unsigned int count, bool check_msi)
{
	const char *status_name = check_msi ? "boot_stage" : "CP2AP_WAKEUP";
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	bool check_done = false;
	int cnt = 0;
	int val;

	do {
		if (check_msi) {
			val = (int)ioread32(mld->msi_reg_base +
					    offsetof(struct msi_reg_type, boot_stage));
			if (val == BOOT_STAGE_5400_DONE_MASK) {
				check_done = true;
				break;
			}
		} else {
			val = mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], false);
			if (val == 1) {
				check_done = true;
				break;
			}
		}

		mif_info_limited("%s == 0x%X (cnt %d)\n", status_name, val, cnt);
		msleep(20);
	} while (++cnt < count);

	if (!check_done) {
		mif_err("ERR! %s == 0x%X (cnt %d)\n", status_name, val, cnt);
		return -EFAULT;
	}

	mif_info("%s == 0x%X (cnt %d)\n", status_name, val, cnt);
	if (cnt == 0)
		msleep(20);

	return 0;
}

static int check_boot_status(struct modem_ctl *mc, unsigned int count, bool check_bl1)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	u32 val, otp_ver, sub_boot_stage;
	bool check_done = false;
	int cnt = 0;

	do {
		msleep(20);

		val = ioread32(mld->msi_reg_base +
			       offsetof(struct msi_reg_type, boot_stage));
		otp_ver = ioread32(mld->msi_reg_base +
				   offsetof(struct msi_reg_type, otp_version));
		sub_boot_stage = ioread32(mld->msi_reg_base +
					  offsetof(struct msi_reg_type, sub_boot_stage));
		mif_info_limited("boot_stage: %X sub_boot_stage: %X otp_version: %X (cnt %d)\n",
				 val, sub_boot_stage, otp_ver, cnt);
		if (val == (check_bl1 ? BOOT_STAGE_BL1_DOWNLOAD_DONE_MASK
				      : BOOT_STAGE_5400_DONE_MASK)) {
			check_done = true;
			break;
		}
	} while (++cnt < count);

	if (!check_done) {
		mif_err("ERR! boot_stage == 0x%X (cnt %d)\n", val, cnt);
		goto status_error;
	}

	mif_info("boot_stage == 0x%X (cnt %d)\n", val, cnt);

	return 0;

status_error:
	print_msi_space(mc);
	if (mc->pcie_powered_on && google_pcie_link_status(mc->pcie_ch_num)) {
		print_ep_config_space(mc);
		print_doorbell_region(mc);
	}
	return -EFAULT;
}

static int set_cp_rom_boot_img(struct mem_link_device *mld)
{
	struct link_device *ld = &mld->link_dev;
	struct modem_ctl *mc = ld->mc;
	struct modem_data *modem = mc->mdm_data;
	unsigned long boot_img_addr;

	if (!(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)) {
		mif_err("Invalid attr:0x%lx\n", mld->attrs);
		return -EPERM;
	}

	if (!mld->msi_reg_base) {
		mif_err("MSI region is not assigned yet\n");
		return -EINVAL;
	}

	boot_img_addr = cp_shmem_get_base(modem->cp_num, SHMEM_IPC) + mld->boot_img_offset;

	iowrite32(PADDR_LO(boot_img_addr),
		  mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_lo));
	iowrite32(PADDR_HI(boot_img_addr),
		  mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_hi));
	iowrite32(mld->boot_img_size,
		  mld->msi_reg_base + offsetof(struct msi_reg_type, img_size));

	mif_info("boot_img addr:0x%lX size:0x%X\n", boot_img_addr, mld->boot_img_size);

	s5400_pcie_send_doorbell_int(mc->s51xx_pdev, mld->intval_ap2cp_msg);

	return 0;
}

static void debug_cp_rom_boot_img(struct mem_link_device *mld)
{
	unsigned char str[64 * 3];
	u8 __iomem *img_base;
	u32 img_size;

	if (!(mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)) {
		mif_err("Invalid attr:0x%lx\n", mld->attrs);
		return;
	}

	img_base = mld->base + mld->boot_img_offset;
	img_size = ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, img_size));

	mif_err("boot_stage:0x%X err_report:0x%X img_lo:0x%X img_hi:0x%X img_size:0x%X\n",
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, boot_stage)),
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, err_report)),
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_lo)),
		ioread32(mld->msi_reg_base + offsetof(struct msi_reg_type, img_addr_hi)),
		img_size);

	if (img_size > 64)
		img_size = 64;

	dump2hex(str, img_size ? img_size * 3 : 1, img_base, img_size);
	mif_err("img_content:%s\n", str);
}

static int start_normal_boot(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_info("+++\n");

	if (init_control_messages(mc))
		mif_err("Failed to initialize control messages\n");

	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);
	atomic_set(&mld->forced_cp_crash, 0);

	mif_info("Set link mode to LINK_MODE_BOOT.\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);

	mif_info("Disable phone active interrupt.\n");
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mc->phone_state = STATE_BOOTING;

	if (ld->link_start_normal_boot) {
		mif_info("link_start_normal_boot\n");
		ld->link_start_normal_boot(ld, mc->iod);
	}

	ret = modem_ctrl_check_offset_data(mc);
	if (ret) {
		mif_err("modem_ctrl_check_offset_data() error:%d\n", ret);
		return ret;
	}

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		ret = register_pcie(ld);
		if (ret < 0) {
			mif_err("ERR! no PCIe endpoint for the ROM boot (err %d)\n", ret);
			goto status_error;
		}
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_cp_status(mc, 200, true);
		if (ret < 0)
			goto status_error;

		s5400_poweroff_pcie(mc, false);

		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		s5400_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	} else {
		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		register_pcie(ld);
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int complete_normal_boot(struct modem_ctl *mc)
{
	unsigned long remain;
	int err = 0;

	mif_info("+++\n");

	reinit_completion(&mc->init_cmpl);
	remain = wait_for_completion_timeout(&mc->init_cmpl, MIF_INIT_TIMEOUT);
	if (remain == 0) {
		mif_err("T-I-M-E-O-U-T\n");
		return -EAGAIN;
	}

	mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], true);

	err = register_phone_active_interrupt(mc);
	if (err)
		mif_err("Err: register_phone_active_interrupt:%d\n", err);
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	err = register_cp2ap_wakeup_interrupt(mc);
	if (err)
		mif_err("Err: register_cp2ap_wakeup_interrupt:%d\n", err);
	mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	if (mc->mdm_data->mif_off_during_volte) {
		register_cp_wrst_interrupt(mc);
		mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
	}
#endif

	print_mc_state(mc);

	mc->device_reboot = false;
	mc->cp_ever_powered_on = true;

	change_modem_state(mc, STATE_ONLINE);

	print_mc_state(mc);
	mif_info("---\n");

	return err;
}

static int start_normal_boot_bl1(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_info("+++\n");

	if (init_control_messages(mc))
		mif_err("Failed to initialize control messages\n");

	if (timer_pending(&mld->crash_ack_timer))
		timer_delete(&mld->crash_ack_timer);
	atomic_set(&mld->forced_cp_crash, 0);

	mif_info("Set link mode to LINK_MODE_BOOT.\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);

	mif_info("Disable phone active interrupt.\n");
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mc->phone_state = STATE_BOOTING;

	if (ld->link_start_normal_boot) {
		mif_info("link_start_normal_boot\n");
		ld->link_start_normal_boot(ld, mc->iod);
	}

	ret = modem_ctrl_check_offset_data(mc);
	if (ret) {
		mif_err("modem_ctrl_check_offset_data() error:%d\n", ret);
		return ret;
	}

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		ret = register_pcie(ld);
		if (ret < 0)
			goto status_error;
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, true);
		if (ret < 0)
			goto status_error;
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int start_normal_boot_bootloader(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;
	int val;

	mif_info("+++\n");

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		iowrite32(0, mld->msi_reg_base +
			     offsetof(struct msi_reg_type, boot_stage));
		val = (int)ioread32(mld->msi_reg_base +
				    offsetof(struct msi_reg_type, boot_stage));
		mif_info("Clear boot_stage == 0x%X\n", val);

		s5400_poweroff_pcie(mc, false);

		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		s5400_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		return ret;
	}

	mif_info("---\n");
	return 0;
}

static int trigger_cp_crash_internal(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	char reason[CP_CRASH_INFO_SIZE] = "Forced crash call";
	u32 crash_type;

	if (ld->crash_reason.type == CRASH_REASON_NONE)
		ld->crash_reason.type = CRASH_REASON_MIF_FORCED;
	crash_type = ld->crash_reason.type;

	if (strlen(ld->crash_reason.string) > 0)
		scnprintf(reason, CP_CRASH_INFO_SIZE, "Forced crash call by %s",
			  ld->crash_reason.string);

	mif_err("+++\n");

	if (mc->device_reboot) {
		mif_err("skip cp crash : device is rebooting..!!!\n");
		goto exit;
	}

	print_mc_state(mc);
	google_pcie_dump_debug(mc->pcie_ch_num);

	if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE], true) == 1)
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI], 1, 0);
	else
		mif_err("do not need to set dump_noti\n");

	ld->link_trigger_cp_crash(mld, crash_type, reason);

exit:
	mif_err("---\n");
	return 0;
}

static void trigger_cp_crash_work(struct work_struct *ws)
{
	struct modem_ctl *mc = container_of(ws, struct modem_ctl, crash_work);

	trigger_cp_crash_internal(mc);
}

static int trigger_cp_crash(struct modem_ctl *mc)
{
	queue_work(mc->crash_wq, &mc->crash_work);
	return 0;
}

static int s5400_force_crash_notifier(struct notifier_block *nb,
				      unsigned long action, void *nb_data)
{
	struct modem_ctl *mc = container_of(nb, struct modem_ctl, force_crash_nb);
	struct link_device *ld = get_current_link(mc->bootd);
	const char *buf = nb_data;

	if (buf && strlen(buf) > 0)
		strscpy(ld->crash_reason.string, buf, CP_CRASH_INFO_SIZE);

	ld->crash_reason.type = CRASH_REASON_MIF_FORCED;
	mc->ops.trigger_cp_crash(mc);
	return 0;
}

static int start_dump_boot(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int err;

	mif_err("+++\n");

	mc->phone_state = STATE_CRASH_EXIT;

	if (!ld->link_start_dump_boot) {
		mif_err("%s: link_start_dump_boot is null\n", ld->name);
		return -EFAULT;
	}

	err = ld->link_start_dump_boot(ld, mc->bootd);
	if (err)
		return err;

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		err = register_pcie(ld);
		if (err < 0) {
			mif_err("ERR! no PCIe endpoint for the ROM boot (err %d)\n", err);
			goto status_error;
		}
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		err = check_cp_status(mc, 200, true);
		if (err < 0)
			goto status_error;

		s5400_poweroff_pcie(mc, false);

		err = check_cp_status(mc, 200, false);
		if (err < 0)
			goto status_error;

		s5400_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	} else {
		err = check_cp_status(mc, 200, false);
		if (err < 0)
			goto status_error;

		register_pcie(ld);
	}

status_error:
	if (err < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", err);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		return err;
	}

	mif_err("---\n");
	return err;
}

static int start_dump_boot_bl1(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;

	mif_err("+++\n");

	mc->phone_state = STATE_CRASH_EXIT;

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during modem crash, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	if (!ld->link_start_dump_boot) {
		mif_err("%s: link_start_dump_boot is null\n", ld->name);
		ret = -EFAULT;
		goto error;
	}

	ret = ld->link_start_dump_boot(ld, mc->bootd);
	if (ret)
		goto error;

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		ret = register_pcie(ld);
		if (ret < 0)
			goto status_error;
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, true);
		if (ret < 0)
			goto status_error;
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
	}
error:
	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after modem crash!\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_err("---\n");
	return ret;
}

static int start_dump_boot_bootloader(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int ret = 0;
	int val;

	mif_err("+++\n");

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		if (mc->s51xx_pdev && mc->pcie_registered)
			set_cp_rom_boot_img(mld);

		ret = check_boot_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		iowrite32(0, mld->msi_reg_base +
			     offsetof(struct msi_reg_type, boot_stage));
		val = (int)ioread32(mld->msi_reg_base +
				    offsetof(struct msi_reg_type, boot_stage));
		mif_info("Clear boot_stage == 0x%X\n", val);

		s5400_poweroff_pcie(mc, false);

		ret = check_cp_status(mc, 200, false);
		if (ret < 0)
			goto status_error;

		s5400_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	}

status_error:
	if (ret < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", ret);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
		return ret;
	}

	mif_err("---\n");
	return ret;
}

static int start_dump_boot_partial(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->bootd);
	struct mem_link_device *mld = to_mem_link_device(ld);
	int err = 0;

	mif_err("+++\n");

	if (ld->link_prepare_normal_boot)
		ld->link_prepare_normal_boot(ld, mc->bootd);

	change_modem_state(mc, STATE_BOOTING);
	mif_info("Disable phone active interrupt.\n");
	mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_ACTIVE]);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);

	mc->phone_state = STATE_BOOTING;

	if (!cpif_wake_lock_active(mc->ws)) {
		mif_info("Acquiring wakelock during partial reset, timeout: %dms!\n",
			 CRASH_WAKELOCK_TIMEOUT_MS);
		cpif_wake_lock_timeout(mc->ws, msecs_to_jiffies(CRASH_WAKELOCK_TIMEOUT_MS));
	}

	if (!ld->link_start_partial_boot) {
		mif_err("%s: link_start_partial_boot is null\n", ld->name);
		err = -EFAULT;
		goto error;
	}

	err = ld->link_start_partial_boot(ld, mc->bootd);
	if (err)
		goto error;

	if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE) {
		err = check_cp_status(mc, 200, false);
		if (err < 0)
			goto status_error;

		s5400_poweron_pcie(mc, LINK_MODE_MAX_SPEED_BOOTING);
	} else {
		mif_err("ERR! LINK_ATTR_XMIT_BTDLR_PCIE is not set\n");
		err = -EFAULT;
		goto error;
	}

status_error:
	if (err < 0) {
		mif_err("ERR! check_cp_status fail (err %d)\n", err);
		if (mld->attrs & LINK_ATTR_XMIT_BTDLR_PCIE)
			debug_cp_rom_boot_img(mld);
	}

error:
	if (cpif_wake_lock_active(mc->ws)) {
		mif_info("Release wakelock after partial reset!\n");
		cpif_wake_unlock(mc->ws);
	}

	mif_err("---\n");
	return err;
}

static int s5400_poweroff_pcie(struct modem_ctl *mc, bool force_off)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
	bool in_pcie_recovery = false;
	bool force_crash = false;
	unsigned long flags;

	mutex_lock(&mc->pcie_onoff_lock);
	mutex_lock(&mc->pcie_check_lock);
	mif_debug("+++\n");

	if (!mc->pcie_powered_on &&
	    google_pcie_link_status(mc->pcie_ch_num) == 0) {
		mif_info("Skip pci power off: already powered off\n");
		goto exit;
	}

	if (!force_off) {
		spin_lock_irqsave(&mc->pcie_tx_lock, flags);
		spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);
		msleep(30);
		if (check_mem_link_tx_pending(mld) ||
		    mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true) == 1) {
			mif_info("Skip pci power off: condition not met\n");
			goto exit;
		}
	}

	set_pcie_msi_int(ld, false);

	if (mc->device_reboot) {
		mif_info("Skip pci power off: device is rebooting\n");
		goto exit;
	}

	if (mc->pcie_linkdown_retry_cnt > 0) {
		mif_info("clear linkdown_retry_cnt(%d)..!!!\n", mc->pcie_linkdown_retry_cnt);
		pcie_linkdown_history[pcie_linkdown_count++ % MAX_PCIE_EVENT_HISTORY] =
			mc->pcie_linkdown_retry_cnt;
		mc->pcie_linkdown_retry_cnt = 0;
	}

	if (mc->pcie_cto_retry_cnt > 0) {
		mif_info("clear cto_retry_cnt(%d)..!!!\n", mc->pcie_cto_retry_cnt);
		pcie_cto_history[pcie_cto_count++ % MAX_PCIE_EVENT_HISTORY] =
			mc->pcie_cto_retry_cnt;
		mc->pcie_cto_retry_cnt = 0;
	}

	if (google_pcie_is_link_down(mc->pcie_ch_num))
		in_pcie_recovery = true;

	if (google_pcie_is_cpl_timeout(mc->pcie_ch_num))
		in_pcie_recovery = true;

	if (google_pcie_link_status(mc->pcie_ch_num))
		cpif_google_pcie_check_pending_msi(mc);

	mc->pcie_powered_on = false;
	reinit_completion(&mc->pcie_power_on_cmpl);

	if (mc->s51xx_pdev &&
	    (mc->phone_state == STATE_ONLINE || mc->phone_state == STATE_BOOTING)) {
		mif_debug("save s5400_status - phone_state:%d\n", mc->phone_state);
		s5400_pcie_save_state(mc->s51xx_pdev);
	} else {
		mif_debug("ignore save_s5400_status - phone_state:%d\n", mc->phone_state);
	}

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 0, 5);
	print_mc_state(mc);

	CPIF_TIME_AND_CHECK("pcie_poweroff", PCIE_TIMEOUT_MS,
			    google_pcie_rc_poweroff(mc->pcie_ch_num));

	s5400_reset_iommu_mapping(mc);

	if (cpif_wake_lock_active(mc->ws))
		cpif_wake_unlock(mc->ws);

exit:
	mif_debug("---\n");
	mutex_unlock(&mc->pcie_check_lock);
	mutex_unlock(&mc->pcie_onoff_lock);

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	if (in_pcie_recovery && !mc->reserve_doorbell_int &&
	    check_mem_link_tx_pending(mld))
		mc->reserve_doorbell_int = true;

	if (mc->s51xx_pdev && !mc->device_reboot && mc->reserve_doorbell_int) {
		mif_debug("DBG: doorbell_reserved = %d\n", mc->reserve_doorbell_int);
		if (mc->pcie_powered_on) {
			mc->reserve_doorbell_int = false;
			if (s5400_pcie_send_doorbell_int(mc->s51xx_pdev,
							 mld->intval_ap2cp_msg) != 0)
				force_crash = true;
		} else if (mc->ap2cp_wakeup_wq) {
			queue_work(mc->ap2cp_wakeup_wq, &mc->ap2cp_wakeup_work);
		}
	}
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (unlikely(force_crash))
		s5100_force_crash_exit_ext(CRASH_REASON_PCIE_DOORBELL_FAILURE_POWEROFF);

	return 0;
}

static void s5400_pcie_recovery_reset(int ch_num)
{
	if (google_pcie_is_cpl_timeout(ch_num) ||
	    google_pcie_is_link_down(ch_num))
		google_pcie_rc_poweroff(ch_num);
}

static int s5400_poweron_pcie(struct modem_ctl *mc, enum link_mode mode)
{
	bool boot_on = (mode == LINK_MODE_MIN_SPEED_BOOTING);
	struct mem_link_device *mld;
	bool force_crash = false;
	struct link_device *ld;
	unsigned long flags;
	int speed, ret;

	if (!mc) {
		mif_err("Skip pci power on: mc is NULL\n");
		return 0;
	}

	ld = get_current_link(mc->iod);
	mld = to_mem_link_device(ld);

	if (mc->phone_state == STATE_OFFLINE) {
		mif_info("Skip pci power on: phone_state is OFFLINE\n");
		return 0;
	}

	mutex_lock(&mc->pcie_onoff_lock);
	mutex_lock(&mc->pcie_check_lock);
	mif_debug("+++ mode: %d\n", mode);
	if (mc->pcie_powered_on &&
	    google_pcie_link_status(mc->pcie_ch_num) != 0) {
		mif_info("Skip pci power on: already powered on\n");
		goto exit;
	}

	if (!boot_on &&
	    mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true) == 0) {
		mif_info("Skip pci power on: condition not met\n");
		goto exit;
	}

	if (mc->device_reboot) {
		mif_info("Skip pci power on: device is rebooting\n");
		goto exit;
	}

	if (!cpif_wake_lock_active(mc->ws))
		cpif_wake_lock(mc->ws);

	if (!boot_on) {
		mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], 1, 5);
		if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP], true) == 0)
			mif_err("Cannot set AP2CP_WAKEUP\n");
	}

	print_mc_state(mc);

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	s5400_pcie_recovery_reset(mc->pcie_ch_num);

	google_pcie_set_msi_ctrl_addr(mc->pcie_ch_num, shm_get_msi_base());

	if (mode == LINK_MODE_MIN_SPEED_BOOTING)
		speed = LINK_SPEED_GEN1;
	else
		speed = google_pcie_get_max_link_speed(mc->pcie_ch_num);

	CPIF_TIME_AND_CHECK("pcie_poweron", PCIE_TIMEOUT_MS,
			    ret = google_pcie_poweron_withspeed(mc->pcie_ch_num, speed));
	if (ret != 0) {
		if (boot_on) {
			mif_err("PCIe gen1 linkup with CP ROM failed.\n");
			logbuffer_log(mc->log, "PCIe gen1 linkup with CP ROM failed.");
		}
		goto exit;
	}

	if (mode == LINK_MODE_ADAPTIVE_SPEED_BOOTED && mc->pcie_dynamic_spd_enabled)
		google_pcie_rc_change_link_speed(mc->pcie_ch_num, LINK_SPEED_GEN1);

	s5400_setup_iommu_mapping(mc, boot_on);

	if (boot_on) {
		mif_info("PCIe gen1 linkup with CP ROM succeed.\n");
		mc->l1ss_disable = true;
	} else if (mc->phone_state == STATE_ONLINE) {
		mc->l1ss_disable = false;
	}

	mc->pcie_powered_on = true;
	complete_all(&mc->pcie_power_on_cmpl);

	if (mc->s51xx_pdev) {
		s5400_pcie_restore_state(mc->s51xx_pdev, boot_on);
		s5400_print_msi_register(mc->s51xx_pdev);
	} else {
		mif_err("DBG: MSI sfr not set up, yet(s51xx_pdev is NULL)");
	}

	set_pcie_msi_int(ld, true);
	pktproc_kick_rx_queues(mld);

	if (mc->s51xx_pdev && mc->pcie_registered &&
	    mc->phone_state != STATE_CRASH_EXIT) {
		logbuffer_log(mc->log, "DBG: doorbell: pcie_registered = %d",
			      mc->pcie_registered);
		if (s5400_pcie_send_doorbell_int(mc->s51xx_pdev,
						 mld->intval_ap2cp_pcie_link_ack) != 0) {
			mif_err("DBG: s5400_pcie_send_doorbell_int() failed !!!\n");
			s5100_force_crash_exit_ext(CRASH_REASON_PCIE_DOORBELL_FAILURE_POWERON);
		}
	}

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	if (mc->pcie_voice_call_on && mc->phone_state != STATE_CRASH_EXIT) {
		if (cpif_wake_lock_active(mc->ws))
			cpif_wake_unlock(mc->ws);

		mif_info("wakelock active = %d, voice status = %d\n",
			 cpif_wake_lock_active(mc->ws), mc->pcie_voice_call_on);
	}
#endif

exit:
	s5400_pcie_recovery_reset(mc->pcie_ch_num);

	mif_debug("---\n");
	mutex_unlock(&mc->pcie_check_lock);
	mutex_unlock(&mc->pcie_onoff_lock);

	spin_lock_irqsave(&mc->pcie_tx_lock, flags);
	if (mc->s51xx_pdev && mc->pcie_powered_on && mc->reserve_doorbell_int) {
		logbuffer_log(mc->log, "DBG: doorbell: doorbell_reserved = %d",
			      mc->reserve_doorbell_int);
		mc->reserve_doorbell_int = false;
		if (s5400_pcie_send_doorbell_int(mc->s51xx_pdev,
						 mld->intval_ap2cp_msg) != 0)
			force_crash = true;
	}
	spin_unlock_irqrestore(&mc->pcie_tx_lock, flags);

	if (unlikely(force_crash))
		s5100_force_crash_exit_ext(CRASH_REASON_PCIE_DOORBELL_FAILURE_POWERON);

	return 0;
}

static void s5400_set_pcie_irq_affinity(struct modem_ctl *mc)
{
	struct link_device *ld = get_current_link(mc->iod);
	struct mem_link_device *mld = to_mem_link_device(ld);
#if IS_ENABLED(CONFIG_CP_PKTPROC)
	struct pktproc_adaptor *ppa = &mld->pktproc;
	unsigned int num_queue = 1;
	unsigned int i;

	if (ppa->use_exclusive_irq)
		num_queue = ppa->num_queue;

	for (i = 0; i < num_queue; i++) {
		if (!ppa->q[i] || !ppa->q[i]->irq)
			break;

		irq_set_affinity_hint(ppa->q[i]->irq,
				      cpumask_of(mld->msi_irq_q_cpu[i]));
	}
#endif

	if (mld->msi_irq_base)
		irq_set_affinity_hint(mld->msi_irq_base,
				      cpumask_of(mld->msi_irq_base_cpu));
}

static int suspend_cp(struct modem_ctl *mc)
{
	if (!mc)
		return 0;

	do {
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
		if (mc->pcie_voice_call_on)
			break;
#endif
		if (mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP], true) == 1) {
			mif_info("abort suspend\n");
			return -EBUSY;
		}

		if (mc->cp_ever_powered_on && mc->phone_state != STATE_ONLINE) {
			mif_info("Abort suspend since CP state (%s) is not ONLINE\n",
				 cp_state_str(mc->phone_state));
			return -EBUSY;
		}
	} while (0);

	modem_ctrl_set_kerneltime(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 0, 0);
	mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], true);

	return 0;
}

static int resume_cp(struct modem_ctl *mc)
{
	if (!mc)
		return 0;

	s5400_set_pcie_irq_affinity(mc);

	modem_ctrl_set_kerneltime(mc);
	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], 1, 0);
	mif_gpio_get_value(&mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE], true);

	return 0;
}

static int s5400_pm_notifier(struct notifier_block *notifier,
			     unsigned long pm_event, void *v)
{
	struct modem_ctl *mc = container_of(notifier, struct modem_ctl, pm_notifier);
	unsigned long flags;
	int gpio_val;

	switch (pm_event) {
	case PM_SUSPEND_PREPARE:
		mif_info("Suspend prepare\n");

		spin_lock_irqsave(&mc->pcie_pm_lock, flags);
		mc->pcie_pm_suspended = true;
		spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);
		break;
	case PM_POST_SUSPEND:
		mif_info("Resume done\n");

		spin_lock_irqsave(&mc->pcie_pm_lock, flags);
		mc->pcie_pm_suspended = false;
		if (mc->pcie_pm_resume_wait) {
			mc->pcie_pm_resume_wait = false;
			gpio_val = mc->pcie_pm_resume_gpio_val;

			mif_err("cp2ap_wakeup work resume. gpio_val : %d\n", gpio_val);

			mc->apwake_irq_chip->irq_set_type(
				irq_get_irq_data(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num),
				gpio_val == 1 ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH);
			mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP]);

			queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
				      gpio_val == 1 ? &mc->wakeup_work : &mc->suspend_work);
		}
		spin_unlock_irqrestore(&mc->pcie_pm_lock, flags);
		break;
	default:
		mif_info("pm_event %lu\n", pm_event);
		break;
	}

	return NOTIFY_OK;
}

static void s5400_get_ops(struct modem_ctl *mc)
{
	mc->ops.power_on = power_on_cp;
	mc->ops.power_off = power_off_cp;
	mc->ops.power_shutdown = power_shutdown_cp;
	mc->ops.power_reset = power_reset_cp;
	mc->ops.power_reset_dump = power_reset_dump_cp;
	mc->ops.silent_reset = silent_reset_cp;
	mc->ops.power_reset_partial = power_reset_partial_cp;
	mc->ops.power_reset_warm = power_reset_warm_cp;

	mc->ops.start_normal_boot = start_normal_boot;
	mc->ops.complete_normal_boot = complete_normal_boot;
	mc->ops.start_normal_boot_bl1 = start_normal_boot_bl1;
	mc->ops.start_normal_boot_bootloader = start_normal_boot_bootloader;

	mc->ops.start_dump_boot = start_dump_boot;
	mc->ops.start_dump_boot_bl1 = start_dump_boot_bl1;
	mc->ops.start_dump_boot_bootloader = start_dump_boot_bootloader;
	mc->ops.start_dump_boot_partial = start_dump_boot_partial;
	mc->ops.trigger_cp_crash = trigger_cp_crash;

	mc->ops.suspend = suspend_cp;
	mc->ops.resume = resume_cp;
}

static struct device_node *s5400_lines_node(struct device_node *np)
{
	struct device_node *modem;

	if (of_property_present(np, "ap2cp-wakeup-gpios"))
		return of_node_get(np);
	modem = of_find_compatible_node(NULL, NULL, "samsung,s5400-modem");
	return modem ?: of_node_get(np);
}

static int s5400_get_pdata(struct modem_ctl *mc, struct modem_data *pdata)
{
	struct platform_device *pdev = to_platform_device(mc->dev);
	struct device_node *np = pdev->dev.of_node;
	struct device_node *lines;
	unsigned int i;

	mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR].label = "AP2CP_CP_PWR";
	mc->cp_gpio[CP_GPIO_AP2CP_NRESET].label = "AP2CP_NRESET";
	mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].label = "AP2CP_WAKEUP";
	mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI].label = "AP2CP_DUMP_NOTI";
	mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE].label = "AP2CP_AP_ACTIVE";
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N].label = "AP2CP_CP_WRST_N";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N].label = "CP2AP_CP_WRST_N";
	mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N].label = "AP2CP_PM_WRST_N";
#endif
	mc->cp_gpio[CP_GPIO_CP2AP_PS_HOLD].label = "CP2AP_PS_HOLD";
	mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP].label = "CP2AP_WAKEUP";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE].label = "CP2AP_CP_ACTIVE";
	mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N].label = "AP2CP_PARTIAL_RST_N";

	mc->cp_gpio[CP_GPIO_AP2CP_CP_PWR].node_name = "ap2cp-cp-pwr-on";
	mc->cp_gpio[CP_GPIO_AP2CP_NRESET].node_name = "ap2cp-nreset";
	mc->cp_gpio[CP_GPIO_AP2CP_WAKEUP].node_name = "ap2cp-wakeup";
	mc->cp_gpio[CP_GPIO_AP2CP_DUMP_NOTI].node_name = "ap2cp-dump-noti";
	mc->cp_gpio[CP_GPIO_AP2CP_AP_ACTIVE].node_name = "ap2cp-pda-active";
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	mc->cp_gpio[CP_GPIO_AP2CP_CP_WRST_N].node_name = "ap2cp-cp-wrst";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N].node_name = "cp2ap-cp-wrst";
	mc->cp_gpio[CP_GPIO_AP2CP_PM_WRST_N].node_name = "ap2cp-pm-wrst";
#endif
	mc->cp_gpio[CP_GPIO_CP2AP_PS_HOLD].node_name = "cp2ap-ps-hold";
	mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP].node_name = "cp2ap-wakeup";
	mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE].node_name = "cp2ap-phone-active";
	mc->cp_gpio[CP_GPIO_AP2CP_PARTIAL_RST_N].node_name = "ap2cp-partial-rst-n";

	mc->cp_gpio[CP_GPIO_CP2AP_WAKEUP].irq_type = CP_GPIO_IRQ_CP2AP_WAKEUP;
	mc->cp_gpio[CP_GPIO_CP2AP_CP_ACTIVE].irq_type = CP_GPIO_IRQ_CP2AP_CP_ACTIVE;
#if !IS_ENABLED(CONFIG_CP_WRESET_WA)
	if (pdata->mif_off_during_volte)
		mc->cp_gpio[CP_GPIO_CP2AP_CP_WRST_N].irq_type = CP_GPIO_IRQ_CP2AP_CP_WRST_N;
#endif

	lines = s5400_lines_node(np);
	for (i = 0; i < CP_GPIO_MAX; i++) {
		struct gpio_desc *desc;

		if (!mc->cp_gpio[i].node_name)
			continue;
		desc = devm_fwnode_gpiod_get(&pdev->dev, of_fwnode_handle(lines),
					     mc->cp_gpio[i].node_name, GPIOD_ASIS,
					     mc->cp_gpio[i].label);
		if (PTR_ERR(desc) == -ENOENT)
			continue;
		if (IS_ERR(desc)) {
			of_node_put(lines);
			return dev_err_probe(&pdev->dev, PTR_ERR(desc), "%s\n",
					     mc->cp_gpio[i].label);
		}

		mc->cp_gpio[i].desc = desc;
		mc->cp_gpio[i].valid = true;
		gpiod_set_consumer_name(desc, mc->cp_gpio[i].label);

		if (!strncmp(mc->cp_gpio[i].label, "AP2CP", 5))
			gpiod_direction_output_raw(desc, 0);
		else
			gpiod_direction_input(desc);

		if (mc->cp_gpio[i].irq_type != CP_GPIO_IRQ_NONE) {
			mc->cp_gpio_irq[mc->cp_gpio[i].irq_type].num =
				gpiod_to_irq(desc);

			if (i == CP_GPIO_CP2AP_CP_ACTIVE)
				mc->cp_gpio_irq[mc->cp_gpio[i].irq_type].not_alive =
					pdata->cp2ap_active_not_alive;
		}
	}

	of_node_put(lines);

	for (i = 0; i < CP_GPIO_MAX; i++) {
		if (!mc->cp_gpio[i].valid) {
			mif_err("Missing some of GPIOs %s\n",
				mc->cp_gpio[i].node_name);
			return -EINVAL;
		}
	}

	mif_dt_read_u32(np, "pci_ch_num", mc->pcie_ch_num);
	mif_info("PCIe Channel Number:%d\n", mc->pcie_ch_num);

	mc->sbi_crash_type_mask = pdata->sbi_crash_type_mask;
	mc->sbi_crash_type_pos = pdata->sbi_crash_type_pos;

	mc->sbi_ds_det_mask = pdata->sbi_ds_det_mask;
	mc->sbi_ds_det_pos = pdata->sbi_ds_det_pos;

	mc->pcie_dynamic_spd_enabled = of_property_read_bool(np, "use-dynamic-link-spd");
	if (of_property_read_u32(np, "tp-threshold", &mc->tp_threshold))
		mc->tp_threshold = DEFAULT_TP_THRESHOLD;
	if (of_property_read_u32(np, "tp-hysteresis", &mc->tp_hysteresis))
		mc->tp_hysteresis = DEFAULT_TP_HYSTERESIS;

	mif_info("PCIe dynamic link speed: enable=%d, threshold=%u, hysteresis=%u\n",
		 mc->pcie_dynamic_spd_enabled, mc->tp_threshold, mc->tp_hysteresis);

	return 0;
}

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
static int s5400_wait_for_pcie_power(struct modem_ctl *mc)
{
	unsigned long timeout = msecs_to_jiffies(PCIE_TIMEOUT_MS);

	if (mc->pcie_powered_on)
		return 0;

	if (!wait_for_completion_timeout(&mc->pcie_power_on_cmpl, timeout)) {
		mif_err("Timeout waiting for modem PCIe to power on\n");
		return -ETIMEDOUT;
	}

	return 0;
}

static int s5400_call_state_notifier(struct notifier_block *nb,
				     unsigned long action, void *nb_data)
{
	struct modem_ctl *mc = container_of(nb, struct modem_ctl, call_state_nb);

	mif_info("call event = %lu\n", action);
	switch (action) {
	case MODEM_VOICE_CALL_OFF:
		mc->pcie_voice_call_on = false;
		if (mc->mdm_data->mif_off_during_volte) {
			mif_disable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
			synchronize_irq(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num);
			cpif_wake_unlock(mc->ws_wrst);
			logbuffer_log(mc->log, "released wrst wakelock after voice call");
		}
		queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
			      &mc->call_off_work);
		break;
	case MODEM_VOICE_CALL_ON:
		if (s5400_wait_for_pcie_power(mc))
			return NOTIFY_BAD;

		mc->pcie_voice_call_on = true;
		if (mc->mdm_data->mif_off_during_volte)
			mif_enable_irq(&mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N]);
		queue_work_on(RUNTIME_PM_AFFINITY_CORE, mc->wakeup_wq,
			      &mc->call_on_work);
		break;
	default:
		mif_err("undefined call event = %lu\n", action);
		break;
	}

	return NOTIFY_DONE;
}
#endif

static int send_panic_to_cp_notifier(struct notifier_block *nb,
				     unsigned long action, void *nb_data)
{
	struct modem_ctl *mc = container_of(nb, struct modem_ctl, send_panic_nb);
	struct modem_data *modem = mc->mdm_data;

	if (modem && modem->mld) {
		mif_err("Send CMD_KERNEL_PANIC message to CP\n");
		send_ipc_irq(modem->mld, cmd2int(CMD_KERNEL_PANIC));
	}

	return NOTIFY_DONE;
}

int s5400_init_modemctl_device(struct modem_ctl *mc, struct modem_data *pdata)
{
	struct platform_device *pdev = to_platform_device(mc->dev);
	int ret = 0;

	s5100_set_global_mc(mc);
	s5400_get_ops(mc);
	if (s5400_get_pdata(mc, pdata)) {
		mif_err("DT error: failed to parse\n");
		ret = -EINVAL;
		goto err_dt_parse;
	}
	dev_set_drvdata(mc->dev, mc);

	mc->ws = cpif_wake_lock_register(&pdev->dev, "s5100_wake_lock");
	if (!mc->ws) {
		mif_err("s5100_wake_lock: wakeup_source_register fail\n");
		ret = -EINVAL;
		goto err_wake_lock_register;
	}

	if (pdata->mif_off_during_volte) {
		mc->ws_wrst = cpif_wake_lock_register(&pdev->dev, "s5100_wrst_wake_lock");
		if (!mc->ws_wrst) {
			mif_err("s5100_wrst_wake_lock: wakeup_source_register fail\n");
			ret = -EINVAL;
			goto err_ws_wrst;
		}
	}

	mutex_init(&mc->pcie_onoff_lock);
	mutex_init(&mc->pcie_check_lock);
	spin_lock_init(&mc->pcie_tx_lock);
	spin_lock_init(&mc->pcie_pm_lock);
	spin_lock_init(&mc->power_stats_lock);

	mif_gpio_set_value(&mc->cp_gpio[CP_GPIO_AP2CP_NRESET], 0, 0);

	mif_info("Register GPIO interrupts\n");
	mc->apwake_irq_chip = irq_get_chip(mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_WAKEUP].num);
	if (!mc->apwake_irq_chip) {
		mif_err("Can't get irq_chip structure!!!!\n");
		ret = -EINVAL;
		goto err_irq_get_chip;
	}

	if (pdata->mif_off_during_volte) {
		mc->cp_wrst_irq_chip = irq_get_chip(
			mc->cp_gpio_irq[CP_GPIO_IRQ_CP2AP_CP_WRST_N].num);
		if (!mc->cp_wrst_irq_chip) {
			mif_err("Can't get irq_chip structure!!!!\n");
			ret = -EINVAL;
			goto err_irq_get_chip;
		}
	}

	mc->wakeup_wq = create_singlethread_workqueue("cp2ap_wakeup_wq");
	if (!mc->wakeup_wq) {
		mif_err("%s: ERR! fail to create wakeup_wq\n", mc->name);
		ret = -EINVAL;
		goto err_irq_get_chip;
	}
	INIT_WORK(&mc->wakeup_work, cp2ap_wakeup_work);
	INIT_WORK(&mc->suspend_work, cp2ap_suspend_work);

	mc->ap2cp_wakeup_wq = create_singlethread_workqueue("ap2cp_wakeup_wq");
	if (!mc->ap2cp_wakeup_wq) {
		mif_err("%s: ERR! fail to create ap2cp_wakeup_wq\n", mc->name);
		ret = -EINVAL;
		goto err_ap2cp_wq;
	}
	INIT_WORK(&mc->ap2cp_wakeup_work, ap2cp_wakeup_work);

	mc->crash_wq = create_singlethread_workqueue("trigger_cp_crash_wq");
	if (!mc->crash_wq) {
		mif_err("%s: ERR! fail to create crash_wq\n", mc->name);
		ret = -EINVAL;
		goto err_crash_wq;
	}
	INIT_WORK(&mc->crash_work, trigger_cp_crash_work);

	mc->reboot_nb.notifier_call = s5400_reboot_handler;
	register_reboot_notifier(&mc->reboot_nb);

	mc->pm_notifier.notifier_call = s5400_pm_notifier;
	ret = register_pm_notifier(&mc->pm_notifier);
	if (ret) {
		mif_err("failed to register PM notifier_call\n");
		goto err_pm_notifier;
	}

	mc->send_panic_nb.notifier_call = send_panic_to_cp_notifier;
	ret = atomic_notifier_chain_register(&panic_notifier_list, &mc->send_panic_nb);
	if (ret < 0) {
		mif_err("failed to register panic notifier_call\n");
		goto err_panic_notifier;
	}

#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	INIT_WORK(&mc->call_on_work, voice_call_on_work);
	INIT_WORK(&mc->call_off_work, voice_call_off_work);

	mc->call_state_nb.notifier_call = s5400_call_state_notifier;
	ret = register_modem_voice_call_event_notifier(&mc->call_state_nb);
	if (ret < 0) {
		mif_err("failed to register modem voice call event notifier_call\n");
		goto err_modem_vce_notifier;
	}
#endif

	mc->force_crash_nb.notifier_call = s5400_force_crash_notifier;
	ret = register_modem_force_crash_handler(&mc->force_crash_nb);
	if (ret < 0) {
		mif_err("failed to register forced crash notifier: %d\n", ret);
		goto err_force_crash_notifier;
	}

	if (sysfs_create_group(&pdev->dev.kobj, &dynamic_pcie_spd_group))
		mif_err("failed to create sysfs node for dynamic_pcie_spd\n");

	if (sysfs_create_group(&pdev->dev.kobj, &s5100_sim_group))
		mif_err("failed to create sysfs node related sim\n");

	if (sysfs_create_group(&pdev->dev.kobj, &s5400_modem_group))
		mif_err("failed to create sysfs node related modem\n");

	ret = device_create_file(&pdev->dev, &dev_attr_s5100_wake_lock);
	if (ret) {
		mif_err("%s: couldn't create s5100_wake_lock(%d)\n", __func__, ret);
		goto err_dev_create_file;
	}

	ret = device_create_file(&pdev->dev, &dev_attr_s5100_wrst_wake_lock);
	if (ret) {
		mif_err("%s: couldn't create s5100_wrst_wake_lock(%d)\n", __func__, ret);
		goto err_dev_create_wrst;
	}

	return 0;

err_dev_create_wrst:
	device_remove_file(&pdev->dev, &dev_attr_s5100_wake_lock);
err_dev_create_file:
	sysfs_remove_group(&pdev->dev.kobj, &s5400_modem_group);
	sysfs_remove_group(&pdev->dev.kobj, &s5100_sim_group);
	sysfs_remove_group(&pdev->dev.kobj, &dynamic_pcie_spd_group);
	unregister_modem_force_crash_handler(&mc->force_crash_nb);
err_force_crash_notifier:
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	unregister_modem_voice_call_event_notifier(&mc->call_state_nb);
err_modem_vce_notifier:
#endif
	atomic_notifier_chain_unregister(&panic_notifier_list, &mc->send_panic_nb);
err_panic_notifier:
	unregister_pm_notifier(&mc->pm_notifier);
err_pm_notifier:
	unregister_reboot_notifier(&mc->reboot_nb);
	destroy_workqueue(mc->crash_wq);
err_crash_wq:
	destroy_workqueue(mc->ap2cp_wakeup_wq);
err_ap2cp_wq:
	destroy_workqueue(mc->wakeup_wq);
err_irq_get_chip:
	if (pdata->mif_off_during_volte)
		cpif_wake_lock_unregister(mc->ws_wrst);
err_ws_wrst:
	cpif_wake_lock_unregister(mc->ws);
err_wake_lock_register:
err_dt_parse:
	s5100_set_global_mc(NULL);
	return ret;
}

void s5400_uninit_modemctl_device(struct modem_ctl *mc, struct modem_data *pdata)
{
	struct device *dev = mc->dev;

	device_remove_file(dev, &dev_attr_s5100_wrst_wake_lock);
	device_remove_file(dev, &dev_attr_s5100_wake_lock);
	sysfs_remove_group(&dev->kobj, &s5400_modem_group);
	sysfs_remove_group(&dev->kobj, &s5100_sim_group);
	sysfs_remove_group(&dev->kobj, &dynamic_pcie_spd_group);
	unregister_modem_force_crash_handler(&mc->force_crash_nb);
#if IS_ENABLED(CONFIG_CPIF_AP_SUSPEND_DURING_VOICE_CALL)
	unregister_modem_voice_call_event_notifier(&mc->call_state_nb);
#endif
	atomic_notifier_chain_unregister(&panic_notifier_list, &mc->send_panic_nb);
	unregister_pm_notifier(&mc->pm_notifier);
	unregister_reboot_notifier(&mc->reboot_nb);
	destroy_workqueue(mc->crash_wq);
	destroy_workqueue(mc->ap2cp_wakeup_wq);
	destroy_workqueue(mc->wakeup_wq);
	mutex_destroy(&mc->pcie_check_lock);
	mutex_destroy(&mc->pcie_onoff_lock);
	cpif_wake_lock_unregister(mc->ws);
	if (pdata->mif_off_during_volte)
		cpif_wake_lock_unregister(mc->ws_wrst);
	s5100_set_global_mc(NULL);
}
