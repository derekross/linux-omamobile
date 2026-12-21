// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU RV33 controller and validation interface.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0),
 * commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2:
 *   drivers/misc/mediatek/apusys/apusys_rv/apu_rproc.c
 *   drivers/misc/mediatek/apusys/apusys_rv/2.0/mt6878_plat.c
 *   drivers/misc/mediatek/apusys/apusys_rv/apu_config.c
 *   drivers/misc/mediatek/apusys/apusys_rv/apu_excep.c
 * Copyright (c) 2020-2022 MediaTek Inc.
 *
 * The MT6878 platform flags in the stock source include F_PRELOAD_FIRMWARE,
 * F_AUTO_BOOT, F_SECURE_BOOT and F_SECURE_COREDUMP: firmware is preloaded by
 * LK and started through ATF SMC calls. This port makes auto-boot opt-in so
 * bring-up can first probe the driver without touching the hardware, and
 * exposes the boot/reset/stop transitions through /dev/apusys and debugfs.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sched/clock.h>
#include <linux/seq_file.h>
#include <linux/string_choices.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <clocksource/arm_arch_timer.h>
#include <uapi/linux/mtk_apu.h>

#include "mtk-apu.h"
#include "mtk-apu-config.h"

#define APU_BOOT_TIMEOUT_MS	10000
/*
 * The RV33/MDW wire formats pass 32-bit device addresses (vendor mdw
 * rejects addresses with upper bits in MDW_IS_HIGHADDR). Vendor APU uses a
 * 34-bit mask and maps buffers through APU IOMMU/APUMMU; keep the same mask
 * so coherent IOVAs land in the APU_CODE aperture (1G..4G) as on stock.
 */
#define APU_DMA_MASK		DMA_BIT_MASK(34)

#define APU_DEEP_IDLE_LOCK_IPI		0x5a00
#define APU_DEEP_IDLE_UNLOCK_IPI	0x5a01
#define APU_DEEP_IDLE_PDN_UNLOCK	0x5a02

struct apu_dpidle_msg {
	u32 cmd;
	u32 ack;
};

/*
 * Vendor mt6878_init_remote_data_sync() writes these after APU top wake.
 * Keep this in the RV driver too so a boot path that powers on via
 * mtk_apu_power_locked() always performs the sync before SMC start.
 */
static void mtk_apu_mbox_sync(struct mtk_apu_dev *apu)
{
	writel(0xffffffff, apu->apu_mbox + APU_MBOX_D_ACX_LIMIT_OPP);
	writel(0, apu->apu_mbox + APU_MBOX_DRV_CFG_SYNC);
}

/*
 * Safe post-hang diagnostics. Only windows already touched by the driver,
 * ATF or vendor non-secure code are read: md32_sysctrl, apu_ao_ctl, apu_wdt
 * and apu_mbox. Never touch APU_ACC, TCM, APUMMU/CMU or the secure mblock.
 * MON_PC/LR/SP/MD32_STATUS are the same registers vendor apu_excep.c reads on
 * a WDT timeout.
 */
static void mtk_apu_dump_state(struct mtk_apu_dev *apu, const char *why)
{
	struct device *dev = apu->dev;
	struct apu_config_v1 *cfg = apu->conf_buf;
	const struct apu_logger_init_info *log;
	u32 inbox[APU_MBOX_HDR_SLOTS], outbox[APU_MBOX_HDR_SLOTS];
	int i;

	if (!apu->powered)
		return;

	for (i = 0; i < APU_MBOX_HDR_SLOTS; i++) {
		inbox[i] = readl(apu->apu_mbox + APU_MBOX_INBOX +
				 i * APU_MBOX_SLOT_SIZE);
		outbox[i] = readl(apu->apu_mbox + APU_MBOX_OUTBOX +
				  i * APU_MBOX_SLOT_SIZE);
	}

	dev_err(dev,
		"APU state (%s): sysctrl=0x%08x clk_en=0x%08x wake_mask0=0x%08x sysctrl_c0=0x%08x\n",
		why,
		readl(apu->md32_sysctrl + MD32_SYS_CTRL),
		readl(apu->md32_sysctrl + MD32_CLK_EN),
		readl(apu->md32_sysctrl + UP_WAKE_HOST_MASK0),
		readl(apu->md32_sysctrl + MD32_SYSCTRL_C0));
	dev_err(dev,
		"APU state (%s): mon_pc=0x%08x mon_lr=0x%08x mon_sp=0x%08x md32_status=0x%08x\n",
		why,
		readl(apu->md32_sysctrl + MON_PC),
		readl(apu->md32_sysctrl + MON_LR),
		readl(apu->md32_sysctrl + MON_SP),
		readl(apu->md32_sysctrl + MD32_STATUS));
	dev_err(dev,
		"APU state (%s): ao_pre_define=0x%08x ao_boot_ctrl=0x%08x ao_runstall=0x%08x wdt_int=0x%08x wdt_ctrl0=0x%08x\n",
		why,
		readl(apu->apu_ao_ctl + MD32_PRE_DEFINE),
		readl(apu->apu_ao_ctl + MD32_BOOT_CTRL),
		readl(apu->apu_ao_ctl + MD32_RUNSTALL),
		readl(apu->apu_wdt + APU_WDT_INT),
		readl(apu->apu_wdt + APU_WDT_CTRL0));
	dev_err(dev,
		"APU state (%s): mbox host_conf=0x%08x log_w=0x%08x log_r=0x%08x log_ov=0x%08x lim_opp=0x%08x cfg_sync=0x%08x\n",
		why,
		readl(apu->apu_mbox + APU_MBOX_HOST_CONFIG_ADDR),
		readl(apu->apu_mbox + APU_MBOX_LOG_W_PTR),
		readl(apu->apu_mbox + APU_MBOX_LOG_R_PTR),
		readl(apu->apu_mbox + APU_MBOX_LOG_OV_FLG),
		readl(apu->apu_mbox + APU_MBOX_D_ACX_LIMIT_OPP),
		readl(apu->apu_mbox + APU_MBOX_DRV_CFG_SYNC));
	dev_err(dev,
		"APU state (%s): mbox in_irq=0x%08x out_irq=0x%08x err_irq=0x%08x in_mask=0x%08x out_mask=0x%08x\n",
		why,
		readl(apu->apu_mbox + APU_MBOX_INBOX_IRQ),
		readl(apu->apu_mbox + APU_MBOX_OUTBOX_IRQ),
		readl(apu->apu_mbox + APU_MBOX_ERR_IRQ),
		readl(apu->apu_mbox + APU_MBOX_INBOX_IRQ_MASK),
		readl(apu->apu_mbox + APU_MBOX_OUTBOX_IRQ_MASK));
	dev_err(dev,
		"APU state (%s): inbox=%08x %08x %08x %08x outbox=%08x %08x %08x %08x\n",
		why, inbox[0], inbox[1], inbox[2], inbox[3],
		outbox[0], outbox[1], outbox[2], outbox[3]);

	if (cfg) {
		log = (const struct apu_logger_init_info *)cfg->user3_data;
		dev_err(dev,
			"APU state (%s): conf_da=0x%llx ipi_da=0x%llx log_da=0x%llx cfg magic=0x%08x rev=%u size=%u entry=0x%x\n",
			why, apu->conf_da, apu->ipi_buf_da, apu->log_buf_da,
			cfg->header_magic, cfg->header_rev, cfg->config_size,
			cfg->entry_offset);
		dev_err(dev,
			"APU state (%s): user0 in=0x%llx out=0x%llx user3 iova=0x%08x iova_h=0x%08x lbc=0x%08x\n",
			why,
			((const struct apu_ipi_config *)cfg->user0_data)->in_buf_da,
			((const struct apu_ipi_config *)cfg->user0_data)->out_buf_da,
			log->iova, log->iova_h, log->lbc_sz);
	}
}

static int mtk_apu_power_locked(struct mtk_apu_dev *apu, bool on)
{
	int ret;

	lockdep_assert_held(&apu->state_lock);
	if (on == apu->powered)
		return 0;

	if (on) {
		ret = pm_runtime_get_sync(apu->power_dev);
		if (ret < 0) {
			pm_runtime_put_noidle(apu->power_dev);
			return ret;
		}
		if (apu->iommu_dev) {
			ret = pm_runtime_get_sync(apu->iommu_dev);
			if (ret < 0) {
				pm_runtime_put_noidle(apu->iommu_dev);
				pm_runtime_put_sync(apu->power_dev);
				return ret;
			}
		}

		/*
		 * Allocate the shared config/IPI buffers only while the APU IOMMU
		 * is attached and its hardware is initialized (runtime resume above
		 * runs after APU top power-on). This keeps all APU IOMMU mappings
		 * and hypervisor syncs inside the vetted power-on window.
		 */
		if (!apu->conf_buf) {
			apu->conf_buf = dma_alloc_coherent(apu->dev,
							   APU_CONFIG_SIZE,
							   &apu->conf_da,
							   GFP_KERNEL);
			if (!apu->conf_buf) {
				ret = -ENOMEM;
				goto err_put_iommu;
			}
			memset(apu->conf_buf, 0, APU_CONFIG_SIZE);
		}
		ret = mtk_apu_ipi_alloc_buf(apu);
		if (ret)
			goto err_put_iommu;

		/*
		 * Stock hw_logger_config_init() gives firmware a coherent
		 * HWLOGR_LOG_SIZE buffer through config user3 (iova/iova_h and
		 * DT interrupt-lbc-sz=0x80000).  Allocate the same 1 MiB buffer
		 * in the APU_CODE IOMMU domain; failure is non-fatal and leaves
		 * user3 zeroed as before.
		 */
		if (!apu->log_buf) {
			apu->log_buf = dma_alloc_coherent(apu->dev,
							  APU_LOG_BUF_SIZE,
							  &apu->log_buf_da,
							  GFP_KERNEL);
			if (!apu->log_buf) {
				dev_warn(apu->dev,
					 "APU logger buffer alloc failed; user3 left zero\n");
			} else {
				memset(apu->log_buf, 0, APU_LOG_BUF_SIZE);
			}
		}

		apu->powered = true;
		mtk_apu_mbox_hw_init(apu);
		/* Stock sw_logger_config_init() clears these shared pointers. */
		writel(0, apu->apu_mbox + APU_MBOX_LOG_W_PTR);
		writel(0, apu->apu_mbox + APU_MBOX_LOG_R_PTR);
		writel(0, apu->apu_mbox + APU_MBOX_LOG_OV_FLG);
	} else {
		/*
		 * Normal MP power-off does not use ATF STOP_MP: op12 only writes
		 * runstall when the APU WDT register equals 1 (WDT timeout path),
		 * and its one-shot guard cannot be re-armed.  Let firmware
		 * deep-idle and drop APU top power via runtime PM, matching the
		 * vendor MT6878 MP path.
		 */
		apu->booted = false;
		if (apu->powered)
			mtk_apu_mbox_hw_exit(apu);
		apu->powered = false;
		if (apu->iommu_dev)
			pm_runtime_put_sync(apu->iommu_dev);
		ret = pm_runtime_put_sync(apu->power_dev);
		if (ret < 0)
			dev_warn(apu->dev,
				 "APU top power-off failed (%d)\n", ret);
	}
	return 0;

err_put_iommu:
	if (apu->iommu_dev)
		pm_runtime_put_sync(apu->iommu_dev);
	pm_runtime_put_sync(apu->power_dev);
	return ret;
}

int mtk_apu_power_on(struct mtk_apu_dev *apu)
{
	int ret;

	mutex_lock(&apu->state_lock);
	ret = mtk_apu_power_locked(apu, true);
	mutex_unlock(&apu->state_lock);
	return ret;
}

int mtk_apu_power_off(struct mtk_apu_dev *apu)
{
	int ret;

	mutex_lock(&apu->state_lock);
	ret = mtk_apu_power_locked(apu, false);
	mutex_unlock(&apu->state_lock);
	return ret;
}

bool mtk_apu_is_powered(struct mtk_apu_dev *apu)
{
	return READ_ONCE(apu->powered);
}

static void mtk_apu_config_fill(struct mtk_apu_dev *apu)
{
	struct apu_config_v1 *cfg = apu->conf_buf;
	struct apu_config_v1_entry_table *tbl;
	struct apu_ipi_config *ipi;
	u64 timertick;

	memset(cfg, 0, sizeof(*cfg));
	cfg->header_magic = APU_CONFIG_MAGIC;
	cfg->header_rev = APU_CONFIG_REV;
	cfg->entry_offset = offsetof(struct apu_config_v1, entry_tbl);
	cfg->config_size = sizeof(*cfg);

	tbl = (struct apu_config_v1_entry_table *)((void *)cfg +
						  cfg->entry_offset);
	tbl->user_entry[eAPU_IPI_CONFIG] =
		offsetof(struct apu_config_v1, user0_data);
	tbl->user_entry[eVPU_INIT_INFO] =
		offsetof(struct apu_config_v1, user1_data);
	tbl->user_entry[eAPUSYS_CHIP_DATA] =
		offsetof(struct apu_config_v1, user2_data);
	tbl->user_entry[eLOGGER_INIT_INFO] =
		offsetof(struct apu_config_v1, user3_data);
	tbl->user_entry[eREVISER_INIT_INFO] =
		offsetof(struct apu_config_v1, user4_data);
	tbl->user_entry[eMVPU_PREEMPT_DATA] =
		offsetof(struct apu_config_v1, user5_data);

	ipi = (struct apu_ipi_config *)cfg->user0_data;
	ipi->in_buf_da = apu->ipi_buf_da + APU_SHARE_BUFFER_SIZE;
	ipi->out_buf_da = apu->ipi_buf_da;

	if (apu->log_buf_da) {
		struct apu_logger_init_info *log =
			(struct apu_logger_init_info *)cfg->user3_data;

		/* Stock hw_logger_config_init(): iova/iova_h/lbc_sz. */
		log->iova = lower_32_bits(apu->log_buf_da);
		log->iova_h = upper_32_bits(apu->log_buf_da);
		log->lbc_sz = APU_LOG_LBC_SZ;
	}

	/*
	 * Vendor apu_config.c/apu_deepidle.c cold/warm boot timestamps.
	 * The RV33 firmware reads offsets 0x1c/0x24/0x2c of apu_config_v1.
	 */
	cfg->time_offset = sched_clock();
	timertick = arch_timer_read_counter();
	cfg->time_diff = (timertick * 1000 / 13) - cfg->time_offset;
	cfg->time_diff_cycle = timertick - (cfg->time_offset * 13 / 1000);
}

static void mtk_apu_config_publish(struct mtk_apu_dev *apu)
{
	mtk_apu_config_fill(apu);
	/* Same register the GPL driver uses (apu_config.c: MBOX_HOST_CONFIG_ADDR). */
	writel((u32)apu->conf_da, apu->apu_mbox + APU_MBOX_HOST_CONFIG_ADDR);
}

static int mtk_apu_wait_fw_ready(struct mtk_apu_dev *apu, u32 timeout_ms)
{
	long ret;

	apu->run_signaled = false;
	apu->fw_ver[0] = '\0';

	ret = wait_event_interruptible_timeout(apu->run_wq,
					       apu->run_signaled,
					       msecs_to_jiffies(timeout_ms));
	if (ret == 0) {
		dev_err(apu->dev, "APU RV33 boot timeout (%u ms)\n",
			timeout_ms);
		mtk_apu_dump_state(apu, "boot timeout");
		mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_STOP_MP, 0,
			       true);
		return -ETIMEDOUT;
	}
	if (ret < 0)
		return ret;

	dev_info(apu->dev, "APU RV33 booted, firmware version: %s\n",
		 apu->fw_ver[0] ? apu->fw_ver : "(empty)");
	return 0;
}

static int mtk_apu_hw_start_sequence(struct mtk_apu_dev *apu)
{
	int ret;

	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_DEVAPC_INIT_RCX, 0,
			     false);
	if (ret < 0)
		return ret;
	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_SETUP_APUMMU, 0,
			     false);
	if (ret < 0)
		return ret;
	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_RESET_MP, 0,
			     false);
	if (ret < 0)
		return ret;
	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_SETUP_BOOT, 0,
			     false);
	if (ret < 0)
		return ret;
	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_START_MP, 0,
			     false);
	return ret;
}

/*
 * Publish apu_config_v1 and run the one-shot ATF MP boot SMCs.  Must be
 * called with state_lock held and the APU top powered.
 */
static int mtk_apu_start_locked(struct mtk_apu_dev *apu, bool did_power)
{
	int ret;

	if (apu->smc_boot_attempted) {
		dev_warn(apu->dev,
			 "ATF APU MP boot SMCs are one-shot; reboot required to retry\n");
		return -EBUSY;
	}

	mtk_apu_mbox_sync(apu);
	mtk_apu_config_publish(apu);
	apu->smc_boot_attempted = true;
	dev_info(apu->dev,
		 "starting RV33 via ATF SMC (preloaded firmware; IOMMU %s)\n",
		 apu->iommu_dev ? "companion present" : "absent");
	dev_info(apu->dev, "shared config da=0x%llx ipi da=0x%llx\n",
		 apu->conf_da, apu->ipi_buf_da);
	ret = mtk_apu_hw_start_sequence(apu);
	if (ret) {
		dev_err(apu->dev, "APU start SMC failed: %d\n", ret);
		goto err_power;
	}
	ret = mtk_apu_wait_fw_ready(apu, APU_BOOT_TIMEOUT_MS);
	if (ret)
		goto err_power;

	apu->booted = true;
	return 0;

err_power:
	apu->booted = false;
	if (did_power)
		mtk_apu_power_locked(apu, false);
	return ret;
}

int mtk_apu_boot(struct mtk_apu_dev *apu)
{
	bool did_power = false;
	int ret;

	mutex_lock(&apu->state_lock);
	if (apu->booted) {
		ret = 0;
		goto out;
	}
	if (apu->smc_boot_attempted) {
		dev_warn(apu->dev,
			 "ATF APU MP boot SMCs are one-shot; reboot required\n");
		ret = -EBUSY;
		goto out;
	}
	if (!apu->powered) {
		ret = mtk_apu_power_locked(apu, true);
		if (ret)
			goto out;
		did_power = true;
	}
	ret = mtk_apu_start_locked(apu, did_power);
out:
	mutex_unlock(&apu->state_lock);
	return ret;
}

int mtk_apu_reset(struct mtk_apu_dev *apu)
{
	int ret;

	mutex_lock(&apu->state_lock);
	if (!apu->powered) {
		ret = -ESHUTDOWN;
		goto out;
	}
	if (apu->smc_boot_attempted) {
		/*
		 * ATF op30/op9/op10/op11/op12 each test a one-shot guard byte;
		 * only BL sub-op 1 (not reachable through MTK_SIP_APUSYS_CONTROL
		 * 0x8200051e) clears them.  A second MP boot cannot succeed.
		 */
		dev_warn(apu->dev,
			 "APU reset rejected: ATF MP boot SMCs are one-shot; reboot required\n");
		ret = -EOPNOTSUPP;
		goto out;
	}
	apu->booted = false;
	ret = mtk_apu_start_locked(apu, false);
out:
	mutex_unlock(&apu->state_lock);
	return ret;
}

int mtk_apu_stop(struct mtk_apu_dev *apu)
{
	int ret;

	mutex_lock(&apu->state_lock);
	if (!apu->powered) {
		ret = 0;
		goto out;
	}
	/*
	 * ATF STOP_MP only stalls if the APU WDT register is 1 (WDT timeout
	 * path); keep it best-effort for explicit stop/error paths only.
	 */
	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_STOP_MP, 0,
			     true);
	if (ret)
		dev_dbg(apu->dev,
			"STOP_MP best-effort returned %d (ATF expects WDT timeout)\n",
			ret);
	else
		apu->booted = false;
out:
	mutex_unlock(&apu->state_lock);
	return ret;
}

static irqreturn_t mtk_apu_wdt_thread(int irq, void *data)
{
	struct mtk_apu_dev *apu = data;

	/* Mask the line before clearing so a stuck WDT cannot storm. */
	disable_irq_nosync(irq);
	dev_err(apu->dev,
		"APU watchdog IRQ fired: firmware hung? masking WDT IRQ and clearing via SMC (reboot to recover)\n");
	mtk_apu_dump_state(apu, "wdt irq");
	mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_CG_GATING, 0, true);
	mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_DISABLE_WDT_ISR, 0,
		       true);
	mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_RV_CLEAR_WDT_ISR, 0,
		       true);
	apu->booted = false;
	return IRQ_HANDLED;
}

static irqreturn_t mtk_apu_ce_exp_handler(int irq, void *data)
{
	struct mtk_apu_dev *apu = data;
	int ret;

	disable_irq_nosync(irq);
	dev_warn(apu->dev, "APU CE exception IRQ %d; dumping CE state\n", irq);
	ret = mtk_apu_rv_smc(apu,
			     MTK_APUSYS_KERNEL_OP_APUSYS_CE_DEBUG_REGDUMP,
			     0, true);
	if (ret)
		dev_warn(apu->dev, "CE debug regdump SMC failed: %d\n", ret);
	ret = mtk_apu_rv_smc(apu, MTK_APUSYS_KERNEL_OP_APUSYS_CE_REGDUMP, 0,
			     true);
	if (ret)
		dev_warn(apu->dev, "CE regdump SMC failed: %d\n", ret);
	return IRQ_HANDLED;
}

static void mtk_apu_deep_idle_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_apu_dev *apu = priv;
	const struct apu_dpidle_msg *msg = data;

	if (len < sizeof(msg->cmd)) {
		dev_warn(apu->dev, "APU deep-idle short IPI (%u bytes)\n", len);
		return;
	}
	WRITE_ONCE(apu->deep_idle_cmd, msg->cmd);
	schedule_work(&apu->deep_idle_work);
}

static void mtk_apu_deep_idle_work(struct work_struct *work)
{
	struct mtk_apu_dev *apu = container_of(work, struct mtk_apu_dev,
					       deep_idle_work);
	struct apu_dpidle_msg msg;
	int ret;

	msg.cmd = READ_ONCE(apu->deep_idle_cmd);
	msg.ack = 0;
	ret = mtk_apu_ipi_send(apu, APU_IPI_DEEP_IDLE, &msg, sizeof(msg), 0);
	if (ret) {
		dev_warn_ratelimited(apu->dev,
				     "deep-idle ack cmd=0x%x failed: %d\n",
				     msg.cmd, ret);
		return;
	}
	if (msg.cmd == APU_DEEP_IDLE_PDN_UNLOCK)
		mtk_apu_power_off(apu);
}

static void mtk_apu_timesync_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_apu_dev *apu = priv;

	schedule_work(&apu->timesync_work);
}

static void mtk_apu_timesync_work(struct work_struct *work)
{
	struct mtk_apu_dev *apu = container_of(work, struct mtk_apu_dev,
					       timesync_work);
	u64 stamp = sched_clock();
	int ret;

	ret = mtk_apu_ipi_send(apu, APU_IPI_TIMESYNC, &stamp, sizeof(stamp), 0);
	if (ret)
		dev_warn_ratelimited(apu->dev,
				     "timesync reply failed: %d\n", ret);
}

static void mtk_apu_fill_uapi_info(struct mtk_apu_dev *apu,
				   struct apu_ioc_info *info)
{
	u32 mdla_ver = 0, mdla_cores = 0;
	bool mdla_ready = false;

	memset(info, 0, sizeof(*info));
	info->version = 1;
	info->fw_loaded = apu->fw.valid;
	info->fw_segments = apu->fw.segments;
	info->fw_magic = apu->fw.magic;
	info->powered = apu->powered;
	info->mailbox_ready = apu->powered;
	info->rpmsg_ready = apu->rpmsg_ready;

	if (!mtk_mdla_get_info(&mdla_ver, &mdla_cores, &mdla_ready)) {
		info->mdla_version = mdla_ver;
		if (mdla_ready)
			info->rpmsg_ready |= BIT(1);
	}
	info->iommu_banks = apu->iommu_dev ? 4 : 0;
	/* Reserved extension: bit0 mdw rpmsg ready, bit1 handshake done. */
	info->reserved[0] = (READ_ONCE(apu->mdw.ready) ? BIT(0) : 0) |
			    (READ_ONCE(apu->mdw.handshake_done) ? BIT(1) : 0);
	info->reserved[1] = apu->mdw.rv_version;
	info->reserved[2] = (apu->has_sec_mblk ? BIT(0) : 0) |
			    (apu->has_aee_mblk ? BIT(1) : 0);
	info->reserved[3] = apu->mdw.dev_mask;
}

static long mtk_apu_ioctl(struct file *file, unsigned int cmd,
			  unsigned long arg)
{
	struct mtk_apu_dev *apu = file->private_data;
	void __user *uarg = (void __user *)arg;
	int ret;

	if (!apu)
		return -ENODEV;

	if (_IOC_TYPE(cmd) == APUSYS_MAGICNO)
		return mtk_apu_mdw_ioctl(apu, cmd, arg);

	switch (cmd) {
	case APU_IOC_GET_INFO: {
		struct apu_ioc_info info;

		mtk_apu_fill_uapi_info(apu, &info);
		if (copy_to_user(uarg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case APU_IOC_POWER: {
		struct apu_ioc_power pwr;

		if (copy_from_user(&pwr, uarg, sizeof(pwr)))
			return -EFAULT;
		if (pwr.on)
			ret = mtk_apu_power_on(apu);
		else
			ret = mtk_apu_power_off(apu);
		if (ret)
			return ret;
		pwr.state = apu->powered;
		if (copy_to_user(uarg, &pwr, sizeof(pwr)))
			return -EFAULT;
		return 0;
	}
	case APU_IOC_MEM_ALLOC: {
		struct apu_ioc_mem mem;
		struct mtk_apu_mem_alloc *alloc;

		if (copy_from_user(&mem, uarg, sizeof(mem)))
			return -EFAULT;
		ret = mtk_apu_mem_alloc(apu, mem.size, mem.alignment, &alloc);
		if (ret)
			return ret;
		mem.dma_addr = alloc->dma_addr;
		mem.mmap_offset = alloc->mmap_offset;
		mem.handle = alloc->handle;
		if (copy_to_user(uarg, &mem, sizeof(mem))) {
			mtk_apu_mem_free(apu, alloc->handle);
			return -EFAULT;
		}
		return 0;
	}
	case APU_IOC_MEM_FREE: {
		struct apu_ioc_mem_free mf;

		if (copy_from_user(&mf, uarg, sizeof(mf)))
			return -EFAULT;
		return mtk_apu_mem_free(apu, mf.handle);
	}
	case APU_IOC_FW_INFO: {
		struct apu_ioc_fw_info fi;
		int i;

		memset(&fi, 0, sizeof(fi));
		fi.size = apu->fw.size;
		fi.magic = apu->fw.magic;
		fi.segments = apu->fw.segments;
		fi.valid = apu->fw.valid;
		for (i = 0; i < apu->fw.segments && i < 8; i++) {
			fi.segs[i].id = apu->fw.segs[i].id;
			fi.segs[i].hdr_len = apu->fw.segs[i].hdr_len;
			fi.segs[i].payload_len = apu->fw.segs[i].payload_len;
			fi.segs[i].align = apu->fw.segs[i].align;
			fi.segs[i].extra = apu->fw.segs[i].extra;
			fi.segs[i].offset = apu->fw.segs[i].offset;
		}
		if (copy_to_user(uarg, &fi, sizeof(fi)))
			return -EFAULT;
		return 0;
	}
	case APU_IOC_FW_LOAD: {
		struct apu_ioc_fw_info fi;
		int i;

		ret = mtk_apu_fw_request(apu);
		if (ret)
			return ret;
		memset(&fi, 0, sizeof(fi));
		fi.size = apu->fw.size;
		fi.magic = apu->fw.magic;
		fi.segments = apu->fw.segments;
		fi.valid = apu->fw.valid;
		for (i = 0; i < apu->fw.segments && i < 8; i++) {
			fi.segs[i].id = apu->fw.segs[i].id;
			fi.segs[i].hdr_len = apu->fw.segs[i].hdr_len;
			fi.segs[i].payload_len = apu->fw.segs[i].payload_len;
			fi.segs[i].align = apu->fw.segs[i].align;
			fi.segs[i].extra = apu->fw.segs[i].extra;
			fi.segs[i].offset = apu->fw.segs[i].offset;
		}
		if (copy_to_user(uarg, &fi, sizeof(fi)))
			return -EFAULT;
		return 0;
	}
	case APU_IOC_BOOT: {
		struct apu_ioc_boot b;

		if (copy_from_user(&b, uarg, sizeof(b)))
			return -EFAULT;
		b.result = 0;
		switch (b.action) {
		case APU_BOOT_STATUS:
			break;
		case APU_BOOT_START:
			b.result = mtk_apu_boot(apu);
			break;
		case APU_BOOT_RESET:
			b.result = mtk_apu_reset(apu);
			break;
		case APU_BOOT_STOP:
			b.result = mtk_apu_stop(apu);
			break;
		default:
			return -EINVAL;
		}
		b.state = apu->booted;
		if (copy_to_user(uarg, &b, sizeof(b)))
			return -EFAULT;
		return b.result ? b.result : 0;
	}
	case APU_IOC_IPI: {
		struct apu_ioc_ipi ipi;

		if (copy_from_user(&ipi, uarg, sizeof(ipi)))
			return -EFAULT;
		if (ipi.len > APU_SHARE_BUFFER_SIZE)
			return -EINVAL;
		ret = mtk_apu_ipi_send(apu, ipi.id, ipi.data, ipi.len,
				       ipi.wait_ms);
		ipi.result = ret;
		if (copy_to_user(uarg, &ipi, sizeof(ipi)))
			return -EFAULT;
		return ret;
	}
	default:
		return -ENOTTY;
	}
}

static int mtk_apu_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct mtk_apu_dev *apu = container_of(misc, struct mtk_apu_dev, misc);

	file->private_data = apu;
	return 0;
}

static int mtk_apu_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct mtk_apu_dev *apu = file->private_data;
	struct mtk_apu_mem_alloc *alloc;
	u32 handle;

	if (!apu)
		return -ENODEV;
	if (vma->vm_pgoff > U32_MAX)
		return -EINVAL;
	handle = (u32)vma->vm_pgoff;
	alloc = mtk_apu_mem_lookup(apu, handle);
	if (!alloc)
		return -EINVAL;
	if (vma->vm_end - vma->vm_start > alloc->size)
		return -EINVAL;

	vma->vm_pgoff = 0;
	return dma_mmap_coherent(apu->dev, vma, alloc->cpu_addr,
				 alloc->dma_addr,
				 vma->vm_end - vma->vm_start);
}

static const struct file_operations mtk_apu_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_open,
	.unlocked_ioctl = mtk_apu_ioctl,
	.mmap = mtk_apu_mmap,
	.llseek = noop_llseek,
};

/* debugfs */

static int mtk_apu_dbg_info(struct seq_file *s, void *data)
{
	struct mtk_apu_dev *apu = s->private;
	u32 mdla_ver = 0, mdla_cores = 0;
	bool mdla_ready = false;

	seq_puts(s, "driver: mtk_apusys initial port\n");
	seq_printf(s, "powered: %s booted: %s mailbox_ready: %s rpmsg_ready: %s\n",
		   str_yes_no(apu->powered), str_yes_no(apu->booted),
		   str_yes_no(apu->powered), str_yes_no(apu->rpmsg_ready));
	seq_printf(s, "firmware_version: %s\n",
		   apu->fw_ver[0] ? apu->fw_ver : "(not booted)");
	seq_printf(s, "staged_firmware: valid=%s size=%llu magic=0x%llx segs=%u\n",
		   str_yes_no(apu->fw.valid), apu->fw.size, apu->fw.magic,
		   apu->fw.segments);
	seq_printf(s, "buffers: code=0x%x coredump=0x%x ce_coredump=0x%x regdump=0x%x\n",
		   apu->up_code_buf_sz, apu->up_coredump_buf_sz,
		   apu->ce_coredump_buf_sz, apu->regdump_buf_sz);
	seq_printf(s, "irqs: wdt=%d mbox0=%d mbox1=%d ce_exp=%d\n",
		   apu->wdt_irq, apu->mbox0_irq, apu->mbox1_irq,
		   apu->ce_exp_irq);
	seq_printf(s, "power_dev: %s iommu_dev: %s\n",
		   apu->power_dev ? dev_name(apu->power_dev) : "none",
		   apu->iommu_dev ? dev_name(apu->iommu_dev) : "none");
	seq_printf(s, "mdw: ready=%s handshake=%s rv_version=%u dev_mask=0x%llx mem_mask=0x%llx\n",
		   str_yes_no(apu->mdw.ready),
		   str_yes_no(apu->mdw.handshake_done),
		   apu->mdw.rv_version, apu->mdw.dev_mask,
		   apu->mdw.mem_mask);
	seq_printf(s, "mdw stats: tx=%u rx=%u errors=%u timeouts=%u bad=%u\n",
		   apu->mdw.tx_count, apu->mdw.rx_count,
		   apu->mdw.tx_errors, apu->mdw.timeouts,
		   apu->mdw.bad_msgs);
	seq_printf(s, "apummu: rpmsg=%s hs=%s dram_max=%u vlm=0x%x/0x%x slb=0x%x/0x%x/0x%x\n",
		   str_yes_no(apu->mdw.apummu_ready),
		   str_yes_no(apu->mdw.apummu_hs_done),
		   apu->mdw.apummu_dram_max, apu->mdw.apummu_vlm_addr,
		   apu->mdw.apummu_vlm_size, apu->mdw.apummu_slb_base,
		   apu->mdw.apummu_slb_ext, apu->mdw.apummu_slb_size);
	seq_printf(s, "mblocks: secure=%s(0x%llx+0x%llx) aee=%s(0x%llx+0x%llx)\n",
		   str_yes_no(apu->has_sec_mblk), apu->sec_mblk_start,
		   apu->sec_mblk_size, str_yes_no(apu->has_aee_mblk),
		   apu->aee_mblk_start, apu->aee_mblk_size);
	if (!mtk_mdla_get_info(&mdla_ver, &mdla_cores, &mdla_ready))
		seq_printf(s, "mdla: version=0x%08x cores=%u rpmsg_ready=%s\n",
			   mdla_ver, mdla_cores, str_yes_no(mdla_ready));
	else
		seq_puts(s, "mdla: not probed\n");
	return 0;
}

static int mtk_apu_dbg_fw(struct seq_file *s, void *data)
{
	struct mtk_apu_dev *apu = s->private;
	int i;

	if (!apu->fw.valid) {
		seq_puts(s, "no validated staged firmware (LK-preloaded image expected)\n");
		return 0;
	}
	seq_printf(s, "size %llu magic 0x%llx segments %u\n",
		   apu->fw.size, apu->fw.magic, apu->fw.segments);
	for (i = 0; i < apu->fw.segments; i++)
		seq_printf(s, "seg%d id=%u off=0x%x hdr=0x%x len=0x%x align=0x%x extra=0x%x\n",
			   i, apu->fw.segs[i].id, apu->fw.segs[i].offset,
			   apu->fw.segs[i].hdr_len,
			   apu->fw.segs[i].payload_len,
			   apu->fw.segs[i].align,
			   apu->fw.segs[i].extra);
	return 0;
}

static int mtk_apu_dbg_mem(struct seq_file *s, void *data)
{
	struct mtk_apu_dev *apu = s->private;
	struct mtk_apu_mem_alloc *alloc;

	mutex_lock(&apu->mem_lock);
	if (list_empty(&apu->mem_allocs))
		seq_puts(s, "(no reservations)\n");
	list_for_each_entry(alloc, &apu->mem_allocs, node)
		seq_printf(s, "handle=%u size=0x%llx dma=0x%llx mmap_off=0x%llx\n",
			   alloc->handle, alloc->size, alloc->dma_addr,
			   alloc->mmap_offset);
	mutex_unlock(&apu->mem_lock);
	return 0;
}

static int mtk_apu_dbg_simple_show(struct seq_file *s, void *data)
{
	struct mtk_apu_dev *apu = s->private;

	seq_printf(s, "powered=%d booted=%d fw_ver=%s\n", apu->powered,
		   apu->booted, apu->fw_ver[0] ? apu->fw_ver : "(none)");
	return 0;
}

static int mtk_apu_dbg_simple_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_apu_dbg_simple_show, inode->i_private);
}

static ssize_t mtk_apu_dbg_simple_write(struct file *file,
					const char __user *ubuf, size_t len,
					loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct mtk_apu_dev *apu = s->private;
	char buf[32];
	int ret = 0;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (sysfs_streq(buf, "on") || sysfs_streq(buf, "1"))
		ret = mtk_apu_power_on(apu);
	else if (sysfs_streq(buf, "off") || sysfs_streq(buf, "0"))
		ret = mtk_apu_power_off(apu);
	else if (sysfs_streq(buf, "boot") || sysfs_streq(buf, "start"))
		ret = mtk_apu_boot(apu);
	else if (sysfs_streq(buf, "reset"))
		ret = mtk_apu_reset(apu);
	else if (sysfs_streq(buf, "stop"))
		ret = mtk_apu_stop(apu);
	else if (sysfs_streq(buf, "load"))
		ret = mtk_apu_fw_request(apu);
	else
		return -EINVAL;

	return ret ? ret : len;
}

static const struct file_operations mtk_apu_dbg_simple_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_dbg_simple_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = mtk_apu_dbg_simple_write,
};

static int mtk_apu_dbg_info_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_apu_dbg_info, inode->i_private);
}

static int mtk_apu_dbg_fw_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_apu_dbg_fw, inode->i_private);
}

static int mtk_apu_dbg_mem_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_apu_dbg_mem, inode->i_private);
}

static const struct file_operations mtk_apu_dbg_info_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_dbg_info_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations mtk_apu_dbg_fw_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_dbg_fw_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations mtk_apu_dbg_mem_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_dbg_mem_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static void mtk_apu_debugfs_init(struct mtk_apu_dev *apu)
{
	apu->dbg_root = debugfs_create_dir("apusys", NULL);
	if (IS_ERR_OR_NULL(apu->dbg_root))
		return;

	debugfs_create_file("info", 0444, apu->dbg_root, apu,
			    &mtk_apu_dbg_info_fops);
	debugfs_create_file("firmware", 0444, apu->dbg_root, apu,
			    &mtk_apu_dbg_fw_fops);
	debugfs_create_file("mem", 0444, apu->dbg_root, apu,
			    &mtk_apu_dbg_mem_fops);
	debugfs_create_file("state", 0600, apu->dbg_root, apu,
			    &mtk_apu_dbg_simple_fops);
}

static int mtk_apu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct platform_device *ppdev;
	struct mtk_apu_dev *apu;
	int ret;

	apu = devm_kzalloc(dev, sizeof(*apu), GFP_KERNEL);
	if (!apu)
		return -ENOMEM;

	apu->dev = dev;
	apu->pdev = pdev;
	platform_set_drvdata(pdev, apu);
	spin_lock_init(&apu->reg_lock);
	mutex_init(&apu->state_lock);
	mutex_init(&apu->mem_lock);
	INIT_LIST_HEAD(&apu->mem_allocs);
	apu->next_handle = 0;
	INIT_WORK(&apu->deep_idle_work, mtk_apu_deep_idle_work);
	INIT_WORK(&apu->timesync_work, mtk_apu_timesync_work);

	apu->apu_mbox = devm_platform_ioremap_resource_byname(pdev, "apu_mbox");
	if (IS_ERR(apu->apu_mbox))
		return PTR_ERR(apu->apu_mbox);
	apu->md32_sysctrl = devm_platform_ioremap_resource_byname(pdev,
								  "md32_sysctrl");
	if (IS_ERR(apu->md32_sysctrl))
		return PTR_ERR(apu->md32_sysctrl);
	apu->apu_wdt = devm_platform_ioremap_resource_byname(pdev, "apu_wdt");
	if (IS_ERR(apu->apu_wdt))
		return PTR_ERR(apu->apu_wdt);
	apu->apu_sctrl_reviser =
		devm_platform_ioremap_resource_byname(pdev, "apu_sctrl_reviser");
	if (IS_ERR(apu->apu_sctrl_reviser))
		return PTR_ERR(apu->apu_sctrl_reviser);
	apu->md32_cache_dump =
		devm_platform_ioremap_resource_byname(pdev, "md32_cache_dump");
	if (IS_ERR(apu->md32_cache_dump))
		return PTR_ERR(apu->md32_cache_dump);
	apu->apu_ao_ctl = devm_platform_ioremap_resource_byname(pdev, "apu_ao_ctl");
	if (IS_ERR(apu->apu_ao_ctl))
		return PTR_ERR(apu->apu_ao_ctl);
	apu->md32_tcm = devm_platform_ioremap_resource_byname(pdev, "md32_tcm");
	if (IS_ERR(apu->md32_tcm))
		return PTR_ERR(apu->md32_tcm);
	apu->md32_debug_apb =
		devm_platform_ioremap_resource_byname(pdev, "md32_debug_apb");
	if (IS_ERR(apu->md32_debug_apb))
		return PTR_ERR(apu->md32_debug_apb);

	apu->wdt_irq = platform_get_irq_byname(pdev, "apu_wdt");
	apu->mbox0_irq = platform_get_irq_byname(pdev, "mbox0_irq");
	apu->mbox1_irq = platform_get_irq_byname(pdev, "mbox1_irq");
	apu->ce_exp_irq = platform_get_irq_byname(pdev, "ce_exp_irq");
	if (apu->mbox0_irq < 0)
		return dev_err_probe(dev, apu->mbox0_irq,
				     "missing mbox0_irq\n");

	np = of_parse_phandle(dev->of_node, "mediatek,apusys-power", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL,
				     "missing mediatek,apusys-power\n");
	ppdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!ppdev)
		return -EPROBE_DEFER;
	apu->power_dev = &ppdev->dev;

	np = of_parse_phandle(dev->of_node, "apu-iommu0", 0);
	if (np) {
		ppdev = of_find_device_by_node(np);
		of_node_put(np);
		if (!ppdev)
			return -EPROBE_DEFER;
		apu->iommu_dev = &ppdev->dev;
	}

	if (of_property_read_u32(dev->of_node, "up-code-buf-sz",
				 &apu->up_code_buf_sz))
		apu->up_code_buf_sz = 0x100000;
	if (of_property_read_u32(dev->of_node, "up-coredump-buf-sz",
				 &apu->up_coredump_buf_sz))
		apu->up_coredump_buf_sz = 0x160000;
	if (of_property_read_u32(dev->of_node, "ce-coredump-buf-sz",
				 &apu->ce_coredump_buf_sz))
		apu->ce_coredump_buf_sz = 0x10000;
	if (of_property_read_u32(dev->of_node, "regdump-buf-sz",
				 &apu->regdump_buf_sz))
		apu->regdump_buf_sz = 0x10000;

	ret = dma_set_mask_and_coherent(dev, APU_DMA_MASK);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");

	mtk_apu_fw_parse_mblocks(apu);

	mtk_apu_mdw_init(apu);
	ret = mtk_apu_ipi_init(apu);
	if (ret)
		goto err_mdw;

	if (apu->wdt_irq > 0) {
		ret = devm_request_threaded_irq(dev, apu->wdt_irq, NULL,
						mtk_apu_wdt_thread,
						IRQF_ONESHOT,
						"apusys_wdt", apu);
		if (ret)
			dev_warn(dev, "failed to request WDT IRQ %d: %d\n",
				 apu->wdt_irq, ret);
	}
	if (apu->ce_exp_irq > 0) {
		/* Vendor apu_ce_excep_init(): program CE mask before IRQ. */
		mtk_apu_rv_smc(apu,
			       MTK_APUSYS_KERNEL_OP_APUSYS_CE_MASK_INIT, 0, true);
		ret = devm_request_irq(dev, apu->ce_exp_irq,
				       mtk_apu_ce_exp_handler,
				       irq_get_trigger_type(apu->ce_exp_irq),
				       "apusys_ce_excep", apu);
		if (ret)
			dev_warn(dev, "failed to request CE IRQ %d: %d\n",
				 apu->ce_exp_irq, ret);
	}

	mtk_apu_ipi_register(apu, APU_IPI_DEEP_IDLE,
			     mtk_apu_deep_idle_handler, apu);
	mtk_apu_ipi_register(apu, APU_IPI_TIMESYNC, mtk_apu_timesync_handler,
			     apu);

	apu->misc.minor = MISC_DYNAMIC_MINOR;
	apu->misc.name = "apusys";
	apu->misc.fops = &mtk_apu_fops;
	apu->misc.parent = dev;
	ret = misc_register(&apu->misc);
	if (ret) {
		dev_err(dev, "failed to register /dev/apusys: %d\n", ret);
		goto err_ipi;
	}

	mtk_apu_debugfs_init(apu);

	if (of_property_read_bool(dev->of_node, "mediatek,auto-boot")) {
		ret = mtk_apu_boot(apu);
		if (ret)
			dev_warn(dev, "auto-boot failed: %d\n", ret);
	}

	dev_info(dev,
		 "APU RV33 probed (left %s; firmware %s)\n",
		 apu->booted ? "booted" : "off",
		 of_property_read_bool(dev->of_node,
				       "mediatek,preload-firmware") ?
		 "LK-preloaded" : "not marked preloaded");
	return 0;

err_ipi:
	mtk_apu_ipi_remove(apu);
err_mdw:
	mtk_apu_mdw_remove(apu);
	return ret;
}

static void mtk_apu_remove(struct platform_device *pdev)
{
	struct mtk_apu_dev *apu = platform_get_drvdata(pdev);

	mtk_apu_ipi_unregister(apu, APU_IPI_DEEP_IDLE);
	mtk_apu_ipi_unregister(apu, APU_IPI_TIMESYNC);
	cancel_work_sync(&apu->deep_idle_work);
	cancel_work_sync(&apu->timesync_work);
	if (apu->powered)
		mtk_apu_power_off(apu);
	mtk_apu_mem_free_all(apu);
	mtk_apu_fw_release(apu);
	debugfs_remove_recursive(apu->dbg_root);
	misc_deregister(&apu->misc);
	mtk_apu_mdw_remove(apu);
	mtk_apu_ipi_remove(apu);
	if (apu->iommu_dev)
		put_device(apu->iommu_dev);
	if (apu->power_dev)
		put_device(apu->power_dev);
	if (apu->log_buf)
		dma_free_coherent(apu->dev, APU_LOG_BUF_SIZE, apu->log_buf,
				  apu->log_buf_da);
	if (apu->conf_buf)
		dma_free_coherent(apu->dev, APU_CONFIG_SIZE, apu->conf_buf,
				  apu->conf_da);
}

static const struct of_device_id mtk_apu_of_match[] = {
	{ .compatible = "mediatek,mt6878-apusys-rv" },
	{ .compatible = "mediatek,mt6878-apusys_rv" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_apu_of_match);

static struct platform_driver mtk_apu_rv_driver = {
	.probe = mtk_apu_probe,
	.remove = mtk_apu_remove,
	.driver = {
		.name = "mtk-apusys-rv",
		.of_match_table = mtk_apu_of_match,
	},
};

int mtk_apu_rv_init(void)
{
	return platform_driver_register(&mtk_apu_rv_driver);
}

void mtk_apu_rv_exit(void)
{
	platform_driver_unregister(&mtk_apu_rv_driver);
}
