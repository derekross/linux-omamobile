/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 APU (APUSYS) internal definitions.
 *
 * Register offsets, SMC operation numbers and mailbox layouts are ported from
 * Motorola Mobility kernel-kernel_device_modules-6.1 (commit
 * e247395aa6017b7c7ed19ab7d3ffaa107075e9f2, GPL-2.0):
 *   drivers/misc/mediatek/apusys/include/apusys_secure.h
 *   drivers/misc/mediatek/apusys/apusys_rv/{apu.h,apu_hw.h,apu_mbox.h,apu_ipi.h}
 *   drivers/misc/mediatek/apusys/power/3.0/inc/platform/mt6878_apupwr.h
 * Copyright (c) 2020-2022 MediaTek Inc.
 */
#ifndef _MTK_APU_INTERNAL_H
#define _MTK_APU_INTERNAL_H

#include <linux/arm-smccc.h>
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

struct mtk_apu_rpmsg;
struct mtk_apu_dev;
struct dentry;

/*
 * Vendor mtk_sip_svc.h defines this as MTK_SIP_SMC_CMD(0x51e); mainline's
 * shared header does not carry the APUSYS ID yet, so keep it local.
 */
#define MTK_SIP_APUSYS_CONTROL		MTK_SIP_SMC_CMD(0x51e)

/* Values from apusys_secure.h enum mtk_apusys_kernel_op. */
enum mtk_apusys_kernel_op {
	MTK_APUSYS_KERNEL_OP_REVISER_SET_BOUNDARY = 0,
	MTK_APUSYS_KERNEL_OP_SET_AO_DBG_SEL,
	MTK_APUSYS_KERNEL_OP_REVISER_CHK_VALUE,
	MTK_APUSYS_KERNEL_OP_REVISER_SET_DEFAULT_IOVA,
	MTK_APUSYS_KERNEL_OP_REVISER_GET_INTERRUPT_STATUS,
	MTK_APUSYS_KERNEL_OP_REVISER_SET_CONTEXT_ID,
	MTK_APUSYS_KERNEL_OP_REVISER_SET_REMAP_TABLE,
	MTK_APUSYS_KERNEL_OP_DEVAPC_INIT_RCX,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_SETUP_REVISER,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_RESET_MP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_SETUP_BOOT,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_START_MP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_STOP_MP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_DISABLE_WDT_ISR,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_CLEAR_WDT_ISR,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_CG_GATING,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_CG_UNGATING,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_COREDUMP_SHADOW_COPY,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_TCMDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_RAMDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_TBUFDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_CACHEDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_DBG_APB_ATTACH,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_REGDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_PWR_DUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_REGDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_PWR_RCX,
	MTK_APUSYS_KERNEL_OP_APUSYS_CE_RESET,
	MTK_APUSYS_KERNEL_OP_APUSYS_CE_REGDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_CE_MASK_INIT,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_SETUP_APUMMU,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_PWR_CTRL,
	MTK_APUSYS_KERNEL_OP_APUSYS_CE_SRAM_DUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RELESE_SCP_HW_SEM,
	MTK_APUSYS_KERNEL_OP_APUSYS_LOGTOP_REG_DUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_TCMDUMP_WA,
	MTK_APUSYS_KERNEL_OP_APUSYS_LOGTOP_REG_WRITE,
	MTK_APUSYS_KERNEL_OP_APUSYS_LOGTOP_REG_W1C,
	MTK_APUSYS_KERNEL_OP_APUSYS_RV_OP_DECODE_APU_EXP_IRQ,
	MTK_APUSYS_KERNEL_OP_APUSYS_AOVDRAM_DATA_IOVA,
	MTK_APUSYS_KERNEL_OP_APUSYS_AOVDRAM_CTRL_IOVA,
	MTK_APUSYS_KERNEL_OP_APUSYS_CE_DEBUG_REGDUMP,
	MTK_APUSYS_KERNEL_OP_APUSYS_SETUP_TCM_LOG_MEM,
	MTK_APUSYS_KERNEL_OP_APUSYS_DUMP_TCM_LOG,
	MTK_APUSYS_KERNEL_OP_NUM
};

/* Values from mt6878_apupwr.h (sub-ops of PWR_RCX). */
enum apu_smc_rcx_pwr_op {
	SMC_RCX_PWR_AFC_EN = 0,
	SMC_RCX_PWR_WAKEUP_RPC,
	SMC_RCX_PWR_CG_EN,
	SMC_RCX_PWR_HW_SEMA,
	SMC_HW_SEMA_PWR_CTL_LOCK,
	SMC_HW_SEMA_PWR_CTL_UNLOCK,
};

/* APU RPC register offsets (mt6878_apupwr.h). */
#define APU_RPC_TOP_CON			0x0000
#define APU_RPC_TOP_SEL			0x0004
#define APU_RPC_SW_FIFO_WE		0x0008
#define APU_RPC_STATUS			0x0014
#define APU_RPC_TOP_SEL_1		0x0018
#define APU_RPC_HW_CON			0x001c
#define APU_RPC_HW_CON1			0x0030
#define APU_RPC_STATUS_1		0x0034
#define APU_RPC_INTF_PWR_RDY		0x0044
#define APU_RPC_PWR_ACK			0x0048

/* APU top bank offsets. */
#define APUSYS_VCORE_CG_CLR		0x0008
#define APU_RCX_CG_CLR			0x0008
#define APU_RCX_MDLA0_CG_CLR		0x0008

/* APU mailbox registers (apu_mbox.c / apu_hw.h). */
#define APU_MBOX_INBOX			0x00
#define APU_MBOX_OUTBOX			0x20
#define APU_MBOX_INBOX_IRQ		0xc0
#define APU_MBOX_OUTBOX_IRQ		0xc4
#define APU_MBOX_INBOX_IRQ_MASK		0xd0
#define APU_MBOX_OUTBOX_IRQ_MASK	0xd8
#define APU_MBOX_HOST_CONFIG_ADDR	0x48
#define APU_MBOX_DUMMY			0x40
#define APU_MBOX_ERR_IRQ		0xc8
#define APU_MBOX_SLOT_SIZE		4
/* Vendor sw_logger_config_init() zeroes these shared log pointers. */
#define APU_MBOX_LOG_W_PTR		0x40
#define APU_MBOX_LOG_R_PTR		0x44
#define APU_MBOX_LOG_OV_FLG		0x4c

/* MD32 sysctrl (apu_mbox DT reg "md32_sysctrl") debug registers. */
#define MD32_SYS_CTRL			0x0
#define MD32_CLK_EN			0xb8
#define UP_WAKE_HOST_MASK0		0xbc
#define MD32_SYSCTRL_C0			0xc0
#define MON_PC				0x838
#define MON_LR				0x83c
#define MON_SP				0x840
#define MD32_STATUS			0x844

/* APU RCX AO control (apu_ao_ctl) registers. */
#define MD32_PRE_DEFINE			0x0
#define MD32_BOOT_CTRL			0x4
#define MD32_RUNSTALL			0x8

/* APU watchdog window (apu_wdt). */
#define APU_WDT_INT			0x0
#define APU_WDT_CTRL0			0x4

/* Matches vendor HWLOGR_LOG_SIZE / interrupt-lbc-sz in stock DTB. */
#define APU_LOG_BUF_SIZE		(1024 * 1024)
#define APU_LOG_LBC_SZ			0x80000

/* Vendor mt6878_init_remote_data_sync() mailbox registers. */
#define APU_MBOX_D_ACX_LIMIT_OPP	0x428
#define APU_MBOX_DRV_CFG_SYNC		0x43c

/* APU IPI IDs (apu_ipi.h). */
enum {
	APU_IPI_INIT = 0,
	APU_IPI_NS_SERVICE,
	APU_IPI_DEEP_IDLE,
	APU_IPI_CTRL_RPMSG,
	APU_IPI_MIDDLEWARE,
	APU_IPI_REVISER_RPMSG,
	APU_IPI_PWR_TX,
	APU_IPI_PWR_RX,
	APU_IPI_MDLA_TX,
	APU_IPI_MDLA_RX,
	APU_IPI_TIMESYNC,
	APU_IPI_EDMA_TX,
	APU_IPI_MNOC_TX,
	APU_IPI_MVPU_TX,
	APU_IPI_MVPU_RX,
	APU_IPI_LOG_LEVEL,
	APU_IPI_APS_TX,
	APU_IPI_APS_RX,
	APU_IPI_SAPU_LOCK,
	APU_IPI_SCP_MIDDLEWARE,
	APU_IPI_SCP_NP_RECOVER,
	APU_IPI_UT,
	APU_IPI_APUMMU_RPMSG,
	APU_IPI_MAX,
};

struct apu_mbox_hdr {
	unsigned int id;
	unsigned int len;
	unsigned int serial_no;
	unsigned int csum;
};

#define APU_MBOX_HDR_SLOTS (sizeof(struct apu_mbox_hdr) / APU_MBOX_SLOT_SIZE)
#define APU_SHARE_BUFFER_SIZE 256
#define APU_FW_VER_LEN 250

struct mtk_apu_fw_seg {
	u32 id;
	u32 hdr_len;
	u32 payload_len;
	u32 align;
	u32 extra;
	u32 offset;
};

struct mtk_apu_fw_info {
	const struct firmware *fw;
	u64 size;
	u64 magic;
	u32 segments;
	bool valid;
	struct mtk_apu_fw_seg segs[8];
};

struct mtk_apu_mem_alloc {
	struct list_head node;
	u32 handle;
	u64 size;
	u64 dma_addr;
	u64 mmap_offset;
	void *cpu_addr;
};

#define APU_MEM_HANDLE_MAX 64

/* Vendor APUSYS middle-layer limits (midware/2.0/mdw.h). */
#define APU_MDW_DEV_MAX		64
#define APU_MDW_MEM_TYPE_MAX	6
#define APU_MDW_META_SIZE	32
#define APU_MDW_SUBCMD_MAX	64
#define APU_MDW_LINK_MAX	64
#define APU_MDW_PRIORITY_MAX	32
#define APU_MDW_BOOST_MAX	100

typedef void (*apu_ipi_handler_t)(void *data, unsigned int len, void *priv);
typedef int (*apu_ipi_top_handler_t)(void *data, unsigned int len, void *priv);

/* APUMMU session stable info (apummu/common/apummu_mgt.h, GPL-2.0). */
enum apummu_mem_mask_idx {
	DRAM_1_4G = 0,
	DRAM_4_16G,
	SLB_EXT,
	SLB_RSV_S,
};

enum apummu_buf_type {
	AMMU_DATA_BUF = 0,
	AMMU_CMD_BUF = 1,
	AMMU_VLM_BUF = 2,
};

struct ammu_stable_info {
	u32 EXT_SLB_addr;
	u32 DRAM_page_array_mask[2];
	u8 DRAM_page_array_en_num[2];
	u8 mem_mask;
	u8 RSV_S_SLB_page_array_start;
	u8 RSV_S_SLB_page;
};

/*
 * APUSYS middleware (apu-mdw-rpmsg) state. The RV33 firmware implements the
 * command scheduler/MDLA driver; Linux forwards vendor mdw_ipi_msg requests
 * and manages memory, completion and fences.
 */
struct mtk_apu_mdw {
	bool ready;
	bool handshake_done;
	bool handshake_failed;
	u32 rv_version;
	u32 uapi_version;
	u64 dev_mask;
	u64 mem_mask;
	u32 dev_num[APU_MDW_DEV_MAX];
	u8 dev_meta[APU_MDW_DEV_MAX][APU_MDW_META_SIZE];
	u64 mem_start[APU_MDW_MEM_TYPE_MAX];
	u32 mem_size[APU_MDW_MEM_TYPE_MAX];
	void *stat_buf;
	dma_addr_t stat_da;
	struct rpmsg_device *rpdev;
	struct rpmsg_endpoint *ept;
	struct work_struct init_work;
	struct completion init_done;
	/* serializes rpmsg sends */
	struct mutex msg_lock;
	/* protects the pending sync-message list */
	spinlock_t pending_lock;
	struct list_head pending;
	u64 next_sync_id;
	/* protects the mdw memory list */
	struct mutex mem_lock;
	struct list_head mems;
	u32 tx_count;
	u32 rx_count;
	u32 tx_errors;
	u32 timeouts;
	u32 bad_msgs;
	/* APUMMU session stable table (session id is the apu pointer). */
	struct ammu_stable_info apummu_tbl;
	spinlock_t apummu_lock;
	/*
	 * Optional apu-apummu-rpmsg handshake results. TODO: use these remote
	 * APUMMU limits (dram_max/VLM/SLB) to drive a real VLM/SLB/default-
	 * IOVA allocator once that support lands; until then they are
	 * diagnostic/debugfs-only and the MAIN path relies on the in-band
	 * 20-byte stable_info table in the v4 command buffer.
	 */
	bool apummu_ready;
	bool apummu_hs_done;
	bool apummu_hs_failed;
	u32 apummu_dram_max;
	u32 apummu_vlm_addr;
	u32 apummu_vlm_size;
	u32 apummu_slb_base;
	u32 apummu_slb_ext;
	u32 apummu_slb_size;
};

struct mtk_apu_dev {
	struct device *dev;
	struct platform_device *pdev;
	struct miscdevice misc;
	struct dentry *dbg_root;

	/* Register windows; mapped at probe, never read while unpowered. */
	void __iomem *apu_mbox;
	void __iomem *md32_sysctrl;
	void __iomem *apu_wdt;
	void __iomem *apu_sctrl_reviser;
	void __iomem *md32_cache_dump;
	void __iomem *apu_ao_ctl;
	void __iomem *md32_tcm;
	void __iomem *md32_debug_apb;

	struct device *power_dev;
	struct device *iommu_dev;
	struct device *mdla_dev;

	int wdt_irq;
	int mbox0_irq;
	int mbox1_irq;
	int ce_exp_irq;

	/* protects register windows in IRQ context */
	spinlock_t reg_lock;
	/* serializes IPI mailbox sends */
	struct mutex send_lock;
	/* serializes power/boot state transitions */
	struct mutex state_lock;
	/* protects mem_allocs */
	struct mutex mem_lock;
	struct list_head mem_allocs;
	u32 next_handle;

	bool powered;
	bool booted;
	/* ATF op9/10/11/30/12 one-shot guards are consumed by the first MP boot. */
	bool smc_boot_attempted;
	bool mailbox_ready;
	bool rpmsg_ready;
	struct work_struct deep_idle_work;
	struct work_struct timesync_work;
	u32 deep_idle_cmd;

	u32 up_code_buf_sz;
	u32 up_coredump_buf_sz;
	u32 ce_coredump_buf_sz;
	u32 regdump_buf_sz;

	/* LK-added mblock DT nodes (mediatek,apu_apusys-rv_*), optional. */
	bool has_sec_mblk;
	u64 sec_mblk_start;
	u64 sec_mblk_size;
	bool has_aee_mblk;
	u64 aee_mblk_start;
	u64 aee_mblk_size;
	u64 aee_mblk_mapped;

	struct mtk_apu_mdw mdw;

	u64 conf_da;
	void *conf_buf;
	u64 ipi_buf_da;
	void *ipi_buf;
	u64 log_buf_da;
	void *log_buf;
	void *send_buf;
	void *recv_buf;
	u8 rx_buf[APU_SHARE_BUFFER_SIZE];

	/* IPI dispatch. */
	struct {
		/* protects handler/priv during dispatch */
		struct mutex lock;
		apu_ipi_top_handler_t top_handler;
		apu_ipi_handler_t handler;
		void *priv;
		int usage_cnt;
	} ipi_desc[APU_IPI_MAX];
	unsigned int tx_serial_no;
	unsigned int rx_serial_no;
	unsigned int ipi_id;
	bool ipi_id_ack[APU_IPI_MAX];
	wait_queue_head_t ack_wq;
	wait_queue_head_t run_wq;
	bool run_signaled;
	char fw_ver[APU_FW_VER_LEN];

	struct mtk_apu_rpmsg *rpmsg;
	struct mtk_apu_fw_info fw;
};

/* Common SMC helper (mtk-apu-smc.c). */
int mtk_apu_smc(unsigned int op, unsigned int arg, int *raw_ret);
int mtk_apu_rv_smc(struct mtk_apu_dev *apu, unsigned int op,
		   unsigned int arg, bool quiet);

/* APU top driver init/exit (mtk-apu-top.c). */
int mtk_apu_top_init(void);
void mtk_apu_top_exit(void);

/* Mailbox/IPI core (mtk-apu-mailbox.c). */
void mtk_apu_mbox_hw_init(struct mtk_apu_dev *apu);
void mtk_apu_mbox_hw_exit(struct mtk_apu_dev *apu);
int mtk_apu_ipi_register(struct mtk_apu_dev *apu, u32 id,
			 apu_ipi_handler_t handler, void *priv);
void mtk_apu_ipi_unregister(struct mtk_apu_dev *apu, u32 id);
int mtk_apu_ipi_send(struct mtk_apu_dev *apu, u32 id, const void *data,
		     u32 len, u32 wait_ms);
int mtk_apu_ipi_alloc_buf(struct mtk_apu_dev *apu);
int mtk_apu_ipi_init(struct mtk_apu_dev *apu);
void mtk_apu_ipi_remove(struct mtk_apu_dev *apu);

/* Power helpers (mtk-apu-rv.c). */
int mtk_apu_power_on(struct mtk_apu_dev *apu);
int mtk_apu_power_off(struct mtk_apu_dev *apu);
int mtk_apu_boot(struct mtk_apu_dev *apu);
int mtk_apu_reset(struct mtk_apu_dev *apu);
int mtk_apu_stop(struct mtk_apu_dev *apu);
bool mtk_apu_is_powered(struct mtk_apu_dev *apu);
int mtk_apu_rv_init(void);
void mtk_apu_rv_exit(void);
int mtk_mdla_init(void);
void mtk_mdla_exit(void);
const char *mtk_apu_ipi_name(u32 id);

/* Firmware/mblock helpers (mtk-apu-fw.c). */
int mtk_apu_fw_validate(struct mtk_apu_fw_info *info, const u8 *buf,
			size_t len);
int mtk_apu_fw_request(struct mtk_apu_dev *apu);
void mtk_apu_fw_release(struct mtk_apu_dev *apu);
int mtk_apu_fw_parse_mblocks(struct mtk_apu_dev *apu);

/* APUSYS middleware / MDW (mtk-apu-mdw.c). */
int mtk_apu_mdw_rpmsg_register(void);
void mtk_apu_mdw_rpmsg_unregister(void);
int mtk_apu_mdw_init(struct mtk_apu_dev *apu);
void mtk_apu_mdw_remove(struct mtk_apu_dev *apu);
bool mtk_apu_mdw_ready(struct mtk_apu_dev *apu);
int mtk_apu_mdw_wait_handshake(struct mtk_apu_dev *apu, u32 timeout_ms);
long mtk_apu_mdw_ioctl(struct mtk_apu_dev *apu, unsigned int cmd,
		       unsigned long arg);
int mtk_apu_mdw_run_single(struct mtk_apu_dev *apu, u32 dev_type,
			   u64 device_va, u32 size, u32 priority, u32 boost,
			   u32 *cmd_id, u64 *busy_ns, s32 *sc_ret);

/* Memory allocation helpers (mtk-apu-mem.c). */
int mtk_apu_mem_alloc(struct mtk_apu_dev *apu, u64 size, u64 alignment,
		      struct mtk_apu_mem_alloc **out);
int mtk_apu_mem_free(struct mtk_apu_dev *apu, u32 handle);
void mtk_apu_mem_free_all(struct mtk_apu_dev *apu);
struct mtk_apu_mem_alloc *mtk_apu_mem_lookup(struct mtk_apu_dev *apu,
					     u32 handle);

/* MDLA helper called from the APU core. */
int mtk_mdla_get_info(u32 *version, u32 *core_num, bool *rpmsg_ready);

#endif /* _MTK_APU_INTERNAL_H */
