/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * MediaTek APU (APUSYS) / MDLA userspace ABI for the MT6878 port.
 *
 * The MDLA ioctl block is a layout-exact copy of the Motorola Mobility
 * GPL-2.0 kernel source
 *   drivers/misc/mediatek/apusys/mdla/common/mdla_ioctl.h
 * (commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2, Copyright (c) 2019
 * MediaTek Inc.), including its quirk that IOCTL_RUN_CMD_SYNC encodes
 * sizeof(struct ioctl_run_cmd) while the kernel copies a full
 * struct ioctl_run_cmd_sync.
 *
 * The MDW ioctl block (/dev/apusys, APU_MDW_IOCTL_*) is a layout-exact copy
 * of
 *   drivers/misc/mediatek/apusys/midware/2.0/mdw_ioctl.h
 * (GPL-2.0, Copyright (c) 2021 MediaTek Inc.), with the vendor device and
 * memory type enums from apusys_device.h and midware/2.0/mdw_ioctl.h.
 *
 * The APU_IOC_* and MDLA_IOC_TEST blocks are local validation extensions.
 */
#ifndef _UAPI_LINUX_MTK_APU_H
#define _UAPI_LINUX_MTK_APU_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* ===== Local APU validation interface (/dev/apusys, APU_IOC_MAGIC) ===== */

#define APU_IOC_MAGIC	0xa5

enum apu_boot_action {
	APU_BOOT_STATUS = 0,
	APU_BOOT_START,
	APU_BOOT_RESET,
	APU_BOOT_STOP,
};

struct apu_ioc_info {
	__u32 version;
	__u32 fw_loaded;
	__u32 fw_segments;
	__u32 mdla_version;
	__u32 iommu_banks;
	__u32 powered;
	__u32 mailbox_ready;
	__u32 rpmsg_ready;
	__u64 fw_magic;
	__u64 reserved[4];
};

struct apu_ioc_power {
	__u32 on;
	__u32 state;
};

struct apu_ioc_mem {
	__u64 size;
	__u64 alignment;
	__u64 dma_addr;
	__u64 mmap_offset;
	__u32 handle;
	__u32 flags;
};

struct apu_ioc_mem_free {
	__u32 handle;
	__u32 pad;
};

struct apu_ioc_fw_seg {
	__u32 id;
	__u32 hdr_len;
	__u32 payload_len;
	__u32 align;
	__u32 extra;
	__u32 offset;
};

struct apu_ioc_fw_info {
	__u64 size;
	__u64 magic;
	__u32 segments;
	__u32 valid;
	__u32 reserved[2];
	struct apu_ioc_fw_seg segs[8];
};

struct apu_ioc_boot {
	__u32 action;
	__u32 state;
	__s32 result;
	__u32 timeout_ms;
};

struct apu_ioc_ipi {
	__u32 id;
	__u32 len;
	__u32 wait_ms;
	__s32 result;
	__u8 data[256];
};

/* Raw APU <-> RV33 mailbox message envelope used by the MDW transport. */
#define APU_MDW_IPI_MSG_SIZE	32

#define APU_IOC_GET_INFO	_IOWR(APU_IOC_MAGIC, 0, struct apu_ioc_info)
#define APU_IOC_POWER		_IOWR(APU_IOC_MAGIC, 1, struct apu_ioc_power)
#define APU_IOC_MEM_ALLOC	_IOWR(APU_IOC_MAGIC, 2, struct apu_ioc_mem)
#define APU_IOC_MEM_FREE	_IOWR(APU_IOC_MAGIC, 3, struct apu_ioc_mem_free)
#define APU_IOC_FW_INFO		_IOR(APU_IOC_MAGIC, 4, struct apu_ioc_fw_info)
#define APU_IOC_FW_LOAD		_IOWR(APU_IOC_MAGIC, 5, struct apu_ioc_fw_info)
#define APU_IOC_BOOT		_IOWR(APU_IOC_MAGIC, 6, struct apu_ioc_boot)
#define APU_IOC_IPI		_IOWR(APU_IOC_MAGIC, 7, struct apu_ioc_ipi)

/* ===== Vendor MDW middleware interface (/dev/apusys) ===== */

#define APUSYS_MAGICNO 'A'

/* apusys_device.h device types */
enum {
	APUSYS_DEVICE_NONE = 0,
	APUSYS_DEVICE_SAMPLE,
	APUSYS_DEVICE_MDLA,
	APUSYS_DEVICE_VPU,
	APUSYS_DEVICE_EDMA,
	APUSYS_DEVICE_EDMA_LITE,
	APUSYS_DEVICE_MVPU,
	APUSYS_DEVICE_UP,
	APUSYS_DEVICE_APS,
	APUSYS_DEVICE_LAST,
	APUSYS_DEVICE_RT = 32,
	APUSYS_DEVICE_SAMPLE_RT,
	APUSYS_DEVICE_MDLA_RT,
	APUSYS_DEVICE_VPU_RT,
	APUSYS_DEVICE_EDMA_LITE_RT,
	APUSYS_DEVICE_MVPU_RT,
	APUSYS_DEVICE_UP_RT,
	APUSYS_DEVICE_APS_RT,
	APUSYS_DEVICE_MAX = 64,
};

#define MDW_DEV_META_SIZE	(32)

enum mdw_hs_ioctl_op {
	MDW_HS_IOCTL_OP_BASIC,
	MDW_HS_IOCTL_OP_DEV,
	MDW_HS_IOCTL_OP_MEM,
};

struct mdw_hs_in {
	__u32 op;
	__u64 flags;
	union {
		struct {
			__u32 type;
		} dev;
		struct {
			__u32 type;
		} mem;
	};
};

struct mdw_hs_out {
	union {
		struct {
			__u64 version;
			__u64 dev_bitmask;
			__u64 mem_bitmask;
			__u64 flags;
			__u32 meta_size;
			__u32 reserved;
		} basic;
		struct {
			__u32 type;
			__u32 num;
			char meta[MDW_DEV_META_SIZE];
		} dev;
		struct {
			__u32 type;
			__u32 reserved;
			__u64 start;
			__u32 size;
		} mem;
	};
};

union mdw_hs_args {
	struct mdw_hs_in in;
	struct mdw_hs_out out;
};

#define APU_MDW_IOCTL_HANDSHAKE \
	_IOWR(APUSYS_MAGICNO, 32, union mdw_hs_args)

enum mdw_mem_ioctl_op {
	MDW_MEM_IOCTL_ALLOC,
	MDW_MEM_IOCTL_FREE,
	MDW_MEM_IOCTL_MAP,
	MDW_MEM_IOCTL_UNMAP,
	MDW_MEM_IOCTL_FLUSH,
	MDW_MEM_IOCTL_INVALIDATE,
};

enum mdw_mem_flag {
	MDW_MEM_FLAG_CACHEABLE = 0,
	MDW_MEM_FLAG_32BIT = 1,
	MDW_MEM_FLAG_HIGHADDR = 2,
};

#define F_MDW_MEM_CACHEABLE	(1ULL << MDW_MEM_FLAG_CACHEABLE)
#define F_MDW_MEM_32BIT		(1ULL << MDW_MEM_FLAG_32BIT)
#define F_MDW_MEM_HIGHADDR	(1ULL << MDW_MEM_FLAG_HIGHADDR)

enum mdw_mem_type {
	MDW_MEM_TYPE_MAIN,
	MDW_MEM_TYPE_VLM,
	MDW_MEM_TYPE_LOCAL,
	MDW_MEM_TYPE_SYSTEM,
	MDW_MEM_TYPE_SYSTEM_ISP,
	MDW_MEM_TYPE_SYSTEM_APU,
	MDW_MEM_TYPE_MAX,
};

struct mdw_mem_in {
	__u32 op;
	__u64 flags;
	union {
		struct {
			__u32 type;
			__u32 size;
			__u32 align;
			__u64 flags;
		} alloc;
		struct {
			__u64 handle;
		} free;
		struct {
			__u64 handle;
			__u32 size;
			__u64 flags;
			__u64 reserved;
		} map;
		struct {
			__u64 handle;
		} unmap;
		struct {
			__u64 handle;
			__u32 offset;
			__u32 size;
		} flush;
		struct {
			__u64 handle;
			__u32 offset;
			__u32 size;
		} invalidate;
	};
};

struct mdw_mem_out {
	union {
		struct {
			__u64 handle;
		} alloc;
		struct {
			__u32 type;
			__u64 device_va;
		} map;
		struct {
			__u64 device_va;
			__u32 size;
		} import;
	};
};

union mdw_mem_args {
	struct mdw_mem_in in;
	struct mdw_mem_out out;
};

#define APU_MDW_IOCTL_MEM \
	_IOWR(APUSYS_MAGICNO, 33, union mdw_mem_args)

enum mdw_cmd_ioctl_op {
	MDW_CMD_IOCTL_RUN,
	MDW_CMD_IOCTL_RUN_STALE,
	MDW_CMD_IOCTL_DEL,
	MDW_CMD_IOCTL_ENQ,
};

enum {
	MDW_CB_BIDIRECTIONAL,
	MDW_CB_IN,
	MDW_CB_OUT,
};

struct mdw_subcmd_exec_info {
	__u32 driver_time;
	__u32 ip_time;
	__u32 ip_start_ts;
	__u32 ip_end_ts;
	__u32 bw;
	__u32 boost;
	__u32 tcm_usage;
	__s32 ret;
	__u32 was_preempted;
	__u32 executed_core_bitmap;
	__u32 reserved;
};

struct mdw_cmd_exec_info {
	__u64 sc_rets;
	__s64 ret;
	__u64 total_us;
	__u64 inference_id;
};

struct mdw_subcmd_cmdbuf {
	__u64 handle;
	__u32 size;
	__u32 align;
	__u32 direction;
};

struct mdw_subcmd_info {
	__u32 type;
	__u32 suggest_time;
	__u32 vlm_usage;
	__u32 vlm_ctx_id;
	__u32 vlm_force;
	__u32 boost;
	__u32 turbo_boost;
	__u32 min_boost;
	__u32 max_boost;
	__u32 hse_en;
	__u32 pack_id;
	__u32 driver_time;
	__u32 ip_time;
	__u32 bw;
	__u32 affinity;
	__u32 trigger_type;

	__u32 num_cmdbufs;
	__u64 cmdbufs;
};

struct mdw_subcmd_link_v1 {
	__u32 producer_idx;
	__u32 consumer_idx;
	__u32 vid;
	__u64 va;
	__u64 x;
	__u64 y;
};

struct mdw_cmd_in {
	__u32 op;
	__u64 reserved;
	__s64 id;
	union {
		struct {
			__u64 uid;
			__u32 priority;
			__u32 hardlimit;
			__u32 softlimit;
			__u32 fastmem_ms;
			__u32 power_save;
			__u32 power_plcy;
			__u32 power_dtime;
			__u32 power_etime;
			__u32 app_type;
			__u32 flags;
			__u32 num_subcmds;
			__u64 subcmd_infos;
			__u64 adj_matrix;
			__u64 fence;
			__u64 exec_infos;
			__u32 num_links;
			__u64 links;
			__u32 inference_ms;
			__u32 tolerance_ms;
			__u64 is_dtime_set;
			__u32 u_pid;
		} exec;
	};
};

struct mdw_cmd_out {
	union {
		struct {
			__u64 id;
			__u64 fence;
			__u64 cmd_done_usr;
			__u64 ext_id;
			__u64 reserved;
		} exec;
	};
};

union mdw_cmd_args {
	struct mdw_cmd_in in;
	struct mdw_cmd_out out;
};

#define APU_MDW_IOCTL_CMD \
	_IOWR(APUSYS_MAGICNO, 34, union mdw_cmd_args)

enum mdw_util_ioctl_op {
	MDW_UTIL_IOCTL_SETPOWER,
	MDW_UTIL_IOCTL_UCMD,
	MDW_UTIL_IOCTL_INFO,
};

enum mdw_util_info_type {
	MDW_UTIL_INFO_POWERPOLICY,
	MDW_UTIL_INFO_MAX,
};

struct mdw_util_in {
	__u32 op;
	union {
		struct {
			__u32 dev_type;
			__u32 core_idx;
			__u32 boost;
			__u64 reserve;
		} power;
		struct {
			__u32 dev_type;
			__u32 size;
			__u64 handle;
		} ucmd;
		struct {
			__u32 type;
			__u64 value;
			__u64 reserve;
		} info;
	};
};

union mdw_util_args {
	struct mdw_util_in in;
};

#define APU_MDW_IOCTL_UTIL \
	_IOWR(APUSYS_MAGICNO, 35, union mdw_util_args)

#define APU_MDW_IOCTL_START	(32)
#define APU_MDW_IOCTL_END	(35)

/* ===== Vendor MDLA control interface (/dev/mdlactl) ===== */

#define MDLA_IOC_MAGIC	(0x3d1a632fULL)

enum mem_type {
	MEM_DRAM,
	MEM_IOMMU,
	MEM_GSM
};

enum MDLA_PMU_INTERFACE {
	MDLA_PMU_IF_WDEC0 = 0xe,
	MDLA_PMU_IF_WDEC1 = 0xf,
	MDLA_PMU_IF_CBLD0 = 0x10,
	MDLA_PMU_IF_CBLD1 = 0x11,
	MDLA_PMU_IF_SBLD0 = 0x12,
	MDLA_PMU_IF_SBLD1 = 0x13,
	MDLA_PMU_IF_STE0 = 0x14,
	MDLA_PMU_IF_STE1 = 0x15,
	MDLA_PMU_IF_CMDE = 0x16,
	MDLA_PMU_IF_DDE = 0x17,
	MDLA_PMU_IF_CONV = 0x18,
	MDLA_PMU_IF_RQU = 0x19,
	MDLA_PMU_IF_POOLING = 0x1a,
	MDLA_PMU_IF_EWE = 0x1b,
	MDLA_PMU_IF_CFLD = 0x1c
};

enum MDLA_PMU_DDE_EVENT {
	MDLA_PMU_DDE_WORK_CYC = 0x0,
	MDLA_PMU_DDE_TILE_DONE_CNT,
	MDLA_PMU_DDE_EFF_WORK_CYC,
	MDLA_PMU_DDE_BLOCK_CNT,
	MDLA_PMU_DDE_READ_CB_WT_CNT,
	MDLA_PMU_DDE_READ_CB_ACT_CNT,
	MDLA_PMU_DDE_WAIT_CB_TOKEN_CNT,
	MDLA_PMU_DDE_WAIT_CONV_RDY_CNT,
	MDLA_PMU_DDE_WAIT_CB_FCWT_CNT,
};

enum MDLA_PMU_MODE {
	MDLA_PMU_ACC_MODE = 0x0,
	MDLA_PMU_INTERVAL_MODE = 0x1,
};

struct ioctl_malloc {
	__u32 size;	/* [in] allocate size */
	__u32 mva;	/* [out] modified virtual address */
	__u64 pa;	/* [out] physical address */
	__u64 kva;	/* [out] kernel virtual address */
	__u8 type;	/* [in] allocate memory type */
	__u8 pad[7];
	__u64 data;	/* [out] userspace virtual address */
};

struct ioctl_run_cmd {
	struct {
		__u32 size;
		__u32 mva;
		__u64 pa;
		__u64 kva;
		__u32 id;
		__u8 type;
		__u8 pad[3];
		__u64 data;

		__s32 ion_share_fd;
		__s32 ion_handle;	/* user space handle */
		__u64 ion_khandle;	/* kernel space handle */
	} buf;

	__u32 offset;		/* [in] command byte offset in buf */
	__u32 count;		/* [in] # of commands */
	__u32 id;		/* [out] command id */
	__u8 priority;		/* [in] dvfs priority */
	__u8 boost_value;	/* [in] dvfs boost value */
};

enum MDLA_CMD_RESULT {
	MDLA_CMD_SUCCESS = 0,
	MDLA_CMD_TIMEOUT = 1,
};

struct ioctl_wait_cmd {
	__u32 id;		/* [in] command id */
	__s32 result;		/* [out] success(0), timeout(1) */
	__u64 queue_time;	/* [out] time queued in driver (ns) */
	__u64 busy_time;	/* [out] mdla execution time (ns) */
	__u32 bandwidth;	/* [out] mdla bandwidth */
};

struct ioctl_run_cmd_sync {
	struct ioctl_run_cmd req;
	struct ioctl_wait_cmd res;
	__u32 mdla_id;
};

struct ioctl_perf {
	__u32 handle;
	__u32 interface;
	__u32 event;
	__u32 counter;
	__u32 start;
	__u32 end;
	__u32 mode;
	__u32 mdlaid;
};

struct ioctl_ion {
	__s32 fd;		/* [in] user handle, eq. ion_user_handle_t */
	__u32 pad;
	__u64 mva;		/* [in] physical address */
	__u64 kva;		/* [in(unmap)/out(map)] kernel virtual address */
	__u64 khandle;		/* [in(unmap)/out(map)] kernel handle */
	__u64 len;		/* [in] memory size */
};

enum MDLA_CONFIG {
	MDLA_CFG_NONE = 0,
	MDLA_CFG_TIMEOUT_GET = 1,
	MDLA_CFG_TIMEOUT_SET = 2,
	MDLA_CFG_FIFO_SZ_GET = 3,
	MDLA_CFG_FIFO_SZ_SET = 4,
	MDLA_CFG_GSM_INFO = 5,
};

struct ioctl_config {
	__u32 op;
	__u32 arg_count;
	__u64 arg[8];
};

struct mdla_power {
	__u8 boost_value;
	__u32 core_id;
};

enum MDLA_OPP_PRIORIYY {
	MDLA_OPP_DEBUG = 0,
	MDLA_OPP_THERMAL = 1,
	MDLA_OPP_POWER_HAL = 2,
	MDLA_OPP_EARA_QOS = 3,
	MDLA_OPP_NORMAL = 4,
	MDLA_OPP_PRIORIYY_NUM
};

struct mdla_lock_power {
	__u32 core;
	__u8 max_boost_value;
	__u8 min_boost_value;
	__u8 lock;
	__u8 pad;
	__u32 priority;
};

#define IOC_MDLA ('\x1d')

/* Kept verbatim: IOCTL_RUN_CMD_SYNC encodes sizeof(struct ioctl_run_cmd). */
#define IOCTL_MALLOC		_IOWR(IOC_MDLA, 0, struct ioctl_malloc)
#define IOCTL_FREE		_IOWR(IOC_MDLA, 1, struct ioctl_malloc)
#define IOCTL_RUN_CMD_SYNC	_IOWR(IOC_MDLA, 2, struct ioctl_run_cmd)
#define IOCTL_RUN_CMD_ASYNC	_IOWR(IOC_MDLA, 3, struct ioctl_run_cmd_sync)
#define IOCTL_WAIT_CMD		_IOWR(IOC_MDLA, 4, struct ioctl_wait_cmd)
#define IOCTL_PERF_SET_EVENT	_IOWR(IOC_MDLA, 5, struct ioctl_perf)
#define IOCTL_PERF_GET_EVENT	_IOWR(IOC_MDLA, 6, struct ioctl_perf)
#define IOCTL_PERF_GET_CNT	_IOWR(IOC_MDLA, 7, struct ioctl_perf)
#define IOCTL_PERF_UNSET_EVENT	_IOWR(IOC_MDLA, 8, struct ioctl_perf)
#define IOCTL_PERF_GET_START	_IOWR(IOC_MDLA, 9, struct ioctl_perf)
#define IOCTL_PERF_GET_END	_IOWR(IOC_MDLA, 10, struct ioctl_perf)
#define IOCTL_PERF_GET_CYCLE	_IOWR(IOC_MDLA, 11, struct ioctl_perf)
#define IOCTL_PERF_RESET_CNT	_IOWR(IOC_MDLA, 12, struct ioctl_perf)
#define IOCTL_PERF_RESET_CYCLE	_IOWR(IOC_MDLA, 13, struct ioctl_perf)
#define IOCTL_PERF_SET_MODE	_IOWR(IOC_MDLA, 14, struct ioctl_perf)
#define IOCTL_ION_KMAP		_IOWR(IOC_MDLA, 15, struct ioctl_ion)
#define IOCTL_ION_KUNMAP	_IOWR(IOC_MDLA, 16, struct ioctl_ion)
#define IOCTL_SET_POWER		_IOW(IOC_MDLA, 17, struct mdla_power)
#define IOCTL_EARA_LOCK_POWER	_IOW(IOC_MDLA, 18, struct mdla_lock_power)
#define IOCTL_POWER_HAL_LOCK_POWER _IOW(IOC_MDLA, 19, struct mdla_lock_power)
#define IOCTL_EARA_UNLOCK_POWER	_IOW(IOC_MDLA, 20, struct mdla_lock_power)
#define IOCTL_POWER_HAL_UNLOCK_POWER _IOW(IOC_MDLA, 21, struct mdla_lock_power)
#define IOCTL_CONFIG		_IOWR(IOC_MDLA, 64, struct ioctl_config)

#define MDLA_DVFS_IOCTL_START	IOCTL_SET_POWER
#define MDLA_DVFS_IOCTL_END	IOCTL_POWER_HAL_UNLOCK_POWER

/* ===== Local MDLA validation extension (distinct nr 40) ===== */

/* Test-only command: validate/build a handcrafted MDLA command or query via IPI. */
enum mdla_ioc_test_cmd {
	MDLA_TEST_DRY_RUN = 0,
	MDLA_TEST_IPI_INFO,
	MDLA_TEST_FORCE_POWER,
	MDLA_TEST_ADDR_INFO,
	MDLA_TEST_MDW_HANDSHAKE,
	MDLA_TEST_MDW_PING,
};

struct mdla_ioc_test {
	__u32 cmd;
	__u32 mdla_id;
	__u32 offset;
	__u32 count;
	__u64 size;
	__u64 mva;
	__s32 result;
	__u32 type0;
	__u32 type1;
	__u64 data;
};

#define MDLA_IOC_TEST		_IOWR(IOC_MDLA, 40, struct mdla_ioc_test)

/* ===== Vendor /dev/apuext fast-trigger interface (GPL mdw_ext_ioctl.h) ===== */

#define APUEXT_MAGICNO		'E'

enum MDW_EXT_HS_TYPE {
	MDW_EXT_HS_TYPE_VERSION,
};

struct mdw_ext_hs_in {
	__u64 op;
	__u64 reserve0;
	__u64 reserve1;
	__u64 reserve2;
};

struct mdw_ext_hs_out {
	__u64 out0;
	__u64 out1;
	__u64 out2;
	__u64 out3;
};

union mdw_ext_hs_args {
	struct mdw_ext_hs_in in;
	struct mdw_ext_hs_out out;
};

struct mdw_ext_cmd_in {
	__u64 ext_id;
	__u64 reserve0;
	__u64 reserve1;
	__u64 reserve2;
};

struct mdw_ext_cmd_out {
	__s64 fence;
	__u64 u_done;
	__u64 reserve0;
	__u64 reserve1;
};

union mdw_ext_cmd_args {
	struct mdw_ext_cmd_in in;
	struct mdw_ext_cmd_out out;
};

#define APUEXT_IOCTL_HS \
	_IOWR(APUEXT_MAGICNO, 1, union mdw_ext_hs_args)
#define APUEXT_IOCTL_CMD \
	_IOWR(APUEXT_MAGICNO, 2, union mdw_ext_cmd_args)

/* Local compatibility aliases for earlier revisions of this header. */
#define mdla_ioctl_run_cmd		ioctl_run_cmd
#define mdla_ioctl_run_cmd_sync		ioctl_run_cmd_sync
#define mdla_ioctl_wait_cmd		ioctl_wait_cmd
#define mdla_ioctl_config		ioctl_config
#define mdla_ioctl_power		mdla_power
#define IOCTL_RUN_CMD_SYNC_LOCAL	IOCTL_RUN_CMD_SYNC

#endif /* _UAPI_LINUX_MTK_APU_H */
