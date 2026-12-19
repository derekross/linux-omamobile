/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * MediaTek APU (APUSYS) / MDLA userspace ABI for the MT6878 initial port.
 *
 * Portions derived from Motorola Mobility GPL-2.0 source
 * drivers/misc/mediatek/apusys/mdla/common/mdla_ioctl.h
 * (Copyright (c) 2019 MediaTek Inc., GPL-2.0).
 * Pointer fields are kept as __u64 to keep the arm64 layout identical.
 */
#ifndef _UAPI_LINUX_MTK_APU_H
#define _UAPI_LINUX_MTK_APU_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* APU control / validation interface (/dev/apusys) */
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

#define APU_IOC_GET_INFO	_IOWR(APU_IOC_MAGIC, 0, struct apu_ioc_info)
#define APU_IOC_POWER		_IOWR(APU_IOC_MAGIC, 1, struct apu_ioc_power)
#define APU_IOC_MEM_ALLOC	_IOWR(APU_IOC_MAGIC, 2, struct apu_ioc_mem)
#define APU_IOC_MEM_FREE	_IOWR(APU_IOC_MAGIC, 3, struct apu_ioc_mem_free)
#define APU_IOC_FW_INFO		_IOR(APU_IOC_MAGIC, 4, struct apu_ioc_fw_info)
#define APU_IOC_FW_LOAD		_IOWR(APU_IOC_MAGIC, 5, struct apu_ioc_fw_info)
#define APU_IOC_BOOT		_IOWR(APU_IOC_MAGIC, 6, struct apu_ioc_boot)
#define APU_IOC_IPI		_IOWR(APU_IOC_MAGIC, 7, struct apu_ioc_ipi)

/* MDLA control interface (/dev/mdlactl) */
#define IOC_MDLA		('\x1d')

enum mdla_cmd_result {
	MDLA_CMD_SUCCESS = 0,
	MDLA_CMD_TIMEOUT = 1,
};

enum mdla_config {
	MDLA_CFG_NONE = 0,
	MDLA_CFG_TIMEOUT_GET = 1,
	MDLA_CFG_TIMEOUT_SET = 2,
	MDLA_CFG_FIFO_SZ_GET = 3,
	MDLA_CFG_FIFO_SZ_SET = 4,
	MDLA_CFG_GSM_INFO = 5,
};

struct mdla_ioctl_run_cmd {
	struct {
		__u32 size;
		__u32 mva;
		__u64 pa;
		__u64 kva;
		__u32 id;
		__u8 type;
		__u64 data;
		__s32 ion_share_fd;
		__s32 ion_handle;
		__u64 ion_khandle;
	} buf;

	__u32 offset;
	__u32 count;
	__u32 id;
	__u8 priority;
	__u8 boost_value;
};

struct mdla_ioctl_wait_cmd {
	__u32 id;
	__s32 result;
	__u64 queue_time;
	__u64 busy_time;
	__u32 bandwidth;
};

struct mdla_ioctl_run_cmd_sync {
	struct mdla_ioctl_run_cmd req;
	struct mdla_ioctl_wait_cmd res;
	__u32 mdla_id;
};

struct mdla_ioctl_config {
	__u32 op;
	__u32 arg_count;
	__u64 arg[8];
};

struct mdla_ioctl_power {
	__u8 boost_value;
	__u32 core_id;
};

/* Test-only command: validate/build a handcrafted MDLA command or query via IPI. */
enum mdla_ioc_test_cmd {
	MDLA_TEST_DRY_RUN = 0,
	MDLA_TEST_IPI_INFO,
	MDLA_TEST_FORCE_POWER,
	MDLA_TEST_ADDR_INFO,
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

#define IOCTL_RUN_CMD_SYNC	_IOWR(IOC_MDLA, 2, struct mdla_ioctl_run_cmd_sync)
#define IOCTL_RUN_CMD_ASYNC	_IOWR(IOC_MDLA, 3, struct mdla_ioctl_run_cmd_sync)
#define IOCTL_WAIT_CMD		_IOWR(IOC_MDLA, 4, struct mdla_ioctl_wait_cmd)
#define IOCTL_CONFIG		_IOWR(IOC_MDLA, 64, struct mdla_ioctl_config)
#define IOCTL_SET_POWER		_IOW(IOC_MDLA, 17, struct mdla_ioctl_power)
#define MDLA_IOC_TEST		_IOWR(IOC_MDLA, 40, struct mdla_ioc_test)

#endif /* _UAPI_LINUX_MTK_APU_H */
