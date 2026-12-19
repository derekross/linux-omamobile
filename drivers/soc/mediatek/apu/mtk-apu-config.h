/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * APU shared config layout, from Motorola Mobility kernel_device_modules-6.1
 * drivers/misc/mediatek/apusys/apusys_rv/apu_config.h (GPL-2.0,
 * Copyright (c) 2020 MediaTek Inc.).
 */
#ifndef _MTK_APU_CONFIG_H
#define _MTK_APU_CONFIG_H

#include <linux/build_bug.h>
#include <linux/stddef.h>

#define APU_CONFIG_MAGIC	0xc0de0101
#define APU_CONFIG_REV		0x1
#define APU_CONFIG_SIZE		(round_up(sizeof(struct apu_config_v1), PAGE_SIZE))

struct apu_ipi_config {
	u64 in_buf_da;
	u64 out_buf_da;
} __packed;

struct apu_vpu_init_info {
	u32 vpu_num;
	u32 cfg_addr;
	u32 cfg_size;
	u32 algo_info_ptr[6];
	u32 rst_vec[3];
	u32 dmem_addr[3];
	u32 imem_addr[3];
	u32 iram_addr[3];
	u32 cmd_addr[3];
	u32 log_addr[3];
	u32 log_size[3];
} __packed;

struct apu_chip_data {
	u32 s_code;
	u32 b_code;
	u32 r_code;
	u32 a_code;
} __packed;

struct apu_logger_init_info {
	u32 iova;
	u32 iova_h;
	u32 aov_iova;
	u32 aov_iova_h;
	u32 aov_buf_sz;
	u32 lbc_sz;
} __packed;

struct apu_reviser_init_info {
	u32 boundary;
	u64 dram[32];
} __packed;

struct apu_mvpu_preempt_data {
	u32 itcm_buffer_core_0[5];
	u32 l1_buffer_core_0[5];
	u32 itcm_buffer_core_1[5];
	u32 l1_buffer_core_1[5];
} __packed;

enum apu_user_config {
	eAPU_IPI_CONFIG = 0x0,
	eVPU_INIT_INFO,
	eAPUSYS_CHIP_DATA,
	eLOGGER_INIT_INFO,
	eREVISER_INIT_INFO,
	eMVPU_PREEMPT_DATA,
	eUSER_CONFIG_MAX
};

struct apu_config_v1_entry_table {
	u32 user_entry[eUSER_CONFIG_MAX];
} __packed;

struct apu_config_v1 {
	u32 header_magic;
	u32 header_rev;
	u32 entry_offset;
	u32 config_size;

	u32 ramdump_offset;
	u32 ramdump_type;
	u32 ramdump_module;
	u64 time_offset;
	u64 time_diff;
	u64 time_diff_cycle;

	u8 entry_tbl[sizeof(struct apu_config_v1_entry_table)];

	u8 user0_data[sizeof(struct apu_ipi_config)];
	u8 user1_data[sizeof(struct apu_vpu_init_info)];
	u8 user2_data[sizeof(struct apu_chip_data)];
	u8 user3_data[sizeof(struct apu_logger_init_info)];
	u8 user4_data[sizeof(struct apu_reviser_init_info)];
	u8 user5_data[sizeof(struct apu_mvpu_preempt_data)];
} __packed;

static_assert(sizeof(struct apu_config_v1) == 0x250);
static_assert(offsetof(struct apu_config_v1, entry_offset) == 0x08);
static_assert(offsetof(struct apu_config_v1, config_size) == 0x0c);
static_assert(offsetof(struct apu_config_v1, ramdump_offset) == 0x10);
static_assert(offsetof(struct apu_config_v1, time_offset) == 0x1c);
static_assert(offsetof(struct apu_config_v1, time_diff) == 0x24);
static_assert(offsetof(struct apu_config_v1, time_diff_cycle) == 0x2c);
static_assert(offsetof(struct apu_config_v1, entry_tbl) == 0x34);
static_assert(offsetof(struct apu_config_v1, user0_data) == 0x4c);
static_assert(offsetof(struct apu_config_v1, user1_data) == 0x5c);
static_assert(offsetof(struct apu_config_v1, user2_data) == 0xd4);
static_assert(offsetof(struct apu_config_v1, user3_data) == 0xe4);
static_assert(offsetof(struct apu_config_v1, user4_data) == 0xfc);
static_assert(offsetof(struct apu_config_v1, user5_data) == 0x200);
static_assert(sizeof(struct apu_config_v1_entry_table) == 24);
static_assert(sizeof(struct apu_ipi_config) == 16);
static_assert(sizeof(struct apu_vpu_init_info) == 120);
static_assert(sizeof(struct apu_chip_data) == 16);
static_assert(sizeof(struct apu_logger_init_info) == 24);
static_assert(sizeof(struct apu_reviser_init_info) == 260);
static_assert(sizeof(struct apu_mvpu_preempt_data) == 80);

#endif /* _MTK_APU_CONFIG_H */
