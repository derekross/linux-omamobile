/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * MediaTek MT6878 CCCI modem channel UAPI.
 *
 * The character devices exported by mtk-ccci (/dev/ccci_at, /dev/ccci_mipc0..9,
 * /dev/ccci_fs, /dev/ccci_rpc, /dev/ccci_aud) accept read()/write()/poll() for
 * the channel data and these read-only ioctls for modem state and channel
 * information.  No ioctl writes modem NV or firmware.
 */
#ifndef _UAPI_LINUX_CCCI_H
#define _UAPI_LINUX_CCCI_H

#include <linux/ioctl.h>
#include <linux/types.h>

enum ccci_md_state {
	CCCI_MD_STATE_OFF = 0,
	CCCI_MD_STATE_WAIT_HS1 = 1,
	CCCI_MD_STATE_WAIT_HS2 = 2,
	CCCI_MD_STATE_READY = 3,
	CCCI_MD_STATE_EXCEPTION = 4,
	CCCI_MD_STATE_STOPPED = 5,
	CCCI_MD_STATE_FAILED = 6,
};

#define CCCI_CHANNEL_F_USER_HEADER	(1U << 0)
#define CCCI_CHANNEL_F_READY		(1U << 1)

struct ccci_ioc_boot_status {
	__u32 status[2];
	__u32 state;
	__u32 reserved;
};

struct ccci_ioc_md_info {
	__u32 version;
	__u32 state;
	__u32 md_cap;
	__u32 md_img_size;
	__u64 md_mem_base;
	__u32 md_mem_size;
	__u32 smem_count;
	__u32 tag_count;
	__u32 reserved;
};

struct ccci_ioc_channel_info {
	__u32 rx_ch;
	__u32 tx_ch;
	__u32 txq;
	__u32 flags;
};

#define CCCI_IOC_GET_MD_STATE		_IOR('C', 0, __u32)
#define CCCI_IOC_GET_BOOT_STATUS	_IOR('C', 1, struct ccci_ioc_boot_status)
#define CCCI_IOC_GET_MD_INFO		_IOR('C', 2, struct ccci_ioc_md_info)
#define CCCI_IOC_GET_CHANNEL		_IOR('C', 3, struct ccci_ioc_channel_info)

/*
 * Compatibility ioctls used by the stock MTK libccci_util / ccci_mdinit /
 * ccci_rpcd.  They are best-effort adapters onto the mainline driver's
 * channel devices; a native daemon should use the simple read/write/poll
 * channels and the ioctls above.  No ioctl writes modem NV or firmware.
 */
#define CCCI_IOC_LEGACY_GET_MD_STATE	_IOR('C', 0x01, __u32) /* 0x80044301 */
#define CCCI_IOC_LEGACY_DO_STOP_MD	_IO('C', 0x0c)         /* 0x0000430c */
#define CCCI_IOC_LEGACY_DO_START_MD	_IO('C', 0x0d)         /* 0x0000430d */

/* 0x4040432f: opaque 0x40-byte boot data (stored only; never sent to NV) */
struct ccci_ioc_boot_data {
	__u32 data[16];
};

#define CCCI_IOC_LEGACY_SET_BOOT_DATA	_IOW('C', 0x2f, struct ccci_ioc_boot_data)

/* CCB shared-memory compatibility (stock libccci_util) */
#define CCCI_IOC_LEGACY_SMEM_BASE	_IOR('C', 0x30, __u32) /* 0x80044330 */
#define CCCI_IOC_LEGACY_SMEM_LEN	_IOR('C', 0x31, __u32) /* 0x80044331 */
#define CCCI_IOC_LEGACY_CCB_SUPPORT	_IOR('C', 0x35, __u32) /* 0x80044335 */
#define CCCI_IOC_LEGACY_CCB_WRITE_DONE	_IOW('C', 0x32, __u32) /* 0x40044332 */
#define CCCI_IOC_LEGACY_CCB_POLL	_IOR('C', 0x33, __u32) /* 0x80044333 */
#define CCCI_IOC_LEGACY_CCB_POLL_CANCEL	_IO('C', 0x4c)         /* 0x0000434c */
#define CCCI_IOC_LEGACY_CCB_CONFIG_LEN	_IOR('C', 0x3f, __u32) /* 0x8004433f */

/* 0xc0184340: in index in word 0; out 24-byte CCB config entry */
struct ccci_ioc_ccb_config {
	__u32 index;
	__u32 user_id;
	__u32 dl_page;
	__u32 dl_size;
	__u32 ul_page;
	__u32 ul_size;
};

#define CCCI_IOC_LEGACY_CCB_CONFIG	_IOWR('C', 0x40, struct ccci_ioc_ccb_config)

/* 0xc0104347: on /dev/ccci_ccb_ctrl; followed by mmap() */
struct ccci_ioc_ccb_ctrl_info {
	__u32 base_lo;
	__u32 base_hi;
	__u32 size;
	__u32 reserved;
};

#define CCCI_IOC_LEGACY_CCB_CTRL_INFO	_IOWR('C', 0x47, struct ccci_ioc_ccb_ctrl_info)

/* RPC ioctls seen in stock ccci_rpcd (header-framed stream is preferred) */
#define CCCI_IOC_LEGACY_RPC_BUF_INDEX	_IO(0x52, 0x01)        /* 0x00005201 */
#define CCCI_IOC_LEGACY_RPC_CMD		_IOR(0x52, 0x02, __u32) /* 0x80045202 */

#endif /* _UAPI_LINUX_CCCI_H */
