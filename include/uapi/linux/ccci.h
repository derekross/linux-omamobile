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

#endif /* _UAPI_LINUX_CCCI_H */
