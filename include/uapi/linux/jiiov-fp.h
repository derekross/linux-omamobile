/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Userspace interface of the JIIOV fingerprint board-control and SPI proxy
 * driver (Motorola Edge 2025 / MT6878, or any board using the jiiov,fingerprint
 * binding).
 *
 * On a stock phone the JIIOV ANC trustlet (Kinibi TA 0302) and DrSpi driver
 * (031c) drive the sensor over SPI; Linux only owns the MT6369 VFP supply,
 * reset GPIO 155 and interrupt GPIO 8.  This interface lets a bring-up tool
 * do the same power/reset/IRQ handling and, until the Kinibi stack is up,
 * carry SPI frames from userspace.
 */
#ifndef _UAPI_LINUX_JIIOV_FP_H
#define _UAPI_LINUX_JIIOV_FP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define JIIOV_FP_IOC_MAGIC	'j'

struct jiiov_fp_status {
	__u32 powered;
	__u32 users;
	__u32 irq_count;
	__u32 reset_count;
};

struct jiiov_fp_spi_xfer {
	__u64 tx_buf;		/* user pointer, optional */
	__u64 rx_buf;		/* user pointer, optional */
	__u32 len;		/* 1..4096 bytes */
	__u32 speed_hz;		/* 0: use the DT spi-max-frequency */
};

#define JIIOV_FP_IOC_POWER_ON	_IO(JIIOV_FP_IOC_MAGIC, 0)
#define JIIOV_FP_IOC_POWER_OFF	_IO(JIIOV_FP_IOC_MAGIC, 1)
#define JIIOV_FP_IOC_RESET	_IO(JIIOV_FP_IOC_MAGIC, 2)
#define JIIOV_FP_IOC_GET_STATUS	_IOR(JIIOV_FP_IOC_MAGIC, 3, struct jiiov_fp_status)
#define JIIOV_FP_IOC_SPI_XFER	_IOWR(JIIOV_FP_IOC_MAGIC, 4, struct jiiov_fp_spi_xfer)

/*
 * Stock Motorola anc_fps_mmi.ko / vendor anc.hal.so compatibility ABI.
 * The vendor HAL issues these 0x61xx ioctls (magic 'a') on /dev/jiiov_fp
 * and expects the stock command values; the driver accepts them as aliases
 * alongside JIIOV_FP_IOC_* above.  Commands stock does not implement
 * (SET_SPI_SPEED, REPORT_KEY_EVENT) return -EINVAL just like stock.
 */
#define JIIOV_FP_STOCK_IOC_MAGIC	0x61

struct jiiov_fp_stock_key_event {
	__u32 key;
	__u32 value;
};

struct jiiov_fp_stock_product_id {
	__u8 id[16];
};

#define JIIOV_FP_STOCK_IOC_RESET		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0)
#define JIIOV_FP_STOCK_IOC_REQUEST_RESOURCE	_IO(JIIOV_FP_STOCK_IOC_MAGIC, 1)
#define JIIOV_FP_STOCK_IOC_RELEASE_RESOURCE	_IO(JIIOV_FP_STOCK_IOC_MAGIC, 2)
#define JIIOV_FP_STOCK_IOC_ENABLE_IRQ		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 3)
#define JIIOV_FP_STOCK_IOC_DISABLE_IRQ		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 4)
#define JIIOV_FP_STOCK_IOC_IRQ_INIT		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 5)
#define JIIOV_FP_STOCK_IOC_IRQ_DEINIT		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 6)
#define JIIOV_FP_STOCK_IOC_SET_IRQ_MASK		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 7)
#define JIIOV_FP_STOCK_IOC_CLEAR_IRQ_MASK	_IO(JIIOV_FP_STOCK_IOC_MAGIC, 8)
#define JIIOV_FP_STOCK_IOC_OPEN_SPI_CLK		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 9)
#define JIIOV_FP_STOCK_IOC_CLOSE_SPI_CLK	_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0x0a)
#define JIIOV_FP_STOCK_IOC_POWER_ON		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0x0b)
#define JIIOV_FP_STOCK_IOC_POWER_OFF		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0x0c)
#define JIIOV_FP_STOCK_IOC_SET_SPI_SPEED	_IOW(JIIOV_FP_STOCK_IOC_MAGIC, 0x0d, __u32)
#define JIIOV_FP_STOCK_IOC_CLEAR_TP_FLAG	_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0x0e)
#define JIIOV_FP_STOCK_IOC_WAKE_LOCK		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0x0f)
#define JIIOV_FP_STOCK_IOC_WAKE_UNLOCK		_IO(JIIOV_FP_STOCK_IOC_MAGIC, 0x10)
#define JIIOV_FP_STOCK_IOC_REPORT_KEY_EVENT \
	_IOW(JIIOV_FP_STOCK_IOC_MAGIC, 0x11, struct jiiov_fp_stock_key_event)
#define JIIOV_FP_STOCK_IOC_SET_PRODUCT_ID \
	_IOW(JIIOV_FP_STOCK_IOC_MAGIC, 0x12, struct jiiov_fp_stock_product_id)
#define JIIOV_FP_STOCK_IOC_GET_IRQ_PIN_LEVEL \
	_IOR(JIIOV_FP_STOCK_IOC_MAGIC, 0x13, __u8)

#endif /* _UAPI_LINUX_JIIOV_FP_H */
