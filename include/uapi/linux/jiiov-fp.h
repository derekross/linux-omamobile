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

#endif /* _UAPI_LINUX_JIIOV_FP_H */
