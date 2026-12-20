// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 MDLA v3.5 controller / rpmsg interface.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0),
 * commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2:
 *   drivers/misc/mediatek/apusys/mdla/common/{mdla_ioctl.c,mdla_ioctl.h}
 *   drivers/misc/mediatek/apusys/mdla/platform/{mdla_plat_driver.c,
 *       mdla_plat_device.c}
 *   drivers/misc/mediatek/apusys/mdla/platform/rv/{mdla_rv.c,mdla_data.c}
 *   drivers/misc/mediatek/apusys/mdla/utilities/mdla_ipi.{c,h}
 * Copyright (c) 2019-2021 MediaTek Inc.
 *
 * Stock MT6878 uses the "mdla-rv" platform data: CFG_MICRO_P_SUPPORT. The
 * MDLA microcode runs on the RV33 firmware; the mdla-tx/mdla-rx endpoints
 * carry configuration, PMU/debug and MICROP messages, while actual commands
 * are executed through the apu-mdw-rpmsg middleware (mtk-apu-mdw.c). The
 * vendor driver does not ship mdla_cfg_data.h microcode here; the buffers
 * are allocated and may optionally be populated from owner-staged firmware
 * files, never committed.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/rpmsg.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string_choices.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>
#include <uapi/linux/mtk_apu.h>

#include "mtk-apu.h"

#define MDLA_DEVICE_NAME	"mdlactl"
#define MDLA_DMA_MASK		DMA_BIT_MASK(32)
#define MDLA_CFG0_SIZE		0x400
#define MDLA_CFG1_SIZE		0xFF00
#define MDLA_BACKUP_SIZE(c)	(1024 * (c) * 4)
#define MDLA_DBG_SIZE(c)	(0x1000 + 0x1000 * (c))
#define MDLA_RV_DBG_SIZE	0x2000
#define MDLA_DEFAULT_TIMEOUT	6000
#define MDLA_IPI_TIMEOUT_MS	10

/* enum MDLA_IPI_TYPE_0 / TYPE_1 from mdla_ipi.h. */
enum mdla_ipi_type0 {
	MDLA_IPI_PWR_TIME = 0,
	MDLA_IPI_TIMEOUT,
	MDLA_IPI_ULOG,
	MDLA_IPI_TRACE_ENABLE,
	MDLA_IPI_CMD_CHECK,
	MDLA_IPI_PREEMPT_CNT,
	MDLA_IPI_PMU_COUNT,
	MDLA_IPI_ADDR,
	MDLA_IPI_PROFILE_EN,
	MDLA_IPI_FORCE_PWR_ON,
	MDLA_IPI_DUMP_CMDBUF_EN,
	MDLA_IPI_INFO,
	MDLA_IPI_MICROP_MSG,
	MDLA_IPI_PLAT,
	MDLA_IPI_HALT_STA,
};

enum mdla_ipi_addr_type1 {
	MDLA_IPI_ADDR_BOOT = 0,
	MDLA_IPI_ADDR_MAIN,
	MDLA_IPI_ADDR_DBG_DATA,
	MDLA_IPI_ADDR_BACKUP_DATA,
	MDLA_IPI_ADDR_RV_DATA,
	MDLA_IPI_ADDR_BOOT_SZ,
	MDLA_IPI_ADDR_MAIN_SZ,
	MDLA_IPI_ADDR_DBG_DATA_SZ,
	MDLA_IPI_ADDR_BACKUP_DATA_SZ,
	MDLA_IPI_ADDR_RV_DATA_SZ,
};

enum mdla_ipi_info_type1 {
	MDLA_IPI_INFO_PWR = 0,
	MDLA_IPI_INFO_REG,
	MDLA_IPI_INFO_CMDBUF,
	MDLA_IPI_INFO_PROF,
};

enum mdla_ipi_microp_msg_type1 {
	MDLA_IPI_MICROP_MSG_TIMEOUT,
	MDLA_IPI_MICROP_MSG_DBG_INFO,
};

enum mdla_ipi_dir {
	MDLA_IPI_READ = 0,
	MDLA_IPI_WRITE,
};

struct mdla_ipi_msg {
	u32 type0;
	u16 type1;
	u16 dir;
	u64 data;
};

struct mtk_mdla_dev {
	struct device *dev;
	struct mtk_apu_dev *apu;
	struct device *apu_dev;
	struct miscdevice misc;
	struct dentry *dbg_root;
	u32 version;
	u32 core_num;
	u32 timeout_ms;
	u32 force_pwr_on;
	char boot_method[32];
	bool cfg_valid;
	void *cfg0;
	dma_addr_t cfg0_da;
	void *cfg1;
	dma_addr_t cfg1_da;
	void *backup_mem;
	dma_addr_t backup_da;
	size_t backup_size;
	void *dbg_mem;
	dma_addr_t dbg_da;
	size_t dbg_size;
	void *rv_dbg_mem;
	dma_addr_t rv_dbg_da;
	size_t rv_dbg_size;
	/* serializes mdla-tx IPI request/reply exchanges */
	struct mutex ipi_lock;
	struct rpmsg_device *tx_rpdev;
	struct rpmsg_device *rx_rpdev;
	struct completion tx_ack;
	struct mdla_ipi_msg tx_reply;
	bool tx_reply_valid;
	struct delayed_work addr_work;
	u32 tx_sends;
	u32 tx_errors;
	u32 rx_msgs;
	u32 microp_msgs;
	u32 last_cmd_id;
	u64 last_busy_ns;
};

static struct mtk_mdla_dev *g_mdla;

static int mtk_mdla_alloc_debug_mem(struct mtk_mdla_dev *mdla);

static int mtk_mdla_send_ipi_locked(struct mtk_mdla_dev *mdla, u32 type0,
				    u32 type1, u32 dir, u64 data,
				    struct mdla_ipi_msg *reply, u32 timeout_ms)
{
	struct mdla_ipi_msg msg = {
		.type0 = type0,
		.type1 = (u16)type1,
		.dir = (u16)dir,
		.data = data,
	};
	int ret;

	if (!mdla->tx_rpdev || !mdla->tx_rpdev->ept)
		return -ENODEV;

	/* Vendor mdla_ipi_send(): power hint, send, power-off hint on error. */
	ret = rpmsg_sendto(mdla->tx_rpdev->ept, NULL, 1, 0);
	if (ret && ret != -EOPNOTSUPP)
		return ret;

	if (dir == MDLA_IPI_READ) {
		reinit_completion(&mdla->tx_ack);
		mdla->tx_reply_valid = false;
	}

	ret = rpmsg_send(mdla->tx_rpdev->ept, &msg, sizeof(msg));
	if (ret) {
		mdla->tx_errors++;
		rpmsg_sendto(mdla->tx_rpdev->ept, NULL, 0, 1);
		return ret;
	}
	mdla->tx_sends++;

	if (dir == MDLA_IPI_READ) {
		unsigned long ack_timeout = msecs_to_jiffies(timeout_ms ?:
							    MDLA_IPI_TIMEOUT_MS);

		if (!wait_for_completion_timeout(&mdla->tx_ack,
						 ack_timeout)) {
			mdla->tx_errors++;
			rpmsg_sendto(mdla->tx_rpdev->ept, NULL, 0, 1);
			return -ETIMEDOUT;
		}
		if (!mdla->tx_reply_valid) {
			rpmsg_sendto(mdla->tx_rpdev->ept, NULL, 0, 1);
			return -EPROTO;
		}
		if (reply)
			*reply = mdla->tx_reply;
	}
	/*
	 * Power-off hint is sent from mtk_mdla_tx_cb() when the firmware reply
	 * arrives; do not send a duplicate here.
	 */
	return 0;
}

static int mtk_mdla_send_ipi(struct mtk_mdla_dev *mdla, u32 type0, u32 type1,
			     u32 dir, u64 data, struct mdla_ipi_msg *reply,
			     u32 timeout_ms)
{
	int ret;

	if (!mdla)
		return -ENODEV;
	mutex_lock(&mdla->ipi_lock);
	ret = mtk_mdla_send_ipi_locked(mdla, type0, type1, dir, data, reply,
				       timeout_ms);
	mutex_unlock(&mdla->ipi_lock);
	return ret;
}

static int mtk_mdla_send_addr_info(struct mtk_mdla_dev *mdla)
{
	int ret = 0, r;

	if (!mdla)
		return 0;
	/*
	 * Vendor mdla_plat_send_addr_info(): BOOT/MAIN only when cfg0/cfg1 are
	 * valid staged buffers; backup/dbg/rv_dbg are sent independently.  On
	 * the stock secure-preload path cfg_valid is false, so RV33 keeps the
	 * secure_info offsets loaded by LK/ATF.
	 */
	if (mdla->cfg_valid && mdla->cfg0_da && mdla->cfg1_da) {
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_BOOT,
				      MDLA_IPI_WRITE, (u64)mdla->cfg0_da, NULL, 0);
		ret |= r;
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_MAIN,
				      MDLA_IPI_WRITE, (u64)mdla->cfg1_da, NULL, 0);
		ret |= r;
	}
	if (mdla->backup_da) {
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR,
				      MDLA_IPI_ADDR_BACKUP_DATA, MDLA_IPI_WRITE,
				      (u64)mdla->backup_da, NULL, 0);
		ret |= r;
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR,
				      MDLA_IPI_ADDR_BACKUP_DATA_SZ,
				      MDLA_IPI_WRITE, mdla->backup_size, NULL,
				      0);
		ret |= r;
	}
	if (mdla->dbg_da) {
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_DBG_DATA,
				      MDLA_IPI_WRITE, (u64)mdla->dbg_da, NULL, 0);
		ret |= r;
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_DBG_DATA_SZ,
				      MDLA_IPI_WRITE, mdla->dbg_size, NULL, 0);
		ret |= r;
	}
	if (mdla->rv_dbg_da) {
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_RV_DATA,
				      MDLA_IPI_WRITE, (u64)mdla->rv_dbg_da, NULL,
				      0);
		ret |= r;
		r = mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_RV_DATA_SZ,
				      MDLA_IPI_WRITE, mdla->rv_dbg_size, NULL, 0);
		ret |= r;
	}
	if (ret)
		dev_warn(mdla->dev, "mdla addr info IPI failed: %d\n", ret);
	return ret;
}

static void mtk_mdla_addr_work(struct work_struct *work)
{
	struct mtk_mdla_dev *mdla = container_of(to_delayed_work(work),
						 struct mtk_mdla_dev,
						 addr_work);

	/* Vendor sleeps 1 s before publishing addresses after tx probe. */
	mtk_mdla_send_addr_info(mdla);
}

static void mtk_mdla_handle_microp(struct mtk_mdla_dev *mdla,
				   const struct mdla_ipi_msg *msg)
{
	mdla->microp_msgs++;
	if (msg->type1 == MDLA_IPI_MICROP_MSG_TIMEOUT)
		dev_err(mdla->dev,
			"mdla MICROP timeout message data=0x%llx\n",
			msg->data);
	else
		dev_info(mdla->dev,
			 "mdla MICROP msg type1=%u data=0x%llx\n",
			 msg->type1, msg->data);
}

static int mtk_mdla_tx_cb(struct rpmsg_device *rpdev, void *data, int len,
			  void *priv, u32 src)
{
	struct mtk_mdla_dev *mdla = g_mdla;
	struct mdla_ipi_msg *msg = data;

	if (!mdla) {
		pr_info("mdla-tx: %d-byte message before platform device\n", len);
		return 0;
	}
	if (len < sizeof(*msg)) {
		dev_warn(mdla->dev, "mdla-tx short message %d\n", len);
		return -EINVAL;
	}
	if (msg->type0 == MDLA_IPI_MICROP_MSG) {
		dev_err(mdla->dev,
			"mdla-tx MICROP_MSG on tx channel type1=%u data=0x%llx\n",
			msg->type1, msg->data);
	} else if (msg->dir != MDLA_IPI_READ) {
		dev_dbg(mdla->dev, "mdla-tx unexpected dir=%u type0=%u\n",
			msg->dir, msg->type0);
	} else {
		mdla->tx_reply = *msg;
		mdla->tx_reply_valid = true;
	}
	complete(&mdla->tx_ack);
	if (mdla->tx_rpdev && mdla->tx_rpdev->ept)
		rpmsg_sendto(mdla->tx_rpdev->ept, NULL, 0, 1);
	return 0;
}

static int mtk_mdla_rx_cb(struct rpmsg_device *rpdev, void *data, int len,
			  void *priv, u32 src)
{
	struct mtk_mdla_dev *mdla = g_mdla;
	struct mdla_ipi_msg *msg = data;
	struct mdla_ipi_msg ack;
	int ret;

	if (!mdla) {
		pr_info("mdla-rx: %d-byte message before platform device\n", len);
		return 0;
	}
	if (len < sizeof(*msg)) {
		dev_warn(mdla->dev, "mdla-rx short message %d\n", len);
		return -EINVAL;
	}
	mdla->rx_msgs++;
	if (msg->type0 != MDLA_IPI_MICROP_MSG) {
		dev_err(mdla->dev,
			"mdla-rx non-MICROP message type0=%u type1=%u\n",
			msg->type0, msg->type1);
		return 0;
	}
	mtk_mdla_handle_microp(mdla, msg);
	if (!rpdev || !rpdev->ept)
		return 0;
	ack.type0 = msg->type0;
	ack.type1 = msg->type1;
	ack.dir = msg->dir;
	ack.data = msg->data;
	ret = rpmsg_send(rpdev->ept, &ack, sizeof(ack));
	if (ret)
		dev_warn(mdla->dev, "mdla-rx ack send failed: %d\n", ret);
	return 0;
}

static int mtk_mdla_tx_probe(struct rpmsg_device *rpdev)
{
	struct mtk_mdla_dev *mdla = g_mdla;
	int ret;

	dev_info(&rpdev->dev, "mdla-tx rpmsg channel: name=%s src=0x%x\n",
		 rpdev->id.name, rpdev->src);
	if (!mdla)
		return 0;
	mdla->tx_rpdev = rpdev;
	/* The channel appears after RV33 boot, inside the APU power window. */
	ret = mtk_mdla_alloc_debug_mem(mdla);
	if (ret)
		dev_warn(mdla->dev,
			 "mdla: debug buffer allocation failed (%d); omitting from addr info IPI\n",
			 ret);
	/* Match vendor mdla_plat_up_init(): publish cfg after 1 s. */
	schedule_delayed_work(&mdla->addr_work, msecs_to_jiffies(1000));
	return 0;
}

static void mtk_mdla_tx_remove(struct rpmsg_device *rpdev)
{
	struct mtk_mdla_dev *mdla = g_mdla;

	if (mdla && mdla->tx_rpdev == rpdev) {
		cancel_delayed_work_sync(&mdla->addr_work);
		mdla->tx_rpdev = NULL;
	}
}

static int mtk_mdla_rx_probe(struct rpmsg_device *rpdev)
{
	struct mtk_mdla_dev *mdla = g_mdla;

	dev_info(&rpdev->dev, "mdla-rx rpmsg channel: name=%s src=0x%x\n",
		 rpdev->id.name, rpdev->src);
	if (mdla)
		mdla->rx_rpdev = rpdev;
	return 0;
}

static void mtk_mdla_rx_remove(struct rpmsg_device *rpdev)
{
	struct mtk_mdla_dev *mdla = g_mdla;

	if (mdla && mdla->rx_rpdev == rpdev)
		mdla->rx_rpdev = NULL;
}

static const struct rpmsg_device_id mtk_mdla_tx_id_table[] = {
	{ .name = "mdla-tx-rpmsg" },
	{ .name = "apu-mdla-tx" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, mtk_mdla_tx_id_table);

static const struct rpmsg_device_id mtk_mdla_rx_id_table[] = {
	{ .name = "mdla-rx-rpmsg" },
	{ .name = "apu-mdla-rx" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, mtk_mdla_rx_id_table);

static const struct of_device_id mtk_mdla_tx_of_match[] = {
	{ .compatible = "mediatek,mdla-tx-rpmsg" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_mdla_tx_of_match);

static const struct of_device_id mtk_mdla_rx_of_match[] = {
	{ .compatible = "mediatek,mdla-rx-rpmsg" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_mdla_rx_of_match);

static struct rpmsg_driver mtk_mdla_tx_driver = {
	.drv = {
		.name = "mdla-tx-rpmsg",
		.of_match_table = mtk_mdla_tx_of_match,
	},
	.id_table = mtk_mdla_tx_id_table,
	.probe = mtk_mdla_tx_probe,
	.remove = mtk_mdla_tx_remove,
	.callback = mtk_mdla_tx_cb,
};

static struct rpmsg_driver mtk_mdla_rx_driver = {
	.drv = {
		.name = "mdla-rx-rpmsg",
		.of_match_table = mtk_mdla_rx_of_match,
	},
	.id_table = mtk_mdla_rx_id_table,
	.probe = mtk_mdla_rx_probe,
	.remove = mtk_mdla_rx_remove,
	.callback = mtk_mdla_rx_cb,
};

static int mtk_mdla_query_info(struct mtk_mdla_dev *mdla, u32 type0,
			       u32 type1, u64 data, struct mdla_ioc_test *t)
{
	struct mdla_ipi_msg reply;
	int ret;

	ret = mtk_mdla_send_ipi(mdla, type0, type1, MDLA_IPI_READ, data,
				&reply, MDLA_IPI_TIMEOUT_MS);
	t->result = ret;
	if (!ret)
		t->data = reply.data;
	return ret;
}

/* Vendor mdla_ioctl.c: copies sizeof(ioctl_run_cmd_sync) despite cmd size. */
static long mtk_mdla_run_sync(struct mtk_mdla_dev *mdla, void __user *uarg)
{
	struct ioctl_run_cmd_sync cs;
	u32 size;
	u64 busy_ns = 0;
	s32 sc_ret = 0;
	u32 cmd_id = 0;
	int ret;

	if (copy_from_user(&cs, uarg, sizeof(cs)))
		return -EFAULT;
	if (cs.mdla_id >= mdla->core_num) {
		ret = -EINVAL;
		goto out;
	}
	if (!cs.req.count || !cs.req.buf.size ||
	    cs.req.offset >= cs.req.buf.size) {
		ret = -EINVAL;
		cs.res.result = MDLA_CMD_TIMEOUT;
		goto out;
	}
	if (!mdla->apu || !mtk_apu_mdw_ready(mdla->apu)) {
		dev_warn_ratelimited(mdla->dev,
				     "mdlactl RUN_CMD_SYNC: apu-mdw-rpmsg not ready\n");
		ret = -ENODEV;
		cs.res.result = MDLA_CMD_TIMEOUT;
		goto out;
	}
	if (cs.req.buf.mva > U32_MAX ||
	    (u64)cs.req.buf.mva + cs.req.offset > U32_MAX) {
		ret = -EINVAL;
		cs.res.result = MDLA_CMD_TIMEOUT;
		goto out;
	}

	/*
	 * The MDLA code buffer is executed by the RV33 firmware. Forward it as
	 * a single APUSYS_DEVICE_MDLA subcommand: device_va points at the start
	 * of the code buffer (mva + offset) and size covers the rest of the
	 * buffer. The MDLA v2_0 command entries themselves are opaque to the
	 * kernel and generated by the compiler/runtime.
	 */
	size = cs.req.buf.size - cs.req.offset;
	ret = mtk_apu_mdw_run_single(mdla->apu, APUSYS_DEVICE_MDLA,
				     (u64)cs.req.buf.mva + cs.req.offset, size,
				     cs.req.priority, cs.req.boost_value,
				     &cmd_id, &busy_ns, &sc_ret);
	cs.req.id = cmd_id;
	cs.res.id = cmd_id;
	cs.res.result = ret ? MDLA_CMD_TIMEOUT : MDLA_CMD_SUCCESS;
	cs.res.busy_time = busy_ns;
	cs.res.queue_time = 0;
	cs.res.bandwidth = 0;
	mdla->last_cmd_id = cmd_id;
	mdla->last_busy_ns = busy_ns;
	if (!ret && sc_ret)
		ret = -EIO;

out:
	if (copy_to_user(uarg, &cs, sizeof(cs)))
		return -EFAULT;
	return ret;
}

static long mtk_mdla_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct mtk_mdla_dev *mdla = file->private_data;
	void __user *uarg = (void __user *)arg;

	if (!mdla)
		return -ENODEV;

	switch (cmd) {
	case IOCTL_CONFIG: {
		struct ioctl_config cfg;

		if (copy_from_user(&cfg, uarg, sizeof(cfg)))
			return -EFAULT;
		switch (cfg.op) {
		case MDLA_CFG_TIMEOUT_GET:
			cfg.arg[0] = mdla->timeout_ms;
			cfg.arg_count = 1;
			break;
		case MDLA_CFG_TIMEOUT_SET:
			if (cfg.arg_count == 1 && cfg.arg[0] &&
			    cfg.arg[0] <= 600000)
				mdla->timeout_ms = cfg.arg[0];
			break;
		case MDLA_CFG_FIFO_SZ_GET:
			cfg.arg[0] = 1;
			cfg.arg_count = 1;
			break;
		case MDLA_CFG_FIFO_SZ_SET:
			return -EINVAL;
		case MDLA_CFG_NONE:
		case MDLA_CFG_GSM_INFO:
			break;
		default:
			return -EINVAL;
		}
		return copy_to_user(uarg, &cfg, sizeof(cfg)) ? -EFAULT : 0;
	}
	case IOCTL_RUN_CMD_SYNC:
		return mtk_mdla_run_sync(mdla, uarg);
	case IOCTL_RUN_CMD_ASYNC:
	case IOCTL_WAIT_CMD:
		return -EOPNOTSUPP;
	case IOCTL_SET_POWER: {
		struct mdla_power p;

		if (copy_from_user(&p, uarg, sizeof(p)))
			return -EFAULT;
		mdla->force_pwr_on = 1;
		return mtk_mdla_send_ipi(mdla, MDLA_IPI_FORCE_PWR_ON, 0,
					 MDLA_IPI_WRITE, p.boost_value, NULL, 0);
	}
	case IOCTL_MALLOC:
	case IOCTL_FREE:
	case IOCTL_ION_KMAP:
	case IOCTL_ION_KUNMAP:
		/* Vendor returns success with "Not support memory control". */
		return -EOPNOTSUPP;
	case IOCTL_PERF_SET_EVENT:
	case IOCTL_PERF_GET_EVENT:
	case IOCTL_PERF_GET_CNT:
	case IOCTL_PERF_UNSET_EVENT:
	case IOCTL_PERF_GET_START:
	case IOCTL_PERF_GET_END:
	case IOCTL_PERF_GET_CYCLE:
	case IOCTL_PERF_RESET_CNT:
	case IOCTL_PERF_RESET_CYCLE:
	case IOCTL_PERF_SET_MODE:
	case IOCTL_EARA_LOCK_POWER:
	case IOCTL_POWER_HAL_LOCK_POWER:
	case IOCTL_EARA_UNLOCK_POWER:
	case IOCTL_POWER_HAL_UNLOCK_POWER:
		return -EOPNOTSUPP;
	case MDLA_IOC_TEST: {
		struct mdla_ioc_test t;

		if (copy_from_user(&t, uarg, sizeof(t)))
			return -EFAULT;
		if (t.mdla_id >= mdla->core_num)
			return -EINVAL;
		switch (t.cmd) {
		case MDLA_TEST_DRY_RUN:
			if (!t.count || !t.size || t.offset >= t.size ||
			    t.mva > U32_MAX ||
			    (u64)t.mva + t.offset > U32_MAX) {
				t.result = -EINVAL;
				break;
			}
			t.result = 0;
			break;
		case MDLA_TEST_IPI_INFO:
			mtk_mdla_query_info(mdla, MDLA_IPI_INFO,
					    MDLA_IPI_INFO_PWR, 0, &t);
			break;
		case MDLA_TEST_FORCE_POWER:
			mdla->force_pwr_on = 1;
			t.result = mtk_mdla_send_ipi(mdla, MDLA_IPI_FORCE_PWR_ON,
						     0, MDLA_IPI_WRITE, t.data,
						     NULL, 0);
			break;
		case MDLA_TEST_ADDR_INFO:
			t.result = mtk_mdla_send_addr_info(mdla);
			break;
		case MDLA_TEST_MDW_HANDSHAKE:
			t.result = mdla->apu ?
				mtk_apu_mdw_wait_handshake(mdla->apu, 1000) :
				-ENODEV;
			t.data = mdla->apu ? mdla->apu->mdw.rv_version : 0;
			break;
		case MDLA_TEST_MDW_PING:
			if (!mdla->apu || !mtk_apu_mdw_ready(mdla->apu)) {
				t.result = -ENODEV;
				break;
			}
			t.result = 0;
			t.data = mdla->apu->mdw.rv_version;
			break;
		default:
			return -EINVAL;
		}
		if (copy_to_user(uarg, &t, sizeof(t)))
			return -EFAULT;
		return t.result;
	}
	default:
		return -ENOTTY;
	}
}

static int mtk_mdla_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct mtk_mdla_dev *mdla = container_of(misc, struct mtk_mdla_dev, misc);

	file->private_data = mdla;
	return 0;
}

static const struct file_operations mtk_mdla_fops = {
	.owner = THIS_MODULE,
	.open = mtk_mdla_open,
	.unlocked_ioctl = mtk_mdla_ioctl,
	.llseek = noop_llseek,
};

static int mtk_mdla_dbg_info(struct seq_file *s, void *data)
{
	struct mtk_mdla_dev *mdla = s->private;

	seq_printf(s, "version: 0x%08x cores: %u boot_method: %s\n",
		   mdla->version, mdla->core_num, mdla->boot_method);
	seq_printf(s, "tx_rpmsg: %s rx_rpmsg: %s sends: %u errors: %u rx_msgs: %u microp: %u\n",
		   mdla->tx_rpdev ? "ready" : "absent",
		   mdla->rx_rpdev ? "ready" : "absent",
		   mdla->tx_sends, mdla->tx_errors, mdla->rx_msgs,
		   mdla->microp_msgs);
	seq_printf(s, "cfg0: kva=%p da=0x%llx cfg1: kva=%p da=0x%llx valid: %s\n",
		   mdla->cfg0, (u64)mdla->cfg0_da, mdla->cfg1,
		   (u64)mdla->cfg1_da, str_yes_no(mdla->cfg_valid));
	if (mdla->cfg_valid)
		seq_puts(s, "cfg staging: explicit boot-method buffers valid; BOOT/MAIN IPIs enabled\n");
	else
		seq_puts(s, "cfg staging: secure_info default; BOOT/MAIN IPIs skipped (RV33 loads MDLA code)\n");
	seq_printf(s, "backup_da=0x%llx/%zu dbg_da=0x%llx/%zu rv_dbg_da=0x%llx/%zu\n",
		   (u64)mdla->backup_da, mdla->backup_size,
		   (u64)mdla->dbg_da, mdla->dbg_size,
		   (u64)mdla->rv_dbg_da, mdla->rv_dbg_size);
	seq_printf(s, "timeout: %u ms last_cmd: %u busy: %llu ns\n",
		   mdla->timeout_ms, mdla->last_cmd_id, mdla->last_busy_ns);
	seq_printf(s, "mdw: ready=%s handshake=%s rv_version=%u dev_mask=0x%llx\n",
		   str_yes_no(mdla->apu && mdla->apu->mdw.ready),
		   str_yes_no(mdla->apu && mdla->apu->mdw.handshake_done),
		   mdla->apu ? mdla->apu->mdw.rv_version : 0,
		   mdla->apu ? mdla->apu->mdw.dev_mask : 0);
	seq_puts(s,
		 "command path: /dev/apusys APU_MDW_IOCTL_CMD forwarding, or /dev/mdlactl IOCTL_RUN_CMD_SYNC -> apu-mdw-rpmsg\n");
	return 0;
}

static int mtk_mdla_dbg_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_mdla_dbg_info, inode->i_private);
}

static const struct file_operations mtk_mdla_dbg_fops = {
	.owner = THIS_MODULE,
	.open = mtk_mdla_dbg_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int mdla_load_cfg_file(struct device *dev, const char *name, void *buf,
			      size_t size)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ret;
	if (fw->size != size) {
		dev_warn(dev, "%s size %zu != expected %zu, ignored\n",
			 name, fw->size, size);
		release_firmware(fw);
		return -EINVAL;
	}
	memcpy(buf, fw->data, size);
	release_firmware(fw);
	dev_info(dev, "loaded %s (%zu bytes)\n", name, size);
	return 0;
}

static void mtk_mdla_free_cfg(struct mtk_mdla_dev *mdla)
{
	if (mdla->cfg0)
		dma_free_coherent(mdla->dev, MDLA_CFG0_SIZE, mdla->cfg0,
				  mdla->cfg0_da);
	if (mdla->cfg1)
		dma_free_coherent(mdla->dev, MDLA_CFG1_SIZE, mdla->cfg1,
				  mdla->cfg1_da);
	mdla->cfg0 = NULL;
	mdla->cfg1 = NULL;
	mdla->cfg0_da = 0;
	mdla->cfg1_da = 0;
	mdla->cfg_valid = false;
}

static int mtk_mdla_load_cfg(struct mtk_mdla_dev *mdla)
{
	const char *method;
	bool pre_secure;
	int ret;

	mdla->cfg_valid = false;
	ret = of_property_read_string(mdla->dev->of_node, "boot-method",
				      &method);
	if (ret < 0) {
		/*
		 * Stock MT6878 has no boot-method property.  RV33 id0 loads the
		 * MDLA boot/main code from LK's secure_info; allocating zeroed
		 * cfg pages and sending MDLA_IPI_ADDR BOOT/MAIN would overwrite
		 * those addresses in firmware.  Do not allocate anything here.
		 */
		strscpy(mdla->boot_method, "secure-default",
			sizeof(mdla->boot_method));
		dev_info(mdla->dev,
			 "no boot-method property; using secure_info default (no cfg buffers/IPIs)\n");
		return 0;
	}

	strscpy(mdla->boot_method, method, sizeof(mdla->boot_method));
	pre_secure = !strcmp(method, "PreSecureBoot");
	if (!pre_secure && strcmp(method, "array") && strcmp(method, "bin") &&
	    strcmp(method, "elf")) {
		dev_warn(mdla->dev,
			 "unknown boot-method '%s'; cfg buffers disabled\n",
			 method);
		return 0;
	}

	/*
	 * Explicit DT opt-in only.  No vendor microcode blob is built into the
	 * kernel; owner-local cfg files are requested only when the DT names a
	 * boot-method, and loading failure disables BOOT/MAIN IPIs instead of
	 * sending zeroed cfg buffers.
	 */
	mdla->cfg0 = dma_alloc_coherent(mdla->dev, MDLA_CFG0_SIZE,
					&mdla->cfg0_da, GFP_KERNEL);
	mdla->cfg1 = dma_alloc_coherent(mdla->dev, MDLA_CFG1_SIZE,
					&mdla->cfg1_da, GFP_KERNEL);
	if (!mdla->cfg0 || !mdla->cfg1) {
		mtk_mdla_free_cfg(mdla);
		return -ENOMEM;
	}
	memset(mdla->cfg0, 0, MDLA_CFG0_SIZE);
	memset(mdla->cfg1, 0, MDLA_CFG1_SIZE);

	if (!pre_secure) {
		ret = mdla_load_cfg_file(mdla->dev,
					 "mediatek/mdla_v3_5_cfg0.bin",
					 mdla->cfg0, MDLA_CFG0_SIZE);
		if (!ret)
			ret = mdla_load_cfg_file(mdla->dev,
						 "mediatek/mdla_v3_5_cfg1.bin",
						 mdla->cfg1, MDLA_CFG1_SIZE);
		if (ret) {
			dev_warn(mdla->dev,
				 "boot-method=%s cfg files unavailable (%d); disabling BOOT/MAIN IPIs\n",
				 method, ret);
			mtk_mdla_free_cfg(mdla);
			return 0;
		}
	} else {
		dev_info(mdla->dev,
			 "explicit boot-method=PreSecureBoot; zeroed cfg buffers enabled\n");
	}

	if (mdla->cfg0_da && mdla->cfg1_da) {
		mdla->cfg_valid = true;
		return 0;
	}
	mtk_mdla_free_cfg(mdla);
	return 0;
}

static void mtk_mdla_init_debug_sizes(struct mtk_mdla_dev *mdla)
{
	mdla->backup_size = MDLA_BACKUP_SIZE(mdla->core_num);
	mdla->dbg_size = MDLA_DBG_SIZE(mdla->core_num);
	mdla->rv_dbg_size = MDLA_RV_DBG_SIZE;
}

static void mtk_mdla_free_debug_mem(struct mtk_mdla_dev *mdla)
{
	if (mdla->backup_mem) {
		dma_free_coherent(mdla->dev, mdla->backup_size,
				  mdla->backup_mem, mdla->backup_da);
		mdla->backup_mem = NULL;
		mdla->backup_da = 0;
	}
	if (mdla->dbg_mem) {
		dma_free_coherent(mdla->dev, mdla->dbg_size, mdla->dbg_mem,
				  mdla->dbg_da);
		mdla->dbg_mem = NULL;
		mdla->dbg_da = 0;
	}
	if (mdla->rv_dbg_mem) {
		dma_free_coherent(mdla->dev, mdla->rv_dbg_size,
				  mdla->rv_dbg_mem, mdla->rv_dbg_da);
		mdla->rv_dbg_mem = NULL;
		mdla->rv_dbg_da = 0;
	}
}

/*
 * Allocate the MDLA debug/backup buffers only after the APU is powered on.
 * With iommus enabled, dma_alloc_coherent() maps these buffers through the
 * APU IOMMU, whose hardware must be initialized in the APU power-on window
 * (mtk_apu_power_locked() -> mtk_iommu_runtime_resume()). The platform probe
 * runs while APU top is off, so the allocation happens when the firmware
 * creates the mdla-tx rpmsg channel after boot.
 */
static int mtk_mdla_alloc_debug_mem(struct mtk_mdla_dev *mdla)
{
	if (mdla->backup_mem && mdla->dbg_mem && mdla->rv_dbg_mem)
		return 0;
	if (!mdla->backup_size)
		mtk_mdla_init_debug_sizes(mdla);

	mdla->backup_mem = dma_alloc_coherent(mdla->dev, mdla->backup_size,
					      &mdla->backup_da, GFP_KERNEL);
	mdla->dbg_mem = dma_alloc_coherent(mdla->dev, mdla->dbg_size,
					   &mdla->dbg_da, GFP_KERNEL);
	mdla->rv_dbg_mem = dma_alloc_coherent(mdla->dev, mdla->rv_dbg_size,
					      &mdla->rv_dbg_da, GFP_KERNEL);
	if (!mdla->backup_mem || !mdla->dbg_mem || !mdla->rv_dbg_mem) {
		mtk_mdla_free_debug_mem(mdla);
		return -ENOMEM;
	}
	memset(mdla->backup_mem, 0, mdla->backup_size);
	memset(mdla->dbg_mem, 0, mdla->dbg_size);
	memset(mdla->rv_dbg_mem, 0, mdla->rv_dbg_size);
	return 0;
}

static int mtk_mdla_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_mdla_dev *mdla;
	struct device_node *np;
	struct platform_device *apupdev;
	int ret;

	mdla = devm_kzalloc(dev, sizeof(*mdla), GFP_KERNEL);
	if (!mdla)
		return -ENOMEM;
	mdla->dev = dev;
	mdla->timeout_ms = MDLA_DEFAULT_TIMEOUT;
	mutex_init(&mdla->ipi_lock);
	init_completion(&mdla->tx_ack);
	INIT_DELAYED_WORK(&mdla->addr_work, mtk_mdla_addr_work);

	if (of_property_read_u32(dev->of_node, "core-num", &mdla->core_num))
		mdla->core_num = 1;
	if (!mdla->core_num || mdla->core_num > 16)
		return dev_err_probe(dev, -EINVAL, "invalid core-num\n");
	if (of_property_read_u32(dev->of_node, "version", &mdla->version))
		mdla->version = 0x68780305;
	mtk_mdla_init_debug_sizes(mdla);

	np = of_parse_phandle(dev->of_node, "mediatek,apu", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,apu\n");
	apupdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!apupdev)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "APU platform device not ready\n");
	mdla->apu = platform_get_drvdata(apupdev);
	if (!mdla->apu) {
		put_device(&apupdev->dev);
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "APU RV33 driver not bound\n");
	}
	/* Keep the reference obtained by of_find_device_by_node() until remove. */
	mdla->apu_dev = &apupdev->dev;

	ret = dma_set_mask_and_coherent(dev, MDLA_DMA_MASK);
	if (ret) {
		put_device(mdla->apu_dev);
		return dev_err_probe(dev, ret, "failed to set 32-bit DMA mask\n");
	}

	ret = mtk_mdla_load_cfg(mdla);
	if (ret)
		goto err_put_dev;

	mdla->misc.minor = MISC_DYNAMIC_MINOR;
	mdla->misc.name = MDLA_DEVICE_NAME;
	mdla->misc.fops = &mtk_mdla_fops;
	mdla->misc.parent = dev;
	ret = misc_register(&mdla->misc);
	if (ret)
		goto err_free_cfg;

	mdla->dbg_root = debugfs_create_dir("mdla", NULL);
	if (!IS_ERR_OR_NULL(mdla->dbg_root)) {
		debugfs_create_file("info", 0444, mdla->dbg_root, mdla,
				    &mtk_mdla_dbg_fops);
		debugfs_create_u32("timeout_ms", 0644, mdla->dbg_root,
				   &mdla->timeout_ms);
	}

	g_mdla = mdla;
	platform_set_drvdata(pdev, mdla);
	dev_info(dev,
		 "MDLA probed: version 0x%08x cores %u boot_method %s (mt6878 MDLA v3.5 / RV platform)\n",
		 mdla->version, mdla->core_num, mdla->boot_method);
	return 0;

err_free_cfg:
	mtk_mdla_free_debug_mem(mdla);
	mtk_mdla_free_cfg(mdla);
err_put_dev:
	put_device(mdla->apu_dev);
	return ret;
}

static void mtk_mdla_remove(struct platform_device *pdev)
{
	struct mtk_mdla_dev *mdla = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&mdla->addr_work);
	debugfs_remove_recursive(mdla->dbg_root);
	misc_deregister(&mdla->misc);
	mtk_mdla_free_debug_mem(mdla);
	mtk_mdla_free_cfg(mdla);
	if (mdla->apu_dev)
		put_device(mdla->apu_dev);
	g_mdla = NULL;
}

static const struct of_device_id mtk_mdla_of_match[] = {
	{ .compatible = "mediatek,mt6878-mdla" },
	{ .compatible = "mediatek,mdla-rv" },
	/* Stock DTS compatible string literally contains a space. */
	{ .compatible = "mediatek, mdla-rv" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_mdla_of_match);

static struct platform_driver mtk_mdla_platform_driver = {
	.probe = mtk_mdla_probe,
	.remove = mtk_mdla_remove,
	.driver = {
		.name = "mt6878-mdla",
		.of_match_table = mtk_mdla_of_match,
	},
};

int mtk_mdla_get_info(u32 *version, u32 *core_num, bool *rpmsg_ready)
{
	if (!g_mdla)
		return -ENODEV;
	if (version)
		*version = g_mdla->version;
	if (core_num)
		*core_num = g_mdla->core_num;
	if (rpmsg_ready)
		*rpmsg_ready = !!g_mdla->tx_rpdev;
	return 0;
}

int mtk_mdla_init(void)
{
	int ret;

	ret = platform_driver_register(&mtk_mdla_platform_driver);
	if (ret)
		return ret;
	ret = register_rpmsg_driver(&mtk_mdla_tx_driver);
	if (ret) {
		platform_driver_unregister(&mtk_mdla_platform_driver);
		return ret;
	}
	ret = register_rpmsg_driver(&mtk_mdla_rx_driver);
	if (ret) {
		unregister_rpmsg_driver(&mtk_mdla_tx_driver);
		platform_driver_unregister(&mtk_mdla_platform_driver);
		return ret;
	}
	return 0;
}

void mtk_mdla_exit(void)
{
	unregister_rpmsg_driver(&mtk_mdla_rx_driver);
	unregister_rpmsg_driver(&mtk_mdla_tx_driver);
	platform_driver_unregister(&mtk_mdla_platform_driver);
}
