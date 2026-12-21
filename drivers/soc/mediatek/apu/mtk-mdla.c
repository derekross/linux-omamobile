// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 MDLA v3.5 controller / rpmsg interface.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0),
 * commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2:
 *   drivers/misc/mediatek/apusys/mdla/platform/mdla_plat_driver.c
 *   drivers/misc/mediatek/apusys/mdla/platform/mdla_plat_device.c
 *   drivers/misc/mediatek/apusys/mdla/platform/rv/mdla_rv.c
 *   drivers/misc/mediatek/apusys/mdla/utilities/mdla_ipi.{c,h}
 *   drivers/misc/mediatek/apusys/mdla/common/mdla_ioctl.h
 * Copyright (c) 2019-2021 MediaTek Inc.
 *
 * Stock MT6878 uses the "mdla-rv" platform data: CFG_MICRO_P_SUPPORT, the
 * MDLA core is driven by the APU RV33 firmware over the mdla-tx/mdla-rx
 * rpmsg endpoints. The vendor driver does not implement direct command
 * submission here (its command ops are installed by the vendor middle
 * layer); this port initialises the core, queries firmware parameters over
 * the documented mdla_ipi protocol and exposes /dev/mdlactl with the vendor
 * ioctl numbers. Actual MDLA command execution is not yet wired and returns
 * -EOPNOTSUPP with an explanation.
 */
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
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
#include <linux/string_choices.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <uapi/linux/mtk_apu.h>

#include "mtk-apu.h"

#define MDLA_DEVICE_NAME	"mdlactl"
#define MDLA_DMA_MASK		DMA_BIT_MASK(34)
#define MDLA_CFG0_SIZE		0x400
#define MDLA_CFG1_SIZE		0xFF00
#define MDLA_DEFAULT_TIMEOUT	6000
#define MDLA_IPI_TIMEOUT_MS	100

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
	struct miscdevice misc;
	struct dentry *dbg_root;
	u32 version;
	u32 core_num;
	u32 timeout_ms;
	u32 force_pwr_on;
	void *cfg0;
	dma_addr_t cfg0_da;
	void *cfg1;
	dma_addr_t cfg1_da;
	bool cfg_valid;
	struct mutex ipi_lock;
	struct rpmsg_device *tx_rpdev;
	struct rpmsg_device *rx_rpdev;
	struct completion tx_ack;
	struct mdla_ipi_msg tx_reply;
	bool tx_reply_valid;
	u32 tx_sends;
	u32 tx_errors;
	u32 rx_msgs;
};

static struct mtk_mdla_dev *g_mdla;

static int mtk_mdla_send_ipi_locked(struct mtk_mdla_dev *mdla, u32 type0,
				    u32 type1, u32 dir, u64 data,
				    struct mdla_ipi_msg *reply)
{
	struct mdla_ipi_msg msg = {
		.type0 = type0,
		.type1 = type1,
		.dir = dir,
		.data = data,
	};
	int ret;

	if (!mdla->tx_rpdev || !mdla->tx_rpdev->ept)
		return -ENODEV;

	mdla->tx_reply_valid = false;
	if (dir == MDLA_IPI_READ)
		reinit_completion(&mdla->tx_ack);

	ret = rpmsg_send(mdla->tx_rpdev->ept, &msg, sizeof(msg));
	if (ret) {
		mdla->tx_errors++;
		return ret;
	}
	mdla->tx_sends++;

	if (dir == MDLA_IPI_READ) {
		if (!wait_for_completion_timeout(&mdla->tx_ack,
						 msecs_to_jiffies(MDLA_IPI_TIMEOUT_MS)))
			return -ETIMEDOUT;
		if (reply)
			*reply = mdla->tx_reply;
	}
	return 0;
}

static int mtk_mdla_send_ipi(struct mtk_mdla_dev *mdla, u32 type0, u32 type1,
			     u32 dir, u64 data, struct mdla_ipi_msg *reply)
{
	int ret;

	if (!mdla)
		return -ENODEV;
	mutex_lock(&mdla->ipi_lock);
	ret = mtk_mdla_send_ipi_locked(mdla, type0, type1, dir, data, reply);
	mutex_unlock(&mdla->ipi_lock);
	return ret;
}

static int mtk_mdla_send_addr_info(struct mtk_mdla_dev *mdla)
{
	int ret = 0;

	if (!mdla || !mdla->cfg_valid)
		return 0;
	ret |= mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_BOOT,
				 MDLA_IPI_WRITE, (u64)mdla->cfg0_da, NULL);
	ret |= mtk_mdla_send_ipi(mdla, MDLA_IPI_ADDR, MDLA_IPI_ADDR_MAIN,
				 MDLA_IPI_WRITE, (u64)mdla->cfg1_da, NULL);
	return ret;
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
		dev_err(mdla->dev, "mdla MICROP_MSG type1=%u data=0x%llx\n",
			msg->type1, msg->data);
	} else {
		mdla->tx_reply = *msg;
		mdla->tx_reply_valid = true;
	}
	complete(&mdla->tx_ack);
	return 0;
}

static int mtk_mdla_rx_cb(struct rpmsg_device *rpdev, void *data, int len,
			  void *priv, u32 src)
{
	struct mtk_mdla_dev *mdla = g_mdla;
	struct mdla_ipi_msg *msg = data;
	struct mdla_ipi_msg ack = {};

	if (!mdla) {
		pr_info("mdla-rx: %d-byte message before platform device\n", len);
		return 0;
	}
	if (len < sizeof(*msg)) {
		dev_warn(mdla->dev, "mdla-rx short message %d\n", len);
		return -EINVAL;
	}
	mdla->rx_msgs++;
	dev_info(mdla->dev, "mdla-rx msg type0=%u type1=%u dir=%u data=0x%llx\n",
		 msg->type0, msg->type1, msg->dir, msg->data);
	if (msg->type0 == MDLA_IPI_MICROP_MSG && rpdev && rpdev->ept) {
		/* Mirror the vendor ack back on the rx endpoint. */
		ack.type0 = msg->type0;
		ack.type1 = msg->type1;
		ack.dir = msg->dir;
		ack.data = msg->data;
		rpmsg_send(rpdev->ept, &ack, sizeof(ack));
	}
	return 0;
}

static int mtk_mdla_tx_probe(struct rpmsg_device *rpdev)
{
	struct mtk_mdla_dev *mdla = g_mdla;

	dev_info(&rpdev->dev, "mdla-tx rpmsg channel: name=%s src=0x%x\n",
		 rpdev->id.name, rpdev->src);
	if (!mdla)
		return 0;
	mdla->tx_rpdev = rpdev;
	/* Match vendor mdla_plat_send_addr_info(): publish cfg buffers. */
	mtk_mdla_send_addr_info(mdla);
	return 0;
}

static void mtk_mdla_tx_remove(struct rpmsg_device *rpdev)
{
	struct mtk_mdla_dev *mdla = g_mdla;

	if (mdla && mdla->tx_rpdev == rpdev)
		mdla->tx_rpdev = NULL;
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
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, mtk_mdla_tx_id_table);

static const struct rpmsg_device_id mtk_mdla_rx_id_table[] = {
	{ .name = "mdla-rx-rpmsg" },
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
				&reply);
	t->result = ret;
	if (!ret)
		t->data = reply.data;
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
		struct mdla_ioctl_config cfg;

		if (copy_from_user(&cfg, uarg, sizeof(cfg)))
			return -EFAULT;
		switch (cfg.op) {
		case MDLA_CFG_TIMEOUT_GET:
			cfg.arg[0] = mdla->timeout_ms;
			cfg.arg_count = 1;
			break;
		case MDLA_CFG_TIMEOUT_SET:
			if (cfg.arg_count == 1)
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
	case IOCTL_RUN_CMD_SYNC: {
		struct mdla_ioctl_run_cmd_sync cs;

		if (copy_from_user(&cs, uarg, sizeof(cs)))
			return -EFAULT;
		if (cs.mdla_id >= mdla->core_num)
			return -EINVAL;
		if (!cs.req.count || cs.req.offset >= cs.req.buf.size)
			return -EINVAL;
		/*
		 * The MT6878 MDLA core runs under the APU RV33 firmware. The
		 * command encoding and submission channel are part of the
		 * vendor middleware/firmware ABI and are not implemented in
		 * this initial port. Refuse rather than hang the coprocessor.
		 */
		dev_warn_once(mdla->dev,
			      "IOCTL_RUN_CMD_SYNC not implemented without firmware command ABI\n");
		cs.res.result = MDLA_CMD_TIMEOUT;
		if (copy_to_user(uarg, &cs, sizeof(cs)))
			return -EFAULT;
		return -EOPNOTSUPP;
	}
	case IOCTL_RUN_CMD_ASYNC:
	case IOCTL_WAIT_CMD:
		return -EOPNOTSUPP;
	case IOCTL_SET_POWER: {
		struct mdla_ioctl_power p;

		if (copy_from_user(&p, uarg, sizeof(p)))
			return -EFAULT;
		mdla->force_pwr_on = 1;
		return mtk_mdla_send_ipi(mdla, MDLA_IPI_FORCE_PWR_ON, 0,
					 MDLA_IPI_WRITE, p.boost_value, NULL);
	}
	case MDLA_IOC_TEST: {
		struct mdla_ioc_test t;

		if (copy_from_user(&t, uarg, sizeof(t)))
			return -EFAULT;
		if (t.mdla_id >= mdla->core_num)
			return -EINVAL;
		switch (t.cmd) {
		case MDLA_TEST_DRY_RUN:
			if (!t.count || t.offset >= t.size) {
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
						     NULL);
			break;
		case MDLA_TEST_ADDR_INFO:
			t.result = mtk_mdla_send_addr_info(mdla);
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

	seq_printf(s, "version: 0x%08x cores: %u\n", mdla->version,
		   mdla->core_num);
	seq_printf(s, "tx_rpmsg: %s rx_rpmsg: %s sends: %u errors: %u rx_msgs: %u\n",
		   mdla->tx_rpdev ? "ready" : "absent",
		   mdla->rx_rpdev ? "ready" : "absent",
		   mdla->tx_sends, mdla->tx_errors, mdla->rx_msgs);
	seq_printf(s, "cfg0_da: 0x%llx cfg1_da: 0x%llx valid: %s timeout: %u ms\n",
		   (u64)mdla->cfg0_da, (u64)mdla->cfg1_da,
		   str_yes_no(mdla->cfg_valid), mdla->timeout_ms);
	seq_puts(s,
		 "command execution: not implemented (no open MDLA compiler/firmware command ABI)\n");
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

	if (of_property_read_u32(dev->of_node, "core-num", &mdla->core_num))
		mdla->core_num = 1;
	if (!mdla->core_num || mdla->core_num > 16)
		return dev_err_probe(dev, -EINVAL, "invalid core-num\n");
	if (of_property_read_u32(dev->of_node, "version", &mdla->version))
		mdla->version = 0x68780305;

	np = of_parse_phandle(dev->of_node, "mediatek,apu", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing mediatek,apu\n");
	apupdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!apupdev)
		return -EPROBE_DEFER;
	put_device(&apupdev->dev);

	ret = dma_set_mask_and_coherent(dev, MDLA_DMA_MASK);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 34-bit DMA mask\n");

	mdla->cfg0 = dma_alloc_coherent(dev, MDLA_CFG0_SIZE, &mdla->cfg0_da,
					GFP_KERNEL);
	mdla->cfg1 = dma_alloc_coherent(dev, MDLA_CFG1_SIZE, &mdla->cfg1_da,
					GFP_KERNEL);
	if (!mdla->cfg0 || !mdla->cfg1)
		return -ENOMEM;
	memset(mdla->cfg0, 0, MDLA_CFG0_SIZE);
	memset(mdla->cfg1, 0, MDLA_CFG1_SIZE);
	mdla->cfg_valid = true;

	mdla->misc.minor = MISC_DYNAMIC_MINOR;
	mdla->misc.name = MDLA_DEVICE_NAME;
	mdla->misc.fops = &mtk_mdla_fops;
	mdla->misc.parent = dev;
	ret = misc_register(&mdla->misc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register /dev/mdlactl\n");

	mdla->dbg_root = debugfs_create_dir("mdla", NULL);
	if (!IS_ERR_OR_NULL(mdla->dbg_root))
		debugfs_create_file("info", 0444, mdla->dbg_root, mdla,
				    &mtk_mdla_dbg_fops);

	g_mdla = mdla;
	platform_set_drvdata(pdev, mdla);
	dev_info(dev,
		 "MDLA probed: version 0x%08x cores %u (mt6878 MDLA v3.5 / RV platform)\n",
		 mdla->version, mdla->core_num);
	return 0;
}

static void mtk_mdla_remove(struct platform_device *pdev)
{
	struct mtk_mdla_dev *mdla = platform_get_drvdata(pdev);

	debugfs_remove_recursive(mdla->dbg_root);
	misc_deregister(&mdla->misc);
	dma_free_coherent(mdla->dev, MDLA_CFG0_SIZE, mdla->cfg0,
			  mdla->cfg0_da);
	dma_free_coherent(mdla->dev, MDLA_CFG1_SIZE, mdla->cfg1,
			  mdla->cfg1_da);
	g_mdla = NULL;
}

static const struct of_device_id mtk_mdla_of_match[] = {
	{ .compatible = "mediatek,mt6878-mdla" },
	{ .compatible = "mediatek,mdla-rv" },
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
