// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU top power/clock/reset controller.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0),
 * commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2:
 *   drivers/misc/mediatek/apusys/power/3.0/aputop_drv.c
 *   drivers/misc/mediatek/apusys/power/3.0/platform/mt6878_aputop.c
 *   drivers/misc/mediatek/apusys/power/3.0/platform/mt6878_ao.c
 *   drivers/misc/mediatek/apusys/power/3.0/inc/platform/mt6878_apupwr.h
 * Copyright (c) 2020 MediaTek Inc.
 *
 * The stock driver runs in the "MP" environment: LK2/ATF have already
 * configured PLL/ACC/PMIC, and the kernel only sequences the
 * MTK_SIP_APUSYS_CONTROL SMC calls and polls the APU RPC handshake. This port
 * keeps that handshake and deliberately does NOT power the APU at probe: the
 * block stays off until the APU RV33 controller or the validation interface
 * asks for it.
 */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/string_choices.h>

#include "mtk-apu.h"

#define APU_RPC_WAKE_TIMEOUT_US		10000
#define APU_RPC_SLEEP_TIMEOUT_US	500000

enum apu_top_reg {
	APU_TOP_SYS_VLP,
	APU_TOP_SYS_SPM,
	APU_TOP_APU_RCX,
	APU_TOP_APU_RCX_DLA,
	APU_TOP_APU_ARE,
	APU_TOP_APU_VCORE,
	APU_TOP_APU_MD32_MBOX,
	APU_TOP_APU_RPC,
	APU_TOP_APU_PCU,
	APU_TOP_APU_AO_CTL,
	/*
	 * apu_acc is mapped for DT/register-window parity but never accessed:
	 * on the MT6878 MP path PLL/ACC/ARE setup is owned by LK2/ATF and
	 * touching 0x190f3000 after only the PWR_RCX wake can raise an
	 * asynchronous SError (observed on T2). Do not read ACC from debugfs.
	 */
	APU_TOP_APU_ACC,
	APU_TOP_APU_PLL,
	APU_TOP_APU_RPCTOP_MDLA,
	APU_TOP_REG_MAX,
};

static const char * const apu_top_reg_names[APU_TOP_REG_MAX] = {
	"sys_vlp", "sys_spm", "apu_rcx", "apu_rcx_dla", "apu_are",
	"apu_vcore", "apu_md32_mbox", "apu_rpc", "apu_pcu", "apu_ao_ctl",
	"apu_acc", "apu_pll", "apu_rpctop_mdla",
};

struct mtk_apu_top {
	struct device *dev;
	struct mutex state_lock; /* protects powered/last_smc and power transitions */
	void __iomem *regs[APU_TOP_REG_MAX];
	phys_addr_t phys[APU_TOP_REG_MAX];
	struct regulator *vapu;
	struct regulator *vcore;
	struct regulator *vsram;
	u32 last_smc_op;
	int last_smc_ret;
	bool powered;
	struct dentry *dbg_root;
};

static void __iomem *mtk_apu_top_reg(struct mtk_apu_top *top,
				     enum apu_top_reg reg)
{
	return top->regs[reg];
}

static int mtk_apu_top_smc_pwr(struct mtk_apu_top *top, u32 op)
{
	int ret;

	ret = mtk_apu_smc(MTK_APUSYS_KERNEL_OP_APUSYS_PWR_RCX, op, NULL);
	top->last_smc_op = op;
	top->last_smc_ret = ret;
	if (ret < 0)
		dev_warn_ratelimited(top->dev,
				     "APU PWR_RCX op %u returned %d\n", op, ret);
	return ret;
}

static int mtk_apu_top_wake_rpc(struct mtk_apu_top *top)
{
	void __iomem *rpc = mtk_apu_top_reg(top, APU_TOP_APU_RPC);
	void __iomem *mbox;
	u32 val;
	int ret;

	ret = mtk_apu_top_smc_pwr(top, SMC_RCX_PWR_AFC_EN);
	if (ret < 0)
		return ret;

	ret = mtk_apu_top_smc_pwr(top, SMC_RCX_PWR_WAKEUP_RPC);
	if (ret < 0)
		return ret;

	ret = readl_relaxed_poll_timeout_atomic(rpc + APU_RPC_INTF_PWR_RDY,
					       val, val & BIT(0), 50,
					       APU_RPC_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(top->dev,
			"RPC PWR_RDY timeout (PWR_RDY=0x%08x STATUS_1=0x%08x ACK=0x%08x)\n",
			readl(rpc + APU_RPC_INTF_PWR_RDY),
			readl(rpc + APU_RPC_STATUS_1),
			readl(rpc + APU_RPC_PWR_ACK));
		return ret;
	}

	ret = readl_relaxed_poll_timeout_atomic(rpc + APU_RPC_STATUS_1, val,
					       val & BIT(13), 50,
					       APU_RPC_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(top->dev, "RPC FSM timeout (STATUS_1=0x%08x)\n",
			readl(rpc + APU_RPC_STATUS_1));
		return ret;
	}

	ret = readl_relaxed_poll_timeout_atomic(rpc + APU_RPC_PWR_ACK, val,
					       val & 0x3, 50,
					       APU_RPC_WAKE_TIMEOUT_US);
	if (ret) {
		dev_err(top->dev, "RPC power chain ack timeout (ACK=0x%08x)\n",
			readl(rpc + APU_RPC_PWR_ACK));
		return ret;
	}

	/* Clear the vcore/rcx clock gates, as the stock driver does. */
	ret = mtk_apu_top_smc_pwr(top, SMC_RCX_PWR_CG_EN);
	if (ret < 0)
		return ret;

	/*
	 * Vendor mt6878_apu_top_on() initialises the remote data sync
	 * registers after waking the APU (mt6878_pwr_func.c:552-574).
	 */
	mbox = mtk_apu_top_reg(top, APU_TOP_APU_MD32_MBOX);
	writel(0xffffffff, mbox + APU_MBOX_D_ACX_LIMIT_OPP);
	writel(0, mbox + APU_MBOX_DRV_CFG_SYNC);

	if (!top->powered)
		dev_info(top->dev, "APU top powered on\n");
	top->powered = true;

	return 0;
}

static int mtk_apu_top_sleep_rpc(struct mtk_apu_top *top)
{
	void __iomem *rpc = mtk_apu_top_reg(top, APU_TOP_APU_RPC);
	u32 val;
	int ret;

	/*
	 * The stock MP path expects the APU firmware to drop PWR_RDY when it
	 * idles; it only waits for that and checks the RPC status bit.
	 */
	ret = readl_relaxed_poll_timeout_atomic(rpc + APU_RPC_INTF_PWR_RDY,
					       val, !(val & BIT(0)), 50,
					       APU_RPC_SLEEP_TIMEOUT_US);
	if (ret) {
		dev_warn(top->dev,
			 "RPC PWR_RDY did not clear (PWR_RDY=0x%08x)\n",
			 readl(rpc + APU_RPC_INTF_PWR_RDY));
		return ret;
	}

	ret = readl_relaxed_poll_timeout_atomic(rpc + APU_RPC_STATUS, val,
					       val & BIT(0), 50,
					       APU_RPC_WAKE_TIMEOUT_US);
	if (ret) {
		dev_warn(top->dev, "RPC sleep status timeout (STATUS=0x%08x)\n",
			 readl(rpc + APU_RPC_STATUS));
		return ret;
	}

	if (top->powered)
		dev_info(top->dev, "APU top powered off\n");
	top->powered = false;

	return 0;
}

static int mtk_apu_top_runtime_resume(struct device *dev)
{
	struct mtk_apu_top *top = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&top->state_lock);
	ret = mtk_apu_top_wake_rpc(top);
	mutex_unlock(&top->state_lock);

	return ret;
}

static int mtk_apu_top_runtime_suspend(struct device *dev)
{
	struct mtk_apu_top *top = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&top->state_lock);
	ret = mtk_apu_top_sleep_rpc(top);
	mutex_unlock(&top->state_lock);

	return ret;
}

static const struct dev_pm_ops mtk_apu_top_pm_ops = {
	SET_RUNTIME_PM_OPS(mtk_apu_top_runtime_suspend,
			   mtk_apu_top_runtime_resume, NULL)
};

static int mtk_apu_top_dbg_status(struct seq_file *s, void *data)
{
	struct mtk_apu_top *top = s->private;
	int i;

	mutex_lock(&top->state_lock);
	seq_printf(s, "powered: %s\n", str_yes_no(top->powered));
	seq_printf(s, "last_smc_op: %u last_smc_ret: %d\n",
		   top->last_smc_op, top->last_smc_ret);
	seq_printf(s, "vapu: %s vcore: %s vsram: %s\n",
		   top->vapu ? "claimed" : "absent",
		   top->vcore ? "claimed" : "absent",
		   top->vsram ? "claimed" : "absent");
	for (i = 0; i < APU_TOP_REG_MAX; i++)
		seq_printf(s, "reg[%02d] %-16s phys 0x%pa\n", i,
			   apu_top_reg_names[i], &top->phys[i]);

	if (!top->powered) {
		seq_puts(s, "registers not read: APU top is powered off\n");
		seq_puts(s, "APU_ACC rate: unavailable (APU top is powered off)\n");
		mutex_unlock(&top->state_lock);
		return 0;
	}

	seq_printf(s, "apu_rpc PWR_RDY: 0x%08x STATUS: 0x%08x STATUS_1: 0x%08x ACK: 0x%08x\n",
		   readl(top->regs[APU_TOP_APU_RPC] + APU_RPC_INTF_PWR_RDY),
		   readl(top->regs[APU_TOP_APU_RPC] + APU_RPC_STATUS),
		   readl(top->regs[APU_TOP_APU_RPC] + APU_RPC_STATUS_1),
		   readl(top->regs[APU_TOP_APU_RPC] + APU_RPC_PWR_ACK));
	/*
	 * Never touch the APU_ACC window here: the stock MT6878 MP path leaves
	 * PLL/ACC/ARE setup to LK2/ATF and never reads the frequency meter;
	 * accessing 0x190f3000 after only the PWR_RCX wake raises an
	 * asynchronous SError on this platform.
	 */
	seq_puts(s, "APU_ACC rate: unavailable (omitted; ACC/PLL init is LK2/ATF-owned on MT6878 MP)\n");
	mutex_unlock(&top->state_lock);
	return 0;
}

static int mtk_apu_top_dbg_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_apu_top_dbg_status, inode->i_private);
}

static ssize_t mtk_apu_top_dbg_write(struct file *file,
				     const char __user *ubuf, size_t len,
				     loff_t *ppos)
{
	struct seq_file *s = file->private_data;
	struct mtk_apu_top *top = s->private;
	char buf[16];
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = '\0';

	if (sysfs_streq(buf, "on") || sysfs_streq(buf, "1")) {
		ret = pm_runtime_get_sync(top->dev);
		if (ret < 0)
			pm_runtime_put_noidle(top->dev);
	} else if (sysfs_streq(buf, "off") || sysfs_streq(buf, "0")) {
		ret = pm_runtime_put_sync(top->dev);
	} else {
		return -EINVAL;
	}

	return ret < 0 ? ret : len;
}

static const struct file_operations mtk_apu_top_dbg_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_top_dbg_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = mtk_apu_top_dbg_write,
};

static struct regulator *mtk_apu_top_get_supply(struct device *dev,
						const char *name)
{
	struct regulator *r = devm_regulator_get_optional(dev, name);

	if (IS_ERR(r) && PTR_ERR(r) == -ENODEV)
		return NULL;
	return r;
}

static int mtk_apu_top_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_apu_top *top;
	int i, ret;

	top = devm_kzalloc(dev, sizeof(*top), GFP_KERNEL);
	if (!top)
		return -ENOMEM;
	top->dev = dev;
	mutex_init(&top->state_lock);
	platform_set_drvdata(pdev, top);

	for (i = 0; i < APU_TOP_REG_MAX; i++) {
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   apu_top_reg_names[i]);
		if (!res)
			return dev_err_probe(dev, -ENODEV,
					     "missing resource %s\n",
					     apu_top_reg_names[i]);
		top->phys[i] = res->start;
		/*
		 * The mbox and ao_ctl windows overlap apusys_rv's exclusive
		 * mappings; vendor uses plain ioremap() rather than
		 * devm_ioremap_resource() so both drivers can probe.
		 */
		top->regs[i] = devm_ioremap(dev, res->start, resource_size(res));
		if (!top->regs[i])
			return dev_err_probe(dev, -ENOMEM,
					     "ioremap failed for %s\n",
					     apu_top_reg_names[i]);
	}

	/*
	 * Optional supplies, matching BUCK_VAPU/VSRAM/VCORE in the GPL
	 * source. ATF controls them in the MP path; claiming them here keeps
	 * the regulator core from shutting down rails another driver did not
	 * claim, without changing their state.
	 */
	top->vapu = mtk_apu_top_get_supply(dev, "vapu");
	if (IS_ERR(top->vapu))
		return dev_err_probe(dev, PTR_ERR(top->vapu),
				     "failed to get vapu supply\n");
	top->vcore = mtk_apu_top_get_supply(dev, "vcore");
	if (IS_ERR(top->vcore))
		return dev_err_probe(dev, PTR_ERR(top->vcore),
				     "failed to get vcore supply\n");
	top->vsram = mtk_apu_top_get_supply(dev, "vsram");
	if (IS_ERR(top->vsram))
		return dev_err_probe(dev, PTR_ERR(top->vsram),
				     "failed to get vsram supply\n");

	/*
	 * Never read or write the APU registers in probe: the block is off
	 * until the runtime resume callback runs. Start suspended so the first
	 * pm_runtime_get_sync() performs the handshake.
	 */
	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	top->dbg_root = debugfs_create_dir("aputop", NULL);
	if (!IS_ERR_OR_NULL(top->dbg_root))
		debugfs_create_file("status", 0600, top->dbg_root, top,
				    &mtk_apu_top_dbg_fops);

	dev_info(dev, "APU top mapped (%u windows), left powered off\n",
		 APU_TOP_REG_MAX);
	return 0;
}

static void mtk_apu_top_remove(struct platform_device *pdev)
{
	struct mtk_apu_top *top = platform_get_drvdata(pdev);

	debugfs_remove_recursive(top->dbg_root);
}

static const struct of_device_id mtk_apu_top_of_match[] = {
	{ .compatible = "mediatek,mt6878-apu-top" },
	/* Stock vendor compatible, accepted for existing DT snippets. */
	{ .compatible = "mt6878,apu_top_3" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_apu_top_of_match);

static struct platform_driver mtk_apu_top_driver = {
	.probe = mtk_apu_top_probe,
	.remove = mtk_apu_top_remove,
	.driver = {
		.name = "mtk-apu-top",
		.of_match_table = mtk_apu_top_of_match,
		.pm = &mtk_apu_top_pm_ops,
	},
};

int mtk_apu_top_init(void)
{
	return platform_driver_register(&mtk_apu_top_driver);
}

void mtk_apu_top_exit(void)
{
	platform_driver_unregister(&mtk_apu_top_driver);
}
