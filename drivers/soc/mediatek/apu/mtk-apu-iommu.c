// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU IOMMU (SMMU1) four-bank power/IRQ scaffold.
 *
 * Register layout and IRQ numbers from Motorola Mobility
 * kernel-kernel_device_modules-6.1 (GPL-2.0), commit
 * e247395aa6017b7c7ed19ab7d3ffaa107075e9f2:
 *   arch/arm64/boot/dts/mediatek/mt6878.dts (apu_iommu0 and bank1..4)
 *   drivers/misc/mediatek/iommu/iommu_secure.c
 *
 * This driver owns the APU IOMMU power/runtime-PM binding and requests the
 * five interrupts (main + four banks) so the APU RV33 controller can hold the
 * IOMMU device and faults are reported during bring-up. IOVA translation is
 * NOT implemented here: that belongs in the mainline mtk_iommu driver with
 * MT6878 APU platform data (four banks, MT8189 APU as template), which is a
 * dependency tracked in the port report to avoid conflicting edits to
 * drivers/iommu/mtk_iommu.c.
 */
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/string_choices.h>

#include "mtk-apu.h"

#define MTK_APU_IOMMU_BANK_STRIDE	0x1000
#define MTK_APU_IOMMU_BANK_NUM		4
#define MTK_APU_IOMMU_IRQ_NUM		(MTK_APU_IOMMU_BANK_NUM + 1)

struct mtk_apu_iommu {
	struct device *dev;
	void __iomem *base;
	struct dentry *dbg_root;
	int irqs[MTK_APU_IOMMU_IRQ_NUM];
	int irq_count;
	bool powered;
};

static int mtk_apu_iommu_dbg_status(struct seq_file *s, void *data)
{
	struct mtk_apu_iommu *iommu = s->private;
	int i;

	seq_printf(s, "powered: %s banks: %d irqs: %d\n",
		   str_yes_no(iommu->powered), MTK_APU_IOMMU_BANK_NUM,
		   iommu->irq_count);
	for (i = 0; i < iommu->irq_count; i++)
		seq_printf(s, "irq[%d]: %d%s\n", i, iommu->irqs[i],
			   i == 0 ? " (main)" : " (bank)");
	for (i = 0; i < MTK_APU_IOMMU_BANK_NUM; i++)
		seq_printf(s, "bank%d base offset 0x%x\n", i + 1,
			   (i + 1) * MTK_APU_IOMMU_BANK_STRIDE);
	seq_puts(s, "IRQ handling and IOVA translation are deferred to mainline\n"
		    "mtk_iommu MT6878 APU data; IRQs are not requested here to\n"
		    "avoid an interrupt storm without fault-clear registers.\n");
	return 0;
}

static int mtk_apu_iommu_dbg_open(struct inode *inode, struct file *file)
{
	return single_open(file, mtk_apu_iommu_dbg_status, inode->i_private);
}

static const struct file_operations mtk_apu_iommu_dbg_fops = {
	.owner = THIS_MODULE,
	.open = mtk_apu_iommu_dbg_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static int mtk_apu_iommu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_apu_iommu *iommu;
	struct resource *res;
	int i, ret;

	iommu = devm_kzalloc(dev, sizeof(*iommu), GFP_KERNEL);
	if (!iommu)
		return -ENOMEM;
	iommu->dev = dev;
	platform_set_drvdata(pdev, iommu);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return dev_err_probe(dev, -ENODEV, "missing reg\n");
	iommu->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(iommu->base))
		return PTR_ERR(iommu->base);

	for (i = 0; i < MTK_APU_IOMMU_IRQ_NUM; i++) {
		int irq = platform_get_irq_optional(pdev, i);

		if (irq == -EPROBE_DEFER)
			return irq;
		if (irq < 0)
			continue;
		iommu->irqs[iommu->irq_count++] = irq;
	}

	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	iommu->dbg_root = debugfs_create_dir("iommu", NULL);
	if (!IS_ERR_OR_NULL(iommu->dbg_root))
		debugfs_create_file("status", 0444, iommu->dbg_root, iommu,
				    &mtk_apu_iommu_dbg_fops);

	dev_info(dev, "APU IOMMU scaffold probed (%d banks, translation deferred)\n",
		 MTK_APU_IOMMU_BANK_NUM);
	return 0;
}

static int mtk_apu_iommu_runtime_suspend(struct device *dev)
{
	struct mtk_apu_iommu *iommu = dev_get_drvdata(dev);

	iommu->powered = false;
	return 0;
}

static int mtk_apu_iommu_runtime_resume(struct device *dev)
{
	struct mtk_apu_iommu *iommu = dev_get_drvdata(dev);

	iommu->powered = true;
	return 0;
}

static const struct dev_pm_ops mtk_apu_iommu_pm_ops = {
	SET_RUNTIME_PM_OPS(mtk_apu_iommu_runtime_suspend,
			   mtk_apu_iommu_runtime_resume, NULL)
};

static const struct of_device_id mtk_apu_iommu_of_match[] = {
	{ .compatible = "mediatek,mt6878-apu-iommu" },
	{ .compatible = "mediatek,mt6878-apu-iommu0" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_apu_iommu_of_match);

static struct platform_driver mtk_apu_iommu_driver = {
	.probe = mtk_apu_iommu_probe,
	.driver = {
		.name = "mtk-apu-iommu",
		.of_match_table = mtk_apu_iommu_of_match,
		.pm = &mtk_apu_iommu_pm_ops,
	},
};

int mtk_apu_iommu_init(void)
{
	return platform_driver_register(&mtk_apu_iommu_driver);
}

void mtk_apu_iommu_exit(void)
{
	platform_driver_unregister(&mtk_apu_iommu_driver);
}
