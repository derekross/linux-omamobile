// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU RV33 mailbox / IPI transport.
 *
 * Ported from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0),
 * commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2:
 *   drivers/misc/mediatek/apusys/apusys_rv/apu_mbox.c
 *   drivers/misc/mediatek/apusys/apusys_rv/apu_ipi.c
 *   drivers/misc/mediatek/apusys/apusys_rv/apu_ipi_config.h
 * Copyright (c) 2020 MediaTek Inc.
 */
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sched/clock.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/time64.h>
#include <linux/rpmsg/mtk_apu_rpmsg.h>

#include "mtk-apu.h"

#define _INBOX(a)		((a)->apu_mbox + APU_MBOX_INBOX)
#define _OUTBOX(a)		((a)->apu_mbox + APU_MBOX_OUTBOX)
#define _INBOX_IRQ(a)		((a)->apu_mbox + APU_MBOX_INBOX_IRQ)
#define _OUTBOX_IRQ(a)		((a)->apu_mbox + APU_MBOX_OUTBOX_IRQ)
#define _INBOX_IRQ_MASK(a)	((a)->apu_mbox + APU_MBOX_INBOX_IRQ_MASK)
#define WAIT_INBOX_TMO_MS	3000
#define APU_MBOX_HDR_IRQ_MASK	(BIT(APU_MBOX_HDR_SLOTS) - 1)
/* Page-round the IPI share buffer like vendor apu_ipi.c (4096 B). */
#define APU_IPI_SHARE_BUF_SIZE	PAGE_ALIGN(APU_SHARE_BUFFER_SIZE * 2)
static_assert(APU_SHARE_BUFFER_SIZE * 2 <= PAGE_SIZE);

struct apu_ipi_attr {
	const char *name;
	bool host_initiates;
	bool with_ack;
};

/* From apu_ipi_config.h, IPI IDs 0..22. */
static const struct apu_ipi_attr apu_ipi_attrs[APU_IPI_MAX] = {
	[APU_IPI_INIT] = { "init", false, false },
	[APU_IPI_NS_SERVICE] = { "name-service", false, false },
	[APU_IPI_DEEP_IDLE] = { "deep_idle", false, true },
	[APU_IPI_CTRL_RPMSG] = { "apu-ctrl-rpmsg", false, true },
	[APU_IPI_MIDDLEWARE] = { "apu-mdw", true, true },
	[APU_IPI_REVISER_RPMSG] = { "apu-reviser", true, true },
	[APU_IPI_PWR_TX] = { "apu-pwr-tx", true, true },
	[APU_IPI_PWR_RX] = { "apu-pwr-rx", false, true },
	[APU_IPI_MDLA_TX] = { "apu-mdla-tx", true, true },
	[APU_IPI_MDLA_RX] = { "apu-mdla-rx", false, true },
	[APU_IPI_TIMESYNC] = { "timesync", false, true },
	[APU_IPI_EDMA_TX] = { "apu-edma-rpmsg", true, true },
	[APU_IPI_MNOC_TX] = { "apu-mnoc-rpmsg", true, true },
	[APU_IPI_MVPU_TX] = { "apu-mvpu-tx", true, true },
	[APU_IPI_MVPU_RX] = { "apu-mvpu-rx", false, true },
	[APU_IPI_LOG_LEVEL] = { "apu-log-level", true, true },
	[APU_IPI_APS_TX] = { "apu-aps-tx", true, true },
	[APU_IPI_APS_RX] = { "apu-aps-rx", false, true },
	[APU_IPI_SAPU_LOCK] = { "apu-lock-rv-rpmsg", true, true },
	[APU_IPI_SCP_MIDDLEWARE] = { "apu-scp-mdw-rpmsg", true, true },
	[APU_IPI_SCP_NP_RECOVER] = { "apu-scp-np-recover-rpmsg", true, true },
	[APU_IPI_UT] = { "apu-ipi-ut", true, true },
	[APU_IPI_APUMMU_RPMSG] = { "apu-apummu-rpmsg", true, true },
};

const char *mtk_apu_ipi_name(u32 id)
{
	if (id >= APU_IPI_MAX)
		return "invalid";
	return apu_ipi_attrs[id].name;
}

static u32 apu_calc_csum(const void *data, u32 len)
{
	const u8 *p = data;
	u32 csum = 0, i;

	for (i = 0; i + 4 <= len; i += 4) {
		u32 v;

		memcpy(&v, p + i, sizeof(v));
		csum += v;
	}
	for (; i < len; i++)
		csum += (u32)p[i] << ((i & 3) * 8);

	return csum;
}

static void mtk_apu_mbox_write_hdr(struct mtk_apu_dev *apu,
				   const struct apu_mbox_hdr *hdr)
{
	const u32 *v = (const u32 *)hdr;
	unsigned int i;

	/* Publish the shared-buffer payload before the mailbox header/IRQ. */
	wmb();
	for (i = 0; i < APU_MBOX_HDR_SLOTS; i++)
		writel(v[i], _INBOX(apu) + i * APU_MBOX_SLOT_SIZE);
}

static void mtk_apu_mbox_read_hdr(struct mtk_apu_dev *apu,
				  struct apu_mbox_hdr *hdr)
{
	u32 *v = (u32 *)hdr;
	unsigned int i;

	for (i = 0; i < APU_MBOX_HDR_SLOTS; i++)
		v[i] = readl(_OUTBOX(apu) + i * APU_MBOX_SLOT_SIZE);
}

static void mtk_apu_mbox_inbox_init(struct mtk_apu_dev *apu)
{
	writel(~(u32)BIT(APU_MBOX_HDR_SLOTS - 1), _INBOX_IRQ_MASK(apu));
}

void mtk_apu_mbox_hw_init(struct mtk_apu_dev *apu)
{
	mtk_apu_mbox_inbox_init(apu);
	/* Clear any stale outbox interrupt. */
	writel(readl(_OUTBOX_IRQ(apu)), _OUTBOX_IRQ(apu));
}

void mtk_apu_mbox_hw_exit(struct mtk_apu_dev *apu)
{
	if (apu->powered)
		writel(0xff, _INBOX_IRQ_MASK(apu));
}

static int mtk_apu_mbox_wait_inbox(struct mtk_apu_dev *apu)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(WAIT_INBOX_TMO_MS);
	u32 irq, mask;

	do {
		irq = readl(_INBOX_IRQ(apu));
		mask = readl(_INBOX_IRQ_MASK(apu));
		if (!(irq & ~mask))
			return 0;
		if (time_after(jiffies, timeout))
			break;
		cpu_relax();
	} while (true);

	dev_err(apu->dev, "APU inbox timeout (irq=0x%x mask=0x%x)\n",
		irq, mask);
	return -EBUSY;
}

static void mtk_apu_ack_outbox(struct mtk_apu_dev *apu, u32 status)
{
	writel(status, _OUTBOX_IRQ(apu));
}

static int mtk_apu_ipi_top_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_apu_dev *apu = priv;

	strscpy(apu->fw_ver, data, APU_FW_VER_LEN);
	apu->run_signaled = true;
	wake_up_interruptible(&apu->run_wq);

	return 1;
}

static irqreturn_t mtk_apu_mbox_int_handler(int irq, void *priv)
{
	struct mtk_apu_dev *apu = priv;
	struct apu_mbox_hdr hdr;
	u32 len, calc_csum, status;

	if (!apu->powered)
		return IRQ_NONE;

	/* Capture the outbox status once and W1C exactly that value. */
	status = readl(_OUTBOX_IRQ(apu));
	if (status != APU_MBOX_HDR_IRQ_MASK)
		dev_warn_ratelimited(apu->dev,
				     "unexpected outbox IRQ status 0x%x\n",
				     status);
	/* Only the mailbox header bits matter for this handler. */
	if (!(status & APU_MBOX_HDR_IRQ_MASK)) {
		if (status)
			mtk_apu_ack_outbox(apu, status);
		return IRQ_NONE;
	}

	mtk_apu_mbox_read_hdr(apu, &hdr);
	if (hdr.serial_no != apu->rx_serial_no) {
		dev_info_ratelimited(apu->dev,
				     "IPI serial_no mismatch curr=%u recv=%u\n",
				     apu->rx_serial_no, hdr.serial_no);
		/* Resynchronise on the firmware value like vendor IPI. */
		apu->rx_serial_no = hdr.serial_no;
	}
	apu->rx_serial_no++;

	if (hdr.id >= APU_IPI_MAX || hdr.len > APU_SHARE_BUFFER_SIZE) {
		dev_warn(apu->dev, "drop bad IPI hdr id=%u len=%u\n",
			 hdr.id, hdr.len);
		mtk_apu_ack_outbox(apu, status);
		return IRQ_HANDLED;
	}

	/* Copy payload before acknowledging the mailbox. */
	len = hdr.len;
	if (len)
		memcpy(apu->rx_buf, apu->recv_buf, len);
	mtk_apu_ack_outbox(apu, status);

	calc_csum = apu_calc_csum(apu->rx_buf, len);
	if (calc_csum != hdr.csum) {
		dev_warn(apu->dev,
			 "IPI id=%u csum mismatch recv=0x%x calc=0x%x\n",
			 hdr.id, hdr.csum, calc_csum);
		return IRQ_HANDLED;
	}

	apu->ipi_id = hdr.id;
	apu->ipi_id_ack[hdr.id] = false;
	mutex_lock(&apu->ipi_desc[hdr.id].lock);

	if (apu->ipi_desc[hdr.id].top_handler) {
		apu->ipi_desc[hdr.id].top_handler(apu->rx_buf, len,
						  apu->ipi_desc[hdr.id].priv);
		mutex_unlock(&apu->ipi_desc[hdr.id].lock);
		apu->ipi_id_ack[hdr.id] = true;
		wake_up(&apu->ack_wq);
		return IRQ_HANDLED;
	}

	if (apu->ipi_desc[hdr.id].handler)
		apu->ipi_desc[hdr.id].handler(apu->rx_buf, len,
					      apu->ipi_desc[hdr.id].priv);
	else
		dev_info_ratelimited(apu->dev,
				     "IPI id=%u (%s) has no handler\n",
				     hdr.id, mtk_apu_ipi_name(hdr.id));
	apu->ipi_id_ack[hdr.id] = true;
	wake_up(&apu->ack_wq);
	mutex_unlock(&apu->ipi_desc[hdr.id].lock);

	return IRQ_HANDLED;
}

int mtk_apu_ipi_register(struct mtk_apu_dev *apu, u32 id,
			 apu_ipi_handler_t handler, void *priv)
{
	if (!apu || id >= APU_IPI_MAX || !handler)
		return -EINVAL;

	mutex_lock(&apu->ipi_desc[id].lock);
	apu->ipi_desc[id].handler = handler;
	apu->ipi_desc[id].priv = priv;
	mutex_unlock(&apu->ipi_desc[id].lock);

	return 0;
}

void mtk_apu_ipi_unregister(struct mtk_apu_dev *apu, u32 id)
{
	if (!apu || id >= APU_IPI_MAX)
		return;

	mutex_lock(&apu->ipi_desc[id].lock);
	apu->ipi_desc[id].handler = NULL;
	apu->ipi_desc[id].priv = NULL;
	mutex_unlock(&apu->ipi_desc[id].lock);
}

int mtk_apu_ipi_send(struct mtk_apu_dev *apu, u32 id, const void *data,
		     u32 len, u32 wait_ms)
{
	struct apu_mbox_hdr hdr;
	unsigned long timeout;
	u32 csum;
	int ret;

	if (!apu->powered || !apu->ipi_buf)
		return -ESHUTDOWN;
	if (id <= APU_IPI_INIT || id >= APU_IPI_MAX ||
	    id == APU_IPI_NS_SERVICE || len > APU_SHARE_BUFFER_SIZE || !data)
		return -EINVAL;

	mutex_lock(&apu->send_lock);
	mtk_apu_mbox_inbox_init(apu);
	ret = mtk_apu_mbox_wait_inbox(apu);
	if (ret)
		goto out_unlock;

	memcpy(apu->send_buf, data, len);
	csum = apu_calc_csum(data, len);

	hdr.id = id;
	hdr.len = len;
	hdr.csum = csum;
	hdr.serial_no = apu->tx_serial_no++;

	mtk_apu_mbox_write_hdr(apu, &hdr);
	apu->ipi_id = id;
	apu->ipi_id_ack[id] = false;

	if (wait_ms) {
		timeout = jiffies + msecs_to_jiffies(wait_ms);
		if (!wait_event_timeout(apu->ack_wq, apu->ipi_id_ack[id],
					timeout)) {
			dev_warn(apu->dev,
				 "IPI %u (%s) ack timeout after %u ms\n",
				 id, mtk_apu_ipi_name(id), wait_ms);
			ret = -ETIMEDOUT;
			goto out_unlock;
		}
		apu->ipi_id_ack[id] = false;
	}

	dev_dbg(apu->dev, "IPI sent id=%u (%s) len=%u csum=0x%x\n",
		id, mtk_apu_ipi_name(id), len, csum);
	ret = 0;

out_unlock:
	mutex_unlock(&apu->send_lock);
	return ret;
}

static int mtk_apu_ipi_register_cb(struct platform_device *pdev, u32 id,
				   mtk_apu_ipi_handler_t handler, void *priv)
{
	return mtk_apu_ipi_register(platform_get_drvdata(pdev), id, handler,
				    priv);
}

static void mtk_apu_ipi_unregister_cb(struct platform_device *pdev, u32 id)
{
	mtk_apu_ipi_unregister(platform_get_drvdata(pdev), id);
}

static int mtk_apu_ipi_send_cb(struct platform_device *pdev, u32 id,
			       const void *buf, unsigned int len,
			       unsigned int wait)
{
	return mtk_apu_ipi_send(platform_get_drvdata(pdev), id, buf, len, wait);
}

static int mtk_apu_ipi_power_cb(struct platform_device *pdev, u32 id,
				u32 on, u32 off)
{
	/*
	 * mt6878_platdata does not set F_FAST_ON_OFF and has no hw
	 * power_on_off op, so vendor apu_power_on_off() returns -EOPNOTSUPP.
	 * mdw_rv_dev_power_onoff() relies on that value to disable the fast
	 * power hints; returning 0 would make it believe they succeeded.
	 */
	return -EOPNOTSUPP;
}

static struct mtk_apu_rpmsg_info mtk_apu_rpmsg_info = {
	.register_ipi = mtk_apu_ipi_register_cb,
	.unregister_ipi = mtk_apu_ipi_unregister_cb,
	.send_ipi = mtk_apu_ipi_send_cb,
	.power_on_off = mtk_apu_ipi_power_cb,
	.ns_ipi_id = APU_IPI_NS_SERVICE,
};

int mtk_apu_ipi_alloc_buf(struct mtk_apu_dev *apu)
{
	struct device *dev = apu->dev;

	if (apu->ipi_buf)
		return 0;

	apu->ipi_buf = dma_alloc_coherent(dev, APU_IPI_SHARE_BUF_SIZE,
					  &apu->ipi_buf_da, GFP_KERNEL);
	if (!apu->ipi_buf)
		return -ENOMEM;

	memset(apu->ipi_buf, 0, APU_IPI_SHARE_BUF_SIZE);
	/* out_buf (APU -> AP) is the first half; in_buf (AP -> APU) second. */
	apu->recv_buf = apu->ipi_buf;
	apu->send_buf = apu->ipi_buf + APU_SHARE_BUFFER_SIZE;

	return 0;
}

int mtk_apu_ipi_init(struct mtk_apu_dev *apu)
{
	struct device *dev = apu->dev;
	int i, ret;

	for (i = 0; i < APU_IPI_MAX; i++) {
		mutex_init(&apu->ipi_desc[i].lock);
		apu->ipi_id_ack[i] = false;
	}
	apu->tx_serial_no = 0;
	apu->rx_serial_no = 0;
	init_waitqueue_head(&apu->ack_wq);
	init_waitqueue_head(&apu->run_wq);
	mutex_init(&apu->send_lock);

	apu->ipi_desc[APU_IPI_INIT].top_handler = mtk_apu_ipi_top_handler;
	apu->ipi_desc[APU_IPI_INIT].priv = apu;

	if (apu->mbox0_irq > 0) {
		ret = devm_request_threaded_irq(dev, apu->mbox0_irq, NULL,
						mtk_apu_mbox_int_handler,
						IRQF_ONESHOT,
						"apu_ipi", apu);
		if (ret) {
			dev_err(dev, "failed to request mbox0 IRQ %d: %d\n",
				apu->mbox0_irq, ret);
			return ret;
		}
	}

	apu->rpmsg = mtk_apu_rpmsg_start(apu->pdev, &mtk_apu_rpmsg_info);
	if (!apu->rpmsg)
		dev_warn(dev, "tinysys rpmsg start deferred (no NS endpoint)\n");
	else
		apu->rpmsg_ready = true;

	return 0;
}

void mtk_apu_ipi_remove(struct mtk_apu_dev *apu)
{
	struct device *dev = apu->dev;

	if (apu->rpmsg) {
		mtk_apu_rpmsg_stop(apu->rpmsg);
		apu->rpmsg = NULL;
		apu->rpmsg_ready = false;
	}
	if (apu->ipi_buf) {
		dma_free_coherent(dev, APU_IPI_SHARE_BUF_SIZE,
				  apu->ipi_buf, apu->ipi_buf_da);
		apu->ipi_buf = NULL;
		apu->send_buf = NULL;
		apu->recv_buf = NULL;
	}
}
