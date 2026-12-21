// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek APU tinysys rpmsg transport.
 *
 * Derived from drivers/misc/mediatek/apusys/ipi/mtk_apu_rpmsg.c
 * (Copyright (c) 2020 MediaTek Inc., GPL-2.0)
 * from Motorola Mobility kernel-kernel_device_modules-6.1, and matching the
 * mainline drivers/rpmsg/mtk_rpmsg.c pattern, but started/stopped directly by
 * the APU controller instead of through remoteproc.
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rpmsg/mtk_apu_rpmsg.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "rpmsg_internal.h"

struct mtk_apu_rpmsg {
	struct platform_device *pdev;
	struct mtk_apu_rpmsg_info *info;
	struct rpmsg_endpoint *ns_ept;

	struct work_struct register_work;
	struct list_head channels;
	struct mutex channels_lock;
};

struct mtk_apu_rpmsg_channel_info {
	struct rpmsg_channel_info info;
	bool registered;
	struct list_head list;
};

struct mtk_apu_rpmsg_device {
	struct rpmsg_device rpdev;
	struct mtk_apu_rpmsg *arp;
};

struct mtk_apu_rpmsg_endpoint {
	struct rpmsg_endpoint ept;
	struct mtk_apu_rpmsg *arp;
};

struct rpmsg_ns_msg {
	char name[RPMSG_NAME_SIZE];
	u32 addr;
} __packed;

#define to_mtk_apu_dev(r) container_of(r, struct mtk_apu_rpmsg_device, rpdev)
#define to_mtk_apu_ept(r) container_of(r, struct mtk_apu_rpmsg_endpoint, ept)

static const struct rpmsg_endpoint_ops mtk_apu_rpmsg_endpoint_ops;

static void __mtk_apu_ept_release(struct kref *kref)
{
	struct rpmsg_endpoint *ept = container_of(kref, struct rpmsg_endpoint,
						  refcount);

	kfree(to_mtk_apu_ept(ept));
}

static void mtk_apu_rpmsg_ipi_handler(void *data, unsigned int len, void *priv)
{
	struct mtk_apu_rpmsg_endpoint *mept = priv;
	struct rpmsg_endpoint *ept = &mept->ept;
	int ret;

	ret = ept->cb(ept->rpdev, data, len, ept->priv, ept->addr);
	if (ret)
		dev_warn_ratelimited(&ept->rpdev->dev,
				     "rpmsg handler returned %d\n", ret);
}

static struct rpmsg_endpoint *
__mtk_apu_create_ept(struct mtk_apu_rpmsg *arp, struct rpmsg_device *rpdev,
		     rpmsg_rx_cb_t cb, void *priv, u32 id)
{
	struct platform_device *pdev = arp->pdev;
	struct mtk_apu_rpmsg_endpoint *mept;
	struct rpmsg_endpoint *ept;
	int ret;

	mept = kzalloc_obj(*mept);
	if (!mept)
		return NULL;
	mept->arp = arp;

	ept = &mept->ept;
	kref_init(&ept->refcount);
	ept->rpdev = rpdev;
	ept->cb = cb;
	ept->priv = priv;
	ept->ops = &mtk_apu_rpmsg_endpoint_ops;
	ept->addr = id;

	ret = arp->info->register_ipi(pdev, id, mtk_apu_rpmsg_ipi_handler,
				      mept);
	if (ret) {
		dev_err(&pdev->dev, "IPI register failed, id = %u\n", id);
		kfree(mept);
		return NULL;
	}

	return ept;
}

static struct rpmsg_endpoint *
mtk_apu_rpmsg_create_ept(struct rpmsg_device *rpdev, rpmsg_rx_cb_t cb,
			 void *priv, struct rpmsg_channel_info chinfo)
{
	struct mtk_apu_rpmsg *arp = to_mtk_apu_dev(rpdev)->arp;

	return __mtk_apu_create_ept(arp, rpdev, cb, priv, chinfo.src);
}

static void mtk_apu_rpmsg_destroy_ept(struct rpmsg_endpoint *ept)
{
	struct mtk_apu_rpmsg *arp = to_mtk_apu_ept(ept)->arp;

	arp->info->unregister_ipi(arp->pdev, ept->addr);
	kref_put(&ept->refcount, __mtk_apu_ept_release);
}

static int mtk_apu_rpmsg_send(struct rpmsg_endpoint *ept, const void *data,
			      int len)
{
	struct mtk_apu_rpmsg *arp = to_mtk_apu_ept(ept)->arp;

	return arp->info->send_ipi(arp->pdev, ept->addr, data, len, 0);
}

static int mtk_apu_rpmsg_trysend(struct rpmsg_endpoint *ept, const void *data,
				 int len)
{
	return mtk_apu_rpmsg_send(ept, data, len);
}

static int mtk_apu_rpmsg_sendto(struct rpmsg_endpoint *ept, const void *data,
				int len, u32 dst)
{
	struct mtk_apu_rpmsg *arp = to_mtk_apu_ept(ept)->arp;

	if (!arp->info->power_on_off)
		return -EOPNOTSUPP;

	/* Matches the vendor calling convention: rpmsg_sendto(..., on, off). */
	return arp->info->power_on_off(arp->pdev, ept->addr, len, dst);
}

static const struct rpmsg_endpoint_ops mtk_apu_rpmsg_endpoint_ops = {
	.destroy_ept = mtk_apu_rpmsg_destroy_ept,
	.send = mtk_apu_rpmsg_send,
	.trysend = mtk_apu_rpmsg_trysend,
	.sendto = mtk_apu_rpmsg_sendto,
};

static void mtk_apu_rpmsg_release_device(struct device *dev)
{
	struct rpmsg_device *rpdev = to_rpmsg_device(dev);
	struct mtk_apu_rpmsg_device *mdev = to_mtk_apu_dev(rpdev);

	kfree(mdev);
}

static const struct rpmsg_device_ops mtk_apu_rpmsg_device_ops = {
	.create_ept = mtk_apu_rpmsg_create_ept,
};

static struct device_node *
mtk_apu_rpmsg_match_device_subnode(struct device_node *node, const char *channel)
{
	struct device_node *child;
	const char *name;
	int ret;

	for_each_available_child_of_node(node, child) {
		ret = of_property_read_string(child, "mediatek,rpmsg-name", &name);
		if (ret)
			continue;
		if (!strcmp(name, channel))
			return child;
	}

	return NULL;
}

static int mtk_apu_rpmsg_register_device(struct mtk_apu_rpmsg *arp,
					 struct rpmsg_channel_info *info)
{
	struct platform_device *pdev = arp->pdev;
	struct mtk_apu_rpmsg_device *mdev;
	struct rpmsg_device *rpdev;

	mdev = kzalloc_obj(*mdev);
	if (!mdev)
		return -ENOMEM;
	mdev->arp = arp;

	rpdev = &mdev->rpdev;
	rpdev->ops = &mtk_apu_rpmsg_device_ops;
	rpdev->src = info->src;
	rpdev->dst = info->dst;
	strscpy(rpdev->id.name, info->name, RPMSG_NAME_SIZE);

	rpdev->dev.of_node = mtk_apu_rpmsg_match_device_subnode(
					pdev->dev.of_node, info->name);
	rpdev->dev.parent = &pdev->dev;
	rpdev->dev.release = mtk_apu_rpmsg_release_device;

	return rpmsg_register_device(rpdev);
}

static void mtk_apu_rpmsg_register_work(struct work_struct *work)
{
	struct mtk_apu_rpmsg *arp = container_of(work, struct mtk_apu_rpmsg,
						 register_work);
	struct mtk_apu_rpmsg_channel_info *info;
	int ret;

	mutex_lock(&arp->channels_lock);
	list_for_each_entry(info, &arp->channels, list) {
		if (info->registered)
			continue;
		mutex_unlock(&arp->channels_lock);
		ret = mtk_apu_rpmsg_register_device(arp, &info->info);
		mutex_lock(&arp->channels_lock);
		if (ret) {
			dev_err(&arp->pdev->dev, "can't create rpmsg_device\n");
			continue;
		}
		info->registered = true;
	}
	mutex_unlock(&arp->channels_lock);
}

static int mtk_apu_rpmsg_create_channel(struct mtk_apu_rpmsg *arp,
					char *name, u32 addr)
{
	struct mtk_apu_rpmsg_channel_info *info;

	info = kzalloc_obj(*info);
	if (!info)
		return -ENOMEM;

	strscpy(info->info.name, name, RPMSG_NAME_SIZE);
	info->info.src = addr;
	info->info.dst = RPMSG_ADDR_ANY;
	mutex_lock(&arp->channels_lock);
	list_add(&info->list, &arp->channels);
	mutex_unlock(&arp->channels_lock);

	schedule_work(&arp->register_work);
	return 0;
}

static int mtk_apu_rpmsg_ns_cb(struct rpmsg_device *rpdev, void *data, int len,
			       void *priv, u32 src)
{
	struct rpmsg_ns_msg *msg = data;
	struct mtk_apu_rpmsg *arp = priv;
	struct device *dev = &arp->pdev->dev;

	if (len != sizeof(*msg)) {
		dev_err(dev, "malformed ns msg (%d)\n", len);
		return -EINVAL;
	}
	if (rpdev) {
		dev_err(dev, "anomaly: ns ept has an rpdev handle\n");
		return -EINVAL;
	}

	msg->name[RPMSG_NAME_SIZE - 1] = '\0';
	dev_info(dev, "creating rpmsg channel %s addr 0x%x\n",
		 msg->name, msg->addr);

	return mtk_apu_rpmsg_create_channel(arp, msg->name, msg->addr);
}

struct mtk_apu_rpmsg *
mtk_apu_rpmsg_start(struct platform_device *pdev, struct mtk_apu_rpmsg_info *info)
{
	struct mtk_apu_rpmsg *arp;

	arp = kzalloc_obj(*arp);
	if (!arp)
		return NULL;

	arp->pdev = pdev;
	arp->info = info;
	INIT_LIST_HEAD(&arp->channels);
	INIT_WORK(&arp->register_work, mtk_apu_rpmsg_register_work);
	mutex_init(&arp->channels_lock);

	if (info->ns_ipi_id >= 0) {
		arp->ns_ept = __mtk_apu_create_ept(arp, NULL, mtk_apu_rpmsg_ns_cb,
						   arp, info->ns_ipi_id);
		if (!arp->ns_ept) {
			dev_err(&pdev->dev,
				"failed to create name service endpoint\n");
			kfree(arp);
			return NULL;
		}
	}

	return arp;
}

void mtk_apu_rpmsg_stop(struct mtk_apu_rpmsg *arp)
{
	struct mtk_apu_rpmsg_channel_info *info, *next;
	struct device *dev = &arp->pdev->dev;

	if (arp->ns_ept) {
		mtk_apu_rpmsg_destroy_ept(arp->ns_ept);
		arp->ns_ept = NULL;
	}

	cancel_work_sync(&arp->register_work);

	mutex_lock(&arp->channels_lock);
	list_for_each_entry(info, &arp->channels, list) {
		if (!info->registered)
			continue;
		rpmsg_unregister_device(dev, &info->info);
	}
	list_for_each_entry_safe(info, next, &arp->channels, list) {
		list_del(&info->list);
		kfree(info);
	}
	mutex_unlock(&arp->channels_lock);
	kfree(arp);
}

EXPORT_SYMBOL_GPL(mtk_apu_rpmsg_start);
EXPORT_SYMBOL_GPL(mtk_apu_rpmsg_stop);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek APU tinysys rpmsg driver");
