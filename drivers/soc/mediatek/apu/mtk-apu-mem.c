// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU memory reservation helper.
 *
 * The stock stack exposes apu_mem_code / apu_mem_data genpools over APUMMU
 * (drivers/misc/mediatek/apusys/apummu, GPL-2.0). For the initial port we
 * only provide a small coherent-buffer reservation table on the APU device
 * so userspace can exercise allocation and map buffers for validation.
 */
#include <linux/dma-mapping.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/sizes.h>

#include "mtk-apu.h"

struct mtk_apu_mem_alloc *mtk_apu_mem_lookup(struct mtk_apu_dev *apu, u32 handle)
{
	struct mtk_apu_mem_alloc *alloc;

	list_for_each_entry(alloc, &apu->mem_allocs, node)
		if (alloc->handle == handle)
			return alloc;
	return NULL;
}

int mtk_apu_mem_alloc(struct mtk_apu_dev *apu, u64 size, u64 alignment,
		      struct mtk_apu_mem_alloc **out)
{
	struct mtk_apu_mem_alloc *alloc;
	dma_addr_t dma_addr;
	void *cpu_addr;

	if (!size || size > SZ_64M)
		return -EINVAL;
	if (alignment && (alignment & (alignment - 1)))
		return -EINVAL;
	if (alignment > PAGE_SIZE)
		return -EINVAL;

	size = PAGE_ALIGN(size);

	mutex_lock(&apu->mem_lock);
	if (apu->next_handle >= APU_MEM_HANDLE_MAX) {
		mutex_unlock(&apu->mem_lock);
		return -ENOSPC;
	}

	alloc = kzalloc(sizeof(*alloc), GFP_KERNEL);
	if (!alloc) {
		mutex_unlock(&apu->mem_lock);
		return -ENOMEM;
	}

	cpu_addr = dma_alloc_coherent(apu->dev, size, &dma_addr, GFP_KERNEL);
	if (!cpu_addr) {
		kfree(alloc);
		mutex_unlock(&apu->mem_lock);
		return -ENOMEM;
	}
	memset(cpu_addr, 0, size);

	apu->next_handle++;
	if (apu->next_handle == 0)
		apu->next_handle = 1;
	alloc->handle = apu->next_handle;
	alloc->size = size;
	alloc->dma_addr = dma_addr;
	alloc->cpu_addr = cpu_addr;
	alloc->mmap_offset = (u64)alloc->handle << PAGE_SHIFT;
	list_add_tail(&alloc->node, &apu->mem_allocs);
	*out = alloc;
	mutex_unlock(&apu->mem_lock);

	dev_dbg(apu->dev, "reserved handle %u size %llu dma 0x%llx\n",
		alloc->handle, size, (u64)dma_addr);
	return 0;
}

int mtk_apu_mem_free(struct mtk_apu_dev *apu, u32 handle)
{
	struct mtk_apu_mem_alloc *alloc;

	mutex_lock(&apu->mem_lock);
	alloc = mtk_apu_mem_lookup(apu, handle);
	if (!alloc) {
		mutex_unlock(&apu->mem_lock);
		return -ENOENT;
	}
	list_del(&alloc->node);
	mutex_unlock(&apu->mem_lock);

	dma_free_coherent(apu->dev, alloc->size, alloc->cpu_addr,
			  alloc->dma_addr);
	kfree(alloc);
	return 0;
}

void mtk_apu_mem_free_all(struct mtk_apu_dev *apu)
{
	struct mtk_apu_mem_alloc *alloc, *next;

	mutex_lock(&apu->mem_lock);
	list_for_each_entry_safe(alloc, next, &apu->mem_allocs, node) {
		list_del(&alloc->node);
		dma_free_coherent(apu->dev, alloc->size, alloc->cpu_addr,
				  alloc->dma_addr);
		kfree(alloc);
	}
	mutex_unlock(&apu->mem_lock);
}
