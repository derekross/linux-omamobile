// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APUSYS middleware (MDW) RV33 transport and vendor
 * /dev/apusys UAPI.
 *
 * The MT6878 MDLA v3.5 is driven by the RV33 firmware. Linux's APUSYS middle
 * layer (mdw) turns userspace commands into an mdw_rv_msg_cmd buffer in APU
 * memory and sends an MDW_IPI_APU_CMD message over the apu-mdw-rpmsg endpoint;
 * the firmware runs the MDLA microcode and replies with the matching sync_id.
 *
 * Derived from Motorola Mobility kernel-kernel_device_modules-6.1 (GPL-2.0,
 * commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2), Copyright (c) 2021
 * MediaTek Inc.:
 *   drivers/misc/mediatek/apusys/midware/2.0/{mdw_ioctl.h,mdw_hs.c,mdw_mem.c,
 *       mdw_cmd.c,mdw_util.c,mdw.h}
 *   drivers/misc/mediatek/apusys/midware/2.0/rv/{mdw_rv.h,mdw_rv_msg.h,
 *       mdw_rv.c,mdw_rv_dev.c,mdw_rv_cmd.c,mdw_rv_cmd_v3.c,mdw_rv_cmd_v4.c}
 *
 * This port does not include APUMMU/Reviser yet: memory is coherent DMA with
 * a 32-bit address and the APUMMU table fields in v4 are empty (blocker
 * documented in device/oulu/npu/KERNEL-DRIVER.md).
 */
#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/fdtable.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/log2.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/rpmsg.h>
#include <linux/sched.h>
#include <linux/sched/clock.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sync_file.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <uapi/linux/mtk_apu.h>

#include "mtk-apu.h"

#define MDW_IPI_TIMEOUT_MS	10000
#define MDW_CMD_IPI_TIMEOUT_MS	10000
#define MDW_HANDSHAKE_TIMEOUT_MS 10000
#define MDW_MEM_MAX_SIZE	SZ_256M
#define MDW_NAME		"apusys"
#define AMMU_ENCODE_OFFSET	0x20000000ULL

/* midware/2.0/rv/mdw_rv_msg.h */
enum {
	MDW_IPI_NONE,
	MDW_IPI_APU_CMD,
	MDW_IPI_HANDSHAKE,
	MDW_IPI_PARAM,
	MDW_IPI_MAX = 0x20,
};

enum {
	MDW_IPI_HANDSHAKE_BASIC_INFO,
	MDW_IPI_HANDSHAKE_DEV_NUM,
	MDW_IPI_HANDSHAKE_TASK_NUM,
	MDW_IPI_HANDSHAKE_MEM_INFO,
};

enum {
	MDW_IPI_MSG_STATUS_OK,
	MDW_IPI_MSG_STATUS_BUSY,
	MDW_IPI_MSG_STATUS_ERR,
	MDW_IPI_MSG_STATUS_TIMEOUT,
	MDW_IPI_MSG_STATUS_ABORT,
};

struct mdw_ipi_ucmd {
	u32 dev_type;
	u32 dev_idx;
	u64 iova;
	u32 size;
};

struct mdw_ipi_apu_cmd {
	u64 start_ts_ns;
	u64 iova;
	u32 size;
} __packed;

struct mdw_ipi_handshake {
	u32 h_id;
	union {
		struct {
			u64 magic;
			u32 version;
			u64 dev_bmp;
			u64 mem_bmp;
			u64 stat_iova;
			u32 stat_size;
			u32 power_gain_time;
		} basic;
		struct {
			u32 type;
			u32 num;
			u8 meta[APU_MDW_META_SIZE];
		} dev;
		struct {
			u32 type;
			u64 start;
			u32 size;
		} mem;
		struct {
			u32 type;
			u32 norm_task_num;
			u32 deadline_task_num;
		} task;
	};
};

struct mdw_ipi_param {
	u32 type;
	u32 dir;
	u32 value;
};

struct mdw_ipi_msg {
	u64 sync_id;
	u32 id;
	s32 ret;
	union {
		struct mdw_ipi_apu_cmd c;
		struct mdw_ipi_handshake h;
		struct mdw_ipi_param p;
		struct mdw_ipi_ucmd u;
	};
} __packed;

struct mdw_stat {
	u32 task_num[APUSYS_DEVICE_LAST][3];
	u32 task_loading[APUSYS_DEVICE_LAST][3][2];
} __packed;

/* midware/2.0/rv/mdw_rv_cmd*.c on-wire command descriptors (packed). */
struct mdw_rv_msg_cmd_v2 {
	u64 session_id;
	u64 cmd_id;
	u32 pid;
	u32 tgid;
	u32 priority;
	u32 hardlimit;
	u32 softlimit;
	u32 power_save;
	u32 power_plcy;
	u32 power_dtime;
	u32 app_type;
	u32 num_subcmds;
	u32 subcmds_offset;
	u32 num_cmdbufs;
	u32 cmdbuf_infos_offset;
	u32 adj_matrix_offset;
	u32 exec_infos_offset;
	u32 num_links;
	u32 link_offset;
} __packed;

struct mdw_rv_msg_cmd_v3 {
	u64 session_id;
	u64 cmd_id;
	u32 pid;
	u32 tgid;
	u32 priority;
	u32 hardlimit;
	u32 softlimit;
	u32 fastmem_ms;
	u32 power_plcy;
	u32 power_dtime;
	u32 app_type;
	u32 num_subcmds;
	u32 subcmds_offset;
	u32 num_cmdbufs;
	u32 cmdbuf_infos_offset;
	u32 adj_matrix_offset;
	u32 exec_infos_offset;
	u32 num_links;
	u32 link_offset;
} __packed;

struct mdw_rv_msg_cmd_v4 {
	u64 session_id;
	u64 cmd_id;
	u64 inference_id;
	u32 pid;
	u32 tgid;
	u32 priority;
	u32 hardlimit;
	u32 softlimit;
	u32 fastmem_ms;
	u32 power_plcy;
	u32 power_dtime;
	u32 power_etime;
	u32 app_type;
	u32 num_subcmds;
	u32 subcmds_offset;
	u32 num_cmdbufs;
	u32 cmdbuf_infos_offset;
	u32 apummu_tbl_infos_offset;
	u32 adj_matrix_offset;
	u32 exec_infos_offset;
	u32 num_links;
	u32 link_offset;
	u32 inference_ms;
	u32 tolerance_ms;
	u32 cmd_done;
} __packed;

struct mdw_rv_msg_sc_v23 {
	u32 type;
	u32 suggest_time;
	u32 vlm_usage;
	u32 vlm_ctx_id;
	u32 vlm_force;
	u32 boost;
	u32 turbo_boost;
	u32 min_boost;
	u32 max_boost;
	u32 hse_en;
	u32 driver_time;
	u32 ip_time;
	u32 bw;
	u32 pack_id;
	u32 affinity;
	u32 cmdbuf_start_idx;
	u32 num_cmdbufs;
} __packed;

struct mdw_rv_msg_sc_v4 {
	u32 type;
	u32 suggest_time;
	u32 vlm_usage;
	u32 vlm_ctx_id;
	u32 vlm_force;
	u32 boost;
	u32 turbo_boost;
	u32 min_boost;
	u32 max_boost;
	u32 hse_en;
	u32 driver_time;
	u32 ip_time;
	u32 bw;
	u32 pack_id;
	u32 affinity;
	u32 trigger_type;
	u32 cmdbuf_start_idx;
	u32 num_cmdbufs;
	u32 history_ip_time;
} __packed;

struct mdw_rv_msg_cb {
	u64 device_va;
	u32 size;
} __packed;

struct mdw_rv_msg_ammu {
	u32 cb_head_device_va;
	u32 table_head_device_va;
	u32 table_size;
} __packed;

/* APUMMU message layout (apummu/common/apummu_msg.h). */
struct apummu_msg {
	u32 cmd;
	u32 option;
	u32 ack;
	u32 sn;
	u32 data[12];
} __packed;

static_assert(sizeof(struct ammu_stable_info) == 20);
static_assert(offsetof(struct ammu_stable_info, DRAM_page_array_en_num) == 0x0c);
static_assert(offsetof(struct ammu_stable_info, mem_mask) == 0x0e);
static_assert(offsetof(struct ammu_stable_info, RSV_S_SLB_page) == 0x10);
static_assert(sizeof(struct mdw_rv_msg_cmd_v4) == 0x70);
static_assert(offsetof(struct mdw_rv_msg_cmd_v4, apummu_tbl_infos_offset) == 0x50);
static_assert(offsetof(struct mdw_rv_msg_cmd_v4, exec_infos_offset) == 0x58);
static_assert(offsetof(struct mdw_rv_msg_cmd_v4, cmd_done) == 0x6c);
static_assert(sizeof(struct mdw_rv_msg_cb) == 12);
static_assert(sizeof(struct mdw_rv_msg_ammu) == 12);
static_assert(sizeof(struct mdw_rv_msg_sc_v4) == 76);
static_assert(sizeof(struct apummu_msg) == 64);

struct mdw_rv_sc_link {
	u32 producer_idx;
	u32 consumer_idx;
	u32 vid;
	u64 va;
	u64 x;
	u64 y;
} __packed;

struct mdw_sync_msg {
	struct list_head node;
	u64 sync_id;
	struct completion done;
	struct mdw_ipi_msg reply;
	bool replied;
};

struct mtk_apu_mdw_mem {
	struct list_head node;
	struct mtk_apu_dev *apu;
	struct dma_buf *dbuf;
	void *vaddr;
	dma_addr_t dma_addr;
	size_t size;		/* user-requested logical size */
	size_t alloc_size;	/* PAGE_ALIGN(size): coherent DMA/dma-buf backing */
	u32 type;
	u8 buf_type;		/* enum apummu_buf_type: DATA vs internal CMD */
	u64 flags;
	u64 device_va;
	bool mapped;
};

struct mdw_cb_ref {
	struct dma_buf *dbuf;
	struct mtk_apu_mdw_mem *mem;
	u32 copy_ofs;		/* offset in per-command cmdbuf copy buffer */
};

static struct mtk_apu_dev *g_mdw_apu;
static struct workqueue_struct *mdw_wq;
static bool mdw_apuext_registered;

static long mdw_apuext_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	union mdw_ext_hs_args hs;
	union mdw_ext_cmd_args ca;

	switch (cmd) {
	case APUEXT_IOCTL_HS:
		if (copy_from_user(&hs, (void __user *)arg, sizeof(hs)))
			return -EFAULT;
		if (hs.in.op != MDW_EXT_HS_TYPE_VERSION)
			return -EINVAL;
		memset(&hs, 0, sizeof(hs));
		/* Match vendor mdw_ext_hs_ioctl(): MDW_EXT_SUPPORT_VER = 4. */
		hs.out.out0 = 4;
		if (copy_to_user((void __user *)arg, &hs, sizeof(hs)))
			return -EFAULT;
		return 0;
	case APUEXT_IOCTL_CMD:
		if (copy_from_user(&ca, (void __user *)arg, sizeof(ca)))
			return -EFAULT;
		/* Fast-trigger of cached ENQ commands is not implemented yet. */
		return -EOPNOTSUPP;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations mdw_apuext_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = mdw_apuext_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice mdw_apuext_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "apuext",
	.fops = &mdw_apuext_fops,
};

static atomic64_t mdw_sync_seq = ATOMIC64_INIT(1);
static atomic64_t mdw_cmd_seq = ATOMIC64_INIT(1);
static u64 mdw_fence_ctx;
static atomic_t mdw_fence_seq = ATOMIC_INIT(1);

static inline u32 mdw_align(u32 x, u32 align)
{
	return (x + align - 1) & ~(align - 1);
}

static int mdw_status_to_errno(s32 status)
{
	switch (status) {
	case MDW_IPI_MSG_STATUS_OK:
		return 0;
	case MDW_IPI_MSG_STATUS_BUSY:
		return -EBUSY;
	case MDW_IPI_MSG_STATUS_ERR:
		return -EREMOTEIO;
	case MDW_IPI_MSG_STATUS_TIMEOUT:
		return -ETIME;
	case MDW_IPI_MSG_STATUS_ABORT:
		return -EINTR;
	default:
		return -EREMOTEIO;
	}
}

/* ===== dma-buf backed coherent memory ===== */

static int mdw_dmabuf_attach(struct dma_buf *dbuf,
			     struct dma_buf_attachment *attach)
{
	return 0;
}

static void mdw_dmabuf_detach(struct dma_buf *dbuf,
			      struct dma_buf_attachment *attach)
{
}

static struct sg_table *
mdw_dmabuf_map(struct dma_buf_attachment *attach,
	       enum dma_data_direction dir)
{
	struct mtk_apu_mdw_mem *mem = attach->dmabuf->priv;
	struct sg_table *sgt;

	sgt = kzalloc_obj(*sgt);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	if (sg_alloc_table(sgt, 1, GFP_KERNEL)) {
		kfree(sgt);
		return ERR_PTR(-ENOMEM);
	}
	sg_dma_address(sgt->sgl) = mem->dma_addr;
	sg_dma_len(sgt->sgl) = mem->alloc_size;
	return sgt;
}

static void mdw_dmabuf_unmap(struct dma_buf_attachment *attach,
			     struct sg_table *sgt,
			     enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static int mdw_dmabuf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	struct mtk_apu_mdw_mem *mem = dbuf->priv;

	if (vma->vm_pgoff)
		return -EINVAL;

	return dma_mmap_coherent(mem->apu->dev, vma, mem->vaddr,
				 mem->dma_addr, mem->alloc_size);
}

static void mdw_dmabuf_release(struct dma_buf *dbuf)
{
	struct mtk_apu_mdw_mem *mem = dbuf->priv;

	if (!mem)
		return;

	mutex_lock(&mem->apu->mdw.mem_lock);
	list_del(&mem->node);
	mutex_unlock(&mem->apu->mdw.mem_lock);

	dma_free_coherent(mem->apu->dev, mem->alloc_size, mem->vaddr,
			  mem->dma_addr);
	kfree(mem);
}

static const struct dma_buf_ops mdw_dmabuf_ops = {
	.attach = mdw_dmabuf_attach,
	.detach = mdw_dmabuf_detach,
	.map_dma_buf = mdw_dmabuf_map,
	.unmap_dma_buf = mdw_dmabuf_unmap,
	.mmap = mdw_dmabuf_mmap,
	.release = mdw_dmabuf_release,
};

static struct mtk_apu_mdw_mem *
mdw_mem_from_handle(struct mtk_apu_dev *apu, u64 handle,
		    struct dma_buf **out_dbuf)
{
	struct dma_buf *dbuf;
	struct mtk_apu_mdw_mem *mem;

	if (handle > INT_MAX)
		return NULL;
	dbuf = dma_buf_get((int)handle);
	if (IS_ERR_OR_NULL(dbuf))
		return NULL;
	if (dbuf->ops != &mdw_dmabuf_ops) {
		dma_buf_put(dbuf);
		return NULL;
	}
	mem = dbuf->priv;
	if (!mem || mem->apu != apu) {
		dma_buf_put(dbuf);
		return NULL;
	}
	if (out_dbuf)
		*out_dbuf = dbuf;
	else
		dma_buf_put(dbuf);
	return mem;
}

static int mdw_mem_alloc_ioctl(struct mtk_apu_dev *apu, void __user *uarg)
{
	union mdw_mem_args args;
	struct mtk_apu_mdw_mem *mem;
	struct dma_buf *dbuf;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	dma_addr_t dma_addr;
	u64 flags;
	u32 type;
	size_t size, alloc_size, align;
	int fd, ret;

	if (copy_from_user(&args, uarg, sizeof(args)))
		return -EFAULT;

	if (args.in.op != MDW_MEM_IOCTL_ALLOC)
		return -EINVAL;

	size = args.in.alloc.size;
	align = args.in.alloc.align ? args.in.alloc.align : PAGE_SIZE;
	if (!size || size > MDW_MEM_MAX_SIZE)
		return -EINVAL;
	if (args.in.alloc.type != MDW_MEM_TYPE_MAIN &&
	    args.in.alloc.type != MDW_MEM_TYPE_SYSTEM &&
	    args.in.alloc.type != MDW_MEM_TYPE_SYSTEM_APU &&
	    args.in.alloc.type != MDW_MEM_TYPE_SYSTEM_ISP)
		return -EOPNOTSUPP;
	if (!is_power_of_2(align) || align > SZ_1M)
		return -EINVAL;
	if (align < PAGE_SIZE)
		align = PAGE_SIZE;

	/*
	 * Keep the user-visible logical size for command-buffer/exec-info
	 * size validation (vendor mdw_mem semantics), and use a separate
	 * PAGE_ALIGN()d size only for the coherent DMA/dma-buf backing.
	 */
	alloc_size = PAGE_ALIGN(size);
	mem = kzalloc_obj(*mem);
	if (!mem)
		return -ENOMEM;
	type = args.in.alloc.type;
	flags = args.in.alloc.flags;
	mem->apu = apu;
	mem->size = size;
	mem->alloc_size = alloc_size;
	mem->type = type;
	mem->buf_type = AMMU_DATA_BUF;
	mem->flags = flags;
	mem->vaddr = dma_alloc_coherent(apu->dev, mem->alloc_size,
					&mem->dma_addr, GFP_KERNEL);
	if (!mem->vaddr) {
		kfree(mem);
		return -ENOMEM;
	}
	memset(mem->vaddr, 0, mem->alloc_size);
	dma_addr = mem->dma_addr;
	if (dma_addr > U32_MAX) {
		dev_warn(apu->dev,
			 "MDW buffer DMA 0x%llx above 32-bit; RV firmware may reject\n",
			 (u64)dma_addr);
	}

	exp_info.ops = &mdw_dmabuf_ops;
	exp_info.size = mem->alloc_size;
	exp_info.flags = O_RDWR | O_CLOEXEC;
	exp_info.priv = mem;
	dbuf = dma_buf_export(&exp_info);
	if (IS_ERR(dbuf)) {
		ret = PTR_ERR(dbuf);
		goto err_free;
	}
	mem->dbuf = dbuf;

	mutex_lock(&apu->mdw.mem_lock);
	list_add_tail(&mem->node, &apu->mdw.mems);
	mutex_unlock(&apu->mdw.mem_lock);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		ret = fd;
		/* dma_buf release drops the list entry and frees the memory. */
		dma_buf_put(dbuf);
		return ret;
	}

	memset(&args, 0, sizeof(args));
	args.out.alloc.handle = fd;
	if (copy_to_user(uarg, &args, sizeof(args))) {
		dma_buf_put(dbuf);
		put_unused_fd(fd);
		return -EFAULT;
	}
	dev_dbg(apu->dev,
		"mdw mem alloc handle=%d type=%u size=%zu alloc=%zu dma=0x%llx flags=0x%llx\n",
		fd, type, size, alloc_size, (u64)dma_addr, flags);
	dma_buf_fd_install(dbuf, fd);
	return 0;

err_free:
	dma_free_coherent(apu->dev, mem->alloc_size, mem->vaddr,
			  mem->dma_addr);
	kfree(mem);
	return ret;
}

/*
 * APUMMU session stable table.  Vendor keys this per open MDW session
 * (struct mdw_fpriv *); this port has one session id per APU device
 * ((u64)(uintptr_t)apu), so keep a single table in apu->mdw.
 */
static void mdw_tbl_add_range(struct ammu_stable_info *st, u64 iova, u32 size)
{
	u32 cross, idx;

	if (iova >= 0x40000000ULL && iova < 0x100000000ULL) {
		cross = (u32)((iova + size) / 0x08000000ULL -
			      iova / 0x08000000ULL);
		do {
			idx = (u32)(((iova - 0x40000000ULL) >> 27) + cross) & 0x1f;
			st->DRAM_page_array_mask[0] |= BIT(idx);
		} while (cross--);
		st->mem_mask |= BIT(DRAM_1_4G);
	} else if (iova >= 0x100000000ULL && iova < 0x1000000000ULL) {
		cross = (u32)((iova + size) / 0x20000000ULL -
			      iova / 0x20000000ULL);
		do {
			idx = (u32)(((iova - 0x100000000ULL) >> 29) + cross) & 0x1f;
			st->DRAM_page_array_mask[1] |= BIT(idx);
		} while (cross--);
		st->mem_mask |= BIT(DRAM_4_16G);
	}
}

static void mdw_tbl_finalize(struct ammu_stable_info *st)
{
	int k, i;

	for (k = 0; k < 2; k++) {
		st->DRAM_page_array_en_num[k] = 0;
		for (i = 31; i >= 0; i--) {
			if (st->DRAM_page_array_mask[k] & BIT(i)) {
				st->DRAM_page_array_en_num[k] = i + 1;
				break;
			}
		}
	}
}

static void mdw_tbl_add_iova(struct mtk_apu_dev *apu, u64 iova, u32 size)
{
	spin_lock(&apu->mdw.apummu_lock);
	mdw_tbl_add_range(&apu->mdw.apummu_tbl, iova, size);
	spin_unlock(&apu->mdw.apummu_lock);
}

static void mdw_tbl_update_and_snapshot(struct mtk_apu_dev *apu,
					u64 iova1, u32 size1,
					u64 iova2, u32 size2,
					struct ammu_stable_info *out)
{
	spin_lock(&apu->mdw.apummu_lock);
	if (iova1 && size1)
		mdw_tbl_add_range(&apu->mdw.apummu_tbl, iova1, size1);
	if (iova2 && size2)
		mdw_tbl_add_range(&apu->mdw.apummu_tbl, iova2, size2);
	*out = apu->mdw.apummu_tbl;
	spin_unlock(&apu->mdw.apummu_lock);
	mdw_tbl_finalize(out);
}

static int mdw_mem_map_ioctl(struct mtk_apu_dev *apu, union mdw_mem_args *args)
{
	struct mtk_apu_mdw_mem *mem;
	struct dma_buf *dbuf = NULL;
	u64 handle = args->in.map.handle;
	u64 device_va;
	u32 type;
	u32 size = args->in.map.size;
	u64 flags = args->in.map.flags;

	mem = mdw_mem_from_handle(apu, handle, &dbuf);
	if (!mem)
		return -EINVAL;

	/* Accept both the logical size and the page-aligned dma-buf size. */
	if (size && size != mem->size && size != mem->alloc_size) {
		dma_buf_put(dbuf);
		return -EINVAL;
	}
	if (!!(flags & F_MDW_MEM_HIGHADDR) !=
	    !!(mem->flags & F_MDW_MEM_HIGHADDR)) {
		dma_buf_put(dbuf);
		return -EINVAL;
	}

	mutex_lock(&apu->mdw.mem_lock);
	if (!mem->dma_addr || (mem->dma_addr & 0xfff)) {
		mutex_unlock(&apu->mdw.mem_lock);
		dma_buf_put(dbuf);
		return -EINVAL;
	}
	if (mem->buf_type == AMMU_DATA_BUF) {
		if (mem->dma_addr >= 0x40000000ULL &&
		    mem->dma_addr < 0x1000000000ULL) {
			device_va = mem->dma_addr - AMMU_ENCODE_OFFSET;
		} else if (mem->dma_addr < 0x40000000ULL) {
			/*
			 * Stage-1 coherent DMA fallback: vendor expects APUMMU
			 * IOVAs in 1G-16G unless they fall into VLM/SLB space,
			 * which this port does not negotiate.  Keep identity
			 * mapping and an empty diagnostic table for low direct
			 * DMA addresses instead of failing MAP.
			 */
			dev_warn_ratelimited(apu->dev,
				"APU data buffer IOVA 0x%llx below 1G; using identity/zero-table diagnostic\n",
				(u64)mem->dma_addr);
			device_va = (u64)mem->dma_addr;
		} else {
			mutex_unlock(&apu->mdw.mem_lock);
			dma_buf_put(dbuf);
			return -EINVAL;
		}
	} else {
		/* AMMU_CMD_BUF / AMMU_VLM_BUF are identity-mapped. */
		device_va = (u64)mem->dma_addr;
	}
	mem->device_va = device_va;
	mem->mapped = true;
	type = mem->type;
	mutex_unlock(&apu->mdw.mem_lock);

	/* Mask formulas use the IOVA (before EVA encode). */
	mdw_tbl_add_iova(apu, mem->dma_addr, (u32)mem->alloc_size);
	dma_buf_put(dbuf);

	memset(args, 0, sizeof(*args));
	args->out.map.type = type;
	args->out.map.device_va = device_va;
	return 0;
}

static int mdw_mem_unmap_ioctl(struct mtk_apu_dev *apu, union mdw_mem_args *args)
{
	struct mtk_apu_mdw_mem *mem;
	struct dma_buf *dbuf = NULL;
	u64 handle = args->in.unmap.handle;

	mem = mdw_mem_from_handle(apu, handle, &dbuf);
	if (!mem)
		return -EINVAL;

	mutex_lock(&apu->mdw.mem_lock);
	mem->device_va = 0;
	mem->mapped = false;
	mutex_unlock(&apu->mdw.mem_lock);
	dma_buf_put(dbuf);
	memset(args, 0, sizeof(*args));
	return 0;
}

static int mdw_mem_flush_ioctl(struct mtk_apu_dev *apu,
			       union mdw_mem_args *args, bool invalidate)
{
	struct mtk_apu_mdw_mem *mem;
	struct dma_buf *dbuf = NULL;
	u64 handle;
	u32 offset, size;

	if (invalidate) {
		handle = args->in.invalidate.handle;
		offset = args->in.invalidate.offset;
		size = args->in.invalidate.size;
	} else {
		handle = args->in.flush.handle;
		offset = args->in.flush.offset;
		size = args->in.flush.size;
	}
	mem = mdw_mem_from_handle(apu, handle, &dbuf);
	if (!mem)
		return -EINVAL;
	if (offset > mem->alloc_size || size > mem->alloc_size - offset) {
		dma_buf_put(dbuf);
		return -EINVAL;
	}
	dma_buf_put(dbuf);
	/* Buffers are coherent; no cache maintenance is required. */
	return 0;
}

static long mtk_apu_mdw_mem_ioctl(struct mtk_apu_dev *apu, void __user *uarg)
{
	union mdw_mem_args args;
	int ret;

	if (copy_from_user(&args, uarg, sizeof(args)))
		return -EFAULT;

	switch (args.in.op) {
	case MDW_MEM_IOCTL_ALLOC:
		return mdw_mem_alloc_ioctl(apu, uarg);
	case MDW_MEM_IOCTL_MAP:
		ret = mdw_mem_map_ioctl(apu, &args);
		break;
	case MDW_MEM_IOCTL_UNMAP:
		ret = mdw_mem_unmap_ioctl(apu, &args);
		break;
	case MDW_MEM_IOCTL_FLUSH:
		ret = mdw_mem_flush_ioctl(apu, &args, false);
		break;
	case MDW_MEM_IOCTL_INVALIDATE:
		ret = mdw_mem_flush_ioctl(apu, &args, true);
		break;
	case MDW_MEM_IOCTL_FREE:
		/* The handle is a dma-buf fd; closing it releases memory. */
		return 0;
	default:
		return -EINVAL;
	}
	if (ret)
		return ret;
	if (copy_to_user(uarg, &args, sizeof(args)))
		return -EFAULT;
	return 0;
}

/* ===== sync IPI transport ===== */

static int mdw_rpmsg_cb(struct rpmsg_device *rpdev, void *data, int len,
			void *priv, u32 src)
{
	struct mtk_apu_dev *apu = priv;
	struct mdw_ipi_msg *msg = data;
	struct mdw_sync_msg *sync, *found = NULL;
	unsigned long flags;

	if (len < sizeof(*msg)) {
		apu->mdw.bad_msgs++;
		dev_warn_ratelimited(apu->dev, "mdw short msg %d\n", len);
		return 0;
	}
	apu->mdw.rx_count++;

	spin_lock_irqsave(&apu->mdw.pending_lock, flags);
	list_for_each_entry(sync, &apu->mdw.pending, node) {
		if (sync->sync_id == msg->sync_id) {
			memcpy(&sync->reply, msg, sizeof(sync->reply));
			sync->replied = true;
			found = sync;
			/* Completing under the lock keeps the stack waiter alive. */
			complete(&found->done);
			break;
		}
	}
	spin_unlock_irqrestore(&apu->mdw.pending_lock, flags);

	if (!found) {
		apu->mdw.bad_msgs++;
		dev_warn_ratelimited(apu->dev,
				     "mdw msg id=%u sync=0x%llx without waiter\n",
				     msg->id, (u64)msg->sync_id);
	}
	return 0;
}

static int mdw_send_raw(struct mtk_apu_dev *apu, struct mdw_ipi_msg *msg)
{
	struct rpmsg_endpoint *ept = apu->mdw.ept;
	int ret;

	if (!ept || !READ_ONCE(apu->mdw.ready))
		return -ENODEV;

	/* Vendor mdw_rv_dev_power_onoff(); -EOPNOTSUPP on no fast on/off. */
	ret = rpmsg_sendto(ept, NULL, 1, 0);
	if (ret && ret != -EOPNOTSUPP)
		return ret;

	ret = rpmsg_send(ept, msg, sizeof(*msg));
	if (ret) {
		apu->mdw.tx_errors++;
		rpmsg_sendto(ept, NULL, 0, 1);
		return ret;
	}
	apu->mdw.tx_count++;
	return 0;
}

static int mdw_send_sync(struct mtk_apu_dev *apu, struct mdw_ipi_msg *msg,
			 struct mdw_ipi_msg *reply, u32 timeout_ms)
{
	struct mdw_sync_msg sync;
	unsigned long flags;
	int ret = 0;
	bool received;

	memset(&sync, 0, sizeof(sync));
	init_completion(&sync.done);
	msg->sync_id = (u64)atomic64_inc_return(&mdw_sync_seq);
	sync.sync_id = msg->sync_id;

	spin_lock_irqsave(&apu->mdw.pending_lock, flags);
	list_add_tail(&sync.node, &apu->mdw.pending);
	spin_unlock_irqrestore(&apu->mdw.pending_lock, flags);

	if (mutex_lock_interruptible(&apu->mdw.msg_lock)) {
		ret = -EINTR;
		goto remove;
	}
	ret = mdw_send_raw(apu, msg);
	mutex_unlock(&apu->mdw.msg_lock);
	if (ret)
		goto remove;

	received = wait_for_completion_timeout(&sync.done,
					       msecs_to_jiffies(timeout_ms));
	if (!received || !READ_ONCE(sync.replied))
		ret = -ETIMEDOUT;

remove:
	spin_lock_irqsave(&apu->mdw.pending_lock, flags);
	list_del_init(&sync.node);
	spin_unlock_irqrestore(&apu->mdw.pending_lock, flags);

	if (ret == -ETIMEDOUT)
		apu->mdw.timeouts++;
	if (apu->mdw.ept)
		rpmsg_sendto(apu->mdw.ept, NULL, 0, 1);
	if (!ret && reply)
		*reply = sync.reply;
	return ret;
}

static int mdw_handshake(struct mtk_apu_dev *apu)
{
	struct mdw_ipi_msg msg, reply;
	int ret, i;

	dev_info(apu->dev, "mdw: handshake with RV33 firmware\n");

	if (!apu->mdw.stat_buf) {
		apu->mdw.stat_buf = dma_alloc_coherent(apu->dev,
						       sizeof(struct mdw_stat),
						       &apu->mdw.stat_da,
						       GFP_KERNEL);
		if (!apu->mdw.stat_buf)
			return -ENOMEM;
	}

	memset(&msg, 0, sizeof(msg));
	msg.id = MDW_IPI_HANDSHAKE;
	msg.h.h_id = MDW_IPI_HANDSHAKE_BASIC_INFO;
	msg.h.basic.stat_iova = (u64)apu->mdw.stat_da;
	msg.h.basic.stat_size = sizeof(struct mdw_stat);
	ret = mdw_send_sync(apu, &msg, &reply, MDW_HANDSHAKE_TIMEOUT_MS);
	if (ret)
		return ret;
	if (reply.id != MDW_IPI_HANDSHAKE ||
	    reply.h.h_id != MDW_IPI_HANDSHAKE_BASIC_INFO)
		return -EPROTO;

	apu->mdw.rv_version = reply.h.basic.version;
	apu->mdw.dev_mask = reply.h.basic.dev_bmp;
	apu->mdw.mem_mask = reply.h.basic.mem_bmp;
	apu->mdw.uapi_version = 4;
	dev_info(apu->dev,
		 "mdw: rv_version=%u dev_mask=0x%llx mem_mask=0x%llx pwr_gain=%u us\n",
		 apu->mdw.rv_version, apu->mdw.dev_mask, apu->mdw.mem_mask,
		 reply.h.basic.power_gain_time);

	for (i = 0; i < APU_MDW_DEV_MAX; i++) {
		if (!(apu->mdw.dev_mask & BIT_ULL(i)))
			continue;
		memset(&msg, 0, sizeof(msg));
		msg.id = MDW_IPI_HANDSHAKE;
		msg.h.h_id = MDW_IPI_HANDSHAKE_DEV_NUM;
		msg.h.dev.type = i;
		ret = mdw_send_sync(apu, &msg, &reply,
				    MDW_HANDSHAKE_TIMEOUT_MS);
		if (ret)
			return ret;
		if (reply.id != MDW_IPI_HANDSHAKE ||
		    reply.h.h_id != MDW_IPI_HANDSHAKE_DEV_NUM)
			return -EPROTO;
		apu->mdw.dev_num[i] = reply.h.dev.num;
		memcpy(apu->mdw.dev_meta[i], reply.h.dev.meta,
		       APU_MDW_META_SIZE);
		dev_info(apu->dev, "mdw: dev type %d cores %u\n", i,
			 reply.h.dev.num);
	}

	for (i = 0; i < APU_MDW_MEM_TYPE_MAX; i++) {
		if (!(apu->mdw.mem_mask & BIT_ULL(i)))
			continue;
		memset(&msg, 0, sizeof(msg));
		msg.id = MDW_IPI_HANDSHAKE;
		msg.h.h_id = MDW_IPI_HANDSHAKE_MEM_INFO;
		msg.h.mem.type = i;
		ret = mdw_send_sync(apu, &msg, &reply,
				    MDW_HANDSHAKE_TIMEOUT_MS);
		if (ret)
			return ret;
		if (reply.id != MDW_IPI_HANDSHAKE ||
		    reply.h.h_id != MDW_IPI_HANDSHAKE_MEM_INFO)
			return -EPROTO;
		if (i == MDW_MEM_TYPE_VLM)
			apu->mdw.mem_start[i] = reply.h.mem.start;
		apu->mdw.mem_size[i] = reply.h.mem.size;
		dev_info(apu->dev, "mdw: mem type %d start=0x%llx size=0x%x\n",
			 i, reply.h.mem.start, reply.h.mem.size);
	}

	WRITE_ONCE(apu->mdw.handshake_done, true);
	dev_info(apu->dev, "mdw: handshake done\n");
	return 0;
}

static void mdw_init_work(struct work_struct *work)
{
	struct mtk_apu_dev *apu = container_of(work, struct mtk_apu_dev,
					       mdw.init_work);
	int ret;

	WRITE_ONCE(apu->mdw.handshake_failed, false);
	ret = mdw_handshake(apu);
	if (ret) {
		WRITE_ONCE(apu->mdw.handshake_failed, true);
		dev_err(apu->dev, "mdw: handshake failed: %d\n", ret);
	}
	complete_all(&apu->mdw.init_done);
}

int mtk_apu_mdw_wait_handshake(struct mtk_apu_dev *apu, u32 timeout_ms)
{
	if (!READ_ONCE(apu->mdw.ready))
		return -ENODEV;
	if (READ_ONCE(apu->mdw.handshake_done))
		return 0;
	wait_for_completion_interruptible_timeout(&apu->mdw.init_done,
						  msecs_to_jiffies(timeout_ms));
	if (READ_ONCE(apu->mdw.handshake_done))
		return 0;
	return -ETIMEDOUT;
}

static int mdw_hs_ioctl(struct mtk_apu_dev *apu, void __user *uarg)
{
	union mdw_hs_args args;
	u32 type;

	if (copy_from_user(&args, uarg, sizeof(args)))
		return -EFAULT;
	if (!READ_ONCE(apu->mdw.handshake_done)) {
		int ret = mtk_apu_mdw_wait_handshake(apu, 2000);

		if (ret)
			return ret;
	}

	switch (args.in.op) {
	case MDW_HS_IOCTL_OP_BASIC:
		memset(&args, 0, sizeof(args));
		args.out.basic.version = apu->mdw.uapi_version;
		args.out.basic.dev_bitmask = apu->mdw.dev_mask;
		args.out.basic.mem_bitmask = apu->mdw.mem_mask;
		args.out.basic.meta_size = APU_MDW_META_SIZE;
		break;
	case MDW_HS_IOCTL_OP_DEV:
		type = args.in.dev.type;
		if (type >= APU_MDW_DEV_MAX ||
		    !(apu->mdw.dev_mask & BIT_ULL(type)))
			return -EINVAL;
		memset(&args, 0, sizeof(args));
		args.out.dev.type = type;
		args.out.dev.num = apu->mdw.dev_num[type];
		memcpy(args.out.dev.meta, apu->mdw.dev_meta[type],
		       APU_MDW_META_SIZE);
		break;
	case MDW_HS_IOCTL_OP_MEM:
		type = args.in.mem.type;
		if (type >= APU_MDW_MEM_TYPE_MAX)
			return -EINVAL;
		memset(&args, 0, sizeof(args));
		args.out.mem.type = type;
		args.out.mem.start = apu->mdw.mem_start[type];
		args.out.mem.size = apu->mdw.mem_size[type];
		break;
	default:
		return -EINVAL;
	}

	if (copy_to_user(uarg, &args, sizeof(args)))
		return -EFAULT;
	return 0;
}

/* ===== command submission ===== */

struct mdw_cmd_ctx {
	struct mtk_apu_dev *apu;
	struct mdw_cmd_in in;
	u32 num_sc;
	u32 num_links;
	u32 total_cbs;
	u32 exec_size;
	struct mdw_subcmd_info *sc;
	u8 *adj;
	struct mdw_subcmd_link_v1 *links;
	struct mtk_apu_mdw_mem *exec_mem;
	struct dma_buf *exec_dbuf;
	struct mdw_subcmd_cmdbuf *cbs[APU_MDW_SUBCMD_MAX];
	struct mdw_cb_ref *refs;
	struct mdw_subcmd_cmdbuf **cb_map;
	u64 cmd_id;
	u64 inference_id;
};

static void mdw_cmd_ctx_free(struct mdw_cmd_ctx *ctx)
{
	u32 i;

	for (i = 0; i < ctx->num_sc; i++)
		kfree(ctx->cbs[i]);
	kfree(ctx->cb_map);
	if (ctx->refs) {
		for (i = 0; i < ctx->total_cbs; i++)
			if (ctx->refs[i].dbuf)
				dma_buf_put(ctx->refs[i].dbuf);
		kfree(ctx->refs);
	}
	if (ctx->exec_dbuf)
		dma_buf_put(ctx->exec_dbuf);
	kfree(ctx->sc);
	kfree(ctx->adj);
	kfree(ctx->links);
	kfree(ctx);
}

static struct mdw_cmd_ctx *mdw_cmd_ctx_alloc(struct mtk_apu_dev *apu,
					     struct mdw_cmd_in *in)
{
	struct mdw_cmd_ctx *ctx;
	u32 i, j, total = 0;

	if (!in->exec.num_subcmds || in->exec.num_subcmds > APU_MDW_SUBCMD_MAX ||
	    in->exec.num_links > APU_MDW_LINK_MAX ||
	    in->exec.priority >= APU_MDW_PRIORITY_MAX)
		return ERR_PTR(-EINVAL);

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return ERR_PTR(-ENOMEM);
	ctx->apu = apu;
	ctx->in = *in;
	ctx->num_sc = in->exec.num_subcmds;
	ctx->num_links = in->exec.num_links;

	ctx->sc = kcalloc(ctx->num_sc, sizeof(*ctx->sc), GFP_KERNEL);
	if (!ctx->sc)
		goto err;
	if (copy_from_user(ctx->sc, u64_to_user_ptr(in->exec.subcmd_infos),
			   ctx->num_sc * sizeof(*ctx->sc)))
		goto err_efault;

	ctx->adj = kzalloc(ctx->num_sc * ctx->num_sc, GFP_KERNEL);
	if (!ctx->adj)
		goto err;
	if (copy_from_user(ctx->adj, u64_to_user_ptr(in->exec.adj_matrix),
			   ctx->num_sc * ctx->num_sc))
		goto err_efault;

	if (ctx->num_links) {
		ctx->links = kcalloc(ctx->num_links, sizeof(*ctx->links),
				     GFP_KERNEL);
		if (!ctx->links)
			goto err;
		if (copy_from_user(ctx->links, u64_to_user_ptr(in->exec.links),
				   ctx->num_links * sizeof(*ctx->links)))
			goto err_efault;
	}

	/* Copy subcmd cmdbuf descriptor arrays and validate device type. */
	ctx->cb_map = kcalloc(ctx->num_sc, sizeof(*ctx->cb_map), GFP_KERNEL);
	if (!ctx->cb_map)
		goto err;
	for (i = 0; i < ctx->num_sc; i++) {
		if (ctx->sc[i].type >= APU_MDW_DEV_MAX ||
		    ctx->sc[i].vlm_ctx_id >= APU_MDW_SUBCMD_MAX ||
		    ctx->sc[i].boost > APU_MDW_BOOST_MAX ||
		    ctx->sc[i].pack_id >= APU_MDW_SUBCMD_MAX)
			goto err_inval;
	if (apu->mdw.dev_mask &&
	    !(apu->mdw.dev_mask & BIT_ULL(ctx->sc[i].type)) &&
	    ctx->sc[i].type != APUSYS_DEVICE_MDLA &&
	    ctx->sc[i].type != APUSYS_DEVICE_MDLA_RT) {
		dev_warn(apu->dev, "mdw: subcmd %u type %u not in fw mask 0x%llx (forwarding anyway)\n",
			 i, ctx->sc[i].type, apu->mdw.dev_mask);
	}
		if (!ctx->sc[i].num_cmdbufs ||
		    ctx->sc[i].num_cmdbufs > 64)
			goto err_inval;
		total += ctx->sc[i].num_cmdbufs;
		if (total > 256)
			goto err_inval;
		ctx->cbs[i] = kcalloc(ctx->sc[i].num_cmdbufs,
				      sizeof(*ctx->cbs[i]), GFP_KERNEL);
		if (!ctx->cbs[i])
			goto err;
		if (copy_from_user(ctx->cbs[i],
				   u64_to_user_ptr(ctx->sc[i].cmdbufs),
				   ctx->sc[i].num_cmdbufs *
				   sizeof(*ctx->cbs[i])))
			goto err_efault;
	}
	ctx->total_cbs = total;

	ctx->refs = kcalloc(total, sizeof(*ctx->refs), GFP_KERNEL);
	if (!ctx->refs)
		goto err;
	total = 0;
	for (i = 0; i < ctx->num_sc; i++) {
		for (j = 0; j < ctx->sc[i].num_cmdbufs; j++, total++) {
			struct mdw_subcmd_cmdbuf *cb = &ctx->cbs[i][j];
			struct mtk_apu_mdw_mem *mem;
			struct dma_buf *dbuf = NULL;

			mem = mdw_mem_from_handle(apu, cb->handle, &dbuf);
			if (!mem)
				goto err_inval;
			ctx->refs[total].dbuf = dbuf;
			ctx->refs[total].mem = mem;
			/* Logical size: page padding is in mem->alloc_size. */
			if (mem->size != cb->size)
				goto err_inval;
			if (mem->dma_addr > U32_MAX)
				goto err_inval;
		}
	}

	ctx->exec_mem = mdw_mem_from_handle(apu, in->exec.exec_infos,
					    &ctx->exec_dbuf);
	if (!ctx->exec_mem)
		goto err_inval;
	ctx->exec_size = sizeof(struct mdw_cmd_exec_info) +
			 ctx->num_sc * sizeof(struct mdw_subcmd_exec_info);
	/* Logical size: page padding is in exec_mem->alloc_size. */
	if (ctx->exec_mem->size != ctx->exec_size)
		goto err_inval;
	if (ctx->exec_mem->dma_addr > U32_MAX)
		goto err_inval;

	for (i = 0; i < ctx->num_sc; i++) {
		for (j = 0; j < i; j++) {
			u32 a = i * ctx->num_sc + j;
			u32 b = j * ctx->num_sc + i;

			if (i == j)
				continue;
			if (ctx->adj[a] && ctx->adj[b])
				goto err_inval;
		}
		if (ctx->adj[i * ctx->num_sc + i] != 0)
			goto err_inval;
	}
	for (i = 0; i < ctx->num_links; i++) {
		if (ctx->links[i].producer_idx > ctx->num_sc ||
		    ctx->links[i].consumer_idx > ctx->num_sc ||
		    !ctx->links[i].va || !ctx->links[i].x ||
		    !ctx->links[i].y)
			goto err_inval;
	}

	ctx->cmd_id = (u64)atomic64_inc_return(&mdw_cmd_seq);
	ctx->inference_id = (1ULL << 60) |
			    (((u64)(uintptr_t)apu & 0xfffffff) << 32) |
			    (ctx->cmd_id & 0xffffffff);
	return ctx;

err_efault:
	mdw_cmd_ctx_free(ctx);
	return ERR_PTR(-EFAULT);
err_inval:
	mdw_cmd_ctx_free(ctx);
	return ERR_PTR(-EINVAL);
err:
	mdw_cmd_ctx_free(ctx);
	return ERR_PTR(-ENOMEM);
}

static u32 mdw_put_sc_v23(void *base, u32 ofs, struct mdw_subcmd_info *s,
			  u32 start_idx)
{
	struct mdw_rv_msg_sc_v23 *sc = base + ofs;

	memset(sc, 0, sizeof(*sc));
	sc->type = s->type;
	sc->suggest_time = s->suggest_time;
	sc->vlm_usage = s->vlm_usage;
	sc->vlm_ctx_id = s->vlm_ctx_id;
	sc->vlm_force = s->vlm_force;
	sc->boost = s->boost;
	sc->turbo_boost = s->turbo_boost;
	sc->min_boost = s->min_boost;
	sc->max_boost = s->max_boost;
	sc->hse_en = s->hse_en;
	sc->driver_time = s->driver_time;
	sc->ip_time = s->ip_time;
	sc->bw = s->bw;
	sc->pack_id = s->pack_id;
	sc->affinity = s->affinity;
	sc->cmdbuf_start_idx = start_idx;
	sc->num_cmdbufs = s->num_cmdbufs;
	return sizeof(*sc);
}

static u32 mdw_put_sc_v4(void *base, u32 ofs, struct mdw_subcmd_info *s,
			 u32 start_idx)
{
	struct mdw_rv_msg_sc_v4 *sc = base + ofs;

	memset(sc, 0, sizeof(*sc));
	sc->type = s->type;
	sc->suggest_time = s->suggest_time;
	sc->vlm_usage = s->vlm_usage;
	sc->vlm_ctx_id = s->vlm_ctx_id;
	sc->vlm_force = s->vlm_force;
	sc->boost = s->boost;
	sc->turbo_boost = s->turbo_boost;
	sc->min_boost = s->min_boost;
	sc->max_boost = s->max_boost;
	sc->hse_en = s->hse_en;
	sc->driver_time = s->driver_time;
	sc->ip_time = s->ip_time;
	sc->bw = s->bw;
	sc->pack_id = s->pack_id;
	sc->affinity = s->affinity;
	sc->trigger_type = s->trigger_type;
	sc->cmdbuf_start_idx = start_idx;
	sc->num_cmdbufs = s->num_cmdbufs;
	return sizeof(*sc);
}

static int mdw_exec_cmd(struct mtk_apu_dev *apu, struct mdw_cmd_ctx *ctx,
			u32 *ip_time_us, u64 *busy_ns, s32 *sc_ret)
{
	struct mdw_ipi_msg msg, reply;
	u32 cb_size, wire_size, cb_alloc_size, adj_ofs, sc_ofs, cbinfo_ofs;
	u32 ammu_ofs = 0, exec_ofs, link_ofs = 0, ofs, i, j, done = 0;
	u32 start_idx = 0, cb_copy_size = 0, cb_copy_alloc = 0, tbl_ofs = 0;
	bool can_copy = true;
	void *buf = NULL, *cb_buf = NULL, *tbl_buf = NULL;
	dma_addr_t da = 0, cb_da = 0, tbl_da = 0;
	u64 first_dev_va = 0;
	u64 t0, t1;
	int ret;
	u32 version = apu->mdw.rv_version;

	cb_size = version < 2 ? sizeof(struct mdw_rv_msg_cmd_v2) :
		  (version == 3 ? sizeof(struct mdw_rv_msg_cmd_v3) :
		   sizeof(struct mdw_rv_msg_cmd_v4));
	cb_size = mdw_align(cb_size, 16);
	adj_ofs = cb_size;
	cb_size += ctx->num_sc * ctx->num_sc;
	cb_size = mdw_align(cb_size, 16);
	sc_ofs = cb_size;
	cb_size += ctx->num_sc *
		   (version < 2 ? sizeof(struct mdw_rv_msg_sc_v23) :
		    (version == 3 ? sizeof(struct mdw_rv_msg_sc_v23) :
		     sizeof(struct mdw_rv_msg_sc_v4)));
	cb_size = mdw_align(cb_size, 16);
	cbinfo_ofs = cb_size;
	cb_size += ctx->total_cbs * sizeof(struct mdw_rv_msg_cb);
	if (version >= 4) {
		cb_size = mdw_align(cb_size, 16);
		ammu_ofs = cb_size;
		cb_size += sizeof(struct mdw_rv_msg_ammu);
	}
	exec_ofs = cb_size;
	cb_size += ctx->exec_size;
	if (version >= 3 && ctx->num_links) {
		link_ofs = cb_size;
		cb_size += ctx->num_links * sizeof(struct mdw_rv_sc_link);
	}
	wire_size = cb_size;
	cb_alloc_size = PAGE_ALIGN(wire_size);

	if (version >= 4) {
		u64 off = 0;
		u32 idx = 0;

		for (i = 0; i < ctx->num_sc; i++) {
			for (j = 0; j < ctx->sc[i].num_cmdbufs; j++, idx++) {
				struct mdw_cb_ref *ref = &ctx->refs[idx];
				struct mdw_subcmd_cmdbuf *cb = &ctx->cbs[i][j];
				u32 align = cb->align ? cb->align : 16;

				if (!is_power_of_2(align) || align > SZ_1M ||
				    !cb->size) {
					dev_warn(apu->dev,
						 "mdw: invalid cmdbuf align=%u size=%u\n",
						 cb->align, cb->size);
					return -EINVAL;
				}
				if (off + align > U32_MAX ||
				    off + align + cb->size > U32_MAX)
					return -EINVAL;
				off = mdw_align((u32)off, align);
				ref->copy_ofs = (u32)off;
				off += cb->size;
				if (!ref->mem->vaddr)
					can_copy = false;
			}
		}
		if (off + 16 > U32_MAX)
			return -EINVAL;
		tbl_ofs = mdw_align((u32)off, 16);
		if (tbl_ofs + sizeof(struct ammu_stable_info) > U32_MAX)
			return -EINVAL;
		cb_copy_size = tbl_ofs + sizeof(struct ammu_stable_info);
		cb_copy_alloc = PAGE_ALIGN(cb_copy_size);
	}

	buf = dma_alloc_coherent(apu->dev, cb_alloc_size, &da, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memset(buf, 0, cb_alloc_size);
	if (da > U32_MAX || (u64)da + cb_alloc_size - 1 > U32_MAX) {
		ret = -ERANGE;
		dev_err(apu->dev,
			"mdw: command buffer 0x%llx above 32-bit\n", (u64)da);
		goto out_free;
	}

	if (version >= 4 && can_copy) {
		cb_buf = dma_alloc_coherent(apu->dev, cb_copy_alloc,
					    &cb_da, GFP_KERNEL);
		if (!cb_buf) {
			ret = -ENOMEM;
			goto out_free;
		}
		memset(cb_buf, 0, cb_copy_alloc);
		if (cb_da > U32_MAX ||
		    (u64)cb_da + cb_copy_alloc - 1 > U32_MAX) {
			ret = -ERANGE;
			dev_err(apu->dev,
				"mdw: cmdbuf copy 0x%llx above 32-bit\n",
				(u64)cb_da);
			goto out_free;
		}
	} else if (version >= 4) {
		tbl_buf = dma_alloc_coherent(apu->dev, PAGE_SIZE, &tbl_da,
					     GFP_KERNEL);
		if (!tbl_buf) {
			ret = -ENOMEM;
			goto out_free;
		}
		memset(tbl_buf, 0, PAGE_SIZE);
		if (tbl_da > U32_MAX ||
		    (u64)tbl_da + PAGE_SIZE - 1 > U32_MAX) {
			ret = -ERANGE;
			goto out_free;
		}
	}

	if (version >= 4) {
		struct mdw_rv_msg_cmd_v4 *c = buf;

		c->session_id = (u64)(uintptr_t)apu;
		c->cmd_id = ctx->cmd_id;
		c->inference_id = ctx->inference_id;
		c->pid = task_pid_nr(current);
		c->tgid = task_tgid_nr(current);
		c->priority = ctx->in.exec.priority;
		c->hardlimit = ctx->in.exec.hardlimit;
		c->softlimit = ctx->in.exec.softlimit;
		c->fastmem_ms = ctx->in.exec.fastmem_ms;
		c->power_plcy = ctx->in.exec.power_plcy;
		c->power_dtime = ctx->in.exec.power_dtime;
		c->power_etime = ctx->in.exec.power_etime;
		c->app_type = ctx->in.exec.app_type;
		c->num_subcmds = ctx->num_sc;
		c->subcmds_offset = sc_ofs;
		c->num_cmdbufs = ctx->total_cbs;
		c->cmdbuf_infos_offset = cbinfo_ofs;
		c->apummu_tbl_infos_offset = ammu_ofs;
		c->adj_matrix_offset = adj_ofs;
		c->exec_infos_offset = exec_ofs;
		c->num_links = ctx->num_links;
		c->link_offset = link_ofs;
		c->inference_ms = ctx->in.exec.inference_ms;
		c->tolerance_ms = ctx->in.exec.tolerance_ms;
	} else if (version == 3) {
		struct mdw_rv_msg_cmd_v3 *c = buf;

		c->session_id = (u64)(uintptr_t)apu;
		c->cmd_id = ctx->cmd_id;
		c->pid = task_pid_nr(current);
		c->tgid = task_tgid_nr(current);
		c->priority = ctx->in.exec.priority;
		c->hardlimit = ctx->in.exec.hardlimit;
		c->softlimit = ctx->in.exec.softlimit;
		c->fastmem_ms = ctx->in.exec.fastmem_ms;
		c->power_plcy = ctx->in.exec.power_plcy;
		c->power_dtime = ctx->in.exec.power_dtime;
		c->app_type = ctx->in.exec.app_type;
		c->num_subcmds = ctx->num_sc;
		c->subcmds_offset = sc_ofs;
		c->num_cmdbufs = ctx->total_cbs;
		c->cmdbuf_infos_offset = cbinfo_ofs;
		c->adj_matrix_offset = adj_ofs;
		c->exec_infos_offset = exec_ofs;
		c->num_links = ctx->num_links;
		c->link_offset = link_ofs;
	} else {
		struct mdw_rv_msg_cmd_v2 *c = buf;

		c->session_id = (u64)(uintptr_t)apu;
		c->cmd_id = ctx->cmd_id;
		c->pid = task_pid_nr(current);
		c->tgid = task_tgid_nr(current);
		c->priority = ctx->in.exec.priority;
		c->hardlimit = ctx->in.exec.hardlimit;
		c->softlimit = ctx->in.exec.softlimit;
		c->power_save = ctx->in.exec.power_save;
		c->power_plcy = ctx->in.exec.power_plcy;
		c->power_dtime = ctx->in.exec.power_dtime;
		c->app_type = ctx->in.exec.app_type;
		c->num_subcmds = ctx->num_sc;
		c->subcmds_offset = sc_ofs;
		c->num_cmdbufs = ctx->total_cbs;
		c->cmdbuf_infos_offset = cbinfo_ofs;
		c->adj_matrix_offset = adj_ofs;
		c->exec_infos_offset = exec_ofs;
	}

	memcpy(buf + adj_ofs, ctx->adj, ctx->num_sc * ctx->num_sc);

	ofs = sc_ofs;

	for (i = 0; i < ctx->num_sc; i++) {
		if (version >= 4)
			ofs += mdw_put_sc_v4(buf, ofs, &ctx->sc[i],
					     start_idx);
		else
			ofs += mdw_put_sc_v23(buf, ofs, &ctx->sc[i],
					      start_idx);
		for (j = 0; j < ctx->sc[i].num_cmdbufs; j++) {
			struct mdw_cb_ref *ref = &ctx->refs[start_idx + j];
			struct mdw_rv_msg_cb *cbi =
				(void *)(buf + cbinfo_ofs +
					 (start_idx + j) * sizeof(*cbi));

			cbi->size = ctx->cbs[i][j].size;
			if (version >= 4 && cb_buf) {
				if (ctx->cbs[i][j].direction != MDW_CB_OUT)
					memcpy(cb_buf + ref->copy_ofs,
					       ref->mem->vaddr,
					       ctx->cbs[i][j].size);
				cbi->device_va = (u32)cb_da + ref->copy_ofs;
			} else {
				cbi->device_va = ref->mem->device_va ?
						 ref->mem->device_va :
						 (u64)ref->mem->dma_addr;
			}
			if (!first_dev_va)
				first_dev_va = cbi->device_va;
		}
		start_idx += ctx->sc[i].num_cmdbufs;
	}

	if (version >= 4) {
		struct mdw_rv_msg_ammu *amu = buf + ammu_ofs;
		struct ammu_stable_info tbl;

		if (cb_buf) {
			mdw_tbl_update_and_snapshot(apu, da, cb_alloc_size,
						    cb_da, cb_copy_alloc, &tbl);
			memcpy(cb_buf + tbl_ofs, &tbl, sizeof(tbl));
			amu->cb_head_device_va = (u32)cb_da;
			amu->table_head_device_va = (u32)cb_da + tbl_ofs;
			amu->table_size = sizeof(tbl);
		} else {
			/*
			 * Cmdbufs without a kernel CPU mapping (e.g. the
			 * /dev/mdlactl single-subcmd helper): keep direct device
			 * VAs and pass the 20-byte stable table in its own
			 * coherent buffer.
			 */
			mdw_tbl_update_and_snapshot(apu, da, cb_alloc_size,
						    tbl_da, PAGE_SIZE, &tbl);
			memcpy(tbl_buf, &tbl, sizeof(tbl));
			amu->cb_head_device_va = (u32)first_dev_va;
			amu->table_head_device_va = (u32)tbl_da;
			amu->table_size = sizeof(tbl);
			dev_warn_ratelimited(apu->dev,
				"mdw: unbacked cmdbuf; using direct VAs + separate APUMMU table\n");
		}
	}

	/* Exec info buffer starts zeroed; firmware fills it in place. */
	memset(buf + exec_ofs, 0, ctx->exec_size);

	if (version >= 3 && ctx->num_links) {
		struct mdw_rv_sc_link *l = buf + link_ofs;

		for (i = 0; i < ctx->num_links; i++) {
			l[i].producer_idx = ctx->links[i].producer_idx;
			l[i].consumer_idx = ctx->links[i].consumer_idx;
			l[i].vid = ctx->links[i].vid;
			l[i].va = ctx->links[i].va;
			l[i].x = ctx->links[i].x;
			l[i].y = ctx->links[i].y;
		}
	}

	t0 = sched_clock();
	memset(&msg, 0, sizeof(msg));
	msg.id = MDW_IPI_APU_CMD;
	msg.c.start_ts_ns = t0;
	msg.c.iova = (u64)da;
	msg.c.size = wire_size;

	ret = mdw_send_sync(apu, &msg, &reply, MDW_CMD_IPI_TIMEOUT_MS);
	t1 = sched_clock();
	if (ret)
		goto out_free;
	if (reply.id != MDW_IPI_APU_CMD) {
		ret = -EPROTO;
		goto out_free;
	}
	ret = mdw_status_to_errno(reply.ret);

	/* Copy exec info back to the user's mapped/inspectable buffer. */
	memcpy(ctx->exec_mem->vaddr, buf + exec_ofs, ctx->exec_size);
	if (version >= 4) {
		struct mdw_rv_msg_cmd_v4 *c = buf;

		done = c->cmd_done;
	}
	{
		struct mdw_cmd_exec_info *ei = ctx->exec_mem->vaddr;

		if (!ret && ei->sc_rets)
			ret = -EIO;
		if (sc_ret)
			*sc_ret = (s32)ei->ret;
	}
	if (!ret && version >= 4 && cb_buf) {
		u32 idx = 0;

		for (i = 0; i < ctx->num_sc; i++) {
			for (j = 0; j < ctx->sc[i].num_cmdbufs; j++, idx++) {
				struct mdw_cb_ref *ref = &ctx->refs[idx];

				if (ctx->cbs[i][j].direction == MDW_CB_IN)
					continue;
				memcpy(ref->mem->vaddr,
				       cb_buf + ref->copy_ofs,
				       ctx->cbs[i][j].size);
			}
		}
	}
	if (ip_time_us)
		*ip_time_us = (u32)((t1 - t0) / 1000);
	if (busy_ns)
		*busy_ns = t1 - t0;

	dev_dbg(apu->dev,
		"mdw cmd 0x%llx ret=%d status=%u sc_rets=0x%llx done=%u t=%llu us\n",
		ctx->cmd_id, ret, reply.ret,
		((struct mdw_cmd_exec_info *)ctx->exec_mem->vaddr)->sc_rets,
		done, (t1 - t0) / 1000);

out_free:
	if (tbl_buf)
		dma_free_coherent(apu->dev, PAGE_SIZE, tbl_buf, tbl_da);
	if (cb_buf)
		dma_free_coherent(apu->dev, cb_copy_alloc, cb_buf, cb_da);
	if (buf)
		dma_free_coherent(apu->dev, cb_alloc_size, buf, da);
	return ret;
}

/* ===== dma-fence / sync_file support ===== */

struct mdw_fence {
	struct dma_fence base;
	/* protects dma_fence base signaling */
	spinlock_t lock;
};

static const char *mdw_fence_get_driver_name(struct dma_fence *fence)
{
	return MDW_NAME;
}

static const char *mdw_fence_get_timeline_name(struct dma_fence *fence)
{
	return "cmd";
}

static void mdw_fence_release(struct dma_fence *fence)
{
	struct mdw_fence *f = container_of(fence, struct mdw_fence, base);

	kfree(f);
}

static const struct dma_fence_ops mdw_fence_ops = {
	.get_driver_name = mdw_fence_get_driver_name,
	.get_timeline_name = mdw_fence_get_timeline_name,
	.release = mdw_fence_release,
};

static int mdw_create_fence_fd(struct mtk_apu_dev *apu, int err)
{
	struct mdw_fence *f;
	struct sync_file *sf;
	int fd;

	f = kzalloc_obj(*f);
	if (!f)
		return -ENOMEM;
	spin_lock_init(&f->lock);
	dma_fence_init(&f->base, &mdw_fence_ops, &f->lock, mdw_fence_ctx,
		       (unsigned int)atomic_inc_return(&mdw_fence_seq));
	if (err)
		dma_fence_set_error(&f->base, err);
	dma_fence_signal(&f->base);

	fd = get_unused_fd_flags(O_CLOEXEC);
	if (fd < 0) {
		dma_fence_put(&f->base);
		return fd;
	}
	sf = sync_file_create(&f->base);
	if (!sf) {
		dma_fence_put(&f->base);
		put_unused_fd(fd);
		return -ENOMEM;
	}
	fd_install(fd, sf->file);
	dma_fence_put(&f->base);
	return fd;
}

static int mdw_wait_input_fence(u64 fence_fd)
{
	struct dma_fence *wf;
	int ret;

	if (!fence_fd || (s64)fence_fd < 0)
		return 0;
	if (fence_fd > INT_MAX)
		return -EINVAL;
	wf = sync_file_get_fence((int)fence_fd);
	if (!wf)
		return 0;
	ret = dma_fence_wait(wf, true);
	dma_fence_put(wf);
	return ret;
}

static long mdw_cmd_ioctl(struct mtk_apu_dev *apu, void __user *uarg)
{
	union mdw_cmd_args args;
	struct mdw_cmd_in in;
	struct mdw_cmd_ctx *ctx;
	u32 ip_time = 0;
	u64 busy_ns = 0;
	s32 sc_ret = 0;
	int ret, fence_fd;

	if (copy_from_user(&args, uarg, sizeof(args)))
		return -EFAULT;
	in = args.in;

	if (in.op == MDW_CMD_IOCTL_DEL) {
		if (in.id <= 0)
			return -EINVAL;
		memset(&args, 0, sizeof(args));
		if (copy_to_user(uarg, &args, sizeof(args)))
			return -EFAULT;
		return 0;
	}
	if (in.op != MDW_CMD_IOCTL_RUN &&
	    in.op != MDW_CMD_IOCTL_RUN_STALE &&
	    in.op != MDW_CMD_IOCTL_ENQ)
		return -EINVAL;

	if (!READ_ONCE(apu->mdw.handshake_done))
		return -EAGAIN;

	ret = mdw_wait_input_fence(in.exec.fence);
	if (ret)
		return ret;

	ctx = mdw_cmd_ctx_alloc(apu, &in);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = mdw_exec_cmd(apu, ctx, &ip_time, &busy_ns, &sc_ret);
	fence_fd = mdw_create_fence_fd(apu, ret);
	if (fence_fd < 0) {
		mdw_cmd_ctx_free(ctx);
		return fence_fd;
	}

	memset(&args, 0, sizeof(args));
	args.out.exec.id = ctx->cmd_id;
	args.out.exec.fence = fence_fd;
	args.out.exec.cmd_done_usr = ret ? 0 : 1;
	dev_dbg(apu->dev,
		"mdw cmd 0x%llx ret=%d id=%llu fence=%d ip=%u us busy=%llu ns\n",
		ctx->cmd_id, ret, ctx->cmd_id, fence_fd, ip_time, busy_ns);
	if (copy_to_user(uarg, &args, sizeof(args))) {
		close_fd(fence_fd);
		mdw_cmd_ctx_free(ctx);
		return -EFAULT;
	}
	mdw_cmd_ctx_free(ctx);
	/* Firmware status is delivered through the sync_file fence. */
	return 0;
}

static long mdw_util_ioctl(struct mtk_apu_dev *apu, void __user *uarg)
{
	union mdw_util_args args;

	if (copy_from_user(&args, uarg, sizeof(args)))
		return -EFAULT;
	switch (args.in.op) {
	case MDW_UTIL_IOCTL_INFO:
		if (args.in.info.type != MDW_UTIL_INFO_POWERPOLICY)
			return -EINVAL;
		return 0;
	case MDW_UTIL_IOCTL_SETPOWER:
		return -EINVAL;
	case MDW_UTIL_IOCTL_UCMD:
		return -EINVAL;
	default:
		return -EINVAL;
	}
}

/* Called from the /dev/apusys ioctl dispatcher for APUSYS_MAGICNO 'A'. */
long mtk_apu_mdw_ioctl(struct mtk_apu_dev *apu, unsigned int cmd,
		       unsigned long arg)
{
	void __user *uarg = (void __user *)arg;

	if (_IOC_TYPE(cmd) != APUSYS_MAGICNO)
		return -ENOTTY;

	switch (cmd) {
	case APU_MDW_IOCTL_HANDSHAKE:
		return mdw_hs_ioctl(apu, uarg);
	case APU_MDW_IOCTL_MEM:
		return mtk_apu_mdw_mem_ioctl(apu, uarg);
	case APU_MDW_IOCTL_CMD:
		return mdw_cmd_ioctl(apu, uarg);
	case APU_MDW_IOCTL_UTIL:
		return mdw_util_ioctl(apu, uarg);
	default:
		return -ENOTTY;
	}
}

/*
 * Single MDLA subcommand submission helper used by /dev/mdlactl
 * IOCTL_RUN_CMD_SYNC on the MT6878 micro-P/RV platform.
 */
int mtk_apu_mdw_run_single(struct mtk_apu_dev *apu, u32 dev_type,
			   u64 device_va, u32 size, u32 priority, u32 boost,
			   u32 *cmd_id, u64 *busy_ns, s32 *sc_ret)
{
	struct mdw_subcmd_info sc = {};
	struct mdw_subcmd_cmdbuf cb = {};
	struct mtk_apu_mdw_mem cmem = {
		.apu = apu,
		.dma_addr = device_va,
		.size = size,
		.alloc_size = size,
		.device_va = device_va,
		.type = MDW_MEM_TYPE_MAIN,
	};
	struct mdw_cb_ref ref = {
		.mem = &cmem,
	};
	struct mtk_apu_mdw_mem exec_mem = {
		.apu = apu,
	};
	struct mdw_cmd_ctx ctx = {};
	struct mdw_cmd_exec_info *ei;
	u8 adj = 0;
	u32 exec_size = sizeof(struct mdw_cmd_exec_info) +
			sizeof(struct mdw_subcmd_exec_info);
	u32 ip_time = 0;
	int ret;

	if (!READ_ONCE(apu->mdw.handshake_done))
		return -EAGAIN;
	if (!device_va || device_va > U32_MAX || !size ||
	    priority >= APU_MDW_PRIORITY_MAX)
		return -EINVAL;

	exec_mem.size = exec_size;
	exec_mem.alloc_size = exec_size;
	exec_mem.vaddr = dma_alloc_coherent(apu->dev, exec_size,
					    &exec_mem.dma_addr, GFP_KERNEL);
	if (!exec_mem.vaddr)
		return -ENOMEM;
	memset(exec_mem.vaddr, 0, exec_size);

	sc.type = dev_type;
	sc.boost = boost;
	sc.num_cmdbufs = 1;
	cb.size = size;

	ctx.apu = apu;
	ctx.in.exec.priority = priority;
	ctx.in.exec.num_subcmds = 1;
	ctx.num_sc = 1;
	ctx.total_cbs = 1;
	ctx.exec_size = exec_size;
	ctx.sc = &sc;
	ctx.adj = &adj;
	ctx.cbs[0] = &cb;
	ctx.refs = &ref;
	ctx.exec_mem = &exec_mem;
	ctx.cmd_id = (u64)atomic64_inc_return(&mdw_cmd_seq);
	ctx.inference_id = (1ULL << 60) |
			   (((u64)(uintptr_t)apu & 0xfffffff) << 32) |
			   (ctx.cmd_id & 0xffffffff);

	ret = mdw_exec_cmd(apu, &ctx, &ip_time, busy_ns, sc_ret);
	ei = exec_mem.vaddr;
	if (cmd_id)
		*cmd_id = (u32)ctx.cmd_id;
	if (!ret && ei->sc_rets)
		ret = -EIO;
	if (sc_ret)
		*sc_ret = (s32)ei->ret;

	dma_free_coherent(apu->dev, exec_size, exec_mem.vaddr,
			  exec_mem.dma_addr);
	return ret;
}

/* ===== rpmsg binding ===== */

/* Optional apu-apummu-rpmsg HANDSHAKE client (cmd=0, option=GET). */
static DECLARE_COMPLETION(apummu_hs_comp);
static DEFINE_SPINLOCK(apummu_reply_lock);
static struct apummu_msg apummu_reply;
static bool apummu_reply_valid;
static struct rpmsg_device *apummu_rpdev;
static struct work_struct apummu_hs_work;

#define APUMMU_REMOTE_TIMEOUT_MS	11000

static int mdw_apummu_rpmsg_cb(struct rpmsg_device *rpdev, void *data, int len,
			      void *priv, u32 src)
{
	struct mtk_apu_dev *apu = g_mdw_apu;

	spin_lock(&apummu_reply_lock);
	if (len == sizeof(struct apummu_msg)) {
		memcpy(&apummu_reply, data, sizeof(apummu_reply));
		apummu_reply_valid = true;
	} else {
		apummu_reply_valid = false;
	}
	spin_unlock(&apummu_reply_lock);

	if (len != sizeof(struct apummu_msg) && apu)
		dev_warn_ratelimited(apu->dev,
				     "apu-apummu short reply %d bytes\n", len);
	complete(&apummu_hs_comp);

	/* Power-off hint matching vendor apummu_remote_rx_cb(). */
	if (rpdev && rpdev->ept)
		rpmsg_sendto(rpdev->ept, NULL, 0, 1);
	return 0;
}

static void mdw_apummu_hs_work(struct work_struct *work)
{
	struct mtk_apu_dev *apu = g_mdw_apu;
	struct rpmsg_endpoint *ept;
	struct apummu_msg req = { .cmd = 0, .option = 0, .ack = 0, .sn = 1 };
	struct apummu_msg reply;
	bool valid;
	int ret, i;

	if (!apu || !READ_ONCE(apu->mdw.apummu_ready))
		return;
	ept = apummu_rpdev ? apummu_rpdev->ept : NULL;
	if (!ept)
		return;

	spin_lock(&apummu_reply_lock);
	apummu_reply_valid = false;
	spin_unlock(&apummu_reply_lock);
	reinit_completion(&apummu_hs_comp);
	if (!READ_ONCE(apu->mdw.apummu_ready))
		return;

	ret = rpmsg_sendto(ept, NULL, 1, 0);
	if (ret && ret != -EOPNOTSUPP) {
		dev_warn(apu->dev,
			 "apu-apummu power-on hint failed: %d\n", ret);
		goto fail;
	}

	for (i = 0; i < 20; i++) {
		ret = rpmsg_send(ept, &req, sizeof(req));
		if (ret != -EBUSY && ret != -EAGAIN)
			break;
		usleep_range(10000, 11000);
	}
	if (ret) {
		dev_warn(apu->dev, "apu-apummu handshake send failed: %d\n",
			 ret);
		rpmsg_sendto(ept, NULL, 0, 1);
		goto fail;
	}

	if (!wait_for_completion_timeout(&apummu_hs_comp,
					 msecs_to_jiffies(APUMMU_REMOTE_TIMEOUT_MS))) {
		dev_info(apu->dev,
			 "apu-apummu handshake timeout; continuing without remote params\n");
		rpmsg_sendto(ept, NULL, 0, 1);
		goto fail;
	}

	if (!READ_ONCE(apu->mdw.apummu_ready))
		return;

	spin_lock(&apummu_reply_lock);
	reply = apummu_reply;
	valid = apummu_reply_valid;
	spin_unlock(&apummu_reply_lock);
	if (!valid || reply.ack != 0) {
		dev_warn(apu->dev,
			 "apu-apummu handshake bad reply (valid=%d ack=%u)\n",
			 valid, reply.ack);
		goto fail;
	}

	/*
	 * TODO: feed these remote APUMMU limits into VLM/SLB/default-IOVA
	 * setup once that allocator exists; today they are debugfs-only and
	 * MDW MAIN commands use the in-band 20-byte stable_info table.
	 */
	apu->mdw.apummu_dram_max = reply.data[0];
	apu->mdw.apummu_vlm_addr = reply.data[1];
	apu->mdw.apummu_vlm_size = reply.data[2];
	apu->mdw.apummu_slb_base = reply.data[3];
	apu->mdw.apummu_slb_ext = reply.data[4];
	apu->mdw.apummu_slb_size = reply.data[5];
	WRITE_ONCE(apu->mdw.apummu_hs_done, true);
	dev_info(apu->dev,
		 "apu-apummu handshake: dram_max=%u vlm=0x%x/0x%x slb=0x%x/0x%x/0x%x\n",
		 apu->mdw.apummu_dram_max, apu->mdw.apummu_vlm_addr,
		 apu->mdw.apummu_vlm_size, apu->mdw.apummu_slb_base,
		 apu->mdw.apummu_slb_ext, apu->mdw.apummu_slb_size);
	return;

fail:
	if (apu)
		WRITE_ONCE(apu->mdw.apummu_hs_failed, true);
}

static int mdw_apummu_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct mtk_apu_dev *apu = g_mdw_apu;

	dev_info(&rpdev->dev, "apu-apummu rpmsg channel %s src=0x%x\n",
		 rpdev->id.name, rpdev->src);
	if (!apu)
		return -EPROBE_DEFER;
	apummu_rpdev = rpdev;
	apu->mdw.apummu_hs_done = false;
	apu->mdw.apummu_hs_failed = false;
	WRITE_ONCE(apu->mdw.apummu_ready, true);
	schedule_work(&apummu_hs_work);
	return 0;
}

static void mdw_apummu_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct mtk_apu_dev *apu = g_mdw_apu;

	if (apummu_rpdev == rpdev)
		apummu_rpdev = NULL;
	if (apu)
		WRITE_ONCE(apu->mdw.apummu_ready, false);
	complete_all(&apummu_hs_comp);
	cancel_work_sync(&apummu_hs_work);
}

static const struct rpmsg_device_id mtk_apummu_id_table[] = {
	{ .name = "apu-apummu-rpmsg" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, mtk_apummu_id_table);

static const struct of_device_id mtk_apummu_of_match[] = {
	{ .compatible = "mediatek,apu-apummu-rpmsg" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_apummu_of_match);

static struct rpmsg_driver mtk_apummu_rpmsg_driver = {
	.drv = {
		.name = "apu-apummu-rpmsg",
		.of_match_table = mtk_apummu_of_match,
	},
	.id_table = mtk_apummu_id_table,
	.probe = mdw_apummu_rpmsg_probe,
	.remove = mdw_apummu_rpmsg_remove,
	.callback = mdw_apummu_rpmsg_cb,
};

static int mtk_mdw_rpmsg_probe(struct rpmsg_device *rpdev)
{
	struct mtk_apu_dev *apu = g_mdw_apu;
	struct rpmsg_channel_info chinfo = {};
	struct rpmsg_endpoint *ept;

	if (!apu)
		return -EPROBE_DEFER;

	dev_info(&rpdev->dev, "mdw rpmsg channel %s src=0x%x\n",
		 rpdev->id.name, rpdev->src);

	strscpy(chinfo.name, rpdev->id.name, RPMSG_NAME_SIZE);
	chinfo.src = rpdev->src;
	chinfo.dst = RPMSG_ADDR_ANY;
	ept = rpmsg_create_ept(rpdev, mdw_rpmsg_cb, apu, chinfo);
	if (!ept) {
		dev_err(&rpdev->dev, "mdw: failed to create ept\n");
		return -ENODEV;
	}

	mutex_lock(&apu->mdw.msg_lock);
	apu->mdw.rpdev = rpdev;
	apu->mdw.ept = ept;
	apu->mdw.handshake_done = false;
	apu->mdw.handshake_failed = false;
	WRITE_ONCE(apu->mdw.ready, true);
	reinit_completion(&apu->mdw.init_done);
	mutex_unlock(&apu->mdw.msg_lock);

	/* Handshake on the workqueue so probe does not block firmware boot. */
	queue_work(mdw_wq, &apu->mdw.init_work);
	return 0;
}

static void mtk_mdw_rpmsg_remove(struct rpmsg_device *rpdev)
{
	struct mtk_apu_dev *apu = g_mdw_apu;

	if (!apu)
		return;
	if (apu->mdw.rpdev != rpdev)
		return;
	cancel_work_sync(&apu->mdw.init_work);
	mutex_lock(&apu->mdw.msg_lock);
	WRITE_ONCE(apu->mdw.ready, false);
	apu->mdw.handshake_done = false;
	if (apu->mdw.ept) {
		rpmsg_destroy_ept(apu->mdw.ept);
		apu->mdw.ept = NULL;
	}
	apu->mdw.rpdev = NULL;
	mutex_unlock(&apu->mdw.msg_lock);
}

static const struct rpmsg_device_id mtk_mdw_id_table[] = {
	{ .name = "apu-mdw-rpmsg" },
	{ .name = "apu-mdw" },
	{ }
};
MODULE_DEVICE_TABLE(rpmsg, mtk_mdw_id_table);

static const struct of_device_id mtk_mdw_of_match[] = {
	{ .compatible = "mediatek,apu-mdw-rpmsg" },
	{ .compatible = "mediatek,apu-mdw-rpmsg-v2" },
	{ .compatible = "mediatek,apu-mdw-rpmsg-v3" },
	{ .compatible = "mediatek,apu-mdw-rpmsg-v4" },
	{ .compatible = "mediatek,apu-mdw-rpmsg-v5" },
	{ }
};
MODULE_DEVICE_TABLE(of, mtk_mdw_of_match);

static struct rpmsg_driver mtk_mdw_rpmsg_driver = {
	.drv = {
		.name = "apu-mdw-rpmsg",
		.of_match_table = mtk_mdw_of_match,
	},
	.id_table = mtk_mdw_id_table,
	.probe = mtk_mdw_rpmsg_probe,
	.remove = mtk_mdw_rpmsg_remove,
	.callback = mdw_rpmsg_cb,
};

int mtk_apu_mdw_rpmsg_register(void)
{
	int ret;

	if (!mdw_wq)
		mdw_wq = alloc_ordered_workqueue("apu-mdw", WQ_MEM_RECLAIM);
	if (!mdw_wq)
		return -ENOMEM;
	INIT_WORK(&apummu_hs_work, mdw_apummu_hs_work);
	ret = register_rpmsg_driver(&mtk_mdw_rpmsg_driver);
	if (ret)
		goto err_wq;
	ret = register_rpmsg_driver(&mtk_apummu_rpmsg_driver);
	if (ret) {
		unregister_rpmsg_driver(&mtk_mdw_rpmsg_driver);
		goto err_wq;
	}
	return 0;

err_wq:
	destroy_workqueue(mdw_wq);
	mdw_wq = NULL;
	return ret;
}

void mtk_apu_mdw_rpmsg_unregister(void)
{
	unregister_rpmsg_driver(&mtk_apummu_rpmsg_driver);
	if (g_mdw_apu)
		WRITE_ONCE(g_mdw_apu->mdw.apummu_ready, false);
	complete_all(&apummu_hs_comp);
	cancel_work_sync(&apummu_hs_work);
	unregister_rpmsg_driver(&mtk_mdw_rpmsg_driver);
	if (mdw_wq)
		destroy_workqueue(mdw_wq);
	mdw_wq = NULL;
}

int mtk_apu_mdw_init(struct mtk_apu_dev *apu)
{
	memset(&apu->mdw, 0, sizeof(apu->mdw));
	INIT_LIST_HEAD(&apu->mdw.pending);
	INIT_LIST_HEAD(&apu->mdw.mems);
	spin_lock_init(&apu->mdw.pending_lock);
	spin_lock_init(&apu->mdw.apummu_lock);
	mutex_init(&apu->mdw.msg_lock);
	mutex_init(&apu->mdw.mem_lock);
	init_completion(&apu->mdw.init_done);
	INIT_WORK(&apu->mdw.init_work, mdw_init_work);
	INIT_WORK(&apummu_hs_work, mdw_apummu_hs_work);
	atomic64_set(&mdw_sync_seq, 1);
	atomic64_set(&mdw_cmd_seq, 1);
	mdw_fence_ctx = dma_fence_context_alloc(1);
	g_mdw_apu = apu;
	if (!mdw_apuext_registered) {
		int ret = misc_register(&mdw_apuext_misc);

		if (ret)
			dev_warn(apu->dev, "failed to register /dev/apuext: %d\n",
				 ret);
		else
			mdw_apuext_registered = true;
	}
	return 0;
}

void mtk_apu_mdw_remove(struct mtk_apu_dev *apu)
{
	if (g_mdw_apu == apu) {
		WRITE_ONCE(apu->mdw.apummu_ready, false);
		complete_all(&apummu_hs_comp);
		cancel_work_sync(&apummu_hs_work);
		g_mdw_apu = NULL;
	}
	if (mdw_apuext_registered) {
		misc_deregister(&mdw_apuext_misc);
		mdw_apuext_registered = false;
	}
	cancel_work_sync(&apu->mdw.init_work);
	mutex_lock(&apu->mdw.msg_lock);
	WRITE_ONCE(apu->mdw.ready, false);
	if (apu->mdw.ept) {
		rpmsg_destroy_ept(apu->mdw.ept);
		apu->mdw.ept = NULL;
	}
	apu->mdw.rpdev = NULL;
	mutex_unlock(&apu->mdw.msg_lock);

	mutex_lock(&apu->mdw.mem_lock);
	while (!list_empty(&apu->mdw.mems)) {
		struct mtk_apu_mdw_mem *mem;

		mem = list_first_entry(&apu->mdw.mems,
				       struct mtk_apu_mdw_mem, node);
		list_del(&mem->node);
		/* Any still-open dma-buf fd must not touch freed memory. */
		mem->dbuf->priv = NULL;
		dma_free_coherent(apu->dev, mem->alloc_size, mem->vaddr,
				  mem->dma_addr);
		kfree(mem);
	}
	mutex_unlock(&apu->mdw.mem_lock);
	if (apu->mdw.stat_buf) {
		dma_free_coherent(apu->dev, sizeof(struct mdw_stat),
				  apu->mdw.stat_buf, apu->mdw.stat_da);
		apu->mdw.stat_buf = NULL;
	}
}

bool mtk_apu_mdw_ready(struct mtk_apu_dev *apu)
{
	return READ_ONCE(apu->mdw.ready) &&
	       READ_ONCE(apu->mdw.handshake_done);
}
