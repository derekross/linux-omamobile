// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6878 APU firmware validation interface for apusys.img.
 *
 * The image is loaded by the stock LK/ATF into an mblock (inner magic
 * 0x58901690, 7-segment chain, verified in the oulu RE reports); it is never
 * committed or redistributed. This file only parses/validates a user-staged
 * copy (e.g. /lib/firmware/mediatek/apusys.img) for diagnostics; it does not
 * upload segments to the coprocessor.
 */
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "mtk-apu.h"

#define APU_FW_SEG_MAGIC	0x58901690
#define APU_FW_SEG_HDR_LEN	24
#define APU_FW_MAX_SEGMENTS	8

int mtk_apu_fw_validate(struct mtk_apu_fw_info *info, const u8 *buf,
			size_t len)
{
	size_t off = 0;
	u32 i = 0;

	memset(info->segs, 0, sizeof(info->segs));
	info->size = len;
	info->segments = 0;
	info->magic = 0;
	info->valid = false;

	if (len < APU_FW_SEG_HDR_LEN)
		return -EINVAL;

	while (off < len) {
		u32 magic, hdr_len, payload_len, align, id, extra;
		size_t next;

		if (len - off < APU_FW_SEG_HDR_LEN)
			return -EINVAL;
		magic = get_unaligned_le32(buf + off);
		hdr_len = get_unaligned_le32(buf + off + 4);
		payload_len = get_unaligned_le32(buf + off + 8);
		align = get_unaligned_le32(buf + off + 12);
		id = get_unaligned_le32(buf + off + 16);
		extra = get_unaligned_le32(buf + off + 20);

		if (magic != APU_FW_SEG_MAGIC)
			return -EINVAL;
		if (i == 0)
			info->magic = magic;
		if (hdr_len < APU_FW_SEG_HDR_LEN || hdr_len > 0x10000)
			return -EINVAL;
		if (payload_len > len - off - hdr_len)
			return -EINVAL;
		if (i >= APU_FW_MAX_SEGMENTS)
			return -E2BIG;

		info->segs[i].id = id;
		info->segs[i].hdr_len = hdr_len;
		info->segs[i].payload_len = payload_len;
		info->segs[i].align = align;
		info->segs[i].extra = extra;
		info->segs[i].offset = (u32)off;

		next = off + hdr_len + payload_len;
		if (next <= off)
			return -EINVAL;
		off = next;
		i++;
	}

	info->segments = i;
	info->valid = (off == len && i > 0);
	return info->valid ? 0 : -EINVAL;
}

int mtk_apu_fw_request(struct mtk_apu_dev *apu)
{
	struct mtk_apu_fw_info *info = &apu->fw;
	const struct firmware *fw;
	int ret, i;

	mtk_apu_fw_release(apu);

	ret = request_firmware(&fw, "mediatek/apusys.img", apu->dev);
	if (ret) {
		dev_info(apu->dev,
			 "mediatek/apusys.img not staged (%d); firmware stays LK-preloaded\n",
			 ret);
		return ret;
	}

	ret = mtk_apu_fw_validate(info, fw->data, fw->size);
	if (ret) {
		dev_err(apu->dev,
			"mediatek/apusys.img invalid (%zu bytes, magic 0x%llx)\n",
			fw->size, info->magic);
		info->valid = false;
		release_firmware(fw);
		return ret;
	}

	info->fw = fw;
	dev_info(apu->dev,
		 "validated staged apusys.img: %llu bytes, %u segments, magic 0x%llx\n",
		 info->size, info->segments, info->magic);
	for (i = 0; i < info->segments; i++)
		dev_dbg(apu->dev,
			"seg%d id=%u off=0x%x hdr=0x%x len=0x%x align=0x%x extra=0x%x\n",
			i, info->segs[i].id, info->segs[i].offset,
			info->segs[i].hdr_len, info->segs[i].payload_len,
			info->segs[i].align, info->segs[i].extra);

	return 0;
}

void mtk_apu_fw_release(struct mtk_apu_dev *apu)
{
	if (apu->fw.fw) {
		release_firmware(apu->fw.fw);
		apu->fw.fw = NULL;
	}
	apu->fw.valid = false;
	apu->fw.segments = 0;
	apu->fw.size = 0;
	apu->fw.magic = 0;
}

/*
 * LK adds the APU mblock reserved-memory nodes at boot fixup time:
 *   compatible = "mediatek,apu_apusys-rv_secure"
 *   compatible = "mediatek,apu_apusys-rv_aee-coredump"
 * The vendor probe (apu_rproc.c) requires the coredump node and, in the
 * non-secure boot path only, the secure code node. Record what is present so
 * the validation interface and debugfs can show the LK handoff, without
 * mapping or modifying those pages.
 */
int mtk_apu_fw_parse_mblocks(struct mtk_apu_dev *apu)
{
	struct device_node *np;
	u64 start, size;
	int ret = 0;

	np = of_find_compatible_node(NULL, NULL,
				     "mediatek,apu_apusys-rv_secure");
	if (np) {
		if (!of_property_read_u64_index(np, "reg", 0, &start) &&
		    !of_property_read_u64_index(np, "reg", 1, &size)) {
			apu->has_sec_mblk = true;
			apu->sec_mblk_start = start;
			apu->sec_mblk_size = size;
			dev_info(apu->dev,
				 "LK mblock secure: 0x%llx+0x%llx\n",
				 start, size);
		}
		of_node_put(np);
	}

	np = of_find_compatible_node(NULL, NULL,
				     "mediatek,apu_apusys-rv_aee-coredump");
	if (np) {
		if (!of_property_read_u64_index(np, "reg", 0, &start) &&
		    !of_property_read_u64_index(np, "reg", 1, &size)) {
			apu->has_aee_mblk = true;
			apu->aee_mblk_start = start;
			apu->aee_mblk_size = size;
			dev_info(apu->dev,
				 "LK mblock aee-coredump: 0x%llx+0x%llx\n",
				 start, size);
		}
		of_node_put(np);
	}

	if (!apu->has_aee_mblk)
		dev_warn(apu->dev,
			 "no mediatek,apu_apusys-rv_aee-coredump mblock in DT (LK fixup missing?)\n");
	return ret;
}
