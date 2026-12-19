/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6878 SMI/IOMMU port IDs for the multimedia engines.
 *
 * Port names follow the Motorola GPL MT6878 <dt-bindings/memory/mt6878-larb-port.h>;
 * values use the mainline MTK_M4U_ID(larb, port) encoding.
 */

#ifndef _DT_BINDINGS_MEMORY_MEDIATEK_MT6878_LARB_PORT_H
#define _DT_BINDINGS_MEMORY_MEDIATEK_MT6878_LARB_PORT_H

#include <dt-bindings/memory/mtk-memory-port.h>

/*
 * Larb42: APU (larb42 in the vendor/stock port-ID encoding). These are raw
 * stock IDs because they carry IOVA table/domain bits in [21:16]:
 *   tab[21:20] | dom[19:16] | larb[10:5] | port[4:0]
 * tab=1, dom=0 (APU_DATA) / dom=2 (APU_CODE); mtk_iommu decodes the domain
 * with GET_DOM_ID_LEGACY. Mainline MTK_M4U_TO_LARB/TO_PORT mask these to
 * larb10 port0/1, matching the vendor larb42 -> larb10 alias.
 */
#define M4U_L42_P0_APU_DATA		0x100540
#define M4U_L42_P1_APU_CODE		0x120541

/* Larb2: MDP / MML */
#define M4U_L2_P0_MDP_RDMA0		MTK_M4U_ID(2, 0)
#define M4U_L2_P1_MDP_RDMA1		MTK_M4U_ID(2, 1)
#define M4U_L2_P2_MDP_WROT0		MTK_M4U_ID(2, 2)
#define M4U_L2_P3_MDP_WROT1		MTK_M4U_ID(2, 3)
#define M4U_L2_P4_DISP_FAKE0		MTK_M4U_ID(2, 4)

/* Larb4: VDEC */
#define M4U_L4_P0_HW_VDEC_MC_EXT	MTK_M4U_ID(4, 0)
#define M4U_L4_P1_HW_VDEC_UFO_EXT	MTK_M4U_ID(4, 1)
#define M4U_L4_P2_HW_VDEC_PP_EXT	MTK_M4U_ID(4, 2)
#define M4U_L4_P3_HW_VDEC_PRED_RD_EXT	MTK_M4U_ID(4, 3)
#define M4U_L4_P4_HW_VDEC_PRED_WR_EXT	MTK_M4U_ID(4, 4)
#define M4U_L4_P5_HW_VDEC_PPWRAP_EXT	MTK_M4U_ID(4, 5)
#define M4U_L4_P6_HW_VDEC_TILE_EXT	MTK_M4U_ID(4, 6)
#define M4U_L4_P7_HW_VDEC_VLD_EXT	MTK_M4U_ID(4, 7)
#define M4U_L4_P8_HW_VDEC_VLD2_EXT	MTK_M4U_ID(4, 8)
#define M4U_L4_P9_HW_VDEC_AVC_MV_EXT	MTK_M4U_ID(4, 9)
#define M4U_L4_P10_HW_VDEC_RG_CTRL_DMA_EXT MTK_M4U_ID(4, 10)
#define M4U_L4_P11_HW_VDEC_UFO_ENC_EXT	MTK_M4U_ID(4, 11)

/* Larb7: VENC / JPEGENC */
#define M4U_L7_P0_VENC_RCPU		MTK_M4U_ID(7, 0)
#define M4U_L7_P1_VENC_REC		MTK_M4U_ID(7, 1)
#define M4U_L7_P2_VENC_BSDMA		MTK_M4U_ID(7, 2)
#define M4U_L7_P3_VENC_SV_COMV		MTK_M4U_ID(7, 3)
#define M4U_L7_P4_VENC_RD_COMV		MTK_M4U_ID(7, 4)
#define M4U_L7_P5_JPGENC_Y_RDMA		MTK_M4U_ID(7, 5)
#define M4U_L7_P6_JPGENC_C_RDMA		MTK_M4U_ID(7, 6)
#define M4U_L7_P7_JPGENC_Q_RDMA		MTK_M4U_ID(7, 7)
#define M4U_L7_P8_VENC_SUB_W_LUMA	MTK_M4U_ID(7, 8)
#define M4U_L7_P9_JPGENC_BSDMA		MTK_M4U_ID(7, 9)
#define M4U_L7_P10_VENC_CUR_LUMA	MTK_M4U_ID(7, 10)
#define M4U_L7_P11_VENC_CUR_CHROMA	MTK_M4U_ID(7, 11)
#define M4U_L7_P12_VENC_REF_LUMA	MTK_M4U_ID(7, 12)
#define M4U_L7_P13_VENC_REF_CHROMA	MTK_M4U_ID(7, 13)
#define M4U_L7_P14_VENC_SUB_R_LUMA	MTK_M4U_ID(7, 14)

/* Larb29: CAMSV5 (E4) */
#define M4U_L29_P2_CAMSV_CQI_E4		MTK_M4U_ID(29, 2)
#define M4U_L29_P6_CAMSV_E4_WDMA	MTK_M4U_ID(29, 6)

#endif /* _DT_BINDINGS_MEMORY_MEDIATEK_MT6878_LARB_PORT_H */
