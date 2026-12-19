// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2019 MediaTek Inc.
 *
 * Motorola Edge 2025 (oulu) CSOT / Tianma NT37706 1220x2712 D-PHY VDO panel.
 * Derived from the Motorola GPL-2.0 W1VDS sources
 *   drivers/gpu/drm/panel/dsi-panel-mot-csot-nt37706-667-1220x2712-dphy-vdo-120hz.c
 *   drivers/gpu/drm/panel/dsi-panel-mot-tianma-nt37706-667-1220x2712-dphy-vdo.c
 * at commit e247395aa6017b7c7ed19ab7d3ffaa107075e9f2, adapted to the mainline
 * drm_panel / MIPI DSI and DRM DSC APIs. No vendor blobs are included.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/types.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

#define NT37706_WIDTH 1220
#define NT37706_HEIGHT 2712
#define NT37706_HFP 24
#define NT37706_HSA 8
#define NT37706_HBP 8
#define NT37706_VFP_120 52
#define NT37706_VSA 2
#define NT37706_VBP 18
#define NT37706_MAX_BRIGHTNESS 16181
#define NT37706_APL_THRESHOLD 16000

enum nt37706_vendor {
	NT37706_VENDOR_CSOT,
	NT37706_VENDOR_TIANMA,
};

struct nt37706_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct device *dev;
	struct drm_dsc_config dsc;
	struct backlight_device *backlight;
	struct gpio_desc *reset_gpio;
	struct regulator *supplies[3];
	const char *panel_name;
	enum nt37706_vendor vendor;
	u8 version;
	int fps;
	int error;
	bool enabled;
};

static const char *const nt37706_supply_names[] = {
	"vio",
	"dvdd",
	"vci",
};

static inline struct nt37706_panel *to_nt37706_panel(struct drm_panel *panel)
{
	return container_of(panel, struct nt37706_panel, panel);
}

static void lcm_dcs_write(struct nt37706_panel *ctx, const void *data,
			  size_t len)
{
	ssize_t ret;
	const u8 *addr = data;

	if (ctx->error < 0)
		return;

	if (addr[0] < 0xB0)
		ret = mipi_dsi_dcs_write_buffer(ctx->dsi, data, len);
	else
		ret = mipi_dsi_generic_write(ctx->dsi, data, len);
	if (ret < 0) {
		dev_err(ctx->dev, "error %zd writing seq: %*ph\n", ret,
			(int)len, data);
		ctx->error = ret;
	}
}

#define lcm_dcs_write_seq_static(ctx, seq...)         \
	({                                            \
		static const u8 d[] = { seq };        \
		lcm_dcs_write(ctx, d, ARRAY_SIZE(d)); \
	})

/* CSOT and Tianma NT37706 share the same 1220x2712 4-lane VDO 120Hz timings. */
#define NT37706_HTOTAL (NT37706_WIDTH + NT37706_HFP + NT37706_HSA + NT37706_HBP)
#define NT37706_VTOTAL_120 \
	(NT37706_HEIGHT + NT37706_VFP_120 + NT37706_VSA + NT37706_VBP)
#define NT37706_PIXEL_CLOCK \
	DIV_ROUND_UP((u64)NT37706_HTOTAL * NT37706_VTOTAL_120 * 120, 1000)

static const struct drm_display_mode nt37706_mode_120 = {
	.clock = NT37706_PIXEL_CLOCK,
	.hdisplay = NT37706_WIDTH,
	.hsync_start = NT37706_WIDTH + NT37706_HFP,
	.hsync_end = NT37706_WIDTH + NT37706_HFP + NT37706_HSA,
	.htotal = NT37706_HTOTAL,
	.vdisplay = NT37706_HEIGHT,
	.vsync_start = NT37706_HEIGHT + NT37706_VFP_120,
	.vsync_end = NT37706_HEIGHT + NT37706_VFP_120 + NT37706_VSA,
	.vtotal = NT37706_VTOTAL_120,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	.flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC,
};

static void nt37706_dsc_init(struct nt37706_panel *ctx)
{
	struct drm_dsc_config *d = &ctx->dsc;
	/* Vendor NT37706 VDO DSC 1.1: 10bpc, 8bpp, 2 slices of 610x12. */
	static const u8 rc_buf_thresh[DSC_NUM_BUF_RANGES - 1] = {
		14, 28, 42, 56, 70, 84, 98, 105, 112, 119, 121, 123, 125, 126,
	};
	static const u8 range_min_qp[DSC_NUM_BUF_RANGES] = {
		0, 4, 5, 5, 7, 7, 7, 7, 7, 7, 9, 9, 9, 11, 17,
	};
	static const u8 range_max_qp[DSC_NUM_BUF_RANGES] = {
		8, 8, 9, 10, 11, 11, 11, 12, 13, 14, 15, 16, 17, 17, 19,
	};
	static const s8 range_bpg_ofs[DSC_NUM_BUF_RANGES] = {
		2, 0, 0, -2, -4, -6, -8, -8, -8, -10, -10, -12, -12, -12, -12,
	};
	int i;

	d->dsc_version_major = 1;
	d->dsc_version_minor = 1;
	d->line_buf_depth = 11;
	d->bits_per_component = 10;
	d->convert_rgb = true;
	d->block_pred_enable = true;
	d->bits_per_pixel = 128; /* 8 bpp, 4 fractional bits */
	d->pic_width = NT37706_WIDTH;
	d->pic_height = NT37706_HEIGHT;
	d->slice_width = 610;
	d->slice_height = 12;
	d->slice_count = 2;
	d->slice_chunk_size = 610;
	d->initial_xmit_delay = 512;
	d->initial_dec_delay = 562;
	d->initial_scale_value = 32;
	d->scale_increment_interval = 305;
	d->scale_decrement_interval = 8;
	d->first_line_bpg_offset = 12;
	d->nfl_bpg_offset = 2235;
	d->slice_bpg_offset = 1915;
	d->initial_offset = 6144;
	d->final_offset = 4336;
	d->flatness_min_qp = 7;
	d->flatness_max_qp = 16;
	d->rc_model_size = 8192;
	d->rc_edge_factor = 6;
	d->rc_quant_incr_limit0 = 15;
	d->rc_quant_incr_limit1 = 15;
	d->rc_tgt_offset_high = 3;
	d->rc_tgt_offset_low = 3;
	for (i = 0; i < DSC_NUM_BUF_RANGES - 1; i++)
		d->rc_buf_thresh[i] = rc_buf_thresh[i];
	for (i = 0; i < DSC_NUM_BUF_RANGES; i++) {
		d->rc_range_params[i].range_min_qp = range_min_qp[i];
		d->rc_range_params[i].range_max_qp = range_max_qp[i];
		d->rc_range_params[i].range_bpg_offset = range_bpg_ofs[i] &
							 0x3f;
	}
}

static void nt37706_csot_panel_init(struct nt37706_panel *ctx)
{
	lcm_dcs_write_seq_static(ctx, 0xFF, 0xAA, 0x55, 0xA5, 0x80);
	//SD Optimize
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x46);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x07, 0x09);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x4A);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x08, 0x0A);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x56);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x44, 0x44);

	//dynamic isop
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x18);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x73);

	//SD timing optimize
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x2A);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x08);

	lcm_dcs_write_seq_static(ctx, 0xFF, 0xAA, 0x55, 0xA5, 0x81);
	//hs_drop_detect_en = 1, hs_drop_detect_period[2:0] = 4
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x3C);
	lcm_dcs_write_seq_static(ctx, 0xF5, 0x84);

	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x03);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x04);
	lcm_dcs_write_seq_static(ctx, 0xC7, 0xFF);

	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x03);
	lcm_dcs_write_seq_static(ctx, 0xC7, 0x47);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x09);
	lcm_dcs_write_seq_static(ctx, 0xC7, 0x24);
	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x05);
	lcm_dcs_write_seq_static(ctx, 0xCB, 0x33, 0x33, 0x33, 0x33, 0x33, 0x33,
				 0x33);

	if (ctx->version == 1) {
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x00);
		//Source CONTROL in V-Porch HIZ
		lcm_dcs_write_seq_static(ctx, 0xC5, 0x22, 0x22);

		//FPR_LHBM_RGB
		lcm_dcs_write_seq_static(ctx, 0X6F, 0X8B);
		lcm_dcs_write_seq_static(ctx, 0XDF, 0X2F, 0x0C, 0X2F, 0X0C,
					 0X2F, 0X0C);
	}

	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x0A);
	lcm_dcs_write_seq_static(ctx, 0xE4, 0x90);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x00);
	lcm_dcs_write_seq_static(ctx, 0xE4, 0x90);

	lcm_dcs_write_seq_static(ctx, 0x17, 0x21);
	lcm_dcs_write_seq_static(ctx, 0x71, 0x11);
	lcm_dcs_write_seq_static(ctx, 0x8D, 0x00, 0x00, 0x04, 0xC3, 0x00, 0x00,
				 0x05, 0x87);
	if (ctx->version < 3) {
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x01);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x0B);
		lcm_dcs_write_seq_static(ctx, 0xD2, 0x03);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x04);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x08);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x04);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x00);
		lcm_dcs_write_seq_static(ctx, 0xC0, 0x20, 0x00);
	}

	lcm_dcs_write_seq_static(ctx, 0x2A, 0x00, 0x00, 0x04, 0xC3);
	lcm_dcs_write_seq_static(ctx, 0x2B, 0x00, 0x00, 0x0A, 0x97);

	//VESA Setting (DSCv1.1, 2DEC, slice height=12
	lcm_dcs_write_seq_static(ctx, 0x03, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x90, 0x03);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x90, 0x43);
	lcm_dcs_write_seq_static(ctx, 0x91, 0xAB, 0x28, 0x00, 0x0C, 0xC2, 0x00,
				 0x02, 0x32, 0x01, 0x31, 0x00, 0x08, 0x08, 0xBB,
				 0x07, 0x7B, 0x10, 0xF0);

	//DFC_MODE_SEL[2:0]=0,FCON[2:0]=0
	pr_info("%s current_fps:%d\n", __func__, ctx->fps);
	switch (ctx->fps) {
	case 120:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x00);
		break;
	case 90:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x01);
		break;
	case 60:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x02);
		break;
	default:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x00);
		pr_info("%s current_fps :%d, set default 120\n", __func__,
			ctx->fps);
		ctx->fps = 120;
		break;
	}
	lcm_dcs_write_seq_static(ctx, 0x26, 0x00);

	if (ctx->version < 3)
		lcm_dcs_write_seq_static(ctx, 0x5F, 0x00);

	//BC_CTRL DBV[13:0]is active
	lcm_dcs_write_seq_static(ctx, 0x53, 0x20);

	//the vertical back porch lines for external video mode input (ref. 120Hz
	lcm_dcs_write_seq_static(ctx, 0x3B, 0x00, 0x14, 0x00, 0x34, 0x00, 0x14,
				 0x03, 0xD4, 0x00, 0x14, 0x0B, 0x14, 0x00, 0x14,
				 0x10, 0x84);

	//VFP_EXT_IDLE, VBP_EXT_IDLE (ref. 120Hz
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x10);
	lcm_dcs_write_seq_static(ctx, 0x3B, 0x00, 0x14, 0x00, 0x34);

	//TE on
	lcm_dcs_write_seq_static(ctx, 0x35, 0x00);

	//DBV
	lcm_dcs_write_seq_static(ctx, 0x51, 0x00, 0x00);
	//DBV_IDLE
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x04);
	lcm_dcs_write_seq_static(ctx, 0x51, 0x00, 0x00);

	//3D LUT OFF
	lcm_dcs_write_seq_static(ctx, 0x57, 0x00);

	//FPR1_CENTER_X[11:0] = 610, FPR1_CENTER_Y[12:0] = 2440
	lcm_dcs_write_seq_static(ctx, 0x88, 0x01, 0x02, 0x62, 0x09, 0x88);

	// APL VDFOFF
	if (ctx->version < 3)
		lcm_dcs_write_seq_static(ctx, 0x5F, 0x00, 0x04);
	else
		lcm_dcs_write_seq_static(ctx, 0x5F, 0x00, 0x00);

	lcm_dcs_write_seq_static(ctx, 0x11);
	usleep_range(120 * 1000, 121 * 1000);
	lcm_dcs_write_seq_static(ctx, 0x29);

	//atomic_set(&ctx->current_aod_y_start, AOD_Y_START_MIN);

	pr_info("%s-\n", __func__);
}

static void nt37706_tianma_panel_init(struct nt37706_panel *ctx)
{
	//-----------------------------------CMD3-----------------------------------
	lcm_dcs_write_seq_static(ctx, 0xFF, 0xAA, 0x55, 0xA5, 0x80);
	//PWR_CP_OPT[7:0]=02h
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x0B);
	lcm_dcs_write_seq_static(ctx, 0xF5, 0x02);
	//SDOptimize
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x46);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x07, 0x09);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x4A);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x08, 0x0A);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x56);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x44, 0x44);
	//isop
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x18);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x73);
	//sd_optimize
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x2A);
	lcm_dcs_write_seq_static(ctx, 0xF4, 0x08);
	//VGH_CLAMP_ON=0
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x32);
	lcm_dcs_write_seq_static(ctx, 0xF2, 0x00);
	//-----------------------------------CMD1-----------------------------------
	lcm_dcs_write_seq_static(ctx, 0x2A, 0x00, 0x00, 0x04, 0xC3); //1219
	lcm_dcs_write_seq_static(ctx, 0x2B, 0x00, 0x00, 0x0A, 0x97); //2711

	//Video_H_Dummy[1:0]=3 for 408x2712
	lcm_dcs_write_seq_static(ctx, 0x03, 0x00);

	//VeSASetting(DSCv1.1,2DeC,BPC(in)=10,BPP(out)=8,sliceheight=12,HxV=1220x2712
	lcm_dcs_write_seq_static(ctx, 0x90, 0x03);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x90, 0x43);
	lcm_dcs_write_seq_static(ctx, 0x91, 0xAB, 0x28, 0x00, 0x0C, 0xC2, 0x00,
				 0x02, 0x32, 0x01, 0x31, 0x00, 0x08, 0x08, 0xBB,
				 0x07, 0x7B, 0x10, 0xF0);
	//BC_CTRLDBV[13:0]isactive
	lcm_dcs_write_seq_static(ctx, 0x53, 0x20);
	//VideoModeExt_VFP,VBPFSET0~2,IDLE
	lcm_dcs_write_seq_static(ctx, 0x3B, 0x00, 0x14, 0x00, 0x34, 0x00, 0x14,
				 0x03, 0xD4, 0x00, 0x14, 0x0B, 0x14, 0x00, 0x14,
				 0x10, 0x84);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x10);
	lcm_dcs_write_seq_static(ctx, 0x3B, 0x00, 0x14, 0x00, 0x34);
	//TEon
	lcm_dcs_write_seq_static(ctx, 0x35, 0x00);
	//VDC GIR off
	if (ctx->version == 1 || ctx->version == 2)
		lcm_dcs_write_seq_static(ctx, 0x5F, 0x01, 0x00);
	else
		lcm_dcs_write_seq_static(ctx, 0x5F, 0x00, 0x00);
	//LVD ON
	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x03);
	lcm_dcs_write_seq_static(ctx, 0xC7, 0x47);
	if (ctx->version < 4) {
		//for VGL abnormal power off to GND
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x09);
		lcm_dcs_write_seq_static(ctx, 0xC7, 0x24);
		//for clk abnormal power off to GND
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x05);
		lcm_dcs_write_seq_static(ctx, 0xCB, 0x33, 0x33, 0x33, 0x33,
					 0x33, 0x33, 0x33);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x00);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x07);
		lcm_dcs_write_seq_static(ctx, 0xCA, 0x07, 0x07, 0x36);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x01);
		lcm_dcs_write_seq_static(ctx, 0xCD, 0x60);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x21);
		lcm_dcs_write_seq_static(ctx, 0xD8, 0x40, 0x40, 0x40);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x24);
		lcm_dcs_write_seq_static(ctx, 0xD8, 0x30, 0x30, 0x30, 0x30);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x06);
		lcm_dcs_write_seq_static(ctx, 0xD8, 0x52, 0x57, 0x20, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x0C);
		lcm_dcs_write_seq_static(ctx, 0xD8, 0x32, 0x37, 0x30, 0x00);
	}
	pr_info("%s current_fps:%d\n", __func__, ctx->fps);
	switch (ctx->fps) {
	case 120:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x00);
		break;
	case 90:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x01);
		break;
	case 60:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x02);
		break;
	default:
		lcm_dcs_write_seq_static(ctx, 0x2F, 0x00);
		pr_info("%s current_fps :%d, set default 120\n", __func__,
			ctx->fps);
		ctx->fps = 120;
		break;
	}
	//##CMD1,DPCTemperature
	lcm_dcs_write_seq_static(ctx, 0x81, 0x01, 0x19);
	//DBV
	lcm_dcs_write_seq_static(ctx, 0x51, 0x00, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x04);
	lcm_dcs_write_seq_static(ctx, 0x51, 0x00, 0x00);

	//LHBM loaction
	lcm_dcs_write_seq_static(ctx, 0x88, 0x01, 0x02, 0x62, 0x09, 0x88, 0x00,
				 0x00, 0x00, 0x00);

	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x00);
	//TIA_FSET0,VBP_FSET0,VFP_FSET0(120Hz)20+52+2712=2784
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x00);
	lcm_dcs_write_seq_static(ctx, 0xBA, 0x00, 0x51, 0x00, 0x14, 0xC0, 0x34,
				 0x10);
	//TIA_FSET1,VBP_FSET1,VFP_FSET1(90Hz)20+980+2712
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x07);
	lcm_dcs_write_seq_static(ctx, 0xBA, 0x00, 0x51, 0x00, 0x14, 0x03, 0xD4,
				 0x10);
	//VBP_FSET2,VFP_FSET2(60Hz)20+2836+2712=5568
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x10);
	lcm_dcs_write_seq_static(ctx, 0xBA, 0x00, 0x14, 0x0B, 0x14);
	//VBP_FSET3,VFP_FSET3(48Hz)VFP20+4228+2712=6960
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x17);
	lcm_dcs_write_seq_static(ctx, 0xBA, 0x00, 0x14, 0x10, 0x84);
	//TIB_IDLE,VBP_IDLE,VFP_IDLE20+52+2712=2784
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x00);
	lcm_dcs_write_seq_static(ctx, 0xBB, 0x00, 0x51, 0x00, 0x14, 0x00, 0x34,
				 0x70);

	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x01);
	lcm_dcs_write_seq_static(ctx, 0xDF, 0x40);
	if (ctx->version == 1 || ctx->version == 2) {
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x8B);
		lcm_dcs_write_seq_static(ctx, 0xDF, 0x36, 0x2C, 0x36, 0x2C,
					 0x36, 0x2C);
	}

	//OPT_ELVDD_DIS_SLI=1, OPT_ELVSS_DIS_SLI=1
	//PMIC NT50380才需要增加ELVDD/ELVSS discharge設定
	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x0A);
	lcm_dcs_write_seq_static(ctx, 0xE4, 0x90);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x00);
	lcm_dcs_write_seq_static(ctx, 0xE4, 0x90);

	//mux
	if (ctx->version == 1 || ctx->version == 2) {
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x00);
		lcm_dcs_write_seq_static(ctx, 0xC4, 0x00, 0x00);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x03);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x00);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x07, 0x00, 0x17, 0x25,
					 0x04, 0x06, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x07);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x07, 0x00, 0x17, 0x25,
					 0x04, 0x06, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x1C);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x07, 0x00, 0x17, 0x25,
					 0x04, 0x06, 0x00);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x06);
		lcm_dcs_write_seq_static(ctx, 0xBC, 0x00, 0x66);
	}

	if (ctx->version == 3) {
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x06);
		lcm_dcs_write_seq_static(ctx, 0xBC, 0x00, 0xAA);
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x03);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x00);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x07, 0x00, 0x17, 0x26,
					 0x04, 0x04, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x07);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x07, 0x00, 0x17, 0x26,
					 0x04, 0x04, 0x00);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0x1C);
		lcm_dcs_write_seq_static(ctx, 0xB5, 0x07, 0x00, 0x17, 0x26,
					 0x04, 0x04, 0x00);
	}

	if (ctx->version > 2) {
		//VDC preset dimming
		lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08,
					 0x08);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0xCE);
		lcm_dcs_write_seq_static(ctx, 0xBC, 0x01);
		lcm_dcs_write_seq_static(ctx, 0x6F, 0xCF);
		lcm_dcs_write_seq_static(ctx, 0xBC, 0x00, 0x44, 0x00, 0x5B,
					 0x00, 0x88, 0x00, 0xAA, 0x00, 0x44,
					 0x00, 0x44);
	}

	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x00);
	lcm_dcs_write_seq_static(ctx, 0xC0, 0x20, 0x00);
	lcm_dcs_write_seq_static(ctx, 0x8D, 0x00, 0x00, 0x04, 0xC3, 0x00, 0x00,
				 0x05, 0x87);
	lcm_dcs_write_seq_static(ctx, 0x17, 0x21);
	lcm_dcs_write_seq_static(ctx, 0x71, 0x11);
	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x01);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x0B);
	lcm_dcs_write_seq_static(ctx, 0xD2, 0x03);
	lcm_dcs_write_seq_static(ctx, 0xF0, 0x55, 0xAA, 0x52, 0x08, 0x04);
	lcm_dcs_write_seq_static(ctx, 0x6F, 0x08);
	lcm_dcs_write_seq_static(ctx, 0xB5, 0x04);

	lcm_dcs_write_seq_static(ctx, 0x11);
	usleep_range(120 * 1000, 121 * 1000);
	lcm_dcs_write_seq_static(ctx, 0x29);

	//atomic_set(&ctx->current_aod_y_start, AOD_Y_START_MIN);

	pr_info("%s-\n", __func__);
}

static int nt37706_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &nt37706_mode_120);
	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = 70;
	connector->display_info.height_mm = 154;
	connector->display_info.bpc = 10;

	return 1;
}

static char nt37706_bl_template[] = {
	0xA9, 0x01, 0x00, 0x5F, 0x00, 0x01, 0x00, 0x00, 0x01, 0x00, 0x51,
	0x00, 0x01, 0x3E, 0x80, 0x01, 0x00, 0x51, 0x04, 0x05, 0x05, 0x54,
};

/* apl:bit7  normal_bl: bit 13~14 aod_bl: 20~21 */

static void nt37706_fill_backlight(struct nt37706_panel *ctx,
				   unsigned int level, u8 *cmd)
{
	static const u8 aod_mode[3][2] = {
		{ 0x05, 0x54 },
		{ 0x14, 0xAC },
		{ 0x3F, 0xFC },
	};
	unsigned int aod_light_mode;

	memcpy(cmd, nt37706_bl_template, sizeof(nt37706_bl_template));
	if (level > 7300)
		aod_light_mode = 2;
	else if (level > 4400)
		aod_light_mode = 1;
	else
		aod_light_mode = 0;

	cmd[13] = (level >> 8) & 0x3F;
	cmd[14] = level & 0xFF;
	cmd[20] = aod_mode[aod_light_mode][0];
	cmd[21] = aod_mode[aod_light_mode][1];
	if (ctx->version > 2) {
		cmd[7] = level < NT37706_APL_THRESHOLD ? 0x00 : 0x01;
	} else if (ctx->vendor == NT37706_VENDOR_TIANMA) {
		cmd[6] = 0x01;
		cmd[7] = 0x00;
	}
}

static int nt37706_bl_update_status(struct backlight_device *bl)
{
	struct nt37706_panel *ctx = bl_get_data(bl);
	unsigned int level = backlight_get_brightness(bl);
	u8 cmd[sizeof(nt37706_bl_template)];
	ssize_t ret;

	nt37706_fill_backlight(ctx, level, cmd);
	if (!ctx->enabled)
		return 0;
	ret = mipi_dsi_dcs_write_buffer(ctx->dsi, cmd, sizeof(cmd));
	if (ret < 0)
		dev_err(ctx->dev, "failed to set backlight %u: %zd\n", level,
			ret);
	return ret < 0 ? ret : 0;
}

static const struct backlight_ops nt37706_bl_ops = {
	.update_status = nt37706_bl_update_status,
};

static int nt37706_enable_supplies(struct nt37706_panel *ctx)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ctx->supplies); i++) {
		ret = regulator_enable(ctx->supplies[i]);
		if (ret) {
			dev_err(ctx->dev, "failed to enable %s: %d\n",
				nt37706_supply_names[i], ret);
			while (--i >= 0)
				regulator_disable(ctx->supplies[i]);
			return ret;
		}
		usleep_range(1000, 1001);
	}
	return 0;
}

static void nt37706_disable_supplies(struct nt37706_panel *ctx)
{
	int i;

	for (i = ARRAY_SIZE(ctx->supplies) - 1; i >= 0; i--) {
		regulator_disable(ctx->supplies[i]);
		usleep_range(1000, 1001);
	}
}

static int nt37706_prepare(struct drm_panel *panel)
{
	struct nt37706_panel *ctx = to_nt37706_panel(panel);
	int ret;

	if (panel->prepared)
		return 0;

	ret = nt37706_enable_supplies(ctx);
	if (ret)
		return ret;

	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(11000, 11001);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(1000, 1001);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 1001);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(11000, 11001);

	ctx->error = 0;
	ctx->fps = 120;
	if (ctx->vendor == NT37706_VENDOR_CSOT)
		nt37706_csot_panel_init(ctx);
	else
		nt37706_tianma_panel_init(ctx);
	if (ctx->error < 0) {
		nt37706_disable_supplies(ctx);
		return ctx->error;
	}
	return 0;
}

static int nt37706_unprepare(struct drm_panel *panel)
{
	struct nt37706_panel *ctx = to_nt37706_panel(panel);

	if (!panel->prepared)
		return 0;

	ctx->error = 0;
	lcm_dcs_write_seq_static(ctx, 0x28);
	lcm_dcs_write_seq_static(ctx, 0x10);
	msleep(120);
	nt37706_disable_supplies(ctx);
	return 0;
}

static int nt37706_enable(struct drm_panel *panel)
{
	struct nt37706_panel *ctx = to_nt37706_panel(panel);

	ctx->enabled = true;
	backlight_update_status(ctx->backlight);
	return 0;
}

static int nt37706_disable(struct drm_panel *panel)
{
	struct nt37706_panel *ctx = to_nt37706_panel(panel);

	ctx->enabled = false;
	return 0;
}

static const struct drm_panel_funcs nt37706_panel_funcs = {
	.prepare = nt37706_prepare,
	.unprepare = nt37706_unprepare,
	.enable = nt37706_enable,
	.disable = nt37706_disable,
	.get_modes = nt37706_get_modes,
};

static enum nt37706_vendor nt37706_vendor_from_chosen(bool *found)
{
	struct device_node *chosen;
	const char *name;
	enum nt37706_vendor vendor = NT37706_VENDOR_CSOT;
	int ret;

	*found = false;
	chosen = of_find_node_by_path("/chosen");
	if (!chosen)
		return vendor;
	ret = of_property_read_string(chosen, "mmi,panel_name", &name);
	of_node_put(chosen);
	if (ret)
		return vendor;
	if (strstr(name, "tianma_nt37706")) {
		vendor = NT37706_VENDOR_TIANMA;
		*found = true;
	} else if (strstr(name, "csot_nt37706")) {
		vendor = NT37706_VENDOR_CSOT;
		*found = true;
	}
	return vendor;
}

static int nt37706_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt37706_panel *ctx;
	struct backlight_device *bl;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 0,
		.max_brightness = NT37706_MAX_BRIGHTNESS,
	};
	bool chosen_found;
	enum nt37706_vendor chosen_vendor;
	u32 version;
	int i, ret;

	ctx = devm_drm_panel_alloc(dev, struct nt37706_panel, panel,
				   &nt37706_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dev = dev;
	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->vendor = of_device_is_compatible(dev->of_node,
					      "tianma,nt37706,vdo,667") ?
			      NT37706_VENDOR_TIANMA :
			      NT37706_VENDOR_CSOT;
	/* LK records the fitted supplier in /chosen/mmi,panel_name. */
	chosen_vendor = nt37706_vendor_from_chosen(&chosen_found);
	if (chosen_found)
		ctx->vendor = chosen_vendor;
	ctx->panel_name = ctx->vendor == NT37706_VENDOR_TIANMA ?
				  "tianma,nt37706,vdo,667" :
				  "csot,nt37706,vdo,667";

	ret = of_property_read_u32(dev->of_node, "panel-version", &version);
	ctx->version = ret ? 3 : version;
	dev_info(dev, "NT37706 panel %s version %u\n", ctx->panel_name,
		 ctx->version);

	for (i = 0; i < ARRAY_SIZE(ctx->supplies); i++) {
		ctx->supplies[i] =
			devm_regulator_get(dev, nt37706_supply_names[i]);
		if (IS_ERR(ctx->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(ctx->supplies[i]),
					     "failed to get %s supply\n",
					     nt37706_supply_names[i]);
	}

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	nt37706_dsc_init(ctx);
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;
	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &nt37706_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "failed to create backlight\n");
	ctx->panel.backlight = bl;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add panel\n");

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to attach to DSI host\n");

	return 0;
}

static const struct of_device_id nt37706_of_match[] = {
	{ .compatible = "csot,nt37706,vdo,667" },
	{ .compatible = "tianma,nt37706,vdo,667" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt37706_of_match);

static struct mipi_dsi_driver nt37706_driver = {
	.probe = nt37706_probe,
	.driver = {
		.name = "panel-motorola-nt37706",
		.of_match_table = nt37706_of_match,
	},
};
module_mipi_dsi_driver(nt37706_driver);

MODULE_AUTHOR("shaohua deng <shaohua.deng@mediatek.com>");
MODULE_DESCRIPTION("CSOT/Tianma NT37706 1220x2712 VDO 120Hz OLED panel driver");
MODULE_LICENSE("GPL");
