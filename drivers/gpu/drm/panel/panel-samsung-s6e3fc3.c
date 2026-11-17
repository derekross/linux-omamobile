// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6E3FC3 DSI command-mode AMOLED panel, P10 (Google Pixel 7)
 *
 * Command sequences from Google's GPL panel driver
 * (google-modules/display/samsung/panel/panel-samsung-s6e3fc3-p10.c),
 * restricted to the EVT1 and later panels that ship in phones. Low-power
 * (AOD) modes and the panel revision reads are left out.
 *
 * The bootloader powers the panel on and leaves it running. When the
 * reset line is released at probe, the driver takes the panel over as it
 * is: it sends nothing until the brightness or the power state changes.
 *
 * Local high brightness mode (LHBM) lights a bright circle over the
 * under-display fingerprint sensor. It is controlled through the backlight
 * device's local_hbm_mode attribute, named as in Google's driver, and
 * switches itself off after local_hbm_max_timeout milliseconds.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

/*
 * Normal range; on P10, 2048..4095 are the high brightness mode (HBM) levels.
 * The vendor driver's lowest level is 4.
 */
#define S6E3FC3_MIN_BRIGHTNESS		4

#define S6E3FC3_WRCTRLD_BCTRL		0x20
#define S6E3FC3_WRCTRLD_LOCAL_HBM	0x10

/* Google's LOCAL_HBM_MAX_TIMEOUT_MS */
#define S6E3FC3_LHBM_TIMEOUT_MS		3000

/* the HS LHBM gamma: five bytes after the 0x65 write command */
#define S6E3FC3_LHBM_GAMMA_LEN		5

static bool allow_lhbm;
module_param(allow_lhbm, bool, 0644);
MODULE_PARM_DESC(allow_lhbm,
		 "Allow local high brightness mode for the fingerprint sensor");

struct s6e3fc3_desc {
	const struct drm_display_mode *mode;
	const u8 *pps;
	u16 slice_height;
	u16 max_brightness;
	u16 default_brightness;
	bool wrap_lvl0_on_off;
	bool has_te2;
	bool has_c2_9d;
	/* Google's P10 local HBM sequence for the fingerprint sensor */
	bool has_lhbm;
	void (*init)(struct mipi_dsi_multi_context *ctx);
	void (*post_dsc)(struct mipi_dsi_multi_context *ctx);
};

struct s6e3fc3 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	struct regulator *avdd_supply;
	struct regulator *vdd3_supply;
	const struct s6e3fc3_desc *desc;
	struct drm_dsc_config dsc;
	struct backlight_device *bl;
	/*
	 * Keeps multi-command sequences (0xb0 offsets) from interleaving and
	 * guards the panel state below.
	 */
	struct mutex lock;
	struct delayed_work lhbm_off_work;
	unsigned int lhbm_timeout_ms;
	/* 0x65 and the factory LHBM gamma, read once from 0xd8 */
	u8 lhbm_gamma[1 + S6E3FC3_LHBM_GAMMA_LEN];
	bool lhbm_gamma_read;
	/* out of reset and sleep: commands reach the panel */
	bool prepared;
	bool display_off;
	bool lhbm;
	/* when the LHBM in force times out (each on or re-enable moves it) */
	unsigned long lhbm_deadline;
	/* set in remove(): no LHBM from then on */
	bool removing;
};

static const struct regulator_bulk_data s6e3fc3_supplies[] = {
	{ .supply = "vddi" },
	{ .supply = "vci" },
};

static const u8 s6e3fc3_p10_pps[sizeof(struct drm_dsc_picture_parameter_set)] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
	0x04, 0x38, 0x00, 0x30, 0x02, 0x1c, 0x02, 0x1c,
	0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x04, 0xa6,
	0x00, 0x07, 0x00, 0x0c, 0x02, 0x0b, 0x02, 0x1f,
	0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
	0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
	0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
	0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
	0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
};

static const u8 s6e3fc3_ams646yd01_pps[sizeof(struct drm_dsc_picture_parameter_set)] = {
	0x11, 0x00, 0x00, 0x89, 0x30, 0x80, 0x09, 0x60,
	0x04, 0x38, 0x00, 0x28, 0x02, 0x1c, 0x02, 0x1c,
	0x02, 0x00, 0x02, 0x0e, 0x00, 0x20, 0x03, 0xdd,
	0x00, 0x07, 0x00, 0x0c, 0x02, 0x77, 0x02, 0x8b,
	0x18, 0x00, 0x10, 0xf0, 0x03, 0x0c, 0x20, 0x00,
	0x06, 0x0b, 0x0b, 0x33, 0x0e, 0x1c, 0x2a, 0x38,
	0x46, 0x54, 0x62, 0x69, 0x70, 0x77, 0x79, 0x7b,
	0x7d, 0x7e, 0x01, 0x02, 0x01, 0x00, 0x09, 0x40,
	0x09, 0xbe, 0x19, 0xfc, 0x19, 0xfa, 0x19, 0xf8,
	0x1a, 0x38, 0x1a, 0x78, 0x1a, 0xb6, 0x2a, 0xf6,
	0x2b, 0x34, 0x2b, 0x74, 0x3b, 0x74, 0x6b, 0xf4,
};

static inline struct s6e3fc3 *to_s6e3fc3(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3fc3, panel);
}

static void s6e3fc3_lhbm_stop(struct s6e3fc3 *ctx);

#define s6e3fc3_unlock_lvl2(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define s6e3fc3_lock_lvl2(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)
#define s6e3fc3_unlock_lvl3(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf1, 0x5a, 0x5a)
#define s6e3fc3_lock_lvl3(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf1, 0xa5, 0xa5)
#define s6e3fc3_freq_update(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x0f)

static void s6e3fc3_reset(struct s6e3fc3 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

/*
 * Cold init after reset (Google's s6e3fc3_p10_init_cmds), for 60 Hz in the
 * HS operating mode, the vendor driver's default.
 */
static void s6e3fc3_p10_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);

	/* TE on, a bare 0x35 as the vendor driver sends it */
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON);
	mipi_dsi_dcs_set_column_address_multi(ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(ctx, 0, 2400 - 1);

	s6e3fc3_unlock_lvl2(ctx);
	/* TE width */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x01, 0x09, 0x5c, 0x00, 0x0b);
	/* FQ CON */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x00);
	/* HW, V-total */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x0e, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x04, 0xd4);
	/* source change */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x4c, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf6, 0x48, 0x21);
	/* LTPS change */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x88, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x2d, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x8e, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x2d, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xa6, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x05, 0x18, 0x22, 0x21);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xbf, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x09, 0x28);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xc5, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x09, 0x28);
	/* EM off setting */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0xdf, 0x66);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x66, 0x71);
	s6e3fc3_freq_update(ctx);
	s6e3fc3_lock_lvl2(ctx);

	/* 60 Hz (0x60 0x08 is 90 Hz) */
	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x00);
	s6e3fc3_freq_update(ctx);
	s6e3fc3_lock_lvl2(ctx);
}

/* Cold init for AMS646YD01 (Samsung Galaxy S20 FE / r8q) at 120 Hz */
static void s6e3fc3_ams646yd01_init(struct mipi_dsi_multi_context *ctx)
{
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);

	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2,
				     0x00, 0x05, 0x0e, 0x58, 0x54, 0x01, 0x0c, 0x00,
				     0x04, 0x27, 0x24, 0x2f, 0xb0, 0x0c, 0x09, 0x74,
				     0x26, 0xe4, 0x0c, 0x00, 0x04, 0x10, 0x00, 0x10,
				     0x26, 0xa8, 0x10, 0x00, 0x10, 0x10, 0x34, 0x10,
				     0x00, 0x40, 0x30, 0xc8, 0x00, 0xc8, 0x00, 0x00,
				     0xce);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_TEAR_ON, 0x00);
	mipi_dsi_dcs_set_column_address_multi(ctx, 0, 1080 - 1);
	mipi_dsi_dcs_set_page_address_multi(ctx, 0, 2400 - 1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xe5, 0x15);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xed, 0x44, 0x4c, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x04, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x54);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcc, 0x5c, 0x51);
	s6e3fc3_lock_lvl2(ctx);
}

static void s6e3fc3_ams646yd01_post_dsc(struct mipi_dsi_multi_context *ctx)
{
	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x2e, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x92, 0x63);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x63, 0x04);
	s6e3fc3_freq_update(ctx);
	mipi_dsi_msleep(ctx, 90);
	s6e3fc3_lock_lvl2(ctx);
}

/*
 * TE2 on, with the vendor driver's timings for 60 and 90 Hz and for its
 * low-power mode (s6e3fc3_p10_send_te2_cmds()). 0xf2 0xcc and 0xf2 0xc4
 * switch the global parameter offset (0xb0) between 10 and 8 bits.
 */
static void s6e3fc3_te2(struct mipi_dsi_multi_context *ctx)
{
	s6e3fc3_unlock_lvl2(ctx);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0xcc);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x26, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x03, 0x14);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0xaf, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00, 0x00, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x01, 0x2f, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00, 0x00, 0x30);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x01, 0xaf, 0xcb);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xcb, 0x00, 0x00, 0x10);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0xc4);
	s6e3fc3_freq_update(ctx);
	s6e3fc3_lock_lvl2(ctx);
}

/*
 * DSC on: compression mode and the vendor PPS (DSI data type 0x0a) verbatim;
 * P10 additionally enables MIC off and the panel's DSC decoder register.
 */
static void s6e3fc3_dsc(struct s6e3fc3 *ctx,
			struct mipi_dsi_multi_context *dsi_ctx)
{
	const struct drm_dsc_picture_parameter_set *pps =
		(const void *)ctx->desc->pps;

	mipi_dsi_compression_mode_multi(dsi_ctx, true);
	mipi_dsi_picture_parameter_set_multi(dsi_ctx, pps);
	if (ctx->desc->has_c2_9d) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2, 0x14);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9d, 0x01);
	}
}

static int s6e3fc3_enable_supplies(struct s6e3fc3 *ctx)
{
	int ret;

	if (ctx->vdd3_supply) {
		ret = regulator_enable(ctx->vdd3_supply);
		if (ret < 0)
			return ret;
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(s6e3fc3_supplies), ctx->supplies);
	if (ret < 0)
		goto err_vdd3;

	if (ctx->avdd_supply) {
		ret = regulator_enable(ctx->avdd_supply);
		if (ret < 0)
			goto err_bulk;
	}

	return 0;

err_bulk:
	regulator_bulk_disable(ARRAY_SIZE(s6e3fc3_supplies), ctx->supplies);
err_vdd3:
	if (ctx->vdd3_supply)
		regulator_disable(ctx->vdd3_supply);
	return ret;
}

static void s6e3fc3_disable_supplies(struct s6e3fc3 *ctx)
{
	if (ctx->avdd_supply)
		regulator_disable(ctx->avdd_supply);
	regulator_bulk_disable(ARRAY_SIZE(s6e3fc3_supplies), ctx->supplies);
	if (ctx->vdd3_supply)
		regulator_disable(ctx->vdd3_supply);
}

static void s6e3fc3_set_display_on(struct s6e3fc3 *ctx,
				   struct mipi_dsi_multi_context *dsi_ctx)
{
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0x5a, 0x5a);
}

static void s6e3fc3_set_display_off(struct s6e3fc3 *ctx,
				    struct mipi_dsi_multi_context *dsi_ctx)
{
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_set_display_off_multi(dsi_ctx);
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x9f, 0x5a, 0x5a);
}

static int s6e3fc3_prepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	guard(mutex)(&ctx->lock);
	ret = s6e3fc3_enable_supplies(ctx);
	if (ret < 0)
		return ret;
	usleep_range(5000, 6000);

	s6e3fc3_reset(ctx);

	ctx->desc->init(&dsi_ctx);
	if (ctx->desc->has_te2)
		s6e3fc3_te2(&dsi_ctx);
	s6e3fc3_dsc(ctx, &dsi_ctx);
	if (ctx->desc->post_dsc)
		ctx->desc->post_dsc(&dsi_ctx);
	/* normal brightness control, HBM and dimming off */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     S6E3FC3_WRCTRLD_BCTRL);
	if (dsi_ctx.accum_err) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		s6e3fc3_disable_supplies(ctx);
		return dsi_ctx.accum_err;
	}

	/* the reset left the display off; display on comes with enable */
	ctx->prepared = true;
	ctx->display_off = true;

	return 0;
}

static int s6e3fc3_enable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	s6e3fc3_set_display_on(ctx, &dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_off = false;

	return dsi_ctx.accum_err;
}

static int s6e3fc3_disable(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	s6e3fc3_lhbm_stop(ctx);
	s6e3fc3_set_display_off(ctx, &dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_off = true;

	return dsi_ctx.accum_err;
}

static int s6e3fc3_unprepare(struct drm_panel *panel)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	s6e3fc3_lhbm_stop(ctx);
	/* the vendor off set: display off, then sleep in and 120 ms */
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0xa5, 0xa5);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (ctx->desc->wrap_lvl0_on_off)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9f, 0x5a, 0x5a);

	/* the panel loses its registers: only prepare() brings it back */
	ctx->prepared = false;
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	s6e3fc3_disable_supplies(ctx);

	return 0;
}

/* 1080x2400 at 60 Hz, the vendor driver's first mode */
static const struct drm_display_mode s6e3fc3_p10_mode = {
	.clock = (1080 + 32 + 12 + 26) * (2400 + 12 + 4 + 26) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 32,
	.hsync_end = 1080 + 32 + 12,
	.htotal = 1080 + 32 + 12 + 26,
	.vdisplay = 2400,
	.vsync_start = 2400 + 12,
	.vsync_end = 2400 + 12 + 4,
	.vtotal = 2400 + 12 + 4 + 26,
	.width_mm = 66,
	.height_mm = 146,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

/* 1080x2400 at 120 Hz for AMS646YD01 (Samsung Galaxy S20 FE / r8q) */
static const struct drm_display_mode s6e3fc3_ams646yd01_mode = {
	.clock = (1080 + 80 + 84 + 88) * (2400 + 15 + 2 + 2) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 80,
	.hsync_end = 1080 + 80 + 84,
	.htotal = 1080 + 80 + 84 + 88,
	.vdisplay = 2400,
	.vsync_start = 2400 + 15,
	.vsync_end = 2400 + 15 + 2,
	.vtotal = 2400 + 15 + 2 + 2,
	.width_mm = 67,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int s6e3fc3_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct s6e3fc3 *ctx = to_s6e3fc3(panel);

	return drm_connector_helper_get_modes_fixed(connector, ctx->desc->mode);
}

static const struct drm_panel_funcs s6e3fc3_panel_funcs = {
	.prepare = s6e3fc3_prepare,
	.enable = s6e3fc3_enable,
	.disable = s6e3fc3_disable,
	.unprepare = s6e3fc3_unprepare,
	.get_modes = s6e3fc3_get_modes,
};

/*
 * Google's s6e3fc3_p10_lhbm_gamma_read(), for the HS mode only: the factory
 * LHBM gamma sits at 0xd8 offset 0x22, read with 10-bit offsets (0xf2
 * 0xcc). A failed read leaves the panel's own gamma, as the vendor driver
 * does. Called once, with ctx->lock held, on a prepared panel.
 */
static int s6e3fc3_lhbm_gamma_read(struct s6e3fc3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 *gamma = &ctx->lhbm_gamma[1];
	ssize_t ret;

	s6e3fc3_unlock_lvl2(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x22, 0xd8);
	if (!dsi_ctx.accum_err) {
		/* outside dsi_ctx: a failed read still restores 8 bits */
		ret = mipi_dsi_dcs_read(ctx->dsi, 0xd8, gamma,
					S6E3FC3_LHBM_GAMMA_LEN);
		if (ret == S6E3FC3_LHBM_GAMMA_LEN) {
			ctx->lhbm_gamma[0] = 0x65;
			dev_info(&ctx->dsi->dev, "LHBM gamma %*phN\n",
				 S6E3FC3_LHBM_GAMMA_LEN, gamma);
		} else {
			dev_err(&ctx->dsi->dev,
				"failed to read the LHBM gamma: %zd\n", ret);
		}
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x28, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xc4);
	s6e3fc3_lock_lvl2(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->lhbm_gamma_read = true;

	return dsi_ctx.accum_err;
}

/*
 * Local HBM: Google's s6e3fc3_p10_lhbm_gamma_write() (the HS gamma, then
 * the DVT1+ fix for an LHBM too bright with HBM, which every phone panel
 * gets) and s6e3fc3_p10_send_lhbm_location_cmds(), then WRCTRLD with the
 * LHBM bit. The circle is centred on the sensor (x 0x21c, y 0x6b1 in
 * panel pixels) with size 0x63. The vendor driver sends the gamma and
 * the location at each cold init; here they go with each LHBM on, which
 * also covers a panel taken over from the bootloader. Off is WRCTRLD
 * back to normal. Called with ctx->lock held, on a prepared panel.
 */
static int s6e3fc3_set_lhbm(struct s6e3fc3 *ctx, bool on)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	if (on && !ctx->lhbm_gamma_read) {
		ret = s6e3fc3_lhbm_gamma_read(ctx);
		if (ret)
			return ret;
	}

	if (on) {
		s6e3fc3_unlock_lvl2(&dsi_ctx);
		if (ctx->lhbm_gamma[0]) {
			/* 10-bit offsets */
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x28, 0xf2);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xcc);
			/* HS gamma */
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x03, 0xcd, 0x65);
			mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, ctx->lhbm_gamma,
							sizeof(ctx->lhbm_gamma));
			/* LHBM brightness with HBM */
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0x6c, 0x66);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x39, 0x39, 0x39,
						     0x3c, 0x3c, 0x3c);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0x90, 0x66);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x2c, 0x2c, 0x2c,
						     0x32, 0x32, 0x32);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0xb4, 0x66);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0x1e, 0x1e, 0x1e,
						     0x15, 0x15, 0x15);
			/* 8-bit offsets */
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x28, 0xf2);
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xc4);
		}
		s6e3fc3_unlock_lvl3(&dsi_ctx);
		/* 10-bit offsets */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x28, 0xf2);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xcc);
		/* box location */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0x33, 0x68);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x68, 0xcc);
		/* centre position and size */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x01, 0x34, 0x68);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x68, 0x21, 0xc6, 0xb1, 0x63);
		/* 8-bit offsets */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x28, 0xf2);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0xc4);
		s6e3fc3_lock_lvl3(&dsi_ctx);
		s6e3fc3_lock_lvl2(&dsi_ctx);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     S6E3FC3_WRCTRLD_BCTRL |
					     S6E3FC3_WRCTRLD_LOCAL_HBM);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
					     S6E3FC3_WRCTRLD_BCTRL);
	}
	if (!dsi_ctx.accum_err)
		ctx->lhbm = on;

	return dsi_ctx.accum_err;
}

/*
 * Turn LHBM off before the panel blanks or sleeps. Called with ctx->lock
 * held. If the off command fails the state is dropped anyway: display off
 * and sleep both end the circle.
 */
static void s6e3fc3_lhbm_stop(struct s6e3fc3 *ctx)
{
	if (!ctx->lhbm)
		return;
	cancel_delayed_work(&ctx->lhbm_off_work);
	if (ctx->prepared)
		s6e3fc3_set_lhbm(ctx, false);
	ctx->lhbm = false;
	if (ctx->bl)
		sysfs_notify(&ctx->bl->dev.kobj, NULL, "local_hbm_mode");
}

static void s6e3fc3_lhbm_off_work(struct work_struct *work)
{
	struct s6e3fc3 *ctx = container_of(to_delayed_work(work),
					   struct s6e3fc3, lhbm_off_work);

	guard(mutex)(&ctx->lock);
	/*
	 * A run that waited for the lock while LHBM went off and on again, or
	 * was re-enabled, isn't this session's timeout: the session queued its
	 * own.
	 */
	if (ctx->lhbm && time_after_eq(jiffies, ctx->lhbm_deadline)) {
		dev_info(&ctx->dsi->dev, "local HBM timed out\n");
		s6e3fc3_lhbm_stop(ctx);
	}
}

static ssize_t local_hbm_mode_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct s6e3fc3 *ctx = bl_get_data(to_backlight_device(dev));

	return sysfs_emit(buf, "%d\n", ctx->lhbm);
}

static ssize_t local_hbm_mode_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct backlight_device *bl = to_backlight_device(dev);
	struct s6e3fc3 *ctx = bl_get_data(bl);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on && !allow_lhbm)
		return -EPERM;

	guard(mutex)(&ctx->lock);
	if (!on) {
		s6e3fc3_lhbm_stop(ctx);
		return count;
	}
	if (ctx->removing)
		return -ENODEV;
	/* as Google's driver: only on a lit panel */
	if (!ctx->prepared || ctx->display_off ||
	    backlight_is_blank(bl) || !backlight_get_brightness(bl))
		return -EPERM;
	if (ctx->lhbm) {
		/* re-enabling restarts the timeout */
		ctx->lhbm_deadline = jiffies +
				     msecs_to_jiffies(ctx->lhbm_timeout_ms);
		mod_delayed_work(system_wq, &ctx->lhbm_off_work,
				 msecs_to_jiffies(ctx->lhbm_timeout_ms));
		return count;
	}

	ret = s6e3fc3_set_lhbm(ctx, true);
	if (ret)
		return ret;
	ctx->lhbm_deadline = jiffies + msecs_to_jiffies(ctx->lhbm_timeout_ms);
	queue_delayed_work(system_wq, &ctx->lhbm_off_work,
			   msecs_to_jiffies(ctx->lhbm_timeout_ms));
	dev_dbg(dev, "local HBM on\n");

	return count;
}
static DEVICE_ATTR_RW(local_hbm_mode);

static ssize_t local_hbm_max_timeout_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	struct s6e3fc3 *ctx = bl_get_data(to_backlight_device(dev));

	return sysfs_emit(buf, "%u\n", ctx->lhbm_timeout_ms);
}

static ssize_t local_hbm_max_timeout_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	struct s6e3fc3 *ctx = bl_get_data(to_backlight_device(dev));
	unsigned int ms;
	int ret;

	ret = kstrtouint(buf, 0, &ms);
	if (ret)
		return ret;
	/* never unbounded: the circle is far above normal brightness */
	if (!ms || ms > S6E3FC3_LHBM_TIMEOUT_MS)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	ctx->lhbm_timeout_ms = ms;

	return count;
}
static DEVICE_ATTR_RW(local_hbm_max_timeout);

static struct attribute *s6e3fc3_bl_attrs[] = {
	&dev_attr_local_hbm_mode.attr,
	&dev_attr_local_hbm_max_timeout.attr,
	NULL
};

static const struct attribute_group s6e3fc3_bl_group = {
	.attrs = s6e3fc3_bl_attrs,
};

/*
 * Levels below the vendor driver's lowest are raised to it. A blanked
 * backlight (bl_power) turns the display off, which keeps the panel out of
 * sleep with its registers intact, and unblanking turns it back on.
 */
static int s6e3fc3_bl_update_status(struct backlight_device *bl)
{
	struct s6e3fc3 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);

	guard(mutex)(&ctx->lock);
	/*
	 * In reset or asleep: keep the new state, enable() applies it
	 * through backlight_enable().
	 */
	if (!ctx->prepared)
		return 0;

	if (backlight_is_blank(bl) || !brightness)
		s6e3fc3_lhbm_stop(ctx);

	if (backlight_is_blank(bl)) {
		if (!ctx->display_off) {
			s6e3fc3_set_display_off(ctx, &dsi_ctx);
			if (!dsi_ctx.accum_err)
				ctx->display_off = true;
		}
		return dsi_ctx.accum_err;
	}

	if (ctx->display_off) {
		s6e3fc3_set_display_on(ctx, &dsi_ctx);
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		ctx->display_off = false;
	}

	/* DBV, most significant byte first */
	return mipi_dsi_dcs_set_display_brightness_large(ctx->dsi,
			max_t(u16, brightness, S6E3FC3_MIN_BRIGHTNESS));
}

static const struct backlight_ops s6e3fc3_bl_ops = {
	.update_status = s6e3fc3_bl_update_status,
};

static int s6e3fc3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct s6e3fc3_desc *desc = of_device_get_match_data(dev);
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct s6e3fc3 *ctx;
	bool handover;
	int ret;

	if (!desc)
		return -EINVAL;

	props.brightness = desc->default_brightness;
	props.max_brightness = desc->max_brightness;

	ctx = devm_drm_panel_alloc(dev, struct s6e3fc3, panel,
				   &s6e3fc3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->desc = desc;

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(s6e3fc3_supplies),
					    s6e3fc3_supplies, &ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	ctx->avdd_supply = devm_regulator_get_optional(dev, "avdd");
	if (IS_ERR(ctx->avdd_supply)) {
		if (PTR_ERR(ctx->avdd_supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ctx->avdd_supply),
					     "failed to get avdd regulator\n");
		ctx->avdd_supply = NULL;
	}

	ctx->vdd3_supply = devm_regulator_get_optional(dev, "vdd3");
	if (IS_ERR(ctx->vdd3_supply)) {
		if (PTR_ERR(ctx->vdd3_supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(ctx->vdd3_supply),
					     "failed to get vdd3 regulator\n");
		ctx->vdd3_supply = NULL;
	}

	/*
	 * Keep the line as the bootloader left it: driving it here would
	 * reset a running panel and blank the screen.
	 */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset-gpios\n");

	ret = gpiod_get_value_cansleep(ctx->reset_gpio);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read reset-gpios\n");
	handover = !ret;

	if (handover) {
		/* Hold the rails the bootloader turned on. */
		ret = s6e3fc3_enable_supplies(ctx);
		if (ret < 0)
			return dev_err_probe(dev, ret, "failed to enable regulators\n");
		ret = gpiod_direction_output(ctx->reset_gpio, 0);
		/*
		 * The bootloader left it prepared and enabled: let a display
		 * driver's drm_panel_disable()/unprepare() reach it.
		 */
		ctx->prepared = true;
		ctx->panel.prepared = true;
		ctx->panel.enabled = true;
	} else {
		ret = gpiod_direction_output(ctx->reset_gpio, 1);
	}
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to set up reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* Two 540-px-wide slices, 8 bpc, 8 bpp, matching the vendor PPS. */
	ctx->dsc.dsc_version_major = 1;
	ctx->dsc.dsc_version_minor = 1;
	ctx->dsc.slice_height = desc->slice_height;
	ctx->dsc.slice_width = 540;
	ctx->dsc.slice_count = 2;
	ctx->dsc.bits_per_component = 8;
	ctx->dsc.bits_per_pixel = 8 << 4;
	ctx->dsc.block_pred_enable = true;
	dsi->dsc = &ctx->dsc;

	ctx->panel.prepare_prev_first = true;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &s6e3fc3_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl),
				     "failed to register backlight\n");
	ctx->bl = bl;
	ctx->panel.backlight = bl;
	/* after the backlight, so the timer is cancelled before it goes away */
	ctx->lhbm_timeout_ms = S6E3FC3_LHBM_TIMEOUT_MS;
	ret = devm_delayed_work_autocancel(dev, &ctx->lhbm_off_work,
					   s6e3fc3_lhbm_off_work);
	if (ret)
		return ret;
	if (desc->has_lhbm) {
		ret = devm_device_add_group(&bl->dev, &s6e3fc3_bl_group);
		if (ret)
			return ret;
	}

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	dev_info(dev, "%s\n", handover ? "taken over from the bootloader" :
		 "held in reset");

	return 0;
}

static void s6e3fc3_remove(struct mipi_dsi_device *dsi)
{
	struct s6e3fc3 *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	/*
	 * devres cancels the timeout before the backlight and its attributes
	 * go: turn LHBM off now and refuse it from here, so no write in
	 * between can light a circle nothing would turn off.
	 */
	scoped_guard(mutex, &ctx->lock) {
		ctx->removing = true;
		s6e3fc3_lhbm_stop(ctx);
	}

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct s6e3fc3_desc s6e3fc3_p10_desc = {
	.mode = &s6e3fc3_p10_mode,
	.pps = s6e3fc3_p10_pps,
	.slice_height = 48,
	.max_brightness = 2047,
	.default_brightness = 1023,
	.wrap_lvl0_on_off = false,
	.has_te2 = true,
	.has_c2_9d = true,
	.has_lhbm = true,
	.init = s6e3fc3_p10_init,
	.post_dsc = NULL,
};

static const struct s6e3fc3_desc s6e3fc3_ams646yd01_desc = {
	.mode = &s6e3fc3_ams646yd01_mode,
	.pps = s6e3fc3_ams646yd01_pps,
	.slice_height = 40,
	.max_brightness = 1023,
	.default_brightness = 511,
	.wrap_lvl0_on_off = true,
	.has_te2 = false,
	.has_c2_9d = false,
	.init = s6e3fc3_ams646yd01_init,
	.post_dsc = s6e3fc3_ams646yd01_post_dsc,
};

static const struct of_device_id s6e3fc3_of_match[] = {
	{ .compatible = "samsung,s6e3fc3-p10", .data = &s6e3fc3_p10_desc },
	{ .compatible = "samsung,s6e3fc3-ams646yd01", .data = &s6e3fc3_ams646yd01_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6e3fc3_of_match);

static struct mipi_dsi_driver s6e3fc3_driver = {
	.probe = s6e3fc3_probe,
	.remove = s6e3fc3_remove,
	.driver = {
		.name = "panel-samsung-s6e3fc3",
		.of_match_table = s6e3fc3_of_match,
	},
};
module_mipi_dsi_driver(s6e3fc3_driver);

MODULE_DESCRIPTION("DRM driver for the Samsung S6E3FC3 DSI command-mode panel");
MODULE_LICENSE("GPL");
