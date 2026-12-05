// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google HK3 DSI command-mode AMOLED panel (Google Pixel 8 Pro)
 *
 * Command sequences from Google's MIT-licensed panel driver
 * (kernel/devices/google/shusky/display/panel-gs-hk3.c).
 *
 * The bootloader powers the panel on, initialises it and leaves it running
 * at 60 Hz. The driver takes it over as it is and never resets it or
 * touches its supplies: it puts it to sleep and wakes it (sleep in/out,
 * the panel keeps its registers), switches it between 60 and 120 Hz in
 * high-speed (HS) manual mode and sets its brightness. A panel without
 * the bootloader's initialisation is not handled.
 *
 * Local high brightness mode (LHBM) lights a bright circle over the
 * under-display fingerprint sensor. It is controlled through the backlight
 * device's local_hbm_mode attribute, named as in Google's driver, and
 * switches itself off at most local_hbm_max_timeout milliseconds after it
 * was turned on. Its on and off commands write WRCTRLD with brightness
 * control only, so they also clear the HBM and dimming bits of WRCTRLD,
 * whatever the bootloader left there (its value is unknown).
 */

#include <linux/backlight.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * Google's normal range, 2 to 1000 nits; the levels above it are high
 * brightness mode and are left alone.
 */
#define HK3_MIN_BRIGHTNESS	196
#define HK3_MAX_BRIGHTNESS	3307
#define HK3_DEFAULT_BRIGHTNESS	1353	/* Google's, 140 nits */

/* Google's HK3_WRCTRLD_*_BIT */
#define HK3_WRCTRLD_BCTRL	0x20
#define HK3_WRCTRLD_LOCAL_HBM	0x10

/*
 * The timeout and the lit-panel checks follow panel-samsung-s6e3hc4.c;
 * Google's common panel module, which defines its timeout, was not
 * checked for hk3.
 */
#define HK3_LHBM_TIMEOUT_MS	3000
/* retry of a failed off command */
#define HK3_LHBM_RETRY_MS	100
/* off retries before giving up, about 3 s */
#define HK3_LHBM_MAX_RETRIES	30
/* slow retry of the clear after the off retries gave up */
#define HK3_LHBM_SLOW_RETRY_MS	1000

static bool allow_lhbm;
module_param(allow_lhbm, bool, 0644);
MODULE_PARM_DESC(allow_lhbm,
		 "Allow local high brightness mode for the fingerprint sensor");

struct hk3 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct backlight_device *bl;
	/* serialises commands from the panel and backlight paths */
	struct mutex lock;
	struct delayed_work lhbm_off_work;
	struct notifier_block pm_nb;
	/* LHBM goes off at this time at the latest, set when it goes on */
	unsigned long lhbm_deadline;
	/* out of sleep: commands and frames reach the panel */
	bool awake;
	/* display on (0x29) sent: frames are shown */
	bool display_on;
	bool lhbm;
	/* an off command failed: the work retries it every HK3_LHBM_RETRY_MS */
	bool lhbm_retry;
	/* off retries so far, up to HK3_LHBM_MAX_RETRIES */
	u8 lhbm_retries;
	/* an off command failed: LHBM may still be set in the panel */
	bool lhbm_maybe_set;
	/* system suspend in progress: LHBM is refused */
	bool suspending;
	/* driver being removed: LHBM writes are refused */
	bool removing;
	/* at brightness 0 the panel shows no pixels instead of DBV 0 */
	bool pixel_off;
	u16 brightness;
};

static inline struct hk3 *to_hk3(struct drm_panel *panel)
{
	return container_of(panel, struct hk3, panel);
}

static int hk3_lhbm_stop(struct hk3 *ctx, bool going_dark);

#define hk3_unlock(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define hk3_lock(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)

/*
 * Google's gs_hk3_set_panel_feat() for HS manual mode without HBM, as its
 * enable path sends it (all of it, after the bootloader): 120 Hz is the
 * HS peak, with fixed TE and early exit; 60 Hz has changeable TE and no
 * early exit. The HBM and IRC settings stay as the bootloader left them.
 * The frame update (0xf7) applies it all at once.
 */
static void hk3_write_rate(struct mipi_dsi_multi_context *ctx, unsigned int hz)
{
	bool peak = hz == 120;
	u8 ee = peak ? 0x22 : 0x00;
	u8 ee_on[] = { 0xbd, ee };
	u8 ee_bands[] = { 0xbd, ee, ee, ee, ee };
	u8 rate[] = { 0x60, peak ? 0x00 : 0x01 };

	hk3_unlock(ctx);
	if (peak) {
		/* fixed TE at the refresh rate, 273 us wide */
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x51);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x02, 0xb9);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x00);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x08, 0xb9);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x0b, 0xbb, 0x00, 0x2f,
					     0x0b, 0xbb, 0x00, 0x2f);
	} else {
		/* changeable TE, 273 us wide */
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x04);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x04, 0xb9);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x0b, 0xbb, 0x00, 0x2f);
	}
	/* HS operating mode */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf2, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x00);
	/* early exit */
	if (peak)
		mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x21, 0x01, 0x83, 0x03, 0x03);
	else
		mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x21, 0x81, 0x83, 0x03, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x10, 0xbd);
	mipi_dsi_dcs_write_buffer_multi(ctx, ee_on, sizeof(ee_on));
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x82, 0xbd);
	mipi_dsi_dcs_write_buffer_multi(ctx, ee_bands, sizeof(ee_bands));
	mipi_dsi_dcs_write_seq_multi(ctx, 0xb0, 0x00, 0x1e, 0xbd);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x00, 0x00, 0x00, 0x02, 0x00,
				     0x06, 0x00, 0x16, 0x00, 0x2e, 0x00, 0xee);
	/* manual frequency: 0x00 is 120 Hz, 0x01 60 Hz */
	mipi_dsi_dcs_write_seq_multi(ctx, 0xbd, 0x21);
	mipi_dsi_dcs_write_buffer_multi(ctx, rate, sizeof(rate));
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x0f);
	hk3_lock(ctx);
}

/*
 * An earlier off command failed: clear the bit the panel may keep. On
 * failure the flag stays for the next try. Returns 0 when nothing is left
 * to clear, -EAGAIN while asleep, else the DSI error. Called with
 * ctx->lock held.
 */
static int hk3_lhbm_clear_stale(struct hk3 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (!ctx->lhbm_maybe_set)
		return 0;
	if (!ctx->awake)
		return -EAGAIN;
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     HK3_WRCTRLD_BCTRL);
	if (!dsi_ctx.accum_err)
		ctx->lhbm_maybe_set = false;

	return dsi_ctx.accum_err;
}

/* lock held */
static void hk3_write_brightness(struct hk3 *ctx, struct mipi_dsi_multi_context *dsi_ctx)
{
	/* 16 bits, big endian, as mipi_dsi_dcs_set_display_brightness_large() */
	u8 dbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, ctx->brightness >> 8,
		     ctx->brightness & 0xff };

	/* Google uses pixel off rather than DBV 0 */
	if (!ctx->brightness) {
		if (!ctx->pixel_off)
			mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x22);
		if (!dsi_ctx->accum_err)
			ctx->pixel_off = true;
		return;
	}
	if (ctx->pixel_off) {
		hk3_lhbm_clear_stale(ctx);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_ENTER_NORMAL_MODE);
		if (!dsi_ctx->accum_err)
			ctx->pixel_off = false;
	}
	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, dbv, sizeof(dbv));
}

static int hk3_prepare(struct drm_panel *panel)
{
	struct hk3 *ctx = to_hk3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (ctx->awake) {
		hk3_lhbm_clear_stale(ctx);
		return 0;
	}
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	/* the DSI host wakes the link at 60 Hz */
	hk3_write_rate(&dsi_ctx, 60);
	if (!dsi_ctx.accum_err)
		ctx->awake = true;
	hk3_lhbm_clear_stale(ctx);
	hk3_write_brightness(ctx, &dsi_ctx);

	return dsi_ctx.accum_err;
}

/* Google's hk3_display_on_cmds, for panels from DVT1 on (retail) */
static int hk3_enable(struct drm_panel *panel)
{
	struct hk3 *ctx = to_hk3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	hk3_unlock(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x00, 0x2c, 0x2c, 0xa2, 0x00, 0x00);
	/* AMP type change (return) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x4f, 0xf4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x70);
	/* Vreg 7.1 V (return) */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x31, 0xf4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x1a, 0x1a, 0x1a, 0x1a, 0x1a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x00, 0x2c, 0x2c, 0x82, 0x00, 0x00);
	hk3_lock(&dsi_ctx);
	hk3_lhbm_clear_stale(ctx);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_on = true;

	return dsi_ctx.accum_err;
}

/* Google's hk3_display_off_cmds */
static int hk3_disable(struct drm_panel *panel)
{
	struct hk3 *ctx = to_hk3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	hk3_lhbm_stop(ctx, true);
	ctx->display_on = false;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	hk3_unlock(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x00, 0x2c, 0x2c, 0xa2, 0x00, 0x00);
	/* AMP type change */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x4f, 0xf4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x50);
	/* Vreg 4.5 V */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x31, 0xf4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf4, 0x00, 0x00, 0x00, 0x00, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xe4, 0x00, 0x2c, 0x2c, 0x82, 0x00, 0x00);
	hk3_lock(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	return dsi_ctx.accum_err;
}

static int hk3_unprepare(struct drm_panel *panel)
{
	struct hk3 *ctx = to_hk3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	hk3_lhbm_stop(ctx, true);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (!dsi_ctx.accum_err)
		ctx->awake = false;

	return dsi_ctx.accum_err;
}

static int hk3_set_refresh_rate(struct drm_panel *panel, unsigned int hz)
{
	struct hk3 *ctx = to_hk3(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (hz != 60 && hz != 120)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	if (!ctx->awake)
		return -ENODEV;
	hk3_write_rate(&dsi_ctx, hz);

	return dsi_ctx.accum_err;
}

/* Google's hk3 modes, from panel-gs-hk3.c */
#define HK3_MODE(hz, flags) {						\
	.clock = (1344 + 80 + 24 + 42) * (2992 + 12 + 4 + 22) * (hz) / 1000, \
	.hdisplay = 1344,						\
	.hsync_start = 1344 + 80,					\
	.hsync_end = 1344 + 80 + 24,					\
	.htotal = 1344 + 80 + 24 + 42,					\
	.vdisplay = 2992,						\
	.vsync_start = 2992 + 12,					\
	.vsync_end = 2992 + 12 + 4,					\
	.vtotal = 2992 + 12 + 4 + 22,					\
	.width_mm = 70,							\
	.height_mm = 155,						\
	.type = DRM_MODE_TYPE_DRIVER | (flags),				\
}

/* 60 Hz (preferred, the bootloader's) and 120 Hz */
static const struct drm_display_mode hk3_modes[] = {
	HK3_MODE(60, DRM_MODE_TYPE_PREFERRED),
	HK3_MODE(120, 0),
};

static int hk3_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(hk3_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &hk3_modes[i]);
		if (!mode)
			return i;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_panel_funcs hk3_panel_funcs = {
	.prepare = hk3_prepare,
	.enable = hk3_enable,
	.disable = hk3_disable,
	.unprepare = hk3_unprepare,
	.get_modes = hk3_get_modes,
	.set_refresh_rate = hk3_set_refresh_rate,
};

/*
 * Local HBM: Google's hk3_set_local_hbm_mode() writes WRCTRLD with the
 * local HBM bit; the circle's position, size and brightness are the
 * panel's own (Google leaves them as a TODO). Off is WRCTRLD back to
 * normal brightness control. Both write BCTRL only (0x30 on, 0x20 off),
 * so the first use clears the HBM (0xc0) and dimming (0x08) bits the
 * bootloader may have set. Called with ctx->lock held, on an awake panel.
 */
static int hk3_set_lhbm(struct hk3 *ctx, bool on)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u8 wrctrld[] = { MIPI_DCS_WRITE_CONTROL_DISPLAY,
			 HK3_WRCTRLD_BCTRL | (on ? HK3_WRCTRLD_LOCAL_HBM : 0) };

	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, wrctrld, sizeof(wrctrld));
	if (!dsi_ctx.accum_err) {
		ctx->lhbm = on;
		ctx->lhbm_maybe_set = false;
	}

	return dsi_ctx.accum_err;
}

/*
 * After the off retries gave up, retry the clear every
 * HK3_LHBM_SLOW_RETRY_MS while the panel is awake. Called with ctx->lock
 * held.
 */
static void hk3_lhbm_queue_slow_clear(struct hk3 *ctx)
{
	if (ctx->lhbm_maybe_set && ctx->awake && !ctx->removing &&
	    !ctx->suspending)
		mod_delayed_work(system_wq, &ctx->lhbm_off_work,
				 msecs_to_jiffies(HK3_LHBM_SLOW_RETRY_MS));
}

/* Forget LHBM state without a command. Called with ctx->lock held. */
static void hk3_lhbm_drop(struct hk3 *ctx)
{
	cancel_delayed_work(&ctx->lhbm_off_work);
	ctx->lhbm = false;
	ctx->lhbm_retry = false;
	ctx->lhbm_retries = 0;
	if (ctx->bl)
		sysfs_notify(&ctx->bl->dev.kobj, NULL, "local_hbm_mode");
}

/*
 * Turn LHBM off. Called with ctx->lock held. If the off command fails,
 * the panel may keep the bit; hk3_lhbm_clear_stale() clears it at the next
 * wake, enable or brightness up from 0:
 * - going_dark (display off or sleep follows, which ends the circle): the
 *   state is dropped anyway;
 * - otherwise LHBM stays on, the work retries the off command in
 *   HK3_LHBM_RETRY_MS, and the error is returned; after
 *   HK3_LHBM_MAX_RETRIES retries the state is dropped and the work retries
 *   the clear every HK3_LHBM_SLOW_RETRY_MS while awake.
 */
static int hk3_lhbm_stop(struct hk3 *ctx, bool going_dark)
{
	int ret = 0;

	if (!ctx->lhbm)
		return 0;
	if (ctx->awake)
		ret = hk3_set_lhbm(ctx, false);
	if (ret) {
		ctx->lhbm_maybe_set = true;
		if (!going_dark && ctx->lhbm_retries >= HK3_LHBM_MAX_RETRIES) {
			dev_err(&ctx->dsi->dev,
				"failed to turn local HBM off, retrying slowly\n");
			hk3_lhbm_drop(ctx);
			hk3_lhbm_queue_slow_clear(ctx);
			return ret;
		} else if (!going_dark) {
			ctx->lhbm_retries++;
			ctx->lhbm_retry = true;
			mod_delayed_work(system_wq, &ctx->lhbm_off_work,
					 msecs_to_jiffies(HK3_LHBM_RETRY_MS));
			return ret;
		}
	}
	hk3_lhbm_drop(ctx);

	return ret;
}

static void hk3_lhbm_off_work(struct work_struct *work)
{
	struct hk3 *ctx = container_of(to_delayed_work(work), struct hk3,
				       lhbm_off_work);

	guard(mutex)(&ctx->lock);
	if (!ctx->lhbm) {
		/* slow retry of the clear; stops asleep, suspending or removing */
		if (ctx->awake && !ctx->removing && !ctx->suspending &&
		    hk3_lhbm_clear_stale(ctx))
			hk3_lhbm_queue_slow_clear(ctx);
		return;
	}
	/* a run queued for an earlier on period */
	if (!ctx->lhbm_retry && time_before(jiffies, ctx->lhbm_deadline))
		return;
	if (!ctx->lhbm_retry)
		dev_info(&ctx->dsi->dev, "local HBM timed out\n");
	if (hk3_lhbm_stop(ctx, false) && ctx->lhbm_retry)
		dev_warn_ratelimited(&ctx->dsi->dev,
				     "failed to turn local HBM off, retrying\n");
}

static int hk3_pm_notify(struct notifier_block *nb, unsigned long action,
			 void *data)
{
	struct hk3 *ctx = container_of(nb, struct hk3, pm_nb);

	guard(mutex)(&ctx->lock);
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
		ctx->suspending = true;
		hk3_lhbm_stop(ctx, false);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
		ctx->suspending = false;
		if (hk3_lhbm_clear_stale(ctx))
			hk3_lhbm_queue_slow_clear(ctx);
		break;
	}

	return NOTIFY_DONE;
}

static void hk3_pm_unregister(void *data)
{
	struct hk3 *ctx = data;

	unregister_pm_notifier(&ctx->pm_nb);
}

static ssize_t local_hbm_mode_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct hk3 *ctx = bl_get_data(to_backlight_device(dev));

	guard(mutex)(&ctx->lock);
	/* 1 while the circle may still be lit after a failed off command */
	return sysfs_emit(buf, "%d\n", ctx->lhbm || ctx->lhbm_maybe_set);
}

static ssize_t local_hbm_mode_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct backlight_device *bl = to_backlight_device(dev);
	struct hk3 *ctx = bl_get_data(bl);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on && !allow_lhbm)
		return -EPERM;

	guard(mutex)(&ctx->lock);
	if (ctx->removing)
		return -ENODEV;
	/* an off command failed and its retry is pending */
	if (ctx->lhbm_retry)
		return -EBUSY;
	if (!on) {
		/* a failed off whose state was dropped: retry the clear */
		if (!ctx->lhbm && ctx->lhbm_maybe_set)
			ret = hk3_lhbm_clear_stale(ctx);
		else
			ret = hk3_lhbm_stop(ctx, false);
		return ret ? ret : count;
	}
	/* as panel-samsung-s6e3hc4.c: only on a lit panel */
	if (!ctx->awake || !ctx->display_on || ctx->pixel_off ||
	    !ctx->brightness || backlight_is_blank(bl) || ctx->suspending)
		return -EPERM;
	/* already on: the deadline set when it went on stays */
	if (ctx->lhbm)
		return count;

	ret = hk3_set_lhbm(ctx, true);
	if (ret)
		return ret;
	ctx->lhbm_deadline = jiffies + msecs_to_jiffies(HK3_LHBM_TIMEOUT_MS);
	mod_delayed_work(system_wq, &ctx->lhbm_off_work,
			 msecs_to_jiffies(HK3_LHBM_TIMEOUT_MS));
	dev_dbg(dev, "local HBM on\n");

	return count;
}
static DEVICE_ATTR_RW(local_hbm_mode);

static ssize_t local_hbm_max_timeout_show(struct device *dev,
					  struct device_attribute *attr,
					  char *buf)
{
	return sysfs_emit(buf, "%u\n", HK3_LHBM_TIMEOUT_MS);
}
static DEVICE_ATTR_RO(local_hbm_max_timeout);

static struct attribute *hk3_bl_attrs[] = {
	&dev_attr_local_hbm_mode.attr,
	&dev_attr_local_hbm_max_timeout.attr,
	NULL
};

static const struct attribute_group hk3_bl_group = {
	.attrs = hk3_bl_attrs,
};

static int hk3_bl_update_status(struct backlight_device *bl)
{
	struct hk3 *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);

	/* below Google's normal range, but above 0: its lowest level */
	if (brightness && brightness < HK3_MIN_BRIGHTNESS)
		brightness = HK3_MIN_BRIGHTNESS;

	guard(mutex)(&ctx->lock);
	/*
	 * If the off command fails, pixel off (0x22) below should end the
	 * circle; that is not verified on hardware.
	 */
	if (!brightness || backlight_is_blank(bl))
		hk3_lhbm_stop(ctx, false);
	ctx->brightness = brightness;
	/* asleep: the level is kept and sent on wake */
	if (!ctx->awake)
		return 0;
	hk3_lhbm_clear_stale(ctx);
	/*
	 * If the off command failed, LHBM stays on and the work retries it;
	 * the panel stays awake in pixel off, so the retry can reach it.
	 */
	hk3_write_brightness(ctx, &dsi_ctx);
	/*
	 * The DSI host does not take commands yet (gs-dsim-cmd's allow_tx):
	 * the level is kept, as when asleep, and sent with the next write.
	 */
	if (dsi_ctx.accum_err == -EPERM)
		return 0;

	return dsi_ctx.accum_err;
}

static const struct backlight_ops hk3_bl_ops = {
	.update_status = hk3_bl_update_status,
};

static int hk3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = HK3_DEFAULT_BRIGHTNESS,
		.max_brightness = HK3_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct hk3 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct hk3, panel, &hk3_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	ctx->brightness = HK3_DEFAULT_BRIGHTNESS;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the bootloader left it out of sleep with the display on */
	ctx->awake = true;
	ctx->display_on = true;
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;
	ctx->panel.prepare_prev_first = true;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &hk3_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl), "failed to register backlight\n");
	ctx->bl = bl;
	ctx->panel.backlight = bl;
	/* after the backlight, so the timer is cancelled before it goes away */
	ret = devm_delayed_work_autocancel(dev, &ctx->lhbm_off_work,
					   hk3_lhbm_off_work);
	if (ret)
		return ret;
	ctx->pm_nb.notifier_call = hk3_pm_notify;
	ret = register_pm_notifier(&ctx->pm_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, hk3_pm_unregister, ctx);
	if (ret)
		return ret;
	ret = devm_device_add_group(&bl->dev, &hk3_bl_group);
	if (ret)
		return ret;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void hk3_remove(struct mipi_dsi_device *dsi)
{
	struct hk3 *ctx = mipi_dsi_get_drvdata(dsi);

	/* no LHBM command after the detach */
	scoped_guard(mutex, &ctx->lock) {
		ctx->removing = true;
		hk3_lhbm_stop(ctx, true);
	}
	cancel_delayed_work_sync(&ctx->lhbm_off_work);
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id hk3_of_match[] = {
	{ .compatible = "google,hk3" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, hk3_of_match);

static struct mipi_dsi_driver hk3_driver = {
	.probe = hk3_probe,
	.remove = hk3_remove,
	.driver = {
		.name = "panel-google-hk3",
		.of_match_table = hk3_of_match,
	},
};
module_mipi_dsi_driver(hk3_driver);

MODULE_DESCRIPTION("Google HK3 DSI command mode panel");
MODULE_LICENSE("GPL");
