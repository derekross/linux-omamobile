// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT3658 and FT3683U touchscreen driver (SPI)
 *
 * The FT3658 is the touch controller of the Google Pixel 7, the FT3683U
 * that of the Google Pixel 10a. The protocol follows Google's GPL FocalTech
 * driver for Pixel devices (kernel/google-modules/touch/focaltech_touch:
 * ft3658/ on branch android-gs-pantah-6.1-android16, ft3683u/ on branch
 * android-gs-tegu-6.1-android16; focaltech_spi.c for the framing,
 * focaltech_core.c for the power sequence and the report):
 *   Copyright (c) 2012-2020, FocalTech Systems, Ltd.
 *
 * The controller runs its own firmware from flash; this driver powers it
 * up, waits for it to answer and reads touch reports. It never writes the
 * firmware. Power follows Google's driver: AVDD, then VDD, 1 ms, then reset
 * released; reset is asserted again before the supplies go off.
 *
 * A register read is one full-duplex transfer:
 *
 *	tx: address | 0xa0 (read, CRC) | length (2, BE) | 3 dummy | ...
 *	rx:   ...   |  ...  |   ...  | status |  ...   | data | CRC-16 (2, LE)
 *
 * where the status byte (rx[3]) has 0xa0 clear on success, and the CRC
 * (CRC-16/CCITT, reflected, initial value 0xffff) covers the data. A
 * transfer longer than 64 bytes is padded to a multiple of 4, and the length
 * field then counts the padding too.
 *
 * The controller pulls its interrupt line low when a report is ready. A
 * report is read from address 0x01. Byte 1 holds the number of touches in
 * its low nibble. On the FT3658 the points follow from byte 2, up to ten
 * 6-byte points:
 *
 *	event (2 bits) | x (12) | id (4) | y (12) | pressure | area
 *
 * The FT3683U's firmware names its format in the high nibble of byte 1.
 * Format 0 is the same six-byte point, from byte 3. Format 2 lists the
 * touches present, the count in byte 1, as 8-byte points from byte 4, with
 * the position in sixteenths of a pixel:
 *
 *	event (2) | x[15:12] | x[11:4] | id (4) | y[15:12] | y[11:4] |
 *	x[3:0] y[3:0] | major (7) | minor (7) | orientation
 *
 * Both chips answer 0x56 at register 0xa3; register 0x9f tells them apart.
 * The FT3683U's firmware starts with its interrupt off (register 0xeb at
 * 0), so the driver turns it on once the chip answers.
 *
 * Tap to wake (FT3683U): with the panel off, the firmware stops scanning a
 * few seconds after the last touch. When the touchscreen follows its panel
 * (a "panel" property), the driver puts the chip in Google's low-power
 * gesture mode ("LP active": 0xa5 at 0, 0xd0 at 1, 0x86 at 0) as the panel
 * powers off, and back in its reset state (0xd0 at 0, 0xa5 at 1, 0x86 at 1)
 * once the panel is on again. In gesture mode the chip raises the interrupt
 * for each tap only, with a 14-byte record at 0xe1: id (0x25 for a tap), x
 * and y (16 bits each, big-endian, in the units of the touch reports), and
 * at byte 8 a 1 that marks the record valid. Each tap is reported as a short
 * touch, so user space sees a double tap as two taps. The low-power "idle"
 * scan (0xa5 at 1, 0x86 at 3) misses most taps, so it isn't used.
 */

#include <drm/drm_panel.h>
#include <linux/cache.h>
#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/string_choices.h>
#include <linux/unaligned.h>

#define FT3658_REG_TOUCH_DATA	0x01
#define FT3658_REG_CHIP_ID2	0x9f
#define FT3658_REG_CHIP_ID	0xa3
#define FT3658_REG_FW_VER	0xa6
#define FT3658_REG_IRQ_ONOFF	0xeb

/* FT3683U gesture mode, as in Google's gti_set_scan_mode() */
#define FT3683U_REG_MONITOR	0x86
#define FT3683U_REG_POWER	0xa5
#define FT3683U_REG_GESTURE_EN	0xd0
#define FT3683U_REG_GESTURE	0xe1
#define FT3683U_GESTURE_LEN	14
#define FT3683U_GESTURE_VALID	8
#define FT3683U_GESTURE_TAP	0x25

#define FT3658_CHIP_ID		0x56
#define FT3683U_CHIP_ID2	0x72

#define FT3658_READ_CMD		0xa0
#define FT3658_WRITE_CMD	0x00
#define FT3658_STATUS_ERR	0xa0
#define FT3658_HEADER_LEN	4
#define FT3658_DUMMY_LEN	3
#define FT3658_DATA_POS		(FT3658_HEADER_LEN + FT3658_DUMMY_LEN)
#define FT3658_CRC_LEN		2

#define FT3658_MAX_TOUCHES	10
#define FT3658_POINT_LEN	6
/* touch count, then the points; Google's driver reads 90 bytes */
#define FT3658_REPORT_LEN	90
#define FT3658_BUF_LEN		ALIGN(FT3658_DATA_POS + FT3658_REPORT_LEN + FT3658_CRC_LEN, 4)

/* the touch part of Google's FT3683U buffer, before its heatmap */
#define FT3683U_REPORT_LEN	84
#define FT3683U_POINT_LEN	8
#define FT3683U_POINTS_V2	4
#define FT3683U_POINTS_V0	3
#define FT3683U_FORMAT_V0	0
#define FT3683U_FORMAT_V2	2
/* format 2 reports sixteenths of a pixel, format 0 whole pixels */
#define FT3683U_SUBPIXEL	16

#define FT3658_EVENT_DOWN	0
#define FT3658_EVENT_UP		1
#define FT3658_EVENT_CONTACT	2

#define FT3658_POWER_US		1000
#define FT3658_BOOT_MS		200
#define FT3658_READY_TRIES	10
#define FT3658_READY_MS		20
#define FT3658_CS_HIGH_US	150

struct ft3658;

struct ft3658_chip {
	const char *name;
	u8 chip_id2;		/* 0: not checked */
	bool irq_off_at_reset;	/* the firmware starts with 0xeb at 0 */
	bool tap_wake;		/* has the gesture mode for tap to wake */
	size_t report_len;
	/* reports the touches; false: an invalid report, nothing to sync */
	bool (*report)(struct ft3658 *ts);
};

struct ft3658 {
	const struct ft3658_chip *chip;
	struct spi_device *spi;
	struct input_dev *input;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd;
	struct regulator *avdd;
	struct touchscreen_properties prop;
	/*
	 * From ft3658_suspend() to ft3658_resume() nothing reads or writes
	 * the chip, since the SPI controller may already be suspended: an
	 * interrupt only reports the wakeup (power/wakeup enabled), and a
	 * gesture mode change waits for the resume.
	 */
	bool suspended;
	bool irq_deferred;
	bool irq_off;		/* the suspend turned the interrupt off */
	bool wake_armed;
	/* the panel is off (want_tap); the chip is in gesture mode (tap_mode) */
	struct mutex mode_lock;
	bool want_tap;
	bool tap_mode;
	struct drm_panel_follower follower;
	u8 report[FT3658_REPORT_LEN];
	/* SPI buffers, DMA-safe: each on its own DMA alignment boundary */
	u8 tx[FT3658_BUF_LEN] __aligned(ARCH_DMA_MINALIGN);
	u8 rx[FT3658_BUF_LEN] __aligned(ARCH_DMA_MINALIGN);
};

static int ft3658_read(struct ft3658 *ts, u8 addr, u8 *data, size_t len)
{
	size_t xfer_len = FT3658_DATA_POS + len + FT3658_CRC_LEN;
	size_t data_len = len;
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.bits_per_word = 8,
	};
	u16 crc;
	int ret;

	if (xfer_len > 64) {
		data_len += ALIGN(xfer_len, 4) - xfer_len;
		xfer_len = ALIGN(xfer_len, 4);
	}
	if (xfer_len > FT3658_BUF_LEN)
		return -EINVAL;

	memset(ts->tx, 0, xfer_len);
	ts->tx[0] = addr;
	ts->tx[1] = FT3658_READ_CMD;
	ts->tx[2] = data_len >> 8;
	ts->tx[3] = data_len & 0xff;
	xfer.len = xfer_len;

	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	fsleep(FT3658_CS_HIGH_US);
	if (ret)
		return ret;

	if (ts->rx[3] & FT3658_STATUS_ERR)
		return -EIO;

	crc = crc_ccitt(0xffff, &ts->rx[FT3658_DATA_POS],
			xfer_len - FT3658_DATA_POS - FT3658_CRC_LEN);
	if (crc != get_unaligned_le16(&ts->rx[xfer_len - FT3658_CRC_LEN]))
		return -EBADMSG;

	memcpy(data, &ts->rx[FT3658_DATA_POS], len);
	return 0;
}

static int ft3658_read_reg(struct ft3658 *ts, u8 addr, u8 *val)
{
	return ft3658_read(ts, addr, val, 1);
}

/* One register: header (address, write command, length), dummies, value */
static int ft3658_write_reg(struct ft3658 *ts, u8 addr, u8 val)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = FT3658_DATA_POS + 1,
		.bits_per_word = 8,
	};
	int ret;

	memset(ts->tx, 0, xfer.len);
	ts->tx[0] = addr;
	ts->tx[1] = FT3658_WRITE_CMD;
	ts->tx[3] = 1;
	ts->tx[FT3658_DATA_POS] = val;

	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	fsleep(FT3658_CS_HIGH_US);
	if (ret)
		return ret;

	return ts->rx[3] & FT3658_STATUS_ERR ? -EIO : 0;
}

/* Called with reset asserted */
static int ft3658_power_on(struct ft3658 *ts)
{
	int ret;

	ret = regulator_enable(ts->avdd);
	if (ret)
		return ret;

	ret = regulator_enable(ts->vdd);
	if (ret) {
		regulator_disable(ts->avdd);
		return ret;
	}

	usleep_range(FT3658_POWER_US, 2 * FT3658_POWER_US);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	msleep(FT3658_BOOT_MS);
	return 0;
}

static void ft3658_power_off(void *data)
{
	struct ft3658 *ts = data;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	usleep_range(FT3658_POWER_US, 2 * FT3658_POWER_US);
	regulator_disable(ts->avdd);
	regulator_disable(ts->vdd);
}

static int ft3658_wait_ready(struct ft3658 *ts)
{
	u8 id = 0;
	int i, ret = -ETIMEDOUT;

	for (i = 0; i < FT3658_READY_TRIES; i++) {
		ret = ft3658_read_reg(ts, FT3658_REG_CHIP_ID, &id);
		if (!ret && id == FT3658_CHIP_ID)
			break;
		msleep(FT3658_READY_MS);
	}
	if (i == FT3658_READY_TRIES) {
		dev_err(&ts->spi->dev, "no answer from the controller (id 0x%02x): %d\n",
			id, ret);
		return ret ?: -ENODEV;
	}

	if (!ts->chip->chip_id2)
		return 0;

	ret = ft3658_read_reg(ts, FT3658_REG_CHIP_ID2, &id);
	if (ret)
		return ret;
	if (id != ts->chip->chip_id2) {
		dev_err(&ts->spi->dev, "not an %s (chip id 0x%02x%02x)\n",
			ts->chip->name, FT3658_CHIP_ID, id);
		return -ENODEV;
	}
	return 0;
}

static void ft3658_report_point(struct ft3658 *ts, unsigned int id,
				unsigned int event, unsigned int x,
				unsigned int y, unsigned int major)
{
	input_mt_slot(ts->input, id);
	if (event == FT3658_EVENT_DOWN || event == FT3658_EVENT_CONTACT) {
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(ts->input, &ts->prop, x, y, true);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, major);
	} else {
		input_mt_report_slot_inactive(ts->input);
	}
}

/* Six-byte points from @start, until the first unused id */
static void ft3658_report_v0(struct ft3658 *ts, unsigned int start,
			     unsigned int scale)
{
	unsigned int i;

	for (i = 0; i < FT3658_MAX_TOUCHES; i++) {
		const u8 *p = &ts->report[start + i * FT3658_POINT_LEN];
		unsigned int id = p[2] >> 4;

		if (id >= FT3658_MAX_TOUCHES)
			break;

		ft3658_report_point(ts, id, p[0] >> 6,
				    (((p[0] & 0x0f) << 8) | p[1]) * scale,
				    (((p[2] & 0x0f) << 8) | p[3]) * scale,
				    p[5] >> 1);
	}
}

static bool ft3658_report(struct ft3658 *ts)
{
	/* report[0] mirrors byte 1 of Google's buffer: [1] is the count */
	if ((ts->report[1] & 0x0f) > FT3658_MAX_TOUCHES)
		return false;

	ft3658_report_v0(ts, 2, 1);
	return true;
}

static const u8 *ft3683u_point_v2(struct ft3658 *ts, unsigned int i)
{
	return &ts->report[FT3683U_POINTS_V2 + i * FT3683U_POINT_LEN];
}

static bool ft3683u_report(struct ft3658 *ts)
{
	unsigned int format = ts->report[1] >> 4;
	unsigned int count = ts->report[1] & 0x0f;
	unsigned int i;

	if (count > FT3658_MAX_TOUCHES)
		return false;

	switch (format) {
	case FT3683U_FORMAT_V0:
		ft3658_report_v0(ts, FT3683U_POINTS_V0, FT3683U_SUBPIXEL);
		return true;
	case FT3683U_FORMAT_V2:
		/* the whole list first: a bad id leaves every slot as it was */
		for (i = 0; i < count; i++)
			if (ft3683u_point_v2(ts, i)[2] >> 4 >= FT3658_MAX_TOUCHES)
				return false;

		for (i = 0; i < count; i++) {
			const u8 *p = ft3683u_point_v2(ts, i);

			ft3658_report_point(ts, p[2] >> 4, p[0] >> 6,
					    ((p[0] & 0x0f) << 12) | (p[1] << 4) | (p[4] >> 4),
					    ((p[2] & 0x0f) << 12) | (p[3] << 4) | (p[4] & 0x0f),
					    (p[5] >> 1) & 0x7f);
		}
		return true;
	default:
		dev_warn_ratelimited(&ts->spi->dev, "unknown report format %u\n",
				     format);
		return false;
	}
}

/* A tap in gesture mode, reported as a short touch in slot 0 */
static void ft3683u_report_tap(struct ft3658 *ts)
{
	u8 g[FT3683U_GESTURE_LEN];
	int ret;

	ret = ft3658_read(ts, FT3683U_REG_GESTURE, g, sizeof(g));
	if (ret) {
		dev_err_ratelimited(&ts->spi->dev, "gesture read failed: %d\n", ret);
		return;
	}
	if (g[FT3683U_GESTURE_VALID] != 1 || g[0] != FT3683U_GESTURE_TAP) {
		dev_dbg(&ts->spi->dev, "gesture %*ph ignored\n", (int)sizeof(g), g);
		return;
	}

	input_mt_slot(ts->input, 0);
	input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
	touchscreen_report_pos(ts->input, &ts->prop, get_unaligned_be16(&g[1]),
			       get_unaligned_be16(&g[3]), true);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	input_mt_slot(ts->input, 0);
	input_mt_report_slot_inactive(ts->input);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

/* Into or out of gesture mode; mode_lock held, not suspended */
static void ft3683u_set_tap_mode(struct ft3658 *ts, bool on)
{
	int irq = ts->spi->irq;
	int ret;

	lockdep_assert_held(&ts->mode_lock);

	/* no report read while the mode changes */
	disable_irq(irq);
	if (on)
		ret = ft3658_write_reg(ts, FT3683U_REG_POWER, 0) ?:
		      ft3658_write_reg(ts, FT3683U_REG_GESTURE_EN, 1) ?:
		      ft3658_write_reg(ts, FT3683U_REG_MONITOR, 0);
	else
		ret = ft3658_write_reg(ts, FT3683U_REG_GESTURE_EN, 0) ?:
		      ft3658_write_reg(ts, FT3683U_REG_POWER, 1) ?:
		      ft3658_write_reg(ts, FT3683U_REG_MONITOR, 1);
	if (ret) {
		dev_err(&ts->spi->dev, "cannot turn gesture mode %s: %d\n",
			str_on_off(on), ret);
	} else {
		WRITE_ONCE(ts->tap_mode, on);
		/* a finger down as the panel went off is up now */
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
	}
	enable_irq(irq);
}

static void ft3683u_want_tap(struct ft3658 *ts, bool on)
{
	guard(mutex)(&ts->mode_lock);
	ts->want_tap = on;
	if (!ts->suspended && ts->tap_mode != on)
		ft3683u_set_tap_mode(ts, on);
}

static int ft3683u_panel_prepared(struct drm_panel_follower *follower)
{
	ft3683u_want_tap(container_of(follower, struct ft3658, follower), false);
	return 0;
}

static int ft3683u_panel_unpreparing(struct drm_panel_follower *follower)
{
	ft3683u_want_tap(container_of(follower, struct ft3658, follower), true);
	return 0;
}

static const struct drm_panel_follower_funcs ft3683u_follower_funcs = {
	.panel_prepared = ft3683u_panel_prepared,
	.panel_unpreparing = ft3683u_panel_unpreparing,
};

static irqreturn_t ft3658_irq(int irq, void *dev_id)
{
	struct ft3658 *ts = dev_id;
	int ret;

	if (READ_ONCE(ts->suspended)) {
		/*
		 * No read before resume. Keep the line off until then, and
		 * report the wakeup: a suspend still in progress is aborted,
		 * and in suspend-to-idle the IRQ core has already counted it.
		 */
		disable_irq_nosync(irq);
		WRITE_ONCE(ts->irq_deferred, true);
		pm_wakeup_dev_event(&ts->spi->dev, 0, true);
		return IRQ_HANDLED;
	}

	if (READ_ONCE(ts->tap_mode)) {
		ft3683u_report_tap(ts);
		return IRQ_HANDLED;
	}

	ret = ft3658_read(ts, FT3658_REG_TOUCH_DATA, ts->report,
			  ts->chip->report_len);
	if (ret) {
		dev_err_ratelimited(&ts->spi->dev, "report read failed: %d\n", ret);
		return IRQ_HANDLED;
	}

	/* a report that isn't valid changes no slot, so it gets no sync */
	if (!ts->chip->report(ts))
		return IRQ_HANDLED;

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	return IRQ_HANDLED;
}

static int ft3658_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct ft3658 *ts;
	u8 fw = 0;
	int ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->chip = spi_get_device_match_data(spi);
	if (!ts->chip)
		return -ENODEV;
	ts->spi = spi;
	spi_set_drvdata(spi, ts);
	ret = devm_mutex_init(dev, &ts->mode_lock);
	if (ret)
		return ret;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	/* Held in reset until the supplies are up */
	ts->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ts->reset_gpio),
				     "cannot get the reset GPIO\n");

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd), "cannot get vdd\n");

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd), "cannot get avdd\n");

	ret = ft3658_power_on(ts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable the supplies\n");

	ret = devm_add_action_or_reset(dev, ft3658_power_off, ts);
	if (ret)
		return ret;

	ret = ft3658_wait_ready(ts);
	if (ret)
		return ret;
	/*
	 * The FT3683U's firmware comes out of reset with its interrupt off
	 * (register 0xeb reads 0): it scans, but never raises the line.
	 */
	if (ts->chip->irq_off_at_reset) {
		ret = ft3658_write_reg(ts, FT3658_REG_IRQ_ONOFF, 1);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot turn the interrupt on\n");
	}

	ft3658_read_reg(ts, FT3658_REG_FW_VER, &fw);
	dev_info(dev, "%s, chip id 0x%02x, firmware 0x%02x\n",
		 ts->chip->name, FT3658_CHIP_ID, fw);

	ts->input = devm_input_allocate_device(dev);
	if (!ts->input)
		return -ENOMEM;
	ts->input->name = devm_kasprintf(dev, GFP_KERNEL, "FocalTech %s",
					 ts->chip->name);
	if (!ts->input->name)
		return -ENOMEM;
	ts->input->id.bustype = BUS_SPI;

	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(ts->input, EV_ABS, ABS_MT_POSITION_Y);
	input_set_abs_params(ts->input, ABS_MT_TOUCH_MAJOR, 0, 127, 0, 0);
	touchscreen_parse_properties(ts->input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y)
		return dev_err_probe(dev, -EINVAL,
				     "touchscreen-size-x/-y are required\n");

	ret = input_mt_init_slots(ts->input, FT3658_MAX_TOUCHES,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, spi->irq, NULL, ft3658_irq,
					IRQF_ONESHOT, "ft3658", ts);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the interrupt\n");

	/* Able to wake the system on a touch; off until user space asks. */
	device_set_wakeup_capable(dev, true);

	ret = input_register_device(ts->input);
	if (ret)
		return ret;

	/* Tap to wake: gesture mode while the panel is off */
	if (ts->chip->tap_wake && drm_is_panel_follower(dev)) {
		ts->follower.funcs = &ft3683u_follower_funcs;
		ret = devm_drm_panel_add_follower(dev, &ts->follower);
		if (ret)
			return dev_err_probe(dev, ret, "cannot follow the panel\n");
	}

	return 0;
}

/*
 * Keep the interrupt from reading anything across system sleep: it can fire
 * after the SPI controller has suspended, and the read then fails
 * ("report read failed: -108").
 *
 * By default the interrupt is simply off. When user space has enabled the
 * device as a wakeup source (power/wakeup), it stays on and armed for wakeup
 * instead, so a touch wakes the system from suspend-to-idle: with the panel
 * off, a tap in gesture mode (FT3683U). What raised the interrupt is read at
 * resume in gesture mode, so the tap that woke the system is reported; a
 * touch report is not, and the next one raises the interrupt again.
 */
static int ft3658_suspend(struct device *dev)
{
	struct ft3658 *ts = dev_get_drvdata(dev);
	int irq = ts->spi->irq;

	scoped_guard(mutex, &ts->mode_lock)
		WRITE_ONCE(ts->suspended, true);

	if (!device_may_wakeup(dev)) {
		disable_irq(irq);
		ts->irq_off = true;
		return 0;
	}

	/* A thread already reading finishes before the bus can suspend. */
	synchronize_irq(irq);
	ts->wake_armed = !enable_irq_wake(irq);
	if (!ts->wake_armed)
		dev_warn(dev, "could not arm the touch interrupt for wakeup\n");
	return 0;
}

static int ft3658_resume(struct device *dev)
{
	struct ft3658 *ts = dev_get_drvdata(dev);
	int irq = ts->spi->irq;

	if (ts->wake_armed) {
		disable_irq_wake(irq);
		ts->wake_armed = false;
	}
	/* The IRQ thread can't be in its deferral once this returns. */
	synchronize_irq(irq);

	guard(mutex)(&ts->mode_lock);
	WRITE_ONCE(ts->suspended, false);
	if (ts->irq_deferred) {
		ts->irq_deferred = false;
		if (ts->tap_mode)
			ft3683u_report_tap(ts);
		enable_irq(irq);
	}
	if (ts->irq_off) {
		ts->irq_off = false;
		enable_irq(irq);
	}
	if (ts->tap_mode != ts->want_tap)
		ft3683u_set_tap_mode(ts, ts->want_tap);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft3658_pm_ops, ft3658_suspend, ft3658_resume);

static const struct ft3658_chip ft3658_chip = {
	.name = "FT3658",
	.report_len = FT3658_REPORT_LEN,
	.report = ft3658_report,
};

static const struct ft3658_chip ft3683u_chip = {
	.name = "FT3683U",
	.chip_id2 = FT3683U_CHIP_ID2,
	.irq_off_at_reset = true,
	.tap_wake = true,
	.report_len = FT3683U_REPORT_LEN,
	.report = ft3683u_report,
};

static const struct of_device_id ft3658_of_match[] = {
	{ .compatible = "focaltech,ft3658", .data = &ft3658_chip },
	{ .compatible = "focaltech,ft3683u", .data = &ft3683u_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, ft3658_of_match);

static const struct spi_device_id ft3658_spi_ids[] = {
	{ "ft3658", (kernel_ulong_t)&ft3658_chip },
	{ "ft3683u", (kernel_ulong_t)&ft3683u_chip },
	{ }
};
MODULE_DEVICE_TABLE(spi, ft3658_spi_ids);

static struct spi_driver ft3658_driver = {
	.driver = {
		.name = "ft3658",
		.of_match_table = ft3658_of_match,
		.pm = pm_sleep_ptr(&ft3658_pm_ops),
	},
	.id_table = ft3658_spi_ids,
	.probe = ft3658_probe,
};
module_spi_driver(ft3658_driver);

MODULE_DESCRIPTION("FocalTech FT3658 and FT3683U touchscreen driver");
MODULE_LICENSE("GPL");
