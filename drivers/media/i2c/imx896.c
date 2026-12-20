// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX896 image sensor driver
 *
 * The IMX896 is a 50 MP Sony Bayer sensor with a MIPI CSI-2 C-PHY
 * (3-lane on oulu) or D-PHY output. Its initialisation and readout-mode
 * register lists are not public; as with the Samsung sensors in
 * imx896.c, they are loaded from a data file the user generates from
 * their own phone's software (tools/extract-camera-data in the Omarchy
 * Mobile project; the oulu Aldi HAL profile is new work), named by the
 * device tree's firmware-name. The file uses the project's version 2
 * "OSCS" layout: struct imx896_fw_header, mode records, register records
 * { u16 addr; u16 val; u8 delay_ms; u8 width; u16 reserved; } with width
 * 1 (IMX896's 8-bit data registers) or 2.
 *
 * The control registers are the standard Sony CCS-like ones: 16-bit
 * register addresses, chip ID at 0x0016 (raw 0x0896, MediaTek's ID is
 * 0x0898), streaming at 0x0100, integration time at 0x0202, analogue
 * gain at 0x0204 (raw register code; 1x is not 1 in this control yet),
 * frame length 0x0340, line length 0x0342 and test pattern 0x0601.
 *
 * Based on drivers/media/i2c/imx896.c (GPL-2.0-only, Omarchy Mobile).
 */
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

#include "imx896-regs.h"

#define IMX896_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX896_CHIP_ID			0x0896
#define IMX896_REG_HW_REVISION		CCI_REG8(0x0018)
#define IMX896_HW_REVISION_MP		BIT(4)
#define IMX896_NUM_DATA_LANES		3
#define IMX896_REG_FRAME_COUNT		CCI_REG16(0x0005)
#define IMX896_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX896_MODE_STANDBY		0x00
#define IMX896_MODE_STREAMING		0x01
#define IMX896_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX896_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX896_REG_DIGITAL_GAIN		CCI_REG16(0x020e)
#define IMX896_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX896_VFLIP			BIT(1)
#define IMX896_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX896_REG_LINE_LENGTH		CCI_REG16(0x0342)
#define IMX896_REG_TEST_PATTERN		CCI_REG8(0x0601)

/* Analogue gain is the raw 12-bit register code; the data file narrows it */
#define IMX896_AGAIN_MIN		0x0000
#define IMX896_AGAIN_MAX		0x3fff
#define IMX896_MCLK_FREQ		(24 * HZ_PER_MHZ)
#define IMX896_DGTL_GAIN_MIN		0x0100
#define IMX896_DGTL_GAIN_MAX		0x0fff
#define IMX896_DGTL_GAIN_DEFAULT	0x0100
#define IMX896_FLL_MAX			0xffff
/* Vertical blanking kept at the least, in lines */
#define IMX896_VBLANK_MIN		32
/* Default frame rate: a longer frame leaves room for indoor exposures */
#define IMX896_DEFAULT_FPS		30

#define IMX896_FW_MAGIC			0x5343534f	/* "OSCS" */
#define IMX896_FW_VERSION		2
#define IMX896_FW_REG_SIZE		8
#define IMX896_MAX_MODES		16
#define IMX896_MAX_REGS			8192

struct imx896_fw_header {
	__le32 magic;
	__le16 version;
	__le16 num_modes;
	__le16 chip_id;
	__le16 bayer;		/* 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR */
	__le16 again_min;
	__le16 again_max;
	__le16 exposure_margin;	/* lines below frame length */
	__le16 reserved;
	__le32 init_offset;	/* register records */
	__le32 init_count;
} __packed;

struct imx896_fw_mode {
	__le16 width;
	__le16 height;
	__le16 line_length;	/* pixel clocks */
	__le16 frame_length;	/* default, lines */
	__le32 pixel_rate;	/* pixels/s */
	__le32 link_freq;	/* Hz */
	u8 bpp;			/* 10 */
	u8 binning;		/* informative */
	__le16 reserved;
	__le32 regs_offset;
	__le32 regs_count;
} __packed;

struct imx896_reg {
	u16 addr;
	u16 val;
	u8 delay_ms;
	u8 width;
};

struct imx896_mode {
	u32 width;
	u32 height;
	u32 line_length;
	u32 table_line_length;	/* as the mode's list writes it */
	u32 frame_length;
	u32 min_frame_length;	/* the shortest VBLANK allows */
	u64 pixel_rate;
	s64 link_freq;
	struct v4l2_rect crop;	/* analogue crop, in pixel array coordinates */
	const struct imx896_reg *regs;
	unsigned int num_regs;
};

#define IMX896_MAX_SUPPLIES	7

/*
 * A part: its chip ID, its supplies in power-up order (the board supplies
 * vbb and vbuck first and optional, like any supply in optional), the
 * supply after which the first delay applies, whether reset is released
 * before the clock starts, the writes around the soft reset, and how its
 * modes address the pixel array.
 */
struct imx896_variant {
	const char *name;
	const char *model;		/* the subdev's name, for userspace */
	u16 chip_id;
	const char * const *supplies;
	unsigned int num_supplies;
	u32 optional;			/* bit per supply */
	int delay_supply;		/* index, or -1 */
	/* after delay_supply, after the supplies, after reset/clock, after the other */
	u32 delays_us[4];
	bool reset_before_clock;
	bool clock_first;		/* MCLK before supplies, per stock oulu */
	const u32 *supply_delays_us;	/* per-supply delay when clock_first */
	const u32 *supply_voltages_uv;	/* per-supply target voltage, or NULL */
	bool direct_page;		/* standard registers through 0xfcfc */
	bool clock_enable;		/* reset as the GN1, then enable the clock */
	u32 soft_reset_us;
	unsigned int crop_x_div;	/* x addresses per output column of a full mode */
};

/*
 * IMX896 on oulu, from the stock Motorola sensor driver's power sequence
 * (mot_imx896mipi_raw_Sensor.c): reset low, 24 MHz MCLK, DOVDD 1.8 V,
 * AVDD 1.8 V, AVDD2 2.8 V, DVDD 1.1 V, AFVDD 2.8 V, then reset high.
 * The data file supplies the manufacturer initialisation, including the
 * sensor's own reset sequence.
 */
static const char * const imx896_supplies[] = {
	"dovdd", "avdd", "avdd2", "dvdd", "afvdd",
};

static const u32 imx896_oulu_supply_delays_us[] = {
	1000, 1000, 3000, 9000, 0,
};

static const u32 imx896_oulu_supply_voltages_uv[] = {
	1800000, 1800000, 2800000, 1104000, 2800000,
};

static const struct imx896_variant imx896_variant = {
	.name = "IMX896",
	.model = "imx896",
	.chip_id = IMX896_CHIP_ID,
	.supplies = imx896_supplies,
	.num_supplies = ARRAY_SIZE(imx896_supplies),
	.optional = 0,
	.delay_supply = -1,
	.delays_us = { 0, 1000, 1000, 5000 },
	.reset_before_clock = false,
	.clock_first = true,
	.supply_delays_us = imx896_oulu_supply_delays_us,
	.supply_voltages_uv = imx896_oulu_supply_voltages_uv,
	.crop_x_div = 1,
};

static const u32 imx896_mbus_codes[] = {
	MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10, MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char * const imx896_test_pattern_menu[] = {
	"Disabled", "Solid Black",
};

struct imx896 {
	struct device *dev;
	const struct imx896_variant *var;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct clk *mclk;
	struct gpio_desc *reset;
	struct regulator *supplies[IMX896_MAX_SUPPLIES];
	u32 delays_us[4];		/* as in struct imx896_variant */
	bool vflip;			/* read the array out bottom to top */
	u32 max_line_mbps;		/* receiver's line throughput, MB/s; 0: none */
	struct device *lens;		/* lens-focus device powered while streaming */

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;

	const struct firmware *fw;
	u32 code;
	u32 exposure_margin;
	u16 again_min;
	u16 again_max;
	const struct imx896_reg *init_regs;
	unsigned int num_init_regs;
	struct imx896_mode modes[IMX896_MAX_MODES];
	unsigned int num_modes;
	const struct imx896_mode *mode;
	struct v4l2_rect native;	/* the pixel array the modes read from */
	s64 link_freqs[IMX896_MAX_MODES];
	unsigned int num_link_freqs;
};

/*
 * Bring-up: write only exposure, analogue gain and frame length from the
 * controls, as a set-up known to capture the main camera does; the
 * digital gains and a zero test pattern are then left as the tables set
 * them.
 */
static bool basic_ctrls;
module_param(basic_ctrls, bool, 0644);
MODULE_PARM_DESC(basic_ctrls, "Write no digital gain and no zero test pattern (bring-up)");

/*
 * Bring-up: up to eight 16-bit register writes after the mode's tables,
 * as "addr=value" pairs, e.g. "0x0312=2,0x0342=6000" (the output clock's
 * post-divider and a doubled line length: half the link rate). Not
 * reflected in the controls: the frame rate and exposure times change.
 */
static char *extra_regs = "";
module_param(extra_regs, charp, 0644);
MODULE_PARM_DESC(extra_regs, "Register writes after the mode tables, addr=val[,addr=val] (bring-up)");

static int imx896_extra_regs(struct imx896 *s)
{
	char *buf, *p, *tok;
	unsigned int n = 0;
	int ret = 0;

	if (!extra_regs || !*extra_regs)
		return 0;
	buf = kstrdup(extra_regs, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	p = buf;
	while ((tok = strsep(&p, ",")) && n < 8 && !ret) {
		char *eq = strchr(tok, '=');
		u16 addr, val;

		if (!eq)
			continue;
		*eq = 0;
		if (kstrtou16(tok, 0, &addr) || kstrtou16(eq + 1, 0, &val) ||
		    addr == 0x0100 || addr == 0x0601)
			continue;
		cci_write(s->regmap, CCI_REG16(addr), val, &ret);
		dev_info(s->dev, "extra write 0x%04x = 0x%04x: %d\n", addr, val, ret);
		n++;
	}
	kfree(buf);
	return ret;
}

static inline struct imx896 *to_imx896(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx896, sd);
}

/* -----------------------------------------------------------------------------
 * Data file
 */

static bool imx896_reserved_reg(u16 addr)
{
	/* streaming and the test pattern are this driver's to write */
	return addr == 0x0100 || addr == 0x0601;
}

static int imx896_parse_regs(struct imx896 *s, u32 offset, u32 count,
			     const struct imx896_reg **regs)
{
	const struct firmware *fw = s->fw;
	struct imx896_reg *out;
	const u8 *p;
	u32 i;

	if (!count || count > IMX896_MAX_REGS || offset > fw->size ||
	    count * IMX896_FW_REG_SIZE > fw->size - offset)
		return -EINVAL;

	out = devm_kcalloc(s->dev, count, sizeof(*out), GFP_KERNEL);
	if (!out)
		return -ENOMEM;

	p = fw->data + offset;
	for (i = 0; i < count; i++, p += IMX896_FW_REG_SIZE) {
		out[i].addr = get_unaligned_le16(p);
		out[i].val = get_unaligned_le16(p + 2);
		out[i].delay_ms = p[4];
		out[i].width = p[5];
		if (out[i].width != 1 && out[i].width != 2)
			return -EINVAL;
		if (out[i].width == 1 && out[i].val > 0xff)
			return -EINVAL;
		if (imx896_reserved_reg(out[i].addr))
			return -EINVAL;
	}

	*regs = out;

	return 0;
}

/*
 * A mode's analogue crop, from the CCS address registers its list writes
 * (x/y_addr_start 0x0344/0x0346, x/y_addr_end 0x0348/0x034a). The GN1's
 * and 3J1's horizontal addresses count the dual-pixel photodiodes, two per
 * output pixel (the GN1's full-width modes end at 16334 for 8160 pixels),
 * so they are halved; the vertical ones are taken as they are [I]. Only
 * reported to userspace. Without them: the output size at 0,0.
 */
static void imx896_mode_crop(struct imx896 *s, struct imx896_mode *mode)
{
	unsigned int div = s->var->crop_x_div;

	u16 addr[4] = { };
	bool seen[4] = { };
	unsigned int i;

	for (i = 0; i < mode->num_regs; i++) {
		const struct imx896_reg *r = &mode->regs[i];
		unsigned int n;

		if (r->width != 2 || r->addr < 0x0344 || r->addr > 0x034a ||
		    r->addr & 1)
			continue;
		n = (r->addr - 0x0344) / 2;
		addr[n] = r->val;
		seen[n] = true;
	}

	if (seen[0] && seen[1] && seen[2] && seen[3] &&
	    addr[2] > addr[0] && addr[3] > addr[1]) {
		mode->crop.left = addr[0] / div;
		mode->crop.top = addr[1];
		mode->crop.width = (addr[2] - addr[0] + div) / div;
		mode->crop.height = addr[3] - addr[1] + 1;
	} else {
		mode->crop = (struct v4l2_rect){ 0, 0, mode->width, mode->height };
	}
}

/*
 * A receiver that takes lines at no more than so many bytes a second needs
 * each line to last at least its size over that rate: lengthen the line
 * (more horizontal blanking at the same pixel clock) where the mode's is
 * shorter.
 *
 * The longer line takes no longer to read out, so the frame may keep the
 * mode's frame time: shorten the shortest frame length in proportion, down
 * to the active lines and IMX896_VBLANK_MIN of blanking, so that VBLANK can
 * ask for it. Without that the frame rate would top out at the mode's rate
 * over the stretch (the main camera's 120 fps binned mode at about 39 fps).
 * The default frame length stays as it was.
 */
static void imx896_limit_line_rate(struct imx896 *s, struct imx896_mode *mode)
{
	u64 bytes = DIV_ROUND_UP(mode->width * 10, 8);
	u64 min_ll;
	u32 ll, fl;

	if (!s->max_line_mbps)
		return;

	min_ll = DIV64_U64_ROUND_UP(mode->pixel_rate * bytes,
				    (u64)s->max_line_mbps * 1000000);
	if (min_ll <= mode->line_length || min_ll > 0xfff0)
		return;

	ll = ALIGN(min_ll, 2);
	fl = DIV_ROUND_UP(mode->frame_length * mode->line_length, ll);
	fl = max(fl, mode->height + IMX896_VBLANK_MIN);
	dev_dbg(s->dev, "%ux%u: line length %u -> %u, frame length %u -> %u\n",
		mode->width, mode->height, mode->line_length, ll,
		mode->frame_length, fl);
	mode->line_length = ll;
	mode->min_frame_length = min(fl, mode->frame_length);
}

static int imx896_parse_builtin(struct imx896 *s, const u16 (*pairs)[2],
				unsigned int count,
				const struct imx896_reg **out)
{
	struct imx896_reg *regs;
	unsigned int i;

	regs = devm_kcalloc(s->dev, count, sizeof(*regs), GFP_KERNEL);
	if (!regs)
		return -ENOMEM;
	for (i = 0; i < count; i++) {
		regs[i].addr = pairs[i][0];
		regs[i].val = pairs[i][1];
		regs[i].width = 1;
	}
	*out = regs;
	return 0;
}

static int imx896_set_builtin_mode(struct imx896 *s,
				   const u16 (*pairs)[2], unsigned int count,
				   u32 width, u32 height, u32 line_length,
				   u32 frame_length)
{
	struct imx896_mode *m = &s->modes[s->num_modes];
	int ret;

	memset(m, 0, sizeof(*m));
	m->width = width;
	m->height = height;
	m->line_length = line_length;
	m->table_line_length = line_length;
	m->frame_length = frame_length;
	m->min_frame_length = frame_length;
	m->pixel_rate = 1360000000;
	m->link_freq = 1200000000;
	m->crop = (struct v4l2_rect){ 0, 0, width, height };
	ret = imx896_parse_builtin(s, pairs, count, &m->regs);
	if (ret)
		return ret;
	m->num_regs = count;
	s->num_modes++;
	return 0;
}

static int imx896_load_builtin(struct imx896 *s)
{
	int ret;

	s->code = imx896_mbus_codes[3];	/* RAW_4CELL_HW_BAYER_B: BGGR */
	s->exposure_margin = 48;
	s->again_min = 0;
	s->again_max = 0x3f00;

	ret = imx896_parse_builtin(s, imx896_init_regs,
				   ARRAY_SIZE(imx896_init_regs),
				   &s->init_regs);
	if (ret)
		return ret;
	s->num_init_regs = ARRAY_SIZE(imx896_init_regs);

	ret = imx896_set_builtin_mode(s, imx896_preview_regs,
				      ARRAY_SIZE(imx896_preview_regs),
				      4096, 3072, 11904, 3791);
	if (ret)
		return ret;
	ret = imx896_set_builtin_mode(s, imx896_hs_video_regs,
				      ARRAY_SIZE(imx896_hs_video_regs),
				      2048, 1152, 4264, 2630);
	if (ret)
		return ret;
	ret = imx896_set_builtin_mode(s, imx896_custom1_regs,
				      ARRAY_SIZE(imx896_custom1_regs),
				      4096, 3072, 14032, 3225);
	if (ret)
		return ret;
	ret = imx896_set_builtin_mode(s, imx896_full_res_regs,
				      ARRAY_SIZE(imx896_full_res_regs),
				      8192, 6144, 14032, 6451);
	if (ret)
		return ret;

	s->native.width = 8192;
	s->native.height = 6144;
	dev_info(s->dev, "using built-in GPL IMX896 register tables\n");
	return 0;
}

static int imx896_load_data(struct imx896 *s)
{
	const struct imx896_fw_header *h;
	const char *name;
	unsigned int i;
	u16 bayer;
	int ret;

	ret = device_property_read_string(s->dev, "firmware-name", &name);
	if (ret)
		return imx896_load_builtin(s);

	ret = request_firmware(&s->fw, name, s->dev);
	if (ret) {
		dev_info(s->dev, "%s not found (%d), using built-in GPL IMX896 tables\n",
			 name, ret);
		return imx896_load_builtin(s);
	}

	if (s->fw->size < sizeof(*h))
		goto bad;
	h = (const void *)s->fw->data;
	if (le32_to_cpu(h->magic) != IMX896_FW_MAGIC ||
	    le16_to_cpu(h->version) != IMX896_FW_VERSION ||
	    le16_to_cpu(h->chip_id) != s->var->chip_id)
		goto bad;

	s->num_modes = le16_to_cpu(h->num_modes);
	if (!s->num_modes || s->num_modes > IMX896_MAX_MODES ||
	    sizeof(*h) + s->num_modes * sizeof(struct imx896_fw_mode) >
	    s->fw->size)
		goto bad;

	bayer = le16_to_cpu(h->bayer);
	if (bayer >= ARRAY_SIZE(imx896_mbus_codes))
		goto bad;
	/* a vertical flip starts the readout on the other row pair */
	s->code = imx896_mbus_codes[s->vflip ? bayer ^ 2 : bayer];
	s->exposure_margin = le16_to_cpu(h->exposure_margin);
	s->again_min = le16_to_cpu(h->again_min);
	s->again_max = le16_to_cpu(h->again_max);

	ret = imx896_parse_regs(s, le32_to_cpu(h->init_offset),
				le32_to_cpu(h->init_count), &s->init_regs);
	if (ret)
		goto bad;
	s->num_init_regs = le32_to_cpu(h->init_count);

	for (i = 0; i < s->num_modes; i++) {
		const struct imx896_fw_mode *m =
			(const void *)(s->fw->data + sizeof(*h)) + i * sizeof(*m);
		struct imx896_mode *mode = &s->modes[i];

		if (m->bpp != 10)
			goto bad;
		mode->width = le16_to_cpu(m->width);
		mode->height = le16_to_cpu(m->height);
		mode->line_length = le16_to_cpu(m->line_length);
		mode->frame_length = le16_to_cpu(m->frame_length);
		mode->min_frame_length = mode->frame_length;
		mode->table_line_length = mode->line_length;
		mode->pixel_rate = le32_to_cpu(m->pixel_rate);
		mode->link_freq = le32_to_cpu(m->link_freq);
		mode->num_regs = le32_to_cpu(m->regs_count);
		if (!mode->width || !mode->height ||
		    mode->line_length < mode->width ||
		    mode->frame_length < mode->height ||
		    !mode->pixel_rate || !mode->link_freq)
			goto bad;
		ret = imx896_parse_regs(s, le32_to_cpu(m->regs_offset),
					mode->num_regs, &mode->regs);
		if (ret)
			goto bad;

		imx896_mode_crop(s, mode);
		imx896_limit_line_rate(s, mode);
		s->native.width = max_t(u32, s->native.width,
					mode->crop.left + mode->crop.width);
		s->native.height = max_t(u32, s->native.height,
					 mode->crop.top + mode->crop.height);
	}

	return 0;

bad:
	dev_err(s->dev, "%s: not a valid %s data file\n", name, s->var->name);
	return -EINVAL;
}

static int imx896_check_link_freqs(struct imx896 *s)
{
	struct fwnode_handle *ep;
	struct v4l2_fwnode_endpoint bus = { .bus_type = V4L2_MBUS_UNKNOWN };
	unsigned int i, j;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(s->dev), NULL);
	if (!ep)
		return dev_err_probe(s->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus);
	fwnode_handle_put(ep);
	if (ret)
		return ret;

	if (bus.bus_type != V4L2_MBUS_CSI2_CPHY &&
	    bus.bus_type != V4L2_MBUS_CSI2_DPHY) {
		v4l2_fwnode_endpoint_free(&bus);
		return dev_err_probe(s->dev, -EINVAL, "not a CSI-2 endpoint\n");
	}

	if (bus.bus.mipi_csi2.num_data_lanes != IMX896_NUM_DATA_LANES) {
		ret = dev_err_probe(s->dev, -EINVAL,
				    "only %u data lanes are supported, got %u\n",
				    IMX896_NUM_DATA_LANES,
				    bus.bus.mipi_csi2.num_data_lanes);
		v4l2_fwnode_endpoint_free(&bus);
		return ret;
	}

	/* Only modes whose link frequency the board allows are offered. */
	for (i = 0; i < s->num_modes; i++) {
		for (j = 0; j < bus.nr_of_link_frequencies; j++)
			if (bus.link_frequencies[j] == s->modes[i].link_freq)
				break;
		if (j == bus.nr_of_link_frequencies) {
			dev_warn(s->dev, "mode %ux%u: link frequency %lld not in DT, dropped\n",
				 s->modes[i].width, s->modes[i].height,
				 s->modes[i].link_freq);
			s->modes[i].width = 0;
			continue;
		}
		for (j = 0; j < s->num_link_freqs; j++)
			if (s->link_freqs[j] == s->modes[i].link_freq)
				break;
		if (j == s->num_link_freqs)
			s->link_freqs[s->num_link_freqs++] = s->modes[i].link_freq;
	}

	v4l2_fwnode_endpoint_free(&bus);

	if (!s->num_link_freqs)
		return dev_err_probe(s->dev, -EINVAL, "no usable mode\n");

	return 0;
}

static const struct imx896_mode *imx896_find_mode(struct imx896 *s,
						  u32 width, u32 height)
{
	const struct imx896_mode *best = NULL;
	unsigned int i;
	u32 dist, best_dist = U32_MAX;

	for (i = 0; i < s->num_modes; i++) {
		const struct imx896_mode *m = &s->modes[i];

		if (!m->width)
			continue;
		dist = abs((int)m->width - (int)width) +
		       abs((int)m->height - (int)height);
		if (dist < best_dist) {
			best = m;
			best_dist = dist;
		}
	}

	return best;
}

static unsigned int imx896_link_freq_index(struct imx896 *s, s64 freq)
{
	unsigned int i;

	for (i = 0; i < s->num_link_freqs; i++)
		if (s->link_freqs[i] == freq)
			return i;

	return 0;
}

/* -----------------------------------------------------------------------------
 * Power
 */

static int imx896_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx896 *s = to_imx896(sd);
	const struct imx896_variant *v = s->var;
	int i, ret;

	gpiod_set_value_cansleep(s->reset, 1);

	if (v->clock_first) {
		ret = clk_prepare_enable(s->mclk);
		if (ret)
			goto err_reset;
		fsleep(1000);
	}

	for (i = 0; i < v->num_supplies; i++) {
		if (!s->supplies[i])
			continue;
		if (v->supply_voltages_uv && v->supply_voltages_uv[i]) {
			ret = regulator_set_voltage(s->supplies[i],
						    v->supply_voltages_uv[i],
						    v->supply_voltages_uv[i]);
			if (ret)
				goto err_supplies;
		}
		ret = regulator_enable(s->supplies[i]);
		if (ret)
			goto err_supplies;
		if (v->clock_first) {
			if (v->supply_delays_us && v->supply_delays_us[i])
				fsleep(v->supply_delays_us[i]);
		} else if (i == v->delay_supply) {
			fsleep(s->delays_us[0]);
		}
	}

	if (v->clock_first) {
		gpiod_set_value_cansleep(s->reset, 0);
		fsleep(s->delays_us[3]);
		return 0;
	}

	fsleep(s->delays_us[1]);

	if (v->reset_before_clock) {
		gpiod_set_value_cansleep(s->reset, 0);
		fsleep(s->delays_us[2]);
	}

	ret = clk_prepare_enable(s->mclk);
	if (ret) {
		i = v->num_supplies;
		goto err_supplies;
	}

	if (v->reset_before_clock) {
		fsleep(s->delays_us[3]);
	} else {
		fsleep(s->delays_us[2]);
		gpiod_set_value_cansleep(s->reset, 0);
		fsleep(s->delays_us[3]);
	}

	return 0;

err_supplies:
	while (--i >= 0)
		if (s->supplies[i])
			regulator_disable(s->supplies[i]);
	if (v->clock_first)
		clk_disable_unprepare(s->mclk);
err_reset:
	gpiod_set_value_cansleep(s->reset, 1);
	return ret;
}

static int imx896_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx896 *s = to_imx896(sd);
	int i;

	/*
	 * Stock: the GN1 stops its clock, 1 ms, then reset, 1 ms; the others
	 * take reset first, then the clock stops, 1 ms. The supplies follow
	 * in reverse.
	 */
	if (s->var->reset_before_clock) {
		clk_disable_unprepare(s->mclk);
		fsleep(1000);
		gpiod_set_value_cansleep(s->reset, 1);
	} else {
		gpiod_set_value_cansleep(s->reset, 1);
		clk_disable_unprepare(s->mclk);
	}
	fsleep(1000);

	for (i = s->var->num_supplies - 1; i >= 0; i--)
		if (s->supplies[i])
			regulator_disable(s->supplies[i]);

	return 0;
}

/* -----------------------------------------------------------------------------
 * Controls
 */

static int imx896_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx896 *s = container_of(ctrl->handler, struct imx896, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int max = s->mode->height + ctrl->val - s->exposure_margin;

		__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum, max,
					 s->exposure->step,
					 min(s->exposure->val, max));
	}

	/* Only write while powered (also covers probe, before runtime PM). */
	if (pm_runtime_get_if_in_use(s->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(s->regmap, IMX896_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(s->regmap, IMX896_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		if (basic_ctrls)
			break;
		cci_write(s->regmap, IMX896_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(s->regmap, IMX896_REG_FRAME_LENGTH,
			  s->mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		if (basic_ctrls && !ctrl->val)
			break;
		cci_write(s->regmap, IMX896_REG_TEST_PATTERN, ctrl->val ? 1 : 0, &ret);
		if (ctrl->val && !ret) {
			cci_write(s->regmap, CCI_REG8(0xa281), 0x01, &ret);
			cci_write(s->regmap, CCI_REG8(0xa282), 0x01, &ret);
			cci_write(s->regmap, CCI_REG8(0xa283), 0x01, &ret);
			cci_write(s->regmap, CCI_REG8(0xa284), 0x01, &ret);
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(s->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx896_ctrl_ops = {
	.s_ctrl = imx896_set_ctrl,
};

static void imx896_update_mode_ctrls(struct imx896 *s)
{
	const struct imx896_mode *m = s->mode;
	u32 hblank = m->line_length - m->width;
	u32 vblank = m->frame_length - m->height;
	u32 exp_max;
	u64 fll;

	/*
	 * The binned video modes run at 60 or 120 fps, which caps the
	 * exposure at 8-16 ms, and an application that doesn't ask for a
	 * frame duration leaves VBLANK alone: default to 30 fps where the
	 * mode can go faster, counting a stretched line's shorter frames
	 * (the 2032x1536 preview mode ran at 19.5 fps on its table's frame
	 * length).
	 */
	fll = div_u64(m->pixel_rate, (u64)m->line_length * IMX896_DEFAULT_FPS);
	if (fll > m->min_frame_length && fll <= IMX896_FLL_MAX)
		vblank = fll - m->height;

	__v4l2_ctrl_s_ctrl(s->link_freq, imx896_link_freq_index(s, m->link_freq));
	__v4l2_ctrl_s_ctrl_int64(s->pixel_rate, m->pixel_rate);
	__v4l2_ctrl_modify_range(s->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(s->vblank, m->min_frame_length - m->height,
				 IMX896_FLL_MAX - m->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(s->vblank, vblank);

	/* Start at the longest exposure the frame allows (see imx386) */
	exp_max = m->height + vblank - s->exposure_margin;
	__v4l2_ctrl_modify_range(s->exposure, s->exposure->minimum, exp_max,
				 s->exposure->step, exp_max);
	__v4l2_ctrl_s_ctrl(s->exposure, exp_max);
}

static int imx896_init_controls(struct imx896 *s)
{
	struct v4l2_ctrl_handler *hdl = &s->ctrls;
	struct v4l2_fwnode_device_properties props;
	const struct imx896_mode *m = s->mode;
	u16 again_min, again_max;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	s->link_freq = v4l2_ctrl_new_int_menu(hdl, &imx896_ctrl_ops,
					      V4L2_CID_LINK_FREQ,
					      s->num_link_freqs - 1, 0,
					      s->link_freqs);
	if (s->link_freq)
		s->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s->pixel_rate = v4l2_ctrl_new_std(hdl, &imx896_ctrl_ops,
					  V4L2_CID_PIXEL_RATE, 1, S64_MAX, 1,
					  m->pixel_rate);
	s->hblank = v4l2_ctrl_new_std(hdl, &imx896_ctrl_ops, V4L2_CID_HBLANK,
				      0, 0xffff, 1, 0);
	if (s->hblank)
		s->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	s->vblank = v4l2_ctrl_new_std(hdl, &imx896_ctrl_ops, V4L2_CID_VBLANK,
				      0, IMX896_FLL_MAX, 1, 0);
	s->exposure = v4l2_ctrl_new_std(hdl, &imx896_ctrl_ops,
					V4L2_CID_EXPOSURE, 1,
					m->frame_length - s->exposure_margin, 1,
					m->frame_length / 2);

	again_min = clamp_t(u16, s->again_min, IMX896_AGAIN_MIN,
			    IMX896_AGAIN_MAX);
	again_max = clamp_t(u16, s->again_max, again_min,
			    IMX896_AGAIN_MAX);
	v4l2_ctrl_new_std(hdl, &imx896_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  again_min, again_max, 1, again_min);
	v4l2_ctrl_new_std(hdl, &imx896_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX896_DGTL_GAIN_MIN, IMX896_DGTL_GAIN_MAX, 1,
			  IMX896_DGTL_GAIN_DEFAULT);
	v4l2_ctrl_new_std_menu_items(hdl, &imx896_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx896_test_pattern_menu) - 1,
				     0, 0, imx896_test_pattern_menu);

	ret = v4l2_fwnode_device_parse(s->dev, &props);
	if (!ret)
		v4l2_ctrl_new_fwnode_properties(hdl, &imx896_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	imx896_update_mode_ctrls(s);
	s->sd.ctrl_handler = hdl;

	return 0;
}

/* -----------------------------------------------------------------------------
 * Subdev
 */

static int imx896_write_table(struct imx896 *s, const struct imx896_reg *regs,
			      unsigned int n)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < n && !ret; i++) {
		u32 reg = regs[i].width == 1 ? CCI_REG8(regs[i].addr) :
					       CCI_REG16(regs[i].addr);

		cci_write(s->regmap, reg, regs[i].val, &ret);
		if (regs[i].delay_ms)
			msleep(regs[i].delay_ms);
	}

	return ret;
}

/*
 * Soft reset. The GN1 and GM5 select the standard page through the
 * indirect window's pointer and enable their clock after the reset, as
 * mainline s5kjn1 does for its sibling; the 3J1's own settings start with
 * the reset through the direct page.
 */
static int imx896_reset(struct imx896 *s)
{
	/* The data file's initialisation carries the sensor's reset sequence */
	return 0;
}

/* Back to the standard registers' page, and the board's readout direction */
static int imx896_post_tables(struct imx896 *s)
{
	int ret = 0;

	if (s->vflip)
		cci_write(s->regmap, IMX896_REG_ORIENTATION, IMX896_VFLIP, &ret);

	return ret;
}

/*
 * The focus actuator (lens-focus) stays powered while the sensor streams:
 * a lens controller that shares the module with the sensor (the
 * telephoto's SEM1215SA) powers only then, after the sensor, as stock
 * powers it inside the sensor's sequence. Best effort: a lens that doesn't
 * come up doesn't stop the stream.
 */
static void imx896_lens_get(struct imx896 *s)
{
	struct device_node *np;
	struct i2c_client *client;
	int ret;

	np = of_parse_phandle(s->dev->of_node, "lens-focus", 0);
	if (!np)
		return;
	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!client)
		return;
	if (!client->dev.driver) {
		put_device(&client->dev);
		return;
	}
	ret = pm_runtime_resume_and_get(&client->dev);
	if (ret) {
		dev_warn(s->dev, "lens %s didn't power up: %d\n",
			 dev_name(&client->dev), ret);
		put_device(&client->dev);
		return;
	}
	s->lens = &client->dev;
}

static void imx896_lens_put(struct imx896 *s)
{
	if (!s->lens)
		return;
	pm_runtime_put(s->lens);
	put_device(s->lens);
	s->lens = NULL;
}

static int imx896_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx896 *s = to_imx896(sd);
	int ret;

	ret = pm_runtime_resume_and_get(s->dev);
	if (ret)
		return ret;

	ret = imx896_reset(s);
	if (!ret)
		ret = imx896_write_table(s, s->init_regs, s->num_init_regs);
	if (!ret)
		ret = imx896_write_table(s, s->mode->regs, s->mode->num_regs);
	if (!ret)
		ret = imx896_post_tables(s);
	if (!ret && s->mode->line_length != s->mode->table_line_length)
		cci_write(s->regmap, IMX896_REG_LINE_LENGTH, s->mode->line_length, &ret);
	if (!ret)
		ret = imx896_extra_regs(s);
	if (!ret)
		ret = __v4l2_ctrl_handler_setup(&s->ctrls);
	if (!ret)
		imx896_lens_get(s);
	if (!ret)
		ret = cci_write(s->regmap, IMX896_REG_MODE_SELECT,
				IMX896_MODE_STREAMING, NULL);
	if (ret) {
		dev_err(s->dev, "stream on: %d\n", ret);
		imx896_lens_put(s);
		pm_runtime_put(s->dev);
		return ret;
	}

	/* Bring-up: is it streaming, and did the controls reach it? */
	{
		u64 mode = 0, fc0 = 0, fc1 = 0, fll = 0, exp = 0, again = 0;

		cci_read(s->regmap, IMX896_REG_MODE_SELECT, &mode, NULL);
		cci_read(s->regmap, IMX896_REG_FRAME_COUNT, &fc0, NULL);
		msleep(100);
		cci_read(s->regmap, IMX896_REG_FRAME_COUNT, &fc1, NULL);
		cci_read(s->regmap, IMX896_REG_FRAME_LENGTH, &fll, NULL);
		cci_read(s->regmap, IMX896_REG_EXPOSURE, &exp, NULL);
		cci_read(s->regmap, IMX896_REG_ANALOG_GAIN, &again, NULL);
		dev_info(s->dev, "streaming %ux%u: mode_select %llu, frame_count %llu -> %llu in 100 ms, mclk %lu Hz; frame_length %llu, exposure %llu, analogue gain 0x%llx\n",
			 s->mode->width, s->mode->height, mode, fc0, fc1,
			 clk_get_rate(s->mclk), fll, exp, again);
	}

	return 0;
}

static int imx896_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx896 *s = to_imx896(sd);
	u64 fc = 0;

	cci_read(s->regmap, IMX896_REG_FRAME_COUNT, &fc, NULL);
	dev_info(s->dev, "stopping: frame_count %llu\n", fc);
	cci_write(s->regmap, IMX896_REG_MODE_SELECT, IMX896_MODE_STANDBY, NULL);
	imx896_lens_put(s);
	pm_runtime_put(s->dev);

	return 0;
}

static void imx896_fill_fmt(struct imx896 *s, const struct imx896_mode *m,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->code = s->code;
	fmt->width = m->width;
	fmt->height = m->height;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx896_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = to_imx896(sd)->code;

	return 0;
}

static int imx896_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx896 *s = to_imx896(sd);
	unsigned int i, n = 0;

	if (fse->code != s->code)
		return -EINVAL;

	for (i = 0; i < s->num_modes; i++) {
		if (!s->modes[i].width)
			continue;
		if (n++ == fse->index) {
			fse->min_width = s->modes[i].width;
			fse->max_width = s->modes[i].width;
			fse->min_height = s->modes[i].height;
			fse->max_height = s->modes[i].height;
			return 0;
		}
	}

	return -EINVAL;
}

static int imx896_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *sdf)
{
	struct imx896 *s = to_imx896(sd);
	const struct imx896_mode *m;

	m = imx896_find_mode(s, sdf->format.width, sdf->format.height);
	if (!m)
		return -EINVAL;

	imx896_fill_fmt(s, m, &sdf->format);
	*v4l2_subdev_state_get_format(state, 0) = sdf->format;

	if (sdf->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		s->mode = m;
		imx896_update_mode_ctrls(s);
	}

	return 0;
}

static int imx896_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	struct imx896 *s = to_imx896(sd);
	const struct v4l2_mbus_framefmt *fmt;
	const struct imx896_mode *m;

	if (sel->pad)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		fmt = v4l2_subdev_state_get_format(state, 0);
		m = imx896_find_mode(s, fmt->width, fmt->height);
		if (!m)
			return -EINVAL;
		sel->r = m->crop;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = s->native;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx896_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct imx896 *s = to_imx896(sd);

	imx896_fill_fmt(s, s->mode, v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops imx896_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx896_pad_ops = {
	.enum_mbus_code = imx896_enum_mbus_code,
	.enum_frame_size = imx896_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx896_set_fmt,
	.get_selection = imx896_get_selection,
	.enable_streams = imx896_enable_streams,
	.disable_streams = imx896_disable_streams,
};

static const struct v4l2_subdev_ops imx896_subdev_ops = {
	.video = &imx896_video_ops,
	.pad = &imx896_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx896_internal_ops = {
	.init_state = imx896_init_state,
};

/* -----------------------------------------------------------------------------
 * Probe
 */

static int imx896_identify(struct imx896 *s)
{
	u64 id, rev;
	int ret;

	ret = cci_read(s->regmap, IMX896_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(s->dev, ret, "chip ID read failed\n");

	if (id != s->var->chip_id)
		return dev_err_probe(s->dev, -ENODEV,
				     "chip ID 0x%04llx, expected 0x%04x (%s)\n",
				     id, s->var->chip_id, s->var->name);

	dev_info(s->dev, "%s, model 0x%04llx%s\n", s->var->name, id,
		 s->vflip ? ", vertical flip" : "");

	ret = cci_read(s->regmap, IMX896_REG_HW_REVISION, &rev, NULL);
	if (ret)
		return dev_err_probe(s->dev, ret,
				     "hardware revision read failed\n");

	if (!(rev & IMX896_HW_REVISION_MP))
		dev_warn(s->dev,
			 "pre-production silicon (revision 0x%02llx), the initialisation table may not match\n",
			 rev);

	return 0;
}

static int imx896_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx896 *s;
	unsigned int i;
	int ret;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	s->dev = dev;
	s->var = device_get_match_data(dev);
	if (!s->var)
		return -ENODEV;

	v4l2_i2c_subdev_init(&s->sd, client, &imx896_subdev_ops);
	/* libcamera picks its sensor helper and tuning by this name */
	v4l2_i2c_subdev_set_name(&s->sd, client, s->var->model, NULL);
	s->sd.internal_ops = &imx896_internal_ops;

	s->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s->regmap))
		return PTR_ERR(s->regmap);

	for (i = 0; i < s->var->num_supplies; i++) {
		const char *name = s->var->supplies[i];
		bool optional = s->var->optional & BIT(i);

		if (optional)
			s->supplies[i] = devm_regulator_get_optional(dev, name);
		else
			s->supplies[i] = devm_regulator_get(dev, name);
		if (IS_ERR(s->supplies[i])) {
			ret = PTR_ERR(s->supplies[i]);
			if (ret == -ENODEV && optional) {
				s->supplies[i] = NULL;
				continue;
			}
			return dev_err_probe(dev, ret, "%s supply\n", name);
		}
	}

	memcpy(s->delays_us, s->var->delays_us, sizeof(s->delays_us));
	device_property_read_u32_array(dev, "sony,power-delays-us",
				       s->delays_us, ARRAY_SIZE(s->delays_us));
	s->vflip = device_property_read_bool(dev, "sony,vertical-flip");
	device_property_read_u32(dev, "sony,max-line-throughput", &s->max_line_mbps);

	s->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s->mclk))
		return dev_err_probe(dev, PTR_ERR(s->mclk), "mclk\n");
	ret = clk_set_rate(s->mclk, IMX896_MCLK_FREQ);
	if (ret)
		return dev_err_probe(dev, ret, "mclk rate\n");

	s->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s->reset))
		return dev_err_probe(dev, PTR_ERR(s->reset), "reset\n");

	ret = imx896_load_data(s);
	if (ret)
		return ret;

	ret = imx896_check_link_freqs(s);
	if (ret)
		goto err_fw;

	/* Default to the binned 4096x3072 preview; larger modes stay selectable */
	s->mode = imx896_find_mode(s, 4096, 3072);

	ret = imx896_power_on(dev);
	if (ret)
		goto err_fw;

	ret = imx896_identify(s);
	if (ret)
		goto err_power;

	ret = imx896_init_controls(s);
	if (ret)
		goto err_power;

	s->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&s->sd.entity, 1, &s->pad);
	if (ret)
		goto err_ctrls;

	s->sd.state_lock = s->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&s->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s->sd);
err_entity:
	media_entity_cleanup(&s->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s->ctrls);
err_power:
	imx896_power_off(dev);
err_fw:
	if (s->fw)
		release_firmware(s->fw);
	return ret;
}

static void imx896_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx896 *s = to_imx896(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s->ctrls);
	pm_runtime_disable(s->dev);
	if (!pm_runtime_status_suspended(s->dev))
		imx896_power_off(s->dev);
	pm_runtime_set_suspended(s->dev);
	if (s->fw)
		release_firmware(s->fw);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx896_pm_ops, imx896_power_off,
				 imx896_power_on, NULL);

static const struct of_device_id imx896_of_match[] = {
	{ .compatible = "sony,imx896", .data = &imx896_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, imx896_of_match);

static struct i2c_driver imx896_driver = {
	.probe = imx896_probe,
	.remove = imx896_remove,
	.driver = {
		.name = "imx896",
		.of_match_table = imx896_of_match,
		.pm = pm_ptr(&imx896_pm_ops),
	},
};
module_i2c_driver(imx896_driver);

MODULE_DESCRIPTION("Sony IMX896 image sensor driver");
MODULE_LICENSE("GPL");
