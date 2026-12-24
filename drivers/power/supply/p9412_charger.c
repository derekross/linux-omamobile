// SPDX-License-Identifier: GPL-2.0-only
/*
 * IDT/Renesas P9412 wireless power receiver
 *
 * A minimal mainline-native receiver driver for the P9412 Qi charger IC on
 * the Pixel 7 Pro (cheetah), on I2C bus hsi2c_15 at 0x3c. It is modelled on
 * Google's downstream p9221_charger only for the register map and the RX
 * bring-up; the arbitration, voting and high-power WLC-DC paths of that
 * driver are deliberately left out. This drives receive-only charging:
 *
 *   - assert the receiver's enable (QI_EN_L) so it can detect a pad;
 *   - the rectified RX output feeds the charger's WCIN input directly; the
 *     direct-charge (HPP) switch is held open;
 *   - expose a POWER_SUPPLY_TYPE_WIRELESS supply (online, voltage, current),
 *     with CURRENT_MAX set from the negotiated protocol so the charger can
 *     set its WCIN input limit. The board links the charger to it with
 *     power-supplies in the device tree.
 *
 * Reverse (TX) charging and the 19.5 V WLC-DC fast path are out of scope.
 *
 * Register addresses are 16-bit big-endian on the wire; multi-byte values are
 * little-endian (as in Google's GPL p9221 driver).
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

/* Common (R5) registers. */
#define P9412_REG_CHIP_ID		0x0000	/* 16-bit */
#define P9412_REG_STATUS		0x0034	/* 16-bit */
#define P9412_REG_INT			0x0036	/* 16-bit, latched */
#define P9412_REG_INT_CLEAR		0x003a	/* 16-bit, write-1-to-clear */
#define P9412_REG_VOUT			0x0042	/* 16-bit, mV */
#define P9412_REG_IOUT			0x0044	/* 16-bit, mA */
#define P9412_REG_SYSTEM_MODE		0x004c	/* 8-bit, negotiated protocol */
#define P9412_REG_COM			0x004e	/* 16-bit, command; self-clears */
#define P9412_REG_VOUT_SET		0x006c	/* 16-bit, 10 mV */
#define P9412_REG_EPP_NEG_POWER		0x0089	/* 8-bit, 0.5 W */

#define P9412_MODE_WPC_BASIC		0x01	/* BPP */
#define P9412_MODE_WPC_EXTD		0x02	/* EPP */

/*
 * Charger input current per protocol, Google's P9221_DC_ICL_BPP_UA and
 * P9221_DC_ICL_EPP_UA. EPP also stays within 90% of the negotiated power.
 */
#define P9412_ICL_BPP_UA		700000
#define P9412_ICL_EPP_UA		1100000
#define P9412_ICL_DEFAULT_UA		500000
/*
 * While online, the status is read again this often. Off a pad the IC loses
 * power and cannot interrupt, so failed reads are how lift-off is seen; the
 * same reads catch EPP, which negotiates after Vrect-on. One failed read is
 * not enough: a transfer can also fail for a moment (the bus controller
 * refuses them while it is suspended), and with the phone still on the pad
 * no new interrupt would bring the supply back.
 */
#define P9412_POLL_MS			2000
#define P9412_LIFT_OFF_READS		2	/* failed reads in a row */

#define P9412_COM_CLEAR_INT		BIT(5)	/* apply INT_CLEAR, release the IRQ line */
#define P9412_COM_RETRIES		10	/* x 25 ms, as Google's driver waits */

#define P9412_CHIP_ID			0x9412

/* STATUS / INT bits. */
#define P9412_STAT_VRECTON		BIT(6)	/* a pad is present, rectifying */

struct p9412 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;		/* QI_EN_L, active-low in DT */
	struct gpio_desc *dc_switch_gpio;	/* RX -> direct-charge path; held open */
	struct gpio_desc *wcin_inlim_gpio;	/* charger WCIN input-limit enable */
	struct power_supply *psy;
	struct delayed_work recheck_work;
	struct mutex lock;			/* protects online, read_errors, icl_ua */
	bool online;
	unsigned int read_errors;		/* failed status reads in a row */
	int icl_ua;				/* CURRENT_MAX for the charger */
};

static int p9412_read16(struct p9412 *chip, unsigned int reg, u16 *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(chip->regmap, reg, buf, 2);
	if (ret)
		return ret;

	*val = buf[0] | (buf[1] << 8);		/* little-endian value */
	return 0;
}

/* Route (or unroute) the rectified RX output to the charger's WCIN input. */
static void p9412_set_routing(struct p9412 *chip, bool on)
{
	/*
	 * The receiver's output reaches the charger's WCIN input directly.
	 * The DC switch belongs to the wireless direct-charge (HPP) path,
	 * which this driver does not run: closing it with a pad present
	 * connected the receiver to the battery side, which then back-fed
	 * the receiver so it never saw the pad go away. Google's driver
	 * drives it low at probe and raises it only in HPP mode, so it is
	 * requested low at probe and never raised here.
	 */
	if (chip->wcin_inlim_gpio)
		gpiod_set_value_cansleep(chip->wcin_inlim_gpio, on);
}

/* The input current the charger may draw, from the negotiated protocol. */
static int p9412_get_icl(struct p9412 *chip)
{
	unsigned int mode, neg;
	u16 vset;
	int icl;

	if (regmap_read(chip->regmap, P9412_REG_SYSTEM_MODE, &mode))
		return P9412_ICL_DEFAULT_UA;

	switch (mode) {
	case P9412_MODE_WPC_BASIC:
		return P9412_ICL_BPP_UA;
	case P9412_MODE_WPC_EXTD:
		icl = P9412_ICL_EPP_UA;
		if (!regmap_read(chip->regmap, P9412_REG_EPP_NEG_POWER, &neg) &&
		    !p9412_read16(chip, P9412_REG_VOUT_SET, &vset) && neg && vset)
			/* 0.5 W units, 10 mV units, 90%: uA */
			icl = min(icl, (int)(neg * 500 * 900 / vset) * 100);
		return max(icl, P9412_ICL_DEFAULT_UA);
	default:
		return P9412_ICL_DEFAULT_UA;
	}
}

/* Called from the IRQ thread and the recheck work. */
static void p9412_update_online(struct p9412 *chip)
{
	u16 status = 0;
	bool online;
	int icl, ret;

	mutex_lock(&chip->lock);
	ret = p9412_read16(chip, P9412_REG_STATUS, &status);
	if (ret) {
		/*
		 * The IC powers its I2C from Vrect: read errors mean no pad,
		 * once they repeat. Until then keep the state (and the poll).
		 */
		if (chip->online && ++chip->read_errors < P9412_LIFT_OFF_READS) {
			mutex_unlock(&chip->lock);
			return;
		}
		online = false;
	} else {
		online = !!(status & P9412_STAT_VRECTON);
	}
	chip->read_errors = 0;

	icl = online ? p9412_get_icl(chip) : P9412_ICL_DEFAULT_UA;

	if (online == chip->online && icl == chip->icl_ua) {
		mutex_unlock(&chip->lock);
		return;
	}

	if (online && !chip->online)
		mod_delayed_work(system_freezable_wq, &chip->recheck_work,
				 msecs_to_jiffies(P9412_POLL_MS));
	if (online != chip->online)
		p9412_set_routing(chip, online);

	chip->online = online;
	chip->icl_ua = icl;
	mutex_unlock(&chip->lock);

	dev_info(chip->dev, "wireless %s, input limit %d mA (status 0x%04x)\n",
		 online ? "online" : "offline", icl / 1000, status);
	power_supply_changed(chip->psy);
}

static void p9412_recheck_work(struct work_struct *work)
{
	struct p9412 *chip = container_of(to_delayed_work(work), struct p9412,
					  recheck_work);
	bool online;

	p9412_update_online(chip);

	scoped_guard(mutex, &chip->lock)
		online = chip->online;
	if (online)
		mod_delayed_work(system_freezable_wq, &chip->recheck_work,
				 msecs_to_jiffies(P9412_POLL_MS));
}

static int p9412_write16(struct p9412 *chip, unsigned int reg, u16 val)
{
	u8 buf[2] = { val & 0xff, val >> 8 };	/* little-endian value */

	return regmap_bulk_write(chip->regmap, reg, buf, 2);
}

/*
 * Writing INT_CLEAR alone leaves the interrupt asserted: the IC applies it
 * only on the CLEAR_INT command, written to COM once the previous command
 * has finished (COM reads back 0). Without it the level IRQ stays low and
 * fired about 865 times a second on the pad.
 */
static int p9412_clear_int(struct p9412 *chip, u16 mask)
{
	u16 com = 0;
	int i, ret;

	if (mask) {
		ret = p9412_write16(chip, P9412_REG_INT_CLEAR, mask);
		if (ret)
			return ret;
	}

	for (i = 0; i < P9412_COM_RETRIES; i++) {
		ret = p9412_read16(chip, P9412_REG_COM, &com);
		if (!ret && !com)
			break;
		msleep(25);
	}
	if (i == P9412_COM_RETRIES)
		return ret ? ret : -EBUSY;

	return p9412_write16(chip, P9412_REG_COM, P9412_COM_CLEAR_INT);
}

static irqreturn_t p9412_irq_thread(int irq, void *data)
{
	struct p9412 *chip = data;
	u16 intr = 0;
	int ret;

	/* Read and clear the latched interrupt, then re-evaluate presence. */
	ret = p9412_read16(chip, P9412_REG_INT, &intr);
	if (!ret) {
		ret = p9412_clear_int(chip, intr);
		if (ret)
			dev_warn_ratelimited(chip->dev, "clearing INT 0x%04x failed: %d\n",
					     intr, ret);
	}

	p9412_update_online(chip);
	return IRQ_HANDLED;
}

static enum power_supply_property p9412_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static int p9412_get_property(struct power_supply *psy,
			      enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct p9412 *chip = power_supply_get_drvdata(psy);
	u16 raw = 0;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = chip->online;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		if (!chip->online) {
			val->intval = 0;
			return 0;
		}
		ret = p9412_read16(chip, P9412_REG_VOUT, &raw);
		if (ret)
			return ret;
		val->intval = raw * 1000;		/* mV -> uV */
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		if (!chip->online) {
			val->intval = 0;
			return 0;
		}
		ret = p9412_read16(chip, P9412_REG_IOUT, &raw);
		if (ret)
			return ret;
		val->intval = raw * 1000;		/* mA -> uA */
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = chip->online ? chip->icl_ua : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc p9412_psy_desc = {
	.name		= "wireless",
	.type		= POWER_SUPPLY_TYPE_WIRELESS,
	.properties	= p9412_props,
	.num_properties	= ARRAY_SIZE(p9412_props),
	.get_property	= p9412_get_property,
};

static void p9412_routing_off(void *data)
{
	p9412_set_routing(data, false);
}

static const struct regmap_config p9412_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x01ff,
};

static int p9412_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = { };
	struct p9412 *chip;
	u16 chip_id = 0;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = dev;

	ret = devm_mutex_init(dev, &chip->lock);
	if (ret)
		return ret;

	chip->regmap = devm_regmap_init_i2c(client, &p9412_regmap_config);
	if (IS_ERR(chip->regmap))
		return dev_err_probe(dev, PTR_ERR(chip->regmap),
				     "regmap init failed\n");

	/* The direct-charge switch is held open; assert enable last. */
	chip->dc_switch_gpio = devm_gpiod_get_optional(dev, "dc-switch",
						       GPIOD_OUT_LOW);
	if (IS_ERR(chip->dc_switch_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->dc_switch_gpio),
				     "dc-switch gpio\n");

	chip->wcin_inlim_gpio = devm_gpiod_get_optional(dev, "wcin-inlim",
							GPIOD_OUT_LOW);
	if (IS_ERR(chip->wcin_inlim_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->wcin_inlim_gpio),
				     "wcin-inlim gpio\n");

	/* Active-low enable (QI_EN_L): GPIOD_OUT_HIGH asserts it (chip on). */
	chip->enable_gpio = devm_gpiod_get_optional(dev, "enable",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(chip->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(chip->enable_gpio),
				     "enable gpio\n");

	/* Let the IC come up before the first I2C access. */
	if (chip->enable_gpio)
		usleep_range(50000, 60000);

	ret = p9412_read16(chip, P9412_REG_CHIP_ID, &chip_id);
	if (ret) {
		/*
		 * Off a pad, with no always-on rail, the IC may not answer
		 * until it rectifies. Keep the supply so a later pad presence
		 * (and its interrupt) can bring it online.
		 */
		dev_info(dev, "no I2C answer yet (no pad?); continuing\n");
	} else if (chip_id != P9412_CHIP_ID) {
		dev_warn(dev, "unexpected chip id 0x%04x (want 0x%04x)\n",
			 chip_id, P9412_CHIP_ID);
	} else {
		dev_info(dev, "P9412 wireless receiver (id 0x%04x)\n", chip_id);
	}

	chip->icl_ua = P9412_ICL_DEFAULT_UA;
	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(dev);
	chip->psy = devm_power_supply_register(dev, &p9412_psy_desc, &psy_cfg);
	if (IS_ERR(chip->psy))
		return dev_err_probe(dev, PTR_ERR(chip->psy),
				     "power supply register\n");

	/*
	 * devm undoes in reverse: on unbind the IRQ is freed, then the recheck
	 * work is cancelled, so nothing can turn the routing back on after
	 * this action turns it off, and only then is the supply unregistered.
	 */
	ret = devm_add_action_or_reset(dev, p9412_routing_off, chip);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &chip->recheck_work,
					   p9412_recheck_work);
	if (ret)
		return ret;

	if (client->irq) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						p9412_irq_thread,
						IRQF_ONESHOT,
						dev_name(dev), chip);
		if (ret)
			return dev_err_probe(dev, ret, "request irq\n");
	}

	/* Reflect any pad already present at probe. */
	p9412_update_online(chip);
	return 0;
}

static const struct of_device_id p9412_of_match[] = {
	{ .compatible = "idt,p9412" },
	{ }
};
MODULE_DEVICE_TABLE(of, p9412_of_match);

static const struct i2c_device_id p9412_i2c_id[] = {
	{ "p9412" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, p9412_i2c_id);

static struct i2c_driver p9412_driver = {
	.driver = {
		.name = "p9412-charger",
		.of_match_table = p9412_of_match,
	},
	.probe = p9412_probe,
	.id_table = p9412_i2c_id,
};
module_i2c_driver(p9412_driver);

MODULE_DESCRIPTION("IDT/Renesas P9412 wireless power receiver (receive-only)");
MODULE_LICENSE("GPL");
