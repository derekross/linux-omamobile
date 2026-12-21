// SPDX-License-Identifier: GPL-2.0-only
/*
 * HXZY NFG1000 battery fuel gauge driver
 *
 * Copyright (c) 2026
 *
 * The HXZY NFG1000 is the external fuel gauge on the Moto Edge 2025
 * (oulu, MT6878) at i2c9 address 0x55. The register protocol was recovered
 * from the vendor nfg1000_fg_mmi.ko binary:
 *
 *   0x06  temperature, tenths of Kelvin (signed 16-bit)
 *   0x08  battery voltage, mV
 *   0x0a  status flags (vendor-only, not used here)
 *   0x0c  instant current, mA (signed 16-bit; positive = charging)
 *   0x10  remaining capacity, mAh
 *   0x12  full charge capacity, mAh
 *   0x14  average current, mA (signed 16-bit)
 *   0x16  time to empty, minutes
 *   0x2a  cycle count
 *   0x2c  relative state of charge, percent
 *   0x2e  state of health, percent
 *   0x3c  design capacity, mAh
 *
 * All accesses are read-only SMBus word reads (i2c_smbus_read_word_data).
 * The vendor always reads the battery pack NTC from the MT6375 BATON
 * auxiliary ADC channel against VREF (24 kOhm pull-up) and only falls back
 * to the gauge temperature register above 70 degC; the same policy is used
 * here. If the NFG1000 does not answer, voltage, temperature and capacity
 * fall back to the MT6375 ADC / monitored-battery OCV table so charging
 * protection still works.
 */

#include <linux/device.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/thermal.h>

/* NFG1000 read-only register map (recovered from nfg1000_fg_mmi.ko) */
#define NFG1000_REG_TEMP		0x06
#define NFG1000_REG_VOLTAGE		0x08
#define NFG1000_REG_CURRENT		0x0c
#define NFG1000_REG_CHARGE_NOW		0x10
#define NFG1000_REG_CHARGE_FULL		0x12
#define NFG1000_REG_CURRENT_AVG		0x14
#define NFG1000_REG_CYCLE_COUNT		0x2a
#define NFG1000_REG_RSOC		0x2c
#define NFG1000_REG_SOH			0x2e
#define NFG1000_REG_DESIGN_CAPACITY	0x3c

/* MT6375 BATON/VREF auxiliary ADC: 12-bit conversion of a 2.76 V full scale */
#define NFG1000_AUXADC_FULL_SCALE_UV	2760000
#define NFG1000_AUXADC_FULL_SCALE_RAW	4096
#define NFG1000_AUXADC_MAX_RAW		0xfff
#define NFG1000_DEFAULT_PULLUP_UV	1840000
#define NFG1000_DEFAULT_PULLUP_OHM	24000
/* Gauge current path shifts BATON by 7 uV per mA (vendor compensation) */
#define NFG1000_BATON_CURRENT_SHIFT_UV_PER_MA	7

#define NFG1000_TEMP_KELVIN_ZERO	2730	/* tenths of Kelvin at 0 degC */
#define NFG1000_TEMP_MIN_MC		(-40000)
#define NFG1000_TEMP_MAX_MC		85000
#define NFG1000_FG_TEMP_SWITCH_MC	70000

#define NFG1000_VOLTAGE_MIN_MV		2500
#define NFG1000_VOLTAGE_MAX_MV		5000
#define NFG1000_CURRENT_MAX_MA		20000
#define NFG1000_CAPACITY_MAX_MAH	20000
#define NFG1000_DESIGN_CAPACITY_MIN_MAH	100

struct nfg1000_ntc_point {
	int temp_mc;
	u32 res_ohm;
};

struct nfg1000_data {
	struct device *dev;
	struct i2c_client *client;
	struct mutex io_lock; /* protects NFG1000 SMBus word accesses */
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct power_supply *chg_psy;
	struct iio_channel *bat_temp_chan;
	struct iio_channel *vref_chan;
	struct iio_channel *vbat_chan;
	struct thermal_zone_device *tz;
	struct nfg1000_ntc_point *ntc;
	int ntc_len;
	u32 pullup_uv;
	u32 pullup_ohm;
	bool nfg_online;
};

static int nfg1000_read_word(struct nfg1000_data *ddata, u8 reg, u16 *raw)
{
	int ret;

	mutex_lock(&ddata->io_lock);
	ret = i2c_smbus_read_word_data(ddata->client, reg);
	mutex_unlock(&ddata->io_lock);
	if (ret < 0)
		return ret;

	*raw = ret & 0xffff;
	return 0;
}

static int nfg1000_ntc_to_temp_mc(struct nfg1000_data *ddata, u32 res_ohm,
				  int *temp_mc)
{
	int i;

	if (res_ohm >= ddata->ntc[0].res_ohm) {
		*temp_mc = ddata->ntc[0].temp_mc;
		return 0;
	}

	for (i = 1; i < ddata->ntc_len; i++) {
		const struct nfg1000_ntc_point *hi = &ddata->ntc[i - 1];
		const struct nfg1000_ntc_point *lo = &ddata->ntc[i];
		s64 r_num, t;

		if (res_ohm < lo->res_ohm)
			continue;

		r_num = (s64)hi->res_ohm - lo->res_ohm;
		*temp_mc = lo->temp_mc;
		if (r_num > 0) {
			t = (s64)(hi->temp_mc - lo->temp_mc) *
			    ((s64)res_ohm - lo->res_ohm);
			*temp_mc += div_s64(t, r_num);
		}
		return 0;
	}

	/* Resistance below the table: hotter than the hottest entry */
	*temp_mc = ddata->ntc[ddata->ntc_len - 1].temp_mc;
	return 0;
}

static int nfg1000_read_current_ma(struct nfg1000_data *ddata, u8 reg, int *ma)
{
	u16 raw;
	int ret;

	ret = nfg1000_read_word(ddata, reg, &raw);
	if (ret)
		return ret;
	*ma = (s16)raw;
	if (*ma < -NFG1000_CURRENT_MAX_MA || *ma > NFG1000_CURRENT_MAX_MA)
		return -ERANGE;
	return 0;
}

static int nfg1000_read_fg_temp_mc(struct nfg1000_data *ddata, int *temp_mc)
{
	u16 raw;
	int ret, tenths_c;

	ret = nfg1000_read_word(ddata, NFG1000_REG_TEMP, &raw);
	if (ret)
		return ret;

	tenths_c = (s16)raw - NFG1000_TEMP_KELVIN_ZERO;
	*temp_mc = tenths_c * 100;
	if (*temp_mc < NFG1000_TEMP_MIN_MC || *temp_mc > NFG1000_TEMP_MAX_MC)
		return -ERANGE;
	return 0;
}

static int nfg1000_read_temp_ntc_mc(struct nfg1000_data *ddata, int *temp_mc)
{
	s64 baton_uv, vref_uv, denom, res_ohm;
	u32 pullup_uv = ddata->pullup_uv;
	int raw_baton, raw_vref, current_ma = 0;
	int ret;

	ret = iio_read_channel_raw(ddata->bat_temp_chan, &raw_baton);
	if (ret < 0)
		return ret;
	if (raw_baton < 0 || raw_baton > NFG1000_AUXADC_MAX_RAW)
		return -ERANGE;

	if (ddata->vref_chan) {
		ret = iio_read_channel_raw(ddata->vref_chan, &raw_vref);
		if (!ret && raw_vref > 0 && raw_vref <= NFG1000_AUXADC_MAX_RAW) {
			s64 uv = div_s64((s64)raw_vref *
					 NFG1000_AUXADC_FULL_SCALE_UV,
					 NFG1000_AUXADC_FULL_SCALE_RAW);

			if (uv >= 1000000 && uv <= 2200000)
				pullup_uv = uv;
		}
	}

	baton_uv = div_s64((s64)raw_baton * NFG1000_AUXADC_FULL_SCALE_UV,
			   NFG1000_AUXADC_FULL_SCALE_RAW);
	vref_uv = pullup_uv;

	/* The gauge current path shifts BATON by ~7 uV per mA */
	if (!nfg1000_read_current_ma(ddata, NFG1000_REG_CURRENT,
				     &current_ma))
		baton_uv -= (s64)current_ma *
			    NFG1000_BATON_CURRENT_SHIFT_UV_PER_MA;
	if (baton_uv <= 0)
		return -ERANGE;

	denom = vref_uv - baton_uv;
	if (denom <= 0)
		return -ERANGE;

	res_ohm = div_s64((s64)ddata->pullup_ohm * baton_uv, denom);
	if (res_ohm < 0)
		return -ERANGE;
	if (res_ohm > U32_MAX)
		res_ohm = U32_MAX;

	return nfg1000_ntc_to_temp_mc(ddata, (u32)res_ohm, temp_mc);
}

static int nfg1000_get_temp_mc(struct nfg1000_data *ddata, int *temp_mc)
{
	int ntc_mc = 0, fg_mc = 0;
	int ntc_ret, fg_ret;

	ntc_ret = nfg1000_read_temp_ntc_mc(ddata, &ntc_mc);
	if (!ntc_ret && ntc_mc <= NFG1000_FG_TEMP_SWITCH_MC) {
		*temp_mc = ntc_mc;
		return 0;
	}

	fg_ret = nfg1000_read_fg_temp_mc(ddata, &fg_mc);
	if (!fg_ret) {
		*temp_mc = fg_mc;
		return 0;
	}

	if (!ntc_ret) {
		*temp_mc = ntc_mc;
		return 0;
	}

	return ntc_ret;
}

static int nfg1000_get_voltage_uv(struct nfg1000_data *ddata, int *uv)
{
	u16 raw;
	int ret;

	ret = nfg1000_read_word(ddata, NFG1000_REG_VOLTAGE, &raw);
	if (!ret && raw >= NFG1000_VOLTAGE_MIN_MV &&
	    raw <= NFG1000_VOLTAGE_MAX_MV) {
		*uv = raw * 1000;
		return 0;
	}

	/* Fallback to the MT6375 VBAT ADC when the gauge is not answering */
	if (!ddata->vbat_chan)
		return ret ? ret : -ENODATA;
	ret = iio_read_channel_processed(ddata->vbat_chan, uv);
	if (ret < 0)
		return ret;
	if (*uv <= 0)
		return -ERANGE;
	return 0;
}

static int nfg1000_get_current_ua(struct nfg1000_data *ddata, u8 reg, int *ua)
{
	int ma, ret;

	ret = nfg1000_read_current_ma(ddata, reg, &ma);
	if (ret)
		return ret;
	*ua = ma * 1000;
	return 0;
}

static int nfg1000_get_capacity(struct nfg1000_data *ddata, int *capacity)
{
	u16 raw;
	int uv, ret, cap;

	ret = nfg1000_read_word(ddata, NFG1000_REG_RSOC, &raw);
	if (!ret && raw <= 100) {
		*capacity = raw;
		return 0;
	}

	ret = nfg1000_get_voltage_uv(ddata, &uv);
	if (ret)
		return ret;

	cap = power_supply_batinfo_ocv2cap(ddata->info, uv, 25);
	if (cap < 0)
		return cap;
	*capacity = clamp(cap, 0, 100);
	return 0;
}

static int nfg1000_get_charge_mah(struct nfg1000_data *ddata, u8 reg,
				  int min_mah, int max_mah, int *uah)
{
	u16 raw;
	int ret;

	ret = nfg1000_read_word(ddata, reg, &raw);
	if (ret)
		return ret;
	if (raw < min_mah || raw > max_mah)
		return -ERANGE;
	*uah = raw * 1000;
	return 0;
}

static int nfg1000_get_soh(struct nfg1000_data *ddata, int *soh)
{
	u16 raw;
	int ret;

	ret = nfg1000_read_word(ddata, NFG1000_REG_SOH, &raw);
	if (ret)
		return ret;
	if (!raw || raw > 100)
		return -ERANGE;
	*soh = raw;
	return 0;
}

static int nfg1000_get_cycle_count(struct nfg1000_data *ddata, int *cycles)
{
	u16 raw;
	int ret;

	ret = nfg1000_read_word(ddata, NFG1000_REG_CYCLE_COUNT, &raw);
	if (ret)
		return ret;
	*cycles = raw;
	return 0;
}

static int nfg1000_get_status(struct nfg1000_data *ddata, int *status)
{
	union power_supply_propval val;
	int ret;

	if (!ddata->chg_psy)
		ddata->chg_psy = power_supply_get_by_name("mt6375-charger");
	if (!ddata->chg_psy) {
		*status = POWER_SUPPLY_STATUS_UNKNOWN;
		return 0;
	}

	ret = power_supply_get_property(ddata->chg_psy,
					POWER_SUPPLY_PROP_ONLINE, &val);
	if (ret || !val.intval) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	ret = power_supply_get_property(ddata->chg_psy,
					POWER_SUPPLY_PROP_STATUS, &val);
	*status = ret ? POWER_SUPPLY_STATUS_UNKNOWN : val.intval;
	return 0;
}

static int nfg1000_get_health(struct nfg1000_data *ddata, int *health)
{
	struct power_supply_battery_info *info = ddata->info;
	int temp_mc, ret;

	*health = POWER_SUPPLY_HEALTH_GOOD;
	ret = nfg1000_get_temp_mc(ddata, &temp_mc);
	if (ret)
		return ret;

	if (info->temp_max < INT_MAX && temp_mc > info->temp_max * 1000)
		*health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (info->temp_min > INT_MIN && temp_mc < info->temp_min * 1000)
		*health = POWER_SUPPLY_HEALTH_COLD;
	else if (info->temp_alert_max < INT_MAX &&
		 temp_mc > info->temp_alert_max * 1000)
		*health = POWER_SUPPLY_HEALTH_WARM;
	else if (info->temp_alert_min > INT_MIN &&
		 temp_mc < info->temp_alert_min * 1000)
		*health = POWER_SUPPLY_HEALTH_COOL;

	return 0;
}

static int nfg1000_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct nfg1000_data *ddata = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *info = ddata->info;
	int ret, tmp;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return nfg1000_get_status(ddata, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return nfg1000_get_health(ddata, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = info->technology;
		return 0;
	case POWER_SUPPLY_PROP_TEMP:
		ret = nfg1000_get_temp_mc(ddata, &tmp);
		if (ret)
			return ret;
		val->intval = tmp / 100;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return nfg1000_get_voltage_uv(ddata, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return nfg1000_get_current_ua(ddata, NFG1000_REG_CURRENT,
					      &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		return nfg1000_get_current_ua(ddata, NFG1000_REG_CURRENT_AVG,
					      &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return nfg1000_get_capacity(ddata, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		ret = nfg1000_get_charge_mah(ddata, NFG1000_REG_DESIGN_CAPACITY,
					     NFG1000_DESIGN_CAPACITY_MIN_MAH,
					     NFG1000_CAPACITY_MAX_MAH, &tmp);
		val->intval = ret ? info->charge_full_design_uah : tmp;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		ret = nfg1000_get_charge_mah(ddata, NFG1000_REG_CHARGE_FULL,
					     NFG1000_DESIGN_CAPACITY_MIN_MAH,
					     NFG1000_CAPACITY_MAX_MAH, &tmp);
		val->intval = ret ? info->charge_full_design_uah : tmp;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		ret = nfg1000_get_charge_mah(ddata, NFG1000_REG_CHARGE_NOW, 0,
					     NFG1000_CAPACITY_MAX_MAH, &tmp);
		if (ret) {
			int cap;

			ret = nfg1000_get_capacity(ddata, &cap);
			if (ret)
				return ret;
			tmp = info->charge_full_design_uah / 100 * cap;
		}
		val->intval = tmp;
		return 0;
	case POWER_SUPPLY_PROP_STATE_OF_HEALTH:
		ret = nfg1000_get_soh(ddata, &tmp);
		val->intval = ret ? 100 : tmp;
		return 0;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = nfg1000_get_cycle_count(ddata, &tmp);
		val->intval = ret ? 0 : tmp;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = info->voltage_max_design_uv;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = info->voltage_min_design_uv;
		return 0;
	default:
		return -EINVAL;
	}
}

static enum power_supply_property nfg1000_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_STATE_OF_HEALTH,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
};

static const struct power_supply_desc nfg1000_psy_desc = {
	.name			= "nfg1000",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.properties		= nfg1000_properties,
	.num_properties		= ARRAY_SIZE(nfg1000_properties),
	.get_property		= nfg1000_get_property,
};

static int nfg1000_tz_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct nfg1000_data *ddata = thermal_zone_device_priv(tz);

	return nfg1000_get_temp_mc(ddata, temp);
}

static const struct thermal_zone_device_ops nfg1000_tz_ops = {
	.get_temp = nfg1000_tz_get_temp,
};

static int nfg1000_parse_ntc(struct nfg1000_data *ddata)
{
	struct device *dev = ddata->dev;
	int count, i, ret;
	u32 *raw;

	count = device_property_count_u32(dev, "temperature-lookup-table");
	if (count < 4 || count % 2)
		return dev_err_probe(dev, -EINVAL,
				     "temperature-lookup-table needs at least two pairs\n");

	ddata->ntc_len = count / 2;
	ddata->ntc = devm_kcalloc(dev, ddata->ntc_len,
				  sizeof(*ddata->ntc), GFP_KERNEL);
	raw = devm_kcalloc(dev, count, sizeof(*raw), GFP_KERNEL);
	if (!ddata->ntc || !raw)
		return -ENOMEM;

	ret = device_property_read_u32_array(dev, "temperature-lookup-table",
					     raw, count);
	if (ret)
		return dev_err_probe(dev, ret,
				     "Failed to read temperature-lookup-table\n");

	for (i = 0; i < ddata->ntc_len; i++) {
		ddata->ntc[i].temp_mc = (s32)raw[i * 2];
		ddata->ntc[i].res_ohm = raw[i * 2 + 1];
		if (i && ddata->ntc[i].temp_mc <= ddata->ntc[i - 1].temp_mc)
			return dev_err_probe(dev, -EINVAL,
					     "temperature-lookup-table is not ascending\n");
		if (i && ddata->ntc[i].res_ohm >= ddata->ntc[i - 1].res_ohm)
			return dev_err_probe(dev, -EINVAL,
					     "temperature-lookup-table resistance is not descending\n");
	}

	return 0;
}

static int nfg1000_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nfg1000_data *ddata;
	struct power_supply_config cfg = {};
	u16 raw;
	int ret;

	ddata = devm_kzalloc(dev, sizeof(*ddata), GFP_KERNEL);
	if (!ddata)
		return -ENOMEM;
	ddata->dev = dev;
	ddata->client = client;
	mutex_init(&ddata->io_lock);

	ddata->bat_temp_chan = devm_iio_channel_get(dev, "bat_temp");
	if (IS_ERR(ddata->bat_temp_chan))
		return dev_err_probe(dev, PTR_ERR(ddata->bat_temp_chan),
				     "Failed to get bat_temp IIO channel\n");

	ddata->vref_chan = devm_iio_channel_get(dev, "vref");
	if (IS_ERR(ddata->vref_chan)) {
		if (PTR_ERR(ddata->vref_chan) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ddata->vref_chan = NULL;
	}

	ddata->vbat_chan = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(ddata->vbat_chan)) {
		if (PTR_ERR(ddata->vbat_chan) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ddata->vbat_chan = NULL;
	}

	ddata->pullup_uv = NFG1000_DEFAULT_PULLUP_UV;
	ddata->pullup_ohm = NFG1000_DEFAULT_PULLUP_OHM;
	device_property_read_u32(dev, "pullup-uv", &ddata->pullup_uv);
	device_property_read_u32(dev, "pullup-ohm", &ddata->pullup_ohm);
	if (!ddata->pullup_ohm || !ddata->pullup_uv)
		return dev_err_probe(dev, -EINVAL, "Invalid NTC pull-up\n");

	ret = nfg1000_parse_ntc(ddata);
	if (ret)
		return ret;

	cfg.drv_data = ddata;
	cfg.fwnode = dev_fwnode(dev);
	ddata->psy = devm_power_supply_register(dev, &nfg1000_psy_desc, &cfg);
	if (IS_ERR(ddata->psy))
		return dev_err_probe(dev, PTR_ERR(ddata->psy),
				     "Failed to register power supply\n");

	ret = power_supply_get_battery_info(ddata->psy, &ddata->info);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get battery info\n");
	if (!ddata->info->ocv_table[0])
		return dev_err_probe(dev, -EINVAL,
				     "monitored-battery has no ocv-capacity-table\n");

	/* Read-only probe of the gauge voltage register to report link state */
	ret = nfg1000_read_word(ddata, NFG1000_REG_VOLTAGE, &raw);
	if (ret) {
		ddata->nfg_online = false;
		dev_warn(dev,
			 "NFG1000 I2C read failed (%d); using MT6375 ADC/OCV fallback\n",
			 ret);
	} else {
		ddata->nfg_online = true;
		dev_info(dev,
			 "HXZY NFG1000 gauge bound: I2C active (Vbat=%u mV)\n",
			 raw);
	}

	if (of_property_present(dev->of_node, "#thermal-sensor-cells")) {
		ddata->tz = devm_thermal_of_zone_register(dev, 0, ddata,
							  &nfg1000_tz_ops);
		if (IS_ERR(ddata->tz))
			dev_warn(dev, "Failed to register thermal sensor: %ld\n",
				 PTR_ERR(ddata->tz));
	}

	i2c_set_clientdata(client, ddata);
	return 0;
}

static void nfg1000_remove(struct i2c_client *client)
{
	struct nfg1000_data *ddata = i2c_get_clientdata(client);

	if (ddata->chg_psy)
		power_supply_put(ddata->chg_psy);
	if (ddata->info)
		power_supply_put_battery_info(ddata->psy, ddata->info);
}

static const struct of_device_id nfg1000_of_match[] = {
	{ .compatible = "HXZY,nfg1000" },
	{}
};
MODULE_DEVICE_TABLE(of, nfg1000_of_match);

static const struct i2c_device_id nfg1000_id[] = {
	{ "nfg1000" },
	{}
};
MODULE_DEVICE_TABLE(i2c, nfg1000_id);

static struct i2c_driver nfg1000_driver = {
	.driver = {
		.name = "nfg1000",
		.of_match_table = nfg1000_of_match,
	},
	.probe = nfg1000_probe,
	.remove = nfg1000_remove,
	.id_table = nfg1000_id,
};
module_i2c_driver(nfg1000_driver);

MODULE_DESCRIPTION("HXZY NFG1000 fuel gauge driver");
MODULE_LICENSE("GPL");
