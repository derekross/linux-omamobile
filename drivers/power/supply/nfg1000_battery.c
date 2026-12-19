// SPDX-License-Identifier: GPL-2.0-only
/*
 * HXZY NFG1000 battery fuel gauge -- mainline stopgap driver
 *
 * Copyright (c) 2026
 *
 * The HXZY NFG1000 is the external fuel gauge on the Moto Edge 2025
 * (oulu, MT6878) at i2c9 address 0x55. The vendor driver
 * (nfg1000_fg_mmi.ko) is a binary module with no public register
 * documentation or GPL source. No I2C register accesses are performed by
 * this driver: binding the chip without knowing its register map could
 * issue unsafe writes. Battery voltage comes from the MT6375 ADC, the pack
 * NTC comes from the MT6375 BATON channel, and state of charge is derived
 * from the monitored-battery OCV table. State of health and coulomb
 * counting need the NFG1000 register protocol, still to be reverse
 * engineered from read-only traces on user hardware.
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

/* MT6375 BATON: 12-bit conversion of a 2.76 V full scale */
#define NFG1000_BATON_FULL_SCALE_UV	2760000
#define NFG1000_BATON_FULL_SCALE_RAW	4096
#define NFG1000_DEFAULT_PULLUP_UV	1840000
#define NFG1000_DEFAULT_PULLUP_OHM	24000

struct nfg1000_ntc_point {
	int temp_mc;
	u32 res_ohm;
};

struct nfg1000_data {
	struct device *dev;
	struct power_supply *psy;
	struct power_supply_battery_info *info;
	struct power_supply *chg_psy;
	struct iio_channel *bat_temp_chan;
	struct iio_channel *vbat_chan;
	struct thermal_zone_device *tz;
	struct nfg1000_ntc_point *ntc;
	int ntc_len;
	u32 pullup_uv;
	u32 pullup_ohm;
};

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
		s64 r_num;

		if (res_ohm > lo->res_ohm)
			continue;

		r_num = (s64)hi->res_ohm - lo->res_ohm;
		*temp_mc = lo->temp_mc;
		if (r_num > 0) {
			s64 t = (s64)(hi->temp_mc - lo->temp_mc) *
				((s64)hi->res_ohm - res_ohm);
			*temp_mc += div_s64(t, r_num);
		}
		return 0;
	}

	/* Resistance below the coldest table entry: report hottest value */
	*temp_mc = ddata->ntc[ddata->ntc_len - 1].temp_mc;
	return 0;
}

static int nfg1000_read_temp_mc(struct nfg1000_data *ddata, int *temp_mc)
{
	s64 v_ntc_uv, denom, res_ohm;
	int raw, ret;

	ret = iio_read_channel_raw(ddata->bat_temp_chan, &raw);
	if (ret < 0)
		return ret;
	if (raw < 0 || raw > NFG1000_BATON_FULL_SCALE_RAW)
		return -ERANGE;

	v_ntc_uv = (s64)raw * NFG1000_BATON_FULL_SCALE_UV;
	v_ntc_uv = div_s64(v_ntc_uv, NFG1000_BATON_FULL_SCALE_RAW);
	denom = ddata->pullup_uv - v_ntc_uv;
	if (denom <= 0) {
		/* Open thermistor: report the coldest temperature */
		*temp_mc = ddata->ntc[0].temp_mc;
		return 0;
	}
	res_ohm = div_s64((s64)ddata->pullup_ohm * v_ntc_uv, denom);
	if (res_ohm > U32_MAX)
		res_ohm = U32_MAX;

	return nfg1000_ntc_to_temp_mc(ddata, (u32)res_ohm, temp_mc);
}

static int nfg1000_get_temp_mc(struct nfg1000_data *ddata, int *temp_mc)
{
	return nfg1000_read_temp_mc(ddata, temp_mc);
}

static int nfg1000_get_voltage_uv(struct nfg1000_data *ddata, int *uv)
{
	int ret;

	if (!ddata->vbat_chan)
		return -ENODATA;
	ret = iio_read_channel_processed(ddata->vbat_chan, uv);
	if (ret < 0)
		return ret;
	if (*uv <= 0)
		return -ERANGE;
	return 0;
}

static int nfg1000_get_status(struct nfg1000_data *ddata, int *status)
{
	union power_supply_propval val;
	int ret;

	if (!ddata->chg_psy)
		ddata->chg_psy = power_supply_get_by_name("mt6375-charger");
	if (!ddata->chg_psy) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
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

static int nfg1000_get_capacity(struct nfg1000_data *ddata, int *capacity)
{
	int uv, ret;

	ret = nfg1000_get_voltage_uv(ddata, &uv);
	if (ret)
		return ret;

	ret = power_supply_batinfo_ocv2cap(ddata->info, uv, 25);
	if (ret < 0)
		return ret;
	*capacity = clamp(ret, 0, 100);
	return 0;
}

static int nfg1000_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct nfg1000_data *ddata = power_supply_get_drvdata(psy);
	struct power_supply_battery_info *info = ddata->info;
	int ret;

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
		{
			int temp_mc;

			ret = nfg1000_get_temp_mc(ddata, &temp_mc);
			if (ret)
				return ret;
			val->intval = temp_mc / 100;
			return 0;
		}
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return nfg1000_get_voltage_uv(ddata, &val->intval);
	case POWER_SUPPLY_PROP_CAPACITY:
		return nfg1000_get_capacity(ddata, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = info->charge_full_design_uah;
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
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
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
	int ret;

	ddata = devm_kzalloc(dev, sizeof(*ddata), GFP_KERNEL);
	if (!ddata)
		return -ENOMEM;
	ddata->dev = dev;

	/*
	 * This driver performs no I2C transfers to the NFG1000: its register
	 * map is not publicly documented. All readings come from the MT6375
	 * ADC and the monitored-battery model.
	 */
	ddata->bat_temp_chan = devm_iio_channel_get(dev, "bat_temp");
	if (IS_ERR(ddata->bat_temp_chan))
		return dev_err_probe(dev, PTR_ERR(ddata->bat_temp_chan),
				     "Failed to get bat_temp IIO channel\n");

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

	if (of_property_read_bool(dev->of_node, "#thermal-sensor-cells")) {
		ddata->tz = devm_thermal_of_zone_register(dev, 0, ddata,
							  &nfg1000_tz_ops);
		if (IS_ERR(ddata->tz))
			dev_warn(dev, "Failed to register thermal sensor: %ld\n",
				 PTR_ERR(ddata->tz));
	}

	i2c_set_clientdata(client, ddata);
	dev_info(dev, "NFG1000 stopgap gauge bound; no I2C register access performed\n");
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

MODULE_DESCRIPTION("HXZY NFG1000 fuel gauge stopgap driver");
MODULE_LICENSE("GPL");
