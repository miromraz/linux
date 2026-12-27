// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fuel gauge for the MediaTek MT6351 PMIC.
 *
 * The MT6351 integrates a hardware fuel-gauge ADC (FGADC) that measures the
 * battery current through an external sense resistor and integrates it in a
 * coulomb counter (FG_CAR). This driver reports the remaining charge from that
 * counter. The open-circuit voltage, estimated from the battery voltage (PMIC
 * AUXADC), the current and the battery's internal resistance, is only used to
 * place the counter on the battery's ocv-capacity-table: averaged over the
 * first polls after probe, and again whenever the estimate reaches the empty
 * voltage. When the charger reports a completed charge the counter is
 * re-anchored to full.
 *
 * On power-path designs such as the Gemini PDA (BQ25896 between the battery
 * and the system) the battery voltage is the AUXADC ISENSE channel, which is
 * the channel the vendor fuel-gauge and OCV profile use
 * (battery_meter_hal.c:1114 read_adc_v_bat_sense() under SWCHR_POWER_PATH).
 *
 * The FGADC register map and the current and charge conversions are taken
 * from the MT6797 vendor kernel drivers/misc/mediatek/power/mt6797/
 * battery_meter_hal.c.
 *
 * Copyright (c) 2026 Miroslav Mraz
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define MT6351_FGADC_CON0		0x0ca4
#define   FG_ON				BIT(0)
#define   FG_CAL			GENMASK(3, 2)
#define   FG_AUTOCALRATE		GENMASK(6, 4)
#define   FG_SW_READ_PRE		BIT(9)
#define   FG_LATCHDATA_ST		BIT(10)
#define   FG_SW_CLEAR			BIT(11)
#define   FG_CON0_CTRL			GENMASK(15, 8)
#define MT6351_FG_CAR_34_19		0x0ca6
#define MT6351_FG_CAR_18_03		0x0ca8
#define MT6351_FG_CURRENT_OUT		0x0cba
#define MT6351_FGADC_CON15		0x0cc2
#define   FG_OSR			GENMASK(3, 0)
#define MT6351_TOP_CKPDN_CON2		0x0246
#define   FGADC_ANA_CK_PDN		BIT(2)
#define   FGADC_DIG_CK_PDN		BIT(3)

/* Current-mode, auto-calibration rate 2 (battery_meter_hal.c:336). */
#define FG_INIT_CAL	(FIELD_PREP(FG_CAL, 2) | FIELD_PREP(FG_AUTOCALRATE, 2))

/*
 * FG_CURRENT_OUT LSB is 158.122 uA referenced to a 20 mohm shunt
 * (battery_meter_hal.c:36,495). For a sense resistor of R micro-ohms the
 * current in micro-amps is therefore
 *   raw * 158.122uA * 20000uohm / R = raw * (158122 * 20) / R.
 * The board's effective shunt folds R_FG (10 mohm) and the vendor CAR_TUNE
 * gain (115/100) together: 10 mohm / 1.15 = 8696 uohm.
 */
#define MT6351_FG_CUR_NUM		(158122 * 20)

/*
 * FG_CAR is a two's complement coulomb count, positive when charging. The
 * vendor reads bits [30:14] with an LSB of 359.86 uAh / 8 (FG_OSR = 8) at a
 * 20 mohm shunt (battery_meter_hal.c:931-985). The 32-bit FG_CAR[34:3] read
 * here has an LSB 2^11 times smaller, so for a shunt of R micro-ohms
 *   uAh = raw * 359.86 / 8 / 2048 * 20000 / R = raw * (35986 * 25) / (2048 * R).
 */
#define MT6351_FG_CAR_NUM		(35986 * 25)
#define MT6351_FG_CAR_DEN		2048

/* Latch handshake must complete well within this (battery_meter_hal.c:420). */
#define FG_LATCH_TIMEOUT_US		50000
#define FG_LATCH_POLL_US		1000

/* The first polls average the OCV for the initial charge estimate. */
#define FG_ANCHOR_POLLS			6
#define FG_ANCHOR_POLL_TIME		(5 * HZ)
#define FG_POLL_TIME			(30 * HZ)
#define FG_SETTLE_TIME			(1 * HZ)

#define FG_CURR_HYST_UA			65000
#define FG_OCV_TEMP_CELSIUS		25

struct mt6351_fg {
	struct regmap *regmap;
	struct iio_channel *vbat;
	struct power_supply *psy;
	struct delayed_work work;
	/* Serialises the FGADC latch handshake and the fields below. */
	struct mutex lock;
	u32 shunt_uohm;
	/* FG_CAR reading in uAh at which the battery is empty. */
	int car_empty_uah;
	int ocv_uv;
	s64 ocv_sum_uv;
	unsigned int anchor_polls;
	int status;
	int last_capacity;
};

static int mt6351_fg_car_to_uah(u16 car_34_19, u16 car_18_03, u32 shunt_uohm)
{
	s32 raw = (s32)((u32)car_34_19 << 16 | car_18_03);

	return div_s64((s64)raw * MT6351_FG_CAR_NUM,
		       MT6351_FG_CAR_DEN * shunt_uohm);
}

static int mt6351_fg_cur_to_ua(u16 raw, u32 shunt_uohm)
{
	s32 signed_raw = raw;

	/* FG_CURRENT_OUT is one's complement; 0xffff is negative zero. */
	if (raw > 0x7fff)
		signed_raw -= 0xffff;

	return div_s64((s64)signed_raw * MT6351_FG_CUR_NUM, shunt_uohm);
}

/* Latch and read the instantaneous current and the coulomb counter. */
static int mt6351_fg_read_latched(struct mt6351_fg *fg, int *curr_ua,
				  int *car_uah)
{
	unsigned int con0, cur, car_hi, car_lo;
	int ret, clear_ret, idle_ret;

	lockdep_assert_held(&fg->lock);

	/* Request a fresh latch of the current and charge registers. */
	ret = regmap_update_bits(fg->regmap, MT6351_FGADC_CON0, FG_CON0_CTRL,
				 FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(fg->regmap, MT6351_FGADC_CON0, con0,
				       con0 & FG_LATCHDATA_ST,
				       FG_LATCH_POLL_US, FG_LATCH_TIMEOUT_US);
	if (!ret)
		ret = regmap_read(fg->regmap, MT6351_FG_CURRENT_OUT, &cur);
	if (!ret)
		ret = regmap_read(fg->regmap, MT6351_FG_CAR_34_19, &car_hi);
	if (!ret)
		ret = regmap_read(fg->regmap, MT6351_FG_CAR_18_03, &car_lo);

	/*
	 * Release the latch and return the control byte to idle regardless of
	 * the read result. If the clear does not complete the next read would
	 * return a stale value, so report that as an error too.
	 */
	clear_ret = regmap_update_bits(fg->regmap, MT6351_FGADC_CON0,
				       FG_CON0_CTRL, FG_SW_CLEAR);
	if (!clear_ret)
		clear_ret = regmap_read_poll_timeout(fg->regmap, MT6351_FGADC_CON0, con0,
						     !(con0 & FG_LATCHDATA_ST),
						     FG_LATCH_POLL_US, FG_LATCH_TIMEOUT_US);
	idle_ret = regmap_update_bits(fg->regmap, MT6351_FGADC_CON0,
				      FG_CON0_CTRL, 0);

	if (ret)
		return ret;
	if (clear_ret)
		return clear_ret;
	if (idle_ret)
		return idle_ret;

	/* Positive is charging (battery_meter_hal.c:482). */
	*curr_ua = mt6351_fg_cur_to_ua(cur, fg->shunt_uohm);
	*car_uah = mt6351_fg_car_to_uah(car_hi, car_lo, fg->shunt_uohm);
	return 0;
}

static int mt6351_fg_read_voltage(struct mt6351_fg *fg, int *volt_uv)
{
	int ret, mv;

	/* ISENSE is a 3:1 divided voltage; the IIO processed value is in mV. */
	ret = iio_read_channel_processed(fg->vbat, &mv);
	if (ret < 0)
		return ret;
	*volt_uv = mv * 1000;
	return 0;
}

static int mt6351_fg_charge_now(struct mt6351_fg *fg, int car_uah)
{
	return clamp(car_uah - fg->car_empty_uah, 0,
		     fg->psy->battery_info->charge_full_design_uah);
}

static void mt6351_fg_work(struct work_struct *work)
{
	struct mt6351_fg *fg = container_of(work, struct mt6351_fg, work.work);
	struct power_supply_battery_info *bat = fg->psy->battery_info;
	int full_uah = bat->charge_full_design_uah;
	int volt_uv, curr_ua, car_uah, cap, prev_status;
	union power_supply_propval chg = {};
	bool supplied, charged, changed = false;

	mutex_lock(&fg->lock);
	prev_status = fg->status;

	if (mt6351_fg_read_voltage(fg, &volt_uv) ||
	    mt6351_fg_read_latched(fg, &curr_ua, &car_uah))
		goto out;

	fg->ocv_uv = volt_uv - div_s64((s64)curr_ua *
				       bat->factory_internal_resistance_uohm,
				       1000000);

	supplied = power_supply_am_i_supplied(fg->psy) > 0;
	charged = supplied &&
		  !power_supply_get_property_from_supplier(fg->psy,
							   POWER_SUPPLY_PROP_STATUS,
							   &chg) &&
		  chg.intval == POWER_SUPPLY_STATUS_FULL;

	if (fg->anchor_polls < FG_ANCHOR_POLLS) {
		fg->ocv_sum_uv += fg->ocv_uv;
		fg->anchor_polls++;
		cap = power_supply_batinfo_ocv2cap(bat,
				div_s64(fg->ocv_sum_uv, fg->anchor_polls),
				FG_OCV_TEMP_CELSIUS);
		fg->car_empty_uah = car_uah - full_uah / 100 * cap;
	} else if (fg->ocv_uv <= bat->voltage_min_design_uv) {
		fg->car_empty_uah = car_uah;
	}
	if (charged)
		fg->car_empty_uah = car_uah - full_uah;

	/* Never let the counter run past empty or full. */
	fg->car_empty_uah = clamp(fg->car_empty_uah, car_uah - full_uah, car_uah);

	if (curr_ua > FG_CURR_HYST_UA)
		fg->status = POWER_SUPPLY_STATUS_CHARGING;
	else if (curr_ua < -FG_CURR_HYST_UA)
		fg->status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (supplied && mt6351_fg_charge_now(fg, car_uah) >= full_uah)
		fg->status = POWER_SUPPLY_STATUS_FULL;
	else
		fg->status = POWER_SUPPLY_STATUS_NOT_CHARGING;

	cap = DIV_ROUND_CLOSEST_ULL(100ULL * mt6351_fg_charge_now(fg, car_uah),
				    full_uah);
	changed = fg->status != prev_status || cap != fg->last_capacity;
	fg->last_capacity = cap;

	dev_dbg(fg->psy->dev.parent,
		"V %d uV, I %d uA, OCV %d uV, CAR %d uAh, charge %d uAh\n",
		volt_uv, curr_ua, fg->ocv_uv, car_uah,
		mt6351_fg_charge_now(fg, car_uah));
out:
	queue_delayed_work(system_percpu_wq, &fg->work,
			   fg->anchor_polls < FG_ANCHOR_POLLS ?
			   FG_ANCHOR_POLL_TIME : FG_POLL_TIME);
	mutex_unlock(&fg->lock);

	if (changed)
		power_supply_changed(fg->psy);
}

static int mt6351_fg_get_property(struct power_supply *psy,
				  enum power_supply_property psp,
				  union power_supply_propval *val)
{
	struct mt6351_fg *fg = power_supply_get_drvdata(psy);
	int full_uah = psy->battery_info->charge_full_design_uah;
	int curr_ua, car_uah, ret;

	guard(mutex)(&fg->lock);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = fg->status;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6351_fg_read_voltage(fg, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = fg->ocv_uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = full_uah;
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	default:
		break;
	}

	ret = mt6351_fg_read_latched(fg, &curr_ua, &car_uah);
	if (ret)
		return ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = curr_ua;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = car_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_NOW:
		val->intval = mt6351_fg_charge_now(fg, car_uah);
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = DIV_ROUND_CLOSEST_ULL(100ULL *
					mt6351_fg_charge_now(fg, car_uah),
					full_uah);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static void mt6351_fg_external_power_changed(struct power_supply *psy)
{
	struct mt6351_fg *fg = power_supply_get_drvdata(psy);

	mod_delayed_work(system_percpu_wq, &fg->work, FG_SETTLE_TIME);
}

static void mt6351_fg_cancel_work(void *data)
{
	struct mt6351_fg *fg = data;

	disable_delayed_work_sync(&fg->work);
}

static int mt6351_fg_hw_init(struct mt6351_fg *fg)
{
	int ret;

	/* Ungate the FGADC analog and digital clocks. */
	ret = regmap_update_bits(fg->regmap, MT6351_TOP_CKPDN_CON2,
				 FGADC_ANA_CK_PDN | FGADC_DIG_CK_PDN, 0);
	if (ret)
		return ret;

	/*
	 * Set current/auto-calibration mode, then enable the gauge. Restart it
	 * even if the bootloader has started it, as the vendor does
	 * (battery_meter_hal.c:336-344): left as it is, it stops while the SoC
	 * turns off the 26 MHz clock in system suspend and reads far too low
	 * afterwards. The coulomb count is kept.
	 */
	ret = regmap_update_bits(fg->regmap, MT6351_FGADC_CON0,
				 FG_CAL | FG_AUTOCALRATE | FG_ON, FG_INIT_CAL);
	if (ret)
		return ret;
	ret = regmap_update_bits(fg->regmap, MT6351_FGADC_CON0, FG_ON, FG_ON);
	if (ret)
		return ret;

	/*
	 * The current and charge LSBs assume an oversample rate of 8; enforce
	 * it whether or not the bootloader already started the gauge.
	 */
	return regmap_update_bits(fg->regmap, MT6351_FGADC_CON15, FG_OSR,
				  FIELD_PREP(FG_OSR, 8));
}

static const enum power_supply_property mt6351_fg_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_NOW,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CAPACITY,
};

static const struct power_supply_desc mt6351_fg_psy_desc = {
	.name			= "mt6351-fuel-gauge",
	.type			= POWER_SUPPLY_TYPE_BATTERY,
	.get_property		= mt6351_fg_get_property,
	.external_power_changed	= mt6351_fg_external_power_changed,
	.properties		= mt6351_fg_properties,
	.num_properties		= ARRAY_SIZE(mt6351_fg_properties),
};

static int mt6351_fg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *mt6397 = dev_get_drvdata(dev->parent);
	struct power_supply_config psy_cfg = {};
	struct power_supply_battery_info *bat;
	struct mt6351_fg *fg;
	int ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->regmap = mt6397->regmap;
	fg->status = POWER_SUPPLY_STATUS_UNKNOWN;

	ret = device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				       &fg->shunt_uohm);
	if (ret || !fg->shunt_uohm)
		return dev_err_probe(dev, -EINVAL,
				     "missing/invalid shunt-resistor-micro-ohms\n");

	fg->vbat = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(fg->vbat))
		return dev_err_probe(dev, PTR_ERR(fg->vbat), "getting vbat channel\n");

	ret = devm_mutex_init(dev, &fg->lock);
	if (ret)
		return ret;

	/* Initialised before registering: external_power_changed() queues it. */
	INIT_DELAYED_WORK(&fg->work, mt6351_fg_work);

	ret = mt6351_fg_hw_init(fg);
	if (ret)
		return dev_err_probe(dev, ret, "initialising FGADC\n");

	platform_set_drvdata(pdev, fg);

	psy_cfg.drv_data = fg;
	psy_cfg.fwnode = dev_fwnode(dev);
	fg->psy = devm_power_supply_register(dev, &mt6351_fg_psy_desc, &psy_cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy),
				     "registering power supply\n");

	/* Stop polling before the power supply is unregistered. */
	ret = devm_add_action_or_reset(dev, mt6351_fg_cancel_work, fg);
	if (ret)
		return ret;

	bat = fg->psy->battery_info;
	if (!bat || bat->charge_full_design_uah <= 0 ||
	    bat->factory_internal_resistance_uohm < 0 || !bat->ocv_table[0])
		return dev_err_probe(dev, -ENODEV,
				     "battery design capacity, internal resistance or OCV table missing\n");

	queue_delayed_work(system_percpu_wq, &fg->work, 0);
	flush_delayed_work(&fg->work);
	return 0;
}

static int mt6351_fg_suspend(struct device *dev)
{
	struct mt6351_fg *fg = dev_get_drvdata(dev);

	disable_delayed_work_sync(&fg->work);
	return 0;
}

/* The coulomb counter keeps running in suspend; just resume polling. */
static int mt6351_fg_resume(struct device *dev)
{
	struct mt6351_fg *fg = dev_get_drvdata(dev);

	enable_delayed_work(&fg->work);
	mod_delayed_work(system_percpu_wq, &fg->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6351_fg_pm_ops, mt6351_fg_suspend,
				mt6351_fg_resume);

static const struct of_device_id mt6351_fg_of_match[] = {
	{ .compatible = "mediatek,mt6351-fuel-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6351_fg_of_match);

static struct platform_driver mt6351_fg_driver = {
	.driver = {
		.name = "mt6351-fuel-gauge",
		.of_match_table = mt6351_fg_of_match,
		.pm = pm_sleep_ptr(&mt6351_fg_pm_ops),
	},
	.probe = mt6351_fg_probe,
};
module_platform_driver(mt6351_fg_driver);

MODULE_AUTHOR("Miroslav Mraz <miroslav.mraz@techmania.cz>");
MODULE_DESCRIPTION("MediaTek MT6351 PMIC fuel gauge");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
