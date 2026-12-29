// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024, Danila Tikhonov <danila@jiaxyga.com>
 */

#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include <linux/unaligned.h>

/* BATT offsets */
#define QG_PERPH_SUBTYPE_REG		0x05
#define  QG_SUBTYPE_10A			0x04
#define QG_DATA_CTL2_REG		0x42
#define  QG_BURST_AVG_HOLD_FOR_READ	BIT(0)
#define QG_S7_PON_OCV_V_DATA0_REG	0x70 /* 2-byte 0x70-0x71 */
#define QG_S7_PON_OCV_I_DATA0_REG	0x72 /* 2-byte 0x72-0x73 */
#define QG_S2_NORMAL_AVG_V_DATA0_REG	0x80 /* 2-byte 0x80-0x81 */
#define QG_S2_NORMAL_AVG_I_DATA0_REG	0x82 /* 2-byte 0x82-0x83 */
#define QG_V_ACCUM_DATA0_RT_REG		0x88 /* 3 bytes voltage, 3 current, 1 count */
#define  QG_ACCUM_COUNT_MIN		10
#define QG_V_FIFO0_DATA0_REG		0x90 /* 8 times 2 bytes */
#define QG_I_FIFO0_DATA0_REG		0xa0 /* 8 times 2 bytes */
#define  QG_FIFO_LENGTH			8
#define QG_LAST_ADC_V_DATA0_REG		0xc0 /* 2-byte 0xc0-0xc1 */
#define QG_LAST_BURST_AVG_I_DATA0_REG	0xc6 /* 2-byte 0xc6-0xc7 */

/* A result that has not been measured yet */
#define QG_NO_DATA			0x8000

#define QG_I_LSB_5A_NA			152588
#define QG_I_LSB_10A_NA			305176

/* The S2 averages cover 256 samples, 300 ms apart */
#define QG_SAMPLE_MS			300
#define QG_S2_WINDOW_MS			(256 * QG_SAMPLE_MS)
#define QG_UPDATE_MS			30000

/*
 * The average of the open circuit voltage over QG_OCV_AVG_MS corrects the
 * counted charge. The larger the current, the less that voltage is known: at
 * QG_OCV_HALF_MA a reading counts half.
 */
#define QG_OCV_HALF_MA			150
#define QG_OCV_AVG_MS			(20 * 60 * 1000)

/*
 * After a step of the current the voltage takes most of the drop over the
 * internal resistance at once. A fifth of it follows with a time constant of
 * about one average, so of a new average it has seen 3/8, at its end 5/8.
 */
#define QG_LAG_PART			5
#define QG_LAG_IN_AVG(step)		((step) / 8 * 3)
#define QG_LAG_AFTER_AVG(step)		((step) / 8 * 5)

/* Charge in parts per million of the cell's capacity */
#define QG_PPM_PER_PERCENT		10000

/* SRAM offsets */
#define QG_SDAM_LEARNED_CAPACITY_OFFSET	0x68 /* 2-byte 0x68-0x69 */

struct qcom_qg_chip {
	struct device *dev;
	struct regmap *regmap;
	unsigned int base;
	unsigned int current_lsb_na;

	/* Protects the burst average hold */
	struct mutex hold_lock;

	struct iio_channel *batt_therm_chan;

	struct nvmem_device *sdam;

	struct power_supply *batt_psy;
	struct power_supply_battery_info *batt_info;

	/* Protects the state of the charge */
	struct mutex charge_lock;
	struct delayed_work charge_work;
	int charge_ppm;
	unsigned int ocv_ms;
	int ocv_uv;
	int avg_uv;
	int avg_ua;
	int lag_ua;
	ktime_t updated;
	bool valid;
	bool low;
	int capacity;
};

static int qcom_qg_get_current(struct qcom_qg_chip *chip, u8 offset, int *val)
{
	s16 temp;
	u8 readval[2];
	int ret;

	ret = regmap_bulk_read(chip->regmap, chip->base + offset, readval, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read current: %d\n", ret);
		return ret;
	}

	temp = (s16)(readval[1] << 8 | readval[0]);
	if ((u16)temp == QG_NO_DATA)
		return -ENODATA;

	*val = div_s64((s64)temp * chip->current_lsb_na, 1000);

	/*
	 * PSY API expects charging batteries to report a positive current, which is inverted
	 * to what the PMIC reports.
	 */
	*val = -*val;

	return 0;
}

static int qcom_qg_get_current_now(struct qcom_qg_chip *chip, int *val)
{
	unsigned int reg = chip->base + QG_DATA_CTL2_REG;
	int ret, ret2;

	guard(mutex)(&chip->hold_lock);

	/* The burst average must not change between the two bytes */
	ret = regmap_set_bits(chip->regmap, reg, QG_BURST_AVG_HOLD_FOR_READ);
	if (ret)
		return ret;

	ret = qcom_qg_get_current(chip, QG_LAST_BURST_AVG_I_DATA0_REG, val);
	ret2 = regmap_clear_bits(chip->regmap, reg, QG_BURST_AVG_HOLD_FOR_READ);

	return ret ?: ret2;
}

static int qcom_qg_get_voltage(struct qcom_qg_chip *chip, u8 offset, int *val)
{
	int ret, temp;
	u8 readval[2];

	ret = regmap_bulk_read(chip->regmap, chip->base + offset, readval, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read voltage: %d\n", ret);
		return ret;
	}

	temp = readval[1] << 8 | readval[0];
	if (!temp || temp == QG_NO_DATA)
		return -ENODATA;

	*val = div_u64((u64)temp * 194637, 1000);

	return 0;
}

/* Without a table assume that the capacity is linear in the voltage */
static int qcom_qg_ocv_to_ppm(struct qcom_qg_chip *chip, int ocv, int temp)
{
	struct power_supply_battery_info *info = chip->batt_info;
	int min = info->voltage_min_design_uv;
	int max = info->voltage_max_design_uv;

	if (info->ocv_table[0])
		return power_supply_batinfo_ocv2cap(info, ocv, temp) *
		       QG_PPM_PER_PERCENT;

	if (max <= min)
		return -EINVAL;

	return clamp(div_s64((s64)(ocv - min) * 100 * QG_PPM_PER_PERCENT,
			     max - min), 0, 100 * QG_PPM_PER_PERCENT);
}

/* An averaged voltage and the current that belongs to it */
static int qcom_qg_get_average(struct qcom_qg_chip *chip, u8 v_reg, u8 i_reg,
			       int *voltage, int *current_ua)
{
	int ret;

	ret = qcom_qg_get_voltage(chip, v_reg, voltage);
	if (ret)
		return ret;

	return qcom_qg_get_current(chip, i_reg, current_ua);
}

/*
 * The average that is still being taken: the sums of its samples so far. They
 * change with every sample, so read them until two readings agree.
 */
static int qcom_qg_get_running(struct qcom_qg_chip *chip, int *voltage,
			       int *current_ua, unsigned int *ms)
{
	u8 sum[7], last[7] = {};
	int ret, i, count;

	for (i = 0; i < 4; i++) {
		ret = regmap_bulk_read(chip->regmap,
				       chip->base + QG_V_ACCUM_DATA0_RT_REG,
				       sum, sizeof(sum));
		if (ret)
			return ret;

		count = sum[6];
		if (count < QG_ACCUM_COUNT_MIN)
			return -ENODATA;

		if (!memcmp(sum, last, sizeof(sum)))
			break;
		memcpy(last, sum, sizeof(sum));
	}
	if (i == 4)
		return -ENODATA;

	*voltage = div_u64((u64)get_unaligned_le24(sum) * 194637, count * 1000);
	*current_ua = -div_s64((s64)sign_extend32(get_unaligned_le24(sum + 3), 23) *
			       chip->current_lsb_na, count * 1000);
	*ms = count * QG_SAMPLE_MS;

	return 0;
}

/*
 * A voltage without the drop over the internal resistance. lag_ua is the
 * current that the slow part of the resistance has followed so far.
 */
static int qcom_qg_get_ocv(struct qcom_qg_chip *chip, int voltage,
			   int current_ua, int lag_ua)
{
	int uohm = max(chip->batt_info->factory_internal_resistance_uohm, 0);
	s64 ua = (QG_LAG_PART - 1LL) * current_ua + lag_ua;

	return voltage - div_s64(ua * uohm, QG_LAG_PART * 1000000);
}

/*
 * Move the charge towards what an open circuit voltage seen for ms tells. The
 * load that it still recovers from makes it as uncertain as the present one.
 */
static void qcom_qg_correct_charge(struct qcom_qg_chip *chip, int ocv, int temp,
				   int current_ua, unsigned int ms)
{
	unsigned int ma = max(abs(current_ua), abs(chip->lag_ua)) / 1000;

	chip->ocv_uv = ocv;

	ms = div_u64((u64)ms * QG_OCV_HALF_MA * QG_OCV_HALF_MA,
		     QG_OCV_HALF_MA * QG_OCV_HALF_MA + ma * ma);
	if (!ms)
		return;

	chip->ocv_ms = min(chip->ocv_ms + ms, QG_OCV_AVG_MS);
	chip->charge_ppm +=
		div_s64((s64)(qcom_qg_ocv_to_ppm(chip, ocv, temp) -
			      chip->charge_ppm) * ms, chip->ocv_ms);
}

/*
 * The averages start again with every reboot, and the first one takes 77 s.
 * Until then there are the voltage that the PMIC measured when it started, the
 * last average from before and the one that is still being taken.
 *
 * The first comes without a current, its register always reads 0. A load
 * lowers it and a charger raises it, by an unknown amount. The last average
 * has a current and tells more, unless the battery was charged while the
 * phone was off. Then it is too low, so after a load take the higher one.
 *
 * Neither may contradict what flows now, for any resistance between half and
 * one and a half of the expected one.
 */
static int qcom_qg_start_charge(struct qcom_qg_chip *chip, int temp)
{
	int i, voltage, current_ua, ocv, half, start = 0;
	unsigned int ms;

	for (i = 0; i < QG_FIFO_LENGTH; i++)
		if (!qcom_qg_get_average(chip, QG_V_FIFO0_DATA0_REG + 2 * i,
					 QG_I_FIFO0_DATA0_REG + 2 * i,
					 &voltage, &current_ua)) {
			chip->lag_ua = current_ua;
			ocv = qcom_qg_get_ocv(chip, voltage, current_ua,
					      current_ua);
			qcom_qg_correct_charge(chip, ocv, temp, current_ua,
					       QG_S2_WINDOW_MS);
		}
	if (chip->ocv_ms)
		return 0;

	if (!qcom_qg_get_voltage(chip, QG_S7_PON_OCV_V_DATA0_REG, &voltage))
		start = voltage;

	if (!qcom_qg_get_average(chip, QG_S2_NORMAL_AVG_V_DATA0_REG,
				 QG_S2_NORMAL_AVG_I_DATA0_REG,
				 &voltage, &current_ua)) {
		ocv = qcom_qg_get_ocv(chip, voltage, current_ua, current_ua);
		if (!start || current_ua > 0 || (current_ua < 0 && ocv > start)) {
			start = ocv;
			chip->lag_ua = current_ua;
		}
	}

	if (!qcom_qg_get_running(chip, &voltage, &current_ua, &ms)) {
		half = (voltage - qcom_qg_get_ocv(chip, voltage, current_ua,
						  current_ua)) / 2;
		if (start)
			start = clamp(start, voltage - max(half, 3 * half),
				      voltage - min(half, 3 * half));

		ocv = qcom_qg_get_ocv(chip, voltage, current_ua, chip->lag_ua +
				      QG_LAG_IN_AVG(current_ua - chip->lag_ua));
		qcom_qg_correct_charge(chip, ocv, temp, current_ua, ms);
	}

	if (start)
		qcom_qg_correct_charge(chip, start, temp, 0, QG_S2_WINDOW_MS);

	return chip->ocv_ms ? 0 : -ENODATA;
}

/*
 * Count the charge that flows and correct it slowly with the open circuit
 * voltage. The voltage alone is not enough: a load lowers it for minutes, and
 * the curve is so flat that 10 mV are a few percent.
 */
static int qcom_qg_update_charge(struct qcom_qg_chip *chip)
{
	struct power_supply_battery_info *info = chip->batt_info;
	int voltage_max = info->constant_charge_voltage_max_uv > 0 ?
			  info->constant_charge_voltage_max_uv :
			  info->voltage_max_design_uv;
	int ret, voltage, ocv, current_ua, step, temp, empty, full;
	ktime_t now = ktime_get_boottime();
	unsigned int ms;
	bool low;

	lockdep_assert_held(&chip->charge_lock);

	ret = iio_read_channel_processed(chip->batt_therm_chan, &temp);
	if (ret < 0)
		return ret;
	temp /= 1000;

	empty = qcom_qg_ocv_to_ppm(chip, info->voltage_min_design_uv, temp);
	full = qcom_qg_ocv_to_ppm(chip, voltage_max, temp);
	if (full <= empty)
		return -EINVAL;

	if (!chip->ocv_ms) {
		ret = qcom_qg_start_charge(chip, temp);
		if (ret)
			return ret;
		chip->updated = now;
	}

	/* Without a first entry the average is still from before the reboot */
	ret = qcom_qg_get_average(chip, QG_V_FIFO0_DATA0_REG,
				  QG_I_FIFO0_DATA0_REG, &voltage, &current_ua);
	if (!ret)
		ret = qcom_qg_get_average(chip, QG_S2_NORMAL_AVG_V_DATA0_REG,
					  QG_S2_NORMAL_AVG_I_DATA0_REG,
					  &voltage, &current_ua);
	if (ret && ret != -ENODATA)
		return ret;

	if (!ret) {
		ms = clamp(ktime_ms_delta(now, chip->updated), 0, QG_OCV_AVG_MS);
		chip->updated = now;

		/*
		 * A single S2 current cannot account for a long gap. Give
		 * the voltage more weight as the old estimate ages, but do
		 * not forget a settled one, so that a load still counts less,
		 * and do not trust a young one more than before. An unchanged
		 * reading may predate the gap.
		 */
		if (ms > 2 * QG_S2_WINDOW_MS) {
			ms = min(ms, QG_OCV_AVG_MS - QG_S2_WINDOW_MS);
			if (voltage == chip->avg_uv && current_ua == chip->avg_ua)
				ms = 0;
			chip->lag_ua = current_ua;
			chip->ocv_ms = min(chip->ocv_ms, QG_OCV_AVG_MS - ms);
		} else if (info->charge_full_design_uah > 0) {
			chip->charge_ppm +=
				div64_s64((s64)current_ua * ms * 10,
					  36LL * info->charge_full_design_uah);
		}

		/* The same average again tells the same, only for longer */
		ocv = chip->ocv_uv;
		if (voltage != chip->avg_uv || current_ua != chip->avg_ua) {
			step = current_ua - chip->lag_ua;
			ocv = qcom_qg_get_ocv(chip, voltage, current_ua,
					      chip->lag_ua + QG_LAG_IN_AVG(step));
			chip->lag_ua += QG_LAG_AFTER_AVG(step);
			chip->avg_uv = voltage;
			chip->avg_ua = current_ua;
		}
		qcom_qg_correct_charge(chip, ocv, temp, current_ua, ms);

		/*
		 * At the minimum voltage the system can lose its supply at any
		 * moment, whatever was counted: report an empty battery for as
		 * long as that lasts. But a heavy load alone lowers the voltage
		 * that far, and the charge is still there when it ends. Forget
		 * it only when the open circuit voltage is at the minimum too.
		 */
		low = voltage <= info->voltage_min_design_uv;
		if (low != chip->low)
			dev_info(chip->dev, "Voltage %s the minimum: %d uV at %d uA\n",
				 low ? "down to" : "back above", voltage,
				 current_ua);
		chip->low = low;
		if (ocv <= info->voltage_min_design_uv)
			chip->charge_ppm = empty;
	}

	chip->charge_ppm = clamp(chip->charge_ppm, 0, 100 * QG_PPM_PER_PERCENT);

	/*
	 * 0 is the minimum design voltage and 100 the voltage the charger
	 * stops at.
	 */
	chip->capacity = chip->low ? 0 :
			 clamp(div_s64((s64)(chip->charge_ppm - empty) * 100,
				       full - empty), 0, 100);
	chip->valid = true;

	return 0;
}

/* The worker alone moves the charge, a reader only starts it */
static int qcom_qg_get_charge(struct qcom_qg_chip *chip, int *capacity, int *ocv)
{
	int ret;

	guard(mutex)(&chip->charge_lock);

	if (!chip->valid) {
		ret = qcom_qg_update_charge(chip);
		if (ret)
			return ret;
	}

	*capacity = chip->capacity;
	*ocv = chip->ocv_uv;

	return 0;
}

static void qcom_qg_charge_work(struct work_struct *work)
{
	struct qcom_qg_chip *chip = container_of(work, struct qcom_qg_chip,
						 charge_work.work);
	int ret, old, new;

	scoped_guard(mutex, &chip->charge_lock) {
		old = chip->capacity;
		ret = qcom_qg_update_charge(chip);
		new = chip->capacity;
	}

	if (ret)
		dev_err_ratelimited(chip->dev, "Failed to update the charge: %d\n",
				    ret);
	else if (new != old)
		power_supply_changed(chip->batt_psy);

	queue_delayed_work(system_freezable_power_efficient_wq,
			   &chip->charge_work, msecs_to_jiffies(QG_UPDATE_MS));
}

static enum power_supply_property qcom_qg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
};

static int qcom_qg_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct qcom_qg_chip *chip = power_supply_get_drvdata(psy);
	int ret, capacity, ocv;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		/* The charger knows best, it also sees the end of the charge */
		if (!power_supply_get_property_from_supplier(psy, psp, val))
			break;

		/*
		 * power_supply_am_i_supplied() returns -ENODEV (truthy) when no
		 * supplier is registered, so only a strictly positive result
		 * means we are actually being charged; anything else is
		 * discharging. Report FULL at 100% so UPower stops charging UI
		 * and does not defer its low-battery shutdown.
		 */
		if (power_supply_am_i_supplied(psy) > 0) {
			ret = qcom_qg_get_charge(chip, &capacity, &ocv);
			val->intval = (!ret && capacity == 100) ?
				POWER_SUPPLY_STATUS_FULL :
				POWER_SUPPLY_STATUS_CHARGING;
		} else {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		}
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = chip->batt_info->voltage_max_design_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = chip->batt_info->voltage_min_design_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = qcom_qg_get_voltage(chip,
				QG_LAST_ADC_V_DATA0_REG, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		ret = qcom_qg_get_voltage(chip,
				QG_S2_NORMAL_AVG_V_DATA0_REG, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		ret = qcom_qg_get_charge(chip, &capacity, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = qcom_qg_get_current_now(chip, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		ret = qcom_qg_get_current(chip,
				QG_S2_NORMAL_AVG_I_DATA0_REG, &val->intval);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = chip->batt_info->charge_full_design_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = 0;
		ret = nvmem_device_read(chip->sdam,
				QG_SDAM_LEARNED_CAPACITY_OFFSET, 2, &val->intval);
		if (ret < 0)
			return ret;
		val->intval *= 1000; /* mAh to uAh */
		/* Nothing learned, or the memory lost its supply */
		if (!val->intval || val->intval == U16_MAX * 1000)
			val->intval = chip->batt_info->charge_full_design_uah;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = qcom_qg_get_charge(chip, &val->intval, &ocv);
		if (ret)
			return ret;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = iio_read_channel_processed
					(chip->batt_therm_chan, &val->intval);
		if (ret < 0)
			return ret;
		val->intval /= 100; /* 1/1000 °C (millidegC) to 1/10 °C */
		break;
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
	return 0;
}

/* The properties need the battery information, so take it before they appear */
static int qcom_qg_init(struct power_supply *psy)
{
	struct qcom_qg_chip *chip = power_supply_get_drvdata(psy);

	if (!psy->battery_info)
		return dev_err_probe(chip->dev, -ENODEV, "No battery info\n");

	chip->batt_info = psy->battery_info;

	return 0;
}

static struct power_supply_desc batt_psy_desc = {
	.name = "qcom_qg",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = qcom_qg_props,
	.num_properties = ARRAY_SIZE(qcom_qg_props),
	.get_property = qcom_qg_get_property,
	.init = qcom_qg_init,
	.external_power_changed = power_supply_changed,
};

static int qcom_qg_probe(struct platform_device *pdev)
{
	struct qcom_qg_chip *chip;
	struct power_supply_config psy_cfg = {};
	unsigned int subtype;
	int ret;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;

	/* Regmap */
	chip->regmap = dev_get_regmap(chip->dev->parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "Failed to locate the regmap\n");

	/* Get base address */
	ret = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (ret < 0)
		return dev_err_probe(chip->dev, ret,
				     "Couldn't read base address\n");

	ret = regmap_read(chip->regmap, chip->base + QG_PERPH_SUBTYPE_REG,
			  &subtype);
	if (ret)
		return dev_err_probe(chip->dev, ret,
				     "Failed to read the subtype\n");

	/* The subtype tells the range of the current ADC */
	chip->current_lsb_na = subtype == QG_SUBTYPE_10A ? QG_I_LSB_10A_NA :
							   QG_I_LSB_5A_NA;

	ret = devm_mutex_init(chip->dev, &chip->hold_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(chip->dev, &chip->charge_lock);
	if (ret)
		return ret;

	/* ADC for thermal channel */
	chip->batt_therm_chan = devm_iio_channel_get(chip->dev, "batt-therm");
	if (IS_ERR(chip->batt_therm_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->batt_therm_chan),
				     "Couldn't get batt-therm IIO channel\n");

	/* NVMEM for SDAM access */
	chip->sdam = devm_nvmem_device_get(chip->dev, NULL);
	if (IS_ERR(chip->sdam))
		return dev_err_probe(chip->dev, PTR_ERR(chip->sdam),
				     "Couldn't get SDAM nvmem device\n");

	psy_cfg.drv_data = chip;
	psy_cfg.fwnode = dev_fwnode(chip->dev);

	/* Power supply */
	chip->batt_psy =
		devm_power_supply_register(chip->dev, &batt_psy_desc, &psy_cfg);
	if (IS_ERR(chip->batt_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->batt_psy),
				     "Failed to register power supply\n");

	ret = devm_delayed_work_autocancel(chip->dev, &chip->charge_work,
					   qcom_qg_charge_work);
	if (ret)
		return ret;

	queue_delayed_work(system_freezable_power_efficient_wq,
			   &chip->charge_work, 0);

	platform_set_drvdata(pdev, chip);

	return 0;
}

static const struct of_device_id qcom_qg_of_match[] = {
	{ .compatible = "qcom,pm6150-qg", },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, qcom_qg_of_match);

static struct platform_driver qcom_qg_driver = {
	.driver = {
		.name = "qcom,qcom_qg",
		.of_match_table = qcom_qg_of_match,
	},
	.probe = qcom_qg_probe,
};

module_platform_driver(qcom_qg_driver);

MODULE_AUTHOR("Danila Tikhonov <danila@jiaxyga.com>");
MODULE_DESCRIPTION("Qualcomm PMIC QGauge (QG) driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
