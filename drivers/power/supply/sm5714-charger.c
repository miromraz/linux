// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024, map220v <map220v300@gmail.com>
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/led-class-flash.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/regulator/driver.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define SM5714_CHG_REG_STATUS1            0x0D
#define SM5714_CHG_STATUS1_VBUSOK         BIT(0)
#define SM5714_CHG_STATUS1_VBUSOVP        BIT(2)
#define SM5714_CHG_REG_STATUS2            0x0E
#define SM5714_CHG_STATUS2_NOBAT          BIT(2)
#define SM5714_CHG_STATUS2_CHGON          BIT(3)
#define SM5714_CHG_STATUS2_TOPOFF         BIT(5)
#define SM5714_CHG_STATUS2_WDT_EXPIRED    BIT(7)
#define SM5714_CHG_REG_STATUS3            0x0F
#define SM5714_CHG_REG_STATUS4            0x10
#define SM5714_CHG_REG_STATUS5            0x11

#define SM5714_CHG_REG_CNTL1              0x13
#define SM5714_CHG_CNTL1_AICLEN           BIT(6)
#define SM5714_CHG_CNTL1_ENCHG            BIT(3)
#define SM5714_CHG_REG_CNTL2              0x14	/* bits 3:0 operating mode */
#define SM5714_CHG_REG_VBUSCNTL           0x15
#define SM5714_CHG_REG_CHGCNTL2           0x18
#define SM5714_CHG_REG_CHGCNTL4           0x1A
#define SM5714_CHG_CHGCNTL4_AUTOSTOP      BIT(6)
#define SM5714_CHG_CHGCNTL4_BATREG        GENMASK(5, 0)
#define SM5714_CHG_REG_CHGCNTL5           0x1B
#define SM5714_CHG_REG_CHGCNTL7           0x1D
#define SM5714_CHG_CHGCNTL7_TOPOFF_TIMER  GENMASK(4, 3)
#define SM5714_CHG_REG_WDTCNTL            0x22
#define SM5714_CHG_WDTCNTL_EN             BIT(0)
#define SM5714_CHG_WDTCNTL_TIMER          GENMASK(2, 1)
#define SM5714_CHG_WDTCNTL_KICK           BIT(3)
#define SM5714_CHG_WDTCNTL_CLEAR          BIT(6)
#define SM5714_CHG_REG_BSTCNTL1           0x23	/* 3:0 boost voltage, 7:6 OTG current */
#define SM5714_CHG_REG_FLEDCNTL1          0x41	/* 1:0 LED mode */
#define SM5714_CHG_REG_FLEDCNTL2          0x42
#define SM5714_FLEDCNTL2_FLASH_CUR        GENMASK(3, 0)
#define SM5714_FLEDCNTL2_TORCH_CUR        GENMASK(6, 4)
#define SM5714_CHG_REG_CHGCNTL11          0x46
#define SM5714_CHG_CHGCNTL11_AICL_TH      GENMASK(7, 6)

#define SM5714_OP_MODE_SUSPEND            0x0
#define SM5714_OP_MODE_CHG_ON_VBUS        0x5
#define SM5714_OP_MODE_USB_OTG            0x7
#define SM5714_OP_MODE_FLASH_BOOST        0x8
#define SM5714_BSTOUT_4500MV              0x1
#define SM5714_BSTOUT_5100MV              0x6
#define SM5714_OTG_CURRENT_500MA          0x0
#define SM5714_OTG_CURRENT_900MA          0x1
#define SM5714_FLED_MODE_OFF              0x0
#define SM5714_FLED_MODE_TORCH            0x1
#define SM5714_FLED_MODE_FLASH            0x2
#define SM5714_TORCH_MAX_BRIGHTNESS       8	/* 50..225 mA in 25 mA steps */
/*
 * Camera-facing flash requests use the vendor conversion and its 1500 mA
 * limit. The A52Q DT separately describes register codes 0..15 as 600..1350
 * mA in 50 mA steps; do not confuse that register comment with request values.
 */
#define SM5714_FLASH_MIN_UA               600000
#define SM5714_FLASH_STEP_UA              50000
#define SM5714_FLASH_MAX_UA               1500000
/* No hardware flash timer is known: a work item ends the strobe */
#define SM5714_FLASH_TIMEOUT_MIN_US       10000
#define SM5714_FLASH_TIMEOUT_STEP_US      10000
#define SM5714_FLASH_TIMEOUT_MAX_US       1280000	/* vendor flash duration-ms */
#define SM5714_AICL_TH_4500MV             0x2
#define SM5714_TOPOFF_TIMER_45MIN         0x3
#define SM5714_WDT_TIMER_90S              0x2

/* Limits of the vendor buck charging policy (Galaxy A52 battery DT) */
#define SM5714_INPUT_MAX_MA               3000
#define SM5714_CHARGE_MAX_MA              2800
#define SM5714_SAFE_INPUT_MA              500
#define SM5714_HV_MV                      5500
#define SM5714_POLL_INTERVAL              msecs_to_jiffies(30000)
/* wake from suspend for the policy well within the 90 s watchdog */
#define SM5714_WAKE_INTERVAL              ms_to_ktime(60000)

/* Battery temperature zones, in the order of rising temperature */
enum sm5714_zone {
	SM5714_ZONE_COLD,
	SM5714_ZONE_COOL3,
	SM5714_ZONE_COOL2,
	SM5714_ZONE_COOL1,
	SM5714_ZONE_NORMAL,
	SM5714_ZONE_WARM,
	SM5714_ZONE_OVERHEAT,
	SM5714_ZONE_OVERHEATLIMIT,
};

/*
 * Zone boundaries in tenths of a degree Celsius. Boundary i separates
 * zone i from zone i + 1. The cool boundaries are left upwards above the
 * value, the hot ones are entered at the value. Leaving a zone towards
 * NORMAL needs 1.9 degrees of hysteresis.
 *
 * The vendor limits are 0, 5, 15, 18, 42, 50 and 70 C on the vendor table
 * for this NTC. Near 0 C the standard 100k table reads up to 0.6 degrees
 * warmer for the same ADC code, so the cool limits are the vendor ones
 * converted through the standard table. The hot side differs by less than
 * 0.1 degree up to 50 C.
 */
static const int sm5714_zone_bound[] = { 6, 55, 152, 181, 420, 500, 700 };
#define SM5714_ZONE_HYST                  19

/* Charge current cap per zone in mA; 0 means no charging */
static const int sm5714_zone_ichg[] = {
	[SM5714_ZONE_COLD]		= 0,
	[SM5714_ZONE_COOL3]		= 437,
	[SM5714_ZONE_COOL2]		= 1047,
	[SM5714_ZONE_COOL1]		= SM5714_CHARGE_MAX_MA,
	[SM5714_ZONE_NORMAL]		= SM5714_CHARGE_MAX_MA,
	[SM5714_ZONE_WARM]		= 1563,
	[SM5714_ZONE_OVERHEAT]		= 0,
	[SM5714_ZONE_OVERHEATLIMIT]	= 0,
};

#define SM5714_WARM_FLOAT_MV              4150
#define SM5714_WARM_RECHARGE_MV           4000
#define SM5714_WARM_BUCK_ON_MV            4100
#define SM5714_COOL_RECHARGE_MV           4230
#define SM5714_RECHARGE_MV                4310
#define SM5714_FULL_MV                    4280

/*
 * Charger thermistor limits, in tenths of a degree on the standard 100k
 * table, which reads 1.0..2.0 degrees hotter than the vendor table for
 * this NTC: vendor 55.5/53.0 degrees become 56.9/54.3.
 */
#define SM5714_CHG_HOT_LIMIT              569
#define SM5714_CHG_HOT_RELEASE            543
#define SM5714_CHG_BUCK_OFF               700

/*
 * Mix limit: a warm battery (42.0 C, released at 39.0 C) next to a hot
 * charger (vendor 50.0 C, 51.3 C here) caps the input to what charges
 * at the first top-off current plus 50 mA: float * 700 mA / (0.9 * VBUS).
 */
#define SM5714_MIX_BATT_HOT               420
#define SM5714_MIX_BATT_RELEASE           390
#define SM5714_MIX_CHG_HOT                513
#define SM5714_MIX_INPUT_MA               (650 + 50)

/* Safety timer: 9120 s at 3650 mA, 5400 s after a recharge */
#define SM5714_TIMER_CURRENT_MA           3650
#define SM5714_TIMER_BUDGET               (9120LL * 1000 * SM5714_TIMER_CURRENT_MA)
#define SM5714_TIMER_RECHARGE_BUDGET      (5400LL * 1000 * SM5714_TIMER_CURRENT_MA)
#define SM5714_TIMER_IDLE_RUNS            5

#define SM5714_TEMP_NONE                  INT_MIN

struct sm5714_charger {
	struct device *dev;
	struct power_supply *psy;
	struct regmap *regmap;
	struct iio_channel *batt_therm;
	struct iio_channel *chg_therm;
	struct delayed_work work;
	struct alarm alarm;
	bool use_autostop;
	struct mutex lock;	/* everything below and the operating mode */
	bool shutdown;
	bool otg;
	bool torch;
	bool flash;
	bool buck_off;
	int behaviour;
	int default_input_ma;
	int default_charge_ma;
	int user_input_ma;	/* 0: not set */
	int user_charge_ma;	/* 0: not set */
	int float_mv;
	bool vbus;
	int zone;
	bool zone_init;
	bool zone_valid;
	bool chg_hot;
	bool chg_limit;
	bool mix_limit;
	bool hot_buck_off;
	int vbat_low_runs;
	bool hold;
	bool full;
	bool charging;
	bool timer_expired;
	s64 timer_budget;	/* mA * ms */
	ktime_t timer_last;
	int idle_runs;
	ktime_t idle_last;
	int batt_temp;
	int chg_temp;
	bool chg_temp_valid;
	int usb_type;
	int health;
	int status;
	int fake_batt_temp;
	int fake_chg_temp;
	struct led_classdev_flash fled;
	struct delayed_work flash_work;
};

/* What the power source allows, from the supplier power supply */
struct sm5714_source {
	bool known;
	int input_ma;
	int charge_ma;
	int mv;
	int usb_type;
};

static enum power_supply_property sm5714_charger_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
};

static int chg_set_input_current_limit(struct sm5714_charger *charger, int mA)
{
	u8 offset;

	if (mA < 100)
		offset = 0x00;
	else
		offset = ((mA - 100) / 25) & 0x7F;

	return regmap_update_bits(charger->regmap, SM5714_CHG_REG_VBUSCNTL,
				  0x7F, offset);
}

static int chg_get_input_current_limit(struct sm5714_charger *charger, int *mA)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(charger->regmap, SM5714_CHG_REG_VBUSCNTL, &reg);
	if (ret)
		return ret;

	*mA = (reg & 0x7F) * 25 + 100;
	return 0;
}

static int chg_set_charging_current(struct sm5714_charger *charger, int mA)
{
	u8 offset;
	int uA;

	uA = mA * 1000;

	if (uA < 109375)            /* 109.375 mA */
		offset = 0x07;
	else if (uA > 3500000)      /* 3500.000 mA */
		offset = 0xE0;
	else
		offset = (7 + ((uA - 109375) / 15625)) & 0xFF;

	return regmap_update_bits(charger->regmap, SM5714_CHG_REG_CHGCNTL2,
				  0xFF, offset);
}

static int chg_get_charging_current(struct sm5714_charger *charger, int *uA)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(charger->regmap, SM5714_CHG_REG_CHGCNTL2, &reg);
	if (ret)
		return ret;

	*uA = 109375 + (clamp(reg, 0x07, 0xE0) - 7) * 15625;
	return 0;
}

static int chg_set_topoff_current(struct sm5714_charger *charger, int mA)
{
	u8 offset;

	if (mA < 100)
		offset = 0x0;               /* Topoff = 100mA */
	else if (mA < 800)
		offset = (mA - 100) / 25;   /* Topoff = 125mA ~ 775mA in 25mA steps */
	else
		offset = 0x1C;              /* Topoff = 800mA */

	return regmap_update_bits(charger->regmap, SM5714_CHG_REG_CHGCNTL5,
				  0x1F, offset);
}

static int chg_set_float_voltage(struct sm5714_charger *charger, int mV)
{
	u8 offset;

	if (mV <= 3700)
		offset = 0x0;
	else if (mV < 3900)
		offset = (mV - 3700) / 50;        /* 3.70 ~ 3.85 V in 50 mV steps */
	else if (mV < 4050)
		offset = (mV - 3900) / 100 + 4;   /* 3.90, 4.00 V */
	else
		offset = min((mV - 4050) / 10 + 6, 0x3F); /* 4.05 ~ 4.62 V in 10 mV steps */

	return regmap_update_bits(charger->regmap, SM5714_CHG_REG_CHGCNTL4,
				  SM5714_CHG_CHGCNTL4_BATREG, offset);
}

static int chg_get_float_voltage(struct sm5714_charger *charger, int *mV)
{
	unsigned int reg;
	int ret;

	ret = regmap_read(charger->regmap, SM5714_CHG_REG_CHGCNTL4, &reg);
	if (ret)
		return ret;

	reg &= SM5714_CHG_CHGCNTL4_BATREG;
	if (reg <= 0x3)
		*mV = 3700 + reg * 50;
	else if (reg <= 0x5)
		*mV = 3900 + (reg - 4) * 100;
	else
		*mV = 4050 + (reg - 6) * 10;
	return 0;
}

/*
 * The boost converter is shared by USB OTG and the flash LED; one operating
 * mode covers both (vendor op-mode table, reduced to the states used here).
 * OTG wins over everything, then the flash and the torch, then a suspended
 * buck.
 */
static int sm5714_update_op_mode(struct sm5714_charger *drv)
{
	unsigned int st1, old, mode, bst = SM5714_BSTOUT_5100MV, cur = SM5714_OTG_CURRENT_900MA;
	int ret;

	ret = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &st1);
	if (ret)
		return ret;

	/*
	 * OTG first: while we source VBUS, STATUS1 reports it valid.
	 * Without OTG, a valid VBUS powers the torch directly unless the
	 * buck is suspended, in which case the battery has to.
	 */
	if (drv->otg) {
		mode = SM5714_OP_MODE_USB_OTG;
	} else if (drv->flash ||
		   (drv->torch && (drv->buck_off || !(st1 & SM5714_CHG_STATUS1_VBUSOK)))) {
		mode = SM5714_OP_MODE_FLASH_BOOST;
		/* vendor op-mode table: 500 mA for the flash alone */
		if (drv->flash && !drv->torch)
			cur = SM5714_OTG_CURRENT_500MA;
	} else if (drv->buck_off) {
		mode = SM5714_OP_MODE_SUSPEND;
	} else {
		mode = SM5714_OP_MODE_CHG_ON_VBUS;
		bst = SM5714_BSTOUT_4500MV;
		cur = SM5714_OTG_CURRENT_500MA;
	}

	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_BSTCNTL1,
				 0xCF, (cur << 6) | bst);
	if (ret)
		return ret;

	ret = regmap_read(drv->regmap, SM5714_CHG_REG_CNTL2, &old);
	if (ret)
		return ret;

	/*
	 * Without VBUS the vendor driver starts the boost in OTG mode for 2 ms
	 * before it enters the flash boost mode.
	 */
	if (mode == SM5714_OP_MODE_FLASH_BOOST && !(st1 & SM5714_CHG_STATUS1_VBUSOK) &&
	    (old & 0xF) != SM5714_OP_MODE_FLASH_BOOST) {
		ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL2, 0xF,
					 SM5714_OP_MODE_USB_OTG);
		if (ret)
			return ret;
		usleep_range(2000, 2500);
	}

	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL2, 0xF, mode);
	if (ret)
		return ret;

	/* buck start-up time when leaving suspend (vendor driver) */
	if ((old & 0xF) == SM5714_OP_MODE_SUSPEND && mode != SM5714_OP_MODE_SUSPEND)
		usleep_range(10000, 11000);

	return 0;
}

static int sm5714_otg_set(struct regulator_dev *rdev, bool on)
{
	struct sm5714_charger *drv = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&drv->lock);
	if (drv->shutdown) {
		ret = 0;
	} else {
		drv->otg = on;
		ret = sm5714_update_op_mode(drv);
	}
	mutex_unlock(&drv->lock);

	return ret;
}

static int sm5714_otg_enable(struct regulator_dev *rdev)
{
	return sm5714_otg_set(rdev, true);
}

static int sm5714_otg_disable(struct regulator_dev *rdev)
{
	return sm5714_otg_set(rdev, false);
}

static int sm5714_otg_is_enabled(struct regulator_dev *rdev)
{
	struct sm5714_charger *drv = rdev_get_drvdata(rdev);

	return drv->otg;
}

static const struct regulator_ops sm5714_otg_ops = {
	.enable = sm5714_otg_enable,
	.disable = sm5714_otg_disable,
	.is_enabled = sm5714_otg_is_enabled,
};

static const struct regulator_desc sm5714_otg_desc = {
	.name = "usb-otg-vbus",
	.of_match = "usb-otg-vbus",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &sm5714_otg_ops,
	.fixed_uV = 5100000,
	.n_voltages = 1,
};

static void sm5714_source_limits(struct power_supply *psy, struct sm5714_source *src);

static struct sm5714_charger *fled_to_sm5714(struct led_classdev_flash *fled)
{
	return container_of(fled, struct sm5714_charger, fled);
}

/* LED mode for the current state; a running flash strobe wins over the torch */
static unsigned int sm5714_fled_mode(struct sm5714_charger *drv)
{
	if (drv->flash)
		return SM5714_FLED_MODE_FLASH;
	return drv->torch ? SM5714_FLED_MODE_TORCH : SM5714_FLED_MODE_OFF;
}

static int sm5714_torch_set(struct led_classdev *led, enum led_brightness b)
{
	struct sm5714_charger *drv = fled_to_sm5714(lcdev_to_flcdev(led));
	int ret;

	mutex_lock(&drv->lock);
	ret = 0;
	if (drv->shutdown)
		goto out;
	if (b) {
		ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL2,
					 SM5714_FLEDCNTL2_TORCH_CUR,
					 FIELD_PREP(SM5714_FLEDCNTL2_TORCH_CUR, b - 1));
		if (ret)
			goto out;
	}
	drv->torch = b;
	ret = sm5714_update_op_mode(drv);
	if (ret)
		goto out;
	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL1, 0x3,
				 sm5714_fled_mode(drv));
out:
	mutex_unlock(&drv->lock);
	return ret;
}

static u32 sm5714_flash_current_code(u32 brightness)
{
	if (brightness < 700000)
		return 0;
	if (brightness < 800000)
		return 1;
	if (brightness < 900000)
		return 2;
	return 3 + (brightness - 900000) / SM5714_FLASH_STEP_UA;
}

/* Called with the lock held */
static int sm5714_flash_on(struct sm5714_charger *drv)
{
	u32 code = sm5714_flash_current_code(drv->fled.brightness.val);
	int ret;

	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL2,
				 SM5714_FLEDCNTL2_FLASH_CUR,
				 FIELD_PREP(SM5714_FLEDCNTL2_FLASH_CUR, code));
	if (ret)
		return ret;
	drv->flash = true;
	ret = sm5714_update_op_mode(drv);
	if (ret)
		return ret;
	/* the vendor driver waits 2 ms after the boost mode change */
	usleep_range(2000, 2500);
	return regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL1, 0x3,
				  SM5714_FLED_MODE_FLASH);
}

/*
 * Called with the lock held; the LED goes off before the boost does. The
 * flash counts as on until the LED write succeeded, so a failure is retried.
 */
static int sm5714_flash_off(struct sm5714_charger *drv)
{
	int ret;

	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL1, 0x3,
				 drv->torch ? SM5714_FLED_MODE_TORCH : SM5714_FLED_MODE_OFF);
	if (ret)
		return ret;
	drv->flash = false;
	return sm5714_update_op_mode(drv);
}

static void sm5714_flash_timeout_work(struct work_struct *work)
{
	struct sm5714_charger *drv = container_of(to_delayed_work(work),
						  struct sm5714_charger, flash_work);

	mutex_lock(&drv->lock);
	if (drv->flash && !drv->shutdown && sm5714_flash_off(drv)) {
		dev_err(drv->dev, "failed to end the flash strobe, retrying\n");
		if (drv->flash)
			mod_delayed_work(system_highpri_wq, &drv->flash_work,
					 msecs_to_jiffies(10));
	}
	mutex_unlock(&drv->lock);
}

static int sm5714_flash_brightness_set(struct led_classdev_flash *fled, u32 brightness)
{
	/* the LED core keeps the value in fled->brightness; it is applied on strobe */
	return 0;
}

static int sm5714_flash_strobe_set(struct led_classdev_flash *fled, bool state)
{
	struct sm5714_charger *drv = fled_to_sm5714(fled);
	struct sm5714_source src;
	int ret = 0;

	/*
	 * The vendor driver lowers a high-voltage VBUS to 5 V before it lights
	 * the flash; this driver cannot, so it refuses.
	 */
	if (state) {
		sm5714_source_limits(drv->psy, &src);
		if (src.mv > SM5714_HV_MV)
			return -EBUSY;
	}

	/*
	 * The LED core serializes strobe calls; with no timeout work left, the
	 * one armed below can only end this strobe. ponytail: jiffy resolution,
	 * an hrtimer if the strobe length has to be exact.
	 */
	cancel_delayed_work_sync(&drv->flash_work);

	mutex_lock(&drv->lock);
	if (drv->shutdown) {
		ret = state ? -ENODEV : 0;
	} else if (state) {
		ret = sm5714_flash_on(drv);
		if (ret)
			sm5714_flash_off(drv);
		/* a failed off is retried by the work at once */
		if (drv->flash)
			mod_delayed_work(system_highpri_wq, &drv->flash_work,
					 ret ? 0 : usecs_to_jiffies(fled->timeout.val));
	} else {
		ret = sm5714_flash_off(drv);
		if (ret && drv->flash)
			mod_delayed_work(system_highpri_wq, &drv->flash_work, 0);
	}
	mutex_unlock(&drv->lock);

	return ret;
}

static int sm5714_flash_strobe_get(struct led_classdev_flash *fled, bool *state)
{
	struct sm5714_charger *drv = fled_to_sm5714(fled);

	mutex_lock(&drv->lock);
	*state = drv->flash;
	mutex_unlock(&drv->lock);

	return 0;
}

static int sm5714_flash_timeout_set(struct led_classdev_flash *fled, u32 timeout)
{
	/* the LED core keeps the value in fled->timeout; it is applied on strobe */
	return 0;
}

static const struct led_flash_ops sm5714_flash_ops = {
	.flash_brightness_set = sm5714_flash_brightness_set,
	.strobe_set = sm5714_flash_strobe_set,
	.strobe_get = sm5714_flash_strobe_get,
	.timeout_set = sm5714_flash_timeout_set,
};

/*
 * After the LED is gone, and before suspend (the timeout work does not run
 * while suspended): stop a running strobe before the boost is left on.
 */
static void sm5714_flash_release(void *data)
{
	struct sm5714_charger *drv = data;

	cancel_delayed_work_sync(&drv->flash_work);
	mutex_lock(&drv->lock);
	if (drv->flash && !drv->shutdown)
		sm5714_flash_off(drv);
	mutex_unlock(&drv->lock);
}

static int sm5714_read_temp(struct iio_channel *chan, int fake, int *temp)
{
	int ret, val;

	if (fake != SM5714_TEMP_NONE) {
		*temp = fake;
		return 0;
	}

	ret = iio_read_channel_processed(chan, &val);
	if (ret < 0)
		return ret;

	/* milli-degrees to tenths of a degree Celsius */
	*temp = val / 100;
	return 0;
}

static int sm5714_zone(int temp, int cur)
{
	int i, zone = SM5714_ZONE_COLD;

	for (i = 0; i < ARRAY_SIZE(sm5714_zone_bound); i++) {
		int bound = sm5714_zone_bound[i];

		if (i < SM5714_ZONE_NORMAL) {
			if (cur <= i)
				bound += SM5714_ZONE_HYST;
			if (temp > bound)
				zone = i + 1;
		} else {
			if (cur > i)
				bound -= SM5714_ZONE_HYST;
			if (temp >= bound)
				zone = i + 1;
		}
	}

	return zone;
}

/*
 * Input and charge current the power source allows, from the supplier
 * power supply (the Type-C port). src->known is false when it reports
 * nothing.
 */
static bool sm5714_usb_type_is_pd(int type)
{
	return type == POWER_SUPPLY_USB_TYPE_PD || type == POWER_SUPPLY_USB_TYPE_PD_PPS ||
	       type == POWER_SUPPLY_USB_TYPE_PD_SPR_AVS ||
	       type == POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS;
}

static void sm5714_source_limits(struct power_supply *psy, struct sm5714_source *src)
{
	union power_supply_propval val;
	int ma, mw;

	src->known = true;
	src->usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	if (!power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_USB_TYPE, &val))
		src->usb_type = val.intval;

	src->mv = 5000;
	if (!power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW,
						     &val) && val.intval > 0)
		src->mv = val.intval / 1000;

	/*
	 * With PPS or AVS, CURRENT_MAX is the APDO maximum and CURRENT_NOW
	 * the requested current; for a fixed PDO both are the contract.
	 */
	if (!power_supply_get_property_from_supplier(psy,
						     sm5714_usb_type_is_pd(src->usb_type) ?
						     POWER_SUPPLY_PROP_CURRENT_NOW :
						     POWER_SUPPLY_PROP_CURRENT_MAX,
						     &val) && val.intval > 0) {
		ma = val.intval / 1000;
		if (src->mv > SM5714_HV_MV || sm5714_usb_type_is_pd(src->usb_type)) {
			/* 15 W at most, charge current from the power (vendor PD rule) */
			mw = min(15000, src->mv * ma / 1000);
			src->input_ma = min(ma, mw * 1000 / src->mv);
			src->charge_ma = mw * 1000 / 4380;
		} else {
			/* Type-C Rp: 3.0 A gives 3000/2800, 1.5 A gives 1500/1500 */
			src->input_ma = ma;
			src->charge_ma = ma >= 3000 ? SM5714_CHARGE_MAX_MA : ma;
		}
		return;
	}

	switch (src->usb_type) {
	case POWER_SUPPLY_USB_TYPE_DCP:
		src->input_ma = 1800;
		src->charge_ma = 2100;
		break;
	case POWER_SUPPLY_USB_TYPE_CDP:
		src->input_ma = 1500;
		src->charge_ma = 1500;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
		src->input_ma = 500;
		src->charge_ma = 500;
		break;
	default:
		src->known = false;
	}
}

/* Battery voltage from the fuel gauge of the same SM5714, 0 if unknown or implausible */
static int sm5714_vbat_mv(void)
{
	union power_supply_propval val;
	struct power_supply *fg;
	int ret;

	fg = power_supply_get_by_name("sm5714-fg");
	if (!fg)
		return 0;
	ret = power_supply_get_property(fg, POWER_SUPPLY_PROP_VOLTAGE_NOW, &val);
	power_supply_put(fg);
	if (ret || val.intval < 2500000 || val.intval > 4700000)
		return 0;

	return val.intval / 1000;
}

static int sm5714_set_charging(struct sm5714_charger *drv, bool enable, int input_ma)
{
	unsigned int cntl1;
	int ret;

	ret = regmap_read(drv->regmap, SM5714_CHG_REG_CNTL1, &cntl1);
	if (ret)
		return ret;

	/* soft start from 500 mA, 1 ms per 250 mA (vendor driver) */
	if (enable && !(cntl1 & SM5714_CHG_CNTL1_ENCHG) && input_ma > SM5714_SAFE_INPUT_MA) {
		int ms = (input_ma - SM5714_SAFE_INPUT_MA) / 250;

		ret = chg_set_input_current_limit(drv, SM5714_SAFE_INPUT_MA);
		if (ret)
			return ret;
		usleep_range(ms * 1000, ms * 1000 + 1000);
		ret = regmap_set_bits(drv->regmap, SM5714_CHG_REG_CNTL1, SM5714_CHG_CNTL1_ENCHG);
		if (ret)
			return ret;
	} else {
		ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL1, SM5714_CHG_CNTL1_ENCHG,
					 enable ? SM5714_CHG_CNTL1_ENCHG : 0);
		if (ret)
			return ret;
	}

	return chg_set_input_current_limit(drv, input_ma);
}

static int sm5714_set_wdt(struct sm5714_charger *drv, bool enable, unsigned int st2)
{
	int ret;

	if (!enable)
		return regmap_clear_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL,
					 SM5714_CHG_WDTCNTL_EN);

	if (st2 & SM5714_CHG_STATUS2_WDT_EXPIRED) {
		dev_warn(drv->dev, "charger watchdog expired, re-arming\n");
		ret = regmap_write_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL,
					SM5714_CHG_WDTCNTL_CLEAR, SM5714_CHG_WDTCNTL_CLEAR);
		if (ret)
			return ret;
		ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL,
					 SM5714_CHG_WDTCNTL_TIMER,
					 FIELD_PREP(SM5714_CHG_WDTCNTL_TIMER,
						    SM5714_WDT_TIMER_90S));
		if (ret)
			return ret;
	}

	ret = regmap_set_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL, SM5714_CHG_WDTCNTL_EN);
	if (ret)
		return ret;

	/* the kick bit is write-one: always write it */
	return regmap_write_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL,
				 SM5714_CHG_WDTCNTL_KICK, SM5714_CHG_WDTCNTL_KICK);
}

static void sm5714_enter_zone(struct sm5714_charger *drv, int zone, int vbat)
{
	if (drv->batt_therm)
		dev_info(drv->dev, "battery %s%d.%d C: zone %d -> %d, vbat %d mV\n",
			 drv->batt_temp < 0 ? "-" : "", abs(drv->batt_temp) / 10,
			 abs(drv->batt_temp) % 10, drv->zone, zone, vbat);

	drv->timer_budget = SM5714_TIMER_BUDGET;
	drv->hold = false;
	drv->hot_buck_off = false;

	/* swelling rules: keep high voltages out of a warm battery */
	if (zone == SM5714_ZONE_WARM || zone == SM5714_ZONE_OVERHEAT) {
		if (!vbat || vbat > SM5714_WARM_FLOAT_MV)
			drv->hot_buck_off = true;
		else if (zone == SM5714_ZONE_WARM && vbat > SM5714_WARM_RECHARGE_MV)
			drv->hold = true;
	}

	drv->zone = zone;
}

/*
 * Apply the charging policy; called with the lock held. The source limits
 * and the battery voltage are read before taking it.
 */
static bool sm5714_policy(struct sm5714_charger *drv, const struct sm5714_source *src,
			  int vbat, bool periodic)
{
	int input_ma, charge_ma, float_mv;
	int zone, recharge_mv, ret, health;
	unsigned int st1, st2;
	bool vbus, charging, buck_off, fault = false;
	int old_status = drv->status, old_health = drv->health;
	bool old_vbus = drv->vbus;
	ktime_t now = ktime_get_boottime();

	ret = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &st1);
	if (!ret)
		ret = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS2, &st2);
	if (ret) {
		dev_err(drv->dev, "failed to read status: %d\n", ret);
		return false;
	}

	vbus = (st1 & SM5714_CHG_STATUS1_VBUSOK) && !drv->otg;
	drv->usb_type = src->usb_type;

	/* a new source starts from the defaults; our own OTG output is no unplug */
	if (!drv->otg) {
		if (!vbus && drv->vbus) {
			drv->user_input_ma = 0;
			drv->user_charge_ma = 0;
			drv->full = false;
			drv->timer_expired = false;
		}
		drv->vbus = vbus;
	}

	/* battery thermistor: zones with hysteresis */
	zone = SM5714_ZONE_NORMAL;
	if (drv->batt_therm) {
		ret = sm5714_read_temp(drv->batt_therm, drv->fake_batt_temp, &drv->batt_temp);
		if (ret) {
			dev_err_ratelimited(drv->dev, "battery temperature: %d\n", ret);
			fault = true;
		} else {
			zone = sm5714_zone(drv->batt_temp, drv->zone_init ? drv->zone :
					   SM5714_ZONE_NORMAL);
		}
	}
	/* a read error is no zone change: keep the timer and the swelling state */
	if (!fault && (!drv->zone_init || zone != drv->zone)) {
		sm5714_enter_zone(drv, zone, vbat);
		drv->zone_init = true;
	}
	drv->zone_valid = !fault;

	/* below 4100 mV, twice in a row, the buck comes back, still without charging */
	if (drv->hot_buck_off && vbat && vbat < SM5714_WARM_BUCK_ON_MV) {
		if (++drv->vbat_low_runs >= 2) {
			drv->hot_buck_off = false;
			drv->hold = true;
		}
	} else {
		drv->vbat_low_runs = 0;
	}
	if (drv->hold && vbat && vbat <= SM5714_WARM_RECHARGE_MV)
		drv->hold = false;

	/* charger thermistor */
	if (drv->chg_therm) {
		ret = sm5714_read_temp(drv->chg_therm, drv->fake_chg_temp, &drv->chg_temp);
		drv->chg_temp_valid = !ret;
		if (ret) {
			dev_err_ratelimited(drv->dev, "charger temperature: %d\n", ret);
			fault = true;
		} else {
			if (drv->chg_temp >= SM5714_CHG_BUCK_OFF)
				drv->chg_hot = true;
			else if (drv->chg_temp < SM5714_CHG_BUCK_OFF - SM5714_ZONE_HYST)
				drv->chg_hot = false;
			if (drv->chg_temp >= SM5714_CHG_HOT_LIMIT)
				drv->chg_limit = true;
			else if (drv->chg_temp <= SM5714_CHG_HOT_RELEASE)
				drv->chg_limit = false;
		}
	}

	if (drv->batt_therm && drv->chg_therm && !fault) {
		if (drv->batt_temp >= SM5714_MIX_BATT_HOT && drv->chg_temp >= SM5714_MIX_CHG_HOT)
			drv->mix_limit = true;
		else if (drv->batt_temp <= SM5714_MIX_BATT_RELEASE)
			drv->mix_limit = false;
	}

	/* currents: source, user, vendor maximum, zone, charger temperature */
	input_ma = src->known ? src->input_ma :
		   drv->user_input_ma ? SM5714_INPUT_MAX_MA : drv->default_input_ma;
	charge_ma = src->known ? src->charge_ma :
		    drv->user_charge_ma ? SM5714_CHARGE_MAX_MA : drv->default_charge_ma;
	if (drv->user_input_ma)
		input_ma = min(input_ma, drv->user_input_ma);
	if (drv->user_charge_ma)
		charge_ma = min(charge_ma, drv->user_charge_ma);
	if (!drv->batt_therm) {
		/* no temperature policy: stay at the board defaults */
		input_ma = min(input_ma, drv->default_input_ma);
		charge_ma = min(charge_ma, drv->default_charge_ma);
	}
	input_ma = min(input_ma, SM5714_INPUT_MAX_MA);
	charge_ma = min3(charge_ma, SM5714_CHARGE_MAX_MA, sm5714_zone_ichg[drv->zone]);
	if (drv->mix_limit)
		input_ma = min3(input_ma, SM5714_MIX_INPUT_MA,
				drv->float_mv * SM5714_MIX_INPUT_MA * 10 / (src->mv * 9));
	if (drv->chg_limit) {
		if (src->mv > SM5714_HV_MV) {
			input_ma = min(input_ma, 1000);
			charge_ma = min(charge_ma, 1400);
		} else if (src->mv * input_ma >= 14500 * 1000) {
			input_ma = min(input_ma, 1800);
			charge_ma = min(charge_ma, 2100);
		}
	}

	float_mv = drv->float_mv;
	recharge_mv = SM5714_RECHARGE_MV;
	if (drv->zone == SM5714_ZONE_WARM) {
		float_mv = min(float_mv, SM5714_WARM_FLOAT_MV);
		recharge_mv = SM5714_WARM_RECHARGE_MV;
	} else if (drv->zone < SM5714_ZONE_NORMAL) {
		recharge_mv = SM5714_COOL_RECHARGE_MV;
	}

	/*
	 * Full: top-off while charging, and outside the warm zone (float 4150 mV)
	 * a battery at the vendor full voltage. Charging then stays off until
	 * the battery drops to the recharge level.
	 */
	if (vbus && drv->charging && !drv->full && (st2 & SM5714_CHG_STATUS2_TOPOFF) &&
	    (drv->zone == SM5714_ZONE_WARM || vbat >= SM5714_FULL_MV)) {
		dev_info(drv->dev, "charge done, vbat %d mV\n", vbat);
		drv->full = true;
	} else if (drv->full && vbat && vbat <= recharge_mv) {
		dev_info(drv->dev, "recharging, vbat %d mV\n", vbat);
		drv->full = false;
		drv->timer_budget = min(drv->timer_budget, SM5714_TIMER_RECHARGE_BUDGET);
	}

	buck_off = drv->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE ||
		   drv->zone == SM5714_ZONE_OVERHEATLIMIT || drv->chg_hot || drv->hot_buck_off;
	charging = vbus && !fault && !buck_off && charge_ma &&
		   drv->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
		   !drv->hold && !drv->full && !drv->timer_expired;

	/*
	 * Safety timer, counted in charge (mA * ms) like the vendor driver:
	 * the charge current, or what 90 % of the input power gives. Only the
	 * time since a run that left charging on counts, and at most two wake
	 * intervals of it, so a suspend without charging never does.
	 */
	if (drv->charging && drv->timer_last)
		drv->timer_budget -= (s64)min3(charge_ma, SM5714_TIMER_CURRENT_MA,
					       src->mv * input_ma / float_mv * 9 / 10) *
				     min(ktime_ms_delta(now, drv->timer_last),
					 2 * ktime_to_ms(SM5714_WAKE_INTERVAL));
	drv->timer_last = now;
	if (charging && drv->timer_budget <= 0) {
		dev_warn(drv->dev, "safety timer expired\n");
		drv->timer_expired = true;
		charging = false;
	}
	/* a full budget again after five unplugged samples (vendor driver) */
	if (vbus) {
		drv->idle_runs = 0;
	} else if (periodic && !drv->otg &&
		   ktime_ms_delta(now, drv->idle_last) >=
		   jiffies_to_msecs(SM5714_POLL_INTERVAL) * 4 / 5) {
		/* one sample per poll interval, also when supplier events run the work */
		drv->idle_last = now;
		if (++drv->idle_runs >= SM5714_TIMER_IDLE_RUNS)
			drv->timer_budget = SM5714_TIMER_BUDGET;
	}
	drv->charging = charging;

	/* without a source: charging off and a safe input limit (vendor driver) */
	if (!vbus)
		input_ma = SM5714_SAFE_INPUT_MA;

	/*
	 * Resume the buck before charging and stop charging before suspending
	 * it. Arm the watchdog before charging starts and disarm it only once
	 * charging is off, so a failed write never leaves charging unwatched.
	 */
	drv->buck_off = buck_off;
	ret = chg_set_charging_current(drv, charge_ma);
	if (!ret)
		ret = chg_set_float_voltage(drv, float_mv);
	if (!ret && !buck_off)
		ret = sm5714_update_op_mode(drv);
	if (!ret && drv->charging)
		ret = sm5714_set_wdt(drv, true, st2);
	if (!ret)
		ret = sm5714_set_charging(drv, charging, input_ma);
	if (!ret && !drv->charging)
		ret = sm5714_set_wdt(drv, false, st2);
	if (!ret && buck_off)
		ret = sm5714_update_op_mode(drv);
	if (ret)
		dev_err(drv->dev, "failed to apply charging policy: %d\n", ret);

	if (fault)
		health = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	else if (!vbus && (st1 & SM5714_CHG_STATUS1_VBUSOVP))
		health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (drv->timer_expired)
		health = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	else if (drv->zone == SM5714_ZONE_OVERHEATLIMIT || drv->chg_hot)
		health = POWER_SUPPLY_HEALTH_HOT;
	else if (drv->zone == SM5714_ZONE_OVERHEAT)
		health = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (drv->zone == SM5714_ZONE_WARM)
		health = POWER_SUPPLY_HEALTH_WARM;
	else if (drv->zone == SM5714_ZONE_COLD)
		health = POWER_SUPPLY_HEALTH_COLD;
	else if (drv->zone < SM5714_ZONE_NORMAL)
		health = POWER_SUPPLY_HEALTH_COOL;
	else
		health = POWER_SUPPLY_HEALTH_GOOD;
	drv->health = health;

	if (!vbus || drv->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE)
		drv->status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (drv->full)
		drv->status = POWER_SUPPLY_STATUS_FULL;
	else if (charging)
		drv->status = POWER_SUPPLY_STATUS_CHARGING;
	else
		drv->status = POWER_SUPPLY_STATUS_NOT_CHARGING;

	dev_dbg(drv->dev, "vbus %d zone %d temp %d/%d vbat %d in %d chg %d fv %d on %d off %d timer %lld s idle %d\n",
		vbus, drv->zone, drv->batt_temp, drv->chg_temp, vbat, input_ma, charge_ma,
		float_mv, charging, buck_off,
		div_s64(drv->timer_budget, 1000 * SM5714_TIMER_CURRENT_MA), drv->idle_runs);

	return drv->status != old_status || drv->health != old_health || vbus != old_vbus;
}

static void sm5714_charger_update(struct sm5714_charger *drv, bool periodic)
{
	struct sm5714_source src;
	bool changed;
	int vbat;

	/*
	 * Other power supplies take their own locks, and the Type-C port
	 * calls into the OTG regulator, which takes ours, with its lock
	 * held: never call them with drv->lock held.
	 */
	sm5714_source_limits(drv->psy, &src);
	vbat = sm5714_vbat_mv();

	mutex_lock(&drv->lock);
	changed = !drv->shutdown && sm5714_policy(drv, &src, vbat, periodic);
	mutex_unlock(&drv->lock);

	if (changed)
		power_supply_changed(drv->psy);
}

static void sm5714_charger_work(struct work_struct *work)
{
	struct sm5714_charger *drv = container_of(work, struct sm5714_charger, work.work);

	sm5714_charger_update(drv, true);

	/*
	 * With a source attached, wake up from suspend for the next run, so
	 * the watchdog keeps being kicked and the temperature watched. While
	 * the system is up the work below runs first and pushes this out.
	 * Forced discharge needs neither: nothing charges and only user space
	 * ends it.
	 */
	if (drv->vbus && drv->behaviour != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE)
		alarm_start_timer(&drv->alarm, SM5714_WAKE_INTERVAL, true);
	else
		alarm_try_to_cancel(&drv->alarm);

	queue_delayed_work(system_freezable_wq, &drv->work, SM5714_POLL_INTERVAL);
	pm_relax(&drv->psy->dev);
}

/* Stay awake until the work has run; called from the alarm and supplier events */
static void sm5714_charger_kick(struct sm5714_charger *drv, struct power_supply *psy)
{
	pm_stay_awake(&psy->dev);
	mod_delayed_work(system_freezable_wq, &drv->work, 0);
}

static void sm5714_charger_alarm(struct alarm *alarm, ktime_t now)
{
	struct sm5714_charger *drv = container_of(alarm, struct sm5714_charger, alarm);

	sm5714_charger_kick(drv, drv->psy);
}

static void sm5714_charger_external_power_changed(struct power_supply *psy)
{
	sm5714_charger_kick(power_supply_get_drvdata(psy), psy);
}

static int sm5714_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	int error;
	unsigned int value;
	struct sm5714_charger *drv;

	drv = power_supply_get_drvdata(psy);
	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS2, &value);
		if (error)
			return error;
		val->intval = (value & SM5714_CHG_STATUS2_NOBAT) ? 0 : 1;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &value);
		if (error)
			return error;
		val->intval = value & SM5714_CHG_STATUS1_VBUSOK ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		/*
		 * The charger block only sees whether VBUS is present; the
		 * port type comes from the supplier (Type-C port). Without
		 * one, report a generic SDP port while powered.
		 */
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &value);
		if (error)
			return error;
		if (!(value & SM5714_CHG_STATUS1_VBUSOK))
			val->intval = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		else if (drv->usb_type != POWER_SUPPLY_USB_TYPE_UNKNOWN)
			val->intval = drv->usb_type;
		else
			val->intval = POWER_SUPPLY_USB_TYPE_SDP;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = drv->status;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS2, &value);
		if (error)
			return error;
		val->intval = value & SM5714_CHG_STATUS2_CHGON ?
			POWER_SUPPLY_CHARGE_TYPE_FAST : POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = drv->health;
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		error = chg_get_input_current_limit(drv, &val->intval);
		if (error)
			return error;
		val->intval *= 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		return chg_get_charging_current(drv, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = SM5714_CHARGE_MAX_MA * 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		error = chg_get_float_voltage(drv, &val->intval);
		if (error)
			return error;
		val->intval *= 1000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = drv->float_mv * 1000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		if (!drv->chg_temp_valid)
			return -ENODATA;
		val->intval = drv->chg_temp;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = drv->behaviour;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int sm5714_charger_set_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       const union power_supply_propval *val)
{
	struct sm5714_charger *drv = power_supply_get_drvdata(psy);

	if (val->intval < 0)
		return -EINVAL;

	mutex_lock(&drv->lock);
	if (drv->shutdown) {
		mutex_unlock(&drv->lock);
		return -ESHUTDOWN;
	}
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		drv->user_input_ma = clamp(val->intval / 1000, 100, SM5714_INPUT_MAX_MA);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		drv->user_charge_ma = clamp(val->intval / 1000, 100, SM5714_CHARGE_MAX_MA);
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval >= BITS_PER_TYPE(psy->desc->charge_behaviours) ||
		    !(psy->desc->charge_behaviours & BIT(val->intval))) {
			mutex_unlock(&drv->lock);
			return -EINVAL;
		}
		drv->behaviour = val->intval;
		break;
	default:
		mutex_unlock(&drv->lock);
		return -EINVAL;
	}
	mutex_unlock(&drv->lock);

	sm5714_charger_update(drv, false);
	return 0;
}

static int sm5714_charger_property_is_writeable(struct power_supply *psy,
						enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return 1;
	default:
		return 0;
	}
}

static const struct power_supply_desc sm5714_charger_desc = {
	.name			= "sm5714_charger",
	.type			= POWER_SUPPLY_TYPE_USB,
	.usb_types		= BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
				  BIT(POWER_SUPPLY_USB_TYPE_SDP) |
				  BIT(POWER_SUPPLY_USB_TYPE_DCP) |
				  BIT(POWER_SUPPLY_USB_TYPE_CDP) |
				  BIT(POWER_SUPPLY_USB_TYPE_C) |
				  BIT(POWER_SUPPLY_USB_TYPE_PD) |
				  BIT(POWER_SUPPLY_USB_TYPE_PD_PPS) |
				  BIT(POWER_SUPPLY_USB_TYPE_PD_SPR_AVS) |
				  BIT(POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS),
	.charge_behaviours	= BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
				  BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
				  BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
	.properties		= sm5714_charger_props,
	.num_properties		= ARRAY_SIZE(sm5714_charger_props),
	.get_property		= sm5714_charger_get_property,
	.set_property		= sm5714_charger_set_property,
	.property_is_writeable	= sm5714_charger_property_is_writeable,
	.external_power_changed	= sm5714_charger_external_power_changed,
};

static const struct regmap_config sm5714_charger_regmap = {
	.reg_bits	= 8,
	.val_bits	= 8,
};

#ifdef CONFIG_DEBUG_FS
/* Fake temperatures in tenths of a degree; out of -40..100 degrees clears */
static int sm5714_fake_temp_set(struct sm5714_charger *drv, int *fake, u64 val)
{
	int temp = (s64)val;

	mutex_lock(&drv->lock);
	*fake = (temp < -400 || temp > 1000) ? SM5714_TEMP_NONE : temp;
	mutex_unlock(&drv->lock);

	sm5714_charger_update(drv, false);
	return 0;
}

static int sm5714_fake_batt_temp_get(void *data, u64 *val)
{
	*val = (s64)((struct sm5714_charger *)data)->fake_batt_temp;
	return 0;
}

static int sm5714_fake_batt_temp_set(void *data, u64 val)
{
	struct sm5714_charger *drv = data;

	return sm5714_fake_temp_set(drv, &drv->fake_batt_temp, val);
}

static int sm5714_fake_chg_temp_get(void *data, u64 *val)
{
	*val = (s64)((struct sm5714_charger *)data)->fake_chg_temp;
	return 0;
}

static int sm5714_fake_chg_temp_set(void *data, u64 val)
{
	struct sm5714_charger *drv = data;

	return sm5714_fake_temp_set(drv, &drv->fake_chg_temp, val);
}

DEFINE_DEBUGFS_ATTRIBUTE_SIGNED(sm5714_fake_batt_temp_fops, sm5714_fake_batt_temp_get,
				sm5714_fake_batt_temp_set, "%lld\n");
DEFINE_DEBUGFS_ATTRIBUTE_SIGNED(sm5714_fake_chg_temp_fops, sm5714_fake_chg_temp_get,
				sm5714_fake_chg_temp_set, "%lld\n");

static void sm5714_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

static void sm5714_debugfs_init(struct sm5714_charger *drv)
{
	struct dentry *dir = debugfs_create_dir("sm5714-charger", NULL);

	debugfs_create_file_unsafe("fake_batt_temp", 0600, dir, drv,
				   &sm5714_fake_batt_temp_fops);
	debugfs_create_file_unsafe("fake_chg_temp", 0600, dir, drv,
				   &sm5714_fake_chg_temp_fops);
	devm_add_action_or_reset(drv->dev, sm5714_debugfs_remove, dir);
}
#else
static void sm5714_debugfs_init(struct sm5714_charger *drv) { }
#endif

static void sm5714_charger_stop_work(void *data)
{
	struct sm5714_charger *drv = data;

	disable_delayed_work_sync(&drv->work);
	alarm_cancel(&drv->alarm);
	pm_relax(&drv->psy->dev);
}

static struct iio_channel *sm5714_get_iio(struct device *dev, const char *name)
{
	struct iio_channel *chan = devm_iio_channel_get(dev, name);

	if (IS_ERR(chan) && PTR_ERR(chan) == -ENODEV)
		return NULL;
	return chan;
}

static int sm5714_charger_init(struct device *dev, struct sm5714_charger *drv)
{
	static const u8 option_regs[] = { 0xEA, 0xED, 0xE4, 0xCB };
	unsigned int opt[ARRAY_SIZE(option_regs)];
	int i, ret;

	/* hardware AICL at a VBUS of 4.5 V */
	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CHGCNTL11,
				 SM5714_CHG_CHGCNTL11_AICL_TH,
				 FIELD_PREP(SM5714_CHG_CHGCNTL11_AICL_TH, SM5714_AICL_TH_4500MV));
	if (ret)
		return ret;
	ret = regmap_set_bits(drv->regmap, SM5714_CHG_REG_CNTL1, SM5714_CHG_CNTL1_AICLEN);
	if (ret)
		return ret;

	/* 90 s watchdog, disabled here */
	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL,
				 SM5714_CHG_WDTCNTL_TIMER | SM5714_CHG_WDTCNTL_EN,
				 FIELD_PREP(SM5714_CHG_WDTCNTL_TIMER, SM5714_WDT_TIMER_90S));
	if (ret)
		return ret;

	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CHGCNTL7,
				 SM5714_CHG_CHGCNTL7_TOPOFF_TIMER,
				 FIELD_PREP(SM5714_CHG_CHGCNTL7_TOPOFF_TIMER,
					    SM5714_TOPOFF_TIMER_45MIN));
	if (ret)
		return ret;

	/*
	 * The vendor driver rewrites some option bytes unless they hold
	 * 0x93 0x10 0x9e 0x80. Their meaning is unknown; only log them.
	 */
	for (i = 0; i < ARRAY_SIZE(option_regs); i++) {
		ret = regmap_read(drv->regmap, option_regs[i], &opt[i]);
		if (ret)
			return ret;
	}
	dev_info(dev, "option bytes %02x %02x %02x %02x\n", opt[0], opt[1], opt[2], opt[3]);

	return 0;
}

static int sm5714_charger_probe(struct i2c_client *i2c)
{
	int error;
	struct device *dev = &i2c->dev;
	struct power_supply_config charger_cfg = {};
	struct power_supply_battery_info *info;
	struct sm5714_charger *drv;
	struct regulator_config reg_cfg = {};
	struct regulator_dev *rdev;
	struct led_classdev *led;
	int topoff_current = 100;

	drv = devm_kzalloc(&i2c->dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->dev = dev;
	drv->default_input_ma = 500;
	drv->default_charge_ma = 500;
	drv->fake_batt_temp = SM5714_TEMP_NONE;
	drv->fake_chg_temp = SM5714_TEMP_NONE;
	drv->timer_budget = SM5714_TIMER_BUDGET;
	drv->health = POWER_SUPPLY_HEALTH_UNKNOWN;
	drv->status = POWER_SUPPLY_STATUS_UNKNOWN;
	INIT_DELAYED_WORK(&drv->work, sm5714_charger_work);
	/* external_power_changed() may try to queue it during registration */
	disable_delayed_work(&drv->work);
	alarm_init(&drv->alarm, ALARM_BOOTTIME, sm5714_charger_alarm);
	error = devm_mutex_init(dev, &drv->lock);
	if (error)
		return error;

	charger_cfg.drv_data = drv;
	charger_cfg.fwnode = dev_fwnode(dev);

	drv->regmap = devm_regmap_init_i2c(i2c, &sm5714_charger_regmap);
	if (IS_ERR(drv->regmap))
		return PTR_ERR(drv->regmap);

	drv->batt_therm = sm5714_get_iio(dev, "batt-therm");
	if (IS_ERR(drv->batt_therm))
		return dev_err_probe(dev, PTR_ERR(drv->batt_therm),
				     "failed to get battery thermistor\n");
	if (!drv->batt_therm)
		dev_warn(dev, "no battery thermistor, charging at the default currents\n");

	drv->chg_therm = sm5714_get_iio(dev, "chg-therm");
	if (IS_ERR(drv->chg_therm))
		return dev_err_probe(dev, PTR_ERR(drv->chg_therm),
				     "failed to get charger thermistor\n");

	error = sm5714_charger_init(dev, drv);
	if (error)
		return dev_err_probe(dev, error, "Unable to initialize the charger\n");

	drv->use_autostop = device_property_read_bool(dev, "siliconmitus,enable-autostop");

	error = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CHGCNTL4,
				   SM5714_CHG_CHGCNTL4_AUTOSTOP,
				   drv->use_autostop ? SM5714_CHG_CHGCNTL4_AUTOSTOP : 0);
	if (error)
		return dev_err_probe(dev, error, "Unable to set autostop register\n");

	device_property_read_u32(dev, "siliconmitus,input-current-limit", &drv->default_input_ma);
	device_property_read_u32(dev, "siliconmitus,charging-current", &drv->default_charge_ma);
	device_property_read_u32(dev, "siliconmitus,topoff-current", &topoff_current);

	error = chg_set_topoff_current(drv, topoff_current);
	if (error)
		return dev_err_probe(dev, error, "Unable to set topoff current\n");

	error = chg_get_float_voltage(drv, &drv->float_mv);
	if (error)
		return error;

	drv->psy = devm_power_supply_register(dev, &sm5714_charger_desc,
					      &charger_cfg);

	if (IS_ERR(drv->psy))
		return dev_err_probe(dev, PTR_ERR(drv->psy), "failed to register power supply\n");

	/* float voltage from the battery, else keep the hardware value */
	error = power_supply_get_battery_info(drv->psy, &info);
	if (!error) {
		if (info->constant_charge_voltage_max_uv > 0) {
			mutex_lock(&drv->lock);
			drv->float_mv = info->constant_charge_voltage_max_uv / 1000;
			mutex_unlock(&drv->lock);
		}
		power_supply_put_battery_info(drv->psy, info);
	} else if (error != -ENODEV && error != -ENOENT) {
		return dev_err_probe(dev, error, "failed to get battery info\n");
	}

	reg_cfg.dev = dev;
	reg_cfg.driver_data = drv;
	rdev = devm_regulator_register(dev, &sm5714_otg_desc, &reg_cfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev), "failed to register OTG VBUS regulator\n");

	INIT_DELAYED_WORK(&drv->flash_work, sm5714_flash_timeout_work);
	error = devm_add_action_or_reset(dev, sm5714_flash_release, drv);
	if (error)
		return error;

	led = &drv->fled.led_cdev;
	led->name = "white:torch";
	led->max_brightness = SM5714_TORCH_MAX_BRIGHTNESS;
	led->brightness_set_blocking = sm5714_torch_set;
	led->flags |= LED_DEV_CAP_FLASH;
	drv->fled.ops = &sm5714_flash_ops;
	drv->fled.brightness = (struct led_flash_setting) {
		.min = SM5714_FLASH_MIN_UA,
		.max = SM5714_FLASH_MAX_UA,
		.step = SM5714_FLASH_STEP_UA,
		.val = SM5714_FLASH_MAX_UA,
	};
	drv->fled.timeout = (struct led_flash_setting) {
		.min = SM5714_FLASH_TIMEOUT_MIN_US,
		.max = SM5714_FLASH_TIMEOUT_MAX_US,
		.step = SM5714_FLASH_TIMEOUT_STEP_US,
		.val = SM5714_FLASH_TIMEOUT_MAX_US,
	};
	error = devm_led_classdev_flash_register(dev, &drv->fled);
	if (error)
		return dev_err_probe(dev, error, "failed to register flash LED\n");

	error = devm_add_action_or_reset(dev, sm5714_charger_stop_work, drv);
	if (error)
		return error;

	sm5714_debugfs_init(drv);
	i2c_set_clientdata(i2c, drv);
	enable_delayed_work(&drv->work);
	queue_delayed_work(system_freezable_wq, &drv->work, 0);

	return 0;
}

/*
 * Leave the charger to the boot loader with charging on at a safe input
 * limit, unless the temperatures, the safety timer or the user forbid it.
 */
static void sm5714_charger_shutdown(struct i2c_client *i2c)
{
	struct sm5714_charger *drv = i2c_get_clientdata(i2c);
	bool charge;

	if (!drv)
		return;

	disable_delayed_work_sync(&drv->work);
	alarm_cancel(&drv->alarm);

	mutex_lock(&drv->lock);
	/* from here on nothing else touches the registers */
	drv->shutdown = true;
	charge = drv->zone_valid && sm5714_zone_ichg[drv->zone] && !drv->timer_expired &&
		 !drv->chg_hot && !drv->hot_buck_off &&
		 drv->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chg_set_input_current_limit(drv, SM5714_SAFE_INPUT_MA);
	regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL1, 0x3, SM5714_FLED_MODE_OFF);
	regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL2, 0xF, SM5714_OP_MODE_CHG_ON_VBUS);
	regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL1, SM5714_CHG_CNTL1_ENCHG,
			   charge ? SM5714_CHG_CNTL1_ENCHG : 0);
	regmap_clear_bits(drv->regmap, SM5714_CHG_REG_WDTCNTL, SM5714_CHG_WDTCNTL_EN);
	mutex_unlock(&drv->lock);
}

static int sm5714_charger_suspend(struct device *dev)
{
	struct sm5714_charger *drv = dev_get_drvdata(dev);

	if (drv)
		sm5714_flash_release(drv);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5714_charger_pm, sm5714_charger_suspend, NULL);

static const struct i2c_device_id sm5714_i2c_ids[] = {
	{ "sm5714-charger", 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, sm5714_i2c_ids);

static const struct of_device_id sm5714_of_match_table[] = {
	{ .compatible = "siliconmitus,sm5714-charger", },
	{ },
};
MODULE_DEVICE_TABLE(of, sm5714_of_match_table);

static struct i2c_driver sm5714_charger_driver = {
	.driver = {
		.name = "sm5714-charger",
		.of_match_table = sm5714_of_match_table,
		.pm = pm_sleep_ptr(&sm5714_charger_pm),
	},
	.probe	= sm5714_charger_probe,
	.shutdown = sm5714_charger_shutdown,
	.id_table   = sm5714_i2c_ids,
};

module_i2c_driver(sm5714_charger_driver);

MODULE_DESCRIPTION("Samsung SM5714-CHARGER");
MODULE_AUTHOR("map220v <map220v300@gmail.com>");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
