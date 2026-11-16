// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024, map220v <map220v300@gmail.com>
 */

#include <linux/alarmtimer.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/leds.h>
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
#define SM5714_CHG_REG_FLEDCNTL2          0x42	/* 6:4 torch current */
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
#define SM5714_TORCH_MAX_BRIGHTNESS       8	/* 50..225 mA in 25 mA steps */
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

struct sm5714_charger {
	struct device *dev;
	struct power_supply *psy;
	struct regmap *regmap;
	struct delayed_work work;
	struct alarm alarm;
	bool use_autostop;
	struct mutex lock;	/* everything below and the operating mode */
	bool otg;
	bool torch;
	bool buck_off;
	int behaviour;
	int default_input_ma;
	int default_charge_ma;
	int user_input_ma;	/* 0: not set */
	int user_charge_ma;	/* 0: not set */
	int float_mv;
	bool vbus;
	bool charging;
	int usb_type;
	int health;
	int status;
	struct led_classdev torch_led;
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
 * OTG wins over everything, then the torch, then a suspended buck.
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
	} else if (drv->torch && (drv->buck_off || !(st1 & SM5714_CHG_STATUS1_VBUSOK))) {
		mode = SM5714_OP_MODE_FLASH_BOOST;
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
	drv->otg = on;
	ret = sm5714_update_op_mode(drv);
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

static int sm5714_torch_set(struct led_classdev *led, enum led_brightness b)
{
	struct sm5714_charger *drv = container_of(led, struct sm5714_charger, torch_led);
	int ret;

	mutex_lock(&drv->lock);
	if (b) {
		ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL2,
					 0x7 << 4, (b - 1) << 4);
		if (ret)
			goto out;
	}
	drv->torch = b;
	ret = sm5714_update_op_mode(drv);
	if (ret)
		goto out;
	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_FLEDCNTL1, 0x3,
				 b ? SM5714_FLED_MODE_TORCH : SM5714_FLED_MODE_OFF);
out:
	mutex_unlock(&drv->lock);
	return ret;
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

/*
 * Apply the charging policy; called with the lock held. The source limits
 * are read before taking it.
 */
static bool sm5714_policy(struct sm5714_charger *drv, const struct sm5714_source *src)
{
	int input_ma, charge_ma, ret, health;
	unsigned int st1, st2;
	bool vbus, charging, buck_off;
	int old_status = drv->status, old_health = drv->health;
	bool old_vbus = drv->vbus;

	ret = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &st1);
	if (!ret)
		ret = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS2, &st2);
	if (ret) {
		dev_err(drv->dev, "failed to read status: %d\n", ret);
		return false;
	}

	vbus = (st1 & SM5714_CHG_STATUS1_VBUSOK) && !drv->otg;
	drv->usb_type = src->usb_type;

	/* a new source starts from the defaults */
	if (!vbus && drv->vbus) {
		drv->user_input_ma = 0;
		drv->user_charge_ma = 0;
	}
	drv->vbus = vbus;

	/*
	 * Currents: source, user, and the board defaults as an upper bound
	 * as long as nothing watches the battery temperature.
	 */
	input_ma = src->known ? src->input_ma : drv->default_input_ma;
	charge_ma = src->known ? src->charge_ma : drv->default_charge_ma;
	if (drv->user_input_ma)
		input_ma = min(input_ma, drv->user_input_ma);
	if (drv->user_charge_ma)
		charge_ma = min(charge_ma, drv->user_charge_ma);
	input_ma = min3(input_ma, drv->default_input_ma, SM5714_INPUT_MAX_MA);
	charge_ma = min3(charge_ma, drv->default_charge_ma, SM5714_CHARGE_MAX_MA);

	buck_off = drv->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
	charging = vbus && drv->behaviour == POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;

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
		ret = chg_set_float_voltage(drv, drv->float_mv);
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

	if (vbus)
		health = POWER_SUPPLY_HEALTH_GOOD;
	else if (st1 & SM5714_CHG_STATUS1_VBUSOVP)
		health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else
		health = POWER_SUPPLY_HEALTH_UNKNOWN;
	drv->health = health;

	if (!vbus || buck_off)
		drv->status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (charging)
		drv->status = POWER_SUPPLY_STATUS_CHARGING;
	else
		drv->status = POWER_SUPPLY_STATUS_NOT_CHARGING;

	dev_dbg(drv->dev, "vbus %d in %d chg %d on %d buck_off %d\n",
		vbus, input_ma, charge_ma, charging, buck_off);

	return drv->status != old_status || drv->health != old_health || vbus != old_vbus;
}

static void sm5714_charger_update(struct sm5714_charger *drv)
{
	struct sm5714_source src;
	bool changed;

	/*
	 * Other power supplies take their own locks, and the Type-C port
	 * calls into the OTG regulator, which takes ours, with its lock
	 * held: never call them with drv->lock held.
	 */
	sm5714_source_limits(drv->psy, &src);

	mutex_lock(&drv->lock);
	changed = sm5714_policy(drv, &src);
	mutex_unlock(&drv->lock);

	if (changed)
		power_supply_changed(drv->psy);
}

static void sm5714_charger_work(struct work_struct *work)
{
	struct sm5714_charger *drv = container_of(work, struct sm5714_charger, work.work);

	sm5714_charger_update(drv);

	/*
	 * With a source attached, wake up from suspend for the next run, so
	 * the watchdog keeps being kicked and the temperature watched. While
	 * the system is up the work below runs first and pushes this out.
	 */
	if (drv->vbus)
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

	sm5714_charger_update(drv);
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

static void sm5714_charger_stop_work(void *data)
{
	struct sm5714_charger *drv = data;

	disable_delayed_work_sync(&drv->work);
	alarm_cancel(&drv->alarm);
	pm_relax(&drv->psy->dev);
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
	int topoff_current = 100;

	drv = devm_kzalloc(&i2c->dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->dev = dev;
	drv->default_input_ma = 500;
	drv->default_charge_ma = 500;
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

	drv->torch_led.name = "white:torch";
	drv->torch_led.max_brightness = SM5714_TORCH_MAX_BRIGHTNESS;
	drv->torch_led.brightness_set_blocking = sm5714_torch_set;
	error = devm_led_classdev_register(dev, &drv->torch_led);
	if (error)
		return dev_err_probe(dev, error, "failed to register torch LED\n");

	error = devm_add_action_or_reset(dev, sm5714_charger_stop_work, drv);
	if (error)
		return error;

	enable_delayed_work(&drv->work);
	queue_delayed_work(system_freezable_wq, &drv->work, 0);

	return 0;
}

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
	},
	.probe	= sm5714_charger_probe,
	.id_table   = sm5714_i2c_ids,
};

module_i2c_driver(sm5714_charger_driver);

MODULE_DESCRIPTION("Samsung SM5714-CHARGER");
MODULE_AUTHOR("map220v <map220v300@gmail.com>");
MODULE_LICENSE("GPL");
