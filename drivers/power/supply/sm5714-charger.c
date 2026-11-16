// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024, map220v <map220v300@gmail.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/mutex.h>
#include <linux/regulator/driver.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define SM5714_CHG_REG_STATUS1            0x0D
#define SM5714_CHG_STATUS1_VBUSOK         BIT(0)
#define SM5714_CHG_STATUS1_VBUSOVP        BIT(2)
#define SM5714_CHG_REG_STATUS2            0x0E
#define SM5714_CHG_STATUS2_NOBAT          BIT(2)
#define SM5714_CHG_STATUS2_CHGON          BIT(3)
#define SM5714_CHG_STATUS2_TOPOFF         BIT(5)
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
#define SM5714_CHG_REG_BSTCNTL1           0x23	/* 3:0 boost voltage, 7:6 OTG current */
#define SM5714_CHG_REG_FLEDCNTL1          0x41	/* 1:0 LED mode */
#define SM5714_CHG_REG_FLEDCNTL2          0x42	/* 6:4 torch current */
#define SM5714_CHG_REG_CHGCNTL11          0x46
#define SM5714_CHG_CHGCNTL11_AICL_TH      GENMASK(7, 6)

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

struct sm5714_charger {
	struct power_supply *psy;
	struct regmap *regmap;
	bool use_autostop;
	struct mutex lock;	/* otg/torch state and the operating mode */
	bool otg;
	bool torch;
	struct led_classdev torch_led;
};

static enum power_supply_property sm5714_charger_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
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

/*
 * The boost converter is shared by USB OTG and the flash LED; one operating
 * mode covers both (vendor op-mode table, reduced to the states used here).
 */
static int sm5714_update_op_mode(struct sm5714_charger *drv)
{
	unsigned int st1, mode, bst = SM5714_BSTOUT_5100MV, cur = SM5714_OTG_CURRENT_900MA;
	int ret;

	ret = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &st1);
	if (ret)
		return ret;

	/*
	 * OTG first: while we source VBUS, STATUS1 reports it valid.
	 * ponytail: re-evaluated only when OTG/torch change, not on VBUS plug events
	 */
	if (drv->otg) {
		mode = SM5714_OP_MODE_USB_OTG;
	} else if ((st1 & 0x1) || !drv->torch) {
		/* a valid VBUS powers the torch directly */
		mode = SM5714_OP_MODE_CHG_ON_VBUS;
		bst = SM5714_BSTOUT_4500MV;
		cur = SM5714_OTG_CURRENT_500MA;
	} else {
		mode = SM5714_OP_MODE_FLASH_BOOST;
	}

	ret = regmap_update_bits(drv->regmap, SM5714_CHG_REG_BSTCNTL1,
				 0xCF, (cur << 6) | bst);
	if (ret)
		return ret;

	return regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL2, 0xF, mode);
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

static int sm5714_charger_get_property(struct power_supply *psy,
				       enum power_supply_property psp,
				       union power_supply_propval *val)
{
	int error;
	unsigned int value;
	struct sm5714_charger *drv;

	int status = POWER_SUPPLY_STATUS_UNKNOWN;
	int health = POWER_SUPPLY_HEALTH_UNKNOWN;
	unsigned int reg_st1, reg_st2;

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
		 * BC1.2/Type-C port subtype is detected by the separate MUIC
		 * block, so report a generic SDP port while powered.
		 */
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &value);
		if (error)
			return error;
		val->intval = value & SM5714_CHG_STATUS1_VBUSOK ?
			POWER_SUPPLY_USB_TYPE_SDP : POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &reg_st1);
		if (error)
			return error;
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS2, &reg_st2);
		if (error)
			return error;

		if (reg_st2 & SM5714_CHG_STATUS2_TOPOFF)
			status = POWER_SUPPLY_STATUS_FULL;
		else if (reg_st2 & SM5714_CHG_STATUS2_CHGON)
			status = POWER_SUPPLY_STATUS_CHARGING;
		else if (reg_st1 & SM5714_CHG_STATUS1_VBUSOK)
			status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			status = POWER_SUPPLY_STATUS_DISCHARGING;
		val->intval = status;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		error = regmap_read(drv->regmap, SM5714_CHG_REG_STATUS1, &value);
		if (error)
			return error;
		if (value & SM5714_CHG_STATUS1_VBUSOK)
			health = POWER_SUPPLY_HEALTH_GOOD;
		else if (value & SM5714_CHG_STATUS1_VBUSOVP)
			health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		/* else: undervoltage is not distinguished, leave as UNKNOWN */
		val->intval = health;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct power_supply_desc sm5714_charger_desc = {
	.name			= "sm5714_charger",
	.type			= POWER_SUPPLY_TYPE_USB,
	.usb_types		= BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN) |
				  BIT(POWER_SUPPLY_USB_TYPE_SDP),
	.properties		= sm5714_charger_props,
	.num_properties		= ARRAY_SIZE(sm5714_charger_props),
	.get_property		= sm5714_charger_get_property,
};

static const struct regmap_config sm5714_charger_regmap = {
	.reg_bits	= 8,
	.val_bits	= 8,
};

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
	int input_current_limit = 500, charging_current = 500, topoff_current = 100;

	drv = devm_kzalloc(&i2c->dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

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

	device_property_read_u32(dev, "siliconmitus,input-current-limit", &input_current_limit);

	error = chg_set_input_current_limit(drv, input_current_limit);
	if (error)
		return dev_err_probe(dev, error, "Unable to set default input current limit\n");

	device_property_read_u32(dev, "siliconmitus,charging-current", &charging_current);

	error = chg_set_charging_current(drv, charging_current);
	if (error)
		return dev_err_probe(dev, error, "Unable to set default charging current\n");

	device_property_read_u32(dev, "siliconmitus,topoff-current", &topoff_current);

	error = chg_set_topoff_current(drv, topoff_current);
	if (error)
		return dev_err_probe(dev, error, "Unable to set topoff current\n");

	error = regmap_update_bits(drv->regmap, SM5714_CHG_REG_CNTL1,
				   SM5714_CHG_CNTL1_ENCHG, SM5714_CHG_CNTL1_ENCHG);
	if (error)
		return dev_err_probe(dev, error, "Unable to enable charging\n");

	drv->psy = devm_power_supply_register(dev, &sm5714_charger_desc,
					      &charger_cfg);

	if (IS_ERR(drv->psy)) {
		dev_err(dev, "failed to register power supply\n");
		return PTR_ERR(drv->psy);
	}

	/* float voltage from the battery, else keep the hardware value */
	error = power_supply_get_battery_info(drv->psy, &info);
	if (!error) {
		if (info->constant_charge_voltage_max_uv > 0)
			error = chg_set_float_voltage(drv,
						      info->constant_charge_voltage_max_uv / 1000);
		power_supply_put_battery_info(drv->psy, info);
		if (error)
			return dev_err_probe(dev, error, "Unable to set the float voltage\n");
	} else if (error != -ENODEV && error != -ENOENT) {
		return dev_err_probe(dev, error, "failed to get battery info\n");
	}

	mutex_init(&drv->lock);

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
