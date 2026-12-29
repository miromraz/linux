// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019 The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Linaro Ltd.
 * Author: Casey Connolly <casey.connolly@linaro.org>
 *
 * This driver is for the switch-mode battery charger and boost
 * hardware found in pmi8998 and related PMICs.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/iio/adc/qcom-vadc-common.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/types.h>
#include <linux/workqueue.h>

enum smb_generation {
	SMB2,
	SMB5,
};

/*
 * The first cooling state allows 2.5 A of charge current and each further one
 * 500 mA less. The last one, 0 A, also switches the USB input off.
 */
#define SMB_COOLING_MAX_STATE				6
#define SMB_COOLING_STEP_UA				500000

#define SMB_REG_OFFSET(smb) (smb->gen == SMB2 ? 0x600 : 0x100)

/* clang-format off */
#define BATTERY_CHARGER_STATUS_1			0x06
#define BATTERY_CHARGER_STATUS_MASK			GENMASK(2, 0)

#define BATTERY_CHARGER_STATUS_2			0x07
#define SMB2_CHARGER_ERROR_STATUS_BAT_OV_BIT		BIT(5)
#define SMB2_BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT	BIT(3)
#define SMB2_BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT	BIT(2)
#define SMB2_BAT_TEMP_STATUS_TOO_HOT_BIT		BIT(1)
#define SMB5_CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT	BIT(2)
#define SMB5_CHARGER_ERROR_STATUS_BAT_OV_BIT		BIT(1)
#define SMB2_BAT_TEMP_STATUS_TOO_COLD_BIT		BIT(0)

#define BATTERY_CHARGER_STATUS_7			0x0D
#define SMB5_BAT_TEMP_STATUS_HOT_SOFT_BIT		BIT(5)
#define SMB5_BAT_TEMP_STATUS_COLD_SOFT_BIT		BIT(4)
#define SMB5_BAT_TEMP_STATUS_TOO_HOT_BIT		BIT(3)
#define SMB5_BAT_TEMP_STATUS_TOO_COLD_BIT		BIT(2)

#define CHARGING_ENABLE_CMD				0x42
#define CHARGING_ENABLE_CMD_BIT				BIT(0)

#define CHGR_CFG2					0x51
#define CHG_EN_SRC_BIT					BIT(7)
#define CHG_EN_POLARITY_BIT				BIT(6)
#define PRETOFAST_TRANSITION_CFG_BIT			BIT(5)
#define BAT_OV_ECC_BIT					BIT(4)
#define I_TERM_BIT					BIT(3)
#define AUTO_RECHG_BIT					BIT(2)
#define EN_ANALOG_DROP_IN_VBATT_BIT			BIT(1)
#define CHARGER_INHIBIT_BIT				BIT(0)

#define PRE_CHARGE_CURRENT_CFG				0x60
#define PRE_CHARGE_CURRENT_SETTING_MASK			GENMASK(5, 0)

#define FAST_CHARGE_CURRENT_CFG				0x61
#define FAST_CHARGE_CURRENT_SETTING_MASK		GENMASK(7, 0)

#define FLOAT_VOLTAGE_CFG				0x70
#define FLOAT_VOLTAGE_SETTING_MASK			GENMASK(7, 0)

#define SMB2_FG_UPDATE_CFG_2_SEL			0x7D
#define SMB2_SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(2)
#define SMB2_VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(1)

#define SMB5_RECHG_MASK					GENMASK(2, 1)
#define SMB5_VBAT_BASED_RECHG_BIT			BIT(2)

#define SMB5_CHGR_NO_SAMPLE_TERM_RCHG_CFG		0x6B
#define SMB5_NO_OF_SAMPLE_FOR_RCHG			GENMASK(3, 2)

/* Big endian, in units of 194.637 uV */
#define SMB5_CHGR_ADC_RECHARGE_THRESHOLD		0x7E

/* Two big endian ADC codes: stop charging when hotter, stop when colder */
#define SMB5_JEITA_HARD_THRESHOLD			0x98
#define SMB5_ADC_FULL_SCALE_CODE			0x70e4

#define OTG_CFG						0x153
#define OTG_EN_SRC_CFG_BIT				BIT(1)

#define APSD_STATUS					0x307
#define APSD_DTC_STATUS_DONE_BIT			BIT(0)

#define APSD_RESULT_STATUS				0x308
#define APSD_RESULT_STATUS_MASK				GENMASK(6, 0)
#define FLOAT_CHARGER_BIT				BIT(4)
#define DCP_CHARGER_BIT					BIT(3)
#define CDP_CHARGER_BIT					BIT(2)
#define OCP_CHARGER_BIT					BIT(1)
#define SDP_CHARGER_BIT					BIT(0)

#define USBIN_CMD_IL					0x340
#define USBIN_SUSPEND_BIT				BIT(0)

#define CMD_APSD					0x341
#define APSD_RERUN_BIT					BIT(0)

#define CMD_ICL_OVERRIDE				0x342
#define ICL_OVERRIDE_BIT				BIT(0)

/*
 * SMB5 only. Overrides the USBIN voltage range the input stage will accept;
 * input outside of it is rejected and no current flows. Downstream calls this
 * USBIN_ADAPTER_ALLOW_OVERRIDE_REG (USBIN_BASE + 0x44), see smb5-reg.h.
 * SMB2 has no equivalent (it uses USBIN_ADAPTER_ALLOW_CFG at 0x360 instead),
 * so this must never be programmed for pmi8998/pm660.
 */
#define SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE		0x344
#define SMB5_ADAPTER_ALLOW_OVERRIDE_MASK		GENMASK(3, 0)
#define SMB5_FORCE_NULL					0
#define SMB5_FORCE_9V					BIT(1)

#define TYPE_C_CFG					0x358
#define APSD_START_ON_CC_BIT				BIT(7)
#define FACTORY_MODE_DETECTION_EN_BIT			BIT(5)
#define VCONN_OC_CFG_BIT				BIT(1)

#define USBIN_OPTIONS_1_CFG				0x362
#define AUTO_SRC_DETECT_BIT				BIT(3)
#define HVDCP_EN_BIT					BIT(2)

#define USBIN_LOAD_CFG					0x365
#define ICL_OVERRIDE_AFTER_APSD_BIT			BIT(4)

#define USBIN_ICL_OPTIONS				0x366
#define USB51_MODE_BIT					BIT(1)
#define USBIN_MODE_CHG_BIT				BIT(0)

/* PMI8998 only */
#define TYPE_C_INTRPT_ENB_SOFTWARE_CTRL			0x368
#define SMB2_VCONN_EN_SRC_BIT				BIT(4)
#define VCONN_EN_VALUE_BIT				BIT(3)
#define TYPEC_POWER_ROLE_CMD_MASK			GENMASK(2, 0)
#define SMB5_EN_SNK_ONLY_BIT				BIT(1)

#define USBIN_CURRENT_LIMIT_CFG				0x370

#define USBIN_AICL_OPTIONS_CFG				0x380
#define SUSPEND_ON_COLLAPSE_USBIN_BIT			BIT(7)
#define USBIN_AICL_START_AT_MAX_BIT			BIT(5)
#define USBIN_AICL_PERIODIC_RERUN_EN_BIT		BIT(4)
#define USBIN_AICL_ADC_EN_BIT				BIT(3)
#define USBIN_AICL_EN_BIT				BIT(2)
#define USBIN_HV_COLLAPSE_RESPONSE_BIT			BIT(1)
#define USBIN_LV_COLLAPSE_RESPONSE_BIT			BIT(0)

// FIXME: drop these and their programming, no need to set min to 4.3v
#define USBIN_5V_AICL_THRESHOLD_CFG			0x381
#define USBIN_5V_AICL_THRESHOLD_CFG_MASK		GENMASK(2, 0)

#define USBIN_CONT_AICL_THRESHOLD_CFG			0x384
#define USBIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define ICL_STATUS(smb)					(SMB_REG_OFFSET(smb) + 0x07)
#define INPUT_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define POWER_PATH_STATUS(smb)				(SMB_REG_OFFSET(smb) + 0x0B)
#define P_PATH_USE_USBIN_BIT				BIT(4)
#define P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT		BIT(0)

/* 0x5xx region is PM8150b only Type-C registers */
#define SMB5_TYPE_C_SRC_STATUS_REG			0x508
#define SMB5_DETECTED_SNK_TYPE_MASK			GENMASK(4, 0)
#define SMB5_SRC_DEBUG_ACCESS_BIT			BIT(4)
#define SMB5_SRC_RD_OPEN_BIT				BIT(3)
#define SMB5_SRC_RD_RA_VCONN_BIT			BIT(2)
#define SMB5_AUDIO_ACCESS_RA_RA_BIT			BIT(0)

#define SMB5_TYPE_C_DEBUG_ACCESS_SINK			0x54a
#define SMB5_TYPEC_DEBUG_ACCESS_SINK_MASK		GENMASK(4, 0)

#define SMB5_DEBUG_ACCESS_SRC_CFG			0x54C
#define SMB5_EN_UNORIENTED_DEBUG_ACCESS_SRC_BIT	BIT(0)

/* Common */

#define BARK_BITE_WDOG_PET				0x643
#define BARK_BITE_WDOG_PET_BIT				BIT(0)

#define WD_CFG						0x651
#define WATCHDOG_TRIGGER_AFP_EN_BIT			BIT(7)
#define BARK_WDOG_INT_EN_BIT				BIT(6)
#define WDOG_TIMER_EN_ON_PLUGIN_BIT			BIT(1)

#define SNARL_BARK_BITE_WD_CFG				0x653

#define AICL_RERUN_TIME_CFG				0x661
#define AICL_RERUN_TIME_MASK				GENMASK(1, 0)
#define AIC_RERUN_TIME_3_SECS				0x0

/* FIXME: probably remove this so we get parallel charging? */
#define STAT_CFG					0x690
#define STAT_SW_OVERRIDE_CFG_BIT			BIT(6)

#define SDP_CURRENT_UA					500000
#define CDP_CURRENT_UA					1500000
#define DCP_CURRENT_UA					1500000
#define CURRENT_MAX_UA					DCP_CURRENT_UA

/* Window around a 9V fixed PD contract, and the 18W (9V x 2A) it carries */
#define PD_9V_MIN_UV					8500000
#define PD_9V_MAX_UV					9500000
#define PD_9V_CURRENT_UA				2000000

/*
 * Conservative pack-side fast-charge default, used whenever the pack
 * temperature is unknown or outside the fast-charge window. A board that
 * declares a higher constant-charge-current-max in its battery node has its
 * ceiling raised to that value under a 9V PD contract with a healthy
 * thermistor reading, which is what lets more than ~10W reach the pack.
 */
#define FAST_CHARGE_CURRENT_UA				1950000

/*
 * Pack temperature gate for the raised 9V fast-charge ceiling, deci-degrees C.
 * Both limbs matter: 1.3C into a cold cell plates lithium, which is permanent
 * and a safety hazard, so a cold pack is derated exactly like a hot one. The
 * recovery band is inset at both ends to stop the gate flapping.
 */
#define BATT_TEMP_HOT_DDEGC				450
#define BATT_TEMP_HOT_RECOVER_DDEGC			400
#define BATT_TEMP_COLD_DDEGC				100
#define BATT_TEMP_COLD_RECOVER_DDEGC			150
#define BATT_TEMP_POLL_MS				10000

/*
 * Limits that depend on the battery: poll interval, how far below the end of a
 * voltage range to enter the next one, how far below that end to go back, and
 * how far above the last range to stop.
 */
#define BATT_LIMIT_POLL_MS				10000
#define BATT_LIMIT_HEADROOM_UV				30000
#define BATT_LIMIT_HYST_UV				150000
#define BATT_OV_MARGIN_UV				40000
#define SMB2_FLOAT_VOLTAGE_MIN_UV			3487500
#define SMB2_FLOAT_VOLTAGE_MAX_UV			4920000
#define SMB2_FLOAT_VOLTAGE_STEP_UV			7500
#define SMB5_FLOAT_VOLTAGE_MIN_UV			3600000
#define SMB5_FLOAT_VOLTAGE_MAX_UV			4790000
#define SMB5_FLOAT_VOLTAGE_STEP_UV			10000

/* Charge again once a full battery is this much below the float voltage */
#define SMB5_RECHARGE_DELTA_UV				100000
/* clang-format on */

enum charger_status {
	TRICKLE_CHARGE = 0,
	PRE_CHARGE,
	FAST_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	INHIBIT_CHARGE,
	DISABLE_CHARGE,
};

enum smb5_charger_status {
	SMB5_INHIBIT_CHARGE = 0,
	SMB5_TRICKLE_CHARGE,
	SMB5_PRE_CHARGE,
	SMB5_FULLON_CHARGE,
	SMB5_TAPER_CHARGE,
	SMB5_TERMINATE_CHARGE,
	SMB5_PAUSE_CHARGE,
	SMB5_DISABLE_CHARGE,
};

struct smb_init_register {
	u16 addr;
	u8 mask;
	u8 val;
};

/**
 * struct smb_chip - smb chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb registers
 * @regmap:		Register map
 * @batt_info:		Battery data from DT
 * @gen:		Generation of SMBx hardware block
 * @current_step_size_ua: Step size of current limits in uA
 * @current_limit_max_ua: Maximum charging current in uA
 * @initial_charge_enable: Charging enable state before hardware setup
 * @status_change_work: Worker to handle plug/unplug events
 * @cable_irq:		USB plugin IRQ
 * @wakeup_enabled:	If the cable IRQ will cause a wakeup
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	USB_IN voltage measurement channel
 * @batt_therm_chan:	Pack thermistor channel, NULL if the board has none
 * @batt_derate:	Pack is outside the fast charge temperature window
 * @batt_uv:		Last battery voltage from the fuel gauge, 0 if unknown
 * @timer_expired:	The charger's safety timer has ended the charge
 * @stopped:		Polls in a row that found the charger off without a reason
 * @batt_limit_work:	Worker to update the limits below
 * @limit_celsius:	Bounds of the battery temperature ranges, NULL without limits
 * @limit_uv:		Upper bounds of the battery voltage ranges
 * @limit_ua:		Charge current by temperature and voltage range
 * @num_limit_temp:	Number of temperature ranges
 * @num_limit_volt:	Number of voltage ranges
 * @limit_volt_idx:	Current voltage range, used by @batt_limit_work only
 * @fcc_lock:		Protects the four members below and their registers
 * @fcc_request_ua:	Fast charge current wanted for the input
 * @fcc_limit_ua:	Fast charge current allowed by the battery, 0 to stop
 * @cooling_state:	Thermal limit, see SMB_COOLING_STEP_UA
 * @input_off:		USB input switched off by the user
 * @chg_psy:		Charger power supply instance
 */
struct smb_chip {
	struct device *dev;
	const char *name;
	unsigned int base;
	struct regmap *regmap;
	struct power_supply_battery_info *batt_info;
	enum smb_generation gen;
	unsigned int current_step_size_ua;
	unsigned int current_limit_max_ua;
	u8 initial_charge_enable;

	struct delayed_work status_change_work;
	int cable_irq;
	bool wakeup_enabled;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;
	struct iio_channel *batt_therm_chan;
	bool batt_derate;

	int batt_uv;
	bool timer_expired;
	unsigned int stopped;
	struct delayed_work batt_limit_work;
	u32 *limit_celsius;
	u32 *limit_uv;
	u32 *limit_ua;
	int num_limit_temp;
	int num_limit_volt;
	int limit_volt_idx;

	struct mutex fcc_lock;
	unsigned int fcc_request_ua;
	unsigned int fcc_limit_ua;
	unsigned long cooling_state;
	bool input_off;

	struct power_supply *chg_psy;
};

struct smb_match_data {
	const char *name;
	enum smb_generation gen;
	size_t init_seq_len;
	const struct smb_init_register *init_seq;
	unsigned int current_step_size_ua;
	unsigned int current_limit_max_ua;
};

static enum power_supply_property smb_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
};

static int smb_get_prop_usb_online(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + POWER_PATH_STATUS(chip), &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read power path status: %d\n", rc);
		return rc;
	}

	*val = (stat & P_PATH_USE_USBIN_BIT) &&
	       (stat & P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT);
	return 0;
}

/*
 * Qualcomm "automatic power source detection" aka APSD
 * tells us what type of charger we're connected to.
 */
static int smb_apsd_get_charger_type(struct smb_chip *chip, int *val)
{
	unsigned int apsd_stat, stat;
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return rc;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd_stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd status, rc = %d", rc);
		return rc;
	}
	if (!(apsd_stat & APSD_DTC_STATUS_DONE_BIT)) {
		dev_dbg(chip->dev, "Apsd not ready");
		return -EAGAIN;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd result, rc = %d", rc);
		return rc;
	}

	stat &= APSD_RESULT_STATUS_MASK;

	if (stat & CDP_CHARGER_BIT)
		*val = POWER_SUPPLY_USB_TYPE_CDP;
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | FLOAT_CHARGER_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else /* SDP_CHARGER_BIT (or others) */
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

/* power_supply_for_each_psy() callback: read a battery this charger supplies */
static int smb_read_batt_voltage(struct power_supply *psy, void *data)
{
	struct smb_chip *chip = data;
	union power_supply_propval vbat;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY ||
	    match_string((const char * const *)psy->supplied_from,
			 psy->num_supplies, chip->chg_psy->desc->name) < 0)
		return 0;

	if (power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbat))
		return 0;

	return vbat.intval;
}

/*
 * The battery driver may ask for the status of the charger, so the property
 * getters use the last known voltage and never call into the battery.
 */
static int smb_update_batt_voltage(struct smb_chip *chip)
{
	int uv = max(power_supply_for_each_psy(chip, smb_read_batt_voltage), 0);

	WRITE_ONCE(chip->batt_uv, uv);
	return uv;
}

/* The battery reads 40 mV or more above the float voltage */
static int smb5_batt_is_ov(struct smb_chip *chip)
{
	u32 fv;

	if (regmap_read(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG, &fv))
		return 0;

	/* SMB5 encodes 3.6 V to 4.79 V in 10 mV steps, from zero */
	return READ_ONCE(chip->batt_uv) >=
	       3600000 + (int)fv * 10000 + BATT_OV_MARGIN_UV;
}

/* Return 1 when in overvoltage state, else 0 or -errno */
static int smbx_ov_status(struct smb_chip *chip)
{
	u16 reg;
	u8 mask;
	int rc;
	u32 val;

	switch (chip->gen) {
	case SMB2:
		reg = BATTERY_CHARGER_STATUS_2;
		mask = SMB2_CHARGER_ERROR_STATUS_BAT_OV_BIT;
		break;
	case SMB5:
		reg = BATTERY_CHARGER_STATUS_2;
		mask = SMB5_CHARGER_ERROR_STATUS_BAT_OV_BIT;
		break;
	}

	rc = regmap_read(chip->regmap, chip->base + reg, &val);
	if (rc)
		return rc;

	if (!(val & mask))
		return 0;
	if (chip->gen == SMB2)
		return 1;

	/*
	 * SMB5 has been seen to raise BAT_OV with the battery below the float
	 * voltage and to carry on charging. Like downstream, believe it only
	 * when the fuel gauge agrees, and not at all without one.
	 */
	return smb5_batt_is_ov(chip);
}

static int smb_get_prop_status(struct smb_chip *chip, int *val)
{
	u32 stat;
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return rc;
	}

	rc = regmap_read(chip->regmap,
			      chip->base + BATTERY_CHARGER_STATUS_1, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n",
			rc);
		return rc;
	}

	rc = smbx_ov_status(chip);
	if (rc < 0)
		return rc;

	/* In overvoltage state */
	if (rc == 1) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	stat = stat & BATTERY_CHARGER_STATUS_MASK;

	if (chip->gen == SMB5) {
		switch (stat) {
		case SMB5_TRICKLE_CHARGE:
		case SMB5_PRE_CHARGE:
		case SMB5_FULLON_CHARGE:
		case SMB5_TAPER_CHARGE:
			*val = POWER_SUPPLY_STATUS_CHARGING;
			return 0;
		case SMB5_INHIBIT_CHARGE:
		case SMB5_TERMINATE_CHARGE:
			*val = POWER_SUPPLY_STATUS_FULL;
			return 0;
		default: /* paused or disabled */
			*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
			return 0;
		}
	}

	switch (stat) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FAST_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return rc;
	case DISABLE_CHARGE:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return rc;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return rc;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return rc;
	}
}

static inline int smb_get_current_limit(struct smb_chip *chip,
					 unsigned int *val)
{
	int rc = regmap_read(chip->regmap, chip->base + ICL_STATUS(chip), val);

	if (rc >= 0)
		*val *= chip->current_step_size_ua;
	return rc;
}

static inline int smb_get_current_now(struct smb_chip *chip,
					unsigned int *val)
{
	unsigned int stat;
	bool sink_connected;
	int usb_online = 0;
	int rc = iio_read_channel_processed(chip->usb_in_i_chan, val);
	if (rc < 0 || chip->gen == SMB2)
		return rc;

	rc = regmap_read(chip->regmap, chip->base + SMB5_TYPE_C_SRC_STATUS_REG, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read type-C status rc=%d\n", rc);
		return rc;
	}

	switch (stat & SMB5_DETECTED_SNK_TYPE_MASK) {
	case SMB5_AUDIO_ACCESS_RA_RA_BIT:
	case SMB5_SRC_DEBUG_ACCESS_BIT:
	case SMB5_SRC_RD_RA_VCONN_BIT:
	case SMB5_SRC_RD_OPEN_BIT:
		sink_connected = true;
		break;
	default:
		sink_connected = false;
		break;
	}

	/*
	 * For PM8150B, scaling factor = reciprocal of
	 * 0.2V/A in Buck mode, 0.4V/A in Boost mode.
	 * For PMI632, scaling factor = reciprocal of
	 * 0.4V/A in Buck mode, 0.8V/A in Boost mode.
	 */
	// TODO: Make member in match data
	int buck_scale = 20;
	int boost_scale = 40;

	if (sink_connected) {
		*val = DIV_ROUND_CLOSEST(*val * 100, boost_scale);
		return rc;
	}

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = 0;
		return rc;
	}

	*val = DIV_ROUND_CLOSEST(*val * 100, buck_scale);

	return rc;
}

static int smb_set_current_limit(struct smb_chip *chip, unsigned int val)
{
	unsigned char val_raw;

	if (val > chip->current_limit_max_ua) {
		dev_err(chip->dev,
			"Can't set current limit higher than %u uA\n", chip->current_limit_max_ua);
		return -EINVAL;
	}
	val_raw = val / chip->current_step_size_ua;

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    val_raw);
}

static unsigned int smb_cooling_limit_ua(struct smb_chip *chip)
{
	if (!chip->cooling_state)
		return UINT_MAX;

	return (SMB_COOLING_MAX_STATE - chip->cooling_state) * SMB_COOLING_STEP_UA;
}

/*
 * Program the lowest one of the input's, the battery's and the thermal current.
 * With battery limits also switch charging: on after the current is set, and
 * off for zero or when the current could not be set.
 */
static int smb_update_charging(struct smb_chip *chip)
{
	unsigned int val = min3(chip->fcc_request_ua, chip->fcc_limit_ua,
				smb_cooling_limit_ua(chip));
	int rc = 0, rc2;

	lockdep_assert_held(&chip->fcc_lock);

	if (!chip->limit_ua)
		return regmap_write(chip->regmap,
				    chip->base + FAST_CHARGE_CURRENT_CFG,
				    val / chip->current_step_size_ua);

	if (val >= chip->current_step_size_ua) {
		rc = regmap_write(chip->regmap,
				  chip->base + FAST_CHARGE_CURRENT_CFG,
				  val / chip->current_step_size_ua);
		rc = rc ?: regmap_set_bits(chip->regmap,
					   chip->base + CHARGING_ENABLE_CMD,
					   CHARGING_ENABLE_CMD_BIT);
		if (!rc)
			return 0;
	}

	rc2 = regmap_clear_bits(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT);

	return rc ?: rc2;
}

/* The input stays off as long as the user or the last cooling state wants it */
static int smb_update_input(struct smb_chip *chip)
{
	bool off = chip->input_off ||
		   chip->cooling_state == SMB_COOLING_MAX_STATE;

	lockdep_assert_held(&chip->fcc_lock);

	return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
				  USBIN_SUSPEND_BIT,
				  off ? USBIN_SUSPEND_BIT : 0);
}

static int smb_set_fast_charge_current(struct smb_chip *chip, unsigned int val)
{
	/*
	 * current_limit_max_ua is the USBIN *input* ceiling. The pack's own
	 * FCC limit is the DT constant-charge-current-max property; clamp to it
	 * when present so a high 9V request cannot push the cell past its
	 * rating. batt_info is populated in probe before this can be reached
	 * from the work queue.
	 */
	if (chip->batt_info &&
	    chip->batt_info->constant_charge_current_max_ua > 0)
		val = min(val, (unsigned int)
			  chip->batt_info->constant_charge_current_max_ua);

	if (val > chip->current_limit_max_ua) {
		dev_err(chip->dev,
			"Can't set fast charge current higher than %u uA\n", chip->current_limit_max_ua);
		return -EINVAL;
	}

	guard(mutex)(&chip->fcc_lock);
	chip->fcc_request_ua = val;

	return smb_update_charging(chip);
}

/* Find the range of the battery temperature, -ERANGE outside of all of them */
static int smb_batt_temp_range(struct smb_chip *chip)
{
	int rc, row, millidegc;

	rc = iio_read_channel_processed(chip->batt_therm_chan, &millidegc);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read pack temperature: %d\n", rc);
		return rc;
	}

	for (row = chip->num_limit_temp; row >= 0; row--)
		if (millidegc >= (int)chip->limit_celsius[row] * 1000)
			break;

	return row < 0 || row == chip->num_limit_temp ? -ERANGE : row;
}

/*
 * Look up the charge current for the present battery temperature and voltage.
 * Returns 0, that is no charging, outside of all ranges and when one of the two
 * is not known.
 */
static unsigned int smb_batt_limit_ua(struct smb_chip *chip, int batt_uv)
{
	int last = chip->num_limit_volt - 1;
	int idx = chip->limit_volt_idx;
	int row = smb_batt_temp_range(chip);

	if (row < 0 || !batt_uv ||
	    batt_uv >= (int)chip->limit_uv[last] + BATT_OV_MARGIN_UV)
		return 0;

	while (idx < last &&
	       batt_uv >= (int)chip->limit_uv[idx] - BATT_LIMIT_HEADROOM_UV)
		idx++;
	/* The voltage sags when the current drops to the next range's limit */
	while (idx > 0 &&
	       batt_uv < (int)chip->limit_uv[idx - 1] - BATT_LIMIT_HYST_UV)
		idx--;
	chip->limit_volt_idx = idx;

	return chip->limit_ua[row * chip->num_limit_volt + idx];
}

static int smb_set_batt_limit(struct smb_chip *chip, unsigned int limit_ua)
{
	int rc;

	guard(mutex)(&chip->fcc_lock);
	WRITE_ONCE(chip->fcc_limit_ua, limit_ua);

	rc = smb_update_charging(chip);
	if (rc) {
		dev_err(chip->dev, "Couldn't set battery limit: %d\n", rc);
		WRITE_ONCE(chip->fcc_limit_ua, 0);
	}

	return rc;
}

/*
 * Let the charger stop by itself below @cold and above @hot, in degree Celsius.
 * It reads the pack thermistor with its own ADC, also in system sleep.
 */
static int smb5_set_temp_window(struct smb_chip *chip, int cold, int hot)
{
	__be16 raw[2] = {
		cpu_to_be16(qcom_adc_tm5_temp_volt_scale(0, SMB5_ADC_FULL_SCALE_CODE,
							 hot * 1000)),
		cpu_to_be16(qcom_adc_tm5_temp_volt_scale(0, SMB5_ADC_FULL_SCALE_CODE,
							 cold * 1000)),
	};
	int rc;

	rc = regmap_bulk_write(chip->regmap,
			       chip->base + SMB5_JEITA_HARD_THRESHOLD,
			       raw, sizeof(raw));
	if (rc)
		dev_err(chip->dev, "Couldn't set temperature window: %d\n", rc);

	return rc;
}

/*
 * The current for system sleep, when only the charger itself watches the
 * battery: keep it within the present temperature range, and take the lowest
 * current of that range because the voltage may rise up to the float voltage.
 */
static unsigned int smb5_sleep_limit_ua(struct smb_chip *chip)
{
	unsigned int limit_ua;
	int i, row;

	limit_ua = smb_batt_limit_ua(chip, smb_update_batt_voltage(chip));
	row = smb_batt_temp_range(chip);
	if (row < 0 || smb5_set_temp_window(chip, chip->limit_celsius[row],
					    chip->limit_celsius[row + 1]))
		return 0;

	for (i = 0; i < chip->num_limit_volt; i++)
		limit_ua = min(limit_ua,
			       chip->limit_ua[row * chip->num_limit_volt + i]);

	return limit_ua;
}

/* Return 1 when the safety timer has ended the charge, else 0 or -errno */
static int smb5_safety_timer_expired(struct smb_chip *chip)
{
	u32 stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status 2 rc=%d\n", rc);
		return rc;
	}

	return !!(stat & SMB5_CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT);
}

/* Otherwise this looks like any other pause, and nothing says how it ends */
static void smb5_watch_safety_timer(struct smb_chip *chip)
{
	int expired = smb5_safety_timer_expired(chip);

	if (expired < 0 || expired == chip->timer_expired)
		return;

	chip->timer_expired = expired;
	if (expired)
		dev_warn(chip->dev, "Safety timer expired, not charging\n");
	power_supply_changed(chip->chg_psy);
}

/* Trial only: what does the charger say when it is off, but Linux lets it run? */
static void smb5_log_stop(struct smb_chip *chip)
{
	static const u8 regs[] = {
		BATTERY_CHARGER_STATUS_1, BATTERY_CHARGER_STATUS_2,
		0x0b, /* enabled stages */
		BATTERY_CHARGER_STATUS_7, CHARGING_ENABLE_CMD,
		0x43, /* pause command */
		0xa0, 0xa2, /* safety timers: enable, fast charge time */
	};
	u8 val[ARRAY_SIZE(regs)];
	unsigned int stat;
	bool allowed;
	int i, online = 0;

	scoped_guard(mutex, &chip->fcc_lock)
		allowed = chip->fcc_limit_ua && !chip->input_off &&
			  chip->cooling_state < SMB_COOLING_MAX_STATE;

	if (smb_get_prop_usb_online(chip, &online))
		return;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (regmap_read(chip->regmap, chip->base + regs[i], &stat))
			return;
		val[i] = stat;
	}

	stat = val[0] & BATTERY_CHARGER_STATUS_MASK;
	if (!online || !allowed ||
	    (stat != SMB5_PAUSE_CHARGE && stat != SMB5_DISABLE_CHARGE)) {
		if (chip->stopped > 1)
			dev_info(chip->dev, "No longer stopped: online %d, allowed %d, status %*ph\n",
				 online, allowed, (int)sizeof(val), val);
		chip->stopped = 0;
		return;
	}

	/* The first poll after the start of a charge can be too early */
	if (++chip->stopped == 2)
		dev_info(chip->dev, "Stopped by itself: limit %u uA, battery %d uV, status %*ph\n",
			 READ_ONCE(chip->fcc_limit_ua), READ_ONCE(chip->batt_uv),
			 (int)sizeof(val), val);
}

/*
 * With battery limits this always runs, so that charging starts with a valid
 * current whenever an input appears. Without them it only keeps the battery
 * voltage for smb5_batt_is_ov() while there is an input.
 */
static void smb_batt_limit_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(work, struct smb_chip,
					     batt_limit_work.work);
	int batt_uv = smb_update_batt_voltage(chip);
	unsigned int old_ua, limit_ua;
	int usb_online = 0;

	if (chip->limit_ua) {
		old_ua = READ_ONCE(chip->fcc_limit_ua);
		limit_ua = smb_batt_limit_ua(chip, batt_uv);
		if (smb_set_batt_limit(chip, limit_ua))
			limit_ua = 0;
		if (!limit_ua != !old_ua)
			power_supply_changed(chip->chg_psy);
	} else {
		smb_get_prop_usb_online(chip, &usb_online);
		if (!usb_online)
			return;
	}

	if (chip->gen == SMB5) {
		smb5_watch_safety_timer(chip);
		smb5_log_stop(chip);
	}

	schedule_delayed_work(&chip->batt_limit_work,
			      msecs_to_jiffies(BATT_LIMIT_POLL_MS));
}

static int smb_init_batt_limits(struct smb_chip *chip)
{
	struct fwnode_handle *battery __free(fwnode_handle) =
		fwnode_find_reference(dev_fwnode(chip->dev),
				      "monitored-battery", 0);
	int temps, volts, rc;

	chip->fcc_limit_ua = UINT_MAX;

	if (IS_ERR(battery) ||
	    !fwnode_property_present(battery, "charge-limit-microamp"))
		return 0;

	/* No charging before the battery is watched, nor when probe fails */
	rc = regmap_clear_bits(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			       CHARGING_ENABLE_CMD_BIT);
	if (rc)
		return rc;

	temps = fwnode_property_count_u32(battery, "charge-limit-celsius");
	volts = fwnode_property_count_u32(battery, "charge-limit-microvolt");
	if (temps < 2 || volts < 1 ||
	    fwnode_property_count_u32(battery, "charge-limit-microamp") !=
	    (temps - 1) * volts)
		return -EINVAL;

	chip->limit_celsius = devm_kcalloc(chip->dev, temps, sizeof(u32),
					   GFP_KERNEL);
	chip->limit_uv = devm_kcalloc(chip->dev, volts, sizeof(u32), GFP_KERNEL);
	chip->limit_ua = devm_kcalloc(chip->dev, (temps - 1) * volts,
				      sizeof(u32), GFP_KERNEL);
	if (!chip->limit_celsius || !chip->limit_uv || !chip->limit_ua)
		return -ENOMEM;

	rc = fwnode_property_read_u32_array(battery, "charge-limit-celsius",
					    chip->limit_celsius, temps);
	rc = rc ?: fwnode_property_read_u32_array(battery,
						  "charge-limit-microvolt",
						  chip->limit_uv, volts);
	rc = rc ?: fwnode_property_read_u32_array(battery,
						  "charge-limit-microamp",
						  chip->limit_ua,
						  (temps - 1) * volts);
	if (rc)
		return rc;

	chip->num_limit_temp = temps - 1;
	chip->num_limit_volt = volts;
	chip->fcc_limit_ua = 0;

	return 0;
}

/*
 * Decide whether the pack is outside the window where it may take
 * the raised 9V ceiling. Fails closed: a board without a thermistor, or a
 * failed read, is treated as out of range and keeps the conservative default.
 */
static bool smb_batt_temp_derate(struct smb_chip *chip)
{
	int rc, millidegc;

	if (!chip->batt_therm_chan)
		return true;

	rc = iio_read_channel_processed(chip->batt_therm_chan, &millidegc);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read pack temperature: %d\n", rc);
		return true;
	}

	/* millidegrees C to deci-degrees C, as qcom_qg reports it */
	millidegc /= 100;

	if (millidegc >= BATT_TEMP_HOT_DDEGC ||
	    millidegc <= BATT_TEMP_COLD_DDEGC)
		chip->batt_derate = true;
	else if (millidegc <= BATT_TEMP_HOT_RECOVER_DDEGC &&
		 millidegc >= BATT_TEMP_COLD_RECOVER_DDEGC)
		chip->batt_derate = false;

	return chip->batt_derate;
}

/*
 * Apply an active 9V USB PD contract reported by the Type-C port (linked via
 * the "power-supplies" phandle). The 9V allowance is widened only after the
 * supplier is confirmed online and VOLTAGE_NOW is already inside the 8.5-9.5V
 * window - i.e. after, not before, the online check.
 *
 * Open question: the input stage is documented to reject USBIN outside the
 * allowed range, which would imply the allowance must be widened before 9V
 * could ever be observed; yet in practice VOLTAGE_NOW reads ~9V here with the
 * default allowance still in place. Left as observed because it works on the
 * hardware tested; the ordering is not proven against a source that only ramps
 * to 9V after the allowance is set.
 *
 * Only 9V is handled: nothing above that has been validated on this charge
 * path. Anything else (including plain 5V, PD or not) restores the hardware
 * default allowance and the default charge current, and is left to BC1.2 as
 * before.
 *
 * Returns 0 if a 9V contract was applied.
 */
static int smb5_pd_apply(struct smb_chip *chip)
{
	union power_supply_propval online, volt, curr;
	unsigned int current_ua, prev_allow, fast_charge_ua;
	int rc;

	if (chip->gen != SMB5)
		return -ENODEV;

	rc = power_supply_get_property_from_supplier(chip->chg_psy,
						     POWER_SUPPLY_PROP_ONLINE,
						     &online);
	if (rc < 0)
		return rc;

	rc = power_supply_get_property_from_supplier(
		chip->chg_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &volt);
	if (rc < 0)
		return rc;

	if (!online.intval || volt.intval < PD_9V_MIN_UV ||
	    volt.intval > PD_9V_MAX_UV) {
		rc = regmap_update_bits(chip->regmap,
					chip->base +
						SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
					SMB5_ADAPTER_ALLOW_OVERRIDE_MASK,
					SMB5_FORCE_NULL);
		if (rc < 0)
			dev_err(chip->dev,
				"Couldn't restore adapter allowance: %d\n", rc);

		rc = smb_set_fast_charge_current(chip, FAST_CHARGE_CURRENT_UA);
		if (rc < 0)
			dev_err(chip->dev,
				"Couldn't restore fast charge current: %d\n",
				rc);
		return -ENODEV;
	}

	rc = power_supply_get_property_from_supplier(
		chip->chg_psy, POWER_SUPPLY_PROP_CURRENT_MAX, &curr);
	if (rc < 0)
		return rc;

	/*
	 * Remember the current allowance so any later failure can put it back:
	 * leaving the override forced to 9V would make the input stage reject a
	 * subsequent 5V source until reboot.
	 */
	rc = regmap_read(chip->regmap,
			 chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
			 &prev_allow);
	if (rc < 0)
		return rc;
	prev_allow &= SMB5_ADAPTER_ALLOW_OVERRIDE_MASK;

	rc = regmap_update_bits(chip->regmap,
				chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
				SMB5_ADAPTER_ALLOW_OVERRIDE_MASK,
				SMB5_FORCE_9V);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't allow 9V input: %d\n", rc);
		return rc;
	}
	/*
	 * The battery side ceiling is the only thermal lever needed: the buck
	 * draws input power to match what it delivers, so capping the charge
	 * current pulls the input down with it. The raised ceiling is the pack's
	 * own constant-charge-current-max from the battery node; a board that
	 * does not declare one keeps the conservative default even at 9V.
	 */
	fast_charge_ua = chip->batt_info->constant_charge_current_max_ua > 0 ?
			 chip->batt_info->constant_charge_current_max_ua :
			 FAST_CHARGE_CURRENT_UA;

	rc = smb_set_fast_charge_current(chip, smb_batt_temp_derate(chip) ?
						       FAST_CHARGE_CURRENT_UA :
						       fast_charge_ua);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't set fast charge current: %d\n", rc);
		goto restore_allow;
	}

	/* Bounded by what the source actually advertised at 9V */
	current_ua = min_t(unsigned int, curr.intval, PD_9V_CURRENT_UA);

	rc = smb_set_current_limit(chip, current_ua);
	if (rc < 0)
		goto restore_allow;

	/* Re-check the pack temperature for as long as the contract lasts */
	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(BATT_TEMP_POLL_MS));
	return 0;

restore_allow:
	regmap_update_bits(chip->regmap,
			   chip->base + SMB5_USBIN_ADAPTER_ALLOW_OVERRIDE,
			   SMB5_ADAPTER_ALLOW_OVERRIDE_MASK, prev_allow);
	return rc;
}

static void smb_status_change_work(struct work_struct *work)
{
	unsigned int charger_type, current_ua;
	int usb_online = 0;
	int count, rc;
	struct smb_chip *chip;

	chip = container_of(work, struct smb_chip, status_change_work.work);

	/* Do not wait for the next poll, the input has changed */
	mod_delayed_work(system_percpu_wq, &chip->batt_limit_work, 0);

	if (!smb5_pd_apply(chip)) {
		power_supply_changed(chip->chg_psy);
		return;
	}

	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online)
		return;

	for (count = 0; count < 3; count++) {
		dev_dbg(chip->dev, "get charger type retry %d\n", count);
		rc = smb_apsd_get_charger_type(chip, &charger_type);
		if (rc != -EAGAIN)
			break;
		msleep(100);
	}

	if (rc < 0 && rc != -EAGAIN) {
		dev_err(chip->dev, "get charger type failed: %d\n", rc);
		return;
	}

	if (rc < 0) {
		rc = regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
					APSD_RERUN_BIT, APSD_RERUN_BIT);
		schedule_delayed_work(&chip->status_change_work,
				      msecs_to_jiffies(1000));
		dev_dbg(chip->dev, "get charger type failed, rerun apsd\n");
		return;
	}

	switch (charger_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		current_ua = CDP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_DCP:
		/*
		 * This is the USBIN *input* current limit, not a pack charge
		 * current. Seed it from the pack's constant-charge-current-max
		 * when the battery node declares one, else fall back to the
		 * DCP default; AICL then ramps to what the adapter can hold.
		 */
		current_ua = chip->batt_info->constant_charge_current_max_ua > 0 ?
			chip->batt_info->constant_charge_current_max_ua :
			DCP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		current_ua = SDP_CURRENT_UA;
		break;
	}

	smb_set_current_limit(chip, current_ua);
	power_supply_changed(chip->chg_psy);
}

static int smb_get_iio_chan(struct smb_chip *chip, struct iio_channel *chan,
			     int *val)
{
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = 0;
		return rc;
	}

	if (IS_ERR(chan)) {
		dev_err(chip->dev, "Failed to chan, err = %pe", chan);
		return PTR_ERR(chan);
	}

	return iio_read_channel_processed(chan, val);
}

static int smb5_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc, expired;
	unsigned int stat;

	rc = smbx_ov_status(chip);

	/* Treat any error as if we are in the overvoltage state */
	if (rc < 0)
		dev_err(chip->dev, "Couldn't determine overvoltage status!");
	if (rc) {
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_7,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status 7 rc=%d\n", rc);
		return rc;
	}

	expired = smb5_safety_timer_expired(chip);
	if (expired < 0)
		return expired;

	if (stat & SMB5_BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & SMB5_BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (expired)
		*val = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	else if (stat & SMB5_BAT_TEMP_STATUS_COLD_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & SMB5_BAT_TEMP_STATUS_HOT_SOFT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb2_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & SMB2_CHARGER_ERROR_STATUS_BAT_OV_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (stat & SMB2_BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & SMB2_BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & SMB2_BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & SMB2_BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb_get_prop_health(struct smb_chip *chip, int *val)
{
	switch (chip->gen) {
	case SMB2:
		return smb2_get_prop_health(chip, val);
	case SMB5:
		return smb5_get_prop_health(chip, val);
	}

	return -EINVAL;
}

static int smb_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Qualcomm";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = chip->name;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb_get_current_now(chip, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_v_chan,
					&val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return smb_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return smb_apsd_get_charger_type(chip, &val->intval);
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_set_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     const union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS: {
		guard(mutex)(&chip->fcc_lock);
		chip->input_off = !val->intval;
		return smb_update_input(chip);
	}
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_set_current_limit(chip, val->intval);
	default:
		dev_err(chip->dev, "No setter for property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_property_is_writable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return 1;
	default:
		return 0;
	}
}

static int smb_get_max_cooling_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	*state = SMB_COOLING_MAX_STATE;

	return 0;
}

static int smb_get_cooling_state(struct thermal_cooling_device *cdev,
				 unsigned long *state)
{
	struct smb_chip *chip = cdev->devdata;

	guard(mutex)(&chip->fcc_lock);
	*state = chip->cooling_state;

	return 0;
}

static int smb_set_cooling_state(struct thermal_cooling_device *cdev,
				 unsigned long state)
{
	struct smb_chip *chip = cdev->devdata;
	int rc, rc2;

	if (state > SMB_COOLING_MAX_STATE)
		return -EINVAL;

	guard(mutex)(&chip->fcc_lock);
	chip->cooling_state = state;
	/* Switch the input off even if the current could not be set */
	rc = smb_update_charging(chip);
	rc2 = smb_update_input(chip);

	return rc ?: rc2;
}

static const struct thermal_cooling_device_ops smb_cooling_ops = {
	.get_max_state = smb_get_max_cooling_state,
	.get_cur_state = smb_get_cooling_state,
	.set_cur_state = smb_set_cooling_state,
};

static irqreturn_t smb_handle_batt_overvoltage(int irq, void *data)
{
	struct smb_chip *chip = data;

	if (chip->gen == SMB5)
		smb_update_batt_voltage(chip);

	if (smbx_ov_status(chip) == 1) {
		/* The hardware stops charging automatically */
		dev_err(chip->dev, "battery overvoltage detected\n");
	}

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_plugin(int irq, void *data)
{
	struct smb_chip *chip = data;
	int usb_online = 0;

	power_supply_changed(chip->chg_psy);

	/*
	 * On removal, stop the 9V contract's self-rearming temperature poll;
	 * otherwise it keeps re-scheduling itself after the charger is gone.
	 * This is a threaded IRQ, so the regmap read may sleep.
	 */
	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		cancel_delayed_work(&chip->status_change_work);
		return IRQ_HANDLED;
	}

	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_icl_change(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_wdog_bark(int irq, void *data)
{
	struct smb_chip *chip = data;
	int rc;

	power_supply_changed(chip->chg_psy);

	rc = regmap_write(chip->regmap, chip->base + BARK_BITE_WDOG_PET,
			  BARK_BITE_WDOG_PET_BIT);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't pet the dog rc=%d\n", rc);

	return IRQ_HANDLED;
}

/* A supplier change means the PD contract may have moved to or from 9V */
static void smb_external_power_changed(struct power_supply *psy)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	/* Must pre-empt a pending temperature poll, not be swallowed by it */
	mod_delayed_work(system_percpu_wq, &chip->status_change_work, 0);
}

static const struct power_supply_desc smb_psy_desc = {
	.name = "SMB2_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb_properties,
	.num_properties = ARRAY_SIZE(smb_properties),
	.get_property = smb_get_property,
	.set_property = smb_set_property,
	.property_is_writeable = smb_property_is_writable,
	.external_power_changed = smb_external_power_changed,
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb5_init_seq[] = {
	{ .addr = USBIN_CMD_IL, .mask = USBIN_SUSPEND_BIT, .val = 0 },
	{ .addr = SMB5_DEBUG_ACCESS_SRC_CFG,
	  .mask = SMB5_EN_UNORIENTED_DEBUG_ACCESS_SRC_BIT,
	  .val = SMB5_EN_UNORIENTED_DEBUG_ACCESS_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = TYPE_C_CFG,
	  .mask = APSD_START_ON_CC_BIT,
	  .val = 0 },
	{ .addr = SMB5_TYPE_C_DEBUG_ACCESS_SINK,
	  .mask = SMB5_TYPEC_DEBUG_ACCESS_SINK_MASK,
	  .val = 0x17 },
	/* Configure VBUS for software control */
	{ .addr = OTG_CFG, .mask = OTG_EN_SRC_CFG_BIT, .val = 0 },
	/* Enable charging */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* Enable BC1P2 auto Src detect */
	{ .addr = USBIN_OPTIONS_1_CFG,
	  .mask = AUTO_SRC_DETECT_BIT,
	  .val = AUTO_SRC_DETECT_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USBIN_MODE_CHG_BIT,
	  .val = USBIN_MODE_CHG_BIT },
	{ .addr = CMD_ICL_OVERRIDE,
	  .mask = ICL_OVERRIDE_BIT,
	  .val = 0 },
	{ .addr = USBIN_LOAD_CFG,
	  .mask = ICL_OVERRIDE_AFTER_APSD_BIT,
	  .val = 0 },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_PERIODIC_RERUN_EN_BIT | USBIN_AICL_ADC_EN_BIT
			| USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT,
	  .val = USBIN_AICL_PERIODIC_RERUN_EN_BIT | USBIN_AICL_ADC_EN_BIT
			| USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT },
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb2_init_seq[] = {
	/*
	 * By default configure us as an upstream facing port
	 * FIXME: This will be handled by the type-c driver
	 */
	{ .addr = TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
	  .mask = TYPEC_POWER_ROLE_CMD_MASK | SMB2_VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = SMB2_VCONN_EN_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = TYPE_C_CFG,
	  .mask = FACTORY_MODE_DETECTION_EN_BIT | VCONN_OC_CFG_BIT,
	  .val = 0 },
	/* Configure VBUS for software control */
	{ .addr = OTG_CFG, .mask = OTG_EN_SRC_CFG_BIT, .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = SMB2_FG_UPDATE_CFG_2_SEL,
	  .mask = SMB2_SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT |
		  SMB2_VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT,
	  .val = SMB2_VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT },
	{ .addr = USBIN_OPTIONS_1_CFG, .mask = HVDCP_EN_BIT, .val = 0 },
	/*
	 * Match downstream defaults
	 * CHG_EN_SRC_BIT - charger enable is controlled by software
	 * CHG_EN_POLARITY_BIT - polarity of charge enable pin when in HW control
	 *                       pulled low on OnePlus 6 and SHIFT6mq
	 * PRETOFAST_TRANSITION_CFG_BIT -
	 * BAT_OV_ECC_BIT -
	 * I_TERM_BIT - Current termination ?? 0 = enabled
	 * AUTO_RECHG_BIT - Enable automatic recharge when battery is full
	 *                  0 = enabled
	 * EN_ANALOG_DROP_IN_VBATT_BIT
	 * CHARGER_INHIBIT_BIT - Inhibit charging based on battery voltage
	 *                       instead of ??
	 */
	{ .addr = CHGR_CFG2,
	  .mask = CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT |
		  PRETOFAST_TRANSITION_CFG_BIT | BAT_OV_ECC_BIT | I_TERM_BIT |
		  AUTO_RECHG_BIT | EN_ANALOG_DROP_IN_VBATT_BIT |
		  CHARGER_INHIBIT_BIT,
	  .val = CHARGER_INHIBIT_BIT },
	/*
	 * Set the enable command only once CHGR_CFG2 has selected software
	 * control, or a charger its watchdog has disabled stays disabled.
	 */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* STAT pin software override, match downstream. Parallel charging? */
	{ .addr = STAT_CFG,
	  .mask = STAT_SW_OVERRIDE_CFG_BIT,
	  .val = STAT_SW_OVERRIDE_CFG_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USB51_MODE_BIT | USBIN_MODE_CHG_BIT,
	  .val = USB51_MODE_BIT },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/* These bits aren't documented anywhere */
	{ .addr = USBIN_5V_AICL_THRESHOLD_CFG,
	  .mask = USBIN_5V_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_CONT_AICL_THRESHOLD_CFG,
	  .mask = USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_START_AT_MAX_BIT | USBIN_AICL_ADC_EN_BIT |
		  USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT |
		  USBIN_HV_COLLAPSE_RESPONSE_BIT |
		  USBIN_LV_COLLAPSE_RESPONSE_BIT,
	  .val = USBIN_HV_COLLAPSE_RESPONSE_BIT |
		 USBIN_LV_COLLAPSE_RESPONSE_BIT | USBIN_AICL_EN_BIT },
	/*
	 * Set pre charge current to default, the OnePlus 6 bootloader
	 * sets this very conservatively.
	 */
	{ .addr = PRE_CHARGE_CURRENT_CFG,
	  .mask = PRE_CHARGE_CURRENT_SETTING_MASK,
	  /* 20 * step size 25000 uA = 500000 uA */
	  .val = 20 },
};

static const struct smb_match_data pmi8998_match_data = {
	.init_seq = smb2_init_seq,
	.init_seq_len = ARRAY_SIZE(smb2_init_seq),
	.name = "pmi8998",
	.gen = SMB2,
	.current_step_size_ua = 25000,
	.current_limit_max_ua = 4800000,
};

static const struct smb_match_data pm660_match_data = {
	.init_seq = smb2_init_seq,
	.init_seq_len = ARRAY_SIZE(smb2_init_seq),
	.name = "pm660",
	.gen = SMB2,
	.current_step_size_ua = 25000,
	.current_limit_max_ua = 4800000,
};

static const struct smb_match_data pm8150b_match_data = {
	.init_seq = smb5_init_seq,
	.init_seq_len = ARRAY_SIZE(smb5_init_seq),
	.name = "pm8150b",
	.gen = SMB5,
	.current_step_size_ua = 50000,
	.current_limit_max_ua = 5000000,
};

static const struct smb_match_data pm7250b_match_data = {
	.init_seq = smb5_init_seq,
	.init_seq_len = ARRAY_SIZE(smb5_init_seq),
	.name = "pm7250b",
	.gen = SMB5,
	.current_step_size_ua = 50000,
	.current_limit_max_ua = 5000000,
};


static int smb_init_hw(struct smb_chip *chip, const struct smb_init_register *init_seq, size_t len)
{
	int rc, i;

	for (i = 0; i < len; i++) {
		/* With battery limits charging starts in smb_update_charging() */
		if (chip->limit_ua && init_seq[i].addr == CHARGING_ENABLE_CMD)
			continue;

		dev_dbg(chip->dev, "%d: Writing 0x%02x to 0x%02x\n", i,
			init_seq[i].val, init_seq[i].addr);
		rc = regmap_update_bits(chip->regmap,
					chip->base + init_seq[i].addr,
					init_seq[i].mask,
					init_seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: init command %d failed\n",
					     __func__, i);
	}

	return 0;
}

/* Let the charger restart by itself when the battery voltage drops */
static int smb5_set_recharge_voltage(struct smb_chip *chip, int uv)
{
	__be16 raw = cpu_to_be16(div_u64((u64)uv * 1000, 194637));
	int rc;

	rc = regmap_bulk_write(chip->regmap,
			       chip->base + SMB5_CHGR_ADC_RECHARGE_THRESHOLD,
			       &raw, sizeof(raw));
	if (rc)
		return rc;

	/* Three samples below the threshold, as downstream */
	rc = regmap_update_bits(chip->regmap,
				chip->base + SMB5_CHGR_NO_SAMPLE_TERM_RCHG_CFG,
				SMB5_NO_OF_SAMPLE_FOR_RCHG,
				FIELD_PREP(SMB5_NO_OF_SAMPLE_FOR_RCHG, 2));
	if (rc)
		return rc;

	return regmap_update_bits(chip->regmap, chip->base + CHGR_CFG2,
				  SMB5_RECHG_MASK, SMB5_VBAT_BASED_RECHG_BIT);
}

/* From here on nobody watches the battery: stop charging if it has limits */
static void smb_stop_works(void *data)
{
	struct smb_chip *chip = data;
	int i;

	disable_delayed_work_sync(&chip->status_change_work);
	disable_delayed_work_sync(&chip->batt_limit_work);

	for (i = 0; chip->limit_ua && i < 3; i++)
		if (!smb_set_batt_limit(chip, 0))
			break;
}

static void smb_restore_charge_enable(void *data)
{
	struct smb_chip *chip = data;
	int rc;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				chip->initial_charge_enable);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't restore charging state: %d\n", rc);
}

static int smb_init_irq(struct smb_chip *chip, int *irq, const char *name,
			 irqreturn_t (*handler)(int irq, void *data))
{
	int irqnum;
	int rc;

	irqnum = platform_get_irq_byname(to_platform_device(chip->dev), name);
	if (irqnum < 0)
		return irqnum;

	rc = devm_request_threaded_irq(chip->dev, irqnum, NULL, handler,
				       IRQF_ONESHOT, name, chip);
	if (rc < 0)
		return rc;

	if (irq)
		*irq = irqnum;

	return 0;
}

static int smb_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct smb_chip *chip;
	const struct smb_match_data *match_data;
	unsigned int charge_enable;
	unsigned int float_voltage_sel;
	int float_voltage_uv;
	int rc, irq;

	chip = devm_kzalloc_obj(&pdev->dev, *chip);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->name = pdev->name;

	/*
	 * Fail closed: a temperature reading has not happened yet, so treat
	 * the pack as derated until smb_batt_temp_derate() proves otherwise.
	 * Without this, a first call landing inside either hysteresis band
	 * inherits the kzalloc'd false and allows the raised 9V fast-charge ceiling
	 * into a cell that has never been measured.
	 */
	chip->batt_derate = true;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "failed to locate the regmap\n");

	rc = devm_mutex_init(chip->dev, &chip->fcc_lock);
	if (rc)
		return rc;

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read base address\n");

	/* Early, because it stops charging: nothing may fail before that */
	rc = smb_init_batt_limits(chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't set up battery charge limits\n");

	chip->usb_in_v_chan = devm_iio_channel_get(chip->dev, "usbin_v");
	if (IS_ERR(chip->usb_in_v_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_v_chan),
				     "Couldn't get usbin_v IIO channel\n");

	chip->usb_in_i_chan = devm_iio_channel_get(chip->dev, "usbin_i");
	if (IS_ERR(chip->usb_in_i_chan)) {
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i_chan),
				     "Couldn't get usbin_i IIO channel\n");
	}

	/*
	 * Optional: only boards that wire it up may fast charge from a 9V
	 * contract. Without it smb_batt_temp_derate() keeps the default current.
	 */
	chip->batt_therm_chan = devm_iio_channel_get(chip->dev, "batt-therm");
	if (PTR_ERR(chip->batt_therm_chan) == -EPROBE_DEFER)
		return -EPROBE_DEFER;
	if (IS_ERR(chip->batt_therm_chan))
		chip->batt_therm_chan = NULL;
	if (chip->limit_ua && !chip->batt_therm_chan)
		return dev_err_probe(chip->dev, -EINVAL,
				     "Battery limits need a thermistor\n");

	match_data = (const struct smb_match_data *)device_get_match_data(chip->dev);

	chip->gen = match_data->gen;
	chip->current_step_size_ua = match_data->current_step_size_ua;
	chip->current_limit_max_ua = match_data->current_limit_max_ua;

	dev_info(chip->dev, "Generation %s\n", chip->gen == SMB2 ? "SMB2" : "SMB5");

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &charge_enable);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read charging state\n");

	chip->initial_charge_enable = charge_enable & CHARGING_ENABLE_CMD_BIT;
	rc = devm_add_action_or_reset(chip->dev, smb_restore_charge_enable, chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't register charging state rollback\n");

	rc = smb_init_hw(chip, match_data->init_seq, match_data->init_seq_len);
	if (rc < 0)
		return rc;

	if (chip->limit_ua && chip->gen == SMB5) {
		rc = smb5_set_temp_window(chip, chip->limit_celsius[0],
					  chip->limit_celsius[chip->num_limit_temp]);
		if (rc)
			return rc;
	}

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc_obj(chip->dev, *desc);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb_psy_desc, sizeof(smb_psy_desc));
	desc->name =
		devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
			       match_data->name);
	if (!desc->name)
		return -ENOMEM;

	/*
	 * Registering the power supply makes smb_external_power_changed()
	 * reachable, but the works need a complete probe.
	 */
	INIT_DELAYED_WORK(&chip->status_change_work, smb_status_change_work);
	INIT_DELAYED_WORK(&chip->batt_limit_work, smb_batt_limit_work);
	disable_delayed_work(&chip->status_change_work);
	disable_delayed_work(&chip->batt_limit_work);

	chip->chg_psy =
		devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "failed to register power supply\n");

	/* Both works use the power supply: stop them before it goes away */
	rc = devm_add_action_or_reset(chip->dev, smb_stop_works, chip);
	if (rc)
		return rc;

	rc = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to get battery info\n");

	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX)) {
		float_voltage_uv =
			chip->batt_info->constant_charge_voltage_max_uv;
	} else if (power_supply_battery_info_has_prop(chip->batt_info,
					      POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN)) {
		float_voltage_uv = chip->batt_info->voltage_max_design_uv;
	} else {
		dev_warn(chip->dev, "No battery float voltage; preserving hardware setting\n");
		goto skip_float_voltage;
	}

	if (chip->gen == SMB5) {
		/* SMB5 encodes 3.6 V to 4.79 V in 10 mV steps, from zero */
		rc = clamp(float_voltage_uv, SMB5_FLOAT_VOLTAGE_MIN_UV,
			   SMB5_FLOAT_VOLTAGE_MAX_UV);
		if (rc != float_voltage_uv)
			dev_warn(chip->dev, "vbat max %d uV clamped to %d uV\n",
				 float_voltage_uv, rc);
		float_voltage_sel = (rc - SMB5_FLOAT_VOLTAGE_MIN_UV) /
				    SMB5_FLOAT_VOLTAGE_STEP_UV;

		rc = smb5_set_recharge_voltage(chip,
					       rc - SMB5_RECHARGE_DELTA_UV);
		if (rc)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't set recharge voltage\n");
	} else {
		if (float_voltage_uv < SMB2_FLOAT_VOLTAGE_MIN_UV ||
		    float_voltage_uv > SMB2_FLOAT_VOLTAGE_MAX_UV)
			return dev_err_probe(chip->dev, -EINVAL,
					     "float voltage %d uV outside %d-%d uV\n",
					     float_voltage_uv,
					     SMB2_FLOAT_VOLTAGE_MIN_UV,
					     SMB2_FLOAT_VOLTAGE_MAX_UV);

		float_voltage_sel =
			(float_voltage_uv - SMB2_FLOAT_VOLTAGE_MIN_UV) /
			SMB2_FLOAT_VOLTAGE_STEP_UV;
	}
	rc = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				FLOAT_VOLTAGE_SETTING_MASK, float_voltage_sel);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set vbat max\n");

skip_float_voltage:
	rc = smb_init_irq(chip, &irq, "bat-ov", smb_handle_batt_overvoltage);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &chip->cable_irq, "usb-plugin",
			   smb_handle_usb_plugin);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &irq, "usbin-icl-change",
			   smb_handle_usb_icl_change);
	if (rc < 0)
		return rc;
	rc = smb_init_irq(chip, &irq, "wdog-bark", smb_handle_wdog_bark);
	if (rc < 0)
		return rc;

	devm_device_init_wakeup(chip->dev);

	rc = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	devm_remove_action(chip->dev, smb_restore_charge_enable, chip);

	platform_set_drvdata(pdev, chip);

	/*
	 * This overrides all of the other current limits. The conservative
	 * default is what every input other than a 9V PD contract runs at;
	 * smb5_pd_apply() raises it only while the pack thermistor says the
	 * cell is cool enough.
	 */
	rc = smb_set_fast_charge_current(chip, FAST_CHARGE_CURRENT_UA);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't write fast charge current cfg");

	rc = regmap_write_bits(chip->regmap, chip->base + AICL_RERUN_TIME_CFG,
			       AICL_RERUN_TIME_MASK, AIC_RERUN_TIME_3_SECS);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't write fast AICL rerun time");

	if (device_property_present(chip->dev, "#cooling-cells")) {
		struct thermal_cooling_device *cdev;

		cdev = devm_thermal_of_cooling_device_register(chip->dev, 0,
							       "charger", chip,
							       &smb_cooling_ops);
		/* -ENODEV without CONFIG_THERMAL_OF */
		if (IS_ERR(cdev) && PTR_ERR(cdev) != -ENODEV)
			return dev_err_probe(chip->dev, PTR_ERR(cdev),
					     "Couldn't register cooling device\n");
	}

	/* Initialise charger state */
	if (chip->gen == SMB5 || chip->limit_ua)
		enable_delayed_work(&chip->batt_limit_work);
	enable_delayed_work(&chip->status_change_work);
	schedule_delayed_work(&chip->status_change_work, 0);
	schedule_delayed_work(&chip->batt_limit_work, 0);

	return 0;
}

static int smb_resume(struct device *dev)
{
	struct smb_chip *chip = dev_get_drvdata(dev);

	/* A failure leaves the smaller window of the sleep, which is safe */
	if (chip->limit_ua && chip->gen == SMB5)
		smb5_set_temp_window(chip, chip->limit_celsius[0],
				     chip->limit_celsius[chip->num_limit_temp]);

	enable_delayed_work(&chip->batt_limit_work);
	schedule_delayed_work(&chip->batt_limit_work, 0);

	return 0;
}

/* Only an SMB5 can watch the battery alone: do not charge with the others */
static int smb_suspend(struct device *dev)
{
	struct smb_chip *chip = dev_get_drvdata(dev);
	int rc = 0;

	disable_delayed_work_sync(&chip->batt_limit_work);
	if (chip->limit_ua)
		rc = smb_set_batt_limit(chip, chip->gen == SMB5 ?
					      smb5_sleep_limit_ua(chip) : 0);
	if (rc)
		smb_resume(dev);

	return rc;
}

static DEFINE_SIMPLE_DEV_PM_OPS(smb_pm_ops, smb_suspend, smb_resume);

static const struct of_device_id smb_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-charger", .data = &pmi8998_match_data },
	{ .compatible = "qcom,pm660-charger", .data = &pm660_match_data },
	{ .compatible = "qcom,pm7250b-charger", .data = &pm7250b_match_data },
	{ .compatible = "qcom,pm8150b-charger", .data = &pm8150b_match_data },
	{ /* sentinal */ }
};
MODULE_DEVICE_TABLE(of, smb_match_id_table);

static struct platform_driver qcom_spmi_smb = {
	.probe = smb_probe,
	.driver = {
		.name = "qcom-smbx-charger",
		.of_match_table = smb_match_id_table,
		.pm = pm_sleep_ptr(&smb_pm_ops),
		},
};

module_platform_driver(qcom_spmi_smb);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB2 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
