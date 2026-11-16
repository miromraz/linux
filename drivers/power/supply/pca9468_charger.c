// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP PCA9468 2:1 switched-capacitor direct charger
 *
 * No public register datasheet exists. Register layout, the undocumented
 * enable/reset sequences and the direct-charging (DC) algorithm follow the
 * Samsung SM7125 vendor driver (drivers/battery/charger/pca9468_charger.c,
 * "stock" below). The USB PD PPS adapter is driven through the TCPM
 * "tcpm-source-psy-*" power supply; the main (buck) charger is suspended
 * through its charge_behaviour property while DC runs.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fixp-arith.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/suspend.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>

#define PCA9468_REG_DEVICE_INFO		0x00
#define PCA9468_DEVICE_ID		0x18
#define PCA9468_DEV_REV			GENMASK(7, 4)
#define PCA9468_REG_INT1		0x01
#define PCA9468_REG_INT1_STS		0x03
#define PCA9468_INT1_V_OK		BIT(7)
#define PCA9468_INT1_NTC_TEMP		BIT(6)
#define PCA9468_INT1_CTRL_LIMIT		BIT(3)
#define PCA9468_INT1_TEMP_REG		BIT(2)
#define PCA9468_INT1_TIMER		BIT(0)
#define PCA9468_REG_STS_A		0x04
#define PCA9468_STS_A_IIN_LOOP		BIT(7)
#define PCA9468_STS_A_CHG_LOOP		BIT(6)
#define PCA9468_STS_A_VFLT_LOOP		BIT(5)
#define PCA9468_STS_A_CFLY_SHORT	BIT(4)
#define PCA9468_STS_A_VBAT_OV		BIT(2)
#define PCA9468_STS_A_VIN_OV		BIT(1)
#define PCA9468_STS_A_VIN_UV		BIT(0)
#define PCA9468_REG_STS_B		0x05
#define PCA9468_STS_B_ACTIVE		BIT(4)
#define PCA9468_STS_B_SHUTDOWN		BIT(3)
#define PCA9468_STS_B_STANDBY		BIT(2)
#define PCA9468_STS_B_WATCHDOG_TIMER	BIT(0)
#define PCA9468_REG_ADC_1		0x08	/* ADC results 0x08..0x10 */
#define PCA9468_REG_ICHG_CTRL		0x20
#define PCA9468_ICHG_CFG		GENMASK(6, 0)
#define PCA9468_REG_IIN_CTRL		0x21
#define PCA9468_LIMIT_INCREMENT_EN	BIT(7)
#define PCA9468_IIN_CFG			GENMASK(5, 0)
#define PCA9468_REG_START_CTRL		0x22
#define PCA9468_SNSRES			BIT(7)	/* 0: 5 mOhm, 1: 10 mOhm */
#define PCA9468_EN_CFG			BIT(6)	/* 1: EN pin active low */
#define PCA9468_STANDBY_EN		BIT(5)	/* 1: forced standby */
#define PCA9468_REV_IIN_DET		BIT(4)
#define PCA9468_FSW_CFG			GENMASK(3, 0)
#define PCA9468_REG_ADC_CFG		0x24
#define PCA9468_REG_TEMP_CTRL		0x25
#define PCA9468_TEMP_REG		GENMASK(7, 6)
#define PCA9468_TEMP_REG_EN		BIT(3)
#define PCA9468_NTC_PROTECTION_EN	BIT(2)
#define PCA9468_REG_V_FLOAT		0x27
#define PCA9468_REG_SAFETY_CTRL		0x28
#define PCA9468_WATCHDOG_EN		BIT(7)
#define PCA9468_WATCHDOG_CFG		GENMASK(6, 5)
#define PCA9468_OV_DELTA		GENMASK(1, 0)
#define PCA9468_REG_NTC_TH_1		0x29
#define PCA9468_REG_NTC_TH_2		0x2a
#define PCA9468_NTC_TH_9_8		GENMASK(1, 0)
#define PCA9468_REG_ADC_ACCESS		0x30
#define PCA9468_REG_ADC_ADJUST		0x31
#define PCA9468_ADC_GAIN		GENMASK(7, 4)
#define PCA9468_OTP_VERSION		GENMASK(3, 0)
#define PCA9468_REG_ADC_IMPROVE		0x3d
#define PCA9468_ADC_IIN_IMP		BIT(3)
#define PCA9468_REG_ADC_MODE		0x3f
#define PCA9468_REG_TEST		0x40	/* 0x40..0x4f, meaning unknown */
#define PCA9468_MAX_REGISTER		0x4f

/* Register values used by stock; the encodings come from the stock header */
#define PCA9468_OV_DELTA_30P		1	/* VIN OV at 2 * VOUT + 30 % */
#define PCA9468_WDT_8S			3
#define PCA9468_TEMP_REG_120C		3	/* stock: "Die Temperature regulation 120'C" */
#define PCA9468_ADC_CFG_DC		0xee	/* all ADC channels except ICHG */
#define PCA9468_ADC_ACCESS_KEY		0x5b	/* stock magic, meaning unknown */
#define PCA9468_OTP_B4			0x09	/* only rev B4 supports the soft reset */
#define PCA9468_IIN_CFG_MAX		0x32	/* 5 A */
#define PCA9468_NTC_TH_STEP_UV		2346
#define PCA9468_VFLOAT_MIN_UV		3725000
#define PCA9468_ICHG_UA			6000000	/* a52q DT pca9468,charging-current */

/* Direct-charging constants from the stock header (2:1 mode) */
#define DC_VBAT_MIN_UV			3100000
#define DC_TA_MAX_UV			9800000
#define DC_TA_MIN_UA			1000000
#define DC_TA_PRESET_MIN_UV		8000000
#define DC_TA_PRESET_OFFSET_UV		600000
#define DC_TA_ADJ_CC_STEP_UV		40000
#define DC_TA_PRE_CC_STEP_UV		100000
#define DC_TA_VOL_STEP_UV		20000	/* PPS resolution */
#define DC_TA_CUR_STEP_UA		50000	/* PPS resolution */
#define DC_IIN_ADC_OFFSET_UA		20000
#define DC_IIN_COMP_OFFSET_UA		50000
#define DC_TA_IIN_OFFSET_UA		100000
#define DC_IIN_DONE_UA			500000	/* a52q DT pca9468,input-itopoff */
#define DC_MAX_RETRY			3
/* stock sec_direct_charger: after 3 DC errors the buck charges until detach */
#define DC_MAX_ERRORS			3
#define DC_ERROR_RETRY_MS		10000
#define DC_PDMSG_WAIT_MS		200
#define DC_ENABLE_DELAY_MS		150
#define DC_CC_CHECK_MS			10000
#define DC_CV_CHECK_MS			10000
#define DC_VIN_UV_CHECK_MS		1000
/* PD requires a PPS request at least every 10 s; stock re-requests every 7.5 s */
#define DC_PPS_KEEPALIVE_MS		7000
/*
 * TCPM follows each contract with its own Discover Identity; a Request sent
 * into that exchange gets the VDM reply and the source then soft-resets
 * the port (seen on a52q 2 ms after PS_RDY). Leave a gap between requests.
 */
#define DC_PPS_GAP_MS			100
/* Policy from the stock a52q DT (sec-direct-charger) and sec_direct_charger.c */
#define DC_BATT_TEMP_MIN_MC		18000
#define DC_BATT_TEMP_MAX_MC		42000
#define DC_SOC_MAX			95
#define DC_STEP_VBAT_MARGIN_UV		20000
#define DC_STEP_CHECK_CNT		3
#define DC_IDLE_POLL_MS			30000
/* touch the chip well inside its 8 s watchdog while a session runs */
#define DC_WDT_KICK_MS			5000
/* below 2 * VBAT + 100 mV (stock CC target offset) the 2:1 stage stops */
#define DC_TA_FLOOR_OFFSET_UV		100000
#define DC_RELEASE_MS			30000

#define PCA9468_MAX_STEPS		4
#define PCA9468_MAX_NTC_POINTS		32

/* TCPM source psy ONLINE values (enum tcpm_psy_online_states) */
#define TCPM_PSY_OFFLINE		0
#define TCPM_PSY_FIXED_ONLINE		1
#define TCPM_PSY_PPS_ONLINE		2

static bool dc_enable;
module_param(dc_enable, bool, 0444);
MODULE_PARM_DESC(dc_enable, "Allow direct charging at probe (charge_behaviour=auto)");

static const u16 pca9468_fsw_khz[] = {
	833, 893, 935, 980, 1020, 1080, 1120, 1160,
	440, 490, 540, 590, 630, 680, 730, 780,
};

enum pca9468_adc {
	PCA9468_ADC_VOUT,
	PCA9468_ADC_VIN,
	PCA9468_ADC_VBAT,
	PCA9468_ADC_IIN,
	PCA9468_ADC_DIETEMP,
	PCA9468_ADC_NTC,
};

enum pca9468_dc_state {
	DC_IDLE,
	DC_PRESET,
	DC_PRESET_CONFIG,
	DC_CHECK_ACTIVE,
	DC_ADJUST_CC,
	DC_START_CC,
	DC_CC,
	DC_START_CV,
	DC_CV,
};

static const char * const pca9468_dc_state_names[] = {
	[DC_IDLE] = "idle",
	[DC_PRESET] = "preset",
	[DC_PRESET_CONFIG] = "preset-config",
	[DC_CHECK_ACTIVE] = "check-active",
	[DC_ADJUST_CC] = "adjust-cc",
	[DC_START_CC] = "start-cc",
	[DC_CC] = "cc",
	[DC_START_CV] = "start-cv",
	[DC_CV] = "cv",
};

enum pca9468_loop {
	LOOP_NONE,
	LOOP_IIN,
	LOOP_CHG,
	LOOP_VFLT,
	LOOP_VIN_UV,
};

enum pca9468_inc {
	INC_NONE,
	INC_TA_VOL,
	INC_TA_CUR,
};

struct pca9468_step {
	int soc_max;
	int iin_ua;
	int vfloat_uv;
};

struct pca9468 {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply *pps;	/* TCPM source psy */
	struct power_supply *buck;	/* main charger */
	struct power_supply *fg;
	struct iio_channel *batt_therm;
	struct notifier_block nb;
	struct notifier_block pm_nb;
	struct workqueue_struct *wq;
	struct delayed_work dc_work;
	struct mutex lock;		/* serialises DC passes and DC stop */

	/* DT and chip identity */
	int iin_max_ua;
	int vfloat_max_uv;
	bool snsres_10mohm;
	u8 fsw_cfg;
	u16 ntc_th;
	struct pca9468_step steps[PCA9468_MAX_STEPS];
	int nsteps;
	s32 *ntc_table;			/* pairs: microvolt, millicelsius */
	int ntc_points;
	int ntc_max_mc;
	int adc_gain;
	bool rev_b4;

	/* runtime controls */
	bool dc_enabled;
	int iin_limit_ua;
	int vfloat_limit_uv;
	bool live;			/* worker may run: probed and not removed */
	bool suspended;

	/* DC session, protected by @lock */
	atomic_t gen;
	int sess_gen;
	enum pca9468_dc_state state;
	bool latched;			/* no DC until the adapter is detached */
	int health;
	const char *exit_reason;
	bool buck_suspended;
	int buck_saved;			/* buck charge_behaviour before the session */
	bool pps_active;
	unsigned long next_due;
	unsigned long last_pps;
	unsigned long pps_done;		/* end of the last TCPM request */
	int retry_cnt;
	int err_cnt;			/* DC errors since the adapter was attached */
	unsigned long retry_at;		/* no new session before this after an error */
	int step;
	int step_cnt;
	int v_float;
	int iin_cc;
	int ta_vol;
	int ta_cur;
	int ta_max_vol;
	int ta_max_cur;
	int ta_target_vol;
	int pps_uv;
	int pps_ua;
	int prev_iin;
	enum pca9468_inc prev_inc;
};

/* ---------------------------------------------------------------------- */
/* Chip access */

static int pca9468_read_adc(struct pca9468 *chg, enum pca9468_adc ch, int *val)
{
	u8 r[9];	/* STS_ADC_1..9 */
	int raw, ret;

	ret = regmap_bulk_read(chg->regmap, PCA9468_REG_ADC_1, r, sizeof(r));
	if (ret)
		return ret;

	switch (ch) {
	case PCA9468_ADC_VOUT:
		raw = r[4] << 2 | r[3] >> 6;
		*val = raw * 5000;
		break;
	case PCA9468_ADC_VIN:
		raw = (r[3] & 0x3f) << 4 | r[2] >> 4;
		*val = raw * 16000;
		break;
	case PCA9468_ADC_VBAT:
		raw = (r[6] & 0x03) << 8 | r[5];
		*val = raw * 5000;
		break;
	case PCA9468_ADC_IIN:
		/* stock: iin = raw * 4.89 mA + (raw * 4.89 mA - 900 mA) * gain / 100 */
		raw = (r[1] & 0x03) << 8 | r[0];
		*val = max(raw * 4890 + (raw * 4890 - 900000) * chg->adc_gain / 100, 0);
		break;
	case PCA9468_ADC_DIETEMP:
		/* stock: T = (935 - raw) * 0.435 C, clamped to -25..160 C; here 0.1 C */
		raw = (r[7] & 0x0f) << 6 | r[6] >> 2;
		*val = clamp((935 - raw) * 435 / 100, -250, 1600);
		break;
	case PCA9468_ADC_NTC:
		raw = (r[8] & 0x3f) << 4 | r[7] >> 4;
		*val = raw * 2346;
		break;
	}

	return 0;
}

/* NTC pin voltage to temperature with the board table from DT */
static int pca9468_ntc_temp(struct pca9468 *chg, int *mc)
{
	const s32 *t = chg->ntc_table;
	int last = (chg->ntc_points - 1) * 2;
	int uv, ret, i;

	ret = pca9468_read_adc(chg, PCA9468_ADC_NTC, &uv);
	if (ret)
		return ret;

	if (uv <= t[0]) {
		*mc = t[1];
		return 0;
	}
	for (i = 0; i < last; i += 2) {
		if (uv < t[i + 2]) {
			*mc = fixp_linear_interpolate(t[i], t[i + 1], t[i + 2], t[i + 3], uv);
			return 0;
		}
	}
	*mc = t[last + 1];

	return 0;
}

/* stock pca9468_set_input_current: round to 100 mA and add one step of headroom */
static int pca9468_set_iin_cfg(struct pca9468 *chg, int ua)
{
	u32 val = min((ua + DC_TA_CUR_STEP_UA) / 100000 + 1, PCA9468_IIN_CFG_MAX);

	return regmap_update_bits(chg->regmap, PCA9468_REG_IIN_CTRL, PCA9468_IIN_CFG, val);
}

static int pca9468_set_vfloat(struct pca9468 *chg, int uv)
{
	uv = max(uv, PCA9468_VFLOAT_MIN_UV);

	return regmap_write(chg->regmap, PCA9468_REG_V_FLOAT,
			    (uv / 1000 - PCA9468_VFLOAT_MIN_UV / 1000) / 5);
}

/* Static configuration; stock pca9468_hw_init and pca9468_start_direct_charging */
static int pca9468_apply_config(struct pca9468 *chg)
{
	struct regmap *map = chg->regmap;
	int ret;

	ret = regmap_update_bits(map, PCA9468_REG_SAFETY_CTRL, PCA9468_OV_DELTA,
				 FIELD_PREP(PCA9468_OV_DELTA, PCA9468_OV_DELTA_30P));
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_START_CTRL, PCA9468_FSW_CFG,
					 FIELD_PREP(PCA9468_FSW_CFG, chg->fsw_cfg));
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_TEMP_CTRL, PCA9468_TEMP_REG,
					 FIELD_PREP(PCA9468_TEMP_REG, PCA9468_TEMP_REG_120C));
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_START_CTRL, PCA9468_SNSRES,
					 chg->snsres_10mohm ? PCA9468_SNSRES : 0);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_START_CTRL,
					 PCA9468_REV_IIN_DET | PCA9468_EN_CFG | PCA9468_STANDBY_EN,
					 PCA9468_REV_IIN_DET | PCA9468_EN_CFG | PCA9468_STANDBY_EN);
	if (ret)
		return ret;
	usleep_range(5000, 6000);	/* stock: shutdown sequence after STANDBY_EN */

	ret = regmap_update_bits(map, PCA9468_REG_IIN_CTRL, PCA9468_LIMIT_INCREMENT_EN, 0);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_ADC_CFG, PCA9468_ADC_CFG_DC);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_NTC_TH_1, chg->ntc_th & 0xff);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_NTC_TH_2, PCA9468_NTC_TH_9_8,
					 chg->ntc_th >> 8);

	return ret;
}

/*
 * Stock pca9468_softreset (rev B4 only): the 0x30/0x4f/0x4b writes are
 * copied from stock, their meaning is unknown ("all registers go to POR
 * values"). The configuration is re-applied afterwards.
 */
static int pca9468_softreset(struct pca9468 *chg)
{
	int ret;

	if (!chg->rev_b4)
		return 0;

	ret = regmap_write(chg->regmap, PCA9468_REG_ADC_ACCESS, PCA9468_ADC_ACCESS_KEY);
	if (!ret)
		ret = regmap_write(chg->regmap, 0x4f, 0x11);	/* stock magic */
	if (!ret)
		ret = regmap_write(chg->regmap, 0x4b, 0x40);	/* stock magic */
	if (ret)
		return ret;
	usleep_range(5000, 6000);

	return pca9468_apply_config(chg);
}

/*
 * Stop switching: stock pca9468_set_charging(false) plus the watchdog
 * disable of pca9468_stop_charging. The watchdog stays armed unless the
 * chip was put back into standby, so a chip that cannot be reached drops
 * out by itself.
 */
static int pca9468_chip_disable(struct pca9468 *chg)
{
	int ret;

	regmap_update_bits(chg->regmap, PCA9468_REG_TEMP_CTRL, PCA9468_NTC_PROTECTION_EN, 0);
	ret = regmap_update_bits(chg->regmap, PCA9468_REG_START_CTRL, PCA9468_STANDBY_EN,
				 PCA9468_STANDBY_EN);
	/* stock: 5 ms after STANDBY_EN plus 5 ms for the shutdown sequence */
	usleep_range(10000, 11000);
	if (!ret)
		ret = pca9468_softreset(chg);
	if (!ret)
		ret = regmap_update_bits(chg->regmap, PCA9468_REG_SAFETY_CTRL,
					 PCA9468_WATCHDOG_EN, 0);
	if (ret)
		dev_err(chg->dev, "disable failed: %pe\n", ERR_PTR(ret));

	return ret;
}

/*
 * Start switching: stock pca9468_set_charging(true). The writes to
 * 0x30/0x3d/0x41/0x43/0x4b are copied from stock ("improve adc", "for
 * fixing input current error"); their meaning is unknown. Any failure
 * rolls the chip back into standby.
 */
static int pca9468_chip_enable(struct pca9468 *chg)
{
	struct regmap *map = chg->regmap;
	int ret;

	ret = regmap_write(map, PCA9468_REG_ADC_ACCESS, PCA9468_ADC_ACCESS_KEY);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_ADC_IMPROVE, PCA9468_ADC_IIN_IMP, 0);
	if (!ret)
		ret = regmap_write(map, 0x41, 0x00);
	if (!ret)
		ret = regmap_write(map, 0x43, 0x01);
	if (!ret)
		ret = regmap_write(map, 0x4b, 0x00);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_START_CTRL, PCA9468_STANDBY_EN, 0);
	if (ret)
		goto err;

	/* stock: 50 ms start-up sequence, then 150 ms before the ADC tweak */
	msleep(200);

	ret = regmap_update_bits(map, PCA9468_REG_ADC_IMPROVE, PCA9468_ADC_IIN_IMP,
				 PCA9468_ADC_IIN_IMP);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_ADC_ACCESS, 0x00);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_TEMP_CTRL, PCA9468_NTC_PROTECTION_EN,
					 PCA9468_NTC_PROTECTION_EN);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_TEMP_CTRL, PCA9468_TEMP_REG_EN,
					 PCA9468_TEMP_REG_EN);
	if (!ret)
		return 0;
err:
	dev_err(chg->dev, "enable failed: %pe\n", ERR_PTR(ret));
	pca9468_chip_disable(chg);

	return ret;
}

/*
 * Stock pca9468_check_error: 0 when switching normally, -EAGAIN when the
 * chip sits in standby without a fault (retried only before adjust-CC),
 * -EINVAL on a fault.
 */
static int pca9468_check_error(struct pca9468 *chg)
{
	unsigned int sts_b, int1_sts;
	u8 r[7], test[16];
	int vbat, ret;

	ret = regmap_read(chg->regmap, PCA9468_REG_STS_B, &sts_b);
	if (!ret)
		ret = pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat);
	if (ret)
		return ret;

	if (sts_b & PCA9468_STS_B_ACTIVE) {
		if (vbat <= DC_VBAT_MIN_UV) {
			dev_err(chg->dev, "battery voltage %d uV too low\n", vbat);
			return -EINVAL;
		}
		ret = regmap_read(chg->regmap, PCA9468_REG_INT1_STS, &int1_sts);
		if (ret)
			return ret;
		if (int1_sts & PCA9468_INT1_TEMP_REG) {
			dev_err(chg->dev, "die temperature regulation\n");
			chg->health = POWER_SUPPLY_HEALTH_OVERHEAT;
			return -EINVAL;
		}
		return 0;
	}

	/* r[0] = INT1 ... r[6] = STS_D */
	ret = regmap_bulk_read(chg->regmap, PCA9468_REG_INT1, r, sizeof(r));
	if (!ret)
		ret = regmap_bulk_read(chg->regmap, PCA9468_REG_TEST, test, sizeof(test));
	if (ret)
		return ret;
	dev_err(chg->dev, "not active: 0x01..0x07 %*ph, 0x40..0x4f %*ph\n",
		(int)sizeof(r), r, (int)sizeof(test), test);

	int1_sts = r[PCA9468_REG_INT1_STS - PCA9468_REG_INT1];
	if (!(int1_sts & PCA9468_INT1_V_OK)) {
		unsigned int sts_a = r[PCA9468_REG_STS_A - PCA9468_REG_INT1];

		if (sts_a & (PCA9468_STS_A_VBAT_OV | PCA9468_STS_A_VIN_OV))
			chg->health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else
			chg->health = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		dev_err(chg->dev, "VIN/VOUT invalid, STS_A 0x%02x\n", sts_a);
		return -EINVAL;
	}
	if (int1_sts & (PCA9468_INT1_NTC_TEMP | PCA9468_INT1_TEMP_REG)) {
		dev_err(chg->dev, "NTC or die temperature fault\n");
		chg->health = POWER_SUPPLY_HEALTH_OVERHEAT;
		return -EINVAL;
	}
	if (int1_sts & PCA9468_INT1_CTRL_LIMIT) {
		dev_err(chg->dev, "input over-current\n");
		chg->health = POWER_SUPPLY_HEALTH_OVERCURRENT;
		return -EINVAL;
	}
	if (int1_sts & PCA9468_INT1_TIMER) {
		dev_err(chg->dev, "timer expired\n");
		chg->health = (sts_b & PCA9468_STS_B_WATCHDOG_TIMER) ?
			      POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE :
			      POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
		return -EINVAL;
	}
	if (r[PCA9468_REG_STS_A - PCA9468_REG_INT1] & PCA9468_STS_A_CFLY_SHORT) {
		dev_err(chg->dev, "flying capacitor short\n");
		chg->health = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
		return -EINVAL;
	}
	if (sts_b & PCA9468_STS_B_SHUTDOWN)
		return -EINVAL;
	if (!(sts_b & PCA9468_STS_B_STANDBY))
		return -EAGAIN;

	/* Standby without a fault: wait for reverse-current detection (300 ms) */
	msleep(200);
	if (atomic_read(&chg->gen) != chg->sess_gen)
		return -ECANCELED;
	ret = regmap_read(chg->regmap, PCA9468_REG_STS_B, &sts_b);
	if (ret)
		return ret;
	if (sts_b & PCA9468_STS_B_ACTIVE)
		return 0;
	if (sts_b & PCA9468_STS_B_SHUTDOWN)
		return -EINVAL;

	return -EAGAIN;
}

/* STS_A loop state; stock priority for CC (VIN_UV first) and CV (VIN_UV last) */
static int pca9468_read_loop(struct pca9468 *chg, bool cv)
{
	unsigned int sts;
	int ret;

	ret = regmap_read(chg->regmap, PCA9468_REG_STS_A, &sts);
	if (ret)
		return ret;
	if (!cv && (sts & PCA9468_STS_A_VIN_UV))
		return LOOP_VIN_UV;
	if (sts & PCA9468_STS_A_CHG_LOOP)
		return LOOP_CHG;
	if (sts & PCA9468_STS_A_VFLT_LOOP)
		return LOOP_VFLT;
	if (sts & PCA9468_STS_A_IIN_LOOP)
		return LOOP_IIN;
	if (sts & PCA9468_STS_A_VIN_UV)
		return LOOP_VIN_UV;

	return LOOP_NONE;
}

/* ---------------------------------------------------------------------- */
/* Other power supplies */

static int pca9468_psy_get(struct power_supply *psy, enum power_supply_property psp, int *val)
{
	union power_supply_propval pv;
	int ret;

	ret = power_supply_get_property(psy, psp, &pv);
	if (!ret)
		*val = pv.intval;

	return ret;
}

/* TCPM writes block until PS_RDY; -EAGAIN means the port was busy */
static int pca9468_psy_set(struct power_supply *psy, enum power_supply_property psp, int val)
{
	union power_supply_propval pv = { .intval = val };
	int ret, i;

	for (i = 0; i < 3; i++) {
		ret = power_supply_set_property(psy, psp, &pv);
		if (ret != -EAGAIN)
			break;
		msleep(100);
	}

	return ret;
}

/* Every write to the TCPM source psy goes through here */
static int pca9468_pps_set(struct pca9468 *chg, enum power_supply_property psp, int val)
{
	unsigned long ready = chg->pps_done + msecs_to_jiffies(DC_PPS_GAP_MS);
	int ret;

	if (time_before(jiffies, ready))
		msleep(jiffies_to_msecs(ready - jiffies));
	ret = pca9468_psy_set(chg->pps, psp, val);
	chg->pps_done = jiffies;

	return ret;
}

/*
 * The only place that asks the adapter for a voltage: it is clamped to
 * the 2:1 ceiling of 9.8 V and to the APDO limit. Current changes go
 * first, one TCPM negotiation per changed value; an unchanged request is
 * the PPS keep-alive.
 */
static int pca9468_pps_request(struct pca9468 *chg, int uv, int ua)
{
	int vbat, ret = 0;

	if (uv < chg->pps_uv) {
		/* never step below what the 2:1 stage needs; end the session instead */
		ret = pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat);
		if (ret)
			return ret;
		if (uv < 2 * vbat + DC_TA_FLOOR_OFFSET_UV)
			return -EDOM;
	}

	uv = rounddown(min3(uv, chg->ta_max_vol, DC_TA_MAX_UV), DC_TA_VOL_STEP_UV);
	ua = rounddown(clamp(ua, DC_TA_MIN_UA, chg->ta_max_cur), DC_TA_CUR_STEP_UA);
	chg->ta_vol = uv;
	chg->ta_cur = ua;

	if (ua != chg->pps_ua) {
		ret = pca9468_pps_set(chg, POWER_SUPPLY_PROP_CURRENT_NOW, ua);
		if (ret)
			goto out;
		chg->pps_ua = ua;
		if (uv == chg->pps_uv)
			goto done;
	}
	ret = pca9468_pps_set(chg, POWER_SUPPLY_PROP_VOLTAGE_NOW, uv);
	if (ret)
		goto out;
	chg->pps_uv = uv;
done:
	chg->last_pps = jiffies;
	dev_dbg(chg->dev, "PPS %d uV %d uA\n", uv, ua);
out:
	if (ret)
		dev_err(chg->dev, "PPS request %d uV %d uA failed: %pe\n", uv, ua, ERR_PTR(ret));
	else if (atomic_read(&chg->gen) != chg->sess_gen)
		ret = -ECANCELED;

	return ret;
}

/* ---------------------------------------------------------------------- */
/* Direct-charging control loop */

static bool pca9468_dc_switching(enum pca9468_dc_state state)
{
	return state >= DC_CHECK_ACTIVE;
}

static int pca9468_step_vfloat(struct pca9468 *chg, int step)
{
	return min(chg->steps[step].vfloat_uv, READ_ONCE(chg->vfloat_limit_uv));
}

static int pca9468_step_iin(struct pca9468 *chg, int step)
{
	return min3(chg->steps[step].iin_ua, READ_ONCE(chg->iin_limit_ua), chg->ta_max_cur);
}

/* stock: TA target = TA voltage + 2 * (VFLOAT - VBAT) + 100 mV */
static int pca9468_ta_target(struct pca9468 *chg, int *target)
{
	int vbat, ret;

	ret = pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat);
	if (ret)
		return ret;
	*target = min(rounddown(chg->ta_vol + (chg->v_float - vbat) * 2 + 100000,
				DC_TA_VOL_STEP_UV), chg->ta_max_vol);

	return 0;
}

/*
 * Return the adapter to a fixed PDO, retrying while TCPM is busy and
 * keeping the PPS contract alive meanwhile. Done when TCPM no longer
 * reports PPS (fixed PDO, hard reset or detach).
 */
static void pca9468_dc_release_pps(struct pca9468 *chg)
{
	unsigned long end = jiffies + msecs_to_jiffies(DC_RELEASE_MS);
	int online, ret;

	do {
		if (pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_ONLINE, &online) ||
		    online != TCPM_PSY_PPS_ONLINE)
			return;
		ret = pca9468_pps_set(chg, POWER_SUPPLY_PROP_ONLINE, TCPM_PSY_FIXED_ONLINE);
		if (!ret)
			return;
		dev_warn(chg->dev, "PPS off failed: %pe\n", ERR_PTR(ret));
		pca9468_pps_set(chg, POWER_SUPPLY_PROP_VOLTAGE_NOW, chg->pps_uv);
		msleep(500);
	} while (time_before(jiffies, end));

	dev_err(chg->dev, "adapter left in PPS mode until its own timeout\n");
}

/*
 * Leave DC. Order: PCA9468 standby, adapter back to a fixed PDO, buck
 * behaviour restored. Every step is attempted even if an earlier one
 * failed. The session stays latched until the adapter is detached.
 */
static void pca9468_dc_exit(struct pca9468 *chg, const char *reason)
{
	int ret;

	if (chg->state == DC_IDLE)
		return;

	dev_info(chg->dev, "DC stop in %s: %s\n", pca9468_dc_state_names[chg->state], reason);

	pca9468_chip_disable(chg);

	if (chg->pps_active) {
		pca9468_dc_release_pps(chg);
		chg->pps_active = false;
	}

	if (chg->buck_suspended) {
		ret = pca9468_psy_set(chg->buck, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
				      chg->buck_saved);
		if (ret)
			dev_err(chg->dev, "buck resume failed: %pe\n", ERR_PTR(ret));
		chg->buck_suspended = false;
	}

	WRITE_ONCE(chg->state, DC_IDLE);
	chg->latched = true;
	chg->exit_reason = reason;
	power_supply_changed(chg->psy);
}

/*
 * Leave DC after an error or a lost PPS contract that may be transient
 * (hard or soft reset): retry later, up to DC_MAX_ERRORS per attach.
 */
static void pca9468_dc_fail(struct pca9468 *chg, const char *reason)
{
	pca9468_dc_exit(chg, reason);
	if (++chg->err_cnt < DC_MAX_ERRORS) {
		chg->latched = false;
		chg->retry_at = jiffies + msecs_to_jiffies(DC_ERROR_RETRY_MS);
		mod_delayed_work(chg->wq, &chg->dc_work, msecs_to_jiffies(DC_ERROR_RETRY_MS));
		dev_info(chg->dev, "DC error %d of %d, retry in %d s\n", chg->err_cnt,
			 DC_MAX_ERRORS, DC_ERROR_RETRY_MS / 1000);
	} else {
		dev_warn(chg->dev, "DC error %d: off until the adapter is detached\n",
			 chg->err_cnt);
	}
}

/* NULL when DC may run, else the reason it may not */
static const char *pca9468_dc_blocked(struct pca9468 *chg)
{
	int temp, soc;

	if (!READ_ONCE(chg->dc_enabled))
		return "disabled";
	/* one retry for a transient read failure */
	if (iio_read_channel_processed(chg->batt_therm, &temp) < 0 &&
	    iio_read_channel_processed(chg->batt_therm, &temp) < 0)
		return "battery temperature unavailable";
	if (temp <= DC_BATT_TEMP_MIN_MC || temp >= DC_BATT_TEMP_MAX_MC)
		return "battery temperature";
	if (pca9468_psy_get(chg->fg, POWER_SUPPLY_PROP_CAPACITY, &soc) &&
	    pca9468_psy_get(chg->fg, POWER_SUPPLY_PROP_CAPACITY, &soc))
		return "capacity unavailable";
	if (soc >= DC_SOC_MAX)
		return "capacity";
	if (chg->ntc_table) {
		if (pca9468_ntc_temp(chg, &temp))
			return "NTC unavailable";
		if (temp >= chg->ntc_max_mc)
			return "NTC temperature";
	}

	return NULL;
}

/* Chip setup (stock pca9468_start_direct_charging) and TA preset (section 3.4) */
static int pca9468_dc_preset(struct pca9468 *chg)
{
	int vbat, ret;

	ret = pca9468_apply_config(chg);
	if (!ret)
		ret = regmap_update_bits(chg->regmap, PCA9468_REG_SAFETY_CTRL,
					 PCA9468_WATCHDOG_EN | PCA9468_WATCHDOG_CFG,
					 PCA9468_WATCHDOG_EN |
					 FIELD_PREP(PCA9468_WATCHDOG_CFG, PCA9468_WDT_8S));
	if (!ret)
		ret = pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat);
	if (ret)
		return ret;

	if (vbat <= DC_VBAT_MIN_UV || vbat >= chg->v_float) {
		dev_err(chg->dev, "VBAT %d uV outside DC range\n", vbat);
		return -ERANGE;
	}

	/* stock: TA = max(8.0 V, 2 * VBAT + 600 mV), TA current = IIN_CC */
	chg->state = DC_PRESET_CONFIG;
	ret = pca9468_pps_request(chg, max(DC_TA_PRESET_MIN_UV,
					   2 * vbat + DC_TA_PRESET_OFFSET_UV), chg->iin_cc);

	return ret ?: DC_PDMSG_WAIT_MS;
}

/* Called from idle with all entry conditions met */
static int pca9468_dc_start(struct pca9468 *chg, int soc, int vbat)
{
	int vmax, imax, buck, ret, i;

	/* the buck must be charging normally; never override a user setting */
	if (pca9468_psy_get(chg->buck, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &buck) ||
	    buck != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
		return DC_IDLE_POLL_MS;

	/*
	 * stock: the initial step by capacity only. VBAT reads high while the
	 * buck still charges; it is checked against the float once the buck is
	 * off (pca9468_dc_preset).
	 */
	for (i = 0; i < chg->nsteps - 1; i++)
		if (soc < chg->steps[i].soc_max)
			break;

	chg->sess_gen = atomic_read(&chg->gen);
	WRITE_ONCE(chg->state, DC_PRESET);
	chg->health = POWER_SUPPLY_HEALTH_GOOD;
	chg->exit_reason = NULL;
	chg->retry_cnt = 0;
	chg->step = i;
	chg->step_cnt = 0;
	chg->v_float = pca9468_step_vfloat(chg, i);
	dev_info(chg->dev, "DC start: step %d, SoC %d %%, VBAT %d uV\n", i, soc, vbat);

	chg->buck_saved = buck;
	chg->buck_suspended = true;
	ret = pca9468_psy_set(chg->buck, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
			      POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE);
	if (ret)
		return ret;

	chg->pps_active = true;
	ret = pca9468_pps_set(chg, POWER_SUPPLY_PROP_ONLINE, TCPM_PSY_PPS_ONLINE);
	if (ret)
		return ret;

	/*
	 * Move into an APDO that reaches the 2:1 range (fixed 8.0 V, below the
	 * 9.8 V ceiling), then read its limits.
	 */
	ret = pca9468_pps_set(chg, POWER_SUPPLY_PROP_VOLTAGE_NOW, DC_TA_PRESET_MIN_UV);
	if (ret)
		return ret;
	chg->last_pps = jiffies;
	ret = pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_VOLTAGE_MAX, &vmax);
	if (!ret)
		ret = pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_CURRENT_MAX, &imax);
	if (!ret)
		ret = pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_CURRENT_NOW, &chg->pps_ua);
	if (ret)
		return ret;
	chg->pps_uv = DC_TA_PRESET_MIN_UV;

	/* stock: the APDO must reach 9.8 V; PPS current must allow 1 A */
	if (vmax < DC_TA_MAX_UV || imax < DC_TA_MIN_UA) {
		dev_info(chg->dev, "APDO %d uV %d uA not usable\n", vmax, imax);
		return -EOPNOTSUPP;
	}
	chg->ta_max_vol = DC_TA_MAX_UV;
	/* the adapter-tolerance compensation may not go past the DT input limit */
	chg->ta_max_cur = rounddown(min(imax, chg->iin_max_ua), DC_TA_CUR_STEP_UA);
	chg->iin_cc = pca9468_step_iin(chg, i);

	return pca9468_dc_preset(chg);
}

static int pca9468_dc_preset_config(struct pca9468 *chg)
{
	int ret;

	ret = pca9468_set_iin_cfg(chg, chg->iin_cc);
	if (!ret)
		ret = regmap_update_bits(chg->regmap, PCA9468_REG_ICHG_CTRL, PCA9468_ICHG_CFG,
					 PCA9468_ICHG_UA / 100000);
	if (!ret)
		ret = pca9468_set_vfloat(chg, chg->v_float);
	if (!ret)
		ret = pca9468_chip_enable(chg);
	if (ret)
		return ret;

	chg->prev_iin = 0;
	chg->prev_inc = INC_NONE;
	chg->state = DC_CHECK_ACTIVE;

	return DC_ENABLE_DELAY_MS;
}

static int pca9468_dc_check_active(struct pca9468 *chg)
{
	int ret;

	ret = pca9468_check_error(chg);
	if (!ret) {
		chg->retry_cnt = 0;
		chg->state = DC_ADJUST_CC;
		power_supply_changed(chg->psy);
		return 0;
	}
	if (ret != -EAGAIN || chg->retry_cnt >= DC_MAX_RETRY)
		return ret == -EAGAIN ? -EIO : ret;

	dev_warn(chg->dev, "not active, retry %d\n", ++chg->retry_cnt);
	pca9468_chip_disable(chg);
	chg->state = DC_PRESET;

	return 0;
}

/* End of adjust-CC: ramp the TA voltage to the CC target */
static int pca9468_dc_goto_start_cc(struct pca9468 *chg)
{
	int ret;

	ret = pca9468_ta_target(chg, &chg->ta_target_vol);
	if (ret)
		return ret;
	chg->prev_inc = INC_NONE;
	chg->state = DC_START_CC;

	return 0;
}

/* stock pca9468_charge_adjust_ccmode */
static int pca9468_dc_adjust_cc(struct pca9468 *chg)
{
	int loop, iin, ret;

	ret = pca9468_check_error(chg);
	if (ret)
		return ret;
	loop = pca9468_read_loop(chg, false);
	if (loop < 0)
		return loop;

	switch (loop) {
	case LOOP_IIN:
	case LOOP_CHG:
		if (chg->ta_cur > DC_TA_MIN_UA)
			chg->ta_cur -= DC_TA_CUR_STEP_UA;
		ret = pca9468_dc_goto_start_cc(chg);
		if (ret)
			return ret;
		return pca9468_pps_request(chg, chg->ta_vol, chg->ta_cur) ?: DC_PDMSG_WAIT_MS;
	case LOOP_VFLT:
		chg->ta_target_vol = chg->ta_vol;
		chg->prev_inc = INC_NONE;
		chg->state = DC_START_CV;
		return 0;
	case LOOP_VIN_UV:
		return DC_VIN_UV_CHECK_MS;
	}

	ret = pca9468_read_adc(chg, PCA9468_ADC_IIN, &iin);
	if (ret)
		return ret;

	if (iin > chg->iin_cc - DC_IIN_ADC_OFFSET_UA) {
		/* input current reached: ramp to the CC target */
		ret = pca9468_dc_goto_start_cc(chg);
	} else if (chg->ta_vol == chg->ta_max_vol) {
		chg->ta_target_vol = chg->ta_vol;
		chg->prev_inc = INC_NONE;
		chg->state = DC_CC;
		ret = 0;
	} else if (iin < chg->iin_cc - DC_TA_IIN_OFFSET_UA ||
		   iin > chg->prev_iin + DC_IIN_ADC_OFFSET_UA ||
		   chg->prev_inc == INC_TA_CUR) {
		/* TA voltage too low for the adapter to reach current limit */
		chg->prev_inc = INC_TA_VOL;
		ret = pca9468_pps_request(chg, min(chg->ta_vol + DC_TA_ADJ_CC_STEP_UV,
						   chg->ta_max_vol), chg->ta_cur);
		ret = ret ?: DC_PDMSG_WAIT_MS;
	} else if (chg->ta_cur == chg->ta_max_cur) {
		ret = pca9468_dc_goto_start_cc(chg);
	} else {
		/* voltage step did not help: compensate the adapter current tolerance */
		chg->prev_inc = INC_TA_CUR;
		ret = pca9468_pps_request(chg, chg->ta_vol, chg->ta_cur + DC_TA_CUR_STEP_UA);
		ret = ret ?: DC_PDMSG_WAIT_MS;
	}
	chg->prev_iin = iin;

	return ret;
}

/* stock pca9468_charge_start_ccmode: raise the TA voltage 100 mV per request */
static int pca9468_dc_start_cc(struct pca9468 *chg)
{
	int uv = chg->ta_vol + DC_TA_PRE_CC_STEP_UV;

	if (uv >= chg->ta_target_vol) {
		uv = chg->ta_target_vol;
		chg->state = DC_CC;
	}

	return pca9468_pps_request(chg, uv, chg->ta_cur) ?: DC_PDMSG_WAIT_MS;
}

/* stock pca9468_set_ta_voltage_comp, used once the TA current is at 1 A */
static int pca9468_dc_voltage_comp(struct pca9468 *chg, int iin)
{
	if (iin > chg->iin_cc + DC_IIN_COMP_OFFSET_UA)
		return pca9468_pps_request(chg, chg->ta_vol - DC_TA_VOL_STEP_UV,
					   chg->ta_cur) ?: DC_PDMSG_WAIT_MS;
	if (iin < chg->iin_cc - DC_IIN_COMP_OFFSET_UA && chg->ta_vol != chg->ta_max_vol)
		return pca9468_pps_request(chg, chg->ta_vol + DC_TA_VOL_STEP_UV,
					   chg->ta_cur) ?: DC_PDMSG_WAIT_MS;

	return DC_CC_CHECK_MS;
}

/* stock pca9468_set_ta_current_comp (IIN_COMP1): keep IIN within IIN_CC +- 50 mA */
static int pca9468_dc_current_comp(struct pca9468 *chg, int iin)
{
	int prev_iin = chg->prev_iin;

	chg->prev_iin = iin;
	if (iin > chg->iin_cc + DC_IIN_COMP_OFFSET_UA)
		return pca9468_pps_request(chg, chg->ta_vol, chg->ta_cur - DC_TA_CUR_STEP_UA) ?:
		       DC_PDMSG_WAIT_MS;
	if (iin >= chg->iin_cc - DC_IIN_COMP_OFFSET_UA)
		return DC_CC_CHECK_MS;

	if (chg->prev_inc == INC_TA_VOL && iin <= prev_iin + DC_IIN_ADC_OFFSET_UA) {
		/* the last voltage step did not raise IIN: raise the TA current */
		chg->prev_inc = INC_TA_CUR;
		if (chg->ta_cur == chg->ta_max_cur)
			return DC_CC_CHECK_MS;
		return pca9468_pps_request(chg, chg->ta_vol, chg->ta_cur + DC_TA_CUR_STEP_UA) ?:
		       DC_PDMSG_WAIT_MS;
	}

	chg->prev_inc = INC_TA_VOL;
	if (chg->ta_vol == chg->ta_max_vol)
		return DC_CC_CHECK_MS;

	return pca9468_pps_request(chg, chg->ta_vol + DC_TA_VOL_STEP_UV, chg->ta_cur) ?:
	       DC_PDMSG_WAIT_MS;
}

/*
 * Stock step charging (sec_step_charging.c): advance when VBAT + 20 mV
 * reaches the step float and IIN has tapered to the next step's input
 * current on 3 consecutive checks. The new step is applied like stock
 * pca9468_set_new_vfloat: lower IIN_CFG, raise V_FLOAT, re-preset the TA
 * and adjust again.
 */
static int pca9468_dc_check_step(struct pca9468 *chg, bool *advanced)
{
	int vbat, iin, ret, i = chg->step + 1;

	*advanced = false;
	if (i >= chg->nsteps)
		return 0;

	ret = pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat);
	if (!ret)
		ret = pca9468_read_adc(chg, PCA9468_ADC_IIN, &iin);
	if (ret)
		return ret;

	if (vbat + DC_STEP_VBAT_MARGIN_UV < chg->v_float || iin > chg->steps[i].iin_ua) {
		chg->step_cnt = 0;
		return 0;
	}
	if (++chg->step_cnt < DC_STEP_CHECK_CNT)
		return 0;

	*advanced = true;
	chg->step = i;
	chg->step_cnt = 0;
	chg->iin_cc = pca9468_step_iin(chg, i);
	chg->v_float = pca9468_step_vfloat(chg, i);
	dev_info(chg->dev, "DC step %d: IIN %d uA, VFLOAT %d uV\n", i, chg->iin_cc, chg->v_float);

	ret = pca9468_set_iin_cfg(chg, chg->iin_cc);
	if (!ret)
		ret = pca9468_set_vfloat(chg, chg->v_float);
	if (ret)
		return ret;

	chg->prev_iin = 0;
	chg->prev_inc = INC_NONE;
	chg->state = DC_ADJUST_CC;

	return pca9468_pps_request(chg, max(DC_TA_PRESET_MIN_UV,
					   2 * vbat + DC_TA_PRESET_OFFSET_UV), chg->iin_cc) ?:
	       DC_PDMSG_WAIT_MS;
}

/* IIN or charge loop active: lower the TA current, or the voltage at the 1 A floor */
static int pca9468_dc_back_off(struct pca9468 *chg)
{
	int ret;

	if (chg->ta_cur > DC_TA_MIN_UA)
		ret = pca9468_pps_request(chg, chg->ta_vol, chg->ta_cur - DC_TA_CUR_STEP_UA);
	else
		ret = pca9468_pps_request(chg, chg->ta_vol - DC_TA_VOL_STEP_UV, chg->ta_cur);

	return ret ?: DC_PDMSG_WAIT_MS;
}

/* stock pca9468_charge_ccmode with IIN_COMP1 only */
static int pca9468_dc_cc(struct pca9468 *chg)
{
	bool advanced;
	int loop, iin, ret;

	ret = pca9468_check_error(chg);
	if (ret)
		return ret;
	ret = pca9468_dc_check_step(chg, &advanced);
	if (ret || advanced)
		return ret;
	loop = pca9468_read_loop(chg, false);
	if (loop < 0)
		return loop;

	switch (loop) {
	case LOOP_VFLT:
		chg->state = DC_START_CV;
		return 0;
	case LOOP_IIN:
	case LOOP_CHG:
		return pca9468_dc_back_off(chg);
	case LOOP_VIN_UV:
		return DC_VIN_UV_CHECK_MS;
	}

	ret = pca9468_read_adc(chg, PCA9468_ADC_IIN, &iin);
	if (ret)
		return ret;
	if (chg->ta_cur <= DC_TA_MIN_UA)
		return pca9468_dc_voltage_comp(chg, iin);

	return pca9468_dc_current_comp(chg, iin);
}

/* stock pca9468_charge_start_cvmode and pca9468_charge_cvmode */
static int pca9468_dc_cv(struct pca9468 *chg)
{
	bool cv = chg->state == DC_CV;
	bool advanced;
	int loop, iin, ret;

	ret = pca9468_check_error(chg);
	if (ret)
		return ret;

	if (cv) {
		ret = pca9468_dc_check_step(chg, &advanced);
		if (ret || advanced)
			return ret;
		ret = pca9468_read_adc(chg, PCA9468_ADC_IIN, &iin);
		if (ret)
			return ret;
		if (chg->v_float >= pca9468_step_vfloat(chg, chg->nsteps - 1) &&
		    iin < DC_IIN_DONE_UA) {
			pca9468_dc_exit(chg, "done");
			return -ECANCELED;
		}
	}

	loop = pca9468_read_loop(chg, true);
	if (loop < 0)
		return loop;

	switch (loop) {
	case LOOP_CHG:
	case LOOP_IIN:
		return pca9468_dc_back_off(chg);
	case LOOP_VFLT:
		return pca9468_pps_request(chg, chg->ta_vol - DC_TA_VOL_STEP_UV, chg->ta_cur) ?:
		       DC_PDMSG_WAIT_MS;
	case LOOP_VIN_UV:
		return DC_VIN_UV_CHECK_MS;
	}

	if (cv)
		return DC_CV_CHECK_MS;

	chg->state = DC_CV;

	return 0;
}

/* One pass of a running session; returns the delay to the next pass */
static int pca9468_dc_run(struct pca9468 *chg)
{
	const char *blocked;
	unsigned int sts_b;
	int online = 0, buck = 0, ret;

	/* also the watchdog kick: every pass touches the chip */
	ret = regmap_read(chg->regmap, PCA9468_REG_STS_B, &sts_b);
	if (ret)
		return ret;

	if (atomic_read(&chg->gen) != chg->sess_gen) {
		pca9468_dc_exit(chg, "stop requested");
		return -ECANCELED;
	}
	if (pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_ONLINE, &online) ||
	    online != TCPM_PSY_PPS_ONLINE) {
		pca9468_dc_fail(chg, "PPS lost");
		return -ECANCELED;
	}
	if (pca9468_psy_get(chg->buck, POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR, &buck) ||
	    buck != POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE) {
		/* someone else changed the buck: leave it as they set it */
		chg->buck_suspended = false;
		pca9468_dc_exit(chg, "buck behaviour changed");
		return -ECANCELED;
	}
	if (READ_ONCE(chg->vfloat_limit_uv) < chg->v_float) {
		pca9468_dc_exit(chg, "float limit lowered");
		return -ECANCELED;
	}
	blocked = pca9468_dc_blocked(chg);
	if (blocked) {
		pca9468_dc_exit(chg, blocked);
		return -ECANCELED;
	}

	if (!time_before(jiffies, chg->last_pps + msecs_to_jiffies(DC_PPS_KEEPALIVE_MS))) {
		ret = pca9468_pps_request(chg, chg->pps_uv, chg->pps_ua);
		if (ret)
			return ret;
	}

	/*
	 * An early pass (watchdog kick, keep-alive, adapter notification)
	 * only runs the checks above; the state handler keeps its timing.
	 */
	if (time_before(jiffies, chg->next_due))
		return jiffies_to_msecs(chg->next_due - jiffies);

	switch (chg->state) {
	case DC_PRESET:
		return pca9468_dc_preset(chg);
	case DC_PRESET_CONFIG:
		return pca9468_dc_preset_config(chg);
	case DC_CHECK_ACTIVE:
		return pca9468_dc_check_active(chg);
	case DC_ADJUST_CC:
		return pca9468_dc_adjust_cc(chg);
	case DC_START_CC:
		return pca9468_dc_start_cc(chg);
	case DC_CC:
		return pca9468_dc_cc(chg);
	case DC_START_CV:
	case DC_CV:
		return pca9468_dc_cv(chg);
	default:
		return -EINVAL;
	}
}

static int pca9468_dc_idle(struct pca9468 *chg)
{
	int online, type, soc, vbat;

	if (pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_ONLINE, &online) ||
	    pca9468_psy_get(chg->pps, POWER_SUPPLY_PROP_USB_TYPE, &type))
		return -ENODEV;
	if (online == TCPM_PSY_OFFLINE) {
		/*
		 * A hard reset also drops ONLINE but keeps the PD USB type; only a
		 * detach (TCPM port reset) clears the session latch.
		 */
		if (type == POWER_SUPPLY_USB_TYPE_C) {
			chg->latched = false;
			chg->err_cnt = 0;
			chg->health = POWER_SUPPLY_HEALTH_GOOD;
		}
		return -ENODEV;
	}
	if (chg->latched || !READ_ONCE(chg->dc_enabled))
		return -EPERM;
	if (time_before(jiffies, chg->retry_at))
		return jiffies_to_msecs(chg->retry_at - jiffies);
	if (type != POWER_SUPPLY_USB_TYPE_PD_PPS && type != POWER_SUPPLY_USB_TYPE_PD_PPS_SPR_AVS)
		return -EOPNOTSUPP;

	if (pca9468_dc_blocked(chg) ||
	    pca9468_psy_get(chg->fg, POWER_SUPPLY_PROP_CAPACITY, &soc) ||
	    pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat) || vbat <= DC_VBAT_MIN_UV)
		return DC_IDLE_POLL_MS;

	return pca9468_dc_start(chg, soc, vbat);
}

static void pca9468_dc_work(struct work_struct *work)
{
	struct pca9468 *chg = container_of(to_delayed_work(work), struct pca9468, dc_work);
	int delay;

	mutex_lock(&chg->lock);
	if (!chg->live || chg->suspended)
		goto out;

	if (chg->state == DC_IDLE) {
		delay = pca9468_dc_idle(chg);
		if (delay < 0 && chg->state != DC_IDLE) {
			/* the start sequence failed */
			dev_err(chg->dev, "DC start failed: %pe\n", ERR_PTR(delay));
			pca9468_dc_fail(chg, "start failed");
		}
	} else {
		delay = pca9468_dc_run(chg);
		if (delay == -ECANCELED) {
			pca9468_dc_exit(chg, "stop requested");
		} else if (delay == -EDOM) {
			pca9468_dc_exit(chg, "TA voltage floor");
		} else if (delay < 0 && chg->state != DC_IDLE) {
			dev_err(chg->dev, "DC error: %pe\n", ERR_PTR(delay));
			if (chg->health == POWER_SUPPLY_HEALTH_GOOD)
				chg->health = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
			pca9468_dc_fail(chg, "error");
		}
	}
	if (delay < 0)
		goto out;

	chg->next_due = jiffies + msecs_to_jiffies(delay);
	if (chg->state != DC_IDLE)
		delay = min(delay, DC_WDT_KICK_MS);

	/* Never wait past the PPS keep-alive deadline while PPS is active */
	if (chg->pps_active) {
		unsigned long deadline = chg->last_pps + msecs_to_jiffies(DC_PPS_KEEPALIVE_MS);

		if (time_before(jiffies, deadline))
			delay = min_t(int, delay, jiffies_to_msecs(deadline - jiffies));
		else
			delay = 0;
	}
	queue_delayed_work(chg->wq, &chg->dc_work, msecs_to_jiffies(delay));
out:
	mutex_unlock(&chg->lock);
}

/* Synchronous stop from outside the worker; @latch keeps DC off until detach */
static void pca9468_dc_stop_sync(struct pca9468 *chg, const char *reason, bool latch)
{
	bool latched;

	atomic_inc(&chg->gen);
	cancel_delayed_work_sync(&chg->dc_work);
	mutex_lock(&chg->lock);
	latched = chg->latched;
	pca9468_dc_exit(chg, reason);
	if (!latch)
		chg->latched = latched;
	mutex_unlock(&chg->lock);
}

/* Stop DC before system sleep; the next idle pass after resume may start it again */
static int pca9468_pm_notifier(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct pca9468 *chg = container_of(nb, struct pca9468, pm_nb);

	switch (event) {
	case PM_HIBERNATION_PREPARE:
	case PM_SUSPEND_PREPARE:
		mutex_lock(&chg->lock);
		chg->suspended = true;
		mutex_unlock(&chg->lock);
		pca9468_dc_stop_sync(chg, "system sleep", false);
		break;
	case PM_POST_HIBERNATION:
	case PM_POST_SUSPEND:
		mutex_lock(&chg->lock);
		chg->suspended = false;
		mutex_unlock(&chg->lock);
		mod_delayed_work(chg->wq, &chg->dc_work, 0);
		break;
	}

	return NOTIFY_DONE;
}

static int pca9468_psy_notifier(struct notifier_block *nb, unsigned long event, void *data)
{
	struct pca9468 *chg = container_of(nb, struct pca9468, nb);
	struct power_supply *psy = data;
	int online = 0;

	if (event != PSY_EVENT_PROP_CHANGED ||
	    (psy != chg->pps && psy != chg->buck && psy != chg->fg))
		return NOTIFY_DONE;

	if (READ_ONCE(chg->state) == DC_IDLE) {
		mod_delayed_work(chg->wq, &chg->dc_work, 0);
		return NOTIFY_OK;
	}

	/* While DC runs only a lost PPS contract (hard reset, detach) matters */
	if (psy != chg->pps || (!pca9468_psy_get(psy, POWER_SUPPLY_PROP_ONLINE, &online) &&
				online == TCPM_PSY_PPS_ONLINE))
		return NOTIFY_OK;

	/*
	 * The worker may be blocked for up to 10 s in a TCPM request that the
	 * reset never completes. Force standby now, without the session lock,
	 * so the chip cannot switch from the fixed PDO that follows; standby is
	 * safe in every state. The worker then runs the full exit.
	 */
	regmap_update_bits(chg->regmap, PCA9468_REG_START_CTRL, PCA9468_STANDBY_EN,
			   PCA9468_STANDBY_EN);
	mod_delayed_work(chg->wq, &chg->dc_work, 0);

	return NOTIFY_OK;
}

/* ---------------------------------------------------------------------- */
/* Power supply */

static const enum power_supply_property pca9468_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_AMBIENT,
};

static int pca9468_get_property(struct power_supply *psy, enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct pca9468 *chg = power_supply_get_drvdata(psy);
	bool switching = pca9468_dc_switching(READ_ONCE(chg->state));
	unsigned int reg = 0;
	int ret = 0;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = switching;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = switching ? POWER_SUPPLY_STATUS_CHARGING :
					  POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		val->intval = switching ? POWER_SUPPLY_CHARGE_TYPE_FAST :
					  POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = READ_ONCE(chg->dc_enabled) ? POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
				POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = READ_ONCE(chg->health);
		break;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		val->intval = READ_ONCE(chg->iin_limit_ua);
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->regmap, PCA9468_REG_V_FLOAT, &reg);
		val->intval = PCA9468_VFLOAT_MIN_UV + reg * 5000;
		break;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = READ_ONCE(chg->vfloat_limit_uv);
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = pca9468_read_adc(chg, PCA9468_ADC_IIN, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pca9468_read_adc(chg, PCA9468_ADC_VBAT, &val->intval);
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = pca9468_read_adc(chg, PCA9468_ADC_DIETEMP, &val->intval);
		break;
	case POWER_SUPPLY_PROP_TEMP_AMBIENT:
		if (!chg->ntc_table)
			return -ENODATA;
		ret = pca9468_ntc_temp(chg, &val->intval);
		val->intval /= 100;
		break;
	default:
		return -EINVAL;
	}

	return ret;
}

static int pca9468_set_property(struct power_supply *psy, enum power_supply_property psp,
				const union power_supply_propval *val)
{
	struct pca9468 *chg = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		if (val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) {
			WRITE_ONCE(chg->dc_enabled, false);
			pca9468_dc_stop_sync(chg, "disabled", true);
			return 0;
		}
		if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO)
			return -EINVAL;
		mutex_lock(&chg->lock);
		WRITE_ONCE(chg->dc_enabled, true);
		chg->latched = false;
		mutex_unlock(&chg->lock);
		mod_delayed_work(chg->wq, &chg->dc_work, 0);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		/* applies from the next session or step */
		if (val->intval < DC_TA_MIN_UA || val->intval > chg->iin_max_ua)
			return -EINVAL;
		WRITE_ONCE(chg->iin_limit_ua, val->intval);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		/* applies from the next session or step */
		if (val->intval < PCA9468_VFLOAT_MIN_UV || val->intval > chg->vfloat_max_uv)
			return -EINVAL;
		WRITE_ONCE(chg->vfloat_limit_uv, val->intval);
		return 0;
	default:
		return -EINVAL;
	}
}

static int pca9468_property_is_writeable(struct power_supply *psy,
					 enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX;
}

static const struct power_supply_desc pca9468_psy_desc = {
	.name = "pca9468-charger",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
	.properties = pca9468_props,
	.num_properties = ARRAY_SIZE(pca9468_props),
	.get_property = pca9468_get_property,
	.set_property = pca9468_set_property,
	.property_is_writeable = pca9468_property_is_writeable,
};

/* ---------------------------------------------------------------------- */
/* debugfs */

static int pca9468_state_show(struct seq_file *s, void *unused)
{
	struct pca9468 *chg = dev_get_drvdata(s->private);
	int vin = 0, iin = 0, vbat = 0;

	pca9468_read_adc(chg, PCA9468_ADC_VIN, &vin);
	pca9468_read_adc(chg, PCA9468_ADC_IIN, &iin);
	pca9468_read_adc(chg, PCA9468_ADC_VBAT, &vbat);

	/* unlocked snapshot: the worker may hold the lock for seconds */
	seq_printf(s, "state: %s\nenabled: %d\nlatched: %d\nerrors: %d\nlast exit: %s\n",
		   pca9468_dc_state_names[READ_ONCE(chg->state)], READ_ONCE(chg->dc_enabled),
		   chg->latched, chg->err_cnt, chg->exit_reason ?: "-");
	seq_printf(s, "step: %d\nv_float: %d\niin_cc: %d\n", chg->step, chg->v_float,
		   chg->iin_cc);
	seq_printf(s, "ta_vol: %d\nta_cur: %d\nta_target_vol: %d\nta_max_vol: %d\nta_max_cur: %d\n",
		   chg->ta_vol, chg->ta_cur, chg->ta_target_vol, chg->ta_max_vol,
		   chg->ta_max_cur);
	seq_printf(s, "vin: %d\niin: %d\nvbat: %d\n", vin, iin, vbat);

	return 0;
}

static void pca9468_debugfs_remove(void *dir)
{
	debugfs_remove_recursive(dir);
}

/* ---------------------------------------------------------------------- */
/* Probe */

static int pca9468_parse_dt(struct pca9468 *chg)
{
	struct device *dev = chg->dev;
	u32 tbl[PCA9468_MAX_STEPS * 3];
	u32 val;
	int n, i, ret;

	ret = device_property_read_u32(dev, "nxp,input-current-limit-microamp", &val);
	if (ret || val < DC_TA_MIN_UA || val > 5000000)
		return dev_err_probe(dev, -EINVAL, "bad input current limit\n");
	chg->iin_max_ua = val;

	ret = device_property_read_u32(dev, "nxp,sense-resistor-micro-ohms", &val);
	if (ret || (val != 5000 && val != 10000))
		return dev_err_probe(dev, -EINVAL, "bad sense resistor\n");
	chg->snsres_10mohm = val == 10000;

	ret = device_property_read_u32(dev, "nxp,switching-frequency-hz", &val);
	for (i = 0; !ret && i < ARRAY_SIZE(pca9468_fsw_khz); i++)
		if (val == pca9468_fsw_khz[i] * 1000)
			break;
	if (ret || i == ARRAY_SIZE(pca9468_fsw_khz))
		return dev_err_probe(dev, -EINVAL, "bad switching frequency\n");
	chg->fsw_cfg = i;

	ret = device_property_read_u32(dev, "nxp,ntc-threshold-microvolt", &val);
	if (ret || val / PCA9468_NTC_TH_STEP_UV > 0x3ff)
		return dev_err_probe(dev, -EINVAL, "bad NTC threshold\n");
	chg->ntc_th = val / PCA9468_NTC_TH_STEP_UV;

	n = device_property_count_u32(dev, "nxp,dc-step-table");
	if (n <= 0 || n % 3 || n > ARRAY_SIZE(tbl))
		return dev_err_probe(dev, -EINVAL, "bad DC step table\n");
	ret = device_property_read_u32_array(dev, "nxp,dc-step-table", tbl, n);
	if (ret)
		return ret;
	chg->nsteps = n / 3;
	for (i = 0; i < chg->nsteps; i++) {
		chg->steps[i].soc_max = tbl[3 * i];
		chg->steps[i].iin_ua = tbl[3 * i + 1];
		chg->steps[i].vfloat_uv = tbl[3 * i + 2];
		if (tbl[3 * i] > 100 || tbl[3 * i + 1] < DC_TA_MIN_UA ||
		    tbl[3 * i + 1] > 5000000 || tbl[3 * i + 2] < PCA9468_VFLOAT_MIN_UV ||
		    tbl[3 * i + 2] > 5000000)
			return dev_err_probe(dev, -EINVAL, "bad DC step %d\n", i);
	}

	n = device_property_count_u32(dev, "nxp,ntc-temp-table");
	if (n <= 0)
		return 0;
	if (n % 2 || n < 4 || n > 2 * PCA9468_MAX_NTC_POINTS)
		return dev_err_probe(dev, -EINVAL, "bad NTC table\n");
	chg->ntc_table = devm_kcalloc(dev, n, sizeof(*chg->ntc_table), GFP_KERNEL);
	if (!chg->ntc_table)
		return -ENOMEM;
	ret = device_property_read_u32_array(dev, "nxp,ntc-temp-table", (u32 *)chg->ntc_table, n);
	if (ret)
		return ret;
	chg->ntc_points = n / 2;
	for (i = 2; i < n; i += 2)
		if (chg->ntc_table[i] <= chg->ntc_table[i - 2])
			return dev_err_probe(dev, -EINVAL, "NTC table not ascending\n");
	ret = device_property_read_u32(dev, "nxp,ntc-temp-max-millicelsius", &val);
	if (ret)
		return dev_err_probe(dev, ret, "missing NTC temperature limit\n");
	chg->ntc_max_mc = (s32)val;

	return 0;
}

static int pca9468_get_supply(struct pca9468 *chg, const char *prop, struct power_supply **psy)
{
	*psy = devm_power_supply_get_by_reference(chg->dev, prop);
	if (IS_ERR(*psy))
		return dev_err_probe(chg->dev, PTR_ERR(*psy), "%s\n", prop);
	if (!*psy)
		return dev_err_probe(chg->dev, -EPROBE_DEFER, "waiting for %s\n", prop);

	return 0;
}

/* stock pca9468_hw_init */
static int pca9468_hw_init(struct pca9468 *chg)
{
	struct regmap *map = chg->regmap;
	unsigned int val;
	int ret;

	ret = pca9468_apply_config(chg);
	if (ret)
		return ret;

	/* stock "ADC Mode change": magic 0x3f write behind the 0x30 key */
	ret = regmap_write(map, PCA9468_REG_ADC_ACCESS, PCA9468_ADC_ACCESS_KEY);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_ADC_MODE, 0x10);
	if (!ret)
		ret = regmap_write(map, PCA9468_REG_ADC_ACCESS, 0x00);
	if (!ret)
		ret = regmap_read(map, PCA9468_REG_ADC_ADJUST, &val);
	if (ret)
		return ret;
	chg->adc_gain = sign_extend32(FIELD_GET(PCA9468_ADC_GAIN, val), 3);
	chg->rev_b4 = FIELD_GET(PCA9468_OTP_VERSION, val) == PCA9468_OTP_B4;
	dev_info(chg->dev, "OTP version 0x%lx (%s), ADC gain %d\n",
		 FIELD_GET(PCA9468_OTP_VERSION, val), chg->rev_b4 ? "B4" : "not B4, no soft reset",
		 chg->adc_gain);

	ret = pca9468_set_iin_cfg(chg, chg->iin_max_ua);
	if (!ret)
		ret = regmap_update_bits(map, PCA9468_REG_ICHG_CTRL, PCA9468_ICHG_CFG,
					 PCA9468_ICHG_UA / 100000);
	if (!ret)
		ret = pca9468_set_vfloat(chg, chg->vfloat_max_uv);

	return ret;
}

/* Stop DC for good: no notifiers, no new passes, then a synchronous stop */
static void pca9468_quiesce(struct pca9468 *chg, const char *reason)
{
	unregister_pm_notifier(&chg->pm_nb);
	power_supply_unreg_notifier(&chg->nb);
	mutex_lock(&chg->lock);
	chg->live = false;
	mutex_unlock(&chg->lock);
	pca9468_dc_stop_sync(chg, reason, true);
}

/* Registered after the power supply, so it runs before the power supply is freed */
static void pca9468_teardown(void *data)
{
	pca9468_quiesce(data, "driver removed");
}

/* Registered first, so it runs last; the worker is idle by then */
static void pca9468_destroy_wq(void *data)
{
	struct pca9468 *chg = data;

	mutex_lock(&chg->lock);
	chg->live = false;
	mutex_unlock(&chg->lock);
	cancel_delayed_work_sync(&chg->dc_work);
	destroy_workqueue(chg->wq);
}

static const struct regmap_config pca9468_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = PCA9468_MAX_REGISTER,
};

static int pca9468_probe(struct i2c_client *client)
{
	struct power_supply_config psy_cfg = {};
	struct power_supply_battery_info *info;
	struct device *dev = &client->dev;
	struct pca9468 *chg;
	struct dentry *dir;
	unsigned int id = 0;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;
	chg->dev = dev;
	i2c_set_clientdata(client, chg);
	mutex_init(&chg->lock);
	INIT_DELAYED_WORK(&chg->dc_work, pca9468_dc_work);
	chg->nb.notifier_call = pca9468_psy_notifier;
	chg->pm_nb.notifier_call = pca9468_pm_notifier;
	chg->dc_enabled = dc_enable;
	chg->health = POWER_SUPPLY_HEALTH_GOOD;

	ret = pca9468_parse_dt(chg);
	if (ret)
		return ret;
	ret = pca9468_get_supply(chg, "nxp,pps-source", &chg->pps);
	if (!ret)
		ret = pca9468_get_supply(chg, "nxp,main-charger", &chg->buck);
	if (!ret)
		ret = pca9468_get_supply(chg, "nxp,fuel-gauge", &chg->fg);
	if (ret)
		return ret;
	chg->batt_therm = devm_iio_channel_get(dev, "batt-therm");
	if (IS_ERR(chg->batt_therm))
		return dev_err_probe(dev, PTR_ERR(chg->batt_therm), "battery thermistor\n");

	chg->regmap = devm_regmap_init_i2c(client, &pca9468_regmap_config);
	if (IS_ERR(chg->regmap))
		return PTR_ERR(chg->regmap);

	/* stock: one retry to recover from an incomplete transfer */
	ret = regmap_read(chg->regmap, PCA9468_REG_DEVICE_INFO, &id);
	if (ret || id != PCA9468_DEVICE_ID)
		ret = regmap_read(chg->regmap, PCA9468_REG_DEVICE_INFO, &id);
	if (ret || id != PCA9468_DEVICE_ID)
		return dev_err_probe(dev, ret ?: -ENODEV, "bad device info 0x%02x\n", id);
	dev_info(dev, "PCA9468 silicon revision %lu\n", FIELD_GET(PCA9468_DEV_REV, id));

	chg->wq = alloc_ordered_workqueue("pca9468", 0);
	if (!chg->wq)
		return -ENOMEM;
	ret = devm_add_action_or_reset(dev, pca9468_destroy_wq, chg);
	if (ret)
		return ret;

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &pca9468_psy_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy), "register power supply\n");

	ret = power_supply_get_battery_info(chg->psy, &info);
	if (ret)
		return dev_err_probe(dev, ret, "monitored-battery\n");
	chg->vfloat_max_uv = info->constant_charge_voltage_max_uv > 0 ?
			     info->constant_charge_voltage_max_uv : info->voltage_max_design_uv;
	power_supply_put_battery_info(chg->psy, info);
	if (chg->vfloat_max_uv <= PCA9468_VFLOAT_MIN_UV)
		return dev_err_probe(dev, -EINVAL, "battery float voltage unknown\n");
	chg->vfloat_limit_uv = chg->vfloat_max_uv;
	chg->iin_limit_ua = chg->iin_max_ua;

	ret = pca9468_hw_init(chg);
	if (ret)
		return dev_err_probe(dev, ret, "init\n");

	ret = power_supply_reg_notifier(&chg->nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, pca9468_teardown, chg);
	if (ret)
		return ret;
	ret = register_pm_notifier(&chg->pm_nb);
	if (ret)
		return ret;

	dir = debugfs_create_dir("pca9468", NULL);
	debugfs_create_devm_seqfile(dev, "dc_state", dir, pca9468_state_show);
	ret = devm_add_action_or_reset(dev, pca9468_debugfs_remove, dir);
	if (ret)
		return ret;

	mutex_lock(&chg->lock);
	chg->live = true;
	mutex_unlock(&chg->lock);
	queue_delayed_work(chg->wq, &chg->dc_work, 0);

	return 0;
}

static void pca9468_shutdown(struct i2c_client *client)
{
	pca9468_quiesce(i2c_get_clientdata(client), "shutdown");
}

static const struct of_device_id pca9468_of_match[] = {
	{ .compatible = "nxp,pca9468" },
	{ }
};
MODULE_DEVICE_TABLE(of, pca9468_of_match);

static const struct i2c_device_id pca9468_id[] = {
	{ "pca9468" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pca9468_id);

static struct i2c_driver pca9468_driver = {
	.driver = {
		.name = "pca9468",
		.of_match_table = pca9468_of_match,
	},
	.probe = pca9468_probe,
	.shutdown = pca9468_shutdown,
	.id_table = pca9468_id,
};
module_i2c_driver(pca9468_driver);

MODULE_DESCRIPTION("NXP PCA9468 direct charger");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
