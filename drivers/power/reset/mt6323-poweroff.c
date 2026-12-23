// SPDX-License-Identifier: GPL-2.0
/*
 * Power off through MediaTek PMIC
 *
 * Copyright (C) 2018 MediaTek Inc.
 *
 * Author: Sean Wang <sean.wang@mediatek.com>
 *
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/mfd/mt6351/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/reboot.h>

#define MT6351_CHR_CON0		0x0f78
#define MT6351_CHR_CON0_CHRDET	BIT(5)
/* Cleared while the power key is held, see mtk-pmic-keys.c */
#define MT6351_TOPSTATUS_PWRKEY	BIT(1)

#define MT6323_PWRC_POLL_MS	100
/* Polls without a charger or without the key before it counts as gone */
#define MT6323_PWRC_DEBOUNCE	10

struct mt6323_pwrc_data {
	/* BBPU value written to power down (BBPU bit clear) */
	u16 bbpu_off;
	/* disable the RTC two-second reboot before powering down */
	bool clear_2sec;
	/* copy an armed RTC alarm into the boot loader power-on time */
	bool pwron_alarm;
	/* charger detect status, absolute PMIC register (0: not supported) */
	u32 chrdet_reg;
	u32 chrdet_mask;
	/* power key status, absolute PMIC register, cleared while pressed */
	u32 pwrkey_reg;
	u32 pwrkey_mask;
};

struct mt6323_pwrc {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	const struct mt6323_pwrc_data *data;
};

static const struct mt6323_pwrc_data mt6323_pwrc_data = {
	.bbpu_off = RTC_BBPU_KEY,
};

/*
 * As the MediaTek BSP does on MT6351: keep PWREN so a pending RTC alarm can
 * power the system back on, and AUTO so BBPU follows the reset line.
 */
static const struct mt6323_pwrc_data mt6351_pwrc_data = {
	.bbpu_off = RTC_BBPU_KEY | RTC_BBPU_AUTO | RTC_BBPU_PWREN,
	.clear_2sec = true,
	.pwron_alarm = true,
	.chrdet_reg = MT6351_CHR_CON0,
	.chrdet_mask = MT6351_CHR_CON0_CHRDET,
	.pwrkey_reg = MT6351_TOPSTATUS,
	.pwrkey_mask = MT6351_TOPSTATUS_PWRKEY,
};

static void mt6323_pwrc_trigger(struct mt6323_pwrc *pwrc)
{
	unsigned int val;
	int ret;

	regmap_write(pwrc->regmap, pwrc->base + RTC_WRTGR_MT6323, 1);
	ret = regmap_read_poll_timeout(pwrc->regmap,
					pwrc->base + RTC_BBPU, val,
					!(val & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US,
					MTK_RTC_POLL_TIMEOUT);
	if (ret)
		dev_err(pwrc->dev, "RTC write trigger timed out: %d\n", ret);
}

/*
 * The boot loader powers the system straight back off after an RTC alarm
 * unless RTC_PDN1_PWRON_TIME is set and the power-on time in PDN2, SPAR0 and
 * SPAR1 matches the current time. Copy the armed alarm there only now: SPAR1
 * may serve as a boot counter while the system runs.
 */
static void mt6323_pwrc_save_pwron_time(struct mt6323_pwrc *pwrc)
{
	struct regmap *map = pwrc->regmap;
	u16 al[RTC_OFFSET_COUNT];
	unsigned int irqen;

	if (regmap_read(map, pwrc->base + RTC_IRQ_EN, &irqen) ||
	    !(irqen & RTC_IRQ_EN_AL) ||
	    regmap_bulk_read(map, pwrc->base + RTC_AL_SEC, al,
			     RTC_OFFSET_COUNT)) {
		/* Do not let a stale power-on time validate a later alarm */
		regmap_update_bits(map, pwrc->base + RTC_PDN1,
				   RTC_PDN1_PWRON_TIME, 0);
		return;
	}

	regmap_update_bits(map, pwrc->base + RTC_SPAR0,
			   RTC_SPAR0_PWRON_SEC_MASK,
			   FIELD_PREP(RTC_SPAR0_PWRON_SEC_MASK,
				      FIELD_GET(RTC_AL_SEC_MASK,
						al[RTC_OFFSET_SEC])));
	regmap_write(map, pwrc->base + RTC_SPAR1,
		     FIELD_PREP(RTC_SPAR1_PWRON_MIN_MASK,
				FIELD_GET(RTC_AL_MIN_MASK, al[RTC_OFFSET_MIN])) |
		     FIELD_PREP(RTC_SPAR1_PWRON_HOU_MASK,
				FIELD_GET(RTC_AL_HOU_MASK, al[RTC_OFFSET_HOUR])) |
		     FIELD_PREP(RTC_SPAR1_PWRON_DOM_MASK,
				FIELD_GET(RTC_AL_DOM_MASK, al[RTC_OFFSET_DOM])));
	/* Leave PWRON_LOGO clear so the boot loader selects the alarm boot */
	regmap_update_bits(map, pwrc->base + RTC_PDN2,
			   RTC_PDN2_PWRON_MTH_MASK | RTC_PDN2_PWRON_YEA_MASK |
			   RTC_PDN2_PWRON_LOGO,
			   FIELD_PREP(RTC_PDN2_PWRON_MTH_MASK,
				      FIELD_GET(RTC_AL_MTH_MASK,
						al[RTC_OFFSET_MTH])) |
			   FIELD_PREP(RTC_PDN2_PWRON_YEA_MASK,
				      FIELD_GET(RTC_AL_YEA_MASK,
						al[RTC_OFFSET_YEAR])));
	regmap_update_bits(map, pwrc->base + RTC_PDN1, RTC_PDN1_PWRON_TIME,
			   RTC_PDN1_PWRON_TIME);
}

static bool mt6323_pwrc_charger_present(struct mt6323_pwrc *pwrc)
{
	unsigned int val;

	return !regmap_read(pwrc->regmap, pwrc->data->chrdet_reg, &val) &&
	       (val & pwrc->data->chrdet_mask);
}

/*
 * VBUS powers the PMIC straight back on after a BBPU power-down. Wait here
 * until the charger is gone, on the one CPU that still runs. The battery goes
 * on charging. The power key and an RTC alarm start the system, as they do
 * when it is off.
 */
static void mt6323_pwrc_wait_for_unplug(struct mt6323_pwrc *pwrc)
{
	unsigned int gone = 0, released = 0;
	unsigned int val;

	if (!mt6323_pwrc_charger_present(pwrc))
		return;

	dev_info(pwrc->dev, "charger attached, powering off when it is removed\n");

	while (gone < MT6323_PWRC_DEBOUNCE) {
		mdelay(MT6323_PWRC_POLL_MS);

		gone = mt6323_pwrc_charger_present(pwrc) ? 0 : gone + 1;

		/* Reading the status clears it; the interrupt is masked here */
		if (!regmap_read(pwrc->regmap, pwrc->base + RTC_IRQ_STA, &val) &&
		    (val & RTC_IRQ_STA_AL))
			emergency_restart();

		/* The key may still be held from asking for the power-off */
		if (regmap_read(pwrc->regmap, pwrc->data->pwrkey_reg, &val))
			continue;
		if (val & pwrc->data->pwrkey_mask)
			released++;
		else if (released >= MT6323_PWRC_DEBOUNCE)
			emergency_restart();
		else
			released = 0;
	}
}

static int mt6323_do_pwroff(struct sys_off_data *data)
{
	struct mt6323_pwrc *pwrc = data->cb_data;

	if (pwrc->data->chrdet_reg)
		mt6323_pwrc_wait_for_unplug(pwrc);

	if (pwrc->data->pwron_alarm) {
		mt6323_pwrc_save_pwron_time(pwrc);
		mt6323_pwrc_trigger(pwrc);
	}

	if (pwrc->data->clear_2sec) {
		regmap_update_bits(pwrc->regmap, pwrc->base + RTC_AL_SEC,
				   RTC_AL_SEC_2SEC_EN | RTC_AL_SEC_AUTO_PDN_SEL, 0);
		mt6323_pwrc_trigger(pwrc);
	}

	regmap_write(pwrc->regmap, pwrc->base + RTC_BBPU, pwrc->data->bbpu_off);
	mt6323_pwrc_trigger(pwrc);

	/* Wait some time until system down, otherwise, notice with a warn */
	mdelay(1000);

	WARN_ONCE(1, "Unable to power off system\n");

	return NOTIFY_DONE;
}

static int mt6323_pwrc_probe(struct platform_device *pdev)
{
	struct mt6397_chip *mt6397_chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6323_pwrc *pwrc;
	struct resource *res;
	int ret;

	pwrc = devm_kzalloc_obj(&pdev->dev, *pwrc);
	if (!pwrc)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	pwrc->base = res->start;
	pwrc->regmap = mt6397_chip->regmap;
	pwrc->dev = &pdev->dev;
	pwrc->data = device_get_match_data(&pdev->dev);
	if (!pwrc->data) {
		/*
		 * MT6323 boards have always bound by cell name. Other PMICs
		 * need their power-controller node to get the right BBPU value.
		 */
		if (mt6397_chip->chip_id != MT6323_CHIP_ID)
			return -ENODEV;
		pwrc->data = &mt6323_pwrc_data;
	}

	ret = devm_register_sys_off_handler(pwrc->dev,
					    SYS_OFF_MODE_POWER_OFF,
					    SYS_OFF_PRIO_DEFAULT,
					    mt6323_do_pwroff,
					    pwrc);
	if (ret)
		return dev_err_probe(pwrc->dev, ret, "failed to register power-off handler\n");

	return 0;
}

static const struct of_device_id mt6323_pwrc_dt_match[] = {
	{ .compatible = "mediatek,mt6323-pwrc", .data = &mt6323_pwrc_data },
	{ .compatible = "mediatek,mt6351-pwrc", .data = &mt6351_pwrc_data },
	{},
};
MODULE_DEVICE_TABLE(of, mt6323_pwrc_dt_match);

static struct platform_driver mt6323_pwrc_driver = {
	.probe          = mt6323_pwrc_probe,
	.driver         = {
		.name   = "mt6323-pwrc",
		.of_match_table = mt6323_pwrc_dt_match,
	},
};

module_platform_driver(mt6323_pwrc_driver);

MODULE_DESCRIPTION("Poweroff driver for MT6323 PMIC");
MODULE_AUTHOR("Sean Wang <sean.wang@mediatek.com>");
