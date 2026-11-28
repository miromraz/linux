// SPDX-License-Identifier: GPL-2.0
/*
 * Power off through MediaTek PMIC
 *
 * Copyright (C) 2018 MediaTek Inc.
 *
 * Author: Sean Wang <sean.wang@mediatek.com>
 *
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/reboot.h>

struct mt6323_pwrc_data {
	/* BBPU value written to power down (BBPU bit clear) */
	u16 bbpu_off;
	/* disable the RTC two-second reboot before powering down */
	bool clear_2sec;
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

static int mt6323_do_pwroff(struct sys_off_data *data)
{
	struct mt6323_pwrc *pwrc = data->cb_data;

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

	pwrc = devm_kzalloc(&pdev->dev, sizeof(*pwrc), GFP_KERNEL);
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
