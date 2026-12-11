// SPDX-License-Identifier: GPL-2.0-only
/*
* Copyright (c) 2014-2015 MediaTek Inc.
* Author: Tianping.Fang <tianping.fang@mediatek.com>
*/

#include <linux/container_of.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reboot-mode.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/string.h>
#include <linux/mfd/mt6397/rtc.h>
#include <linux/mod_devicetable.h>
#include <linux/unaligned.h>

/*
 * One always-on RTC spare register (RTC_SPAR1), exposed as a 2-byte nvmem
 * device. U-Boot keeps its CONFIG_BOOTCOUNT_LIMIT counter here because it
 * survives the RGU watchdog reset; a root-only userspace oneshot zeroes it once
 * a boot reaches userspace, so a healthy boot clears the failure streak and
 * U-Boot stops falling back to fastboot. The offset matches the U-Boot board
 * code (RTC addr_base + 0x32).
 *
 * TODO(hw-verify): confirm RTC_SPAR1 is unused by LK/kernel reboot-mode and the
 * RTC alarm on this unit (see docs/uboot-boot-fallback.md).
 */
#define MTK_RTC_SPARE_BOOTCOUNT		0x32

static int mtk_rtc_write_trigger(struct mt6397_rtc *rtc)
{
	int ret;
	u32 data;

	ret = regmap_write(rtc->regmap, rtc->addr_base + rtc->data->wrtgr, 1);
	if (ret < 0)
		return ret;

	ret = regmap_read_poll_timeout(rtc->regmap,
					rtc->addr_base + RTC_BBPU, data,
					!(data & RTC_BBPU_CBUSY),
					MTK_RTC_POLL_DELAY_US,
					MTK_RTC_POLL_TIMEOUT);
	if (ret < 0)
		dev_err(rtc->rtc_dev->dev.parent,
			"failed to write WRTGR: %d\n", ret);

	return ret;
}

static irqreturn_t mtk_rtc_irq_handler_thread(int irq, void *data)
{
	struct mt6397_rtc *rtc = data;
	u32 irqsta, irqen;
	int ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_STA, &irqsta);
	if ((ret >= 0) && (irqsta & RTC_IRQ_STA_AL)) {
		rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
		irqen = irqsta & ~RTC_IRQ_EN_AL;
		mutex_lock(&rtc->lock);
		if (regmap_write(rtc->regmap, rtc->addr_base + RTC_IRQ_EN,
				 irqen) == 0)
			mtk_rtc_write_trigger(rtc);
		mutex_unlock(&rtc->lock);

		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

static int __mtk_rtc_read_time(struct mt6397_rtc *rtc,
			       struct rtc_time *tm, int *sec)
{
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	tm->tm_sec = data[RTC_OFFSET_SEC];
	tm->tm_min = data[RTC_OFFSET_MIN];
	tm->tm_hour = data[RTC_OFFSET_HOUR];
	tm->tm_mday = data[RTC_OFFSET_DOM];
	tm->tm_wday = data[RTC_OFFSET_DOW];
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_TC_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR];

	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_TC_SEC, sec);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int sec, ret;

	do {
		ret = __mtk_rtc_read_time(rtc, tm, &sec);
		if (ret < 0)
			goto exit;
	} while (sec < tm->tm_sec);

	/* HW register start mon/wday from one, but tm_mon/tm_wday start from zero. */
	tm->tm_mon--;
	tm->tm_wday--;

exit:
	return ret;
}

static int mtk_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_mon++;
	tm->tm_wday++;

	data[RTC_OFFSET_SEC] = tm->tm_sec;
	data[RTC_OFFSET_MIN] = tm->tm_min;
	data[RTC_OFFSET_HOUR] = tm->tm_hour;
	data[RTC_OFFSET_DOM] = tm->tm_mday;
	data[RTC_OFFSET_DOW] = tm->tm_wday;
	data[RTC_OFFSET_MTH] = tm->tm_mon;
	data[RTC_OFFSET_YEAR] = tm->tm_year;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_write(rtc->regmap, rtc->addr_base + RTC_TC_SEC,
				data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	/* Time register write to hardware after call trigger function */
	ret = mtk_rtc_write_trigger(rtc);

exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	u32 irqen, pdn2;
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	mutex_lock(&rtc->lock);
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_IRQ_EN, &irqen);
	if (ret < 0)
		goto err_exit;
	ret = regmap_read(rtc->regmap, rtc->addr_base + RTC_PDN2, &pdn2);
	if (ret < 0)
		goto err_exit;

	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto err_exit;

	alm->enabled = !!(irqen & RTC_IRQ_EN_AL);
	alm->pending = !!(pdn2 & RTC_PDN2_PWRON_ALARM);
	mutex_unlock(&rtc->lock);

	tm->tm_sec = data[RTC_OFFSET_SEC] & RTC_AL_SEC_MASK;
	tm->tm_min = data[RTC_OFFSET_MIN] & RTC_AL_MIN_MASK;
	tm->tm_hour = data[RTC_OFFSET_HOUR] & RTC_AL_HOU_MASK;
	tm->tm_mday = data[RTC_OFFSET_DOM] & RTC_AL_DOM_MASK;
	tm->tm_mon = data[RTC_OFFSET_MTH] & RTC_AL_MTH_MASK;
	tm->tm_year = data[RTC_OFFSET_YEAR] & RTC_AL_YEA_MASK;

	tm->tm_mon--;

	return 0;
err_exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mtk_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct rtc_time *tm = &alm->time;
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	int ret;
	u16 data[RTC_OFFSET_COUNT];

	tm->tm_mon++;

	mutex_lock(&rtc->lock);
	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + RTC_AL_SEC,
			       data, RTC_OFFSET_COUNT);
	if (ret < 0)
		goto exit;

	data[RTC_OFFSET_SEC] = ((data[RTC_OFFSET_SEC] & ~(RTC_AL_SEC_MASK)) |
				(tm->tm_sec & RTC_AL_SEC_MASK));
	data[RTC_OFFSET_MIN] = ((data[RTC_OFFSET_MIN] & ~(RTC_AL_MIN_MASK)) |
				(tm->tm_min & RTC_AL_MIN_MASK));
	data[RTC_OFFSET_HOUR] = ((data[RTC_OFFSET_HOUR] & ~(RTC_AL_HOU_MASK)) |
				(tm->tm_hour & RTC_AL_HOU_MASK));
	data[RTC_OFFSET_DOM] = ((data[RTC_OFFSET_DOM] & ~(RTC_AL_DOM_MASK)) |
				(tm->tm_mday & RTC_AL_DOM_MASK));
	data[RTC_OFFSET_MTH] = ((data[RTC_OFFSET_MTH] & ~(RTC_AL_MTH_MASK)) |
				(tm->tm_mon & RTC_AL_MTH_MASK));
	data[RTC_OFFSET_YEAR] = ((data[RTC_OFFSET_YEAR] & ~(RTC_AL_YEA_MASK)) |
				(tm->tm_year & RTC_AL_YEA_MASK));

	if (alm->enabled) {
		ret = regmap_bulk_write(rtc->regmap,
					rtc->addr_base + RTC_AL_SEC,
					data, RTC_OFFSET_COUNT);
		if (ret < 0)
			goto exit;
		ret = regmap_write(rtc->regmap, rtc->addr_base + RTC_AL_MASK,
				   RTC_AL_MASK_DOW);
		if (ret < 0)
			goto exit;
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + RTC_IRQ_EN,
					 RTC_IRQ_EN_ONESHOT_AL,
					 RTC_IRQ_EN_ONESHOT_AL);
		if (ret < 0)
			goto exit;
	} else {
		ret = regmap_update_bits(rtc->regmap,
					 rtc->addr_base + RTC_IRQ_EN,
					 RTC_IRQ_EN_ONESHOT_AL, 0);
		if (ret < 0)
			goto exit;
	}

	/* All alarm time register write to hardware after calling
	 * mtk_rtc_write_trigger. This can avoid race condition if alarm
	 * occur happen during writing alarm time register.
	 */
	ret = mtk_rtc_write_trigger(rtc);
exit:
	mutex_unlock(&rtc->lock);
	return ret;
}

/*
 * RTC_CALI[13:0] is a signed (two's complement) number of 32768 Hz ticks the
 * RTC adds (positive) or drops (negative) every 8 seconds, with RTC_CALI_WR_SEL
 * cleared to apply it to the 32k crystal (XOSC) path. One step is therefore
 * 1e9 / (32768 * 8) ppb = 3814.697 ppb. Register layout from the MT6797
 * vendor header mt_rtc_hw.h, unit and sign from the MT2523 RTC HAL
 * (hal_rtc_set_repeat_calibration(ticks_per_8_seconds),
 * cali = (32768 - frequency) << 3), which uses the same RTC_CALI layout.
 */
#define MTK_RTC_CALI_STEP_PPT	3814697
/*
 * A positive RTC_CALI speeds the RTC up, while a positive rtc offset makes a
 * day pass more slowly, hence the sign flip.
 */
#define MTK_RTC_CALI_SIGN	(-1)

static int mtk_rtc_read_offset(struct device *dev, long *offset)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = regmap_read(rtc->regmap, rtc->addr_base + rtc->data->cali, &val);
	if (ret < 0)
		return ret;

	*offset = DIV_S64_ROUND_CLOSEST((s64)MTK_RTC_CALI_SIGN *
					sign_extend32(val & RTC_CALI_MASK, 13) *
					MTK_RTC_CALI_STEP_PPT, 1000);

	return 0;
}

static int mtk_rtc_set_offset(struct device *dev, long offset)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);
	s64 cali;
	int ret;

	/* Anything near 1e9 ppb is rejected below; keep the s64 math in range. */
	offset = clamp(offset, -1000000000L, 1000000000L);
	cali = MTK_RTC_CALI_SIGN *
	       DIV_S64_ROUND_CLOSEST((s64)offset * 1000, MTK_RTC_CALI_STEP_PPT);
	if (cali < -8192 || cali > 8191)
		return -ERANGE;

	mutex_lock(&rtc->lock);
	/* Bit 15 (K_EOSC32_OVERFLOW) and RTC_CALI_WR_SEL are written as 0. */
	ret = regmap_write(rtc->regmap, rtc->addr_base + rtc->data->cali,
			   cali & RTC_CALI_MASK);
	if (!ret)
		ret = mtk_rtc_write_trigger(rtc);
	mutex_unlock(&rtc->lock);

	return ret;
}

static const struct rtc_class_ops mtk_rtc_ops = {
	.read_time  = mtk_rtc_read_time,
	.set_time   = mtk_rtc_set_time,
	.read_alarm = mtk_rtc_read_alarm,
	.set_alarm  = mtk_rtc_set_alarm,
};

static const struct rtc_class_ops mtk_rtc_cali_ops = {
	.read_time   = mtk_rtc_read_time,
	.set_time    = mtk_rtc_set_time,
	.read_alarm  = mtk_rtc_read_alarm,
	.set_alarm   = mtk_rtc_set_alarm,
	.read_offset = mtk_rtc_read_offset,
	.set_offset  = mtk_rtc_set_offset,
};

#if IS_REACHABLE(CONFIG_REBOOT_MODE)
static int mtk_rtc_reboot_mode_write(struct reboot_mode_driver *reboot,
				     unsigned int magic)
{
	struct mt6397_rtc *rtc =
		container_of(reboot, struct mt6397_rtc, reboot_mode);
	int ret;

	/* Share the RTC lock so WRTGR cannot race a time/alarm commit. */
	mutex_lock(&rtc->lock);
	ret = regmap_update_bits(rtc->regmap, rtc->addr_base + RTC_PDN1,
				 RTC_PDN1_RECOVERY_MASK | RTC_PDN1_FASTBOOT,
				 magic);
	if (!ret)
		ret = mtk_rtc_write_trigger(rtc);
	mutex_unlock(&rtc->lock);

	return ret;
}

static int mtk_rtc_reboot_mode_register(struct mt6397_rtc *rtc,
					struct device *dev)
{
	struct property *prop;

	/* Some PMICs bind this driver by name with no RTC node. */
	if (!dev->of_node)
		return 0;

	/*
	 * Only hook into reboot mode when the boot loader's modes are
	 * described in DT; otherwise leave the reboot path untouched.
	 */
	for_each_property_of_node(dev->of_node, prop) {
		if (!str_has_prefix(prop->name, "mode-"))
			continue;

		rtc->reboot_mode.dev = dev;
		rtc->reboot_mode.write = mtk_rtc_reboot_mode_write;

		return devm_reboot_mode_register(dev, &rtc->reboot_mode);
	}

	return 0;
}
#else
static int mtk_rtc_reboot_mode_register(struct mt6397_rtc *rtc,
					struct device *dev)
{
	return 0;
}
#endif

static int mtk_rtc_nvmem_read(void *priv, unsigned int offset,
			      void *val, size_t bytes)
{
	struct mt6397_rtc *rtc = priv;
	u32 v;
	int ret;

	ret = regmap_read(rtc->regmap,
			  rtc->addr_base + MTK_RTC_SPARE_BOOTCOUNT, &v);
	if (ret)
		return ret;

	put_unaligned_le16(v, val);
	return 0;
}

static int mtk_rtc_nvmem_write(void *priv, unsigned int offset,
			       void *val, size_t bytes)
{
	struct mt6397_rtc *rtc = priv;
	int ret;

	/* Share the RTC lock with time/alarm commits touching the same block. */
	mutex_lock(&rtc->lock);
	ret = regmap_write(rtc->regmap,
			   rtc->addr_base + MTK_RTC_SPARE_BOOTCOUNT,
			   get_unaligned_le16(val));
	/*
	 * A bare regmap_write only stages the value; like the time and alarm
	 * setters it must be latched into the always-on RTC with a write
	 * trigger, otherwise the register keeps its previous contents and the
	 * bootcount clear silently no-ops (U-Boot then never sees the reset).
	 */
	if (!ret)
		ret = mtk_rtc_write_trigger(rtc);
	mutex_unlock(&rtc->lock);

	return ret;
}

static int mtk_rtc_nvmem_register(struct mt6397_rtc *rtc)
{
	struct nvmem_config cfg = {
		.name		= "mt6397-rtc-bootcount",
		.id		= NVMEM_DEVID_NONE,
		.type		= NVMEM_TYPE_BATTERY_BACKED,
		.size		= 2,
		.word_size	= 2,
		.stride		= 2,
		.root_only	= true,
		.reg_read	= mtk_rtc_nvmem_read,
		.reg_write	= mtk_rtc_nvmem_write,
		.priv		= rtc,
	};

	return devm_rtc_nvmem_register(rtc->rtc_dev, &cfg);
}

static int mtk_rtc_probe(struct platform_device *pdev)
{
	struct resource *res;
	struct mt6397_chip *mt6397_chip = dev_get_drvdata(pdev->dev.parent);
	struct mt6397_rtc *rtc;
	int ret;

	rtc = devm_kzalloc(&pdev->dev, sizeof(struct mt6397_rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	rtc->addr_base = res->start;

	rtc->data = of_device_get_match_data(&pdev->dev);

	rtc->irq = platform_get_irq(pdev, 0);
	if (rtc->irq < 0)
		return rtc->irq;

	rtc->regmap = mt6397_chip->regmap;
	mutex_init(&rtc->lock);

	platform_set_drvdata(pdev, rtc);

	rtc->rtc_dev = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(rtc->rtc_dev))
		return PTR_ERR(rtc->rtc_dev);

	ret = devm_request_threaded_irq(&pdev->dev, rtc->irq, NULL,
					mtk_rtc_irq_handler_thread,
					IRQF_ONESHOT | IRQF_TRIGGER_HIGH,
					"mt6397-rtc", rtc);

	if (ret) {
		dev_err(&pdev->dev, "Failed to request alarm IRQ: %d: %d\n",
			rtc->irq, ret);
		return ret;
	}

	device_init_wakeup(&pdev->dev, true);

	rtc->rtc_dev->ops = rtc->data->cali ? &mtk_rtc_cali_ops : &mtk_rtc_ops;
	rtc->rtc_dev->range_min = RTC_TIMESTAMP_BEGIN_1900;
	rtc->rtc_dev->range_max = mktime64(2027, 12, 31, 23, 59, 59);
	rtc->rtc_dev->start_secs = mktime64(1968, 1, 2, 0, 0, 0);
	rtc->rtc_dev->set_start_time = true;

	/* A reboot-mode failure must not take down the RTC. */
	ret = mtk_rtc_reboot_mode_register(rtc, &pdev->dev);
	if (ret)
		dev_warn(&pdev->dev, "failed to register reboot mode: %d\n", ret);

	/* Likewise the bootcount nvmem: best-effort, never fatal. */
	ret = mtk_rtc_nvmem_register(rtc);
	if (ret)
		dev_warn(&pdev->dev, "failed to register bootcount nvmem: %d\n",
			 ret);

	return devm_rtc_register_device(rtc->rtc_dev);
}

#ifdef CONFIG_PM_SLEEP
static int mt6397_rtc_suspend(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(rtc->irq);

	return 0;
}

static int mt6397_rtc_resume(struct device *dev)
{
	struct mt6397_rtc *rtc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(rtc->irq);

	return 0;
}
#endif

static SIMPLE_DEV_PM_OPS(mt6397_pm_ops, mt6397_rtc_suspend,
			mt6397_rtc_resume);

static const struct mtk_rtc_data mt6351_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6397,
	.cali = RTC_CALI_MT6351,
};

static const struct mtk_rtc_data mt6358_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6358,
};

static const struct mtk_rtc_data mt6397_rtc_data = {
	.wrtgr = RTC_WRTGR_MT6397,
};

static const struct of_device_id mt6397_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6323-rtc", .data = &mt6397_rtc_data },
	{ .compatible = "mediatek,mt6351-rtc", .data = &mt6351_rtc_data },
	{ .compatible = "mediatek,mt6357-rtc", .data = &mt6358_rtc_data },
	{ .compatible = "mediatek,mt6358-rtc", .data = &mt6358_rtc_data },
	{ .compatible = "mediatek,mt6397-rtc", .data = &mt6397_rtc_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6397_rtc_of_match);

static struct platform_driver mtk_rtc_driver = {
	.driver = {
		.name = "mt6397-rtc",
		.of_match_table = mt6397_rtc_of_match,
		.pm = &mt6397_pm_ops,
	},
	.probe	= mtk_rtc_probe,
};

module_platform_driver(mtk_rtc_driver);

MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Tianping Fang <tianping.fang@mediatek.com>");
MODULE_DESCRIPTION("RTC Driver for MediaTek MT6397 PMIC");
