// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6351 low battery comparator.
 *
 * The AUXADC of the PMIC samples the battery voltage by itself and raises an
 * interrupt when it leaves a window. Below the low threshold all CPUs are
 * limited to their lowest frequency, so that a weak battery does not pull the
 * system rail into the brown-out reset. The limit is removed once the voltage
 * is back above the high threshold.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_qos.h>
#include <linux/regmap.h>

/* Register names and layout are those of the vendor kernel. */
#define MT6351_AUXADC_LBAT0		0x0eca
#define MT6351_AUXADC_LBAT1		0x0ecc
#define MT6351_AUXADC_LBAT2		0x0ece
#define MT6351_AUXADC_LBAT3		0x0ed0	/* high threshold */
#define MT6351_AUXADC_LBAT4		0x0ed2	/* low threshold */
#define MT6351_LBAT_DEBT_MAX		GENMASK(7, 0)
#define MT6351_LBAT_DEBT_MIN		GENMASK(15, 8)
#define MT6351_LBAT_IRQ_EN		BIT(12)
#define MT6351_LBAT_EN			BIT(13)

/*
 * Consecutive samples needed to trip, and the sampling period. The vendor uses
 * 0 and 1. The unit of the period is not documented.
 */
#define MT6351_LBAT_DEBOUNCE		3
#define MT6351_LBAT_PERIOD		10

/* The 12 bit comparator has the same full scale as the battery ADC channel. */
#define MT6351_LBAT_FULL_MV		5400
#define MT6351_LBAT_MAX_CODE		GENMASK(11, 0)

/* The thresholds of the vendor kernel. */
#define MT6351_LBAT_LOW_MV		3250
#define MT6351_LBAT_HIGH_MV		3400

struct mt6351_lbat_policy {
	struct freq_qos_request req;
	s32 floor_khz;
};

struct mt6351_lbat {
	struct device *dev;
	struct device *hwmon;
	struct regmap *regmap;
	struct iio_channel *vbat;
	struct notifier_block policy_nb;
	struct mutex lock; /* protects everything below */
	struct mt6351_lbat_policy *policies; /* indexed by first related CPU */
	long low_mv;
	long high_mv;
	bool throttled;
	bool suspended;
};

/* host-test: begin */
static unsigned int mt6351_lbat_code(long mv)
{
	return min_t(long, mv * (MT6351_LBAT_MAX_CODE + 1) / MT6351_LBAT_FULL_MV,
		     MT6351_LBAT_MAX_CODE);
}

/*
 * Only one comparator runs at a time: the low one while the CPUs run freely,
 * the high one while they are throttled. An enabled comparator keeps firing for
 * as long as the voltage is beyond its threshold.
 */
static void mt6351_lbat_arm(struct mt6351_lbat *lbat)
{
	unsigned int low = mt6351_lbat_code(lbat->low_mv);
	unsigned int high = mt6351_lbat_code(lbat->high_mv);

	/* Disabling both first restarts the debounce count, as the vendor does. */
	regmap_write(lbat->regmap, MT6351_AUXADC_LBAT3, high);
	regmap_write(lbat->regmap, MT6351_AUXADC_LBAT4, low);
	if (lbat->suspended)
		return;

	usleep_range(1000, 2000);
	if (lbat->throttled)
		regmap_write(lbat->regmap, MT6351_AUXADC_LBAT3,
			     high | MT6351_LBAT_EN | MT6351_LBAT_IRQ_EN);
	else
		regmap_write(lbat->regmap, MT6351_AUXADC_LBAT4,
			     low | MT6351_LBAT_EN | MT6351_LBAT_IRQ_EN);
}

/* host-test: end */

static s32 mt6351_lbat_limit(struct mt6351_lbat *lbat, unsigned int cpu)
{
	return lbat->throttled ? lbat->policies[cpu].floor_khz :
				 FREQ_QOS_MAX_DEFAULT_VALUE;
}

/* host-test: begin */
static void mt6351_lbat_set(struct mt6351_lbat *lbat, bool throttled)
{
	unsigned int cpu;

	guard(mutex)(&lbat->lock);

	/* A stale interrupt of the comparator that is now off. */
	if (lbat->throttled == throttled || lbat->suspended)
		return;

	lbat->throttled = throttled;
	for_each_possible_cpu(cpu)
		if (freq_qos_request_active(&lbat->policies[cpu].req))
			freq_qos_update_request(&lbat->policies[cpu].req,
						mt6351_lbat_limit(lbat, cpu));
	mt6351_lbat_arm(lbat);

	dev_warn_ratelimited(lbat->dev, "battery voltage %s, CPUs %s\n",
			     throttled ? "low" : "recovered",
			     throttled ? "throttled" : "released");
	if (lbat->hwmon)
		hwmon_notify_event(lbat->hwmon, hwmon_in, hwmon_in_min_alarm, 0);
}

static irqreturn_t mt6351_lbat_low_irq(int irq, void *data)
{
	mt6351_lbat_set(data, true);
	return IRQ_HANDLED;
}

static irqreturn_t mt6351_lbat_high_irq(int irq, void *data)
{
	mt6351_lbat_set(data, false);
	return IRQ_HANDLED;
}

/* host-test: end */

static void mt6351_lbat_add_policy(struct mt6351_lbat *lbat,
				   struct cpufreq_policy *policy)
{
	unsigned int cpu = cpumask_first(policy->related_cpus);
	struct mt6351_lbat_policy *p = &lbat->policies[cpu];
	int ret;

	guard(mutex)(&lbat->lock);

	if (freq_qos_request_active(&p->req))
		return;

	p->floor_khz = policy->cpuinfo.min_freq;
	ret = freq_qos_add_request(&policy->constraints, &p->req, FREQ_QOS_MAX,
				   mt6351_lbat_limit(lbat, cpu));
	if (ret < 0)
		dev_err(lbat->dev, "cannot limit CPU%u: %d\n", cpu, ret);
}

static void mt6351_lbat_remove_policy(struct mt6351_lbat *lbat,
				      unsigned int cpu)
{
	guard(mutex)(&lbat->lock);

	if (freq_qos_request_active(&lbat->policies[cpu].req))
		freq_qos_remove_request(&lbat->policies[cpu].req);
}

static int mt6351_lbat_policy_notify(struct notifier_block *nb,
				     unsigned long event, void *data)
{
	struct mt6351_lbat *lbat = container_of(nb, struct mt6351_lbat, policy_nb);
	struct cpufreq_policy *policy = data;

	if (event == CPUFREQ_CREATE_POLICY)
		mt6351_lbat_add_policy(lbat, policy);
	else if (event == CPUFREQ_REMOVE_POLICY)
		mt6351_lbat_remove_policy(lbat,
					  cpumask_first(policy->related_cpus));

	return NOTIFY_OK;
}

static umode_t mt6351_lbat_is_visible(const void *data,
				      enum hwmon_sensor_types type, u32 attr,
				      int channel)
{
	return attr == hwmon_in_min || attr == hwmon_in_max ? 0644 : 0444;
}

static int mt6351_lbat_read(struct device *dev, enum hwmon_sensor_types type,
			    u32 attr, int channel, long *val)
{
	struct mt6351_lbat *lbat = dev_get_drvdata(dev);
	int ret, mv;

	switch (attr) {
	case hwmon_in_input:
		ret = iio_read_channel_processed(lbat->vbat, &mv);
		if (ret < 0)
			return ret;
		*val = mv;
		return 0;
	case hwmon_in_min:
		*val = lbat->low_mv;
		return 0;
	case hwmon_in_max:
		*val = lbat->high_mv;
		return 0;
	case hwmon_in_min_alarm:
		*val = lbat->throttled;
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

static int mt6351_lbat_write(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long val)
{
	struct mt6351_lbat *lbat = dev_get_drvdata(dev);

	val = clamp_val(val, 0, MT6351_LBAT_FULL_MV - 1);

	guard(mutex)(&lbat->lock);

	/* Without a window the two interrupts would chase each other. */
	switch (attr) {
	case hwmon_in_min:
		if (val >= lbat->high_mv)
			return -EINVAL;
		lbat->low_mv = val;
		break;
	case hwmon_in_max:
		if (val <= lbat->low_mv)
			return -EINVAL;
		lbat->high_mv = val;
		break;
	default:
		return -EOPNOTSUPP;
	}
	mt6351_lbat_arm(lbat);

	return 0;
}

static const struct hwmon_channel_info * const mt6351_lbat_info[] = {
	HWMON_CHANNEL_INFO(in, HWMON_I_INPUT | HWMON_I_MIN | HWMON_I_MAX |
			       HWMON_I_MIN_ALARM),
	NULL
};

static const struct hwmon_ops mt6351_lbat_hwmon_ops = {
	.is_visible = mt6351_lbat_is_visible,
	.read = mt6351_lbat_read,
	.write = mt6351_lbat_write,
};

static const struct hwmon_chip_info mt6351_lbat_chip_info = {
	.ops = &mt6351_lbat_hwmon_ops,
	.info = mt6351_lbat_info,
};

static void mt6351_lbat_stop(void *data)
{
	struct mt6351_lbat *lbat = data;
	unsigned int cpu;

	scoped_guard(mutex, &lbat->lock) {
		lbat->suspended = true;
		mt6351_lbat_arm(lbat);
	}
	cpufreq_unregister_notifier(&lbat->policy_nb, CPUFREQ_POLICY_NOTIFIER);
	for_each_possible_cpu(cpu)
		mt6351_lbat_remove_policy(lbat, cpu);
}

static int mt6351_lbat_request_irq(struct platform_device *pdev,
				   const char *name, irq_handler_t handler)
{
	struct mt6351_lbat *lbat = platform_get_drvdata(pdev);
	int irq = platform_get_irq_byname(pdev, name);

	if (irq < 0)
		return irq;

	return devm_request_threaded_irq(&pdev->dev, irq, NULL, handler,
					 IRQF_ONESHOT, dev_name(&pdev->dev),
					 lbat);
}

static int mt6351_lbat_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6351_lbat *lbat;
	unsigned int cpu;
	int ret;

	lbat = devm_kzalloc(dev, sizeof(*lbat), GFP_KERNEL);
	if (!lbat)
		return -ENOMEM;

	lbat->dev = dev;
	lbat->low_mv = MT6351_LBAT_LOW_MV;
	lbat->high_mv = MT6351_LBAT_HIGH_MV;
	platform_set_drvdata(pdev, lbat);

	lbat->regmap = dev_get_regmap(dev->parent->parent, NULL);
	if (!lbat->regmap)
		return -ENODEV;

	/*
	 * Also orders this probe after the one of the AUXADC, which resets the
	 * whole block, comparator included.
	 */
	lbat->vbat = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(lbat->vbat))
		return dev_err_probe(dev, PTR_ERR(lbat->vbat),
				     "cannot get the battery channel\n");

	lbat->policies = devm_kcalloc(dev, nr_cpu_ids, sizeof(*lbat->policies),
				      GFP_KERNEL);
	if (!lbat->policies)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &lbat->lock);
	if (ret)
		return ret;

	ret = regmap_write(lbat->regmap, MT6351_AUXADC_LBAT0,
			   FIELD_PREP(MT6351_LBAT_DEBT_MIN, MT6351_LBAT_DEBOUNCE) |
			   FIELD_PREP(MT6351_LBAT_DEBT_MAX, MT6351_LBAT_DEBOUNCE));
	if (ret)
		return ret;
	regmap_write(lbat->regmap, MT6351_AUXADC_LBAT1, MT6351_LBAT_PERIOD);
	regmap_write(lbat->regmap, MT6351_AUXADC_LBAT2, 0);
	/* The comparators may still be running from before a warm reset. */
	regmap_write(lbat->regmap, MT6351_AUXADC_LBAT3, 0);
	regmap_write(lbat->regmap, MT6351_AUXADC_LBAT4, 0);

	lbat->policy_nb.notifier_call = mt6351_lbat_policy_notify;
	ret = cpufreq_register_notifier(&lbat->policy_nb,
					CPUFREQ_POLICY_NOTIFIER);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, mt6351_lbat_stop, lbat);
	if (ret)
		return ret;

	/* The notifier does not replay the policies that already exist. */
	for_each_possible_cpu(cpu) {
		struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

		if (!policy)
			continue;
		mt6351_lbat_add_policy(lbat, policy);
		cpufreq_cpu_put(policy);
	}

	lbat->hwmon = devm_hwmon_device_register_with_info(dev, "mt6351_lbat",
							   lbat,
							   &mt6351_lbat_chip_info,
							   NULL);
	if (IS_ERR(lbat->hwmon))
		return PTR_ERR(lbat->hwmon);

	/* After the hwmon device, so that they are freed before it goes away. */
	ret = mt6351_lbat_request_irq(pdev, "bat-low", mt6351_lbat_low_irq);
	if (ret)
		return ret;

	ret = mt6351_lbat_request_irq(pdev, "bat-high", mt6351_lbat_high_irq);
	if (ret)
		return ret;

	guard(mutex)(&lbat->lock);
	mt6351_lbat_arm(lbat);

	return 0;
}

static int mt6351_lbat_suspend(struct device *dev)
{
	struct mt6351_lbat *lbat = dev_get_drvdata(dev);

	/* No CPU load to limit while asleep, and no reason to be woken. */
	guard(mutex)(&lbat->lock);
	lbat->suspended = true;
	mt6351_lbat_arm(lbat);

	return 0;
}

static int mt6351_lbat_resume(struct device *dev)
{
	struct mt6351_lbat *lbat = dev_get_drvdata(dev);

	/* The armed comparator reports a change that happened during sleep. */
	guard(mutex)(&lbat->lock);
	lbat->suspended = false;
	mt6351_lbat_arm(lbat);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6351_lbat_pm, mt6351_lbat_suspend,
				mt6351_lbat_resume);

static const struct of_device_id mt6351_lbat_of_match[] = {
	{ .compatible = "mediatek,mt6351-lbat" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6351_lbat_of_match);

static struct platform_driver mt6351_lbat_driver = {
	.probe = mt6351_lbat_probe,
	.driver = {
		.name = "mt6351-lbat",
		.of_match_table = mt6351_lbat_of_match,
		.pm = pm_sleep_ptr(&mt6351_lbat_pm),
	},
};
module_platform_driver(mt6351_lbat_driver);

MODULE_DESCRIPTION("MediaTek MT6351 low battery CPU throttling");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
