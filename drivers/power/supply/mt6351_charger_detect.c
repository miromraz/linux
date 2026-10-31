// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6351 PMIC BC1.2 charger-type detection
 *
 * The MT6351 contains a USB Battery Charging 1.2 detector (the "BC11" block).
 * Its D+/D- sources and comparator reach the USB connector through the BC1.1
 * switch of the SoC USB2 PHY port, which it shares with the USB controller.
 * On a fresh VBUS attach (PMIC CHRDET interrupt) this driver has the PHY lend
 * it D+/D- (phy_notify_state()), runs data contact detection, primary and
 * secondary detection, gives the lines back and reports the result as a USB
 * power supply: the USB type and the input current the port may supply. A
 * charger lists this supply in its "power-supplies".
 *
 * The PHY only lends the lines once the USB controller has powered the port,
 * and not while a host sees the gadget connected; such ports are reported as
 * SDP.
 *
 * The step settings and settle times follow the MediaTek reference sequence
 * for this PMIC (hw_charging_get_charger_type()).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define MT6351_CHR_CON0			0x0f78
#define MT6351_RGS_CHRDET		BIT(5)

#define MT6351_CHR_CON20		0x0fa0
#define MT6351_RG_BC11_BB_CTRL		BIT(0)
#define MT6351_RG_BC11_RST		BIT(1)
#define MT6351_RG_BC11_VSRC_EN		GENMASK(3, 2)
#define MT6351_RGS_BC11_CMP_OUT		BIT(7)

#define MT6351_CHR_CON21		0x0fa2
#define MT6351_RG_BC11_VREF_VTH		GENMASK(1, 0)
#define MT6351_RG_BC11_CMP_EN		GENMASK(3, 2)
#define MT6351_RG_BC11_IPD_EN		GENMASK(5, 4)
#define MT6351_RG_BC11_IPU_EN		GENMASK(7, 6)
#define MT6351_RG_BC11_BIAS_EN		BIT(8)
#define MT6351_BC11_STEP_MASK		GENMASK(7, 0)
#define MT6351_BC11_CON21_MASK		(MT6351_BC11_STEP_MASK | MT6351_RG_BC11_BIAS_EN)

#define MT6351_BC11_INIT_MS		50
#define MT6351_BC11_STEP_MS		80

/* VBUS must be stable this long before an attach or detach is acted on */
#define MT6351_CHRDET_DEBOUNCE_MS	50

/*
 * A charger that drops VBUS in reaction to the detection, or a flaky contact,
 * would otherwise retrigger it forever. A VBUS session that ends within
 * MT6351_BC12_BOUNCE_MS of its attach counts as a bounce; after
 * MT6351_BC12_MAX_BOUNCES bounces in a row, attaches are reported as SDP
 * without detection until VBUS stays away or present for that long.
 */
#define MT6351_BC12_BOUNCE_MS		2000
#define MT6351_BC12_MAX_BOUNCES		3

/* Wait for the USB controller to power the PHY port, for at most 30 s */
#define MT6351_BC12_RETRY_MS		500
#define MT6351_BC12_RETRIES		60

#define MT6351_BC12_SDP_UA		500000
#define MT6351_BC12_CHARGING_PORT_UA	1500000

enum mt6351_bc12_step {
	MT6351_BC12_DCD,
	MT6351_BC12_PRIMARY,
	MT6351_BC12_SECONDARY,
	MT6351_BC12_NUM_STEPS,
};

struct mt6351_bc12_step_cfg {
	u8 vsrc_en;
	u8 con21;
};

static const struct mt6351_bc12_step_cfg mt6351_bc12_steps[] = {
	[MT6351_BC12_DCD] = {
		.con21 = FIELD_PREP_CONST(MT6351_RG_BC11_IPU_EN, 2) |
			 FIELD_PREP_CONST(MT6351_RG_BC11_IPD_EN, 1) |
			 FIELD_PREP_CONST(MT6351_RG_BC11_VREF_VTH, 1) |
			 FIELD_PREP_CONST(MT6351_RG_BC11_CMP_EN, 2),
	},
	[MT6351_BC12_PRIMARY] = {
		.vsrc_en = 2,
		.con21 = FIELD_PREP_CONST(MT6351_RG_BC11_IPD_EN, 1) |
			 FIELD_PREP_CONST(MT6351_RG_BC11_CMP_EN, 1),
	},
	[MT6351_BC12_SECONDARY] = {
		.con21 = FIELD_PREP_CONST(MT6351_RG_BC11_IPU_EN, 2) |
			 FIELD_PREP_CONST(MT6351_RG_BC11_VREF_VTH, 1) |
			 FIELD_PREP_CONST(MT6351_RG_BC11_CMP_EN, 1),
	},
};

struct mt6351_bc12_guard {
	unsigned long attach;	/* jiffies of the last attach */
	unsigned long detach;	/* jiffies of the last detach */
	unsigned int bounces;	/* consecutive short sessions with detection */
	bool detecting;		/* detection runs in the current session */
};

struct mt6351_chrdet {
	struct device *dev;
	struct regmap *regmap;
	struct phy *phy;
	struct regulator *vusb33;
	struct power_supply *psy;
	struct delayed_work work;
	/* Work-only state */
	bool vbus;
	bool pending;		/* detection still to run for this attach */
	unsigned int retries;
	struct mt6351_bc12_guard guard;
	int cmp[MT6351_BC12_NUM_STEPS];
	/* Protects the reported state below */
	struct mutex lock;
	bool online;
	enum power_supply_usb_type type;
};

/*
 * BC1.2 decision tree of the reference sequence. @measure runs one comparator
 * step and returns its output (0 or 1) or a negative error. D+ found without a
 * data contact means a non-standard charger, reported as UNKNOWN. Any error
 * falls back to SDP, the most restrictive port type.
 */
static enum power_supply_usb_type
mt6351_bc12_classify(int (*measure)(void *ctx, enum mt6351_bc12_step step),
		     void *ctx)
{
	int ret;

	ret = measure(ctx, MT6351_BC12_DCD);
	if (ret)
		return ret > 0 ? POWER_SUPPLY_USB_TYPE_UNKNOWN :
				 POWER_SUPPLY_USB_TYPE_SDP;

	ret = measure(ctx, MT6351_BC12_PRIMARY);
	if (ret <= 0)
		return POWER_SUPPLY_USB_TYPE_SDP;

	ret = measure(ctx, MT6351_BC12_SECONDARY);
	if (ret < 0)
		return POWER_SUPPLY_USB_TYPE_SDP;

	return ret ? POWER_SUPPLY_USB_TYPE_DCP : POWER_SUPPLY_USB_TYPE_CDP;
}

/*
 * Called on a debounced VBUS attach. Returns true if BC1.2 detection may run,
 * false while VBUS keeps bouncing.
 */
static bool mt6351_bc12_guard_attach(struct mt6351_bc12_guard *g,
				     unsigned long now)
{
	/* VBUS stayed away long enough for a real unplug: start over */
	if (g->bounces &&
	    time_after_eq(now, g->detach + msecs_to_jiffies(MT6351_BC12_BOUNCE_MS)))
		g->bounces = 0;

	g->attach = now;
	g->detecting = g->bounces < MT6351_BC12_MAX_BOUNCES;

	return g->detecting;
}

/* Called on a debounced VBUS detach that follows an attach */
static void mt6351_bc12_guard_detach(struct mt6351_bc12_guard *g,
				     unsigned long now)
{
	if (time_after_eq(now, g->attach + msecs_to_jiffies(MT6351_BC12_BOUNCE_MS)))
		g->bounces = 0;
	else if (g->detecting)
		g->bounces++;

	g->detach = now;
}

/*
 * Returns true if a detection that failed with @err is to be retried: only
 * while the PHY port is not powered yet (-EAGAIN), MT6351_BC12_RETRIES times.
 */
static bool mt6351_bc12_retry(int err, unsigned int *retries)
{
	return err == -EAGAIN && (*retries)++ < MT6351_BC12_RETRIES;
}

static int mt6351_bc12_current_ua(enum power_supply_usb_type type)
{
	switch (type) {
	case POWER_SUPPLY_USB_TYPE_DCP:
	case POWER_SUPPLY_USB_TYPE_CDP:
		return MT6351_BC12_CHARGING_PORT_UA;
	default:
		return MT6351_BC12_SDP_UA;
	}
}

static int mt6351_bc12_measure(void *ctx, enum mt6351_bc12_step step)
{
	const struct mt6351_bc12_step_cfg *cfg = &mt6351_bc12_steps[step];
	struct mt6351_chrdet *cd = ctx;
	unsigned int val;
	int ret, err;

	ret = regmap_update_bits(cd->regmap, MT6351_CHR_CON20,
				 MT6351_RG_BC11_VSRC_EN,
				 FIELD_PREP(MT6351_RG_BC11_VSRC_EN, cfg->vsrc_en));
	if (!ret)
		ret = regmap_update_bits(cd->regmap, MT6351_CHR_CON21,
					 MT6351_BC11_STEP_MASK, cfg->con21);
	if (!ret) {
		msleep(MT6351_BC11_STEP_MS);
		ret = regmap_read(cd->regmap, MT6351_CHR_CON20, &val);
	}

	/* Back to the idle, bias-only state, also after an error */
	err = regmap_update_bits(cd->regmap, MT6351_CHR_CON21,
				 MT6351_BC11_STEP_MASK, 0);
	if (!ret)
		ret = err;
	err = regmap_update_bits(cd->regmap, MT6351_CHR_CON20,
				 MT6351_RG_BC11_VSRC_EN, 0);
	if (!ret)
		ret = err;
	if (ret)
		return ret;

	cd->cmp[step] = !!(val & MT6351_RGS_BC11_CMP_OUT);
	return cd->cmp[step];
}

static int mt6351_chrdet_bc12(struct mt6351_chrdet *cd,
			      enum power_supply_usb_type *type, bool *retryable)
{
	union phy_notify det_enter = { .usb_state = PHY_USB_CHG_DET_ENTER };
	union phy_notify det_exit = { .usb_state = PHY_USB_CHG_DET_EXIT };
	int ret, err, i;

	*retryable = false;
	for (i = 0; i < MT6351_BC12_NUM_STEPS; i++)
		cd->cmp[i] = -1;

	/*
	 * The PHY is shared with the USB controller and refuses with -EAGAIN
	 * until the controller has powered it, or with -EBUSY while a host
	 * sees the gadget connected.
	 */
	ret = phy_notify_state(cd->phy, det_enter);
	if (ret) {
		*retryable = ret == -EAGAIN;
		return ret;
	}

	/* Keep the PHY supply up even if the controller drops it meanwhile */
	ret = regulator_enable(cd->vusb33);
	if (ret) {
		phy_notify_state(cd->phy, det_exit);
		return ret;
	}

	ret = regmap_update_bits(cd->regmap, MT6351_CHR_CON21,
				 MT6351_BC11_CON21_MASK, MT6351_RG_BC11_BIAS_EN);
	if (!ret)
		ret = regmap_update_bits(cd->regmap, MT6351_CHR_CON20,
					 MT6351_RG_BC11_VSRC_EN |
					 MT6351_RG_BC11_RST |
					 MT6351_RG_BC11_BB_CTRL,
					 MT6351_RG_BC11_RST |
					 MT6351_RG_BC11_BB_CTRL);
	if (!ret) {
		msleep(MT6351_BC11_INIT_MS);
		*type = mt6351_bc12_classify(mt6351_bc12_measure, cd);
	}

	/* Power the detector down and always hand D+/D- back to the PHY */
	err = regmap_update_bits(cd->regmap, MT6351_CHR_CON20,
				 MT6351_RG_BC11_VSRC_EN, 0);
	if (!ret)
		ret = err;
	err = regmap_update_bits(cd->regmap, MT6351_CHR_CON21,
				 MT6351_BC11_CON21_MASK, 0);
	if (!ret)
		ret = err;
	/* Fails if the PHY took the lines back meanwhile: result not valid */
	err = phy_notify_state(cd->phy, det_exit);
	if (!ret)
		ret = err;
	err = regulator_disable(cd->vusb33);
	if (!ret)
		ret = err;

	return ret;
}

static void mt6351_chrdet_report(struct mt6351_chrdet *cd, bool online,
				 enum power_supply_usb_type type)
{
	bool changed;

	mutex_lock(&cd->lock);
	changed = cd->online != online || cd->type != type;
	cd->online = online;
	cd->type = type;
	mutex_unlock(&cd->lock);

	if (changed)
		power_supply_changed(cd->psy);
}

static void mt6351_chrdet_work(struct work_struct *work)
{
	struct mt6351_chrdet *cd = container_of(to_delayed_work(work),
						struct mt6351_chrdet, work);
	enum power_supply_usb_type type = POWER_SUPPLY_USB_TYPE_SDP;
	unsigned long now = jiffies;
	unsigned int con0;
	bool retryable;
	int ret;

	ret = regmap_read(cd->regmap, MT6351_CHR_CON0, &con0);
	if (ret) {
		dev_err(cd->dev, "failed to read VBUS state: %d\n", ret);
		return;
	}

	if (!(con0 & MT6351_RGS_CHRDET)) {
		if (cd->vbus)
			mt6351_bc12_guard_detach(&cd->guard, now);
		cd->vbus = false;
		cd->pending = false;
		mt6351_chrdet_report(cd, false, POWER_SUPPLY_USB_TYPE_UNKNOWN);
		return;
	}

	/*
	 * Detect only on a fresh attach, never again while VBUS stays: the
	 * USB gadget may be enumerated by then, and taking D+/D- would
	 * disconnect it. A VBUS gap shorter than the debounce time is not
	 * seen at all; a longer one means the host dropped the link anyway.
	 */
	if (!cd->vbus) {
		cd->vbus = true;
		cd->retries = 0;

		/* Most restrictive port type until detection completes */
		mt6351_chrdet_report(cd, true, POWER_SUPPLY_USB_TYPE_SDP);

		cd->pending = mt6351_bc12_guard_attach(&cd->guard, now);
		if (!cd->pending)
			dev_warn_ratelimited(cd->dev,
					     "VBUS keeps dropping, skipping BC1.2 detection (SDP)\n");
	}
	if (!cd->pending)
		return;

	ret = mt6351_chrdet_bc12(cd, &type, &retryable);
	if (retryable && mt6351_bc12_retry(ret, &cd->retries)) {
		queue_delayed_work(system_freezable_wq, &cd->work,
				   msecs_to_jiffies(MT6351_BC12_RETRY_MS));
		return;
	}
	cd->pending = false;

	if (ret == -EBUSY) {
		dev_info(cd->dev,
			 "USB gadget connected, skipping BC1.2 detection (SDP)\n");
		type = POWER_SUPPLY_USB_TYPE_SDP;
	} else if (ret) {
		dev_warn(cd->dev, "BC1.2 detection failed (%d), assuming SDP\n",
			 ret);
		type = POWER_SUPPLY_USB_TYPE_SDP;
	} else {
		dev_info(cd->dev, "BC1.2: dcd %d primary %d secondary %d: %s\n",
			 cd->cmp[MT6351_BC12_DCD], cd->cmp[MT6351_BC12_PRIMARY],
			 cd->cmp[MT6351_BC12_SECONDARY],
			 type == POWER_SUPPLY_USB_TYPE_UNKNOWN ? "non-standard" :
			 type == POWER_SUPPLY_USB_TYPE_DCP ? "DCP" :
			 type == POWER_SUPPLY_USB_TYPE_CDP ? "CDP" : "SDP");
	}

	/* A VBUS change during detection re-queues the work via CHRDET */
	mt6351_chrdet_report(cd, true, type);
}

static irqreturn_t mt6351_chrdet_irq(int irq, void *data)
{
	struct mt6351_chrdet *cd = data;

	/* Every edge restarts the debounce time */
	mod_delayed_work(system_freezable_wq, &cd->work,
			 msecs_to_jiffies(MT6351_CHRDET_DEBOUNCE_MS));

	return IRQ_HANDLED;
}

static int mt6351_chrdet_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct mt6351_chrdet *cd = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&cd->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = cd->online;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = cd->type;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = cd->online ? mt6351_bc12_current_ua(cd->type) : 0;
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&cd->lock);

	return ret;
}

static const enum power_supply_property mt6351_chrdet_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc mt6351_chrdet_desc = {
	.name = "mt6351-charger-detector",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = mt6351_chrdet_props,
	.num_properties = ARRAY_SIZE(mt6351_chrdet_props),
	.get_property = mt6351_chrdet_get_property,
};

static int mt6351_chrdet_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *chip = dev_get_drvdata(dev->parent);
	struct power_supply_config psy_cfg = {};
	struct mt6351_chrdet *cd;
	int irq, ret;

	cd = devm_kzalloc_obj(dev, *cd);
	if (!cd)
		return -ENOMEM;

	cd->dev = dev;
	cd->regmap = chip->regmap;
	cd->type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	ret = devm_mutex_init(dev, &cd->lock);
	if (ret)
		return ret;

	irq = platform_get_irq_byname(pdev, "chrdet");
	if (irq < 0)
		return irq;

	cd->phy = devm_of_phy_get_by_index(dev, dev->of_node, 0);
	if (IS_ERR(cd->phy))
		return dev_err_probe(dev, PTR_ERR(cd->phy), "getting USB2 PHY\n");

	cd->vusb33 = devm_regulator_get(dev, "vusb33");
	if (IS_ERR(cd->vusb33))
		return dev_err_probe(dev, PTR_ERR(cd->vusb33),
				     "getting vusb33 supply\n");

	psy_cfg.drv_data = cd;
	psy_cfg.fwnode = dev_fwnode(dev);
	cd->psy = devm_power_supply_register(dev, &mt6351_chrdet_desc, &psy_cfg);
	if (IS_ERR(cd->psy))
		return dev_err_probe(dev, PTR_ERR(cd->psy),
				     "registering power supply\n");

	/* Cancelled before the supply is unregistered and the PHY put */
	ret = devm_delayed_work_autocancel(dev, &cd->work, mt6351_chrdet_work);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6351_chrdet_irq,
					IRQF_ONESHOT, "mt6351-chrdet", cd);
	if (ret)
		return dev_err_probe(dev, ret, "requesting CHRDET IRQ\n");

	/*
	 * VBUS may already be present. The detection then waits for the USB
	 * controller to power the PHY port, and is skipped if a host already
	 * sees a gadget.
	 */
	queue_delayed_work(system_freezable_wq, &cd->work, 0);

	return 0;
}

static const struct of_device_id mt6351_chrdet_of_match[] = {
	{ .compatible = "mediatek,mt6351-charger-detector" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6351_chrdet_of_match);

static struct platform_driver mt6351_chrdet_driver = {
	.probe = mt6351_chrdet_probe,
	.driver = {
		.name = "mt6351-charger-detector",
		.of_match_table = mt6351_chrdet_of_match,
	},
};
module_platform_driver(mt6351_chrdet_driver);

#if IS_ENABLED(CONFIG_CHARGER_MT6351_DETECT_KUNIT_TEST)
#include "mt6351_charger_detect_test.c"
#endif

MODULE_DESCRIPTION("MediaTek MT6351 PMIC BC1.2 charger-type detection");
MODULE_LICENSE("GPL");
