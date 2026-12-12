// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB-C HDMI lane switch of the Planet Computers Gemini PDA
 *
 * The HDMI transmitter output reaches the high-speed pins of the right USB-C
 * receptacle through a GPIO-controlled analog switch. The HDMI accessory does
 * not negotiate an alternate mode: the vendor firmware routes the lanes to
 * HDMI when a partner attaches while the accessory detect line is high, with
 * the select line following the CC orientation, and keeps the VBUS load
 * switch off in that mode; for any other partner that is given VBUS it
 * leaves the lanes alone and turns the load switch on.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/typec_mux.h>

/*
 * Detect edge debounce, in software: MediaTek EINTs debounce only level
 * interrupts. 256 ms is the stock debounce of the Type-C attach EINT
 * (GPIO64), whose handler samples the detect line in the vendor flow.
 */
#define GEMINI_HDMI_DETECT_DEBOUNCE_MS	256

struct gemini_hdmi_switch {
	struct device *dev;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *select_gpio;
	struct gpio_desc *detect_gpio;
	struct regulator *vbus;
	struct regulator *vbus_switch;
	struct typec_switch_dev *sw;
	struct mutex lock; /* protects everything below */
	enum typec_orientation orientation;
	bool hdmi;
	bool enabled;
	bool swapped;
	bool vbus_switch_on;
	bool removed;
};

static int gemini_hdmi_switch_update(struct gemini_hdmi_switch *hs)
{
	bool attached = hs->orientation != TYPEC_ORIENTATION_NONE;
	bool enabled, swapped, vbus_switch_on;
	int ret;

	lockdep_assert_held(&hs->lock);

	/*
	 * The detect line is sampled when the partner attaches (after the
	 * Type-C controller has turned VBUS on) and again on each rising
	 * edge. Once the accessory has been seen, HDMI mode holds until the
	 * detach, as in the vendor flow, which samples it only once.
	 */
	if (!attached) {
		hs->hdmi = false;
	} else if (!hs->hdmi) {
		ret = gpiod_get_value_cansleep(hs->detect_gpio);
		if (ret < 0)
			return ret;
		hs->hdmi = ret;
	}

	enabled = hs->hdmi;
	swapped = enabled && hs->orientation == TYPEC_ORIENTATION_REVERSE;
	vbus_switch_on = attached && !hs->hdmi && regulator_is_enabled(hs->vbus) > 0;

	if (hs->vbus_switch_on && !vbus_switch_on) {
		ret = regulator_disable(hs->vbus_switch);
		if (ret)
			return ret;
		hs->vbus_switch_on = false;
	}

	if (enabled != hs->enabled || swapped != hs->swapped) {
		/* Never pass the lanes through while the select line moves. */
		if (hs->enabled)
			gpiod_set_value_cansleep(hs->enable_gpio, 0);
		gpiod_set_value_cansleep(hs->select_gpio, swapped);
		if (enabled)
			gpiod_set_value_cansleep(hs->enable_gpio, 1);

		hs->enabled = enabled;
		hs->swapped = swapped;
	}

	if (!hs->vbus_switch_on && vbus_switch_on) {
		ret = regulator_enable(hs->vbus_switch);
		if (ret)
			return ret;
		hs->vbus_switch_on = true;
	}

	return 0;
}

static int gemini_hdmi_switch_set(struct typec_switch_dev *sw,
				  enum typec_orientation orientation)
{
	struct gemini_hdmi_switch *hs = typec_switch_get_drvdata(sw);
	int ret = 0;

	mutex_lock(&hs->lock);
	if (!hs->removed) {
		hs->orientation = orientation;
		ret = gemini_hdmi_switch_update(hs);
	}
	mutex_unlock(&hs->lock);

	return ret;
}

static irqreturn_t gemini_hdmi_switch_detect_irq(int irq, void *data)
{
	struct gemini_hdmi_switch *hs = data;
	int ret = 0;

	/* Act only if the line is still high after the debounce time. */
	msleep(GEMINI_HDMI_DETECT_DEBOUNCE_MS);

	mutex_lock(&hs->lock);
	if (!hs->removed)
		ret = gemini_hdmi_switch_update(hs);
	mutex_unlock(&hs->lock);
	if (ret)
		dev_err(hs->dev, "failed to switch on accessory detect: %d\n", ret);

	return IRQ_HANDLED;
}

static int gemini_hdmi_switch_probe(struct platform_device *pdev)
{
	struct typec_switch_desc sw_desc = { };
	struct device *dev = &pdev->dev;
	struct gemini_hdmi_switch *hs;
	int irq, ret;

	hs = devm_kzalloc(dev, sizeof(*hs), GFP_KERNEL);
	if (!hs)
		return -ENOMEM;

	hs->dev = dev;
	ret = devm_mutex_init(dev, &hs->lock);
	if (ret)
		return ret;

	hs->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(hs->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(hs->enable_gpio),
				     "failed to get enable gpio\n");

	hs->select_gpio = devm_gpiod_get(dev, "select", GPIOD_OUT_LOW);
	if (IS_ERR(hs->select_gpio))
		return dev_err_probe(dev, PTR_ERR(hs->select_gpio),
				     "failed to get select gpio\n");

	hs->detect_gpio = devm_gpiod_get(dev, "detect", GPIOD_IN);
	if (IS_ERR(hs->detect_gpio))
		return dev_err_probe(dev, PTR_ERR(hs->detect_gpio),
				     "failed to get detect gpio\n");

	hs->vbus = devm_regulator_get(dev, "vbus");
	if (IS_ERR(hs->vbus))
		return dev_err_probe(dev, PTR_ERR(hs->vbus),
				     "failed to get vbus supply\n");

	hs->vbus_switch = devm_regulator_get(dev, "vbus-switch");
	if (IS_ERR(hs->vbus_switch))
		return dev_err_probe(dev, PTR_ERR(hs->vbus_switch),
				     "failed to get vbus-switch supply\n");

	irq = gpiod_to_irq(hs->detect_gpio);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to get detect irq\n");

	ret = devm_request_threaded_irq(dev, irq, NULL,
					gemini_hdmi_switch_detect_irq,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"gemini-hdmi-detect", hs);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request detect irq\n");

	sw_desc.drvdata = hs;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = gemini_hdmi_switch_set;

	hs->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(hs->sw))
		return dev_err_probe(dev, PTR_ERR(hs->sw),
				     "failed to register typec switch\n");

	platform_set_drvdata(pdev, hs);

	return 0;
}

/* Back to the detached state for good: later callbacks change nothing. */
static void gemini_hdmi_switch_release(struct gemini_hdmi_switch *hs)
{
	mutex_lock(&hs->lock);
	hs->orientation = TYPEC_ORIENTATION_NONE;
	if (gemini_hdmi_switch_update(hs))
		dev_err(hs->dev, "failed to release the switch\n");
	hs->removed = true;
	mutex_unlock(&hs->lock);
}

static void gemini_hdmi_switch_remove(struct platform_device *pdev)
{
	struct gemini_hdmi_switch *hs = platform_get_drvdata(pdev);

	typec_switch_unregister(hs->sw);
	gemini_hdmi_switch_release(hs);
}

/* The Type-C controller turns VBUS off at shutdown without a detach. */
static void gemini_hdmi_switch_shutdown(struct platform_device *pdev)
{
	gemini_hdmi_switch_release(platform_get_drvdata(pdev));
}

static const struct of_device_id gemini_hdmi_switch_of_match[] = {
	{ .compatible = "planet,gemini-hdmi-switch" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_hdmi_switch_of_match);

static struct platform_driver gemini_hdmi_switch_driver = {
	.probe = gemini_hdmi_switch_probe,
	.remove = gemini_hdmi_switch_remove,
	.shutdown = gemini_hdmi_switch_shutdown,
	.driver = {
		.name = "gemini-hdmi-switch",
		.of_match_table = gemini_hdmi_switch_of_match,
	},
};
module_platform_driver(gemini_hdmi_switch_driver);

MODULE_DESCRIPTION("Gemini PDA USB-C HDMI lane switch");
MODULE_LICENSE("GPL");
