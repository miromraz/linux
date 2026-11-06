// SPDX-License-Identifier: GPL-2.0-only
/*
 * USB-C HDMI lane switch of the Planet Computers Gemini PDA
 *
 * The HDMI transmitter output reaches the high-speed pins of the right USB-C
 * receptacle through a GPIO-controlled analog switch. The HDMI accessory does
 * not negotiate an alternate mode: the vendor firmware routes the lanes to
 * HDMI when a partner attaches while the accessory detect line is high, with
 * the select line following the CC orientation.
 */

#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/usb/typec_mux.h>

struct gemini_hdmi_switch {
	struct gpio_desc *enable_gpio;
	struct gpio_desc *select_gpio;
	struct gpio_desc *detect_gpio;
	struct typec_switch_dev *sw;
	struct mutex lock; /* protects enabled and swapped */
	bool enabled;
	bool swapped;
};

static int gemini_hdmi_switch_set(struct typec_switch_dev *sw,
				  enum typec_orientation orientation)
{
	struct gemini_hdmi_switch *hs = typec_switch_get_drvdata(sw);
	bool enabled = false;
	bool swapped;
	int ret = 0;

	mutex_lock(&hs->lock);

	/*
	 * The detect line is sampled on every orientation update, so an
	 * accessory that asserts it after the attach is picked up at the
	 * next Type-C status change.
	 */
	if (orientation != TYPEC_ORIENTATION_NONE) {
		ret = gpiod_get_value_cansleep(hs->detect_gpio);
		if (ret < 0)
			goto out;
		enabled = ret;
		ret = 0;
	}
	swapped = enabled && orientation == TYPEC_ORIENTATION_REVERSE;

	if (enabled == hs->enabled && swapped == hs->swapped)
		goto out;

	/* Never pass the lanes through while the select line moves. */
	if (hs->enabled)
		gpiod_set_value_cansleep(hs->enable_gpio, 0);
	gpiod_set_value_cansleep(hs->select_gpio, swapped);
	if (enabled)
		gpiod_set_value_cansleep(hs->enable_gpio, 1);

	hs->enabled = enabled;
	hs->swapped = swapped;
out:
	mutex_unlock(&hs->lock);

	return ret;
}

static int gemini_hdmi_switch_probe(struct platform_device *pdev)
{
	struct typec_switch_desc sw_desc = { };
	struct device *dev = &pdev->dev;
	struct gemini_hdmi_switch *hs;
	int ret;

	hs = devm_kzalloc(dev, sizeof(*hs), GFP_KERNEL);
	if (!hs)
		return -ENOMEM;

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

static void gemini_hdmi_switch_remove(struct platform_device *pdev)
{
	struct gemini_hdmi_switch *hs = platform_get_drvdata(pdev);

	typec_switch_unregister(hs->sw);
	gpiod_set_value_cansleep(hs->enable_gpio, 0);
}

static const struct of_device_id gemini_hdmi_switch_of_match[] = {
	{ .compatible = "planet,gemini-hdmi-switch" },
	{ }
};
MODULE_DEVICE_TABLE(of, gemini_hdmi_switch_of_match);

static struct platform_driver gemini_hdmi_switch_driver = {
	.probe = gemini_hdmi_switch_probe,
	.remove = gemini_hdmi_switch_remove,
	.driver = {
		.name = "gemini-hdmi-switch",
		.of_match_table = gemini_hdmi_switch_of_match,
	},
};
module_platform_driver(gemini_hdmi_switch_driver);

MODULE_DESCRIPTION("Gemini PDA USB-C HDMI lane switch");
MODULE_LICENSE("GPL");
