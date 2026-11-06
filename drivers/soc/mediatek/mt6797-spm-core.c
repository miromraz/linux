// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 System Power Manager (SPM)
 *
 * The SPM is an always-on block at 0x10006000 whose PCM microcontroller runs
 * a firmware program that sequences the system low-power states (suspend,
 * deep idle, SODI). Its registers are shared with the power domain
 * controller through the parent syscon.
 *
 * For now the driver only requests and validates the suspend PCM program.
 */

#include <linux/firmware.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "mt6797-spm-pcm.h"

#define MT6797_SPM_FW_SUSPEND		"mediatek/mt6797/pcm_suspend.bin"

struct mt6797_spm {
	struct device *dev;
	struct regmap *regmap;
};

static int mt6797_spm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_pcm_image image;
	const struct firmware *fw;
	struct mt6797_spm *spm;
	unsigned int i;
	int ret;

	spm = devm_kzalloc(dev, sizeof(*spm), GFP_KERNEL);
	if (!spm)
		return -ENOMEM;
	spm->dev = dev;

	spm->regmap = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(spm->regmap))
		return dev_err_probe(dev, PTR_ERR(spm->regmap),
				     "failed to get the SPM syscon\n");

	ret = request_firmware(&fw, MT6797_SPM_FW_SUSPEND, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load %s\n",
				     MT6797_SPM_FW_SUSPEND);

	ret = mt6797_pcm_parse(fw->data, fw->size, &image);
	if (ret) {
		dev_err(dev, "invalid PCM firmware %s\n", MT6797_SPM_FW_SUSPEND);
		goto out;
	}

	dev_info(dev, "%s: %s, %u words, session %u, replace %u, secondary %u\n",
		 MT6797_SPM_FW_SUSPEND, image.version, image.code_words,
		 image.session, image.replace, image.secondary);
	for (i = 0; i < MT6797_PCM_VECTOR_COUNT; i++)
		dev_dbg(dev, "event vector %u: %#010x\n", i, image.vectors[i]);

out:
	release_firmware(fw);
	return ret;
}

static const struct of_device_id mt6797_spm_of_match[] = {
	{ .compatible = "mediatek,mt6797-spm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6797_spm_of_match);

static struct platform_driver mt6797_spm_driver = {
	.probe = mt6797_spm_probe,
	.driver = {
		.name = "mt6797-spm",
		.of_match_table = mt6797_spm_of_match,
	},
};
module_platform_driver(mt6797_spm_driver);

MODULE_FIRMWARE(MT6797_SPM_FW_SUSPEND);
MODULE_DESCRIPTION("MediaTek MT6797 System Power Manager driver");
MODULE_LICENSE("GPL");
