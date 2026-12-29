// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCN3988 speech. Register sequence from Samsung btfm_slim_wcn3990.c
 * (The Linux Foundation). Two-device design inspired by Dylan Van Assche's
 * WCN3990 draft, sdm845-mainline/linux merge request 99.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define WCN_REV_MSB	0x801
#define WCN_REV_LSB	0x802
#define WCN_RX_CFG	0x840
#define WCN_TX_CFG	0x850
#define WCN_TX_MULTI	0x900
#define WCN_RX_MULTI	0x980
#define WCN_TX_RECOVERY	0x9f0
#define WCN_RX_CH	157
#define WCN_TX_CH	161

struct wcn3988 {
	struct slim_device *data;
	struct slim_device *ifc;
	struct slim_stream_runtime *stream[2];
};

static int wcn_map(const struct snd_soc_dai *dai, unsigned int *ntx,
		   unsigned int *tx, unsigned int *nrx, unsigned int *rx)
{
	*ntx = 1;
	*nrx = 1;
	*tx = WCN_TX_CH;
	*rx = WCN_RX_CH;
	return 0;
}

static int wcn_free(struct snd_pcm_substream *sub, struct snd_soc_dai *dai)
{
	struct wcn3988 *wcn = snd_soc_dai_get_drvdata(dai);
	struct slim_stream_runtime *rt = wcn->stream[sub->stream];
	int ret, err;

	if (!rt)
		return 0;

	ret = slim_writeb(wcn->ifc, sub->stream ? WCN_TX_CFG : WCN_RX_CFG, 0);
	err = slim_stream_disable(rt);
	slim_stream_unprepare(rt);
	slim_stream_free(rt);
	wcn->stream[sub->stream] = NULL;
	return ret ?: err;
}

static int wcn_params(struct snd_pcm_substream *sub, struct snd_pcm_hw_params *params,
		      struct snd_soc_dai *dai)
{
	struct wcn3988 *wcn = snd_soc_dai_get_drvdata(dai);
	bool rx = sub->stream == SNDRV_PCM_STREAM_PLAYBACK;
	unsigned int channel = rx ? WCN_RX_CH : WCN_TX_CH;
	struct slim_stream_config cfg = {
		.rate = params_rate(params),
		.bps = 16,
		.ch_count = 1,
		.chs = &channel,
		.port_mask = rx ? BIT(16) : BIT(0),
		.direction = sub->stream,
	};
	struct slim_stream_runtime *rt;
	int ret;

	if (wcn->stream[sub->stream])
		return -EBUSY;

	ret = slim_get_logical_addr(wcn->data);
	if (ret)
		return ret;
	ret = slim_get_logical_addr(wcn->ifc);
	if (ret)
		return ret;

	rt = slim_stream_allocate(wcn->data, rx ? "sco-rx" : "sco-tx");
	if (IS_ERR(rt))
		return PTR_ERR(rt);

	ret = slim_writeb(wcn->ifc, rx ? WCN_RX_MULTI : WCN_TX_MULTI, 1);
	if (ret)
		goto free;
	if (!rx) {
		ret = slim_writeb(wcn->ifc, WCN_TX_RECOVERY, 3);
		if (ret)
			goto free;
	}

	/* Enable with RX watermark 11 or TX watermark 1. */
	ret = slim_writeb(wcn->ifc, rx ? WCN_RX_CFG : WCN_TX_CFG, rx ? 0x17 : 3);
	if (ret)
		goto disable;
	ret = slim_stream_prepare(rt, &cfg);
	if (ret)
		goto disable;
	ret = slim_stream_enable(rt);
	if (ret) {
		slim_stream_unprepare(rt);
		goto disable;
	}

	wcn->stream[sub->stream] = rt;
	dev_info(dai->dev, "WCN speech port %u enabled at %u Hz\n", rx ? 16 : 0, cfg.rate);
	return 0;

disable:
	slim_writeb(wcn->ifc, rx ? WCN_RX_CFG : WCN_TX_CFG, 0);
free:
	slim_stream_free(rt);
	return ret;
}

static const struct snd_soc_dai_ops wcn_ops = {
	.get_channel_map = wcn_map,
	.hw_params = wcn_params,
	.hw_free = wcn_free,
};

static struct snd_soc_dai_driver wcn_dai = {
	.name = "wcn3988-sco",
	.playback = {
		.stream_name = "SCO Playback",
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
		.channels_min = 1,
		.channels_max = 1,
	},
	.capture = {
		.stream_name = "SCO Capture",
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
		.channels_min = 1,
		.channels_max = 1,
	},
	.symmetric_rate = 1,
	.ops = &wcn_ops,
};

static const struct snd_soc_dapm_widget wcn_widgets[] = {
	SND_SOC_DAPM_INPUT("SCO In"),
	SND_SOC_DAPM_OUTPUT("SCO Out"),
};

static const struct snd_soc_dapm_route wcn_routes[] = {
	{ "SCO Out", NULL, "SCO Playback" },
	{ "SCO Capture", NULL, "SCO In" },
};

static const struct snd_soc_component_driver wcn_component = {
	.dapm_widgets = wcn_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcn_widgets),
	.dapm_routes = wcn_routes,
	.num_dapm_routes = ARRAY_SIZE(wcn_routes),
};

static void wcn_put(void *ptr)
{
	put_device(ptr);
}

static int wcn_enumerate(struct wcn3988 *wcn)
{
	struct slim_device *sl = wcn->data;
	struct device *dev = &sl->dev;
	unsigned long end = jiffies + 15 * HZ;
	int data, ifc, major, minor;
	int attempt = 0;

	/* Match Samsung's initial 20 ms retries, then sample once a second. */
	do {
		data = slim_get_logical_addr(sl);
		ifc = slim_get_logical_addr(wcn->ifc);
		dev_info(dev, "WCN poll %d data=%d interface=%d\n", ++attempt, data, ifc);
		if (!data && !ifc)
			break;
		if ((data && data != -ENXIO) || (ifc && ifc != -ENXIO) ||
		    time_after_eq(jiffies, end))
			return dev_err_probe(dev, data ?: ifc, "WCN address lookup\n");
		msleep(attempt <= 5 ? 20 : 1000);
	} while (1);

	major = slim_readb(wcn->ifc, WCN_REV_MSB);
	if (major < 0)
		return dev_err_probe(dev, major, "WCN revision MSB\n");
	minor = slim_readb(wcn->ifc, WCN_REV_LSB);
	if (minor < 0)
		return dev_err_probe(dev, minor, "WCN revision LSB\n");
	dev_info(dev, "WCN data %u interface %u revision %02x.%02x\n",
		 sl->laddr, wcn->ifc->laddr, major, minor);
	return 0;
}

static int wcn_probe(struct slim_device *sl)
{
	struct device *dev = &sl->dev;
	struct device_node *np;
	struct wcn3988 *wcn;
	int ret;

	dev_info(dev, "WCN probe\n");

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;
	np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "WCN missing interface phandle\n");
	wcn->data = sl;
	wcn->ifc = of_slim_get_device(sl->ctrl, np);
	of_node_put(np);
	if (!wcn->ifc) {
		dev_info(dev, "WCN waiting for interface child\n");
		return -EPROBE_DEFER;
	}
	ret = devm_add_action_or_reset(dev, wcn_put, &wcn->ifc->dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev->parent);
	if (ret < 0)
		return dev_err_probe(dev, ret, "WCN bus vote\n");
	ret = wcn_enumerate(wcn);
	pm_runtime_put_autosuspend(dev->parent);
	if (ret)
		return ret;

	slim_set_devicedata(sl, wcn);
	return devm_snd_soc_register_component(dev, &wcn_component, &wcn_dai, 1);
}

static const struct slim_device_id wcn_ids[] = {
	{ 0x217, 0x220, 1, 0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcn_ids);

static struct slim_driver wcn_driver = {
	.driver.name = "wcn3988-sco",
	.probe = wcn_probe,
	.id_table = wcn_ids,
};
module_slim_driver(wcn_driver);

MODULE_DESCRIPTION("WCN3988 SLIMbus speech codec");
MODULE_LICENSE("GPL");
