// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCN3988 speech. Register sequence from Samsung btfm_slim_wcn3990.c
 * (The Linux Foundation). Two-device design inspired by Dylan Van Assche's
 * WCN3990 draft, sdm845-mainline/linux merge request 99.
 */
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/of.h>
#include <linux/slimbus.h>
#include <linux/soc/qcom/wcn3988.h>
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
	struct mutex lock; /* Shared addresses and stream lifetimes */
	struct slim_device *data;
	struct slim_device *ifc;
	struct slim_stream_runtime *stream[2];
	struct wcn3988_audio *audio;
	bool online;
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

/* The manager can reassign both addresses while Bluetooth is off. */
static int wcn_enumerate(struct wcn3988 *wcn)
{
	int ret, major, minor, i;

	slim_report_absent(wcn->data);
	slim_report_absent(wcn->ifc);
	for (i = 0; i < 6; i++) {
		if (i)
			msleep(20);
		ret = slim_get_logical_addr(wcn->data);
		if (!ret)
			ret = slim_get_logical_addr(wcn->ifc);
		if (ret != -ENXIO)
			break;
	}
	if (ret)
		return ret;

	major = slim_readb(wcn->ifc, WCN_REV_MSB);
	if (major < 0)
		return major;
	minor = slim_readb(wcn->ifc, WCN_REV_LSB);
	if (minor < 0)
		return minor;
	dev_dbg(&wcn->data->dev, "WCN data %u interface %u revision %02x.%02x\n",
		wcn->data->laddr, wcn->ifc->laddr, major, minor);
	return 0;
}

/* NGD DMA completion alone cannot distinguish a rejected CHANGE_VALUE. */
static int wcn_write(struct slim_device *ifc, u16 reg, u8 value)
{
	int ret, i;

	for (i = 0; i < (value ? 3 : 1); i++) {
		if (i)
			usleep_range(5000, 5100);
		ret = slim_writeb(ifc, reg, value);
		if (!ret) {
			ret = slim_readb(ifc, reg);
			if (ret == value)
				return 0;
			if (ret >= 0)
				ret = -EIO;
		}
	}
	dev_err(&ifc->dev, "Cannot verify register %#x: %d\n", reg, ret);
	return ret;
}

static void wcn_put_stream(struct wcn3988 *wcn)
{
	if (!wcn->stream[0] && !wcn->stream[1])
		wcn->audio->hold(wcn->audio->uart, false);
	pm_runtime_put_autosuspend(wcn->data->dev.parent);
}

static int wcn_stop(struct wcn3988 *wcn, int stream)
{
	struct slim_stream_runtime *rt = wcn->stream[stream];
	int ret = 0, err;

	if (!rt)
		return 0;

	if (wcn->online)
		ret = wcn_write(wcn->ifc, stream ? WCN_TX_CFG : WCN_RX_CFG, 0);
	err = slim_stream_disable(rt);
	slim_stream_unprepare(rt);
	slim_stream_free(rt);
	wcn->stream[stream] = NULL;
	wcn_put_stream(wcn);
	return ret ?: err;
}

static int wcn_free(struct snd_pcm_substream *sub, struct snd_soc_dai *dai)
{
	struct wcn3988 *wcn = snd_soc_dai_get_drvdata(dai);

	guard(mutex)(&wcn->lock);
	return wcn_stop(wcn, sub->stream);
}

static void wcn_online(struct device *dev, bool online)
{
	struct wcn3988 *wcn = dev_get_drvdata(dev);

	guard(mutex)(&wcn->lock);
	wcn->online = online && wcn->audio;
	if (!wcn->online) {
		wcn_stop(wcn, SNDRV_PCM_STREAM_PLAYBACK);
		wcn_stop(wcn, SNDRV_PCM_STREAM_CAPTURE);
	}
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

	guard(mutex)(&wcn->lock);
	if (!wcn->online)
		return -ENODEV;
	if (wcn->stream[sub->stream])
		return -EBUSY;

	ret = pm_runtime_resume_and_get(wcn->data->dev.parent);
	if (ret < 0)
		return ret;
	if (!wcn->stream[0] && !wcn->stream[1]) {
		ret = wcn->audio->hold(wcn->audio->uart, true);
		if (ret)
			goto put;
		/* The interface can still NACK immediately after IBS wake. */
		usleep_range(5000, 5100);
		ret = wcn_enumerate(wcn);
		if (ret)
			goto put;
	}

	rt = slim_stream_allocate(wcn->data, rx ? "sco-rx" : "sco-tx");
	if (IS_ERR(rt)) {
		ret = PTR_ERR(rt);
		goto put;
	}

	ret = wcn_write(wcn->ifc, rx ? WCN_RX_MULTI : WCN_TX_MULTI, 1);
	if (ret)
		goto free;
	if (!rx) {
		ret = wcn_write(wcn->ifc, WCN_TX_RECOVERY, 3);
		if (ret)
			goto free;
	}

	/* Enable with RX watermark 11 or TX watermark 1. */
	ret = wcn_write(wcn->ifc, rx ? WCN_RX_CFG : WCN_TX_CFG, rx ? 0x17 : 3);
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
	dev_dbg(dai->dev, "WCN speech port %u enabled at %u Hz\n", rx ? 16 : 0, cfg.rate);
	return 0;

disable:
	wcn_write(wcn->ifc, rx ? WCN_RX_CFG : WCN_TX_CFG, 0);
free:
	slim_stream_free(rt);
put:
	wcn_put_stream(wcn);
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

static int wcn_bind(struct device *dev, struct device *master, void *data)
{
	struct wcn3988 *wcn = dev_get_drvdata(dev);
	struct wcn3988_audio *audio = data;

	guard(mutex)(&wcn->lock);
	audio->codec = dev;
	audio->set_online = wcn_online;
	wcn->audio = audio;
	return 0;
}

static void wcn_unbind(struct device *dev, struct device *master, void *data)
{
	struct wcn3988 *wcn = dev_get_drvdata(dev);

	guard(mutex)(&wcn->lock);
	wcn->online = false;
	wcn_stop(wcn, SNDRV_PCM_STREAM_PLAYBACK);
	wcn_stop(wcn, SNDRV_PCM_STREAM_CAPTURE);
	wcn->audio = NULL;
}

static const struct component_ops wcn_audio_ops = {
	.bind = wcn_bind,
	.unbind = wcn_unbind,
};

static int wcn_probe(struct slim_device *sl)
{
	struct device *dev = &sl->dev;
	struct device_node *np;
	struct wcn3988 *wcn;
	int ret;

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;
	np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!np)
		return -EINVAL;
	wcn->data = sl;
	wcn->ifc = of_slim_get_device(sl->ctrl, np);
	of_node_put(np);
	if (!wcn->ifc)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, wcn_put, &wcn->ifc->dev);
	if (ret)
		return ret;
	mutex_init(&wcn->lock);
	slim_set_devicedata(sl, wcn);
	ret = devm_snd_soc_register_component(dev, &wcn_component, &wcn_dai, 1);
	if (ret)
		return ret;

	return component_add(dev, &wcn_audio_ops);
}

static void wcn_remove(struct slim_device *sl)
{
	component_del(&sl->dev, &wcn_audio_ops);
}

static const struct slim_device_id wcn_ids[] = {
	{ 0x217, 0x220, 1, 0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcn_ids);

static struct slim_driver wcn_driver = {
	.driver.name = "wcn3988-sco",
	.probe = wcn_probe,
	.remove = wcn_remove,
	.probe_offline = true,
	.id_table = wcn_ids,
};
module_slim_driver(wcn_driver);

MODULE_DESCRIPTION("WCN3988 SLIMbus speech codec");
MODULE_LICENSE("GPL");
