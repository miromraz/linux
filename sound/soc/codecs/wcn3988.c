// SPDX-License-Identifier: GPL-2.0-only
/*
 * WCN3988 speech. Register sequence from Samsung btfm_slim_wcn3990.c
 * (The Linux Foundation). Two-device design inspired by Dylan Van Assche's
 * WCN3990 draft, sdm845-mainline/linux merge request 99.
 */
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/of.h>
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
	struct mutex lock; /* Shared addresses and stream lifetimes */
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
	dev_info(&wcn->data->dev, "WCN data %u interface %u revision %02x.%02x\n",
		wcn->data->laddr, wcn->ifc->laddr, major, minor);
	return 0;
}

/* Keep the codec preload independent of the UART and its firmware. */
static int wcn_vote(struct wcn3988 *wcn, bool hold)
{
	typeof(&qca_trial_speech_vote) vote = symbol_get(qca_trial_speech_vote);
	int ret;

	if (!vote)
		return -ENODEV;

	ret = vote(wcn->data->dev.parent, hold);
	symbol_put(qca_trial_speech_vote);
	return ret;
}

static int wcn_ready(struct wcn3988 *wcn)
{
	ktime_t start = ktime_get();
	int ret, delay = 5, tries = 0;
	s64 elapsed;

	dev_info(&wcn->data->dev, "WCN wait for IFD\n");
	do {
		usleep_range(delay * 1000, delay * 1000 + 500);
		tries++;
		ret = wcn_enumerate(wcn);
		elapsed = ktime_us_delta(ktime_get(), start);
		dev_info(&wcn->data->dev, "WCN IFD try=%d us=%lld rc=%d\n",
			 tries, elapsed, ret);
		if (ret != -ETIMEDOUT)
			break;
		delay = min(delay * 2, 80);
	} while (elapsed < 1200000);

	return ret;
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
			dev_info(&ifc->dev, "WCN readback reg=%#x got=%d want=%u\n",
				 reg, ret, value);
			if (ret == value)
				return 0;
			if (ret >= 0)
				ret = -EIO;
		}
	}
	if (!value && ret == -EREMOTEIO)
		return ret;
	dev_err(&ifc->dev, "Cannot verify register %#x: %d\n", reg, ret);
	return ret;
}

static int wcn_free(struct snd_pcm_substream *sub, struct snd_soc_dai *dai)
{
	struct wcn3988 *wcn = snd_soc_dai_get_drvdata(dai);
	struct slim_stream_runtime *rt;
	int ret, err, sco;
	u16 reg = sub->stream ? WCN_TX_CFG : WCN_RX_CFG;

	guard(mutex)(&wcn->lock);
	rt = wcn->stream[sub->stream];
	if (!rt)
		return 0;

	sco = wcn_vote(wcn, true);
	dev_info(dai->dev, "WCN stop reg=%#x sco=%d\n", reg, sco);
	ret = sco < 0 ? sco : wcn_write(wcn->ifc, reg, 0);
	if (!sco && ret == -EREMOTEIO) {
		dev_info(dai->dev, "WCN stop reg=%#x no SCO, disable NACK\n", reg);
		ret = 0;
	}
	dev_info(dai->dev, "WCN stop done reg=%#x rc=%d\n", reg, ret);
	err = slim_stream_disable(rt);
	slim_stream_unprepare(rt);
	slim_stream_free(rt);
	wcn->stream[sub->stream] = NULL;
	if (!wcn->stream[0] && !wcn->stream[1])
		wcn_vote(wcn, false);
	pm_runtime_put_autosuspend(wcn->data->dev.parent);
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

	guard(mutex)(&wcn->lock);
	if (wcn->stream[sub->stream])
		return -EBUSY;

	ret = pm_runtime_resume_and_get(wcn->data->dev.parent);
	if (ret < 0)
		return ret;
	if (!wcn->stream[0] && !wcn->stream[1]) {
		ret = wcn_vote(wcn, true);
		if (ret < 0)
			goto put;
		ret = wcn_ready(wcn);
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
	dev_info(dai->dev, "WCN speech port %u enabled at %u Hz\n", rx ? 16 : 0, cfg.rate);
	return 0;

disable:
	wcn_write(wcn->ifc, rx ? WCN_RX_CFG : WCN_TX_CFG, 0);
free:
	slim_stream_free(rt);
put:
	if (!wcn->stream[0] && !wcn->stream[1])
		wcn_vote(wcn, false);
	pm_runtime_put_autosuspend(wcn->data->dev.parent);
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

static int wcn_probe(struct slim_device *sl)
{
	struct device *dev = &sl->dev;
	struct device_node *np;
	struct wcn3988 *wcn;
	int ret;

	/* The trial UART retries attachment once it has powered the radio. */
	if (!sl->is_laddr_valid)
		return -ENODEV;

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
	/* Existing review32 core checks addresses immediately after probe. */
	ret = pm_runtime_resume_and_get(dev->parent);
	if (ret < 0)
		return ret;
	ret = wcn_enumerate(wcn);
	pm_runtime_put_autosuspend(dev->parent);
	if (ret)
		dev_warn(dev, "WCN setup revision rc=%d\n", ret);
	mutex_init(&wcn->lock);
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
	.probe_offline = true,
	.id_table = wcn_ids,
};
module_slim_driver(wcn_driver);

MODULE_DESCRIPTION("WCN3988 SLIMbus speech codec");
MODULE_LICENSE("GPL");
