// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voice of the Qualcomm WCN3990 Bluetooth controller over SLIMbus
 *
 * The controller carries SCO audio over its SLIMbus ports and not over HCI.
 * Port numbers and register use follow btfm_slim_wcn3990.[ch] of the msm-4.14
 * kernel, Copyright (c) 2016-2018, The Linux Foundation. All rights reserved.
 */

#include <linux/bits.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Registers of the interface device */
#define WCN3990_HW_REV_MSB		0x001
#define WCN3990_RX_PORT_CFG(n)		(0x840 + (n))
#define WCN3990_TX_PORT_CFG(n)		(0x850 + (n))
#define WCN3990_PORT_ENABLE		BIT(0)
#define WCN3990_PORT_WATERMARK(n)	((n) << 1)
#define WCN3990_TX_PORT_MULTI_CHNL(n)	(0x900 + 4 * (n))
#define WCN3990_RX_PORT_MULTI_CHNL(n)	(0x980 + 4 * (n))
#define WCN3990_TX_PORT_OR_UR_CFG(n)	(0x9f0 + (n))
#define WCN3990_UNDERRUN_RECOVERY	BIT(0)
#define WCN3990_OVERRUN_RECOVERY	BIT(1)

/* The receive ports of the bus device come after its 16 transmit ports */
#define WCN3990_TX_PORTS		16
#define WCN3990_SCO_RX			0
#define WCN3990_SCO_TX			0

struct wcn3990_stream {
	struct slim_stream_runtime *runtime;
	struct slim_stream_config cfg;
	unsigned int channel;
};

struct wcn3990 {
	struct slim_device *sdev;
	struct slim_device *ifc;
	struct wcn3990_stream stream[SNDRV_PCM_STREAM_LAST + 1];
};

/* The device leaves the bus with Bluetooth off and may return at another address */
static int wcn3990_query(struct slim_device *sdev)
{
	sdev->is_laddr_valid = false;

	return slim_get_logical_addr(sdev);
}

/*
 * The DSP hands out an address before the controller is back after a restart of
 * the bus, for example after a system suspend. So ask the controller itself.
 */
static int wcn3990_present(struct wcn3990 *wcn)
{
	int ret;

	ret = wcn3990_query(wcn->ifc);
	if (ret)
		return ret;

	ret = slim_readb(wcn->ifc, WCN3990_HW_REV_MSB);
	if (ret < 0)
		return ret;

	return wcn3990_query(wcn->sdev);
}

static int wcn3990_startup(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);
	struct wcn3990_stream *s = &wcn->stream[substream->stream];

	s->runtime = slim_stream_allocate(wcn->sdev, dai->name);

	return PTR_ERR_OR_ZERO(s->runtime);
}

static void wcn3990_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);

	slim_stream_free(wcn->stream[substream->stream].runtime);
}

static int wcn3990_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);
	struct wcn3990_stream *s = &wcn->stream[substream->stream];

	s->cfg.rate = params_rate(params);
	s->cfg.bps = params_width(params);
	s->cfg.ch_count = 1;
	s->cfg.chs = &s->channel;
	s->cfg.direction = substream->stream;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		s->cfg.port_mask = BIT(WCN3990_TX_PORTS + WCN3990_SCO_RX);
	else
		s->cfg.port_mask = BIT(WCN3990_SCO_TX);

	return 0;
}

static int wcn3990_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num, const unsigned int *tx_slot,
				   unsigned int rx_num, const unsigned int *rx_slot)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);

	if (rx_num)
		wcn->stream[SNDRV_PCM_STREAM_PLAYBACK].channel = rx_slot[0];
	if (tx_num)
		wcn->stream[SNDRV_PCM_STREAM_CAPTURE].channel = tx_slot[0];

	return 0;
}

/* Not at startup: sound servers open the device to look at it while Bluetooth is off */
static int wcn3990_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);
	int ret, val;

	ret = read_poll_timeout(wcn3990_present, val, !val, 10000, 200000, false, wcn);
	if (ret)
		dev_err(dai->dev, "not on the bus, is Bluetooth on?\n");

	return ret ? -ENXIO : 0;
}

static int wcn3990_enable_port(struct wcn3990 *wcn, int stream)
{
	int ret;

	if (stream == SNDRV_PCM_STREAM_PLAYBACK) {
		ret = slim_writeb(wcn->ifc, WCN3990_RX_PORT_MULTI_CHNL(WCN3990_SCO_RX),
				  BIT(WCN3990_SCO_RX));
		if (ret)
			return ret;

		return slim_writeb(wcn->ifc, WCN3990_RX_PORT_CFG(WCN3990_SCO_RX),
				   WCN3990_PORT_ENABLE | WCN3990_PORT_WATERMARK(11));
	}

	ret = slim_writeb(wcn->ifc, WCN3990_TX_PORT_MULTI_CHNL(WCN3990_SCO_TX),
			  BIT(WCN3990_SCO_TX));
	if (ret)
		return ret;

	ret = slim_writeb(wcn->ifc, WCN3990_TX_PORT_OR_UR_CFG(WCN3990_SCO_TX),
			  WCN3990_UNDERRUN_RECOVERY | WCN3990_OVERRUN_RECOVERY);
	if (ret)
		return ret;

	return slim_writeb(wcn->ifc, WCN3990_TX_PORT_CFG(WCN3990_SCO_TX),
			   WCN3990_PORT_ENABLE | WCN3990_PORT_WATERMARK(1));
}

static void wcn3990_disable_port(struct wcn3990 *wcn, int stream)
{
	if (stream == SNDRV_PCM_STREAM_PLAYBACK)
		slim_writeb(wcn->ifc, WCN3990_RX_PORT_CFG(WCN3990_SCO_RX), 0);
	else
		slim_writeb(wcn->ifc, WCN3990_TX_PORT_CFG(WCN3990_SCO_TX), 0);
}

static int wcn3990_trigger(struct snd_pcm_substream *substream, int cmd, struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);
	struct wcn3990_stream *s = &wcn->stream[substream->stream];
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		ret = wcn3990_enable_port(wcn, substream->stream);
		if (ret)
			return ret;

		ret = slim_stream_prepare(s->runtime, &s->cfg);
		if (!ret)
			ret = slim_stream_enable(s->runtime);
		if (ret) {
			slim_stream_unprepare(s->runtime);
			wcn3990_disable_port(wcn, substream->stream);
		}

		return ret;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		slim_stream_disable(s->runtime);
		slim_stream_unprepare(s->runtime);
		wcn3990_disable_port(wcn, substream->stream);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops wcn3990_dai_ops = {
	.startup = wcn3990_startup,
	.shutdown = wcn3990_shutdown,
	.hw_params = wcn3990_hw_params,
	.prepare = wcn3990_prepare,
	.set_channel_map = wcn3990_set_channel_map,
	.trigger = wcn3990_trigger,
};

static struct snd_soc_dai_driver wcn3990_dais[] = {
	{
		.name = "wcn3990-sco-rx",
		.playback = {
			.stream_name = "SCO Playback",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn3990_dai_ops,
	}, {
		.name = "wcn3990-sco-tx",
		.capture = {
			.stream_name = "SCO Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn3990_dai_ops,
	},
};

static const struct snd_soc_dapm_widget wcn3990_widgets[] = {
	SND_SOC_DAPM_OUTPUT("SCO OUT"),
	SND_SOC_DAPM_INPUT("SCO IN"),
};

static const struct snd_soc_dapm_route wcn3990_routes[] = {
	{ "SCO OUT", NULL, "SCO Playback" },
	{ "SCO Capture", NULL, "SCO IN" },
};

static const struct snd_soc_component_driver wcn3990_component = {
	.dapm_widgets = wcn3990_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcn3990_widgets),
	.dapm_routes = wcn3990_routes,
	.num_dapm_routes = ARRAY_SIZE(wcn3990_routes),
	.endianness = 1,
};

static void wcn3990_put_device(void *dev)
{
	put_device(dev);
}

static int wcn3990_probe(struct slim_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct device_node *np;
	struct wcn3990 *wcn;
	int ret;

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;

	np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no interface device\n");

	wcn->sdev = sdev;
	wcn->ifc = of_slim_get_device(sdev->ctrl, np);
	of_node_put(np);
	if (!wcn->ifc)
		return dev_err_probe(dev, -EPROBE_DEFER, "interface device not registered\n");

	ret = devm_add_action_or_reset(dev, wcn3990_put_device, &wcn->ifc->dev);
	if (ret)
		return ret;

	dev_set_drvdata(dev, wcn);

	return devm_snd_soc_register_component(dev, &wcn3990_component, wcn3990_dais,
					       ARRAY_SIZE(wcn3990_dais));
}

static const struct slim_device_id wcn3990_id[] = {
	{ .manf_id = 0x217, .prod_code = 0x220, .dev_index = 1, .instance = 0 },
	{ }
};

static struct slim_driver wcn3990_driver = {
	.driver = {
		.name = "wcn3990-codec",
	},
	.probe = wcn3990_probe,
	.id_table = wcn3990_id,
	.may_be_absent = true,
};
module_slim_driver(wcn3990_driver);

MODULE_DESCRIPTION("Qualcomm WCN3990 Bluetooth voice over SLIMbus");
MODULE_LICENSE("GPL");
MODULE_ALIAS("slim:217:220:*");
