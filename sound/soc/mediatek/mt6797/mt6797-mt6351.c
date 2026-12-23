// SPDX-License-Identifier: GPL-2.0
//
// mt6797-mt6351.c  --  MT6797 MT6351 ALSA SoC machine driver
//
// Copyright (c) 2018 MediaTek Inc.
// Author: KaiChieh Chuang <kaichieh.chuang@mediatek.com>

#include <linux/module.h>
#include <linux/of_platform.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "mt6797-afe-common.h"

struct mt6797_mt6351_priv {
	struct snd_soc_jack headset_jack;
};

/*
 * ACCDET is registered as a card aux_dev, so the card core owns its lifetime.
 * Its init runs once the component is bound: create the headset jack and hand
 * it to the component through the generic set_jack path.  The component clears
 * it again on teardown, so the ACCDET IRQ never touches a freed jack.
 */
static int mt6797_mt6351_accdet_init(struct snd_soc_component *component)
{
	struct snd_soc_card *card = component->card;
	struct mt6797_mt6351_priv *priv = snd_soc_card_get_drvdata(card);
	int ret;

	ret = snd_soc_card_jack_new(card, "Headset Jack",
				    SND_JACK_HEADSET | SND_JACK_BTN_0 |
				    SND_JACK_BTN_1 | SND_JACK_BTN_2 |
				    SND_JACK_BTN_3,
				    &priv->headset_jack);
	if (ret) {
		dev_err(card->dev, "Headset Jack creation failed: %d\n", ret);
		return ret;
	}

	return snd_soc_component_set_jack(component, &priv->headset_jack, NULL);
}

SND_SOC_DAILINK_DEFS(playback_1,
	DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback_2,
	DAILINK_COMP_ARRAY(COMP_CPU("DL2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback_3,
	DAILINK_COMP_ARRAY(COMP_CPU("DL3")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_1,
	DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_2,
	DAILINK_COMP_ARRAY(COMP_CPU("UL2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_3,
	DAILINK_COMP_ARRAY(COMP_CPU("UL3")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture_mono_1,
	DAILINK_COMP_ARRAY(COMP_CPU("UL_MONO_1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(hostless_lpbk,
	DAILINK_COMP_ARRAY(COMP_CPU("Hostless LPBK DAI")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(hostless_speech,
	DAILINK_COMP_ARRAY(COMP_CPU("Hostless Speech DAI")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(primary_codec,
	DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "mt6351-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(pcm1,
	DAILINK_COMP_ARRAY(COMP_CPU("PCM 1")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(pcm2,
	DAILINK_COMP_ARRAY(COMP_CPU("PCM 2")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(btcvsd,
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(playback_hdmi,
	DAILINK_COMP_ARRAY(COMP_CPU("HDMI")),
	DAILINK_COMP_ARRAY(COMP_DUMMY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(tdm,
	DAILINK_COMP_ARRAY(COMP_CPU("TDM")),
	DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "i2s-hifi")),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link mt6797_mt6351_dai_links[] = {
	/* FE */
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_1),
	},
	{
		.name = "Playback_2",
		.stream_name = "Playback_2",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_2),
	},
	{
		.name = "Playback_3",
		.stream_name = "Playback_3",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_3),
	},
	{
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_1),
	},
	{
		.name = "Capture_2",
		.stream_name = "Capture_2",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_2),
	},
	{
		.name = "Capture_3",
		.stream_name = "Capture_3",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_3),
	},
	{
		.name = "Capture_Mono_1",
		.stream_name = "Capture_Mono_1",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture_mono_1),
	},
	{
		.name = "Hostless_LPBK",
		.stream_name = "Hostless_LPBK",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(hostless_lpbk),
	},
	{
		.name = "Hostless_Speech",
		.stream_name = "Hostless_Speech",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(hostless_speech),
	},
	/* BE */
	{
		.name = "Primary Codec",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(primary_codec),
	},
	{
		.name = "PCM 1",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(pcm1),
	},
	{
		.name = "PCM 2",
		.no_pcm = 1,
		.ignore_suspend = 1,
		SND_SOC_DAILINK_REG(pcm2),
	},
	/*
	 * Optional links. They stay at the end, so that the PCM numbers of the
	 * others do not depend on them.
	 *
	 * Bluetooth voice, coded in userspace. Needs mediatek,btcvsd.
	 */
	{
		.name = "BTCVSD",
		.stream_name = "BTCVSD",
		SND_SOC_DAILINK_REG(btcvsd),
	},
	/* HDMI transmitter on the TDM pins. Needs mediatek,hdmi-codec. */
	{
		.name = "Playback_HDMI",
		.stream_name = "Playback_HDMI",
		.trigger = {SND_SOC_DPCM_TRIGGER_PRE,
			    SND_SOC_DPCM_TRIGGER_PRE},
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback_hdmi),
	},
	{
		.name = "TDM",
		.no_pcm = 1,
		.playback_only = 1,
		/* the TDM output inverts LRCK for stereo */
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_IF |
			   SND_SOC_DAIFMT_CBC_CFC,
		SND_SOC_DAILINK_REG(tdm),
	},
};

/*
 * Board endpoints. Loudspeaker amplifiers listening on the codec headphone
 * outputs are routed to "Speaker" by the board audio-routing, the outputs
 * themselves to "Headphones", and the codec inputs to the microphones, so
 * userspace can switch them independently.
 */
static const struct snd_soc_dapm_widget mt6797_mt6351_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_HP("Headphones", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Back Mic", NULL),
};

static const struct snd_kcontrol_new mt6797_mt6351_controls[] = {
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Headphones"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Back Mic"),
};

static struct snd_soc_card mt6797_mt6351_card = {
	.name = "mt6797-mt6351",
	.owner = THIS_MODULE,
	.dai_link = mt6797_mt6351_dai_links,
	.num_links = ARRAY_SIZE(mt6797_mt6351_dai_links),
	.dapm_widgets = mt6797_mt6351_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6797_mt6351_widgets),
	.controls = mt6797_mt6351_controls,
	.num_controls = ARRAY_SIZE(mt6797_mt6351_controls),
};

static void mt6797_mt6351_put_node(void *np)
{
	of_node_put(np);
}

static int mt6797_mt6351_dev_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card = &mt6797_mt6351_card;
	struct device_node *np = pdev->dev.of_node;
	struct device_node *platform_node, *codec_node, *accdet_node;
	struct device_node *btcvsd_node, *hdmi_node;
	struct snd_soc_dai_link *dai_link;
	/* the optional links, see mt6797_mt6351_dai_links */
	struct snd_soc_dai_link *btcvsd_link =
		&mt6797_mt6351_dai_links[ARRAY_SIZE(mt6797_mt6351_dai_links) - 3];
	struct snd_soc_dai_link *hdmi_link = btcvsd_link + 1;
	struct snd_soc_dai_link *tdm_link = btcvsd_link + 2;
	struct mt6797_mt6351_priv *priv;
	struct snd_soc_aux_dev *aux;
	int ret, i, num_aux;

	card->dev = &pdev->dev;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	snd_soc_card_set_drvdata(card, priv);

	/* Optional board amplifiers, e.g. a loudspeaker amp on LINEOUT L */
	num_aux = of_count_phandle_with_args(np, "aux-devs", NULL);
	if (num_aux == -ENOENT)
		num_aux = 0;
	else if (num_aux < 0)
		return num_aux;

	/* One extra slot for ACCDET */
	aux = devm_kcalloc(&pdev->dev, num_aux + 1, sizeof(*aux), GFP_KERNEL);
	if (!aux)
		return -ENOMEM;

	for (i = 0; i < num_aux; i++) {
		aux[i].dlc.of_node = of_parse_phandle(np, "aux-devs", i);
		if (!aux[i].dlc.of_node)
			return -EINVAL;
	}

	/*
	 * Headset jack detection is optional.  Register ACCDET as a card
	 * aux_dev so the card core manages its lifetime and the jack.
	 */
	accdet_node = of_parse_phandle(np, "mediatek,accdet", 0);
	if (accdet_node) {
		/* The card uses the node for as long as it is registered. */
		ret = devm_add_action_or_reset(&pdev->dev,
					       mt6797_mt6351_put_node,
					       accdet_node);
		if (ret)
			return ret;

		aux[num_aux].dlc.of_node = accdet_node;
		aux[num_aux].init = mt6797_mt6351_accdet_init;
		num_aux++;
	}
	card->aux_dev = aux;
	card->num_aux_devs = num_aux;

	btcvsd_node = of_parse_phandle(np, "mediatek,btcvsd", 0);
	if (btcvsd_node) {
		ret = devm_add_action_or_reset(&pdev->dev,
					       mt6797_mt6351_put_node,
					       btcvsd_node);
		if (ret)
			return ret;
	}
	btcvsd_link->ignore = !btcvsd_node;

	hdmi_node = of_parse_phandle(np, "mediatek,hdmi-codec", 0);
	if (hdmi_node) {
		ret = devm_add_action_or_reset(&pdev->dev,
					       mt6797_mt6351_put_node,
					       hdmi_node);
		if (ret)
			return ret;

		/*
		 * Wait for the HDMI transmitter, but do not lose the speakers
		 * and the headset when it never shows up.
		 */
		tdm_link->codecs->of_node = hdmi_node;
		if (!snd_soc_find_dai_with_mutex(tdm_link->codecs)) {
			ret = driver_deferred_probe_check_state(&pdev->dev);
			if (ret == -EPROBE_DEFER)
				return ret;
			dev_warn(&pdev->dev, "no HDMI transmitter, continue without HDMI audio\n");
			hdmi_node = NULL;
		}
	}
	hdmi_link->ignore = !hdmi_node;
	tdm_link->ignore = !hdmi_node;

	if (of_property_present(np, "audio-routing")) {
		ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
		if (ret)
			return ret;
	}

	platform_node = of_parse_phandle(pdev->dev.of_node,
					 "mediatek,platform", 0);
	if (!platform_node) {
		dev_err(&pdev->dev, "Property 'platform' missing or invalid\n");
		return -EINVAL;
	}
	for_each_card_prelinks(card, i, dai_link) {
		if (dai_link->platforms->name)
			continue;
		dai_link->platforms->of_node = platform_node;
	}

	/* Unlike the others, this link has the BTCVSD as its platform. */
	if (btcvsd_node)
		btcvsd_link->platforms->of_node = btcvsd_node;

	codec_node = of_parse_phandle(pdev->dev.of_node,
				      "mediatek,audio-codec", 0);
	if (!codec_node) {
		dev_err(&pdev->dev,
			"Property 'audio-codec' missing or invalid\n");
		ret = -EINVAL;
		goto put_platform_node;
	}
	for_each_card_prelinks(card, i, dai_link) {
		if (!dai_link->num_codecs || dai_link->codecs->name ||
		    dai_link == tdm_link)
			continue;
		dai_link->codecs->of_node = codec_node;
	}

	ret = devm_snd_soc_register_card(&pdev->dev, card);
	if (ret)
		dev_err_probe(&pdev->dev, ret, "failed to register card\n");

	of_node_put(codec_node);
put_platform_node:
	of_node_put(platform_node);
	return ret;
}

#ifdef CONFIG_OF
static const struct of_device_id mt6797_mt6351_dt_match[] = {
	{.compatible = "mediatek,mt6797-mt6351-sound",},
	{}
};
MODULE_DEVICE_TABLE(of, mt6797_mt6351_dt_match);
#endif

static struct platform_driver mt6797_mt6351_driver = {
	.driver = {
		.name = "mt6797-mt6351",
#ifdef CONFIG_OF
		.of_match_table = mt6797_mt6351_dt_match,
#endif
		.pm = &snd_soc_pm_ops,
	},
	.probe = mt6797_mt6351_dev_probe,
};

module_platform_driver(mt6797_mt6351_driver);

/* Module information */
MODULE_DESCRIPTION("MT6797 MT6351 ALSA SoC machine driver");
MODULE_AUTHOR("KaiChieh Chuang <kaichieh.chuang@mediatek.com>");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("mt6797 mt6351 soc card");

