// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2020, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <linux/soundwire/sdw.h>
#include <sound/jack.h>
#include <linux/input-event-codes.h>
#include <sound/cs35l41.h>
#include "qdsp6/q6afe.h"
#include "common.h"
#include "usb_offload_utils.h"
#include "sdw.h"

#define MI2S_BCLK_RATE		1536000
#define SEC_TDM_BCLK_RATE	1536000	/* 2 slots x 16 bit @ 48 kHz */
#define TER_TDM_BCLK_RATE	12288000	/* 8 slots x 32 bit @ 48 kHz */

/* SLIMbus channels of Bluetooth voice */
#define BT_VOICE_RX_CHANNEL	157
#define BT_VOICE_TX_CHANNEL	161

/*
 * RT5514 clocking. Values mirror the codec enums/rate in
 * sound/soc/codecs/rt5514.h (RT5514_SCLK_S_PLL1, RT5514_PLL1_S_BCLK); that
 * codec header is not exported, so define them locally. The board wires no
 * MCLK to the RT5514, so its 12.288 MHz sysclk is derived from the TDM BCLK
 * via the codec PLL.
 */
#define RT5514_PLL1_S_BCLK	1
#define RT5514_SCLK_S_PLL1	1
#define RT5514_SYSCLK_RATE	12288000

struct sm8250_snd_data {
	bool stream_prepared[AFE_PORT_MAX];
	struct snd_soc_card *card;
	struct snd_soc_jack jack;
	struct snd_soc_jack usb_offload_jack;
	bool usb_offload_jack_setup;
	struct snd_soc_jack dp_jack;
	bool jack_setup;
	bool is_sunfish;
};

struct sm8250_snd_match_data {
	const char *driver_name;
	bool is_sunfish;
};

static int sm8250_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	/* Not above the gains the stock speaker protection is used with */
	if (data->is_sunfish && cpu_dai->id == SECONDARY_TDM_RX_0) {
		int ret = snd_soc_limit_volume(rtd->card, "EAR Digital PCM Volume", 817);

		ret |= snd_soc_limit_volume(rtd->card, "SPK Digital PCM Volume", 817);
		ret |= snd_soc_limit_volume(rtd->card, "EAR Analog PCM Volume", 17);
		ret |= snd_soc_limit_volume(rtd->card, "SPK Analog PCM Volume", 17);
		if (ret)
			dev_warn(rtd->card->dev, "speaker gains are not limited\n");
	}

	switch (cpu_dai->id) {
	case DISPLAY_PORT_RX:
		return qcom_snd_dp_jack_setup(rtd, &data->dp_jack, 0);
	case USB_RX:
		return qcom_snd_usb_offload_jack_setup(rtd, &data->usb_offload_jack,
						       &data->usb_offload_jack_setup);
	case RX_CODEC_DMA_RX_0:
		/*
		 * The RX macro digital gain goes up to +40 dB. Userspace that
		 * maps full volume to the top of the range (PipeWire, PulseAudio)
		 * would clip there, so stop the interpolator gains at 0 dB.
		 */
		snd_soc_limit_volume(rtd->card, "RX_RX0 Digital Volume", 84);
		snd_soc_limit_volume(rtd->card, "RX_RX1 Digital Volume", 84);
		snd_soc_limit_volume(rtd->card, "RX_RX2 Digital Volume", 84);
		fallthrough;
	default:
		return qcom_snd_wcd_jack_setup(rtd, &data->jack, &data->jack_setup);
	}
}

static void sm8250_snd_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	if (cpu_dai->id == USB_RX)
		qcom_snd_usb_offload_jack_remove(rtd,
						 &data->usb_offload_jack_setup);

}

static int sm8250_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	switch (snd_soc_rtd_to_cpu(rtd, 0)->id) {
	case SLIMBUS_7_RX:
	case SLIMBUS_7_TX:
		/* Bluetooth voice */
		rate->min = rate->max = 8000;
		channels->min = channels->max = 1;
		break;
	default:
		rate->min = rate->max = 48000;
		channels->min = channels->max = 2;
		break;
	}
	snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);

	return 0;
}

static int sm8250_snd_startup(struct snd_pcm_substream *substream)
{
	unsigned int fmt = SND_SOC_DAIFMT_BP_FP;
	unsigned int codec_dai_fmt = SND_SOC_DAIFMT_BC_FC;
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_PRI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SECONDARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEC_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SECONDARY_TDM_RX_0: {
		/* sunfish: stereo CS35L41 amps on secondary TDM, 2 slots x 16 bit
		 * @ 48 kHz (matches the stock sec TDM config: internal sync,
		 * inverted fsync, 1 bit clock data delay). */
		int j, ret;

		if (!data->is_sunfish)
			break;

		ret = snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEC_TDM_IBIT,
			SEC_TDM_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		if (ret < 0)
			return ret;

		for_each_rtd_codec_dais(rtd, j, codec_dai) {
			unsigned int slot[1];

			snd_soc_dai_set_fmt(codec_dai, SND_SOC_DAIFMT_BC_FC |
				SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_IF);
			/* CS35L41 PLL refclk = SCLK (BCLK) so the amp powers up */
			snd_soc_dai_set_sysclk(codec_dai, CS35L41_CLKID_SCLK,
				SEC_TDM_BCLK_RATE, SND_SOC_CLOCK_IN);
			snd_soc_component_set_sysclk(codec_dai->component,
				CS35L41_CLKID_SCLK, 0, SEC_TDM_BCLK_RATE,
				SND_SOC_CLOCK_IN);
			/* EAR amp on slot 0, SPK amp on slot 1 */
			slot[0] = (codec_dai->component->name_prefix &&
				   !strcmp(codec_dai->component->name_prefix, "EAR"))
				   ? 0 : 1;
			snd_soc_dai_set_channel_map(codec_dai, 0, NULL, 1, slot);
		}
		break;
	}
	case TERTIARY_TDM_TX_0:
		/* sunfish: RT5514 mics on tertiary TDM, capture, 8 slots x
		 * 32 bit @ 48 kHz, as stock. */
		if (!data->is_sunfish)
			break;
		return snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_TER_TDM_IBIT,
			TER_TDM_BCLK_RATE, SNDRV_PCM_STREAM_CAPTURE);
	case TERTIARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_TER_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case QUINARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_QUI_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case SENARY_MI2S_RX:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_SEN_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_RX_0:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT0_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_PLAYBACK);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	case LPI_MI2S_TX_3:
		codec_dai_fmt |= SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_I2S;
		snd_soc_dai_set_sysclk(cpu_dai,
			Q6AFE_LPASS_CLK_ID_INT3_MI2S_IBIT,
			MI2S_BCLK_RATE, SNDRV_PCM_STREAM_CAPTURE);
		snd_soc_dai_set_fmt(cpu_dai, fmt);
		snd_soc_dai_set_fmt(codec_dai, codec_dai_fmt);
		break;
	default:
		break;
	}

	return qcom_snd_sdw_startup(substream);
}

static void sm8250_snd_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	/* The AFE port is stopped by now; the DSP keeps a clock until told. */
	switch (cpu_dai->id) {
	case SECONDARY_TDM_RX_0:
		if (data->is_sunfish)
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_SEC_TDM_IBIT,
				0, SNDRV_PCM_STREAM_PLAYBACK);
		break;
	case TERTIARY_TDM_TX_0:
		if (data->is_sunfish)
			snd_soc_dai_set_sysclk(cpu_dai,
				Q6AFE_LPASS_CLK_ID_TER_TDM_IBIT,
				0, SNDRV_PCM_STREAM_CAPTURE);
		break;
	default:
		break;
	}

	qcom_snd_sdw_shutdown(substream);
}

static int sm8250_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sm8250_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sm8250_snd_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sm8250_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	unsigned int tdm_offset[2] = { 0, 2 };
	unsigned int slim_ch;
	int ret;

	switch (cpu_dai->id) {
	case SLIMBUS_7_RX:
		slim_ch = BT_VOICE_RX_CHANNEL;
		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL, 1, &slim_ch);
		if (ret)
			return ret;
		return snd_soc_dai_set_channel_map(snd_soc_rtd_to_codec(rtd, 0),
						   0, NULL, 1, &slim_ch);
	case SLIMBUS_7_TX:
		slim_ch = BT_VOICE_TX_CHANNEL;
		ret = snd_soc_dai_set_channel_map(cpu_dai, 1, &slim_ch, 0, NULL);
		if (ret)
			return ret;
		return snd_soc_dai_set_channel_map(snd_soc_rtd_to_codec(rtd, 0),
						   1, &slim_ch, 0, NULL);
	case SECONDARY_TDM_RX_0:
		if (!data->is_sunfish)
			break;
		ret = snd_soc_dai_set_tdm_slot(cpu_dai, 0, 0x3, 2, 16);
		if (ret < 0) {
			dev_err(rtd->dev, "failed to set tdm slots: %d\n", ret);
			return ret;
		}

		ret = snd_soc_dai_set_channel_map(cpu_dai, 0, NULL, 2,
						  tdm_offset);
		if (ret < 0) {
			dev_err(rtd->dev, "failed to set channel map: %d\n",
				ret);
			return ret;
		}
		break;
	case TERTIARY_TDM_TX_0: {
		/* tert TDM TX id is odd -> q6afe uses the tx mask/slots.
		 * Each DMIC data line of the RT5514 carries one microphone,
		 * on its left edge: mic 1 on DMIC1 (Stereo1 ADC), mic 2 on
		 * DMIC2 (Stereo2 ADC). As stock, the codec runs plain 8 x
		 * 32-bit TDM (Stereo1 L/R in slots 0/1, Stereo2 L/R in slots
		 * 2/3) and the SoC captures slots 0 and 2. The AFE wants one
		 * slot_mask bit per captured channel (DEVICE_START fails with
		 * ADSP_EFAILED otherwise) and per-channel BYTE offsets in the
		 * frame for the slot mapping (0 and 8 for 32-bit slots 0 and
		 * 2). */
		unsigned int slot[2] = { 0, 8 };
		struct snd_soc_dai *codec_dai;
		int j;

		if (!data->is_sunfish)
			break;

		ret = snd_soc_dai_set_tdm_slot(cpu_dai, BIT(0) | BIT(2), 0, 8, 32);
		if (ret < 0) {
			dev_err(rtd->dev, "failed to set tdm slots: %d\n", ret);
			return ret;
		}

		ret = snd_soc_dai_set_channel_map(cpu_dai, 2, slot, 0, NULL);
		if (ret < 0) {
			dev_err(rtd->dev, "failed to set channel map: %d\n",
				ret);
			return ret;
		}

		for_each_rtd_codec_dais(rtd, j, codec_dai) {
			/* No MCLK on this board: lock the RT5514 PLL to the
			 * TDM bit clock and use it as the 12.288 MHz sysclk. */
			snd_soc_dai_set_pll(codec_dai, 0, RT5514_PLL1_S_BCLK,
				TER_TDM_BCLK_RATE, RT5514_SYSCLK_RATE);
			snd_soc_dai_set_sysclk(codec_dai, RT5514_SCLK_S_PLL1,
				RT5514_SYSCLK_RATE, SND_SOC_CLOCK_IN);
			snd_soc_dai_set_fmt(codec_dai, SND_SOC_DAIFMT_BC_FC |
				SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF);
			snd_soc_dai_set_tdm_slot(codec_dai, 0x1, 0, 8, 32);
		}
		break;
	}
	default:
		break;
	}

	return 0;
}

static const struct snd_soc_ops sm8250_be_ops = {
	.startup = sm8250_snd_startup,
	.shutdown = sm8250_snd_shutdown,
	.hw_params = sm8250_snd_hw_params,
	.hw_free = sm8250_snd_hw_free,
	.prepare = sm8250_snd_prepare,
};

static void sm8250_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->init = sm8250_snd_init;
			link->exit = sm8250_snd_exit;
			link->be_hw_params_fixup = sm8250_be_hw_params_fixup;
			link->ops = &sm8250_be_ops;
		}
	}
}

/*
 * sunfish: each built-in DMIC on the RT5514 has its own load switch, enabled
 * by a PM6150 GPIO. The vendor card turns a switch on only while a capture
 * path uses its microphone; do the same with regulator supply widgets
 * ("vdd-mic1-supply"/"vdd-mic2-supply"), routed to the codec inputs in DT.
 */
static const struct snd_soc_dapm_widget sunfish_snd_widgets[] = {
	SND_SOC_DAPM_REGULATOR_SUPPLY("vdd-mic1", 0, 0),
	SND_SOC_DAPM_REGULATOR_SUPPLY("vdd-mic2", 0, 0),
};

/*
 * The DSP of the RT5514 delivers sound over SPI and not through the ADSP, so
 * its link has no back end.
 */
static void sunfish_add_hotword_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (of_device_is_compatible(link->cpus->of_node, "realtek,rt5514p")) {
			link->dynamic = 0;
			link->nonatomic = 0;
			link->capture_only = 1;
		}
	}
}

static int sunfish_snd_card_probe(struct snd_soc_card *card)
{
	return snd_soc_dapm_new_controls(snd_soc_card_to_dapm(card),
					 sunfish_snd_widgets,
					 ARRAY_SIZE(sunfish_snd_widgets));
}

static int sm8250_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sm8250_snd_data *data;
	const struct sm8250_snd_match_data *mdata;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc_obj(dev, *card);
	if (!card)
		return -ENOMEM;

	card->owner = THIS_MODULE;
	/* Allocate the private data */
	data = devm_kzalloc_obj(dev, *data);
	if (!data)
		return -ENOMEM;

	card->dev = dev;
	dev_set_drvdata(dev, card);
	snd_soc_card_set_drvdata(card, data);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	mdata = of_device_get_match_data(dev);
	if (mdata) {
		card->driver_name = mdata->driver_name;
		data->is_sunfish = mdata->is_sunfish;
	}
	if (data->is_sunfish) {
		card->probe = sunfish_snd_card_probe;
		sunfish_add_hotword_ops(card);
	}
	sm8250_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct sm8250_snd_match_data fp4_data = { .driver_name = "sm7225" };
static const struct sm8250_snd_match_data fp5_data = { .driver_name = "qcm6490" };
static const struct sm8250_snd_match_data dubai_data = { .driver_name = "sm7325" };
static const struct sm8250_snd_match_data qrb2210_data = { .driver_name = "qcm2290" };
static const struct sm8250_snd_match_data qrb4210_data = { .driver_name = "sm4250" };
static const struct sm8250_snd_match_data sdm660_data = { .driver_name = "sdm660" };
static const struct sm8250_snd_match_data sm8250_data = { .driver_name = "sm8250" };
static const struct sm8250_snd_match_data sunfish_data = {
	.driver_name = "sm7150",
	.is_sunfish = true,
};

static const struct of_device_id snd_sm8250_dt_match[] = {
	{ .compatible = "fairphone,fp4-sndcard", .data = &fp4_data },
	{ .compatible = "fairphone,fp5-sndcard", .data = &fp5_data },
	{ .compatible = "google,sunfish-sndcard", .data = &sunfish_data },
	{ .compatible = "motorola,dubai-sndcard", .data = &dubai_data },
	{ .compatible = "qcom,qrb2210-sndcard", .data = &qrb2210_data },
	{ .compatible = "qcom,qrb4210-rb2-sndcard", .data = &qrb4210_data },
	{ .compatible = "qcom,qrb5165-rb5-sndcard", .data = &sm8250_data },
	{ .compatible = "qcom,sdm660-sndcard", .data = &sdm660_data },
	{ .compatible = "qcom,sm8250-sndcard", .data = &sm8250_data },
	{}
};

MODULE_DEVICE_TABLE(of, snd_sm8250_dt_match);

static struct platform_driver snd_sm8250_driver = {
	.probe  = sm8250_platform_probe,
	.driver = {
		.name = "snd-sm8250",
		.of_match_table = snd_sm8250_dt_match,
	},
};
module_platform_driver(snd_sm8250_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("SM8250 ASoC Machine Driver");
MODULE_LICENSE("GPL");
