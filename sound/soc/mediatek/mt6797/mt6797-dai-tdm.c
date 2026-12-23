// SPDX-License-Identifier: GPL-2.0
//
// MediaTek ALSA SoC Audio DAI TDM Control
//
// Stereo output to an external HDMI transmitter: I2S with 32-bit slots,
// BCK = 64 fs and MCK = 128 fs, both divided from one of the audio PLLs.

#include <linux/clk.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>

#include "mt6797-afe-common.h"
#include "mt6797-reg.h"

#define APLL1_CLK	"top_mux_aud_1"
#define APLL2_CLK	"top_mux_aud_2"

/* The transmitter driver assumes 128 fs when it has no MCLK to measure. */
#define TDM_MCK_FS	128
#define TDM_BCK_FS	64

struct mt6797_tdm_priv {
	unsigned long apll_rate[2];
};

static const struct snd_soc_dapm_widget mtk_dai_tdm_widgets[] = {
	SND_SOC_DAPM_CLOCK_SUPPLY(APLL1_CLK),
	SND_SOC_DAPM_CLOCK_SUPPLY(APLL2_CLK),

	SND_SOC_DAPM_SUPPLY_S("aud_22m_clk", 1, AUDIO_TOP_CON0,
			      PDN_22M_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("aud_24m_clk", 1, AUDIO_TOP_CON0,
			      PDN_24M_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("apll1_div0", 2, CLK_AUDDIV_0,
			      APLL1_DIV0_PDN_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("apll2_div0", 2, CLK_AUDDIV_0,
			      APLL2_DIV0_PDN_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("TDM_MCK", 3, CLK_AUDDIV_0,
			      APLL12_DIV4_PDN_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("TDM_BCK", 4, CLK_AUDDIV_0,
			      APLL12_DIVB_PDN_SFT, 1, NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("aud_tdm_clk", 5, AUDIO_TOP_CON0,
			      PDN_TDM_CK_SFT, 1, NULL, 0),
};

/*
 * Both PLLs run while the output is in use, so a stream can change between
 * the 44.1 kHz and the 48 kHz family without a new power sequence.
 */
static const struct snd_soc_dapm_route mtk_dai_tdm_routes[] = {
	{"TDM", NULL, "HDMI"},
	{"TDM", NULL, APLL1_CLK},
	{"TDM", NULL, APLL2_CLK},
	{"TDM", NULL, "aud_22m_clk"},
	{"TDM", NULL, "aud_24m_clk"},
	{"TDM", NULL, "apll1_div0"},
	{"TDM", NULL, "apll2_div0"},
	{"TDM", NULL, "TDM_MCK"},
	{"TDM", NULL, "TDM_BCK"},
	{"TDM", NULL, "aud_tdm_clk"},
};

static int mtk_dai_tdm_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6797_afe_private *afe_priv = afe->platform_priv;
	unsigned int rate = params_rate(params);
	/* APLL1 is for the 44.1 kHz family, APLL2 for all other rates */
	unsigned int apll = rate % 11025 ? 1 : 0;
	unsigned long apll_rate = afe_priv->tdm->apll_rate[apll];
	unsigned int mck_div;

	mck_div = DIV_ROUND_CLOSEST(apll_rate, rate * TDM_MCK_FS);
	if (!mck_div || mck_div > 256) {
		dev_err(afe->dev, "no TDM clock for %u Hz from %lu Hz\n",
			rate, apll_rate);
		return -EINVAL;
	}

	/* APLL / 8 for the AFE engines */
	regmap_update_bits(afe->regmap, CLK_AUDDIV_0,
			   APLL1_CK_DIV0_MASK_SFT | APLL2_CK_DIV0_MASK_SFT |
			   I2S4_MCK_SEL_MASK_SFT,
			   7U << APLL1_CK_DIV0_SFT | 7U << APLL2_CK_DIV0_SFT |
			   apll << I2S4_MCK_SEL_SFT);
	/* BCK is divided from MCK */
	regmap_update_bits(afe->regmap, CLK_AUDDIV_2,
			   APLL12_CK_DIV4_MASK_SFT | APLL12_CK_DIVB_MASK_SFT,
			   (mck_div - 1) << APLL12_CK_DIV4_SFT |
			   (TDM_MCK_FS / TDM_BCK_FS - 1) << APLL12_CK_DIVB_SFT);

	regmap_update_bits(afe->regmap, AUDIO_TOP_CON3,
			   BCK_INVERSE_MASK_SFT, 1 << BCK_INVERSE_SFT);

	/* I2S, two 32-bit slots, inverted LRCK */
	regmap_update_bits(afe->regmap, AFE_TDM_CON1,
			   (u32)~TDM_EN_MASK_SFT,
			   31 << LRCK_TDM_WIDTH_SFT |
			   2 << CHANNEL_BCK_CYCLES_SFT |
			   0 << CHANNEL_NUM_SFT |
			   2 << TDM_WLEN_SFT |
			   1 << LEFT_ALIGN_SFT |
			   1 << DELAY_DATA_SFT |
			   1 << LRCK_INVERSE_SFT);

	/* the first pair of channels on data 0, silence on the others */
	regmap_update_bits(afe->regmap, AFE_TDM_CON2, ST_CH_PAIR_MASK_SFT,
			   0 << ST_CH_PAIR_SOUT0_SFT |
			   4 << ST_CH_PAIR_SOUT1_SFT |
			   4 << ST_CH_PAIR_SOUT2_SFT |
			   4 << ST_CH_PAIR_SOUT3_SFT);
	regmap_update_bits(afe->regmap, AFE_HDMI_CONN0,
			   HDMI_O_0_MASK_SFT | HDMI_O_1_MASK_SFT,
			   0 << HDMI_O_0_SFT | 1 << HDMI_O_1_SFT);

	regmap_update_bits(afe->regmap, AFE_HDMI_OUT_CON0,
			   HDMI_OUT_CH_NUM_MASK_SFT |
			   HDMI_OUT_BIT_WIDTH_MASK_SFT,
			   params_channels(params) << HDMI_OUT_CH_NUM_SFT |
			   1 << HDMI_OUT_BIT_WIDTH_SFT);

	return 0;
}

static int mtk_dai_tdm_trigger(struct snd_pcm_substream *substream, int cmd,
			       struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		/* this also starts the HDMI memory interface */
		regmap_update_bits(afe->regmap, AFE_HDMI_OUT_CON0,
				   HDMI_OUT_ON_MASK_SFT, 1 << HDMI_OUT_ON_SFT);
		regmap_update_bits(afe->regmap, AFE_TDM_CON1,
				   TDM_EN_MASK_SFT, 1 << TDM_EN_SFT);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		regmap_update_bits(afe->regmap, AFE_TDM_CON1,
				   TDM_EN_MASK_SFT, 0);
		regmap_update_bits(afe->regmap, AFE_HDMI_OUT_CON0,
				   HDMI_OUT_ON_MASK_SFT, 0);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops mtk_dai_tdm_ops = {
	.hw_params = mtk_dai_tdm_hw_params,
	.trigger = mtk_dai_tdm_trigger,
};

static struct snd_soc_dai_driver mtk_dai_tdm_driver[] = {
	{
		.name = "TDM",
		.id = MT6797_DAI_TDM,
		.playback = {
			.stream_name = "TDM",
			.channels_min = 2,
			.channels_max = 2,
			.rates = MT6797_TDM_RATES,
			.formats = SNDRV_PCM_FMTBIT_S32_LE,
		},
		.ops = &mtk_dai_tdm_ops,
	},
};

int mt6797_dai_tdm_register(struct mtk_base_afe *afe)
{
	static const char * const names[] = { APLL1_CLK, APLL2_CLK };
	struct mt6797_afe_private *afe_priv = afe->platform_priv;
	struct mtk_base_afe_dai *dai;
	struct clk *clk;
	int i;

	/* Device trees without the PLL clocks have no TDM output. */
	if (of_property_match_string(afe->dev->of_node, "clock-names",
				     APLL1_CLK) < 0)
		return 0;

	afe_priv->tdm = devm_kzalloc_obj(afe->dev, *afe_priv->tdm);
	if (!afe_priv->tdm)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		clk = devm_clk_get(afe->dev, names[i]);
		if (IS_ERR(clk))
			return dev_err_probe(afe->dev, PTR_ERR(clk),
					     "failed to get clock %s\n",
					     names[i]);
		afe_priv->tdm->apll_rate[i] = clk_get_rate(clk);
	}

	dai = devm_kzalloc_obj(afe->dev, *dai);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mtk_dai_tdm_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_tdm_driver);
	dai->dapm_widgets = mtk_dai_tdm_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_tdm_widgets);
	dai->dapm_routes = mtk_dai_tdm_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_tdm_routes);
	return 0;
}
