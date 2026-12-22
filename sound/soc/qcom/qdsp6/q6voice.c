// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
//
// Modem voice call paths on the QDSP6: a passive MVM session shared with the
// modem plus a CVP vocproc on the board's AFE ports. A hostless voice front
// end DAI starts a path once both of its back ends run; the voice mixers
// select the back ends and move a running path to other ports.

#define pr_fmt(fmt) "q6voice: " fmt

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dpcm.h>
#include <dt-bindings/sound/qcom,q6afe.h>
#include <dt-bindings/sound/qcom,q6voice.h>
#include "q6voice.h"

#define Q6VOICE_RX	SNDRV_PCM_STREAM_PLAYBACK
#define Q6VOICE_TX	SNDRV_PCM_STREAM_CAPTURE
#define Q6VOICE_NO_PORT	(-1)

struct q6voice_path {
	/* Serializes start, switch and stop; taken inside the card's pcm_mutex. */
	struct mutex lock;
	struct q6voice_session *mvm;
	struct q6voice_session *cvp;
	/* AFE DAI IDs selected by the voice mixers, per stream direction. */
	int port[2];
	/* The ports and formats of the running vocproc. */
	struct q6voice_port active[2];
	/* The front end while any of its streams is prepared. */
	struct snd_soc_pcm_runtime *fe;
	unsigned int prepared;
};

static struct q6voice_path paths[Q6VOICE_PATH_COUNT];

/* The CVD firmware version selects the vocproc setup commands. */
static int q6voice_cvd_version(void)
{
	char version[32];
	unsigned int major, minor;
	int ret;

	ret = q6mvm_get_cvd_version(version, sizeof(version));
	if (ret)
		return ret;

	if (sscanf(version, "%u.%u", &major, &minor) != 2)
		return -EPROTO;

	if (minor >= 100)
		return -EPROTO;

	return Q6VOICE_CVD(major, minor);
}

static void q6voice_path_release(struct q6voice_path *p)
{
	if (p->cvp)
		q6voice_session_release(p->cvp);
	if (p->mvm)
		q6voice_session_release(p->mvm);
	p->cvp = NULL;
	p->mvm = NULL;
}

/*
 * The format of back end @port as DPCM configured it for @stream of the
 * front end. Called with the card's pcm_mutex held, which keeps the list of
 * back ends stable.
 */
static int q6voice_be_port(struct snd_soc_pcm_runtime *fe, int stream, int port,
			   struct q6voice_port *out)
{
	struct snd_soc_dpcm *dpcm;

	for_each_dpcm_be(fe, stream, dpcm) {
		struct snd_soc_pcm_runtime *be = dpcm->be;
		struct snd_pcm_hw_params *params = &be->dpcm[stream].hw_params;

		if (snd_soc_rtd_to_cpu(be, 0)->id != port)
			continue;
		/* The AFE port runs from the BE's prepare until its hw_free. */
		switch (be->dpcm[stream].state) {
		case SND_SOC_DPCM_STATE_PREPARE:
		case SND_SOC_DPCM_STATE_START:
		case SND_SOC_DPCM_STATE_PAUSED:
		case SND_SOC_DPCM_STATE_STOP:
			break;
		default:
			return -EAGAIN;
		}

		out->id = port;
		out->rate = params_rate(params);
		out->channels = params_channels(params);
		out->bits = params_width(params);
		return 0;
	}

	return -ENODEV;
}

static int q6voice_get_ports(struct q6voice_path *p, struct q6voice_port *ports)
{
	int stream, ret;

	for_each_pcm_streams(stream) {
		if (p->port[stream] == Q6VOICE_NO_PORT)
			return -ENOLINK;
		ret = q6voice_be_port(p->fe, stream, p->port[stream], &ports[stream]);
		if (ret)
			return ret;
	}

	return 0;
}

/* Create, connect and start a vocproc on @ports for the running MVM session. */
static int q6voice_vocproc_start(enum q6voice_path_type path, int cvd,
				 const struct q6voice_port *ports)
{
	struct q6voice_path *p = &paths[path];
	struct q6voice_session *s;
	int ret;

	s = q6cvp_session_create(path, cvd, &ports[Q6VOICE_TX], &ports[Q6VOICE_RX]);
	if (IS_ERR(s))
		return PTR_ERR(s);
	p->cvp = s;

	ret = q6cvp_enable(p->cvp, true);
	if (ret)
		goto err_release;

	ret = q6mvm_attach(p->mvm, p->cvp, true);
	if (ret)
		goto err_disable;

	ret = q6mvm_start(p->mvm, true);
	if (ret)
		goto err_detach;

	p->active[Q6VOICE_RX] = ports[Q6VOICE_RX];
	p->active[Q6VOICE_TX] = ports[Q6VOICE_TX];
	return 0;

err_detach:
	q6mvm_attach(p->mvm, p->cvp, false);
err_disable:
	q6cvp_enable(p->cvp, false);
err_release:
	q6voice_session_release(p->cvp);
	p->cvp = NULL;
	return ret;
}

/* The vendor driver's call end: stop, detach, then destroy the vocproc. */
static int q6voice_vocproc_stop(struct q6voice_path *p)
{
	int ret, err;

	ret = q6mvm_start(p->mvm, false);
	err = q6mvm_attach(p->mvm, p->cvp, false);
	q6voice_session_release(p->cvp);
	p->cvp = NULL;

	return ret ?: err;
}

static int q6voice_path_start(enum q6voice_path_type path)
{
	struct q6voice_path *p = &paths[path];
	struct q6voice_port ports[2];
	struct q6voice_session *s;
	int cvd, ret;

	lockdep_assert_held(&p->lock);

	ret = q6voice_get_ports(p, ports);
	if (ret)
		return ret;

	cvd = q6voice_cvd_version();
	if (cvd < 0)
		return cvd;

	s = q6mvm_session_create(path);
	if (IS_ERR(s))
		return PTR_ERR(s);
	p->mvm = s;

	ret = q6voice_vocproc_start(path, cvd, ports);
	if (ret) {
		q6voice_path_release(p);
		pr_err("%s: start failed: %d\n", q6voice_session_name(path), ret);
		return ret;
	}

	pr_info("%s: started (CVD %d.%d, MVM %u, CVP %u, rx %d %u/%u/%u, tx %d %u/%u/%u)\n",
		q6voice_session_name(path), cvd / 100, cvd % 100, p->mvm->handle,
		p->cvp->handle, ports[Q6VOICE_RX].id, ports[Q6VOICE_RX].rate,
		ports[Q6VOICE_RX].channels, ports[Q6VOICE_RX].bits, ports[Q6VOICE_TX].id,
		ports[Q6VOICE_TX].rate, ports[Q6VOICE_TX].channels, ports[Q6VOICE_TX].bits);
	return 0;
}

static int q6voice_path_stop(enum q6voice_path_type path)
{
	struct q6voice_path *p = &paths[path];
	int ret;

	lockdep_assert_held(&p->lock);
	if (!p->mvm)
		return 0;

	/* Tear down completely even if a step fails; report the first error. */
	ret = p->cvp ? q6voice_vocproc_stop(p) : 0;
	q6voice_path_release(p);

	pr_info("%s: stopped: %d\n", q6voice_session_name(path), ret);
	return ret;
}

/*
 * Move a running path to the back ends the mixers now select, once DPCM has
 * prepared them. The vocproc is rebuilt on the new ports inside the same MVM
 * session: stop, detach and destroy it (already done if its port was
 * disconnected), then create, enable, attach and start one on the new ports.
 */
static void q6voice_path_switch(enum q6voice_path_type path)
{
	struct q6voice_path *p = &paths[path];
	struct q6voice_port ports[2];
	int cvd, ret;

	lockdep_assert_held(&p->lock);
	if (!p->mvm)
		return;

	ret = q6voice_get_ports(p, ports);
	if (ret) {
		if (!p->cvp)
			pr_info("%s: no vocproc until both back ends run: %d\n",
				q6voice_session_name(path), ret);
		return;
	}

	if (p->cvp && ports[Q6VOICE_RX].id == p->active[Q6VOICE_RX].id &&
	    ports[Q6VOICE_TX].id == p->active[Q6VOICE_TX].id)
		return;

	cvd = q6voice_cvd_version();
	ret = cvd < 0 ? cvd : 0;
	if (!ret && p->cvp)
		ret = q6voice_vocproc_stop(p);
	if (!ret)
		ret = q6voice_vocproc_start(path, cvd, ports);
	if (ret) {
		pr_err("%s: switch to rx %d tx %d failed: %d\n", q6voice_session_name(path),
		       ports[Q6VOICE_RX].id, ports[Q6VOICE_TX].id, ret);
		if (p->cvp)
			q6voice_vocproc_stop(p);
		q6voice_path_release(p);
		return;
	}

	pr_info("%s: switched (CVP %u, rx %d, tx %d)\n", q6voice_session_name(path),
		p->cvp->handle, ports[Q6VOICE_RX].id, ports[Q6VOICE_TX].id);
}

static enum q6voice_path_type q6voice_dai_path(unsigned int dai_id)
{
	switch (dai_id) {
	case CS_VOICE:
		return Q6VOICE_PATH_VOICE;
	case VOICEMMODE1:
		return Q6VOICE_PATH_VOICEMMODE1;
	}

	return Q6VOICE_PATH_COUNT;
}

/*
 * DPCM prepares the back ends, which starts their AFE ports, before the front
 * end. Start the path when both streams of the hostless front end are
 * prepared, so both of its ports run.
 */
static int q6voice_dai_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	enum q6voice_path_type path = q6voice_dai_path(dai->driver->id);
	struct q6voice_path *p = &paths[path];

	guard(mutex)(&p->lock);
	p->fe = snd_soc_substream_to_rtd(substream);
	p->prepared |= BIT(substream->stream);
	if (p->mvm || p->prepared != (BIT(Q6VOICE_RX) | BIT(Q6VOICE_TX)))
		return 0;

	return q6voice_path_start(path);
}

/* The front end is freed before its back ends: stop while the ports still run. */
static int q6voice_dai_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	enum q6voice_path_type path = q6voice_dai_path(dai->driver->id);
	struct q6voice_path *p = &paths[path];
	int ret;

	guard(mutex)(&p->lock);
	p->prepared &= ~BIT(substream->stream);
	ret = q6voice_path_stop(path);
	if (!p->prepared)
		p->fe = NULL;

	return ret;
}

static const struct snd_soc_dai_ops q6voice_dai_ops = {
	.prepare = q6voice_dai_prepare,
	.hw_free = q6voice_dai_hw_free,
};

/* The modem codes the speech; these constraints only describe the hostless PCM. */
#define Q6VOICE_DAI_STREAM(sname) {					\
	.stream_name = sname,						\
	.formats = SNDRV_PCM_FMTBIT_S16_LE,				\
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |		\
		 SNDRV_PCM_RATE_48000,					\
	.rate_min = 8000,						\
	.rate_max = 48000,						\
	.channels_min = 1,						\
	.channels_max = 2,						\
}

static struct snd_soc_dai_driver q6voice_dais[] = {
	{
		.id = VOICEMMODE1,
		.name = "VOICEMMODE1",
		.playback = Q6VOICE_DAI_STREAM("VOICEMMODE1 Playback"),
		.capture = Q6VOICE_DAI_STREAM("VOICEMMODE1 Capture"),
		.ops = &q6voice_dai_ops,
	},
};

/* No data moves through the front end; the PCM only needs a valid buffer size. */
static const struct snd_pcm_hardware q6voice_pcm_hardware = {
	.info = SNDRV_PCM_INFO_INTERLEAVED,
	.buffer_bytes_max = 4096 * 2,
	.period_bytes_min = 2048,
	.period_bytes_max = 4096,
	.periods_min = 2,
	.periods_max = 4,
};

static int q6voice_pcm_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	substream->runtime->hw = q6voice_pcm_hardware;
	return 0;
}

static int q6voice_mixer_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol,
			     int stream)
{
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	struct q6voice_path *p = &paths[q6voice_dai_path(mc->shift)];

	guard(mutex)(&p->lock);
	ucontrol->value.integer.value[0] = p->port[stream] == mc->reg;
	return 0;
}

/*
 * One back end per direction. DPCM starts and stops the back ends; a running
 * path then follows them.
 */
static int q6voice_mixer_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol,
			     int stream)
{
	struct snd_soc_dapm_context *dapm = snd_soc_dapm_kcontrol_to_dapm(kcontrol);
	struct soc_mixer_control *mc = (struct soc_mixer_control *)kcontrol->private_value;
	enum q6voice_path_type path = q6voice_dai_path(mc->shift);
	struct q6voice_path *p = &paths[path];
	bool connect = ucontrol->value.integer.value[0];
	struct snd_soc_card *card = snd_soc_dapm_to_card(dapm);

	scoped_guard(mutex, &p->lock) {
		bool connected = p->port[stream] == mc->reg;
		int ret;

		if (connected == connect)
			return 0;
		/* Disconnect the other back end first. */
		if (connect && p->port[stream] != Q6VOICE_NO_PORT)
			return -EBUSY;
		p->port[stream] = connect ? mc->reg : Q6VOICE_NO_PORT;

		/*
		 * Take the vocproc off a port before DPCM stops it, as the
		 * vendor driver disables the device when its mixer is cleared.
		 */
		if (!connect && p->cvp && p->active[stream].id == mc->reg) {
			ret = q6voice_vocproc_stop(p);
			pr_info("%s: vocproc stopped, port %d disconnected: %d\n",
				q6voice_session_name(path), mc->reg, ret);
		}
	}

	snd_soc_dapm_mixer_update_power(dapm, kcontrol, connect, NULL);

	snd_soc_dpcm_mutex_lock(card);
	scoped_guard(mutex, &p->lock)
		q6voice_path_switch(path);
	snd_soc_dpcm_mutex_unlock(card);

	return 1;
}

static int q6voice_rx_mixer_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_mixer_get(kcontrol, ucontrol, Q6VOICE_RX);
}

static int q6voice_rx_mixer_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_mixer_put(kcontrol, ucontrol, Q6VOICE_RX);
}

static int q6voice_tx_mixer_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_mixer_get(kcontrol, ucontrol, Q6VOICE_TX);
}

static int q6voice_tx_mixer_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	return q6voice_mixer_put(kcontrol, ucontrol, Q6VOICE_TX);
}

/* reg: the back end's AFE DAI ID, shift: the voice DAI ID. */
#define Q6VOICE_RX_MIXER(xname, port, dai)				\
	SOC_SINGLE_EXT(xname, port, dai, 1, 0, q6voice_rx_mixer_get, q6voice_rx_mixer_put)
#define Q6VOICE_TX_MIXER(xname, port, dai)				\
	SOC_SINGLE_EXT(xname, port, dai, 1, 0, q6voice_tx_mixer_get, q6voice_tx_mixer_put)

/* ponytail: only the a52q back ends; add a mixer per port as boards need them. */
static const struct snd_kcontrol_new quin_mi2s_rx_mixer[] = {
	Q6VOICE_RX_MIXER("VoiceMMode1", QUINARY_MI2S_RX, VOICEMMODE1),
};

static const struct snd_kcontrol_new rx_codec_dma_rx_0_mixer[] = {
	Q6VOICE_RX_MIXER("VoiceMMode1", RX_CODEC_DMA_RX_0, VOICEMMODE1),
};

static const struct snd_kcontrol_new voicemmode1_tx_mixer[] = {
	Q6VOICE_TX_MIXER("TX_CODEC_DMA_TX_3", TX_CODEC_DMA_TX_3, VOICEMMODE1),
};

static const struct snd_soc_dapm_widget q6voice_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("VOICEMMODE1_DL1", "VOICEMMODE1 Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("VOICEMMODE1_UL1", "VOICEMMODE1 Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_MIXER("QUIN_MI2S_RX Voice Mixer", SND_SOC_NOPM, 0, 0,
			   quin_mi2s_rx_mixer, ARRAY_SIZE(quin_mi2s_rx_mixer)),
	SND_SOC_DAPM_MIXER("RX_CODEC_DMA_RX_0 Voice Mixer", SND_SOC_NOPM, 0, 0,
			   rx_codec_dma_rx_0_mixer, ARRAY_SIZE(rx_codec_dma_rx_0_mixer)),
	SND_SOC_DAPM_MIXER("VoiceMMode1 Capture Mixer", SND_SOC_NOPM, 0, 0,
			   voicemmode1_tx_mixer, ARRAY_SIZE(voicemmode1_tx_mixer)),
};

/* The back end widgets belong to q6afe-dai. */
static const struct snd_soc_dapm_route q6voice_dapm_routes[] = {
	{ "QUIN_MI2S_RX Voice Mixer", "VoiceMMode1", "VOICEMMODE1_DL1" },
	{ "QUIN_MI2S_RX", NULL, "QUIN_MI2S_RX Voice Mixer" },
	{ "RX_CODEC_DMA_RX_0 Voice Mixer", "VoiceMMode1", "VOICEMMODE1_DL1" },
	{ "RX_CODEC_DMA_RX_0", NULL, "RX_CODEC_DMA_RX_0 Voice Mixer" },
	{ "VoiceMMode1 Capture Mixer", "TX_CODEC_DMA_TX_3", "TX_CODEC_DMA_TX_3" },
	{ "VOICEMMODE1_UL1", NULL, "VoiceMMode1 Capture Mixer" },
};

/*
 * The mixer controls keep the AFE DAI ID in reg; DAPM reads it once for the
 * initial state, which is disconnected. Nothing is written.
 */
static unsigned int q6voice_reg_read(struct snd_soc_component *component, unsigned int reg)
{
	return 0;
}

static int q6voice_reg_write(struct snd_soc_component *component, unsigned int reg,
			     unsigned int val)
{
	return 0;
}

/* DT names the front end by its VOICEMMODE1/CS_VOICE id, not by its index in q6voice_dais[]. */
static int q6voice_of_xlate_dai_name(struct snd_soc_component *component,
				     const struct of_phandle_args *args,
				     const char **dai_name)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(q6voice_dais); i++) {
		if (q6voice_dais[i].id == args->args[0]) {
			*dai_name = q6voice_dais[i].name;
			return 0;
		}
	}

	return -EINVAL;
}

static const struct snd_soc_component_driver q6voice_dai_component = {
	.name = "q6voice-dai",
	.open = q6voice_pcm_open,
	.dapm_widgets = q6voice_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(q6voice_dapm_widgets),
	.dapm_routes = q6voice_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(q6voice_dapm_routes),
	.read = q6voice_reg_read,
	.write = q6voice_reg_write,
	.of_xlate_dai_name = q6voice_of_xlate_dai_name,
	/* The routes need the q6afe-dai widgets. */
	.probe_order = SND_SOC_COMP_ORDER_LATE,
};

static int q6voice_dai_probe(struct platform_device *pdev)
{
	return devm_snd_soc_register_component(&pdev->dev, &q6voice_dai_component,
					       q6voice_dais, ARRAY_SIZE(q6voice_dais));
}

static const struct of_device_id q6voice_dai_match[] = {
	{ .compatible = "qcom,q6voice-dais" },
	{ }
};
MODULE_DEVICE_TABLE(of, q6voice_dai_match);

static struct platform_driver q6voice_dai_driver = {
	.driver = {
		.name = "q6voice-dai",
		.of_match_table = q6voice_dai_match,
	},
	.probe = q6voice_dai_probe,
};

static int __init q6voice_init(void)
{
	enum q6voice_path_type path;
	int ret;

	for (path = 0; path < Q6VOICE_PATH_COUNT; path++) {
		mutex_init(&paths[path].lock);
		paths[path].port[Q6VOICE_RX] = Q6VOICE_NO_PORT;
		paths[path].port[Q6VOICE_TX] = Q6VOICE_NO_PORT;
	}

	ret = apr_driver_register(&q6mvm_driver);
	if (ret)
		return ret;

	ret = apr_driver_register(&q6cvp_driver);
	if (ret)
		goto err_mvm;

	ret = platform_driver_register(&q6voice_dai_driver);
	if (ret)
		goto err_cvp;

	return 0;

err_cvp:
	apr_driver_unregister(&q6cvp_driver);
err_mvm:
	apr_driver_unregister(&q6mvm_driver);
	return ret;
}
module_init(q6voice_init);

static void __exit q6voice_exit(void)
{
	/* The card holds a module reference while it uses the DAIs: no path runs here. */
	platform_driver_unregister(&q6voice_dai_driver);
	apr_driver_unregister(&q6cvp_driver);
	apr_driver_unregister(&q6mvm_driver);
}
module_exit(q6voice_exit);

MODULE_DESCRIPTION("Qualcomm QDSP6 modem voice call paths");
MODULE_LICENSE("GPL");
