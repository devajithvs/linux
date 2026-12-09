// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2022, Linaro Limited

#include <dt-bindings/sound/qcom,q6afe.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/string.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <linux/soundwire/sdw.h>
#include <sound/jack.h>
#include <linux/input-event-codes.h>
#include "qdsp6/q6afe.h"
#include "common.h"
#include "sdw.h"

struct sc8280xp_snd_data {
	bool stream_prepared[AFE_PORT_MAX];
	struct snd_soc_card *card;
	struct snd_soc_jack jack;
	struct snd_soc_jack dp_jack[8];
	bool jack_setup;
	bool voice_capture_power;
	bool voice_capture_bus;
	struct snd_soc_pcm_runtime *voice_tx_rtd;
};

/*
 * Hold the codec-DMA TX capture route powered while the voice graph runs.
 *
 * The ADSP's codec-DMA TX source reads the WCD937x over SoundWire through the
 * LPASS TX macro; DAPM powers that route only when a capture stream is
 * active, and the voice-graph daemon drives the ADSP directly with no ASoC
 * stream (F0674: the TX graph opens, configures and prepares, GRAPH_START is
 * AR_EFAILED, and every route widget stays Off).  F0675 showed that
 * force-enabling the route's supplies powers only those supplies.
 *
 * So the control does what a capture PCM open does: it applies the board
 * UCM's "Mic" EnableSequence to the card's own controls and sends the WCD
 * Capture link's capture stream start event, which makes DAPM power the whole
 * AMIC1/AMIC3 -> ADC1/ADC2 -> DEC0/DEC1 -> TX_AIF1 CAP -> TX_AIF1 Capture
 * path.  Writing 0 stops the stream and releases the route.  A control
 * missing on another card is warned and skipped.
 */
struct sc8280xp_voice_ctl {
	const char *name;
	unsigned int value;
};

/*
 * The board UCM's "Mic" EnableSequence (HiFi.conf), the route the working
 * arecord sets.  Enum values are the item indices: TX DECx MUX SWR_MIC = 1,
 * TX SMIC MUX0 SWR_MIC4 = 5, TX SMIC MUX1 SWR_MIC0 = 1, ADC2 MUX INP3 = 1.
 */
static const struct sc8280xp_voice_ctl sc8280xp_voice_capture_route[] = {
	{ "ADC1 Switch", 1 },
	{ "ADC1_MIXER Switch", 1 },
	{ "ADC2 MUX", 1 },		/* INP3: AMIC3 */
	{ "ADC2 Switch", 1 },
	{ "ADC2_MIXER Switch", 1 },
	{ "ADC1 Volume", 6 },
	{ "ADC2 Volume", 6 },
	{ "TX DEC0 MUX", 1 },		/* SWR_MIC */
	{ "TX SMIC MUX0", 5 },		/* SWR_MIC4 */
	{ "TX_AIF1_CAP Mixer DEC0", 1 },
	{ "TX DEC1 MUX", 1 },		/* SWR_MIC */
	{ "TX SMIC MUX1", 1 },		/* SWR_MIC0 */
	{ "TX_AIF1_CAP Mixer DEC1", 1 },
	{ "TX_DEC0 Volume", 84 },
	{ "TX_DEC1 Volume", 84 },
	{ "MultiMedia2 Mixer TX_CODEC_DMA_TX_3", 1 },
};

/* The UCM "Mic" DisableSequence's routing half; volumes are left alone. */
static const struct sc8280xp_voice_ctl sc8280xp_voice_capture_release[] = {
	{ "MultiMedia2 Mixer TX_CODEC_DMA_TX_3", 0 },
	{ "TX_AIF1_CAP Mixer DEC1", 0 },
	{ "TX SMIC MUX1", 0 },
	{ "TX DEC1 MUX", 0 },
	{ "TX_AIF1_CAP Mixer DEC0", 0 },
	{ "TX SMIC MUX0", 0 },
	{ "TX DEC0 MUX", 0 },
	{ "ADC2_MIXER Switch", 0 },
	{ "ADC2 Switch", 0 },
	{ "ADC1_MIXER Switch", 0 },
	{ "ADC1 Switch", 0 },
};

static void sc8280xp_voice_apply_route(struct snd_soc_card *card,
				       const struct sc8280xp_voice_ctl *route,
				       size_t count)
{
	struct snd_ctl_elem_value uctl;
	struct snd_kcontrol *kctl;
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		kctl = snd_soc_card_get_kcontrol(card, route[i].name);
		if (!kctl || !kctl->put) {
			dev_warn(card->dev, "voice capture: no control '%s'\n",
				 route[i].name);
			continue;
		}

		memset(&uctl, 0, sizeof(uctl));
		uctl.id = kctl->id;
		uctl.value.integer.value[0] = route[i].value;
		uctl.value.enumerated.item[0] = route[i].value;

		ret = kctl->put(kctl, &uctl);
		if (ret < 0)
			dev_warn(card->dev, "voice capture: '%s' = %u: %d\n",
				 route[i].name, route[i].value, ret);
	}
}

static int sc8280xp_voice_capture_power_get(struct snd_kcontrol *kcontrol,
					    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(card);

	ucontrol->value.integer.value[0] = data->voice_capture_power;

	return 0;
}

/*
 * (b): the WCD937x SDW slave and the SoundWire TX master are runtime-suspended
 * while nothing streams; force-enabling the LPASS macro pins alone does not
 * power the bus or the codec.  Resume both with the control and release them
 * with it.  The slave's parent is the SoundWire master device.
 */
static int sc8280xp_voice_capture_power_bus(bool on)
{
	struct snd_soc_component *codec;
	struct device *master;
	int ret;

	codec = snd_soc_lookup_component_by_name("wcd937x_codec");
	if (!codec)
		return -ENODEV;
	master = codec->dev->parent;
	if (on) {
		ret = pm_runtime_get_sync(codec->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(codec->dev);
			return ret;
		}
		if (master) {
			ret = pm_runtime_get_sync(master);
			if (ret < 0) {
				pm_runtime_put_noidle(master);
				pm_runtime_put_sync(codec->dev);
				return ret;
			}
		}
	} else {
		if (master)
			pm_runtime_put_sync(master);
		pm_runtime_put_sync(codec->dev);
	}

	return 0;
}

static void sc8280xp_voice_capture_bus_release(struct sc8280xp_snd_data *data)
{
	if (!data->voice_capture_bus)
		return;

	sc8280xp_voice_capture_power_bus(false);
	data->voice_capture_bus = false;
}

static int sc8280xp_voice_capture_power_put(struct snd_kcontrol *kcontrol,
					    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(card);
	bool on = ucontrol->value.integer.value[0];
	int bus_ret;

	if (on == data->voice_capture_power)
		return 0;

	if (on) {
		bus_ret = sc8280xp_voice_capture_power_bus(true);
		if (!bus_ret) {
			data->voice_capture_bus = true;
		} else if (bus_ret != -ENODEV) {
			dev_warn(card->dev, "voice capture bus power: %d\n",
				 bus_ret);
		}

		sc8280xp_voice_apply_route(card, sc8280xp_voice_capture_route,
					   ARRAY_SIZE(sc8280xp_voice_capture_route));

		if (!data->voice_tx_rtd) {
			dev_warn(card->dev,
				 "voice capture: no WCD Capture link\n");
			sc8280xp_voice_capture_bus_release(data);
			return -ENODEV;
		}

		snd_soc_dapm_stream_event(data->voice_tx_rtd,
					  SNDRV_PCM_STREAM_CAPTURE,
					  SND_SOC_DAPM_STREAM_START);
		data->voice_capture_power = true;

		return 1;
	}

	if (data->voice_tx_rtd)
		snd_soc_dapm_stream_event(data->voice_tx_rtd,
					  SNDRV_PCM_STREAM_CAPTURE,
					  SND_SOC_DAPM_STREAM_STOP);
	sc8280xp_voice_apply_route(card, sc8280xp_voice_capture_release,
				   ARRAY_SIZE(sc8280xp_voice_capture_release));
	sc8280xp_voice_capture_bus_release(data);
	data->voice_capture_power = false;

	return 1;
}

static const struct snd_kcontrol_new sc8280xp_voice_capture_controls[] = {
	SOC_SINGLE_EXT("Voice Capture Power", SND_SOC_NOPM, 0, 1, 0,
		       sc8280xp_voice_capture_power_get,
		       sc8280xp_voice_capture_power_put),
};

static int sc8280xp_late_probe(struct snd_soc_card *card)
{
	return snd_soc_add_card_controls(card, sc8280xp_voice_capture_controls,
					 ARRAY_SIZE(sc8280xp_voice_capture_controls));
}

static int sc8280xp_snd_init(struct snd_soc_pcm_runtime *rtd)
{
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_card *card = rtd->card;
	struct snd_soc_jack *dp_jack  = NULL;
	int dp_pcm_id = 0;

	/* The link whose capture stream is the WCD937x TX macro's DAI. */
	if (cpu_dai->id == TX_CODEC_DMA_TX_3)
		data->voice_tx_rtd = rtd;

	switch (cpu_dai->id) {
	case PRIMARY_MI2S_RX...QUATERNARY_MI2S_TX:
	case QUINARY_MI2S_RX...QUINARY_MI2S_TX:
		snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_BP_FP);
		break;
	case WSA_CODEC_DMA_RX_0:
	case WSA_CODEC_DMA_RX_1:
		/*
		 * Set limit of -3 dB on Digital Volume and 0 dB on PA Volume
		 * to reduce the risk of speaker damage until we have active
		 * speaker protection in place.
		 */
		snd_soc_limit_volume(card, "WSA_RX0 Digital Volume", 81);
		snd_soc_limit_volume(card, "WSA_RX1 Digital Volume", 81);
		snd_soc_limit_volume(card, "SpkrLeft PA Volume", 17);
		snd_soc_limit_volume(card, "SpkrRight PA Volume", 17);
		break;
	case DISPLAY_PORT_RX_0:
		/* DISPLAY_PORT dai ids are not contiguous */
		dp_pcm_id = 0;
		dp_jack = &data->dp_jack[dp_pcm_id];
		break;
	case DISPLAY_PORT_RX_1 ... DISPLAY_PORT_RX_7:
		dp_pcm_id = cpu_dai->id - DISPLAY_PORT_RX_1 + 1;
		dp_jack = &data->dp_jack[dp_pcm_id];
		break;
	default:
		break;
	}

	if (dp_jack)
		return qcom_snd_dp_jack_setup(rtd, dp_jack, dp_pcm_id);

	return qcom_snd_wcd_jack_setup(rtd, &data->jack, &data->jack_setup);
}

static int sc8280xp_be_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_interval *rate = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_RATE);
	struct snd_interval *channels = hw_param_interval(params,
					SNDRV_PCM_HW_PARAM_CHANNELS);
	struct snd_mask *fmt = hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT);

	rate->min = rate->max = 48000;
	channels->min = 2;
	channels->max = 2;
	switch (cpu_dai->id) {
	case SECONDARY_MI2S_RX:
		/*
		 * The TFA9873 pair on the secondary MI2S takes its format from
		 * NXP's container, and this board's copy programs 32-bit slots
		 * in a two-slot frame (TDMSSIZE/TDMSLLN 31, TDMSLOTS 1,
		 * AUDFS 8 = 48 kHz): a 2-channel 32-bit I2S frame is exactly
		 * that, and the MI2S bit clock follows it (q6apm-lpass-dais.c
		 * votes rate * channels * 32 for widths above 16).
		 */
		snd_mask_none(fmt);
		snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S32_LE);
		break;
	case TX_CODEC_DMA_TX_0:
	case TX_CODEC_DMA_TX_1:
	case TX_CODEC_DMA_TX_2:
	case TX_CODEC_DMA_TX_3:
		channels->min = 1;
		fallthrough;
	default:
		/*
		 * snd_mask_set_format() sets a bit and leaves the rest, and
		 * params_format() reports the lowest set bit: the default has
		 * to replace the set, not join it.
		 */
		snd_mask_none(fmt);
		snd_mask_set_format(fmt, SNDRV_PCM_FORMAT_S16_LE);
		break;
	}


	return 0;
}

static int sc8280xp_snd_prepare(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);

	return qcom_snd_sdw_prepare(substream, &data->stream_prepared[cpu_dai->id]);
}

static int sc8280xp_snd_hw_free(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct sc8280xp_snd_data *data = snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);

	return qcom_snd_sdw_hw_free(substream, &data->stream_prepared[cpu_dai->id]);
}

static const struct snd_soc_ops sc8280xp_be_ops = {
	.startup = qcom_snd_sdw_startup,
	.shutdown = qcom_snd_sdw_shutdown,
	.hw_free = sc8280xp_snd_hw_free,
	.prepare = sc8280xp_snd_prepare,
};

static void sc8280xp_add_be_ops(struct snd_soc_card *card)
{
	struct snd_soc_dai_link *link;
	int i;

	for_each_card_prelinks(card, i, link) {
		if (link->no_pcm == 1) {
			link->init = sc8280xp_snd_init;
			link->be_hw_params_fixup = sc8280xp_be_hw_params_fixup;
			link->ops = &sc8280xp_be_ops;
		}
	}
}

static int sc8280xp_platform_probe(struct platform_device *pdev)
{
	struct snd_soc_card *card;
	struct sc8280xp_snd_data *data;
	struct device *dev = &pdev->dev;
	int ret;

	card = devm_kzalloc(dev, sizeof(*card), GFP_KERNEL);
	if (!card)
		return -ENOMEM;
	card->owner = THIS_MODULE;
	/* Allocate the private data */
	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	card->dev = dev;
	dev_set_drvdata(dev, card);
	snd_soc_card_set_drvdata(card, data);
	ret = qcom_snd_parse_of(card);
	if (ret)
		return ret;

	card->driver_name = of_device_get_match_data(dev);
	card->late_probe = sc8280xp_late_probe;
	sc8280xp_add_be_ops(card);
	return devm_snd_soc_register_card(dev, card);
}

static const struct of_device_id snd_sc8280xp_dt_match[] = {
	{.compatible = "qcom,kaanapali-sndcard", "kaanapali"},
	{.compatible = "qcom,qcm6490-idp-sndcard", "qcm6490"},
	{.compatible = "qcom,qcs615-sndcard", "qcs615"},
	{.compatible = "qcom,qcs6490-rb3gen2-sndcard", "qcs6490"},
	{.compatible = "qcom,qcs8275-sndcard", "qcs8300"},
	{.compatible = "qcom,qcs9075-sndcard", "sa8775p"},
	{.compatible = "qcom,qcs9100-sndcard", "sa8775p"},
	{.compatible = "qcom,sc8280xp-sndcard", "sc8280xp"},
	{.compatible = "qcom,sm7675-sndcard", "sm7675"},
	{.compatible = "qcom,sm8450-sndcard", "sm8450"},
	{.compatible = "qcom,sm8550-sndcard", "sm8550"},
	{.compatible = "qcom,sm8650-sndcard", "sm8650"},
	{.compatible = "qcom,sm8750-sndcard", "sm8750"},
	{}
};

MODULE_DEVICE_TABLE(of, snd_sc8280xp_dt_match);

static struct platform_driver snd_sc8280xp_driver = {
	.probe  = sc8280xp_platform_probe,
	.driver = {
		.name = "snd-sc8280xp",
		.of_match_table = snd_sc8280xp_dt_match,
	},
};
module_platform_driver(snd_sc8280xp_driver);
MODULE_AUTHOR("Srinivas Kandagatla <srinivas.kandagatla@linaro.org");
MODULE_DESCRIPTION("SC8280XP ASoC Machine Driver");
MODULE_LICENSE("GPL");
