// SPDX-License-Identifier: GPL-2.0-only
/*
 * collie.c -- SoC audio for the Sharp Zaurus SL-5500
 *
 * The SSP sends TI frames at a 32 fs bit clock, divided from the 64 fs
 * clock of LoCoMo. The PCM audio interface of LoCoMo turns them into the
 * right-justified stream of the PCM1741, whose system clock is the 256 fs
 * MCLK of LoCoMo. Behind the DAC, one channel of an M62332 sets the
 * analog level and two SCOOP lines mute the outputs.
 *
 * Copyright (C) 2026 Koen Kooi
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* 80% of full scale, the vendor default volume. */
#define COLLIE_LEVEL_DEFAULT	204
#define COLLIE_LEVEL_MAX	255

struct collie_audio {
	struct snd_soc_card card;
	struct snd_soc_dai_link dai_link;
	struct snd_soc_dai_link_component cpu;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component platform;
	struct snd_soc_aux_dev aux_dev;
	struct snd_soc_codec_conf codec_conf;
	struct iio_channel *volume;
	struct gpio_descs *mute;
	/* Serialises the level against the output power events */
	struct mutex lock;
	int level;
	bool output_on;
};

/* The vendor rate table: every rate its two oscillators divide down to. */
static const unsigned int collie_rates[] = {
	8000, 11025, 16000, 22050, 24000, 32000, 44100, 48000,
};

static const struct snd_pcm_hw_constraint_list collie_rate_list = {
	.count	= ARRAY_SIZE(collie_rates),
	.list	= collie_rates,
};

static int collie_startup(struct snd_pcm_substream *substream)
{
	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &collie_rate_list);
}

/*
 * The codec sets MCLK through its clock; 64FS follows MCLK, so the SSP
 * only needs to know the ratio. The codec DAI's hw_params() runs before
 * the CPU DAI's, which switches 64FS on.
 */
static int collie_hw_params(struct snd_pcm_substream *substream,
			    struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	unsigned int rate = params_rate(params);
	int ret;

	ret = snd_soc_dai_set_sysclk(codec_dai, 0, 256 * rate, SND_SOC_CLOCK_IN);
	if (ret)
		return ret;

	return snd_soc_dai_set_sysclk(cpu_dai, 0, 64 * rate, SND_SOC_CLOCK_IN);
}

static const struct snd_soc_ops collie_ops = {
	.startup	= collie_startup,
	.hw_params	= collie_hw_params,
};

/*
 * The two ends use different formats: the SSP sends TI frames and the
 * DAC takes right-justified data. The LoCoMo interface converts between
 * them, so each side gets its own format.
 */
static int collie_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	int ret;

	ret = snd_soc_dai_set_fmt(cpu_dai, SND_SOC_DAIFMT_DSP_A |
				  SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_BP_FP);
	if (ret)
		return ret;

	return snd_soc_dai_set_fmt(codec_dai, SND_SOC_DAIFMT_RIGHT_J |
				   SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_CBC_CFC);
}

static void collie_set_mute(struct collie_audio *priv, int mute)
{
	DECLARE_BITMAP(values, 2);

	values[0] = mute ? 3 : 0;
	gpiod_set_array_value_cansleep(priv->mute->ndescs, priv->mute->desc,
				       priv->mute->info, values);
}

/*
 * The vendor driver lowers the level in growing steps 100 us apart
 * before it mutes, to keep the amplifier from clicking.
 */
static void collie_level_ramp_down(struct collie_audio *priv)
{
	int level = priv->level;
	int step = 3;

	while (level > 0) {
		level = level > step ? level - step : 0;
		iio_write_channel_raw(priv->volume, level);
		step <<= 1;
		usleep_range(100, 200);
	}
}

static int collie_output_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_card *card = snd_soc_dapm_to_card(w->dapm);
	struct collie_audio *priv = snd_soc_card_get_drvdata(card);
	int ret = 0;

	guard(mutex)(&priv->lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ret = iio_write_channel_raw(priv->volume, priv->level);
		msleep(10);
		collie_set_mute(priv, 0);
		usleep_range(1000, 1100);
		priv->output_on = true;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		priv->output_on = false;
		collie_level_ramp_down(priv);
		collie_set_mute(priv, 1);
		msleep(50);
		break;
	}

	return ret;
}

static const struct snd_soc_dapm_widget collie_widgets[] = {
	SND_SOC_DAPM_LINE("Output", collie_output_event),
};

static const struct snd_soc_dapm_route collie_routes[] = {
	{ "DACL", NULL, "LoCoMo PAIF" },
	{ "DACR", NULL, "LoCoMo PAIF" },
	{ "Output", NULL, "VOUTL" },
	{ "Output", NULL, "VOUTR" },
};

static int collie_level_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct collie_audio *priv = snd_soc_card_get_drvdata(card);

	guard(mutex)(&priv->lock);
	ucontrol->value.integer.value[0] = priv->level;

	return 0;
}

static int collie_level_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct collie_audio *priv = snd_soc_card_get_drvdata(card);
	long level = ucontrol->value.integer.value[0];
	int ret;

	if (level < 0 || level > COLLIE_LEVEL_MAX)
		return -EINVAL;

	guard(mutex)(&priv->lock);

	if (level == priv->level)
		return 0;

	if (priv->output_on) {
		ret = iio_write_channel_raw(priv->volume, level);
		if (ret)
			return ret;
	}

	priv->level = level;

	return 1;
}

/* The analog curve of the M62332 channel is unknown, so no dB scale. */
static const struct snd_kcontrol_new collie_controls[] = {
	SOC_SINGLE_EXT("Master Playback Volume", SND_SOC_NOPM, 0,
		       COLLIE_LEVEL_MAX, 0, collie_level_get, collie_level_put),
};

static void collie_put_nodes(void *data)
{
	struct collie_audio *priv = data;

	of_node_put(priv->aux_dev.dlc.of_node);
	of_node_put(priv->codec.of_node);
	of_node_put(priv->cpu.of_node);
}

static int collie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link *link;
	struct snd_soc_card *card;
	struct collie_audio *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	priv->level = COLLIE_LEVEL_DEFAULT;

	priv->cpu.of_node = of_parse_phandle(dev->of_node, "cpu-dai", 0);
	priv->codec.of_node = of_parse_phandle(dev->of_node, "audio-codec", 0);
	priv->aux_dev.dlc.of_node = of_parse_phandle(dev->of_node,
						     "audio-interface", 0);

	/*
	 * The card may match components against these nodes for as long as
	 * it exists, so they are released only when the driver unbinds.
	 */
	ret = devm_add_action_or_reset(dev, collie_put_nodes, priv);
	if (ret)
		return ret;

	if (!priv->cpu.of_node)
		return dev_err_probe(dev, -EINVAL, "missing cpu-dai phandle\n");
	if (!priv->codec.of_node)
		return dev_err_probe(dev, -EINVAL, "missing audio-codec phandle\n");
	if (!priv->aux_dev.dlc.of_node)
		return dev_err_probe(dev, -EINVAL,
				     "missing audio-interface phandle\n");

	priv->volume = devm_iio_channel_get(dev, "volume");
	if (IS_ERR(priv->volume))
		return dev_err_probe(dev, PTR_ERR(priv->volume),
				     "cannot get volume channel\n");

	/* Muted until the output powers up. */
	priv->mute = devm_gpiod_get_array(dev, "mute", GPIOD_OUT_HIGH);
	if (IS_ERR(priv->mute))
		return dev_err_probe(dev, PTR_ERR(priv->mute),
				     "cannot get mute GPIOs\n");
	if (priv->mute->ndescs != 2)
		return dev_err_probe(dev, -EINVAL, "need two mute GPIOs\n");

	/* The SSP driver registers a combined CPU DAI and PCM component. */
	priv->platform.of_node = priv->cpu.of_node;
	priv->codec.dai_name = "pcm1741-hifi";

	link = &priv->dai_link;
	link->name = "PCM1741";
	link->stream_name = "PCM1741";
	link->cpus = &priv->cpu;
	link->num_cpus = 1;
	link->codecs = &priv->codec;
	link->num_codecs = 1;
	link->platforms = &priv->platform;
	link->num_platforms = 1;
	link->init = collie_init;
	link->ops = &collie_ops;
	link->playback_only = 1;

	/* The routes name the interface supply with this prefix. */
	priv->codec_conf.dlc.of_node = priv->aux_dev.dlc.of_node;
	priv->codec_conf.name_prefix = "LoCoMo";

	card = &priv->card;
	card->name = "SL-5500";
	card->driver_name = "collie";
	card->owner = THIS_MODULE;
	card->dev = dev;
	card->dai_link = link;
	card->num_links = 1;
	card->aux_dev = &priv->aux_dev;
	card->num_aux_devs = 1;
	card->codec_conf = &priv->codec_conf;
	card->num_configs = 1;
	card->controls = collie_controls;
	card->num_controls = ARRAY_SIZE(collie_controls);
	card->dapm_widgets = collie_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(collie_widgets);
	card->dapm_routes = collie_routes;
	card->num_dapm_routes = ARRAY_SIZE(collie_routes);
	card->fully_routed = true;
	snd_soc_card_set_drvdata(card, priv);

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register card\n");

	return 0;
}

static const struct of_device_id collie_audio_of_match[] = {
	{ .compatible = "sharp,collie-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, collie_audio_of_match);

static struct platform_driver collie_driver = {
	.driver = {
		.name = "collie-audio",
		.pm = &snd_soc_pm_ops,
		.of_match_table = collie_audio_of_match,
	},
	.probe = collie_probe,
};
module_platform_driver(collie_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("ALSA SoC Sharp SL-5500 audio");
MODULE_LICENSE("GPL");
