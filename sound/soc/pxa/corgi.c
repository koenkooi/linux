// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * corgi.c -- SoC audio for the Sharp Zaurus SL-C7x0 and SL-5600
 *
 * Copyright 2005 Wolfson Microelectronics PLC.
 * Copyright 2005 Openedhand Ltd.
 *
 * Authors: Liam Girdwood <lrg@slimlogic.co.uk>
 *          Richard Purdie <richard@openedhand.com>
 *
 * A WM8731 on I2C and the PXA I2S controller as bit and frame clock
 * master. The SL-C7x0 (corgi, shepherd, husky) and the SL-5600 (poodle)
 * differ only in their jack functions, their endpoints and the chip
 * that carries the board lines.
 */

#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <sound/core.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-card.h>

#include "../codecs/wm8731.h"
#include "pxa2xx-i2s.h"

struct corgi_audio;

struct corgi_variant {
	const char *card_name;
	const struct snd_soc_dapm_widget *widgets;
	unsigned int num_widgets;
	const struct snd_soc_dapm_route *routes;
	unsigned int num_routes;
	const struct snd_kcontrol_new *controls;
	unsigned int num_controls;
	void (*jack_control)(struct corgi_audio *priv,
			     struct snd_soc_dapm_context *dapm);
	int spk_on;
	bool has_mic;
};

struct corgi_audio {
	struct snd_soc_card card;
	struct snd_soc_dai_link dai_link;
	struct snd_soc_dai_link_component cpu;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component platform;
	const struct corgi_variant *variant;
	struct gpio_desc *speaker;
	struct gpio_desc *mic;
	struct gpio_descs *mute;
	struct snd_soc_jack hp_jack;
	struct snd_soc_jack_gpio hp_jack_gpio;
	int jack_func;
	int spk_func;
};

static void corgi_mute(struct corgi_audio *priv, int left, int right)
{
	gpiod_set_value_cansleep(priv->mute->desc[0], left);
	gpiod_set_value_cansleep(priv->mute->desc[1], right);
}

#define CORGI_HP	0
#define CORGI_MIC	1
#define CORGI_LINE	2
#define CORGI_HEADSET	3
#define CORGI_OFF	4

static void corgi_jack_control(struct corgi_audio *priv,
			       struct snd_soc_dapm_context *dapm)
{
	switch (priv->jack_func) {
	case CORGI_HP:
		corgi_mute(priv, 0, 0);
		snd_soc_dapm_disable_pin_unlocked(dapm, "Mic Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Line Jack");
		snd_soc_dapm_enable_pin_unlocked(dapm, "Headphone Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headset Jack");
		break;
	case CORGI_MIC:
		corgi_mute(priv, 1, 1);
		snd_soc_dapm_enable_pin_unlocked(dapm, "Mic Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Line Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headphone Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headset Jack");
		break;
	case CORGI_LINE:
		corgi_mute(priv, 1, 1);
		snd_soc_dapm_disable_pin_unlocked(dapm, "Mic Jack");
		snd_soc_dapm_enable_pin_unlocked(dapm, "Line Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headphone Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headset Jack");
		break;
	case CORGI_HEADSET:
		corgi_mute(priv, 1, 0);
		snd_soc_dapm_enable_pin_unlocked(dapm, "Mic Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Line Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headphone Jack");
		snd_soc_dapm_enable_pin_unlocked(dapm, "Headset Jack");
		break;
	case CORGI_OFF:
		corgi_mute(priv, 1, 1);
		snd_soc_dapm_disable_pin_unlocked(dapm, "Mic Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Line Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headphone Jack");
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headset Jack");
		break;
	}
}

#define POODLE_HP	1

static void poodle_jack_control(struct corgi_audio *priv,
				struct snd_soc_dapm_context *dapm)
{
	if (priv->jack_func == POODLE_HP) {
		corgi_mute(priv, 0, 0);
		snd_soc_dapm_enable_pin_unlocked(dapm, "Headphone Jack");
	} else {
		corgi_mute(priv, 1, 1);
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headphone Jack");
	}
}

static void corgi_ext_control(struct corgi_audio *priv)
{
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(&priv->card);

	snd_soc_dapm_mutex_lock(dapm);

	priv->variant->jack_control(priv, dapm);

	if (priv->spk_func == priv->variant->spk_on)
		snd_soc_dapm_enable_pin_unlocked(dapm, "Ext Spk");
	else
		snd_soc_dapm_disable_pin_unlocked(dapm, "Ext Spk");

	snd_soc_dapm_sync_unlocked(dapm);

	snd_soc_dapm_mutex_unlock(dapm);
}

static int corgi_startup(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	int ret;

	corgi_ext_control(snd_soc_card_get_drvdata(rtd->card));

	/*
	 * The codec driver limits the rates to those of the system clock it
	 * was last told. Forget the one of the previous stream.
	 */
	if (!snd_soc_dai_active(codec_dai)) {
		ret = snd_soc_dai_set_sysclk(codec_dai, WM8731_SYSCLK_XTAL, 0,
					     SND_SOC_CLOCK_IN);
		if (ret < 0)
			return ret;
	}

	return snd_pcm_hw_constraint_minmax(substream->runtime,
					    SNDRV_PCM_HW_PARAM_RATE,
					    8000, 48000);
}

/* A muted headphone output draws more current than an unmuted one. */
static void corgi_shutdown(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);

	corgi_mute(snd_soc_card_get_drvdata(rtd->card), 0, 0);
}

static int corgi_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	unsigned int clk;
	int ret;

	/*
	 * The I2S controller supplies 256 fs at every rate. The codec driver
	 * only knows system clocks of 11 to 18 MHz; without one it sets the
	 * codec to 256 fs, which is right for the other rates.
	 */
	switch (params_rate(params)) {
	case 48000:
		clk = 12288000;
		break;
	case 44100:
		clk = 11289600;
		break;
	default:
		clk = 0;
		break;
	}

	ret = snd_soc_dai_set_sysclk(codec_dai, WM8731_SYSCLK_XTAL, clk,
				     SND_SOC_CLOCK_IN);
	if (ret < 0)
		return ret;

	return snd_soc_dai_set_sysclk(cpu_dai, PXA2XX_I2S_SYSCLK, 0,
				      SND_SOC_CLOCK_IN);
}

static const struct snd_soc_ops corgi_ops = {
	.startup = corgi_startup,
	.hw_params = corgi_hw_params,
	.shutdown = corgi_shutdown,
};

static int corgi_get_jack(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct corgi_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.enumerated.item[0] = priv->jack_func;
	return 0;
}

static int corgi_set_jack(struct snd_kcontrol *kcontrol,
			  struct snd_ctl_elem_value *ucontrol)
{
	struct corgi_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));

	if (priv->jack_func == ucontrol->value.enumerated.item[0])
		return 0;

	priv->jack_func = ucontrol->value.enumerated.item[0];
	corgi_ext_control(priv);
	return 1;
}

static int corgi_get_spk(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct corgi_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.enumerated.item[0] = priv->spk_func;
	return 0;
}

static int corgi_set_spk(struct snd_kcontrol *kcontrol,
			 struct snd_ctl_elem_value *ucontrol)
{
	struct corgi_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));

	if (priv->spk_func == ucontrol->value.enumerated.item[0])
		return 0;

	priv->spk_func = ucontrol->value.enumerated.item[0];
	corgi_ext_control(priv);
	return 1;
}

static int corgi_amp_event(struct snd_soc_dapm_widget *w,
			   struct snd_kcontrol *k, int event)
{
	struct corgi_audio *priv =
		snd_soc_card_get_drvdata(snd_soc_dapm_to_card(w->dapm));

	gpiod_set_value_cansleep(priv->speaker, SND_SOC_DAPM_EVENT_ON(event));
	return 0;
}

static int corgi_mic_event(struct snd_soc_dapm_widget *w,
			   struct snd_kcontrol *k, int event)
{
	struct corgi_audio *priv =
		snd_soc_card_get_drvdata(snd_soc_dapm_to_card(w->dapm));

	gpiod_set_value_cansleep(priv->mic, SND_SOC_DAPM_EVENT_ON(event));
	return 0;
}

static const struct snd_soc_dapm_widget corgi_dapm_widgets[] = {
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_MIC("Mic Jack", corgi_mic_event),
	SND_SOC_DAPM_SPK("Ext Spk", corgi_amp_event),
	SND_SOC_DAPM_LINE("Line Jack", NULL),
	SND_SOC_DAPM_HP("Headset Jack", NULL),
};

static const struct snd_soc_dapm_route corgi_audio_map[] = {
	{"Headset Jack", NULL, "LHPOUT"},

	{"Headphone Jack", NULL, "LHPOUT"},
	{"Headphone Jack", NULL, "RHPOUT"},

	{"Ext Spk", NULL, "ROUT"},
	{"Ext Spk", NULL, "LOUT"},

	/*
	 * The microphone and the line input share the right channel contact
	 * of the headphone jack; only the microphone gets the bias.
	 */
	{"MICIN", NULL, "Mic Jack"},
	{"MICIN", NULL, "Line Jack"},
};

static const char * const corgi_jack_function[] = {
	"Headphone", "Mic", "Line", "Headset", "Off"
};

static const char * const corgi_spk_function[] = { "On", "Off" };

static const struct soc_enum corgi_enum[] = {
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(corgi_jack_function), corgi_jack_function),
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(corgi_spk_function), corgi_spk_function),
};

static const struct snd_kcontrol_new corgi_controls[] = {
	SOC_ENUM_EXT("Jack Function", corgi_enum[0], corgi_get_jack,
		     corgi_set_jack),
	SOC_ENUM_EXT("Speaker Function", corgi_enum[1], corgi_get_spk,
		     corgi_set_spk),
};

static const struct snd_soc_dapm_widget poodle_dapm_widgets[] = {
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_SPK("Ext Spk", corgi_amp_event),
	SND_SOC_DAPM_MIC("Microphone", NULL),
};

static const struct snd_soc_dapm_route poodle_audio_map[] = {
	{"Headphone Jack", NULL, "LHPOUT"},
	{"Headphone Jack", NULL, "RHPOUT"},

	{"Ext Spk", NULL, "ROUT"},
	{"Ext Spk", NULL, "LOUT"},

	{"MICIN", NULL, "Microphone"},
};

static const char * const poodle_jack_function[] = { "Off", "Headphone" };

static const char * const poodle_spk_function[] = { "Off", "On" };

static const struct soc_enum poodle_enum[] = {
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(poodle_jack_function), poodle_jack_function),
	SOC_ENUM_SINGLE_EXT(ARRAY_SIZE(poodle_spk_function), poodle_spk_function),
};

static const struct snd_kcontrol_new poodle_controls[] = {
	SOC_ENUM_EXT("Jack Function", poodle_enum[0], corgi_get_jack,
		     corgi_set_jack),
	SOC_ENUM_EXT("Speaker Function", poodle_enum[1], corgi_get_spk,
		     corgi_set_spk),
};

static const struct corgi_variant corgi_variant = {
	.card_name = "Corgi",
	.widgets = corgi_dapm_widgets,
	.num_widgets = ARRAY_SIZE(corgi_dapm_widgets),
	.routes = corgi_audio_map,
	.num_routes = ARRAY_SIZE(corgi_audio_map),
	.controls = corgi_controls,
	.num_controls = ARRAY_SIZE(corgi_controls),
	.jack_control = corgi_jack_control,
	.spk_on = 0,
	.has_mic = true,
};

static const struct corgi_variant poodle_variant = {
	.card_name = "Poodle",
	.widgets = poodle_dapm_widgets,
	.num_widgets = ARRAY_SIZE(poodle_dapm_widgets),
	.routes = poodle_audio_map,
	.num_routes = ARRAY_SIZE(poodle_audio_map),
	.controls = poodle_controls,
	.num_controls = ARRAY_SIZE(poodle_controls),
	.jack_control = poodle_jack_control,
	.spk_on = 1,
	.has_mic = false,
};

/*
 * The jack only reports the plug. Which way the board is set up is up to
 * "Jack Function", so it has no DAPM pins.
 */
static int corgi_dai_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct corgi_audio *priv = snd_soc_card_get_drvdata(card);
	int ret;

	if (!device_property_present(card->dev, "hp-det-gpios"))
		return 0;

	ret = snd_soc_card_jack_new(card, "Headphone Jack",
				    SND_JACK_HEADPHONE, &priv->hp_jack);
	if (ret)
		return ret;

	priv->hp_jack_gpio.gpiod_dev = card->dev;
	priv->hp_jack_gpio.name = "hp-det";
	priv->hp_jack_gpio.report = SND_JACK_HEADPHONE;
	priv->hp_jack_gpio.debounce_time = 300;

	return snd_soc_jack_add_gpios(&priv->hp_jack, 1, &priv->hp_jack_gpio);
}

static void corgi_put_nodes(void *data)
{
	struct corgi_audio *priv = data;

	of_node_put(priv->codec.of_node);
	of_node_put(priv->cpu.of_node);
}

static int corgi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_dai_link *link;
	struct snd_soc_card *card;
	struct corgi_audio *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->variant = of_device_get_match_data(dev);
	if (!priv->variant)
		return -ENODEV;

	priv->cpu.of_node = of_parse_phandle(dev->of_node, "cpu-dai", 0);
	priv->codec.of_node = of_parse_phandle(dev->of_node, "audio-codec", 0);

	/*
	 * The card may match components against these nodes for as long as
	 * it exists, so they are released only when the driver unbinds.
	 */
	ret = devm_add_action_or_reset(dev, corgi_put_nodes, priv);
	if (ret)
		return ret;

	if (!priv->cpu.of_node)
		return dev_err_probe(dev, -EINVAL, "missing cpu-dai phandle\n");
	if (!priv->codec.of_node)
		return dev_err_probe(dev, -EINVAL, "missing audio-codec phandle\n");

	priv->speaker = devm_gpiod_get(dev, "speaker", GPIOD_OUT_LOW);
	if (IS_ERR(priv->speaker))
		return dev_err_probe(dev, PTR_ERR(priv->speaker),
				     "cannot get speaker GPIO\n");

	/* Unmuted, the level a muted output does not burn power at. */
	priv->mute = devm_gpiod_get_array(dev, "mute", GPIOD_OUT_LOW);
	if (IS_ERR(priv->mute))
		return dev_err_probe(dev, PTR_ERR(priv->mute),
				     "cannot get mute GPIOs\n");
	if (priv->mute->ndescs != 2)
		return dev_err_probe(dev, -EINVAL, "need two mute GPIOs\n");

	if (priv->variant->has_mic) {
		priv->mic = devm_gpiod_get(dev, "mic", GPIOD_OUT_LOW);
		if (IS_ERR(priv->mic))
			return dev_err_probe(dev, PTR_ERR(priv->mic),
					     "cannot get mic GPIO\n");
	}

	/* The I2S driver registers a combined CPU DAI and PCM component. */
	priv->platform.of_node = priv->cpu.of_node;
	priv->codec.dai_name = "wm8731-hifi";

	link = &priv->dai_link;
	link->name = "WM8731";
	link->stream_name = "WM8731";
	link->cpus = &priv->cpu;
	link->num_cpus = 1;
	link->codecs = &priv->codec;
	link->num_codecs = 1;
	link->platforms = &priv->platform;
	link->num_platforms = 1;
	/*
	 * The format is from the codec's point of view, so the PXA is the
	 * bit and frame clock master.
	 */
	link->dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			SND_SOC_DAIFMT_CBC_CFC;
	link->ops = &corgi_ops;
	link->init = corgi_dai_init;

	card = &priv->card;
	card->name = priv->variant->card_name;
	card->owner = THIS_MODULE;
	card->dev = dev;
	card->dai_link = link;
	card->num_links = 1;
	card->controls = priv->variant->controls;
	card->num_controls = priv->variant->num_controls;
	card->dapm_widgets = priv->variant->widgets;
	card->num_dapm_widgets = priv->variant->num_widgets;
	card->dapm_routes = priv->variant->routes;
	card->num_dapm_routes = priv->variant->num_routes;
	card->fully_routed = true;
	snd_soc_card_set_drvdata(card, priv);

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register card\n");

	return 0;
}

static const struct of_device_id corgi_audio_of_match[] = {
	{ .compatible = "sharp,corgi-audio", .data = &corgi_variant },
	{ .compatible = "sharp,poodle-audio", .data = &poodle_variant },
	{ }
};
MODULE_DEVICE_TABLE(of, corgi_audio_of_match);

static struct platform_driver corgi_driver = {
	.driver = {
		.name = "corgi-audio",
		.pm = &snd_soc_pm_ops,
		.of_match_table = corgi_audio_of_match,
	},
	.probe = corgi_probe,
};
module_platform_driver(corgi_driver);

MODULE_AUTHOR("Richard Purdie");
MODULE_DESCRIPTION("ALSA SoC Sharp Zaurus SL-C7x0 and SL-5600");
MODULE_LICENSE("GPL");
