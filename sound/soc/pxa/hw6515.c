// SPDX-License-Identifier: GPL-2.0-only
/*
 * hw6515.c -- SoC audio for the HP iPAQ hw6510 and hw6515
 *
 * A UDA1380 codec with a separate interface for each direction. Playback
 * comes from SSP1, capture goes to the I2S controller, which also makes
 * the codec's SYSCLK. The amplifiers and the codec's supply have drivers of
 * their own; this one sets up the links, switches the two microphones and
 * handles the headset jack.
 *
 * A phone call needs no stream. The modem's receive audio goes through the
 * codec's analog mixer to the outputs, and the microphone that is on goes to
 * the modem directly. "Modem Out" and "Modem In" are the two ends of that,
 * seen from the modem. Which output of the codec has the earpiece is
 * inferred: the stock driver keeps the mixer on with both amplifiers off
 * for a call on the handset.
 *
 * The interface setup and the jack timing follow the board's Windows Mobile
 * audio driver, as disassembled.
 */

#include <linux/cleanup.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/workqueue.h>
#include <sound/core.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/soc.h>

#include "pxa-ssp.h"

/*
 * SSP1 sends a frame sync per 16-bit word and the board divides it by two
 * into the codec's word select, as on the HTC Magician. The stock driver
 * uses the port's TI format, which is this one, with an MSB-justified codec.
 * That the divider's edge fits this is inferred from the stock setup. If
 * samples arrive off, compare SSCR0, SSCR1, SSACD and the codec's registers
 * 0 to 2 with the stock values before trying another format.
 */
#define HW6515_SSP_FMT	(SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF | \
			 SND_SOC_DAIFMT_BP_FP)

/* -11 dB for the "Master Playback Volume" control, 0 dB is 252 */
#define HW6515_MAX_VOLUME	208

/*
 * 0 dB for the "Analog Mixer Volume" control, which goes up to 16.5 dB. The
 * stock driver's call volume runs from -15 dB to this.
 */
#define HW6515_MAX_CALL_VOLUME	33

/* Time for the contacts of a plug to settle before the mic is sensed */
#define HW6515_MIC_SENSE_MS	500

enum {
	HW6515_LINK_PLAYBACK,
	HW6515_LINK_CAPTURE,
	HW6515_NUM_LINKS
};

enum {
	HW6515_GPIO_HP_DET,
	HW6515_GPIO_BUTTON,
	HW6515_NUM_JACK_GPIOS
};

enum {
	HW6515_OUT_SPEAKER,
	HW6515_OUT_HEADPHONE,
	HW6515_NUM_OUTPUTS
};

struct hw6515_audio {
	struct snd_soc_card card;
	struct snd_soc_dai_link links[HW6515_NUM_LINKS];
	struct snd_soc_dai_link_component cpus[HW6515_NUM_LINKS];
	struct snd_soc_dai_link_component codecs[HW6515_NUM_LINKS];
	struct snd_soc_dai_link_component platforms[HW6515_NUM_LINKS];

	struct gpio_desc *internal_mic;
	struct gpio_desc *headset_mic;
	struct gpio_desc *bluetooth;
	bool bluetooth_on;

	struct snd_soc_jack jack;
	struct snd_soc_jack_gpio jack_gpios[HW6515_NUM_JACK_GPIOS];
	struct delayed_work mic_work;
	bool mic_present;

	/* the outputs the user wants */
	bool output_on[HW6515_NUM_OUTPUTS];
};

static bool hw6515_plugged(struct hw6515_audio *priv)
{
	return gpiod_get_value_cansleep(priv->jack_gpios[HW6515_GPIO_HP_DET].desc) > 0;
}

/* The jack picks one of the two outputs, unless the user switched it off. */
static void hw6515_update_outputs(struct hw6515_audio *priv)
{
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(&priv->card);
	bool plugged;

	snd_soc_dapm_mutex_lock(dapm);

	plugged = hw6515_plugged(priv);

	if (priv->output_on[HW6515_OUT_SPEAKER] && !plugged)
		snd_soc_dapm_enable_pin_unlocked(dapm, "Speaker");
	else
		snd_soc_dapm_disable_pin_unlocked(dapm, "Speaker");

	if (priv->output_on[HW6515_OUT_HEADPHONE] && plugged)
		snd_soc_dapm_enable_pin_unlocked(dapm, "Headphone Jack");
	else
		snd_soc_dapm_disable_pin_unlocked(dapm, "Headphone Jack");

	snd_soc_dapm_sync_unlocked(dapm);

	snd_soc_dapm_mutex_unlock(dapm);
}

static int hw6515_get_output(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct hw6515_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.integer.value[0] =
		priv->output_on[kcontrol->private_value];

	return 0;
}

static int hw6515_put_output(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct hw6515_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));
	bool on = ucontrol->value.integer.value[0];

	if (priv->output_on[kcontrol->private_value] == on)
		return 0;

	priv->output_on[kcontrol->private_value] = on;
	hw6515_update_outputs(priv);

	return 1;
}

static int hw6515_internal_mic_event(struct snd_soc_dapm_widget *w,
				     struct snd_kcontrol *k, int event)
{
	struct snd_soc_card *card = snd_soc_dapm_to_card(w->dapm);
	struct hw6515_audio *priv = snd_soc_card_get_drvdata(card);

	gpiod_set_value_cansleep(priv->internal_mic,
				 SND_SOC_DAPM_EVENT_ON(event));

	return 0;
}

static int hw6515_headset_mic_event(struct snd_soc_dapm_widget *w,
				    struct snd_kcontrol *k, int event)
{
	struct snd_soc_card *card = snd_soc_dapm_to_card(w->dapm);
	struct hw6515_audio *priv = snd_soc_card_get_drvdata(card);

	gpiod_set_value_cansleep(priv->headset_mic,
				 SND_SOC_DAPM_EVENT_ON(event));

	return 0;
}

static const struct snd_soc_dapm_widget hw6515_dapm_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_HP("Headphone Jack", NULL),
	SND_SOC_DAPM_MIC("Internal Mic", hw6515_internal_mic_event),
	SND_SOC_DAPM_MIC("Headset Mic", hw6515_headset_mic_event),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_LINE("Modem Out", NULL),
	SND_SOC_DAPM_LINE("Modem In", NULL),
};

/* Only on for a call, by their switches */
static const char * const hw6515_call_pins[] = {
	"Earpiece", "Modem Out", "Modem In",
};

/* A call goes on in system suspend, and these are the ends of its paths. */
static const char *hw6515_ignore_suspend[] = {
	"Earpiece", "Modem Out", "Modem In",
	"Speaker", "Headphone Jack", "Internal Mic", "Headset Mic",
};

static int hw6515_get_bluetooth(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct hw6515_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.integer.value[0] = priv->bluetooth_on;

	return 0;
}

static int hw6515_put_bluetooth(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct hw6515_audio *priv =
		snd_soc_card_get_drvdata(snd_kcontrol_chip(kcontrol));
	bool on = ucontrol->value.integer.value[0];

	if (priv->bluetooth_on == on)
		return 0;

	priv->bluetooth_on = on;
	gpiod_set_value_cansleep(priv->bluetooth, on);

	return 1;
}

/*
 * The microphones have no switches, so that the jack is all that selects
 * between them and they are never both on.
 */
static const struct snd_kcontrol_new hw6515_controls[] = {
	SOC_SINGLE_BOOL_EXT("Speaker Switch", HW6515_OUT_SPEAKER,
			    hw6515_get_output, hw6515_put_output),
	SOC_SINGLE_BOOL_EXT("Headphone Jack Switch", HW6515_OUT_HEADPHONE,
			    hw6515_get_output, hw6515_put_output),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Modem Out"),
	SOC_DAPM_PIN_SWITCH("Modem In"),
};

static const struct snd_kcontrol_new hw6515_bluetooth_controls[] = {
	SOC_SINGLE_BOOL_EXT("Bluetooth Call Switch", 0,
			    hw6515_get_bluetooth, hw6515_put_bluetooth),
};

static struct snd_soc_jack_pin hw6515_jack_pins[] = {
	{ .pin = "Headset Mic", .mask = SND_JACK_MICROPHONE },
	{ .pin = "Internal Mic", .mask = SND_JACK_MICROPHONE, .invert = 1 },
};

/*
 * The button line is also active for a plug without a microphone. A press
 * cannot be told from that, so the microphone is sensed once per plug event
 * and not from every change of the line.
 */
static void hw6515_mic_work(struct work_struct *work)
{
	struct hw6515_audio *priv = container_of(to_delayed_work(work),
						 struct hw6515_audio, mic_work);
	struct gpio_desc *button = priv->jack_gpios[HW6515_GPIO_BUTTON].desc;
	bool present;

	if (!hw6515_plugged(priv))
		return;

	present = gpiod_get_value_cansleep(button) == 0;
	priv->mic_present = present;

	if (present)
		snd_soc_jack_report(&priv->jack, SND_JACK_MICROPHONE,
				    SND_JACK_MICROPHONE);
	else
		snd_soc_jack_report(&priv->jack, 0,
				    SND_JACK_MICROPHONE | SND_JACK_BTN_0);
}

/* Runs after every debounced change of the detect line and after resume */
static int hw6515_hp_det_check(void *data)
{
	struct hw6515_audio *priv = data;

	hw6515_update_outputs(priv);

	if (hw6515_plugged(priv)) {
		mod_delayed_work(system_power_efficient_wq, &priv->mic_work,
				 msecs_to_jiffies(HW6515_MIC_SENSE_MS));
		return SND_JACK_HEADPHONE;
	}

	cancel_delayed_work_sync(&priv->mic_work);
	priv->mic_present = false;
	snd_soc_jack_report(&priv->jack, 0,
			    SND_JACK_MICROPHONE | SND_JACK_BTN_0);

	return 0;
}

static int hw6515_button_check(void *data)
{
	struct hw6515_audio *priv = data;
	struct gpio_desc *button = priv->jack_gpios[HW6515_GPIO_BUTTON].desc;

	if (!priv->mic_present || !hw6515_plugged(priv))
		return 0;

	return gpiod_get_value_cansleep(button) > 0 ? SND_JACK_BTN_0 : 0;
}

/* The jack core keeps its state in here, so start from scratch every time. */
static void hw6515_init_jack_gpios(struct hw6515_audio *priv)
{
	priv->jack_gpios[HW6515_GPIO_HP_DET] = (struct snd_soc_jack_gpio) {
		.name = "hp-det",
		.report = SND_JACK_HEADPHONE,
		.debounce_time = 100,
		.jack_status_check = hw6515_hp_det_check,
		.data = priv,
	};
	priv->jack_gpios[HW6515_GPIO_BUTTON] = (struct snd_soc_jack_gpio) {
		.name = "headset-button",
		.report = SND_JACK_BTN_0,
		.debounce_time = 30,
		.jack_status_check = hw6515_button_check,
		.data = priv,
	};
	priv->mic_present = false;
}

static int hw6515_playback_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_card *card = rtd->card;
	struct hw6515_audio *priv = snd_soc_card_get_drvdata(card);
	int ret;

	/*
	 * For the speaker the stock driver high-passes the samples at some
	 * 750 Hz and limits the peaks to -10.7 dB of full scale, probably to
	 * protect it. Keep the peaks in that range with the codec's volume,
	 * which the headphones share. There is no high-pass here, and the
	 * codec's own bass boost comes on top of this limit.
	 */
	ret = snd_soc_limit_volume(card, "Master Playback Volume",
				   HW6515_MAX_VOLUME);
	if (ret < 0)
		return ret;

	ret = snd_soc_limit_volume(card, "Analog Mixer Volume",
				   HW6515_MAX_CALL_VOLUME);
	if (ret < 0)
		return ret;

	ret = snd_soc_card_jack_new_pins(card, "Headset Jack",
					 SND_JACK_HEADSET | SND_JACK_BTN_0,
					 &priv->jack, hw6515_jack_pins,
					 ARRAY_SIZE(hw6515_jack_pins));
	if (ret)
		return ret;

	ret = snd_jack_set_key(priv->jack.jack, SND_JACK_BTN_0, KEY_MEDIA);
	if (ret)
		return ret;

	hw6515_init_jack_gpios(priv);

	ret = snd_soc_jack_add_gpiods(card->dev, &priv->jack,
				      ARRAY_SIZE(priv->jack_gpios),
				      priv->jack_gpios);
	if (ret) {
		cancel_delayed_work_sync(&priv->mic_work);
		return ret;
	}

	hw6515_update_outputs(priv);

	return 0;
}

static void hw6515_playback_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct hw6515_audio *priv = snd_soc_card_get_drvdata(rtd->card);

	snd_soc_jack_free_gpios(&priv->jack, ARRAY_SIZE(priv->jack_gpios),
				priv->jack_gpios);
	cancel_delayed_work_sync(&priv->mic_work);
}

/*
 * The two ends of the playback link need different formats. A link has one,
 * which the core sets after its init callback, so replace it from here.
 */
static int hw6515_late_probe(struct snd_soc_card *card)
{
	struct hw6515_audio *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_pcm_runtime *rtd;
	struct snd_soc_dai *cpu, *codec;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(hw6515_call_pins); i++) {
		ret = snd_soc_dapm_disable_pin(snd_soc_card_to_dapm(card),
					       hw6515_call_pins[i]);
		if (ret)
			return ret;
	}

	if (priv->bluetooth) {
		ret = snd_soc_add_card_controls(card, hw6515_bluetooth_controls,
						ARRAY_SIZE(hw6515_bluetooth_controls));
		if (ret)
			return ret;
	}

	rtd = snd_soc_get_pcm_runtime(card, &card->dai_link[HW6515_LINK_PLAYBACK]);
	if (!rtd)
		return -EINVAL;

	cpu = snd_soc_rtd_to_cpu(rtd, 0);
	codec = snd_soc_rtd_to_codec(rtd, 0);

	ret = snd_soc_dai_set_fmt(codec, SND_SOC_DAIFMT_LEFT_J |
					 SND_SOC_DAIFMT_NB_NF |
					 SND_SOC_DAIFMT_CBC_CFC);
	if (ret)
		return ret;

	ret = snd_soc_dai_set_fmt(cpu, HW6515_SSP_FMT);
	if (ret)
		return ret;

	/* a frame sync for each 16-bit word */
	ret = snd_soc_dai_set_tdm_slot(cpu, 1, 0, 1, 16);
	if (ret)
		return ret;

	return snd_soc_dai_set_sysclk(cpu, PXA_SSP_CLK_AUDIO, 0,
				      SND_SOC_CLOCK_OUT);
}

/*
 * The rates the SSP audio clock can make within half a percent. 8 and 16 kHz
 * should work too, but the PLL setting they need has been reported to run
 * at another frequency than its nominal one.
 */
static const unsigned int hw6515_playback_rates[] = {
	11025, 22050, 44100, 48000,
};

static const struct snd_pcm_hw_constraint_list hw6515_playback_rate_list = {
	.count = ARRAY_SIZE(hw6515_playback_rates),
	.list = hw6515_playback_rates,
};

static int hw6515_playback_startup(struct snd_pcm_substream *substream)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	/* the word select needs two words per frame */
	ret = snd_pcm_hw_constraint_single(runtime, SNDRV_PCM_HW_PARAM_CHANNELS, 2);
	if (ret < 0)
		return ret;

	return snd_pcm_hw_constraint_list(runtime, 0, SNDRV_PCM_HW_PARAM_RATE,
					  &hw6515_playback_rate_list);
}

static const struct snd_soc_ops hw6515_playback_ops = {
	.startup = hw6515_playback_startup,
};

static void hw6515_put_nodes(void *data)
{
	struct hw6515_audio *priv = data;
	int i;

	for (i = 0; i < HW6515_NUM_LINKS; i++) {
		of_node_put(priv->cpus[i].of_node);
		of_node_put(priv->codecs[i].of_node);
	}
}

static int hw6515_parse_dais(struct device *dev, const char *name,
			     struct snd_soc_dai_link_component *dlc)
{
	struct device_node *np __free(device_node) =
		of_get_child_by_name(dev->of_node, name);
	int i, ret;

	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing %s node\n", name);

	for (i = 0; i < HW6515_NUM_LINKS; i++) {
		ret = snd_soc_of_get_dlc(np, NULL, &dlc[i], i);
		if (ret)
			return dev_err_probe(dev, ret, "no %s DAI %d\n", name, i);

		/* the name belongs to the component, which can go away */
		dlc[i].dai_name = devm_kstrdup(dev, dlc[i].dai_name, GFP_KERNEL);
		if (!dlc[i].dai_name)
			return -ENOMEM;
	}

	return 0;
}

static void hw6515_init_links(struct hw6515_audio *priv)
{
	struct snd_soc_dai_link *link;
	int i;

	for (i = 0; i < HW6515_NUM_LINKS; i++) {
		link = &priv->links[i];

		/* the CPU DAIs do their own DMA */
		priv->platforms[i].of_node = priv->cpus[i].of_node;

		link->cpus = &priv->cpus[i];
		link->num_cpus = 1;
		link->codecs = &priv->codecs[i];
		link->num_codecs = 1;
		link->platforms = &priv->platforms[i];
		link->num_platforms = 1;
		link->dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				SND_SOC_DAIFMT_CBC_CFC;
	}

	link = &priv->links[HW6515_LINK_PLAYBACK];
	link->name = "Playback";
	link->stream_name = "UDA1380 Playback";
	link->playback_only = 1;
	/* amplifiers off as soon as the stream ends */
	link->ignore_pmdown_time = 1;
	link->init = hw6515_playback_init;
	link->exit = hw6515_playback_exit;
	link->ops = &hw6515_playback_ops;

	link = &priv->links[HW6515_LINK_CAPTURE];
	link->name = "Capture";
	link->stream_name = "UDA1380 Capture";
	link->capture_only = 1;
}

static int hw6515_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hw6515_audio *priv;
	struct snd_soc_card *card;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	INIT_DELAYED_WORK(&priv->mic_work, hw6515_mic_work);

	priv->output_on[HW6515_OUT_SPEAKER] = true;
	priv->output_on[HW6515_OUT_HEADPHONE] = true;

	ret = devm_add_action_or_reset(dev, hw6515_put_nodes, priv);
	if (ret)
		return ret;

	ret = hw6515_parse_dais(dev, "cpu", priv->cpus);
	if (ret)
		return ret;

	ret = hw6515_parse_dais(dev, "codec", priv->codecs);
	if (ret)
		return ret;

	hw6515_init_links(priv);

	priv->internal_mic = devm_gpiod_get(dev, "internal-mic", GPIOD_OUT_LOW);
	if (IS_ERR(priv->internal_mic))
		return dev_err_probe(dev, PTR_ERR(priv->internal_mic),
				     "no internal-mic GPIO\n");

	priv->headset_mic = devm_gpiod_get(dev, "headset-mic", GPIOD_OUT_LOW);
	if (IS_ERR(priv->headset_mic))
		return dev_err_probe(dev, PTR_ERR(priv->headset_mic),
				     "no headset-mic GPIO\n");

	priv->bluetooth = devm_gpiod_get_optional(dev, "bluetooth",
						  GPIOD_OUT_LOW);
	if (IS_ERR(priv->bluetooth))
		return dev_err_probe(dev, PTR_ERR(priv->bluetooth),
				     "cannot get the bluetooth GPIO\n");

	card = &priv->card;
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->dai_link = priv->links;
	card->num_links = ARRAY_SIZE(priv->links);
	card->late_probe = hw6515_late_probe;
	card->controls = hw6515_controls;
	card->num_controls = ARRAY_SIZE(hw6515_controls);
	card->dapm_widgets = hw6515_dapm_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(hw6515_dapm_widgets);
	card->ignore_suspend_widgets = hw6515_ignore_suspend;
	card->num_ignore_suspend_widgets = ARRAY_SIZE(hw6515_ignore_suspend);
	card->fully_routed = true;
	snd_soc_card_set_drvdata(card, priv);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return ret;

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return ret;

	ret = snd_soc_of_parse_aux_devs(card, "aux-devs");
	if (ret)
		return ret;

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the card\n");

	return 0;
}

static const struct of_device_id hw6515_audio_of_match[] = {
	{ .compatible = "hp,ipaq-hw6515-audio", },
	{ }
};
MODULE_DEVICE_TABLE(of, hw6515_audio_of_match);

static struct platform_driver hw6515_audio_driver = {
	.driver = {
		.name = "hw6515-audio",
		.pm = &snd_soc_pm_ops,
		.of_match_table = hw6515_audio_of_match,
	},
	.probe = hw6515_probe,
};
module_platform_driver(hw6515_audio_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("ALSA SoC HP iPAQ hw6515");
MODULE_LICENSE("GPL");
