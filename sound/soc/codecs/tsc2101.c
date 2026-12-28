// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TSC2101 audio codec
 *
 * Playback through the stereo DAC. The output stage follows the codec's own
 * headset detection: with a headset plugged in, the DAC drives SPK1 and SPK2
 * with the capless VGND return; otherwise it drives the loudspeaker driver
 * on OUT8P/OUT8N.
 *
 * The codec is a clock consumer on I2S. With the PLL bypassed and Q = 2 its
 * reference rate is MCLK / 256, so MCLK must be 256 fs.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/mfd/tsc2101.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#define TSC2101_DAC_MUTE	0x8080
#define TSC2101_DAC_STEP_DONE	GENMASK(3, 2)

/* Audio Control 4: set while the codec is unused */
#define TSC2101_CTRL4_OFF	BIT(8)

/* Power Down: SPK1 driver, SPK2 driver and loudspeaker driver */
#define TSC2101_PWR_OUTPUTS	(BIT(12) | BIT(11) | BIT(6))
#define TSC2101_PWR_HEADSET	BIT(6)
#define TSC2101_PWR_SPEAKER	(BIT(12) | BIT(11))

/*
 * Everything off. The vendor table also sets EFFCTL (bit 1) here, but the
 * vendor driver loads coefficients of its own into that filter. The reset
 * ones attenuate everything above some 150 Hz by up to 3 dB.
 */
#define TSC2101_POWER_INIT	0xffc0

/* Audio Control 5: DAC to SPK1/SPK2 routing and capless headset mode */
#define TSC2101_CTRL5_ROUTE	0x6187
#define TSC2101_CTRL5_HEADSET	0x2101
#define TSC2101_CTRL5_SPEAKER	0x6007

/* Audio Control 6: SPK1 signal to the loudspeaker driver */
#define TSC2101_CTRL6_SPK2LS	BIT(15)
#define TSC2101_CTRL6_INIT	0x0030

/*
 * Audio Control 7: headset detection on, 128 ms headset and 32 ms button
 * debounce, and with DGPIO2 the detect interrupt on the codec's GPIO2
 */
#define TSC2101_CTRL7_DETECT	BIT(15)
#define TSC2101_CTRL7_HDDETFL	BIT(12)
#define TSC2101_CTRL7_HDDEBNPG	GENMASK(10, 9)
#define TSC2101_CTRL7_BDEBNPG	GENMASK(7, 6)
#define TSC2101_CTRL7_DGPIO2	BIT(4)
#define TSC2101_CTRL7_ON	(TSC2101_CTRL7_DETECT | \
				 TSC2101_CTRL7_HDDEBNPG | \
				 TSC2101_CTRL7_BDEBNPG)
#define TSC2101_CTRL7_ARMED	(TSC2101_CTRL7_ON | TSC2101_CTRL7_DGPIO2)

/* GPIO Control: GPIO2 as a general purpose output, driven low */
#define TSC2101_GPIO_GPO2EN	BIT(15)

/* Audio Control 1: 16-bit I2S, DAC at Fsref, ADC high-pass at 0.0045 Fs */
#define TSC2101_CTRL1_INIT	0x4000
/*
 * Audio Control 3: Fsref 44.1 kHz, 256-s transfer mode, codec is the I2S
 * slave, MIC AGC clip stepping; bits 8:6 and 2:0 are read-only
 */
#define TSC2101_CTRL3_INIT	0x31cc
/* PLL disabled, Q = 2: Fsref = MCLK / 256 */
#define TSC2101_PLL1_INIT	0x1004

#define TSC2101_MCLK_FS		256

struct tsc2101_codec {
	struct tsc2101 *tsc;
	struct snd_soc_jack *jack;
	struct work_struct detect_work;
	struct mutex lock;	/* protects jack, output_on, headset, routing */
	unsigned int mclk;
	bool output_on;
	bool headset;
};

/*
 * The vendor driver's programming, taken word for word: only the fields
 * named above are known to matter for playback, and the rest (keyclick,
 * PGA and AGC settings for the unused inputs) are kept as the vendor wrote
 * them rather than guessed. Unlike the vendor table, the DAC and VGND are
 * left powered down here for DAPM to switch, the effects filter is off, and
 * in Audio Control 4 the codec is left off for the bias level handler.
 */
static const struct reg_sequence tsc2101_codec_init[] = {
	{ TSC2101_REG_AUDIO_CTRL1, TSC2101_CTRL1_INIT },
	{ TSC2101_REG_HEADSET_PGA, 0x8007 },
	{ TSC2101_REG_DAC_PGA, 0x8080 },
	{ TSC2101_REG_MIXER_PGA, 0x8000 },
	{ TSC2101_REG_AUDIO_CTRL2, 0x44f2 },
	{ TSC2101_REG_POWER, TSC2101_POWER_INIT },
	{ TSC2101_REG_AUDIO_CTRL3, TSC2101_CTRL3_INIT },
	{ TSC2101_REG_PLL1, TSC2101_PLL1_INIT },
	{ TSC2101_REG_PLL2, 0x0000 },
	{ TSC2101_REG_AUDIO_CTRL4, 0x3a80 | TSC2101_CTRL4_OFF },
	{ TSC2101_REG_HANDSET_PGA, 0x8007 },
	{ TSC2101_REG_BUZZER_PGA, 0xc5fe },
	{ TSC2101_REG_AUDIO_CTRL5, TSC2101_CTRL5_HEADSET },
	{ TSC2101_REG_AUDIO_CTRL6, TSC2101_CTRL6_INIT },
	{ TSC2101_REG_AUDIO_CTRL7, TSC2101_CTRL7_ARMED },
	{ TSC2101_REG_GPIO_CTRL, 0x0000 },
	{ TSC2101_REG_AGC_CTRL, 0x3800 },
	{ TSC2101_REG_MIC_AGC, 0x84c0 },
};

/* Called with codec->lock held */
static int tsc2101_codec_route(struct tsc2101_codec *codec)
{
	struct regmap *map = codec->tsc->regmap;
	int ret;

	if (codec->headset) {
		ret = regmap_update_bits(map, TSC2101_REG_POWER,
					 TSC2101_PWR_OUTPUTS,
					 TSC2101_PWR_HEADSET);
		if (!ret)
			ret = regmap_update_bits(map, TSC2101_REG_AUDIO_CTRL5,
						 TSC2101_CTRL5_ROUTE,
						 TSC2101_CTRL5_HEADSET);
		if (!ret)
			ret = regmap_clear_bits(map, TSC2101_REG_AUDIO_CTRL6,
						TSC2101_CTRL6_SPK2LS);
	} else {
		ret = regmap_update_bits(map, TSC2101_REG_POWER,
					 TSC2101_PWR_OUTPUTS,
					 TSC2101_PWR_SPEAKER);
		if (!ret)
			ret = regmap_update_bits(map, TSC2101_REG_AUDIO_CTRL5,
						 TSC2101_CTRL5_ROUTE,
						 TSC2101_CTRL5_SPEAKER);
		if (!ret)
			ret = regmap_set_bits(map, TSC2101_REG_AUDIO_CTRL6,
					      TSC2101_CTRL6_SPK2LS);
	}

	return ret;
}

static void tsc2101_codec_report(struct tsc2101_codec *codec)
{
	if (codec->jack)
		snd_soc_jack_report(codec->jack,
				    codec->headset ? SND_JACK_HEADPHONE : 0,
				    SND_JACK_HEADPHONE);
}

/*
 * The vendor driver's detection cycle, run on every headset interrupt. The
 * detect logic is switched off and on again with GPIO2 held as a low
 * output, which re-evaluates the headset flag and re-arms the GPIO2
 * interrupt for the next insertion or removal.
 *
 * Called with codec->lock held; takes 600 ms.
 */
static int tsc2101_codec_detect(struct tsc2101_codec *codec)
{
	struct regmap *map = codec->tsc->regmap;
	unsigned int val;
	int ret;

	ret = regmap_write(map, TSC2101_REG_AUDIO_CTRL5, TSC2101_CTRL5_HEADSET);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_AUDIO_CTRL6,
				   TSC2101_CTRL6_INIT);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_AUDIO_CTRL7,
				   TSC2101_CTRL7_ARMED);
	if (!ret)
		ret = regmap_read(map, TSC2101_REG_AUDIO_CTRL7, &val);
	if (ret)
		return ret;

	/* Keep the outputs quiet while the detect logic restarts */
	if (val & TSC2101_CTRL7_HDDETFL) {
		ret = regmap_set_bits(map, TSC2101_REG_POWER,
				      TSC2101_PWR_OUTPUTS);
		if (ret)
			return ret;
	}
	msleep(400);

	ret = regmap_write(map, TSC2101_REG_GPIO_CTRL, TSC2101_GPIO_GPO2EN);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_AUDIO_CTRL7, 0);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_AUDIO_CTRL7,
				   TSC2101_CTRL7_ON);
	if (ret)
		return ret;
	/* Longer than the 128 ms headset debounce */
	msleep(200);

	ret = regmap_read(map, TSC2101_REG_AUDIO_CTRL7, &val);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_GPIO_CTRL, 0);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_AUDIO_CTRL7,
				   TSC2101_CTRL7_ARMED);
	if (ret)
		return ret;

	codec->headset = val & TSC2101_CTRL7_HDDETFL;
	if (codec->output_on)
		ret = tsc2101_codec_route(codec);
	tsc2101_codec_report(codec);

	return ret;
}

static void tsc2101_codec_detect_work(struct work_struct *work)
{
	struct tsc2101_codec *codec = container_of(work, struct tsc2101_codec,
						   detect_work);

	mutex_lock(&codec->lock);
	tsc2101_codec_detect(codec);
	mutex_unlock(&codec->lock);
}

static int tsc2101_output_event(struct snd_soc_dapm_widget *w,
				struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	int ret = 0;

	mutex_lock(&codec->lock);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		ret = tsc2101_codec_route(codec);
		codec->output_on = !ret;
		/* Without the interrupt, nothing else refreshes the state */
		if (!codec->tsc->irq_headset)
			schedule_work(&codec->detect_work);
		break;
	case SND_SOC_DAPM_PRE_PMD:
		codec->output_on = false;
		ret = regmap_set_bits(codec->tsc->regmap, TSC2101_REG_POWER,
				      TSC2101_PWR_OUTPUTS);
		break;
	}

	mutex_unlock(&codec->lock);

	return ret;
}

static irqreturn_t tsc2101_headset_irq(int irq, void *data)
{
	struct tsc2101_codec *codec = data;

	mutex_lock(&codec->lock);
	tsc2101_codec_detect(codec);
	mutex_unlock(&codec->lock);

	return IRQ_HANDLED;
}

static const struct snd_kcontrol_new tsc2101_snd_controls[] = {
	SOC_DOUBLE("DAC Playback Volume", TSC2101_REG_DAC_PGA, 8, 0, 0x7f, 1),
};

static const struct snd_soc_dapm_widget tsc2101_dapm_widgets[] = {
	SND_SOC_DAPM_DAC("DAC", "Playback", TSC2101_REG_POWER, 10, 1),
	SND_SOC_DAPM_SUPPLY("VGND", TSC2101_REG_POWER, 8, 1, NULL, 0),
	SND_SOC_DAPM_OUT_DRV_E("Output Driver", SND_SOC_NOPM, 0, 0, NULL, 0,
			       tsc2101_output_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("SPK1"),
	SND_SOC_DAPM_OUTPUT("SPK2"),
	SND_SOC_DAPM_OUTPUT("OUT8P"),
	SND_SOC_DAPM_OUTPUT("OUT8N"),
};

static const struct snd_soc_dapm_route tsc2101_dapm_routes[] = {
	{ "Output Driver", NULL, "DAC" },
	{ "Output Driver", NULL, "VGND" },
	{ "SPK1", NULL, "Output Driver" },
	{ "SPK2", NULL, "Output Driver" },
	{ "OUT8P", NULL, "Output Driver" },
	{ "OUT8N", NULL, "Output Driver" },
};

static int tsc2101_set_dai_sysclk(struct snd_soc_dai *dai, int clk_id,
				  unsigned int freq, int dir)
{
	struct tsc2101_codec *codec = snd_soc_dai_get_drvdata(dai);

	codec->mclk = freq;

	return 0;
}

static int tsc2101_set_dai_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	unsigned int provider = fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK;

	if (provider != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;
	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	return 0;
}

static int tsc2101_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct tsc2101_codec *codec = snd_soc_dai_get_drvdata(dai);

	unsigned int rate = params_rate(params);

	if (codec->mclk && codec->mclk != rate * TSC2101_MCLK_FS) {
		dev_err(dai->dev, "MCLK %u Hz is not %u fs\n", codec->mclk,
			TSC2101_MCLK_FS);
		return -EINVAL;
	}

	return 0;
}

static int tsc2101_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct tsc2101_codec *codec = snd_soc_dai_get_drvdata(dai);
	struct regmap *map = codec->tsc->regmap;
	unsigned int val;
	int ret;

	if (!mute)
		return regmap_clear_bits(map, TSC2101_REG_DAC_PGA,
					 TSC2101_DAC_MUTE);

	/*
	 * The vendor driver writes 0xffff, maximum attenuation as well; only
	 * the mute bits are set here so the mixer volume survives the stream.
	 */
	ret = regmap_set_bits(map, TSC2101_REG_DAC_PGA, TSC2101_DAC_MUTE);
	if (ret)
		return ret;

	/* Let the soft-stepped mute finish before the clocks stop */
	ret = regmap_read_poll_timeout(map, TSC2101_REG_AUDIO_CTRL2, val,
				       (val & TSC2101_DAC_STEP_DONE) ==
				       TSC2101_DAC_STEP_DONE, 1000, 50000);
	if (ret == -ETIMEDOUT)
		dev_dbg(dai->dev, "DAC soft mute did not complete\n");

	return ret == -ETIMEDOUT ? 0 : ret;
}

static const struct snd_soc_dai_ops tsc2101_dai_ops = {
	.set_sysclk = tsc2101_set_dai_sysclk,
	.set_fmt = tsc2101_set_dai_fmt,
	.hw_params = tsc2101_hw_params,
	.mute_stream = tsc2101_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver tsc2101_dai = {
	.name = "tsc2101-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_44100,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &tsc2101_dai_ops,
};

static int tsc2101_set_bias_level(struct snd_soc_component *component,
				  enum snd_soc_bias_level level)
{
	struct snd_soc_dapm_context *dapm =
		snd_soc_component_to_dapm(component);
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	struct regmap *map = codec->tsc->regmap;

	switch (level) {
	case SND_SOC_BIAS_OFF:
		return regmap_set_bits(map, TSC2101_REG_AUDIO_CTRL4,
				       TSC2101_CTRL4_OFF);
	case SND_SOC_BIAS_STANDBY:
		if (snd_soc_dapm_get_bias_level(dapm) == SND_SOC_BIAS_OFF)
			return regmap_clear_bits(map, TSC2101_REG_AUDIO_CTRL4,
						 TSC2101_CTRL4_OFF);
		break;
	default:
		break;
	}

	return 0;
}

static int tsc2101_set_jack(struct snd_soc_component *component,
			    struct snd_soc_jack *jack, void *data)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);

	mutex_lock(&codec->lock);
	codec->jack = jack;
	tsc2101_codec_report(codec);
	mutex_unlock(&codec->lock);

	return 0;
}

static int tsc2101_component_probe(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	int ret;

	snd_soc_component_init_regmap(component, codec->tsc->regmap);

	ret = regmap_multi_reg_write(codec->tsc->regmap, tsc2101_codec_init,
				     ARRAY_SIZE(tsc2101_codec_init));
	if (ret)
		return ret;

	schedule_work(&codec->detect_work);

	return 0;
}

static void tsc2101_component_remove(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);

	cancel_work_sync(&codec->detect_work);

	/* The headset interrupt outlives the card that owns the jack */
	mutex_lock(&codec->lock);
	codec->jack = NULL;
	mutex_unlock(&codec->lock);
}

static int tsc2101_component_suspend(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);

	cancel_work_sync(&codec->detect_work);

	return 0;
}

/* A headset may have been plugged or pulled while asleep */
static int tsc2101_component_resume(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);

	schedule_work(&codec->detect_work);

	return 0;
}

static const struct snd_soc_component_driver tsc2101_component = {
	.probe = tsc2101_component_probe,
	.remove = tsc2101_component_remove,
	.suspend = tsc2101_component_suspend,
	.resume = tsc2101_component_resume,
	.set_bias_level = tsc2101_set_bias_level,
	.set_jack = tsc2101_set_jack,
	.controls = tsc2101_snd_controls,
	.num_controls = ARRAY_SIZE(tsc2101_snd_controls),
	.dapm_widgets = tsc2101_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(tsc2101_dapm_widgets),
	.dapm_routes = tsc2101_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(tsc2101_dapm_routes),
	.endianness = 1,
};

static int tsc2101_codec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tsc2101 *tsc = dev_get_drvdata(dev->parent);
	struct tsc2101_codec *codec;
	struct clk *mclk;
	int ret;

	if (!tsc)
		return -EPROBE_DEFER;

	device_set_of_node_from_dev(dev, dev->parent);

	codec = devm_kzalloc(dev, sizeof(*codec), GFP_KERNEL);
	if (!codec)
		return -ENOMEM;

	codec->tsc = tsc;
	INIT_WORK(&codec->detect_work, tsc2101_codec_detect_work);
	ret = devm_mutex_init(dev, &codec->lock);
	if (ret)
		return ret;

	/*
	 * The codec's reference clock runs from MCLK even with the PLL off;
	 * the rate itself comes from the card through set_sysclk.
	 */
	mclk = devm_clk_get_optional_enabled(dev, "mclk");
	if (IS_ERR(mclk))
		return dev_err_probe(dev, PTR_ERR(mclk),
				     "failed to get MCLK\n");

	platform_set_drvdata(pdev, codec);

	if (tsc->irq_headset) {
		ret = devm_request_threaded_irq(dev, tsc->irq_headset, NULL,
						tsc2101_headset_irq,
						IRQF_ONESHOT,
						"tsc2101-headset", codec);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request headset IRQ\n");
	}

	return devm_snd_soc_register_component(dev, &tsc2101_component,
					       &tsc2101_dai, 1);
}

static struct platform_driver tsc2101_codec_driver = {
	.driver = {
		.name = "tsc2101-codec",
	},
	.probe = tsc2101_codec_probe,
};
module_platform_driver(tsc2101_codec_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("TI TSC2101 audio codec driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:tsc2101-codec");
