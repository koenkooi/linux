// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TSC2101 audio codec
 *
 * Playback through the stereo DAC. The output stage follows the codec's own
 * headset detection: with a headset plugged in, the DAC drives SPK1 and SPK2
 * with the capless VGND return; otherwise it drives the loudspeaker driver
 * on OUT8P/OUT8N.
 *
 * Capture from one of the two microphone inputs through the mono ADC, which
 * the codec sends in both channels.
 *
 * The codec is a clock consumer on I2S. With the PLL bypassed and Q = 2 its
 * reference rate is MCLK / 256, so MCLK must be 256 fs.
 */

#include <linux/bitfield.h>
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
#include <sound/tlv.h>

#define TSC2101_DAC_MUTE	0x8080
#define TSC2101_DAC_STEP_DONE	GENMASK(3, 2)

/* Power Down: SPK1 driver, SPK2 driver and loudspeaker driver */
#define TSC2101_PWR_OUTPUTS	(BIT(12) | BIT(11) | BIT(6))
#define TSC2101_PWR_HEADSET	BIT(6)
#define TSC2101_PWR_SPEAKER	(BIT(12) | BIT(11))

/*
 * Everything off. The vendor table also sets EFFCTL (bit 1) here, but the
 * vendor driver loads coefficients of its own into that filter. At its
 * default bass and treble settings those are flat at 0 dB, the same as no
 * filter. The reset ones attenuate everything above some 150 Hz by up to
 * 3 dB.
 */
#define TSC2101_POWER_INIT	0xffc0

/* Audio Control 5: DAC to SPK1/SPK2 routing and capless headset mode */
#define TSC2101_CTRL5_ROUTE	0x6187
#define TSC2101_CTRL5_HEADSET	0x2101
#define TSC2101_CTRL5_SPEAKER	0x6007

/* Mixer PGA: sidetone muted, handset microphone input to the ADC */
#define TSC2101_MIXER_PGA_INIT	0x8030

/*
 * Headset and handset PGA: 20 ms attack and 100 ms decay time and a target
 * of -5.5 dB for the AGC, which owns the gain while it is on
 */
#define TSC2101_MIC_MUTE	BIT(15)
#define TSC2101_MIC_GAIN	GENMASK(14, 8)
#define TSC2101_MIC_GAIN_MAX	119
#define TSC2101_MIC_AGC_TIME	0x0006
#define TSC2101_MIC_AGC_ON	BIT(0)

/* Audio Control 2: the microphone PGA has reached its setting, AGC off */
#define TSC2101_MIC_STEP_DONE	BIT(0)

/* Audio Control 6: SPK1 signal to the loudspeaker driver */
#define TSC2101_CTRL6_SPK2LS	BIT(15)
#define TSC2101_CTRL6_INIT	0x0030

/*
 * Audio Control 7: headset detection on, 128 ms headset and 32 ms button
 * debounce, and with DGPIO2 the detect interrupt on the codec's GPIO2
 */
#define TSC2101_CTRL7_DETECT	BIT(15)
#define TSC2101_CTRL7_HDCELL	BIT(14)	/* detected one with a microphone */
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
/*
 * Audio Control 4: no soft-stepping for the unused sidetone, cell phone and
 * buzzer PGAs, 2 dB of AGC hysteresis, 2.5 V bias for the headset microphone
 */
#define TSC2101_CTRL4_INIT	0x3a80
/* PLL disabled, Q = 2: Fsref = MCLK / 256 */
#define TSC2101_PLL1_INIT	0x1004

#define TSC2101_MCLK_FS		256

enum {
	TSC2101_MIC_HANDSET,
	TSC2101_MIC_HEADSET,
	TSC2101_NUM_MICS
};

struct tsc2101_mic {
	unsigned int gain;
	bool agc;
};

struct tsc2101_codec {
	struct tsc2101 *tsc;
	struct snd_soc_jack jack;
	bool jack_ready;
	struct work_struct detect_work;
	struct mutex lock;	/* protects the state below and the routing */
	unsigned int mclk;
	bool output_on;
	bool headset;
	bool headset_mic;
	struct tsc2101_mic mics[TSC2101_NUM_MICS];
	bool capturing;
	unsigned int saved_dac_pga;
	unsigned int saved_mixer_pga;
};

/*
 * The vendor driver's programming, taken word for word: only the fields
 * named above are known to matter, and the rest (keyclick, buzzer and AGC
 * settings) are kept as the vendor wrote them rather than guessed. Unlike
 * the vendor table, the DAC and VGND are left powered down here for DAPM to
 * switch, and the effects filter is off.
 */
static const struct reg_sequence tsc2101_codec_init[] = {
	{ TSC2101_REG_AUDIO_CTRL1, TSC2101_CTRL1_INIT },
	{ TSC2101_REG_HEADSET_PGA, 0x8007 },
	{ TSC2101_REG_DAC_PGA, 0x8080 },
	{ TSC2101_REG_MIXER_PGA, TSC2101_MIXER_PGA_INIT },
	{ TSC2101_REG_AUDIO_CTRL2, 0x44f2 },
	{ TSC2101_REG_POWER, TSC2101_POWER_INIT },
	{ TSC2101_REG_AUDIO_CTRL3, TSC2101_CTRL3_INIT },
	{ TSC2101_REG_PLL1, TSC2101_PLL1_INIT },
	{ TSC2101_REG_PLL2, 0x0000 },
	{ TSC2101_REG_AUDIO_CTRL4, TSC2101_CTRL4_INIT },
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
	int status = 0;

	if (!codec->jack_ready)
		return;

	if (codec->headset)
		status = codec->headset_mic ? SND_JACK_HEADSET :
					      SND_JACK_HEADPHONE;

	snd_soc_jack_report(&codec->jack, status, SND_JACK_HEADSET);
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
	codec->headset_mic = val & TSC2101_CTRL7_HDCELL;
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

/*
 * With the AGC on, a read of the PGA register returns the gain that it uses
 * at the time, so write the whole register from the settings.
 *
 * A muted input has its AGC off, because TSC2101_MIC_STEP_DONE is the AGC's
 * saturation flag while that is on.
 *
 * Called with codec->lock held.
 */
static int tsc2101_write_mic(struct tsc2101_codec *codec, int i)
{
	static const unsigned int regs[TSC2101_NUM_MICS] = {
		[TSC2101_MIC_HANDSET] = TSC2101_REG_HANDSET_PGA,
		[TSC2101_MIC_HEADSET] = TSC2101_REG_HEADSET_PGA,
	};
	const struct tsc2101_mic *mic = &codec->mics[i];
	unsigned int val = TSC2101_MIC_AGC_TIME;

	if (mic->agc && codec->capturing)
		val |= TSC2101_MIC_AGC_ON;
	else
		val |= FIELD_PREP(TSC2101_MIC_GAIN, mic->gain);
	if (!codec->capturing)
		val |= TSC2101_MIC_MUTE;

	return regmap_write(codec->tsc->regmap, regs[i], val);
}

static int tsc2101_write_mics(struct tsc2101_codec *codec)
{
	int i, ret = 0;

	for (i = 0; i < TSC2101_NUM_MICS && !ret; i++)
		ret = tsc2101_write_mic(codec, i);

	return ret;
}

static int tsc2101_adc_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	unsigned int val;
	int ret;

	mutex_lock(&codec->lock);
	codec->capturing = event == SND_SOC_DAPM_POST_PMU;
	ret = tsc2101_write_mics(codec);
	mutex_unlock(&codec->lock);

	if (ret || event != SND_SOC_DAPM_PRE_PMD)
		return ret;

	/*
	 * The vendor driver's order: wait for the PGA to step down, which
	 * takes a running clock, and some more before the ADC goes off. It
	 * goes on when the flag does not come, too.
	 */
	ret = regmap_read_poll_timeout(codec->tsc->regmap,
				       TSC2101_REG_AUDIO_CTRL2, val,
				       val & TSC2101_MIC_STEP_DONE,
				       1000, 50000);
	if (ret && ret != -ETIMEDOUT)
		return ret;
	msleep(20);

	return 0;
}

/* The vendor driver waits this long before it uses the handset bias. */
static int tsc2101_micbias_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	msleep(50);

	return 0;
}

static int tsc2101_get_mic_gain(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct tsc2101_codec *codec =
		snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	ucontrol->value.integer.value[0] = codec->mics[mc->reg].gain;

	return 0;
}

static int tsc2101_put_mic_gain(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct tsc2101_codec *codec =
		snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	long gain = ucontrol->value.integer.value[0];
	struct tsc2101_mic *mic = &codec->mics[mc->reg];
	int ret = 0;

	if (gain < 0 || gain > mc->max)
		return -EINVAL;

	mutex_lock(&codec->lock);
	if (mic->gain != gain) {
		mic->gain = gain;
		ret = tsc2101_write_mic(codec, mc->reg) ?: 1;
	}
	mutex_unlock(&codec->lock);

	return ret;
}

static int tsc2101_get_mic_agc(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct tsc2101_codec *codec =
		snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.integer.value[0] =
		codec->mics[kcontrol->private_value].agc;

	return 0;
}

static int tsc2101_put_mic_agc(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct tsc2101_codec *codec =
		snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	struct tsc2101_mic *mic = &codec->mics[kcontrol->private_value];
	bool agc = ucontrol->value.integer.value[0];
	int ret = 0;

	mutex_lock(&codec->lock);
	if (mic->agc != agc) {
		mic->agc = agc;
		ret = tsc2101_write_mic(codec, kcontrol->private_value) ?: 1;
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

/* -63.5 to 0 dB in 0.5 dB steps */
static const DECLARE_TLV_DB_SCALE(tsc2101_dac_tlv, -6350, 50, 0);
/* 0 to 59.5 dB in 0.5 dB steps */
static const DECLARE_TLV_DB_SCALE(tsc2101_mic_tlv, 0, 50, 0);

static const struct snd_kcontrol_new tsc2101_snd_controls[] = {
	SOC_DOUBLE_TLV("DAC Playback Volume", TSC2101_REG_DAC_PGA, 8, 0, 0x7f, 1,
		       tsc2101_dac_tlv),
	/* the volumes only have an effect with the AGC off */
	SOC_SINGLE_EXT_TLV("Internal Mic Capture Volume", TSC2101_MIC_HANDSET,
			   0, TSC2101_MIC_GAIN_MAX, 0, tsc2101_get_mic_gain,
			   tsc2101_put_mic_gain, tsc2101_mic_tlv),
	SOC_SINGLE_BOOL_EXT("Internal Mic AGC Switch", TSC2101_MIC_HANDSET,
			    tsc2101_get_mic_agc, tsc2101_put_mic_agc),
	SOC_SINGLE_EXT_TLV("Headset Mic Capture Volume", TSC2101_MIC_HEADSET,
			   0, TSC2101_MIC_GAIN_MAX, 0, tsc2101_get_mic_gain,
			   tsc2101_put_mic_gain, tsc2101_mic_tlv),
	SOC_SINGLE_BOOL_EXT("Headset Mic AGC Switch", TSC2101_MIC_HEADSET,
			    tsc2101_get_mic_agc, tsc2101_put_mic_agc),
};

static const char * const tsc2101_input_sel[] = {
	"Headset Mic", "Internal Mic",
};

/* MICSEL: single-ended input MICIN_HED or MICIN_HND */
static SOC_ENUM_SINGLE_DECL(tsc2101_input_enum, TSC2101_REG_MIXER_PGA, 5,
			    tsc2101_input_sel);

static const struct snd_kcontrol_new tsc2101_input_mux =
	SOC_DAPM_ENUM("Route", tsc2101_input_enum);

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
	SND_SOC_DAPM_ADC_E("ADC", "Capture", TSC2101_REG_POWER, 9, 1,
			   tsc2101_adc_event,
			   SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_MUX("Input Mux", SND_SOC_NOPM, 0, 0, &tsc2101_input_mux),
	SND_SOC_DAPM_SUPPLY("MICBIAS_HND", TSC2101_REG_POWER, 15, 1,
			    tsc2101_micbias_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY("MICBIAS_HED", TSC2101_REG_POWER, 14, 1,
			    tsc2101_micbias_event, SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_INPUT("MICIN_HND"),
	SND_SOC_DAPM_INPUT("MICIN_HED"),
};

static const struct snd_soc_dapm_route tsc2101_dapm_routes[] = {
	{ "Output Driver", NULL, "DAC" },
	{ "Output Driver", NULL, "VGND" },
	{ "SPK1", NULL, "Output Driver" },
	{ "SPK2", NULL, "Output Driver" },
	{ "OUT8P", NULL, "Output Driver" },
	{ "OUT8N", NULL, "Output Driver" },
	{ "ADC", NULL, "Input Mux" },
	{ "Input Mux", "Internal Mic", "MICIN_HND" },
	{ "Input Mux", "Headset Mic", "MICIN_HED" },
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
	.capture = {
		.stream_name = "Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_44100,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.symmetric_rate = 1,
	.ops = &tsc2101_dai_ops,
};

static int tsc2101_component_probe(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	int i, ret;

	snd_soc_component_init_regmap(component, codec->tsc->regmap);

	/* the vendor driver's default, and the lowest of its manual gains */
	for (i = 0; i < TSC2101_NUM_MICS; i++) {
		codec->mics[i].agc = true;
		codec->mics[i].gain = 0x28;
	}
	codec->capturing = false;

	ret = regmap_multi_reg_write(codec->tsc->regmap, tsc2101_codec_init,
				     ARRAY_SIZE(tsc2101_codec_init));
	if (ret)
		return ret;

	ret = snd_soc_card_jack_new(component->card, "Headset Jack",
				    SND_JACK_HEADSET, &codec->jack);
	if (ret)
		return ret;

	mutex_lock(&codec->lock);
	codec->jack_ready = true;
	mutex_unlock(&codec->lock);

	schedule_work(&codec->detect_work);

	return 0;
}

static void tsc2101_component_remove(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);

	cancel_work_sync(&codec->detect_work);

	/* The headset interrupt outlives the card that owns the jack */
	mutex_lock(&codec->lock);
	codec->jack_ready = false;
	mutex_unlock(&codec->lock);
}

static int tsc2101_component_suspend(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	struct regmap *map = codec->tsc->regmap;
	int ret;

	cancel_work_sync(&codec->detect_work);

	/* the user's DAC volume and input, which have no other copy */
	ret = regmap_read(map, TSC2101_REG_DAC_PGA, &codec->saved_dac_pga);
	if (!ret)
		ret = regmap_read(map, TSC2101_REG_MIXER_PGA,
				  &codec->saved_mixer_pga);

	return ret;
}

/*
 * The codec may have lost its supply. Everything is powered down at this
 * point, and the DAC is unmuted after this if a stream goes on.
 */
static int tsc2101_restore(struct tsc2101_codec *codec)
{
	struct regmap *map = codec->tsc->regmap;
	int ret;

	ret = regmap_multi_reg_write(map, tsc2101_codec_init,
				     ARRAY_SIZE(tsc2101_codec_init));
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_DAC_PGA,
				   codec->saved_dac_pga | TSC2101_DAC_MUTE);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_MIXER_PGA,
				   codec->saved_mixer_pga);
	if (!ret)
		ret = tsc2101_write_mics(codec);

	return ret;
}

static int tsc2101_component_resume(struct snd_soc_component *component)
{
	struct tsc2101_codec *codec = snd_soc_component_get_drvdata(component);
	int ret;

	mutex_lock(&codec->lock);
	ret = tsc2101_restore(codec);
	mutex_unlock(&codec->lock);

	/* A headset may have been plugged or pulled while asleep */
	schedule_work(&codec->detect_work);

	return ret;
}

static const struct snd_soc_component_driver tsc2101_component = {
	.probe = tsc2101_component_probe,
	.remove = tsc2101_component_remove,
	.suspend = tsc2101_component_suspend,
	.resume = tsc2101_component_resume,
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
