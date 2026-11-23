// SPDX-License-Identifier: GPL-2.0-only
/*
 * Texas Instruments (Burr-Brown) PCM1741 stereo audio DAC
 *
 * The control port takes 16-bit words, MSB first: a zero bit, a 7-bit
 * register index and a data byte. It has no read back, so every register
 * lives in the cache only.
 *
 * Copyright (C) 2026 Koen Kooi
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define PCM1741_ATT_L		0x10
#define PCM1741_ATT_R		0x11
#define PCM1741_MUTE		0x12
#define PCM1741_MUTE_MUT1	BIT(0)
#define PCM1741_MUTE_MUT2	BIT(1)
#define PCM1741_MUTE_OVER	BIT(6)
#define PCM1741_DAC		0x13
#define PCM1741_DAC_DAC1	BIT(0)
#define PCM1741_DAC_DAC2	BIT(1)
#define PCM1741_DAC_DM12	BIT(4)
#define PCM1741_DAC_DMF		GENMASK(6, 5)
#define PCM1741_FORMAT		0x14
#define PCM1741_FORMAT_FMT	GENMASK(2, 0)
#define PCM1741_FORMAT_FLT	BIT(5)
#define PCM1741_ZERO		0x16

#define PCM1741_FMT_RIGHT_J_16	3
#define PCM1741_FMT_I2S		4
#define PCM1741_FMT_LEFT_J	5

static const char * const pcm1741_supply_names[] = { "vdd", "vcc" };

struct pcm1741 {
	struct regmap *regmap;
	struct clk *sck;
	struct regulator_bulk_data supplies[ARRAY_SIZE(pcm1741_supply_names)];
	unsigned int sysclk;
	unsigned int fmt;
};

static const struct reg_default pcm1741_reg_defaults[] = {
	{ PCM1741_ATT_L,	0xff },
	{ PCM1741_ATT_R,	0xff },
	{ PCM1741_MUTE,		0x00 },
	{ PCM1741_DAC,		0x00 },
	{ PCM1741_FORMAT,	0x05 },
	{ PCM1741_ZERO,		0x00 },
};

/* Register 0x15 is reserved for test operation. */
static bool pcm1741_writeable_reg(struct device *dev, unsigned int reg)
{
	return (reg >= PCM1741_ATT_L && reg <= PCM1741_FORMAT) ||
	       reg == PCM1741_ZERO;
}

static bool pcm1741_readable_reg(struct device *dev, unsigned int reg)
{
	return false;
}

static const struct regmap_config pcm1741_regmap_config = {
	.reg_bits		= 8,
	.val_bits		= 8,
	.max_register		= PCM1741_ZERO,
	.writeable_reg		= pcm1741_writeable_reg,
	.readable_reg		= pcm1741_readable_reg,
	.reg_defaults		= pcm1741_reg_defaults,
	.num_reg_defaults	= ARRAY_SIZE(pcm1741_reg_defaults),
	.cache_type		= REGCACHE_MAPLE,
};

/* 128 is mute, 129 is -63 dB and 255 is 0 dB. */
static const DECLARE_TLV_DB_SCALE(pcm1741_att_tlv, -6350, 50, 1);

static const struct snd_kcontrol_new pcm1741_controls[] = {
	SOC_DOUBLE_R_RANGE_TLV("Digital Playback Volume", PCM1741_ATT_L,
			       PCM1741_ATT_R, 0, 128, 255, 0, pcm1741_att_tlv),
	SOC_SINGLE("De-emphasis Switch", PCM1741_DAC, 4, 1, 0),
	SOC_SINGLE("Oversampling 128x Switch", PCM1741_MUTE, 6, 1, 0),
};

static const struct snd_soc_dapm_widget pcm1741_dapm_widgets[] = {
	SND_SOC_DAPM_DAC("DACL", "Playback", PCM1741_DAC, 0, 1),
	SND_SOC_DAPM_DAC("DACR", "Playback", PCM1741_DAC, 1, 1),
	SND_SOC_DAPM_OUTPUT("VOUTL"),
	SND_SOC_DAPM_OUTPUT("VOUTR"),
};

static const struct snd_soc_dapm_route pcm1741_dapm_routes[] = {
	{ "VOUTL", NULL, "DACL" },
	{ "VOUTR", NULL, "DACR" },
};

/*
 * The port latches a word relative to SCK, so the cache is written out
 * only once SCK runs, and only after the 1024 SCK cycles of the power-on
 * reset: 0.5 ms at 256 fs and 8 kHz.
 */
static int pcm1741_port_on(struct pcm1741 *priv)
{
	int ret;

	ret = clk_prepare_enable(priv->sck);
	if (ret)
		return ret;

	usleep_range(1000, 2000);

	regcache_cache_only(priv->regmap, false);
	ret = regcache_sync_region(priv->regmap, PCM1741_ATT_L, PCM1741_ZERO);
	if (ret) {
		regcache_cache_only(priv->regmap, true);
		clk_disable_unprepare(priv->sck);
	}

	return ret;
}

static void pcm1741_port_off(struct pcm1741 *priv)
{
	regcache_cache_only(priv->regmap, true);
	clk_disable_unprepare(priv->sck);
}

static int pcm1741_set_bias_level(struct snd_soc_component *component,
				  enum snd_soc_bias_level level)
{
	struct pcm1741 *priv = snd_soc_component_get_drvdata(component);
	struct snd_soc_dapm_context *dapm = snd_soc_component_to_dapm(component);
	enum snd_soc_bias_level old = snd_soc_dapm_get_bias_level(dapm);

	switch (level) {
	case SND_SOC_BIAS_ON:
		break;
	case SND_SOC_BIAS_PREPARE:
		if (old == SND_SOC_BIAS_STANDBY)
			return pcm1741_port_on(priv);
		break;
	case SND_SOC_BIAS_STANDBY:
		if (old == SND_SOC_BIAS_OFF)
			return regulator_bulk_enable(ARRAY_SIZE(priv->supplies),
						     priv->supplies);
		if (old == SND_SOC_BIAS_PREPARE)
			pcm1741_port_off(priv);
		break;
	case SND_SOC_BIAS_OFF:
		regulator_bulk_disable(ARRAY_SIZE(priv->supplies),
				       priv->supplies);
		break;
	}

	return 0;
}

static int pcm1741_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct pcm1741 *priv = snd_soc_component_get_drvdata(dai->component);

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_RIGHT_J:
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_LEFT_J:
		priv->fmt = fmt & SND_SOC_DAIFMT_FORMAT_MASK;
		return 0;
	default:
		return -EINVAL;
	}
}

static int pcm1741_set_sysclk(struct snd_soc_dai *dai, int clk_id,
			      unsigned int freq, int dir)
{
	struct pcm1741 *priv = snd_soc_component_get_drvdata(dai->component);
	int ret;

	if (dir != SND_SOC_CLOCK_IN)
		return -EINVAL;

	if (priv->sck) {
		ret = clk_set_rate(priv->sck, freq);
		if (ret)
			return ret;
	}

	priv->sysclk = freq;

	return 0;
}

static int pcm1741_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	struct pcm1741 *priv = snd_soc_component_get_drvdata(component);
	unsigned int rate = params_rate(params);
	unsigned int fmt, dmf, ratio;
	int ret;

	if (priv->sysclk) {
		ratio = priv->sysclk / rate;
		if (priv->sysclk % rate ||
		    (ratio != 256 && ratio != 384 && ratio != 512 &&
		     (ratio != 768 || rate > 64000))) {
			dev_err(dai->dev, "SCK %u Hz does not fit %u Hz\n",
				priv->sysclk, rate);
			return -EINVAL;
		}
	}

	switch (priv->fmt) {
	case SND_SOC_DAIFMT_RIGHT_J:
		fmt = PCM1741_FMT_RIGHT_J_16;
		break;
	case SND_SOC_DAIFMT_I2S:
		fmt = PCM1741_FMT_I2S;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		fmt = PCM1741_FMT_LEFT_J;
		break;
	default:
		return -EINVAL;
	}

	ret = snd_soc_component_update_bits(component, PCM1741_FORMAT,
					    PCM1741_FORMAT_FMT, fmt);
	if (ret < 0)
		return ret;

	/* The de-emphasis filter has settings for these three rates only. */
	switch (rate) {
	case 48000:
		dmf = 1;
		break;
	case 32000:
		dmf = 2;
		break;
	default:
		dmf = 0;
		break;
	}

	ret = snd_soc_component_update_bits(component, PCM1741_DAC,
					    PCM1741_DAC_DMF,
					    FIELD_PREP(PCM1741_DAC_DMF, dmf));

	return ret < 0 ? ret : 0;
}

static int pcm1741_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	unsigned int mask = PCM1741_MUTE_MUT1 | PCM1741_MUTE_MUT2;
	int ret;

	ret = snd_soc_component_update_bits(dai->component, PCM1741_MUTE, mask,
					    mute ? mask : 0);

	return ret < 0 ? ret : 0;
}

static const struct snd_soc_dai_ops pcm1741_dai_ops = {
	.set_fmt		= pcm1741_set_fmt,
	.set_sysclk		= pcm1741_set_sysclk,
	.hw_params		= pcm1741_hw_params,
	.mute_stream		= pcm1741_mute_stream,
	.no_capture_mute	= 1,
};

static struct snd_soc_dai_driver pcm1741_dai = {
	.name = "pcm1741-hifi",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_CONTINUOUS,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &pcm1741_dai_ops,
};

static const struct snd_soc_component_driver pcm1741_component = {
	.set_bias_level		= pcm1741_set_bias_level,
	.controls		= pcm1741_controls,
	.num_controls		= ARRAY_SIZE(pcm1741_controls),
	.dapm_widgets		= pcm1741_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(pcm1741_dapm_widgets),
	.dapm_routes		= pcm1741_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(pcm1741_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static int pcm1741_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct pcm1741 *priv;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(priv->supplies); i++)
		priv->supplies[i].supply = pcm1741_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(priv->supplies),
				      priv->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "cannot get supplies\n");

	priv->sck = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(priv->sck))
		return dev_err_probe(dev, PTR_ERR(priv->sck),
				     "cannot get the system clock\n");

	priv->regmap = devm_regmap_init_spi(spi, &pcm1741_regmap_config);
	if (IS_ERR(priv->regmap))
		return dev_err_probe(dev, PTR_ERR(priv->regmap),
				     "cannot set up the register map\n");

	/*
	 * Soft mute is set before the first write-out, so the DACs come up
	 * muted and the stream start lifts the mute.
	 */
	regcache_cache_only(priv->regmap, true);
	regmap_set_bits(priv->regmap, PCM1741_MUTE,
			PCM1741_MUTE_MUT1 | PCM1741_MUTE_MUT2);

	spi_set_drvdata(spi, priv);

	return devm_snd_soc_register_component(dev, &pcm1741_component,
					       &pcm1741_dai, 1);
}

static const struct of_device_id pcm1741_of_match[] = {
	{ .compatible = "ti,pcm1741" },
	{ }
};
MODULE_DEVICE_TABLE(of, pcm1741_of_match);

static const struct spi_device_id pcm1741_spi_ids[] = {
	{ "pcm1741" },
	{ }
};
MODULE_DEVICE_TABLE(spi, pcm1741_spi_ids);

static struct spi_driver pcm1741_driver = {
	.driver = {
		.name		= "pcm1741",
		.of_match_table	= pcm1741_of_match,
	},
	.id_table	= pcm1741_spi_ids,
	.probe		= pcm1741_probe,
};
module_spi_driver(pcm1741_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("ASoC Texas Instruments PCM1741 DAC driver");
MODULE_LICENSE("GPL");
