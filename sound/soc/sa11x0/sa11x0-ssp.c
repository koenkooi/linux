// SPDX-License-Identifier: GPL-2.0-only
/*
 * sa11x0-ssp.c -- ASoC CPU DAI driver for the SA-1110 Ser4 SSP
 *
 * Wired on the HP/Compaq iPAQ h38xx family to a UDA1341TS codec, and on
 * the Sharp SL-5500 to a PCM1741 DAC, with a 16-bit TI-format frame. The
 * SSP drives both the bit clock and the frame; it divides the bit clock
 * from a reference clock on GPIO19 (SSCR1_ECS).
 *
 * The SSP only clocks while it has something to send, so it receives nothing
 * unless it transmits, too. A capture stream without a playback stream next
 * to it therefore has the transmit DMA channel send zeros.
 *
 * Copyright (C) 2026 Koen Kooi
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <sound/core.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Ser4SSCR0/1, Ser4SSDR, Ser4SSSR (mach-sa1100/include/mach/SA-1100.h) */
#define SSP_SSCR0		0x00
#define SSP_SSCR1		0x04
#define SSP_SSDR		0x0c
#define SSP_SSSR		0x14

#define SSCR0_DSS_16		0x0f		/* Fld(4,0): DataSize(16) = (16-1) << 0 */
#define SSCR0_FRF_TI		BIT(4)		/* Fld(2,4) = 1: TI synchronous serial */
#define SSCR0_SCR_MASK		GENMASK(15, 8)	/* Fld(8,8) */
#define SSCR0_SERCLKDIV(div)	((((div) - 2) / 2) << 8)
#define SSCR0_SSE		BIT(7)

#define SSCR1_ECS		BIT(5)		/* External Clock (GPIO[19]) */

#define SSSR_RNE		BIT(2)		/* Receive FIFO not empty */

#define SSP_RX_FIFO_DEPTH	12

/* Fits one DMA transfer; an even number of samples keeps left and right. */
#define SSP_ZERO_BYTES		4096

struct sa11x0_ssp {
	struct device *dev;
	void __iomem *base;
	phys_addr_t phys_base;
	/* GPIO19 reference, when the devicetree names its source */
	struct clk *clk;
	bool clk_on;
	/* streams between hw_params() and hw_free(), as BIT(stream) */
	unsigned int configured;
	unsigned int sysclk;
	u32 saved_sscr0;
	struct snd_dmaengine_dai_dma_data dma_playback;
	struct snd_dmaengine_dai_dma_data dma_capture;

	/* the channels of the PCM component, and the zeros to transmit */
	struct dma_chan *tx;
	struct dma_chan *rx;
	struct device *zero_dev;
	void *zero;
	dma_addr_t zero_dma;

	/*
	 * Who uses the transmit channel. The two streams have a PCM lock
	 * each, so the triggers need one of their own.
	 */
	spinlock_t lock;
	/* playback has the channel, from its start to its stop */
	bool playing;
	/* it does, but the channel is paused */
	bool paused;
	bool capturing;
	bool sending_zeros;
};

static void sa11x0_ssp_clk_off(struct sa11x0_ssp *priv)
{
	if (!priv->clk_on)
		return;

	clk_disable_unprepare(priv->clk);
	priv->clk_on = false;
}

/*
 * SSCR0 must be 0 before any field is programmed, and SSE is its own
 * separate write, last, never combined with the configuration store.
 */
static void sa11x0_ssp_enable(struct sa11x0_ssp *priv, u32 sscr0)
{
	writel_relaxed(0, priv->base + SSP_SSCR0);
	writel_relaxed(sscr0 & ~SSCR0_SSE, priv->base + SSP_SSCR0);
	writel_relaxed(SSCR1_ECS, priv->base + SSP_SSCR1);
	writel_relaxed(sscr0 | SSCR0_SSE, priv->base + SSP_SSCR0);

	/*
	 * One write of a zero frame flips the word-select latch so that left
	 * and right are not swapped. It must happen after SSE is set, not
	 * before.
	 */
	writel_relaxed(0, priv->base + SSP_SSDR);
}

/* Both called with priv->lock held. */
static int sa11x0_ssp_start_zeros(struct sa11x0_ssp *priv)
{
	struct dma_async_tx_descriptor *desc;
	int ret;

	desc = dmaengine_prep_dma_cyclic(priv->tx, priv->zero_dma, SSP_ZERO_BYTES,
					 SSP_ZERO_BYTES, DMA_MEM_TO_DEV, 0);
	if (!desc)
		return -ENOMEM;

	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret)
		return ret;

	dma_async_issue_pending(priv->tx);
	priv->sending_zeros = true;

	return 0;
}

static void sa11x0_ssp_stop_zeros(struct sa11x0_ssp *priv)
{
	if (!priv->sending_zeros)
		return;

	dmaengine_terminate_async(priv->tx);
	priv->sending_zeros = false;
}

/*
 * What the FIFO holds is from before the capture. With the transmitter idle
 * the next sample to come in is a left one. With playback running it can be
 * either, so left and right of the recording may be swapped.
 */
static void sa11x0_ssp_drain(struct sa11x0_ssp *priv)
{
	unsigned int i;

	for (i = 0; i <= SSP_RX_FIFO_DEPTH; i++) {
		if (!(readl_relaxed(priv->base + SSP_SSSR) & SSSR_RNE))
			break;
		readl_relaxed(priv->base + SSP_SSDR);
	}
}

static int sa11x0_ssp_trigger_playback(struct sa11x0_ssp *priv, int cmd)
{
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		sa11x0_ssp_stop_zeros(priv);
		priv->playing = true;
		priv->paused = false;
		return 0;
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		/*
		 * The paused transfer stays on the channel, so there is no
		 * way to send zeros and the capture would stall.
		 */
		if (priv->capturing)
			return -EBUSY;
		fallthrough;
	case SNDRV_PCM_TRIGGER_SUSPEND:
		priv->paused = true;
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
		priv->playing = false;
		priv->paused = false;
		return priv->capturing ? sa11x0_ssp_start_zeros(priv) : 0;
	default:
		return -EINVAL;
	}
}

static int sa11x0_ssp_trigger_capture(struct sa11x0_ssp *priv, int cmd)
{
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (priv->paused)
			return -EBUSY;
		fallthrough;
	case SNDRV_PCM_TRIGGER_RESUME:
		sa11x0_ssp_drain(priv);
		if (!priv->playing) {
			ret = sa11x0_ssp_start_zeros(priv);
			if (ret)
				return ret;
		}
		priv->capturing = true;
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		priv->capturing = false;
		sa11x0_ssp_stop_zeros(priv);
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * Runs before the PCM component starts a stream and after it has stopped one,
 * see the trigger order below, so the transmit channel is free here.
 */
static int sa11x0_ssp_trigger(struct snd_pcm_substream *substream, int cmd,
			      struct snd_soc_dai *dai)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(dai->dev);

	guard(spinlock_irqsave)(&priv->lock);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		return sa11x0_ssp_trigger_playback(priv, cmd);

	return sa11x0_ssp_trigger_capture(priv, cmd);
}

/*
 * A stream that was suspended and is not resumed gets no stop trigger, so its
 * paused transfer is still on the channel when it is prepared or freed. Take
 * it off, or the next transfer would wait behind it for ever.
 */
static void sa11x0_ssp_release_tx(struct sa11x0_ssp *priv)
{
	guard(spinlock_irqsave)(&priv->lock);

	if (!priv->playing)
		return;

	dmaengine_terminate_async(priv->tx);
	priv->playing = false;
	priv->paused = false;

	if (priv->capturing && sa11x0_ssp_start_zeros(priv))
		dev_err(priv->dev, "cannot clock the capture stream\n");
}

static void sa11x0_ssp_release(struct sa11x0_ssp *priv, int stream)
{
	if (stream == SNDRV_PCM_STREAM_PLAYBACK)
		sa11x0_ssp_release_tx(priv);
	else
		dmaengine_terminate_async(priv->rx);
}

static int sa11x0_ssp_prepare(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	sa11x0_ssp_release(dev_get_drvdata(dai->dev), substream->stream);

	return 0;
}

static void sa11x0_ssp_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(dai->dev);

	/* the other stream still needs the port */
	if (snd_soc_dai_active(dai))
		return;

	writel_relaxed(0, priv->base + SSP_SSCR0);
	sa11x0_ssp_clk_off(priv);
}

static int sa11x0_ssp_hw_free(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(dai->dev);

	sa11x0_ssp_release(priv, substream->stream);

	priv->configured &= ~BIT(substream->stream);
	if (!priv->configured)
		sa11x0_ssp_clk_off(priv);

	return 0;
}

static int sa11x0_ssp_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	/*
	 * The SSP always drives the bit clock and the frame: SSCR1_ECS only
	 * selects the reference that the bit clock is divided from. DSP_A and
	 * DSP_B both map onto the same fixed SSCR0_FRF_TI hardware frame, so
	 * accept either.
	 */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		return 0;
	default:
		return -EINVAL;
	}
}

static int sa11x0_ssp_set_sysclk(struct snd_soc_dai *dai, int clk_id, unsigned int freq, int dir)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(dai->dev);

	/*
	 * freq is the rate of the GPIO19 reference that this SSP divides its
	 * bit clock from. On the h38xx it is the ASIC2 audio-clock tap, which
	 * is also the SYSCLK of the codec. It is always an input as far as
	 * this DAI is concerned.
	 */
	if (dir != SND_SOC_CLOCK_IN)
		return -EINVAL;

	priv->sysclk = freq;

	return 0;
}

static int sa11x0_ssp_hw_params(struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(dai->dev);
	unsigned int rate = params_rate(params);
	u32 sscr0, div;

	if (params_format(params) != SNDRV_PCM_FORMAT_S16_LE || params_channels(params) != 2)
		return -EINVAL;

	if (!priv->sysclk) {
		dev_err(priv->dev,
			"no SYSCLK set, call set_sysclk() with the GPIO19 reference rate first\n");
		return -EINVAL;
	}

	/*
	 * SerClkDiv(2)/(8)/(12)/(16) for 64/256/384/512 fs all yield the same
	 * 32 x fs bit clock. The machine driver must keep this call and the
	 * SC field of the codec in lock-step to preserve that.
	 */
	switch (priv->sysclk / rate) {
	case 64:
		div = SSCR0_SERCLKDIV(2);
		break;
	case 256:
		div = SSCR0_SERCLKDIV(8);
		break;
	case 384:
		div = SSCR0_SERCLKDIV(12);
		break;
	case 512:
		div = SSCR0_SERCLKDIV(16);
		break;
	default:
		dev_err(priv->dev, "SYSCLK %u Hz is not 64/256/384/512x the %u Hz rate\n",
			priv->sysclk, rate);
		return -EINVAL;
	}

	/* The generic PCM code only sets up the channel of its own stream. */
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		struct dma_slave_config config = {
			.dst_addr	= priv->dma_playback.addr,
			.dst_addr_width	= priv->dma_playback.addr_width,
			.dst_maxburst	= priv->dma_playback.maxburst,
		};
		int ret;

		if (!priv->tx)
			return -ENODEV;

		ret = dmaengine_slave_config(priv->tx, &config);
		if (ret)
			return ret;
	}

	if (!priv->clk_on) {
		int ret = clk_prepare_enable(priv->clk);

		if (ret)
			return ret;
		priv->clk_on = true;
	}

	/*
	 * The other stream has the same rate and may be running, so leave the
	 * port alone.
	 */
	if (priv->configured & ~BIT(substream->stream)) {
		priv->configured |= BIT(substream->stream);
		return 0;
	}
	priv->configured = BIT(substream->stream);

	sscr0 = readl_relaxed(priv->base + SSP_SSCR0);
	if (sscr0 & SSCR0_SSE) {
		/*
		 * Live rate change: SSE off, one frame period at the slowest
		 * supported rate, then the new divisor and SSE back on in a
		 * single write. Never combine the divisor store with clearing
		 * SSE.
		 *
		 * udelay(), not usleep_range(): this is a hardware-timed
		 * minimum before the divisor is safe to change, and 125us is
		 * short enough that a busy-wait is acceptable.
		 */
		writel_relaxed(sscr0 & ~SSCR0_SSE, priv->base + SSP_SSCR0);
		udelay(125);
		writel_relaxed((sscr0 & ~SSCR0_SCR_MASK) | div | SSCR0_SSE,
			       priv->base + SSP_SSCR0);
	} else {
		/* first configuration since open */
		sa11x0_ssp_enable(priv, SSCR0_DSS_16 | SSCR0_FRF_TI | div);
	}

	return 0;
}

/*
 * The dmaengine PCM reads the DMA data when it opens the substream, which
 * ASoC does before it calls the DAI's startup(), so it has to be in place
 * from the DAI probe on.
 */
static int sa11x0_ssp_dai_probe(struct snd_soc_dai *dai)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(dai->dev);

	snd_soc_dai_init_dma_data(dai, &priv->dma_playback, &priv->dma_capture);

	return 0;
}

static const struct snd_soc_dai_ops sa11x0_ssp_dai_ops = {
	.probe		= sa11x0_ssp_dai_probe,
	.shutdown	= sa11x0_ssp_shutdown,
	.hw_params	= sa11x0_ssp_hw_params,
	.hw_free	= sa11x0_ssp_hw_free,
	.prepare	= sa11x0_ssp_prepare,
	.trigger	= sa11x0_ssp_trigger,
	.set_fmt	= sa11x0_ssp_set_fmt,
	.set_sysclk	= sa11x0_ssp_set_sysclk,
};

/*
 * The rates depend on the reference clocks of the board, some of which fit
 * no SNDRV_PCM_RATE_* bit, so the machine driver constrains them.
 */
static struct snd_soc_dai_driver sa11x0_ssp_dai = {
	.name = "sa11x0-ssp",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_KNOT,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name	= "Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_KNOT,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.symmetric_rate = 1,
	.ops = &sa11x0_ssp_dai_ops,
};

static int sa11x0_ssp_suspend(struct snd_soc_component *component)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(component->dev);

	priv->saved_sscr0 = readl_relaxed(priv->base + SSP_SSCR0);

	return 0;
}

/*
 * The port loses its registers in sleep, and a stream that goes on after it
 * does not go through hw_params() again.
 */
static int sa11x0_ssp_resume(struct snd_soc_component *component)
{
	struct sa11x0_ssp *priv = dev_get_drvdata(component->dev);

	if (priv->saved_sscr0 & SSCR0_SSE)
		sa11x0_ssp_enable(priv, priv->saved_sscr0);

	return 0;
}

static const struct snd_soc_component_driver sa11x0_ssp_component = {
	.name = "sa11x0-ssp",
	.suspend = pm_sleep_ptr(sa11x0_ssp_suspend),
	.resume = pm_sleep_ptr(sa11x0_ssp_resume),
	/* sa11x0_ssp_trigger() hands the transmit channel over */
	.trigger_start = SND_SOC_TRIGGER_ORDER_LDC,
	.trigger_stop = SND_SOC_TRIGGER_ORDER_LDC,
};

static const struct snd_dmaengine_pcm_config sa11x0_ssp_pcm_config = {
	.prepare_slave_config = snd_dmaengine_pcm_prepare_slave_config,
};

static const struct of_device_id sa11x0_ssp_of_match[] = {
	{ .compatible = "intel,sa1110-ssp" },
	{ }
};
MODULE_DEVICE_TABLE(of, sa11x0_ssp_of_match);

static void sa11x0_ssp_free_zeros(void *data)
{
	struct sa11x0_ssp *priv = data;

	dma_free_coherent(priv->zero_dev, SSP_ZERO_BYTES, priv->zero, priv->zero_dma);
}

/* Borrow the channels from the PCM component, which owns them. */
static int sa11x0_ssp_init_channels(struct sa11x0_ssp *priv)
{
	struct snd_soc_component *component;
	struct dmaengine_pcm *pcm;

	component = snd_soc_lookup_component(priv->dev, SND_DMAENGINE_PCM_DRV_NAME);
	if (!component)
		return -ENODEV;

	pcm = snd_soc_component_to_priv(component);
	priv->rx = pcm->chan[SNDRV_PCM_STREAM_CAPTURE];
	priv->tx = pcm->chan[SNDRV_PCM_STREAM_PLAYBACK];
	if (!priv->tx)
		return 0;

	priv->zero_dev = dmaengine_get_dma_device(priv->tx);
	priv->zero = dma_alloc_coherent(priv->zero_dev, SSP_ZERO_BYTES,
					&priv->zero_dma, GFP_KERNEL);
	if (!priv->zero)
		return -ENOMEM;

	return devm_add_action_or_reset(priv->dev, sa11x0_ssp_free_zeros, priv);
}

static int sa11x0_ssp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sa11x0_ssp *priv;
	struct resource *res;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	spin_lock_init(&priv->lock);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENXIO;

	priv->phys_base = res->start;
	priv->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "cannot get the reference clock\n");

	priv->dma_playback.addr = priv->phys_base + SSP_SSDR;
	priv->dma_playback.addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
	/*
	 * The transmit FIFO has eight entries and requests service when half
	 * empty, so it has room for four.
	 */
	priv->dma_playback.maxburst = 4;
	priv->dma_playback.chan_name = "tx";

	priv->dma_capture.addr = priv->phys_base + SSP_SSDR;
	priv->dma_capture.addr_width = DMA_SLAVE_BUSWIDTH_2_BYTES;
	priv->dma_capture.maxburst = 4;
	priv->dma_capture.chan_name = "rx";

	dev_set_drvdata(dev, priv);

	ret = devm_snd_dmaengine_pcm_register(dev, &sa11x0_ssp_pcm_config, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register PCM\n");

	ret = sa11x0_ssp_init_channels(priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the idle transmitter\n");

	return devm_snd_soc_register_component(dev, &sa11x0_ssp_component, &sa11x0_ssp_dai, 1);
}

static struct platform_driver sa11x0_ssp_driver = {
	.driver = {
		.name = "sa11x0-ssp",
		.of_match_table = sa11x0_ssp_of_match,
	},
	.probe = sa11x0_ssp_probe,
};
module_platform_driver(sa11x0_ssp_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("SA-1110 SSP SoC Audio Interface");
MODULE_LICENSE("GPL");
