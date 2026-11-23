// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp LoCoMo audio clock generator and PCM audio interface
 *
 * The audio clock control register (ACC) selects one of two oscillators
 * (XSEL), divides it into MCLK, the system clock of the DAC (CLKSEL), and
 * gates MCLK and the 64 fs clock that the host serial port divides its
 * bit clock from. The PCM audio interface (PAIF) turns the clock and
 * frame of the host serial port into the bit and left/right clocks of the
 * DAC; it is a DAPM supply here.
 *
 * Copyright (C) 2026 Koen Kooi
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>

#include <sound/soc.h>

#include <dt-bindings/clock/sharp,locomo.h>

#define LOCOMO_ACC_XON		BIT(7)
#define LOCOMO_ACC_XEN		BIT(6)
#define LOCOMO_ACC_XSEL		BIT(5)
#define LOCOMO_ACC_MCLKEN	BIT(4)
#define LOCOMO_ACC_64FSEN	BIT(3)
#define LOCOMO_ACC_CLKSEL	GENMASK(2, 0)
#define LOCOMO_ACC_SEL		(LOCOMO_ACC_XSEL | LOCOMO_ACC_CLKSEL)

#define LOCOMO_PAIF_SCINV	BIT(5)
#define LOCOMO_PAIF_SCEN	BIT(4)
#define LOCOMO_PAIF_LRCRST	BIT(3)
#define LOCOMO_PAIF_LRCEN	BIT(0)

/*
 * The vendor driver waits this long after XON before it sets XEN, on
 * every stream start and rate change.
 */
#define LOCOMO_AUDIO_OSC_WAIT_MS	500

/* MCLK dividers, indexed by CLKSEL. */
static const unsigned int locomo_audio_div[] = { 2, 3, 4, 6, 8, 12 };

struct locomo_audio {
	struct device *dev;
	struct regmap *map;
	struct clk_hw mclk;
	struct clk_hw fs64;
	/* XSEL and CLKSEL as they are, or will be once MCLK is prepared */
	unsigned int sel;
	bool mclk_prepared;
	/* Gate states for resume; the suspend program clears the register. */
	bool mclk_enabled;
	bool fs64_enabled;
	bool paif_on;
	struct clk_hw_onecell_data *hw_data;
};

#define to_locomo_audio_mclk(_hw) container_of(_hw, struct locomo_audio, mclk)
#define to_locomo_audio_fs64(_hw) container_of(_hw, struct locomo_audio, fs64)

static unsigned int locomo_audio_mclk_div(unsigned int sel)
{
	unsigned int clksel = FIELD_GET(LOCOMO_ACC_CLKSEL, sel);

	return clksel < ARRAY_SIZE(locomo_audio_div) ? locomo_audio_div[clksel] : 0;
}

static void locomo_audio_osc_on(struct locomo_audio *la)
{
	regmap_write(la->map, LOCOMO_ACC, la->sel);
	regmap_set_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_XON);
	msleep(LOCOMO_AUDIO_OSC_WAIT_MS);
	regmap_set_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_XEN);
}

/* The gates go first, then the oscillator, as the vendor driver does. */
static void locomo_audio_osc_off(struct locomo_audio *la)
{
	regmap_clear_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_XEN |
			  LOCOMO_ACC_MCLKEN | LOCOMO_ACC_64FSEN);
	regmap_clear_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_XON);
}

static void locomo_audio_restore_gates(struct locomo_audio *la)
{
	unsigned int gates = 0;

	if (la->mclk_enabled)
		gates |= LOCOMO_ACC_MCLKEN;
	if (la->fs64_enabled)
		gates |= LOCOMO_ACC_64FSEN;

	regmap_set_bits(la->map, LOCOMO_ACC, gates);
}

/*
 * The vendor driver never changes XSEL or CLKSEL with the oscillator
 * running; a change while prepared restarts it and restores the gates.
 */
static int locomo_audio_set_sel(struct locomo_audio *la, unsigned int sel)
{
	if (sel == la->sel)
		return 0;

	la->sel = sel;
	if (!la->mclk_prepared)
		return 0;

	locomo_audio_osc_off(la);
	locomo_audio_osc_on(la);
	locomo_audio_restore_gates(la);

	return 0;
}

static int locomo_audio_mclk_determine_rate(struct clk_hw *hw,
					    struct clk_rate_request *req)
{
	unsigned int i, d;

	for (i = 0; i < clk_hw_get_num_parents(hw); i++) {
		struct clk_hw *parent = clk_hw_get_parent_by_index(hw, i);
		unsigned long prate;

		if (!parent)
			continue;

		prate = clk_hw_get_rate(parent);
		for (d = 0; d < ARRAY_SIZE(locomo_audio_div); d++) {
			if (prate == req->rate * locomo_audio_div[d]) {
				req->best_parent_hw = parent;
				req->best_parent_rate = prate;
				return 0;
			}
		}
	}

	return -EINVAL;
}

static unsigned long locomo_audio_mclk_recalc_rate(struct clk_hw *hw,
						   unsigned long parent_rate)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);
	unsigned int div = locomo_audio_mclk_div(la->sel);

	return div ? parent_rate / div : 0;
}

static int locomo_audio_mclk_clksel(unsigned long rate,
				    unsigned long parent_rate)
{
	unsigned int d;

	for (d = 0; d < ARRAY_SIZE(locomo_audio_div); d++)
		if (parent_rate == rate * locomo_audio_div[d])
			return d;

	return -EINVAL;
}

static int locomo_audio_mclk_set_rate_and_parent(struct clk_hw *hw,
						 unsigned long rate,
						 unsigned long parent_rate,
						 u8 index)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);
	int clksel = locomo_audio_mclk_clksel(rate, parent_rate);

	if (clksel < 0)
		return clksel;

	return locomo_audio_set_sel(la, (index ? LOCOMO_ACC_XSEL : 0) |
				    FIELD_PREP(LOCOMO_ACC_CLKSEL, clksel));
}

static int locomo_audio_mclk_set_rate(struct clk_hw *hw, unsigned long rate,
				      unsigned long parent_rate)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);
	int clksel = locomo_audio_mclk_clksel(rate, parent_rate);

	if (clksel < 0)
		return clksel;

	return locomo_audio_set_sel(la, (la->sel & LOCOMO_ACC_XSEL) |
				    FIELD_PREP(LOCOMO_ACC_CLKSEL, clksel));
}

static int locomo_audio_mclk_set_parent(struct clk_hw *hw, u8 index)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	return locomo_audio_set_sel(la, (la->sel & LOCOMO_ACC_CLKSEL) |
				    (index ? LOCOMO_ACC_XSEL : 0));
}

static u8 locomo_audio_mclk_get_parent(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	return !!(la->sel & LOCOMO_ACC_XSEL);
}

static int locomo_audio_mclk_prepare(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	locomo_audio_osc_on(la);
	la->mclk_prepared = true;

	return 0;
}

static void locomo_audio_mclk_unprepare(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	locomo_audio_osc_off(la);
	la->mclk_prepared = false;
}

static int locomo_audio_mclk_enable(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	la->mclk_enabled = true;

	return regmap_set_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_MCLKEN);
}

static void locomo_audio_mclk_disable(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	regmap_clear_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_MCLKEN);
	la->mclk_enabled = false;
}

static int locomo_audio_mclk_is_enabled(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_mclk(hw);

	return regmap_test_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_MCLKEN);
}

static const struct clk_ops locomo_audio_mclk_ops = {
	.prepare		= locomo_audio_mclk_prepare,
	.unprepare		= locomo_audio_mclk_unprepare,
	.enable			= locomo_audio_mclk_enable,
	.disable		= locomo_audio_mclk_disable,
	.is_enabled		= locomo_audio_mclk_is_enabled,
	.determine_rate		= locomo_audio_mclk_determine_rate,
	.recalc_rate		= locomo_audio_mclk_recalc_rate,
	.set_rate		= locomo_audio_mclk_set_rate,
	.set_parent		= locomo_audio_mclk_set_parent,
	.get_parent		= locomo_audio_mclk_get_parent,
	.set_rate_and_parent	= locomo_audio_mclk_set_rate_and_parent,
};

/*
 * 64 fs is a quarter of MCLK when MCLK runs at 256 fs, the only ratio the
 * vendor driver used; no source states the divider itself.
 */
#define LOCOMO_AUDIO_FS64_DIV	4

static int locomo_audio_fs64_determine_rate(struct clk_hw *hw,
					    struct clk_rate_request *req)
{
	struct clk_hw *parent = clk_hw_get_parent(hw);
	unsigned long prate;

	prate = clk_hw_round_rate(parent, req->rate * LOCOMO_AUDIO_FS64_DIV);
	if (!prate)
		return -EINVAL;

	req->best_parent_hw = parent;
	req->best_parent_rate = prate;
	req->rate = prate / LOCOMO_AUDIO_FS64_DIV;

	return 0;
}

static unsigned long locomo_audio_fs64_recalc_rate(struct clk_hw *hw,
						   unsigned long parent_rate)
{
	return parent_rate / LOCOMO_AUDIO_FS64_DIV;
}

static int locomo_audio_fs64_set_rate(struct clk_hw *hw, unsigned long rate,
				      unsigned long parent_rate)
{
	return 0;
}

static int locomo_audio_fs64_enable(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_fs64(hw);

	la->fs64_enabled = true;

	return regmap_set_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_64FSEN);
}

static void locomo_audio_fs64_disable(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_fs64(hw);

	regmap_clear_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_64FSEN);
	la->fs64_enabled = false;
}

static int locomo_audio_fs64_is_enabled(struct clk_hw *hw)
{
	struct locomo_audio *la = to_locomo_audio_fs64(hw);

	return regmap_test_bits(la->map, LOCOMO_ACC, LOCOMO_ACC_64FSEN);
}

static const struct clk_ops locomo_audio_fs64_ops = {
	.enable		= locomo_audio_fs64_enable,
	.disable	= locomo_audio_fs64_disable,
	.is_enabled	= locomo_audio_fs64_is_enabled,
	.determine_rate	= locomo_audio_fs64_determine_rate,
	.recalc_rate	= locomo_audio_fs64_recalc_rate,
	.set_rate	= locomo_audio_fs64_set_rate,
};

/* The vendor PAIF start: clock inverted, left/right counter released. */
static void locomo_audio_paif_start(struct locomo_audio *la)
{
	regmap_write(la->map, LOCOMO_PAIF,
		     LOCOMO_PAIF_SCINV | LOCOMO_PAIF_LRCRST);
	regmap_write(la->map, LOCOMO_PAIF, LOCOMO_PAIF_SCINV);
	regmap_write(la->map, LOCOMO_PAIF, LOCOMO_PAIF_SCINV |
		     LOCOMO_PAIF_SCEN | LOCOMO_PAIF_LRCEN);
}

static int locomo_audio_paif_event(struct snd_soc_dapm_widget *w,
				   struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct locomo_audio *la = snd_soc_component_get_drvdata(component);

	switch (event) {
	case SND_SOC_DAPM_POST_PMU:
		locomo_audio_paif_start(la);
		la->paif_on = true;
		break;
	case SND_SOC_DAPM_PRE_PMD:
		regmap_write(la->map, LOCOMO_PAIF, LOCOMO_PAIF_LRCRST);
		la->paif_on = false;
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget locomo_audio_widgets[] = {
	SND_SOC_DAPM_SUPPLY("PAIF", SND_SOC_NOPM, 0, 0, locomo_audio_paif_event,
			    SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
};

static const struct snd_soc_component_driver locomo_audio_component = {
	.name			= "locomo-audio",
	.dapm_widgets		= locomo_audio_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(locomo_audio_widgets),
};

static int locomo_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_parent_data mclk_parents[] = {
		{ .fw_name = "xsel0" },
		{ .fw_name = "xsel1" },
	};
	struct clk_init_data init = { };
	struct locomo_audio *la;
	unsigned int acc;
	int ret;

	la = devm_kzalloc(dev, sizeof(*la), GFP_KERNEL);
	if (!la)
		return -ENOMEM;

	la->dev = dev;
	la->map = dev_get_regmap(dev->parent, NULL);
	if (!la->map)
		return dev_err_probe(dev, -ENODEV, "no register map\n");

	la->hw_data = devm_kzalloc(dev, struct_size(la->hw_data, hws, 2),
				   GFP_KERNEL);
	if (!la->hw_data)
		return -ENOMEM;

	/*
	 * Nothing in the audio path runs before this driver: start with the
	 * oscillator off and the interface in reset, as the vendor driver
	 * initialises them.
	 */
	ret = regmap_read(la->map, LOCOMO_ACC, &acc);
	if (ret)
		return ret;
	la->sel = acc & LOCOMO_ACC_SEL;
	regmap_write(la->map, LOCOMO_ACC, la->sel);
	regmap_write(la->map, LOCOMO_PAIF, LOCOMO_PAIF_LRCRST);

	init.name = devm_kasprintf(dev, GFP_KERNEL, "%pOFn-mclk", dev->of_node);
	if (!init.name)
		return -ENOMEM;
	init.ops = &locomo_audio_mclk_ops;
	init.parent_data = mclk_parents;
	init.num_parents = ARRAY_SIZE(mclk_parents);
	la->mclk.init = &init;
	ret = devm_clk_hw_register(dev, &la->mclk);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register MCLK\n");

	init = (struct clk_init_data) { };
	init.name = devm_kasprintf(dev, GFP_KERNEL, "%pOFn-64fs", dev->of_node);
	if (!init.name)
		return -ENOMEM;
	init.ops = &locomo_audio_fs64_ops;
	init.parent_hws = (const struct clk_hw *[]) { &la->mclk };
	init.num_parents = 1;
	init.flags = CLK_SET_RATE_PARENT;
	la->fs64.init = &init;
	ret = devm_clk_hw_register(dev, &la->fs64);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register 64FS\n");

	la->hw_data->num = 2;
	la->hw_data->hws[LOCOMO_AUDIO_CLK_MCLK] = &la->mclk;
	la->hw_data->hws[LOCOMO_AUDIO_CLK_64FS] = &la->fs64;
	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					  la->hw_data);
	if (ret)
		return dev_err_probe(dev, ret, "cannot add clock provider\n");

	platform_set_drvdata(pdev, la);

	return devm_snd_soc_register_component(dev, &locomo_audio_component,
					       NULL, 0);
}

/*
 * The suspend program of the core clears ACC and PAIF, and this cell
 * resumes after the core, so it puts back what was running.
 */
static int locomo_audio_resume(struct device *dev)
{
	struct locomo_audio *la = dev_get_drvdata(dev);

	if (la->mclk_prepared) {
		locomo_audio_osc_on(la);
		locomo_audio_restore_gates(la);
	} else {
		regmap_write(la->map, LOCOMO_ACC, la->sel);
	}

	if (la->paif_on)
		locomo_audio_paif_start(la);
	else
		regmap_write(la->map, LOCOMO_PAIF, LOCOMO_PAIF_LRCRST);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(locomo_audio_pm_ops, NULL, locomo_audio_resume);

static const struct of_device_id locomo_audio_of_match[] = {
	{ .compatible = "sharp,locomo-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_audio_of_match);

static struct platform_driver locomo_audio_driver = {
	.driver = {
		.name		= "locomo-audio",
		.of_match_table	= locomo_audio_of_match,
		.pm		= pm_sleep_ptr(&locomo_audio_pm_ops),
	},
	.probe = locomo_audio_probe,
};
module_platform_driver(locomo_audio_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("Sharp LoCoMo audio clock and PCM interface driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:locomo-audio");
