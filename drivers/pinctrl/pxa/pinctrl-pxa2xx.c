// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA2xx family pin control
 *
 * Copyright (C) 2015 Robert Jarzmik
 */

#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/module.h>
#include <linux/pinctrl/machine.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/slab.h>

#include "../pinctrl-utils.h"
#include "pinctrl-pxa2xx.h"

static int pxa2xx_pctrl_get_groups_count(struct pinctrl_dev *pctldev)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	return pctl->ngroups;
}

static const char *pxa2xx_pctrl_get_group_name(struct pinctrl_dev *pctldev,
					       unsigned tgroup)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pingroup *group = pctl->groups + tgroup;

	return group->name;
}

static int pxa2xx_pctrl_get_group_pins(struct pinctrl_dev *pctldev,
				       unsigned tgroup,
				       const unsigned **pins,
				       unsigned *num_pins)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pingroup *group = pctl->groups + tgroup;

	*pins = group->pins;
	*num_pins = group->npins;

	return 0;
}

static const struct pinctrl_ops pxa2xx_pctl_ops = {
#ifdef CONFIG_OF
	.dt_node_to_map		= pinconf_generic_dt_node_to_map_all,
	.dt_free_map		= pinctrl_utils_free_map,
#endif
	.get_groups_count	= pxa2xx_pctrl_get_groups_count,
	.get_group_name		= pxa2xx_pctrl_get_group_name,
	.get_group_pins		= pxa2xx_pctrl_get_group_pins,
};

static struct pxa_desc_function *
pxa_desc_by_func_group(struct pxa_pinctrl *pctl, const char *pin_name,
		       const char *func_name)
{
	int i;
	struct pxa_desc_function *df;

	for (i = 0; i < pctl->npins; i++) {
		const struct pxa_desc_pin *pin = pctl->ppins + i;

		if (!strcmp(pin->pin.name, pin_name))
			for (df = pin->functions; df->name; df++)
				if (!strcmp(df->name, func_name))
					return df;
	}

	return NULL;
}

static int pxa2xx_pmx_gpio_set_direction(struct pinctrl_dev *pctldev,
					 struct pinctrl_gpio_range *range,
					 unsigned pin,
					 bool input)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	unsigned long flags;
	uint32_t val;
	void __iomem *gpdr;

	gpdr = pctl->base_gpdr[pin / 32];
	dev_dbg(pctl->dev, "set_direction(pin=%d): dir=%d\n",
		pin, !input);

	spin_lock_irqsave(&pctl->lock, flags);

	val = readl_relaxed(gpdr);
	val = (val & ~BIT(pin % 32)) | (input ? 0 : BIT(pin % 32));
	writel_relaxed(val, gpdr);

	spin_unlock_irqrestore(&pctl->lock, flags);

	return 0;
}

static const char *pxa2xx_pmx_get_func_name(struct pinctrl_dev *pctldev,
					    unsigned function)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pinfunction *pf = pctl->functions + function;

	return pf->name;
}

static int pxa2xx_get_functions_count(struct pinctrl_dev *pctldev)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	return pctl->nfuncs;
}

static int pxa2xx_pmx_get_func_groups(struct pinctrl_dev *pctldev,
				      unsigned function,
				      const char * const **groups,
				      unsigned * const num_groups)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pinfunction *pf = pctl->functions + function;

	*groups = pf->groups;
	*num_groups = pf->ngroups;

	return 0;
}

static int pxa2xx_pmx_set_mux(struct pinctrl_dev *pctldev, unsigned function,
			      unsigned tgroup)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pingroup *g = pctl->groups + tgroup;
	unsigned int pin = g->pins[0];
	struct pxa_desc_function *df;
	unsigned long flags;
	void __iomem *gafr, *gpdr;
	int shift;
	u32 val;

	df = pxa_desc_by_func_group(pctl, g->name, (pctl->functions + function)->name);
	if (!df)
		return -EINVAL;

	gafr = pctl->base_gafr[pin / 16];
	gpdr = pctl->base_gpdr[pin / 32];
	shift = (pin % 16) << 1;
	dev_dbg(pctl->dev, "set_mux(pin=%d): af=%d dir=%d\n",
		pin, df->muxval >> 1, df->muxval & 0x1);

	spin_lock_irqsave(&pctl->lock, flags);

	val = readl_relaxed(gafr);
	val = (val & ~(0x3 << shift)) | ((df->muxval >> 1) << shift);
	writel_relaxed(val, gafr);

	val = readl_relaxed(gpdr);
	val = (val & ~BIT(pin % 32)) | ((df->muxval & 1) ? BIT(pin % 32) : 0);
	writel_relaxed(val, gpdr);

	spin_unlock_irqrestore(&pctl->lock, flags);

	return 0;
}
static const struct pinmux_ops pxa2xx_pinmux_ops = {
	.get_functions_count = pxa2xx_get_functions_count,
	.get_function_name = pxa2xx_pmx_get_func_name,
	.get_function_groups = pxa2xx_pmx_get_func_groups,
	.set_mux = pxa2xx_pmx_set_mux,
	.gpio_set_direction = pxa2xx_pmx_gpio_set_direction,
};

static unsigned int pxa2xx_pad_af(struct pxa_pinctrl *pctl, unsigned int pin)
{
	return (readl_relaxed(pctl->base_gafr[pin / 16]) >> ((pin % 16) << 1)) &
	       0x3;
}

static int pxa2xx_pconf_group_get(struct pinctrl_dev *pctldev,
				  unsigned group,
				  unsigned long *config)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pingroup *g = pctl->groups + group;
	unsigned int pin = g->pins[0];
	unsigned long flags;
	void __iomem *pgsr = pctl->base_pgsr[pin / 32];
	u32 val;

	if (pinconf_to_config_param(*config) == PIN_CONFIG_PERSIST_STATE) {
		if (!(pctl->keep_level[pin / 32] & BIT(pin % 32)))
			return -EINVAL;
		*config = pinconf_to_config_packed(PIN_CONFIG_PERSIST_STATE, 1);
		return 0;
	}

	if (pinconf_to_config_param(*config) == PIN_CONFIG_LEVEL) {
		if (!pctl->base_gplr[pin / 32] ||
		    !(readl_relaxed(pctl->base_gpdr[pin / 32]) & BIT(pin % 32)))
			return -EINVAL;
		val = readl_relaxed(pctl->base_gplr[pin / 32]) & BIT(pin % 32);
		*config = pinconf_to_config_packed(PIN_CONFIG_LEVEL, !!val);
		return 0;
	}

	spin_lock_irqsave(&pctl->lock, flags);
	val = readl_relaxed(pgsr) & BIT(pin % 32);
	*config = val ? PIN_CONFIG_MODE_LOW_POWER : 0;
	spin_unlock_irqrestore(&pctl->lock, flags);

	dev_dbg(pctl->dev, "get sleep gpio state(pin=%d) %d\n",
		pin, !!val);
	return 0;
}

static int pxa2xx_pconf_group_set(struct pinctrl_dev *pctldev,
				  unsigned group,
				  unsigned long *configs,
				  unsigned num_configs)
{
	struct pxa_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	struct pingroup *g = pctl->groups + group;
	unsigned int pin = g->pins[0];
	unsigned long flags;
	void __iomem *pgsr = pctl->base_pgsr[pin / 32];
	int i, is_set = -1, keep = -1, level = -1;
	u32 val;

	for (i = 0; i < num_configs; i++) {
		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_MODE_LOW_POWER:
			is_set = !!pinconf_to_config_argument(configs[i]);
			break;
		case PIN_CONFIG_PERSIST_STATE:
			keep = !!pinconf_to_config_argument(configs[i]);
			break;
		case PIN_CONFIG_LEVEL:
			level = !!pinconf_to_config_argument(configs[i]);
			break;
		default:
			return -EINVAL;
		}
	}

	if (keep > 0 && !pctl->base_gplr[pin / 32]) {
		dev_err(pctl->dev,
			"no GPIO level register, cannot keep P%u in sleep\n",
			pin);
		return -EINVAL;
	}

	if (level >= 0 && !pctl->base_gpsr[pin / 32]) {
		dev_err(pctl->dev,
			"no GPIO set/clear register, cannot drive P%u\n", pin);
		return -EINVAL;
	}

	/*
	 * Driving the level of a pad given to a peripheral would change the
	 * direction the peripheral needs.
	 */
	if (level >= 0 && pxa2xx_pad_af(pctl, pin)) {
		dev_err(pctl->dev, "P%u is not a GPIO, cannot drive it\n", pin);
		return -EINVAL;
	}

	dev_dbg(pctl->dev,
		"set gpio state(pin=%d) level %d sleep level %d keep %d\n",
		pin, level, is_set, keep);

	spin_lock_irqsave(&pctl->lock, flags);
	if (level >= 0) {
		/* Latch the level first so the pad never drives the old one. */
		writel_relaxed(BIT(pin % 32), level ? pctl->base_gpsr[pin / 32] :
				pctl->base_gpcr[pin / 32]);
		val = readl_relaxed(pctl->base_gpdr[pin / 32]);
		writel_relaxed(val | BIT(pin % 32), pctl->base_gpdr[pin / 32]);
	}
	if (is_set >= 0) {
		pctl->keep_level[pin / 32] &= ~BIT(pin % 32);
		val = readl_relaxed(pgsr);
		val = (val & ~BIT(pin % 32)) | (is_set ? BIT(pin % 32) : 0);
		writel_relaxed(val, pgsr);
	}
	if (keep >= 0) {
		if (keep)
			pctl->keep_level[pin / 32] |= BIT(pin % 32);
		else
			pctl->keep_level[pin / 32] &= ~BIT(pin % 32);
	}
	spin_unlock_irqrestore(&pctl->lock, flags);

	return 0;
}

static const struct pinconf_ops pxa2xx_pconf_ops = {
	.pin_config_group_get	= pxa2xx_pconf_group_get,
	.pin_config_group_set	= pxa2xx_pconf_group_set,
	.is_generic		= true,
};

static const struct pinconf_generic_params pxa2xx_custom_params[] = {
	{ "marvell,low-power-keep-level", PIN_CONFIG_PERSIST_STATE, 1 },
};

static const struct pin_config_item pxa2xx_conf_items[] = {
	PCONFDUMP(PIN_CONFIG_PERSIST_STATE, "low power keep level", NULL, false),
};

static struct pinctrl_desc pxa2xx_pinctrl_desc = {
	.confops		= &pxa2xx_pconf_ops,
	.pctlops		= &pxa2xx_pctl_ops,
	.pmxops			= &pxa2xx_pinmux_ops,
	.num_custom_params	= ARRAY_SIZE(pxa2xx_custom_params),
	.custom_params		= pxa2xx_custom_params,
	.custom_conf_items	= pxa2xx_conf_items,
};

static const struct pinfunction *pxa2xx_find_function(struct pxa_pinctrl *pctl,
						      const char *fname,
						      const struct pinfunction *functions)
{
	const struct pinfunction *func;

	for (func = functions; func->name; func++)
		if (!strcmp(fname, func->name))
			return func;

	return NULL;
}

static int pxa2xx_build_functions(struct pxa_pinctrl *pctl)
{
	struct pinfunction *functions;
	int i;
	struct pxa_desc_function *df;

	/*
	 * Each pin can have at most 6 alternate functions, and 2 gpio functions
	 * which are common to each pin. As there are more than 2 pins without
	 * alternate function, 6 * npins is an absolute high limit of the number
	 * of functions.
	 */
	functions = devm_kzalloc_objs(pctl->dev, *functions, pctl->npins * 6);
	if (!functions)
		return -ENOMEM;

	for (i = 0; i < pctl->npins; i++)
		for (df = pctl->ppins[i].functions; df->name; df++)
			if (!pxa2xx_find_function(pctl, df->name, functions))
				(functions + pctl->nfuncs++)->name = df->name;
	pctl->functions = devm_kmemdup_array(pctl->dev, functions, pctl->nfuncs,
					     sizeof(*functions), GFP_KERNEL);
	if (!pctl->functions)
		return -ENOMEM;

	devm_kfree(pctl->dev, functions);
	return 0;
}

static int pxa2xx_build_groups(struct pxa_pinctrl *pctl)
{
	int i, j, ngroups;
	struct pxa_desc_function *df;
	struct pinfunction *func;
	const char **gtmp;

	gtmp = devm_kmalloc_objs(pctl->dev, *gtmp, pctl->npins);
	if (!gtmp)
		return -ENOMEM;

	for (i = 0; i < pctl->nfuncs; i++) {
		ngroups = 0;
		for (j = 0; j < pctl->npins; j++)
			for (df = pctl->ppins[j].functions; df->name;
			     df++)
				if (!strcmp(pctl->functions[i].name,
					    df->name))
					gtmp[ngroups++] = (char *)
						pctl->ppins[j].pin.name;
		func = pctl->functions + i;
		func->ngroups = ngroups;
		func->groups = devm_kmemdup_array(pctl->dev, gtmp, ngroups,
						  sizeof(*gtmp), GFP_KERNEL);
		if (!func->groups)
			return -ENOMEM;
	}

	devm_kfree(pctl->dev, gtmp);
	return 0;
}

static int pxa2xx_build_state(struct pxa_pinctrl *pctl,
			      const struct pxa_desc_pin *ppins, int npins)
{
	struct pinctrl_pin_desc *pins;
	struct pingroup *group;
	int ret, i;

	pctl->npins = npins;
	pctl->ppins = ppins;
	pctl->ngroups = npins;

	pctl->desc.npins = npins;
	pins = devm_kzalloc_objs(pctl->dev, *pins, npins);
	if (!pins)
		return -ENOMEM;

	pctl->desc.pins = pins;
	for (i = 0; i < npins; i++)
		pins[i] = ppins[i].pin;

	pctl->groups = devm_kmalloc_objs(pctl->dev, *pctl->groups,
					 pctl->ngroups);
	if (!pctl->groups)
		return -ENOMEM;

	for (i = 0; i < npins; i++) {
		group = pctl->groups + i;
		group->name = ppins[i].pin.name;
		group->pins = &ppins[i].pin.number;
		group->npins = 1;
	}

	ret = pxa2xx_build_functions(pctl);
	if (ret)
		return ret;

	ret = pxa2xx_build_groups(pctl);
	if (ret)
		return ret;

	return 0;
}

/*
 * The GPIO pin level registers sit in the GPIO controller's register block,
 * which gpio-pxa claims exclusively, so map them without reserving them.
 * They are optional: without them no pad can keep its level in sleep.
 */
static int pxa2xx_map_gplr(struct platform_device *pdev,
			   struct pxa_pinctrl *pctl)
{
	struct resource *res;
	void __iomem *base;
	int i;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	if (!res)
		return 0;
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return -ENOMEM;
	for (i = 0; i < min(pctl->nbanks, 3U); i++)
		pctl->base_gplr[i] = base + 4 * i;

	if (pctl->nbanks < 4)
		return 0;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 5);
	if (!res)
		return 0;
	pctl->base_gplr[3] = devm_ioremap(&pdev->dev, res->start,
					  resource_size(res));
	if (!pctl->base_gplr[3])
		return -ENOMEM;

	return 0;
}

/*
 * The GPIO pin output set and clear registers sit in the GPIO controller's
 * register block too. They are optional: without them no pad can be given
 * a level.
 */
static int pxa2xx_map_gpscr(struct platform_device *pdev,
			    struct pxa_pinctrl *pctl)
{
	struct resource *res;
	void __iomem *base;
	int i;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 6);
	if (!res)
		return 0;
	if (resource_size(res) < 0x18)
		return -EINVAL;
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return -ENOMEM;
	for (i = 0; i < min(pctl->nbanks, 3U); i++) {
		pctl->base_gpsr[i] = base + 4 * i;
		pctl->base_gpcr[i] = base + 0xc + 4 * i;
	}

	if (pctl->nbanks < 4)
		return 0;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 7);
	if (!res)
		return 0;
	if (resource_size(res) < 0x10)
		return -EINVAL;
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return -ENOMEM;
	pctl->base_gpsr[3] = base;
	pctl->base_gpcr[3] = base + 0xc;

	return 0;
}

int pxa2xx_pinctrl_init(struct platform_device *pdev,
			const struct pxa_desc_pin *ppins, int npins,
			void __iomem *base_gafr[], void __iomem *base_gpdr[],
			void __iomem *base_pgsr[])
{
	struct pxa_pinctrl *pctl;
	int ret, i, maxpin = 0;

	for (i = 0; i < npins; i++)
		maxpin = max_t(int, ppins[i].pin.number, maxpin);

	pctl = devm_kzalloc_obj(&pdev->dev, *pctl);
	if (!pctl)
		return -ENOMEM;
	pctl->base_gafr = devm_kzalloc_objs(&pdev->dev, *pctl->base_gafr,
					    roundup(maxpin, 16));
	pctl->base_gpdr = devm_kzalloc_objs(&pdev->dev, *pctl->base_gpdr,
					    roundup(maxpin, 32));
	pctl->base_pgsr = devm_kzalloc_objs(&pdev->dev, *pctl->base_pgsr,
					    roundup(maxpin, 32));
	if (!pctl->base_gafr || !pctl->base_gpdr || !pctl->base_pgsr)
		return -ENOMEM;

	platform_set_drvdata(pdev, pctl);
	spin_lock_init(&pctl->lock);

	pctl->dev = &pdev->dev;
	pctl->desc = pxa2xx_pinctrl_desc;
	pctl->desc.name = dev_name(&pdev->dev);
	pctl->desc.owner = THIS_MODULE;

	for (i = 0; i < roundup(maxpin, 16); i += 16)
		pctl->base_gafr[i / 16] = base_gafr[i / 16];
	for (i = 0; i < roundup(maxpin, 32); i += 32) {
		pctl->base_gpdr[i / 32] = base_gpdr[i / 32];
		pctl->base_pgsr[i / 32] = base_pgsr[i / 32];
	}
	pctl->nbanks = roundup(maxpin, 32) / 32;

	ret = pxa2xx_map_gplr(pdev, pctl);
	if (ret)
		return ret;

	ret = pxa2xx_map_gpscr(pdev, pctl);
	if (ret)
		return ret;

	ret = pxa2xx_build_state(pctl, ppins, npins);
	if (ret)
		return ret;

	pctl->pctl_dev = devm_pinctrl_register(&pdev->dev, &pctl->desc, pctl);
	if (IS_ERR(pctl->pctl_dev)) {
		dev_err(&pdev->dev, "couldn't register pinctrl driver\n");
		return PTR_ERR(pctl->pctl_dev);
	}

	dev_info(&pdev->dev, "initialized pxa2xx pinctrl driver\n");

	return 0;
}
EXPORT_SYMBOL_GPL(pxa2xx_pinctrl_init);

/*
 * This runs before the mach-pxa syscore suspend, which drives every pad to
 * its PGSR level when the SoC enters sleep, so a kept pad sees no change.
 * Only outputs are copied: PGSR has no effect on an input.
 */
static int pxa2xx_pinctrl_suspend_noirq(struct device *dev)
{
	struct pxa_pinctrl *pctl = dev_get_drvdata(dev);
	unsigned long flags;
	unsigned int b;
	u32 mask, val;

	spin_lock_irqsave(&pctl->lock, flags);
	for (b = 0; b < pctl->nbanks; b++) {
		if (!pctl->keep_level[b])
			continue;
		mask = pctl->keep_level[b] & readl_relaxed(pctl->base_gpdr[b]);
		val = readl_relaxed(pctl->base_pgsr[b]) & ~mask;
		val |= readl_relaxed(pctl->base_gplr[b]) & mask;
		writel_relaxed(val, pctl->base_pgsr[b]);
	}
	spin_unlock_irqrestore(&pctl->lock, flags);

	return 0;
}

EXPORT_GPL_DEV_SLEEP_PM_OPS(pxa2xx_pinctrl_pm_ops) = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(pxa2xx_pinctrl_suspend_noirq, NULL)
};

MODULE_AUTHOR("Robert Jarzmik <robert.jarzmik@free.fr>");
MODULE_DESCRIPTION("Marvell PXA2xx pinctrl driver");
MODULE_LICENSE("GPL v2");
