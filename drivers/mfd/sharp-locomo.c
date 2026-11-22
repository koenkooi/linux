// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp LoCoMo companion chip
 *
 * Copyright (C) 2004 John Lenz <lenz@cs.wisc.edu>
 *
 * LoCoMo is a gate array with a keyboard scanner, LED blinkers, a
 * frontlight PWM, TFT control signals, a bit-banged DAC bus, an SPI master,
 * an audio clock and 16 GPIO lines behind one interrupt output. The core
 * owns the register map, which the function cells share through
 * dev_get_regmap(), the demultiplexer for the four interrupt sources, the
 * GPIO lines with their edge interrupts and the 9.216 MHz clock output.
 */

#include <linux/bitops.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/core.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/sharp,locomo.h>

#define LOCOMO_NR_GPIOS		16

/* ICR: enables in bits 7:4, pending sources in bits 11:8. */
#define LOCOMO_ICR_IE(n)	BIT(4 + (n))
#define LOCOMO_ICR_IR(n)	BIT(8 + (n))

/*
 * Lines 1, 2, 13 and 14 come up as inputs, as the vendor kernels set them
 * up for both machines that carry the chip; every other line is an output
 * driven low until a consumer claims it.
 */
#define LOCOMO_GPIO_INPUTS	(BIT(1) | BIT(2) | BIT(13) | BIT(14))

/* Frequency of CLK9M, the rate the vendor code gave the MCP it feeds. */
#define LOCOMO_CLK9M_RATE	9216000

struct locomo {
	struct device *dev;
	struct regmap *regmap;
	int irq;
	struct irq_domain *domain;
	struct fwnode_handle *domain_fwnode;
	struct gpio_chip gc;
	struct clk_hw clk9m;
	/* Serialises read-modify-write sequences that span registers. */
	raw_spinlock_t lock;

	/* Registers the suspend program clears and resume restores. */
	u32 save_gpo;
	u32 save_spict;
	u32 save_gpe;
	u32 save_asd;
	u32 save_spimd;
	u32 save_tadc;
};

/*
 * SPIRD is the SPI receive data register; a read outside a transfer may
 * consume a received byte.
 */
static bool locomo_precious_reg(struct device *dev, unsigned int reg)
{
	return reg == LOCOMO_SPIRD;
}

static const struct regmap_config locomo_regmap_config = {
	.reg_bits = 32,
	.val_bits = 16,
	.reg_stride = 4,
	.max_register = LOCOMO_MAX_REGISTER,
	.precious_reg = locomo_precious_reg,
	.fast_io = true,
	.use_raw_spinlock = true,
};

static void locomo_irq_handler(struct irq_desc *desc)
{
	struct locomo *lchip = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned long pending;
	unsigned int icr, n;

	chained_irq_enter(chip, desc);

	if (!regmap_read(lchip->regmap, LOCOMO_ICR, &icr)) {
		pending = (icr >> 8) & GENMASK(LOCOMO_NR_IRQS - 1, 0);
		for_each_set_bit(n, &pending, LOCOMO_NR_IRQS)
			generic_handle_domain_irq(lchip->domain, n);
	}

	chained_irq_exit(chip, desc);
}

static void locomo_irq_mask(struct irq_data *d)
{
	struct locomo *lchip = irq_data_get_irq_chip_data(d);

	regmap_clear_bits(lchip->regmap, LOCOMO_ICR,
			  LOCOMO_ICR_IE(irqd_to_hwirq(d)));
}

static void locomo_irq_unmask(struct irq_data *d)
{
	struct locomo *lchip = irq_data_get_irq_chip_data(d);

	regmap_set_bits(lchip->regmap, LOCOMO_ICR,
			LOCOMO_ICR_IE(irqd_to_hwirq(d)));
}

static int locomo_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct locomo *lchip = irq_data_get_irq_chip_data(d);

	return irq_set_irq_wake(lchip->irq, on);
}

static const struct irq_chip locomo_irq_chip = {
	.name		= "locomo",
	.irq_mask	= locomo_irq_mask,
	.irq_unmask	= locomo_irq_unmask,
	.irq_set_wake	= locomo_irq_set_wake,
	.flags		= IRQCHIP_IMMUTABLE,
};

/*
 * Sub-interrupt descriptors get their own lockdep class: set_wake takes
 * the parent descriptor's lock while the child's is held.
 */
static struct lock_class_key locomo_irq_lock_class;
static struct lock_class_key locomo_irq_request_class;

static int locomo_irq_domain_map(struct irq_domain *d, unsigned int virq,
				 irq_hw_number_t hwirq)
{
	struct locomo *lchip = d->host_data;

	irq_set_lockdep_class(virq, &locomo_irq_lock_class,
			      &locomo_irq_request_class);
	irq_set_chip_data(virq, lchip);
	irq_set_chip_and_handler(virq, &locomo_irq_chip, handle_level_irq);
	irq_set_noprobe(virq);

	return 0;
}

static const struct irq_domain_ops locomo_irq_domain_ops = {
	.map	= locomo_irq_domain_map,
	.xlate	= irq_domain_xlate_onecell,
};

static void locomo_irq_teardown(void *data)
{
	struct locomo *lchip = data;

	irq_set_chained_handler_and_data(lchip->irq, NULL, NULL);
}

static void locomo_domain_remove(void *data)
{
	struct locomo *lchip = data;
	unsigned int n;

	for (n = 0; n < LOCOMO_NR_IRQS; n++)
		irq_dispose_mapping(irq_find_mapping(lchip->domain, n));
	irq_domain_remove(lchip->domain);
	irq_domain_free_fwnode(lchip->domain_fwnode);
}

static int locomo_irq_init(struct locomo *lchip)
{
	struct irq_domain_info info = {
		.size		= LOCOMO_NR_IRQS,
		.hwirq_max	= LOCOMO_NR_IRQS,
		.ops		= &locomo_irq_domain_ops,
		.host_data	= lchip,
	};
	int ret;

	if (irq_get_trigger_type(lchip->irq) == IRQ_TYPE_NONE)
		return dev_err_probe(lchip->dev, -EINVAL,
				     "interrupt needs an edge type\n");

	/*
	 * The sub-interrupt domain is internal to the MFD: its interrupts
	 * reach the cells as resources, never through a devicetree
	 * specifier, so it gets a fwnode of its own and leaves the
	 * devicetree node to the GPIO interrupt domain.
	 */
	lchip->domain_fwnode = irq_domain_alloc_named_fwnode(dev_name(lchip->dev));
	if (!lchip->domain_fwnode)
		return -ENOMEM;
	info.fwnode = lchip->domain_fwnode;

	lchip->domain = irq_domain_instantiate(&info);
	if (IS_ERR(lchip->domain)) {
		irq_domain_free_fwnode(lchip->domain_fwnode);
		return PTR_ERR(lchip->domain);
	}

	ret = devm_add_action_or_reset(lchip->dev, locomo_domain_remove, lchip);
	if (ret)
		return ret;

	irq_set_chained_handler_and_data(lchip->irq, locomo_irq_handler, lchip);

	return devm_add_action_or_reset(lchip->dev, locomo_irq_teardown, lchip);
}

/*
 * GPIO lines. A set bit in GPD and GPE makes a line an input, clear bits
 * make it an output driven from GPO.
 */

static int locomo_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct locomo *lchip = gpiochip_get_data(gc);
	unsigned int gpd;
	int ret;

	ret = regmap_read(lchip->regmap, LOCOMO_GPD, &gpd);
	if (ret)
		return ret;

	return gpd & BIT(offset) ? GPIO_LINE_DIRECTION_IN : GPIO_LINE_DIRECTION_OUT;
}

static int locomo_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct locomo *lchip = gpiochip_get_data(gc);
	unsigned int gpd, val;
	int ret;

	ret = regmap_read(lchip->regmap, LOCOMO_GPD, &gpd);
	if (ret)
		return ret;

	ret = regmap_read(lchip->regmap,
			  gpd & BIT(offset) ? LOCOMO_GPL : LOCOMO_GPO, &val);
	if (ret)
		return ret;

	return !!(val & BIT(offset));
}

static int locomo_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct locomo *lchip = gpiochip_get_data(gc);

	return regmap_assign_bits(lchip->regmap, LOCOMO_GPO, BIT(offset), value);
}

static int locomo_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct locomo *lchip = gpiochip_get_data(gc);
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&lchip->lock, flags);
	ret = regmap_set_bits(lchip->regmap, LOCOMO_GPD, BIT(offset));
	if (!ret)
		ret = regmap_set_bits(lchip->regmap, LOCOMO_GPE, BIT(offset));
	raw_spin_unlock_irqrestore(&lchip->lock, flags);

	return ret;
}

static int locomo_gpio_direction_output(struct gpio_chip *gc,
					unsigned int offset, int value)
{
	struct locomo *lchip = gpiochip_get_data(gc);
	unsigned long flags;
	int ret;

	raw_spin_lock_irqsave(&lchip->lock, flags);
	ret = regmap_assign_bits(lchip->regmap, LOCOMO_GPO, BIT(offset), value);
	if (!ret)
		ret = regmap_clear_bits(lchip->regmap, LOCOMO_GPD, BIT(offset));
	if (!ret)
		ret = regmap_clear_bits(lchip->regmap, LOCOMO_GPE, BIT(offset));
	raw_spin_unlock_irqrestore(&lchip->lock, flags);

	return ret;
}

static void locomo_gpio_irq_ack(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct locomo *lchip = gpiochip_get_data(gc);
	unsigned int mask = BIT(irqd_to_hwirq(d));
	unsigned long flags;

	/* GIS only takes writes to the bits GWE opens. */
	raw_spin_lock_irqsave(&lchip->lock, flags);
	regmap_set_bits(lchip->regmap, LOCOMO_GWE, mask);
	regmap_clear_bits(lchip->regmap, LOCOMO_GIS, mask);
	regmap_clear_bits(lchip->regmap, LOCOMO_GWE, mask);
	raw_spin_unlock_irqrestore(&lchip->lock, flags);
}

static void locomo_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct locomo *lchip = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	regmap_clear_bits(lchip->regmap, LOCOMO_GIE, BIT(hwirq));
	gpiochip_disable_irq(gc, hwirq);
}

static void locomo_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct locomo *lchip = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	gpiochip_enable_irq(gc, hwirq);
	regmap_set_bits(lchip->regmap, LOCOMO_GIE, BIT(hwirq));
}

static int locomo_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct locomo *lchip = gpiochip_get_data(gc);
	unsigned int mask = BIT(irqd_to_hwirq(d));
	unsigned long flags;
	int ret;

	/* The detector only sees edges. */
	if (!(type & IRQ_TYPE_EDGE_BOTH) || (type & IRQ_TYPE_LEVEL_MASK))
		return -EINVAL;

	raw_spin_lock_irqsave(&lchip->lock, flags);
	ret = regmap_assign_bits(lchip->regmap, LOCOMO_GRIE, mask,
				 type & IRQ_TYPE_EDGE_RISING);
	if (!ret)
		ret = regmap_assign_bits(lchip->regmap, LOCOMO_GFIE, mask,
					 type & IRQ_TYPE_EDGE_FALLING);
	raw_spin_unlock_irqrestore(&lchip->lock, flags);

	return ret;
}

static int locomo_gpio_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct locomo *lchip = gpiochip_get_data(gc);

	return irq_set_irq_wake(irq_find_mapping(lchip->domain, LOCOMO_IRQ_GPIO), on);
}

static const struct irq_chip locomo_gpio_irq_chip = {
	.name		= "locomo-gpio",
	.irq_ack	= locomo_gpio_irq_ack,
	.irq_mask	= locomo_gpio_irq_mask,
	.irq_unmask	= locomo_gpio_irq_unmask,
	.irq_set_type	= locomo_gpio_irq_set_type,
	.irq_set_wake	= locomo_gpio_irq_set_wake,
	.flags		= IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static void locomo_gpio_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct locomo *lchip = gpiochip_get_data(gc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned int gir, gpd;
	unsigned long pending;
	unsigned int n;

	chained_irq_enter(chip, desc);

	/* Requests are only meaningful on lines set up as inputs. */
	if (!regmap_read(lchip->regmap, LOCOMO_GIR, &gir) &&
	    !regmap_read(lchip->regmap, LOCOMO_GPD, &gpd)) {
		pending = gir & gpd;
		for_each_set_bit(n, &pending, LOCOMO_NR_GPIOS)
			generic_handle_domain_irq(gc->irq.domain, n);
	}

	chained_irq_exit(chip, desc);
}

static int locomo_gpio_init(struct locomo *lchip)
{
	struct gpio_chip *gc = &lchip->gc;
	struct gpio_irq_chip *girq = &gc->irq;
	int parent;

	parent = irq_create_mapping(lchip->domain, LOCOMO_IRQ_GPIO);
	if (!parent)
		return -ENXIO;

	gc->label = dev_name(lchip->dev);
	gc->parent = lchip->dev;
	gc->owner = THIS_MODULE;
	gc->base = -1;
	gc->ngpio = LOCOMO_NR_GPIOS;
	gc->can_sleep = false;
	gc->get_direction = locomo_gpio_get_direction;
	gc->get = locomo_gpio_get;
	gc->set = locomo_gpio_set;
	gc->direction_input = locomo_gpio_direction_input;
	gc->direction_output = locomo_gpio_direction_output;

	gpio_irq_chip_set_chip(girq, &locomo_gpio_irq_chip);
	girq->parent_handler = locomo_gpio_irq_handler;
	girq->num_parents = 1;
	girq->parents = devm_kcalloc(lchip->dev, 1, sizeof(*girq->parents),
				     GFP_KERNEL);
	if (!girq->parents)
		return -ENOMEM;
	girq->parents[0] = parent;
	girq->default_type = IRQ_TYPE_NONE;
	girq->handler = handle_edge_irq;

	return devm_gpiochip_add_data(lchip->dev, gc, lchip);
}

/*
 * CLK9M. Its source oscillator (XON) stays on from probe as the vendor
 * code left it, since other blocks of the chip may run from it; the clock
 * only gates the CLK9MEN output.
 */

static int locomo_clk9m_enable(struct clk_hw *hw)
{
	struct locomo *lchip = container_of(hw, struct locomo, clk9m);

	return regmap_set_bits(lchip->regmap, LOCOMO_TADC, LOCOMO_TADC_CLK9MEN);
}

static void locomo_clk9m_disable(struct clk_hw *hw)
{
	struct locomo *lchip = container_of(hw, struct locomo, clk9m);

	regmap_clear_bits(lchip->regmap, LOCOMO_TADC, LOCOMO_TADC_CLK9MEN);
}

static int locomo_clk9m_is_enabled(struct clk_hw *hw)
{
	struct locomo *lchip = container_of(hw, struct locomo, clk9m);

	return regmap_test_bits(lchip->regmap, LOCOMO_TADC, LOCOMO_TADC_CLK9MEN);
}

static unsigned long locomo_clk9m_recalc_rate(struct clk_hw *hw,
					      unsigned long parent_rate)
{
	return LOCOMO_CLK9M_RATE;
}

static const struct clk_ops locomo_clk9m_ops = {
	.enable		= locomo_clk9m_enable,
	.disable	= locomo_clk9m_disable,
	.is_enabled	= locomo_clk9m_is_enabled,
	.recalc_rate	= locomo_clk9m_recalc_rate,
};

static struct clk_hw *locomo_clk_get(struct of_phandle_args *clkspec, void *data)
{
	struct locomo *lchip = data;

	if (clkspec->args[0] != LOCOMO_CLK_9M)
		return ERR_PTR(-EINVAL);

	return &lchip->clk9m;
}

static int locomo_clk_init(struct locomo *lchip)
{
	struct clk_init_data init = {
		.ops	= &locomo_clk9m_ops,
		/*
		 * The vendor kernels ran CLK9M from probe on regardless of
		 * a consumer; keep that state until one takes it over.
		 */
		.flags	= CLK_IGNORE_UNUSED,
	};
	int ret;

	init.name = devm_kasprintf(lchip->dev, GFP_KERNEL, "%s-clk9m",
				   dev_name(lchip->dev));
	if (!init.name)
		return -ENOMEM;
	lchip->clk9m.init = &init;

	ret = devm_clk_hw_register(lchip->dev, &lchip->clk9m);
	if (ret)
		return ret;

	return devm_of_clk_add_hw_provider(lchip->dev, locomo_clk_get, lchip);
}

/* The chip set-up the vendor kernels ran at probe. */
static void locomo_hw_init(struct locomo *lchip)
{
	struct regmap *map = lchip->regmap;
	unsigned int asd = 6 + 8 + 320 + 30 - 10;

	regmap_write(map, LOCOMO_ICR, 0);
	regmap_write(map, LOCOMO_KIC, 0);

	regmap_write(map, LOCOMO_GPO, 0);
	regmap_write(map, LOCOMO_GPE, LOCOMO_GPIO_INPUTS);
	regmap_write(map, LOCOMO_GPD, LOCOMO_GPIO_INPUTS);
	regmap_write(map, LOCOMO_GIE, 0);

	regmap_write(map, LOCOMO_ALS, 0);
	regmap_write(map, LOCOMO_ALD, 0);
	regmap_write(map, LOCOMO_LTINT, 0);
	regmap_write(map, LOCOMO_SPIIE, 0);

	/*
	 * Touch ADC start and HSYS delays, in pixel clocks of a 320 pixel
	 * line; bit 15 enables each.
	 */
	regmap_write(map, LOCOMO_ASD, asd | BIT(15));
	regmap_write(map, LOCOMO_HSD, (asd - 128 + 4) | BIT(15));
	regmap_write(map, LOCOMO_HSC, 128 / 8);

	regmap_write(map, LOCOMO_TADC, LOCOMO_TADC_XON);
	usleep_range(1000, 1100);
	regmap_set_bits(map, LOCOMO_TADC, LOCOMO_TADC_CLK9MEN);
	usleep_range(100, 200);

	/* Both DAC bus lines idle high. */
	regmap_set_bits(map, LOCOMO_DAC, LOCOMO_DAC_SCLOEB | LOCOMO_DAC_SDAOEB);
}

struct locomo_cell_desc {
	const char *name;
	const char *compatible;
	int irq;
};

static const struct locomo_cell_desc locomo_cells[] = {
	{ "locomo-keyboard",	"sharp,locomo-keyboard",	LOCOMO_IRQ_KEY },
	{ "locomo-leds",	"sharp,locomo-leds",		-1 },
	{ "locomo-backlight",	"sharp,locomo-backlight",	-1 },
	{ "locomo-i2c",		"sharp,locomo-i2c",		-1 },
	{ "locomo-lcd",		"sharp,locomo-lcd",		-1 },
	{ "locomo-spi",		"sharp,locomo-spi",		LOCOMO_IRQ_SPI },
	{ "locomo-audio",	"sharp,locomo-audio",		-1 },
};

/*
 * Only cells with an enabled devicetree node are registered: each cell is
 * wired differently, or not at all, on the machines that carry the chip.
 */
static int locomo_add_cells(struct locomo *lchip)
{
	struct device_node *np = lchip->dev->of_node;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(locomo_cells); i++) {
		const struct locomo_cell_desc *desc = &locomo_cells[i];
		struct device_node *child __free(device_node) =
			of_get_compatible_child(np, desc->compatible);
		struct resource res = DEFINE_RES_IRQ(desc->irq);
		struct mfd_cell cell = {
			.name		= desc->name,
			.of_compatible	= desc->compatible,
		};

		if (!child || !of_device_is_available(child))
			continue;

		if (desc->irq >= 0) {
			cell.resources = &res;
			cell.num_resources = 1;
		}

		ret = devm_mfd_add_devices(lchip->dev, PLATFORM_DEVID_NONE,
					   &cell, 1, NULL, 0, lchip->domain);
		if (ret)
			return dev_err_probe(lchip->dev, ret,
					     "failed to add %s\n", desc->name);
	}

	return 0;
}

static int locomo_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct locomo *lchip;
	void __iomem *base;
	unsigned int ver;
	int ret;

	lchip = devm_kzalloc(dev, sizeof(*lchip), GFP_KERNEL);
	if (!lchip)
		return -ENOMEM;

	lchip->dev = dev;
	raw_spin_lock_init(&lchip->lock);
	platform_set_drvdata(pdev, lchip);

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	lchip->regmap = devm_regmap_init_mmio(dev, base, &locomo_regmap_config);
	if (IS_ERR(lchip->regmap))
		return dev_err_probe(dev, PTR_ERR(lchip->regmap),
				     "failed to set up register map\n");

	lchip->irq = platform_get_irq(pdev, 0);
	if (lchip->irq < 0)
		return lchip->irq;

	locomo_hw_init(lchip);

	ret = regmap_read(lchip->regmap, LOCOMO_VER, &ver);
	if (ret)
		return ret;
	dev_info(dev, "LoCoMo chip version %u.%u\n", ver >> 8, ver & 0xff);

	ret = locomo_irq_init(lchip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up interrupts\n");

	ret = locomo_gpio_init(lchip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add GPIO chip\n");

	ret = locomo_clk_init(lchip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register CLK9M\n");

	return locomo_add_cells(lchip);
}

/*
 * The vendor suspend program. The cells have already been suspended,
 * so the panel rails driven from GPO are down by now.
 */
static int locomo_suspend(struct device *dev)
{
	struct locomo *lchip = dev_get_drvdata(dev);
	struct regmap *map = lchip->regmap;
	unsigned int lpt0, lpt1;

	regmap_read(map, LOCOMO_GPO, &lchip->save_gpo);
	regmap_write(map, LOCOMO_GPO, 0);
	regmap_read(map, LOCOMO_SPICT, &lchip->save_spict);
	regmap_write(map, LOCOMO_SPICT, 0x40);
	regmap_read(map, LOCOMO_GPE, &lchip->save_gpe);
	regmap_write(map, LOCOMO_GPE, 0);
	regmap_read(map, LOCOMO_ASD, &lchip->save_asd);
	regmap_write(map, LOCOMO_ASD, 0);
	regmap_read(map, LOCOMO_SPIMD, &lchip->save_spimd);
	regmap_write(map, LOCOMO_SPIMD, 0x3c14);

	regmap_write(map, LOCOMO_PAIF, 0);
	regmap_write(map, LOCOMO_DAC, 0);
	regmap_write(map, LOCOMO_TC, 0);

	/* The 32 kHz clock stays on while an LED is blinking. */
	regmap_read(map, LOCOMO_LPT0, &lpt0);
	regmap_read(map, LOCOMO_LPT1, &lpt1);
	if ((lpt0 & 0x88) && (lpt1 & 0x88))
		regmap_write(map, LOCOMO_C32K, 0);
	else
		regmap_write(map, LOCOMO_C32K, 0xc1);

	regmap_read(map, LOCOMO_TADC, &lchip->save_tadc);
	regmap_write(map, LOCOMO_TADC, 0);
	regmap_write(map, LOCOMO_ACC, 0);
	regmap_write(map, LOCOMO_ALS, 0);

	return 0;
}

static int locomo_resume(struct device *dev)
{
	struct locomo *lchip = dev_get_drvdata(dev);
	struct regmap *map = lchip->regmap;

	regmap_write(map, LOCOMO_GPO, lchip->save_gpo);
	regmap_write(map, LOCOMO_SPICT, lchip->save_spict);
	regmap_write(map, LOCOMO_GPE, lchip->save_gpe);
	regmap_write(map, LOCOMO_ASD, lchip->save_asd);
	regmap_write(map, LOCOMO_SPIMD, lchip->save_spimd);

	regmap_write(map, LOCOMO_C32K, 0);

	/* The oscillator settles before CLK9M is gated back on, as at probe. */
	regmap_write(map, LOCOMO_TADC, lchip->save_tadc & ~LOCOMO_TADC_CLK9MEN);
	usleep_range(1000, 1100);
	regmap_write(map, LOCOMO_TADC, lchip->save_tadc);

	/* DAC bus back to idle, as at probe. */
	regmap_set_bits(map, LOCOMO_DAC, LOCOMO_DAC_SCLOEB | LOCOMO_DAC_SDAOEB);

	/* Re-arm the keyboard scanner for the next key press. */
	regmap_write(map, LOCOMO_KSC, 0);
	regmap_clear_bits(map, LOCOMO_KIC, BIT(8));
	regmap_write(map, LOCOMO_KCMD, 1);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(locomo_pm_ops, locomo_suspend, locomo_resume);

static const struct of_device_id locomo_of_match[] = {
	{ .compatible = "sharp,locomo" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_of_match);

static struct platform_driver locomo_driver = {
	.probe = locomo_probe,
	.driver = {
		.name = "sharp-locomo",
		.of_match_table = locomo_of_match,
		.pm = pm_sleep_ptr(&locomo_pm_ops),
		/* Unbinding takes the panel rails and keyboard with it. */
		.suppress_bind_attrs = true,
	},
};

/*
 * Registered early: the GPIO lines carry the modem control lines of a
 * serial port and the LCD rails.
 */
static int __init locomo_init(void)
{
	return platform_driver_register(&locomo_driver);
}
subsys_initcall(locomo_init);

static void __exit locomo_exit(void)
{
	platform_driver_unregister(&locomo_driver);
}
module_exit(locomo_exit);

MODULE_AUTHOR("John Lenz <lenz@cs.wisc.edu>");
MODULE_DESCRIPTION("Sharp LoCoMo companion chip driver");
MODULE_LICENSE("GPL");
