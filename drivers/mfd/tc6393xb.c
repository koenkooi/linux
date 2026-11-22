// SPDX-License-Identifier: GPL-2.0-only
/*
 * Toshiba TC6393XB mobile I/O controller
 *
 * Copyright(c) 2005-2006 Chris Humbert
 * Copyright(c) 2005 Dirk Opfer
 * Copyright(c) 2005 Ian Molton <spyro@f2s.com>
 * Copyright(c) 2007 Dmitry Baryshkov
 *
 * Based on code written by Sharp/Lineo for 2.4 kernels.
 *
 * The core brings the chip out of reset, programs its system
 * configuration, and exposes the 16 general purpose outputs and the
 * function interrupt controller. The LCD controller is a child function.
 * The NAND, USB host and SD/MMC functions have no driver here.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/regmap.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/core.h>
#include <linux/mfd/tc6393xb.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define TC6393XB_SCR_SIZE	0x100
#define TC6393XB_NGPIO		16
#define TC6393XB_GPIO_BANKS	3

#define TC6393XB_MCR_RDY_UNK	BIT(2)
#define TC6393XB_MCR_RDY_EN	BIT(3)
#define TC6393XB_MCR_INT_UNK	BIT(6)
#define TC6393XB_MCR_INT_EN	BIT(7)
/*
 * RDY and INT open drain, both enabled, and the undocumented bits the
 * removed board support always set.
 */
#define TC6393XB_MCR_DEFAULT	(TC6393XB_MCR_RDY_UNK | TC6393XB_MCR_RDY_EN | \
				 TC6393XB_MCR_INT_UNK | TC6393XB_MCR_INT_EN | BIT(15))

/* Interrupt mask the removed driver programmed: everything but source 6. */
#define TC6393XB_IMR_DEFAULT	0xbf

struct tc6393xb {
	struct device *dev;
	struct regmap *regmap8;
	struct regmap *regmap16;
	struct clk *clk;
	struct regulator *vcc;
	struct gpio_desc *reset;
	struct gpio_desc *suspend;
	struct irq_domain *domain;
	int irq;

	u32 pll2cr;
	u32 gper;

	/* A failed resume leaves either off; suspend and removal must match. */
	bool clk_on;
	bool vcc_on;

	struct {
		unsigned int fer;
		unsigned int ccr;
		unsigned int imr;
		unsigned int gpo_dsr[TC6393XB_GPIO_BANKS];
		unsigned int gpo_doecr[TC6393XB_GPIO_BANKS];
		unsigned int gpi_bcr[TC6393XB_GPIO_BANKS];
	} saved;
};

static const struct regmap_config tc6393xb_regmap8_config = {
	.name = TC6393XB_REGMAP_8,
	.reg_bits = 32,
	.reg_stride = 1,
	.val_bits = 8,
	.max_register = TC6393XB_SCR_SIZE - 1,
	.use_raw_spinlock = true,
};

static const struct regmap_config tc6393xb_regmap16_config = {
	.name = TC6393XB_REGMAP_16,
	.reg_bits = 32,
	.reg_stride = 2,
	.val_bits = 16,
	.max_register = TC6393XB_SCR_SIZE - 2,
	.use_raw_spinlock = true,
};

static const struct resource tc6393xb_lcdc_resources[] = {
	DEFINE_RES_MEM_NAMED(0x005000, 0x200, "regs"),
	DEFINE_RES_MEM_NAMED(0x000500, 0x100, "config"),
	DEFINE_RES_MEM_NAMED(0x100000, 0x100000, "vram"),
	DEFINE_RES_IRQ(TC6393XB_IRQ_FB),
};

static const struct mfd_cell tc6393xb_cells[] = {
	{
		.name = "tc6393xb-lcdc",
		.of_compatible = "toshiba,tc6393xb-lcdc",
		.resources = tc6393xb_lcdc_resources,
		.num_resources = ARRAY_SIZE(tc6393xb_lcdc_resources),
	},
};

static void tc6393xb_irq_mask(struct irq_data *d)
{
	struct tc6393xb *tc = irq_data_get_irq_chip_data(d);

	regmap_set_bits(tc->regmap8, TC6393XB_SCR_IMR, BIT(irqd_to_hwirq(d)));
}

static void tc6393xb_irq_unmask(struct irq_data *d)
{
	struct tc6393xb *tc = irq_data_get_irq_chip_data(d);

	regmap_clear_bits(tc->regmap8, TC6393XB_SCR_IMR, BIT(irqd_to_hwirq(d)));
}

/* A source is cleared in the function that raised it, not here. */
static void tc6393xb_irq_ack(struct irq_data *d)
{
}

static const struct irq_chip tc6393xb_irq_chip = {
	.name = "tc6393xb",
	.irq_ack = tc6393xb_irq_ack,
	.irq_mask = tc6393xb_irq_mask,
	.irq_unmask = tc6393xb_irq_unmask,
	.flags = IRQCHIP_SKIP_SET_WAKE,
};

static int tc6393xb_irq_map(struct irq_domain *d, unsigned int virq,
			    irq_hw_number_t hw)
{
	irq_set_chip_data(virq, d->host_data);
	irq_set_chip_and_handler(virq, &tc6393xb_irq_chip, handle_edge_irq);
	irq_set_noprobe(virq);

	return 0;
}

static const struct irq_domain_ops tc6393xb_irq_domain_ops = {
	.map = tc6393xb_irq_map,
	.xlate = irq_domain_xlate_onecell,
};

/*
 * The host line is edge triggered, so keep going until no unmasked source
 * is left pending. A pending source nobody maps cannot be cleared from
 * here and would keep the loop spinning: mask it instead.
 */
static void tc6393xb_irq_handler(struct irq_desc *desc)
{
	struct tc6393xb *tc = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned int isr, imr;
	unsigned long pending;
	int bit;

	chained_irq_enter(chip, desc);

	for (;;) {
		if (regmap_read(tc->regmap8, TC6393XB_SCR_ISR, &isr) ||
		    regmap_read(tc->regmap8, TC6393XB_SCR_IMR, &imr))
			break;

		pending = isr & ~imr & GENMASK(TC6393XB_NR_IRQS - 1, 0);
		if (!pending)
			break;

		for_each_set_bit(bit, &pending, TC6393XB_NR_IRQS) {
			if (generic_handle_domain_irq(tc->domain, bit)) {
				regmap_set_bits(tc->regmap8, TC6393XB_SCR_IMR, BIT(bit));
				dev_warn_ratelimited(tc->dev,
						     "masked unhandled interrupt source %d\n",
						     bit);
			}
		}
	}

	chained_irq_exit(chip, desc);
}

static void tc6393xb_irq_remove(void *data)
{
	struct tc6393xb *tc = data;
	unsigned int hw;

	irq_set_chained_handler_and_data(tc->irq, NULL, NULL);

	for (hw = 0; hw < TC6393XB_NR_IRQS; hw++)
		irq_dispose_mapping(irq_find_mapping(tc->domain, hw));

	irq_domain_remove(tc->domain);
}

static int tc6393xb_irq_init(struct tc6393xb *tc)
{
	tc->domain = irq_domain_create_linear(dev_fwnode(tc->dev), TC6393XB_NR_IRQS,
					      &tc6393xb_irq_domain_ops, tc);
	if (!tc->domain)
		return -ENOMEM;

	irq_set_chained_handler_and_data(tc->irq, tc6393xb_irq_handler, tc);

	return devm_add_action_or_reset(tc->dev, tc6393xb_irq_remove, tc);
}

static int tc6393xb_gpio_init(struct tc6393xb *tc)
{
	struct gpio_regmap_config config = {
		.parent = tc->dev,
		.regmap = tc->regmap8,
		.fwnode = dev_fwnode(tc->dev),
		.label = "tc6393xb",
		.ngpio = TC6393XB_NGPIO,
		.ngpio_per_reg = 8,
		/* The data register reads back the output latch. */
		.reg_dat_base = TC6393XB_SCR_GPO_DSR(0),
		.reg_set_base = TC6393XB_SCR_GPO_DSR(0),
		.reg_dir_out_base = TC6393XB_SCR_GPO_DOECR(0),
	};

	return PTR_ERR_OR_ZERO(devm_gpio_regmap_register(tc->dev, &config));
}

/* System configuration as the removed board support programmed it. */
static void tc6393xb_setup(struct tc6393xb *tc, unsigned int ccr, unsigned int fer,
			   unsigned int imr)
{
	regmap_write(tc->regmap8, TC6393XB_SCR_FER, fer);
	regmap_write(tc->regmap16, TC6393XB_SCR_PLL2CR, tc->pll2cr);
	regmap_write(tc->regmap16, TC6393XB_SCR_CCR, ccr);
	regmap_write(tc->regmap16, TC6393XB_SCR_MCR, TC6393XB_MCR_DEFAULT);
	regmap_write(tc->regmap16, TC6393XB_SCR_GPER, tc->gper);
	regmap_write(tc->regmap8, TC6393XB_SCR_IRR, 0);
	regmap_write(tc->regmap8, TC6393XB_SCR_IMR, imr);
}

static void tc6393xb_power_off(void *data)
{
	struct tc6393xb *tc = data;

	if (tc->vcc_on)
		regulator_disable(tc->vcc);
	gpiod_set_value_cansleep(tc->suspend, 1);
	gpiod_set_value_cansleep(tc->reset, 1);
	if (tc->clk_on)
		clk_disable_unprepare(tc->clk);
}

static int tc6393xb_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct tc6393xb *tc;
	void __iomem *scr;
	unsigned int rev;
	int ret;

	tc = devm_kzalloc(dev, sizeof(*tc), GFP_KERNEL);
	if (!tc)
		return -ENOMEM;

	tc->dev = dev;
	platform_set_drvdata(pdev, tc);

	ret = device_property_read_u32(dev, "toshiba,pll2cr", &tc->pll2cr);
	if (ret)
		return dev_err_probe(dev, ret, "missing toshiba,pll2cr\n");

	ret = device_property_read_u32(dev, "toshiba,gper", &tc->gper);
	if (ret)
		return dev_err_probe(dev, ret, "missing toshiba,gper\n");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	/* Only the configuration block: the functions claim their own ranges. */
	if (!devm_request_mem_region(dev, res->start, TC6393XB_SCR_SIZE, dev_name(dev)))
		return -EBUSY;

	scr = devm_ioremap(dev, res->start, TC6393XB_SCR_SIZE);
	if (!scr)
		return -ENOMEM;

	tc->regmap8 = devm_regmap_init_mmio(dev, scr, &tc6393xb_regmap8_config);
	if (IS_ERR(tc->regmap8))
		return PTR_ERR(tc->regmap8);

	tc->regmap16 = devm_regmap_init_mmio(dev, scr, &tc6393xb_regmap16_config);
	if (IS_ERR(tc->regmap16))
		return PTR_ERR(tc->regmap16);

	tc->irq = platform_get_irq(pdev, 0);
	if (tc->irq < 0)
		return tc->irq;

	tc->vcc = devm_regulator_get(dev, "vcc");
	if (IS_ERR(tc->vcc))
		return dev_err_probe(dev, PTR_ERR(tc->vcc), "failed to get the L3V supply\n");

	tc->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(tc->reset))
		return dev_err_probe(dev, PTR_ERR(tc->reset), "failed to get the reset GPIO\n");

	tc->suspend = devm_gpiod_get_optional(dev, "suspend", GPIOD_OUT_HIGH);
	if (IS_ERR(tc->suspend))
		return dev_err_probe(dev, PTR_ERR(tc->suspend),
				     "failed to get the suspend GPIO\n");

	tc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(tc->clk))
		return dev_err_probe(dev, PTR_ERR(tc->clk), "failed to get the clock\n");

	ret = clk_prepare_enable(tc->clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the clock\n");

	/* Power-up order and delays of the removed tosa board code. */
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(tc->suspend, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(tc->reset, 0);

	ret = regulator_enable(tc->vcc);
	if (ret) {
		gpiod_set_value_cansleep(tc->suspend, 1);
		gpiod_set_value_cansleep(tc->reset, 1);
		clk_disable_unprepare(tc->clk);
		return dev_err_probe(dev, ret, "failed to enable the L3V supply\n");
	}
	tc->clk_on = true;
	tc->vcc_on = true;

	ret = devm_add_action_or_reset(dev, tc6393xb_power_off, tc);
	if (ret)
		return ret;

	tc6393xb_setup(tc, TC6393XB_CCR_UNK1 | TC6393XB_CCR_HCLK_48, 0,
		       TC6393XB_IMR_DEFAULT);

	ret = regmap_read(tc->regmap8, TC6393XB_SCR_REVID, &rev);
	if (ret)
		return ret;
	dev_info(dev, "revision %u, irq %d\n", rev, tc->irq);

	ret = tc6393xb_gpio_init(tc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the GPIO controller\n");

	ret = tc6393xb_irq_init(tc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the interrupt controller\n");

	return devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE, tc6393xb_cells,
				    ARRAY_SIZE(tc6393xb_cells), res, 0, tc->domain);
}

static int tc6393xb_suspend(struct device *dev)
{
	struct tc6393xb *tc = dev_get_drvdata(dev);
	int i;

	/*
	 * A chained handler is not suspended with the requested interrupts,
	 * and an edge on the host line must not read an unpowered chip, so
	 * take the handler off the line until the chip is restored.
	 */
	irq_set_chained_handler_and_data(tc->irq, NULL, NULL);

	if (!tc->vcc_on)
		goto clk_off;

	regmap_read(tc->regmap16, TC6393XB_SCR_CCR, &tc->saved.ccr);
	regmap_read(tc->regmap8, TC6393XB_SCR_FER, &tc->saved.fer);
	regmap_read(tc->regmap8, TC6393XB_SCR_IMR, &tc->saved.imr);

	for (i = 0; i < TC6393XB_GPIO_BANKS; i++) {
		regmap_read(tc->regmap8, TC6393XB_SCR_GPO_DSR(i), &tc->saved.gpo_dsr[i]);
		regmap_read(tc->regmap8, TC6393XB_SCR_GPO_DOECR(i), &tc->saved.gpo_doecr[i]);
		regmap_read(tc->regmap8, TC6393XB_SCR_GPI_BCR(i), &tc->saved.gpi_bcr[i]);
	}

	regulator_disable(tc->vcc);
	tc->vcc_on = false;
	gpiod_set_value_cansleep(tc->suspend, 1);
clk_off:
	if (tc->clk_on)
		clk_disable_unprepare(tc->clk);
	tc->clk_on = false;

	return 0;
}

static int tc6393xb_resume(struct device *dev)
{
	struct tc6393xb *tc = dev_get_drvdata(dev);
	int i, ret;

	ret = clk_prepare_enable(tc->clk);
	if (ret)
		return ret;
	tc->clk_on = true;

	gpiod_set_value_cansleep(tc->suspend, 0);
	usleep_range(10000, 11000);
	ret = regulator_enable(tc->vcc);
	if (ret) {
		gpiod_set_value_cansleep(tc->suspend, 1);
		return ret;
	}
	tc->vcc_on = true;
	usleep_range(10000, 11000);

	/* Back on the line before the mask, so no unmasking edge is lost. */
	irq_set_chained_handler_and_data(tc->irq, tc6393xb_irq_handler, tc);

	/*
	 * The interrupt mask is restored as it was, not to the probe default,
	 * so a function interrupt unmasked before suspend stays unmasked.
	 */
	tc6393xb_setup(tc, tc->saved.ccr, tc->saved.fer, tc->saved.imr);

	for (i = 0; i < TC6393XB_GPIO_BANKS; i++) {
		regmap_write(tc->regmap8, TC6393XB_SCR_GPO_DSR(i), tc->saved.gpo_dsr[i]);
		regmap_write(tc->regmap8, TC6393XB_SCR_GPO_DOECR(i), tc->saved.gpo_doecr[i]);
		regmap_write(tc->regmap8, TC6393XB_SCR_GPI_BCR(i), tc->saved.gpi_bcr[i]);
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tc6393xb_pm_ops, tc6393xb_suspend, tc6393xb_resume);

static const struct of_device_id tc6393xb_of_match[] = {
	{ .compatible = "toshiba,tc6393xb" },
	{ }
};
MODULE_DEVICE_TABLE(of, tc6393xb_of_match);

static struct platform_driver tc6393xb_driver = {
	.probe = tc6393xb_probe,
	.driver = {
		.name = "tc6393xb",
		.of_match_table = tc6393xb_of_match,
		.pm = pm_sleep_ptr(&tc6393xb_pm_ops),
	},
};

/*
 * Early, because the GPIOs switch battery measurement paths and charger
 * enables whose consumers probe at device time.
 */
static int __init tc6393xb_init(void)
{
	return platform_driver_register(&tc6393xb_driver);
}
subsys_initcall(tc6393xb_init);

static void __exit tc6393xb_exit(void)
{
	platform_driver_unregister(&tc6393xb_driver);
}
module_exit(tc6393xb_exit);

MODULE_AUTHOR("Ian Molton, Dmitry Baryshkov and Dirk Opfer");
MODULE_DESCRIPTION("Toshiba TC6393XB mobile I/O controller");
MODULE_LICENSE("GPL");
