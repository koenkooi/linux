// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel SA-1100/SA-1110 Peripheral Pin Controller (PPC) GPIO driver
 *
 * The PPC block lets a handful of SoC pins that are normally driven by
 * their own on-chip peripheral (the LCD controller, Ser1 to Ser4) be used
 * as software-controlled GPIO. A pin's PPDR and PPSR bits act while its
 * peripheral is disabled; a set PPFR bit gives the pin to them even while
 * the peripheral is enabled.
 *
 * Only the Ser1 to Ser3 lines have a PPFR bit of their own, and requesting
 * one of them sets that bit, so a line is taken from its peripheral only
 * when a consumer asks for it, and freeing it puts the bit back. The LCD
 * lines share one PPFR bit and the four Ser4 lines another; setting either
 * would take a whole group from its peripheral, so those lines are left
 * to the peripheral's enable. A store to the whole register window would
 * also hit HSCR2 and MCCR1, two unrelated registers that share the page.
 *
 * Copyright (C) 2026 Koen Kooi
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/generic.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>

/* Register offsets, from the SA-1110 Developer's Manual. */
#define PPC_PPDR	0x00	/* pin direction: 0=input, 1=output */
#define PPC_PPSR	0x04	/* pin state: read level, write to drive it */
#define PPC_PPAR	0x08	/* pin assignment (Ser1/Ser4 reassignment) */
#define PPC_PSDR	0x0c	/* sleep-mode direction */
#define PPC_PPFR	0x10	/* pin flag: 0=peripheral owns the pin, 1=PPC does */

/*
 * The register window stops after PPFR: HSCR2 (+0x28) and MCCR1 (+0x30)
 * live in the same page and must not be claimed by this driver.
 */
#define PPC_REG_WINDOW_SIZE	0x14

/* The pin count of this register file, LDD0-7 up to SFRM. */
#define PPC_NR_GPIO		22

/* TXD1 to RXD3 have a PPFR bit of their own, at the line's position. */
#define PPC_PPFR_OWN_MASK	GENMASK(17, 12)

/* SSP pin reassignment: the SSP moves to GPIO 10 to 13. */
#define PPC_PPAR_SPR		BIT(18)

struct sa1100_ppc {
	struct gpio_generic_chip chip;
	void __iomem *ppfr;
	/* PPFR bits of the requested lines as they were before the request */
	u32 saved_ppfr;
};

static int sa1100_ppc_request(struct gpio_chip *gc, unsigned int offset)
{
	struct sa1100_ppc *ppc = gpiochip_get_data(gc);
	u32 flag = BIT(offset) & PPC_PPFR_OWN_MASK;
	u32 val;

	if (!flag)
		return 0;

	guard(gpio_generic_lock_irqsave)(&ppc->chip);

	val = readl_relaxed(ppc->ppfr);
	ppc->saved_ppfr = (ppc->saved_ppfr & ~flag) | (val & flag);
	writel_relaxed(val | flag, ppc->ppfr);

	return 0;
}

static void sa1100_ppc_free(struct gpio_chip *gc, unsigned int offset)
{
	struct sa1100_ppc *ppc = gpiochip_get_data(gc);
	u32 flag = BIT(offset) & PPC_PPFR_OWN_MASK;
	u32 val;

	if (!flag)
		return;

	guard(gpio_generic_lock_irqsave)(&ppc->chip);

	val = readl_relaxed(ppc->ppfr);
	writel_relaxed((val & ~flag) | (ppc->saved_ppfr & flag), ppc->ppfr);
}

/*
 * sa11x0_pm_enter() saves and restores PSDR around sleep, so setting it
 * once here holds for every suspend. PSDR bits above SFRM are reserved
 * and are written back as they were read.
 */
static int sa1100_ppc_set_sleep_dir(struct device *dev, void __iomem *regs)
{
	static const char prop[] = "intel,sleep-low-lines";
	u32 lines[PPC_NR_GPIO];
	u32 low = 0, psdr;
	int n, i, ret;

	if (!device_property_present(dev, prop))
		return 0;

	n = device_property_count_u32(dev, prop);
	if (n < 0)
		return dev_err_probe(dev, n, "cannot read %s\n", prop);
	if (n == 0 || n > PPC_NR_GPIO)
		return dev_err_probe(dev, -EINVAL, "%s has %d entries\n",
				     prop, n);

	ret = device_property_read_u32_array(dev, prop, lines, n);
	if (ret)
		return dev_err_probe(dev, ret, "cannot read %s\n", prop);

	for (i = 0; i < n; i++) {
		if (lines[i] >= PPC_NR_GPIO)
			return dev_err_probe(dev, -EINVAL,
					     "%s: there is no line %u\n",
					     prop, lines[i]);
		low |= BIT(lines[i]);
	}

	psdr = readl_relaxed(regs + PPC_PSDR);
	psdr |= GENMASK(PPC_NR_GPIO - 1, 0);
	writel_relaxed(psdr & ~low, regs + PPC_PSDR);

	return 0;
}

/*
 * Only set, never cleared: without the property a boot loader's choice
 * stands. sa11x0_pm_enter() saves and restores PPAR around sleep.
 */
static void sa1100_ppc_set_ssp_pins(struct device *dev, void __iomem *regs)
{
	u32 ppar;

	if (!device_property_read_bool(dev, "intel,ssp-pin-reassignment"))
		return;

	ppar = readl_relaxed(regs + PPC_PPAR);
	writel_relaxed(ppar | PPC_PPAR_SPR, regs + PPC_PPAR);
}

static int sa1100_ppc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_generic_chip_config config;
	struct gpio_generic_chip *chip;
	struct sa1100_ppc *ppc;
	struct resource *res;
	void __iomem *regs;
	int ret;

	ppc = devm_kzalloc(dev, sizeof(*ppc), GFP_KERNEL);
	if (!ppc)
		return -ENOMEM;
	chip = &ppc->chip;

	/*
	 * The window is exclusive to this driver, so the claim is safe as
	 * long as it stays within PPDR..PPFR; check that rather than trust
	 * the devicetree.
	 */
	regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(regs))
		return PTR_ERR(regs);

	if (resource_size(res) > PPC_REG_WINDOW_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "reg %pR extends past PPDR..PPFR\n",
				     res);

	ppc->ppfr = regs + PPC_PPFR;

	ret = sa1100_ppc_set_sleep_dir(dev, regs);
	if (ret)
		return ret;

	sa1100_ppc_set_ssp_pins(dev, regs);

	config = (struct gpio_generic_chip_config) {
		.dev = dev,
		.sz = 4,
		.dat = regs + PPC_PPSR,
		.set = regs + PPC_PPSR,
		.dirout = regs + PPC_PPDR,
	};

	chip->gc.ngpio = PPC_NR_GPIO;

	ret = gpio_generic_chip_init(chip, &config);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to initialize the generic GPIO chip\n");

	chip->gc.request = sa1100_ppc_request;
	chip->gc.free = sa1100_ppc_free;
	chip->gc.owner = THIS_MODULE;

	return devm_gpiochip_add_data(dev, &chip->gc, ppc);
}

static const struct of_device_id sa1100_ppc_of_match[] = {
	{ .compatible = "intel,sa1110-ppc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sa1100_ppc_of_match);

static struct platform_driver sa1100_ppc_driver = {
	.driver = {
		.name		= "sa1100-ppc",
		.of_match_table	= sa1100_ppc_of_match,
	},
	.probe	= sa1100_ppc_probe,
};
module_platform_driver(sa1100_ppc_driver);

MODULE_ALIAS("platform:sa1100-ppc");
MODULE_AUTHOR("Koen Kooi");
MODULE_DESCRIPTION("Intel SA-1100/SA-1110 Peripheral Pin Controller GPIO driver");
MODULE_LICENSE("GPL");
