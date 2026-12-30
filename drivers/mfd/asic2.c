// SPDX-License-Identifier: GPL-2.0-only
/*
 * Compaq/HTC ASIC2 companion ASIC core driver (HP iPAQ h38xx/h39xx family)
 *
 * ASIC2 never had a mainline driver. The register layout follows the
 * Compaq register header of the out-of-tree handhelds.org kernels
 * (ipaq-asic2.h) and is corroborated by the 2.4 handhelds.org
 * asic2_io.c/asic2_shared.c drivers. The structure follows the other
 * companion-chip MFD cores:
 *
 *  - Register access: readl_relaxed()/writel_relaxed() plus one
 *    raw_spinlock_t for read-modify-write. It is 32 bit because every
 *    ASIC2 register has a flat 4-byte stride regardless of its field
 *    width (see include/linux/mfd/asic2.h).
 *  - IRQ demux: one linear irq_domain of ASIC2_NR_IRQS (16) hwirqs behind
 *    the single chained GPIO IRQ. hwirq 0-8 live in the KPIO register
 *    block, 9-13 in GPIO2 (see asic2_irq_map[]). KPIO and GPIO2 share an
 *    identical internal register layout, so one set of helpers serves
 *    both through a block-base parameter.
 *  - GPIO: the 16-line GPIO2 bank is a gpio_chip, with hwirq == gpio
 *    offset identity for the five lines that are also interrupt sources
 *    (5, 6, 7, 10, 11: PEN, SD_DETECT, EAR_IN, USB_DETECT, SD_CON_SLT).
 *    KPIO's 12 keypad lines are not a gpio_chip: they are
 *    interrupt-source bits sharing a register with eight unrelated
 *    peripheral interrupt bits, not addressable GPIO lines. One 17th line,
 *    at offset ASIC2_GPIO_VPP_OFFSET, is added to the same gpio_chip for
 *    the Vpp/write-protect enable of the on-board NOR flash of h3800
 *    (ASIC2_FLASH_WP_VPP_ON). It is a real ASIC2 register, but it has no
 *    Direction bit and no place in the Data/Direction layout of GPIO2, so
 *    it is a special case in the callbacks instead of another bit of the
 *    shared block-offset addressing.
 *  - Clocks: CCF clk_hw gates on the flat Enable register, one per bit a
 *    cell could need, with clkdev aliases. EX0, the clock of the chip's
 *    interrupt controller, is forced on at probe instead of being exposed
 *    as a gate. EX1 and EX2 are plain gates and are not modelled as
 *    parents of the peripheral gates that depend on them, as no consumer
 *    needs rate information.
 *  - Sub-devices: one devm_mfd_add_devices() call registers the cells:
 *    "ds1wm" (the 1-Wire driver as is, since the register layout matches
 *    it with bus_shift = 2), "asic2-spi" (drivers/spi/spi-asic2.c),
 *    "asic2-pwm" (drivers/pwm/pwm-asic2.c), "asic2-keys"
 *    (drivers/input/keyboard/asic2-keys.c, the KPIO keypad, which is not
 *    gpio-keys because its bits are not addressable GPIO lines),
 *    "asic2-adc" (drivers/iio/adc/asic2-adc.c) and "resistive-adc-touch"
 *    (the generic touchscreen driver, bound to a "touchscreen" child
 *    node whose io-channels phandles point into the "adc" cell, and added
 *    only when the board has that child). The
 *    ASIC2 ADC does not switch the touchscreen plates itself, so GPIO2
 *    bits have to be driven by software and
 *    asic2_touch_gpios_register() hands asic2-adc.c the GPIO descriptors
 *    for them. "leds-asic2" covers the three-channel status LED blink-timer
 *    block, which drives the status LEDs of the h3800; it is added only
 *    when the board has a "led-controller" child.
 *    "iio_hwmon" exposes the main-battery voltage channel of the
 *    ADC, and "asic2-sleeve" (drivers/misc/asic2-sleeve.c) is the backend
 *    of the expansion-pack bus. Two more cells exist only on h38xx, a
 *    separate chip (ASIC1) reached through this window: its GPIO block
 *    ("asic1-gpio", for the gpio-asic1 driver) and its SD/MMC host
 *    ("asic1-mmc", for the asic1-mmc driver), each added by
 *    asic2_add_asic1_cells() only when the devicetree describes it. Another
 *    cell, "asic2-uart0" (for the 8250_asic2 driver, the
 *    Bluetooth transport of the h3870/h3875), is added the same way by
 *    asic2_add_uart_cell(). Unlike the cells that are always present it
 *    also performs hardware bring-up, which has no business running on a
 *    board that does not wire a radio to this block.
 *
 * KPIO's InterruptEnable register (offset 0x001c) must not be read back,
 * so this driver keeps a software shadow of its state instead of doing
 * read-modify-write on the hardware register.
 *
 * Copyright 2001 Compaq Computer Corporation.
 * Copyright (C) 2026 Koen Kooi
 */

#include <dt-bindings/clock/htc,asic2.h>

#include <linux/bitops.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/clkdev.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/machine.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/mfd/asic2.h>
#include <linux/mfd/core.h>
#include <linux/mfd/ds1wm.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>
#include <linux/spinlock.h>

/*
 * Chained-handler storm guard. When the bound is hit the handler masks the
 * persistent sources, so a bound that is too low retires a source that was
 * merely busy. No ASIC2 source re-asserts within the time of one demux
 * pass: the fastest is the ADC conversion-complete, tens of microseconds
 * per conversion, so 100 consecutive non-empty passes mean a stuck source.
 */
#define ASIC2_MAX_IRQ_LOOPS		100

/*
 * A source pending in at least this many of one round's passes is storming
 * and gets masked when the round hits its bound; one pending in fewer is a
 * bystander that happened to fire inside the window and is left enabled.
 * A bystander is serviced in one pass and its consumer cannot re-arm it
 * while the handler runs with interrupts off, so it scores one or two.
 */
#define ASIC2_STORM_PERSIST_PASSES	(ASIC2_MAX_IRQ_LOOPS / 4)

/*
 * Bound on re-draining after a source asserts late, see asic2_irq_handler().
 * Each retry is a whole further drain cycle of register reads on a chip
 * select with no bus-error timeout, taken with interrupts off, so it is
 * kept small: a source that keeps re-asserting inside this window is stuck
 * and belongs to the storm guard.
 */
#define ASIC2_MAX_IRQ_RECHECKS		3

/*
 * 16 GPIO2 bits plus one extra line, at ASIC2_GPIO_VPP_OFFSET, for the
 * flash Vpp/write-protect register of h3800. The line exists on every
 * board this driver binds to, but only the h3800 devicetree names offset 16;
 * the h39xx gates the Vpp of its NOR flash from a PXA GPIO.
 */
#define ASIC2_GPIO_NR			17
#define ASIC2_GPIO_VPP_OFFSET		16

enum {
	ASIC2_GATE_ADC,
	ASIC2_GATE_SPI,
	/* Before OWM and SD, which are parented on it and so need it registered first */
	ASIC2_GATE_EX1,
	ASIC2_GATE_OWM,
	ASIC2_GATE_PWM,
	ASIC2_GATE_UART_0,
	ASIC2_GATE_UART_1,
	/*
	 * The reference select gate of UART0, distinct from ASIC2_GATE_UART_0
	 * above, which is never enabled. _1 is added next to it for
	 * documentation, like ASIC2_GATE_UART_1, as it has no known consumer.
	 */
	ASIC2_GATE_SLOW_UART_0,
	ASIC2_GATE_SLOW_UART_1,
	/*
	 * Before SD, like EX1: asic2_clocks_register() parents
	 * ASIC2_GATE_SD on EX1 or EX2 depending on the board's SD tap.
	 */
	ASIC2_GATE_EX2,
	ASIC2_GATE_SD,
	ASIC2_NR_CLK_GATES,
};

struct asic2;

/*
 * .bit is the value written to turn the gate on, .mask the field it is
 * written into. For every single-bit gate the two are identical; SD is the
 * exception: a 3-bit rate selector whose "on" value picks a frequency and
 * whose "off" value is all zeroes, so clearing it needs the whole field.
 */
struct asic2_clk_gate {
	struct clk_hw hw;
	struct asic2 *asic;
	u32 bit;
	u32 mask;
	/*
	 * Set only on the gates that something asks a rate of: EX1, EX2, OWM
	 * and SD.
	 * Everything else leaves it 0 and falls back to the parent rate in
	 * asic2_clk_gate_recalc_rate().
	 */
	unsigned long rate;
};

/*
 * The audio clock tap selector, a clk_hw of its own and not one more entry
 * of gates[]: it needs a four way tap switch with a defined order, not the
 * single bit gate ops that every entry of that array shares. It is declared
 * here only because struct asic2 embeds one.
 */
struct asic2_audio_clk {
	struct clk_hw hw;
	struct asic2 *asic;
	/* ASIC2_CLOCK_AUDIO_1..4, or 0 before the first prepare or set_rate */
	u32 cur_bit;

	/*
	 * Consumer handles on the EX1 and EX2 gates, acquired once at
	 * registration. Tap switches go through clk_prepare_enable() on these
	 * and never call the gate ops directly, see asic2_audio_clk_set_rate().
	 */
	struct clk *ex1_clk;
	struct clk *ex2_clk;
};

/*
 * Where a hwirq lives: the register block, and the bit(s) within that
 * block's Type/Edge/Level/Clear-Flag/Enable registers. ASIC2_IRQ_KEY is
 * the one multi-bit entry: the 12 keypad bits of KPIO share one hwirq.
 */
struct asic2_irq_map {
	u32 block_base;
	u32 mask;
};

static const struct asic2_irq_map asic2_irq_map[ASIC2_NR_IRQS] = {
	[ASIC2_IRQ_KEY]		= { ASIC2_KPIO_BASE, ASIC2_KPIO_KEY_ALL },
	[ASIC2_IRQ_SPI]		= { ASIC2_KPIO_BASE, ASIC2_KPIO_SPI_INT },
	[ASIC2_IRQ_OWM]		= { ASIC2_KPIO_BASE, ASIC2_KPIO_OWM_INT },
	[ASIC2_IRQ_ADC]		= { ASIC2_KPIO_BASE, ASIC2_KPIO_ADC_INT },
	[ASIC2_IRQ_UART_0]	= { ASIC2_KPIO_BASE, ASIC2_KPIO_UART_0_INT },
	[ASIC2_IRQ_UART_1]	= { ASIC2_KPIO_BASE, ASIC2_KPIO_UART_1_INT },
	[ASIC2_IRQ_TIMER_0]	= { ASIC2_KPIO_BASE, ASIC2_KPIO_TIMER_0_INT },
	[ASIC2_IRQ_TIMER_1]	= { ASIC2_KPIO_BASE, ASIC2_KPIO_TIMER_1_INT },
	[ASIC2_IRQ_TIMER_2]	= { ASIC2_KPIO_BASE, ASIC2_KPIO_TIMER_2_INT },
	[ASIC2_IRQ_PEN]		= { ASIC2_GPIO_BASE, ASIC2_GPIO2_PEN_IRQ },
	[ASIC2_IRQ_SD_DETECT]	= { ASIC2_GPIO_BASE, ASIC2_GPIO2_SD_DETECT },
	[ASIC2_IRQ_EAR_IN]	= { ASIC2_GPIO_BASE, ASIC2_GPIO2_EAR_IN_N },
	[ASIC2_IRQ_USB_DETECT]	= { ASIC2_GPIO_BASE, ASIC2_GPIO2_USB_DETECT_N },
	[ASIC2_IRQ_SD_CON_SLT]	= { ASIC2_GPIO_BASE, ASIC2_GPIO2_SD_CON_SLT },
};

/*
 * The union of asic2_irq_map[]'s entries per register block: every flag bit
 * the domain covers, and so every bit the demux may treat as pending, mask
 * or acknowledge. Other bits belong to no hwirq and are never touched.
 */
#define ASIC2_KPIO_IRQ_ALL	(ASIC2_KPIO_KEY_ALL | ASIC2_KPIO_SPI_INT | \
				 ASIC2_KPIO_OWM_INT | ASIC2_KPIO_ADC_INT | \
				 ASIC2_KPIO_UART_0_INT | ASIC2_KPIO_UART_1_INT | \
				 ASIC2_KPIO_TIMER_0_INT | ASIC2_KPIO_TIMER_1_INT | \
				 ASIC2_KPIO_TIMER_2_INT)
#define ASIC2_GPIO2_IRQ_ALL	(ASIC2_GPIO2_PEN_IRQ | ASIC2_GPIO2_SD_DETECT | \
				 ASIC2_GPIO2_EAR_IN_N | ASIC2_GPIO2_USB_DETECT_N | \
				 ASIC2_GPIO2_SD_CON_SLT)

/* GPIO2 offset (0-15) to hwirq, for the five interrupt-capable lines only */
static int asic2_gpio_offset_to_hwirq(unsigned int offset)
{
	switch (offset) {
	case 5:  return ASIC2_IRQ_PEN;
	case 6:  return ASIC2_IRQ_SD_DETECT;
	case 7:  return ASIC2_IRQ_EAR_IN;
	case 10: return ASIC2_IRQ_USB_DETECT;
	case 11: return ASIC2_IRQ_SD_CON_SLT;
	default: return -ENXIO;
	}
}

struct asic2 {
	struct device *dev;
	void __iomem *regs;
	int irq;

	/* Guards every register read-modify-write below, including the
	 * KPIO enable shadow -- the IRQ chip callbacks and the chained
	 * handler both take it.
	 */
	raw_spinlock_t lock;

	/*
	 * Shadow of KPIO's InterruptEnable, which is write-only in practice:
	 * mask/unmask of a KPIO hwirq (0-8) uses this instead of reading the
	 * register. GPIO2's InterruptEnable can be read normally.
	 */
	u32 kpio_int_enable_shadow;

	/* Bitmask over hwirq (ASIC2_NR_IRQS is 16, fits comfortably) of
	 * every hwirq currently emulating IRQ_TYPE_EDGE_BOTH -- see
	 * asic2_irq_set_type()/asic2_irq_flip_edge(). Mirrors asic3.c's own
	 * irq_bothedge[], flat rather than per-bank since ASIC2's whole IRQ
	 * space already is (one flat ASIC2_NR_IRQS window, not banked).
	 */
	u32 irq_bothedge;

	/*
	 * Flag bits the storm backstop has masked, per block, in register bit
	 * positions. The drain loop and the late-assert recheck ignore these
	 * bits: whether a flag still latches with its enable bit clear is not
	 * established, and a masked stuck source must not hold the loop at its
	 * bound on every later entry. Written only under @lock; cleared by
	 * asic2_irq_unmask() before the hardware unmask.
	 */
	u32 kpio_storm_masked;
	u32 gpio2_storm_masked;

	/* The UART0 cell exists and holds the INTR gate of UART0 open */
	bool uart0_gate_open;

	struct irq_domain *domain;
	struct gpio_chip gc;

	/* Last value stored to ASIC2_FLASH_WP_VPP_ON, which is not read back */
	bool vpp_on;

	struct asic2_clk_gate gates[ASIC2_NR_CLK_GATES];

	/*
	 * The audio clock tap selector, not part of gates[]: it needs a
	 * four way tap switch, not the uniform single bit gate ops.
	 */
	struct asic2_audio_clk audio_clk;

	/* Handed to the "asic2-adc" cell as platform_data -- see
	 * asic2_touch_gpios_register()'s own comment.
	 */
	struct asic2_adc_touch_pdata touch_gpios;
};

static inline u32 asic2_read(struct asic2 *asic, u32 reg)
{
	return readl_relaxed(asic->regs + reg);
}

static inline void asic2_write(struct asic2 *asic, u32 reg, u32 val)
{
	writel_relaxed(val, asic->regs + reg);
}

static void asic2_rmw(struct asic2 *asic, u32 reg, u32 mask, u32 bits)
{
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&asic->lock, flags);
	val = asic2_read(asic, reg);
	val = (val & ~mask) | bits;
	asic2_write(asic, reg, val);
	raw_spin_unlock_irqrestore(&asic->lock, flags);
}

/*
 * The cell drivers map the same register window themselves, so a
 * read-modify-write of a register this core also modifies (KPIO's
 * direction, interrupt type and interrupt level registers share bits with
 * the peripheral-interrupt sources this core owns) would race the
 * read-modify-writes above. Cells that must change such a register go
 * through here, under the same lock, and change only the bits they own.
 * @asic2_dev is the cell's parent (the ASIC2 platform device), @reg is
 * relative to the start of the whole window.
 */
void asic2_update_bits(struct device *asic2_dev, u32 reg, u32 mask, u32 bits)
{
	asic2_rmw(dev_get_drvdata(asic2_dev), reg, mask, bits);
}
EXPORT_SYMBOL_GPL(asic2_update_bits);

/* ---------------------------------------------------------------------
 * GPIO chip: GPIO2 bank only, 16 lines, flat offset 0-15.
 * ---------------------------------------------------------------------
 */

static int asic2_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct asic2 *asic = gpiochip_get_data(gc);

	if (offset == ASIC2_GPIO_VPP_OFFSET)
		return asic->vpp_on;

	return !!(asic2_read(asic, ASIC2_GPIO_BASE + ASIC2_REG_DATA) & BIT(offset));
}

static int asic2_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct asic2 *asic = gpiochip_get_data(gc);

	/*
	 * A whole-register store of 0 or 1, not a bit in a register that
	 * other lines share, so it needs no locked read-modify-write. The
	 * only writer is this function, so the line is read back from the
	 * last value stored instead of from the register.
	 */
	if (offset == ASIC2_GPIO_VPP_OFFSET) {
		asic->vpp_on = !!value;
		asic2_write(asic, ASIC2_FLASH_WP_VPP_ON, !!value);
		return 0;
	}

	asic2_rmw(asic, ASIC2_GPIO_BASE + ASIC2_REG_DATA, BIT(offset),
		  value ? BIT(offset) : 0);

	return 0;
}

static int asic2_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct asic2 *asic = gpiochip_get_data(gc);
	u32 dir;

	/* A dedicated control register with no Direction bit, always output */
	if (offset == ASIC2_GPIO_VPP_OFFSET)
		return GPIO_LINE_DIRECTION_OUT;

	dir = asic2_read(asic, ASIC2_GPIO_BASE + ASIC2_REG_DIRECTION);

	/* The register has 1 for input and 0 for output */
	return (dir & BIT(offset)) ? GPIO_LINE_DIRECTION_IN : GPIO_LINE_DIRECTION_OUT;
}

static int asic2_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct asic2 *asic = gpiochip_get_data(gc);

	/* The register cannot be an input, see asic2_gpio_get_direction() */
	if (offset == ASIC2_GPIO_VPP_OFFSET)
		return -EINVAL;

	asic2_rmw(asic, ASIC2_GPIO_BASE + ASIC2_REG_DIRECTION, BIT(offset), BIT(offset));

	return 0;
}

static int asic2_gpio_direction_output(struct gpio_chip *gc, unsigned int offset,
				       int value)
{
	struct asic2 *asic = gpiochip_get_data(gc);

	/* Already an output, and bit 16 of the Direction register is no line */
	if (offset == ASIC2_GPIO_VPP_OFFSET)
		return asic2_gpio_set(gc, offset, value);

	/* Set the level before switching direction, to avoid a glitch */
	asic2_gpio_set(gc, offset, value);
	asic2_rmw(asic, ASIC2_GPIO_BASE + ASIC2_REG_DIRECTION, BIT(offset), 0);

	return 0;
}

static int asic2_gpio_to_irq(struct gpio_chip *gc, unsigned int offset)
{
	struct asic2 *asic = gpiochip_get_data(gc);
	int hwirq = asic2_gpio_offset_to_hwirq(offset);

	if (hwirq < 0)
		return hwirq;

	/*
	 * irq_create_mapping(), not irq_find_mapping(): nothing pre-creates
	 * the mapping, and 0 would be taken as "no IRQ".
	 */
	return irq_create_mapping(asic->domain, hwirq);
}

static int asic2_gpio_register(struct asic2 *asic)
{
	asic->gc.label = "asic2";
	asic->gc.parent = asic->dev;
	asic->gc.owner = THIS_MODULE;
	asic->gc.get_direction = asic2_gpio_get_direction;
	asic->gc.direction_input = asic2_gpio_direction_input;
	asic->gc.direction_output = asic2_gpio_direction_output;
	asic->gc.get = asic2_gpio_get;
	asic->gc.set = asic2_gpio_set;
	asic->gc.to_irq = asic2_gpio_to_irq;
	asic->gc.base = -1;
	asic->gc.ngpio = ASIC2_GPIO_NR;
	asic->gc.can_sleep = false;

	return devm_gpiochip_add_data(asic->dev, &asic->gc, asic);
}

static void asic2_touch_gpio_free(void *desc)
{
	gpiochip_free_own_desc(desc);
}

/*
 * Each line is released through devm, so that a later probe failure or an
 * unbind frees it before devm_gpiochip_add_data() removes the chip.
 */
static struct gpio_desc *asic2_touch_gpio_request(struct asic2 *asic,
						  unsigned int hwnum,
						  const char *label,
						  enum gpiod_flags flags)
{
	struct gpio_desc *desc;
	int ret;

	desc = gpiochip_request_own_desc(&asic->gc, hwnum, label,
					 GPIO_LOOKUP_FLAGS_DEFAULT, flags);
	if (IS_ERR(desc))
		return desc;

	ret = devm_add_action_or_reset(asic->dev, asic2_touch_gpio_free, desc);
	if (ret)
		return ERR_PTR(ret);

	return desc;
}

/*
 * The 4 touch-plate lines (GPIO2 offsets 0-3) and the pen-contact line
 * (offset 5) are requested here, by the gpio_chip's own driver, through
 * gpiochip_request_own_desc(), rather than by asic2-adc.c: that cell has no
 * of_node and no gpiod_lookup_table exists for GPIO2, so a gpiod_get() from
 * asic2-adc.c would have nothing to resolve against. The descriptors are
 * ordinary ones backed by this gpio_chip, so asic2-adc.c's
 * gpiod_set_value() calls still serialize through the same raw spinlock as
 * every other GPIO2 access in this file. A second mapping of the GPIO2 data
 * register in asic2-adc.c would have to read-modify-write the plate bits
 * without disturbing the unrelated bits of that register, unsynchronized
 * with this driver.
 *
 * The plate lines start as outputs driven low, an inert starting point
 * until asic2-adc.c configures the plates. The pen line is an input used
 * for the level poll at the end of a sweep; its falling-edge interrupt is
 * configured separately, through ASIC2_IRQ_PEN.
 */
static int asic2_touch_gpios_register(struct asic2 *asic)
{
	struct asic2_adc_touch_pdata *tp = &asic->touch_gpios;

	tp->gpio_y1_n = asic2_touch_gpio_request(asic, 0, "touch-y1-n",
						 GPIOD_OUT_LOW);
	if (IS_ERR(tp->gpio_y1_n))
		return PTR_ERR(tp->gpio_y1_n);

	tp->gpio_x0 = asic2_touch_gpio_request(asic, 1, "touch-x0",
					       GPIOD_OUT_LOW);
	if (IS_ERR(tp->gpio_x0))
		return PTR_ERR(tp->gpio_x0);

	tp->gpio_y0 = asic2_touch_gpio_request(asic, 2, "touch-y0",
					       GPIOD_OUT_LOW);
	if (IS_ERR(tp->gpio_y0))
		return PTR_ERR(tp->gpio_y0);

	tp->gpio_x1_n = asic2_touch_gpio_request(asic, 3, "touch-x1-n",
						 GPIOD_OUT_LOW);
	if (IS_ERR(tp->gpio_x1_n))
		return PTR_ERR(tp->gpio_x1_n);

	tp->gpio_pen = asic2_touch_gpio_request(asic, 5, "touch-pen", GPIOD_IN);
	if (IS_ERR(tp->gpio_pen))
		return PTR_ERR(tp->gpio_pen);

	return 0;
}

/* ---------------------------------------------------------------------
 * IRQ chip + domain: one flat ASIC2_NR_IRQS-hwirq window, KPIO (0-8)
 * and GPIO2 (9-13) sharing an identical per-block register layout, see
 * asic2_irq_map[] above.
 * ---------------------------------------------------------------------
 */

static void asic2_irq_ack(struct irq_data *d)
{
	struct asic2 *asic = irq_data_get_irq_chip_data(d);
	const struct asic2_irq_map *m = &asic2_irq_map[irqd_to_hwirq(d)];

	/*
	 * Write-1-to-clear: writing the interrupt's own bit to InterruptClear
	 * acknowledges it, as on the sibling companion ASICs. The register
	 * documentation is inconsistent about the polarity.
	 */
	asic2_write(asic, m->block_base + ASIC2_REG_INT_CLEAR, m->mask);
}

static void asic2_irq_mask(struct irq_data *d)
{
	struct asic2 *asic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);
	const struct asic2_irq_map *m = &asic2_irq_map[hwirq];
	unsigned long flags;

	if (m->block_base == ASIC2_KPIO_BASE) {
		/* Shadow only: KPIO's InterruptEnable is never read back */
		raw_spin_lock_irqsave(&asic->lock, flags);
		asic->kpio_int_enable_shadow &= ~m->mask;
		asic2_write(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_ENABLE,
			    asic->kpio_int_enable_shadow);
		raw_spin_unlock_irqrestore(&asic->lock, flags);
	} else {
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_ENABLE, m->mask, 0);
	}
}

static void asic2_irq_unmask(struct irq_data *d)
{
	struct asic2 *asic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);
	const struct asic2_irq_map *m = &asic2_irq_map[hwirq];
	unsigned long flags;

	/*
	 * Every unmask also re-arms a source the storm backstop masked,
	 * clearing its storm_masked bit before the hardware unmask so the
	 * handler sees it again the moment it can fire: request_irq() after
	 * free_irq(), enable_irq() after a masking disable and a oneshot
	 * thread's final unmask undo a storm mask exactly as they undo any
	 * other.
	 */
	if (m->block_base == ASIC2_KPIO_BASE) {
		raw_spin_lock_irqsave(&asic->lock, flags);
		WRITE_ONCE(asic->kpio_storm_masked,
			   asic->kpio_storm_masked & ~m->mask);
		asic->kpio_int_enable_shadow |= m->mask;
		asic2_write(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_ENABLE,
			    asic->kpio_int_enable_shadow);
		raw_spin_unlock_irqrestore(&asic->lock, flags);
	} else {
		raw_spin_lock_irqsave(&asic->lock, flags);
		WRITE_ONCE(asic->gpio2_storm_masked,
			   asic->gpio2_storm_masked & ~m->mask);
		raw_spin_unlock_irqrestore(&asic->lock, flags);

		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_ENABLE, m->mask, m->mask);
	}
}

/*
 * ASIC2_IRQ_KEY's mask spans all 12 KPIO keypad bits, so one trigger type
 * applies to the whole group. A keypad cell that needs per-key polarity
 * re-arms it from outside this generic chip.
 *
 * The trigger registers only select edge versus level per block and rising
 * versus falling edge, so IRQ_TYPE_EDGE_BOTH has no hardware encoding. It is
 * emulated like asic3 does: arm the edge opposite the pin's current level,
 * and flip the edge after each interrupt so the next one catches the
 * opposite transition.
 */
static void asic2_irq_flip_edge(struct asic2 *asic, u32 block_base, u32 mask)
{
	unsigned long flags;
	u32 edge;

	raw_spin_lock_irqsave(&asic->lock, flags);
	edge = asic2_read(asic, block_base + ASIC2_REG_INT_EDGE);
	edge ^= mask;
	asic2_write(asic, block_base + ASIC2_REG_INT_EDGE, edge);
	raw_spin_unlock_irqrestore(&asic->lock, flags);
}

static int asic2_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct asic2 *asic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);
	const struct asic2_irq_map *m = &asic2_irq_map[hwirq];
	unsigned long flags;

	raw_spin_lock_irqsave(&asic->lock, flags);
	asic->irq_bothedge &= ~BIT(hwirq);
	raw_spin_unlock_irqrestore(&asic->lock, flags);

	switch (type) {
	case IRQ_TYPE_EDGE_RISING:
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_EDGE, m->mask, m->mask);
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_TYPE, m->mask, m->mask);
		irq_set_handler_locked(d, handle_edge_irq);
		return 0;
	case IRQ_TYPE_EDGE_FALLING:
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_EDGE, m->mask, 0);
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_TYPE, m->mask, m->mask);
		irq_set_handler_locked(d, handle_edge_irq);
		return 0;
	case IRQ_TYPE_EDGE_BOTH:
		/*
		 * No native both-edge trigger (see the header comment
		 * above). Arm the edge opposite the pin's *current* level
		 * -- read straight off the block's Data register, same
		 * register asic2_gpio_get() reads for GPIO2 -- and flip
		 * ASIC2_REG_INT_EDGE again after each interrupt
		 * (asic2_irq_flip_edge(), called from asic2_irq_handler())
		 * so the next one catches the opposite transition.
		 */
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_TYPE, m->mask, m->mask);
		if (asic2_read(asic, m->block_base + ASIC2_REG_DATA) & m->mask)
			asic2_rmw(asic, m->block_base + ASIC2_REG_INT_EDGE, m->mask, 0);
		else
			asic2_rmw(asic, m->block_base + ASIC2_REG_INT_EDGE, m->mask, m->mask);
		raw_spin_lock_irqsave(&asic->lock, flags);
		asic->irq_bothedge |= BIT(hwirq);
		raw_spin_unlock_irqrestore(&asic->lock, flags);
		irq_set_handler_locked(d, handle_edge_irq);
		return 0;
	case IRQ_TYPE_LEVEL_HIGH:
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_LEVEL, m->mask, m->mask);
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_TYPE, m->mask, 0);
		irq_set_handler_locked(d, handle_level_irq);
		return 0;
	case IRQ_TYPE_LEVEL_LOW:
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_LEVEL, m->mask, 0);
		asic2_rmw(asic, m->block_base + ASIC2_REG_INT_TYPE, m->mask, 0);
		irq_set_handler_locked(d, handle_level_irq);
		return 0;
	default:
		return -EINVAL;
	}
}

/*
 * ASIC2 has no wake-configuration register of its own: any enabled,
 * unmasked source that fires in sleep pulls ASIC2_INT. Arming a hwirq for
 * wakeup therefore means arming the chained parent, which irq_set_irq_wake()
 * refcounts so that several children arming and disarming independently
 * balance out.
 */
static int asic2_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct asic2 *asic = irq_data_get_irq_chip_data(d);

	return irq_set_irq_wake(asic->irq, on);
}

static struct irq_chip asic2_irq_chip = {
	.name		= "asic2",
	.irq_ack	= asic2_irq_ack,
	.irq_mask	= asic2_irq_mask,
	.irq_unmask	= asic2_irq_unmask,
	.irq_set_type	= asic2_irq_set_type,
	.irq_set_wake	= asic2_irq_set_wake,
	/*
	 * With no per-source wake register every unmasked source pulls
	 * ASIC2_INT, so mask the non-wake sources at suspend and leave the
	 * one flagged for wakeup asserting.
	 */
	.flags		= IRQCHIP_MASK_ON_SUSPEND,
};

static int asic2_irq_domain_map(struct irq_domain *d, unsigned int virq,
				irq_hw_number_t hwirq)
{
	irq_set_chip_and_handler(virq, &asic2_irq_chip, handle_level_irq);
	irq_set_chip_data(virq, d->host_data);
	irq_set_probe(virq);

	return 0;
}

static void asic2_irq_domain_unmap(struct irq_domain *d, unsigned int virq)
{
	irq_set_chip_and_handler(virq, NULL, NULL);
	irq_set_chip_data(virq, NULL);
}

static const struct irq_domain_ops asic2_irq_domain_ops = {
	.map	= asic2_irq_domain_map,
	.unmap	= asic2_irq_domain_unmap,
	.xlate	= irq_domain_xlate_onetwocell,
};

/* Both blocks' pending words, narrowed to the bits this domain owns. */
static void asic2_irq_read_pending(struct asic2 *asic, u32 *kpio_flag, u32 *gpio_flag)
{
	*kpio_flag = asic2_read(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_FLAG) &
		     ASIC2_KPIO_IRQ_ALL;
	*gpio_flag = asic2_read(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_FLAG) &
		     ASIC2_GPIO2_IRQ_ALL;
}

/*
 * Like asic2_irq_read_pending(), but narrowed again to the sources that are
 * still enabled, so that the late-assert recheck in asic2_irq_handler()
 * never re-enters on a bit the storm guard has just masked. KPIO's
 * InterruptEnable cannot be read back, so its enable state comes from the
 * shadow.
 */
static bool asic2_irq_pending_enabled(struct asic2 *asic, u32 *kpio_flag,
				      u32 *gpio_flag)
{
	unsigned long flags;
	u32 kpio_enable;

	asic2_irq_read_pending(asic, kpio_flag, gpio_flag);

	raw_spin_lock_irqsave(&asic->lock, flags);
	kpio_enable = asic->kpio_int_enable_shadow;
	raw_spin_unlock_irqrestore(&asic->lock, flags);

	*kpio_flag &= kpio_enable & ~READ_ONCE(asic->kpio_storm_masked);
	*gpio_flag &= asic2_read(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_ENABLE) &
		      ~READ_ONCE(asic->gpio2_storm_masked);

	return *kpio_flag || *gpio_flag;
}

/*
 * The drain loop's view: every pending bit except the ones the storm
 * backstop has masked.
 */
static void asic2_irq_read_live(struct asic2 *asic, u32 *kpio_flag, u32 *gpio_flag)
{
	asic2_irq_read_pending(asic, kpio_flag, gpio_flag);

	*kpio_flag &= ~READ_ONCE(asic->kpio_storm_masked);
	*gpio_flag &= ~READ_ONCE(asic->gpio2_storm_masked);
}

/*
 * One demux pass over a pair of already-read pending words: dispatch every
 * mapped hwirq found set. Shared by the chained handler and the resume
 * drain so that the emulated both-edge re-arm cannot be forgotten in one of
 * them. @from_process selects generic_handle_domain_irq_safe() for callers
 * outside hardirq context.
 */
static void asic2_irq_dispatch(struct asic2 *asic, u32 kpio_flag,
			       u32 gpio_flag, bool from_process)
{
	unsigned int hwirq;

	for (hwirq = 0; hwirq < ASIC2_NR_IRQS; hwirq++) {
		const struct asic2_irq_map *m = &asic2_irq_map[hwirq];
		u32 flag = m->block_base == ASIC2_KPIO_BASE ? kpio_flag : gpio_flag;

		if (!(flag & m->mask))
			continue;

		if (from_process)
			generic_handle_domain_irq_safe(asic->domain, hwirq);
		else
			generic_handle_domain_irq(asic->domain, hwirq);

		if (asic->irq_bothedge & BIT(hwirq))
			asic2_irq_flip_edge(asic, m->block_base, m->mask);
	}
}

/* Count one drain pass: every hwirq pending in it scores one. */
static void asic2_irq_count(u16 *cnt, u32 kpio_flag, u32 gpio_flag)
{
	unsigned int hwirq;

	for (hwirq = 0; hwirq < ASIC2_NR_IRQS; hwirq++) {
		const struct asic2_irq_map *m = &asic2_irq_map[hwirq];
		u32 flag = m->block_base == ASIC2_KPIO_BASE ? kpio_flag : gpio_flag;

		if (flag & m->mask)
			cnt[hwirq]++;
	}
}

/*
 * One drain round in asic2_irq_handler() hit ASIC2_MAX_IRQ_LOOPS with
 * something still pending. @cnt holds, per hwirq, the number of that
 * round's passes it was pending in. Returns true when it masked a
 * persistent set, in which case the caller runs one more round with @final
 * set.
 *
 * The parent is a PXA GPIO interrupt, which is edge-only, and ASIC2_INT
 * stays asserted while any enabled source is pending. Returning with a
 * source still asserted would mean no further edge ever arrives and the
 * whole domain is lost silently, so mask and acknowledge. Never a whole
 * block, so that unrelated working sources keep running. Masking the
 * union of everything seen in the round has the same flaw on a smaller
 * scale: a source that fired once inside the window is retired along with
 * the stuck one, and its consumer never hears from it again. On h3800 a
 * stuck UART0 took the ADC conversion-complete interrupt with it, and
 * every later conversion timed out. So only the sources pending in at
 * least ASIC2_STORM_PERSIST_PASSES of the round's passes are masked.
 * Counts, not the intersection of the per-pass sets: two sources that
 * alternate pass by pass have an empty intersection although both storm,
 * and counted they score half the bound each. The union is the fallback,
 * used when no source reaches the threshold or when the round after a
 * persistent-set mask hits the bound too (@final): something is still
 * stuck, and returning with ASIC2_INT asserted would retire the whole
 * domain.
 *
 * Whether ASIC2_REG_INT_FLAG latches independently of ASIC2_REG_INT_ENABLE
 * is not established (the header documents it only as "R: pending
 * status"), so a masked source may keep showing in the flag register;
 * storm_masked removes it from the drain loop's view either way, and
 * asic2_irq_unmask() puts it back.
 *
 * KPIO's InterruptEnable is write-only, so it is masked through its shadow;
 * GPIO2's can be read and is updated with a read-modify-write. Both happen
 * under asic->lock (the handler holds no lock here), in the same hold that
 * records the bits in storm_masked: hardware mask first, then the bit, the
 * reverse of asic2_irq_unmask(). Each masked source is acked after its
 * mask, before the round ends and so before chained_irq_exit() re-arms the
 * edge-only parent.
 */
static bool asic2_irq_overrun(struct asic2 *asic, const u16 *cnt, bool final)
{
	unsigned int hwirq, p_min = UINT_MAX, all_min = UINT_MAX, rest_max = 0;
	u32 kpio_seen = 0, gpio_seen = 0, kpio_mask = 0, gpio_mask = 0;
	unsigned long flags;
	bool fallback;
	u32 en;

	for (hwirq = 0; hwirq < ASIC2_NR_IRQS; hwirq++) {
		const struct asic2_irq_map *m = &asic2_irq_map[hwirq];
		bool kpio = m->block_base == ASIC2_KPIO_BASE;

		if (!cnt[hwirq])
			continue;

		if (kpio)
			kpio_seen |= m->mask;
		else
			gpio_seen |= m->mask;
		all_min = min_t(unsigned int, all_min, cnt[hwirq]);

		if (!final && cnt[hwirq] >= ASIC2_STORM_PERSIST_PASSES) {
			if (kpio)
				kpio_mask |= m->mask;
			else
				gpio_mask |= m->mask;
			p_min = min_t(unsigned int, p_min, cnt[hwirq]);
		} else {
			rest_max = max_t(unsigned int, rest_max, cnt[hwirq]);
		}
	}

	fallback = !kpio_mask && !gpio_mask;
	if (fallback) {
		kpio_mask = kpio_seen;
		gpio_mask = gpio_seen;
		p_min = all_min;
		rest_max = 0;
	}

	raw_spin_lock_irqsave(&asic->lock, flags);
	if (kpio_mask) {
		asic->kpio_int_enable_shadow &= ~kpio_mask;
		asic2_write(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_ENABLE,
			    asic->kpio_int_enable_shadow);
		WRITE_ONCE(asic->kpio_storm_masked,
			   asic->kpio_storm_masked | kpio_mask);
	}
	if (gpio_mask) {
		en = asic2_read(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_ENABLE);
		asic2_write(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_ENABLE,
			    en & ~gpio_mask);
		WRITE_ONCE(asic->gpio2_storm_masked,
			   asic->gpio2_storm_masked | gpio_mask);
	}
	raw_spin_unlock_irqrestore(&asic->lock, flags);

	if (kpio_mask)
		asic2_write(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_CLEAR, kpio_mask);
	if (gpio_mask)
		asic2_write(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_CLEAR, gpio_mask);

	dev_err_ratelimited(asic->dev,
			    "interrupt storm after %u passes: masking KPIO %#x GPIO2 %#x, sparing KPIO %#x GPIO2 %#x; counts masked>=%u spared<=%u%s\n",
			    ASIC2_MAX_IRQ_LOOPS, kpio_mask, gpio_mask,
			    kpio_seen & ~kpio_mask, gpio_seen & ~gpio_mask,
			    p_min, rest_max, fallback ? " [fallback]" : "");

	return !fallback;
}

/*
 * One bounded drain round. Returns true only when it hit the bound and
 * masked a persistent set, i.e. when one more round should run.
 */
static bool asic2_irq_drain_round(struct asic2 *asic, bool final)
{
	u16 cnt[ASIC2_NR_IRQS] = { };
	unsigned int loops;
	u32 kpio_flag, gpio_flag;

	for (loops = 0; loops < ASIC2_MAX_IRQ_LOOPS; loops++) {
		asic2_irq_read_live(asic, &kpio_flag, &gpio_flag);

		if (!kpio_flag && !gpio_flag)
			break;

		asic2_irq_count(cnt, kpio_flag, gpio_flag);
		asic2_irq_dispatch(asic, kpio_flag, gpio_flag, false);
	}

	if (likely(loops < ASIC2_MAX_IRQ_LOOPS))
		return false;

	return asic2_irq_overrun(asic, cnt, final);
}

static void asic2_irq_handler(struct irq_desc *desc)
{
	struct asic2 *asic = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned int recheck;
	u32 kpio_flag, gpio_flag;

	for (recheck = 0; recheck < ASIC2_MAX_IRQ_RECHECKS; recheck++) {
		chained_irq_enter(chip, desc);

		/*
		 * At most two rounds: the second runs only after the first
		 * masked a persistent set, to drain whatever the masked
		 * storm was hiding, and normally finds nothing pending.
		 */
		if (asic2_irq_drain_round(asic, false))
			asic2_irq_drain_round(asic, true);

		chained_irq_exit(chip, desc);

		/*
		 * chained_irq_exit() re-enables edge detection on the parent
		 * GPIO, which chained_irq_enter() cleared. A source that
		 * asserted after the last all-zero flag read and before that
		 * re-enable raises ASIC2_INT with no edge detector armed, and
		 * as the parent is edge-only and the line stays asserted, no
		 * later edge arrives and the whole domain is lost silently.
		 * Look again and, if something is already pending, go round
		 * once more.
		 */
		if (!asic2_irq_pending_enabled(asic, &kpio_flag, &gpio_flag))
			return;

		dev_warn_ratelimited(asic->dev,
				     "late assert: KPIO %#x GPIO2 %#x pending after chained_irq_exit(), re-draining (%u/%u)\n",
				     kpio_flag, gpio_flag, recheck + 1,
				     ASIC2_MAX_IRQ_RECHECKS);
	}

	/*
	 * Still pending after the last retry. Only report it: which source to
	 * retire is the storm guard's decision, and this path has no evidence
	 * to make it.
	 */
	dev_err_ratelimited(asic->dev,
			    "late asserts persisted past %u rechecks, ASIC2_INT may be stuck\n",
			    ASIC2_MAX_IRQ_RECHECKS);
}

/*
 * Put the 12 keypad bits of the KPIO block into a known state at probe time,
 * instead of leaving them at the reset default until a consumer sets a
 * trigger type: inputs, level triggered, with the level armed opposite to
 * each pin's current one so that no interrupt is pending before anything
 * listens. A later irq_set_type() on ASIC2_IRQ_KEY reprograms these bits
 * anyway. The Alternate register is left alone, as its bits are not
 * documented.
 */
static void asic2_kpio_keypad_baseline_init(struct asic2 *asic)
{
	u32 data;

	/* Direction is 1 = input; the other KPIO bits belong to other blocks */
	asic2_rmw(asic, ASIC2_KPIO_BASE + ASIC2_REG_DIRECTION, ASIC2_KPIO_KEY_ALL,
		  ASIC2_KPIO_KEY_ALL);

	/* Level-triggered (INT_TYPE bit clear), not edge. */
	asic2_rmw(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_TYPE, ASIC2_KPIO_KEY_ALL, 0);

	data = asic2_read(asic, ASIC2_KPIO_BASE + ASIC2_REG_DATA);
	asic2_rmw(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_LEVEL, ASIC2_KPIO_KEY_ALL,
		  ~data & ASIC2_KPIO_KEY_ALL);
}

static void asic2_irq_teardown(void *data)
{
	struct asic2 *asic = data;

	irq_set_chained_handler_and_data(asic->irq, NULL, NULL);
}

static int asic2_irq_init(struct asic2 *asic)
{
	unsigned int trigger;
	const struct irq_domain_info info = {
		.fwnode		= dev_fwnode(asic->dev),
		.size		= ASIC2_NR_IRQS,
		.hwirq_max	= ASIC2_NR_IRQS,
		.ops		= &asic2_irq_domain_ops,
		.host_data	= asic,
	};

	/* Mask everything before the chained handler can ever fire.
	 * KPIO via the shadow (already zeroed by devm_kzalloc), GPIO2
	 * via a direct register write.
	 */
	asic2_write(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_ENABLE, 0);
	asic2_write(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_ENABLE, 0);
	asic2_write(asic, ASIC2_KPIO_BASE + ASIC2_REG_INT_CLEAR, 0xffffffff);
	asic2_write(asic, ASIC2_GPIO_BASE + ASIC2_REG_INT_CLEAR, 0xffffffff);

	asic2_kpio_keypad_baseline_init(asic);

	asic->domain = devm_irq_domain_instantiate(asic->dev, &info);
	if (IS_ERR(asic->domain))
		return PTR_ERR(asic->domain);

	/*
	 * The upstream line is rising-edge on the hardware. Use the trigger
	 * type supplied by firmware when there is one, and fall back to
	 * rising edge when the line carries none.
	 */
	trigger = irq_get_trigger_type(asic->irq);
	if (trigger == IRQ_TYPE_NONE)
		trigger = IRQ_TYPE_EDGE_RISING;
	irq_set_irq_type(asic->irq, trigger);
	irq_set_chained_handler_and_data(asic->irq, asic2_irq_handler, asic);

	/*
	 * The chained handler dereferences devres-managed memory, the
	 * mapping and the IRQ domain, so unhook it from a devres action
	 * registered after them: devres unwinds in reverse order and the
	 * handler is gone before they are released, on probe failure and on
	 * unbind alike.
	 */
	return devm_add_action_or_reset(asic->dev, asic2_irq_teardown, asic);
}

/* ---------------------------------------------------------------------
 * Clocks (CCF): one gate per Enable-register bit a cell could need. EX0
 * is not one of them; see the header comment.
 * ---------------------------------------------------------------------
 */

static int asic2_clk_gate_enable(struct clk_hw *hw)
{
	struct asic2_clk_gate *gate = container_of(hw, struct asic2_clk_gate, hw);

	asic2_rmw(gate->asic, ASIC2_CLOCK_BASE + ASIC2_CLOCK_ENABLE, gate->mask, gate->bit);

	return 0;
}

static void asic2_clk_gate_disable(struct clk_hw *hw)
{
	struct asic2_clk_gate *gate = container_of(hw, struct asic2_clk_gate, hw);

	asic2_rmw(gate->asic, ASIC2_CLOCK_BASE + ASIC2_CLOCK_ENABLE, gate->mask, 0);
}

static int asic2_clk_gate_is_enabled(struct clk_hw *hw)
{
	struct asic2_clk_gate *gate = container_of(hw, struct asic2_clk_gate, hw);

	return (asic2_read(gate->asic, ASIC2_CLOCK_BASE + ASIC2_CLOCK_ENABLE) &
		gate->mask) == gate->bit;
}

/*
 * The rate of a gate is its own .rate when it has one (EX1 and EX2 the
 * crystals, OWM the one divided output with a consumer, and SD the rate of
 * the selected tap, which is not that of its crystal) and otherwise whatever
 * the parent reports. ADC, SPI and PWM have neither a parent nor a rate and
 * report 0, "unknown", which is correct for a bare gate that nothing
 * queries.
 */
static unsigned long asic2_clk_gate_recalc_rate(struct clk_hw *hw, unsigned long parent_rate)
{
	struct asic2_clk_gate *gate = container_of(hw, struct asic2_clk_gate, hw);

	return gate->rate ? gate->rate : parent_rate;
}

static const struct clk_ops asic2_clk_gate_ops = {
	.enable		= asic2_clk_gate_enable,
	.disable	= asic2_clk_gate_disable,
	.is_enabled	= asic2_clk_gate_is_enabled,
	.recalc_rate	= asic2_clk_gate_recalc_rate,
};

/*
 * .mask defaults to .bit at registration time when left 0.
 *
 * SD is not critical: on the h39xx the card clock of the ASIC3 SD host is
 * sourced from this chip, so the host has to claim the gate itself and
 * nothing keeps the SD clock, and through its parent the crystal of the
 * selected tap (EX1 on h39xx, EX2 on h38xx), running while no host uses
 * it.
 */

/*
 * EX1 runs free (crystal in, no divider, no parent of its own in this chip)
 * at a fixed 24.576 MHz.
 *
 * The peripheral CX taps are integer divisions of that crystal, fixed in
 * silicon with no divider register to program: OWM (CX6) and SPI (CX5) at
 * 24.576 / 6 = 4.096 MHz, PWM (CX7) at /12 = 2.048 MHz and ADC (CX4) at /24
 * = 1.024 MHz. A CX gate therefore has to state its own rate even when its
 * parent is EX1 for the enable: ds1wm_find_divisor() picks 0x8d for
 * 24.576 MHz against 0x88 for 4.096 MHz, so inheriting the crystal rate
 * would clock every 1-Wire time slot six times too short, and a pack would
 * look like it never answers.
 */
#define ASIC2_EX1_RATE		24576000UL
#define ASIC2_OWM_RATE		4096000UL

/*
 * EX2 is the crystal of the 44.1 kHz family, 33.8688 MHz, which is 768 x
 * 44.1 kHz.
 */
#define ASIC2_EX2_RATE		33868800UL

/*
 * The rate of the UART reference select gates, 3.6864 MHz. It is a fixed
 * value and not derived from EX1: the SA-1110 supplies it. Nothing queries
 * it today, as the glue driver of the UART uses the same literal.
 */
#define ASIC2_UART_REF_RATE	3686400UL

static const struct {
	const char *name;
	const char *alias;
	u32 bit;
	u32 mask;
	unsigned long flags;
	unsigned long rate;
} asic2_clk_defs[ASIC2_NR_CLK_GATES] = {
	[ASIC2_GATE_ADC]	= { "asic2-adc",	"asic2-adc",	ASIC2_CLOCK_ADC },
	[ASIC2_GATE_SPI]	= { "asic2-spi",	"asic2-spi",	ASIC2_CLOCK_SPI },
	[ASIC2_GATE_EX1]	= { "asic2-ex1",	NULL,		ASIC2_CLOCK_EX1,
				    0, 0, ASIC2_EX1_RATE },
	[ASIC2_GATE_OWM]	= { "asic2-owm",	"ds1wm",	ASIC2_CLOCK_OWM,
				    0, 0, ASIC2_OWM_RATE },
	[ASIC2_GATE_PWM]	= { "asic2-pwm",	"asic2-pwm",	ASIC2_CLOCK_PWM },
	[ASIC2_GATE_UART_0]	= { "asic2-uart0",	NULL,		ASIC2_CLOCK_UART_0 },
	[ASIC2_GATE_UART_1]	= { "asic2-uart1",	NULL,		ASIC2_CLOCK_UART_1 },
	/*
	 * The core name differs from "asic2-uart0" of ASIC2_GATE_UART_0 so
	 * that clock names stay unique. The alias is what matters: it makes
	 * devm_clk_get(dev, NULL) of the "asic2-uart0" cell resolve to this
	 * gate.
	 */
	[ASIC2_GATE_SLOW_UART_0] = { "asic2-uart0-ref", "asic2-uart0",	ASIC2_CLOCK_SLOW_UART_0,
				      0, 0, ASIC2_UART_REF_RATE },
	[ASIC2_GATE_SLOW_UART_1] = { "asic2-uart1-ref", NULL,		ASIC2_CLOCK_SLOW_UART_1,
				      0, 0, ASIC2_UART_REF_RATE },
	[ASIC2_GATE_EX2]	= { "asic2-ex2",	NULL,		ASIC2_CLOCK_EX2,
				    0, 0, ASIC2_EX2_RATE },
	/* .bit and .rate come from asic2_sd_tap() at registration */
	[ASIC2_GATE_SD]		= { "asic2-sd",		"asic1-mmc",	0,
				    ASIC2_CLOCK_SD_MASK },
};

/*
 * Which SD tap the card clock runs at is board policy: the SD host of
 * h39xx (ASIC3's) and that of h38xx (ASIC1's) both take their card clock
 * from this one shared selector, and they need different taps. The
 * optional "htc,sd-clock-hz" property of this chip's node selects it and
 * defaults to ASIC2_CLOCK_SD_2, which is what h39xx needs. h38xx needs
 * SD_3, 33.869 MHz.
 *
 * A tap only selects: its crystal has to run too, and the taps are fed by
 * two different ones. SD_1 and SD_3 are the EX2 family (33.8688 MHz divided
 * by 2 and by 1), SD_2 and SD_4 the EX1 family (24.576 MHz times 1 and 2).
 * The WinCE SD driver of the h3870 enables CLOCK_Enable bit 15 (EX2) for
 * taps 1 and 3 and bit 14 (EX1) for taps 2 and 4 before it writes the SD
 * field. @ex_gate becomes the CCF parent of the SD gate, so that enabling
 * the gate brings the right crystal up with it. @dt_hz is the value of the
 * binding's selector and @rate the real rate of the tap, which the gate
 * reports instead of that of its crystal.
 */
struct asic2_sd_tap {
	u32 dt_hz;
	unsigned long rate;
	u32 bit;
	unsigned int ex_gate;
};

static const struct asic2_sd_tap asic2_sd_taps[] = {
	{ 16934000, ASIC2_EX2_RATE / 2,	ASIC2_CLOCK_SD_1, ASIC2_GATE_EX2 },
	{ 24576000, ASIC2_EX1_RATE,	ASIC2_CLOCK_SD_2, ASIC2_GATE_EX1 },
	{ 33869000, ASIC2_EX2_RATE,	ASIC2_CLOCK_SD_3, ASIC2_GATE_EX2 },
	{ 49152000, ASIC2_EX1_RATE * 2,	ASIC2_CLOCK_SD_4, ASIC2_GATE_EX1 },
};

#define ASIC2_SD_TAP_DEFAULT	(&asic2_sd_taps[1])	/* SD_2 */

static const struct asic2_sd_tap *asic2_sd_tap(struct asic2 *asic)
{
	unsigned int i;
	u32 hz;

	if (of_property_read_u32(asic->dev->of_node, "htc,sd-clock-hz", &hz))
		return ASIC2_SD_TAP_DEFAULT;

	for (i = 0; i < ARRAY_SIZE(asic2_sd_taps); i++)
		if (asic2_sd_taps[i].dt_hz == hz)
			return &asic2_sd_taps[i];

	dev_err(asic->dev, "unknown htc,sd-clock-hz %u\n", hz);
	return ERR_PTR(-EINVAL);
}

static int asic2_clocks_register(struct asic2 *asic)
{
	const struct asic2_sd_tap *sd_tap = asic2_sd_tap(asic);
	unsigned int i;
	int ret;

	if (IS_ERR(sd_tap))
		return PTR_ERR(sd_tap);

	for (i = 0; i < ASIC2_NR_CLK_GATES; i++) {
		const struct clk_hw *ex1_parent = &asic->gates[ASIC2_GATE_EX1].hw;
		const struct clk_hw *sd_parent = &asic->gates[sd_tap->ex_gate].hw;
		struct clk_init_data init = {
			.name	= asic2_clk_defs[i].name,
			.ops	= &asic2_clk_gate_ops,
			.flags	= asic2_clk_defs[i].flags,
		};

		/*
		 * OWM and SD have a real CCF parent instead of the usual
		 * convention of each consumer acquiring "ex1" as a second
		 * clock. The ds1wm driver takes a single clock and calls
		 * clk_get_rate() on it, so the OWM gate has to pull the
		 * crystal up through its own clk_hw, or the rate is 0 Hz and
		 * the probe fails with no suitable divisor. The link carries
		 * only the enable, the rate is the own rate of OWM, see
		 * ASIC2_OWM_RATE. SD needs the same link: its host takes a
		 * single clock, and its rate selector is useless without the
		 * crystal of the selected tap running, EX1 for SD_2 and SD_4
		 * and EX2 for SD_1 and SD_3, see asic2_sd_taps[]. EX1 and EX2
		 * register first (lower index), so their clk_hw is valid here.
		 */
		if (i == ASIC2_GATE_OWM) {
			init.parent_hws = &ex1_parent;
			init.num_parents = 1;
		} else if (i == ASIC2_GATE_SD) {
			init.parent_hws = &sd_parent;
			init.num_parents = 1;
		}

		asic->gates[i].asic = asic;
		asic->gates[i].bit = i == ASIC2_GATE_SD ?
				     sd_tap->bit : asic2_clk_defs[i].bit;
		asic->gates[i].mask = asic2_clk_defs[i].mask ? : asic2_clk_defs[i].bit;
		asic->gates[i].rate = i == ASIC2_GATE_SD ?
				      sd_tap->rate : asic2_clk_defs[i].rate;
		asic->gates[i].hw.init = &init;

		ret = devm_clk_hw_register(asic->dev, &asic->gates[i].hw);
		if (ret)
			return ret;

		if (asic2_clk_defs[i].alias) {
			ret = devm_clk_hw_register_clkdev(asic->dev, &asic->gates[i].hw,
							  NULL, asic2_clk_defs[i].alias);
			if (ret)
				return ret;
		}
	}

	/*
	 * EX1 (24.576 MHz) is the shared crystal feeding ADC, SPI, OWM and
	 * PWM. It is not modelled as a parent of the ADC, SPI, PWM and UART0
	 * gates, so each of those consumers acquires it as a second clock
	 * named "ex1" besides its own peripheral gate. OWM is the exception,
	 * see above.
	 */
	ret = devm_clk_hw_register_clkdev(asic->dev, &asic->gates[ASIC2_GATE_EX1].hw,
					  "ex1", "asic2-spi");
	if (ret)
		return ret;
	ret = devm_clk_hw_register_clkdev(asic->dev, &asic->gates[ASIC2_GATE_EX1].hw,
					  "ex1", "asic2-adc");
	if (ret)
		return ret;
	ret = devm_clk_hw_register_clkdev(asic->dev, &asic->gates[ASIC2_GATE_EX1].hw,
					  "ex1", "asic2-pwm");
	if (ret)
		return ret;
	ret = devm_clk_hw_register_clkdev(asic->dev, &asic->gates[ASIC2_GATE_EX1].hw,
					  "ex1", "asic2-uart0");
	if (ret)
		return ret;

	return 0;
}

/*
 * Audio clock selector: the low four bits of the clock enable register,
 * which feed the UDA1341TS audio path of h38xx. They are four fixed one-hot
 * taps (see ASIC2_CLOCK_AUDIO_1 to 4 for the rates and the EX1 or EX2
 * crystal each is derived from), and one clk_hw selects among them instead
 * of four separate gates, because nothing wants two taps live at once and
 * four independent gates would let a consumer enable two.
 *
 * It is not wired through asic2_clk_defs[] and the convention of each
 * consumer acquiring EX1 as a second named clock, because which crystal
 * this clock needs depends on the current tap, and a tap switch has to
 * acquire the new crystal before it releases the old one. That sequence is
 * done here with consumer handles on the EX1 and EX2 gates. "Parented on"
 * is therefore a dependency this code honours, not a parent_hws link.
 *
 * Those handles, and not asic2_clk_gate_enable() and _disable() directly,
 * are what every tap switch goes through. EX1 and EX2 are each one clk_core
 * shared with other consumers (the SD gate is parented on EX1, as is the
 * OWM gate behind ds1wm and the battery gauge, and the
 * ADC, SPI, PWM and UART0 cells hold EX1 through the "ex1" alias), all
 * tracked by the enable count of that clk_core. Calling the gate ops
 * directly would write the shared physical bit without touching that count:
 * switching from an EX1 tap to an EX2 tap would clear the EX1 bit under the
 * SD host and every other holder, and their later clk_disable() would find
 * the bit already clear. Going through the clk_core makes the tap switch
 * one more counted holder, and the bit clears only when nobody needs it.
 */
#define to_asic2_audio_clk(_hw) container_of(_hw, struct asic2_audio_clk, hw)

struct asic2_audio_tap {
	unsigned long rate;
	u32 bit;
	/* The crystal of this tap, ASIC2_GATE_EX1 or ASIC2_GATE_EX2 */
	unsigned int ex_gate;
};

static const struct asic2_audio_tap asic2_audio_taps[] = {
	{ 4096000UL,	ASIC2_CLOCK_AUDIO_1,	ASIC2_GATE_EX1 },
	{ 12288000UL,	ASIC2_CLOCK_AUDIO_2,	ASIC2_GATE_EX1 },
	{ 5624500UL,	ASIC2_CLOCK_AUDIO_3,	ASIC2_GATE_EX2 },
	{ 11289600UL,	ASIC2_CLOCK_AUDIO_4,	ASIC2_GATE_EX2 },
};

static const struct asic2_audio_tap *asic2_audio_tap_by_bit(u32 bit)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(asic2_audio_taps); i++)
		if (asic2_audio_taps[i].bit == bit)
			return &asic2_audio_taps[i];

	return NULL;
}

static const struct asic2_audio_tap *asic2_audio_tap_nearest(unsigned long rate)
{
	const struct asic2_audio_tap *best = &asic2_audio_taps[0];
	unsigned long best_diff = abs_diff(rate, best->rate);
	unsigned int i;

	for (i = 1; i < ARRAY_SIZE(asic2_audio_taps); i++) {
		unsigned long diff = abs_diff(rate, asic2_audio_taps[i].rate);

		if (diff < best_diff) {
			best_diff = diff;
			best = &asic2_audio_taps[i];
		}
	}

	return best;
}

static struct clk *asic2_audio_ex_clk(struct asic2_audio_clk *aud,
				      unsigned int ex_gate)
{
	return ex_gate == ASIC2_GATE_EX1 ? aud->ex1_clk : aud->ex2_clk;
}

/*
 * Switch tap, and crystal if needed, or do nothing when the rate already
 * rounds to the current tap. The new crystal is acquired before the old one
 * is released, so that the SSP and the codec are never unclocked in the
 * middle of the switch.
 */
static int asic2_audio_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				    unsigned long parent_rate)
{
	struct asic2_audio_clk *aud = to_asic2_audio_clk(hw);
	struct asic2 *asic = aud->asic;
	const struct asic2_audio_tap *new_tap = asic2_audio_tap_nearest(rate);
	const struct asic2_audio_tap *old_tap = asic2_audio_tap_by_bit(aud->cur_bit);
	int ret;

	if (old_tap == new_tap)
		return 0;

	if (!old_tap || old_tap->ex_gate != new_tap->ex_gate) {
		ret = clk_prepare_enable(asic2_audio_ex_clk(aud, new_tap->ex_gate));
		if (ret)
			return ret;
	}

	/*
	 * The clock enable register is shared with the SD, EX0, EX1, EX2, ADC,
	 * PWM, SPI and OWM gates, so only the audio field is modified, with
	 * asic2_rmw() holding the lock.
	 */
	asic2_rmw(asic, ASIC2_CLOCK_BASE + ASIC2_CLOCK_ENABLE,
		  ASIC2_CLOCK_AUDIO_MASK, new_tap->bit);

	if (old_tap && old_tap->ex_gate != new_tap->ex_gate)
		clk_disable_unprepare(asic2_audio_ex_clk(aud, old_tap->ex_gate));

	aud->cur_bit = new_tap->bit;

	return 0;
}

static int asic2_audio_clk_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	req->rate = asic2_audio_tap_nearest(req->rate)->rate;

	return 0;
}

static unsigned long asic2_audio_clk_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	struct asic2_audio_clk *aud = to_asic2_audio_clk(hw);
	const struct asic2_audio_tap *tap = asic2_audio_tap_by_bit(aud->cur_bit);

	return tap ? tap->rate : 0;
}

/*
 * Acquiring the crystal of a tap is .prepare() work and not .enable() work:
 * clk_prepare_enable() on the crystal takes the prepare_lock mutex and can
 * sleep. A clk_hw that supplies only .enable and .disable tells the core
 * that its enable path is safe to call with interrupts disabled, so the
 * acquisition must not be there. There is no atomic-only step left once the
 * crystal is held, so .enable and .disable are not provided at all: the
 * enable count is tracked by the core whether or not these ops exist.
 */
static int asic2_audio_clk_prepare(struct clk_hw *hw)
{
	struct asic2_audio_clk *aud = to_asic2_audio_clk(hw);
	const struct asic2_audio_tap *tap;

	/*
	 * First prepare, no tap chosen yet. A consumer calls clk_set_rate()
	 * before the first real use, so this default is never audible. It is
	 * picked only so that .is_enabled and .recalc_rate have a defined
	 * answer in the window before that call.
	 */
	if (!aud->cur_bit)
		return asic2_audio_clk_set_rate(hw, asic2_audio_taps[0].rate, 0);

	/*
	 * Prepare after unprepare: unprepare leaves the audio field set and
	 * only releases the crystal, so the crystal is all that is needed.
	 */
	tap = asic2_audio_tap_by_bit(aud->cur_bit);
	return clk_prepare_enable(asic2_audio_ex_clk(aud, tap->ex_gate));
}

/*
 * Idle releases the crystal but leaves the audio field set,
 * which is what the vendor software does, so it is not cleared here.
 */
static void asic2_audio_clk_unprepare(struct clk_hw *hw)
{
	struct asic2_audio_clk *aud = to_asic2_audio_clk(hw);
	const struct asic2_audio_tap *tap = asic2_audio_tap_by_bit(aud->cur_bit);

	if (tap)
		clk_disable_unprepare(asic2_audio_ex_clk(aud, tap->ex_gate));
}

static int asic2_audio_clk_is_enabled(struct clk_hw *hw)
{
	struct asic2_audio_clk *aud = to_asic2_audio_clk(hw);

	return (asic2_read(aud->asic, ASIC2_CLOCK_BASE + ASIC2_CLOCK_ENABLE) &
		ASIC2_CLOCK_AUDIO_MASK) != 0;
}

static const struct clk_ops asic2_audio_clk_ops = {
	.prepare	= asic2_audio_clk_prepare,
	.unprepare	= asic2_audio_clk_unprepare,
	.is_enabled	= asic2_audio_clk_is_enabled,
	.recalc_rate	= asic2_audio_clk_recalc_rate,
	.determine_rate	= asic2_audio_clk_determine_rate,
	.set_rate	= asic2_audio_clk_set_rate,
};

/*
 * The selector's clk_hw is registered here, but it is not the clock provider
 * itself: asic2_clk_provider_register() publishes it together with every
 * asic2_clk_defs[] gate in one provider. It is optional: a board without an
 * audio consumer never looks the phandle up, so registering it on h39xx too
 * is harmless.
 */
static int asic2_audio_clk_register(struct asic2 *asic)
{
	struct clk_init_data init = {
		.name = "asic2-audio",
		.ops = &asic2_audio_clk_ops,
	};
	int ret;

	asic->audio_clk.asic = asic;
	asic->audio_clk.hw.init = &init;

	ret = devm_clk_hw_register(asic->dev, &asic->audio_clk.hw);
	if (ret)
		return ret;

	/*
	 * asic2_clocks_register() has already registered both crystal gates,
	 * so there is a live clk_core to take a handle on.
	 */
	asic->audio_clk.ex1_clk = devm_clk_hw_get_clk(asic->dev,
						      &asic->gates[ASIC2_GATE_EX1].hw,
						      "audio-ex1");
	if (IS_ERR(asic->audio_clk.ex1_clk))
		return PTR_ERR(asic->audio_clk.ex1_clk);

	asic->audio_clk.ex2_clk = devm_clk_hw_get_clk(asic->dev,
						      &asic->gates[ASIC2_GATE_EX2].hw,
						      "audio-ex2");
	if (IS_ERR(asic->audio_clk.ex2_clk))
		return PTR_ERR(asic->audio_clk.ex2_clk);

	return 0;
}

/*
 * The ASIC2_CLK_* indices are devicetree ABI. Tie each to its gate, so that
 * reordering ASIC2_GATE_* cannot silently renumber them.
 */
static_assert(ASIC2_GATE_ADC + 1 == ASIC2_CLK_ADC);
static_assert(ASIC2_GATE_SPI + 1 == ASIC2_CLK_SPI);
static_assert(ASIC2_GATE_EX1 + 1 == ASIC2_CLK_EX1);
static_assert(ASIC2_GATE_OWM + 1 == ASIC2_CLK_OWM);
static_assert(ASIC2_GATE_PWM + 1 == ASIC2_CLK_PWM);
static_assert(ASIC2_GATE_UART_0 + 1 == ASIC2_CLK_UART_0);
static_assert(ASIC2_GATE_UART_1 + 1 == ASIC2_CLK_UART_1);
static_assert(ASIC2_GATE_SLOW_UART_0 + 1 == ASIC2_CLK_SLOW_UART_0);
static_assert(ASIC2_GATE_SLOW_UART_1 + 1 == ASIC2_CLK_SLOW_UART_1);
static_assert(ASIC2_GATE_EX2 + 1 == ASIC2_CLK_EX2);
static_assert(ASIC2_GATE_SD + 1 == ASIC2_CLK_SD);
static_assert(ASIC2_CLK_SD == ASIC2_NR_CLK_GATES);

/*
 * One "#clock-cells = <1>" provider for every clk_hw this driver owns, the
 * ASIC2_CLK_* indices of include/dt-bindings/clock/htc,asic2.h. The audio
 * selector keeps index 0 so that existing "clocks = <&asic2 0>" phandles
 * resolve unchanged, and every gate follows at its ASIC2_GATE_* value plus
 * one. The clkdev aliases of asic2_clk_defs[] stay registered as well, for
 * consumers whose board gives them no devicetree node or clocks property.
 * A board with no consumer for an index simply never looks it up.
 */
static int asic2_clk_provider_register(struct asic2 *asic)
{
	struct clk_hw_onecell_data *onecell;
	unsigned int i;

	if (!asic->dev->of_node)
		return 0;

	onecell = devm_kzalloc(asic->dev,
			       struct_size(onecell, hws, ASIC2_NR_CLK_GATES + 1),
			       GFP_KERNEL);
	if (!onecell)
		return -ENOMEM;

	onecell->num = ASIC2_NR_CLK_GATES + 1;
	onecell->hws[ASIC2_CLK_AUDIO] = &asic->audio_clk.hw;
	for (i = 0; i < ASIC2_NR_CLK_GATES; i++)
		onecell->hws[i + 1] = &asic->gates[i].hw;

	return devm_of_clk_add_hw_provider(asic->dev, of_clk_hw_onecell_get, onecell);
}

static const struct ds1wm_driver_data asic2_ds1wm_pdata = {
	.bus_shift		= 2,
	/*
	 * The driver sets the IAS bit of DS1WM_INT_EN only when active_high
	 * is set, and the OWM block of this chip needs INT_EN = 0x13
	 * (ERBF | IAS | EPD) to deliver the presence-detect interrupt.
	 */
	.active_high		= 1,
	.reset_recover_delay	= 1,
};

static const struct resource asic2_ds1wm_resources[] = {
	DEFINE_RES_MEM(ASIC2_OWM_BASE, 0x14),
	DEFINE_RES_IRQ(ASIC2_IRQ_OWM),
};

static const struct resource asic2_spi_resources[] = {
	DEFINE_RES_MEM(ASIC2_SPI_BASE, 0x0c),
	DEFINE_RES_IRQ(ASIC2_IRQ_SPI),
};

static const struct resource asic2_pwm_resources[] = {
	DEFINE_RES_MEM(ASIC2_PWM_0_BASE, ASIC2_PWM_1_BASE - ASIC2_PWM_0_BASE + 0x0c),
};

/*
 * One MEM resource spanning the three LED blocks. The extra 0x10 covers the
 * last register (relative 0x0c) of the third channel.
 */
static const struct resource asic2_leds_resources[] = {
	DEFINE_RES_MEM(ASIC2_LED0_BASE, ASIC2_LED2_BASE - ASIC2_LED0_BASE + 0x10),
};

/*
 * The 12 keypad lines live in the KPIO block's Data register, with one
 * grouped hwirq (ASIC2_IRQ_KEY). They are not gpio-keys: KPIO's bits are
 * not registered as GPIOs, so asic2-keys reads and diffs the Data register
 * directly. The window covers the Data (relative 0x14) and Alternate
 * (relative 0x3c) registers.
 */
static const struct resource asic2_keys_resources[] = {
	DEFINE_RES_MEM(ASIC2_KPIO_BASE, 0x40),
	DEFINE_RES_IRQ(ASIC2_IRQ_KEY),
};

/*
 * Two IRQ resources: ASIC2_IRQ_ADC, the conversion-complete interrupt
 * (platform_get_irq(pdev, 0) in asic2-adc.c), and ASIC2_IRQ_PEN, GPIO2's
 * falling-edge "pen just touched" line (platform_get_irq(pdev, 1)).
 */
static const struct resource asic2_adc_resources[] = {
	DEFINE_RES_MEM(ASIC2_ADC_BASE, 0x0c),
	DEFINE_RES_IRQ(ASIC2_IRQ_ADC),
	DEFINE_RES_IRQ(ASIC2_IRQ_PEN),
};

/*
 * Named indices into asic2_cells[]: asic2_probe() has to reach the
 * "asic2-adc" entry at run time to attach the per-probe touch GPIO pointer
 * as its platform data.
 */
enum {
	ASIC2_CELL_DS1WM,
	ASIC2_CELL_SPI,
	ASIC2_CELL_PWM,
	ASIC2_CELL_KEYS,
	ASIC2_CELL_ADC,
	ASIC2_CELL_HWMON,
	ASIC2_CELL_SLEEVE,
	ASIC2_NR_CELLS,
};

static struct mfd_cell asic2_cells[ASIC2_NR_CELLS] = {
	[ASIC2_CELL_DS1WM] = {
		/*
		 * drivers/w1/masters/ds1wm.c. MMIO and IRQ come from
		 * asic2_ds1wm_resources[]; the of_compatible only gives a
		 * board's "onewire" child node a device to bind to, so the
		 * driver can read its "dallas,*" properties in preference to
		 * asic2_ds1wm_pdata, which stays as the fallback.
		 */
		.name		= "ds1wm",
		.id		= PLATFORM_DEVID_NONE,
		.of_compatible	= "htc,asic2-onewire",
		.platform_data	= &asic2_ds1wm_pdata,
		.pdata_size	= sizeof(asic2_ds1wm_pdata),
		.resources	= asic2_ds1wm_resources,
		.num_resources	= ARRAY_SIZE(asic2_ds1wm_resources),
	},
	[ASIC2_CELL_SPI] = {
		/*
		 * drivers/spi/spi-asic2.c. The driver does not need the
		 * of_compatible, it gives the controller a device_node that
		 * drivers/misc/asic2-sleeve.c uses to look it up without
		 * depending on a fixed bus number.
		 */
		.name		= "asic2-spi",
		.id		= PLATFORM_DEVID_NONE,
		.of_compatible	= "htc,asic2-spi",
		.resources	= asic2_spi_resources,
		.num_resources	= ARRAY_SIZE(asic2_spi_resources),
	},
	[ASIC2_CELL_PWM] = {
		/*
		 * drivers/pwm/pwm-asic2.c. The of_compatible gives the cell a
		 * device node when the board has a "pwm" child: of_pwm_get()
		 * resolves the "pwms" phandle of a pwm-backlight consumer
		 * through fwnode_to_pwmchip(), which cannot match a chip with
		 * no of_node, and the driver reads the board's divider and
		 * period from that node.
		 */
		.name		= "asic2-pwm",
		.id		= PLATFORM_DEVID_NONE,
		.of_compatible	= "htc,asic2-pwm",
		.resources	= asic2_pwm_resources,
		.num_resources	= ARRAY_SIZE(asic2_pwm_resources),
	},
	[ASIC2_CELL_KEYS] = {
		/*
		 * drivers/input/keyboard/asic2-keys.c. The MMIO and IRQ come
		 * from asic2_keys_resources[], not from the node. The
		 * of_compatible gives the cell the "keys" child node of the
		 * board, which the driver reads its key table from.
		 */
		.name		= "asic2-keys",
		.id		= PLATFORM_DEVID_NONE,
		.of_compatible	= "htc,asic2-keys",
		.resources	= asic2_keys_resources,
		.num_resources	= ARRAY_SIZE(asic2_keys_resources),
	},
	[ASIC2_CELL_ADC] = {
		/*
		 * drivers/iio/adc/asic2-adc.c: the light sensor, Imin and
		 * battery channels plus the TP_X0/TP_Y1 touchpanel channels.
		 * .platform_data is filled in at run time in asic2_probe().
		 *
		 * The of_compatible gives the ADC a firmware node, which the
		 * driver does not need itself. Consumers that resolve an
		 * io-channels phandle, such as a battery node, need the
		 * provider to have one.
		 */
		.name		= "asic2-adc",
		.id		= PLATFORM_DEVID_NONE,
		.of_compatible	= "htc,asic2-adc",
		.resources	= asic2_adc_resources,
		.num_resources	= ARRAY_SIZE(asic2_adc_resources),
	},
	[ASIC2_CELL_HWMON] = {
		/*
		 * drivers/hwmon/iio_hwmon.c, surfacing the "vs_mbat" channel
		 * of asic2-adc.c as a hwmon input. It has no registers or
		 * interrupt of its own, its channel is found through the
		 * iio_map of asic2-adc.c by this cell's name.
		 */
		.name		= "iio_hwmon",
		.id		= PLATFORM_DEVID_NONE,
	},
	[ASIC2_CELL_SLEEVE] = {
		/*
		 * drivers/misc/asic2-sleeve.c, the expansion-pack backend for
		 * the bus of drivers/misc/ipaq-sleeve.c. It has no resources:
		 * its SPI transport is the controller of the cell above,
		 * found through the devicetree, and its GPIOs come from its
		 * own node. Nothing is created unless that node exists and
		 * is enabled.
		 *
		 * It is last on purpose. mfd_add_device() probes each cell
		 * synchronously, and the SPI controller must exist by the
		 * time this one probes.
		 */
		.name		= "asic2-sleeve",
		.id		= PLATFORM_DEVID_NONE,
		.of_compatible	= "htc,asic2-sleeve",
	},
};

/*
 * mainline's generic resistive-adc-touch driver -- no register access or IRQ
 * of its own (asic2-adc.c owns the whole touch state machine and pushes
 * finished samples to it via an IIO callback buffer), so no resources.
 *
 * The cell binds to a board's "touchscreen" child node, whose "io-channels"
 * phandles point into the "adc" child. The driver's probe rejects a device
 * without an "io-channel-names" property, so the cell is only added when the
 * board has such a child. The phandle also turns a probe-ordering race
 * against asic2-adc.c into an ordinary -EPROBE_DEFER.
 */
static const struct mfd_cell asic2_touch_cell = {
	.name		= "resistive-adc-touch",
	.id		= PLATFORM_DEVID_NONE,
	.of_compatible	= "resistive-adc-touch",
};

/*
 * The status LEDs are described by a "led-controller" child, one "led" per
 * channel. The cell is only added when the board has that child, see
 * asic2_add_optional_cell().
 */
static const struct mfd_cell asic2_leds_cell = {
	.name		= "leds-asic2",
	.id		= PLATFORM_DEVID_NONE,
	.of_compatible	= "htc,asic2-leds",
	.resources	= asic2_leds_resources,
	.num_resources	= ARRAY_SIZE(asic2_leds_resources),
};

/*
 * Add a cell only when the node has an available child it can bind to.
 * mfd-core creates a cell whose of_compatible matches no child with only a
 * warning, and the driver of a cell that needs its child would then fail to
 * probe on every boot of a board that has none.
 */
static int asic2_add_optional_cell(struct asic2 *asic, struct resource *mem,
				   const struct mfd_cell *cell)
{
	struct device_node *np;
	bool present;

	np = of_get_compatible_child(asic->dev->of_node, cell->of_compatible);
	if (!np)
		return 0;

	present = of_device_is_available(np);
	of_node_put(np);
	if (!present)
		return 0;

	return devm_mfd_add_devices(asic->dev, 0, cell, 1, mem, 0, asic->domain);
}

/*
 * ASIC1 (h38xx only) is a separate chip reached through this chip's own
 * register window, so its blocks are mfd cells of this driver rather than
 * children populated from the devicetree: asic2_probe() claims the whole
 * window exclusively, and a platform device created from a child node
 * would fail its own resource request with -EBUSY.
 *
 * Unlike asic2_cells[], these must not exist on a board without ASIC1.
 * mfd_add_device() creates a cell whose of_compatible matches no child
 * node anyway, with only a warning, and the driver would then probe a
 * sub-range where h39xx decodes nothing, on a chip select with no
 * bus-error timeout. So an available child node is checked for first.
 *
 * ASIC1's GPIO block has no interrupt line: its interrupt controller
 * reaches no SoC pin on any board. The SD host does have one, but it
 * reaches the SoC directly on a dedicated GPIO rather than through one of
 * this chip's hwirqs, so neither cell carries an IRQ resource. The SD
 * host gets it as an "interrupts" property of its own devicetree node,
 * which mfd_add_device() hands to the cell's platform device through the
 * of_compatible match, and platform_get_irq() looks at that before any
 * static IORESOURCE_IRQ. Neither cell needs an irq_domain.
 */
static const struct resource asic1_gpio_resources[] = {
	DEFINE_RES_MEM(ASIC1_GPIO_BASE, ASIC1_GPIO_SIZE),
};

static const struct mfd_cell asic1_gpio_cell = {
	.name		= "asic1-gpio",
	.id		= PLATFORM_DEVID_NONE,
	.of_compatible	= "htc,asic1-gpio",
	.resources	= asic1_gpio_resources,
	.num_resources	= ARRAY_SIZE(asic1_gpio_resources),
};

static const struct resource asic1_mmc_resources[] = {
	DEFINE_RES_MEM(ASIC1_MMC_BASE, ASIC1_MMC_SIZE),
};

static const struct mfd_cell asic1_mmc_cell = {
	.name		= "asic1-mmc",
	.id		= PLATFORM_DEVID_NONE,
	.of_compatible	= "htc,asic1-mmc",
	.resources	= asic1_mmc_resources,
	.num_resources	= ARRAY_SIZE(asic1_mmc_resources),
};

static int asic2_add_asic1_cell(struct asic2 *asic, struct resource *mem,
				const struct mfd_cell *cell)
{
	struct device_node *np;
	bool present;

	np = of_get_compatible_child(asic->dev->of_node, cell->of_compatible);
	if (!np)
		return 0;

	present = of_device_is_available(np);
	of_node_put(np);
	if (!present)
		return 0;

	return devm_mfd_add_devices(asic->dev, 0, cell, 1, mem, 0, NULL);
}

static int asic2_add_asic1_cells(struct asic2 *asic, struct resource *mem)
{
	int ret;

	ret = asic2_add_asic1_cell(asic, mem, &asic1_gpio_cell);
	if (ret)
		return ret;

	return asic2_add_asic1_cell(asic, mem, &asic1_mmc_cell);
}

/*
 * ASIC2 UART0, the Bluetooth transport of the h3870/h3875. It is added only
 * when the node has an available "serial" child, gated like the ASIC1 cells
 * above and for the same reason: the GPIO2 and KPIO writes below have no
 * business running on a board that does not wire a radio to this block.
 * Unlike the ASIC1 cells it has an IRQ resource against this driver's own
 * domain, so asic->domain is passed to devm_mfd_add_devices().
 *
 * The bring-up that the vendor software does in one function is split
 * in two. This function does the INTR, GPIO2 and KPIO writes, because only
 * this driver holds the lock that every other consumer of those registers
 * serializes through. The 8250 glue driver does the UART reset pulse and
 * owns its two named clocks.
 *
 * Bit 4 of INTR MaskAndFlag is opened here and stays open for as long as the
 * cell exists. It is not only an interrupt mask: boot logs of an h3870
 * indicate that with it set the UART does not answer register reads, which
 * return whatever was last on the bus. It must be open before the first
 * access of the cell and must not be toggled per interrupt. The interrupt is
 * masked and unmasked through KPIO's InterruptEnable only.
 *
 * GPIO2 bit 15 is driven to a high output, which is normal operation as
 * low wakes and resets the radio. GPIO2 bit 4 (ASIC2_GPIO2_BT_RST) is
 * never written, as the vendor software never drives it. KPIO
 * bit 14 is driven to a high output too, for a purpose that is not known.
 * This is done here instead of through a KPIO gpio_chip, which this driver
 * does not have, and going through asic2_rmw() avoids an
 * unlocked read-modify-write race with asic2-keys, which modifies the same
 * KPIO Direction register without a lock of its own.
 */
static const struct resource asic2_uart0_resources[] = {
	DEFINE_RES_MEM(ASIC2_UART0_BASE, 0x24),
	DEFINE_RES_IRQ(ASIC2_IRQ_UART_0),
};

static const struct mfd_cell asic2_uart0_cell = {
	.name		= "asic2-uart0",
	.id		= PLATFORM_DEVID_NONE,
	.of_compatible	= "htc,asic2-uart",
	.resources	= asic2_uart0_resources,
	.num_resources	= ARRAY_SIZE(asic2_uart0_resources),
};

static void asic2_uart0_gate_open(struct asic2 *asic)
{
	asic2_rmw(asic, ASIC2_INTR_BASE + ASIC2_INTR_MASK_AND_FLAG,
		  ASIC2_INTMASK_UART_0, 0);
}

static void asic2_uart0_gate_close(void *data)
{
	struct asic2 *asic = data;

	asic->uart0_gate_open = false;
	asic2_rmw(asic, ASIC2_INTR_BASE + ASIC2_INTR_MASK_AND_FLAG,
		  ASIC2_INTMASK_UART_0, ASIC2_INTMASK_UART_0);
}

static int asic2_add_uart_cell(struct asic2 *asic, struct resource *mem)
{
	struct device_node *np;
	bool present;
	int ret;

	np = of_get_compatible_child(asic->dev->of_node,
				     asic2_uart0_cell.of_compatible);
	if (!np)
		return 0;

	present = of_device_is_available(np);
	of_node_put(np);
	if (!present)
		return 0;

	asic2_uart0_gate_open(asic);
	asic->uart0_gate_open = true;
	/* Registered before the cell, so that devres closes it after the cell */
	ret = devm_add_action_or_reset(asic->dev, asic2_uart0_gate_close, asic);
	if (ret)
		return ret;

	/* Level before direction, as in asic2_gpio_direction_output() */
	asic2_rmw(asic, ASIC2_GPIO_BASE + ASIC2_REG_DATA,
		  ASIC2_GPIO2_UART0_TXD_ENABLE, ASIC2_GPIO2_UART0_TXD_ENABLE);
	asic2_rmw(asic, ASIC2_GPIO_BASE + ASIC2_REG_DIRECTION,
		  ASIC2_GPIO2_UART0_TXD_ENABLE, 0);

	asic2_rmw(asic, ASIC2_KPIO_BASE + ASIC2_REG_DATA,
		  ASIC2_KPIO_BIT14, ASIC2_KPIO_BIT14);
	asic2_rmw(asic, ASIC2_KPIO_BASE + ASIC2_REG_DIRECTION,
		  ASIC2_KPIO_BIT14, 0);

	return devm_mfd_add_devices(asic->dev, 0, &asic2_uart0_cell, 1, mem, 0,
				    asic->domain);
}

/*
 * PXA GPIO interrupts are edge-only and ASIC2_INT stays asserted while any
 * enabled source is pending. If the edge that woke the core is not delivered
 * to asic2_irq_handler(), no further edge can occur and every ASIC2 source
 * is lost. Drain the pending flags once on resume, when interrupts are back
 * on and the hwirqs have been unmasked; if the edge did arrive, the chained
 * handler has already acknowledged it and this finds nothing.
 *
 * The drain is bounded like the chained handler, since a single snapshot
 * would miss a source asserting just after the read and an unbounded
 * re-read of a stuck source would never end. No chip state is saved or
 * restored: what ASIC2 loses across sleep is not known.
 */
static int asic2_resume(struct device *dev)
{
	struct asic2 *asic = dev_get_drvdata(dev);
	unsigned int loops;
	u32 kpio_flag, gpio_flag;

	for (loops = 0; loops < ASIC2_MAX_IRQ_LOOPS; loops++) {
		asic2_irq_read_live(asic, &kpio_flag, &gpio_flag);

		if (!kpio_flag && !gpio_flag)
			break;

		asic2_irq_dispatch(asic, kpio_flag, gpio_flag, true);
	}

	if (unlikely(loops == ASIC2_MAX_IRQ_LOOPS))
		dev_err_ratelimited(dev, "interrupt storm during resume drain\n");

	return 0;
}

/*
 * Nothing else opens the UART0 gate again, and it has to be open before
 * device interrupts are back on: the UART does not appear to answer register
 * reads with it closed, so its handler could not clear the interrupt.
 */
static int asic2_resume_noirq(struct device *dev)
{
	struct asic2 *asic = dev_get_drvdata(dev);

	if (asic->uart0_gate_open)
		asic2_uart0_gate_open(asic);

	return 0;
}

static const struct dev_pm_ops asic2_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(NULL, asic2_resume)
	NOIRQ_SYSTEM_SLEEP_PM_OPS(NULL, asic2_resume_noirq)
};

/* ---------------------------------------------------------------------
 * Probe/lifecycle
 * ---------------------------------------------------------------------
 */

static int asic2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct asic2 *asic;
	struct resource *mem;
	int irq, ret;

	asic = devm_kzalloc(dev, sizeof(*asic), GFP_KERNEL);
	if (!asic)
		return -ENOMEM;

	asic->dev = dev;
	raw_spin_lock_init(&asic->lock);
	platform_set_drvdata(pdev, asic);

	mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!mem)
		return -EINVAL;

	/*
	 * A plain mapping, not devm_ioremap_resource(): the latter takes an
	 * exclusive claim on the whole 0x2000 window, which would make the
	 * resource request of every in-window child fail with -EBUSY. That
	 * is fatal for the UART0 cell, as the 8250 core requests its own
	 * sub-range exclusively. The other in-window cells already map their
	 * ranges with a plain devm_ioremap(), so none of them is affected.
	 */
	asic->regs = devm_ioremap(dev, mem->start, resource_size(mem));
	if (!asic->regs)
		return -ENOMEM;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	asic->irq = irq;

	/* EX0 is forced on unconditionally, see the header comment */
	asic2_write(asic, ASIC2_CLOCK_BASE + ASIC2_CLOCK_ENABLE, ASIC2_CLOCK_EX0);

	/*
	 * Start the INTR block's own time base, as the vendor driver does
	 * right after enabling EX0: prescaler 0x0e with the enable bit set.
	 * The periodic timer (TimerSet) is left alone: its only
	 * outlet is the KPIO timer interrupt bits, which no cell claims, so
	 * nothing could dispatch or acknowledge it.
	 */
	asic2_write(asic, ASIC2_INTR_BASE + ASIC2_INTR_CLOCK_PRESCALE,
		    ASIC2_INTCPS_CPS(0x0e) | ASIC2_INTCPS_SET);

	ret = asic2_irq_init(asic);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up IRQ domain\n");

	/*
	 * No driver requests the chained parent line, so the device carries
	 * it as its wake IRQ for the PM core to arm at suspend.
	 */
	if (device_property_read_bool(dev, "wakeup-source")) {
		ret = devm_device_init_wakeup(dev);
		if (ret)
			return dev_err_probe(dev, ret, "failed to init wakeup\n");

		ret = devm_pm_set_wake_irq(dev, asic->irq);
		if (ret)
			return dev_err_probe(dev, ret, "failed to set wake IRQ\n");
	}

	/*
	 * Open the chip-wide interrupt gate, and OWM's own source bit, before
	 * any cell probes: the SPI cell does a synchronous transfer from
	 * inside its probe() and needs its completion interrupt delivered.
	 * OWM's polarity is the opposite of the UART and timer bits (see
	 * asic2.h). It is set permanently since ds1wm has no teardown hook
	 * to clear it from. The UART and timer sources are masked rather than
	 * left as the bootloader left them: no cell claims them, so nothing
	 * could dispatch or acknowledge them if they asserted the line. The
	 * UART0 source is opened again by asic2_add_uart_cell(), for a board
	 * with a "serial" child.
	 */
	asic2_rmw(asic, ASIC2_INTR_BASE + ASIC2_INTR_MASK_AND_FLAG,
		  ASIC2_INTMASK_GLOBAL | ASIC2_INTMASK_OWM |
		  ASIC2_INTMASK_UART_0 | ASIC2_INTMASK_UART_1 |
		  ASIC2_INTMASK_TIMER,
		  ASIC2_INTMASK_GLOBAL | ASIC2_INTMASK_OWM |
		  ASIC2_INTMASK_UART_0 | ASIC2_INTMASK_UART_1 |
		  ASIC2_INTMASK_TIMER);

	ret = asic2_gpio_register(asic);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register gpio_chip\n");

	ret = asic2_touch_gpios_register(asic);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request touch GPIOs\n");

	ret = asic2_clocks_register(asic);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register clocks\n");

	ret = asic2_audio_clk_register(asic);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register audio clock selector\n");

	ret = asic2_clk_provider_register(asic);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register clock provider\n");

	/*
	 * Per-probe pointer, not a compile-time initializer -- see
	 * asic2_cells[]'s own ASIC2_CELL_ADC comment. Safe to mutate the
	 * shared static array in place: ASIC2 is singleton hardware on
	 * every board this project supports, this probe() only ever runs
	 * once.
	 */
	asic2_cells[ASIC2_CELL_ADC].platform_data = &asic->touch_gpios;
	asic2_cells[ASIC2_CELL_ADC].pdata_size = sizeof(asic->touch_gpios);

	ret = devm_mfd_add_devices(dev, 0, asic2_cells, ARRAY_SIZE(asic2_cells),
				   mem, 0, asic->domain);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add sub-devices\n");

	ret = asic2_add_optional_cell(asic, mem, &asic2_touch_cell);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to add touchscreen sub-device\n");

	ret = asic2_add_optional_cell(asic, mem, &asic2_leds_cell);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to add LED sub-device\n");

	ret = asic2_add_asic1_cells(asic, mem);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to add ASIC1 sub-devices\n");

	ret = asic2_add_uart_cell(asic, mem);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to add UART0 sub-device\n");

	dev_dbg(dev, "ASIC2 core ready, chained on IRQ %d\n", irq);

	return 0;
}

static const struct of_device_id asic2_of_match[] = {
	{ .compatible = "htc,asic2" },
	{ }
};
MODULE_DEVICE_TABLE(of, asic2_of_match);

static struct platform_driver asic2_driver = {
	.driver = {
		.name		= "asic2",
		.of_match_table	= asic2_of_match,
		.pm		= pm_sleep_ptr(&asic2_pm_ops),
	},
	.probe	= asic2_probe,
};
module_platform_driver(asic2_driver);

MODULE_AUTHOR("Koen Kooi");
MODULE_DESCRIPTION("Compaq/HTC ASIC2 companion ASIC core driver");
MODULE_LICENSE("GPL");
