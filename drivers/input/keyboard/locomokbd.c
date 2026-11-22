// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Keyboard matrix scanner of the Sharp LoCoMo companion chip
 *
 * Copyright (c) 2005 John Lenz
 * Based on from xtkbd.c
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/input.h>
#include <linux/input/matrix_keypad.h>
#include <linux/interrupt.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/timer.h>

#define KB_ROWS			16
#define KB_COLS			8
#define KB_ROW_SHIFT		3	/* get_count_order(KB_COLS) */

/* Settling time after a column strobe before the rows are sensed. */
#define KB_DELAY		8
#define SCAN_INTERVAL		(HZ / 10)

/* KIC: bit 0 key pressed, bit 4 interrupt enable, bit 8 request (W0C). */
#define LOCOMO_KIC_KEY		BIT(0)
#define LOCOMO_KIC_IE		BIT(4)
#define LOCOMO_KIC_REQ		BIT(8)

struct locomokbd {
	unsigned short keycode[KB_ROWS << KB_ROW_SHIFT];
	struct input_dev *input;
	struct regmap *regmap;
	int irq;

	/* Serialises the scan between the interrupt and the release timer. */
	spinlock_t lock;

	struct timer_list timer;
	unsigned long suspend_jiffies;
	unsigned int count_cancel;
};

static void locomokbd_charge_all(struct locomokbd *kbd)
{
	regmap_write(kbd->regmap, LOCOMO_KSC, 0x00ff);
}

static void locomokbd_activate_all(struct locomokbd *kbd)
{
	regmap_write(kbd->regmap, LOCOMO_KSC, 0);
	regmap_clear_bits(kbd->regmap, LOCOMO_KIC, LOCOMO_KIC_REQ);
}

static void locomokbd_activate_col(struct locomokbd *kbd, int col)
{
	u16 nset = 0xff & ~BIT(col);

	regmap_write(kbd->regmap, LOCOMO_KSC, (nset << 8) | nset);
}

static void locomokbd_reset_col(struct locomokbd *kbd, int col)
{
	regmap_write(kbd->regmap, LOCOMO_KSC, ((0xff & ~BIT(col)) << 8) | 0xff);
}

/*
 * The scanner only interrupts when a key goes down, so while any key is
 * held the matrix is rescanned from a timer to see it come up again.
 */
static void locomokbd_scankeyboard(struct locomokbd *kbd)
{
	unsigned int row, col, rowd;
	unsigned int num_pressed = 0;

	guard(spinlock_irqsave)(&kbd->lock);

	locomokbd_charge_all(kbd);

	for (col = 0; col < KB_COLS; col++) {
		locomokbd_activate_col(kbd, col);
		udelay(KB_DELAY);

		if (regmap_read(kbd->regmap, LOCOMO_KIB, &rowd))
			rowd = 0xffff;
		rowd = ~rowd;

		for (row = 0; row < KB_ROWS; row++) {
			unsigned int code = MATRIX_SCAN_CODE(row, col, KB_ROW_SHIFT);
			unsigned int key = kbd->keycode[code];
			bool pressed = rowd & BIT(row);

			input_report_key(kbd->input, key, pressed);
			if (likely(!pressed))
				continue;

			num_pressed++;

			/*
			 * The key that produces KEY_ESC is labelled On/Off and
			 * asks for suspend when held for more than a second.
			 */
			if (unlikely(key == KEY_ESC)) {
				if (!time_after(jiffies, kbd->suspend_jiffies + HZ))
					continue;
				if (kbd->count_cancel++ != (HZ / SCAN_INTERVAL + 1))
					continue;
				input_event(kbd->input, EV_PWR, KEY_SUSPEND, 1);
				kbd->suspend_jiffies = jiffies;
			} else {
				kbd->count_cancel = 0;
			}
		}
		locomokbd_reset_col(kbd, col);
	}
	locomokbd_activate_all(kbd);

	input_sync(kbd->input);

	if (num_pressed)
		mod_timer(&kbd->timer, jiffies + SCAN_INTERVAL);
	else
		kbd->count_cancel = 0;
}

static irqreturn_t locomokbd_interrupt(int irq, void *dev_id)
{
	struct locomokbd *kbd = dev_id;
	unsigned int kic;

	if (regmap_read(kbd->regmap, LOCOMO_KIC, &kic))
		return IRQ_NONE;
	if (!(kic & LOCOMO_KIC_KEY))
		return IRQ_HANDLED;

	regmap_write(kbd->regmap, LOCOMO_KIC, kic & ~LOCOMO_KIC_REQ);

	/* A request resent after close must not restart the scan. */
	if (!(kic & LOCOMO_KIC_IE))
		return IRQ_HANDLED;

	/* Contact bounce settles before the matrix is read. */
	udelay(100);

	locomokbd_scankeyboard(kbd);

	return IRQ_HANDLED;
}

static void locomokbd_timer_callback(struct timer_list *t)
{
	struct locomokbd *kbd = timer_container_of(kbd, t, timer);

	locomokbd_scankeyboard(kbd);
}

static int locomokbd_open(struct input_dev *dev)
{
	struct locomokbd *kbd = input_get_drvdata(dev);

	return regmap_set_bits(kbd->regmap, LOCOMO_KIC, LOCOMO_KIC_IE);
}

static void locomokbd_close(struct input_dev *dev)
{
	struct locomokbd *kbd = input_get_drvdata(dev);

	/* A scan still running from the interrupt would re-arm the timer. */
	disable_irq(kbd->irq);
	regmap_clear_bits(kbd->regmap, LOCOMO_KIC, LOCOMO_KIC_IE);
	timer_delete_sync(&kbd->timer);
	enable_irq(kbd->irq);
}

static void locomokbd_timer_shutdown(void *data)
{
	struct locomokbd *kbd = data;

	timer_shutdown_sync(&kbd->timer);
}

static int locomokbd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct locomokbd *kbd;
	struct input_dev *input;
	int irq, err;

	kbd = devm_kzalloc(dev, sizeof(*kbd), GFP_KERNEL);
	if (!kbd)
		return -ENOMEM;

	kbd->regmap = dev_get_regmap(dev->parent, NULL);
	if (!kbd->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent register map\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	kbd->irq = irq;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	kbd->input = input;
	spin_lock_init(&kbd->lock);
	timer_setup(&kbd->timer, locomokbd_timer_callback, 0);
	kbd->suspend_jiffies = jiffies;

	err = devm_add_action_or_reset(dev, locomokbd_timer_shutdown, kbd);
	if (err)
		return err;

	input->name = "LoCoMo keyboard";
	input->phys = "locomokbd/input0";
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x0001;
	input->id.product = 0x0001;
	input->id.version = 0x0100;
	input->open = locomokbd_open;
	input->close = locomokbd_close;

	err = matrix_keypad_build_keymap(NULL, NULL, KB_ROWS, KB_COLS,
					 kbd->keycode, input);
	if (err)
		return dev_err_probe(dev, err, "failed to build keymap\n");

	__set_bit(EV_REP, input->evbit);
	__set_bit(EV_PWR, input->evbit);
	input_set_drvdata(input, kbd);

	/* The interrupt stays masked in KIC until the device is opened. */
	err = devm_request_irq(dev, irq, locomokbd_interrupt, 0,
			       "locomokbd", kbd);
	if (err)
		return dev_err_probe(dev, err, "failed to request interrupt\n");

	err = input_register_device(input);
	if (err)
		return err;

	if (device_property_read_bool(dev, "wakeup-source")) {
		err = devm_device_init_wakeup(dev);
		if (err)
			return err;
		err = devm_pm_set_wake_irq(dev, irq);
		if (err)
			return err;
	}

	return 0;
}

static const struct of_device_id locomokbd_of_match[] = {
	{ .compatible = "sharp,locomo-keyboard" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomokbd_of_match);

static struct platform_driver locomokbd_driver = {
	.probe = locomokbd_probe,
	.driver = {
		.name = "locomo-keyboard",
		.of_match_table = locomokbd_of_match,
	},
};
module_platform_driver(locomokbd_driver);

MODULE_AUTHOR("John Lenz <lenz@cs.wisc.edu>");
MODULE_DESCRIPTION("LoCoMo keyboard driver");
MODULE_LICENSE("GPL");
