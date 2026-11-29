// SPDX-License-Identifier: GPL-2.0-only
/*
 * LED blinker outputs of the Sharp LoCoMo companion chip
 *
 * Copyright (C) 2005 John Lenz <lenz@cs.wisc.edu>
 */

#include <linux/bitfield.h>
#include <linux/leds.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

/*
 * TOH and TOL count the on and off phases of the blinker. The SL-C860
 * kernel from Sharp, whose LEDs are not on a LoCoMo, mimics the fast
 * (2/2) and slow (7/7) LoCoMo settings in software with 250 ms and
 * 880 ms phases, so one count is taken as 1/8 s.
 */
#define LOCOMO_LED_STEP_MS	125
#define LOCOMO_LED_MAX_STEPS	FIELD_MAX(LOCOMO_LPT_TOH)
/* Sharp's "normal" blink, used when the caller leaves the choice open. */
#define LOCOMO_LED_DEFAULT_STEPS	4

struct locomo_led {
	struct led_classdev cdev;
	struct regmap *regmap;
	unsigned int reg;
};

static int locomo_led_set(struct led_classdev *cdev, enum led_brightness value)
{
	struct locomo_led *led = container_of(cdev, struct locomo_led, cdev);

	return regmap_write(led->regmap, led->reg,
			    value ? LOCOMO_LPT_TOFH : LOCOMO_LPT_TOFL);
}

/* Returns 0 when the blinker cannot get within half a count of @ms. */
static unsigned int locomo_led_steps(unsigned long ms)
{
	unsigned long steps;

	/* The clamp keeps the rounding from overflowing. */
	steps = DIV_ROUND_CLOSEST(min(ms, (LOCOMO_LED_MAX_STEPS + 1UL) *
					  LOCOMO_LED_STEP_MS),
				  LOCOMO_LED_STEP_MS);

	return steps <= LOCOMO_LED_MAX_STEPS ? steps : 0;
}

/*
 * A rejected request makes the LED core fall back to its software
 * blink timer.
 */
static int locomo_led_blink_set(struct led_classdev *cdev,
				unsigned long *delay_on,
				unsigned long *delay_off)
{
	struct locomo_led *led = container_of(cdev, struct locomo_led, cdev);
	unsigned int on, off;
	int ret;

	if (!*delay_on && !*delay_off) {
		on = LOCOMO_LED_DEFAULT_STEPS;
		off = LOCOMO_LED_DEFAULT_STEPS;
	} else {
		on = locomo_led_steps(*delay_on);
		off = locomo_led_steps(*delay_off);
		if (!on || !off)
			return -EINVAL;
	}

	/*
	 * Sharp's drivers force the output off before loading new phase
	 * counts; whether the blinker needs it is not known.
	 */
	ret = regmap_write(led->regmap, led->reg, LOCOMO_LPT_TOFL);
	if (ret)
		return ret;

	ret = regmap_write(led->regmap, led->reg,
			   FIELD_PREP(LOCOMO_LPT_TOH, on) |
			   FIELD_PREP(LOCOMO_LPT_TOL, off));
	if (ret)
		return ret;

	*delay_on = on * LOCOMO_LED_STEP_MS;
	*delay_off = off * LOCOMO_LED_STEP_MS;

	return 0;
}

static int locomo_leds_probe(struct platform_device *pdev)
{
	static const unsigned int regs[] = { LOCOMO_LPT0, LOCOMO_LPT1 };
	struct device *dev = &pdev->dev;
	struct regmap *regmap;
	int ret;

	regmap = dev_get_regmap(dev->parent, NULL);
	if (!regmap)
		return dev_err_probe(dev, -ENODEV, "no parent register map\n");

	device_for_each_child_node_scoped(dev, child) {
		struct led_init_data init_data = { .fwnode = child };
		struct locomo_led *led;
		u32 reg;

		ret = fwnode_property_read_u32(child, "reg", &reg);
		if (ret || reg >= ARRAY_SIZE(regs))
			return dev_err_probe(dev, -EINVAL,
					     "invalid reg of %pfwP\n", child);

		led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
		if (!led)
			return -ENOMEM;

		led->regmap = regmap;
		led->reg = regs[reg];
		led->cdev.max_brightness = 1;
		led->cdev.brightness_set_blocking = locomo_led_set;
		led->cdev.blink_set = locomo_led_blink_set;

		ret = devm_led_classdev_register_ext(dev, &led->cdev, &init_data);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %pfwP\n",
					     child);
	}

	return 0;
}

static const struct of_device_id locomo_leds_of_match[] = {
	{ .compatible = "sharp,locomo-leds" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_leds_of_match);

static struct platform_driver locomo_leds_driver = {
	.probe = locomo_leds_probe,
	.driver = {
		.name = "locomo-leds",
		.of_match_table = locomo_leds_of_match,
	},
};
module_platform_driver(locomo_leds_driver);

MODULE_AUTHOR("John Lenz <lenz@cs.wisc.edu>");
MODULE_DESCRIPTION("LoCoMo LED driver");
MODULE_LICENSE("GPL");
