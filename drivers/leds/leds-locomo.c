// SPDX-License-Identifier: GPL-2.0-only
/*
 * LED blinker outputs of the Sharp LoCoMo companion chip
 *
 * Copyright (C) 2005 John Lenz <lenz@cs.wisc.edu>
 */

#include <linux/leds.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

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
