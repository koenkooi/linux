// SPDX-License-Identifier: GPL-2.0-only
/*
 * Frontlight of the Sharp LoCoMo companion chip
 *
 * Copyright 2005 John Lenz <lenz@cs.wisc.edu>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

/*
 * The five levels of the vendor kernels, as PWM duty, voltage range
 * select and PWM cycle. The vendor code notes that its mains and battery
 * tables come out the same.
 */
static const struct {
	u16 duty;
	u8 vr;
	u16 cycle;
} locomo_bl_levels[] = {
	{   0, 0, 161 },
	{ 117, 0, 161 },
	{ 163, 0, 148 },
	{ 194, 0, 161 },
	{ 194, 1, 161 },
};

#define LOCOMO_BL_MAX		(ARRAY_SIZE(locomo_bl_levels) - 1)
#define LOCOMO_BL_DEFAULT	2

struct locomo_bl {
	struct regmap *regmap;
	struct gpio_desc *vr;
};

static int locomo_bl_update_status(struct backlight_device *bd)
{
	struct locomo_bl *bl = bl_get_data(bd);
	int level = backlight_get_brightness(bd);
	int ret;

	if (level > LOCOMO_BL_MAX)
		return -EINVAL;

	gpiod_set_value_cansleep(bl->vr, locomo_bl_levels[level].vr);

	/* The PWM is stopped while its duty changes. */
	ret = regmap_write(bl->regmap, LOCOMO_ALS, locomo_bl_levels[level].cycle);
	if (ret)
		return ret;
	usleep_range(100, 200);
	ret = regmap_write(bl->regmap, LOCOMO_ALD, locomo_bl_levels[level].duty);
	if (ret)
		return ret;

	return regmap_write(bl->regmap, LOCOMO_ALS,
			    locomo_bl_levels[level].cycle | LOCOMO_ALS_EN);
}

static const struct backlight_ops locomo_bl_ops = {
	.options	= BL_CORE_SUSPENDRESUME,
	.update_status	= locomo_bl_update_status,
};

static int locomo_bl_probe(struct platform_device *pdev)
{
	struct backlight_properties props = {
		.type		= BACKLIGHT_RAW,
		.max_brightness	= LOCOMO_BL_MAX,
		.brightness	= LOCOMO_BL_DEFAULT,
		.scale		= BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &pdev->dev;
	struct backlight_device *bd;
	struct locomo_bl *bl;
	u32 level;

	bl = devm_kzalloc(dev, sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return -ENOMEM;

	bl->regmap = dev_get_regmap(dev->parent, NULL);
	if (!bl->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent register map\n");

	bl->vr = devm_gpiod_get(dev, "vr", GPIOD_OUT_LOW);
	if (IS_ERR(bl->vr))
		return dev_err_probe(dev, PTR_ERR(bl->vr),
				     "failed to get VR GPIO\n");

	/*
	 * A panel that links to the frontlight switches it on once its rails
	 * are up and off before they drop, so it starts off here; resume then
	 * keeps whatever state the panel left it in.
	 */
	if (dev->of_node && dev->of_node->phandle)
		props.power = BACKLIGHT_POWER_OFF;

	if (!device_property_read_u32(dev, "default-brightness-level", &level)) {
		if (level > LOCOMO_BL_MAX)
			return dev_err_probe(dev, -EINVAL,
					     "default-brightness-level %u out of range\n",
					     level);
		props.brightness = level;
	}

	bd = devm_backlight_device_register(dev, dev_name(dev), dev, bl,
					    &locomo_bl_ops, &props);
	if (IS_ERR(bd))
		return dev_err_probe(dev, PTR_ERR(bd),
				     "failed to register backlight\n");

	platform_set_drvdata(pdev, bd);

	return backlight_update_status(bd);
}

static void locomo_bl_shutdown(struct platform_device *pdev)
{
	struct backlight_device *bd = platform_get_drvdata(pdev);

	bd->props.power = BACKLIGHT_POWER_OFF;
	backlight_update_status(bd);
}

static const struct of_device_id locomo_bl_of_match[] = {
	{ .compatible = "sharp,locomo-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_bl_of_match);

static struct platform_driver locomo_bl_driver = {
	.probe = locomo_bl_probe,
	.shutdown = locomo_bl_shutdown,
	.driver = {
		.name = "locomo-backlight",
		.of_match_table = locomo_bl_of_match,
	},
};
module_platform_driver(locomo_bl_driver);

MODULE_AUTHOR("John Lenz <lenz@cs.wisc.edu>, Pavel Machek <pavel@ucw.cz>");
MODULE_DESCRIPTION("LoCoMo frontlight driver");
MODULE_LICENSE("GPL");
