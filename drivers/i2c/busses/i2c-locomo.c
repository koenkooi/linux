// SPDX-License-Identifier: GPL-2.0-only
/*
 * Two-wire DAC bus of the Sharp LoCoMo companion chip
 *
 * The chip has no I2C controller: its DAC register drives the SCL and SDA
 * pins directly and reads SDA back, which is enough for i2c-algo-bit.
 *
 * The vendor code drove the same pins by hand but sampled its own SDA
 * output bit where it meant to check the acknowledge, so it never saw a
 * NAK; the read-back bit has not been exercised by any known code.
 */

#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

struct locomo_i2c {
	struct i2c_adapter adap;
	struct i2c_algo_bit_data bit;
	struct regmap *regmap;
};

static void locomo_i2c_setsda(void *data, int state)
{
	struct locomo_i2c *li = data;

	regmap_assign_bits(li->regmap, LOCOMO_DAC, LOCOMO_DAC_SDAOEB, state);
}

static void locomo_i2c_setscl(void *data, int state)
{
	struct locomo_i2c *li = data;

	regmap_assign_bits(li->regmap, LOCOMO_DAC, LOCOMO_DAC_SCLOEB, state);
}

static int locomo_i2c_getsda(void *data)
{
	struct locomo_i2c *li = data;

	return regmap_test_bits(li->regmap, LOCOMO_DAC, LOCOMO_DAC_SDA) > 0;
}

static int locomo_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct locomo_i2c *li;
	int ret;

	li = devm_kzalloc(dev, sizeof(*li), GFP_KERNEL);
	if (!li)
		return -ENOMEM;

	li->regmap = dev_get_regmap(dev->parent, NULL);
	if (!li->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent register map\n");

	/* Both lines released, the idle state of the bus. */
	ret = regmap_set_bits(li->regmap, LOCOMO_DAC,
			      LOCOMO_DAC_SCLOEB | LOCOMO_DAC_SDAOEB);
	if (ret)
		return ret;

	li->bit.data = li;
	li->bit.setsda = locomo_i2c_setsda;
	li->bit.setscl = locomo_i2c_setscl;
	li->bit.getsda = locomo_i2c_getsda;
	/*
	 * SCL cannot be read back. The vendor code held each clock phase
	 * for about 5 us, a standard mode bus.
	 */
	li->bit.udelay = 5;
	li->bit.timeout = HZ / 10;

	li->adap.owner = THIS_MODULE;
	li->adap.algo_data = &li->bit;
	li->adap.dev.parent = dev;
	li->adap.dev.of_node = dev->of_node;
	strscpy(li->adap.name, dev_name(dev), sizeof(li->adap.name));

	ret = i2c_bit_add_bus(&li->adap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add adapter\n");

	platform_set_drvdata(pdev, li);

	return 0;
}

static void locomo_i2c_remove(struct platform_device *pdev)
{
	struct locomo_i2c *li = platform_get_drvdata(pdev);

	i2c_del_adapter(&li->adap);
}

static const struct of_device_id locomo_i2c_of_match[] = {
	{ .compatible = "sharp,locomo-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_i2c_of_match);

static struct platform_driver locomo_i2c_driver = {
	.probe = locomo_i2c_probe,
	.remove = locomo_i2c_remove,
	.driver = {
		.name = "locomo-i2c",
		.of_match_table = locomo_i2c_of_match,
	},
};
module_platform_driver(locomo_i2c_driver);

MODULE_DESCRIPTION("Sharp LoCoMo DAC bus driver");
MODULE_LICENSE("GPL");
