// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TSC2101 touch screen controller, auxiliary ADC and audio codec
 *
 * The chip is driven through SPI with a 16-bit command word, read flag in
 * bit 15, page in bits 14:11 and register in bits 10:5, followed by 16-bit
 * data words. Reads and writes auto-increment within a page.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/mfd/core.h>
#include <linux/mfd/tsc2101.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/of_irq.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

static const char * const tsc2101_supplies[] = {
	"iovdd", "dvdd", "avdd1", "avdd2", "drvdd", "bvdd",
};

static bool tsc2101_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case TSC2101_REG_X ... TSC2101_REG_Z2:
	case TSC2101_REG_BAT:
	case TSC2101_REG_AUX1 ... TSC2101_REG_TEMP2:
	case TSC2101_REG_ADC ... TSC2101_REG_DELAY:
	case TSC2101_REG_AUDIO_CTRL1 ... TSC2101_REG_CELL_AGC:
		return true;
	default:
		return false;
	}
}

/*
 * Reading a result clears its data-ready flag, and the flags in Audio
 * Control 3, Audio Control 7 and Measurement Configuration clear on read,
 * so only the drivers may read these.
 */
static bool tsc2101_precious_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case TSC2101_REG_X ... TSC2101_REG_TEMP2:
	case TSC2101_REG_MEAS_CONFIG:
	case TSC2101_REG_AUDIO_CTRL3:
	case TSC2101_REG_AUDIO_CTRL7:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config tsc2101_regmap_config = {
	.reg_bits = 16,
	.val_bits = 16,
	.reg_stride = 0x20,
	.max_register = TSC2101_MAX_REGISTER,
	.readable_reg = tsc2101_readable_reg,
	.precious_reg = tsc2101_precious_reg,
	.cache_type = REGCACHE_NONE,
};

static const struct mfd_cell tsc2101_cells[] = {
	MFD_CELL_NAME("tsc2101-ts"),
	MFD_CELL_NAME("tsc2101-adc"),
	MFD_CELL_NAME("tsc2101-codec"),
};

/*
 * Internal reference always on with a 1 ms power-up delay, pen-down mode
 * on PINTDAV, no programmable delay, ADC stopped with pen detection armed.
 */
static int tsc2101_idle(struct tsc2101 *tsc)
{
	struct regmap *map = tsc->regmap;
	int ret;

	ret = regmap_write(map, TSC2101_REG_REF, TSC2101_REF_VREFM |
			   FIELD_PREP(TSC2101_REF_RPWUDL,
				      TSC2101_REF_RPWUDL_1000US));
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_CONFIG, 0);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_STATUS, 0);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_DELAY, 0);
	if (!ret)
		ret = regmap_write(map, TSC2101_REG_ADC, TSC2101_ADC_STOP);

	return ret;
}

static int tsc2101_hw_init(struct tsc2101 *tsc)
{
	struct regmap *map = tsc->regmap;
	int ret;

	ret = regmap_write(map, TSC2101_REG_ADC, TSC2101_ADC_STOP);
	if (ret)
		return ret;
	usleep_range(100, 200);

	ret = regmap_write(map, TSC2101_REG_RESET, TSC2101_RESET_VALUE);
	if (ret)
		return ret;
	usleep_range(100, 200);

	return tsc2101_idle(tsc);
}

static int tsc2101_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct gpio_desc *reset;
	struct tsc2101 *tsc;
	int ret;

	tsc = devm_kzalloc(dev, sizeof(*tsc), GFP_KERNEL);
	if (!tsc)
		return -ENOMEM;

	tsc->dev = dev;
	ret = devm_mutex_init(dev, &tsc->adc_lock);
	if (ret)
		return ret;

	/*
	 * regmap lays the 16-bit words out big-endian in a byte buffer, so
	 * the controller must shift bytes to keep them in wire order.
	 */
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	tsc->regmap = devm_regmap_init_spi(spi, &tsc2101_regmap_config);
	if (IS_ERR(tsc->regmap))
		return dev_err_probe(dev, PTR_ERR(tsc->regmap),
				     "failed to init regmap\n");

	tsc->irq_pintdav = of_irq_get_byname(dev->of_node, "pintdav");
	if (tsc->irq_pintdav <= 0)
		tsc->irq_pintdav = spi->irq;
	if (tsc->irq_pintdav <= 0)
		return dev_err_probe(dev, tsc->irq_pintdav ?: -ENXIO,
				     "no PINTDAV interrupt\n");

	tsc->irq_headset = of_irq_get_byname(dev->of_node, "headset");
	if (tsc->irq_headset == -EPROBE_DEFER)
		return tsc->irq_headset;
	if (tsc->irq_headset < 0)
		tsc->irq_headset = 0;

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(tsc2101_supplies),
					     tsc2101_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(reset))
		return dev_err_probe(dev, PTR_ERR(reset),
				     "failed to get reset GPIO\n");
	if (reset) {
		usleep_range(10, 20);
		gpiod_set_value_cansleep(reset, 0);
		usleep_range(100, 200);
	}

	ret = tsc2101_hw_init(tsc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialise\n");

	spi_set_drvdata(spi, tsc);

	return devm_mfd_add_devices(dev, PLATFORM_DEVID_AUTO, tsc2101_cells,
				    ARRAY_SIZE(tsc2101_cells), NULL, 0, NULL);
}

/* Restore the idle programming before the cells resume */
static int tsc2101_resume(struct device *dev)
{
	return tsc2101_idle(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(tsc2101_pm_ops, NULL, tsc2101_resume);

static const struct of_device_id tsc2101_of_match[] = {
	{ .compatible = "ti,tsc2101" },
	{ }
};
MODULE_DEVICE_TABLE(of, tsc2101_of_match);

static const struct spi_device_id tsc2101_spi_ids[] = {
	{ "tsc2101" },
	{ }
};
MODULE_DEVICE_TABLE(spi, tsc2101_spi_ids);

static struct spi_driver tsc2101_driver = {
	.driver = {
		.name = "tsc2101",
		.of_match_table = tsc2101_of_match,
		.pm = pm_sleep_ptr(&tsc2101_pm_ops),
	},
	.id_table = tsc2101_spi_ids,
	.probe = tsc2101_probe,
};
module_spi_driver(tsc2101_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("TI TSC2101 core driver");
MODULE_LICENSE("GPL");
