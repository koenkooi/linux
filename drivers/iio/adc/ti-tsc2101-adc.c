// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TSC2101 auxiliary ADC
 *
 * Single host-controlled conversions of the battery, auxiliary and
 * temperature inputs. The converter is shared with the touch screen, so a
 * conversion is refused while a pen-down scan is running.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/iio/iio.h>
#include <linux/mfd/tsc2101.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

/* 12 bit, 5-sample median, 1 MHz clock, 1 ms settling; mode added per input */
#define TSC2101_ADC_HOST_CONV	0x0377

struct tsc2101_adc_input {
	unsigned int mode;
	unsigned int status;
	unsigned int reg;
};

static const struct tsc2101_adc_input tsc2101_adc_inputs[] = {
	{ TSC2101_ADC_ADMODE_BAT, TSC2101_STATUS_BSTAT, TSC2101_REG_BAT },
	{ TSC2101_ADC_ADMODE_AUX1, TSC2101_STATUS_AX1STAT, TSC2101_REG_AUX1 },
	{ TSC2101_ADC_ADMODE_AUX2, TSC2101_STATUS_AX2STAT, TSC2101_REG_AUX2 },
	{ TSC2101_ADC_ADMODE_TEMP1, TSC2101_STATUS_T1STAT, TSC2101_REG_TEMP1 },
	{ TSC2101_ADC_ADMODE_TEMP2, TSC2101_STATUS_T2STAT, TSC2101_REG_TEMP2 },
};

#define TSC2101_ADC_CHANNEL(_type, _index, _addr) {		\
	.type = (_type),					\
	.indexed = 1,						\
	.channel = (_index),					\
	.address = (_addr),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
}

static const struct iio_chan_spec tsc2101_adc_channels[] = {
	TSC2101_ADC_CHANNEL(IIO_VOLTAGE, 0, 0),	/* BAT */
	TSC2101_ADC_CHANNEL(IIO_VOLTAGE, 1, 1),	/* AUX1 */
	TSC2101_ADC_CHANNEL(IIO_VOLTAGE, 2, 2),	/* AUX2 */
	TSC2101_ADC_CHANNEL(IIO_TEMP, 0, 3),	/* TEMP1 */
	TSC2101_ADC_CHANNEL(IIO_TEMP, 1, 4),	/* TEMP2 */
};

static int tsc2101_adc_convert(struct tsc2101 *tsc,
			       const struct tsc2101_adc_input *in, int *val)
{
	struct regmap *map = tsc->regmap;
	unsigned int status, data;
	int ret, ret2;

	/* Reading the result clears a stale data-ready flag */
	ret = regmap_read(map, in->reg, &data);
	if (ret)
		return ret;

	ret = regmap_write(map, TSC2101_REG_ADC, TSC2101_ADC_HOST_CONV |
			   FIELD_PREP(TSC2101_ADC_ADMODE, in->mode));
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(map, TSC2101_REG_STATUS, status,
				       status & in->status, 200, 50000);
	if (!ret)
		ret = regmap_read(map, in->reg, &data);

	ret2 = regmap_write(map, TSC2101_REG_ADC, TSC2101_ADC_STOP);
	if (ret)
		return ret;
	if (ret2)
		return ret2;

	*val = data & 0xfff;

	return 0;
}

static int tsc2101_adc_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct tsc2101 *tsc = iio_device_get_drvdata(indio_dev);
	int ret;

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	mutex_lock(&tsc->adc_lock);
	if (tsc->ts_scanning)
		ret = -EBUSY;
	else
		ret = tsc2101_adc_convert(tsc,
					  &tsc2101_adc_inputs[chan->address],
					  val);
	mutex_unlock(&tsc->adc_lock);

	return ret ? ret : IIO_VAL_INT;
}

static const struct iio_info tsc2101_adc_info = {
	.read_raw = tsc2101_adc_read_raw,
};

static int tsc2101_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tsc2101 *tsc = dev_get_drvdata(dev->parent);
	struct iio_dev *indio_dev;

	if (!tsc)
		return -EPROBE_DEFER;

	/* Consumers reference the ADC through the parent's node */
	device_set_of_node_from_dev(dev, dev->parent);

	indio_dev = devm_iio_device_alloc(dev, 0);
	if (!indio_dev)
		return -ENOMEM;

	iio_device_set_drvdata(indio_dev, tsc);
	indio_dev->name = "tsc2101";
	indio_dev->info = &tsc2101_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = tsc2101_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(tsc2101_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static struct platform_driver tsc2101_adc_driver = {
	.driver = {
		.name = "tsc2101-adc",
	},
	.probe = tsc2101_adc_probe,
};
module_platform_driver(tsc2101_adc_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("TI TSC2101 auxiliary ADC driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:tsc2101-adc");
