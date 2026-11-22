// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX1110/MAX1111/MAX1112/MAX1113 8-bit serial ADCs
 *
 * Wire protocol from drivers/hwmon/max1111.c:
 * Copyright (C) 2004-2005 Richard Purdie
 * Copyright (C) 2008 Marvell International Ltd.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#define MAX1111_CTRL_PD0	BIT(0)
#define MAX1111_CTRL_PD1	BIT(1)
#define MAX1111_CTRL_SGL	BIT(2)
#define MAX1111_CTRL_UNI	BIT(3)
#define MAX1111_CTRL_STR	BIT(7)

struct max1111_chip_info {
	const char *name;
	unsigned int num_channels;
	unsigned int sel_shift;
	int int_vref_mv;
};

struct max1111_state {
	struct spi_device *spi;
	const struct max1111_chip_info *info;
	/* serialises conversions so a control byte is never interleaved */
	struct mutex lock;
	int vref_mv;
};

#define MAX1111_CHANNEL(_ch) {					\
	.type = IIO_VOLTAGE,					\
	.indexed = 1,						\
	.channel = (_ch),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
}

static const struct iio_chan_spec max1111_channels[] = {
	MAX1111_CHANNEL(0),
	MAX1111_CHANNEL(1),
	MAX1111_CHANNEL(2),
	MAX1111_CHANNEL(3),
	MAX1111_CHANNEL(4),
	MAX1111_CHANNEL(5),
	MAX1111_CHANNEL(6),
	MAX1111_CHANNEL(7),
};

static int max1111_convert(struct max1111_state *st, unsigned int channel)
{
	u8 tx = (channel << st->info->sel_shift) | MAX1111_CTRL_STR |
		MAX1111_CTRL_UNI | MAX1111_CTRL_SGL |
		MAX1111_CTRL_PD1 | MAX1111_CTRL_PD0;
	u8 rx[2];
	int ret;

	mutex_lock(&st->lock);
	ret = spi_write_then_read(st->spi, &tx, 1, rx, sizeof(rx));
	mutex_unlock(&st->lock);
	if (ret)
		return ret;

	/*
	 * The result arrives one clock after the control byte, so it
	 * straddles the two received bytes; the leading and trailing
	 * bits are zero on a good transfer.
	 */
	if ((rx[0] & 0xc0) || (rx[1] & 0x3f))
		return -EIO;

	return (rx[0] << 2) | (rx[1] >> 6);
}

static int max1111_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct max1111_state *st = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = max1111_convert(st, chan->channel);
		if (ret < 0)
			return ret;
		*val = ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = st->vref_mv;
		*val2 = 8;
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static const struct iio_info max1111_iio_info = {
	.read_raw = max1111_read_raw,
};

static const struct max1111_chip_info max1110_info = {
	.name = "max1110", .num_channels = 8, .sel_shift = 4, .int_vref_mv = 2048,
};

static const struct max1111_chip_info max1111_info = {
	.name = "max1111", .num_channels = 4, .sel_shift = 5, .int_vref_mv = 2048,
};

static const struct max1111_chip_info max1112_info = {
	.name = "max1112", .num_channels = 8, .sel_shift = 4, .int_vref_mv = 4096,
};

static const struct max1111_chip_info max1113_info = {
	.name = "max1113", .num_channels = 4, .sel_shift = 5, .int_vref_mv = 4096,
};

static int max1111_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct iio_dev *indio_dev;
	struct max1111_state *st;
	int ret;

	/*
	 * drivers/hwmon/max1111.c serves board-file devices with the same
	 * modalias and exports the channel read that their battery code
	 * calls; leave those to it.
	 */
	if (!dev_of_node(dev))
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	st->spi = spi;
	st->info = spi_get_device_match_data(spi);
	if (!st->info)
		return -ENODEV;

	ret = devm_mutex_init(dev, &st->lock);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable_read_voltage(dev, "vref");
	if (ret < 0 && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to get vref voltage\n");
	st->vref_mv = ret > 0 ? ret / 1000 : st->info->int_vref_mv;

	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	indio_dev->name = st->info->name;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &max1111_iio_info;
	indio_dev->channels = max1111_channels;
	indio_dev->num_channels = st->info->num_channels;

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id max1111_of_match[] = {
	{ .compatible = "maxim,max1110", .data = &max1110_info },
	{ .compatible = "maxim,max1111", .data = &max1111_info },
	{ .compatible = "maxim,max1112", .data = &max1112_info },
	{ .compatible = "maxim,max1113", .data = &max1113_info },
	{ }
};
MODULE_DEVICE_TABLE(of, max1111_of_match);

static const struct spi_device_id max1111_id[] = {
	{ "max1110", (kernel_ulong_t)&max1110_info },
	{ "max1111", (kernel_ulong_t)&max1111_info },
	{ "max1112", (kernel_ulong_t)&max1112_info },
	{ "max1113", (kernel_ulong_t)&max1113_info },
	{ }
};
MODULE_DEVICE_TABLE(spi, max1111_id);

static struct spi_driver max1111_driver = {
	.driver = {
		.name = "max1111-adc",
		.of_match_table = max1111_of_match,
	},
	.probe = max1111_probe,
	.id_table = max1111_id,
};
module_spi_driver(max1111_driver);

MODULE_DESCRIPTION("Maxim MAX1110/MAX1111/MAX1112/MAX1113 ADC driver");
MODULE_LICENSE("GPL");
