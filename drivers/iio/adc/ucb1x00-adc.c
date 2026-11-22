// SPDX-License-Identifier: GPL-2.0-only
/*
 * IIO provider for the AD0-AD3 inputs of the UCB1x00 codec ADC
 */

#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/mfd/ucb1x00.h>
#include <linux/module.h>
#include <linux/property.h>

/*
 * Full scale of the AD0-AD3 inputs, which the codec divides down to the
 * ADC range internally. 7.5 V is the typical value of the UCB1200 data
 * sheet; the UCB1300 value is inferred from the UCB1200. 6.6 V is the
 * TC35143 conversion of the Sharp SL-5500 software, 330 * x * 2 / 1024
 * in 10 mV units.
 */
#define UCB1200_ADC_FULL_SCALE_MV	7500
#define TC35143_ADC_FULL_SCALE_MV	6600

struct ucb1x00_adc {
	struct ucb1x00 *ucb;
	int full_scale_mv;
};

#define UCB1X00_ADC_CHANNEL(_ch, _input) {			\
	.type = IIO_VOLTAGE,					\
	.indexed = 1,						\
	.channel = (_ch),					\
	.address = (_input),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
	.datasheet_name = "AD" #_ch,				\
}

static const struct iio_chan_spec ucb1x00_adc_channels[] = {
	UCB1X00_ADC_CHANNEL(0, UCB_ADC_INP_AD0),
	UCB1X00_ADC_CHANNEL(1, UCB_ADC_INP_AD1),
	UCB1X00_ADC_CHANNEL(2, UCB_ADC_INP_AD2),
	UCB1X00_ADC_CHANNEL(3, UCB_ADC_INP_AD3),
};

static int ucb1x00_adc_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct ucb1x00_adc *adc = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		/*
		 * ucb1x00_adc_enable() takes the ADC mutex the touchscreen
		 * also uses, so a reading never lands in a touch sample.
		 * The conversion is not synchronised to ADCSYNC: a
		 * synchronised one waits for a pulse with no timeout, and
		 * an LCD sync routed to that pin stops while the panel is
		 * blanked.
		 */
		ucb1x00_adc_enable(adc->ucb);
		*val = ucb1x00_adc_read(adc->ucb, chan->address, UCB_NOSYNC);
		ucb1x00_adc_disable(adc->ucb);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = adc->full_scale_mv;
		*val2 = 10;
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static const struct iio_info ucb1x00_adc_info = {
	.read_raw = ucb1x00_adc_read_raw,
};

static int ucb1x00_adc_add(struct ucb1x00_dev *udev)
{
	struct ucb1x00 *ucb = udev->ucb;
	struct device *mdev = &ucb->mcp->attached_device;
	struct iio_dev *indio_dev;
	struct ucb1x00_adc *adc;
	int ret;

	indio_dev = iio_device_alloc(&ucb->dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	adc->ucb = ucb;
	if (ucb->id == UCB_ID_TC35143)
		adc->full_scale_mv = TC35143_ADC_FULL_SCALE_MV;
	else
		adc->full_scale_mv = UCB1200_ADC_FULL_SCALE_MV;

	/* io-channels phandles point at the codec node. */
	device_set_node(&indio_dev->dev, dev_fwnode(mdev));
	indio_dev->name = "ucb1x00-adc";
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->info = &ucb1x00_adc_info;
	indio_dev->channels = ucb1x00_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(ucb1x00_adc_channels);

	ret = iio_device_register(indio_dev);
	if (ret) {
		iio_device_free(indio_dev);
		return ret;
	}

	udev->priv = indio_dev;
	return 0;
}

static void ucb1x00_adc_remove(struct ucb1x00_dev *udev)
{
	struct iio_dev *indio_dev = udev->priv;

	iio_device_unregister(indio_dev);
	iio_device_free(indio_dev);
}

static struct ucb1x00_driver ucb1x00_adc_driver = {
	.add	= ucb1x00_adc_add,
	.remove	= ucb1x00_adc_remove,
};

static int __init ucb1x00_adc_init(void)
{
	return ucb1x00_register_driver(&ucb1x00_adc_driver);
}
module_init(ucb1x00_adc_init);

static void __exit ucb1x00_adc_exit(void)
{
	ucb1x00_unregister_driver(&ucb1x00_adc_driver);
}
module_exit(ucb1x00_adc_exit);

MODULE_DESCRIPTION("UCB1x00 ADC IIO driver");
MODULE_LICENSE("GPL");
