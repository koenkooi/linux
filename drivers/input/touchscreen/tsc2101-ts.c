// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TSC2101 touch screen
 *
 * A pen-down edge on PINTDAV starts a chip-controlled X, Y, Z1, Z2 scan.
 * The scan results are then polled until the pen status bit drops, and
 * PINTDAV goes back to pen-detect mode.
 */

#include <linux/bitfield.h>
#include <linux/input.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/math64.h>
#include <linux/mfd/tsc2101.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define TSC2101_TS_POLL_MS	8
#define TSC2101_TS_MAX_VALUE	0xfff
/* 12-bit full scale, for the X-plate resistance formula */
#define TSC2101_TS_FULL_SCALE	4096

/* X, Y, Z1, Z2 scan, 12 bit, 9-sample median, 2 MHz clock, 1 ms settling */
#define TSC2101_ADC_SCAN	0x8ba7

struct tsc2101_ts {
	struct tsc2101 *tsc;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct delayed_work work;
	u32 x_plate_ohms;
	u32 max_rt;
	bool opened;
	bool skip_sample;
};

static bool tsc2101_ts_pen_down(struct tsc2101_ts *ts)
{
	unsigned int val;
	int i;

	for (i = 0; i < 3; i++) {
		if (regmap_read(ts->tsc->regmap, TSC2101_REG_ADC, &val))
			return false;
		if (val & TSC2101_ADC_PSTCM)
			return true;
	}

	return false;
}

/* Back to pen detection. Called with adc_lock held. */
static void tsc2101_ts_idle(struct tsc2101_ts *ts)
{
	struct regmap *map = ts->tsc->regmap;
	u16 buf[4];
	unsigned int val;

	regmap_write(map, TSC2101_REG_ADC, TSC2101_ADC_STOP);
	regmap_read_poll_timeout(map, TSC2101_REG_ADC, val,
				 val & TSC2101_ADC_ADST, 100, 10000);
	regmap_write(map, TSC2101_REG_STATUS,
		     FIELD_PREP(TSC2101_STATUS_PINTDAV,
				TSC2101_STATUS_PINTDAV_PEN));
	/* Drain the result registers so no stale data is pending */
	regmap_read(map, TSC2101_REG_BAT, &val);
	regmap_bulk_read(map, TSC2101_REG_X, buf, ARRAY_SIZE(buf));

	ts->tsc->ts_scanning = false;
}

static void tsc2101_ts_release(struct tsc2101_ts *ts)
{
	input_report_abs(ts->input, ABS_PRESSURE, 0);
	input_report_key(ts->input, BTN_TOUCH, 0);
	input_sync(ts->input);
}

/*
 * Touch resistance in ohms when the X-plate resistance is known. Otherwise
 * the vendor driver's raw estimate (Z2 / (Z1 + 1) - 1) * X, with its integer
 * quotient, so touchscreen-max-pressure takes the vendor limit unchanged.
 */
static s64 tsc2101_ts_resistance(struct tsc2101_ts *ts, u32 x, u32 z1, u32 z2)
{
	if (!ts->x_plate_ohms)
		return ((s64)(z2 / (z1 + 1)) - 1) * x;

	if (!z1 || z2 <= z1)
		return 0;

	return div_u64((u64)ts->x_plate_ohms * x * (z2 - z1),
		       z1 * TSC2101_TS_FULL_SCALE);
}

static void tsc2101_ts_sample(struct tsc2101_ts *ts)
{
	u16 buf[4];
	u32 x, y, z1, z2;
	s64 rt;

	if (regmap_bulk_read(ts->tsc->regmap, TSC2101_REG_X, buf,
			     ARRAY_SIZE(buf)))
		return;

	x = buf[0];
	y = buf[1];
	z1 = buf[2];
	z2 = buf[3];

	if (!x || x >= TSC2101_TS_MAX_VALUE || !y || y >= TSC2101_TS_MAX_VALUE)
		return;

	rt = tsc2101_ts_resistance(ts, x, z1, z2);
	if (rt >= ts->max_rt)
		return;

	touchscreen_report_pos(ts->input, &ts->prop, x, y, false);
	input_report_abs(ts->input, ABS_PRESSURE,
			 ts->max_rt - max_t(s64, rt, 0));
	input_report_key(ts->input, BTN_TOUCH, 1);
	input_sync(ts->input);
}

static void tsc2101_ts_work(struct work_struct *work)
{
	struct tsc2101_ts *ts = container_of(to_delayed_work(work),
					     struct tsc2101_ts, work);
	struct tsc2101 *tsc = ts->tsc;

	mutex_lock(&tsc->adc_lock);

	if (!tsc2101_ts_pen_down(ts)) {
		tsc2101_ts_release(ts);
		tsc2101_ts_idle(ts);
		mutex_unlock(&tsc->adc_lock);
		enable_irq(tsc->irq_pintdav);
		return;
	}

	/* The first results after the scan starts are not complete yet */
	if (ts->skip_sample)
		ts->skip_sample = false;
	else
		tsc2101_ts_sample(ts);

	mutex_unlock(&tsc->adc_lock);

	schedule_delayed_work(&ts->work, msecs_to_jiffies(TSC2101_TS_POLL_MS));
}

static irqreturn_t tsc2101_ts_irq(int irq, void *dev_id)
{
	struct tsc2101_ts *ts = dev_id;
	struct tsc2101 *tsc = ts->tsc;
	struct regmap *map = tsc->regmap;
	unsigned int val;

	mutex_lock(&tsc->adc_lock);

	if (!ts->opened || tsc->ts_scanning || !tsc2101_ts_pen_down(ts)) {
		mutex_unlock(&tsc->adc_lock);
		return IRQ_HANDLED;
	}

	/* PINTDAV toggles per conversion while scanning; poll instead */
	disable_irq_nosync(irq);
	tsc->ts_scanning = true;
	ts->skip_sample = true;

	regmap_write(map, TSC2101_REG_ADC, TSC2101_ADC_SCAN);
	regmap_write(map, TSC2101_REG_STATUS,
		     FIELD_PREP(TSC2101_STATUS_PINTDAV,
				TSC2101_STATUS_PINTDAV_DAV));
	regmap_read(map, TSC2101_REG_BAT, &val);

	mutex_unlock(&tsc->adc_lock);

	schedule_delayed_work(&ts->work, msecs_to_jiffies(TSC2101_TS_POLL_MS));

	return IRQ_HANDLED;
}

static void tsc2101_ts_start(struct tsc2101_ts *ts)
{
	enable_irq(ts->tsc->irq_pintdav);
}

static void tsc2101_ts_stop(struct tsc2101_ts *ts)
{
	struct tsc2101 *tsc = ts->tsc;

	disable_irq(tsc->irq_pintdav);
	cancel_delayed_work_sync(&ts->work);

	mutex_lock(&tsc->adc_lock);
	if (tsc->ts_scanning) {
		tsc2101_ts_release(ts);
		tsc2101_ts_idle(ts);
		/* Undo the disable taken when the scan started */
		enable_irq(tsc->irq_pintdav);
	}
	mutex_unlock(&tsc->adc_lock);
}

static int tsc2101_ts_open(struct input_dev *input)
{
	struct tsc2101_ts *ts = input_get_drvdata(input);

	mutex_lock(&ts->tsc->adc_lock);
	ts->opened = true;
	mutex_unlock(&ts->tsc->adc_lock);

	tsc2101_ts_start(ts);

	return 0;
}

static void tsc2101_ts_close(struct input_dev *input)
{
	struct tsc2101_ts *ts = input_get_drvdata(input);

	tsc2101_ts_stop(ts);

	mutex_lock(&ts->tsc->adc_lock);
	ts->opened = false;
	mutex_unlock(&ts->tsc->adc_lock);
}

/* The poll would otherwise run on a suspended SPI controller */
static int tsc2101_ts_suspend(struct device *dev)
{
	struct tsc2101_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	if (input_device_enabled(ts->input))
		tsc2101_ts_stop(ts);

	return 0;
}

static int tsc2101_ts_resume(struct device *dev)
{
	struct tsc2101_ts *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);
	if (input_device_enabled(ts->input))
		tsc2101_ts_start(ts);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tsc2101_ts_pm_ops, tsc2101_ts_suspend,
				tsc2101_ts_resume);

static int tsc2101_ts_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tsc2101 *tsc = dev_get_drvdata(dev->parent);
	struct input_dev *input;
	struct tsc2101_ts *ts;
	int ret;

	if (!tsc)
		return -EPROBE_DEFER;

	device_set_of_node_from_dev(dev, dev->parent);

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->tsc = tsc;
	INIT_DELAYED_WORK(&ts->work, tsc2101_ts_work);

	device_property_read_u32(dev, "touchscreen-x-plate-ohms",
				 &ts->x_plate_ohms);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "TSC2101 touchscreen";
	input->id.bustype = BUS_SPI;
	input->open = tsc2101_ts_open;
	input->close = tsc2101_ts_close;

	input_set_capability(input, EV_KEY, BTN_TOUCH);
	input_set_abs_params(input, ABS_X, 0, TSC2101_TS_MAX_VALUE, 0, 0);
	input_set_abs_params(input, ABS_Y, 0, TSC2101_TS_MAX_VALUE, 0, 0);
	input_set_abs_params(input, ABS_PRESSURE, 0, U16_MAX, 0, 0);
	touchscreen_parse_properties(input, false, &ts->prop);

	ts->max_rt = input_abs_get_max(input, ABS_PRESSURE);
	if (!ts->max_rt)
		return dev_err_probe(dev, -EINVAL,
				     "touchscreen-max-pressure is 0\n");

	ts->input = input;
	input_set_drvdata(input, ts);
	platform_set_drvdata(pdev, ts);

	ret = devm_request_threaded_irq(dev, tsc->irq_pintdav, NULL,
					tsc2101_ts_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"tsc2101-ts", ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request PINTDAV\n");

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register input\n");

	return 0;
}

static struct platform_driver tsc2101_ts_driver = {
	.driver = {
		.name = "tsc2101-ts",
		.pm = pm_sleep_ptr(&tsc2101_ts_pm_ops),
	},
	.probe = tsc2101_ts_probe,
};
module_platform_driver(tsc2101_ts_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("TI TSC2101 touch screen driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:tsc2101-ts");
