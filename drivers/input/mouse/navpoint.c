// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics NavPoint touchpad, an SPI target device.
 *
 * Copyright (C) 2012 Paul Parsons <lost.distance@yahoo.com>
 *
 * The module generates the clock and frame signals of its SPI link itself and
 * pushes packets of the Synaptics Modular Embedded Protocol to the host.
 * Receive transfers are kept queued back to back and their words are fed into
 * one byte stream, so a packet may span transfers; the parser finds the next
 * packet again after a lost byte by skipping anything that is not a header.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>

/*
 * Module packet header: bits 2:0 are the number of bytes that follow, bits
 * 4:3 the control field and bits 7:5 the module address.
 */
#define NAVPOINT_HEADER_LENGTH(byte)	((byte) & 0x07)

#define NAVPOINT_PKT_ABSOLUTE		0x0e
#define NAVPOINT_PKT_HELLO		0x19

/*
 * The module does not implement the coordinate range query of the protocol,
 * so these are the limits seen in practice.
 */
#define NAVPOINT_X_MIN			1278
#define NAVPOINT_X_MAX			5340
#define NAVPOINT_Y_MIN			1572
#define NAVPOINT_Y_MAX			4396
#define NAVPOINT_PRESSURE_MAX		255

/*
 * Receive errors are transient on a link the module clocks on its own. Only
 * a long unbroken run of them is taken to be a fault.
 */
#define NAVPOINT_MAX_ERRORS		100

/* Aborting misses a transfer that is only just being started, so retry */
#define NAVPOINT_STOP_STEP_MS		10
#define NAVPOINT_STOP_TRIES		100

/*
 * The byte stream does not depend on the word size as long as each word is
 * split high byte first, which is the order of the bytes on the wire.
 */
#define NAVPOINT_BITS_PER_WORD		16
#define NAVPOINT_WORD_BYTES		(NAVPOINT_BITS_PER_WORD / 8)

/*
 * A transfer ends at the first interrupt that delivered data, so it rarely
 * fills even one Rx FIFO. A second transfer is always queued behind the
 * current one, so the controller can start it without waiting for the
 * completion handler of the first.
 */
#define NAVPOINT_RX_WORDS		16
#define NAVPOINT_RX_MSGS		2

struct navpoint;

struct navpoint_rx {
	struct spi_message	msg;
	struct spi_transfer	xfer;
	void			*buf;
	struct navpoint		*navpoint;
};

struct navpoint {
	struct spi_device	*spi;
	struct input_dev	*input;
	struct regulator	*vdd;
	bool			powered;

	struct navpoint_rx	rx[NAVPOINT_RX_MSGS];
	struct completion	done;
	atomic_t		in_flight;
	bool			stopping;
	bool			wedged;
	unsigned int		errors;

	/* Packet parser state, kept across transfers */
	u8			data[1 + NAVPOINT_HEADER_LENGTH(0xff)];
	unsigned int		index;
	unsigned int		length;

	/* Link statistics since the last start, reported on stop */
	unsigned int		packets;
	unsigned int		hellos;
	unsigned int		unknown;
	unsigned int		resyncs;
	unsigned int		errors_total;
};

static void navpoint_release(struct navpoint *navpoint)
{
	input_report_key(navpoint->input, BTN_TOUCH, 0);
	input_report_key(navpoint->input, BTN_TOOL_FINGER, 0);
	input_report_key(navpoint->input, BTN_LEFT, 0);
	input_sync(navpoint->input);
}

static void navpoint_packet(struct navpoint *navpoint)
{
	const u8 *data = navpoint->data;
	int finger, gesture, x, y, z;

	switch (data[0]) {
	case NAVPOINT_PKT_ABSOLUTE:
		navpoint->packets++;

		finger = data[1] & 0x01;
		gesture = data[1] & 0x02;
		x = ((data[2] & 0x1f) << 8) | data[3];
		y = ((data[4] & 0x1f) << 8) | data[5];
		z = data[6];

		input_report_key(navpoint->input, BTN_TOUCH, finger);
		input_report_key(navpoint->input, BTN_TOOL_FINGER, finger);
		input_report_key(navpoint->input, BTN_LEFT, gesture);
		if (finger) {
			input_report_abs(navpoint->input, ABS_X, x);
			input_report_abs(navpoint->input, ABS_Y, y);
		}
		input_report_abs(navpoint->input, ABS_PRESSURE, z);
		input_sync(navpoint->input);
		break;

	case NAVPOINT_PKT_HELLO:
		if ((data[1] & 0xf0) == 0x10) {
			/*
			 * The module sends this after power-up and after it
			 * resets itself, which ends any touch in progress.
			 */
			navpoint->hellos++;
			dev_dbg(&navpoint->spi->dev, "hello %02x\n", data[1]);
			navpoint_release(navpoint);
			break;
		}
		fallthrough;
	default:
		navpoint->unknown++;
		dev_dbg_ratelimited(&navpoint->spi->dev,
				    "spurious packet: %*ph\n",
				    (int)navpoint->length, data);
		break;
	}
}

/*
 * Only the headers this module is known to send start a packet. Payload
 * bytes taken for a header after a lost byte are dropped one at a time
 * until a real header or an idle byte comes along.
 */
static bool navpoint_is_header(u8 byte)
{
	return byte == NAVPOINT_PKT_ABSOLUTE || byte == NAVPOINT_PKT_HELLO ||
	       NAVPOINT_HEADER_LENGTH(byte) == 0;
}

static void navpoint_feed(struct navpoint *navpoint, u8 byte)
{
	if (!navpoint->index) {
		/* Idle bytes between packets, including the pad byte */
		if (byte == 0x00 || byte == 0xff)
			return;

		if (!navpoint_is_header(byte)) {
			navpoint->resyncs++;
			dev_dbg_ratelimited(&navpoint->spi->dev,
					    "unexpected byte %02x\n", byte);
			return;
		}

		navpoint->length = NAVPOINT_HEADER_LENGTH(byte) + 1;
	}

	navpoint->data[navpoint->index++] = byte;

	if (navpoint->index == navpoint->length) {
		navpoint_packet(navpoint);
		navpoint->index = 0;
	}
}

static void navpoint_feed_words(struct navpoint *navpoint, const void *buf,
				unsigned int len)
{
	unsigned int i, shift;
	u32 word;

	for (i = 0; i + NAVPOINT_WORD_BYTES <= len; i += NAVPOINT_WORD_BYTES) {
		if (NAVPOINT_WORD_BYTES == 4)
			word = *(const u32 *)(buf + i);
		else
			word = *(const u16 *)(buf + i);

		for (shift = NAVPOINT_BITS_PER_WORD; shift; shift -= 8)
			navpoint_feed(navpoint, word >> (shift - 8));
	}
}

static void navpoint_complete(void *context);

static int navpoint_submit(struct navpoint *navpoint, struct navpoint_rx *rx)
{
	/*
	 * Rebuild the message every time: the controller shortens the transfer
	 * to the length of the burst that arrived.
	 */
	spi_message_init(&rx->msg);
	memset(&rx->xfer, 0, sizeof(rx->xfer));
	rx->xfer.rx_buf = rx->buf;
	rx->xfer.len = NAVPOINT_RX_WORDS * NAVPOINT_WORD_BYTES;
	rx->xfer.bits_per_word = NAVPOINT_BITS_PER_WORD;
	spi_message_add_tail(&rx->xfer, &rx->msg);
	rx->msg.complete = navpoint_complete;
	rx->msg.context = rx;

	return spi_async(navpoint->spi, &rx->msg);
}

static void navpoint_put(struct navpoint *navpoint)
{
	if (atomic_dec_and_test(&navpoint->in_flight))
		complete_all(&navpoint->done);
}

/*
 * Completions of both messages run one after the other from the controller's
 * message pump, in queue order, so the parser needs no locking against them.
 */
static void navpoint_complete(void *context)
{
	struct navpoint_rx *rx = context;
	struct navpoint *navpoint = rx->navpoint;
	struct device *dev = &navpoint->spi->dev;
	int status = rx->msg.status;
	int error;

	if (status) {
		if (READ_ONCE(navpoint->stopping) || status == -ESHUTDOWN)
			goto out;

		/* Bytes are missing, so the packet being collected is lost */
		navpoint->index = 0;
		navpoint->errors_total++;
		navpoint_release(navpoint);

		dev_err_ratelimited(dev, "receive failed: %d\n", status);
		if (++navpoint->errors >= NAVPOINT_MAX_ERRORS) {
			dev_err(dev, "giving up after %u receive errors\n",
				navpoint->errors);
			goto out;
		}
	} else {
		navpoint->errors = 0;
		navpoint_feed_words(navpoint, rx->buf, rx->xfer.len);
	}

	if (READ_ONCE(navpoint->stopping))
		goto out;

	error = navpoint_submit(navpoint, rx);
	if (!error)
		return;

	dev_err(dev, "cannot queue receive: %d\n", error);
out:
	navpoint_put(navpoint);
}

/*
 * Stop receiving. Each abort ends only the transfer that is current, after
 * which the controller starts the other queued one, and an abort that lands
 * between two transfers does nothing, so keep aborting until both are back.
 *
 * A message the controller still owns must never be reused or freed, so
 * when one does not come back the device is given up on instead.
 */
static void navpoint_stop_rx(struct navpoint *navpoint)
{
	unsigned long step = msecs_to_jiffies(NAVPOINT_STOP_STEP_MS);
	unsigned int i;

	if (navpoint->wedged)
		return;

	WRITE_ONCE(navpoint->stopping, true);

	for (i = 0; i < NAVPOINT_STOP_TRIES; i++) {
		spi_target_abort(navpoint->spi);
		if (wait_for_completion_timeout(&navpoint->done, step))
			return;
	}

	WRITE_ONCE(navpoint->wedged, true);
	dev_err(&navpoint->spi->dev,
		"receive did not stop, the device is unusable until reboot\n");
}

static void navpoint_stop(struct navpoint *navpoint)
{
	if (navpoint->powered) {
		regulator_disable(navpoint->vdd);
		navpoint->powered = false;
	}

	navpoint_stop_rx(navpoint);
	if (navpoint->wedged)
		return;

	navpoint->index = 0;
	navpoint_release(navpoint);

	dev_dbg(&navpoint->spi->dev,
		"%u packets, %u hellos, %u unknown, %u resyncs, %u errors\n",
		navpoint->packets, navpoint->hellos, navpoint->unknown,
		navpoint->resyncs, navpoint->errors_total);
}

/* The SPI side is queued before the module is powered, so no packet is missed */
static int navpoint_start(struct navpoint *navpoint)
{
	unsigned int i;
	int error;

	if (navpoint->wedged || atomic_read(&navpoint->in_flight))
		return -EBUSY;

	WRITE_ONCE(navpoint->stopping, false);
	navpoint->errors = 0;
	navpoint->index = 0;
	navpoint->packets = 0;
	navpoint->hellos = 0;
	navpoint->unknown = 0;
	navpoint->resyncs = 0;
	navpoint->errors_total = 0;
	reinit_completion(&navpoint->done);

	for (i = 0; i < NAVPOINT_RX_MSGS; i++) {
		atomic_inc(&navpoint->in_flight);
		error = navpoint_submit(navpoint, &navpoint->rx[i]);
		if (error) {
			atomic_dec(&navpoint->in_flight);
			dev_err(&navpoint->spi->dev,
				"cannot queue receive: %d\n", error);
			goto err_stop;
		}
	}

	error = regulator_enable(navpoint->vdd);
	if (error) {
		dev_err(&navpoint->spi->dev, "cannot enable vdd: %d\n", error);
		goto err_stop;
	}
	navpoint->powered = true;

	return 0;

err_stop:
	if (i)
		navpoint_stop_rx(navpoint);
	return error;
}

static int navpoint_open(struct input_dev *input)
{
	return navpoint_start(input_get_drvdata(input));
}

static void navpoint_close(struct input_dev *input)
{
	navpoint_stop(input_get_drvdata(input));
}

/*
 * Registered first, so it runs after the input device is gone and has stopped
 * the receiver. The messages and their buffers are leaked when the controller
 * never gave them back, because it would write to them later.
 */
static void navpoint_free(void *data)
{
	struct navpoint *navpoint = data;
	unsigned int i;

	if (navpoint->wedged) {
		dev_err(&navpoint->spi->dev,
			"leaking the receive messages still owned by the SPI controller\n");
		return;
	}

	for (i = 0; i < NAVPOINT_RX_MSGS; i++)
		kfree(navpoint->rx[i].buf);
	kfree(navpoint);
}

static int navpoint_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct navpoint *navpoint;
	struct input_dev *input;
	unsigned int i;
	int error;

	if (!spi_controller_is_target(spi->controller))
		return dev_err_probe(dev, -EINVAL,
				     "the parent is not an SPI target controller\n");

	navpoint = kzalloc_obj(*navpoint);
	if (!navpoint)
		return -ENOMEM;

	navpoint->spi = spi;
	error = devm_add_action_or_reset(dev, navpoint_free, navpoint);
	if (error)
		return error;

	/* Separate allocations: receive buffers must not share cache lines */
	for (i = 0; i < NAVPOINT_RX_MSGS; i++) {
		navpoint->rx[i].navpoint = navpoint;
		navpoint->rx[i].buf = kcalloc(NAVPOINT_RX_WORDS,
					      NAVPOINT_WORD_BYTES, GFP_KERNEL);
		if (!navpoint->rx[i].buf)
			return -ENOMEM;
	}

	init_completion(&navpoint->done);
	atomic_set(&navpoint->in_flight, 0);

	navpoint->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(navpoint->vdd))
		return dev_err_probe(dev, PTR_ERR(navpoint->vdd),
				     "cannot get vdd supply\n");

	/*
	 * Nothing is ever sent to the module, although its data input is
	 * wired, so SPI_NO_TX is driver policy rather than a DT property.
	 */
	spi->mode = SPI_MODE_1 | SPI_NO_TX;
	spi->bits_per_word = NAVPOINT_BITS_PER_WORD;
	error = spi_setup(spi);
	if (error)
		return dev_err_probe(dev, error, "cannot set up SPI\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	navpoint->input = input;

	input->name = "Synaptics NavPoint";
	input->phys = "navpoint/input0";
	input->id.bustype = BUS_SPI;
	input->open = navpoint_open;
	input->close = navpoint_close;

	__set_bit(EV_KEY, input->evbit);
	__set_bit(BTN_LEFT, input->keybit);
	__set_bit(BTN_TOUCH, input->keybit);
	__set_bit(BTN_TOOL_FINGER, input->keybit);

	__set_bit(EV_ABS, input->evbit);
	input_set_abs_params(input, ABS_X, NAVPOINT_X_MIN, NAVPOINT_X_MAX, 0, 0);
	input_set_abs_params(input, ABS_Y, NAVPOINT_Y_MIN, NAVPOINT_Y_MAX, 0, 0);
	input_set_abs_params(input, ABS_PRESSURE, 0, NAVPOINT_PRESSURE_MAX, 0, 0);

	__set_bit(INPUT_PROP_POINTER, input->propbit);

	input_set_drvdata(input, navpoint);
	spi_set_drvdata(spi, navpoint);

	error = input_register_device(input);
	if (error)
		return dev_err_probe(dev, error, "cannot register input device\n");

	return 0;
}

static int navpoint_suspend(struct device *dev)
{
	struct navpoint *navpoint = dev_get_drvdata(dev);
	struct input_dev *input = navpoint->input;

	mutex_lock(&input->mutex);
	if (input_device_enabled(input))
		navpoint_stop(navpoint);
	mutex_unlock(&input->mutex);

	return 0;
}

static int navpoint_resume(struct device *dev)
{
	struct navpoint *navpoint = dev_get_drvdata(dev);
	struct input_dev *input = navpoint->input;
	int error = 0;

	mutex_lock(&input->mutex);
	if (input_device_enabled(input))
		error = navpoint_start(navpoint);
	mutex_unlock(&input->mutex);

	return error;
}

static DEFINE_SIMPLE_DEV_PM_OPS(navpoint_pm_ops, navpoint_suspend, navpoint_resume);

static const struct of_device_id navpoint_of_match[] = {
	{ .compatible = "syna,navpoint" },
	{ }
};
MODULE_DEVICE_TABLE(of, navpoint_of_match);

static const struct spi_device_id navpoint_id[] = {
	{ "navpoint" },
	{ }
};
MODULE_DEVICE_TABLE(spi, navpoint_id);

static struct spi_driver navpoint_driver = {
	.driver = {
		.name = "navpoint",
		.of_match_table = navpoint_of_match,
		.pm = pm_sleep_ptr(&navpoint_pm_ops),
	},
	.id_table = navpoint_id,
	.probe = navpoint_probe,
};
module_spi_driver(navpoint_driver);

MODULE_AUTHOR("Paul Parsons <lost.distance@yahoo.com>");
MODULE_DESCRIPTION("Synaptics NavPoint touchpad driver");
MODULE_LICENSE("GPL");
