// SPDX-License-Identifier: GPL-2.0-only
/*
 * Atmel AT77C104 FingerChip swipe fingerprint sensor
 *
 * The sensor has two SPI interfaces sharing clock and data lines. The
 * control interface, on the first chip select, takes a command byte
 * (bit 7 set, bit 6 set for a read, register number in bits 5:2) followed
 * by one data byte. The readout interface, on the second chip select,
 * clocks out a frame of 233 32-bit words: a header word whose upper half
 * is 0xf0f0, then one word per column, 232 columns of 8 pixels at 4 bits.
 *
 * A misc character device hands complete raw frames to user space, which
 * does finger detection, stitching and matching.
 *
 * Copyright (C) 2026 Koen Kooi
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/idr.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sched/signal.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#define AT77C104_CMD_START	BIT(7)
#define AT77C104_CMD_READ	BIT(6)
#define AT77C104_CMD_REG	GENMASK(5, 2)
#define AT77C104_DATA_MASK	GENMASK(6, 0)

#define AT77C104_REG_STATUS	0
#define AT77C104_REG_MODE	1
#define AT77C104_REG_HEATER	3

#define AT77C104_MODE_ACQUIRE	0x44
#define AT77C104_HEATER_ON	0x50
#define AT77C104_MAX_BURST	3
#define AT77C104_FRAME_TRIES	3

#define AT77C104_FRAME_WORDS	233
#define AT77C104_FRAME_BYTES	(AT77C104_FRAME_WORDS * 4)
#define AT77C104_HEADER_MASK	GENMASK(31, 16)
#define AT77C104_HEADER_SYNC	0xf0f0
#define AT77C104_MAX_FRAMES	16

/*
 * The vendor drivers run the control interface at the 13 MHz SSP clock
 * divided by 131; this rate makes spi-pxa2xx pick the same divider.
 */
#define AT77C104_CTRL_HZ	99237
#define AT77C104_FRAME_HZ	13000000

/*
 * Fixed waits of the Windows Mobile 2003 SE driver after a command byte
 * and after a data byte; the Windows Mobile 5 driver polls the receive
 * FIFO instead and has no fixed wait.
 */
#define AT77C104_CMD_DELAY_US	92
#define AT77C104_DATA_DELAY_US	138
#define AT77C104_RESET_US	20

/*
 * The vendor start sequence clocks idle bytes on the readout select before
 * the first frame; what they do inside the sensor is not known.
 */
#define AT77C104_FLUSH_BYTES	5

static DEFINE_IDA(at77c104_ida);

struct at77c104 {
	struct spi_device *ctrl;
	struct spi_device *pixel;
	struct gpio_desc *reset;
	struct miscdevice misc;
	/* Serialises bus traffic, the powered flag and the frame buffer. */
	struct mutex lock;
	struct dentry *debugfs;
	unsigned long busy;
	bool powered;
	int id;
	char name[24];
	u8 dbg_reg;
	u8 dbg_len;
	u8 start_mode;
	bool heater;
	u32 frames;
	u32 bad_headers;
	u32 last_header;
	u32 *frame_buf;
	u8 xfer_buf[1 + AT77C104_MAX_BURST] __aligned(ARCH_DMA_MINALIGN);
};

static void at77c104_reset(struct at77c104 *fc)
{
	if (!fc->reset)
		return;

	gpiod_set_value_cansleep(fc->reset, 1);
	fsleep(AT77C104_RESET_US);
	gpiod_set_value_cansleep(fc->reset, 0);
}

static int at77c104_write_reg(struct at77c104 *fc, u8 reg, u8 val)
{
	struct spi_transfer xfers[] = {
		{
			.tx_buf = &fc->xfer_buf[0],
			.len = 1,
			.speed_hz = AT77C104_CTRL_HZ,
			.bits_per_word = 8,
			.delay = {
				.value = AT77C104_CMD_DELAY_US,
				.unit = SPI_DELAY_UNIT_USECS,
			},
		}, {
			.tx_buf = &fc->xfer_buf[1],
			.len = 1,
			.speed_hz = AT77C104_CTRL_HZ,
			.bits_per_word = 8,
			.delay = {
				.value = AT77C104_DATA_DELAY_US,
				.unit = SPI_DELAY_UNIT_USECS,
			},
		},
	};

	if (reg == AT77C104_REG_STATUS)
		return -EPERM;

	fc->xfer_buf[0] = AT77C104_CMD_START |
			  FIELD_PREP(AT77C104_CMD_REG, reg);
	fc->xfer_buf[1] = val & AT77C104_DATA_MASK;

	return spi_sync_transfer(fc->ctrl, xfers, ARRAY_SIZE(xfers));
}

/* Reads 1 to 3 bytes: the command byte is followed by that many dummy bytes. */
static int at77c104_read_regs(struct at77c104 *fc, u8 reg, u8 *val,
			      unsigned int len)
{
	struct spi_transfer xfers[1 + AT77C104_MAX_BURST] = { };
	unsigned int i;
	int ret;

	if (!len || len > AT77C104_MAX_BURST)
		return -EINVAL;

	fc->xfer_buf[0] = AT77C104_CMD_START | AT77C104_CMD_READ |
			  FIELD_PREP(AT77C104_CMD_REG, reg);

	xfers[0].tx_buf = &fc->xfer_buf[0];
	xfers[0].len = 1;
	xfers[0].speed_hz = AT77C104_CTRL_HZ;
	xfers[0].bits_per_word = 8;
	xfers[0].delay.value = AT77C104_CMD_DELAY_US;
	xfers[0].delay.unit = SPI_DELAY_UNIT_USECS;

	for (i = 1; i <= len; i++) {
		xfers[i].rx_buf = &fc->xfer_buf[i];
		xfers[i].len = 1;
		xfers[i].speed_hz = AT77C104_CTRL_HZ;
		xfers[i].bits_per_word = 8;
		xfers[i].delay.value = AT77C104_DATA_DELAY_US;
		xfers[i].delay.unit = SPI_DELAY_UNIT_USECS;
	}

	ret = spi_sync_transfer(fc->ctrl, xfers, len + 1);
	if (ret)
		return ret;

	memcpy(val, &fc->xfer_buf[1], len);
	return 0;
}

static int at77c104_read_reg(struct at77c104 *fc, u8 reg, u8 *val)
{
	return at77c104_read_regs(fc, reg, val, 1);
}

static int at77c104_flush(struct at77c104 *fc)
{
	struct spi_transfer xfers[AT77C104_FLUSH_BYTES] = { };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(xfers); i++) {
		xfers[i].rx_buf = &fc->xfer_buf[1];
		xfers[i].len = 1;
		xfers[i].speed_hz = AT77C104_CTRL_HZ;
		xfers[i].bits_per_word = 8;
		xfers[i].delay.value = AT77C104_DATA_DELAY_US;
		xfers[i].delay.unit = SPI_DELAY_UNIT_USECS;
	}

	return spi_sync_transfer(fc->pixel, xfers, ARRAY_SIZE(xfers));
}

/*
 * A frame without the header returns -EBADMSG, so a silent sensor can be
 * told apart from a failed transfer. With @check false the frame is
 * returned whatever its header, for inspection through debugfs.
 */
static int at77c104_read_frame(struct at77c104 *fc, u32 *buf, bool check)
{
	struct spi_transfer xfer = {
		.rx_buf = buf,
		.len = AT77C104_FRAME_BYTES,
		.speed_hz = AT77C104_FRAME_HZ,
		.bits_per_word = 32,
	};
	int ret;

	ret = spi_sync_transfer(fc->pixel, &xfer, 1);
	if (ret)
		return ret;

	fc->frames++;
	fc->last_header = buf[0];
	dev_dbg(&fc->ctrl->dev, "frame %u: %08x %08x %08x %08x\n", fc->frames,
		buf[0], buf[1], buf[2], buf[3]);

	if (check &&
	    FIELD_GET(AT77C104_HEADER_MASK, buf[0]) != AT77C104_HEADER_SYNC) {
		fc->bad_headers++;
		return -EBADMSG;
	}

	/* User space gets the words little-endian whatever the CPU order. */
	cpu_to_le32_array(buf, AT77C104_FRAME_WORDS);

	return 0;
}

static int at77c104_read_frame_retry(struct at77c104 *fc, u32 *buf)
{
	unsigned int i;
	int ret = -EBADMSG;

	for (i = 0; i < AT77C104_FRAME_TRIES; i++) {
		ret = at77c104_read_frame(fc, buf, true);
		if (ret != -EBADMSG)
			break;
	}

	return ret;
}

/* The vendor start sequence, up to but not including the first frame. */
static int at77c104_start(struct at77c104 *fc)
{
	struct device *dev = &fc->ctrl->dev;
	int ret;

	fc->powered = false;
	fc->heater = false;
	at77c104_reset(fc);

	ret = at77c104_write_reg(fc, AT77C104_REG_MODE, AT77C104_MODE_ACQUIRE);
	if (ret)
		return ret;

	ret = at77c104_read_reg(fc, AT77C104_REG_MODE, &fc->start_mode);
	if (ret)
		return ret;

	if (fc->start_mode != AT77C104_MODE_ACQUIRE)
		dev_dbg(dev, "mode register reads 0x%02x\n", fc->start_mode);

	return at77c104_flush(fc);
}

static int at77c104_power_on(struct at77c104 *fc)
{
	int ret;

	ret = at77c104_start(fc);
	if (ret)
		goto err_reset;

	/*
	 * The vendor driver drops the first frame after the mode write. The
	 * sensor has no ID register, so a frame header is the only proof that
	 * it answers.
	 */
	ret = at77c104_read_frame_retry(fc, fc->frame_buf);
	if (ret)
		goto err_reset;

	fc->powered = true;
	return 0;

err_reset:
	/* Leave a half-started sensor out of acquisition mode. */
	at77c104_reset(fc);
	return ret;
}

static void at77c104_power_off(struct at77c104 *fc)
{
	int ret;

	fc->powered = false;
	fc->heater = false;

	/* Never leave the heater on: user space may have set it through debugfs. */
	ret = at77c104_write_reg(fc, AT77C104_REG_HEATER, 0);
	if (ret)
		dev_warn(&fc->ctrl->dev, "failed to turn the heater off: %d\n", ret);

	at77c104_reset(fc);
}

static int at77c104_open(struct inode *inode, struct file *file)
{
	struct at77c104 *fc = container_of(file->private_data,
					   struct at77c104, misc);
	int ret;

	if (test_and_set_bit(0, &fc->busy))
		return -EBUSY;

	mutex_lock(&fc->lock);
	ret = at77c104_power_on(fc);
	mutex_unlock(&fc->lock);

	if (ret) {
		dev_err(&fc->ctrl->dev, "failed to start the sensor: %d\n", ret);
		clear_bit(0, &fc->busy);
		return ret == -EBADMSG ? -ENODEV : ret;
	}

	file->private_data = fc;
	return stream_open(inode, file);
}

static int at77c104_release(struct inode *inode, struct file *file)
{
	struct at77c104 *fc = file->private_data;

	mutex_lock(&fc->lock);
	at77c104_power_off(fc);
	mutex_unlock(&fc->lock);

	clear_bit(0, &fc->busy);
	return 0;
}

static ssize_t at77c104_read(struct file *file, char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct at77c104 *fc = file->private_data;
	size_t nframes, done = 0;
	int ret = 0;

	if (count < AT77C104_FRAME_BYTES)
		return -EINVAL;

	nframes = min_t(size_t, count / AT77C104_FRAME_BYTES,
			AT77C104_MAX_FRAMES);

	if (mutex_lock_interruptible(&fc->lock))
		return -ERESTARTSYS;

	while (done < nframes) {
		if (done && signal_pending(current))
			break;

		ret = at77c104_read_frame_retry(fc, fc->frame_buf +
						done * AT77C104_FRAME_WORDS);
		if (ret)
			break;
		done++;
	}

	if (done && copy_to_user(ubuf, fc->frame_buf,
				 done * AT77C104_FRAME_BYTES)) {
		mutex_unlock(&fc->lock);
		return -EFAULT;
	}

	mutex_unlock(&fc->lock);

	return done ? done * AT77C104_FRAME_BYTES : ret;
}

static const struct file_operations at77c104_fops = {
	.owner = THIS_MODULE,
	.open = at77c104_open,
	.release = at77c104_release,
	.read = at77c104_read,
};

static int at77c104_dbg_reg_get(void *data, u64 *val)
{
	struct at77c104 *fc = data;
	u8 v;
	int ret;

	mutex_lock(&fc->lock);
	if (fc->powered)
		ret = at77c104_read_reg(fc, fc->dbg_reg & 0xf, &v);
	else
		ret = -ENODEV;
	mutex_unlock(&fc->lock);

	if (!ret)
		*val = v;
	return ret;
}

static int at77c104_dbg_burst_show(struct seq_file *m, void *unused)
{
	struct at77c104 *fc = m->private;
	u8 v[AT77C104_MAX_BURST];
	unsigned int len, i;
	int ret;

	mutex_lock(&fc->lock);
	len = clamp_t(unsigned int, fc->dbg_len, 1, AT77C104_MAX_BURST);
	if (fc->powered)
		ret = at77c104_read_regs(fc, fc->dbg_reg & 0xf, v, len);
	else
		ret = -ENODEV;
	mutex_unlock(&fc->lock);

	if (ret)
		return ret;

	for (i = 0; i < len; i++)
		seq_printf(m, "%02x%c", v[i], i == len - 1 ? '\n' : ' ');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(at77c104_dbg_burst);

static int at77c104_dbg_heater_get(void *data, u64 *val)
{
	struct at77c104 *fc = data;

	mutex_lock(&fc->lock);
	*val = fc->heater;
	mutex_unlock(&fc->lock);
	return 0;
}

static int at77c104_dbg_heater_set(void *data, u64 val)
{
	struct at77c104 *fc = data;
	int ret;

	mutex_lock(&fc->lock);
	if (fc->powered) {
		ret = at77c104_write_reg(fc, AT77C104_REG_HEATER,
					 val ? AT77C104_HEATER_ON : 0);
		if (!ret)
			fc->heater = !!val;
	} else {
		ret = -ENODEV;
	}
	mutex_unlock(&fc->lock);

	return ret;
}

DEFINE_DEBUGFS_ATTRIBUTE(at77c104_dbg_heater_fops, at77c104_dbg_heater_get,
			 at77c104_dbg_heater_set, "%llu\n");

static int at77c104_dbg_reg_set(void *data, u64 val)
{
	struct at77c104 *fc = data;
	int ret;

	if (val > AT77C104_DATA_MASK)
		return -EINVAL;

	mutex_lock(&fc->lock);
	if (fc->powered)
		ret = at77c104_write_reg(fc, fc->dbg_reg & 0xf, val);
	else
		ret = -ENODEV;
	mutex_unlock(&fc->lock);

	return ret;
}

DEFINE_DEBUGFS_ATTRIBUTE(at77c104_dbg_reg_fops, at77c104_dbg_reg_get,
			 at77c104_dbg_reg_set, "0x%02llx\n");

/*
 * Runs the start sequence without asking for a frame header, so the
 * registers and raw frames of a sensor that does not answer can still be
 * examined by hand.
 */
static int at77c104_dbg_power_get(void *data, u64 *val)
{
	struct at77c104 *fc = data;

	mutex_lock(&fc->lock);
	*val = fc->powered;
	mutex_unlock(&fc->lock);
	return 0;
}

static int at77c104_dbg_power_set(void *data, u64 val)
{
	struct at77c104 *fc = data;
	int ret = 0;

	/* The character device owns the sensor while it is open. */
	if (test_bit(0, &fc->busy))
		return -EBUSY;

	mutex_lock(&fc->lock);
	if (val) {
		ret = at77c104_start(fc);
		if (ret)
			at77c104_reset(fc);
		else
			fc->powered = true;
	} else if (fc->powered) {
		at77c104_power_off(fc);
	}
	mutex_unlock(&fc->lock);

	return ret;
}

DEFINE_DEBUGFS_ATTRIBUTE(at77c104_dbg_power_fops, at77c104_dbg_power_get,
			 at77c104_dbg_power_set, "%llu\n");

/* Each open reads one frame, header or not, little-endian. */
static int at77c104_dbg_frame_open(struct inode *inode, struct file *file)
{
	struct at77c104 *fc = inode->i_private;
	u32 *buf;
	int ret;

	buf = kmalloc(AT77C104_FRAME_BYTES, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	mutex_lock(&fc->lock);
	if (fc->powered)
		ret = at77c104_read_frame(fc, buf, false);
	else
		ret = -ENODEV;
	mutex_unlock(&fc->lock);

	if (ret) {
		kfree(buf);
		return ret;
	}

	file->private_data = buf;
	return 0;
}

static ssize_t at77c104_dbg_frame_read(struct file *file, char __user *ubuf,
				       size_t count, loff_t *ppos)
{
	return simple_read_from_buffer(ubuf, count, ppos, file->private_data,
				       AT77C104_FRAME_BYTES);
}

static int at77c104_dbg_frame_release(struct inode *inode, struct file *file)
{
	kfree(file->private_data);
	return 0;
}

static const struct file_operations at77c104_dbg_frame_fops = {
	.owner = THIS_MODULE,
	.open = at77c104_dbg_frame_open,
	.read = at77c104_dbg_frame_read,
	.release = at77c104_dbg_frame_release,
	.llseek = default_llseek,
};

static void at77c104_debugfs_init(struct at77c104 *fc)
{
	fc->debugfs = debugfs_create_dir(fc->name, NULL);
	debugfs_create_x8("reg_addr", 0600, fc->debugfs, &fc->dbg_reg);
	debugfs_create_file_unsafe("reg_val", 0600, fc->debugfs, fc,
				   &at77c104_dbg_reg_fops);
	debugfs_create_u8("reg_len", 0600, fc->debugfs, &fc->dbg_len);
	debugfs_create_file("reg_burst", 0400, fc->debugfs, fc,
			    &at77c104_dbg_burst_fops);
	debugfs_create_file_unsafe("heater", 0600, fc->debugfs, fc,
				   &at77c104_dbg_heater_fops);
	debugfs_create_u32("frames", 0400, fc->debugfs, &fc->frames);
	debugfs_create_u32("bad_headers", 0400, fc->debugfs, &fc->bad_headers);
	debugfs_create_x32("last_header", 0400, fc->debugfs, &fc->last_header);
	debugfs_create_x8("start_mode", 0400, fc->debugfs, &fc->start_mode);
	debugfs_create_file_unsafe("power", 0600, fc->debugfs, fc,
				   &at77c104_dbg_power_fops);
	debugfs_create_file("frame", 0400, fc->debugfs, fc,
			    &at77c104_dbg_frame_fops);
}

static void at77c104_cleanup(void *data)
{
	struct at77c104 *fc = data;

	debugfs_remove_recursive(fc->debugfs);
	misc_deregister(&fc->misc);
	ida_free(&at77c104_ida, fc->id);
}

static int at77c104_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct at77c104 *fc;
	u8 pixel_cs;
	bool locked;
	int ret;

	fc = devm_kzalloc(dev, sizeof(*fc), GFP_KERNEL);
	if (!fc)
		return -ENOMEM;

	fc->frame_buf = devm_kmalloc_array(dev, AT77C104_MAX_FRAMES,
					   AT77C104_FRAME_BYTES, GFP_KERNEL);
	if (!fc->frame_buf)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &fc->lock);
	if (ret)
		return ret;

	fc->ctrl = spi;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up SPI\n");

	if (spi->num_chipselect < 2)
		return dev_err_probe(dev, -EINVAL, "no readout chip select\n");
	pixel_cs = spi_get_chipselect(spi, 1);

	/*
	 * The SPI core expects add_lock to be held here. It is when this
	 * probe runs from the controller's device registration, but not when
	 * the driver is loaded as a module after the controller came up.
	 */
	locked = mutex_trylock(&spi->controller->add_lock);
	fc->pixel = devm_spi_new_ancillary_device(spi, pixel_cs);
	if (locked)
		mutex_unlock(&spi->controller->add_lock);
	if (IS_ERR(fc->pixel))
		return dev_err_probe(dev, PTR_ERR(fc->pixel),
				     "failed to register the readout interface\n");

	fc->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(fc->reset))
		return dev_err_probe(dev, PTR_ERR(fc->reset),
				     "failed to get the reset GPIO\n");

	fc->dbg_len = 1;

	mutex_lock(&fc->lock);
	ret = at77c104_power_on(fc);
	if (!ret)
		at77c104_power_off(fc);
	mutex_unlock(&fc->lock);
	/*
	 * A sensor that gives no frame header stays bound, so its registers
	 * and raw frames can be examined through debugfs; open() fails until
	 * it answers.
	 */
	if (ret == -EBADMSG)
		dev_warn(dev, "no frame header: mode reads 0x%02x, frame starts %08x %08x %08x %08x\n",
			 fc->start_mode, fc->frame_buf[0], fc->frame_buf[1],
			 fc->frame_buf[2], fc->frame_buf[3]);
	else if (ret)
		return dev_err_probe(dev, ret, "failed to start the sensor\n");

	fc->id = ida_alloc(&at77c104_ida, GFP_KERNEL);
	if (fc->id < 0)
		return fc->id;

	snprintf(fc->name, sizeof(fc->name), "fingerchip%d", fc->id);
	fc->misc.minor = MISC_DYNAMIC_MINOR;
	fc->misc.name = fc->name;
	fc->misc.fops = &at77c104_fops;
	fc->misc.parent = dev;

	ret = misc_register(&fc->misc);
	if (ret) {
		ida_free(&at77c104_ida, fc->id);
		return dev_err_probe(dev, ret, "failed to register %s\n",
				     fc->name);
	}

	at77c104_debugfs_init(fc);

	return devm_add_action_or_reset(dev, at77c104_cleanup, fc);
}

static const struct of_device_id at77c104_of_match[] = {
	{ .compatible = "atmel,at77c104" },
	{ }
};
MODULE_DEVICE_TABLE(of, at77c104_of_match);

static const struct spi_device_id at77c104_id[] = {
	{ "at77c104" },
	{ }
};
MODULE_DEVICE_TABLE(spi, at77c104_id);

static struct spi_driver at77c104_driver = {
	.driver = {
		.name = "at77c104",
		.of_match_table = at77c104_of_match,
		/* An open file keeps using the device's state. */
		.suppress_bind_attrs = true,
	},
	.probe = at77c104_probe,
	.id_table = at77c104_id,
};
module_spi_driver(at77c104_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION("Atmel AT77C104 FingerChip fingerprint sensor driver");
MODULE_LICENSE("GPL");
