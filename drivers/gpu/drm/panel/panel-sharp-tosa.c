// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp SL-6000 LCD timing generator and panel.
 *
 * Copyright (c) 2005 Dirk Opfer
 * Copyright (c) 2007,2008 Dmitry Baryshkov
 *
 * The 480x640 TFT of the Sharp Zaurus SL-6000 is fed parallel RGB by the
 * display controller and sequenced by a Sharp timing generator on a
 * write-only SPI link. One general purpose output of the timing generator
 * enables the backlight; the common voltage and the backlight duty cycle
 * are the two outputs of a DAC on I2C, and a GPIO selects the backlight
 * current range.
 *
 * Ported from drivers/video/backlight/tosa_lcd.c and tosa_bl.c (Dirk
 * Opfer, Dmitry Baryshkov). Like the SL-C7x0 timing generator driver this
 * is a DRM bridge, so that the VGA/QVGA select sees the mode, and it
 * registers the backlight: on after the panel, off before it.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/media-bus-format.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/unaligned.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_connector.h>
#include <drm/drm_modes.h>

#define TOSA_TG_PNLCTL		0x00
#define TOSA_TG_TPOSCTL		0x01
#define TOSA_TG_GPOSR		0x03
#define TOSA_TG_GPODR2		0x05
#define TOSA_TG_PINICTL		0x06

#define TOSA_TG_PNLCTL_VQV	BIT(0)
#define TOSA_TG_PNLCTL_COLOR	BIT(1)
#define TOSA_TG_PNLCTL_UD	BIT(2)
#define TOSA_TG_PNLCTL_LR	BIT(3)

/* GPOS0 power control, GPOS1 general purpose output, GPOS2 TCTL */
#define TOSA_TG_GPOSR_DEFAULT	0x02

#define TOSA_TG_PINICTL_ON	0x00
#define TOSA_TG_PINICTL_VHSA	0x04
#define TOSA_TG_PINICTL_OFF	0x06

/* "CMAD", the boot loader's common voltage record keyword */
#define TOSA_COMADJ_MAGIC	0x44414d43

#define TOSA_BL_MAX		511
#define TOSA_BL_DEFAULT		69

struct tosa_lcd {
	struct drm_bridge bridge;
	struct spi_device *spi;
	struct backlight_device *bl;
	struct gpio_desc *power;
	struct gpio_desc *vr;
	struct iio_channel *comadj_chan;
	struct iio_channel *duty_chan;

	/* Serialises timing generator and DAC access and @powered. */
	struct mutex lock;
	bool powered;

	u8 comadj;
	u32 width_mm;
	u32 height_mm;
};

static inline struct tosa_lcd *bridge_to_tosa_lcd(struct drm_bridge *bridge)
{
	return container_of(bridge, struct tosa_lcd, bridge);
}

/*
 * Margins and sync widths of the removed tosa board file (tosa.c:727-753).
 * The pixel clock is set by a PLL value whose frequency no source gives;
 * the clocks here assume a 60 Hz refresh and only pace vblank events.
 */
static const struct drm_display_mode tosa_lcd_modes[] = {
	{
		DRM_MODE("480x640", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
			 25506, 480, 571, 573, 649, 0, 640, 653, 654, 655, 0,
			 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC),
	},
	{
		DRM_MODE("240x320", DRM_MODE_TYPE_DRIVER,
			 6533, 240, 287, 289, 325, 0, 320, 333, 334, 335, 0,
			 DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC),
	},
};

static int tosa_lcd_send(struct tosa_lcd *lcd, unsigned int reg, u8 val)
{
	u8 buf = ((reg & 0x07) << 5) | (val & 0x1f);

	return spi_write(lcd->spi, &buf, 1);
}

/* tosa_bl.c:36-49 */
static void tosa_lcd_set_backlight(struct tosa_lcd *lcd, unsigned int brightness)
{
	int ret;

	ret = iio_write_channel_raw(lcd->comadj_chan, lcd->comadj);
	if (!ret)
		ret = iio_write_channel_raw(lcd->duty_chan, brightness & 0xff);
	if (ret)
		dev_warn_ratelimited(&lcd->spi->dev, "DAC write failed: %d\n", ret);

	gpiod_set_value_cansleep(lcd->vr, !!(brightness & 0x100));
	tosa_lcd_send(lcd, TOSA_TG_GPODR2, brightness ? 0x01 : 0x00);
}

static int tosa_lcd_bl_update_status(struct backlight_device *bl)
{
	struct tosa_lcd *lcd = bl_get_data(bl);

	mutex_lock(&lcd->lock);
	/* The DAC is reachable only while the panel is powered. */
	if (lcd->powered)
		tosa_lcd_set_backlight(lcd, backlight_get_brightness(bl));
	mutex_unlock(&lcd->lock);

	return 0;
}

static const struct backlight_ops tosa_lcd_bl_ops = {
	.update_status = tosa_lcd_bl_update_status,
};

/* tosa_lcd_tg_on() */
static void tosa_lcd_set_panel(struct tosa_lcd *lcd, bool vga)
{
	u8 pnlctl = TOSA_TG_PNLCTL_COLOR | TOSA_TG_PNLCTL_UD | TOSA_TG_PNLCTL_LR;

	if (vga)
		pnlctl |= TOSA_TG_PNLCTL_VQV;

	tosa_lcd_send(lcd, TOSA_TG_PNLCTL, pnlctl);
	tosa_lcd_send(lcd, TOSA_TG_PINICTL, TOSA_TG_PINICTL_VHSA);
	msleep(50);
	tosa_lcd_send(lcd, TOSA_TG_PINICTL, TOSA_TG_PINICTL_ON);
}

/* tosa_lcd_tg_init() followed by tosa_lcd_tg_on() */
static void tosa_lcd_power_on(struct tosa_lcd *lcd, bool vga)
{
	gpiod_set_value_cansleep(lcd->power, 1);
	msleep(60);

	/* TCTL not delayed, for VGA */
	tosa_lcd_send(lcd, TOSA_TG_TPOSCTL, 0x00);
	tosa_lcd_send(lcd, TOSA_TG_GPOSR, TOSA_TG_GPOSR_DEFAULT);

	tosa_lcd_set_panel(lcd, vga);
}

/* tosa_lcd_tg_off() */
static void tosa_lcd_power_off(struct tosa_lcd *lcd)
{
	tosa_lcd_send(lcd, TOSA_TG_PINICTL, TOSA_TG_PINICTL_VHSA);
	msleep(50);
	tosa_lcd_send(lcd, TOSA_TG_PINICTL, TOSA_TG_PINICTL_OFF);
	msleep(50);
	gpiod_set_value_cansleep(lcd->power, 0);
	msleep(100);
}

static int tosa_lcd_bridge_attach(struct drm_bridge *bridge,
				  struct drm_encoder *encoder,
				  enum drm_bridge_attach_flags flags)
{
	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	return 0;
}

static enum drm_mode_status tosa_lcd_bridge_mode_valid(struct drm_bridge *bridge,
						       const struct drm_display_info *info,
						       const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tosa_lcd_modes); i++)
		if (mode->hdisplay == tosa_lcd_modes[i].hdisplay &&
		    mode->vdisplay == tosa_lcd_modes[i].vdisplay)
			return MODE_OK;

	return MODE_BAD;
}

static int tosa_lcd_bridge_get_modes(struct drm_bridge *bridge,
				     struct drm_connector *connector)
{
	struct tosa_lcd *lcd = bridge_to_tosa_lcd(bridge);
	static const u32 bus_format = MEDIA_BUS_FMT_RGB565_1X16;
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tosa_lcd_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &tosa_lcd_modes[i]);
		if (!mode)
			return i;

		mode->width_mm = lcd->width_mm;
		mode->height_mm = lcd->height_mm;
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = lcd->width_mm;
	connector->display_info.height_mm = lcd->height_mm;
	drm_display_info_set_bus_formats(&connector->display_info, &bus_format, 1);

	return ARRAY_SIZE(tosa_lcd_modes);
}

static void tosa_lcd_bridge_atomic_enable(struct drm_bridge *bridge,
					  struct drm_atomic_commit *state)
{
	struct tosa_lcd *lcd = bridge_to_tosa_lcd(bridge);
	struct drm_connector *connector;
	bool vga = true;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (connector) {
		const struct drm_connector_state *conn_state =
			drm_atomic_get_new_connector_state(state, connector);
		const struct drm_crtc_state *crtc_state =
			drm_atomic_get_new_crtc_state(state, conn_state->crtc);

		vga = crtc_state->adjusted_mode.vdisplay != 320;
	}

	mutex_lock(&lcd->lock);
	if (lcd->powered)
		tosa_lcd_set_panel(lcd, vga);
	else
		tosa_lcd_power_on(lcd, vga);
	lcd->powered = true;
	mutex_unlock(&lcd->lock);

	backlight_enable(lcd->bl);
}

static void tosa_lcd_bridge_atomic_disable(struct drm_bridge *bridge,
					   struct drm_atomic_commit *state)
{
	struct tosa_lcd *lcd = bridge_to_tosa_lcd(bridge);

	backlight_disable(lcd->bl);

	mutex_lock(&lcd->lock);
	if (lcd->powered) {
		/*
		 * The DAC is powered with the panel (inferred: the removed
		 * driver could reach it only once the panel was on), and the
		 * IIO driver skips writes of an unchanged value. Leave both
		 * outputs at 0 while it still answers, so that the next enable
		 * really writes the common voltage again.
		 */
		iio_write_channel_raw(lcd->comadj_chan, 0);
		tosa_lcd_power_off(lcd);
	}
	lcd->powered = false;
	mutex_unlock(&lcd->lock);
}

static const struct drm_bridge_funcs tosa_lcd_bridge_funcs = {
	.attach			= tosa_lcd_bridge_attach,
	.mode_valid		= tosa_lcd_bridge_mode_valid,
	.get_modes		= tosa_lcd_bridge_get_modes,
	.atomic_enable		= tosa_lcd_bridge_atomic_enable,
	.atomic_disable		= tosa_lcd_bridge_atomic_disable,
	.atomic_create_state	= drm_atomic_helper_bridge_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_bridge_destroy_state,
};

static int tosa_lcd_read_comadj(struct device *dev, u32 *value)
{
	struct nvmem_cell *cell;
	size_t len;
	void *buf;
	int ret = -ENOENT;

	cell = devm_nvmem_cell_get(dev, "comadj");
	if (IS_ERR(cell)) {
		ret = PTR_ERR(cell);
		return ret == -EOPNOTSUPP ? -ENOENT : ret;
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len == 8 && get_unaligned_le32(buf) == TOSA_COMADJ_MAGIC) {
		*value = get_unaligned_le32(buf + 4);
		ret = 0;
	}
	kfree(buf);

	return ret;
}

static int tosa_lcd_probe(struct spi_device *spi)
{
	struct backlight_properties props = {
		.type		= BACKLIGHT_RAW,
		.max_brightness	= TOSA_BL_MAX,
		.brightness	= TOSA_BL_DEFAULT,
		.power		= BACKLIGHT_POWER_OFF,
	};
	struct device *dev = &spi->dev;
	struct tosa_lcd *lcd;
	u32 val;
	int ret;

	lcd = devm_drm_bridge_alloc(dev, struct tosa_lcd, bridge, &tosa_lcd_bridge_funcs);
	if (IS_ERR(lcd))
		return PTR_ERR(lcd);

	lcd->spi = spi;

	ret = devm_mutex_init(dev, &lcd->lock);
	if (ret)
		return ret;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up SPI\n");

	lcd->power = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(lcd->power))
		return dev_err_probe(dev, PTR_ERR(lcd->power),
				     "failed to get the power GPIO\n");

	lcd->vr = devm_gpiod_get_optional(dev, "vr", GPIOD_OUT_LOW);
	if (IS_ERR(lcd->vr))
		return dev_err_probe(dev, PTR_ERR(lcd->vr),
				     "failed to get the backlight range GPIO\n");

	lcd->comadj_chan = devm_iio_channel_get(dev, "comadj");
	if (IS_ERR(lcd->comadj_chan))
		return dev_err_probe(dev, PTR_ERR(lcd->comadj_chan),
				     "failed to get the common voltage DAC channel\n");

	lcd->duty_chan = devm_iio_channel_get(dev, "duty");
	if (IS_ERR(lcd->duty_chan))
		return dev_err_probe(dev, PTR_ERR(lcd->duty_chan),
				     "failed to get the backlight DAC channel\n");

	val = 97;
	device_property_read_u32(dev, "sharp,comadj-default", &val);
	ret = tosa_lcd_read_comadj(dev, &val);
	if (ret && ret != -ENOENT)
		return dev_err_probe(dev, ret, "failed to read the common voltage\n");
	if (val > 0xff)
		return dev_err_probe(dev, -EINVAL, "common voltage %u out of range\n", val);
	lcd->comadj = val;

	device_property_read_u32(dev, "width-mm", &lcd->width_mm);
	device_property_read_u32(dev, "height-mm", &lcd->height_mm);

	lcd->bl = devm_backlight_device_register(dev, dev_name(dev), dev, lcd,
						 &tosa_lcd_bl_ops, &props);
	if (IS_ERR(lcd->bl))
		return dev_err_probe(dev, PTR_ERR(lcd->bl),
				     "failed to register the backlight\n");

	lcd->bridge.of_node = dev->of_node;
	lcd->bridge.type = DRM_MODE_CONNECTOR_DPI;
	lcd->bridge.ops = DRM_BRIDGE_OP_MODES;

	return devm_drm_bridge_add(dev, &lcd->bridge);
}

static const struct of_device_id tosa_lcd_of_match[] = {
	{ .compatible = "sharp,tosa-lcd" },
	{ }
};
MODULE_DEVICE_TABLE(of, tosa_lcd_of_match);

static const struct spi_device_id tosa_lcd_spi_ids[] = {
	{ "tosa-lcd" },
	{ }
};
MODULE_DEVICE_TABLE(spi, tosa_lcd_spi_ids);

static struct spi_driver tosa_lcd_driver = {
	.driver = {
		.name = "panel-sharp-tosa",
		.of_match_table = tosa_lcd_of_match,
	},
	.id_table = tosa_lcd_spi_ids,
	.probe = tosa_lcd_probe,
};
module_spi_driver(tosa_lcd_driver);

MODULE_DESCRIPTION("Sharp SL-6000 LCD timing generator and panel");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
