// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sharp SL-C7x0 LCD timing generator and panel.
 *
 * Copyright (c) 2004-2006 Richard Purdie
 * Copyright (c) 2008 Marvell International Ltd.
 *
 * The 480x640 TFT of the Sharp Zaurus SL-C700/C750/C760/C860 is fed
 * parallel RGB by the display controller and powered by a Sharp timing
 * generator on a write-only SPI link. The timing generator also selects
 * VGA or QVGA scanning, holds the backlight duty cycle and bit-bangs the
 * panel common voltage into an M62332 DAC through two of its outputs.
 *
 * Ported from drivers/video/backlight/corgi_lcd.c (Richard Purdie, based
 * on Sharp's 2.4 backlight driver; converted to SPI by Eric Miao). It is a
 * DRM bridge rather than a drm_panel because the resolution select
 * depends on the mode, which a drm_panel never sees. The bridge is enabled
 * after the display controller is scanning out and disabled before it
 * stops, and the backlight follows the panel: on last, off first.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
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

#define CORGI_RESCTL		0x00
#define CORGI_PHACTRL		0x01
#define CORGI_DUTYCTRL		0x02
#define CORGI_POWERREG0		0x03
#define CORGI_POWERREG1		0x04
#define CORGI_PICTRL		0x06
#define CORGI_POLCTRL		0x07

#define CORGI_RESCTL_VGA	0x00
#define CORGI_RESCTL_QVGA	0x01

#define CORGI_POWER1_VW_ON	0x01	/* VW supply FET */
#define CORGI_POWER1_GVSS_ON	0x02	/* GVSS (-8 V) */
#define CORGI_POWER1_VDD_ON	0x04	/* VDD (+8 V) and SVSS (-4 V) */

#define CORGI_POWER0_COM_DCLK	0x01	/* common voltage DAC clock */
#define CORGI_POWER0_COM_DOUT	0x02	/* common voltage DAC data */
#define CORGI_POWER0_DAC_ON	0x04
#define CORGI_POWER0_COM_ON	0x08
#define CORGI_POWER0_VCC5_ON	0x10

#define CORGI_PICTRL_INIT_STATE		0x01
#define CORGI_PICTRL_INIOFF		0x02
#define CORGI_PICTRL_POWER_DOWN		0x04
#define CORGI_PICTRL_COM_SIGNAL_OFF	0x08
#define CORGI_PICTRL_DAC_SIGNAL_OFF	0x10

/* Rising-edge sampling, active-low syncs, active-high enable. */
#define CORGI_POLCTRL_DEFAULT	0x00

#define CORGI_PHACTRL_MANUAL	0x01
#define CORGI_PHAD_QVGA		9

/* Bootloader parameter record keywords, "CMAD" and "PHAD". */
#define CORGI_COMADJ_MAGIC	0x44414d43
#define CORGI_PHAD_MAGIC	0x44414850

#define CORGI_BL_MAX		0x2f
#define CORGI_BL_DEFAULT	0x1f

struct corgi_lcd {
	struct drm_bridge bridge;
	struct spi_device *spi;
	struct backlight_device *bl;
	struct gpio_desc *bl_cont;

	/* Serialises SPI sequences and @powered. */
	struct mutex lock;
	bool powered;

	u8 comadj;
	int phadadj;	/* -1 when the factory value is missing */
	u32 width_mm;
	u32 height_mm;
};

static inline struct corgi_lcd *bridge_to_corgi_lcd(struct drm_bridge *bridge)
{
	return container_of(bridge, struct corgi_lcd, bridge);
}

/*
 * Mode timings of the W100 programming the removed corgi board file used
 * (corgi.c:213-262): porches from its margins, a one-clock sync, the pixel
 * clock from the 75 MHz PLL divided by 3 (VGA) or the 12.5 MHz crystal
 * divided by 2 (QVGA). Both come out at about 60 Hz. The left and upper
 * margins are taken to include the sync clock (VGA 0x56 = 85 + 1 and
 * 3 = 2 + 1); no source states that convention, it is inferred from the
 * totals.
 */
static const struct drm_display_mode corgi_lcd_modes[] = {
	{
		DRM_MODE("480x640", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
			 25000, 480, 565, 566, 651, 0, 640, 640, 641, 643, 0,
			 DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC),
	},
	{
		DRM_MODE("240x320", DRM_MODE_TYPE_DRIVER,
			 6250, 240, 286, 287, 325, 0, 320, 320, 321, 321, 0,
			 DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC),
	},
};

static int corgi_lcd_send(struct corgi_lcd *lcd, unsigned int reg, u8 val)
{
	u8 buf = ((reg & 0x07) << 5) | (val & 0x1f);

	return spi_write(lcd->spi, &buf, 1);
}

/*
 * The common voltage DAC hangs off COM_DCLK and COM_DOUT of POWERREG0,
 * driven as a write-only I2C bus: every bit is assumed to be acked.
 */
static void corgi_lcd_i2c_send(struct corgi_lcd *lcd, u8 data)
{
	corgi_lcd_send(lcd, CORGI_POWERREG0, data);
	fsleep(10);
}

static void corgi_lcd_i2c_bit(struct corgi_lcd *lcd, u8 data)
{
	corgi_lcd_i2c_send(lcd, data);
	corgi_lcd_i2c_send(lcd, data | CORGI_POWER0_COM_DCLK);
	corgi_lcd_i2c_send(lcd, data);
}

static void corgi_lcd_i2c_byte(struct corgi_lcd *lcd, u8 base, u8 data)
{
	int i;

	for (i = 7; i >= 0; i--)
		corgi_lcd_i2c_bit(lcd, base | ((data & BIT(i)) ? CORGI_POWER0_COM_DOUT : 0));

	/* The acknowledge is clocked but cannot be read back. */
	corgi_lcd_i2c_bit(lcd, base);
}

/*
 * corgi_lcd.c:156-168 writes the common voltage to an M62332FP: write
 * address 0x9c (0x4e), channel 0, value, framed by I2C start and stop.
 */
static void corgi_lcd_set_comadj(struct corgi_lcd *lcd, u8 base, u8 value)
{
	corgi_lcd_i2c_send(lcd, base | CORGI_POWER0_COM_DCLK | CORGI_POWER0_COM_DOUT);
	corgi_lcd_i2c_send(lcd, base | CORGI_POWER0_COM_DCLK);
	corgi_lcd_i2c_send(lcd, base);

	corgi_lcd_i2c_byte(lcd, base, 0x9c);
	corgi_lcd_i2c_byte(lcd, base, 0x00);
	corgi_lcd_i2c_byte(lcd, base, value);

	corgi_lcd_i2c_send(lcd, base);
	corgi_lcd_i2c_send(lcd, base | CORGI_POWER0_COM_DCLK);
	corgi_lcd_i2c_send(lcd, base | CORGI_POWER0_COM_DCLK | CORGI_POWER0_COM_DOUT);
}

static void corgi_lcd_set_phase(struct corgi_lcd *lcd, bool vga)
{
	u8 adj;

	if (!vga)
		adj = (CORGI_PHAD_QVGA << 1) | CORGI_PHACTRL_MANUAL;
	else if (lcd->phadadj < 0)
		adj = CORGI_PHACTRL_MANUAL;
	else
		adj = ((lcd->phadadj & 0xf) << 1) | CORGI_PHACTRL_MANUAL;

	corgi_lcd_send(lcd, CORGI_PHACTRL, adj);
}

static void corgi_lcd_set_resctl(struct corgi_lcd *lcd, bool vga)
{
	corgi_lcd_send(lcd, CORGI_RESCTL, vga ? CORGI_RESCTL_VGA : CORGI_RESCTL_QVGA);
}

/* corgi_lcd.c:208-288 */
static void corgi_lcd_power_on(struct corgi_lcd *lcd, bool vga)
{
	const u8 com = CORGI_POWER0_COM_DCLK | CORGI_POWER0_COM_DOUT;

	corgi_lcd_send(lcd, CORGI_PICTRL,
		       CORGI_PICTRL_POWER_DOWN | CORGI_PICTRL_INIOFF |
		       CORGI_PICTRL_INIT_STATE | CORGI_PICTRL_COM_SIGNAL_OFF |
		       CORGI_PICTRL_DAC_SIGNAL_OFF);
	corgi_lcd_send(lcd, CORGI_POWERREG0, com);
	corgi_lcd_send(lcd, CORGI_POWERREG1, 0);

	corgi_lcd_send(lcd, CORGI_POWERREG1, CORGI_POWER1_VDD_ON);
	usleep_range(3000, 3500);

	corgi_lcd_send(lcd, CORGI_POWERREG0, com | CORGI_POWER0_DAC_ON);
	corgi_lcd_send(lcd, CORGI_PICTRL,
		       CORGI_PICTRL_INIT_STATE | CORGI_PICTRL_COM_SIGNAL_OFF);

	corgi_lcd_set_comadj(lcd, CORGI_POWER0_DAC_ON, lcd->comadj);

	corgi_lcd_send(lcd, CORGI_POWERREG0,
		       com | CORGI_POWER0_DAC_ON | CORGI_POWER0_VCC5_ON);
	corgi_lcd_send(lcd, CORGI_POWERREG1, CORGI_POWER1_GVSS_ON | CORGI_POWER1_VDD_ON);
	usleep_range(2000, 2500);

	corgi_lcd_send(lcd, CORGI_PICTRL, CORGI_PICTRL_INIT_STATE);
	corgi_lcd_send(lcd, CORGI_POWERREG0,
		       com | CORGI_POWER0_DAC_ON | CORGI_POWER0_COM_ON |
		       CORGI_POWER0_VCC5_ON);
	corgi_lcd_send(lcd, CORGI_POWERREG1,
		       CORGI_POWER1_VW_ON | CORGI_POWER1_GVSS_ON | CORGI_POWER1_VDD_ON);

	/* The panel is driven only once all of its supplies are up. */
	corgi_lcd_send(lcd, CORGI_PICTRL, 0);

	corgi_lcd_set_phase(lcd, vga);
	corgi_lcd_send(lcd, CORGI_POLCTRL, CORGI_POLCTRL_DEFAULT);
	usleep_range(1000, 1500);
	corgi_lcd_set_resctl(lcd, vga);
}

/* corgi_lcd.c:290-332 */
static void corgi_lcd_power_off(struct corgi_lcd *lcd)
{
	/* two frames at 60 Hz */
	msleep(34);

	corgi_lcd_send(lcd, CORGI_POWERREG1, CORGI_POWER1_GVSS_ON | CORGI_POWER1_VDD_ON);

	corgi_lcd_send(lcd, CORGI_PICTRL, CORGI_PICTRL_COM_SIGNAL_OFF);
	corgi_lcd_send(lcd, CORGI_POWERREG0, CORGI_POWER0_DAC_ON | CORGI_POWER0_VCC5_ON);

	/* common voltage bias to 0 V */
	corgi_lcd_set_comadj(lcd, CORGI_POWER0_DAC_ON | CORGI_POWER0_VCC5_ON, 0);

	corgi_lcd_send(lcd, CORGI_POWERREG1, CORGI_POWER1_VDD_ON);
	corgi_lcd_send(lcd, CORGI_POWERREG0, CORGI_POWER0_DAC_ON);
	corgi_lcd_send(lcd, CORGI_PICTRL,
		       CORGI_PICTRL_INIOFF | CORGI_PICTRL_DAC_SIGNAL_OFF |
		       CORGI_PICTRL_POWER_DOWN | CORGI_PICTRL_COM_SIGNAL_OFF);
	corgi_lcd_send(lcd, CORGI_POWERREG0, 0);
	corgi_lcd_send(lcd, CORGI_POWERREG1, 0);
}

static int corgi_lcd_bl_update_status(struct backlight_device *bl)
{
	struct corgi_lcd *lcd = bl_get_data(bl);
	int duty = backlight_get_brightness(bl);

	/* The timing generator skips duty codes 0x11-0x1f. */
	if (duty > 0x10)
		duty += 0x10;

	mutex_lock(&lcd->lock);
	corgi_lcd_send(lcd, CORGI_DUTYCTRL, duty);
	gpiod_set_value_cansleep(lcd->bl_cont, !!(duty & 0x20));
	mutex_unlock(&lcd->lock);

	return 0;
}

static const struct backlight_ops corgi_lcd_bl_ops = {
	.options	= BL_CORE_SUSPENDRESUME,
	.update_status	= corgi_lcd_bl_update_status,
};

static int corgi_lcd_bridge_attach(struct drm_bridge *bridge,
				   struct drm_encoder *encoder,
				   enum drm_bridge_attach_flags flags)
{
	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	return 0;
}

static enum drm_mode_status corgi_lcd_bridge_mode_valid(struct drm_bridge *bridge,
							const struct drm_display_info *info,
							const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(corgi_lcd_modes); i++)
		if (mode->hdisplay == corgi_lcd_modes[i].hdisplay &&
		    mode->vdisplay == corgi_lcd_modes[i].vdisplay)
			return MODE_OK;

	return MODE_BAD;
}

static int corgi_lcd_bridge_get_modes(struct drm_bridge *bridge,
				      struct drm_connector *connector)
{
	struct corgi_lcd *lcd = bridge_to_corgi_lcd(bridge);
	static const u32 bus_format = MEDIA_BUS_FMT_RGB565_1X16;
	struct drm_display_mode *mode;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(corgi_lcd_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &corgi_lcd_modes[i]);
		if (!mode)
			return i;

		mode->width_mm = lcd->width_mm;
		mode->height_mm = lcd->height_mm;
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = lcd->width_mm;
	connector->display_info.height_mm = lcd->height_mm;
	connector->display_info.bus_flags = DRM_BUS_FLAG_DE_HIGH |
					    DRM_BUS_FLAG_PIXDATA_SAMPLE_POSEDGE;
	drm_display_info_set_bus_formats(&connector->display_info, &bus_format, 1);

	return ARRAY_SIZE(corgi_lcd_modes);
}

static void corgi_lcd_bridge_atomic_enable(struct drm_bridge *bridge,
					   struct drm_atomic_commit *state)
{
	struct corgi_lcd *lcd = bridge_to_corgi_lcd(bridge);
	const struct drm_crtc_state *crtc_state;
	struct drm_connector *connector;
	bool vga = true;

	connector = drm_atomic_get_new_connector_for_encoder(state, bridge->encoder);
	if (connector) {
		const struct drm_connector_state *conn_state =
			drm_atomic_get_new_connector_state(state, connector);

		crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
		vga = crtc_state->adjusted_mode.hdisplay == 480;
	}

	mutex_lock(&lcd->lock);
	if (lcd->powered) {
		corgi_lcd_set_phase(lcd, vga);
		corgi_lcd_set_resctl(lcd, vga);
	} else {
		corgi_lcd_power_on(lcd, vga);
	}
	lcd->powered = true;
	mutex_unlock(&lcd->lock);

	backlight_enable(lcd->bl);
}

static void corgi_lcd_bridge_atomic_disable(struct drm_bridge *bridge,
					    struct drm_atomic_commit *state)
{
	struct corgi_lcd *lcd = bridge_to_corgi_lcd(bridge);

	backlight_disable(lcd->bl);

	mutex_lock(&lcd->lock);
	if (lcd->powered)
		corgi_lcd_power_off(lcd);
	lcd->powered = false;
	mutex_unlock(&lcd->lock);
}

static const struct drm_bridge_funcs corgi_lcd_bridge_funcs = {
	.attach			= corgi_lcd_bridge_attach,
	.mode_valid		= corgi_lcd_bridge_mode_valid,
	.get_modes		= corgi_lcd_bridge_get_modes,
	.atomic_enable		= corgi_lcd_bridge_atomic_enable,
	.atomic_disable		= corgi_lcd_bridge_atomic_disable,
	.atomic_create_state	= drm_atomic_helper_bridge_create_state,
	.atomic_duplicate_state	= drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_bridge_destroy_state,
};

/*
 * A factory record is the boot loader's 32-bit keyword followed by the
 * 32-bit value. Returns -ENOENT when there is no usable record.
 */
static int corgi_lcd_read_param(struct device *dev, const char *name, u32 magic,
				u32 *value)
{
	struct nvmem_cell *cell;
	size_t len;
	void *buf;
	int ret = -ENOENT;

	cell = devm_nvmem_cell_get(dev, name);
	if (IS_ERR(cell)) {
		ret = PTR_ERR(cell);
		return ret == -EOPNOTSUPP ? -ENOENT : ret;
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	if (len == 8 && get_unaligned_le32(buf) == magic) {
		*value = get_unaligned_le32(buf + 4);
		ret = 0;
	}
	kfree(buf);

	return ret;
}

static int corgi_lcd_probe(struct spi_device *spi)
{
	struct backlight_properties props = {
		.type		= BACKLIGHT_RAW,
		.max_brightness	= CORGI_BL_MAX,
		.brightness	= CORGI_BL_DEFAULT,
		.power		= BACKLIGHT_POWER_OFF,
	};
	struct device *dev = &spi->dev;
	struct corgi_lcd *lcd;
	u32 val;
	int ret;

	/*
	 * The SPI id is shared with the corgi_lcd backlight driver, which
	 * the board files register by name; leave those devices to it.
	 */
	if (!dev->of_node)
		return -ENODEV;

	lcd = devm_drm_bridge_alloc(dev, struct corgi_lcd, bridge,
				    &corgi_lcd_bridge_funcs);
	if (IS_ERR(lcd))
		return PTR_ERR(lcd);

	lcd->spi = spi;
	lcd->phadadj = -1;

	ret = devm_mutex_init(dev, &lcd->lock);
	if (ret)
		return ret;

	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up SPI\n");

	lcd->bl_cont = devm_gpiod_get_optional(dev, "bl-cont", GPIOD_OUT_LOW);
	if (IS_ERR(lcd->bl_cont))
		return dev_err_probe(dev, PTR_ERR(lcd->bl_cont),
				     "failed to get the backlight bit 5 GPIO\n");

	val = 125;
	device_property_read_u32(dev, "sharp,comadj-default", &val);
	ret = corgi_lcd_read_param(dev, "comadj", CORGI_COMADJ_MAGIC, &val);
	if (ret && ret != -ENOENT)
		return dev_err_probe(dev, ret, "failed to read the common voltage\n");
	if (val > 0xff)
		return dev_err_probe(dev, -EINVAL, "common voltage %u out of range\n", val);
	lcd->comadj = val;

	ret = corgi_lcd_read_param(dev, "phadadj", CORGI_PHAD_MAGIC, &val);
	if (!ret)
		lcd->phadadj = val & 0xf;
	else if (ret != -ENOENT)
		return dev_err_probe(dev, ret, "failed to read the phase adjustment\n");

	device_property_read_u32(dev, "width-mm", &lcd->width_mm);
	device_property_read_u32(dev, "height-mm", &lcd->height_mm);

	lcd->bl = devm_backlight_device_register(dev, dev_name(dev), dev, lcd,
						 &corgi_lcd_bl_ops, &props);
	if (IS_ERR(lcd->bl))
		return dev_err_probe(dev, PTR_ERR(lcd->bl),
				     "failed to register the backlight\n");

	lcd->bridge.of_node = dev->of_node;
	lcd->bridge.type = DRM_MODE_CONNECTOR_DPI;
	lcd->bridge.ops = DRM_BRIDGE_OP_MODES;
	spi_set_drvdata(spi, lcd);

	return devm_drm_bridge_add(dev, &lcd->bridge);
}

/*
 * Unbinding the timing generator alone does not disable the bridge, so
 * switch the panel off here instead of leaving its supplies up.
 */
static void corgi_lcd_remove(struct spi_device *spi)
{
	struct corgi_lcd *lcd = spi_get_drvdata(spi);

	backlight_disable(lcd->bl);

	mutex_lock(&lcd->lock);
	if (lcd->powered)
		corgi_lcd_power_off(lcd);
	lcd->powered = false;
	mutex_unlock(&lcd->lock);
}

static const struct of_device_id corgi_lcd_of_match[] = {
	{ .compatible = "sharp,corgi-lcd" },
	{ }
};
MODULE_DEVICE_TABLE(of, corgi_lcd_of_match);

static const struct spi_device_id corgi_lcd_spi_ids[] = {
	{ "corgi-lcd" },
	{ }
};
MODULE_DEVICE_TABLE(spi, corgi_lcd_spi_ids);

static struct spi_driver corgi_lcd_driver = {
	.driver = {
		.name = "panel-sharp-corgi",
		.of_match_table = corgi_lcd_of_match,
	},
	.id_table = corgi_lcd_spi_ids,
	.probe = corgi_lcd_probe,
	.remove = corgi_lcd_remove,
};
module_spi_driver(corgi_lcd_driver);

MODULE_DESCRIPTION("Sharp SL-C7x0 LCD timing generator and panel");
MODULE_LICENSE("GPL");
