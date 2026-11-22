// SPDX-License-Identifier: GPL-2.0-only
/*
 * TFT panel powered through the Sharp LoCoMo companion chip
 *
 * Copyright 2005 John Lenz <lenz@cs.wisc.edu>
 *
 * The panel's supplies are switched by LoCoMo GPIO lines, its charge
 * pump runs from the chip's TFT control signals, and its common
 * electrode voltage (comadj) comes from a DAC channel. The power
 * sequence is the one of the vendor kernels; the timings come from the
 * devicetree since the panel is fitted to more than one machine.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/media-bus-format.h>
#include <linux/mfd/locomo.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <drm/drm_connector.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

/*
 * Only the TC values the vendor code writes are known: 0x01 and then 0x05
 * at power-up, 0x06 and then 0 at power-down. Its comments name the bits
 * inconsistently; these names are the reading that matches the 0x05 and
 * 0x06 comments.
 */
#define LOCOMO_TC_CPSEN		BIT(0)
#define LOCOMO_TC_CPSOUT	BIT(1)
#define LOCOMO_TC_TFTCRST	BIT(2)

/* Charge pump start delay programmed by the vendor code. */
#define LOCOMO_CPSD_DELAY	6

#define COMADJ_MAGIC		"CMAD"

struct locomo_panel {
	struct drm_panel panel;
	struct regmap *regmap;
	struct drm_display_mode mode;
	u32 bus_flags;
	enum drm_panel_orientation orientation;

	struct gpio_desc *vsha;
	struct gpio_desc *vshd;
	struct gpio_desc *vee;
	struct gpio_desc *mod;

	struct iio_channel *comadj_dac;
	u32 comadj;
};

static inline struct locomo_panel *to_locomo_panel(struct drm_panel *panel)
{
	return container_of(panel, struct locomo_panel, panel);
}

/*
 * The vendor framebuffer powered the panel before it started the LCD
 * controller. The atomic helpers start the CRTC first, so the controller
 * is already scanning out when this runs; nothing in the vendor sources
 * says the panel depends on that order.
 */
static int locomo_panel_prepare(struct drm_panel *panel)
{
	struct locomo_panel *p = to_locomo_panel(panel);
	int ret;

	gpiod_set_value_cansleep(p->vsha, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(p->vshd, 1);
	usleep_range(2000, 3000);

	ret = iio_write_channel_raw(p->comadj_dac, p->comadj);
	if (ret)
		dev_warn(panel->dev, "failed to set comadj: %d\n", ret);
	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(p->vee, 1);
	usleep_range(10000, 11000);

	regmap_write(p->regmap, LOCOMO_TC, LOCOMO_TC_CPSEN);
	regmap_write(p->regmap, LOCOMO_CPSD, LOCOMO_CPSD_DELAY);
	regmap_write(p->regmap, LOCOMO_TC, LOCOMO_TC_TFTCRST | LOCOMO_TC_CPSEN);
	usleep_range(10000, 11000);

	gpiod_set_value_cansleep(p->mod, 1);

	return 0;
}

/* Not prepare() backwards: VSHA drops first and VSHD last. */
static int locomo_panel_unprepare(struct drm_panel *panel)
{
	struct locomo_panel *p = to_locomo_panel(panel);

	regmap_write(p->regmap, LOCOMO_TC, LOCOMO_TC_TFTCRST | LOCOMO_TC_CPSOUT);
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(p->vsha, 0);
	msleep(110);
	gpiod_set_value_cansleep(p->vee, 0);
	msleep(700);

	regmap_write(p->regmap, LOCOMO_TC, 0);
	gpiod_set_value_cansleep(p->mod, 0);
	gpiod_set_value_cansleep(p->vshd, 0);

	return 0;
}

static int locomo_panel_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	static const u32 bus_format = MEDIA_BUS_FMT_RGB565_1X16;
	struct locomo_panel *p = to_locomo_panel(panel);
	struct drm_display_mode *mode;
	int ret;

	mode = drm_mode_duplicate(connector->dev, &p->mode);
	if (!mode)
		return -ENOMEM;

	mode->type |= DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	connector->display_info.bus_flags = p->bus_flags;

	ret = drm_display_info_set_bus_formats(&connector->display_info,
					       &bus_format, 1);
	if (ret)
		return ret;

	return 1;
}

static enum drm_panel_orientation locomo_panel_get_orientation(struct drm_panel *panel)
{
	return to_locomo_panel(panel)->orientation;
}

static const struct drm_panel_funcs locomo_panel_funcs = {
	.prepare = locomo_panel_prepare,
	.unprepare = locomo_panel_unprepare,
	.get_modes = locomo_panel_get_modes,
	.get_orientation = locomo_panel_get_orientation,
};

/*
 * The factory comadj value sits in a boot loader parameter record that a
 * loader may not have left in place, so it is used only when its magic
 * matches.
 */
static int locomo_panel_read_comadj(struct device *dev, u32 *comadj)
{
	struct nvmem_cell *cell;
	size_t len;
	u8 *buf;
	u32 val;

	cell = devm_nvmem_cell_get(dev, "comadj");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -ENOENT || PTR_ERR(cell) == -EOPNOTSUPP)
			return 0;
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get comadj cell\n");
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(dev, PTR_ERR(buf),
				     "failed to read comadj cell\n");

	if (len == 8 && !memcmp(buf, COMADJ_MAGIC, 4)) {
		val = get_unaligned_le32(buf + 4);
		if (val <= 255)
			*comadj = val;
		else
			dev_warn(dev, "factory comadj %u out of range\n", val);
	} else {
		dev_info(dev, "no factory comadj, using %u\n", *comadj);
	}

	kfree(buf);

	return 0;
}

static int locomo_panel_get_gpio(struct device *dev, const char *id,
				 struct gpio_desc **out)
{
	*out = devm_gpiod_get(dev, id, GPIOD_OUT_LOW);
	if (IS_ERR(*out))
		return dev_err_probe(dev, PTR_ERR(*out),
				     "failed to get %s GPIO\n", id);

	return 0;
}

static int locomo_panel_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct locomo_panel *p;
	u32 val;
	int ret;

	p = devm_drm_panel_alloc(dev, struct locomo_panel, panel,
				 &locomo_panel_funcs, DRM_MODE_CONNECTOR_DPI);
	if (IS_ERR(p))
		return PTR_ERR(p);

	p->regmap = dev_get_regmap(dev->parent, NULL);
	if (!p->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent register map\n");

	/*
	 * The chip core switches every rail off when it probes, so the
	 * rails are requested low rather than taken over as they are.
	 */
	ret = locomo_panel_get_gpio(dev, "vsha", &p->vsha);
	if (ret)
		return ret;
	ret = locomo_panel_get_gpio(dev, "vshd", &p->vshd);
	if (ret)
		return ret;
	ret = locomo_panel_get_gpio(dev, "vee", &p->vee);
	if (ret)
		return ret;
	ret = locomo_panel_get_gpio(dev, "mod", &p->mod);
	if (ret)
		return ret;

	p->comadj_dac = devm_iio_channel_get(dev, "comadj");
	if (IS_ERR(p->comadj_dac))
		return dev_err_probe(dev, PTR_ERR(p->comadj_dac),
				     "failed to get comadj DAC channel\n");

	ret = of_property_read_u32(np, "sharp,comadj-default", &p->comadj);
	if (ret || p->comadj > 255)
		return dev_err_probe(dev, -EINVAL,
				     "missing or invalid sharp,comadj-default\n");

	ret = locomo_panel_read_comadj(dev, &p->comadj);
	if (ret)
		return ret;

	ret = of_get_drm_panel_display_mode(np, &p->mode, &p->bus_flags);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read panel-timing\n");

	if (!of_property_read_u32(np, "width-mm", &val))
		p->mode.width_mm = val;
	if (!of_property_read_u32(np, "height-mm", &val))
		p->mode.height_mm = val;

	ret = drm_of_get_panel_orientation(np, &p->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read rotation\n");

	ret = drm_panel_of_backlight(&p->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get backlight\n");

	return devm_drm_panel_add(dev, &p->panel);
}

static const struct of_device_id locomo_panel_of_match[] = {
	{ .compatible = "sharp,locomo-lcd" },
	{ }
};
MODULE_DEVICE_TABLE(of, locomo_panel_of_match);

static struct platform_driver locomo_panel_driver = {
	.probe = locomo_panel_probe,
	.driver = {
		.name = "locomo-lcd",
		.of_match_table = locomo_panel_of_match,
	},
};
module_platform_driver(locomo_panel_driver);

MODULE_AUTHOR("John Lenz <lenz@cs.wisc.edu>");
MODULE_DESCRIPTION("Sharp LoCoMo TFT panel driver");
MODULE_LICENSE("GPL");
