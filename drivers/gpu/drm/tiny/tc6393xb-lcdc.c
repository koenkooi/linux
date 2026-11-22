// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the LCD controller of the Toshiba TC6393XB.
 *
 * Copyright(C) 2005-2006 Chris Humbert
 * Copyright(C) 2005 Dirk Opfer
 * Copyright(C) 2007,2008 Dmitry Baryshkov
 *
 * The controller scans RGB565 out of the 1 MiB of video memory inside the
 * chip, which the host reaches only as uncached memory on its static
 * memory bus. Like mq11xx.c, the driver renders into a shmem-backed
 * shadow plane and copies the damaged rectangles into video memory on
 * each update, after the CRTC enable. Vblank events come from a timer.
 *
 * The register program is the one of the former tmiofb driver
 * (drivers/video/fbdev/tmiofb.c, Ian Molton, Dirk Opfer, Chris Humbert,
 * Dmitry Baryshkov), and the per-mode pixel clock PLL values and margins
 * come from the removed tosa board file. The 2D accelerator and its
 * command FIFO are not used, but the FIFO space at the top of video memory
 * is still kept free and programmed, as tmiofb always did.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/core.h>
#include <linux/mfd/tc6393xb.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regmap.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_bridge_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fbdev_shmem.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_plane.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_rect.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

#define DRIVER_NAME	"tc6393xb-lcdc"
#define DRIVER_DESC	"Toshiba TC6393XB LCD controller"
#define DRIVER_MAJOR	1
#define DRIVER_MINOR	0

/* LCD host controller configuration registers ("config" window) */
#define CCR_CMD		0x04
#define CCR_BASEL	0x10
#define CCR_BASEH	0x12
#define CCR_UGCC	0x40
#define CCR_GCC		0x42
#define CCR_USC		0x50
#define CCR_VRAMRTC	0x60
#define CCR_VRAMSAC	0x62
#define CCR_VRAMBC	0x64

/* LCD controller registers ("regs" window) */
#define LCR_VHPN	0x008
#define LCR_CFSAL	0x00a
#define LCR_CFSAH	0x00c
#define LCR_CFS		0x00e
#define LCR_CFWS	0x010
#define LCR_BBIE	0x012
#define LCR_CFC		0x022
#define LCR_LCDCCRC	0x100
#define LCR_LCDCC	0x102
#define LCR_GDSAL	0x122
#define LCR_GDSAH	0x124
#define LCR_VHPCL	0x12a
#define LCR_VHPCH	0x12c
#define LCR_GM		0x12e
#define LCR_HT		0x140
#define LCR_HDS		0x142
#define LCR_HSS		0x144
#define LCR_HSE		0x146
#define LCR_HNP		0x14c
#define LCR_VT		0x150
#define LCR_VDS		0x152
#define LCR_VSS		0x154
#define LCR_VSE		0x156
#define LCR_ILN		0x162
#define LCR_SP		0x164
#define LCR_MISC	0x166
#define LCR_VCS		0x18e

#define LCR_LCDCCRC_STOP_CKP	BIT(2)
#define LCR_LCDCCRC_SOFT_RESET	BIT(0)
#define LCR_LCDCCRC_DEFAULT	0x0010
#define LCR_MISC_RGB565		3

/* Accelerator command FIFO at the top of video memory, in 32-bit words. */
#define TC6393XB_LCDC_FIFO_WORDS	512
#define TC6393XB_LCDC_FIFO_BYTES	(4 * TC6393XB_LCDC_FIFO_WORDS)

/* mfd cell resource order, see drivers/mfd/tc6393xb.c */
#define TC6393XB_LCDC_RES_REGS	0
#define TC6393XB_LCDC_RES_VRAM	2

struct tc6393xb_lcdc_mode {
	u16 hdisplay;
	u16 vdisplay;
	u32 pll1cr;
};

/* tosa.c:727-753, the "pixclock" fields of tosa_tc6393xb_lcd_mode[]. */
static const struct tc6393xb_lcdc_mode tc6393xb_lcdc_modes[] = {
	{ 480, 640, 0x002cdf00 },
	{ 240, 320, 0x00e7f203 },
};

struct tc6393xb_lcdc {
	struct drm_device drm;

	struct regmap *scr8;
	struct regmap *scr16;
	void __iomem *ccr;
	void __iomem *lcr;
	void __iomem *vram;
	size_t screen_size;

	/* Chip-internal addresses of the register block and video memory. */
	u32 lcr_base;
	u32 vram_base;

	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_bridge *bridge;
};

#define to_tc6393xb_lcdc(_dev) container_of(_dev, struct tc6393xb_lcdc, drm)

static const struct tc6393xb_lcdc_mode *
tc6393xb_lcdc_find_mode(const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tc6393xb_lcdc_modes); i++)
		if (tc6393xb_lcdc_modes[i].hdisplay == mode->hdisplay &&
		    tc6393xb_lcdc_modes[i].vdisplay == mode->vdisplay)
			return &tc6393xb_lcdc_modes[i];

	return NULL;
}

static void tc6393xb_lcdc_set_power(struct tc6393xb_lcdc *lcdc, bool on)
{
	regmap_update_bits(lcdc->scr8, TC6393XB_SCR_FER, TC6393XB_FER_SLCDEN,
			   on ? TC6393XB_FER_SLCDEN : 0);
}

/* tmiofb_hw_init() */
static void tc6393xb_lcdc_hw_init(struct tc6393xb_lcdc *lcdc)
{
	u32 fifo = lcdc->vram_base + lcdc->screen_size;

	iowrite16(0x003a, lcdc->ccr + CCR_UGCC);
	iowrite16(0x003a, lcdc->ccr + CCR_GCC);
	iowrite16(0x3f00, lcdc->ccr + CCR_USC);
	usleep_range(2000, 3000);

	iowrite16(0x0000, lcdc->ccr + CCR_USC);
	iowrite16(lcdc->lcr_base >> 16, lcdc->ccr + CCR_BASEH);
	iowrite16(lcdc->lcr_base, lcdc->ccr + CCR_BASEL);
	iowrite16(0x0002, lcdc->ccr + CCR_CMD);		/* base address enable */
	iowrite16(0x40a8, lcdc->ccr + CCR_VRAMRTC);
	iowrite16(0x0018, lcdc->ccr + CCR_VRAMSAC);
	iowrite16(0x0002, lcdc->ccr + CCR_VRAMBC);
	usleep_range(2000, 3000);
	iowrite16(0x000b, lcdc->ccr + CCR_VRAMBC);

	iowrite16(fifo >> 16, lcdc->lcr + LCR_CFSAH);
	iowrite16(fifo, lcdc->lcr + LCR_CFSAL);
	iowrite16(TC6393XB_LCDC_FIFO_WORDS - 1, lcdc->lcr + LCR_CFS);
	iowrite16(1, lcdc->lcr + LCR_CFC);
	iowrite16(1, lcdc->lcr + LCR_BBIE);
	iowrite16(0, lcdc->lcr + LCR_CFWS);
}

/* tmiofb_hw_mode() */
static void tc6393xb_lcdc_hw_mode(struct tc6393xb_lcdc *lcdc,
				  const struct drm_display_mode *mode,
				  const struct tc6393xb_lcdc_mode *hw)
{
	u32 pitch = mode->hdisplay * 2;

	iowrite16(0, lcdc->lcr + LCR_GM);
	tc6393xb_lcdc_set_power(lcdc, false);
	iowrite16(LCR_LCDCCRC_DEFAULT, lcdc->lcr + LCR_LCDCCRC);

	regmap_write(lcdc->scr16, TC6393XB_SCR_PLL1CR_L, hw->pll1cr & 0xffff);
	regmap_write(lcdc->scr16, TC6393XB_SCR_PLL1CR_H, hw->pll1cr >> 16);
	tc6393xb_lcdc_set_power(lcdc, true);

	iowrite16(pitch, lcdc->lcr + LCR_VHPN);
	iowrite16(0, lcdc->lcr + LCR_GDSAH);
	iowrite16(0, lcdc->lcr + LCR_GDSAL);
	iowrite16(pitch >> 16, lcdc->lcr + LCR_VHPCH);
	iowrite16(pitch, lcdc->lcr + LCR_VHPCL);

	/* Counted from the start of the sync pulse. */
	iowrite16(0, lcdc->lcr + LCR_HSS);
	iowrite16(mode->hsync_end - mode->hsync_start, lcdc->lcr + LCR_HSE);
	iowrite16(mode->htotal - mode->hsync_start, lcdc->lcr + LCR_HDS);
	iowrite16(mode->htotal, lcdc->lcr + LCR_HT);
	iowrite16(mode->hdisplay, lcdc->lcr + LCR_HNP);
	iowrite16(0, lcdc->lcr + LCR_VSS);
	iowrite16(mode->vsync_end - mode->vsync_start, lcdc->lcr + LCR_VSE);
	iowrite16(mode->vtotal - mode->vsync_start, lcdc->lcr + LCR_VDS);
	iowrite16(mode->vtotal - mode->vsync_start + mode->vdisplay, lcdc->lcr + LCR_ILN);
	iowrite16(mode->vtotal, lcdc->lcr + LCR_VT);

	iowrite16(LCR_MISC_RGB565, lcdc->lcr + LCR_MISC);
	iowrite16(1, lcdc->lcr + LCR_GM);			/* VRAM enable */
	iowrite16(0x4007, lcdc->lcr + LCR_LCDCC);
	iowrite16(3, lcdc->lcr + LCR_SP);			/* sync polarity */

	iowrite16(LCR_LCDCCRC_DEFAULT, lcdc->lcr + LCR_LCDCCRC);
	usleep_range(5000, 6000);
	iowrite16(LCR_LCDCCRC_DEFAULT | LCR_LCDCCRC_STOP_CKP, lcdc->lcr + LCR_LCDCCRC);
	usleep_range(5000, 6000);
	iowrite16(LCR_LCDCCRC_DEFAULT | LCR_LCDCCRC_STOP_CKP | LCR_LCDCCRC_SOFT_RESET,
		  lcdc->lcr + LCR_LCDCCRC);
	iowrite16(0xfffa, lcdc->lcr + LCR_VCS);
}

/* tmiofb_hw_stop() */
static void tc6393xb_lcdc_hw_stop(struct tc6393xb_lcdc *lcdc)
{
	iowrite16(0, lcdc->ccr + CCR_UGCC);
	iowrite16(0, lcdc->lcr + LCR_GM);
	tc6393xb_lcdc_set_power(lcdc, false);
	iowrite16(LCR_LCDCCRC_DEFAULT, lcdc->lcr + LCR_LCDCCRC);
}

static const u32 tc6393xb_lcdc_formats[] = {
	DRM_FORMAT_RGB565,
};

static const u64 tc6393xb_lcdc_format_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int tc6393xb_lcdc_plane_atomic_check(struct drm_plane *plane,
					    struct drm_atomic_commit *state)
{
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = NULL;

	if (plane_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, plane_state->crtc);

	return drm_atomic_helper_check_plane_state(plane_state, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, false);
}

static void tc6393xb_lcdc_plane_atomic_update(struct drm_plane *plane,
					      struct drm_atomic_commit *state)
{
	struct tc6393xb_lcdc *lcdc = to_tc6393xb_lcdc(plane->dev);
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *old_state = drm_atomic_get_old_plane_state(state, plane);
	struct drm_shadow_plane_state *shadow = to_drm_shadow_plane_state(plane_state);
	struct iosys_map vram = IOSYS_MAP_INIT_VADDR_IOMEM(lcdc->vram);
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_atomic_helper_damage_iter iter;
	unsigned int dst_pitch[DRM_FORMAT_MAX_PLANES] = { 0 };
	struct drm_rect damage;
	int idx;

	if (!fb || !plane_state->visible)
		return;

	if (!drm_dev_enter(&lcdc->drm, &idx))
		return;

	/* Video memory holds exactly the visible area, one mode line per line. */
	dst_pitch[0] = drm_rect_width(&plane_state->dst) * fb->format->cpp[0];

	drm_atomic_helper_damage_iter_init(&iter, old_state, plane_state);
	drm_atomic_for_each_plane_damage(&iter, &damage) {
		struct iosys_map dst = vram;
		struct drm_rect dst_clip = damage;

		drm_rect_translate(&dst_clip, -(plane_state->src.x1 >> 16),
				   -(plane_state->src.y1 >> 16));
		iosys_map_incr(&dst, drm_fb_clip_offset(dst_pitch[0], fb->format, &dst_clip));
		drm_fb_memcpy(&dst, dst_pitch, shadow->data, fb, &damage);
	}

	drm_dev_exit(idx);
}

static const struct drm_plane_helper_funcs tc6393xb_lcdc_plane_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = tc6393xb_lcdc_plane_atomic_check,
	.atomic_update = tc6393xb_lcdc_plane_atomic_update,
};

static const struct drm_plane_funcs tc6393xb_lcdc_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static enum drm_mode_status tc6393xb_lcdc_crtc_mode_valid(struct drm_crtc *crtc,
							  const struct drm_display_mode *mode)
{
	return tc6393xb_lcdc_find_mode(mode) ? MODE_OK : MODE_BAD;
}

static int tc6393xb_lcdc_crtc_atomic_check(struct drm_crtc *crtc,
					   struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);

	if (!crtc_state->enable)
		return 0;

	if (!tc6393xb_lcdc_find_mode(&crtc_state->mode))
		return -EINVAL;

	return drm_atomic_helper_check_crtc_primary_plane(crtc_state);
}

static void tc6393xb_lcdc_crtc_atomic_enable(struct drm_crtc *crtc,
					     struct drm_atomic_commit *state)
{
	struct tc6393xb_lcdc *lcdc = to_tc6393xb_lcdc(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	const struct tc6393xb_lcdc_mode *hw = tc6393xb_lcdc_find_mode(mode);
	int idx;

	if (WARN_ON(!hw))
		return;

	if (!drm_dev_enter(&lcdc->drm, &idx))
		return;

	regmap_update_bits(lcdc->scr16, TC6393XB_SCR_CCR, TC6393XB_CCR_MCLK_MASK,
			   TC6393XB_CCR_MCLK_48);
	tc6393xb_lcdc_hw_init(lcdc);
	tc6393xb_lcdc_hw_mode(lcdc, mode, hw);

	drm_dev_exit(idx);

	drm_crtc_vblank_on(crtc);
}

/*
 * Not guarded by drm_dev_enter(), so that the shutdown in .remove, which
 * runs after drm_dev_unplug(), still stops the scanout.
 */
static void tc6393xb_lcdc_crtc_atomic_disable(struct drm_crtc *crtc,
					      struct drm_atomic_commit *state)
{
	struct tc6393xb_lcdc *lcdc = to_tc6393xb_lcdc(crtc->dev);

	drm_crtc_vblank_off(crtc);

	tc6393xb_lcdc_hw_stop(lcdc);
	regmap_update_bits(lcdc->scr16, TC6393XB_SCR_CCR, TC6393XB_CCR_MCLK_MASK,
			   TC6393XB_CCR_MCLK_OFF);
}

static const struct drm_crtc_helper_funcs tc6393xb_lcdc_crtc_helper_funcs = {
	.mode_valid = tc6393xb_lcdc_crtc_mode_valid,
	.atomic_check = tc6393xb_lcdc_crtc_atomic_check,
	.atomic_flush = drm_crtc_vblank_atomic_flush,
	.atomic_enable = tc6393xb_lcdc_crtc_atomic_enable,
	.atomic_disable = tc6393xb_lcdc_crtc_atomic_disable,
};

static const struct drm_crtc_funcs tc6393xb_lcdc_crtc_funcs = {
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	DRM_CRTC_VBLANK_TIMER_FUNCS,
};

static const struct drm_encoder_funcs tc6393xb_lcdc_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int tc6393xb_lcdc_pipe_init(struct tc6393xb_lcdc *lcdc)
{
	struct drm_device *drm = &lcdc->drm;
	struct drm_connector *connector;
	int ret;

	ret = drm_universal_plane_init(drm, &lcdc->plane, 0, &tc6393xb_lcdc_plane_funcs,
				       tc6393xb_lcdc_formats,
				       ARRAY_SIZE(tc6393xb_lcdc_formats),
				       tc6393xb_lcdc_format_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&lcdc->plane, &tc6393xb_lcdc_plane_helper_funcs);
	drm_plane_enable_fb_damage_clips(&lcdc->plane);

	ret = drm_crtc_init_with_planes(drm, &lcdc->crtc, &lcdc->plane, NULL,
					&tc6393xb_lcdc_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&lcdc->crtc, &tc6393xb_lcdc_crtc_helper_funcs);

	ret = drm_encoder_init(drm, &lcdc->encoder, &tc6393xb_lcdc_encoder_funcs,
			       DRM_MODE_ENCODER_DPI, NULL);
	if (ret)
		return ret;
	lcdc->encoder.possible_crtcs = drm_crtc_mask(&lcdc->crtc);

	ret = drm_bridge_attach(&lcdc->encoder, lcdc->bridge, NULL,
				DRM_BRIDGE_ATTACH_NO_CONNECTOR);
	if (ret)
		return ret;

	connector = drm_bridge_connector_init(drm, &lcdc->encoder);
	if (IS_ERR(connector))
		return PTR_ERR(connector);

	return drm_connector_attach_encoder(connector, &lcdc->encoder);
}

static const struct drm_mode_config_funcs tc6393xb_lcdc_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Video memory is unclocked and the host interface unconfigured until the
 * CRTC enable has run, at boot and again after every resume, so plane
 * updates must follow it and are skipped while the CRTC is off. The
 * enabling modeset marks the whole plane damaged, which uploads the full
 * frame.
 */
static const struct drm_mode_config_helper_funcs tc6393xb_lcdc_mode_config_helper_funcs = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

DEFINE_DRM_GEM_FOPS(tc6393xb_lcdc_fops);

static const struct drm_driver tc6393xb_lcdc_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,
	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = DRIVER_MAJOR,
	.minor = DRIVER_MINOR,
	.fops = &tc6393xb_lcdc_fops,
	DRM_GEM_SHMEM_DRIVER_OPS,
	DRM_FBDEV_SHMEM_DRIVER_OPS,
};

static int tc6393xb_lcdc_probe(struct platform_device *pdev)
{
	const struct mfd_cell *cell = mfd_get_cell(pdev);
	struct device *dev = &pdev->dev;
	struct tc6393xb_lcdc *lcdc;
	struct drm_device *drm;
	struct resource *res;
	int ret;

	if (!cell || cell->num_resources <= TC6393XB_LCDC_RES_VRAM)
		return -ENODEV;

	lcdc = devm_drm_dev_alloc(dev, &tc6393xb_lcdc_driver, struct tc6393xb_lcdc, drm);
	if (IS_ERR(lcdc))
		return PTR_ERR(lcdc);
	drm = &lcdc->drm;
	platform_set_drvdata(pdev, drm);

	lcdc->scr8 = dev_get_regmap(dev->parent, TC6393XB_REGMAP_8);
	lcdc->scr16 = dev_get_regmap(dev->parent, TC6393XB_REGMAP_16);
	if (!lcdc->scr8 || !lcdc->scr16)
		return dev_err_probe(dev, -ENODEV, "parent configuration registers missing\n");

	/* The cell resources before relocation are chip-internal addresses. */
	lcdc->lcr_base = cell->resources[TC6393XB_LCDC_RES_REGS].start;
	lcdc->vram_base = cell->resources[TC6393XB_LCDC_RES_VRAM].start;

	lcdc->lcr = devm_platform_ioremap_resource_byname(pdev, "regs");
	if (IS_ERR(lcdc->lcr))
		return PTR_ERR(lcdc->lcr);

	lcdc->ccr = devm_platform_ioremap_resource_byname(pdev, "config");
	if (IS_ERR(lcdc->ccr))
		return PTR_ERR(lcdc->ccr);

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "vram");
	if (!res)
		return -EINVAL;
	lcdc->vram = devm_ioremap_resource(dev, res);
	if (IS_ERR(lcdc->vram))
		return PTR_ERR(lcdc->vram);
	lcdc->screen_size = resource_size(res) - TC6393XB_LCDC_FIFO_BYTES;

	lcdc->bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(lcdc->bridge))
		return dev_err_probe(dev, PTR_ERR(lcdc->bridge),
				     "failed to find the panel or bridge\n");

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 240;
	drm->mode_config.max_width = 480;
	drm->mode_config.min_height = 320;
	drm->mode_config.max_height = 640;
	drm->mode_config.preferred_depth = 16;
	drm->mode_config.funcs = &tc6393xb_lcdc_mode_config_funcs;
	drm->mode_config.helper_private = &tc6393xb_lcdc_mode_config_helper_funcs;

	ret = tc6393xb_lcdc_pipe_init(lcdc);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565);

	return 0;
}

static void tc6393xb_lcdc_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void tc6393xb_lcdc_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static int tc6393xb_lcdc_suspend(struct device *dev)
{
	return drm_mode_config_helper_suspend(dev_get_drvdata(dev));
}

static int tc6393xb_lcdc_resume(struct device *dev)
{
	return drm_mode_config_helper_resume(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(tc6393xb_lcdc_pm_ops, tc6393xb_lcdc_suspend,
				tc6393xb_lcdc_resume);

static const struct of_device_id tc6393xb_lcdc_of_match[] = {
	{ .compatible = "toshiba,tc6393xb-lcdc" },
	{ }
};
MODULE_DEVICE_TABLE(of, tc6393xb_lcdc_of_match);

static struct platform_driver tc6393xb_lcdc_platform_driver = {
	.probe = tc6393xb_lcdc_probe,
	.remove = tc6393xb_lcdc_remove,
	.shutdown = tc6393xb_lcdc_shutdown,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = tc6393xb_lcdc_of_match,
		.pm = pm_sleep_ptr(&tc6393xb_lcdc_pm_ops),
	},
};
module_platform_driver(tc6393xb_lcdc_platform_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
