// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRM driver for the Marvell PXA2xx and PXA3xx integrated LCD controller.
 *
 * Copyright (C) 2026 Koen Kooi <koen@dominion.thruhere.net>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_bridge.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_debugfs.h>
#include <drm/drm_drv.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_module.h>
#include <drm/drm_panel.h>
#include <drm/drm_plane.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_rect.h>
#include <drm/drm_vblank.h>
#include <drm/drm_vblank_helper.h>

/**
 * DOC: overview
 *
 * This is a KMS driver for the LCD controller integrated in the Marvell
 * PXA25x, PXA27x and PXA3xx application processors. It binds the same
 * device tree nodes that the legacy fbdev driver
 * ``drivers/video/fbdev/pxafb.c`` binds, and lands beside it rather than
 * replacing it, the way ``drm/pl111`` landed beside ``amba-clcd``.
 * ``drivers/Makefile`` links ``video/`` before ``gpu/`` and a device binds
 * the first matching registered driver, so a kernel that wants this driver
 * must not build ``CONFIG_FB_PXA``.
 *
 * The controller scans system memory directly through its own frame
 * descriptor DMA engine, so the framebuffer is a physically contiguous GEM
 * DMA object that the hardware reads in place. The shadow-buffer shape used
 * by the other small DRM drivers for this class of handheld
 * (``drm/tiny/mq11xx.c``, ``drm/tiny/w100.c``) does not apply here: those
 * chips hold their pixels in on-chip VRAM behind a slow 16-bit static memory
 * bank, which is why they render into cached system memory and copy out. This
 * controller has no VRAM at all and there is nothing to copy into.
 *
 * Panel supplies and timings are not this driver's business. They belong to a
 * &drm_panel reached over the OF graph, because this is generic SoC
 * silicon and per-board rail sequencing inside it would be board detection in
 * a shared driver. The panel bridge owns the connector.
 *
 * The PXA27x and PXA3xx controllers add LCCR4, LCCR5 and LCSR1 and the
 * overlay and cursor DMA channels to the PXA25x register set. The driver
 * has to program those registers even where it does not use the channels:
 * LCCR5 resets to every source unmasked, and a bootloader may leave an
 * overlay enabled or LCCR4[PCDDIV] set. Older devicetrees give the
 * controller the generic ``marvell,pxa2xx-lcdc`` compatible on every
 * generation, so for that compatible the generation is taken from the
 * machine compatible.
 *
 * The PXA27x base plane has two layouts, and the primary plane's format
 * picks one. RGB565 is the plain layout, the only one the earlier and later
 * parts have here. XRGB1555 is the layered one: the base is read as RGBT
 * 5:5:5, the format the manual requires whenever an overlay is enabled, and
 * the overlays sit above it. The layout is controller-wide configuration
 * that may only change while the controller is stopped, so switching
 * between the two formats is a full modeset.
 *
 * DOC: overlays
 *
 * On the PXA27x, overlay 1 and overlay 2 are DRM overlay planes with
 * immutable zpos: the base at 0, overlay 2 at 1 and overlay 1 at 2, the
 * order the controller composes them in with LCCR0[OUC] set. They can only
 * be enabled in the layered layout. Neither scales, and neither may reach
 * outside the screen, which the manual leaves undefined and which the
 * controller could not crop anyway, having no stride register.
 *
 * There is no per-plane alpha and no colour key. What the hardware has is
 * a transparency bit in each pixel, the X bit of XRGB1555: with it set and
 * every colour bit clear the pixel shows the layer below; with it set and
 * any colour bit set, overlay 1 blends with what is below by the LCCR4
 * K1-K3 constants. That is not DRM's per-plane alpha, which applies to every
 * pixel alike, and the bit is the inverse of an alpha bit, so neither an
 * alpha property nor ARGB1555 is offered, and DRM has no generic colour key
 * property to map anything else to. K1-K3 are set to draw half transparent
 * pixels opaque, which leaves 0x8000 as the one transparent XRGB1555 value
 * on either overlay. A client that fills the X bit with ones therefore sees
 * black pixels show the layer below, although DRM defines the X bit as one
 * to be ignored. Overlay 2 has no half transparency at all, so with the X
 * bit and a colour bit set its pixel is expected to be opaque, which is
 * unverified on hardware. Overlay 2 in a YCbCr format is never transparent.
 *
 * A running overlay is reprogrammed in two steps: new control register
 * values, then a branch of each of its DMA channels to a new descriptor,
 * which the controller requires after every control register change. The
 * branches take effect at the end of the current frame, and the commit's
 * event waits for the branch status of every one of those channels, as the
 * old framebuffer is read until then. A status that has not arrived within
 * a few frames is given up on with a warning, so that a channel that never
 * reports cannot hold every later commit.
 *
 * DOC: cursor
 *
 * The PXA27x hardware cursor is a cursor plane at zpos 3, above everything,
 * and like the overlays it needs the layered layout. It takes a 32x32 or
 * 64x64 ARGB8888 framebuffer, which atomic_check converts into the
 * controller's two bit per pixel image and four-entry colour map or
 * refuses, see pxa_lcdc_cursor_convert(). The converted image lives in one
 * of three driver buffers, so the framebuffer itself is never read by the
 * controller and a legacy cursor update, which waits for nothing, cannot
 * have it released under the hardware.
 *
 * DOC: vblank
 *
 * Vblank is the start-of-frame interrupt of the base channel. The controller
 * raises ``LCSR_SOF`` only for a frame descriptor with ``LDCMD_SOFINT`` set,
 * right after it has loaded that descriptor, which is just after the last
 * word of the previous frame was fetched; the base descriptor always has
 * the bit set and ``LCCR0_SFM`` gates the interrupt while vblank is on.
 *
 * A page flip rewrites the self-linked base descriptor in place, and the
 * next descriptor load picks it up. Each flip also writes a new tag into
 * the descriptor's frame ID word, which the controller copies to FIDR0 when
 * it loads the descriptor, so the start-of-frame handler knows from FIDR0
 * whether the frame that has just started is the flipped one, and only then
 * sends the commit's event. Old framebuffers are released after that event
 * rather than after the next vblank count, so they are never freed while
 * the controller still reads them.
 *
 * A driver that has vblank enabled but never receives the interrupt makes
 * every commit wait for an event that never arrives, which on a machine
 * whose only console is the panel is unrecoverable. The first enable
 * therefore polls the raw ``LCSR_SOF`` status for a few frames, and if the
 * bit never sets, vblank falls back to a timer at the mode's refresh rate.
 *
 * Nor may a commit depend on the interrupts alone. Work given to the
 * controller arms a watchdog with the same deadline as a branch, unless
 * older work still pending has an earlier one. If the work is still pending
 * when it runs, a controller that is disabled or whose base channel fetch
 * address no longer moves is taken as stalled and restarted from the mode
 * and the latest layer state. Restarting blanks the panel for a frame, and
 * an overlay underrun alone does not show a stall, so a controller that is
 * still fetching is left running: it has only lost a status report. Either
 * way the pending work is taken as done and the event is sent. The
 * ``watchdog`` debugfs file counts both outcomes.
 *
 * FIFO underruns are not unmasked, because an underrunning controller would
 * raise them continuously. Their sticky status bits are counted from the
 * interrupt handler instead and reported in debugfs.
 *
 * ``LCSR_BER`` (bus error) and ``LCSR_ABC`` have no mask bit in LCCR0 at
 * all, so the handler also has to acknowledge them.
 */

#define DRIVER_NAME	"pxa-lcdc"
#define DRIVER_DESC	"Marvell PXA2xx/PXA3xx LCD controller"

/*
 * Register offsets and bit definitions, transcribed from
 * drivers/video/fbdev/pxa3xx-regs.h. That header is private to the fbdev
 * driver and is not exported, so the subset this driver needs is carried
 * here rather than included across subsystems. Only the registers a
 * single-panel active TFT configuration uses appear below.
 */
#define LCCR0			0x000
#define LCCR1			0x004
#define LCCR2			0x008
#define LCCR3			0x00c
#define LCCR4			0x010	/* PXA27x and later */
#define LCCR5			0x014	/* PXA27x and later */
#define FBR0			0x020
#define LCSR1			0x034	/* PXA27x and later */
#define LCSR			0x038
#define OVL1C1			0x050	/* PXA27x and later */
#define OVL1C2			0x060	/* PXA27x and later */
#define OVL2C1			0x070	/* PXA27x and later */
#define OVL2C2			0x080	/* PXA27x and later */
#define CCR			0x090	/* PXA27x and later */
#define FBR5			0x110	/* PXA27x and later */
#define FDADR0			0x200

/*
 * The DMA channels of the PXA27x, each with its own descriptor registers:
 * 0 the base, 1 overlay 1, 2 to 4 the Y (or RGB), Cb and Cr planes of
 * overlay 2 and 5 the cursor. Channel 6 feeds smart panels only.
 */
#define PXA_LCDC_CH_OVL1	1
#define PXA_LCDC_CH_OVL2	2
#define PXA_LCDC_NUM_OVL_CH	4	/* channels 1 to 4 */
#define PXA_LCDC_CH_CURSOR	5

#define FDADR(ch)		(FDADR0 + (ch) * 0x10)

#define LCCR0_ENB		BIT(0)	/* controller enable */
#define LCCR0_LDM		BIT(3)	/* disable-done interrupt mask */
#define LCCR0_SFM		BIT(4)	/* start-of-frame interrupt mask */
#define LCCR0_IUM		BIT(5)	/* input FIFO underrun mask */
#define LCCR0_EFM		BIT(6)	/* end-of-frame interrupt mask */
#define LCCR0_PAS		BIT(7)	/* active (TFT) rather than passive */
#define LCCR0_DIS		BIT(10)	/* graceful disable */
#define LCCR0_QDM		BIT(11)	/* quick-disable interrupt mask */
#define LCCR0_BM		BIT(20)	/* branch interrupt mask */
#define LCCR0_OUM		BIT(21)	/* output FIFO underrun mask */
#define LCCR0_RDSTM		BIT(23)	/* smart panel read status mask */
#define LCCR0_CMDIM		BIT(24)	/* smart panel command mask */
#define LCCR0_OUC		BIT(25)	/* overlays above rather than below base */
#define LCCR0_LDDALT		BIT(26)	/* RGBT 5:5:5 base driven as 5:6:5 */

/* Every maskable interrupt source in LCCR0 on the PXA25x. */
#define LCCR0_ALL_MASKS		(LCCR0_LDM | LCCR0_SFM | LCCR0_IUM | \
				 LCCR0_EFM | LCCR0_QDM | LCCR0_BM | LCCR0_OUM)
/* The sources the PXA27x and later add to LCCR0. */
#define LCCR0_LCCR45_MASKS	(LCCR0_RDSTM | LCCR0_CMDIM)

/*
 * Start-of-frame, end-of-frame, branch and input underrun masks for channels
 * 1 to 6, one six-bit group each at bits 0, 8, 16 and 24.
 */
#define LCCR5_ALL_MASKS		0x3f3f3f3f
#define LCCR5_BSM_BRANCH	GENMASK(20, 16)	/* branch, channels 1 to 5 */

#define LCCR4_PCDDIV		BIT(31)	/* pixel clock is LCLK / (PCD + 1) */
/* K1, K2 and K3 all at 8/8: a half transparent pixel is drawn opaque. */
#define LCCR4_K_OPAQUE		GENMASK(8, 0)

#define FSADR0			0x204	/* current fetch address, read-only */
#define FIDR0			0x208	/* frame ID of the loaded descriptor */

/*
 * Every source is masked while the controller runs, the FIFO underrun ones
 * included, as the driver has no per-frame use for them. Disable-done stays
 * masked too: PXA270 erratum E51 says its interrupt is not always raised,
 * so the status bit is polled instead.
 */

/*
 * Every timing field is a fixed-width bit field, most of them biased by one,
 * so a mode outside these ranges would wrap into the neighbouring field.
 */
#define PXA_LCDC_MAX_ACTIVE	1024	/* PPL, LPP: 10 bits, minus one */
#define PXA_LCDC_MAX_SYNC	64	/* HSW, VSW: 6 bits, minus one */
#define PXA_LCDC_MAX_HPORCH	256	/* ELW, BLW: 8 bits, minus one */
#define PXA_LCDC_MAX_VPORCH	255	/* EFW, BFW: 8 bits, not biased */

#define LCCR1_PPL(x)		(((x) - 1) << 0)	/* pixels per line */
#define LCCR1_HSW(x)		(((x) - 1) << 10)	/* hsync width */
#define LCCR1_ELW(x)		(((x) - 1) << 16)	/* front porch */
#define LCCR1_BLW(x)		(((x) - 1) << 24)	/* back porch */

#define LCCR2_LPP(x)		(((x) - 1) << 0)	/* lines per panel */
#define LCCR2_VSW(x)		(((x) - 1) << 10)	/* vsync width */
#define LCCR2_EFW(x)		((x) << 16)	/* front porch, not biased */
#define LCCR2_BFW(x)		((x) << 24)	/* back porch, not biased */

#define LCCR3_PCD(x)		((x) << 0)	/* pixel clock divisor */
#define LCCR3_PCD_MAX		255
#define LCCR3_VSP		BIT(20)	/* vsync active low */
#define LCCR3_HSP		BIT(21)	/* hsync active low */
#define LCCR3_PCP		BIT(22)	/* data driven on the falling edge */
#define LCCR3_OEP		BIT(23)	/* output enable active low */
/*
 * The bits-per-pixel field is three bits at 24 with a fourth bit at 29 on
 * later parts. This driver scans out 16 bits per pixel and nothing else, so
 * only that one encoding is named. On the PXA27x the pixel data format field
 * picks between RGB 5:6:5 (format 1) and RGBT 5:5:5 (format 4) for it.
 */
#define LCCR3_BPP_16		(4 << 24)
#define LCCR3_PDFOR_RGBT	(3 << 30)

#define LCSR_LDD		BIT(0)	/* disable done */
#define LCSR_SOF		BIT(1)	/* start of frame */
#define LCSR_BER		BIT(2)	/* bus error */
#define LCSR_IU0		BIT(4)	/* input FIFO underrun, channel 0 */
#define LCSR_IU1		BIT(5)	/* input FIFO underrun, channel 1 */
#define LCSR_OU			BIT(6)	/* output FIFO underrun */

#define LCSR_ERRORS		(LCSR_BER | LCSR_IU0 | LCSR_IU1 | LCSR_OU)

/* Input FIFO underrun of channels 2 to 6; bit 24 is reserved. */
#define LCSR1_IU_ALL		GENMASK(29, 25)
/* Branch status of channels 1 to 6. */
#define LCSR1_BS(ch)		BIT((ch) + 15)
#define LCSR1_BS_SHIFT		15

/*
 * Overlay control registers 1 and 2: size, depth and enable in the first,
 * position and, for overlay 2, the pixel format in the second. Sizes are
 * biased by one. Positions are written as the 0-based coordinate, which
 * agrees with the manual's "actual position = value + 1" if that position
 * counts from 1; unverified, matches pxafb.
 */
#define OVLC1_EN		BIT(31)
#define OVLC1_BPP(x)		((x) << 20)
#define OVLC1_LPO(x)		(((x) - 1) << 10)	/* lines */
#define OVLC1_PPL(x)		(((x) - 1) << 0)	/* pixels per line */
#define OVLC2_YPOS(x)		((x) << 10)
#define OVLC2_XPOS(x)		((x) << 0)
#define OVL2C2_FOR(x)		((x) << 20)

/* Overlay 2 pixel formats: RGB, then YCbCr packed and planar. */
#define OVL2_FOR_RGB		0
#define OVL2_FOR_YUV444_PACKED	1
#define OVL2_FOR_YUV444		2
#define OVL2_FOR_YUV422		3
#define OVL2_FOR_YUV420		4

#define OVL_BPP_16		4

#define CCR_CEN			BIT(31)
#define CCR_CYPOS(x)		((x) << 15)
#define CCR_CXPOS(x)		((x) << 5)
/* 32x32 and 64x64, two bits per pixel: three colours and transparent. */
#define CCR_CURMS_32_3COLOR	1
#define CCR_CURMS_64_3COLOR	4

/*
 * LDCMD carries the frame length in bytes in bits 20:0, of which bits 1:0
 * must be zero, and a length of zero is illegal.
 */
#define LDCMD_LENGTH_MAX	GENMASK(20, 2)
#define LDCMD_SOFINT		BIT(22)
#define LDCMD_PAL		BIT(26)	/* palette load, not frame data */

/* The frame ID word keeps its low three bits reserved. */
#define FIDR_SHIFT		3
#define FIDR_TAG_MASK		GENMASK(28, 0)

/*
 * Bit 0 of a frame branch register address is the branch request itself;
 * bit 1 asks for the channel's branch status bit once the branch is taken.
 */
#define FBR_BRANCH		BIT(0)
#define FBR_BINT		BIT(1)

/*
 * One frame descriptor finishes a frame and then reloads the descriptor at
 * @fdadr. Pointing @fdadr back at the descriptor itself makes the controller
 * re-read the same four words every frame, which is what lets a scanout
 * address change take effect without stopping the controller.
 */
struct pxa_lcdc_dma_desc {
	u32 fdadr;
	u32 fsadr;
	u32 fidr;
	u32 ldcmd;
} __aligned(16);

#define PXA_LCDC_CURSOR_MAX		64
#define PXA_LCDC_CURSOR_BYTES		(PXA_LCDC_CURSOR_MAX * PXA_LCDC_CURSOR_MAX / 4)
#define PXA_LCDC_CURSOR_TRANSPARENT	3
#define PXA_LCDC_CURSOR_BUFS		3

/*
 * One cursor image with its colour map. The channel loads the colour map
 * through @cmap_desc, then the image through @image_desc, which links back,
 * so both are reloaded every frame and a branch to @cmap_desc switches the
 * pair at once. The manual has the colour map reloaded with every cursor
 * change anyway.
 *
 * There are three: the one the channel is reading, the one a branch in
 * flight is taking it to, and the one the next change is written into.
 */
struct pxa_lcdc_cursor_buf {
	struct pxa_lcdc_dma_desc cmap_desc;
	struct pxa_lcdc_dma_desc image_desc;
	u32 cmap[4];
	u8 image[PXA_LCDC_CURSOR_BYTES];
};

/*
 * The coherent memory the controller fetches descriptors from. The PXA25x
 * has the base channel only and is given @base alone.
 *
 * The overlay channels are switched by a branch rather than by rewriting
 * the descriptor in use, because the manual requires a branch after every
 * change of an overlay's control registers anyway, so each channel has a
 * pair of self-linked descriptors and alternates between them. A channel
 * that a new format no longer fetches through branches to @idle instead,
 * which fetches @idle_data. A channel of an overlay being switched off keeps
 * its own descriptor: the overlay leaves the screen only at a frame
 * boundary, and a frame as short as @idle_data would run the FIFOs dry first.
 */
struct pxa_lcdc_dma_area {
	struct pxa_lcdc_dma_desc base;
	struct pxa_lcdc_dma_desc idle;
	struct pxa_lcdc_dma_desc chan[PXA_LCDC_NUM_OVL_CH][2];
	u32 idle_data[4] __aligned(16);
	struct pxa_lcdc_cursor_buf cursor[PXA_LCDC_CURSOR_BUFS];
};

/* Frames the first enable waits for a start-of-frame status bit. */
#define PXA_LCDC_SOF_CHECK_FRAMES	3

/*
 * Frames, and slack for interrupt latency, that something the controller
 * does at a frame boundary is given before it is taken as lost.
 */
#define PXA_LCDC_WAIT_FRAMES		3
#define PXA_LCDC_WAIT_SLACK_US		(20 * USEC_PER_MSEC)

/*
 * Warn, but still program the divider, when the achievable pixel clock misses
 * the mode by more than this. The divider is an integer, so its granularity
 * near a typical operating point is several percent; a miss larger than this
 * means the divider did not land on the panel rather than that it rounded.
 */
#define PXA_LCDC_PCLK_TOLERANCE_PCT	5

/**
 * struct pxa_lcdc_soc_data - differences between controller generations
 * @fsadr_align: FSADR ignores the address bits below this boundary
 * @has_lccr45: LCCR4, LCCR5, LCSR1, the overlay and cursor control
 *	registers and the smart panel masks in LCCR0 exist
 * @has_pcddiv: LCCR4[PCDDIV] can drop the divide-by-two from the pixel clock
 * @has_overlays: overlay 1, overlay 2 and the hardware cursor exist, along
 *	with the RGBT base format and overlay placement they need
 * @reenable_quirk: the first line after a reconfiguration keeps the
 *	previous line length until the controller is enabled a second time
 */
struct pxa_lcdc_soc_data {
	unsigned int fsadr_align;
	bool has_lccr45;
	bool has_pcddiv;
	bool has_overlays;
	bool reenable_quirk;
};

static const struct pxa_lcdc_soc_data pxa25x_data = {
	.fsadr_align = 8,
};

/* PXA270 erratum E15 is the reenable_quirk. */
static const struct pxa_lcdc_soc_data pxa27x_data = {
	.fsadr_align = 16,
	.has_lccr45 = true,
	.has_pcddiv = true,
	.has_overlays = true,
	.reenable_quirk = true,
};

/*
 * Unverified on the PXA3xx: PCDDIV is left unused, matching pxafb, the
 * alignment is taken to be the PXA27x one and the overlays stay off.
 */
static const struct pxa_lcdc_soc_data pxa3xx_data = {
	.fsadr_align = 16,
	.has_lccr45 = true,
};

/**
 * struct pxa_lcdc_format - an overlay pixel format
 * @fourcc: the DRM format
 * @ctl1: its OVLxC1 bits-per-pixel field
 * @ctl2: its OVL2C2 format field
 * @width_align: lines must hold a multiple of this many pixels, so that
 *	every line of every plane starts on a word, which the controller
 *	requires as it has no stride
 * @xpos_align: the horizontal position must be a multiple of this, which
 *	makes the position times the bits per pixel a multiple of 32;
 *	unverified, matches pxafb
 * @swap_uv: the second plane is Cr rather than Cb; the controller always
 *	fetches Cb through channel 3 and Cr through channel 4
 */
struct pxa_lcdc_format {
	u32 fourcc;
	u32 ctl1;
	u32 ctl2;
	u8 width_align;
	u8 xpos_align;
	bool swap_uv;
};

/**
 * struct pxa_lcdc_overlay_desc - what tells overlay 1 and overlay 2 apart
 * @chan: the first DMA channel; overlay 2 uses three for planar formats
 * @ctl1: offset of its OVLxC1
 * @ctl2: offset of its OVLxC2
 * @zpos: its fixed place in the stacking order
 * @formats: its pixel formats
 * @num_formats: the number of @formats
 * @ycbcr: it takes YCbCr formats
 */
struct pxa_lcdc_overlay_desc {
	unsigned int chan;
	u32 ctl1;
	u32 ctl2;
	unsigned int zpos;
	const struct pxa_lcdc_format *formats;
	unsigned int num_formats;
	bool ycbcr;
};

/**
 * struct pxa_lcdc_overlay - an overlay plane and its hardware state
 * @plane: the DRM plane
 * @desc: which overlay it is
 * @on: the overlay is enabled in OVLxC1
 * @ctl1: OVLxC1 as last written, without the enable bit
 * @ctl2: OVLxC2 as last written
 * @num_chans: DMA channels it is fetching through
 * @slot: which descriptor of each channel's pair is the current one
 *
 * Everything but @plane and @desc is protected by drm_device.event_lock.
 */
struct pxa_lcdc_overlay {
	struct drm_plane plane;
	const struct pxa_lcdc_overlay_desc *desc;
	bool on;
	u32 ctl1;
	u32 ctl2;
	unsigned int num_chans;
	unsigned int slot;
};

/*
 * Work the hardware has been given: the base channel loading a flipped
 * descriptor and the branch of each overlay and cursor channel. The
 * commit's event waits for all but the cursor, whose images are the
 * driver's own copies rather than the commit's framebuffers.
 */
#define PXA_LCDC_NUM_OVERLAYS		2

#define PXA_LCDC_PENDING_BASE		BIT(0)
#define PXA_LCDC_PENDING_CH(ch)		BIT(ch)
#define PXA_LCDC_PENDING_OVL		GENMASK(PXA_LCDC_NUM_OVL_CH, 1)
#define PXA_LCDC_PENDING_CURSOR		BIT(PXA_LCDC_CH_CURSOR)
#define PXA_LCDC_PENDING_BRANCH		(PXA_LCDC_PENDING_OVL | \
					 PXA_LCDC_PENDING_CURSOR)

struct pxa_lcdc {
	const struct pxa_lcdc_soc_data *soc;
	struct drm_device drm;
	struct drm_plane plane;
	struct pxa_lcdc_overlay overlays[PXA_LCDC_NUM_OVERLAYS];
	struct drm_plane cursor;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector *connector;

	void __iomem *base;
	struct clk *clk;

	/* The base descriptor is the first member of the area. */
	struct pxa_lcdc_dma_area *dma;
	struct pxa_lcdc_dma_desc *desc;
	dma_addr_t desc_dma;

	/*
	 * Serialises LCCR0 read-modify-writes, @running and @vblank_on.
	 * @vblank_on is what the core last asked for through enable_vblank and
	 * disable_vblank, whether or not the controller was running; LCCR0_SFM
	 * is derived from it whenever the controller is started.
	 */
	spinlock_t lock;
	bool running;
	bool vblank_on;

	/*
	 * Whether the start-of-frame interrupt was seen to work; until then
	 * vblank runs from a timer. Changes only while vblank is off.
	 */
	bool sof_ok;

	/* The frame period of the enabled mode, in microseconds. */
	u32 frame_us;

	/* The register image of the enabled mode, kept for a restart. */
	u32 lccr0;
	u32 lccr1;
	u32 lccr2;
	u32 lccr3;
	u32 lccr4;

	/*
	 * Held by the commit tail while it programs the hardware, so that the
	 * watchdog, which only tries for it, never restarts the controller
	 * under a commit.
	 */
	struct mutex hw_lock;
	struct delayed_work watchdog;

	/* Protected by drm_device.event_lock. */
	struct drm_pending_vblank_event *event;
	u32 pending;
	unsigned long branch_deadline;
	unsigned long watchdog_deadline;
	u32 watchdog_work;
	u32 watchdog_underruns;
	u32 base_tag;
	dma_addr_t base_addr;
	u32 base_length;

	/*
	 * Also protected by drm_device.event_lock: CCR and whether it has the
	 * cursor enabled, the cursor buffer the channel reads and the one a
	 * branch in flight is taking it to, or -1, and a change that arrived
	 * while the branch was in flight, to be made once it lands.
	 */
	u32 cursor_ccr;
	bool cursor_on;
	int cursor_hw;
	int cursor_flight;
	bool cursor_latched;
	int cursor_next;
	u32 cursor_next_ccr;

	/* Written only by the interrupt handler. */
	u32 input_underruns;
	u32 output_underruns;
	u32 ovl_underruns;

	/* Written only by the watchdog. */
	u32 restarts;
	u32 released;
};

/*
 * The overlay planes compute their register image and scanout addresses in
 * atomic_check. Overlay 2 fetches up to three planes, through channels 2, 3
 * and 4 in order.
 *
 * The cursor plane converts its framebuffer in atomic_check too, into
 * @image and @cmap, shifted left by @cursor_dx and up by @cursor_dy pixels
 * for a cursor partly off the top or left edge, as CCR has no negative
 * position. @cursor_fb is the framebuffer that conversion was made from.
 */
struct pxa_lcdc_plane_state {
	struct drm_plane_state base;
	u32 ctl1;
	u32 ctl2;
	unsigned int num_chans;
	dma_addr_t addr[3];
	u32 length[3];

	u32 ccr;
	const struct drm_framebuffer *cursor_fb;
	unsigned int cursor_size;
	unsigned int cursor_dx;
	unsigned int cursor_dy;
	u32 cmap[4];
	u8 image[PXA_LCDC_CURSOR_BYTES];
};

/*
 * The register image for a mode is computed in atomic_check, so that a
 * commit that cannot be programmed fails there and so that enable only
 * copies values out. @layered is the base layout that image was computed
 * for: RGBT 5:5:5 with the overlays above it, rather than RGB 5:6:5.
 */
struct pxa_lcdc_crtc_state {
	struct drm_crtc_state base;
	u32 lccr0;
	u32 lccr1;
	u32 lccr2;
	u32 lccr3;
	u32 lccr4;
	bool layered;
};

static inline struct pxa_lcdc *to_pxa_lcdc(struct drm_device *drm)
{
	return container_of(drm, struct pxa_lcdc, drm);
}

static inline struct pxa_lcdc_crtc_state *
to_pxa_lcdc_crtc_state(struct drm_crtc_state *state)
{
	return container_of(state, struct pxa_lcdc_crtc_state, base);
}

static inline struct pxa_lcdc_overlay *to_pxa_lcdc_overlay(struct drm_plane *plane)
{
	return container_of(plane, struct pxa_lcdc_overlay, plane);
}

static inline struct pxa_lcdc_plane_state *
to_pxa_lcdc_plane_state(struct drm_plane_state *state)
{
	return container_of(state, struct pxa_lcdc_plane_state, base);
}

static dma_addr_t pxa_lcdc_dma_addr(struct pxa_lcdc *lcdc, const void *p)
{
	return lcdc->desc_dma + ((const u8 *)p - (const u8 *)lcdc->dma);
}

static u32 pxa_lcdc_fbr(unsigned int ch)
{
	return ch < PXA_LCDC_CH_CURSOR ? FBR0 + ch * 4 : FBR5;
}

static u32 pxa_lcdc_read(struct pxa_lcdc *lcdc, u32 reg)
{
	return readl(lcdc->base + reg);
}

static void pxa_lcdc_write(struct pxa_lcdc *lcdc, u32 reg, u32 val)
{
	writel(val, lcdc->base + reg);
}

/*
 * The register wants LCLK / (2 * pixel clock) - 1, or LCLK / pixel clock - 1
 * with LCCR4[PCDDIV] set, where PCD must then be at least one.
 *
 * Where PCDDIV exists both forms are tried and the closer one wins, with the
 * halved form preferred on a tie: PCDDIV is unverified on hardware, and
 * pxafb never sets it.
 */
static u32 pxa_lcdc_pcd(struct pxa_lcdc *lcdc,
			const struct drm_display_mode *mode, bool *pcddiv)
{
	unsigned long rate = clk_get_rate(lcdc->clk);
	unsigned long target = mode->clock * 1000UL;
	unsigned long achieved, achieved_div1;
	u32 pcd, pcd_div1;

	*pcddiv = false;
	if (!target)
		return 0;

	pcd = DIV_ROUND_CLOSEST(rate, 2 * target);
	pcd = clamp_t(u32, pcd, 1, LCCR3_PCD_MAX + 1) - 1;
	achieved = rate / (2 * (pcd + 1));

	if (lcdc->soc->has_pcddiv) {
		pcd_div1 = DIV_ROUND_CLOSEST(rate, target);
		pcd_div1 = clamp_t(u32, pcd_div1, 2, LCCR3_PCD_MAX + 1) - 1;
		achieved_div1 = rate / (pcd_div1 + 1);

		if (abs_diff(achieved_div1, target) < abs_diff(achieved, target)) {
			*pcddiv = true;
			pcd = pcd_div1;
			achieved = achieved_div1;
		}
	}

	if (abs_diff(achieved, target) > target / 100 * PXA_LCDC_PCLK_TOLERANCE_PCT)
		drm_warn(&lcdc->drm,
			 "pixel clock %lu Hz requested, %lu Hz programmed\n",
			 target, achieved);

	drm_dbg_kms(&lcdc->drm,
		    "LCD clock %lu Hz, PCD %u%s, pixel clock %lu Hz\n",
		    rate, pcd, *pcddiv ? " (PCDDIV)" : "", achieved);

	return pcd;
}

static u32 pxa_lcdc_wait_us(const struct pxa_lcdc *lcdc)
{
	return PXA_LCDC_WAIT_FRAMES * lcdc->frame_us + PXA_LCDC_WAIT_SLACK_US;
}

/*
 * Graceful disable: the controller finishes the frame it is fetching, clears
 * LCCR0_ENB itself and then sets LCSR_LDD. LCCR0 is not written again
 * afterwards, because writing back the value read here would set ENB and
 * restart the controller. The wait scales with the frame period: at the
 * slowest pixel clock even a 320x240 frame takes around 0.4 s, and the
 * clock must not be gated part way through it.
 */
static int pxa_lcdc_stop(struct pxa_lcdc *lcdc)
{
	u32 lcsr;
	int ret;

	pxa_lcdc_write(lcdc, LCSR, ~0u);
	pxa_lcdc_write(lcdc, LCCR0, pxa_lcdc_read(lcdc, LCCR0) | LCCR0_DIS);

	ret = readl_poll_timeout(lcdc->base + LCSR, lcsr, lcsr & LCSR_LDD,
				 USEC_PER_MSEC, pxa_lcdc_wait_us(lcdc));

	pxa_lcdc_write(lcdc, LCSR, LCSR_LDD);

	return ret;
}

/*
 * Stop a running controller and leave every interrupt source masked.
 *
 * Clearing LCCR0_ENB is the quick disable: it stops the fetch immediately
 * rather than at the end of the frame. That is what is wanted for a
 * controller inherited from the bootloader, whose frame descriptor points at
 * an address this kernel does not own; letting it finish a frame would leave
 * a DMA master reading a foreign address for up to another frame. The panel's
 * rails are still down at this point, so there is no picture to preserve.
 */
static void pxa_lcdc_quiesce(struct pxa_lcdc *lcdc)
{
	u32 lccr0 = pxa_lcdc_read(lcdc, LCCR0);

	u32 masks = LCCR0_ALL_MASKS;

	if (lcdc->soc->has_lccr45)
		masks |= LCCR0_LCCR45_MASKS;

	pxa_lcdc_write(lcdc, LCCR0, (lccr0 | masks) & ~LCCR0_ENB);
	pxa_lcdc_write(lcdc, LCSR, pxa_lcdc_read(lcdc, LCSR));

	if (lcdc->soc->has_lccr45) {
		pxa_lcdc_write(lcdc, OVL1C1, 0);
		pxa_lcdc_write(lcdc, OVL2C1, 0);
		pxa_lcdc_write(lcdc, CCR, 0);
		pxa_lcdc_write(lcdc, LCCR5, LCCR5_ALL_MASKS);
		pxa_lcdc_write(lcdc, LCSR1, pxa_lcdc_read(lcdc, LCSR1));
	}
}

/*
 * Called with lcdc->lock held and the controller running. Every start
 * writes LCCR0 with all interrupts masked, so the start-of-frame mask is
 * set here from @vblank_on rather than left to whichever enable_vblank call
 * happened to find the controller running. Returns whether LCCR0 had to
 * change.
 *
 * The status bit is sticky and set on every frame while masked, so it is
 * cleared before unmasking; otherwise the unmask raises an interrupt for a
 * frame that started long ago.
 */
static bool pxa_lcdc_apply_sfm(struct pxa_lcdc *lcdc)
{
	u32 lccr0 = pxa_lcdc_read(lcdc, LCCR0);

	if (lcdc->vblank_on == !(lccr0 & LCCR0_SFM))
		return false;

	if (lcdc->vblank_on) {
		pxa_lcdc_write(lcdc, LCSR, LCSR_SOF);
		pxa_lcdc_write(lcdc, LCCR0, lccr0 & ~LCCR0_SFM);
	} else {
		pxa_lcdc_write(lcdc, LCCR0, lccr0 | LCCR0_SFM);
	}

	return true;
}

/*
 * The tag says the flipped descriptor has been loaded. The fetch address
 * check guards against a descriptor fetch that read the frame address just
 * before the flip rewrote it and the tag just after.
 */
static bool pxa_lcdc_base_latched(struct pxa_lcdc *lcdc)
{
	u32 tag = (pxa_lcdc_read(lcdc, FIDR0) >> FIDR_SHIFT) & FIDR_TAG_MASK;
	u32 fsadr = pxa_lcdc_read(lcdc, FSADR0);

	return tag == lcdc->base_tag &&
	       fsadr - lcdc->base_addr <= lcdc->base_length;
}

/* Called with drm_device.event_lock held. */
static void pxa_lcdc_send_event(struct pxa_lcdc *lcdc)
{
	struct drm_crtc *crtc = &lcdc->crtc;

	if (!lcdc->event)
		return;

	drm_crtc_send_vblank_event(crtc, lcdc->event);
	lcdc->event = NULL;
	drm_crtc_vblank_put(crtc);
}

static void pxa_lcdc_cursor_landed(struct pxa_lcdc *lcdc);

/*
 * Called with drm_device.event_lock held, whenever the controller is given
 * work that a commit's event will wait for; @work is the pending bits that
 * work adds. Work given earlier and still pending keeps its deadline.
 */
static void pxa_lcdc_arm_watchdog(struct pxa_lcdc *lcdc, u32 work)
{
	unsigned long delay = usecs_to_jiffies(pxa_lcdc_wait_us(lcdc));

	if (lcdc->watchdog_work & lcdc->pending &&
	    delayed_work_pending(&lcdc->watchdog) &&
	    time_before(lcdc->watchdog_deadline, jiffies + delay)) {
		lcdc->watchdog_work |= work;
		return;
	}

	lcdc->watchdog_work = work;
	lcdc->watchdog_deadline = jiffies + delay;
	lcdc->watchdog_underruns = READ_ONCE(lcdc->ovl_underruns);
	mod_delayed_work(system_dfl_wq, &lcdc->watchdog, delay);
}

/*
 * Called with drm_device.event_lock held. Whether a channel reports every
 * branch is not documented for every case, and a report that never comes
 * must not hold the commit's event for good. A branch is taken at the end
 * of the channel's frame, so one that has not reported within a few frames
 * is taken as done.
 */
static u32 pxa_lcdc_branch_expired(struct pxa_lcdc *lcdc)
{
	u32 branches = lcdc->pending & ~PXA_LCDC_PENDING_BASE;

	if (!branches || time_before(jiffies, lcdc->branch_deadline))
		return 0;

	drm_warn_once(&lcdc->drm, "no branch status from channels 0x%x\n",
		      branches);

	return branches;
}

/*
 * A branch status bit is sticky whether or not it is masked, so a branch
 * whose own interrupt went missing is still seen at the next start of frame.
 */
static bool pxa_lcdc_handle_status(struct pxa_lcdc *lcdc, bool sof, u32 lcsr1)
{
	bool ret = true;
	u32 done;

	if (sof)
		ret = drm_crtc_handle_vblank(&lcdc->crtc);

	spin_lock(&lcdc->drm.event_lock);

	done = (lcsr1 >> LCSR1_BS_SHIFT) & lcdc->pending &
	       PXA_LCDC_PENDING_BRANCH;
	done |= pxa_lcdc_branch_expired(lcdc);
	lcdc->pending &= ~done;
	if (done & PXA_LCDC_PENDING_CURSOR)
		pxa_lcdc_cursor_landed(lcdc);

	if (sof && lcdc->pending & PXA_LCDC_PENDING_BASE &&
	    pxa_lcdc_base_latched(lcdc))
		lcdc->pending &= ~PXA_LCDC_PENDING_BASE;

	if (!(lcdc->pending & ~PXA_LCDC_PENDING_CURSOR))
		pxa_lcdc_send_event(lcdc);
	if (!lcdc->pending)
		cancel_delayed_work(&lcdc->watchdog);

	spin_unlock(&lcdc->drm.event_lock);

	return ret;
}

static irqreturn_t pxa_lcdc_irq(int irq, void *data)
{
	struct pxa_lcdc *lcdc = data;
	u32 lcsr, lcsr1 = 0;

	/*
	 * Disable-done is masked and polled by the disable path, so this
	 * handler must leave it set for that poll to see.
	 */
	lcsr = pxa_lcdc_read(lcdc, LCSR) & ~LCSR_LDD;
	if (lcdc->soc->has_lccr45)
		lcsr1 = pxa_lcdc_read(lcdc, LCSR1);
	if (!lcsr && !lcsr1)
		return IRQ_NONE;

	/* Write-one-to-clear: acknowledge exactly the bits that were read. */
	pxa_lcdc_write(lcdc, LCSR, lcsr);
	if (lcsr1)
		pxa_lcdc_write(lcdc, LCSR1, lcsr1);

	if (lcsr & (LCSR_IU0 | LCSR_IU1) || lcsr1 & LCSR1_IU_ALL)
		WRITE_ONCE(lcdc->input_underruns, lcdc->input_underruns + 1);
	if (lcsr & LCSR_OU)
		WRITE_ONCE(lcdc->output_underruns, lcdc->output_underruns + 1);
	if (lcsr & LCSR_IU1 || lcsr1 & LCSR1_IU_ALL)
		WRITE_ONCE(lcdc->ovl_underruns, lcdc->ovl_underruns + 1);

	/*
	 * A FIFO underrun is a glitch on screen that the controller recovers
	 * from by itself, and it repeats for as long as the memory bus stays
	 * busy: say so once and count the rest.
	 */
	if (lcsr & LCSR_BER) {
		drm_err_ratelimited(&lcdc->drm,
				    "bus error, LCSR 0x%08x LCSR1 0x%08x\n",
				    lcsr, lcsr1);
	} else if (lcsr & LCSR_ERRORS || lcsr1 & LCSR1_IU_ALL) {
		drm_info_once(&lcdc->drm,
			      "FIFO underrun, LCSR 0x%08x LCSR1 0x%08x; further ones are only counted\n",
			      lcsr, lcsr1);
		drm_dbg_kms_ratelimited(&lcdc->drm,
					"FIFO underrun, LCSR 0x%08x LCSR1 0x%08x\n",
					lcsr, lcsr1);
	}

	/* With the timer pacing vblank, a stray status bit must not count. */
	pxa_lcdc_handle_status(lcdc, lcsr & LCSR_SOF && lcdc->sof_ok, lcsr1);

	return IRQ_HANDLED;
}

static const u32 pxa_lcdc_formats[] = {
	DRM_FORMAT_RGB565,
};

/*
 * XRGB1555 selects the layered layout. Its X bit is the hardware's
 * transparency bit, which the base plane, being the bottom layer, ignores.
 */
static const u32 pxa27x_lcdc_formats[] = {
	DRM_FORMAT_RGB565,
	DRM_FORMAT_XRGB1555,
};

static bool pxa_lcdc_fb_layered(const struct drm_framebuffer *fb)
{
	return fb && fb->format->format == DRM_FORMAT_XRGB1555;
}

static const u64 pxa_lcdc_format_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

static int pxa_lcdc_plane_atomic_check(struct drm_plane *plane,
				       struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *new_crtc_state = NULL;
	struct drm_framebuffer *fb = new_plane_state->fb;
	unsigned int pitch, length;
	dma_addr_t addr;
	int ret;

	if (new_plane_state->crtc)
		new_crtc_state =
			drm_atomic_get_new_crtc_state(state, new_plane_state->crtc);

	ret = drm_atomic_helper_check_plane_state(new_plane_state, new_crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret || !new_plane_state->visible || !fb)
		return ret;

	/*
	 * The controller has no stride register: it walks the frame as one
	 * contiguous run of hdisplay * cpp bytes per line, so a pitch wider
	 * than the scanned width shears the picture.
	 */
	pitch = (drm_rect_width(&new_plane_state->src) >> 16) *
		fb->format->cpp[0];
	if (fb->pitches[0] != pitch) {
		drm_dbg_kms(plane->dev, "pitch %u must be %u\n",
			    fb->pitches[0], pitch);
		return -EINVAL;
	}

	/* Every line has to start on a word. */
	if (pitch % 4) {
		drm_dbg_kms(plane->dev, "line of %u bytes is not whole words\n",
			    pitch);
		return -EINVAL;
	}

	length = pitch * (drm_rect_height(&new_plane_state->src) >> 16);
	if (!length || length > LDCMD_LENGTH_MAX) {
		drm_dbg_kms(plane->dev, "frame length %u not programmable\n",
			    length);
		return -EINVAL;
	}

	addr = drm_fb_dma_get_gem_addr(fb, new_plane_state, 0);
	if (!IS_ALIGNED(addr, lcdc->soc->fsadr_align)) {
		drm_dbg_kms(plane->dev, "scanout address %pad misaligned\n",
			    &addr);
		return -EINVAL;
	}

	return 0;
}

/*
 * Update the scanout address in place. The controller reloads the frame
 * descriptor at the end of every frame because the descriptor links to
 * itself, so a new address is picked up at the next frame boundary. Each
 * word is a single naturally aligned 32-bit store into DMA-coherent memory,
 * so a concurrent descriptor fetch reads either the old or the new value of
 * each, and the tag is written last so that the interrupt handler can tell
 * which frame carries the new address.
 *
 * The controller also offers an immediate branch through FBR0, which takes
 * effect on the current frame and tears it.
 */
static void pxa_lcdc_plane_atomic_update(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	struct drm_plane_state *plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = plane_state->fb;
	unsigned long flags;
	dma_addr_t addr;
	u32 length;
	int idx;

	if (!fb)
		return;

	if (!drm_dev_enter(&lcdc->drm, &idx))
		return;

	/*
	 * The frame length is the scanned rectangle, not the framebuffer:
	 * a source offset moves the start address, and the controller has
	 * no concept of a framebuffer taller than the frame it scans.
	 */
	addr = drm_fb_dma_get_gem_addr(fb, plane_state, 0);
	length = fb->pitches[0] * (drm_rect_height(&plane_state->src) >> 16);

	spin_lock_irqsave(&lcdc->drm.event_lock, flags);

	lcdc->desc->fsadr = addr;
	lcdc->desc->ldcmd = length | LDCMD_SOFINT;
	/* A descriptor fetch must not see the new tag before the address. */
	wmb();
	lcdc->base_tag = (lcdc->base_tag + 1) & FIDR_TAG_MASK;
	lcdc->desc->fidr = lcdc->base_tag << FIDR_SHIFT;

	lcdc->base_addr = addr;
	lcdc->base_length = length;
	/* A stopped controller loads the descriptor afresh on enable. */
	if (lcdc->running && lcdc->sof_ok)
		lcdc->pending |= PXA_LCDC_PENDING_BASE;
	else
		lcdc->pending &= ~PXA_LCDC_PENDING_BASE;

	spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);

	drm_dev_exit(idx);
}

static const struct drm_plane_helper_funcs pxa_lcdc_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = pxa_lcdc_plane_atomic_check,
	.atomic_update = pxa_lcdc_plane_atomic_update,
};

static const struct drm_plane_funcs pxa_lcdc_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.atomic_create_state = drm_atomic_helper_plane_create_state,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

/*
 * Overlay 1 is RGBT 5:5:5, offered as XRGB1555. Its 24-bit mode, whose
 * transparency rule the manual does not give, is left out.
 */
static const struct pxa_lcdc_format pxa_lcdc_ovl1_formats[] = {
	{
		.fourcc = DRM_FORMAT_XRGB1555,
		.ctl1 = OVLC1_BPP(OVL_BPP_16),
		.width_align = 2,
		.xpos_align = 2,
	},
};

/*
 * Overlay 2 adds YCbCr, converted to RGB with fixed CCIR 601 coefficients:
 * packed 4:4:4 in a 32-bit word, Cr in bits 23:16, Cb in 15:8 and Y in 7:0,
 * which is XVUY8888, and planar 4:4:4, 4:2:2 and 4:2:0. The planar widths
 * keep every line of the smallest plane a whole number of words, and 4:2:0
 * lines a multiple of 16 pixels as the manual requires.
 */
static const struct pxa_lcdc_format pxa_lcdc_ovl2_formats[] = {
	{
		.fourcc = DRM_FORMAT_XRGB1555,
		.ctl1 = OVLC1_BPP(OVL_BPP_16),
		.ctl2 = OVL2C2_FOR(OVL2_FOR_RGB),
		.width_align = 2,
		.xpos_align = 2,
	}, {
		.fourcc = DRM_FORMAT_XVUY8888,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV444_PACKED),
		.width_align = 1,
		.xpos_align = 1,
	}, {
		.fourcc = DRM_FORMAT_YUV444,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV444),
		.width_align = 4,
		.xpos_align = 4,
	}, {
		.fourcc = DRM_FORMAT_YVU444,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV444),
		.width_align = 4,
		.xpos_align = 4,
		.swap_uv = true,
	}, {
		.fourcc = DRM_FORMAT_YUV422,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV422),
		.width_align = 8,
		.xpos_align = 8,
	}, {
		.fourcc = DRM_FORMAT_YVU422,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV422),
		.width_align = 8,
		.xpos_align = 8,
		.swap_uv = true,
	}, {
		.fourcc = DRM_FORMAT_YUV420,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV420),
		.width_align = 16,
		.xpos_align = 16,
	}, {
		.fourcc = DRM_FORMAT_YVU420,
		.ctl2 = OVL2C2_FOR(OVL2_FOR_YUV420),
		.width_align = 16,
		.xpos_align = 16,
		.swap_uv = true,
	},
};

/*
 * Overlay 1 sits above overlay 2 and both above the layered base, the
 * cursor above everything.
 */
static const struct pxa_lcdc_overlay_desc
pxa_lcdc_overlay_descs[PXA_LCDC_NUM_OVERLAYS] = {
	{
		.chan = PXA_LCDC_CH_OVL1,
		.ctl1 = OVL1C1,
		.ctl2 = OVL1C2,
		.zpos = 2,
		.formats = pxa_lcdc_ovl1_formats,
		.num_formats = ARRAY_SIZE(pxa_lcdc_ovl1_formats),
	}, {
		.chan = PXA_LCDC_CH_OVL2,
		.ctl1 = OVL2C1,
		.ctl2 = OVL2C2,
		.zpos = 1,
		.formats = pxa_lcdc_ovl2_formats,
		.num_formats = ARRAY_SIZE(pxa_lcdc_ovl2_formats),
		.ycbcr = true,
	},
};

static const struct pxa_lcdc_format *
pxa_lcdc_overlay_format(const struct pxa_lcdc_overlay_desc *desc, u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < desc->num_formats; i++)
		if (desc->formats[i].fourcc == fourcc)
			return &desc->formats[i];

	return NULL;
}

static int pxa_lcdc_overlay_atomic_check(struct drm_plane *plane,
					 struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	struct pxa_lcdc_overlay *ovl = to_pxa_lcdc_overlay(plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct pxa_lcdc_plane_state *pstate = to_pxa_lcdc_plane_state(new_state);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_crtc_state *crtc_state = NULL;
	const struct drm_format_info *info;
	const struct pxa_lcdc_format *fmt;
	unsigned int i, width, height;
	struct drm_rect dst;
	int ret;

	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret || !fb || !crtc_state->enable)
		return ret;

	/*
	 * The manual leaves an overlay that reaches outside the base frame
	 * undefined, and without a stride register the controller cannot
	 * crop one, so the overlay has to lie wholly on the screen.
	 */
	dst = drm_plane_state_dest(new_state);
	if (!new_state->visible || !drm_rect_equals(&new_state->dst, &dst)) {
		drm_dbg_kms(plane->dev, "overlay must lie within the screen\n");
		return -EINVAL;
	}

	info = fb->format;
	fmt = pxa_lcdc_overlay_format(ovl->desc, info->format);
	if (!fmt)
		return -EINVAL;

	width = drm_rect_width(&dst);
	height = drm_rect_height(&dst);
	if (width % fmt->width_align || dst.x1 % fmt->xpos_align) {
		drm_dbg_kms(plane->dev, "overlay at x %d, %u wide, misaligned\n",
			    dst.x1, width);
		return -EINVAL;
	}

	/*
	 * 4:2:0 needs more than two lines, and the chroma planes have to
	 * start on a line of their own.
	 */
	if (info->vsub > 1 &&
	    (height < 4 || height % 2 || (new_state->src_y >> 16) % 2)) {
		drm_dbg_kms(plane->dev, "4:2:0 overlay %u lines at %u invalid\n",
			    height, new_state->src_y >> 16);
		return -EINVAL;
	}

	/*
	 * Each plane is scanned as a contiguous run of exactly its own lines,
	 * so every pitch has to match the overlay width.
	 */
	for (i = 0; i < info->num_planes; i++) {
		u32 pitch = drm_format_info_plane_width(info, width, i) *
			    info->cpp[i];
		u32 length = pitch * drm_format_info_plane_height(info, height, i);
		dma_addr_t addr = drm_fb_dma_get_gem_addr(fb, new_state, i);

		if (fb->pitches[i] != pitch) {
			drm_dbg_kms(plane->dev, "plane %u pitch %u must be %u\n",
				    i, fb->pitches[i], pitch);
			return -EINVAL;
		}

		if (length > LDCMD_LENGTH_MAX ||
		    !IS_ALIGNED(addr, lcdc->soc->fsadr_align)) {
			drm_dbg_kms(plane->dev,
				    "plane %u at %pad, %u bytes, not programmable\n",
				    i, &addr, length);
			return -EINVAL;
		}

		pstate->addr[i] = addr;
		pstate->length[i] = length;
	}

	if (fmt->swap_uv) {
		swap(pstate->addr[1], pstate->addr[2]);
		swap(pstate->length[1], pstate->length[2]);
	}

	pstate->num_chans = info->num_planes;
	pstate->ctl1 = OVLC1_PPL(width) | OVLC1_LPO(height) | fmt->ctl1;
	pstate->ctl2 = OVLC2_XPOS(dst.x1) | OVLC2_YPOS(dst.y1) | fmt->ctl2;

	return 0;
}

/*
 * Branch the @num channels from @ch on to the descriptors at the addresses
 * in @fbr, at the end of their current frame. With @track set, each
 * channel reports when it has loaded its descriptor, and the commit's event
 * waits for all of them, as the channels may read their old framebuffers
 * until then and the three channels of overlay 2 branch separately. A
 * channel the new format no longer fetches through may never take its
 * branch at all, which the branch deadline covers.
 *
 * The branch requests are written back to back, so that a frame boundary
 * is unlikely to fall between them and show luma and chroma of different
 * framebuffers for a frame.
 */
static void pxa_lcdc_branch(struct pxa_lcdc *lcdc, unsigned int ch,
			    u32 *fbr, unsigned int num, bool track)
{
	unsigned int i;

	if (track) {
		u32 work = 0;

		for (i = 0; i < num; i++)
			work |= PXA_LCDC_PENDING_CH(ch + i);
		pxa_lcdc_arm_watchdog(lcdc, work);

		for (i = 0; i < num; i++) {
			pxa_lcdc_write(lcdc, LCSR1, LCSR1_BS(ch + i));
			fbr[i] |= FBR_BINT;
		}
		lcdc->pending |= work;
		lcdc->branch_deadline = jiffies +
					usecs_to_jiffies(pxa_lcdc_wait_us(lcdc));
	}

	for (i = 0; i < num; i++)
		pxa_lcdc_write(lcdc, pxa_lcdc_fbr(ch + i), fbr[i] | FBR_BRANCH);
}

/*
 * Called with drm_device.event_lock held.
 *
 * A running overlay takes its new control register values first, which
 * blank it, then a branch on every channel it fetches through, which the
 * controller requires after a control register change; it reappears from
 * the next frame. The control registers are only written when they change,
 * so a page flip does not blank the overlay for a frame.
 *
 * An overlay being switched on gets its descriptors through FDADRx and then
 * its control registers, so that no channel fetches before it has one, and
 * also a branch without a status report, in case the channel kept fetching
 * after it was last switched off and would otherwise reload its idle
 * descriptor over the FDADRx value. A channel that a new format adds to a
 * running overlay is likewise given its descriptor first.
 *
 * While the controller is stopped its clock is off, so only the descriptors
 * are written and the registers are loaded when it is enabled.
 */
static void pxa_lcdc_overlay_on(struct pxa_lcdc *lcdc,
				struct pxa_lcdc_overlay *ovl,
				const struct pxa_lcdc_plane_state *pstate)
{
	const struct pxa_lcdc_overlay_desc *d = ovl->desc;
	bool fresh = !ovl->on || !lcdc->running;
	unsigned int old_chans = ovl->num_chans;
	u32 fbr[PXA_LCDC_NUM_OVL_CH];
	struct pxa_lcdc_dma_desc *desc;
	unsigned int i, ch, num;

	ovl->slot = fresh ? 0 : !ovl->slot;
	for (i = 0; i < pstate->num_chans; i++) {
		desc = &lcdc->dma->chan[d->chan + i - 1][ovl->slot];
		desc->fdadr = pxa_lcdc_dma_addr(lcdc, desc);
		desc->fsadr = pstate->addr[i];
		desc->fidr = 0;
		desc->ldcmd = pstate->length[i];
	}

	/*
	 * A channel starts fetching as soon as its overlay is enabled in a
	 * format that uses it, and until it has a descriptor it fetches
	 * whatever FDADRx held, which fills its FIFO with stale bytes that
	 * shift the picture sideways for as long as the overlay stays on.
	 * Every register write between the enable and the descriptor adds
	 * to the shift, so the descriptors go in first.
	 */
	if (lcdc->running)
		for (i = fresh ? 0 : old_chans; i < pstate->num_chans; i++)
			pxa_lcdc_write(lcdc, FDADR(d->chan + i),
				       pxa_lcdc_dma_addr(lcdc,
					&lcdc->dma->chan[d->chan + i - 1][ovl->slot]));

	if (lcdc->running &&
	    (fresh || pstate->ctl1 != ovl->ctl1 || pstate->ctl2 != ovl->ctl2)) {
		pxa_lcdc_write(lcdc, d->ctl2, pstate->ctl2);
		pxa_lcdc_write(lcdc, d->ctl1, pstate->ctl1 | OVLC1_EN);
	}

	ovl->on = true;
	ovl->ctl1 = pstate->ctl1;
	ovl->ctl2 = pstate->ctl2;
	ovl->num_chans = pstate->num_chans;

	if (!lcdc->running)
		return;

	/* Channels the new format no longer fetches through go idle. */
	num = fresh ? pstate->num_chans : max(pstate->num_chans, old_chans);
	for (i = 0; i < num; i++) {
		ch = d->chan + i;
		desc = i < pstate->num_chans ?
		       &lcdc->dma->chan[ch - 1][ovl->slot] : &lcdc->dma->idle;
		fbr[i] = pxa_lcdc_dma_addr(lcdc, desc);
	}

	pxa_lcdc_branch(lcdc, d->chan, fbr, num, !fresh);
}

/*
 * Called with drm_device.event_lock held, with the clock running and the
 * controller not yet enabled.
 */
static void pxa_lcdc_overlay_load_fdadr(struct pxa_lcdc *lcdc,
					const struct pxa_lcdc_overlay *ovl)
{
	const struct pxa_lcdc_overlay_desc *d = ovl->desc;
	unsigned int i, ch;

	if (!ovl->on)
		return;

	for (i = 0; i < ovl->num_chans; i++) {
		ch = d->chan + i;
		pxa_lcdc_write(lcdc, FDADR(ch),
			       lcdc->dma->chan[ch - 1][ovl->slot].fdadr);
	}
}

/*
 * Called with drm_device.event_lock held, with the clock running and the
 * controller not yet enabled.
 */
static void pxa_lcdc_overlay_load(struct pxa_lcdc *lcdc,
				  const struct pxa_lcdc_overlay *ovl)
{
	const struct pxa_lcdc_overlay_desc *d = ovl->desc;

	if (!ovl->on)
		return;

	pxa_lcdc_write(lcdc, d->ctl2, ovl->ctl2);
	pxa_lcdc_write(lcdc, d->ctl1, ovl->ctl1 | OVLC1_EN);
	pxa_lcdc_overlay_load_fdadr(lcdc, ovl);
}

/*
 * Called with drm_device.event_lock held. Switching an overlay off is the
 * same procedure as changing it, with the enable bit cleared.
 */
static void pxa_lcdc_overlay_off(struct pxa_lcdc *lcdc,
				 struct pxa_lcdc_overlay *ovl)
{
	const struct pxa_lcdc_overlay_desc *d = ovl->desc;
	u32 fbr[PXA_LCDC_NUM_OVL_CH];
	unsigned int i;

	if (!ovl->on)
		return;
	ovl->on = false;

	if (!lcdc->running)
		return;

	pxa_lcdc_write(lcdc, d->ctl1, ovl->ctl1);
	/*
	 * The channels go on fetching their full-length frames: the overlay is
	 * only taken off the screen at the frame boundary, and a 16-byte
	 * frame would run their FIFOs dry before that.
	 */
	for (i = 0; i < ovl->num_chans; i++)
		fbr[i] = lcdc->dma->chan[d->chan + i - 1][ovl->slot].fdadr;
	pxa_lcdc_branch(lcdc, d->chan, fbr, ovl->num_chans, true);
}

static void pxa_lcdc_overlay_atomic_update(struct drm_plane *plane,
					   struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	struct pxa_lcdc_overlay *ovl = to_pxa_lcdc_overlay(plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	unsigned long flags;
	int idx;

	if (!new_state->visible) {
		spin_lock_irqsave(&lcdc->drm.event_lock, flags);
		pxa_lcdc_overlay_off(lcdc, ovl);
		spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);
		return;
	}

	if (!drm_dev_enter(&lcdc->drm, &idx))
		return;

	spin_lock_irqsave(&lcdc->drm.event_lock, flags);
	pxa_lcdc_overlay_on(lcdc, ovl, to_pxa_lcdc_plane_state(new_state));
	spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);

	drm_dev_exit(idx);
}

/* Not guarded by drm_dev_enter(), for the reason the CRTC disable is not. */
static void pxa_lcdc_overlay_atomic_disable(struct drm_plane *plane,
					    struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	unsigned long flags;

	spin_lock_irqsave(&lcdc->drm.event_lock, flags);
	pxa_lcdc_overlay_off(lcdc, to_pxa_lcdc_overlay(plane));
	spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);
}

static const struct drm_plane_helper_funcs pxa_lcdc_overlay_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = pxa_lcdc_overlay_atomic_check,
	.atomic_update = pxa_lcdc_overlay_atomic_update,
	.atomic_disable = pxa_lcdc_overlay_atomic_disable,
};

static void pxa_lcdc_plane_destroy_state(struct drm_plane *plane,
					 struct drm_plane_state *state)
{
	__drm_atomic_helper_plane_destroy_state(state);
	kfree(to_pxa_lcdc_plane_state(state));
}

static struct drm_plane_state *
pxa_lcdc_plane_create_state(struct drm_plane *plane)
{
	struct pxa_lcdc_plane_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_plane_state_init(&state->base, plane);

	return &state->base;
}

static struct drm_plane_state *
pxa_lcdc_plane_duplicate_state(struct drm_plane *plane)
{
	struct pxa_lcdc_plane_state *old = to_pxa_lcdc_plane_state(plane->state);
	struct pxa_lcdc_plane_state *state;

	state = kmemdup(old, sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_plane_duplicate_state(plane, &state->base);

	return &state->base;
}

static const struct drm_plane_funcs pxa_lcdc_overlay_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.atomic_create_state = pxa_lcdc_plane_create_state,
	.atomic_duplicate_state = pxa_lcdc_plane_duplicate_state,
	.atomic_destroy_state = pxa_lcdc_plane_destroy_state,
};

static const u32 pxa_lcdc_cursor_formats[] = {
	DRM_FORMAT_ARGB8888,
};

/*
 * The hardware cursor is a 2 bit per pixel image indexing a four-entry
 * colour map, in which this driver uses the mode where index 3 is
 * transparent. An ARGB8888 image fits that when every pixel is either fully
 * transparent or opaque and there are at most three opaque colours, which
 * covers the usual arrow and I-beam cursors. Anything else is refused, and
 * a compositor or the legacy cursor ioctl then draws the cursor itself.
 *
 * Pixels are packed from the least significant bits of each word, as frame
 * data is, and each colour map entry is taken to be one 0x00RRGGBB word;
 * the manual states neither for the cursor.
 */
static int pxa_lcdc_cursor_convert(struct drm_plane *plane,
				   struct pxa_lcdc_plane_state *pstate,
				   struct drm_framebuffer *fb,
				   unsigned int dx, unsigned int dy)
{
	struct drm_gem_dma_object *obj = drm_fb_dma_get_gem_obj(fb, 0);
	unsigned int size = fb->width, colours = 0;
	unsigned int sx, sy, i, p;
	const u8 *src;

	if (!obj || !obj->vaddr) {
		drm_dbg_kms(plane->dev, "cursor framebuffer has no mapping\n");
		return -EINVAL;
	}

	memset(pstate->image, 0xff, sizeof(pstate->image));
	memset(pstate->cmap, 0, sizeof(pstate->cmap));

	src = (const u8 *)obj->vaddr + fb->offsets[0];
	for (sy = dy; sy < size; sy++) {
		const __le32 *line = (const __le32 *)(src + sy * fb->pitches[0]);

		for (sx = dx; sx < size; sx++) {
			u32 argb = le32_to_cpu(line[sx]);
			u32 alpha = argb >> 24, rgb = argb & 0xffffff;

			if (!alpha)
				continue;
			if (alpha != 0xff) {
				drm_dbg_kms(plane->dev,
					    "cursor has translucent pixels\n");
				return -EINVAL;
			}

			for (i = 0; i < colours && pstate->cmap[i] != rgb; i++)
				;
			if (i == colours) {
				if (colours == PXA_LCDC_CURSOR_TRANSPARENT) {
					drm_dbg_kms(plane->dev,
						    "cursor has more than three colours\n");
					return -EINVAL;
				}
				pstate->cmap[colours++] = rgb;
			}

			p = (sy - dy) * size + sx - dx;
			pstate->image[p / 4] &= ~(PXA_LCDC_CURSOR_TRANSPARENT << (p % 4 * 2));
			pstate->image[p / 4] |= i << (p % 4 * 2);
		}
	}

	pstate->cursor_fb = fb;
	pstate->cursor_size = size;
	pstate->cursor_dx = dx;
	pstate->cursor_dy = dy;

	return 0;
}

static int pxa_lcdc_cursor_atomic_check(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct drm_plane_state *old_state =
		drm_atomic_get_old_plane_state(state, plane);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct pxa_lcdc_plane_state *pstate = to_pxa_lcdc_plane_state(new_state);
	struct drm_framebuffer *fb = new_state->fb;
	struct drm_crtc_state *crtc_state = NULL;
	unsigned int size, dx, dy;
	int ret;

	if (new_state->crtc)
		crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);

	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret || !fb || !crtc_state->enable || !new_state->visible) {
		pstate->cursor_fb = NULL;
		return ret;
	}

	size = fb->width;
	if (fb->height != size || (size != 32 && size != PXA_LCDC_CURSOR_MAX) ||
	    new_state->src_x || new_state->src_y ||
	    new_state->src_w != size << 16 || new_state->src_h != size << 16) {
		drm_dbg_kms(plane->dev,
			    "cursor must be a whole 32x32 or 64x64 framebuffer\n");
		return -EINVAL;
	}

	/* The hardware clips a cursor running off the right or bottom. */
	dx = max(-new_state->crtc_x, 0);
	dy = max(-new_state->crtc_y, 0);

	/*
	 * Only a legacy cursor move is known to leave the image as it was:
	 * any other commit may follow a redraw of the same framebuffer.
	 */
	if (!state->legacy_cursor_update ||
	    fb != old_state->fb || fb != pstate->cursor_fb ||
	    dx != pstate->cursor_dx || dy != pstate->cursor_dy) {
		ret = pxa_lcdc_cursor_convert(plane, pstate, fb, dx, dy);
		if (ret)
			return ret;
	}

	pstate->ccr = CCR_CEN |
		      CCR_CXPOS(new_state->crtc_x + dx) |
		      CCR_CYPOS(new_state->crtc_y + dy) |
		      (size == 32 ? CCR_CURMS_32_3COLOR : CCR_CURMS_64_3COLOR);

	return 0;
}

/*
 * Called with drm_device.event_lock held. A cursor change takes the same
 * procedure as an overlay change: CCR, then a branch of the channel, here to
 * the colour map descriptor of buffer @idx, or of the current buffer for
 * @idx < 0. Like an overlay, a cursor being switched on gets its descriptor
 * through FDADR5 before CCR enables the channel, and a cursor set up while
 * the controller is stopped is only recorded, to be loaded by the enable.
 */
static void pxa_lcdc_cursor_apply(struct pxa_lcdc *lcdc, int idx, u32 ccr)
{
	struct pxa_lcdc_cursor_buf *buf;
	bool was_on = lcdc->cursor_on;
	u32 fbr;

	if (idx < 0)
		idx = max(lcdc->cursor_hw, 0);
	buf = &lcdc->dma->cursor[idx];

	lcdc->cursor_ccr = ccr;
	lcdc->cursor_on = ccr & CCR_CEN;
	if (!lcdc->running) {
		lcdc->cursor_hw = idx;
		return;
	}

	fbr = pxa_lcdc_dma_addr(lcdc, &buf->cmap_desc);
	if (lcdc->cursor_on && !was_on)
		pxa_lcdc_write(lcdc, FDADR(PXA_LCDC_CH_CURSOR), fbr);
	pxa_lcdc_write(lcdc, CCR, ccr);

	pxa_lcdc_branch(lcdc, PXA_LCDC_CH_CURSOR, &fbr, 1, true);
	lcdc->cursor_flight = idx;
}

/*
 * Called with drm_device.event_lock held, with the clock running and the
 * controller not yet enabled.
 */
static void pxa_lcdc_cursor_load_fdadr(struct pxa_lcdc *lcdc)
{
	if (!lcdc->cursor_on)
		return;

	pxa_lcdc_write(lcdc, FDADR(PXA_LCDC_CH_CURSOR),
		       pxa_lcdc_dma_addr(lcdc,
					 &lcdc->dma->cursor[lcdc->cursor_hw].cmap_desc));
}

/*
 * Called with drm_device.event_lock held, with the clock running and the
 * controller not yet enabled.
 */
static void pxa_lcdc_cursor_load(struct pxa_lcdc *lcdc)
{
	if (!lcdc->cursor_on)
		return;

	pxa_lcdc_write(lcdc, CCR, lcdc->cursor_ccr);
	pxa_lcdc_cursor_load_fdadr(lcdc);
}

/*
 * Called with drm_device.event_lock held. The manual wants every cursor
 * branch to have landed before the next change, but the legacy cursor
 * ioctl does not wait for anything, so a change that arrives while a branch
 * is in flight is held back and made when it lands.
 */
static void pxa_lcdc_cursor_set(struct pxa_lcdc *lcdc,
				const struct pxa_lcdc_plane_state *pstate)
{
	struct pxa_lcdc_cursor_buf *buf;
	unsigned int bytes;
	u32 ccr = 0;
	int idx = -1;

	/* A branch that never reported must not hold every later change. */
	if (pxa_lcdc_branch_expired(lcdc) & PXA_LCDC_PENDING_CURSOR) {
		lcdc->pending &= ~PXA_LCDC_PENDING_CURSOR;
		pxa_lcdc_cursor_landed(lcdc);
	}

	if (!pstate && !lcdc->cursor_on && !lcdc->cursor_latched)
		return;

	if (pstate) {
		idx = 0;
		while (idx == lcdc->cursor_hw || idx == lcdc->cursor_flight)
			idx++;
		buf = &lcdc->dma->cursor[idx];
		bytes = pstate->cursor_size * pstate->cursor_size / 4;
		memcpy(buf->cmap, pstate->cmap, sizeof(buf->cmap));
		memcpy(buf->image, pstate->image, bytes);
		buf->image_desc.ldcmd = bytes;
		ccr = pstate->ccr;
	}

	if (lcdc->running && lcdc->pending & PXA_LCDC_PENDING_CURSOR) {
		lcdc->cursor_latched = true;
		lcdc->cursor_next = idx;
		lcdc->cursor_next_ccr = ccr;
		return;
	}

	pxa_lcdc_cursor_apply(lcdc, idx, ccr);
}

/* Called with drm_device.event_lock held, once a cursor branch has landed. */
static void pxa_lcdc_cursor_landed(struct pxa_lcdc *lcdc)
{
	lcdc->cursor_hw = lcdc->cursor_flight;
	lcdc->cursor_flight = -1;

	if (lcdc->cursor_latched) {
		lcdc->cursor_latched = false;
		pxa_lcdc_cursor_apply(lcdc, lcdc->cursor_next,
				      lcdc->cursor_next_ccr);
	}
}

/* Called with drm_device.event_lock held, with the controller stopped. */
static void pxa_lcdc_cursor_reset(struct pxa_lcdc *lcdc)
{
	lcdc->cursor_on = false;
	lcdc->cursor_hw = -1;
	lcdc->cursor_flight = -1;
	lcdc->cursor_latched = false;
}

static void pxa_lcdc_cursor_atomic_update(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	unsigned long flags;
	int idx;

	if (!new_state->visible) {
		spin_lock_irqsave(&lcdc->drm.event_lock, flags);
		pxa_lcdc_cursor_set(lcdc, NULL);
		spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);
		return;
	}

	if (!drm_dev_enter(&lcdc->drm, &idx))
		return;

	spin_lock_irqsave(&lcdc->drm.event_lock, flags);
	pxa_lcdc_cursor_set(lcdc, to_pxa_lcdc_plane_state(new_state));
	spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);

	drm_dev_exit(idx);
}

/* Not guarded by drm_dev_enter(), for the reason the CRTC disable is not. */
static void pxa_lcdc_cursor_atomic_disable(struct drm_plane *plane,
					   struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(plane->dev);
	unsigned long flags;

	spin_lock_irqsave(&lcdc->drm.event_lock, flags);
	pxa_lcdc_cursor_set(lcdc, NULL);
	spin_unlock_irqrestore(&lcdc->drm.event_lock, flags);
}

static const struct drm_plane_helper_funcs pxa_lcdc_cursor_helper_funcs = {
	.atomic_check = pxa_lcdc_cursor_atomic_check,
	.atomic_update = pxa_lcdc_cursor_atomic_update,
	.atomic_disable = pxa_lcdc_cursor_atomic_disable,
};

static bool pxa_lcdc_in_range(int val, int min, int max)
{
	return val >= min && val <= max;
}

static enum drm_mode_status
pxa_lcdc_crtc_mode_valid(struct drm_crtc *crtc,
			 const struct drm_display_mode *mode)
{
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		return MODE_NO_DBLESCAN;

	if (!pxa_lcdc_in_range(mode->hdisplay, 1, PXA_LCDC_MAX_ACTIVE))
		return MODE_H_ILLEGAL;
	if (!pxa_lcdc_in_range(mode->hsync_end - mode->hsync_start,
			       1, PXA_LCDC_MAX_SYNC))
		return MODE_HSYNC;
	if (!pxa_lcdc_in_range(mode->hsync_start - mode->hdisplay,
			       1, PXA_LCDC_MAX_HPORCH) ||
	    !pxa_lcdc_in_range(mode->htotal - mode->hsync_end,
			       1, PXA_LCDC_MAX_HPORCH))
		return MODE_H_ILLEGAL;

	if (!pxa_lcdc_in_range(mode->vdisplay, 1, PXA_LCDC_MAX_ACTIVE))
		return MODE_V_ILLEGAL;
	if (!pxa_lcdc_in_range(mode->vsync_end - mode->vsync_start,
			       1, PXA_LCDC_MAX_SYNC))
		return MODE_VSYNC;
	if (!pxa_lcdc_in_range(mode->vsync_start - mode->vdisplay,
			       0, PXA_LCDC_MAX_VPORCH) ||
	    !pxa_lcdc_in_range(mode->vtotal - mode->vsync_end,
			       0, PXA_LCDC_MAX_VPORCH))
		return MODE_V_ILLEGAL;

	return MODE_OK;
}

static void pxa_lcdc_compute_regs(struct pxa_lcdc *lcdc,
				  struct pxa_lcdc_crtc_state *state)
{
	const struct drm_display_mode *mode = &state->base.adjusted_mode;
	const struct drm_display_info *info = &lcdc->connector->display_info;
	bool pcddiv;

	state->lccr0 = LCCR0_PAS | LCCR0_ALL_MASKS;
	if (lcdc->soc->has_lccr45)
		state->lccr0 |= LCCR0_LCCR45_MASKS;

	state->lccr1 = LCCR1_PPL(mode->hdisplay) |
		       LCCR1_HSW(mode->hsync_end - mode->hsync_start) |
		       LCCR1_ELW(mode->hsync_start - mode->hdisplay) |
		       LCCR1_BLW(mode->htotal - mode->hsync_end);

	state->lccr2 = LCCR2_LPP(mode->vdisplay) |
		       LCCR2_VSW(mode->vsync_end - mode->vsync_start) |
		       LCCR2_EFW(mode->vsync_start - mode->vdisplay) |
		       LCCR2_BFW(mode->vtotal - mode->vsync_end);

	state->lccr3 = LCCR3_PCD(pxa_lcdc_pcd(lcdc, mode, &pcddiv)) |
		       LCCR3_BPP_16;
	if (mode->flags & DRM_MODE_FLAG_NHSYNC)
		state->lccr3 |= LCCR3_HSP;
	if (mode->flags & DRM_MODE_FLAG_NVSYNC)
		state->lccr3 |= LCCR3_VSP;
	if (info->bus_flags & DRM_BUS_FLAG_DE_LOW)
		state->lccr3 |= LCCR3_OEP;
	if (info->bus_flags & DRM_BUS_FLAG_PIXDATA_DRIVE_NEGEDGE)
		state->lccr3 |= LCCR3_PCP;

	/*
	 * LCCR4 is written whole: zero K1-K3 and palette format, and PCDDIV
	 * as chosen, rather than whatever the bootloader left there.
	 */
	state->lccr4 = pcddiv ? LCCR4_PCDDIV : 0;

	/*
	 * The layered layout puts the overlays above the base. An RGBT 5:5:5
	 * base is otherwise driven out as 0:5:5:5, one data line below where
	 * a 5:6:5 panel takes red and green; LDDALT drives it as 5:6:5, which
	 * is the wiring of every 16-bit active panel this driver can drive.
	 * K1-K3 at 8/8 make the half transparency of overlay 1 draw that
	 * overlay's own colour, so that only a pixel of all zero colour bits
	 * with the X bit set lets the layer below show through.
	 */
	if (state->layered) {
		state->lccr0 |= LCCR0_OUC | LCCR0_LDDALT;
		state->lccr3 |= LCCR3_PDFOR_RGBT;
		state->lccr4 |= LCCR4_K_OPAQUE;
	}
}

static int pxa_lcdc_crtc_atomic_check(struct drm_crtc *crtc,
				      struct drm_atomic_commit *state)
{
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct pxa_lcdc_crtc_state *pstate = to_pxa_lcdc_crtc_state(crtc_state);
	const struct drm_plane_state *primary, *plane_state;
	struct drm_plane *plane;
	int ret;

	if (!crtc_state->enable)
		return 0;

	ret = drm_atomic_helper_check_crtc_primary_plane(crtc_state);
	if (ret)
		return ret;

	/*
	 * Without a modeset the duplicated state already carries the
	 * register image, and recomputing it would repeat the pixel clock
	 * warning on every page flip. A modeset has every plane of the CRTC
	 * in the commit, the primary one included.
	 */
	if (drm_atomic_crtc_needs_modeset(crtc_state)) {
		primary = drm_atomic_get_new_plane_state(state, crtc->primary);
		pstate->layered = primary && pxa_lcdc_fb_layered(primary->fb);
		pxa_lcdc_compute_regs(to_pxa_lcdc(crtc->dev), pstate);
	}

	if (pstate->layered)
		return 0;

	drm_atomic_crtc_state_for_each_plane_state(plane, plane_state, crtc_state) {
		if (plane != crtc->primary && plane_state->visible) {
			drm_dbg_kms(crtc->dev,
				    "overlays need an XRGB1555 primary plane\n");
			return -EINVAL;
		}
	}

	return 0;
}

/*
 * Capped at a second, which no panel is refreshed slower than, so that a
 * wait of a few frames stays within a u32 microsecond count.
 */
static u32 pxa_lcdc_frame_us(const struct drm_display_mode *mode)
{
	if (!mode->clock)
		return USEC_PER_SEC;

	return min_t(u64, USEC_PER_SEC,
		     DIV_ROUND_UP_ULL((u64)mode->htotal * mode->vtotal *
				      USEC_PER_MSEC, mode->clock));
}

/*
 * Wait a few frame periods for the raw start-of-frame status, which the
 * controller sets whether or not the interrupt is masked. The status is
 * cleared first because it may already be set from the frame the enable
 * started; the self-linked descriptor raises it again on every frame.
 */
static void pxa_lcdc_check_sof(struct pxa_lcdc *lcdc)
{
	u32 lcsr;

	pxa_lcdc_write(lcdc, LCSR, LCSR_SOF);
	if (readl_poll_timeout(lcdc->base + LCSR, lcsr, lcsr & LCSR_SOF,
			       USEC_PER_MSEC,
			       PXA_LCDC_SOF_CHECK_FRAMES * lcdc->frame_us)) {
		drm_warn_once(&lcdc->drm,
			      "no start-of-frame status, timing vblank with a timer\n");
		return;
	}
	pxa_lcdc_write(lcdc, LCSR, LCSR_SOF);

	lcdc->sof_ok = true;
}

/*
 * Turn the controller on from the register image of the enabled mode and
 * the layer state the planes recorded. The register order is the one the
 * programmer's manual gives for this part, and the parts of it that matter
 * are that the frame descriptor address is loaded while the enable bit is
 * clear and that the enable bit is set last, because setting it starts the
 * descriptor fetch.
 *
 * FDADR1 is only written for overlay 1 on the PXA27x. On the PXA25x the
 * second DMA channel exists only for a dual-scan panel, which LCCR0_SDS
 * selects and which this driver never sets.
 */
static void pxa_lcdc_start(struct pxa_lcdc *lcdc)
{
	unsigned int i;

	if (lcdc->soc->has_lccr45) {
		pxa_lcdc_write(lcdc, LCCR4, lcdc->lccr4);
		pxa_lcdc_write(lcdc, LCCR5, lcdc->soc->has_overlays ?
			       LCCR5_ALL_MASKS & ~LCCR5_BSM_BRANCH :
			       LCCR5_ALL_MASKS);
		pxa_lcdc_write(lcdc, LCSR1, ~0u);
	}

	pxa_lcdc_write(lcdc, LCCR3, lcdc->lccr3);
	pxa_lcdc_write(lcdc, LCCR2, lcdc->lccr2);
	pxa_lcdc_write(lcdc, LCCR1, lcdc->lccr1);
	pxa_lcdc_write(lcdc, LCCR0, lcdc->lccr0);

	/* The planes were updated with the controller stopped. */
	if (lcdc->soc->has_overlays) {
		spin_lock_irq(&lcdc->drm.event_lock);
		for (i = 0; i < ARRAY_SIZE(lcdc->overlays); i++)
			pxa_lcdc_overlay_load(lcdc, &lcdc->overlays[i]);
		pxa_lcdc_cursor_load(lcdc);
		spin_unlock_irq(&lcdc->drm.event_lock);
	}

	pxa_lcdc_write(lcdc, FDADR0, lcdc->desc_dma);
	pxa_lcdc_write(lcdc, LCCR0, lcdc->lccr0 | LCCR0_ENB);

	/*
	 * The erratum's workaround is to enable, disable and enable again;
	 * only the second enable starts the frame with the new line length.
	 */
	if (lcdc->soc->reenable_quirk) {
		if (pxa_lcdc_stop(lcdc))
			drm_err(&lcdc->drm, "timed out restarting the controller\n");
		pxa_lcdc_write(lcdc, LCCR0, lcdc->lccr0);

		/*
		 * The manual has every enabled channel's FDADRx written
		 * before each enable, not only the first one, so the
		 * overlay and cursor channels are rearmed here too.
		 */
		if (lcdc->soc->has_overlays) {
			spin_lock_irq(&lcdc->drm.event_lock);
			for (i = 0; i < ARRAY_SIZE(lcdc->overlays); i++)
				pxa_lcdc_overlay_load_fdadr(lcdc,
							    &lcdc->overlays[i]);
			pxa_lcdc_cursor_load_fdadr(lcdc);
			spin_unlock_irq(&lcdc->drm.event_lock);
		}

		pxa_lcdc_write(lcdc, FDADR0, lcdc->desc_dma);
		pxa_lcdc_write(lcdc, LCCR0, lcdc->lccr0 | LCCR0_ENB);
	}
}

static void pxa_lcdc_crtc_atomic_enable(struct drm_crtc *crtc,
					struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(crtc->dev);
	const struct pxa_lcdc_crtc_state *cstate =
		to_pxa_lcdc_crtc_state(crtc->state);
	int idx;

	if (!drm_dev_enter(&lcdc->drm, &idx))
		return;

	if (clk_prepare_enable(lcdc->clk)) {
		drm_err(&lcdc->drm, "failed to enable the LCD clock\n");
		drm_dev_exit(idx);
		return;
	}

	lcdc->frame_us = pxa_lcdc_frame_us(&crtc->state->adjusted_mode);
	lcdc->lccr0 = cstate->lccr0;
	lcdc->lccr1 = cstate->lccr1;
	lcdc->lccr2 = cstate->lccr2;
	lcdc->lccr3 = cstate->lccr3;
	lcdc->lccr4 = cstate->lccr4;

	pxa_lcdc_start(lcdc);

	if (!lcdc->sof_ok)
		pxa_lcdc_check_sof(lcdc);

	spin_lock_irq(&lcdc->lock);
	lcdc->running = true;
	pxa_lcdc_apply_sfm(lcdc);
	spin_unlock_irq(&lcdc->lock);

	drm_crtc_vblank_on(crtc);

	drm_dev_exit(idx);
}

/*
 * With the controller stopped and its clock on: switch the overlays and the
 * cursor off, and clear the descriptor whatever channel was left on, which
 * must not be the one a later enable starts from.
 */
static void pxa_lcdc_clear_layers(struct pxa_lcdc *lcdc)
{
	unsigned int i;

	if (!lcdc->soc->has_overlays)
		return;

	for (i = 0; i < ARRAY_SIZE(lcdc->overlays); i++)
		pxa_lcdc_write(lcdc, lcdc->overlays[i].desc->ctl1, 0);
	pxa_lcdc_write(lcdc, CCR, 0);

	for (i = 1; i <= PXA_LCDC_NUM_OVL_CH; i++) {
		pxa_lcdc_write(lcdc, FDADR(i), 0);
		pxa_lcdc_write(lcdc, pxa_lcdc_fbr(i), 0);
	}
}

/*
 * A flip that never reached the screen will not reach it now. The overlays
 * are switched off with the controller, and the planes that stay enabled
 * are programmed afresh before it is started again.
 */
static void pxa_lcdc_forget_layers(struct pxa_lcdc *lcdc)
{
	unsigned int i;

	spin_lock_irq(&lcdc->drm.event_lock);
	if (lcdc->soc->has_overlays) {
		for (i = 0; i < ARRAY_SIZE(lcdc->overlays); i++)
			lcdc->overlays[i].on = false;
		pxa_lcdc_cursor_reset(lcdc);
	}
	lcdc->pending = 0;
	pxa_lcdc_send_event(lcdc);
	spin_unlock_irq(&lcdc->drm.event_lock);
}

/*
 * Not guarded by drm_dev_enter()/drm_dev_exit(), unlike the enable above:
 * remove() unplugs the device before shutting the atomic state down, so a
 * guarded disable would be dead code on a normal unbind, and this path must
 * run because it is what stops scanout DMA before the buffer goes away.
 */
static void pxa_lcdc_crtc_atomic_disable(struct drm_crtc *crtc,
					 struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(crtc->dev);
	u32 pending;

	drm_crtc_vblank_off(crtc);

	/*
	 * An enable that failed left the controller stopped and its clock
	 * off, so there is neither a controller to stop nor a clock to gate.
	 */
	if (!lcdc->running) {
		pxa_lcdc_forget_layers(lcdc);
		return;
	}

	/*
	 * The manual warns that stopping the controller while an overlay or
	 * cursor branch is still in flight leaves it misbehaving until a
	 * reset.
	 */
	if (read_poll_timeout(READ_ONCE, pending,
			      !(pending & PXA_LCDC_PENDING_BRANCH),
			      USEC_PER_MSEC, pxa_lcdc_wait_us(lcdc),
			      false, lcdc->pending))
		drm_err(&lcdc->drm, "timed out waiting for layer branches\n");

	/* The watchdog restarts a running controller; this stops it. */
	cancel_delayed_work_sync(&lcdc->watchdog);

	spin_lock_irq(&lcdc->lock);
	lcdc->running = false;
	spin_unlock_irq(&lcdc->lock);

	if (pxa_lcdc_stop(lcdc))
		drm_err(&lcdc->drm, "timed out waiting for the controller to stop\n");

	pxa_lcdc_clear_layers(lcdc);
	pxa_lcdc_forget_layers(lcdc);

	/*
	 * Only now: gating the clock while the controller still scans strands
	 * the panel's sync signals part way through a frame.
	 */
	clk_disable_unprepare(lcdc->clk);
}

/*
 * Whether the base channel is fetching. Its fetch address moves through
 * every active line, so within half a frame it changes unless the
 * controller has stopped or the vertical blanking is longer than that.
 */
static bool pxa_lcdc_scanning(struct pxa_lcdc *lcdc)
{
	u32 fsadr = pxa_lcdc_read(lcdc, FSADR0);

	if (!(pxa_lcdc_read(lcdc, LCCR0) & LCCR0_ENB))
		return false;

	fsleep(max(lcdc->frame_us / 2, USEC_PER_MSEC));

	return pxa_lcdc_read(lcdc, FSADR0) != fsadr;
}

/*
 * Called with lcdc->hw_lock held and the controller running, but no longer
 * fetching. There is no frame for a graceful disable to finish, so the
 * controller is stopped quickly, then started again from the mode and the
 * latest layer state, as a disable and enable would. Every branch in flight
 * is moot afterwards: the overlays and the cursor are loaded afresh, and so
 * is the base descriptor.
 */
static void pxa_lcdc_restart(struct pxa_lcdc *lcdc)
{
	spin_lock_irq(&lcdc->lock);
	lcdc->running = false;
	spin_unlock_irq(&lcdc->lock);

	pxa_lcdc_write(lcdc, LCCR0, pxa_lcdc_read(lcdc, LCCR0) &
		       ~(LCCR0_ENB | LCCR0_DIS));

	pxa_lcdc_clear_layers(lcdc);
	pxa_lcdc_write(lcdc, LCSR, ~0u);

	spin_lock_irq(&lcdc->drm.event_lock);
	if (lcdc->pending & PXA_LCDC_PENDING_CURSOR)
		pxa_lcdc_cursor_landed(lcdc);
	lcdc->pending = 0;
	spin_unlock_irq(&lcdc->drm.event_lock);

	pxa_lcdc_start(lcdc);

	spin_lock_irq(&lcdc->lock);
	lcdc->running = true;
	pxa_lcdc_apply_sfm(lcdc);
	spin_unlock_irq(&lcdc->lock);
}

/*
 * Runs once the deadline of pending work has passed; see the vblank
 * documentation above. It skips a turn while a commit programs the
 * hardware, and the CRTC disable cancels it before stopping the controller.
 */
static void pxa_lcdc_watchdog(struct work_struct *work)
{
	struct pxa_lcdc *lcdc = container_of(to_delayed_work(work),
					     struct pxa_lcdc, watchdog);
	bool underrun, stalled = false;
	u32 lcsr, lcsr1 = 0, done;

	if (!mutex_trylock(&lcdc->hw_lock)) {
		mod_delayed_work(system_dfl_wq, &lcdc->watchdog,
				 usecs_to_jiffies(lcdc->frame_us));
		return;
	}

	spin_lock_irq(&lcdc->drm.event_lock);
	if (!lcdc->running || (!lcdc->pending && !lcdc->event)) {
		spin_unlock_irq(&lcdc->drm.event_lock);
		goto out;
	}
	if (time_before(jiffies, lcdc->watchdog_deadline)) {
		mod_delayed_work(system_dfl_wq, &lcdc->watchdog,
				 lcdc->watchdog_deadline - jiffies);
		spin_unlock_irq(&lcdc->drm.event_lock);
		goto out;
	}
	underrun = READ_ONCE(lcdc->ovl_underruns) != lcdc->watchdog_underruns;
	spin_unlock_irq(&lcdc->drm.event_lock);

	/* Underrun status is sticky and masked, so it may not have been seen. */
	lcsr = pxa_lcdc_read(lcdc, LCSR);
	if (lcdc->soc->has_lccr45)
		lcsr1 = pxa_lcdc_read(lcdc, LCSR1);
	if (lcsr & LCSR_IU1 || lcsr1 & LCSR1_IU_ALL)
		underrun = true;

	if (!pxa_lcdc_scanning(lcdc)) {
		stalled = true;
		pxa_lcdc_restart(lcdc);
		WRITE_ONCE(lcdc->restarts, lcdc->restarts + 1);
		drm_err_ratelimited(&lcdc->drm,
				    "controller stalled%s (LCSR 0x%08x LCSR1 0x%08x), restarted\n",
				    underrun ? " after an overlay underrun" : "",
				    lcsr, lcsr1);
	}

	spin_lock_irq(&lcdc->drm.event_lock);

	if (!stalled) {
		if (lcdc->pending & PXA_LCDC_PENDING_BASE &&
		    pxa_lcdc_base_latched(lcdc))
			lcdc->pending &= ~PXA_LCDC_PENDING_BASE;
		if (lcdc->pending)
			drm_err_ratelimited(&lcdc->drm,
					    "no status for pending work 0x%x%s, released\n",
					    lcdc->pending,
					    underrun ? " after an overlay underrun" : "");

		spin_lock(&lcdc->lock);
		if (pxa_lcdc_apply_sfm(lcdc))
			drm_err_once(&lcdc->drm,
				     "start-of-frame mask out of step with vblank\n");
		spin_unlock(&lcdc->lock);
	}

	done = lcdc->pending;
	lcdc->pending = 0;
	if (done & PXA_LCDC_PENDING_CURSOR)
		pxa_lcdc_cursor_landed(lcdc);

	if (!stalled && lcdc->event)
		WRITE_ONCE(lcdc->released, lcdc->released + 1);
	pxa_lcdc_send_event(lcdc);

	spin_unlock_irq(&lcdc->drm.event_lock);
out:
	mutex_unlock(&lcdc->hw_lock);
}

/*
 * An event whose flip is still waiting for the controller to load it is
 * left to the interrupt handler. Any other event belongs to the next
 * vblank, or to no vblank at all while the controller is stopped.
 */
static void pxa_lcdc_crtc_atomic_flush(struct drm_crtc *crtc,
				       struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	bool have_vblank;

	if (!event)
		return;
	crtc->state->event = NULL;

	have_vblank = !drm_crtc_vblank_get(crtc);

	spin_lock_irq(&crtc->dev->event_lock);
	if (!have_vblank) {
		drm_crtc_send_vblank_event(crtc, event);
	} else if (lcdc->pending) {
		/*
		 * Commits wait for each other's events only for so long, and
		 * an event still held here would otherwise never be sent. It
		 * is sent now: this commit's event covers the same pending
		 * work, and a backtrace adds nothing to the timeouts the core
		 * has already logged.
		 */
		if (lcdc->event) {
			drm_err_ratelimited(&lcdc->drm,
					    "releasing a held event, pending 0x%x\n",
					    lcdc->pending);
			pxa_lcdc_send_event(lcdc);
		}
		lcdc->event = event;
		pxa_lcdc_arm_watchdog(lcdc, lcdc->pending);
	} else {
		drm_crtc_arm_vblank_event(crtc, event);
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

/*
 * Without the start-of-frame interrupt, the vblank timer is what gives up
 * on a branch whose status never arrives.
 */
static bool pxa_lcdc_handle_vblank_timeout(struct drm_crtc *crtc)
{
	return pxa_lcdc_handle_status(to_pxa_lcdc(crtc->dev), true, 0);
}

static const struct drm_crtc_helper_funcs pxa_lcdc_crtc_helper_funcs = {
	.mode_valid = pxa_lcdc_crtc_mode_valid,
	.atomic_check = pxa_lcdc_crtc_atomic_check,
	.atomic_flush = pxa_lcdc_crtc_atomic_flush,
	.atomic_enable = pxa_lcdc_crtc_atomic_enable,
	.atomic_disable = pxa_lcdc_crtc_atomic_disable,
	.handle_vblank_timeout = pxa_lcdc_handle_vblank_timeout,
};

static int pxa_lcdc_enable_vblank(struct drm_crtc *crtc)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(crtc->dev);
	unsigned long flags;

	if (!lcdc->sof_ok)
		return drm_crtc_vblank_helper_enable_vblank_timer(crtc);

	spin_lock_irqsave(&lcdc->lock, flags);
	lcdc->vblank_on = true;
	if (lcdc->running)
		pxa_lcdc_apply_sfm(lcdc);
	spin_unlock_irqrestore(&lcdc->lock, flags);

	return 0;
}

static void pxa_lcdc_disable_vblank(struct drm_crtc *crtc)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(crtc->dev);
	unsigned long flags;

	if (!lcdc->sof_ok) {
		drm_crtc_vblank_helper_disable_vblank_timer(crtc);
		return;
	}

	spin_lock_irqsave(&lcdc->lock, flags);
	lcdc->vblank_on = false;
	if (lcdc->running)
		pxa_lcdc_apply_sfm(lcdc);
	spin_unlock_irqrestore(&lcdc->lock, flags);
}

/*
 * With the interrupt working, the core's own timestamp taken in the handler
 * is the best available, which returning false selects.
 */
static bool pxa_lcdc_get_vblank_timestamp(struct drm_crtc *crtc,
					  int *max_error, ktime_t *vblank_time,
					  bool in_vblank_irq)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(crtc->dev);

	if (!lcdc->sof_ok)
		return drm_crtc_vblank_helper_get_vblank_timestamp_from_timer(crtc,
				max_error, vblank_time, in_vblank_irq);

	return false;
}

static void pxa_lcdc_crtc_destroy_state(struct drm_crtc *crtc,
					struct drm_crtc_state *state)
{
	__drm_atomic_helper_crtc_destroy_state(state);
	kfree(to_pxa_lcdc_crtc_state(state));
}

static struct drm_crtc_state *
pxa_lcdc_crtc_create_state(struct drm_crtc *crtc)
{
	struct pxa_lcdc_crtc_state *state;

	state = kzalloc_obj(*state);
	if (!state)
		return ERR_PTR(-ENOMEM);

	__drm_atomic_helper_crtc_state_init(&state->base, crtc);

	return &state->base;
}

static struct drm_crtc_state *
pxa_lcdc_crtc_duplicate_state(struct drm_crtc *crtc)
{
	struct pxa_lcdc_crtc_state *old = to_pxa_lcdc_crtc_state(crtc->state);
	struct pxa_lcdc_crtc_state *state;

	state = kmemdup(old, sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	__drm_atomic_helper_crtc_duplicate_state(crtc, &state->base);

	return &state->base;
}

static const struct drm_crtc_funcs pxa_lcdc_crtc_funcs = {
	.atomic_create_state = pxa_lcdc_crtc_create_state,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = pxa_lcdc_crtc_duplicate_state,
	.atomic_destroy_state = pxa_lcdc_crtc_destroy_state,
	.enable_vblank = pxa_lcdc_enable_vblank,
	.disable_vblank = pxa_lcdc_disable_vblank,
	.get_vblank_timestamp = pxa_lcdc_get_vblank_timestamp,
};

static const struct drm_encoder_funcs pxa_lcdc_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int pxa_lcdc_overlay_init(struct pxa_lcdc *lcdc,
				 struct pxa_lcdc_overlay *ovl,
				 const struct pxa_lcdc_overlay_desc *desc)
{
	u32 formats[8];
	unsigned int i;
	int ret;

	if (WARN_ON(desc->num_formats > ARRAY_SIZE(formats)))
		return -EINVAL;

	for (i = 0; i < desc->num_formats; i++)
		formats[i] = desc->formats[i].fourcc;

	ovl->desc = desc;
	ret = drm_universal_plane_init(&lcdc->drm, &ovl->plane,
				       drm_crtc_mask(&lcdc->crtc),
				       &pxa_lcdc_overlay_funcs,
				       formats, desc->num_formats,
				       pxa_lcdc_format_modifiers,
				       DRM_PLANE_TYPE_OVERLAY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&ovl->plane, &pxa_lcdc_overlay_helper_funcs);

	if (desc->ycbcr) {
		ret = drm_plane_create_color_properties(&ovl->plane,
							BIT(DRM_COLOR_YCBCR_BT601),
							BIT(DRM_COLOR_YCBCR_LIMITED_RANGE),
							DRM_COLOR_YCBCR_BT601,
							DRM_COLOR_YCBCR_LIMITED_RANGE);
		if (ret)
			return ret;
	}

	return drm_plane_create_zpos_immutable_property(&ovl->plane, desc->zpos);
}

static int pxa_lcdc_pipe_init(struct pxa_lcdc *lcdc, struct drm_bridge *bridge)
{
	struct drm_device *drm = &lcdc->drm;
	const u32 *formats = pxa_lcdc_formats;
	unsigned int num_formats = ARRAY_SIZE(pxa_lcdc_formats);
	unsigned int i;
	int ret;

	if (lcdc->soc->has_overlays) {
		formats = pxa27x_lcdc_formats;
		num_formats = ARRAY_SIZE(pxa27x_lcdc_formats);
	}

	ret = drm_universal_plane_init(drm, &lcdc->plane, 0,
				       &pxa_lcdc_plane_funcs,
				       formats, num_formats,
				       pxa_lcdc_format_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&lcdc->plane, &pxa_lcdc_plane_helper_funcs);

	if (lcdc->soc->has_overlays) {
		ret = drm_universal_plane_init(drm, &lcdc->cursor, 0,
					       &pxa_lcdc_overlay_funcs,
					       pxa_lcdc_cursor_formats,
					       ARRAY_SIZE(pxa_lcdc_cursor_formats),
					       pxa_lcdc_format_modifiers,
					       DRM_PLANE_TYPE_CURSOR, NULL);
		if (ret)
			return ret;
		drm_plane_helper_add(&lcdc->cursor, &pxa_lcdc_cursor_helper_funcs);

		ret = drm_plane_create_zpos_immutable_property(&lcdc->cursor, 3);
		if (ret)
			return ret;

		/*
		 * The converter accepts only fully transparent or fully opaque
		 * pixels, for which pre-multiplied and coverage blending agree.
		 */
		ret = drm_plane_create_blend_mode_property(&lcdc->cursor,
							   BIT(DRM_MODE_BLEND_PREMULTI));
		if (ret)
			return ret;
	}

	ret = drm_crtc_init_with_planes(drm, &lcdc->crtc, &lcdc->plane,
					lcdc->soc->has_overlays ? &lcdc->cursor : NULL,
					&pxa_lcdc_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&lcdc->crtc, &pxa_lcdc_crtc_helper_funcs);

	if (lcdc->soc->has_overlays) {
		ret = drm_plane_create_zpos_immutable_property(&lcdc->plane, 0);
		if (ret)
			return ret;

		for (i = 0; i < ARRAY_SIZE(lcdc->overlays); i++) {
			ret = pxa_lcdc_overlay_init(lcdc, &lcdc->overlays[i],
						    &pxa_lcdc_overlay_descs[i]);
			if (ret)
				return ret;
		}
	}

	ret = drm_encoder_init(drm, &lcdc->encoder, &pxa_lcdc_encoder_funcs,
			       DRM_MODE_ENCODER_DPI, NULL);
	if (ret)
		return ret;
	lcdc->encoder.possible_crtcs = drm_crtc_mask(&lcdc->crtc);

	ret = drm_bridge_attach(&lcdc->encoder, bridge, NULL, 0);
	if (ret)
		return ret;

	/*
	 * The panel bridge creates the connector. Keeping a pointer to it is
	 * what lets the CRTC read the panel's bus flags at enable time
	 * instead of hardcoding a board's signal polarities.
	 */
	lcdc->connector = drm_panel_bridge_connector(bridge);
	if (IS_ERR(lcdc->connector))
		return PTR_ERR(lcdc->connector);

	return 0;
}

/*
 * The base layout lives in LCCR0 and LCCR3, which may only change while the
 * controller is stopped, so a primary plane format that changes it has to
 * be a full modeset. That has to be known before the helpers decide which
 * CRTCs need one.
 */
static int pxa_lcdc_atomic_check(struct drm_device *drm,
				 struct drm_atomic_commit *state)
{
	struct pxa_lcdc *lcdc = to_pxa_lcdc(drm);
	struct drm_plane_state *plane_state;
	struct drm_crtc_state *crtc_state;

	plane_state = drm_atomic_get_new_plane_state(state, &lcdc->plane);
	if (plane_state && plane_state->crtc) {
		crtc_state = drm_atomic_get_crtc_state(state, plane_state->crtc);
		if (IS_ERR(crtc_state))
			return PTR_ERR(crtc_state);

		if (crtc_state->enable &&
		    pxa_lcdc_fb_layered(plane_state->fb) !=
		    to_pxa_lcdc_crtc_state(crtc_state)->layered)
			crtc_state->mode_changed = true;
	}

	return drm_atomic_helper_check(drm, state);
}

static const struct drm_mode_config_funcs pxa_lcdc_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = pxa_lcdc_atomic_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * drm_atomic_helper_commit_tail() with the wait for the next vblank replaced
 * by a wait for the commit's event. The event is sent once FIDR0 shows that
 * the controller has loaded the new descriptor, whereas the vblank count can
 * advance for a frame whose descriptor was fetched just before the flip, and
 * the old framebuffers would then be released while still being read.
 */
static void pxa_lcdc_commit_tail(struct drm_atomic_commit *state)
{
	struct drm_device *drm = state->dev;
	struct pxa_lcdc *lcdc = to_pxa_lcdc(drm);

	mutex_lock(&lcdc->hw_lock);
	drm_atomic_helper_commit_modeset_disables(drm, state);
	drm_atomic_helper_commit_planes(drm, state, 0);
	drm_atomic_helper_commit_modeset_enables(drm, state);
	mutex_unlock(&lcdc->hw_lock);
	drm_atomic_helper_fake_vblank(state);
	drm_atomic_helper_commit_hw_done(state);
	drm_atomic_helper_wait_for_flip_done(drm, state);
	drm_atomic_helper_cleanup_planes(drm, state);
}

static const struct drm_mode_config_helper_funcs pxa_lcdc_mode_config_helpers = {
	.atomic_commit_tail = pxa_lcdc_commit_tail,
};

static int pxa_lcdc_underruns_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pxa_lcdc *lcdc = to_pxa_lcdc(entry->dev);

	seq_printf(m, "input FIFO: %u\noutput FIFO: %u\n",
		   READ_ONCE(lcdc->input_underruns),
		   READ_ONCE(lcdc->output_underruns));

	return 0;
}

static int pxa_lcdc_watchdog_show(struct seq_file *m, void *data)
{
	struct drm_debugfs_entry *entry = m->private;
	struct pxa_lcdc *lcdc = to_pxa_lcdc(entry->dev);

	seq_printf(m, "stall restarts: %u\nreleased events: %u\n",
		   READ_ONCE(lcdc->restarts),
		   READ_ONCE(lcdc->released));

	return 0;
}

static int pxa_lcdc_mode_config_init(struct pxa_lcdc *lcdc)
{
	struct drm_device *drm = &lcdc->drm;
	int ret;

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	/*
	 * Both active-size fields in LCCR1 and LCCR2 are ten bits wide and
	 * encoded minus one, so the controller spans one to 1024 in each
	 * direction. The mode itself comes from the panel.
	 */
	drm->mode_config.min_width = 1;
	drm->mode_config.max_width = 1024;
	drm->mode_config.min_height = 1;
	drm->mode_config.max_height = 1024;
	drm->mode_config.preferred_depth = 16;
	if (lcdc->soc->has_overlays) {
		drm->mode_config.cursor_width = PXA_LCDC_CURSOR_MAX;
		drm->mode_config.cursor_height = PXA_LCDC_CURSOR_MAX;
	}
	drm->mode_config.funcs = &pxa_lcdc_mode_config_funcs;
	drm->mode_config.helper_private = &pxa_lcdc_mode_config_helpers;

	return 0;
}

DEFINE_DRM_GEM_DMA_FOPS(pxa_lcdc_fops);

static const struct drm_driver pxa_lcdc_driver = {
	.driver_features = DRIVER_MODESET | DRIVER_GEM | DRIVER_ATOMIC,

	.name = DRIVER_NAME,
	.desc = DRIVER_DESC,
	.major = 1,
	.minor = 0,

	.fops = &pxa_lcdc_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static void pxa_lcdc_release_rmem(void *data)
{
	of_reserved_mem_device_release(data);
}

/*
 * The generic compatible is what every devicetree carried before the per-SoC
 * ones existed, on all three generations, so the generation it stands for
 * has to come from the machine. An unknown machine is declined before the
 * hardware is touched.
 */
static const struct pxa_lcdc_soc_data *pxa_lcdc_soc_data(struct device *dev)
{
	const struct pxa_lcdc_soc_data *soc = device_get_match_data(dev);

	if (soc)
		return soc;

	if (of_machine_is_compatible("marvell,pxa250"))
		return &pxa25x_data;
	if (of_machine_is_compatible("marvell,pxa270"))
		return &pxa27x_data;
	if (of_machine_is_compatible("marvell,pxa300"))
		return &pxa3xx_data;

	return NULL;
}

static int pxa_lcdc_probe(struct platform_device *pdev)
{
	const struct pxa_lcdc_soc_data *soc;
	struct device *dev = &pdev->dev;
	struct drm_bridge *bridge;
	struct pxa_lcdc *lcdc;
	struct drm_device *drm;
	unsigned int i;
	int ret, irq;

	soc = pxa_lcdc_soc_data(dev);
	if (!soc)
		return -ENODEV;

	/*
	 * Scanout memory must be physically contiguous. Without a dedicated
	 * region every frame buffer is a high-order buddy allocation, which
	 * fails once a small, swapping system has fragmented its memory.
	 * The region is attached ahead of the DRM device so that it is
	 * released only after the device's own managed teardown has run.
	 */
	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret,
				     "failed to attach the reserved memory\n");
	if (!ret) {
		ret = devm_add_action_or_reset(dev, pxa_lcdc_release_rmem, dev);
		if (ret)
			return ret;
	}

	lcdc = devm_drm_dev_alloc(dev, &pxa_lcdc_driver, struct pxa_lcdc, drm);
	if (IS_ERR(lcdc))
		return PTR_ERR(lcdc);
	drm = &lcdc->drm;
	lcdc->soc = soc;
	spin_lock_init(&lcdc->lock);
	INIT_DELAYED_WORK(&lcdc->watchdog, pxa_lcdc_watchdog);
	ret = drmm_mutex_init(drm, &lcdc->hw_lock);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, drm);

	lcdc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(lcdc->base))
		return PTR_ERR(lcdc->base);

	/*
	 * The device tree node names a single unnamed clock, the controller's
	 * gate. Its rate is the input to the pixel clock divider.
	 */
	lcdc->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(lcdc->clk))
		return dev_err_probe(dev, PTR_ERR(lcdc->clk),
				     "failed to get the LCD clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	lcdc->dma = dmam_alloc_coherent(dev, soc->has_overlays ?
					sizeof(*lcdc->dma) : sizeof(*lcdc->desc),
					&lcdc->desc_dma, GFP_KERNEL);
	if (!lcdc->dma)
		return -ENOMEM;
	lcdc->desc = &lcdc->dma->base;

	/*
	 * Descriptor addresses are 16-byte aligned, and the frame branch
	 * registers use the low bits that frees for the branch request.
	 */
	if (WARN_ON(!IS_ALIGNED(lcdc->desc_dma, sizeof(*lcdc->desc))))
		return -EINVAL;

	lcdc->desc->fdadr = lcdc->desc_dma;
	lcdc->desc->fidr = 0;

	if (soc->has_overlays) {
		struct pxa_lcdc_dma_desc *idle = &lcdc->dma->idle;

		idle->fdadr = pxa_lcdc_dma_addr(lcdc, idle);
		idle->fsadr = pxa_lcdc_dma_addr(lcdc, lcdc->dma->idle_data);
		idle->ldcmd = sizeof(lcdc->dma->idle_data);

		for (i = 0; i < ARRAY_SIZE(lcdc->dma->cursor); i++) {
			struct pxa_lcdc_cursor_buf *buf = &lcdc->dma->cursor[i];

			buf->cmap_desc.fdadr =
				pxa_lcdc_dma_addr(lcdc, &buf->image_desc);
			buf->cmap_desc.fsadr = pxa_lcdc_dma_addr(lcdc, buf->cmap);
			buf->cmap_desc.ldcmd = LDCMD_PAL | sizeof(buf->cmap);
			buf->image_desc.fdadr =
				pxa_lcdc_dma_addr(lcdc, &buf->cmap_desc);
			buf->image_desc.fsadr = pxa_lcdc_dma_addr(lcdc, buf->image);
		}
		pxa_lcdc_cursor_reset(lcdc);
	}

	ret = clk_prepare_enable(lcdc->clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the LCD clock\n");

	/*
	 * The bootloader may hand the controller over still scanning, out of
	 * a frame descriptor that belongs to it rather than to this kernel.
	 * Stopping it once here rather than on every enable means no later
	 * path has to reason about an inherited configuration, and a device
	 * that never receives a modeset is left with the controller stopped
	 * and its clock gated.
	 */
	pxa_lcdc_quiesce(lcdc);

	/*
	 * The LCD clock rate decides the pixel clock the divider can reach.
	 * Reporting it makes a misparented gate visible in the boot log
	 * rather than only on the glass.
	 */
	drm_info(drm, "LCD clock %lu Hz\n", clk_get_rate(lcdc->clk));

	clk_disable_unprepare(lcdc->clk);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, pxa_lcdc_irq, 0, DRIVER_NAME, lcdc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the LCD interrupt\n");

	bridge = devm_drm_of_get_bridge(dev, dev->of_node, 0, 0);
	if (IS_ERR(bridge))
		return dev_err_probe(dev, PTR_ERR(bridge),
				     "failed to find the panel or bridge\n");

	ret = pxa_lcdc_mode_config_init(lcdc);
	if (ret)
		return ret;

	ret = pxa_lcdc_pipe_init(lcdc, bridge);
	if (ret)
		return ret;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	drm_debugfs_add_file(drm, "underruns", pxa_lcdc_underruns_show, NULL);
	drm_debugfs_add_file(drm, "watchdog", pxa_lcdc_watchdog_show, NULL);

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup_with_fourcc(drm, DRM_FORMAT_RGB565);

	return 0;
}

static void pxa_lcdc_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void pxa_lcdc_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static int pxa_lcdc_suspend(struct device *dev)
{
	return drm_mode_config_helper_suspend(dev_get_drvdata(dev));
}

static int pxa_lcdc_resume(struct device *dev)
{
	return drm_mode_config_helper_resume(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(pxa_lcdc_pm_ops, pxa_lcdc_suspend, pxa_lcdc_resume);

static const struct of_device_id pxa_lcdc_of_match[] = {
	{ .compatible = "marvell,pxa270-lcdc", .data = &pxa27x_data },
	{ .compatible = "marvell,pxa300-lcdc", .data = &pxa3xx_data },
	{ .compatible = "marvell,pxa2xx-lcdc" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa_lcdc_of_match);

static struct platform_driver pxa_lcdc_platform_driver = {
	.probe = pxa_lcdc_probe,
	.remove = pxa_lcdc_remove,
	.shutdown = pxa_lcdc_shutdown,
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = pxa_lcdc_of_match,
		.pm = pm_sleep_ptr(&pxa_lcdc_pm_ops),
	},
};

drm_module_platform_driver(pxa_lcdc_platform_driver);

MODULE_AUTHOR("Koen Kooi <koen@dominion.thruhere.net>");
MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
