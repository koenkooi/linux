/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HP Photosmart Mobile / Veo SDIO camera: auto exposure limits, bias menu
 * and step.
 */
#ifndef _VEO_SDIOCAM_AE_H
#define _VEO_SDIOCAM_AE_H

#include <linux/types.h>

#define VEO_EXPOSURE_MIN	1
#define VEO_EXPOSURE_MAX	0xcc6
#define VEO_EXPOSURE_DEF	0xe6
#define VEO_EXPOSURE_REG_MAX	0x890

#define VEO_AE_TARGET_DEF	128
#define VEO_AE_BIAS_COUNT	9
#define VEO_AE_BIAS_DEF		6

extern const s64 veo_ae_bias_menu[VEO_AE_BIAS_COUNT];
extern const u8 veo_ae_bias_target[VEO_AE_BIAS_COUNT];

/**
 * struct veo_ae_state - auto-exposure loop state between statistics passes
 * @dir: direction of the last step, 0 once the luma is in the dead band
 */
struct veo_ae_state {
	s8 dir;
};

unsigned int veo_ae_band(unsigned int target);
unsigned int veo_ae_exposure(unsigned int e, unsigned int emax, int y,
			     unsigned int target, struct veo_ae_state *st);

#endif /* _VEO_SDIOCAM_AE_H */
