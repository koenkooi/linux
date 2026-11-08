/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * HP Photosmart Mobile / Veo SDIO camera: auto exposure limits and step.
 */
#ifndef _VEO_SDIOCAM_AE_H
#define _VEO_SDIOCAM_AE_H

#include <linux/types.h>

#define VEO_EXPOSURE_MIN	1
#define VEO_EXPOSURE_MAX	0xcc6
#define VEO_EXPOSURE_DEF	0xe6
#define VEO_EXPOSURE_REG_MAX	0x890

unsigned int veo_ae_exposure(unsigned int e, unsigned int emax, int y,
			     int *dir);

#endif /* _VEO_SDIOCAM_AE_H */
