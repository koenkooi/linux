// SPDX-License-Identifier: GPL-2.0-only
/*
 * HP Photosmart Mobile / Veo SDIO camera: the auto-exposure step.
 *
 * Kept free of kernel APIs other than <linux/math.h>, <linux/minmax.h> and
 * <linux/types.h> so that the loop can be run against scene models outside
 * the kernel with the same source.
 */

#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/types.h>

#include "veo-sdiocam-ae.h"

/* Steps that grow with exposure, used only far from the target. */
static int veo_ae_step_far(unsigned int e, int d)
{
	if (e < 171)
		return d / 2;
	if (e < 251)
		return (d / 3) * 2;
	if (e <= 350)
		return d;
	if (e < 501)
		return (d / 2) * 3;
	if (e < 751)
		return d * 2;
	if (e < 1001)
		return (d / 2) * 5;
	if (e < 1401)
		return d * 3;
	return (d / 2) * 7;
}

static int veo_ae_step_near(unsigned int e, int d)
{
	if (e < 16)
		return 1;
	if (e < 26)
		return 2;
	if (e < 36)
		return d >= 80 ? d >> 4 : 4;
	return max(d / 12, 6);
}

static unsigned int veo_ae_step_factory(unsigned int e, int y, int dir)
{
	int d, step;

	if (y < 123) {
		d = 128 - y;
		if (y > 50 && e <= 60)
			step = veo_ae_step_near(e, d);
		else if (e < 101 || y > 50)
			step = (d / 5) * 2;
		else
			step = veo_ae_step_far(e, d);
	} else {
		d = y - 128;
		if (e <= 60)
			step = veo_ae_step_near(e, d);
		else if (e < 101 || d < 60)
			step = (d / 5) * 2;
		else
			step = veo_ae_step_far(e, d);
		if (dir > 0)
			step /= 2;
	}
	return min(step, 200);
}

/*
 * The factory AE with two changes.
 *
 * Exposure is clamped at what the current readout class can actually use,
 * so it does not wind up beyond the register limit in the dark and then
 * take many passes to come back.
 *
 * Outside the dead band the step is at least half the exposure change a
 * proportional response predicts, e * |128 - y| / y. The factory steps
 * scale with exposure only below luma 50; between 51 and 122 they are
 * (d / 5) * 2 whatever the exposure, and in a dim scene at 320x240 they
 * took the exposure from 691 to 1949 in 63 s without reaching the band.
 * The statistics come from the raw frame, so luma follows exposure about
 * proportionally whatever the scene brightness, and half the predicted
 * change closes about half the gap per pass; it overshoots only where
 * luma grows faster than the square of exposure. The factory step is
 * kept wherever it is the larger, which is near the band at low exposure,
 * where it closes the predicted gap within two passes. A rise is held to
 * half the current exposure, since in a dark frame the prediction rests
 * on few levels.
 *
 * @dir is the direction of the previous step and is updated.
 */
unsigned int veo_ae_exposure(unsigned int e, unsigned int emax, int y,
			     int *dir)
{
	unsigned int step, scaled, d = abs(y - 128);

	if (y >= 123 && y <= 133) {
		*dir = 0;
		if (y > 127 || e > 80)
			return e;
		return min(e + 1, emax);
	}

	step = veo_ae_step_factory(e, y, *dir);
	/* e <= U16_MAX and d <= 128, so the product fits */
	scaled = e * d / (2 * max_t(unsigned int, y, 1));
	if (y > 133 && *dir > 0)
		scaled /= 2;
	step = max(step, min(scaled, max(200U, e / 2)));

	if (y < 123) {
		*dir = 1;
		return min(e + step, emax);
	}
	*dir = -1;
	e = e > step ? e - step : VEO_EXPOSURE_MIN;
	return min(e, emax);
}
