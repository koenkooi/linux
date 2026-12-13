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

/*
 * Exposure bias menu in 0.001 EV, third stops, and the target luma of
 * each entry, 128 * 2^(bias / 1000). +1 EV would ask for a mean of 256,
 * which the 8-bit statistic cannot reach.
 */
const s64 veo_ae_bias_menu[VEO_AE_BIAS_COUNT] = {
	-2000, -1667, -1333, -1000, -667, -333, 0, 333, 667,
};

const u8 veo_ae_bias_target[VEO_AE_BIAS_COUNT] = {
	32, 40, 51, 64, 81, 102, 128, 161, 203,
};

/*
 * Half-width of the dead band around @target: 5 at 128, scaled with the
 * target. Rounding up keeps every luma outside the band outside 123..133
 * once normalised, where the steps would otherwise darken a frame that
 * is below the target. The statistic moves in steps of about two levels,
 * so a narrower band than 3 would hunt.
 */
unsigned int veo_ae_band(unsigned int target)
{
	return max(DIV_ROUND_UP(5 * target, VEO_AE_TARGET_DEF), 3U);
}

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
 * The factory AE with three changes.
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
 * A target other than the default 128 moves the band with it and runs
 * the steps on the luma normalised to 128, y * 128 / target: luma follows
 * exposure about proportionally, so that is the luma the same scene would
 * give at the default target, and the loop keeps the gain it was tuned
 * for. A statistic of 255 only says the frame is at least that bright, so
 * the normalised luma is held at 255; a negative bias would otherwise
 * take a blown frame for a much brighter one and overshoot.
 *
 * @st holds the direction of the previous step and is updated.
 */
unsigned int veo_ae_exposure(unsigned int e, unsigned int emax, int y,
			     unsigned int target, struct veo_ae_state *st)
{
	int t = target, h = veo_ae_band(target);
	unsigned int step, scaled, d;

	if (y >= t - h && y <= t + h) {
		st->dir = 0;
		if (y >= t || e > 80)
			return e;
		return min(e + 1, emax);
	}

	y = min(DIV_ROUND_CLOSEST(y * VEO_AE_TARGET_DEF, t), 255);
	d = abs(y - 128);
	step = veo_ae_step_factory(e, y, st->dir);
	/* e <= U16_MAX and d <= 128, so the product fits */
	scaled = e * d / (2 * max_t(unsigned int, y, 1));
	if (y > 133 && st->dir > 0)
		scaled /= 2;
	step = max(step, min(scaled, max(200U, e / 2)));

	if (y < 123) {
		st->dir = 1;
		return min(e + step, emax);
	}
	st->dir = -1;
	e = e > step ? e - step : VEO_EXPOSURE_MIN;
	return min(e, emax);
}
