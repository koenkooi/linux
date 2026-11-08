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
 * Outside the dead band the step aims at e * (target / y)^2. The factory
 * steps scale with exposure only below luma 50; between 51 and 122 they
 * are (d / 5) * 2 whatever the exposure, and in a dim scene at 320x240
 * they took the exposure from 691 to 1949 in 63 s without reaching the
 * band. The statistic is not proportional to exposure: on both boards it
 * follows about e^0.25 to e^0.45, the exponent falling further as a
 * window clips, so a step sized for a proportional response closes a
 * fifth to a third of the gap per pass. Assuming a square root response
 * closes most of the gap without overshoot up to that exponent, and
 * needs no log table. The rest bounds what a wrong assumption costs:
 *
 * - one pass moves exposure by at most four times, since a dark or
 *   clipped frame says little about the exposure it needs;
 * - within twice the band half-width only half the step is taken, so a
 *   steeper response does not overshoot and the approach ends inside the
 *   band rather than on its edge, where noise pushes it out again;
 * - every reversal halves the step and every step in the same direction
 *   undoes one halving, so an overshoot dies out, but damping left from
 *   one approach does not slow the next;
 * - after settling, a luma just outside the band must be seen twice
 *   before anything is written, so one noisy statistic moves nothing;
 * - after a step of two times or more the next pass writes nothing, in
 *   case the sensor shows a new exposure later than the statistics
 *   interval of three frames allows for.
 *
 * The factory step is kept wherever it is the larger, which is near the
 * band at low exposure, where one exposure unit is already a large ratio.
 * It runs on the luma normalised to 128, y * 128 / target, as the factory
 * tables expect, held at 255: a statistic of 255 only says the frame is
 * at least that bright, and a negative bias would otherwise take a blown
 * frame for a much brighter one.
 *
 * A target other than the default 128 moves the band with it. The dead
 * band and the step inside it are the factory's, and the direction is 0
 * only there, so AWB runs exactly when the factory's does.
 *
 * @st is the loop state; veo_ae_restart() clears it except the direction.
 */
unsigned int veo_ae_exposure(unsigned int e, unsigned int emax, int y,
			     unsigned int target, struct veo_ae_state *st)
{
	int t = target, h = veo_ae_band(target), prev = st->dir, s, dist;
	unsigned int step, goal, lvl, yc, n;

	if (y >= t - h && y <= t + h) {
		*st = (struct veo_ae_state){};
		if (y >= t || e > 80)
			return e;
		return min(e + 1, emax);
	}

	s = y < t - h ? 1 : -1;
	if (st->hold) {
		st->hold = false;
		return min(e, emax);
	}
	dist = abs(y - t);
	if (!prev && dist <= h + 2 && st->pend != s) {
		st->pend = s;
		st->dir = s;
		return min(e, emax);
	}
	st->pend = 0;
	if (prev == -s)
		st->damp = min(st->damp + 1, VEO_AE_DAMP_MAX);
	else if (prev == s && st->damp)
		st->damp--;
	lvl = st->damp;
	if (dist <= 2 * h)
		lvl = max(lvl, 1U);

	yc = clamp(y, 1, 255);
	/* e <= U16_MAX and target <= 255, so e * target^2 fits */
	goal = e * target * target / (yc * yc);
	if (s > 0)
		step = (min(goal, 4 * e) - e) >> lvl;
	else
		step = (e - max(goal, e / 4)) >> lvl;
	y = min(DIV_ROUND_CLOSEST(y * VEO_AE_TARGET_DEF, t), 255);
	step = max3(step, veo_ae_step_factory(e, y, prev), 1U);

	st->dir = s;
	if (s > 0)
		n = min(e + step, emax);
	else
		n = min(e > step ? e - step : VEO_EXPOSURE_MIN, emax);
	st->hold = n >= 2 * e || 2 * n <= e;
	return n;
}
