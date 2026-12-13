// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the veo-sdiocam auto-exposure step.
 *
 * The closed loop runs veo_ae_exposure() against a model of the sensor:
 * the statistic is the mean of the raw frame, modelled as proportional to
 * exposure (with and without a black-level pedestal, and once as the
 * square of exposure for margin), and the new exposure is seen by the
 * next statistics pass. veo_test_factory() is the factory loop the driver
 * started from, kept here as the reference for the region where the two
 * must agree, and veo_test_v17() the loop before the exposure bias, which
 * the default target must reproduce exactly.
 *
 * With a bias the same loop runs at all nine targets, adding a scene with
 * a window: 70 % of the frame at the scene level and 30 % sixteen times
 * brighter, clipping at 255, as a mean-metered room with a window shows.
 */

#include <kunit/test.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/minmax.h>

#include "veo-sdiocam-ae.h"

/* 320x240 zoom 0 is a half-class mode */
#define VEO_TEST_EMAX_HALF	VEO_EXPOSURE_REG_MAX
#define VEO_TEST_PASSES		400

/*
 * The factory loop needs 127 passes in the proportional scene whose band
 * sits at exposure 2100, 42 where it sits at 700; the new step must get
 * there within a tenth of that.
 */
#define VEO_TEST_MAX_PASSES	12
#define VEO_TEST_OVERSHOOT	4

static int veo_test_factory_far(unsigned int e, int d)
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

static int veo_test_factory_near(unsigned int e, int d)
{
	if (e < 16)
		return 1;
	if (e < 26)
		return 2;
	if (e < 36)
		return d >= 80 ? d >> 4 : 4;
	return max(d / 12, 6);
}

static unsigned int veo_test_factory(unsigned int e, unsigned int emax, int y,
				     int *dir)
{
	int d, step;

	if (y < 123) {
		d = 128 - y;
		if (y > 50 && e <= 60)
			step = veo_test_factory_near(e, d);
		else if (e < 101 || y > 50)
			step = (d / 5) * 2;
		else
			step = veo_test_factory_far(e, d);
		step = min(step, 200);
		*dir = 1;
		return min(e + step, emax);
	}
	if (y <= 133) {
		*dir = 0;
		if (y > 127 || e > 80)
			return e;
		return min(e + 1, emax);
	}
	d = y - 128;
	if (e <= 60)
		step = veo_test_factory_near(e, d);
	else if (e < 101 || d < 60)
		step = (d / 5) * 2;
	else
		step = veo_test_factory_far(e, d);
	if (*dir > 0)
		step /= 2;
	step = min(step, 200);
	*dir = -1;
	e = e > step ? e - step : VEO_EXPOSURE_MIN;
	return min(e, emax);
}

/*
 * The loop before the exposure bias, with its step helpers. This is the
 * oracle of bias0_identical: it must stay frozen and never follow later
 * changes to the driver's loop, or that case stops proving anything.
 */
static unsigned int veo_test_v17_step(unsigned int e, int y, int dir)
{
	int d, step;

	if (y < 123) {
		d = 128 - y;
		if (y > 50 && e <= 60)
			step = veo_test_factory_near(e, d);
		else if (e < 101 || y > 50)
			step = (d / 5) * 2;
		else
			step = veo_test_factory_far(e, d);
	} else {
		d = y - 128;
		if (e <= 60)
			step = veo_test_factory_near(e, d);
		else if (e < 101 || d < 60)
			step = (d / 5) * 2;
		else
			step = veo_test_factory_far(e, d);
		if (dir > 0)
			step /= 2;
	}
	return min(step, 200);
}

static unsigned int veo_test_v17(unsigned int e, unsigned int emax, int y,
				 int *dir)
{
	unsigned int step, scaled, d = abs(y - 128);

	if (y >= 123 && y <= 133) {
		*dir = 0;
		if (y > 127 || e > 80)
			return e;
		return min(e + 1, emax);
	}

	step = veo_test_v17_step(e, y, *dir);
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

enum veo_test_plant {
	VEO_PLANT_PROP,		/* y = 128 e / es */
	VEO_PLANT_PEDESTAL,	/* y = 16 + 112 e / es */
	VEO_PLANT_SQUARE,	/* y = 128 (e / es)^2 */
	VEO_PLANT_WINDOW,	/* y = 0.7 prop + 0.3 min(16 prop, 255) */
};

struct veo_test_scene {
	enum veo_test_plant plant;
	unsigned int es;	/* exposure that gives luma 128 */
	unsigned int emax;
};

static int veo_test_luma(const struct veo_test_scene *s, unsigned int e)
{
	u64 y;

	switch (s->plant) {
	case VEO_PLANT_PEDESTAL:
		y = 16 + div_u64(112ULL * e, s->es);
		break;
	case VEO_PLANT_SQUARE:
		y = div_u64(128ULL * e * e, (u64)s->es * s->es);
		break;
	case VEO_PLANT_WINDOW:
		y = min_t(u64, div_u64(2048ULL * e, s->es), 255);
		y = div_u64(div_u64(7 * 128ULL * e, s->es) + 3 * y, 10);
		break;
	default:
		y = div_u64(128ULL * e, s->es);
		break;
	}
	return min_t(u64, y, 255);
}

static bool veo_test_in_band(int y)
{
	return y >= 123 && y <= 133;
}

/*
 * Nominal scene 2100 is the dim scene the exposure crawled in; 700 and
 * 6300 are three times brighter and darker. 6300 cannot reach the band
 * within the half class and must rail at its limit.
 */
static const struct veo_test_scene veo_test_scenes[] = {
	{ VEO_PLANT_PROP, 60, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 150, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 300, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 700, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 1050, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 1500, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 2100, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 4200, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 6300, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 3000, VEO_EXPOSURE_MAX },
	{ VEO_PLANT_PEDESTAL, 300, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PEDESTAL, 700, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PEDESTAL, 2100, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_SQUARE, 300, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_SQUARE, 700, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_SQUARE, 2100, VEO_TEST_EMAX_HALF },
};

static void veo_test_closed_loop(struct kunit *test)
{
	unsigned int i, p;

	for (i = 0; i < ARRAY_SIZE(veo_test_scenes); i++) {
		const struct veo_test_scene *s = &veo_test_scenes[i];
		bool reachable = veo_test_luma(s, s->emax) >= 123;
		unsigned int e = VEO_EXPOSURE_DEF, first = 0;
		int y0 = veo_test_luma(s, e), ymin = y0, ymax = y0;
		struct veo_ae_state st = {};
		bool settled = false;

		for (p = 0; p < VEO_TEST_PASSES; p++) {
			int y = veo_test_luma(s, e);

			ymin = min(ymin, y);
			ymax = max(ymax, y);
			if (reachable && veo_test_in_band(y) && !settled) {
				settled = true;
				first = p;
			} else if (!reachable && e == s->emax && !settled) {
				settled = true;
				first = p;
			}
			if (settled && reachable)
				KUNIT_EXPECT_TRUE_MSG(test, veo_test_in_band(y),
						      "plant %d es %u: left the band at pass %u, y %d",
						      s->plant, s->es, p, y);
			if (settled && !reachable)
				KUNIT_EXPECT_EQ_MSG(test, e, s->emax,
						    "plant %d es %u: off the limit at pass %u",
						    s->plant, s->es, p);
			e = veo_ae_exposure(e, s->emax, y, VEO_AE_TARGET_DEF,
					    &st);
			KUNIT_EXPECT_GE(test, e, (unsigned int)VEO_EXPOSURE_MIN);
			KUNIT_EXPECT_LE(test, e, s->emax);
		}

		KUNIT_EXPECT_TRUE_MSG(test, settled, "plant %d es %u: never settled",
				      s->plant, s->es);
		KUNIT_EXPECT_LE_MSG(test, first, (unsigned int)VEO_TEST_MAX_PASSES,
				    "plant %d es %u: %u passes to settle",
				    s->plant, s->es, first);
		if (y0 < 123)
			KUNIT_EXPECT_LE_MSG(test, ymax, 133 + VEO_TEST_OVERSHOOT,
					    "plant %d es %u: overshoot to %d",
					    s->plant, s->es, ymax);
		else if (y0 > 133)
			KUNIT_EXPECT_GE_MSG(test, ymin, 123 - VEO_TEST_OVERSHOOT,
					    "plant %d es %u: undershoot to %d",
					    s->plant, s->es, ymin);
	}
}

static void veo_test_band_unchanged(struct kunit *test)
{
	unsigned int e;
	int y, d;

	for (e = VEO_EXPOSURE_MIN; e <= VEO_EXPOSURE_MAX; e++) {
		for (y = 123; y <= 133; y++) {
			for (d = -1; d <= 1; d++) {
				struct veo_ae_state dn = { .dir = d };
				int dr = d;

				KUNIT_ASSERT_EQ(test,
						veo_ae_exposure(e, VEO_EXPOSURE_MAX, y,
								VEO_AE_TARGET_DEF, &dn),
						veo_test_factory(e, VEO_EXPOSURE_MAX, y, &dr));
				KUNIT_ASSERT_EQ(test, dn.dir, dr);
			}
		}
	}
}

/*
 * Low exposure near the band, where the factory step is the larger: up to
 * exposure 75 that holds out to at least 24 levels from the target.
 */
static void veo_test_near_unchanged(struct kunit *test)
{
	unsigned int e;
	int y, d;

	for (e = VEO_EXPOSURE_MIN; e <= 75; e++) {
		for (y = 128 - 20; y <= 128 + 20; y++) {
			for (d = -1; d <= 1; d++) {
				struct veo_ae_state dn = { .dir = d };
				int dr = d;

				KUNIT_ASSERT_EQ_MSG(test,
						    veo_ae_exposure(e, VEO_TEST_EMAX_HALF, y,
								    VEO_AE_TARGET_DEF, &dn),
						    veo_test_factory(e, VEO_TEST_EMAX_HALF, y, &dr),
						    "e %u y %d dir %d", e, y, d);
				KUNIT_ASSERT_EQ(test, dn.dir, dr);
			}
		}
	}
}

/* Never a smaller step than the factory's, never past the class limit. */
static void veo_test_never_slower(struct kunit *test)
{
	static const unsigned int emax[] = {
		VEO_EXPOSURE_REG_MAX / 2, VEO_EXPOSURE_REG_MAX, VEO_EXPOSURE_MAX,
	};
	unsigned int i, e;
	int y, d;

	for (i = 0; i < ARRAY_SIZE(emax); i++) {
		for (e = VEO_EXPOSURE_MIN; e <= VEO_EXPOSURE_MAX; e++) {
			for (y = 0; y <= 255; y++) {
				for (d = -1; d <= 1; d++) {
					struct veo_ae_state dn = { .dir = d };
					int dr = d;
					unsigned int n, r;

					n = veo_ae_exposure(e, emax[i], y,
							    VEO_AE_TARGET_DEF, &dn);
					r = veo_test_factory(e, emax[i], y, &dr);
					KUNIT_ASSERT_EQ(test, dn.dir, dr);
					/* in the band nothing is written */
					KUNIT_ASSERT_LE(test, n, max(e, emax[i]));
					if (!veo_test_in_band(y))
						KUNIT_ASSERT_LE(test, n, emax[i]);
					KUNIT_ASSERT_GE(test, n,
							(unsigned int)VEO_EXPOSURE_MIN);
					if (y < 123)
						KUNIT_ASSERT_GE(test, n, r);
					else if (y > 133)
						KUNIT_ASSERT_LE(test, n, r);
				}
			}
		}
	}
}

/*
 * The two exposures on each side of every threshold of the step tables,
 * the in-band creep, the e / 2 cap and the readout class limits, every
 * exposure up to 64 and every 31st one. Comparing every exposure 1..0xcc6
 * takes 7.5 million comparisons, too slow for a board; that is left to a
 * host build of veo-sdiocam-ae.c.
 */
static bool veo_test_bias0_sampled(unsigned int e)
{
	static const unsigned int edge[] = {
		16, 26, 36, 61, 81, 101, 171, 251, 351, 401, 501, 751, 1001,
		1401, VEO_EXPOSURE_REG_MAX / 2, VEO_EXPOSURE_REG_MAX,
		VEO_EXPOSURE_MAX,
	};
	unsigned int i;

	if (e <= 64 || !(e % 31))
		return true;
	for (i = 0; i < ARRAY_SIZE(edge); i++)
		if (e + 2 >= edge[i] && e <= edge[i] + 1)
			return true;
	return false;
}

/* At the default target the loop is the one before the bias, exactly. */
static void veo_test_bias0_identical(struct kunit *test)
{
	static const unsigned int emax[] = {
		VEO_EXPOSURE_REG_MAX / 2, VEO_EXPOSURE_REG_MAX, VEO_EXPOSURE_MAX,
	};
	unsigned int i, e;
	int y, d;

	for (i = 0; i < ARRAY_SIZE(emax); i++) {
		for (e = VEO_EXPOSURE_MIN; e <= VEO_EXPOSURE_MAX; e++) {
			if (!veo_test_bias0_sampled(e))
				continue;
			for (y = 0; y <= 255; y++) {
				for (d = -1; d <= 1; d++) {
					struct veo_ae_state dn = { .dir = d };
					int dr = d;

					KUNIT_ASSERT_EQ_MSG(test,
							    veo_ae_exposure(e, emax[i], y,
									    VEO_AE_TARGET_DEF,
									    &dn),
							    veo_test_v17(e, emax[i], y, &dr),
							    "emax %u e %u y %d dir %d",
							    emax[i], e, y, d);
					KUNIT_ASSERT_EQ(test, dn.dir, dr);
				}
			}
		}
	}
}

static void veo_test_bias_tables(struct kunit *test)
{
	static const u8 expect[VEO_AE_BIAS_COUNT] = {
		32, 40, 51, 64, 81, 102, 128, 161, 203,
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, veo_ae_bias_menu[VEO_AE_BIAS_DEF], 0);
	KUNIT_EXPECT_EQ(test, veo_ae_bias_target[VEO_AE_BIAS_DEF],
			VEO_AE_TARGET_DEF);
	KUNIT_EXPECT_EQ(test, veo_ae_band(VEO_AE_TARGET_DEF), 5);
	for (i = 0; i < VEO_AE_BIAS_COUNT; i++) {
		int t = veo_ae_bias_target[i], h = veo_ae_band(t);

		if (i)
			KUNIT_EXPECT_GT(test, veo_ae_bias_menu[i],
					veo_ae_bias_menu[i - 1]);
		KUNIT_EXPECT_EQ_MSG(test, t, expect[i], "entry %u", i);
		KUNIT_EXPECT_GE_MSG(test, t - h, 20, "entry %u", i);
		KUNIT_EXPECT_LE_MSG(test, t + h, 215, "entry %u", i);
	}
}

/*
 * The steps treat a normalised luma in 123..133 as at or above the
 * target, so no luma outside a band may normalise into it.
 */
static void veo_test_bias_band_maps_out(struct kunit *test)
{
	unsigned int i;
	int y;

	for (i = 0; i < VEO_AE_BIAS_COUNT; i++) {
		int t = veo_ae_bias_target[i], h = veo_ae_band(t);

		for (y = 0; y <= 255; y++) {
			int yn = min(DIV_ROUND_CLOSEST(y * VEO_AE_TARGET_DEF, t),
				     255);

			if (y >= t - h && y <= t + h)
				continue;
			KUNIT_EXPECT_TRUE_MSG(test, yn < 123 || yn > 133,
					      "target %d: y %d normalises to %d",
					      t, y, yn);
		}
	}
}

/*
 * Proportional scene 100 starts from a frame clipped at 255, which a
 * negative bias must not take for a much brighter one.
 */
static const struct veo_test_scene veo_test_bias_scenes[] = {
	{ VEO_PLANT_PROP, 100, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 400, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_PROP, 1500, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_WINDOW, 300, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_WINDOW, 1000, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_WINDOW, 2100, VEO_TEST_EMAX_HALF },
	{ VEO_PLANT_WINDOW, 4200, VEO_TEST_EMAX_HALF },
};

/*
 * The window plant takes up to 16 passes at the default target already.
 * Above 128 the square plant's gain is up to twice the proportional
 * prediction, so its first step overshoots further.
 */
#define VEO_TEST_BIAS_PASSES		12
#define VEO_TEST_BIAS_PASSES_WINDOW	20
#define VEO_TEST_BIAS_OVERSHOOT		8
#define VEO_TEST_BIAS_OVERSHOOT_SQUARE	48

static void veo_test_bias_scene(struct kunit *test,
				const struct veo_test_scene *s,
				unsigned int target)
{
	int h = veo_ae_band(target), lo = target - h, hi = target + h;
	bool reachable = veo_test_luma(s, s->emax) >= lo;
	unsigned int e = VEO_EXPOSURE_DEF, first = 0, p, limit;
	int y0 = veo_test_luma(s, e), over = 0, over_max;
	bool settled = false;
	struct veo_ae_state st = {};

	limit = s->plant == VEO_PLANT_WINDOW ? VEO_TEST_BIAS_PASSES_WINDOW :
					       VEO_TEST_BIAS_PASSES;
	over_max = s->plant == VEO_PLANT_SQUARE && target > VEO_AE_TARGET_DEF ?
		   VEO_TEST_BIAS_OVERSHOOT_SQUARE : VEO_TEST_BIAS_OVERSHOOT;

	for (p = 0; p < VEO_TEST_PASSES; p++) {
		int y = veo_test_luma(s, e);
		bool in = y >= lo && y <= hi;

		if (!settled && ((reachable && in) ||
				 (!reachable && e == s->emax))) {
			settled = true;
			first = p;
		}
		if (settled && reachable)
			KUNIT_EXPECT_TRUE_MSG(test, in,
					      "T %u plant %d es %u: left the band at pass %u, y %d",
					      target, s->plant, s->es, p, y);
		if (settled && !reachable)
			KUNIT_EXPECT_EQ_MSG(test, e, s->emax,
					    "T %u plant %d es %u: off the limit at pass %u",
					    target, s->plant, s->es, p);
		if (y0 < lo && y > hi)
			over = max(over, y - hi);
		if (y0 > hi && y < lo)
			over = max(over, lo - y);
		e = veo_ae_exposure(e, s->emax, y, target, &st);
		KUNIT_EXPECT_GE(test, e, (unsigned int)VEO_EXPOSURE_MIN);
		KUNIT_EXPECT_LE(test, e, s->emax);
	}

	KUNIT_EXPECT_TRUE_MSG(test, settled, "T %u plant %d es %u: never settled",
			      target, s->plant, s->es);
	KUNIT_EXPECT_LE_MSG(test, first, limit,
			    "T %u plant %d es %u: %u passes to settle",
			    target, s->plant, s->es, first);
	KUNIT_EXPECT_LE_MSG(test, over, over_max,
			    "T %u plant %d es %u: %d levels past the band",
			    target, s->plant, s->es, over);
}

static void veo_test_bias_closed_loop(struct kunit *test)
{
	unsigned int i, k;

	for (k = 0; k < VEO_AE_BIAS_COUNT; k++) {
		for (i = 0; i < ARRAY_SIZE(veo_test_scenes); i++)
			veo_test_bias_scene(test, &veo_test_scenes[i],
					    veo_ae_bias_target[k]);
		for (i = 0; i < ARRAY_SIZE(veo_test_bias_scenes); i++)
			veo_test_bias_scene(test, &veo_test_bias_scenes[i],
					    veo_ae_bias_target[k]);
	}
}

/*
 * In a scene so bright that one exposure unit moves the luma past the
 * band, the loop alternates between neighbouring exposures; a lower
 * target reaches that region in less bright scenes. It must stay within
 * two units.
 */
static void veo_test_bias_hunt_bounded(struct kunit *test)
{
	static const unsigned int es[] = { 2, 4, 6, 8, 12, 20 };
	static const enum veo_test_plant plants[] = {
		VEO_PLANT_PROP, VEO_PLANT_WINDOW,
	};
	unsigned int k, i, j, p;

	for (k = 0; k < VEO_AE_BIAS_COUNT; k++) {
		for (i = 0; i < ARRAY_SIZE(es); i++) {
			for (j = 0; j < ARRAY_SIZE(plants); j++) {
				struct veo_test_scene s = {
					plants[j], es[i], VEO_TEST_EMAX_HALF,
				};
				unsigned int e = VEO_EXPOSURE_DEF;
				unsigned int lo = UINT_MAX, hi = 0;
				struct veo_ae_state st = {};

				for (p = 0; p < 200; p++) {
					if (p >= 150) {
						lo = min(lo, e);
						hi = max(hi, e);
					}
					e = veo_ae_exposure(e, s.emax,
							    veo_test_luma(&s, e),
							    veo_ae_bias_target[k],
							    &st);
				}
				KUNIT_EXPECT_GE(test, lo, (unsigned int)VEO_EXPOSURE_MIN);
				KUNIT_EXPECT_LE_MSG(test, hi - lo, 2,
						    "T %u plant %d es %u: exposure %u..%u",
						    veo_ae_bias_target[k], plants[j],
						    es[i], lo, hi);
			}
		}
	}
}

/*
 * veo_ae_update() runs AWB only when the step leaves the direction at 0.
 * A frame outside the band must never do that, also when the exposure is
 * held at the class limit, or AWB would run on a frame AE has not settled.
 */
static void veo_test_pinned_awb_gated(struct kunit *test)
{
	static const unsigned int emax[] = {
		VEO_EXPOSURE_REG_MAX / 2, VEO_EXPOSURE_REG_MAX, VEO_EXPOSURE_MAX,
	};
	unsigned int i, k;
	int y, d;

	for (k = 0; k < VEO_AE_BIAS_COUNT; k++) {
		int t = veo_ae_bias_target[k], h = veo_ae_band(t);

		for (i = 0; i < ARRAY_SIZE(emax); i++) {
			for (y = 0; y <= 255; y++) {
				bool in_band = y >= t - h && y <= t + h;

				for (d = -1; d <= 1; d++) {
					struct veo_ae_state dn = { .dir = d };
					unsigned int e;

					e = veo_ae_exposure(emax[i], emax[i], y,
							    t, &dn);
					KUNIT_EXPECT_LE(test, e, emax[i]);
					KUNIT_EXPECT_EQ_MSG(test, dn.dir == 0, in_band,
							    "target %d emax %u y %d dir %d",
							    t, emax[i], y, d);
					if (y < t - h)
						KUNIT_EXPECT_EQ(test, e, emax[i]);
				}
			}
		}
	}
}

static struct kunit_case veo_ae_cases[] = {
	KUNIT_CASE(veo_test_closed_loop),
	KUNIT_CASE(veo_test_band_unchanged),
	KUNIT_CASE(veo_test_near_unchanged),
	KUNIT_CASE(veo_test_never_slower),
	KUNIT_CASE(veo_test_bias0_identical),
	KUNIT_CASE(veo_test_bias_tables),
	KUNIT_CASE(veo_test_bias_band_maps_out),
	KUNIT_CASE(veo_test_bias_closed_loop),
	KUNIT_CASE(veo_test_bias_hunt_bounded),
	KUNIT_CASE(veo_test_pinned_awb_gated),
	{}
};

static struct kunit_suite veo_ae_suite = {
	.name = "veo-sdiocam-ae",
	.test_cases = veo_ae_cases,
};

kunit_test_suite(veo_ae_suite);
