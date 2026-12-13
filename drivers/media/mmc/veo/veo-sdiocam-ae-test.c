// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the veo-sdiocam auto-exposure step.
 *
 * The closed loop runs veo_ae_exposure() against a model of the sensor in
 * which the new exposure is seen by the next statistics pass. These
 * models respond as exposure (with and without a black-level pedestal)
 * or as its square, steeper than the boards, where the step overshoots;
 * they check that it still settles and does not ring up.
 * veo_test_factory() is the factory loop the driver started from, kept
 * as the reference for the dead band and for the smallest step allowed.
 *
 * With a bias the same loop runs at all nine targets, adding a scene with
 * a window: 70 % of the frame at the scene level and 30 % sixteen times
 * brighter, clipping at 255, as a mean-metered room with a window shows.
 */

#include <kunit/test.h>
#include <linux/bitops.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/sort.h>
#include <linux/string.h>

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
 * Excursions past the band in a closed loop. The first may overshoot by
 * any amount on these plants; every later one must be smaller than the
 * one before, or the loop is ringing up rather than dying out.
 */
struct veo_test_ring {
	int side, peak, prev;
	unsigned int crossings, growing;
};

static void veo_test_ring_add(struct veo_test_ring *r, int y, int lo, int hi)
{
	if ((y < lo && r->side > 0) || (y > hi && r->side < 0)) {
		r->crossings++;
		if (r->crossings > 2 && r->peak >= r->prev)
			r->growing++;
		r->prev = r->peak;
		r->peak = 0;
	}
	if (y < lo || y > hi) {
		r->side = y < lo ? -1 : 1;
		r->peak = max(r->peak, y < lo ? lo - y : y - hi);
	}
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
		struct veo_test_ring ring = {};
		struct veo_ae_state st = {};
		bool settled = false;

		for (p = 0; p < VEO_TEST_PASSES; p++) {
			int y = veo_test_luma(s, e);

			veo_test_ring_add(&ring, y, 123, 133);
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
		if (s->plant != VEO_PLANT_SQUARE)
			KUNIT_EXPECT_EQ_MSG(test, ring.growing, 0,
					    "plant %d es %u: %u crossings, ringing up",
					    s->plant, s->es, ring.crossings);
	}
}

/* Loop states a statistic can arrive in. */
static const struct veo_ae_state veo_test_states[] = {
	{ .dir = 0 }, { .dir = 1 }, { .dir = -1 },
	{ .dir = 1, .damp = 2 }, { .dir = -1, .damp = VEO_AE_DAMP_MAX },
	{ .dir = 1, .hold = true }, { .dir = -1, .damp = 1, .hold = true },
	{ .dir = 1, .pend = 1 }, { .dir = -1, .pend = -1 },
	{ .dir = 1, .pend = -1 }, { .dir = -1, .pend = 1 },
};

/*
 * At the default target a statistic in the dead band gives the factory's
 * exposure and a settled direction from any loop state, and clears the
 * state, so the dead band and the AWB gate are the factory's.
 */
static void veo_test_band_unchanged(struct kunit *test)
{
	unsigned int e, i;
	int y;

	for (e = VEO_EXPOSURE_MIN; e <= VEO_EXPOSURE_MAX; e++) {
		for (y = 123; y <= 133; y++) {
			for (i = 0; i < ARRAY_SIZE(veo_test_states); i++) {
				struct veo_ae_state st = veo_test_states[i];
				int dr = st.dir;

				KUNIT_ASSERT_EQ(test,
						veo_ae_exposure(e, VEO_EXPOSURE_MAX, y,
								VEO_AE_TARGET_DEF, &st),
						veo_test_factory(e, VEO_EXPOSURE_MAX, y, &dr));
				KUNIT_ASSERT_EQ(test, st.dir, 0);
				KUNIT_ASSERT_EQ(test, st.pend, 0);
				KUNIT_ASSERT_EQ(test, st.damp, 0);
				KUNIT_ASSERT_FALSE(test, st.hold);
			}
		}
	}
}

/*
 * The two exposures on each side of every threshold of the factory
 * tables, the in-band creep and the readout class limits, every exposure
 * up to 64 and every 31st one. Every exposure 1..0xcc6 in every loop
 * state is too slow for a board; that is left to a host build of
 * veo-sdiocam-ae.c.
 */
static bool veo_test_sampled(unsigned int e)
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

/*
 * Whenever the step writes, it moves at least as far as the factory step
 * in the same direction, and never past the class limit. The passes that
 * confirm a small excursion or follow a large step write nothing, but
 * never report a settled direction outside the band.
 */
static void veo_test_never_slower(struct kunit *test)
{
	static const unsigned int emax[] = {
		VEO_EXPOSURE_REG_MAX / 2, VEO_EXPOSURE_REG_MAX, VEO_EXPOSURE_MAX,
	};
	unsigned int i, j, e;
	int y;

	for (i = 0; i < ARRAY_SIZE(emax); i++) {
		for (e = VEO_EXPOSURE_MIN; e <= VEO_EXPOSURE_MAX; e++) {
			if (!veo_test_sampled(e))
				continue;
			for (y = 0; y <= 255; y++) {
				if (veo_test_in_band(y))
					continue;
				for (j = 0; j < ARRAY_SIZE(veo_test_states); j++) {
					struct veo_ae_state st = veo_test_states[j];
					int dr = st.dir;
					unsigned int n, r;

					n = veo_ae_exposure(e, emax[i], y,
							    VEO_AE_TARGET_DEF, &st);
					r = veo_test_factory(e, emax[i], y, &dr);
					KUNIT_ASSERT_NE(test, st.dir, 0);
					KUNIT_ASSERT_LE(test, n, emax[i]);
					KUNIT_ASSERT_GE(test, n,
							(unsigned int)VEO_EXPOSURE_MIN);
					if (n == min(e, emax[i]))
						continue;
					KUNIT_ASSERT_EQ_MSG(test, st.dir, dr,
							    "emax %u e %u y %d state %u",
							    emax[i], e, y, j);
					if (y < 123)
						KUNIT_ASSERT_GE(test, n, r);
					else
						KUNIT_ASSERT_LE(test, n, r);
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

#define VEO_TEST_BIAS_PASSES		12
#define VEO_TEST_BIAS_PASSES_WINDOW	8

static void veo_test_bias_scene(struct kunit *test,
				const struct veo_test_scene *s,
				unsigned int target)
{
	int h = veo_ae_band(target), lo = target - h, hi = target + h;
	bool reachable = veo_test_luma(s, s->emax) >= lo;
	unsigned int e = VEO_EXPOSURE_DEF, first = 0, p, limit;
	struct veo_test_ring ring = {};
	bool settled = false;
	struct veo_ae_state st = {};

	limit = s->plant == VEO_PLANT_WINDOW ? VEO_TEST_BIAS_PASSES_WINDOW :
					       VEO_TEST_BIAS_PASSES;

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
		veo_test_ring_add(&ring, y, lo, hi);
		e = veo_ae_exposure(e, s->emax, y, target, &st);
		KUNIT_EXPECT_GE(test, e, (unsigned int)VEO_EXPOSURE_MIN);
		KUNIT_EXPECT_LE(test, e, s->emax);
	}

	KUNIT_EXPECT_TRUE_MSG(test, settled, "T %u plant %d es %u: never settled",
			      target, s->plant, s->es);
	KUNIT_EXPECT_LE_MSG(test, first, limit,
			    "T %u plant %d es %u: %u passes to settle",
			    target, s->plant, s->es, first);
	if (s->plant != VEO_PLANT_SQUARE)
		KUNIT_EXPECT_EQ_MSG(test, ring.growing, 0,
				    "T %u plant %d es %u: %u crossings, ringing up",
				    target, s->plant, s->es, ring.crossings);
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

/*
 * The frame mean on both boards follows about the 0.25th to 0.45th power
 * of exposure, lower at the top of the range as a window clips. Model
 * that as luma = 128 (e / e128)^g, with an optional shadow toe that rises
 * as at least e^0.8 below luma 48, and an optional 20 % highlight area
 * four times brighter, each part clipping at 255. Integer only: powers go
 * through log2 and exp2 in 16.16 fixed point.
 */
struct veo_test_pw {
	unsigned int g;		/* exponent, 1/1000 */
	unsigned int clip;	/* highlight area, % */
	bool toe;
	unsigned int e128;	/* exposure that gives luma 128 */
};

/* 2^(1 / 2^k) for k = 1..16, 2.30 fixed point */
static const u32 veo_test_exp2_root[16] = {
	0x5a82799a, 0x4c1bf829, 0x45cae0f2, 0x42d561b4,
	0x4166c34c, 0x40b268fa, 0x4058f6a8, 0x402c6be9,
	0x4016321b, 0x400b1818, 0x40058bce, 0x4002c5d8,
	0x400162e8, 0x4000b173, 0x400058b9, 0x40002c5d,
};

/* log2(n) in 16.16 for an integer n >= 1 */
static s32 veo_test_log2(u32 n)
{
	int ip = fls(n) - 1, bit;
	u64 m = (u64)n << (30 - ip);
	s32 r = ip << 16;

	for (bit = 15; bit >= 0; bit--) {
		m = (m * m) >> 30;
		if (m >= 1ULL << 31) {
			m >>= 1;
			r |= 1 << bit;
		}
	}
	return r;
}

/* 2^x for x in 16.16, result in 16.16, saturating at 2^20 */
static u64 veo_test_exp2(s32 x)
{
	s32 ip = x >> 16;
	u64 r = 1ULL << 30;
	int k;

	if (ip >= 20)
		return 1ULL << 36;
	if (ip < -20)
		return 0;
	for (k = 0; k < 16; k++)
		if (x & (1 << (15 - k)))
			r = (r * veo_test_exp2_root[k]) >> 30;
	return ip >= 14 ? r << (ip - 14) : r >> (14 - ip);
}

/* luma of one part of the frame, 16.16, before clipping */
static u64 veo_test_pw_part(const struct veo_test_pw *p, s32 l2)
{
	s32 g = DIV_ROUND_CLOSEST(p->g << 16, 1000);
	s32 l48 = veo_test_log2(48);
	s32 lb = (s32)(((s64)g * l2) >> 16) + (7 << 16);

	if (p->toe && lb < l48) {
		s32 gt = max(g, DIV_ROUND_CLOSEST(800 << 16, 1000));
		s32 knee = (s32)div_s64((s64)(l48 - (7 << 16)) << 16, g);

		lb = l48 + (s32)(((s64)gt * (l2 - knee)) >> 16);
	}
	return min_t(u64, veo_test_exp2(lb), 255 << 16);
}

static u32 veo_test_pw_luma(const struct veo_test_pw *p, unsigned int e)
{
	s32 l2 = veo_test_log2(e) - veo_test_log2(p->e128);
	u64 y = veo_test_pw_part(p, l2) * (100 - p->clip);

	if (p->clip)
		y += veo_test_pw_part(p, l2 + (2 << 16)) * p->clip;
	return div_u64(y, 100);
}

#define VEO_TEST_FRAMES		300
#define VEO_TEST_DOWN_AT	61
#define VEO_TEST_UP_AT		181
#define VEO_TEST_SETTLE		60

/* One bias step: frames from the change to the band, and what followed. */
struct veo_test_seg {
	int first;		/* frames to the first statistic in the band */
	int tfirst;		/* frames to the first noise-free luma in it */
	u32 over;		/* noise-free luma past the far side, 16.16 */
	unsigned int rev;	/* reversals in the settle window */
	unsigned int out;	/* frames out of the band in that window */
	unsigned int emin;	/* lowest exposure in the band, or before */
};

struct veo_test_run {
	unsigned int eff[VEO_TEST_FRAMES + 1];
	int y[VEO_TEST_FRAMES + 1];
	u32 yt[VEO_TEST_FRAMES + 1];
	s8 wdir[VEO_TEST_FRAMES + 1];
	unsigned int pend[VEO_TEST_FRAMES + 4];
};

/*
 * Statistics run on every third frame as in veo_cycle(), and a write is
 * in effect @lat frames after the statistics frame; captured frames on
 * the boards suggest two. The bias steps to -2 EV and back to 0 EV.
 */
static void veo_test_frames(struct kunit *test, const struct veo_test_pw *p,
			    unsigned int emax, unsigned int lat, int noise,
			    u32 seed, struct veo_test_run *r)
{
	unsigned int e = p->e128, eff = p->e128, n, t = VEO_AE_TARGET_DEF;
	unsigned int last = 0, ne;
	struct veo_ae_state st = {};
	u32 yt = 0;

	memset(r, 0, sizeof(*r));
	for (n = 1; n <= VEO_TEST_FRAMES; n++) {
		int y, h;

		if (n == VEO_TEST_DOWN_AT)
			t = veo_ae_bias_target[0];
		if (n == VEO_TEST_UP_AT)
			t = VEO_AE_TARGET_DEF;
		if (r->pend[n])
			eff = r->pend[n];
		if (eff != last) {
			yt = veo_test_pw_luma(p, eff);
			last = eff;
		}
		y = (yt + (1 << 15)) >> 16;
		if (noise) {
			seed = seed * 1103515245 + 12345;
			y += (int)((seed >> 16) % (2 * noise + 1)) - noise;
		}
		y = clamp(y, 0, 255);
		r->eff[n] = eff;
		r->y[n] = y;
		r->yt[n] = yt;
		if (n % 3)
			continue;

		h = veo_ae_band(t);
		ne = veo_ae_exposure(e, emax, y, t, &st);
		KUNIT_EXPECT_LE(test, ne, emax);
		KUNIT_EXPECT_TRUE_MSG(test, st.dir ||
				      (y >= (int)t - h && y <= (int)t + h),
				      "settled at luma %d, target %u", y, t);
		if (ne != e) {
			r->wdir[n] = ne > e ? 1 : -1;
			e = ne;
			r->pend[n + lat] = e;
		}
	}
}

static void veo_test_seg(const struct veo_test_run *r, unsigned int a,
			 unsigned int b, int t, struct veo_test_seg *m)
{
	int h = veo_ae_band(t), lo = t - h, hi = t + h, last = 0;
	u32 lo16 = (lo << 16) - (1 << 15), hi16 = (hi << 16) + (1 << 15);
	u32 y0 = r->yt[a];
	unsigned int n;

	memset(m, 0, sizeof(*m));
	m->first = -1;
	m->tfirst = -1;
	m->emin = UINT_MAX;
	for (n = a; n < b; n++) {
		if (m->first < 0 && r->y[n] >= lo && r->y[n] <= hi)
			m->first = n - a;
		if (m->tfirst < 0 && r->yt[n] >= (u32)lo << 16 &&
		    r->yt[n] <= (u32)hi << 16)
			m->tfirst = n - a;
		if (y0 < (u32)lo << 16 && r->yt[n] > (u32)hi << 16)
			m->over = max(m->over, r->yt[n] - ((u32)hi << 16));
		if (y0 > (u32)hi << 16 && r->yt[n] < (u32)lo << 16)
			m->over = max(m->over, ((u32)lo << 16) - r->yt[n]);
	}
	for (n = a + max(m->first, 0); n < b; n++) {
		if (m->first >= 0 && n >= a + m->first + VEO_TEST_SETTLE)
			break;
		m->emin = min(m->emin, r->eff[n]);
	}
	if (m->tfirst < 0)
		return;
	for (n = a + m->tfirst; n < b && n < a + m->tfirst + VEO_TEST_SETTLE;
	     n++) {
		if (r->yt[n] < lo16 || r->yt[n] > hi16)
			m->out++;
		if (!r->wdir[n])
			continue;
		if (last && r->wdir[n] != last)
			m->rev++;
		last = r->wdir[n];
	}
}

#define VEO_TEST_PW_RUNS	144	/* scenes per limit, direction and noise */

static int veo_test_cmp_int(const void *a, const void *b)
{
	return *(const int *)a - *(const int *)b;
}

/*
 * The bias step 0 -> -2 EV -> 0 EV over the measured range of responses
 * and beyond it, g 0.2 to 0.6, with and without the toe and the clipped
 * highlight area, at a latency of one to three frames, with no noise and
 * with +-2 levels on the statistic, with the 0 EV exposure at a quarter,
 * 60 % and 95 % of the class limit, at the 160x120 and 320x240 limits.
 *
 * The loop must reach the band within 18 frames at the 90th percentile
 * and 24 at most going down, 36 and 42 going up. It must overshoot by
 * at most 6 levels up to g 0.45 and 16 at 0.6 (17 with noise), and once
 * the luma is in the band, keep it there for 60 frames: without noise
 * with no reversal of the step, with noise without the noise-free luma
 * leaving the band. Scenes where -2 EV needs an exposure under 30 are
 * left out of the timing and settling limits: there one exposure unit
 * moves the luma by more than the band, which is what bias_hunt_bounded
 * covers. On every pass the exposure stays within the class limit and
 * the direction is 0 only in the band.
 */

static void veo_test_power_law(struct kunit *test)
{
	static const unsigned int g[] = { 200, 300, 450, 600 };
	static const unsigned int place[] = { 25, 60, 95 };
	static const unsigned int emax[] = {
		VEO_EXPOSURE_REG_MAX / 2, VEO_EXPOSURE_REG_MAX,
	};
	struct veo_test_run *r = kunit_kzalloc(test, sizeof(*r), GFP_KERNEL);
	int *frames = kunit_kcalloc(test, 8 * VEO_TEST_PW_RUNS, sizeof(int),
				    GFP_KERNEL);
	unsigned int count[8] = {};
	unsigned int i, k, d;

	KUNIT_ASSERT_NOT_NULL(test, r);
	KUNIT_ASSERT_NOT_NULL(test, frames);

	for (i = 0; i < 2 * 2 * VEO_TEST_PW_RUNS; i++) {
		unsigned int noise = (i % 2) * 2, ip = i / 2 % 3;
		unsigned int lat = i / 6 % 3 + 1, ig = i / 72 % 4;
		unsigned int ie = i / 288;
		struct veo_test_pw p = {
			.g = g[ig],
			.clip = i / 18 % 2 * 20,
			.toe = i / 36 % 2,
			.e128 = emax[ie] * place[ip] / 100,
		};

		veo_test_frames(test, &p, emax[ie], lat, noise,
				p.g + 31 * lat + place[ip] + 1, r);
		for (d = 0; d < 2; d++) {
			int t = d ? VEO_AE_TARGET_DEF : veo_ae_bias_target[0];
			u32 over_max = p.g <= 450 ? 6 : noise ? 17 : 16;
			struct veo_test_seg m;

			veo_test_seg(r, d ? VEO_TEST_UP_AT : VEO_TEST_DOWN_AT,
				     d ? VEO_TEST_FRAMES + 1 : VEO_TEST_UP_AT, t,
				     &m);
			if (m.emin < 30)
				continue;
			KUNIT_EXPECT_GE_MSG(test, m.first, 0,
					    "case %u: never in the band at T %d",
					    i, t);
			KUNIT_EXPECT_LE_MSG(test, m.first, d ? 42 : 24,
					    "case %u: %d frames to T %d",
					    i, m.first, t);
			KUNIT_EXPECT_LE_MSG(test, m.over, over_max << 16,
					    "case %u: %u/65536 past the band at T %d",
					    i, m.over, t);
			if (!noise)
				KUNIT_EXPECT_EQ_MSG(test, m.rev, 0,
						    "case %u: %u reversals in the band at T %d",
						    i, m.rev, t);
			KUNIT_EXPECT_EQ_MSG(test, m.out, 0,
					    "case %u: %u frames out of the band at T %d",
					    i, m.out, t);
			k = (ie * 2 + d) * 2 + noise / 2;
			if (m.first >= 0)
				frames[k * VEO_TEST_PW_RUNS + count[k]++] = m.first;
		}
	}

	for (k = 0; k < 8; k++) {
		int *f = &frames[k * VEO_TEST_PW_RUNS];

		if (!count[k])
			continue;
		sort(f, count[k], sizeof(*f), veo_test_cmp_int, NULL);
		KUNIT_EXPECT_LE_MSG(test, f[(count[k] - 1) * 9 / 10],
				    k & 2 ? 36 : 18,
				    "group %u: 90th percentile of %u runs",
				    k, count[k]);
	}
}

static struct kunit_case veo_ae_cases[] = {
	KUNIT_CASE(veo_test_closed_loop),
	KUNIT_CASE(veo_test_band_unchanged),
	KUNIT_CASE(veo_test_never_slower),
	KUNIT_CASE(veo_test_bias_tables),
	KUNIT_CASE(veo_test_bias_band_maps_out),
	KUNIT_CASE(veo_test_bias_closed_loop),
	KUNIT_CASE(veo_test_bias_hunt_bounded),
	KUNIT_CASE(veo_test_pinned_awb_gated),
	KUNIT_CASE(veo_test_power_law),
	{}
};

static struct kunit_suite veo_ae_suite = {
	.name = "veo-sdiocam-ae",
	.test_cases = veo_ae_cases,
};

kunit_test_suite(veo_ae_suite);
