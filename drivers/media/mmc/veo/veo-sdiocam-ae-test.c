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
 * must agree.
 */

#include <kunit/test.h>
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

enum veo_test_plant {
	VEO_PLANT_PROP,		/* y = 128 e / es */
	VEO_PLANT_PEDESTAL,	/* y = 16 + 112 e / es */
	VEO_PLANT_SQUARE,	/* y = 128 (e / es)^2 */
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
		int dir = 0;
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
			e = veo_ae_exposure(e, s->emax, y, &dir);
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
				int dn = d, dr = d;

				KUNIT_ASSERT_EQ(test,
						veo_ae_exposure(e, VEO_EXPOSURE_MAX, y, &dn),
						veo_test_factory(e, VEO_EXPOSURE_MAX, y, &dr));
				KUNIT_ASSERT_EQ(test, dn, dr);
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
				int dn = d, dr = d;

				KUNIT_ASSERT_EQ_MSG(test,
						    veo_ae_exposure(e, VEO_TEST_EMAX_HALF, y, &dn),
						    veo_test_factory(e, VEO_TEST_EMAX_HALF, y, &dr),
						    "e %u y %d dir %d", e, y, d);
				KUNIT_ASSERT_EQ(test, dn, dr);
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
					int dn = d, dr = d;
					unsigned int n, r;

					n = veo_ae_exposure(e, emax[i], y, &dn);
					r = veo_test_factory(e, emax[i], y, &dr);
					KUNIT_ASSERT_EQ(test, dn, dr);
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

static struct kunit_case veo_ae_cases[] = {
	KUNIT_CASE(veo_test_closed_loop),
	KUNIT_CASE(veo_test_band_unchanged),
	KUNIT_CASE(veo_test_near_unchanged),
	KUNIT_CASE(veo_test_never_slower),
	{}
};

static struct kunit_suite veo_ae_suite = {
	.name = "veo-sdiocam-ae",
	.test_cases = veo_ae_cases,
};

kunit_test_suite(veo_ae_suite);
