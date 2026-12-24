// SPDX-License-Identifier: GPL-2.0
/* Grid register packing against the stock main-sensor captures. */
#include <kunit/test.h>

#include "camss-vfe-stats-pack.h"

static void stats_grid_stock(struct kunit *test)
{
	u32 val[3];

	/* HDR-BE and AWB-BG: stock splits 38 + 26 columns over two IFEs. */
	vfe_stats_pack_grid(0, 0, 64, 48, 72, 72, val);
	KUNIT_EXPECT_EQ(test, val[0], 0);
	KUNIT_EXPECT_EQ(test, val[1], 0x002f003f);
	KUNIT_EXPECT_EQ(test, val[2], 0x00470047);

	/* Tintless BG. */
	vfe_stats_pack_grid(0, 0, 32, 24, 144, 144, val);
	KUNIT_EXPECT_EQ(test, val[1], 0x0017001f);
	KUNIT_EXPECT_EQ(test, val[2], 0x008f008f);

	/* Mainline 2000x1128 AWB-BG: offsets land in the right halves. */
	vfe_stats_pack_grid(40, 36, 64, 48, 30, 22, val);
	KUNIT_EXPECT_EQ(test, val[0], 0x00240028);
	KUNIT_EXPECT_EQ(test, val[2], 0x0015001d);
}

/* The stock ROI LUT entries of all 25 regions, recorded with one IFE in both modes. */
static void stats_bf_roi_stock(struct kunit *test)
{
	static const u64 full[VFE_BF_REGIONS] = {
		0x000ca425f044c0d1ULL, 0x004ecc25f044c0d1ULL, 0x0090f825f044c0d1ULL,
		0x00d32025f044c0d1ULL, 0x01154c25f044c0d1ULL, 0x014ca42c8044c0d1ULL,
		0x018ecc2c8044c0d1ULL, 0x01d0f82c8044c0d1ULL, 0x0213202c8044c0d1ULL,
		0x02554c2c8044c0d1ULL, 0x028ca4332044c0d1ULL, 0x02cecc332044c0d1ULL,
		0x0310f8332044c0d1ULL, 0x035320332044c0d1ULL, 0x03954c332044c0d1ULL,
		0x03cca439b044c0d1ULL, 0x040ecc39b044c0d1ULL, 0x0450f839b044c0d1ULL,
		0x04932039b044c0d1ULL, 0x04d54c39b044c0d1ULL, 0x050ca4405044c0d1ULL,
		0x054ecc405044c0d1ULL, 0x0590f8405044c0d1ULL, 0x05d320405044c0d1ULL,
		0x06154c405044c0d1ULL,
	}, wide[VFE_BF_REGIONS] = {
		0x000ca41c8044c09dULL, 0x004ecc1c8044c09dULL, 0x0090f81c8044c09dULL,
		0x00d3201c8044c09dULL, 0x01154c1c8044c09dULL, 0x014ca4217044c09dULL,
		0x018ecc217044c09dULL, 0x01d0f8217044c09dULL, 0x021320217044c09dULL,
		0x02554c217044c09dULL, 0x028ca4267044c09dULL, 0x02cecc267044c09dULL,
		0x0310f8267044c09dULL, 0x035320267044c09dULL, 0x03954c267044c09dULL,
		0x03cca42b6044c09dULL, 0x040ecc2b6044c09dULL, 0x0450f82b6044c09dULL,
		0x0493202b6044c09dULL, 0x04d54c2b6044c09dULL, 0x050ca4306044c09dULL,
		0x054ecc306044c09dULL, 0x0590f8306044c09dULL, 0x05d320306044c09dULL,
		0x06154c306044c09dULL,
	};
	unsigned int i;

	for (i = 0; i < VFE_BF_REGIONS; i++) {
		KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_roi(i, 3468), full[i]);
		KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_roi(i, 2604), wide[i]);
		KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_inside(wide[i], 4624, 2604));
	}
}

/* Windows are held against the picture of the stream, to the pixel */
static void stats_bf_window_inside(struct kunit *test)
{
	KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_inside(
			vfe_stats_pack_bf_window(24, 4348, 3258, 276, 210), 4624, 3468));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_inside(
			vfe_stats_pack_bf_window(24, 4348, 3258, 276, 210), 4624, 2604));
	KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_inside(
			vfe_stats_pack_bf_window(24, 4348, 2394, 276, 210), 4624, 2604));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_inside(
			vfe_stats_pack_bf_window(24, 4348, 2395, 276, 210), 4624, 2604));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_inside(
			vfe_stats_pack_bf_window(24, 4350, 0, 276, 210), 4624, 2604));
}

/* The stock startup window 0 and the bounds of per-frame windows */
static void stats_bf_window(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_window(0, 1852, 1388, 184, 140),
			1852ULL << 41 | 1388ULL << 27 | 183ULL << 14 | 139);
	KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_valid(1852, 1388, 184, 140));
	KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_valid(4348, 3258, 276, 210));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(4350, 0, 276, 210));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(0, 3260, 276, 210));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(1, 0, 276, 210));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(0, 0, 275, 210));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(0, 0, 0, 210));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(0, 0, 276, 1));
	KUNIT_EXPECT_FALSE(test, vfe_stats_bf_window_valid(0, 0, 4098, 210));
}

static struct kunit_case stats_pack_cases[] = {
	KUNIT_CASE(stats_grid_stock),
	KUNIT_CASE(stats_bf_roi_stock),
	KUNIT_CASE(stats_bf_window),
	KUNIT_CASE(stats_bf_window_inside),
	{}
};

static struct kunit_suite stats_pack_suite = {
	.name = "camss-vfe-stats-pack",
	.test_cases = stats_pack_cases,
};
kunit_test_suite(stats_pack_suite);

MODULE_DESCRIPTION("KUnit tests for Titan170 statistics register packing");
MODULE_LICENSE("GPL");
