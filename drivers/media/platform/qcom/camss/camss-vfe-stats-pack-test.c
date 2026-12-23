// SPDX-License-Identifier: GPL-2.0
/* Grid register packing against the stock main-sensor 4624x3468 captures. */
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

/*
 * The stock ROI LUT entries of all 25 regions (identical in three recordings).
 * Right-IFE entries count "left" from that IFE's first pixel, 2028.
 */
static void stats_bf_roi_stock(struct kunit *test)
{
	static const struct { u64 word; bool right; } stock[VFE_BF_REGIONS] = {
		{ 0x000ca825f044c0d1ULL, 0 },
		{ 0x004ed025f044c0d1ULL, 0 },
		{ 0x0090f825f044c0d1ULL, 0 },
		{ 0x00c34825f044c0d1ULL, 1 },
		{ 0x01057825f044c0d1ULL, 1 },
		{ 0x014ca82c8044c0d1ULL, 0 },
		{ 0x018ed02c8044c0d1ULL, 0 },
		{ 0x01d0f82c8044c0d1ULL, 0 },
		{ 0x0203482c8044c0d1ULL, 1 },
		{ 0x0245782c8044c0d1ULL, 1 },
		{ 0x028ca8332044c0d1ULL, 0 },
		{ 0x02ced0332044c0d1ULL, 0 },
		{ 0x0310f8332044c0d1ULL, 0 },
		{ 0x034348332044c0d1ULL, 1 },
		{ 0x038578332044c0d1ULL, 1 },
		{ 0x03cca839b044c0d1ULL, 0 },
		{ 0x040ed039b044c0d1ULL, 0 },
		{ 0x0450f839b044c0d1ULL, 0 },
		{ 0x04834839b044c0d1ULL, 1 },
		{ 0x04c57839b044c0d1ULL, 1 },
		{ 0x050ca8405044c0d1ULL, 0 },
		{ 0x054ed0405044c0d1ULL, 0 },
		{ 0x0590f8405044c0d1ULL, 0 },
		{ 0x05c348405044c0d1ULL, 1 },
		{ 0x060578405044c0d1ULL, 1 },
	};
	unsigned int i;

	for (i = 0; i < VFE_BF_REGIONS; i++)
		KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_roi(i),
				stock[i].word + (stock[i].right ? 2028ULL << 41 : 0));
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
	{}
};

static struct kunit_suite stats_pack_suite = {
	.name = "camss-vfe-stats-pack",
	.test_cases = stats_pack_cases,
};
kunit_test_suite(stats_pack_suite);

MODULE_DESCRIPTION("KUnit tests for Titan170 statistics register packing");
MODULE_LICENSE("GPL");
