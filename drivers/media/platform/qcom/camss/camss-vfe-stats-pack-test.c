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

/*
 * STATS_CFG, the HDR-BE limit and the size words of the 64x48 and 32x24 grids
 * of the recorded modes. The main and the macro sensor ran on one IFE, the
 * other two have the same words in both of stock's halves.
 */
static void stats_stock_profiles(struct kunit *test)
{
	static const struct {
		u16 width, height;
		u32 code, cfg, high, size, tl_size;
	} rec[] = {
		{ 4624, 3468, MEDIA_BUS_FMT_SGRBG10_1X10, 0xf48, 0x3f9d, 0x00470047, 0x008f008f },
		{ 4624, 2604, MEDIA_BUS_FMT_SGRBG10_1X10, 0xd48, 0x3f9d, 0x00350047, 0x006b008f },
		{ 4000, 3000, MEDIA_BUS_FMT_SGRBG10_1X10, 0xd48, 0x3fff, 0x003d003d, 0x007b007b },
		{ 3264, 2448, MEDIA_BUS_FMT_SRGGB10_1X10, 0xd48, 0x3fff, 0x00310031, 0x00650065 },
		{ 2576, 1932, MEDIA_BUS_FMT_SGRBG10_1X10, 0xb48, 0x3fff, 0x00270027, 0x004f004f },
	};
	const struct vfe_stock_stats *p;
	unsigned int i;
	u32 val[3];

	for (i = 0; i < ARRAY_SIZE(rec); i++) {
		u32 w = rec[i].width, h = rec[i].height;

		p = vfe_stock_stats_find(w, h, rec[i].code);
		KUNIT_ASSERT_NOT_NULL(test, p);
		KUNIT_EXPECT_EQ(test, p->hdr_be_high, rec[i].high);
		KUNIT_EXPECT_EQ(test, p->af, w == 4624);
		KUNIT_EXPECT_EQ(test, vfe_stats_3a_cfg(w, h), rec[i].cfg);
		vfe_stats_pack_grid(0, 0, 64, 48, vfe_stats_cell(w, 64),
				    vfe_stats_cell(h, 48), val);
		KUNIT_EXPECT_EQ(test, val[2], rec[i].size);
		vfe_stats_pack_grid(0, 0, 32, 24, vfe_stats_cell(w, 32),
				    vfe_stats_cell(h, 24), val);
		KUNIT_EXPECT_EQ(test, val[2], rec[i].tl_size);
	}
	KUNIT_EXPECT_NULL(test, vfe_stock_stats_find(4624, 3468, MEDIA_BUS_FMT_SRGGB10_1X10));
	KUNIT_EXPECT_NULL(test, vfe_stock_stats_find(2304, 1728, MEDIA_BUS_FMT_SGRBG10_1X10));
}

/*
 * A size that was not recorded has the limits of its sensor's recorded one, and
 * the video of the main sensor its share of the focus windows.
 */
static void stats_sizes_not_recorded(struct kunit *test)
{
	static const struct { u16 width, height, recorded; u32 code; } sizes[] = {
		{ 3328, 1872, 4624, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 2000, 1128, 4624, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 4000, 2256, 4000, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 3264, 1836, 3264, MEDIA_BUS_FMT_SRGGB10_1X10 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sizes); i++) {
		const struct vfe_stock_stats *s =
			vfe_stock_stats_find(sizes[i].width, sizes[i].height, sizes[i].code);
		const struct vfe_stock_stats *old =
			vfe_stock_stats_find(sizes[i].recorded, sizes[i].recorded * 3 / 4,
					     sizes[i].code);

		KUNIT_ASSERT_NOT_NULL(test, s);
		KUNIT_ASSERT_NOT_NULL(test, old);
		KUNIT_EXPECT_EQ(test, s->hdr_be_high, old->hdr_be_high);
		KUNIT_EXPECT_EQ(test, s->af, old->af);
	}
	KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_roi(12, 3328, 1872),
			vfe_stats_pack_bf_window(12, 1562, 884, 198, 113));
	KUNIT_EXPECT_EQ(test, vfe_stats_rs_rows(1872), 936);
	KUNIT_EXPECT_EQ(test, vfe_stats_rs_region_height(1872), 2);
	KUNIT_EXPECT_EQ(test, vfe_stats_3a_cfg(3328, 1872), 0xb48);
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
		KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_roi(i, 4624, 3468), full[i]);
		KUNIT_EXPECT_EQ(test, vfe_stats_pack_bf_roi(i, 4624, 2604), wide[i]);
		KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_inside(wide[i], 4624, 2604));
		KUNIT_EXPECT_TRUE(test, vfe_stats_bf_window_inside(
				vfe_stats_pack_bf_roi(i, 3328, 1872), 3328, 1872));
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
	KUNIT_CASE(stats_stock_profiles),
	KUNIT_CASE(stats_sizes_not_recorded),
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
