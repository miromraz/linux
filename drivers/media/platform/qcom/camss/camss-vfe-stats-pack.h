/* SPDX-License-Identifier: GPL-2.0 */
/* Titan170 statistics grid registers: offset, number, size. */
#ifndef CAMSS_VFE_STATS_PACK_H
#define CAMSS_VFE_STATS_PACK_H

#include <linux/array_size.h>
#include <linux/bitops.h>
#include <linux/compiler_attributes.h>
#include <linux/math.h>
#include <linux/media-bus-format.h>
#include <linux/types.h>

/* Register order: RGN_OFFSET, RGN_NUM, RGN_SIZE; counts and sizes minus one. */
static inline void vfe_stats_pack_grid(u32 left, u32 top, u32 cols, u32 rows,
				       u32 width, u32 height, u32 val[3])
{
	val[0] = left | top << 16;
	val[1] = (cols - 1) | (rows - 1) << 16;
	val[2] = (width - 1) | (height - 1) << 16;
}

/*
 * The stock 3A profile follows the sensor's picture. Recorded in all modes
 * below, the main sensor's with one IFE. Every BG grid starts at 0,0 and its
 * cell is the picture divided by the grid, rounded down to even.
 */
static inline u32 vfe_stats_cell(u32 size, u32 cells)
{
	return size / cells & ~1U;
}

/*
 * What does not follow from the size of the picture, as recorded at 4624x3468,
 * 4624x2604, 4000x3000, 3264x2448 and 2576x1932. The other sizes have the
 * limits of their sensor's recorded ones.
 */
struct vfe_stock_stats {
	u16 width, height;
	u32 mbus_code;
	u16 hdr_be_high;	/* saturation limit of HDR-BE */
	/*
	 * BF and RS. Stock also measures RS with the smaller sensors, but
	 * nothing uses it, and they have no lens to focus with BF.
	 */
	bool af;
};

static const struct vfe_stock_stats vfe_stock_stats[] __maybe_unused = {
	/* main, S5KGW1P */
	{ 4624, 3468, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3f9d, true },
	{ 4624, 2604, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3f9d, true },
	{ 3328, 1872, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3f9d, true },
	{ 2000, 1128, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3f9d, true },
	/* ultra-wide, S5K3L6 */
	{ 4000, 3000, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3fff },
	{ 4000, 2256, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3fff },
	/* front, IMX616 */
	{ 3264, 2448, MEDIA_BUS_FMT_SRGGB10_1X10, 0x3fff },
	{ 3264, 1836, MEDIA_BUS_FMT_SRGGB10_1X10, 0x3fff },
	/* macro and depth, GC5035 */
	{ 2576, 1932, MEDIA_BUS_FMT_SGRBG10_1X10, 0x3fff },
};

static inline const struct vfe_stock_stats *
vfe_stock_stats_find(u32 width, u32 height, u32 mbus_code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe_stock_stats); i++)
		if (vfe_stock_stats[i].width == width &&
		    vfe_stock_stats[i].height == height &&
		    vfe_stock_stats[i].mbus_code == mbus_code)
			return &vfe_stock_stats[i];

	return NULL;
}

/*
 * BF (AF, BAF v2.3) profile of the stock main sensor, as CamX programmed it
 * from request 5 on (identical in five recordings and both picture heights),
 * bank 0. The registers that follow the picture are written on their own:
 * 0xb94 = width / 2 - 1 | (width / 4 - 1) << 16 (the filter halves the
 * width), 0xba4 = width / 2 - 1, 0xca8 = width - 128 | (height - 32) << 16.
 */
static const struct { u16 off; u32 val; } vfe_bf_stock[] __maybe_unused = {
	{ 0xae4, 0x00002212 },
	{ 0xae8, 0 }, { 0xaec, 0 }, { 0xaf0, 0 }, { 0xaf4, 0 },
	{ 0xaf8, 0 }, { 0xafc, 0 },
	{ 0xb00, 0x00000500 }, { 0xb04, 0xef8afb00 }, { 0xb08, 0xc9ff6f11 },
	{ 0xb0c, 0x00001076 }, { 0xb10, 0xcf5b5e89 },
	{ 0xb40, 0x00000500 }, { 0xb44, 0xef8afb00 }, { 0xb48, 0xc9ff6f11 },
	{ 0xb4c, 0x00030003 }, { 0xb50, 0x00000190 }, { 0xb54, 0 },
	{ 0xb58, 0x03081040 }, { 0xb5c, 0x0b247144 }, { 0xb60, 0x0000040d },
	{ 0xb78, 0x00000190 }, { 0xb7c, 0 },
	{ 0xb80, 0x03081040 }, { 0xb84, 0x0b247144 }, { 0xb88, 0x0000040d },
	{ 0xb8c, 0x00000010 }, { 0xb90, 0x00000010 },
	{ 0xb98, 0x30040000 }, { 0xb9c, 0 }, { 0xba0, 0 },
	{ 0xba8, 0 },
	{ 0xc9c, 0x00001076 }, { 0xca0, 0xcf5b5e89 },
	{ 0xca4, 0x00200080 },
};

/* 32-entry BF input gamma (value | delta << 14), stock tuning. */
static const u32 vfe_bf_gamma[32] __maybe_unused = {
	0x034f8000, 0x013a0d3e, 0x00eb1226, 0x00c355d2,
	0x00aa18df, 0x00981b87, 0x008b1de7, 0x0080a013,
	0x00782215, 0x0070e3f5, 0x006b25b8, 0x0065e764,
	0x006128fb, 0x005d6a7f, 0x0059abf4, 0x0056ad5a,
	0x0053aeb4, 0x00513002, 0x004e7146, 0x004c727f,
	0x004a73b0, 0x004874d9, 0x0046b5fa, 0x00453714,
	0x00437828, 0x0041f935, 0x0040ba3c, 0x003f7b3e,
	0x003e3c3b, 0x003cfd33, 0x003bfe26, 0x07ffff15,
};

#define VFE_BF_WIDTH		4624
#define VFE_BF_HEIGHT		3468
#define VFE_3A_HEIGHT_16_9	2604
#define VFE_BF_GRID		5
#define VFE_BF_REGIONS		(VFE_BF_GRID * VFE_BF_GRID)
/* tag entry, regions, end entry */
#define VFE_BF_ROI_ENTRIES	(VFE_BF_REGIONS + 2)

/*
 * ROI index LUT entry: id 54..62, left 41..53, top 27..40, width 14..25,
 * height 0..12; width and height minus one. Region id is row * 5 + column.
 */
static inline u64 vfe_stats_pack_bf_window(unsigned int region, u32 left,
					    u32 top, u32 width, u32 height)
{
	return (u64)region << 54 | (u64)left << 41 | (u64)top << 27 |
	       (u64)(width - 1) << 14 | (height - 1);
}

/*
 * A window inside the largest picture, 4624x3468, that the LUT fields can
 * hold: even left and width, as stock rounds them.
 */
static inline bool vfe_stats_bf_window_valid(u32 left, u32 top, u32 width,
					     u32 height)
{
	return !(left & 1) && !(width & 1) && width >= 2 && width <= 4096 &&
	       height >= 2 && left + width <= VFE_BF_WIDTH &&
	       top + height <= VFE_BF_HEIGHT;
}

/* A packed window lies inside the picture of this stream */
static inline bool vfe_stats_bf_window_inside(u64 roi, u32 width, u32 height)
{
	return (roi >> 41 & 0x1fff) + (roi >> 14 & 0xfff) < width &&
	       (roi >> 27 & 0x3fff) + (roi & 0x1fff) < height;
}

/*
 * The stock 5x5 windows, recorded at 4624x3468 and 4624x2604. Another picture
 * gets the same share of it, until the client sends the windows of its own.
 */
static inline u64 vfe_stats_pack_bf_roi(unsigned int region, u32 pic_width,
					u32 pic_height)
{
	static const u16 left[VFE_BF_GRID] = { 1618, 1894, 2172, 2448, 2726 };
	static const u16 top[2][VFE_BF_GRID] = {
		{ 1214, 1424, 1636, 1846, 2058 },
		{ 912, 1070, 1230, 1388, 1548 },
	};
	bool wide = pic_height * 3 < pic_width * 2;
	u32 from = wide ? VFE_3A_HEIGHT_16_9 : VFE_BF_HEIGHT;

	return vfe_stats_pack_bf_window(region,
					left[region % VFE_BF_GRID] * pic_width / VFE_BF_WIDTH & ~1U,
					top[wide][region / VFE_BF_GRID] * pic_height / from,
					276 * pic_width / VFE_BF_WIDTH & ~1U,
					(wide ? 158 : 210) * pic_height / from);
}

/* The registers of camss_params_bf.filter[] and .threshold[], in order */
static const u16 vfe_bf_param_regs[] __maybe_unused = {
	0xb00, 0xb04, 0xb08, 0xb0c, 0xb10, 0xb40, 0xb44, 0xb48, 0xc9c, 0xca0,
	0xb50, 0xb78,
};

/* 0xae4 selects DMI bank 1 of the gamma and ROI LUTs with these bits */
#define VFE_BF_CFG		0x00002212
#define VFE_BF_CFG_BANK1	0x00010004

/*
 * RS (row sums) for one IFE: 16 columns, 289 pixels each at 4624, the grid
 * stock's init packet programs across its two IFEs (9 + 7 columns). In steady
 * state stock measures columns 0..3 and 8..11 of it, with one IFE columns
 * 0..7. Rows as in CamX: the region height that needs at most 1024 of them, so
 * 867 rows of 4 lines at 4624x3468, 868 of 3 at 4624x2604 and 936 of 2 at
 * 3328x1872.
 */
#define VFE_RS_COLS		16

static inline u32 vfe_stats_rs_region_height(u32 pic_height)
{
	return DIV_ROUND_UP(pic_height, 1024);
}

static inline u32 vfe_stats_rs_rows(u32 pic_height)
{
	return pic_height / vfe_stats_rs_region_height(pic_height);
}

/*
 * STATS_CFG of the stock profile: nonuniform BHIST and the shared colour path,
 * and from bit 9 the right shift of a row sum, by the pixels of its region.
 */
static inline u32 vfe_stats_3a_cfg(u32 pic_width, u32 pic_height)
{
	u32 pixels = pic_width / VFE_RS_COLS * vfe_stats_rs_region_height(pic_height);

	return 0x148 | (fls(pixels) - 4) << 9;
}

#endif
