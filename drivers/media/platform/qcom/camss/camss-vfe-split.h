/* SPDX-License-Identifier: GPL-2.0 */
/*
 * One picture made by two Titan 170 IFEs: what each of them programs.
 *
 * As the stock HAL's striping library does it. The CSID of each half crops
 * the sensor's columns once for the whole stream, with an overlap in the
 * middle; both halves are programmed for the whole picture and start their
 * scalers, meshes and grids at their own first column. Zoom moves the scalers
 * and the crops behind them only. Compared with that library, run in an
 * emulator, and with recorded registers of both halves.
 */
#ifndef CAMSS_VFE_SPLIT_H
#define CAMSS_VFE_SPLIT_H

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>

enum vfe_half_side {
	VFE_WHOLE,	/* one IFE */
	VFE_LEFT,	/* the PIX line's own IFE */
	VFE_RIGHT,	/* the borrowed one */
};

/* An IFE's part of the picture; all zero for the whole of it */
struct vfe_half {
	enum vfe_half_side side;
	u16 left_last;		/* last sensor column of the left half */
	u16 right_first;	/* first one of the right half */
};

/*
 * The crops by sensor and output width, the results of the stock library.
 * They hold for a window in the middle of the picture, at every zoom.
 */
struct vfe_split {
	u16 width, out;
	u16 left_last, right_first;
};

/* One IFE never makes it with this width, see vfe_pix_split() */
#define VFE_SPLIT_ALWAYS	3328

static const struct vfe_split vfe_splits[] __maybe_unused = {
	/* main, 60 fps */
	{ 3328, 1280, 1987, 1332 },
	{ 3328, 1440, 2087, 1384 },
	{ 3328, 1920, 2071, 1384 },
	/* front, 120 fps */
	{ 3264, 1280, 1955, 1300 },
	/* main, 240 fps */
	{ 2000, 1280, 1323, 660 },
	{ 2000, 1440, 1383, 708 },
	{ 2000, 1920, 1371, 708 },
	/* main, whole field: recorded, one IFE is enough at 30 fps */
	{ 4624, 1280, 2635, 1972 },
	{ 4624, 1440, 2775, 2028 },
	{ 4624, 1920, 2751, 2028 },
};

static inline const struct vfe_split *vfe_split_find(u32 width, u32 out)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe_splits); i++)
		if (vfe_splits[i].width == width && vfe_splits[i].out == out)
			return &vfe_splits[i];

	return NULL;
}

/* First and last of the @w sensor columns that this IFE gets */
static inline u32 vfe_half_first(const struct vfe_half *h)
{
	return h->side == VFE_RIGHT ? h->right_first : 0;
}

static inline u32 vfe_half_last(const struct vfe_half *h, u32 w)
{
	return h->side == VFE_LEFT ? h->left_last : w - 1;
}

static inline u32 vfe_half_width(const struct vfe_half *h, u32 w)
{
	return vfe_half_last(h, w) - vfe_half_first(h) + 1;
}

/* First column of the picture, scaled to @sw, that the right half makes */
static inline u32 vfe_half_origin(const struct vfe_half *h, u32 w, u32 sw)
{
	return h->side == VFE_RIGHT ?
	       ALIGN(DIV_ROUND_UP(h->right_first * sw, w), 2) : 0;
}

/*
 * The scaled width and the first column of its window for @cw of the @w
 * sensor columns, from the middle of the picture, on @ow columns.
 */
static inline void vfe_split_place(u32 w, u32 cw, u32 ow, u32 *sw, u32 *x)
{
	*sw = min((w * ow / cw + 1) & ~1U, w);
	*x = min((w - cw) / 2 * ow / cw, *sw - ow) & ~1U;
}

/*
 * Horizontal start of an MN scaler from @w to @sw columns, @org the first of
 * them (even in luma). @ratio is its step in 2^-@shift. @count and @phase
 * are the distance from the first output to the next input column. @pad skips
 * the inputs before the one on its left, or that one too if the output is
 * less than an eighth, one filter phase, from the next; it also holds the
 * last input column.
 */
static inline void vfe_half_scale(const struct vfe_half *h, u32 w, u32 sw,
				  u32 org, u32 last, u32 ratio, u32 shift,
				  u32 *count, u32 *phase, u32 *pad)
{
	u32 next = DIV_ROUND_UP(org * w, sw);

	*count = next * sw - org * w;
	*phase = ((u64)next << shift) - (u64)org * ratio;
	*pad = h->side == VFE_WHOLE ? w - 1 :
	       BIT(31) | ((org * w * 8 / sw + 1) / 8 - vfe_half_first(h)) << 16 | last;
}

/* The luma columns the left half can make for a picture scaled to @sw */
static inline u32 vfe_half_avail(const struct vfe_half *h, u32 w, u32 sw)
{
	return ((h->left_last + 1) * sw / w) & ~1U;
}

/* Last input column of the scaler from @w to @sw columns */
static inline u32 vfe_half_scale_last(const struct vfe_half *h, u32 w, u32 sw)
{
	if (h->side == VFE_LEFT)
		return min(vfe_half_avail(h, w, sw) * w / sw, (u32)h->left_last);

	return vfe_half_width(h, w) - 1;
}

/* A range of columns, or none */
struct vfe_cols {
	u32 first, len;
};

/*
 * Output columns of a half. The picture is cut in its middle, the DS4 and DS16
 * ones on a tile of 8 columns. The crops before their 4:1 filters keep the
 * filter's groups of 4 in step with the start of the picture, and the overlap
 * the filter needs in the left half.
 */
struct vfe_half_out {
	struct vfe_cols full;		/* of the scaler's columns */
	struct vfe_cols ds_in[2];	/* of the scaler's, then of DS4's */
	struct vfe_cols ds[2];		/* of the 4:1 filter's */
	u32 at[3];			/* first column in the picture, DS4, DS16 */
};

static inline void vfe_half_output(const struct vfe_half *h, u32 w, u32 sw,
				   u32 x, u32 ow, struct vfe_half_out *o)
{
	u32 org = vfe_half_origin(h, w, sw);
	u32 ds4 = ow / 4, ds16 = DIV_ROUND_UP(ow, 16);
	u32 cut4 = ALIGN(ow / 8, 8), cut16 = ALIGN(DIV_ROUND_UP(cut4, 4), 8);
	u32 skip, first4, first16;

	*o = (struct vfe_half_out) {
		.full = { x, ow },
		.ds_in = { { x, ow }, { 0, ds4 } },
		.ds = { { 0, ds4 }, { 0, ds16 } },
	};
	if (h->side == VFE_LEFT) {
		o->full.len = ow / 2;
		o->ds_in[0].len = vfe_half_avail(h, w, sw) - x;
		o->ds_in[1].len = DIV_ROUND_UP(o->ds_in[0].len, 8) * 2;
		o->ds[0].len = cut4;
		o->ds[1].len = cut16;
	} else if (h->side == VFE_RIGHT) {
		o->at[0] = ow / 2;
		o->at[1] = cut4;
		o->at[2] = cut16;
		o->full = (struct vfe_cols) { x + ow / 2 - org, ow / 2 };
		/* the first group of 4 and tile of 8 that is complete */
		skip = org > x ? ALIGN(org - x, 8) : 0;
		first4 = skip / 4;
		first16 = ALIGN(first4, 8) / 4;
		o->ds_in[0] = (struct vfe_cols) { skip + x - org, ow - skip };
		o->ds_in[1] = (struct vfe_cols) { ALIGN(first4, 8) - first4,
						  ds4 - ALIGN(first4, 8) };
		o->ds[0] = (struct vfe_cols) { cut4 - first4, ds4 - cut4 };
		o->ds[1] = (struct vfe_cols) { cut16 - first16, ds16 - cut16 };
	}
}

/*
 * Columns of a statistics grid: @cells of them, @cell pixels wide before the
 * hardware's rounding to even, measured from the half's column @first on. The
 * left half has those that end @margin pixels before its last column.
 */
#define VFE_SPLIT_MARGIN_BG	30
#define VFE_SPLIT_MARGIN_RS	33

static inline u32 vfe_half_left_cells(const struct vfe_half *h, u32 cell,
				      u32 margin)
{
	return (h->left_last + 1 - margin) / cell;
}

static inline void vfe_half_grid(const struct vfe_half *h, u32 cell, u32 margin,
				 u32 *first, u32 *cells)
{
	u32 left = vfe_half_left_cells(h, cell, margin);

	if (h->side == VFE_LEFT) {
		*cells = left;
	} else if (h->side == VFE_RIGHT) {
		*first = (left * cell - h->right_first) & ~1U;
		*cells -= left;
	}
}

/* A histogram counts no column twice: the overlap is the left half's */
static inline struct vfe_cols vfe_half_hist(const struct vfe_half *h, u32 w)
{
	if (h->side == VFE_RIGHT)
		return (struct vfe_cols) { h->left_last + 1 - h->right_first,
					   w - h->left_last - 1 };

	return (struct vfe_cols) { 0, vfe_half_last(h, w) + 1 };
}

/*
 * A focus window belongs to the half that has its centre; every recording
 * agrees, the rule itself is inferred. False if it leaves that half.
 */
static inline bool vfe_half_window(const struct vfe_half *h, u32 w, u32 left,
				   u32 width, bool *right)
{
	*right = left + width / 2 > w / 2;
	if (h->side == VFE_WHOLE)
		return true;

	return *right ? left >= h->right_first : left + width - 1 <= h->left_last;
}

/*
 * Shading start words 0x6d8 and 0x6dc: the mesh of the whole picture, entered
 * at the half's first Bayer cell. @block and @sub are the widths of a mesh
 * cell and of its subgrid.
 */
static inline void vfe_half_mesh(const struct vfe_half *h, u32 block, u32 sub,
				 u32 *grid, u32 *start)
{
	u32 pos = (*start >> 24 & 7) * sub + (*start & 0x7ff) +
		  vfe_half_first(h) / 2;

	if (h->side == VFE_WHOLE)
		return;
	*grid = (*grid & ~0x3fU) | pos / block;
	*start = (*start & ~0x070007ffU) | (pos % block / sub) << 24 |
		 pos % block % sub;
}

#endif
