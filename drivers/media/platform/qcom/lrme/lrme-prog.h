/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_LRME_PROG_H
#define QCOM_LRME_PROG_H

#include <linux/math.h>
#include <linux/types.h>

/* The image size: what stock's LRME node accepts, and the captured one. */
#define LRME_MIN_WIDTH		36
#define LRME_MIN_HEIGHT		24
#define LRME_MAX_WIDTH		360
#define LRME_MAX_HEIGHT		540
#define LRME_DEF_WIDTH		360
#define LRME_DEF_HEIGHT		270

/* PD10 is 8 bytes per 2x2 pixels, so one row in memory holds two image lines. */
static inline u32 lrme_in_stride(u32 width)
{
	return roundup(width * 4, 192);
}

static inline u32 lrme_in_size(u32 width, u32 height)
{
	return lrme_in_stride(width) * round_up(height / 2, 4);
}

/* One vector of 6 bytes per 12x8 pixels. */
static inline u32 lrme_mv_cols(u32 width)
{
	return DIV_ROUND_UP(width, 12);
}

static inline u32 lrme_mv_rows(u32 height)
{
	return DIV_ROUND_UP(height, 8);
}

static inline u32 lrme_mv_size(u32 width, u32 height)
{
	return lrme_mv_cols(width) * lrme_mv_rows(height) * 6;
}

#define LRME_PROG_LEN		41

struct lrme_reg {
	u32 off;
	u32 val;
};

void lrme_prog_build(struct lrme_reg prog[LRME_PROG_LEN], u32 width, u32 height,
		     u32 tar, u32 ref, u32 vectors);

#endif
