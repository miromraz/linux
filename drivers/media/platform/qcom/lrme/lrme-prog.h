/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_LRME_PROG_H
#define QCOM_LRME_PROG_H

#include <linux/align.h>
#include <linux/math.h>
#include <linux/types.h>

#include <linux/qcom-lrme.h>

/*
 * There are stock programs for 360x270 (DS4 of a 1440x1080 stream) and 150x86
 * (DS16 of 2400x1352). The larger one is the default and the limit.
 */
#define LRME_MAX_WIDTH		360
#define LRME_MAX_HEIGHT		270
#define LRME_MIN_WIDTH		96
#define LRME_MIN_HEIGHT		64
#define LRME_STEP_X		12
#define LRME_STEP_Y		8

#define LRME_PROG_LEN		41

struct lrme_reg {
	u32 off;
	u32 val;
};

struct lrme_size {
	u32 width;
	u32 height;
};

/*
 * A PD10 row holds two image lines in four bytes for each column. The IFE
 * writes DS4 and DS16 with this stride and number of rows.
 */
static inline u32 lrme_in_stride(const struct lrme_size *size)
{
	return roundup(size->width * 4, 192);
}

static inline u32 lrme_in_rows(const struct lrme_size *size)
{
	return ALIGN(size->height / 2, 4);
}

static inline u32 lrme_mv_cols(const struct lrme_size *size)
{
	return DIV_ROUND_UP(size->width, LRME_STEP_X);
}

static inline u32 lrme_mv_rows(const struct lrme_size *size)
{
	return DIV_ROUND_UP(size->height, LRME_STEP_Y);
}

static inline u32 lrme_mv_size(const struct lrme_size *size)
{
	return lrme_mv_cols(size) * lrme_mv_rows(size) *
	       sizeof(struct qcom_lrme_vector);
}

void lrme_prog_build(struct lrme_reg prog[LRME_PROG_LEN],
		     const struct lrme_size *size, u32 tar, u32 ref, u32 vectors);

#endif
