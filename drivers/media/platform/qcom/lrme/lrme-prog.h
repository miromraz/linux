/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_LRME_PROG_H
#define QCOM_LRME_PROG_H

#include <linux/types.h>

/* The one geometry there is a stock program for: DS4 of 1440x1080. */
#define LRME_WIDTH		360
#define LRME_HEIGHT		270
#define LRME_IN_STRIDE		1536
#define LRME_IN_ROWS		136	/* one PD10 row holds two image lines */
#define LRME_IN_SIZE		(LRME_IN_STRIDE * LRME_IN_ROWS)
#define LRME_MV_COLS		30
#define LRME_MV_ROWS		34
#define LRME_MV_STRIDE		(LRME_MV_COLS * 6)
#define LRME_MV_SIZE		(LRME_MV_STRIDE * LRME_MV_ROWS)

#define LRME_PROG_LEN		41

struct lrme_reg {
	u32 off;
	u32 val;
};

void lrme_prog_build(struct lrme_reg prog[LRME_PROG_LEN], u32 tar, u32 ref,
		     u32 vectors);

#endif
