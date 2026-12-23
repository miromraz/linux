/* SPDX-License-Identifier: GPL-2.0 */
/* Titan170 IFE PIX words that are not per-frame parameters (KUnit-tested). */
#ifndef CAMSS_VFE_IFE_PACK_H
#define CAMSS_VFE_IFE_PACK_H

#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/types.h>

/*
 * Scale isotropically, then centre-crop: the MNDS output (@sw, @sh) covers
 * the @ow x @oh window, whose even origin in it is (@x, @y).
 */
static inline void vfe_pix_scaled(u32 iw, u32 ih, u32 ow, u32 oh,
				  u32 *sw, u32 *sh, u32 *x, u32 *y)
{
	*sw = ow;
	*sh = oh;
	if ((u64)iw * oh > (u64)ow * ih)
		*sw = (DIV_ROUND_CLOSEST(iw * oh, ih) + 1) & ~1u;
	else
		*sh = (DIV_ROUND_CLOSEST(ih * ow, iw) + 1) & ~1u;
	*sw = min(*sw, iw);
	*sh = min(*sh, ih);
	*x = ((*sw - ow) / 2) & ~1u;
	*y = ((*sh - oh) / 2) & ~1u;
}

/* Crop window register: first and last, inclusive */
static inline u32 vfe_pix_crop(u32 first, u32 len)
{
	return first << 16 | (first + len - 1);
}

/* CC13 coefficient: stock mirrors it into both halves */
static inline u32 vfe_pix_ccm_word(u16 c)
{
	return c | (u32)c << 16;
}

/*
 * CST12 of the stock tuning (cst12_ife): Q10, input channel order G, B, R,
 * rows Y, Cb, Cr. Four registers per row from 0xf30: c0 | c1 << 16, c2,
 * offset << 16, clamp max << 16.
 */
static inline void vfe_pix_cst_words(unsigned int row, u32 words[4])
{
	static const s16 cst[3][3] = {
		{  601,  117,  306 },
		{ -338,  510, -172 },
		{ -427,  -83,  510 },
	};

	words[0] = (cst[row][0] & 0x1fff) | (u32)(cst[row][1] & 0x1fff) << 16;
	words[1] = cst[row][2] & 0x1fff;
	words[2] = (row ? 512 : 0) << 16;
	words[3] = 1023u << 16;
}

#endif
