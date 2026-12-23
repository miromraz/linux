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

/*
 * The same with the output on @crop: left, top, width, height in input pixels,
 * width 0 for the centre of the whole input. MNDS has no input crop: the whole
 * input is scaled by @ow / width, then the output crop cuts the window out.
 * False if the window leaves the input, needs upscaling, has another shape than
 * the output, or if the scaled image exceeds the FULL output's 4096 pixels.
 */
static inline bool vfe_pix_place(u32 iw, u32 ih, u32 ow, u32 oh, const u16 crop[4],
				 u32 *sw, u32 *sh, u32 *x, u32 *y)
{
	u32 cw = crop[2], ch = crop[3];

	if (!cw) {
		vfe_pix_scaled(iw, ih, ow, oh, sw, sh, x, y);
		return true;
	}
	if (cw < ow || ch < oh || crop[0] + cw > iw || crop[1] + ch > ih ||
	    abs_diff(cw * oh, ch * ow) > 2 * ow)
		return false;
	*sw = min((DIV_ROUND_CLOSEST(iw * ow, cw) + 1) & ~1u, iw);
	*sh = min((DIV_ROUND_CLOSEST(ih * *sw, iw) + 1) & ~1u, ih);
	if (*sw > 4096 || *sw < ow || *sh < oh)
		return false;
	*x = min(DIV_ROUND_CLOSEST(crop[0] * *sw, iw), *sw - ow) & ~1u;
	*y = min(DIV_ROUND_CLOSEST(crop[1] * *sh, ih), *sh - oh) & ~1u;
	return true;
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
