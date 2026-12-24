// SPDX-License-Identifier: GPL-2.0-only
/* Pixel Titan170 firmware payload construction; no userspace command ABI. */

#include <linux/unaligned.h>
#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/slab.h>
#include <linux/stddef.h>
#include <linux/string.h>

#include <asm/byteorder.h>

#include "icp-ipe.h"
#include "icp-ipe-stripe.h"

void icp_ipe_tf_history_reset(struct icp_ipe_tf_history *history)
{
	memset(history, 0, sizeof(*history));
}

void icp_ipe_tf_history_plan(struct icp_ipe_tf_history *history,
			     unsigned int *read, unsigned int *write)
{
	*write = history->write;
	*read = history->valid ? 1 - history->write : ICP_IPE_TF_REFERENCE_CURRENT;
}

void icp_ipe_tf_history_complete(struct icp_ipe_tf_history *history)
{
	history->valid = true;
	history->write ^= 1;
}

enum icp_ipe_array_index {
	ICP_IPE_ARRAY_ANR_FULL,
	ICP_IPE_ARRAY_ANR_DC4,
	ICP_IPE_ARRAY_ANR_DC16,
	ICP_IPE_ARRAY_ANR_DC64,
	ICP_IPE_ARRAY_TF_FULL,
	ICP_IPE_ARRAY_TF_DC4,
	ICP_IPE_ARRAY_TF_DC16,
	ICP_IPE_ARRAY_TF_DC64,
	ICP_IPE_ARRAY_PRE_LTM,
	ICP_IPE_ARRAY_POST_LTM,
	ICP_IPE_ARRAY_ICA1,
	ICP_IPE_ARRAY_ICA2,
};

static int icp_ipe_ccm_validate(const struct icp_ipe_ccm *ccm)
{
	unsigned int row, col;

	/* Only q=0 has a complete original packing/stripe/descriptor oracle. */
	if (ccm->q_factor)
		return -EINVAL;
	for (row = 0; row < 3; row++) {
		if (ccm->offset[row] < -1024 || ccm->offset[row] > 1023)
			return -ERANGE;
		for (col = 0; col < 3; col++)
			if (ccm->coefficient[row][col] < -2048 ||
			    ccm->coefficient[row][col] > 2047)
				return -ERANGE;
	}
	return 0;
}

static bool icp_ipe_in_range(s32 value, unsigned int bits, bool is_signed)
{
	s32 low = is_signed ? -(1 << (bits - 1)) : 0;
	s32 high = is_signed ? (1 << (bits - 1)) - 1 : (1 << bits) - 1;

	return value >= low && value <= high;
}

static int icp_ipe_cst_validate(const struct icp_ipe_cst *cst)
{
	unsigned int i, j;

	for (i = 0; i < 3; i++) {
		for (j = 0; j < 3; j++)
			if (!icp_ipe_in_range(cst->coefficient[i][j], 13, true))
				return -ERANGE;
		if (!icp_ipe_in_range(cst->input_offset[i], 11, true) ||
		    !icp_ipe_in_range(cst->output_offset[i], 10, false) ||
		    !icp_ipe_in_range(cst->clamp_min[i], 10, false) ||
		    !icp_ipe_in_range(cst->clamp_max[i], 10, false) ||
		    cst->clamp_min[i] > cst->clamp_max[i])
			return -ERANGE;
	}
	return 0;
}

static int icp_ipe_cv_validate(const struct icp_ipe_cv *cv)
{
	const s16 *pairs[] = { cv->a, cv->b, cv->c, cv->d };
	unsigned int i;

	for (i = 0; i < 3; i++)
		if (!icp_ipe_in_range(cv->luma[i], 12, true))
			return -ERANGE;
	for (i = 0; i < ARRAY_SIZE(pairs); i++)
		if (!icp_ipe_in_range(pairs[i][0], 12, true) ||
		    !icp_ipe_in_range(pairs[i][1], 12, true))
			return -ERANGE;
	if (!icp_ipe_in_range(cv->luma_offset, 11, true) ||
	    !icp_ipe_in_range(cv->kcb, 13, true) || !icp_ipe_in_range(cv->kcr, 13, true))
		return -ERANGE;
	return 0;
}

static int icp_ipe_glut_validate(const struct icp_ipe_glut *glut)
{
	unsigned int ch, i;

	for (ch = 0; ch < 3; ch++)
		for (i = 0; i < ICP_IPE_GLUT_KNOTS; i++) {
			s32 knot = glut->knot[ch][i];

			if (knot > (i == ICP_IPE_GLUT_KNOTS - 1 ? 1024 : 1023))
				return -ERANGE;
			if (i && !icp_ipe_in_range(knot - glut->knot[ch][i - 1], 10, true))
				return -ERANGE;
		}
	return 0;
}

/* Bits the hardware fields of each ASF register word occupy (stock packing). */
static const u32 icp_ipe_asf_reg_mask[ICP_IPE_ASF_REGS] = {
	0x7f9ff1ff, 0x7f9ff1ff, 0x03fd03fd, 0x3cf3fcff,
	0x0000ffff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff,
	0x03ff03ff, 0x0fff07ff, 0x03ff03ff, 0x03ff03ff,
	0x03ff03ff, 0x03ff03ff, 0x0fff07ff, 0x00ff00ff,
	0x00ff00ff, 0x03ff01ff, 0x00ff00ff, 0x00ff00ff,
	0x03ff01ff, 0x00ff00ff, 0x00ff00ff, 0x03ff01ff,
	0x00ff00ff, 0x00ff00ff, 0x03ff01ff, 0x00000fff,
	0x00000fff, 0x00000fff, 0x00007f1f, 0x000007ff,
	0x000007ff, 0x000007ff, 0x00000fff, 0x00000fff,
	0x00000fff, 0x0000001f, 0x0000001f, 0x0000001f,
	0x000007ff, 0x000007ff, 0x000007ff, 0x00000fff,
	0x00000fff, 0x00000fff, 0x0000001f, 0x0000001f,
	0x0000001f, 0x00ff1fff, 0x0ffcffff, 0x0ff7feff,
	0x7bfdfeff, 0xffffffff, 0x00000071, 0xffffffff,
	0x3fc73fcf, 0xffffffff, 0x3fc73fcf, 0xffffffff,
	0x3fc73fcf, 0xffffffff, 0x3fc73fcf, 0xffffffff,
	0x3fc73fcf,
};

/* Bits the hardware fields of each ANR register occupy (titan170_ipe.h field masks). */
static const u32 icp_ipe_anr_reg_mask[ICP_IPE_ANR_REGS] = {
	0x00000003, 0x00000003, 0x0000003f, 0x0000003f,
	0x00007fff, 0x0003ffff, 0x0003ffff, 0x00003fff,
	0x000003ff, 0x000003ff, 0x000000f8, 0x000000f8,
	0x00ffffff, 0x03ffffff, 0x00ffffff, 0x03ffffff,
	0x00ffffff, 0x00ffffff, 0x00003fff, 0x00003fff,
	0x000000ff, 0x0000ffff, 0x0000003f, 0x0000001f,
	0x01ffffff, 0x000effff, 0x7fffffff, 0x0003ffff,
	0x7fffffff, 0x7fffffff, 0x0003ffff, 0x7fffffff,
	0x0003ffff, 0x00000001, 0x00000001, 0x00000001,
	0x0000001f, 0x00000007, 0x0000000f, 0x0000000f,
	0x0000001f, 0x0000003f, 0x00000007, 0x000fffff,
	0x003fffff, 0x003fffff, 0x00000001, 0x00000001,
	0x00000001, 0x00000001, 0x0000007f, 0x00000fff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0x0000ffff, 0x0000ffff,
	0x0000ffff, 0x0000ffff, 0x0000ffff, 0x0000ffff,
	0x00000001, 0x000ffffe, 0x00000003, 0x0000c007,
	0x0000000f, 0x0000377f, 0x3fffffff, 0x3fffffff,
	0x3fffffff, 0x3fffffff, 0x3fffffff, 0x3fffffff,
	0x003ff3ff, 0x003ff3ff, 0x07ff07ff, 0x07ff07ff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x07ff07ff, 0x07ff07ff, 0x000007ff, 0x07ff07ff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x000007ff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x000007ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x07ff07ff, 0x000007ff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0x000000ff, 0x0000007f,
	0x00000007, 0x00000007, 0x3fffffff, 0x3fffffff,
	0x3fffffff, 0x3fffffff, 0x3fffffff, 0x000fffff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x003ff3ff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0x000000ff, 0x1ff7fdff, 0x1ff7fdff,
	0x0007fdff, 0x0000ffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0x000000ff, 0x1ff7fdff,
	0x1ff7fdff, 0x0007fdff, 0x0000ffff, 0x0000007f,
	0x00000007, 0x00000007, 0x3fffffff, 0x3fffffff,
	0x3fffffff, 0x3fffffff, 0x3fffffff, 0x000fffff,
	0x07ff07ff, 0x07ff07ff, 0x07ff07ff, 0x07ff07ff,
	0x003ff3ff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0x000000ff, 0x1ff7fdff, 0x1ff7fdff,
	0x0007fdff, 0x0000ffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0x000000ff, 0x1ff7fdff,
	0x1ff7fdff, 0x0007fdff, 0x0000ffff, 0x0001f0ff,
	0x7ffffedb, 0x7ffffedb, 0x00ffffff, 0x00ffffff,
	0x000000ff, 0xffffffff, 0x0000ffff, 0x0001ffff,
	0x0001ffff, 0x0001ffff, 0x00007fff, 0x00007fff,
	0x0001ffff, 0x0001ffff, 0x00007fff, 0x00007fff,
	0x3fffffff, 0x3fffffff, 0x3fffffff, 0x3fffffff,
	0x3fffffff, 0x3fffffff, 0x3fffffff, 0x3fffffff,
	0x3fffffff, 0x001f87eb, 0x0000ffff, 0x00ffffff,
	0x0fff0fff, 0x07ff1fff, 0x00003fff, 0x0000003f,
	0x0000007f, 0x00ffffff, 0x000003ff, 0x0ffff3ff,
	0x0ffff3ff, 0x0000ffff, 0x0000ffff, 0xffffffff,
	0x0000ffff, 0x0001ffff, 0x00007fff, 0x00007fff,
	0x00007fff, 0x00007fff, 0x0001ffff, 0x0001ffff,
	0x00007fff, 0x00007fff, 0x00ffffff, 0x00ffffff,
	0x00ffffff, 0x00ffffff, 0x00ffffff, 0x00ffffff,
	0x00ffffff, 0x00ffffff, 0x00ffffff, 0x00ffffff,
	0x00000001, 0x0000003f, 0x00000001, 0x0000000f,
	0x3fffffff, 0x0000001f, 0x003fffff, 0x003fffff,
	0x000007ff, 0x003fffff, 0x003fffff, 0x000007ff,
	0x0000001f, 0x003fffff, 0x003fffff, 0x000007ff,
	0x003fffff, 0x003fffff, 0x000007ff, 0x3fffffff,
	0x000fffff, 0x3fffffff, 0x000fffff, 0x000fffff,
	0xffffffff, 0x000000ff, 0x003fffff, 0x003fffff,
	0x000007ff, 0x003fffff, 0x003fffff, 0x000007ff,
	0x003fffff, 0x003fffff, 0x000007ff, 0x07ffffff,
	0x0003ffff, 0x07ffffff, 0x0003ffff, 0x003fffff,
	0x003fffff, 0x000007ff, 0x003fffff, 0x003fffff,
	0x000007ff, 0x003fffff, 0x003fffff, 0x000007ff,
	0x07ffffff, 0x0003ffff, 0x07ffffff, 0x0003ffff,
	0xffffffff, 0x000000ff, 0xffffffff, 0x000000ff,
	0xffffffff, 0x000000ff, 0xffffffff, 0xffffffff,
	0xffffffff, 0x0000ffff, 0xffffffff, 0xffffffff,
	0x0000ffff, 0x00ff00ff, 0x00ff00ff, 0x000000ff,
	0x000fffff, 0x00ff00ff, 0x00ff00ff, 0x000000ff,
	0x00077777, 0x0000001f, 0x0000000f,
};

static int icp_ipe_anr_validate(const struct icp_ipe_anr *anr, bool video)
{
	/*
	 * Words 5-10, the lens noise reduction geometry: fields of 24 and 17
	 * signed bits (CylpfParameters, IPE_IPE_0_NPS_CLC_ANR_CYLPF_LG_*).
	 */
	static const u8 signed_bits[] = { 24, 17, 24, 24, 17, 17 };
	unsigned int i;

	if (anr->params[0] != 1)
		return -ERANGE;
	/*
	 * Words 1-4: RNF luma, RNF chroma, filter 2 and CYLPF bypass. The
	 * stripes follow them, and the firmware hangs when the two disagree.
	 * The stripe generator has the two stock one-pass configurations:
	 * stills bypass nothing, preview and video bypass RNF and filter 2.
	 * The video mode has stripes made for its settings, and in stock each
	 * of its passes has its own set: icp_ipe_video_fits() compares them.
	 */
	if (anr->params[1] > 1 || anr->params[2] > 1 || anr->params[3] > 1 || anr->params[4])
		return -ERANGE;
	if (!video && (anr->params[2] != anr->params[1] || anr->params[3] != anr->params[1]))
		return -ERANGE;
	for (i = 0; i < ARRAY_SIZE(signed_bits); i++)
		if (sign_extend32(anr->params[5 + i], signed_bits[i] - 1) !=
		    (s32)anr->params[5 + i])
			return -ERANGE;
	/* lnrRadiusRange, lnrRadialShape */
	if (anr->params[11] > 7 || anr->params[12] > 1)
		return -ERANGE;
	for (i = 0; i < ICP_IPE_ANR_REGS; i++)
		if (anr->reg[i] & ~icp_ipe_anr_reg_mask[i])
			return -ERANGE;
	return 0;
}

/*
 * LTM tables in DMI select order (select = index + 1): words and the bits
 * the stock packing uses (24 bits for the base/delta tables, 28 for reverse
 * gamma, 16 for the weights).
 */
static const struct {
	u8 words;
	u32 mask;
} icp_ipe_ltm_tables[ICP_IPE_LTM_TABLES] = {
	{ 12, 0x0000ffff },
	{ 64, 0x00ffffff }, { 64, 0x00ffffff }, { 64, 0x00ffffff }, { 64, 0x00ffffff },
	{ 64, 0x00ffffff }, { 16, 0x00ffffff }, { 16, 0x00ffffff },
	{ 64, 0x0fffffff }, { 64, 0x0fffffff }, { 64, 0x0fffffff }, { 64, 0x0fffffff },
	{ 64, 0x0fffffff },
};

/* Bits the hardware fields of each LtmParameters word occupy. */
static const u32 icp_ipe_ltm_param_mask[ICP_IPE_LTM_PARAMS] = {
	0x1, 0x1, 0x1, 0x1,		/* EN, RGAMMA_EN, LA_EN, MASK_EN */
	0xf,				/* dcBinInitCnt */
	0x3f, 0x3f, 0x3f, 0x7f,		/* rgb2yC1..C4 */
	0x3ff, 0x3ff,			/* ipLceThd, ipYRatioMax */
	0x7, 0x7, 0x7, 0x3, 0x3, 0x3,	/* maskD0..D5 */
	0x1f, 0xfff,			/* maskShift, maskScale */
	0x1, 0x1, 0x1, 0x1,		/* terminations, DC, IP */
};

static int icp_ipe_ltm_validate(const struct icp_ipe_ltm *ltm)
{
	unsigned int t, i, offset = 0;

	/* moduleCfg.EN selects the stock LTM DMI/SKIP path independently of DC/IP. */
	if (ltm->params[ICP_IPE_LTM_EN] && !ltm->params[ICP_IPE_LTM_DC_EN])
		return -ERANGE;
	for (i = 0; i < ICP_IPE_LTM_PARAMS; i++)
		if (ltm->params[i] & ~icp_ipe_ltm_param_mask[i])
			return -ERANGE;
	for (t = 0; t < ICP_IPE_LTM_TABLES; t++) {
		for (i = 0; i < icp_ipe_ltm_tables[t].words; i++)
			if (ltm->lut[offset + i] & ~icp_ipe_ltm_tables[t].mask)
				return -ERANGE;
		offset += icp_ipe_ltm_tables[t].words;
	}
	return 0;
}

static const u32 icp_ipe_tf_reg_mask[ICP_IPE_TF_REGS] = {
	0xffffffff, 0x0003ffff, 0x000fffff, 0x0003ffff,
	0x000fffff, 0x000fffff, 0x001fffff, 0x00003fff,
	0x000fffff, 0x3fffffff, 0x000018fd, 0x0003ffff,
	0x007fffff, 0x0fffffff, 0x0fffffff, 0x001fffff,
	0xffffffff, 0x007fffff, 0x0fffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0x003fffff, 0x003fffff, 0x003fffff, 0x003fffff,
	0x003fffff, 0x003fffff, 0x003fffff, 0x003fffff,
	0x003fffff, 0x003fffff, 0x003fffff, 0x003fffff,
	0x07ffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0x003fffff,
	0x000fffff, 0x00ffffff, 0xffffffff, 0x0000ffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0xffffffff, 0xffffffff, 0xffffffff,
	0xffffffff, 0x0000ffff,
};

/* ICA settings from y_interpolation, as ICP_IPE_ICA_WORDS. */
static int icp_ipe_ica_validate(const u32 *ica)
{
	unsigned int i;

	/* y_interpolation, invalid_pixel_interpolation, invalid Y/Cb/Cr, 8-bit alignment */
	if (ica[0] > 1 || ica[1] > 1 || ica[2] > 0x3ff || ica[3] > 0x3ff ||
	    ica[4] > 0x3ff || ica[5] > 1)
		return -ERANGE;
	/* Interpolation coefficients: two 14-bit signed values per word. */
	for (i = 6; i < ICP_IPE_ICA_WORDS; i++)
		if ((s16)ica[i] < -8192 || (s16)ica[i] > 8191 ||
		    (s16)(ica[i] >> 16) < -8192 || (s16)(ica[i] >> 16) > 8191)
			return -ERANGE;
	return 0;
}

static int icp_ipe_tf_validate(const struct icp_ipe_tf *tf, bool video, bool lower)
{
	static const u8 boolean[] = {
		1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12,
		14, 15, 16, 17, 18, 19, 20, 21, 22, 27, 29,
	};
	unsigned int i;

	if (tf->params[0] != 1 || tf->params[4] != tf->params[5])
		return -ERANGE;
	for (i = 0; i < ARRAY_SIZE(boolean); i++)
		if (tf->params[boolean[i]] > 1)
			return -ERANGE;
	if (tf->params[13] > 3 || tf->params[23] > 3 || tf->params[24] > 3 ||
	    tf->params[25] > 15 || tf->params[26] > 4 || tf->params[28] > 16 ||
	    tf->params[35] > 3 || tf->params[36] > 3 ||
	    tf->params[37] > 0x3fffffff || tf->params[42] || tf->params[43] > 0x1ff)
		return -ERANGE;
	/*
	 * These classes change the stripe topology beyond the two qualified
	 * classes. The stock still sets 33 and 34; the frame build takes them
	 * with the stock still striping only.
	 */
	for (i = 30; i <= 32; i++)
		if (tf->params[i])
			return -ERANGE;
	if (tf->params[33] > 1 || tf->params[34] > 1)
		return -ERANGE;
	for (i = 38; i <= 39; i++)
		if ((s32)tf->params[i] < -(1 << 20) || (s32)tf->params[i] >= (1 << 20))
			return -ERANGE;
	if (tf->params[40] > U16_MAX || tf->params[41] > U16_MAX)
		return -ERANGE;
	for (i = 44; i < ICP_IPE_TF_PARAMS; i++)
		if (tf->params[i] > 255)
			return -ERANGE;
	/* Only the stock preview/video refinement has nonzero words. */
	/* The lower passes of the video have no refinement of their own. */
	for (i = 0; !lower && i < 27; i++)
		if (tf->refinement[i] > (video ? 255 : 0))
			return -ERANGE;
	if (!lower && tf->refinement[27] != 1)
		return -ERANGE;
	for (i = 0; i < ICP_IPE_TF_REGS; i++)
		if (tf->reg[i] & ~icp_ipe_tf_reg_mask[i])
			return -ERANGE;
	return icp_ipe_ica_validate(tf->ica);
}

static_assert(ARRAY_SIZE(((struct icp_ipe_iq *)0)->tf_dc) == 2);

static int icp_ipe_asf_validate(const struct icp_ipe_asf *asf)
{
	unsigned int i, row;

	if (asf->params[ICP_IPE_ASF_EN] != 1 || asf->params[ICP_IPE_ASF_SP] > 16)
		return -ERANGE;
	for (i = 0; i < ICP_IPE_ASF_PARAMS; i++)
		if (i != ICP_IPE_ASF_SP && asf->params[i] > 1)
			return -ERANGE;
	for (i = 0; i < ICP_IPE_ASF_REGS; i++)
		if (asf->reg[i] & ~icp_ipe_asf_reg_mask[i])
			return -ERANGE;
	for (row = ICP_IPE_ASF_LUT_ROWS - 2; row < ICP_IPE_ASF_LUT_ROWS; row++)
		if (memchr_inv(&asf->lut[row][ICP_IPE_ASF_SKIN_ENTRIES], 0,
			       ICP_IPE_ASF_LUT_SIZE - ICP_IPE_ASF_SKIN_ENTRIES))
			return -ERANGE;
	return 0;
}

/* 2D colour LUT: register field masks and the signed range of each table. */
static const u32 icp_ipe_tdl_control_mask[11] = {
	7, 3, 2047, 2047, 2047, 2047, 2047, 2047, 31, 255, 255,
};

static const u8 icp_ipe_tdl_entries[ICP_IPE_TDL_TABLES] = {
	112, 112, 112, 112, 112, 112, 112, 112, 24, 15, 25, 16,
};

static int icp_ipe_tdl_validate(const struct qcom_icp_ipe_tdl *tdl)
{
	static const struct {
		s16 min;
		u16 max;
	} range[ICP_IPE_TDL_TABLES] = {
		{ -511, 511 }, { -511, 511 }, { -511, 511 }, { -511, 511 },
		{ -511, 511 }, { -511, 511 }, { -511, 511 }, { -511, 511 },
		{ 0, 16383 }, { 0, 2047 }, { 0, 12288 }, { 0, 2048 },
	};
	const s32 *v = &tdl->bank[0][0];
	unsigned int t, i;

	for (i = 0; i < ARRAY_SIZE(tdl->control); i++)
		if (tdl->control[i] & ~icp_ipe_tdl_control_mask[i])
			return -ERANGE;
	for (t = 0; t < ICP_IPE_TDL_TABLES; t++)
		for (i = 0; i < icp_ipe_tdl_entries[t]; i++, v++)
			if (*v < range[t].min || *v > range[t].max)
				return -ERANGE;
	return 0;
}

static int icp_ipe_cs_validate(const struct qcom_icp_ipe_cs *cs)
{
	unsigned int i;

	for (i = 0; i < 16; i++)
		if (cs->knee[i] > 0x3ff || cs->weight[i] > 0x7ff || cs->threshold[i] > 0x1ff ||
		    cs->slope[i] > 0xfff || cs->inverse[i] > 0xfff)
			return -ERANGE;
	return cs->q[0] > 3 || cs->q[1] > 3 ? -ERANGE : 0;
}

static int icp_ipe_gra_validate(const struct qcom_icp_ipe_gra *gra)
{
	unsigned int i, j;

	for (i = 0; i < ICP_IPE_GRA_TABLES; i++)
		for (j = 0; j < ICP_IPE_GRA_ENTRIES; j++)
			if (gra->lut[i][j] > 255)
				return -ERANGE;
	return gra->dither_c > 1 || gra->dither_y > 1 || gra->strength > 255 ? -ERANGE : 0;
}

static int icp_ipe_cac_validate(const struct qcom_icp_ipe_cac *cac)
{
	return cac->y_spot > 63 || cac->y_saturation > 1023 ||
	       cac->c_spot > 1023 || cac->c_saturation > 511 ? -ERANGE : 0;
}

bool icp_ipe_iq_active(const struct icp_ipe_iq *iq)
{
	return iq && (iq->ccm_enable || iq->cst_enable || iq->glut_enable || iq->cv_enable ||
		      iq->asf_enable || iq->anr_enable || iq->ltm_enable || iq->tf_enable ||
		      iq->tdl_enable || iq->cs_enable || iq->gra_enable || iq->cac_enable);
}

/* The modules that change the stripes (ASF layers, ANR, CAC), for icp_ipe_stripe_generate(). */
u32 icp_ipe_iq_stripe_asf(const struct icp_ipe_iq *iq)
{
	u32 flags = 0;

	if (!iq)
		return 0;
	if (iq->anr_enable)
		flags |= ICP_IPE_STRIPE_ANR;
	if ((flags & ICP_IPE_STRIPE_ANR) && iq->anr.params[3])
		flags |= ICP_IPE_STRIPE_ANR_BYPASS;
	/*
	 * With data collection on (the original always does that), only the IP
	 * enable changes the stripes.
	 */
	if (iq->ltm_enable && iq->ltm.params[ICP_IPE_LTM_IP_EN])
		flags |= ICP_IPE_STRIPE_LTM;
	if (iq->cac_enable)
		flags |= ICP_IPE_STRIPE_CAC;
	if (!iq->asf_enable)
		return flags;
	if (iq->asf.params[ICP_IPE_ASF_LAYER_1_EN])
		flags |= ICP_IPE_STRIPE_ASF_LAYER1;
	if (iq->asf.params[ICP_IPE_ASF_LAYER_2_EN])
		flags |= ICP_IPE_STRIPE_ASF_LAYER2;
	if (iq->asf.params[ICP_IPE_ASF_CONTRAST_EN])
		flags |= ICP_IPE_STRIPE_ASF_CONTRAST;
	if (iq->asf.params[ICP_IPE_ASF_EDGE_ALIGN_EN])
		flags |= ICP_IPE_STRIPE_ASF_EDGE_ALIGN;
	return flags;
}

void icp_ipe_iq_stripe_params(const struct icp_ipe_iq *iq,
			      struct icp_ipe_stripe_params *params)
{
	memset(params, 0, sizeof(*params));
	params->flags = icp_ipe_iq_stripe_asf(iq);
	if (iq && iq->anr_enable) {
		/* lnrXStart, lnrXRelInc, lnrYStart; all zero with the LNR off */
		params->anr_lnr_start[0] = (s32)iq->anr.params[5];
		params->anr_lnr_scale = (s32)iq->anr.params[6];
		params->anr_lnr_start[1] = (s32)iq->anr.params[7];
		params->anr_seed = iq->anr.params[13];
	}
	if (!iq || !iq->tf_enable)
		return;
	params->flags |= ICP_IPE_STRIPE_TF;
	if (iq->tf.params[4])
		params->flags |= ICP_IPE_STRIPE_TF_GHOST_DISABLE;
	params->lnr_start[0] = (s32)iq->tf.params[38];
	params->lnr_start[1] = (s32)iq->tf.params[39];
	params->lnr_scale[0] = iq->tf.params[40];
	params->lnr_scale[1] = iq->tf.params[41];
}

/* The stripe classes of the stock still; its striping is valid for these only. */
#define ICP_IPE_STILL_FLAGS	(ICP_IPE_STRIPE_ASF_LAYER1 | ICP_IPE_STRIPE_ASF_LAYER2 | \
				 ICP_IPE_STRIPE_ASF_CONTRAST | ICP_IPE_STRIPE_ASF_EDGE_ALIGN | \
				 ICP_IPE_STRIPE_ANR | ICP_IPE_STRIPE_LTM | ICP_IPE_STRIPE_TF)

/* seed * (to / from) mod 2^bits, for odd from: the per-stripe multiplier is kept. */
static u32 icp_ipe_reseed(u32 seed, u32 from, u32 to, unsigned int bits)
{
	u32 inverse = from;
	unsigned int i;

	for (i = 0; i < 4; i++)
		inverse *= 2 - from * inverse;
	return (seed * inverse * to) & GENMASK(bits - 1, 0);
}

/*
 * Where the radial noise geometry (anr.log_start of struct ipe_axis and struct
 * ipe_anr) is in a stripe, and in the header of its pass.
 */
#define ICP_IPE_STRIPE_NOISE_AXIS	156
#define ICP_IPE_STRIPE_NOISE_X		380
#define ICP_IPE_STRIPE_NOISE_Y		396
#define ICP_IPE_STRIPE_HEADER_NOISE_Y(pass)	(964 - 416 * (pass))
/* The same of the temporal filter, only in a stripe. */
#define ICP_IPE_STRIPE_TF_X		444
#define ICP_IPE_STRIPE_TF_Y		448

int icp_ipe_stripe_build(const struct icp_ipe_config *config, const struct icp_ipe_iq *iq,
			 void *data, size_t capacity, bool tf_first,
			 struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_still *still = config->still;
	struct icp_ipe_stripe_params params;
	unsigned int i;

	icp_ipe_iq_stripe_params(iq, &params);
	if (config->video) {
		const struct icp_ipe_video *video = config->video;
		const struct icp_ipe_video_stripes *stripes =
			tf_first ? &video->first : &video->later;
		/* the first radius squared at the left, its step, the first at the top */
		const u32 *geometry[] = {
			&iq->anr.params[5], &iq->anr_dc[0].params[5], &iq->anr_dc[1].params[5],
		};
		/* the first radius at the left, at the top, the step */
		const u32 *tf[] = {
			&iq->tf.params[38], &iq->tf_dc[0].params[38], &iq->tf_dc[1].params[38],
		};
		u32 count = le32_to_cpu(stripes->count), column, pass, x;

		memset(info, 0, sizeof(*info));
		if (le32_to_cpu(video->magic) != ICP_IPE_VIDEO_MAGIC ||
		    le32_to_cpu(video->width) != config->width ||
		    le32_to_cpu(video->height) != config->height ||
		    !(le32_to_cpu(video->cylpf_base) & 1) || !iq || !iq->anr_enable ||
		    !count || count > ICP_IPE_VIDEO_STRIPES)
			return -EINVAL;
		/* Room as for the still. */
		info->stripes = count;
		info->bytes = ICP_IPE_STILL_STRIPE_HEADER + 4 + 41 * 632;
		info->used_bytes = ICP_IPE_STILL_STRIPE_HEADER +
				   count * ICP_IPE_STILL_STRIPE_SIZE;
		info->cdm_bytes = 12608 + 41 * 12064;
		info->work_pixels = 2 * config->width * config->height;
		if (!data || capacity < info->bytes)
			return -ENOSPC;
		memset(data, 0, info->bytes);
		memcpy(data, stripes->data, info->used_bytes);
		for (i = 0; i < count; i++) {
			u8 *stripe = (u8 *)data + ICP_IPE_STILL_STRIPE_HEADER +
				     i * ICP_IPE_STILL_STRIPE_SIZE;

			put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(stripe + 400),
							  le32_to_cpu(video->cylpf_base),
							  iq->anr.params[13], 30), stripe + 400);
			column = le32_to_cpu(stripes->column[i]);
			pass = FIELD_GET(ICP_IPE_VIDEO_COLUMN_PASS, column);
			if (pass >= ARRAY_SIZE(geometry))
				return -EINVAL;
			x = geometry[pass][0] +
			    FIELD_GET(ICP_IPE_VIDEO_COLUMN_NOISE, column) * geometry[pass][1];
			put_unaligned_le32(x, stripe + ICP_IPE_STRIPE_NOISE_AXIS);
			put_unaligned_le32(x, stripe + ICP_IPE_STRIPE_NOISE_X);
			put_unaligned_le32(geometry[pass][2], stripe + ICP_IPE_STRIPE_NOISE_Y);
			put_unaligned_le32(geometry[pass][2],
					   (u8 *)data + ICP_IPE_STRIPE_HEADER_NOISE_Y(pass));
			x = tf[pass][0] +
			    FIELD_GET(ICP_IPE_VIDEO_COLUMN_TF, column) * tf[pass][2];
			put_unaligned_le32(x, stripe + ICP_IPE_STRIPE_TF_X);
			put_unaligned_le32(tf[pass][1], stripe + ICP_IPE_STRIPE_TF_Y);
		}
		return 0;
	}
	if (!still)
		return icp_ipe_stripe_generate_params(data, capacity, config->width,
						      config->height, &params, info);

	memset(info, 0, sizeof(*info));
	if (le32_to_cpu(still->magic) != ICP_IPE_STILL_MAGIC ||
	    !(le32_to_cpu(still->cylpf_base) & 1) || !(le32_to_cpu(still->grain_base) & 1) ||
	    !iq || params.flags != ICP_IPE_STILL_FLAGS)
		return -EINVAL;
	/* The radial noise geometry is part of the stripes. */
	for (i = 38; i <= 41; i++)
		if (iq->tf.params[i] !=
		    le32_to_cpu(still->iq[offsetof(struct icp_ipe_iq_settings, tf) / 4 + i]))
			return -EINVAL;
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		if (!iq->anr_dc[i].params[0])
			return -EINVAL;
	/* Room as the one-pass generator leaves it: 41 stripes of 632 bytes. */
	info->stripes = ICP_IPE_STILL_STRIPES;
	info->bytes = ICP_IPE_STILL_STRIPE_HEADER + 4 + 41 * 632;
	info->used_bytes = ICP_IPE_STILL_STRIPE_BYTES;
	info->cdm_bytes = 12608 + 41 * 12064;
	info->work_pixels = 21584068;
	if (!data || capacity < info->bytes)
		return -ENOSPC;
	memset(data, 0, info->bytes);
	memcpy(data, still->stripes, sizeof(still->stripes));
	for (i = 0; i < ICP_IPE_STILL_STRIPES; i++) {
		u8 *stripe = (u8 *)data + ICP_IPE_STILL_STRIPE_HEADER +
			     i * ICP_IPE_STILL_STRIPE_SIZE;

		/* ANR CYLPF seed at 400, grain seed at 564. */
		put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(stripe + 400),
						  le32_to_cpu(still->cylpf_base),
						  iq->anr.params[13], 30), stripe + 400);
		put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(stripe + 564),
						  le32_to_cpu(still->grain_base),
						  iq->gra.frame_seed, 28), stripe + 564);
	}
	return 0;
}

int icp_ipe_iq_validate(const struct icp_ipe_iq *iq)
{
	int ret = 0;

	if (!iq)
		return 0;
	if (iq->ccm_enable)
		ret = icp_ipe_ccm_validate(&iq->ccm);
	if (!ret && iq->cst_enable)
		ret = icp_ipe_cst_validate(&iq->cst);
	if (!ret && iq->cv_enable)
		ret = icp_ipe_cv_validate(&iq->cv);
	if (!ret && iq->glut_enable)
		ret = icp_ipe_glut_validate(&iq->glut);
	if (!ret && iq->asf_enable)
		ret = icp_ipe_asf_validate(&iq->asf);
	if (!ret && iq->anr_enable) {
		unsigned int i;

		ret = icp_ipe_anr_validate(&iq->anr, iq->video);
		/* A lower pass that was never loaded stays all zero. */
		for (i = 0; !ret && i < ICP_IPE_NUM_DS; i++)
			if (iq->anr_dc[i].params[0])
				ret = icp_ipe_anr_validate(&iq->anr_dc[i], iq->video);
	}
	if (!ret && iq->ltm_enable)
		ret = icp_ipe_ltm_validate(&iq->ltm);
	if (!ret && iq->tf_enable)
		ret = icp_ipe_tf_validate(&iq->tf, iq->video, false);
	if (!ret && iq->tf_enable && iq->video) {
		unsigned int i;

		for (i = 0; !ret && i < ARRAY_SIZE(iq->tf_dc); i++) {
			/* As ANR: a lower pass that was never loaded stays all zero. */
			const struct icp_ipe_tf *tf = &iq->tf_dc[i];

			if (!tf->params[0])
				continue;
			ret = icp_ipe_tf_validate(tf, true, true);
		}
	}
	if (!ret && iq->tdl_enable)
		ret = icp_ipe_tdl_validate(&iq->tdl);
	if (!ret && iq->cs_enable)
		ret = icp_ipe_cs_validate(&iq->cs);
	if (!ret && iq->gra_enable)
		ret = icp_ipe_gra_validate(&iq->gra);
	if (!ret && iq->cac_enable)
		ret = icp_ipe_cac_validate(&iq->cac);
	if (!ret)
		ret = icp_ipe_ica_validate(iq->ica1);
	return ret;
}

static u32 icp_ipe_ccm_pair(s16 low, s16 high, u32 mask)
{
	return ((u32)low & mask) | (((u32)high & mask) << 16);
}

static void icp_ipe_ccm_build(struct icp_ipe_ccm_program *program,
			      const struct icp_ipe_ccm *ccm)
{
	const s16 (*m)[3] = ccm->coefficient;
	const s16 *k = ccm->offset;

	memset(program, 0, sizeof(*program));
	program->header = cpu_to_le32(0x03000009);
	program->register_offset = cpu_to_le32(0x5e68);
	program->value[0] = cpu_to_le32(icp_ipe_ccm_pair(m[1][1], m[2][1], 0xfff));
	program->value[1] = cpu_to_le32((u32)m[0][1] & 0xfff);
	program->value[2] = cpu_to_le32(icp_ipe_ccm_pair(m[1][2], m[2][2], 0xfff));
	program->value[3] = cpu_to_le32((u32)m[0][2] & 0xfff);
	program->value[4] = cpu_to_le32(icp_ipe_ccm_pair(m[1][0], m[2][0], 0xfff));
	program->value[5] = cpu_to_le32((u32)m[0][0] & 0xfff);
	program->value[6] = cpu_to_le32(icp_ipe_ccm_pair(k[1], k[2], 0x7ff));
	program->value[7] = cpu_to_le32((u32)k[0] & 0x7ff);
	program->value[8] = cpu_to_le32(ccm->q_factor);
}

/* CDM continuous register write: opcode 3, count, then the register offset. */
static __le32 *icp_ipe_reg_cont(__le32 *p, u32 offset, unsigned int count)
{
	*p++ = cpu_to_le32(0x03000000 | count);
	*p++ = cpu_to_le32(offset);
	return p;
}

static void icp_ipe_tf_build(__le32 *p, const struct icp_ipe_tf *tf)
{
	unsigned int i;

	p = icp_ipe_reg_cont(p, ICP_IPE_TF_REG_BASE, ICP_IPE_TF_REGS);
	for (i = 0; i < ICP_IPE_TF_REGS; i++)
		*p++ = cpu_to_le32(tf->reg[i]);
}

/* Chromatic aberration correction registers at 0x5268: luma and chroma thresholds. */
static __le32 *icp_ipe_cac_build(__le32 *p, const struct qcom_icp_ipe_cac *cac)
{
	p = icp_ipe_reg_cont(p, 0x5268, 2);
	*p++ = cpu_to_le32(cac->y_spot | (cac->y_saturation << 16));
	*p++ = cpu_to_le32(cac->c_spot | (cac->c_saturation << 16));
	return p;
}

/* Colour transform registers at 0x5a68: per channel two coefficient words, offsets, clamp. */
static __le32 *icp_ipe_cst_build(__le32 *p, const struct icp_ipe_cst *cst)
{
	unsigned int i;

	p = icp_ipe_reg_cont(p, 0x5a68, 12);
	for (i = 0; i < 3; i++) {
		const s16 *m = cst->coefficient[i];

		*p++ = cpu_to_le32(((u32)m[0] & 0x1fff) | (((u32)m[1] & 0x1fff) << 16));
		*p++ = cpu_to_le32((u32)m[2] & 0x1fff);
		*p++ = cpu_to_le32(((u32)cst->input_offset[i] & 0x7ff) |
				   ((u32)cst->output_offset[i] << 16));
		*p++ = cpu_to_le32(cst->clamp_min[i] | ((u32)cst->clamp_max[i] << 16));
	}
	return p;
}

/* Chroma enhancement registers at 0x6468. */
static __le32 *icp_ipe_cv_build(__le32 *p, const struct icp_ipe_cv *cv)
{
	const s16 *pairs[] = { cv->a, cv->b, cv->c, cv->d };
	unsigned int i;

	p = icp_ipe_reg_cont(p, 0x6468, 8);
	*p++ = cpu_to_le32(icp_ipe_ccm_pair(cv->luma[0], cv->luma[1], 0xfff));
	*p++ = cpu_to_le32(((u32)cv->luma[2] & 0xfff) | (((u32)cv->luma_offset & 0x7ff) << 16));
	for (i = 0; i < ARRAY_SIZE(pairs); i++)
		*p++ = cpu_to_le32(icp_ipe_ccm_pair(pairs[i][0], pairs[i][1], 0xfff));
	*p++ = cpu_to_le32((u32)cv->kcb & 0x1fff);
	*p++ = cpu_to_le32((u32)cv->kcr & 0x1fff);
	return p;
}

/*
 * Gamma LUT: one 256-entry DMI upload per channel (DMI_CFG 0x6008, RAM select
 * 1, 2, 3 = G, B, R), each entry the base knot and the delta to the next.
 */
static void icp_ipe_glut_build(struct icp_ipe_iq_program *program, u64 iova,
			       const struct icp_ipe_glut *glut)
{
	unsigned int ch, i;

	for (ch = 0; ch < 3; ch++) {
		const u16 *k = glut->knot[ch];

		for (i = 0; i < 256; i++)
			program->glut_lut[ch][i] =
				cpu_to_le32(k[i] | (((u32)(k[i + 1] - k[i]) & 0x3ff) << 10));
		program->glut_dmi[ch * 3] = cpu_to_le32(0x01000000 |
						(sizeof(program->glut_lut[ch]) - 1));
		program->glut_dmi[ch * 3 + 1] =
			cpu_to_le32((u32)iova + offsetof(struct icp_ipe_iq_program, glut_lut[ch]));
		program->glut_dmi[ch * 3 + 2] = cpu_to_le32(0x6008 | ((ch + 1) << 24));
	}
}

/* 2D colour LUT registers at 0x6268. */
static __le32 *icp_ipe_tdl_build(__le32 *p, const struct qcom_icp_ipe_tdl *tdl)
{
	unsigned int i;

	p = icp_ipe_reg_cont(p, 0x6268, ARRAY_SIZE(tdl->control));
	for (i = 0; i < ARRAY_SIZE(tdl->control); i++)
		*p++ = cpu_to_le32(tdl->control[i]);
	return p;
}

/* Twelve 2D LUT uploads (DMI_CFG 0x6208, select 1..12). */
static void icp_ipe_tdl_lut_build(struct icp_ipe_iq_program *program, u64 iova,
				  const struct qcom_icp_ipe_tdl *tdl)
{
	const s32 *v = &tdl->bank[0][0];
	unsigned int t, i, offset = 0;

	for (i = 0; i < ICP_IPE_TDL_WORDS; i++)
		program->tdl_lut[i] = cpu_to_le32(v[i]);
	for (t = 0; t < ICP_IPE_TDL_TABLES; t++) {
		program->tdl_dmi[t * 3] =
			cpu_to_le32(0x01000000 | (4 * icp_ipe_tdl_entries[t] - 1));
		program->tdl_dmi[t * 3 + 1] =
			cpu_to_le32((u32)iova + offsetof(struct icp_ipe_iq_program, tdl_lut) +
				    4 * offset);
		program->tdl_dmi[t * 3 + 2] = cpu_to_le32(0x6208 | ((t + 1) << 24));
		offset += icp_ipe_tdl_entries[t];
	}
}

/* Chroma suppression: 42 registers at 0x6668, the tables as halfword pairs. */
static __le32 *icp_ipe_cs_build(__le32 *p, const struct qcom_icp_ipe_cs *cs)
{
	const u16 *tables[] = { cs->knee, cs->weight, cs->threshold, cs->slope, cs->inverse };
	unsigned int t, i;

	p = icp_ipe_reg_cont(p, 0x6668, 8 * ARRAY_SIZE(tables) + 2);
	for (t = 0; t < ARRAY_SIZE(tables); t++)
		for (i = 0; i < 16; i += 2)
			*p++ = cpu_to_le32(tables[t][i] | ((u32)tables[t][i + 1] << 16));
	*p++ = cpu_to_le32(cs->q[0]);
	*p++ = cpu_to_le32(cs->q[1]);
	return p;
}

/* Grain LUTs: Y, Cb, Cr (DMI_CFG 0x7008, select 1..3). */
static void icp_ipe_gra_lut_build(struct icp_ipe_iq_program *program, u64 iova,
				  const struct qcom_icp_ipe_gra *gra)
{
	unsigned int t, i;

	for (t = 0; t < ICP_IPE_GRA_TABLES; t++) {
		for (i = 0; i < ICP_IPE_GRA_ENTRIES; i++)
			program->gra_lut[t * ICP_IPE_GRA_ENTRIES + i] = cpu_to_le32(gra->lut[t][i]);
		program->gra_dmi[t * 3] = cpu_to_le32(0x01000000 |
						      (4 * ICP_IPE_GRA_ENTRIES - 1));
		program->gra_dmi[t * 3 + 1] =
			cpu_to_le32((u32)iova + offsetof(struct icp_ipe_iq_program, gra_lut) +
				    4 * t * ICP_IPE_GRA_ENTRIES);
		program->gra_dmi[t * 3 + 2] = cpu_to_le32(0x7008 | ((t + 1) << 24));
	}
}

/*
 * ASF registers: 65 words from 0x6a68 without the gaps at 0x6ad4, 0x6ae8 and
 * 0x6b4c, written as four continuous runs.
 */
static __le32 *icp_ipe_asf_build(__le32 *p, const struct icp_ipe_asf *asf)
{
	static const struct {
		u16 offset;
		u8 first;
		u8 count;
	} runs[] = {
		{ 0x6a68, 0, 27 }, { 0x6ad8, 27, 4 }, { 0x6aec, 31, 24 }, { 0x6b50, 55, 10 },
	};
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(runs); i++) {
		p = icp_ipe_reg_cont(p, runs[i].offset, runs[i].count);
		for (j = 0; j < runs[i].count; j++)
			*p++ = cpu_to_le32(asf->reg[runs[i].first + j]);
	}
	return p;
}

/*
 * ASF LUT: nine DMI uploads (DMI_CFG 0x6a08, RAM select 1..9). Each table
 * word packs up to four table rows, lowest byte first: layer 1 and layer 2
 * rows 0..3 and 6..9 share a word (tables 1 and 4), the other layer rows get
 * a word each (tables 2, 3, 5, 6), chroma gradient and contrast take two rows
 * each (tables 7, 8) and the skin table pairs its two rows (table 9).
 */
static void icp_ipe_asf_lut_build(struct icp_ipe_iq_program *program, u64 iova,
				  const struct icp_ipe_asf *asf)
{
	static const struct {
		u8 row[4];
		u8 rows;
	} tables[ICP_IPE_ASF_DMI_TABLES] = {
		{ { 0, 1, 2, 3 }, 4 }, { { 4 }, 1 }, { { 5 }, 1 }, { { 6, 7, 8, 9 }, 4 },
		{ { 10 }, 1 }, { { 11 }, 1 }, { { 12, 13 }, 2 }, { { 14, 15 }, 2 },
		{ { 16, 17 }, 2 },
	};
	unsigned int t, i, r, words, offset = 0;

	for (t = 0; t < ICP_IPE_ASF_DMI_TABLES; t++) {
		words = t == ICP_IPE_ASF_DMI_TABLES - 1 ? ICP_IPE_ASF_SKIN_ENTRIES :
							  ICP_IPE_ASF_LUT_SIZE;
		for (i = 0; i < words; i++) {
			u32 value = 0;

			for (r = 0; r < tables[t].rows; r++)
				value |= (u32)asf->lut[tables[t].row[r]][i] << (8 * r);
			program->asf_lut[offset + i] = cpu_to_le32(value);
		}
		program->asf_dmi[t * 3] = cpu_to_le32(0x01000000 | (4 * words - 1));
		program->asf_dmi[t * 3 + 1] =
			cpu_to_le32((u32)iova + offsetof(struct icp_ipe_iq_program, asf_lut) +
				    4 * offset);
		program->asf_dmi[t * 3 + 2] = cpu_to_le32(0x6a08 | ((t + 1) << 24));
		offset += words;
	}
}

/* LTM tables: thirteen DMI uploads (DMI_CFG 0x5c08, select 1..13). */
static void icp_ipe_ltm_build(struct icp_ipe_iq_program *program, u64 iova,
			      const struct icp_ipe_ltm *ltm)
{
	unsigned int t, offset = 0;

	memcpy(program->ltm_lut, ltm->lut, sizeof(ltm->lut));
	for (t = 0; t < ICP_IPE_LTM_TABLES; t++) {
		program->ltm_dmi[t * 3] =
			cpu_to_le32(0x01000000 | (4 * icp_ipe_ltm_tables[t].words - 1));
		program->ltm_dmi[t * 3 + 1] =
			cpu_to_le32((u32)iova + offsetof(struct icp_ipe_iq_program, ltm_lut) +
				    4 * offset);
		program->ltm_dmi[t * 3 + 2] = cpu_to_le32(0x5c08 | ((t + 1) << 24));
		offset += icp_ipe_ltm_tables[t].words;
	}
}

/* ANR registers: nine continuous runs (see struct icp_ipe_anr). */
static void icp_ipe_anr_build(__le32 *dst, const struct icp_ipe_anr *anr)
{
	static const struct {
		u16 offset;
		u8 count;
	} runs[ICP_IPE_ANR_RUNS] = {
		{ 0x1c70, 1 }, { 0x1c80, 32 }, { 0x1d00, 1 }, { 0x1d40, 12 }, { 0x1d70, 22 },
		{ 0x1dd0, 14 }, { 0x1e28, 45 }, { 0x1edc, 125 }, { 0x20f0, 75 },
	};
	__le32 *p = dst;
	const u32 *reg = anr->reg;
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(runs); i++) {
		p = icp_ipe_reg_cont(p, runs[i].offset, runs[i].count);
		for (j = 0; j < runs[i].count; j++)
			*p++ = cpu_to_le32(*reg++);
	}
}

/* Byte lengths of the pre-LTM and post-LTM register streams. */
static void icp_ipe_iq_program_build(struct icp_ipe_iq_program *program, u64 iova,
				     const struct icp_ipe_iq *iq,
				     size_t *pre_bytes, size_t *post_bytes)
{
	__le32 *p;

	memset(program, 0, sizeof(*program));
	p = program->pre;
	if (iq->cac_enable)
		p = icp_ipe_cac_build(p, &iq->cac);
	if (iq->cst_enable)
		p = icp_ipe_cst_build(p, &iq->cst);
	*pre_bytes = (p - program->pre) * sizeof(*p);
	p = program->post;
	if (iq->ccm_enable) {
		icp_ipe_ccm_build((struct icp_ipe_ccm_program *)p, &iq->ccm);
		p += sizeof(struct icp_ipe_ccm_program) / sizeof(*p);
	}
	if (iq->tdl_enable)
		p = icp_ipe_tdl_build(p, &iq->tdl);
	if (iq->cv_enable)
		p = icp_ipe_cv_build(p, &iq->cv);
	if (iq->cs_enable)
		p = icp_ipe_cs_build(p, &iq->cs);
	if (iq->asf_enable)
		p = icp_ipe_asf_build(p, &iq->asf);
	*post_bytes = (p - program->post) * sizeof(*p);
	if (iq->glut_enable)
		icp_ipe_glut_build(program, iova, &iq->glut);
	if (iq->tdl_enable)
		icp_ipe_tdl_lut_build(program, iova, &iq->tdl);
	if (iq->gra_enable)
		icp_ipe_gra_lut_build(program, iova, &iq->gra);
	if (iq->asf_enable)
		icp_ipe_asf_lut_build(program, iova, &iq->asf);
	if (iq->anr_enable) {
		unsigned int i;

		icp_ipe_anr_build(program->anr, &iq->anr);
		for (i = 0; i < ICP_IPE_NUM_DS; i++)
			icp_ipe_anr_build(program->anr_dc[i], &iq->anr_dc[i]);
	}
	if (iq->ltm_enable && iq->ltm.params[ICP_IPE_LTM_EN])
		icp_ipe_ltm_build(program, iova, &iq->ltm);
	if (iq->tf_enable)
		icp_ipe_tf_build(program->tf, &iq->tf);
}

/* Video: TF over DS4 and DS16, and the ICA2 tables (DMI_CFG 0x1608, select 1..3). */
static void icp_ipe_video_program_build(struct icp_ipe_iq_program *program, u64 iova,
					const struct icp_ipe_iq *iq)
{
	static const u16 words[3] = {
		ICP_IPE_ICA2_LUT_WORDS, ICP_IPE_ICA2_GRID_WORDS, ICP_IPE_ICA2_GRID_WORDS,
	};
	unsigned int i, offset = 0;

	for (i = 0; i < ARRAY_SIZE(iq->tf_dc); i++)
		icp_ipe_tf_build(program->tf_dc[i], &iq->tf_dc[i]);
	for (i = 0; i < ICP_IPE_ICA2_LUT_WORDS; i++)
		program->ica2_lut[i] = cpu_to_le32(iq->ica2_lut[i]);
	for (i = 0; i < ARRAY_SIZE(words); i++) {
		program->ica2_dmi[i * 3] = cpu_to_le32(0x01000000 | (4 * words[i] - 1));
		program->ica2_dmi[i * 3 + 1] =
			cpu_to_le32((u32)iova + offsetof(struct icp_ipe_iq_program, ica2_lut) +
				    4 * offset);
		program->ica2_dmi[i * 3 + 2] = cpu_to_le32(0x1608 | ((i + 1) << 24));
		offset += words[i];
	}
}

static u64 icp_ipe_base_length(u64 iova, size_t bytes)
{
	return iova | ((u64)(bytes - 1) << 44);
}

static void icp_ipe_program_set(struct icp_ipe_program_array *array, u32 type,
				u64 iova, size_t bytes)
{
	struct icp_ipe_program *program = &array->program[le32_to_cpu(array->count)];

	array->count = cpu_to_le32(le32_to_cpu(array->count) + 1);
	program->type = cpu_to_le32(type);
	program->base_length = cpu_to_le64(icp_ipe_base_length(iova, bytes));
}

static int icp_ipe_config_validate(const struct icp_ipe_config *config)
{
	if (!config || config->width < 2 || config->width > 4624 ||
	    config->height < 2 || config->height > 4096 ||
	    (config->width | config->height) & 1 ||
	    config->stride < config->width || config->stride > ALIGN(config->width, 64) ||
	    !IS_ALIGNED(config->stride, 16))
		return -EINVAL;
	if (config->still && (config->width != ICP_IPE_STILL_WIDTH ||
			      config->height != ICP_IPE_STILL_HEIGHT ||
			      config->stride != ICP_IPE_STILL_WIDTH || config->tf_enable))
		return -EINVAL;
	if (config->video && (config->still || !config->tf_enable ||
			      config->width != le32_to_cpu(config->video->width) ||
			      config->height != le32_to_cpu(config->video->height)))
		return -EINVAL;

	return 0;
}

static void icp_ipe_image_init(struct icp_ipe_image_descriptor *image,
			       const struct icp_ipe_config *config)
{
	image->info.format = cpu_to_le32(ICP_IPE_FORMAT_LINEAR_NV12);
	image->info.width = cpu_to_le32(config->width);
	image->info.height = cpu_to_le32(config->height);
	image->plane[0].stride = cpu_to_le32(config->stride);
	image->plane[0].height = cpu_to_le32(config->height);
	image->plane[1].stride = cpu_to_le32(config->stride);
	image->plane[1].height = cpu_to_le32(config->height / 2);
}

/* PD10 strides as the VFE has them, UBWC TP10 sizes as in msm_media_info.h. */
struct icp_ipe_video_layout icp_ipe_video_layout(u32 width, u32 height)
{
	struct icp_ipe_video_layout layout;
	const u32 tiles = ALIGN(DIV_ROUND_UP(width, 48), 64);
	unsigned int i;

	layout.stride = roundup(width, 192) * 4 / 3;
	layout.stride = ALIGN(layout.stride, 256);
	layout.lines = ALIGN(height, 32);
	for (i = 0; i < ARRAY_SIZE(layout.meta); i++)
		layout.meta[i] = ALIGN(tiles * ALIGN(DIV_ROUND_UP(height >> i, 4), 16), SZ_4K);
	for (i = 0; i < ARRAY_SIZE(layout.ds); i++) {
		/* whole 2x2 blocks: stock has 86 rows for 1352 / 16 */
		width = ALIGN(DIV_ROUND_UP(width, 4), 2);
		height = ALIGN(DIV_ROUND_UP(height, 4), 2);
		layout.ds[i].width = width;
		layout.ds[i].height = height;
		layout.ds[i].stride = roundup(width * 4, 192);
		layout.ds[i].lines = ALIGN(height / 2, 4);
		layout.ds[i].size = layout.ds[i].stride * layout.ds[i].lines;
	}
	layout.y = layout.meta[0];
	layout.meta_c = layout.y + layout.stride * layout.lines;
	layout.c = layout.meta_c + layout.meta[1];
	layout.ref_ds[0] = layout.c + layout.stride * layout.lines / 2;
	layout.ref_ds[1] = layout.ref_ds[0] + layout.ds[0].size;
	layout.size = layout.ref_ds[1] + layout.ds[1].size;
	return layout;
}

static void icp_ipe_video_config(struct icp_ipe_config_io *dst,
				 const struct icp_ipe_config *config)
{
	static const u8 ref[] = { ICP_IPE_INPUT_FULL_REF, ICP_IPE_OUTPUT_FULL_REF };
	static const u8 group[] = {
		ICP_IPE_INPUT_FULL, ICP_IPE_INPUT_FULL_REF, ICP_IPE_OUTPUT_FULL_REF,
	};
	const struct icp_ipe_video_layout layout = icp_ipe_video_layout(config->width,
									config->height);
	struct icp_ipe_image_descriptor *image;
	unsigned int i, k;

	icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_DISPLAY], config);
	for (k = 0; k < ARRAY_SIZE(ref); k++) {
		image = &dst->data.image[ref[k]];
		image->info.format = cpu_to_le32(ICP_IPE_FORMAT_UBWC_TP10);
		image->info.width = cpu_to_le32(config->width);
		image->info.height = cpu_to_le32(config->height);
		for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
			image->plane[i].stride = cpu_to_le32(layout.stride);
			image->plane[i].height = cpu_to_le32(layout.lines >> i);
			image->metadata[i].stride = cpu_to_le32(1024);
			image->metadata[i].height = cpu_to_le32(layout.meta[i] / 1024);
		}
	}
	/* DS4 and DS16 follow the full image in each port group. */
	for (k = 0; k < ARRAY_SIZE(layout.ds); k++) {
		for (i = 0; i < ARRAY_SIZE(group); i++) {
			image = &dst->data.image[group[i] + 1 + k];
			image->info.format = cpu_to_le32(ICP_IPE_FORMAT_PD10);
			image->info.width = cpu_to_le32(layout.ds[k].width);
			image->info.height = cpu_to_le32(layout.ds[k].height);
			image->plane[0].stride = cpu_to_le32(layout.ds[k].stride);
			image->plane[0].height = cpu_to_le32(layout.ds[k].lines);
		}
	}
}

int icp_ipe_config_build(struct icp_ipe_config_io *dst,
			 const struct icp_ipe_config *config, u64 user_arg)
{
	int ret;

	if (!dst)
		return -EINVAL;

	ret = icp_ipe_config_validate(config);
	if (ret)
		return ret;

	memset(dst, 0, sizeof(*dst));
	icp_ipe_image_init(&dst->data.image[ICP_IPE_INPUT_FULL], config);
	if (config->video) {
		icp_ipe_video_config(dst, config);
	} else if (config->still) {
		static const u16 ds[ICP_IPE_NUM_DS][4] = {
			{ 1156, 868, 4800, 436 }, { 290, 218, 1344, 112 }, { 74, 56, 384, 28 },
		};
		const struct icp_ipe_config display = {
			.width = ICP_IPE_STILL_DISPLAY_WIDTH,
			.height = ICP_IPE_STILL_DISPLAY_HEIGHT,
			.stride = ICP_IPE_STILL_DISPLAY_WIDTH,
		};
		unsigned int i;

		for (i = 0; i < ICP_IPE_NUM_DS; i++) {
			struct icp_ipe_image_descriptor *image =
				&dst->data.image[ICP_IPE_INPUT_DS4 + i];

			image->info.format = cpu_to_le32(ICP_IPE_FORMAT_PD10);
			image->info.width = cpu_to_le32(ds[i][0]);
			image->info.height = cpu_to_le32(ds[i][1]);
			image->plane[0].stride = cpu_to_le32(ds[i][2]);
			image->plane[0].height = cpu_to_le32(ds[i][3]);
		}
		icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_DISPLAY], &display);
		icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_VIDEO], config);
	} else {
		icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_DISPLAY], config);
	}
	if (config->tf_enable && !config->video) {
		icp_ipe_image_init(&dst->data.image[ICP_IPE_INPUT_FULL_REF], config);
		icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_FULL_REF], config);
	}
	dst->data.max_batch = cpu_to_le32(1);
	dst->user_arg = cpu_to_le64(user_arg);

	return 0;
}

static int icp_ipe_buffer_validate(const struct icp_ipe_buffer *buffer,
				 size_t minimum, u32 alignment, bool cpu_access)
{
	u64 end;
	unsigned long cpu_end;

	if (!minimum)
		return buffer->vaddr || buffer->iova || buffer->size ? -EINVAL : 0;

	if (buffer->size < minimum)
		return -ENOSPC;
	if (!buffer->iova || !IS_ALIGNED(buffer->iova, alignment) ||
	    (cpu_access && (!buffer->vaddr ||
			   !IS_ALIGNED((unsigned long)buffer->vaddr, 8))))
		return -EINVAL;
	if (buffer->size > U32_MAX ||
	    check_add_overflow(buffer->iova, (u64)buffer->size, &end) ||
	    end > (u64)U32_MAX + 1 ||
	    (buffer->vaddr && check_add_overflow((unsigned long)buffer->vaddr,
					       buffer->size, &cpu_end)))
		return -ERANGE;

	return 0;
}

static bool icp_ipe_buffers_overlap(const struct icp_ipe_buffer *a,
				    const struct icp_ipe_buffer *b)
{
	unsigned long av = (unsigned long)a->vaddr;
	unsigned long bv = (unsigned long)b->vaddr;

	if (!a->size || !b->size)
		return false;
	if (a->iova < b->iova + b->size && b->iova < a->iova + a->size)
		return true;

	return av && bv && av < bv + b->size && bv < av + a->size;
}

static int icp_ipe_video_preflight(const struct icp_ipe_config *config,
				   const struct icp_ipe_requirements *requirements,
				   const struct icp_ipe_frame_buffers *b,
				   const struct icp_ipe_iq *iq,
				   const struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_video_layout layout = icp_ipe_video_layout(config->width,
									config->height);
	const size_t luma = (size_t)config->stride * config->height;
	const struct {
		const struct icp_ipe_buffer *buffer;
		size_t minimum;
		u32 alignment;
		bool cpu;
	} all[] = {
		{ &b->package, sizeof(struct icp_ipe_frame_package), 8, true },
		{ &b->iq, sizeof(struct icp_ipe_iq_settings), 8, true },
		{ &b->stripes, info->bytes, 8, true },
		{ &b->iq_program, sizeof(struct icp_ipe_iq_program), 8, true },
		{ &b->scratch, requirements->scratch_bytes, 64 },
		{ &b->cdm, max(requirements->cdm_bytes, info->cdm_bytes), 32 },
		{ &b->input[0], luma, 64 }, { &b->input[1], luma / 2, 64 },
		{ &b->output[0], luma, 64 }, { &b->output[1], luma / 2, 64 },
		{ &b->ds[0], layout.ds[0].size, 64 },
		{ &b->ds[1], layout.ds[1].size, 64 },
		{ &b->video_ref_output, layout.size, 64 },
		{ &b->video_ref_input, layout.size, 64 },
	};
	unsigned int i, j;
	int ret;

	/* The template's modules; grain is off in the stock preview. */
	if (!iq->cst_enable || !iq->ccm_enable || !iq->anr_enable || !iq->ltm_enable ||
	    !iq->tf_enable || !iq->tf_dc[0].params[0] || !iq->tf_dc[1].params[0] ||
	    !iq->anr_dc[0].params[0] || !iq->anr_dc[1].params[0] || iq->gra_enable)
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(all); i++) {
		ret = icp_ipe_buffer_validate(all[i].buffer, all[i].minimum, all[i].alignment,
					      all[i].cpu);
		if (ret)
			return ret;
		for (j = 0; j < i; j++) {
			/* The first frame reads the pyramid it writes. */
			if (b->tf_first && all[j].buffer == &b->video_ref_output &&
			    all[i].buffer == &b->video_ref_input)
				continue;
			if (icp_ipe_buffers_overlap(all[i].buffer, all[j].buffer))
				return -EINVAL;
		}
	}
	return 0;
}

static int icp_ipe_frame_preflight(const struct icp_ipe_config *config,
				  const struct icp_ipe_requirements *requirements,
				  const struct icp_ipe_frame_buffers *buffers,
				  const struct icp_ipe_iq *iq,
				  struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_buffer *all[14];
	size_t luma, chroma;
	unsigned int i, j;
	int ret;

	ret = icp_ipe_config_validate(config);
	if (ret || !requirements || !buffers)
		return ret ?: -EINVAL;

	ret = icp_ipe_iq_validate(iq);
	if (ret)
		return ret;

	/* A size query runs no vendor code and never writes a stripe buffer. */
	{
		struct icp_ipe_stripe_params params;

		if (!!config->video != (iq && iq->video))
			return -EINVAL;
		/* The still runs TF without history. */
		if (!!config->tf_enable != (iq && iq->tf_enable && !config->still))
			return -EINVAL;
		icp_ipe_iq_stripe_params(iq, &params);
		/* The stripes would leave LTM IP off while its register enables it. */
		if (!config->still && !config->video && (params.flags & ICP_IPE_STRIPE_LTM) &&
		    !icp_ipe_stripe_ltm_ip(config->width, config->height))
			return -EINVAL;
		if (!config->still && iq && iq->tf_enable &&
		    (iq->tf.params[33] || iq->tf.params[34]))
			return -EINVAL;
		ret = icp_ipe_stripe_build(config, iq, NULL, 0, buffers->tf_first, info);
	}
	if (ret != -ENOSPC)
		return ret ?: -EINVAL;
	if (!info->bytes || info->bytes > U32_MAX ||
	    info->used_bytes > info->bytes || !info->cdm_bytes || !info->stripes)
		return -EINVAL;

	if (config->video)
		return icp_ipe_video_preflight(config, requirements, buffers, iq, info);

	luma = (size_t)config->stride * config->height;
	chroma = luma / 2;
	all[0] = &buffers->package;
	all[1] = &buffers->iq;
	all[2] = &buffers->stripes;
	all[3] = &buffers->scratch;
	all[4] = &buffers->cdm;
	all[5] = &buffers->input[0];
	all[6] = &buffers->input[1];
	all[7] = &buffers->output[0];
	all[8] = &buffers->output[1];
	all[9] = &buffers->iq_program;
	all[10] = &buffers->reference_input[0];
	all[11] = &buffers->reference_input[1];
	all[12] = &buffers->reference_output[0];
	all[13] = &buffers->reference_output[1];

	for (i = 0; i < ARRAY_SIZE(all); i++) {
		size_t minimum;
		u32 alignment = 64;

		switch (i) {
		case 0:
			minimum = sizeof(struct icp_ipe_frame_package);
			alignment = 8;
			break;
		case 1:
			minimum = sizeof(struct icp_ipe_iq_settings);
			alignment = 8;
			break;
		case 2:
			minimum = info->bytes;
			alignment = 8;
			break;
		case 3:
			minimum = requirements->scratch_bytes;
			break;
		case 4:
			minimum = max(requirements->cdm_bytes, info->cdm_bytes);
			alignment = 32;
			break;
		case 9:
			minimum = icp_ipe_iq_active(iq) ? sizeof(struct icp_ipe_iq_program) : 0;
			alignment = 8;
			break;
		default:
			if (i >= 10 && !config->tf_enable)
				minimum = 0;
			else if (i == 5 || i == 7 || i == 10 || i == 12)
				minimum = luma;
			else
				minimum = chroma;
			break;
		}
		ret = icp_ipe_buffer_validate(all[i], minimum, alignment, i < 3 || i == 9);
		if (ret)
			return ret;
	}

	/* Borrowed allocation extents must not alias firmware working memory. */
	for (i = 0; i < ARRAY_SIZE(all); i++)
		for (j = i + 1; j < ARRAY_SIZE(all); j++) {
			/* A first TF job uses the current input as its reference. */
			if ((i == 5 || i == 6) && j == i + 5 &&
			    all[i]->iova == all[j]->iova && all[i]->size == all[j]->size)
				continue;
			if (icp_ipe_buffers_overlap(all[i], all[j]))
				return -EINVAL;
		}

	if (config->still) {
		const struct icp_ipe_buffer *extra[ICP_IPE_NUM_DS + ICP_IPE_NUM_PLANES] = {
			&buffers->ds[0], &buffers->ds[1], &buffers->ds[2],
			&buffers->display[0], &buffers->display[1],
		};
		static const u32 bytes[] = {
			ICP_IPE_STILL_DS4_SIZE, ICP_IPE_STILL_DS16_SIZE, ICP_IPE_STILL_DS64_SIZE,
			ICP_IPE_STILL_DISPLAY_WIDTH * ICP_IPE_STILL_DISPLAY_HEIGHT,
			ICP_IPE_STILL_DISPLAY_WIDTH * ICP_IPE_STILL_DISPLAY_HEIGHT / 2,
		};

		for (i = 0; i < ARRAY_SIZE(extra); i++) {
			ret = icp_ipe_buffer_validate(extra[i], bytes[i], 32, false);
			if (ret)
				return ret;
			for (j = 0; j < ARRAY_SIZE(all); j++)
				if (icp_ipe_buffers_overlap(extra[i], all[j]))
					return -EINVAL;
			for (j = i + 1; j < ARRAY_SIZE(extra); j++)
				if (icp_ipe_buffers_overlap(extra[i], extra[j]))
					return -EINVAL;
		}
	}

	return 0;
}

static void icp_ipe_iq_init(struct icp_ipe_iq_settings *iq,
			    const struct icp_ipe_config *config,
			    const struct icp_ipe_iq *stages, bool tf_first)
{
	struct icp_ipe_zoom_window *zoom = &iq->ica[0].zoom;
	bool active = icp_ipe_iq_active(stages);
	unsigned int i;

	if (config->video)
		memcpy(iq, config->video->iq, sizeof(*iq));
	else if (config->still)
		memcpy(iq, config->still->iq, sizeof(*iq));
	else
		memset(iq, 0, sizeof(*iq));
	if ((config->still || config->video) && active && stages->anr_enable) {
		unsigned int p;

		for (p = 0; p < ICP_IPE_NUM_DS; p++)
			for (i = 0; i < ICP_IPE_ANR_PARAMS; i++)
				iq->disabled_anr_passes[p][i] =
					cpu_to_le32(stages->anr_dc[p].params[i]);
	}
	/* Video: both ICA blocks are the template's. */
	if (active && !config->video)
		for (i = 0; i < ICP_IPE_ICA_WORDS; i++)
			(&iq->ica[0].y_interpolation)[i] = cpu_to_le32(stages->ica1[i]);
	if (!config->video) {
		zoom->full_width = cpu_to_le32(config->width);
		zoom->full_height = cpu_to_le32(config->height);
		zoom->width = cpu_to_le32(config->width);
		zoom->height = cpu_to_le32(config->height);
		iq->video_clamp.luma_max = cpu_to_le32(255);
		iq->video_clamp.chroma_max = cpu_to_le32(255);
		iq->display_clamp = iq->video_clamp;
	} else if (tf_first) {
		memset(&iq->ica[1].zoom, 0, sizeof(iq->ica[1].zoom));
	}
	/* As the original with the correction on; the firmware reads the first word. */
	if (active && stages->cac_enable)
		for (i = 0; i < ARRAY_SIZE(iq->cac_enable); i++)
			iq->cac_enable[i] = cpu_to_le32(1);
	iq->color_transform_enable = cpu_to_le32(active && stages->cst_enable);
	iq->color_correct_enable = cpu_to_le32(active && stages->ccm_enable);
	iq->gamma_enable = cpu_to_le32(active && stages->glut_enable);
	iq->chroma_enhancement_enable = cpu_to_le32(active && stages->cv_enable);
	if (active && stages->asf_enable)
		for (i = 0; i < ICP_IPE_ASF_PARAMS; i++)
			iq->asf[i] = cpu_to_le32(stages->asf.params[i]);
	if (active && stages->anr_enable)
		for (i = 0; i < ICP_IPE_ANR_PARAMS; i++)
			iq->anr[i] = cpu_to_le32(stages->anr.params[i]);
	iq->tdl_enable = cpu_to_le32(active && stages->tdl_enable);
	iq->chroma_suppression_enable = cpu_to_le32(active && stages->cs_enable);
	if (active && stages->gra_enable) {
		const struct qcom_icp_ipe_gra *gra = &stages->gra;
		const u32 grain[] = { 1, gra->dither_c, gra->dither_y, gra->strength,
				      gra->frame_seed, gra->seed[0], gra->seed[1] };

		for (i = 0; i < ARRAY_SIZE(grain); i++)
			iq->grain[i] = cpu_to_le32(grain[i]);
	}
	if (active && stages->ltm_enable)
		for (i = 0; i < ICP_IPE_LTM_PARAMS; i++)
			iq->ltm[i] = cpu_to_le32(stages->ltm.params[i]);
	if (active && stages->tf_enable) {
		__le32 *ica = &iq->ica[1].y_interpolation;

		for (i = 0; i < ICP_IPE_TF_PARAMS; i++)
			iq->tf[0][i] = cpu_to_le32(stages->tf.params[i]);
		for (i = 0; i < ICP_IPE_TF_REFINEMENT; i++)
			iq->refinement[i] = cpu_to_le32(stages->tf.refinement[i]);
		/* ICA2 fetches the reference: the previous unzoomed frame (CamX: previous crop). */
		if (config->video)
			for (i = 0; i < ICP_IPE_TF_PARAMS; i++) {
				iq->tf[1][i] = cpu_to_le32(stages->tf_dc[0].params[i]);
				iq->tf[2][i] = cpu_to_le32(stages->tf_dc[1].params[i]);
			}
		if (!config->still && !config->video) {
			iq->ica[1].zoom = *zoom;
			for (i = 0; i < ICP_IPE_ICA_WORDS; i++)
				ica[i] = cpu_to_le32(stages->tf.ica[i]);
		}
	}
}

/* Were the stripes made for these settings? */
static bool icp_ipe_video_fits(const struct icp_ipe_video_stripes *stripes, const __le32 *iq)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(stripes->word); i++) {
		u32 index = le32_to_cpu(stripes->word[i].index);

		if (index >= sizeof(struct icp_ipe_iq_settings) / sizeof(*iq) ||
		    iq[index] != stripes->word[i].value)
			return false;
	}
	return true;
}

static bool icp_ipe_iq_valid(const struct icp_ipe_iq_settings *iq,
			     const struct icp_ipe_config *config,
			     const struct icp_ipe_iq *stages, bool tf_first)
{
	struct icp_ipe_iq_settings *expected;
	bool valid;

	expected = kmalloc_obj(*expected);
	if (!expected)
		return false;
	icp_ipe_iq_init(expected, config, stages, tf_first);
	valid = !memcmp(iq, expected, sizeof(*iq));
	kfree(expected);
	return valid;
}

static __le32 icp_ipe_array_offset(unsigned int index)
{
	return cpu_to_le32(index * sizeof(struct icp_ipe_program_array));
}

/*
 * Every array holds one SKIP program unless an enabled stage owns it. The
 * post-LTM GENERIC program precedes the gamma, 2D, ASF and grain LUT programs,
 * as in stock.
 * LUT programs keep uID 0: the firmware skips a repeated nonzero uID.
 */
static void icp_ipe_arrays_fill(struct icp_ipe_program_array *arrays,
				const struct icp_ipe_frame_buffers *buffers,
				const struct icp_ipe_iq *iq,
				const struct icp_ipe_config *config)
{
	struct icp_ipe_program_array *array;
	size_t pre_bytes = 0, post_bytes = 0;
	const size_t pre = offsetof(struct icp_ipe_iq_program, pre);
	const size_t post = offsetof(struct icp_ipe_iq_program, post);
	const size_t dmi = offsetof(struct icp_ipe_iq_program, glut_dmi);
	const size_t dmi_bytes = sizeof_field(struct icp_ipe_iq_program, glut_dmi);
	const size_t asf_dmi = offsetof(struct icp_ipe_iq_program, asf_dmi);
	const size_t asf_dmi_bytes = sizeof_field(struct icp_ipe_iq_program, asf_dmi);
	u64 iova = buffers->iq_program.iova;
	bool glut = icp_ipe_iq_active(iq) && iq->glut_enable;
	bool asf = icp_ipe_iq_active(iq) && iq->asf_enable;
	bool anr = icp_ipe_iq_active(iq) && iq->anr_enable;
	bool ltm = icp_ipe_iq_active(iq) && iq->ltm_enable &&
		iq->ltm.params[ICP_IPE_LTM_EN];
	bool tf = icp_ipe_iq_active(iq) && iq->tf_enable;
	bool tdl = icp_ipe_iq_active(iq) && iq->tdl_enable;
	bool gra = icp_ipe_iq_active(iq) && iq->gra_enable;
	unsigned int i;

	memset(arrays, 0, ICP_IPE_NUM_PROGRAM_ARRAYS * sizeof(*arrays));
	if (icp_ipe_iq_active(iq))
		icp_ipe_iq_program_build(buffers->iq_program.vaddr, iova, iq,
					 &pre_bytes, &post_bytes);
	if (config->video)
		icp_ipe_video_program_build(buffers->iq_program.vaddr, iova, iq);
	for (i = 0; i < ICP_IPE_NUM_PROGRAM_ARRAYS; i++) {
		array = &arrays[i];
		if (config->video && (i == ICP_IPE_ARRAY_TF_DC4 || i == ICP_IPE_ARRAY_TF_DC16)) {
			icp_ipe_program_set(array, ICP_IPE_PROGRAM_TF,
					    iova + offsetof(struct icp_ipe_iq_program, tf_dc) +
					    (i - ICP_IPE_ARRAY_TF_DC4) *
					    sizeof_field(struct icp_ipe_iq_program, tf),
					    sizeof_field(struct icp_ipe_iq_program, tf));
			continue;
		}
		if (config->video && i == ICP_IPE_ARRAY_ICA2) {
			icp_ipe_program_set(array, ICP_IPE_PROGRAM_ICA2_LUT,
					    iova + offsetof(struct icp_ipe_iq_program, ica2_dmi),
					    sizeof_field(struct icp_ipe_iq_program, ica2_dmi));
			continue;
		}
		if (((config->still && i <= ICP_IPE_ARRAY_ANR_DC64) ||
		     (config->video && i <= ICP_IPE_ARRAY_ANR_DC16)) &&
		    anr && i >= ICP_IPE_ARRAY_ANR_DC4) {
			unsigned int p = i - ICP_IPE_ARRAY_ANR_DC4;

			icp_ipe_program_set(array, ICP_IPE_PROGRAM_ANR,
					    iova + offsetof(struct icp_ipe_iq_program, anr_dc) +
					    p * sizeof_field(struct icp_ipe_iq_program, anr),
					    sizeof_field(struct icp_ipe_iq_program, anr));
			continue;
		}
		if (i == ICP_IPE_ARRAY_ANR_FULL && anr) {
			/* ANR full pass; the lower passes are SKIP unless it is a still. */
			icp_ipe_program_set(array, ICP_IPE_PROGRAM_ANR,
					    iova + offsetof(struct icp_ipe_iq_program, anr),
					    sizeof_field(struct icp_ipe_iq_program, anr));
			continue;
		}
		if (i == ICP_IPE_ARRAY_TF_FULL && tf) {
			icp_ipe_program_set(array, ICP_IPE_PROGRAM_TF,
					    iova + offsetof(struct icp_ipe_iq_program, tf),
					    sizeof_field(struct icp_ipe_iq_program, tf));
			continue;
		}
		if (i == ICP_IPE_ARRAY_PRE_LTM && (pre_bytes || ltm)) {
			if (pre_bytes)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_GENERIC, iova + pre,
						    pre_bytes);
			if (ltm)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_LTM_LUT,
						    iova + offsetof(struct icp_ipe_iq_program,
									    ltm_dmi),
						    sizeof_field(struct icp_ipe_iq_program,
								 ltm_dmi));
			continue;
		}
		if (i == ICP_IPE_ARRAY_POST_LTM && (post_bytes || glut || tdl || asf || gra)) {
			if (post_bytes)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_GENERIC, iova + post,
						    post_bytes);
			if (glut)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_GLUT_LUT, iova + dmi,
						    dmi_bytes);
			if (tdl)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_TDL_LUT,
						    iova + offsetof(struct icp_ipe_iq_program,
								    tdl_dmi),
						    sizeof_field(struct icp_ipe_iq_program,
								 tdl_dmi));
			if (asf)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_ASF_LUT,
						    iova + asf_dmi, asf_dmi_bytes);
			if (gra)
				icp_ipe_program_set(array, ICP_IPE_PROGRAM_GRA_LUT,
						    iova + offsetof(struct icp_ipe_iq_program,
								    gra_dmi),
						    sizeof_field(struct icp_ipe_iq_program,
								 gra_dmi));
			continue;
		}
		array->count = cpu_to_le32(1);
		array->program[0].type = cpu_to_le32(ICP_IPE_PROGRAM_SKIP);
	}
}

static int icp_ipe_array_validate(const struct icp_ipe_frame_buffers *buffers,
				 u32 base, __le32 selector, unsigned int index)
{
	const struct icp_ipe_frame_package *package = buffers->package.vaddr;
	const struct icp_ipe_program_array *array = &package->array[index];
	u32 offset = le32_to_cpu(selector);
	u32 address;

	/* The firmware adds this base even when the selector itself is zero. */
	if (selector != icp_ipe_array_offset(index) ||
	    check_add_overflow(base, offset, &address) ||
	    (u64)address + sizeof(*array) >
		buffers->package.iova + sizeof(*package))
		return -EINVAL;

	return 0;
}

/* Rebuild the expected programs and arrays; the device must get exactly these. */
static int icp_ipe_arrays_validate(const struct icp_ipe_program_array *arrays,
				   const struct icp_ipe_frame_buffers *buffers,
				   const struct icp_ipe_iq *iq,
				   const struct icp_ipe_config *config)
{
	struct icp_ipe_frame_buffers expected_buffers = *buffers;
	struct icp_ipe_program_array *expected;
	struct icp_ipe_iq_program *program = NULL;
	int ret = -ENOMEM;

	expected = kcalloc(ICP_IPE_NUM_PROGRAM_ARRAYS, sizeof(*expected), GFP_KERNEL);
	if (!expected)
		return -ENOMEM;
	if (icp_ipe_iq_active(iq)) {
		program = kmalloc_obj(*program);
		if (!program)
			goto free;
		expected_buffers.iq_program.vaddr = program;
	}
	icp_ipe_arrays_fill(expected, &expected_buffers, iq, config);
	ret = 0;
	if (memcmp(arrays, expected, ICP_IPE_NUM_PROGRAM_ARRAYS * sizeof(*expected)) ||
	    (program && memcmp(buffers->iq_program.vaddr, program, sizeof(*program))))
		ret = -EINVAL;
	kfree(program);
free:
	kfree(expected);
	return ret;
}

/* The video ports beyond the input and output planes. */
static void icp_ipe_video_addresses(struct icp_ipe_image_address *image,
				    const struct icp_ipe_config *config,
				    const struct icp_ipe_frame_buffers *buffers)
{
	const u32 ref[] = { buffers->video_ref_input.iova, buffers->video_ref_output.iova };
	static const u8 port[] = { ICP_IPE_INPUT_FULL_REF, ICP_IPE_OUTPUT_FULL_REF };
	const struct icp_ipe_video_layout layout = icp_ipe_video_layout(config->width,
									config->height);
	unsigned int i;

	image[ICP_IPE_INPUT_DS4].plane[0] = cpu_to_le32(buffers->ds[0].iova);
	image[ICP_IPE_INPUT_DS4 + 1].plane[0] = cpu_to_le32(buffers->ds[1].iova);
	for (i = 0; i < ARRAY_SIZE(port); i++) {
		struct icp_ipe_image_address *full = &image[port[i]];

		full->metadata[0] = cpu_to_le32(ref[i]);
		full->plane[0] = cpu_to_le32(ref[i] + layout.y);
		full->metadata[1] = cpu_to_le32(ref[i] + layout.meta_c);
		full->plane[1] = cpu_to_le32(ref[i] + layout.c);
		image[port[i] + 1].plane[0] = cpu_to_le32(ref[i] + layout.ref_ds[0]);
		image[port[i] + 2].plane[0] = cpu_to_le32(ref[i] + layout.ref_ds[1]);
	}
}

/* The stripes of a frame whose settings are in buffers->iq. */
static int icp_ipe_frame_stripes(const struct icp_ipe_config *config,
				 const struct icp_ipe_frame_buffers *buffers,
				 const struct icp_ipe_iq *iq, void *data, size_t size,
				 struct icp_ipe_stripe_info *info)
{
	struct icp_ipe_config fit = *config;

	if (config->video) {
		const struct icp_ipe_video *end = config->video + config->num_video;

		while (fit.video < end &&
		       !icp_ipe_video_fits(buffers->tf_first ? &fit.video->first :
							       &fit.video->later,
					   buffers->iq.vaddr))
			fit.video++;
		if (fit.video == end)
			return -EINVAL;
	}
	return icp_ipe_stripe_build(&fit, iq, data, size, buffers->tf_first, info);
}

int icp_ipe_frame_build(const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_frame_buffers *buffers,
			const struct icp_ipe_iq *iq,
			u32 request_id, u64 user_arg)
{
	struct icp_ipe_frame_package *package;
	struct icp_ipe_frame_data *frame;
	struct icp_ipe_frame_set *set;
	struct icp_ipe_stripe_info info;
	unsigned int i;
	int ret;

	ret = icp_ipe_frame_preflight(config, requirements, buffers, iq, &info);
	if (ret)
		return ret;

	icp_ipe_iq_init(buffers->iq.vaddr, config, iq, buffers->tf_first);
	ret = icp_ipe_frame_stripes(config, buffers, iq, buffers->stripes.vaddr,
				    buffers->stripes.size, &info);
	if (ret)
		return ret;

	package = buffers->package.vaddr;
	memset(package, 0, sizeof(*package));
	frame = &package->frame.data;
	set = &frame->frame_set[0];
	frame->striping = cpu_to_le32(buffers->stripes.iova);
	frame->iq_settings = cpu_to_le32(buffers->iq.iova);
	frame->scratch = cpu_to_le32(buffers->scratch.iova);
	frame->scratch_size = cpu_to_le32(buffers->scratch.size);
	frame->cdm = cpu_to_le32(buffers->cdm.iova);
	frame->cdm_size = cpu_to_le32(buffers->cdm.size);
	/* Exact Pixel ExecuteProcessRequest at 0x22ec34 also clears the target. */
	frame->max_cores = cpu_to_le32(1);
	frame->program_array_base = cpu_to_le32(buffers->package.iova +
					offsetof(struct icp_ipe_frame_package, array));
	frame->request_id = cpu_to_le32(request_id);
	frame->batch_count = cpu_to_le32(1);
	frame->pre_ltm_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_PRE_LTM);
	frame->post_ltm_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_POST_LTM);
	for (i = 0; i < 4; i++) {
		frame->anr_program_array[i] = icp_ipe_array_offset(i);
		frame->tf_program_array[i] = icp_ipe_array_offset(ICP_IPE_ARRAY_TF_FULL + i);
	}
	set->ica1_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_ICA1);
	set->ica2_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_ICA2);
	for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
		set->image[ICP_IPE_INPUT_FULL].plane[i] = cpu_to_le32(buffers->input[i].iova);
		set->image[config->still ? ICP_IPE_OUTPUT_VIDEO : ICP_IPE_OUTPUT_DISPLAY].plane[i] =
			cpu_to_le32(buffers->output[i].iova);
		if (config->still)
			set->image[ICP_IPE_OUTPUT_DISPLAY].plane[i] =
				cpu_to_le32(buffers->display[i].iova);
		set->image[ICP_IPE_INPUT_FULL_REF].plane[i] =
			cpu_to_le32(buffers->reference_input[i].iova);
		set->image[ICP_IPE_OUTPUT_FULL_REF].plane[i] =
			cpu_to_le32(buffers->reference_output[i].iova);
	}
	if (config->video)
		icp_ipe_video_addresses(set->image, config, buffers);
	if (config->still)
		for (i = 0; i < ICP_IPE_NUM_DS; i++)
			set->image[ICP_IPE_INPUT_DS4 + i].plane[0] =
				cpu_to_le32(buffers->ds[i].iova);
	icp_ipe_arrays_fill(package->array, buffers, iq, config);
	package->frame.user_arg = cpu_to_le64(user_arg);

	return 0;
}

int icp_ipe_frame_validate(const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_frame_buffers *buffers,
			   const struct icp_ipe_iq *iq)
{
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_frame_data *frame;
	const struct icp_ipe_frame_set *set;
	struct icp_ipe_stripe_info info;
	u32 base;
	unsigned int i, plane;
	int ret;

	ret = icp_ipe_frame_preflight(config, requirements, buffers, iq, &info);
	if (ret)
		return ret;
	if (!icp_ipe_iq_valid(buffers->iq.vaddr, config, iq, buffers->tf_first))
		return -EINVAL;
	{
		u8 *canonical = kvzalloc(info.bytes, GFP_KERNEL);

		if (!canonical)
			return -ENOMEM;
		ret = icp_ipe_frame_stripes(config, buffers, iq, canonical, info.bytes, &info);
		if (!ret && memcmp(buffers->stripes.vaddr, canonical, info.bytes))
			ret = -EINVAL;
		kvfree(canonical);
	}
	if (ret)
		return ret;

	package = buffers->package.vaddr;
	ret = icp_ipe_arrays_validate(package->array, buffers, iq, config);
	if (ret)
		return ret;
	frame = &package->frame.data;
	set = &frame->frame_set[0];
	base = le32_to_cpu(frame->program_array_base);
	if (le32_to_cpu(frame->striping) != buffers->stripes.iova ||
	    le32_to_cpu(frame->iq_settings) != buffers->iq.iova ||
	    le32_to_cpu(frame->scratch) != buffers->scratch.iova ||
	    le32_to_cpu(frame->scratch_size) != buffers->scratch.size ||
	    le32_to_cpu(frame->cdm) != buffers->cdm.iova ||
	    le32_to_cpu(frame->cdm_size) != buffers->cdm.size ||
	    base != buffers->package.iova + offsetof(struct icp_ipe_frame_package, array) ||
	    frame->ubwc_stats || frame->ubwc_stats_size ||
	    le32_to_cpu(frame->max_cores) != 1 || frame->target_completion_ns ||
	    le32_to_cpu(frame->batch_count) != 1 || package->frame.padding ||
	    memchr_inv(&frame->frame_set[1], 0, sizeof(frame->frame_set) - sizeof(*set)))
		return -EINVAL;

	ret = icp_ipe_array_validate(buffers, base, frame->pre_ltm_program_array,
				     ICP_IPE_ARRAY_PRE_LTM);
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, frame->post_ltm_program_array,
					     ICP_IPE_ARRAY_POST_LTM);
	for (i = 0; !ret && i < 4; i++) {
		ret = icp_ipe_array_validate(buffers, base, frame->anr_program_array[i], i);
		if (!ret)
			ret = icp_ipe_array_validate(buffers, base, frame->tf_program_array[i],
						     ICP_IPE_ARRAY_TF_FULL + i);
	}
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, set->ica1_program_array,
					     ICP_IPE_ARRAY_ICA1);
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, set->ica2_program_array,
					     ICP_IPE_ARRAY_ICA2);
	if (ret)
		return ret;

	if (config->video) {
		struct icp_ipe_image_address *want;

		want = kzalloc_objs(*want, ICP_IPE_NUM_PORTS);
		if (!want)
			return -ENOMEM;
		icp_ipe_video_addresses(want, config, buffers);
		for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
			want[ICP_IPE_INPUT_FULL].plane[i] = cpu_to_le32(buffers->input[i].iova);
			want[ICP_IPE_OUTPUT_DISPLAY].plane[i] =
				cpu_to_le32(buffers->output[i].iova);
		}
		ret = memcmp(set->image, want, ICP_IPE_NUM_PORTS * sizeof(*want)) ? -EINVAL : 0;
		kfree(want);
		return ret;
	}

	for (i = 0; i < ICP_IPE_NUM_PORTS; i++) {
		const struct icp_ipe_image_address *image = &set->image[i];

		for (plane = 0; plane < ICP_IPE_NUM_PLANES; plane++) {
			u64 expected = 0;

			if (i == ICP_IPE_INPUT_FULL)
				expected = buffers->input[plane].iova;
			else if (config->still && i >= ICP_IPE_INPUT_DS4 &&
				 i < ICP_IPE_INPUT_DS4 + ICP_IPE_NUM_DS)
				expected = plane ? 0 : buffers->ds[i - ICP_IPE_INPUT_DS4].iova;
			else if (i == ICP_IPE_OUTPUT_DISPLAY)
				expected = config->still ? buffers->display[plane].iova :
							   buffers->output[plane].iova;
			else if (i == ICP_IPE_OUTPUT_VIDEO && config->still)
				expected = buffers->output[plane].iova;
			else if (i == ICP_IPE_INPUT_FULL_REF && config->tf_enable)
				expected = buffers->reference_input[plane].iova;
			else if (i == ICP_IPE_OUTPUT_FULL_REF && config->tf_enable)
				expected = buffers->reference_output[plane].iova;
			if (le32_to_cpu(image->plane[plane]) != expected || image->metadata[plane])
				return -EINVAL;
		}
	}

	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-ipe-test.c"
#endif
