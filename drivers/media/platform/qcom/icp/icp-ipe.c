// SPDX-License-Identifier: GPL-2.0-only
/* Pixel Titan170 firmware payload construction; no userspace command ABI. */

#include <linux/unaligned.h>
#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/stddef.h>
#include <linux/string.h>

#include <asm/byteorder.h>

#include "icp-bps-job.h"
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

/* As recorded from stock photos of each camera. Chroma stays Cb first, unlike there. */
#define ICP_IPE_MF_LINEAR(w, h) {						\
	.format = ICP_IPE_FORMAT_LINEAR_NV12, .width = w, .height = h,		\
	.stride = { w, w }, .rows = { h, (h) / 2 },				\
	.offset = { 0, (w) * (h) }, .size = (w) * (h) * 3 / 2,			\
}

/* Metadata of the luma, luma, metadata of the chroma, chroma, each on a page of its own. */
#define ICP_IPE_MF_PAGES(stride, rows)	ALIGN((stride) * (rows), SZ_4K)
#define ICP_IPE_MF_TILED(w, h, s, y, c, m, my, mc) {				\
	.format = ICP_IPE_FORMAT_UBWC_TP10, .width = w, .height = h,		\
	.stride = { s, s }, .rows = { y, c },					\
	.meta_stride = { m, m }, .meta_rows = { my, mc },			\
	.offset = {								\
		ICP_IPE_MF_PAGES(m, my),					\
		ICP_IPE_MF_PAGES(m, my) + ICP_IPE_MF_PAGES(s, y) + ICP_IPE_MF_PAGES(m, mc), \
	},									\
	.meta_offset = { 0, ICP_IPE_MF_PAGES(m, my) + ICP_IPE_MF_PAGES(s, y) },	\
	.size = ICP_IPE_MF_PAGES(m, my) + ICP_IPE_MF_PAGES(s, y) +		\
		ICP_IPE_MF_PAGES(m, mc) + ICP_IPE_MF_PAGES(s, c),		\
}

#define ICP_IPE_MF_PLANE(w, h, s, r) {						\
	.format = ICP_IPE_FORMAT_PD10, .width = w, .height = h,			\
	.stride = { s }, .rows = { r }, .size = (s) * (r),			\
}

/* The sizes of icp_bps_modes_frame. */
static const struct icp_ipe_mf_layout
icp_ipe_mf_layouts[ICP_MF_NUM_MODES][ICP_IPE_MF_NUM_IMAGES] = {
	{
		[ICP_IPE_MF_NV12] = ICP_IPE_MF_LINEAR(4624, 3468),
		[ICP_IPE_MF_AVERAGE] = ICP_IPE_MF_TILED(4624, 3468, 6400, 3472, 1744, 2048, 56, 28),
		[ICP_IPE_MF_DS4] = ICP_IPE_MF_PLANE(1156, 868, 4800, 436),
		[ICP_IPE_MF_DS16] = ICP_IPE_MF_PLANE(290, 218, 1344, 112),
		[ICP_IPE_MF_DS64] = ICP_IPE_MF_PLANE(74, 56, 384, 28),
		[ICP_IPE_MF_MERGED] = ICP_IPE_MF_PLANE(4624, 3468, 18624, 1736),
	}, {
		[ICP_IPE_MF_NV12] = ICP_IPE_MF_LINEAR(4000, 3000),
		[ICP_IPE_MF_AVERAGE] = ICP_IPE_MF_TILED(4000, 3000, 5376, 3008, 1504, 2048, 48, 24),
		[ICP_IPE_MF_DS4] = ICP_IPE_MF_PLANE(1000, 750, 4032, 376),
		[ICP_IPE_MF_DS16] = ICP_IPE_MF_PLANE(250, 188, 1152, 96),
		[ICP_IPE_MF_DS64] = ICP_IPE_MF_PLANE(64, 48, 384, 24),
		[ICP_IPE_MF_MERGED] = ICP_IPE_MF_PLANE(4000, 3000, 16128, 1500),
	}, {
		[ICP_IPE_MF_NV12] = ICP_IPE_MF_LINEAR(3264, 2448),
		[ICP_IPE_MF_AVERAGE] = ICP_IPE_MF_TILED(3264, 2448, 4352, 2448, 1232, 2048, 40, 20),
		[ICP_IPE_MF_DS4] = ICP_IPE_MF_PLANE(816, 612, 3264, 308),
		[ICP_IPE_MF_DS16] = ICP_IPE_MF_PLANE(204, 154, 960, 80),
		[ICP_IPE_MF_DS64] = ICP_IPE_MF_PLANE(52, 40, 384, 20),
		[ICP_IPE_MF_MERGED] = ICP_IPE_MF_PLANE(3264, 2448, 13056, 1224),
	}, {
		[ICP_IPE_MF_NV12] = ICP_IPE_MF_LINEAR(2576, 1932),
		[ICP_IPE_MF_AVERAGE] = ICP_IPE_MF_TILED(2576, 1932, 3584, 1936, 976, 1024, 32, 16),
		[ICP_IPE_MF_DS4] = ICP_IPE_MF_PLANE(644, 484, 2688, 244),
		[ICP_IPE_MF_DS16] = ICP_IPE_MF_PLANE(162, 122, 768, 64),
		[ICP_IPE_MF_DS64] = ICP_IPE_MF_PLANE(42, 32, 192, 16),
		[ICP_IPE_MF_MERGED] = ICP_IPE_MF_PLANE(2576, 1932, 10368, 968),
	},
};

/* The average is the picture, the next frame the reference that ICA2 warps. */
#define ICP_IPE_MF_PAIR							\
	{ 0, ICP_IPE_MF_AVERAGE }, { 1, ICP_IPE_MF_DS4 },		\
	{ 2, ICP_IPE_MF_DS16 }, { 3, ICP_IPE_MF_DS64 },			\
	{ 4, ICP_IPE_MF_NV12 }, { 5, ICP_IPE_MF_DS4 },			\
	{ 6, ICP_IPE_MF_DS16 }, { 7, ICP_IPE_MF_DS64 }

const struct icp_ipe_mf_ports icp_ipe_mf_ports[ICP_IPE_MF_NUM_JOBS] = {
	[ICP_IPE_MF_PREFILTER] = { 4, 6, {
		{ 0, ICP_IPE_MF_NV12 }, { 1, ICP_IPE_MF_DS4 },
		{ 2, ICP_IPE_MF_DS16 }, { 3, ICP_IPE_MF_DS64 },
		{ 10, ICP_IPE_MF_AVERAGE }, { 11, ICP_IPE_MF_DS4 },
	} },
	[ICP_IPE_MF_SCALE] = { 1, 3, {
		{ 0, ICP_IPE_MF_DS4 }, { 11, ICP_IPE_MF_DS16 }, { 12, ICP_IPE_MF_DS64 },
	} },
	[ICP_IPE_MF_MERGE] = { 8, 10, {
		ICP_IPE_MF_PAIR, { 10, ICP_IPE_MF_AVERAGE }, { 11, ICP_IPE_MF_DS4 },
	} },
	[ICP_IPE_MF_LAST] = { 8, 9, { ICP_IPE_MF_PAIR, { 11, ICP_IPE_MF_MERGED } } },
};

const struct icp_ipe_mf_layout *icp_ipe_mf_layout(u32 width, u32 height,
						  enum icp_ipe_mf_job job, unsigned int i)
{
	const struct icp_still_mode *mode = icp_still_mode_find(width, height);

	if (!mode || mode >= icp_still_modes + ICP_MF_NUM_MODES)
		return NULL;
	return &icp_ipe_mf_layouts[mode - icp_still_modes][icp_ipe_mf_ports[job].image[i].image];
}

static const struct icp_ipe_mf_layout *
icp_ipe_config_mf_layout(const struct icp_ipe_config *config, unsigned int i)
{
	return icp_ipe_mf_layout(config->width, config->height, config->mf_job, i);
}

static bool icp_ipe_mf_merges(const struct icp_ipe_config *config)
{
	return config->mf && config->mf_job >= ICP_IPE_MF_MERGE;
}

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

static int icp_ipe_anr_validate(const struct icp_ipe_anr *anr, bool one_stripe)
{
	unsigned int i;

	if (anr->params[0] != 1)
		return -ERANGE;
	/*
	 * Words 1-4: RNF luma, RNF chroma, filter 2 and CYLPF bypass. Only the
	 * stock module configurations are taken: stills bypass nothing, preview
	 * and video bypass RNF and filter 2. The stripes follow them, and the
	 * firmware hangs when the two disagree. The 1/16 and 1/64 passes are a
	 * single stripe that the words do not change (stock's layout code, run
	 * on four photos): there the ultra-wide photo bypasses RNF alone.
	 */
	if (anr->params[1] > 1 || anr->params[2] != anr->params[1] ||
	    (anr->params[3] != anr->params[1] && !(one_stripe && !anr->params[3])) ||
	    anr->params[4])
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

bool icp_ipe_iq_active(const struct icp_ipe_iq *iq)
{
	return iq && (iq->ccm_enable || iq->cst_enable || iq->glut_enable || iq->cv_enable ||
		      iq->asf_enable || iq->anr_enable || iq->ltm_enable || iq->tf_enable ||
		      iq->tdl_enable || iq->cs_enable || iq->gra_enable);
}

/* The modules that change the stripes (ASF layers, ANR), for icp_ipe_stripe_generate(). */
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
 * Stock viewfinder and the unwarped FHD and UHD recording layouts. The UHD picture
 * of the front camera is cut to the shape of the output and enlarged. From 2400x1352
 * on: pictures with a margin, of which a video stabiliser keeps the middle.
 */
static const struct icp_ipe_video_size icp_ipe_video_sizes[] = {
	{
		.width = ICP_IPE_VIDEO_WIDTH, .height = ICP_IPE_VIDEO_HEIGHT,
		.out_width = ICP_IPE_VIDEO_WIDTH, .out_height = ICP_IPE_VIDEO_HEIGHT,
		.out_stride = ICP_IPE_VIDEO_OUT_STRIDE, .out_lines = ICP_IPE_VIDEO_OUT_HEIGHT,
		.ref_stride = 2048, .ref_lines = { 1088, 544 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 20, 12 },
		.ds = { { 360, 270, 1536, 136 }, { 90, 68, 384, 36 } },
		.stripes = ICP_IPE_VIDEO_STRIPES,
	}, {
		.width = 1920, .height = 1088,
		.out_width = 1920, .out_height = 1088, .out_stride = 1920, .out_lines = 1088,
		.ref_stride = 2560, .ref_lines = { 1088, 544 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 20, 12 },
		.ds = { { 480, 272, 1920, 136 }, { 120, 68, 576, 36 } },
		.stripes = 11,
	}, {
		.width = 3840, .height = 2176,
		.out_width = 3840, .out_height = 2176, .out_stride = 3840, .out_lines = 2176,
		.ref_stride = 5120, .ref_lines = { 2176, 1088 },
		.ref_meta_stride = 2048, .ref_meta_lines = { 34, 18 },
		.ds = { { 960, 544, 3840, 272 }, { 240, 136, 960, 68 } },
		.stripes = 20, .refinement = 5,
	}, {
		.width = 3264, .height = 2160,
		.out_width = 3840, .out_height = 2176, .out_stride = 3840, .out_lines = 2176,
		.ref_stride = 4352, .ref_lines = { 2160, 1088 },
		.ref_meta_stride = 2048, .ref_meta_lines = { 34, 18 },
		.ds = { { 816, 540, 3264, 272 }, { 204, 136, 960, 68 } },
		.crop = 152, .stripes = 18,
	}, {
		.width = 2400, .height = 1352,
		.out_width = 2400, .out_height = 1352, .out_stride = 2432, .out_lines = 1376,
		.ref_stride = 3328, .ref_lines = { 1360, 688 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 24, 12 },
		.ds = { { 600, 338, 2496, 172 }, { 150, 86, 768, 44 } },
		.stripes = 13, .refinement = 5,
	}, {
		.width = 2304, .height = 1296,
		.out_width = 2304, .out_height = 1296, .out_stride = 2304, .out_lines = 1312,
		.ref_stride = 3072, .ref_lines = { 1296, 656 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 24, 12 },
		.ds = { { 576, 324, 2304, 164 }, { 144, 82, 576, 44 } },
		.stripes = 12,
	}, {
		.width = 1536, .height = 864,
		.out_width = 1536, .out_height = 864, .out_stride = 1536, .out_lines = 864,
		.ref_stride = 2048, .ref_lines = { 864, 432 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 16, 8 },
		.ds = { { 384, 216, 1536, 108 }, { 96, 54, 384, 28 } },
		.stripes = 9,
	}, {
		.width = 2880, .height = 1296,
		.out_width = 2880, .out_height = 1296, .out_stride = 2944, .out_lines = 1312,
		.ref_stride = 3840, .ref_lines = { 1296, 656 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 24, 12 },
		.ds = { { 720, 324, 2880, 164 }, { 180, 82, 768, 44 } },
		.stripes = 15, .refinement = 5,
	}, {
		.width = 1728, .height = 1728,
		.out_width = 1728, .out_height = 1728, .out_stride = 1792, .out_lines = 1728,
		.ref_stride = 2304, .ref_lines = { 1728, 864 },
		.ref_meta_stride = 1024, .ref_meta_lines = { 28, 16 },
		.ds = { { 432, 432, 1728, 216 }, { 108, 108, 576, 56 } },
		.stripes = 10,
	}, {
		.width = 3264, .height = 1840,
		.out_width = 3264, .out_height = 1840, .out_stride = 3328, .out_lines = 1856,
		.ref_stride = 4352, .ref_lines = { 1840, 928 },
		.ref_meta_stride = 2048, .ref_meta_lines = { 30, 16 },
		.ds = { { 816, 460, 3264, 232 }, { 204, 116, 960, 60 } },
		.stripes = 16,
	},
};

const struct icp_ipe_video_size *icp_ipe_video_size(u32 width, u32 height)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(icp_ipe_video_sizes); i++)
		if (icp_ipe_video_sizes[i].width == width &&
		    icp_ipe_video_sizes[i].height == height)
			return &icp_ipe_video_sizes[i];
	return NULL;
}

static const struct icp_ipe_anr *icp_ipe_anr_pass(const struct icp_ipe_iq *iq, unsigned int pass)
{
	return pass ? &iq->anr_dc[pass - 1] : &iq->anr;
}

/*
 * The lens noise reduction of each stripe: the ANR words 5 to 7 (start, step per
 * pixel pair, line start) of its pass at the first pixel of the stripe. A merge
 * cleans the picture at the reference ports, whose columns come second. The
 * passes run from the smallest picture to the full one. Law found from the stock
 * layout code in all light conditions; it holds for every recorded striping.
 * The full picture may start @crop lines down.
 */
static int icp_ipe_stripe_radial(u8 *data, unsigned int stripes, const struct icp_ipe_iq *iq,
				 bool merge, unsigned int crop)
{
	const unsigned int passes = get_unaligned_le32(data + ICP_IPE_STILL_HEADER_PASSES);
	u8 *stripe = data + ICP_IPE_STILL_STRIPE_HEADER;
	unsigned int k, n, total = 0;

	if (passes > 1 + ICP_IPE_NUM_DS)
		return -EINVAL;
	for (k = 0; k < passes; k++) {
		const u32 *params = icp_ipe_anr_pass(iq, passes - 1 - k)->params;
		u32 line = params[7] + (k + 1 < passes ? 0 : crop / 2 * params[9]);
		u8 *pass = data + 24 + 416 * k;

		n = get_unaligned_le16(pass + 408);
		total += n;
		if (total > stripes)
			return -EINVAL;
		put_unaligned_le32(line, pass + 108);
		for (; n; n--, stripe += ICP_IPE_STILL_STRIPE_SIZE) {
			u32 x = get_unaligned_le16(stripe + (merge ? 4 : 0));

			x = params[5] + (x ? (x + 6) / 2 : 0) * params[6];
			put_unaligned_le32(x, stripe + 156);
			put_unaligned_le32(x, stripe + 380);
			put_unaligned_le32(line, stripe + 396);
		}
	}
	return total == stripes ? 0 : -EINVAL;
}

/*
 * The striping of one video frame, from the two of the template: the steady state
 * with the detail refinement of the temporal filter, and a first frame. A frame
 * with a reference but without refinement (enough light) needs less overlap: its
 * small passes are those of a first frame, its full pass is that of the steady
 * state. The words of the full pass come last, in the header and in the stripes.
 */
static int icp_ipe_video_stripe_copy(u8 *data, const u8 *steady,
				     const struct icp_ipe_video_size *size,
				     const struct icp_ipe_iq *iq, bool tf_first,
				     struct icp_ipe_stripe_info *info)
{
	const size_t bytes = icp_ipe_video_stripe_bytes(size);
	const u8 *first = steady + bytes;
	unsigned int passes, stripes, k, n, i, at;
	u8 *stripe = data + ICP_IPE_STILL_STRIPE_HEADER;

	if (size->refinement && iq->tf.refinement[3] == size->refinement)
		steady = first + bytes;
	passes = get_unaligned_le32(steady + ICP_IPE_STILL_HEADER_PASSES);
	if (passes != 1 + ARRAY_SIZE(size->ds) ||
	    get_unaligned_le32(first + ICP_IPE_STILL_HEADER_PASSES) != passes)
		return -EINVAL;
	memcpy(data, tf_first || !iq->tf.refinement[0] ? first : steady, bytes);
	stripes = get_unaligned_le16(data + ICP_IPE_STILL_HEADER_STRIPES);
	if (stripes > size->stripes)
		return -EINVAL;
	info->stripes = stripes;
	info->used_bytes = ICP_IPE_STILL_STRIPE_HEADER + stripes * ICP_IPE_STILL_STRIPE_SIZE;
	if (!tf_first && !iq->tf.refinement[0]) {
		at = 24 + 416 * (passes - 1);
		n = get_unaligned_le16(steady + at + 408);
		i = get_unaligned_le16(steady + ICP_IPE_STILL_HEADER_STRIPES);
		if (n > stripes || get_unaligned_le16(first + at + 408) != n ||
		    n > i || i > size->stripes)
			return -EINVAL;
		memcpy(data + at, steady + at, 408);
		memcpy(stripe + (stripes - n) * ICP_IPE_STILL_STRIPE_SIZE,
		       steady + ICP_IPE_STILL_STRIPE_HEADER + (i - n) * ICP_IPE_STILL_STRIPE_SIZE,
		       n * ICP_IPE_STILL_STRIPE_SIZE);
	}
	/*
	 * The lens shading of the filter: TF words 38 (start), 40 (step), 39 (line start)
	 * and 41 (step per line). The filter over DS4 follows the crop of the full picture.
	 */
	for (k = 0; k < passes; k++) {
		const u32 *params = k + 1 < passes ? iq->tf_dc[passes - 2 - k].params :
						     iq->tf.params;

		n = get_unaligned_le16(data + 24 + 416 * k + 408);
		if (n > stripes)
			return -EINVAL;
		stripes -= n;
		for (i = 0; i < n; i++, stripe += ICP_IPE_STILL_STRIPE_SIZE) {
			put_unaligned_le32(params[38] + get_unaligned_le16(stripe + 4) * params[40],
					   stripe + 444);
			put_unaligned_le32(params[39] + (k + 2 == passes ?
							 size->crop / 4 * params[41] : 0),
					   stripe + 448);
		}
	}
	return 0;
}

/*
 * A stock striping, of which @stock holds up to @held stripes. The room is that of the
 * one-pass generator, 41 stripes of 632 bytes, or what stock reserves for a larger size.
 */
static int icp_ipe_stripe_copy(void *data, size_t capacity, const u8 *stock, unsigned int held,
			       struct icp_ipe_stripe_info *info)
{
	const unsigned int stripes = get_unaligned_le16(stock + ICP_IPE_STILL_HEADER_STRIPES);
	const unsigned int room = max(41, get_unaligned_le16(stock + ICP_IPE_STILL_HEADER_ROOM));

	if (!stripes || stripes > held || stripes > room || room > ICP_IPE_STILL_ROOM_MAX)
		return -EINVAL;
	info->stripes = stripes;
	info->bytes = ICP_IPE_STILL_STRIPE_HEADER + 4 + room * 632;
	info->used_bytes = ICP_IPE_STILL_STRIPE_HEADER + stripes * ICP_IPE_STILL_STRIPE_SIZE;
	info->cdm_bytes = 12608 + room * 12064;
	info->work_pixels = get_unaligned_le32(stock + ICP_IPE_STILL_HEADER_WORK);
	if (!data || capacity < info->bytes)
		return -ENOSPC;
	memset(data, 0, info->bytes);
	memcpy(data, stock, info->used_bytes);
	return 0;
}

/* Whether the words that the stock layout code reads are those the striping was made with. */
static bool icp_ipe_mf_iq_known(const struct icp_ipe_config *config, const struct icp_ipe_iq *iq)
{
	static const u8 anr[] = { 0, 3, 4, 8 };
	static const u8 tf[] = { 0, 2, 3, 4, 5, 30, 31, 32, 38, 39, 40, 41 };
	static const u8 refinement[] = { 0, 1, 2, 4, 7, 9, 10, 11, 16 };
	const __le32 *words = config->mf->iq[config->mf_job];
	const __le32 *stock = words + offsetof(struct icp_ipe_iq_settings, anr) / 4;
	unsigned int p, i;

	for (p = 0; p <= ICP_IPE_NUM_DS; p++)
		for (i = 0; i < ARRAY_SIZE(anr); i++)
			if (icp_ipe_anr_pass(iq, p)->params[anr[i]] !=
			    le32_to_cpu(stock[p * ICP_IPE_ANR_PARAMS + anr[i]]))
				return false;
	stock = words + offsetof(struct icp_ipe_iq_settings, tf) / 4;
	for (p = 0; p <= (icp_ipe_mf_merges(config) ? ARRAY_SIZE(iq->tf_dc) : 0); p++) {
		const u32 *params = p ? iq->tf_dc[p - 1].params : iq->tf.params;

		/* Nothing reads the other words of a pass that is off, as DS64 for the main camera. */
		if (!params[0] && !stock[p * ICP_IPE_TF_PARAMS])
			continue;
		for (i = 0; i < ARRAY_SIZE(tf); i++)
			if (params[tf[i]] != le32_to_cpu(stock[p * ICP_IPE_TF_PARAMS + tf[i]]))
				return false;
	}
	stock = words + offsetof(struct icp_ipe_iq_settings, refinement) / 4;
	for (i = 0; i < ARRAY_SIZE(refinement); i++)
		if (iq->tf.refinement[refinement[i]] != le32_to_cpu(stock[refinement[i]]))
			return false;
	return true;
}

/*
 * The template has the stripes of a merge for each choice of strengths (params 35 and 36)
 * in the full picture. Those over DS4 are never zero in the tuning. Over DS16 they change
 * two flags, if that picture is a single stripe whose width is no multiple of four. Found
 * from the stock layout code with every combination in all four sizes; DS64 plays no role.
 */
static int icp_ipe_mf_stripe_ds16(const struct icp_ipe_config *config,
				  const struct icp_ipe_iq *iq, u8 *data)
{
	const struct icp_still_mode *mode = icp_still_mode_find(config->width, config->height);
	const u32 *ds4 = &iq->tf_dc[0].params[35], *ds16 = &iq->tf_dc[1].params[35];
	u8 *stripe = data + ICP_IPE_STILL_STRIPE_HEADER +
		     get_unaligned_le16(data + 24 + 408) * ICP_IPE_STILL_STRIPE_SIZE;

	if (!ds4[0] || !ds4[1] || (ds16[0] && !ds16[1]))
		return -EINVAL;
	if (get_unaligned_le16(data + 24 + 416 + 408) == 1 &&
	    mode->image[ICP_STILL_DS16].width % 4) {
		stripe[47] = !!ds16[1];
		put_unaligned_le32(!!ds16[0], stripe + 468);
	}
	return 0;
}

static int icp_ipe_mf_stripe_build(const struct icp_ipe_config *config,
				   const struct icp_ipe_iq *iq, void *data, size_t capacity,
				   struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_mf *mf = config->mf;
	const u8 *stock;
	unsigned int i;
	int ret;

	memset(info, 0, sizeof(*info));
	if (le32_to_cpu(mf->magic) != ICP_IPE_MF_MAGIC || !(le32_to_cpu(mf->cylpf_base) & 1))
		return -EINVAL;
	/* The scaler has no parameters, and nothing in its stripes varies. */
	if (config->mf_job == ICP_IPE_MF_SCALE)
		return iq ? -EINVAL : icp_ipe_stripe_copy(data, capacity, mf->stripes[1],
							  ICP_IPE_STILL_STRIPES, info);
	if (!iq || !iq->video || !iq->anr_enable || !iq->tf_enable ||
	    !icp_ipe_mf_iq_known(config, iq))
		return -EINVAL;
	stock = mf->stripes[0];
	if (icp_ipe_mf_merges(config)) {
		const u32 *params = iq->tf.params;

		if (params[35] && !params[36])
			return -EINVAL;
		stock = mf->merge_stripes[config->mf_job - ICP_IPE_MF_MERGE][!params[35] +
									     !params[36]];
	}
	ret = icp_ipe_stripe_copy(data, capacity, stock, ICP_IPE_STILL_STRIPES, info);
	if (!ret && icp_ipe_mf_merges(config))
		ret = icp_ipe_mf_stripe_ds16(config, iq, data);
	if (ret)
		return ret;
	for (i = 0; i < info->stripes; i++) {
		u8 *seed = (u8 *)data + ICP_IPE_STILL_STRIPE_HEADER +
			   i * ICP_IPE_STILL_STRIPE_SIZE + 400;

		put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(seed),
						  le32_to_cpu(mf->cylpf_base),
						  iq->anr.params[13], 30), seed);
	}
	return icp_ipe_stripe_radial(data, info->stripes, iq, icp_ipe_mf_merges(config), 0);
}

int icp_ipe_stripe_build(const struct icp_ipe_config *config, const struct icp_ipe_iq *iq,
			 void *data, size_t capacity, bool tf_first,
			 struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_still *still = config->still;
	struct icp_ipe_stripe_params params;
	const struct icp_still_mode *mode;
	unsigned int i, passes;
	int ret;

	if (config->mf)
		return icp_ipe_mf_stripe_build(config, iq, data, capacity, info);

	icp_ipe_iq_stripe_params(iq, &params);
	if (config->video) {
		const struct icp_ipe_video *video = config->video;
		const struct icp_ipe_video_size *size =
			icp_ipe_video_size(config->width, config->height);

		memset(info, 0, sizeof(*info));
		if (!size || le32_to_cpu(video->magic) != ICP_IPE_VIDEO_MAGIC ||
		    !(le32_to_cpu(video->cylpf_base) & 1) || !iq || !iq->anr_enable)
			return -EINVAL;
		/* Room as for the still. */
		info->stripes = size->stripes;
		info->bytes = ICP_IPE_STILL_STRIPE_HEADER + 4 + 41 * 632;
		info->used_bytes = icp_ipe_video_stripe_bytes(size);
		info->cdm_bytes = 12608 + 41 * 12064;
		info->work_pixels = get_unaligned_le32(video->tables + ICP_IPE_STILL_HEADER_WORK);
		if (!data || capacity < info->bytes)
			return -ENOSPC;
		memset(data, 0, info->bytes);
		ret = icp_ipe_video_stripe_copy(data, video->tables, size, iq, tf_first, info);
		if (ret)
			return ret;
		/*
		 * Header byte 0 tells the firmware to recalculate. Stock clears
		 * it when only the ICA2 LUT differs from the previous frame.
		 */
		if (iq->repeat && !tf_first)
			*(u8 *)data = 0;
		for (i = 0; i < info->stripes; i++) {
			u8 *stripe = (u8 *)data + ICP_IPE_STILL_STRIPE_HEADER +
				     i * ICP_IPE_STILL_STRIPE_SIZE;

			put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(stripe + 400),
							  le32_to_cpu(video->cylpf_base),
							  iq->anr.params[13], 30), stripe + 400);
		}
		return icp_ipe_stripe_radial(data, info->stripes, iq, false, size->crop);
	}
	if (!still)
		return icp_ipe_stripe_generate_params(data, capacity, config->width,
						      config->height, &params, info);

	memset(info, 0, sizeof(*info));
	mode = icp_still_mode_find(config->width, config->height);
	if (!mode || !iq ||
	    get_unaligned_le32(still->stripes + ICP_IPE_STILL_HEADER_ENLARGE) != config->twice ||
	    !(le32_to_cpu(still->cylpf_base) & 1) || !(le32_to_cpu(still->grain_base) & 1))
		return -EINVAL;
	if (iq->tf_enable) {
		const __le32 *tf = still->iq + offsetof(struct icp_ipe_iq_settings, tf) / 4;

		if (le32_to_cpu(still->magic) != ICP_IPE_STILL_MAGIC ||
		    params.flags != ICP_IPE_STILL_FLAGS)
			return -EINVAL;
		/* The radial noise geometry is part of the stripes. */
		for (i = 38; i <= 41; i++)
			if (iq->tf.params[i] != le32_to_cpu(tf[i]))
				return -EINVAL;
	} else {
		/*
		 * Front mode 0: the strength blender can disable TF at run time.
		 * This changes the overlap and the number of stripes (35 to 33).
		 */
		if (!mode->ipe_fw_no_tf || config->twice || iq->gra_enable ||
		    le32_to_cpu(still->magic) != ICP_IPE_STILL_NO_TF_MAGIC ||
		    params.flags != (ICP_IPE_STILL_FLAGS & ~ICP_IPE_STRIPE_TF) ||
		    get_unaligned_le16(still->stripes + ICP_IPE_STILL_HEADER_STRIPES) != 33 ||
		    get_unaligned_le32(still->stripes + ICP_IPE_STILL_HEADER_PASSES) != 4)
			return -EINVAL;
	}
	/* So are the passes that run: all, or all but DS64 for a merged photo. */
	passes = get_unaligned_le32(still->stripes + ICP_IPE_STILL_HEADER_PASSES);
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		if (!!iq->anr_dc[i].params[0] != (i + 1 < passes))
			return -EINVAL;
	/* So is what the 1/4 pass bypasses, nothing in every stock still. */
	if (iq->anr_dc[0].params[1])
		return -EINVAL;
	ret = icp_ipe_stripe_copy(data, capacity, still->stripes,
				  ICP_IPE_STILL_STRIPES +
				  (config->twice ? mode->ipe_twice_more : mode->ipe_more), info);
	if (ret)
		return ret;
	for (i = 0; i < info->stripes; i++) {
		u8 *stripe = (u8 *)data + ICP_IPE_STILL_STRIPE_HEADER +
			     i * ICP_IPE_STILL_STRIPE_SIZE;

		/* ANR CYLPF seed at 400, grain seed at 564 (stock: 0 without grain). */
		put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(stripe + 400),
						  le32_to_cpu(still->cylpf_base),
						  iq->anr.params[13], 30), stripe + 400);
		put_unaligned_le32(icp_ipe_reseed(get_unaligned_le32(stripe + 564),
						  le32_to_cpu(still->grain_base),
						  iq->gra_enable ? iq->gra.frame_seed : 0, 28),
				   stripe + 564);
	}
	return icp_ipe_stripe_radial(data, info->stripes, iq, false, 0);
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

		ret = icp_ipe_anr_validate(&iq->anr, false);
		/* A lower pass that was never loaded stays all zero. */
		for (i = 0; !ret && i < ICP_IPE_NUM_DS; i++)
			if (iq->anr_dc[i].params[0])
				ret = icp_ipe_anr_validate(&iq->anr_dc[i], i > 0);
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

/* Video and merge: TF over the lower passes, the ICA2 tables (DMI_CFG 0x1608, select 1..3). */
static void icp_ipe_video_program_build(struct icp_ipe_iq_program *program, u64 iova,
					const struct icp_ipe_iq *iq,
					const __le32 (*grid)[ICP_IPE_ICA2_GRID_WORDS])
{
	static const u16 words[3] = {
		ICP_IPE_ICA2_LUT_WORDS, ICP_IPE_ICA2_GRID_WORDS, ICP_IPE_ICA2_GRID_WORDS,
	};
	unsigned int i, offset = 0;

	for (i = 0; i < ARRAY_SIZE(iq->tf_dc); i++)
		icp_ipe_tf_build(program->tf_dc[i], &iq->tf_dc[i]);
	for (i = 0; i < ICP_IPE_ICA2_LUT_WORDS; i++)
		program->ica2_lut[i] = cpu_to_le32(iq->ica2_lut[i]);
	memcpy(program->ica2_lut + ICP_IPE_ICA2_LUT_WORDS, grid, 2 * sizeof(*grid));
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
	const struct icp_still_mode *mode = NULL;

	/* The sizes of stills are those of icp_still_modes. */
	if (!config || config->width < 2 || config->height < 2 ||
	    (!config->still && (config->width > 4624 || config->height > 4096)) ||
	    (config->width | config->height) & 1 ||
	    config->stride < config->width || config->stride > ALIGN(config->width, 64) ||
	    !IS_ALIGNED(config->stride, 16))
		return -EINVAL;
	/* The template must be that of the size: its IQ words start with it. */
	if (config->still)
		mode = icp_still_mode_find(config->width, config->height);
	if (config->still && (!mode || (config->twice && !mode->ipe_twice_fw) ||
			      le32_to_cpu(config->still->iq[0]) != config->width ||
			      le32_to_cpu(config->still->iq[1]) != config->height ||
			      config->stride != config->width || config->tf_enable))
		return -EINVAL;
	if (config->twice && !config->still)
		return -EINVAL;
	if (config->video && (config->still ||
			      !icp_ipe_video_size(config->width, config->height) ||
			      le32_to_cpu(config->video->iq[0]) != config->width ||
			      le32_to_cpu(config->video->iq[1]) != config->height ||
			      config->stride != config->width || !config->tf_enable))
		return -EINVAL;
	if (config->mf && (config->still || config->video || config->tf_enable ||
			   config->mf_job >= ICP_IPE_MF_NUM_JOBS ||
			   !icp_ipe_config_mf_layout(config, 0) ||
			   config->stride != config->width))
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

static void icp_ipe_video_config(struct icp_ipe_config_io *dst,
				 const struct icp_ipe_video_size *size)
{
	static const u8 ref[] = { ICP_IPE_INPUT_FULL_REF, ICP_IPE_OUTPUT_FULL_REF };
	struct icp_ipe_image_descriptor *image = &dst->data.image[ICP_IPE_OUTPUT_DISPLAY];
	unsigned int i, k;

	image->plane[0].stride = cpu_to_le32(size->out_stride);
	image->plane[0].height = cpu_to_le32(size->out_lines);
	image->plane[1].stride = cpu_to_le32(size->out_stride);
	image->plane[1].height = cpu_to_le32(size->out_lines / 2);
	image->info.format = cpu_to_le32(ICP_IPE_FORMAT_LINEAR_NV12);
	image->info.width = cpu_to_le32(size->out_width);
	image->info.height = cpu_to_le32(size->out_height);
	for (k = 0; k < ARRAY_SIZE(ref); k++) {
		image = &dst->data.image[ref[k]];
		image->info.format = cpu_to_le32(ICP_IPE_FORMAT_UBWC_TP10);
		image->info.width = cpu_to_le32(size->width);
		image->info.height = cpu_to_le32(size->height);
		for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
			image->plane[i].stride = cpu_to_le32(size->ref_stride);
			image->plane[i].height = cpu_to_le32(size->ref_lines[i]);
			image->metadata[i].stride = cpu_to_le32(size->ref_meta_stride);
			image->metadata[i].height = cpu_to_le32(size->ref_meta_lines[i]);
		}
	}
	/* DS4 and DS16 follow the full image in each port group. */
	for (k = 0; k < ARRAY_SIZE(size->ds); k++) {
		static const u8 group[] = {
			ICP_IPE_INPUT_FULL, ICP_IPE_INPUT_FULL_REF, ICP_IPE_OUTPUT_FULL_REF,
		};

		for (i = 0; i < ARRAY_SIZE(group); i++) {
			const struct icp_ipe_video_ds *ds = &size->ds[k];

			image = &dst->data.image[group[i] + 1 + k];
			image->info.format = cpu_to_le32(ICP_IPE_FORMAT_PD10);
			image->info.width = cpu_to_le32(ds->width);
			image->info.height = cpu_to_le32(ds->height);
			image->plane[0].stride = cpu_to_le32(ds->stride);
			image->plane[0].height = cpu_to_le32(ds->lines);
		}
	}
}

static void icp_ipe_mf_config(struct icp_ipe_config_io *dst, const struct icp_ipe_config *config)
{
	const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[config->mf_job];
	unsigned int i, p;

	for (i = 0; i < ports->images; i++) {
		const struct icp_ipe_mf_layout *layout = icp_ipe_config_mf_layout(config, i);
		struct icp_ipe_image_descriptor *image =
			&dst->data.image[ports->image[i].port];

		image->info.format = cpu_to_le32(layout->format);
		image->info.width = cpu_to_le32(layout->width);
		image->info.height = cpu_to_le32(layout->height);
		for (p = 0; p < ICP_IPE_NUM_PLANES; p++) {
			image->plane[p].stride = cpu_to_le32(layout->stride[p]);
			image->plane[p].height = cpu_to_le32(layout->rows[p]);
			image->metadata[p].stride = cpu_to_le32(layout->meta_stride[p]);
			image->metadata[p].height = cpu_to_le32(layout->meta_rows[p]);
		}
	}
	dst->data.mux_mode = cpu_to_le32(icp_ipe_mf_merges(config));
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
	if (!config->mf)
		icp_ipe_image_init(&dst->data.image[ICP_IPE_INPUT_FULL], config);
	if (config->mf) {
		icp_ipe_mf_config(dst, config);
	} else if (config->video) {
		icp_ipe_video_config(dst, icp_ipe_video_size(config->width, config->height));
	} else if (config->still) {
		const struct icp_still_plane *ds =
			&icp_still_mode_find(config->width, config->height)->image[ICP_STILL_DS4];
		const struct icp_ipe_config display = {
			.width = ICP_IPE_STILL_DISPLAY_WIDTH,
			.height = ICP_IPE_STILL_DISPLAY_HEIGHT,
			.stride = ICP_IPE_STILL_DISPLAY_WIDTH,
		};
		const struct icp_ipe_config picture = {
			.width = config->width << config->twice,
			.height = config->height << config->twice,
			.stride = config->stride << config->twice,
		};
		unsigned int i;

		for (i = 0; i < ICP_IPE_NUM_DS; i++) {
			struct icp_ipe_image_descriptor *image =
				&dst->data.image[ICP_IPE_INPUT_DS4 + i];

			image->info.format = cpu_to_le32(ICP_IPE_FORMAT_PD10);
			image->info.width = cpu_to_le32(ds[i].width);
			image->info.height = cpu_to_le32(ds[i].height);
			image->plane[0].stride = cpu_to_le32(ds[i].stride);
			image->plane[0].height = cpu_to_le32(ds[i].rows);
		}
		icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_DISPLAY], &display);
		icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_VIDEO], &picture);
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
	const struct icp_ipe_video_size *size = icp_ipe_video_size(config->width, config->height);
	const size_t in = size->width * size->height;
	const size_t out = size->out_stride * size->out_lines;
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
		{ &b->input[0], in, 64 }, { &b->input[1], in / 2, 64 },
		{ &b->output[0], out, 64 }, { &b->output[1], out / 2, 64 },
		{ &b->ds[0], icp_ipe_video_ds_bytes(&size->ds[0]), 64 },
		{ &b->ds[1], icp_ipe_video_ds_bytes(&size->ds[1]), 64 },
		{ &b->video_ref_output, icp_ipe_video_ref_size(size), 64 },
		{ &b->video_ref_input, icp_ipe_video_ref_size(size), 64 },
	};
	unsigned int i, j;
	int ret;

	/* The template's modules; grain is off in the stock preview. */
	if (!iq->cst_enable || !iq->ccm_enable || !iq->anr_enable || !iq->ltm_enable ||
	    !iq->tf_enable || !iq->tf_dc[0].params[0] || !iq->tf_dc[1].params[0] ||
	    iq->tf_dc[2].params[0] ||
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

static int icp_ipe_mf_preflight(const struct icp_ipe_config *config,
				const struct icp_ipe_requirements *requirements,
				const struct icp_ipe_frame_buffers *b,
				const struct icp_ipe_iq *iq,
				const struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[config->mf_job];
	const struct {
		const struct icp_ipe_buffer *buffer;
		size_t minimum;
		u32 alignment;
		bool cpu;
	} work[] = {
		{ &b->package, sizeof(struct icp_ipe_frame_package), 8, true },
		{ &b->iq, sizeof(struct icp_ipe_iq_settings), 8, true },
		{ &b->stripes, info->bytes, 8, true },
		{ &b->iq_program, iq ? sizeof(struct icp_ipe_iq_program) : 0, 8, true },
		{ &b->scratch, requirements->scratch_bytes, 64 },
		{ &b->cdm, max(requirements->cdm_bytes, info->cdm_bytes), 32 },
	};
	const struct icp_ipe_buffer *all[ARRAY_SIZE(work) + ICP_IPE_MF_MAX_IMAGES];
	unsigned int i, j;
	int ret;

	/* The stock job has no colour stages, and its firmware settings say so. */
	if (iq && (iq->ccm_enable || iq->cst_enable || iq->glut_enable || iq->cv_enable ||
		   iq->asf_enable || iq->ltm_enable || iq->tdl_enable || iq->cs_enable ||
		   iq->gra_enable))
		return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(work) + ports->images; i++) {
		if (i < ARRAY_SIZE(work)) {
			all[i] = work[i].buffer;
			ret = icp_ipe_buffer_validate(all[i], work[i].minimum, work[i].alignment,
						      work[i].cpu);
		} else {
			/* Tiled pictures and their metadata start on pages. */
			all[i] = &b->mf[i - ARRAY_SIZE(work)];
			ret = icp_ipe_buffer_validate(all[i],
				icp_ipe_config_mf_layout(config, i - ARRAY_SIZE(work))->size,
				SZ_4K, false);
		}
		if (ret)
			return ret;
		for (j = 0; j < i; j++)
			if (icp_ipe_buffers_overlap(all[i], all[j]))
				return -EINVAL;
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
	if (config->mf) {
		ret = icp_ipe_stripe_build(config, iq, NULL, 0, false, info);
	} else {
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

	if (config->mf)
		return icp_ipe_mf_preflight(config, requirements, buffers, iq, info);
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
			if (i == 7 || i == 8)
				minimum <<= 2 * config->twice;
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
		const struct icp_still_mode *mode =
			icp_still_mode_find(config->width, config->height);
		const u32 bytes[] = {
			icp_still_size(mode, ICP_STILL_DS4), icp_still_size(mode, ICP_STILL_DS16),
			icp_still_size(mode, ICP_STILL_DS64),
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

	if (config->mf)
		memcpy(iq, config->mf->iq[config->mf_job], sizeof(*iq));
	else if (config->video)
		memcpy(iq, config->video->iq, sizeof(*iq));
	else if (config->still)
		memcpy(iq, config->still->iq, sizeof(*iq));
	else
		memset(iq, 0, sizeof(*iq));
	if ((config->still || config->video || config->mf) && active && stages->anr_enable) {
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
	if (config->mf) {
		/* No zoom, and the clamps are zero. */
	} else if (!config->video) {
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
		if (config->video || icp_ipe_mf_merges(config)) {
			unsigned int p;

			for (p = 0; p < ARRAY_SIZE(stages->tf_dc); p++)
				for (i = 0; stages->tf_dc[p].params[0] && i < ICP_IPE_TF_PARAMS; i++)
					iq->tf[1 + p][i] = cpu_to_le32(stages->tf_dc[p].params[i]);
		}
		if (!config->still && !config->video && !config->mf) {
			iq->ica[1].zoom = *zoom;
			for (i = 0; i < ICP_IPE_ICA_WORDS; i++)
				ica[i] = cpu_to_le32(stages->tf.ica[i]);
		}
	}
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
	/* TF over the lower passes as well, with the warp of the reference. */
	const __le32 (*grid)[ICP_IPE_ICA2_GRID_WORDS] =
		config->video ? (const void *)config->video->tables +
			icp_ipe_video_grid(icp_ipe_video_size(config->width, config->height)) :
		icp_ipe_mf_merges(config) ? config->mf->ica2_grid : NULL;
	unsigned int i;

	memset(arrays, 0, ICP_IPE_NUM_PROGRAM_ARRAYS * sizeof(*arrays));
	if (icp_ipe_iq_active(iq))
		icp_ipe_iq_program_build(buffers->iq_program.vaddr, iova, iq,
					 &pre_bytes, &post_bytes);
	if (grid)
		icp_ipe_video_program_build(buffers->iq_program.vaddr, iova, iq, grid);
	for (i = 0; i < ICP_IPE_NUM_PROGRAM_ARRAYS; i++) {
		array = &arrays[i];
		/* Arrays of parts that a multi-frame job does not have are empty. */
		if (config->mf && (i == ICP_IPE_ARRAY_PRE_LTM || i == ICP_IPE_ARRAY_POST_LTM ||
				   (!iq && i != ICP_IPE_ARRAY_ICA1)))
			continue;
		if (grid && i >= ICP_IPE_ARRAY_TF_DC4 && i <= ICP_IPE_ARRAY_TF_DC64 &&
		    iq->tf_dc[i - ICP_IPE_ARRAY_TF_DC4].params[0]) {
			icp_ipe_program_set(array, ICP_IPE_PROGRAM_TF,
					    iova + offsetof(struct icp_ipe_iq_program, tf_dc) +
					    (i - ICP_IPE_ARRAY_TF_DC4) *
					    sizeof_field(struct icp_ipe_iq_program, tf),
					    sizeof_field(struct icp_ipe_iq_program, tf));
			continue;
		}
		if (grid && i == ICP_IPE_ARRAY_ICA2) {
			icp_ipe_program_set(array, ICP_IPE_PROGRAM_ICA2_LUT,
					    iova + offsetof(struct icp_ipe_iq_program, ica2_dmi),
					    sizeof_field(struct icp_ipe_iq_program, ica2_dmi));
			continue;
		}
		if ((((config->still || config->mf) && i <= ICP_IPE_ARRAY_ANR_DC64) ||
		     (config->video && i <= ICP_IPE_ARRAY_ANR_DC16)) &&
		    anr && i >= ICP_IPE_ARRAY_ANR_DC4 &&
		    iq->anr_dc[i - ICP_IPE_ARRAY_ANR_DC4].params[0]) {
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

static void icp_ipe_mf_addresses(struct icp_ipe_image_address *image,
				 const struct icp_ipe_config *config,
				 const struct icp_ipe_frame_buffers *buffers)
{
	const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[config->mf_job];
	unsigned int i, p;

	for (i = 0; i < ports->images; i++) {
		const struct icp_ipe_mf_layout *layout = icp_ipe_config_mf_layout(config, i);
		struct icp_ipe_image_address *dst = &image[ports->image[i].port];
		const u32 iova = buffers->mf[i].iova;

		for (p = 0; p < ICP_IPE_NUM_PLANES; p++) {
			if (layout->stride[p])
				dst->plane[p] = cpu_to_le32(iova + layout->offset[p]);
			if (layout->meta_stride[p])
				dst->metadata[p] = cpu_to_le32(iova + layout->meta_offset[p]);
		}
	}
}

/* The video ports beyond the input and output planes. */
static void icp_ipe_video_addresses(struct icp_ipe_image_address *image,
				    const struct icp_ipe_frame_buffers *buffers,
				    const struct icp_ipe_video_size *size)
{
	const u32 ref[] = { buffers->video_ref_input.iova, buffers->video_ref_output.iova };
	static const u8 port[] = { ICP_IPE_INPUT_FULL_REF, ICP_IPE_OUTPUT_FULL_REF };
	unsigned int i;

	image[ICP_IPE_INPUT_DS4].plane[0] = cpu_to_le32(buffers->ds[0].iova);
	image[ICP_IPE_INPUT_DS4 + 1].plane[0] = cpu_to_le32(buffers->ds[1].iova);
	for (i = 0; i < ARRAY_SIZE(port); i++) {
		struct icp_ipe_image_address *full = &image[port[i]];

		full->metadata[0] = cpu_to_le32(ref[i] + ICP_IPE_VIDEO_REF_META_Y);
		full->plane[0] = cpu_to_le32(ref[i] + icp_ipe_video_ref_y(size));
		full->metadata[1] = cpu_to_le32(ref[i] + icp_ipe_video_ref_meta_c(size));
		full->plane[1] = cpu_to_le32(ref[i] + icp_ipe_video_ref_c(size));
		image[port[i] + 1].plane[0] = cpu_to_le32(ref[i] + icp_ipe_video_ref_ds4(size));
		image[port[i] + 2].plane[0] = cpu_to_le32(ref[i] + icp_ipe_video_ref_ds16(size));
	}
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

	ret = icp_ipe_stripe_build(config, iq, buffers->stripes.vaddr, buffers->stripes.size,
				   buffers->tf_first, &info);
	if (ret)
		return ret;

	icp_ipe_iq_init(buffers->iq.vaddr, config, iq, buffers->tf_first);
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
	if (config->mf)
		icp_ipe_mf_addresses(set->image, config, buffers);
	for (i = 0; !config->mf && i < ICP_IPE_NUM_PLANES; i++) {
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
		icp_ipe_video_addresses(set->image, buffers,
					icp_ipe_video_size(config->width, config->height));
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
	{
		u8 *canonical = kvzalloc(info.bytes, GFP_KERNEL);

		if (!canonical)
			return -ENOMEM;
		ret = icp_ipe_stripe_build(config, iq, canonical, info.bytes,
					   buffers->tf_first, &info);
		if (!ret && memcmp(buffers->stripes.vaddr, canonical, info.bytes))
			ret = -EINVAL;
		kvfree(canonical);
	}
	if (ret)
		return ret;
	if (!icp_ipe_iq_valid(buffers->iq.vaddr, config, iq, buffers->tf_first))
		return -EINVAL;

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

	if (config->video || config->mf) {
		struct icp_ipe_image_address *want;

		want = kzalloc_objs(*want, ICP_IPE_NUM_PORTS);
		if (!want)
			return -ENOMEM;
		if (config->mf)
			icp_ipe_mf_addresses(want, config, buffers);
		else
			icp_ipe_video_addresses(want, buffers,
						icp_ipe_video_size(config->width, config->height));
		for (i = 0; !config->mf && i < ICP_IPE_NUM_PLANES; i++) {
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
