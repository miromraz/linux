// SPDX-License-Identifier: GPL-2.0
/* Bounded Titan170 BF v2.4 statistics; single stripe and one primary ROI. */
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "camss-vfe.h"
#include "camss-vfe-baf.h"

bool vfe170_baf;
module_param_named(titan170_baf, vfe170_baf, bool, 0444);
MODULE_PARM_DESC(titan170_baf,
	"Enable startup-only, single-ROI Titan170 BF v2.4 statistics (default: 0)");

/* Offsets and fields: original camxifebfstats24.cpp and titan170_ife.h. */
#define VFE_BAF_MODULE_EN		0x044
#define VFE_BAF_MODULE_EN_BIT		BIT(2)
#define VFE_BAF_H1_IIR_EN		BIT(9)
#define VFE_BAF_V_IIR_EN		BIT(13)
#define VFE_BAF_GAMMA_LUT_EN		BIT(1)
#define VFE_BAF_CH_SEL			BIT(3)
#define VFE_BAF_SCALE_EN		BIT(4)

#define VFE_DMI_CFG			0xc24
#define VFE_DMI_ADDR			0xc28
#define VFE_DMI_DATA_HI			0xc2c
#define VFE_DMI_DATA_LO			0xc30
#define VFE_DMI_AUTO_INC_EN		BIT(8)
#define VFE_DMI_BAF_ROI_BANK0		0x40
#define VFE_DMI_BAF_GAMMA_BANK0		0x42

#define VFE_BAF_MIN_LEFT		304
#define VFE_BAF_MIN_TOP			72
#define VFE_BAF_MIN_WIDTH		23
#define VFE_BAF_MIN_HEIGHT		9
#define VFE_BAF_RIGHT_MARGIN		48
#define VFE_BAF_BOTTOM_MARGIN		4
#define VFE_BAF_ACTIVE_X_MARGIN		128
#define VFE_BAF_ACTIVE_Y_MARGIN		32

static const struct {
	u16 offset;
	u8 start;
	u8 words;
} vfe_baf_ranges[] = {
	{ 0x0ae4, 0, 3 }, /* config and luma conversion */
	{ 0x0af0, 3, 9 }, /* horizontal FIR and two IIR sections */
	{ 0x0b40, 23, 3 }, /* vertical IIR, first section */
	{ 0x0c9c, 110, 2 }, /* vertical IIR, second section */
	{ 0x0ca4, 112, 2 }, /* active window */
	{ 0x0b4c, 26, 1 }, /* output shifts */
	{ 0x0b50, 27, 5 }, /* horizontal threshold/coring */
	{ 0x0b78, 37, 5 }, /* vertical threshold/coring */
	{ 0x0b8c, 42, 2 }, /* coring gains */
	{ 0x0b94, 44, 6 }, /* centered non-H-scale configuration */
};

static int vfe_baf_filter(struct vfe_baf_config *config, unsigned int base,
			  const struct camss_params_baf_filter *input,
			  unsigned int *shift)
{
	unsigned int i;

	if (input->shift > 0xf || input->_pad)
		return -ERANGE;
	*shift = input->shift;
	for (i = 0; i < ARRAY_SIZE(input->coefficient) / 2; i++)
		config->reg[base + i] = input->coefficient[2 * i] |
			(u32)input->coefficient[2 * i + 1] << 16;
	return 0;
}

static int vfe_baf_coring(u32 *words, unsigned int base,
			  const struct camss_params_baf_coring *input)
{
	unsigned int i;

	if (input->threshold > 0x1ffff || input->gain > 0x3ff || input->_pad ||
	    input->_pad2)
		return -ERANGE;
	words[base] = input->threshold;
	for (i = 0; i < ARRAY_SIZE(input->index); i++) {
		unsigned int word = base + 1 + i / 5;
		unsigned int shift = (i % 5) * 6;

		if (input->index[i] > 0x1f)
			return -ERANGE;
		words[word] |= (u32)input->index[i] << shift;
	}
	words[base + 4] = input->index[16];
	return 0;
}

int vfe_baf_parse(struct vfe_baf_config *config,
		  const struct camss_params_baf *input)
{
	unsigned int horizontal_shift = 0, vertical_shift = 0;
	u32 y_sum = input->y_q11[0] + input->y_q11[1] + input->y_q11[2];
	u32 expected = 0;
	unsigned int i;
	int ret;

	memset(config, 0, sizeof(*config));
	if (input->g_sel > 1 || input->gamma_en > 1 || input->ch_y > 1 ||
	    memchr_inv(input->_pad, 0, sizeof(input->_pad)) || input->_pad2)
		return -EINVAL;
	if (y_sum > 2048)
		return -ERANGE;

	config->frame_tag = input->frame_tag;
	config->left = input->left;
	config->top = input->top;
	config->width = input->width;
	config->height = input->height;
	config->gamma_enabled = input->gamma_en;
	config->reg[0] = VFE_BAF_H1_IIR_EN | VFE_BAF_V_IIR_EN |
			 VFE_BAF_SCALE_EN | input->g_sel |
			 (input->gamma_en ? VFE_BAF_GAMMA_LUT_EN : 0) |
			 (input->ch_y ? VFE_BAF_CH_SEL : 0);
	config->reg[1] = input->y_q11[0] | (u32)input->y_q11[1] << 16;
	config->reg[2] = input->y_q11[2];

	ret = vfe_baf_filter(config, 7, &input->horizontal, &horizontal_shift);
	if (ret)
		return ret;
	ret = vfe_baf_filter(config, 23, &input->vertical, &vertical_shift);
	if (ret)
		return ret;
	config->reg[110] = config->reg[26];
	config->reg[111] = config->reg[27];
	config->reg[26] = horizontal_shift | vertical_shift << 16;

	ret = vfe_baf_coring(config->reg, 27, &input->h_coring);
	if (ret)
		return ret;
	ret = vfe_baf_coring(config->reg, 37, &input->v_coring);
	if (ret)
		return ret;
	config->reg[42] = input->h_coring.gain;
	config->reg[43] = input->v_coring.gain;

	for (i = 0; i < VFE_BAF_GAMMA_WORDS; i++) {
		u32 word = input->gamma[i];
		u32 base = word & 0xfff;
		int delta = sign_extend32(word >> 14, 17);

		if (base != (expected & 0xfff))
			return -EINVAL;
		if (base > 0x3fff ||
		    (i + 1 < VFE_BAF_GAMMA_WORDS && expected + delta > 0x3fff))
			return -ERANGE;
		expected += delta;
		if (i + 1 == VFE_BAF_GAMMA_WORDS && expected != 0x8000)
			return -EINVAL;
		config->gamma[i] = word;
	}
	return 0;
}

int vfe_baf_check(const struct vfe_baf_config *config, u32 width, u32 height)
{
	u16 left = config->left, top = config->top;
	u16 w = config->width, h = config->height;

	if (width % 16 || height % 2 || width <= 2 * VFE_BAF_ACTIVE_X_MARGIN ||
	    height <= 2 * VFE_BAF_ACTIVE_Y_MARGIN ||
	    (left & 1) || (top & 1) || !(w & 1) || !(h & 1) ||
	    left < VFE_BAF_MIN_LEFT || top < VFE_BAF_MIN_TOP ||
	    w < VFE_BAF_MIN_WIDTH || h < VFE_BAF_MIN_HEIGHT ||
	    w > width / 2 || h > height / 2 ||
	    (u32)left + w > width - VFE_BAF_RIGHT_MARGIN ||
	    (u32)top + h > height - VFE_BAF_BOTTOM_MARGIN)
		return -ERANGE;
	return 0;
}

static void vfe_baf_dmi64(struct vfe_device *vfe, u64 value)
{
	writel_relaxed(lower_32_bits(value), vfe->base + VFE_DMI_DATA_LO);
	writel_relaxed(upper_32_bits(value), vfe->base + VFE_DMI_DATA_HI);
}

void vfe_baf_program(struct vfe_device *vfe, const struct vfe_baf_config *config,
		     u32 width, u32 height)
{
	u64 roi = (u64)config->left << 41 | (u64)config->top << 27 |
		  (u64)config->width << 14 | config->height;
	u32 reg[VFE_BAF_REG_WORDS];
	u32 old;
	unsigned int i, j;

	memcpy(reg, config->reg, sizeof(reg));
	/* BF v2.4 centered non-H-scale defaults, from DownscalerConfig. */
	reg[112] = VFE_BAF_ACTIVE_X_MARGIN | VFE_BAF_ACTIVE_Y_MARGIN << 16;
	reg[113] = (width - VFE_BAF_ACTIVE_X_MARGIN) |
		  (height - VFE_BAF_ACTIVE_Y_MARGIN) << 16;
	reg[44] = (width / 2 - 1) | (width / 2 - 1) << 16;
	reg[45] = 0x30040000; /* interpolation resolution 3, phase 2<<14 */
	reg[48] = reg[44]; /* SCALE_Y_IN_WIDTH and zero skip count */
	for (i = 0; i < ARRAY_SIZE(vfe_baf_ranges); i++)
		for (j = 0; j < vfe_baf_ranges[i].words; j++)
			writel_relaxed(reg[vfe_baf_ranges[i].start + j],
				       vfe->base + vfe_baf_ranges[i].offset + 4 * j);

	writel_relaxed(VFE_DMI_AUTO_INC_EN | VFE_DMI_BAF_ROI_BANK0,
		       vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
	vfe_baf_dmi64(vfe, config->frame_tag);
	vfe_baf_dmi64(vfe, roi);
	vfe_baf_dmi64(vfe, 0);
	if (config->gamma_enabled) {
		writel_relaxed(VFE_DMI_AUTO_INC_EN | VFE_DMI_BAF_GAMMA_BANK0,
			       vfe->base + VFE_DMI_CFG);
		writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
		for (i = 0; i < VFE_BAF_GAMMA_WORDS; i++)
			writel_relaxed(config->gamma[i], vfe->base + VFE_DMI_DATA_LO);
	}
	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
	old = readl_relaxed(vfe->base + VFE_BAF_MODULE_EN);
	writel_relaxed(old | VFE_BAF_MODULE_EN_BIT, vfe->base + VFE_BAF_MODULE_EN);
}

int vfe_baf_serialize(struct camss_stats_baf *dst, const void *raw,
		      const struct vfe_baf_config *config, u32 mbus_code)
{
	const u8 *p = raw;
	u64 q0 = get_unaligned_le64(p + 8);
	u64 q1 = get_unaligned_le64(p + 16);
	u64 q2 = get_unaligned_le64(p + 24);
	u64 q3 = get_unaligned_le64(p + 32);

	if ((q0 & (BIT_ULL(37) | BIT_ULL(38) | BIT_ULL(62))) ||
	    (q1 & (GENMASK_ULL(53, 40) | BIT_ULL(62) | BIT_ULL(63))) ||
	    (q2 & (BIT_ULL(37) | BIT_ULL(38) | BIT_ULL(62) | BIT_ULL(63))) ||
	    (q3 & GENMASK_ULL(63, 40)))
		return -EILSEQ;

	memset(dst, 0, sizeof(*dst));
	dst->header.type = CAMSS_STATS_BAF_EXPERIMENTAL;
	dst->header.size = sizeof(*dst);
	dst->mbus_code = mbus_code;
	dst->frame_tag = get_unaligned_le64(p);
	dst->left = config->left;
	dst->top = config->top;
	dst->width = config->width;
	dst->height = config->height;
	dst->region = q0 >> 63;
	dst->region_id = (q1 >> 54) & 0xff;
	dst->h_num = (q0 >> 39) & 0x7fffff;
	dst->v_num = (q2 >> 39) & 0x7fffff;
	dst->h_sum = q0 & 0x1fffffffff;
	dst->h_sharpness = q1 & 0xffffffffff;
	dst->v_sum = q2 & 0x1fffffffff;
	dst->v_sharpness = q3 & 0xffffffffff;
	return 0;
}
