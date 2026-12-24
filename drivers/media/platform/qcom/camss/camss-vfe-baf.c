// SPDX-License-Identifier: GPL-2.0
/* Bounded Titan170 BF v2.4 statistics; single stripe and one primary ROI. */
#include <kunit/static_stub.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include "camss-vfe.h"
#include "camss-vfe-baf.h"

/* Reserve space on sunfish. Only a stream with a validated BF block uses it. */
bool vfe170_baf = true;
module_param_named(titan170_baf, vfe170_baf, bool, 0444);
MODULE_PARM_DESC(titan170_baf,
	"Enable single-ROI Titan170 BF v2.4 statistics (default: 1)");
bool vfe170_baf_live = true;
module_param_named(titan170_baf_live, vfe170_baf_live, bool, 0444);
MODULE_PARM_DESC(titan170_baf_live,
		 "Accept a new BF filter, coring and gamma while streaming (default: 1)");
bool vfe170_baf_window = true;
module_param_named(titan170_baf_window, vfe170_baf_window, bool, 0444);
MODULE_PARM_DESC(titan170_baf_window,
		 "With titan170_baf_live accept a new BF window, too (default: 1)");

/* Offsets and fields: original camxifebfstats24.cpp and titan170_ife.h. */
#define VFE_BAF_H1_IIR_EN		BIT(9)
#define VFE_BAF_V_IIR_EN		BIT(13)
#define VFE_BAF_GAMMA_LUT_EN		BIT(1)
#define VFE_BAF_GAMMA_BANK		BIT(2)
#define VFE_BAF_CH_SEL			BIT(3)
#define VFE_BAF_ROI_BANK		BIT(16)

#define VFE_DMI_CFG			0xc24
#define VFE_DMI_ADDR			0xc28
#define VFE_DMI_DATA_LO			0xc30
#define VFE_DMI_AUTO_INC_EN		BIT(8)
#define VFE_DMI_BAF_ROI(bank)		(0x40 + (bank))
#define VFE_DMI_BAF_GAMMA(bank)		(0x42 + (bank))

/*
 * What the stock HAL keeps to when the 2:1 scaler is off, as it is here
 * (IFEBFStats24::ValidateAndAdjustROIBoundary, camera.sm6150.so 0x2778ec). With
 * the scaler its horizontal limits and the top are twice that. Sizes less one.
 */
#define VFE_BAF_MIN_LEFT		152
#define VFE_BAF_MIN_TOP			36
#define VFE_BAF_MIN_WIDTH		11
#define VFE_BAF_MIN_HEIGHT		7
#define VFE_BAF_RIGHT_MARGIN		24
#define VFE_BAF_BOTTOM_MARGIN		4
#define VFE_BAF_ACTIVE_X_MARGIN		128
#define VFE_BAF_ACTIVE_Y_MARGIN		32
/*
 * Centered-crop downscaler without H scaling (IFEBFStats24::DownscalerConfig):
 * N = width, M = width / 2 gives ratio 2, so IFEBF24InterpolationResolution3
 * and H_PHASE_MULT = 2 << (3 + IFEBF24InterpolationShift 14). The A52 stock
 * IFE command buffers (parity2/stock4/tp1, both IFEs) write exactly 0x30040000.
 */
#define VFE_BAF_SCALE_H_PHASE		(3 << 28 | 2 << 17)
/* Gamma DMI word: 14-bit base, then a signed 14-bit delta (GammaGetHighLowBits) */
#define VFE_BAF_GAMMA_RESERVED		GENMASK(31, 28)

static const struct {
	u16 offset;
	u8 start;
	u8 words;
} vfe_baf_ranges[] = {
	{ 0x0ae4, 0, 3 }, /* config and luma conversion */
	{ 0x0af0, 3, 9 }, /* horizontal FIR and two IIR sections */
	{ 0x0b40, 23, 3 }, /* vertical IIR, first section */
	{ 0x0c9c, 110, 2 }, /* vertical IIR, second section */
	{ 0x0b4c, 26, 1 }, /* output shifts */
	{ 0x0b50, 27, 5 }, /* horizontal threshold/coring */
	{ 0x0b78, 37, 5 }, /* vertical threshold/coring */
	{ 0x0b8c, 42, 2 }, /* coring gains */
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
	/*
	 * Five 5-bit indices per word at a 6-bit stride; CORING_CFG_3 holds
	 * IND_15 [4:0] and IND_16 [10:6] (titan170_ife.h). The A52 stock buffers
	 * decode to 17 entries this way: 0x0 0x03081040 0x0b247144 0x40d.
	 */
	for (i = 0; i < ARRAY_SIZE(input->index); i++) {
		unsigned int word = base + 1 + i / 5;
		unsigned int shift = (i % 5) * 6;

		if (input->index[i] > 0x1f)
			return -ERANGE;
		words[word] |= (u32)input->index[i] << shift;
	}
	return 0;
}

int vfe_baf_parse(struct vfe_baf_config *config,
		  const struct camss_params_baf *input)
{
	unsigned int horizontal_shift = 0, vertical_shift = 0;
	unsigned int i;
	int ret;

	memset(config, 0, sizeof(*config));
	if (input->g_sel > 1 || input->gamma_en > 1 || input->ch_y > 1 ||
	    memchr_inv(input->_pad, 0, sizeof(input->_pad)) || input->_pad2)
		return -EINVAL;
	/* Y_CONV A0..A2 are 12-bit Q11 fields; CamX scales them up to 1.999. */
	for (i = 0; i < ARRAY_SIZE(input->y_q11); i++)
		if (input->y_q11[i] > 0xfff)
			return -ERANGE;

	config->frame_tag = input->frame_tag;
	config->left = input->left;
	config->top = input->top;
	config->width = input->width;
	config->height = input->height;
	config->gamma_enabled = input->gamma_en;
	/*
	 * SCALE_EN (bit 4) stays off, as IFEBFStats23 (the BF module of Titan
	 * 17x CamX) leaves it in single-IFE mode unless AF asks for scaling:
	 * with it on, the ROI is taken in the 2:1 scaled line, so a CAMIF ROI
	 * reaching past column ~1000 of a 2016 wide frame never ends the BF
	 * frame and the bus reports a BF violation (WM14) at the next SOF.
	 */
	config->reg[0] = VFE_BAF_H1_IIR_EN | VFE_BAF_V_IIR_EN | input->g_sel |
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

	if (!input->gamma_en)
		return 0;
	for (i = 0; i < VFE_BAF_GAMMA_WORDS; i++) {
		if (input->gamma[i] & VFE_BAF_GAMMA_RESERVED)
			return -ERANGE;
		config->gamma[i] = input->gamma[i];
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

void vfe_baf_dmi_select(struct vfe_device *vfe, u32 ram)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_baf_dmi_select, vfe, ram);
	writel_relaxed(VFE_DMI_AUTO_INC_EN | ram, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
}

static void vfe_baf_dmi64(struct vfe_device *vfe, u64 value)
{
	vfe_dmi64_write(vfe, lower_32_bits(value), upper_32_bits(value));
}

bool vfe_baf_same_window(const struct vfe_baf_config *a, const struct vfe_baf_config *b)
{
	return a->left == b->left && a->top == b->top &&
	       a->width == b->width && a->height == b->height;
}

void vfe_baf_frame(struct vfe_device *vfe, u32 width, u32 height)
{
	/* SetActiveWindow: IIR margins inside the CAMIF frame. */
	writel_relaxed(VFE_BAF_ACTIVE_X_MARGIN | VFE_BAF_ACTIVE_Y_MARGIN << 16,
		       vfe->base + 0x0ca4);
	writel_relaxed((width - VFE_BAF_ACTIVE_X_MARGIN) |
		       (height - VFE_BAF_ACTIVE_Y_MARGIN) << 16, vfe->base + 0x0ca8);
	/*
	 * Still programmed with SCALE_EN off, as verified on hardware.
	 * DownscalerConfig, centered crop: H_IN = width / 2 - 1 and
	 * H_OUT = width / 4 - 1, SCALE_Y_IN_WIDTH = H_IN, skip count, MN and
	 * phase init 0. A52 stock, CAMIF width 4624: 0x04830907.
	 */
	writel_relaxed((width / 2 - 1) | (width / 4 - 1) << 16, vfe->base + 0x0b94);
	writel_relaxed(VFE_BAF_SCALE_H_PHASE, vfe->base + 0x0b98);
	writel_relaxed(0, vfe->base + 0x0b9c);
	writel_relaxed(0, vfe->base + 0x0ba0);
	writel_relaxed(width / 2 - 1, vfe->base + 0x0ba4);
	writel_relaxed(0, vfe->base + 0x0ba8);
}

void vfe_baf_registers(struct vfe_device *vfe, const struct vfe_baf_config *config, u8 bank)
{
	/* Stock flips both banks with every update (IFEBFStats24::CreateCmdList). */
	u32 banks = bank ? VFE_BAF_GAMMA_BANK | VFE_BAF_ROI_BANK : 0;
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(vfe_baf_ranges); i++)
		for (j = 0; j < vfe_baf_ranges[i].words; j++)
			writel_relaxed(config->reg[vfe_baf_ranges[i].start + j] |
				       (vfe_baf_ranges[i].start + j ? 0 : banks),
				       vfe->base + vfe_baf_ranges[i].offset + 4 * j);
}

void vfe_baf_upload(struct vfe_device *vfe, const struct vfe_baf_config *config, u8 bank)
{
	u64 roi = (u64)config->left << 41 | (u64)config->top << 27 |
		  (u64)config->width << 14 | config->height;
	unsigned int i;

	vfe_baf_dmi_select(vfe, VFE_DMI_BAF_ROI(bank));
	vfe_baf_dmi64(vfe, config->frame_tag);
	vfe_baf_dmi64(vfe, roi);
	vfe_baf_dmi64(vfe, 0);
	if (config->gamma_enabled) {
		vfe_baf_dmi_select(vfe, VFE_DMI_BAF_GAMMA(bank));
		for (i = 0; i < VFE_BAF_GAMMA_WORDS; i++)
			writel_relaxed(config->gamma[i], vfe->base + VFE_DMI_DATA_LO);
	}
	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
	/* Drain posted DMI writes, as vfe_pix_rgb_lut(); the caller sets STATS_EN. */
	readl(vfe->base + VFE_DMI_CFG);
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
	/* The hardware does not tell the window, and this is the first one. */
	if (dst->frame_tag == config->frame_tag || !vfe170_baf_window) {
		dst->left = config->left;
		dst->top = config->top;
		dst->width = config->width;
		dst->height = config->height;
	}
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
