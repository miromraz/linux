/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_STRIPE_H
#define QCOM_ICP_IPE_STRIPE_H

#include <linux/bits.h>
#include <linux/types.h>

/* ASF modules that widen the stripe overlap; the stripes depend on nothing else of ASF. */
#define ICP_IPE_STRIPE_ASF_LAYER1	BIT(0)
#define ICP_IPE_STRIPE_ASF_LAYER2	BIT(1)
#define ICP_IPE_STRIPE_ASF_CONTRAST	BIT(2)
#define ICP_IPE_STRIPE_ASF_EDGE_ALIGN	BIT(3)
#define ICP_IPE_STRIPE_ASF_MASK		GENMASK(3, 0)
/* The ANR full pass adds 12 pixels of fetch margin on each side (measured with the original routine). */
#define ICP_IPE_STRIPE_ANR		BIT(4)
/* LTM image processing (DC and IP both enabled) adds 2 pixels and sets the pass IP enable. */
#define ICP_IPE_STRIPE_LTM		BIT(5)
/* TF adds 6 pixels, or 2 when luma/chroma ghost detection is disabled. */
#define ICP_IPE_STRIPE_TF		BIT(6)
#define ICP_IPE_STRIPE_TF_GHOST_DISABLE	BIT(7)
/*
 * The ANR full pass with its RNF and filter 2 bypassed (the stock preview and
 * video module configuration) adds only 6 pixels.
 */
#define ICP_IPE_STRIPE_ANR_BYPASS	BIT(8)
/* The chromatic aberration correction, a filter of 13 pixels before the LTM. */
#define ICP_IPE_STRIPE_CAC		BIT(9)
#define ICP_IPE_STRIPE_MASK		GENMASK(9, 0)

/*
 * lnr_*: the TF lens noise reduction geometry; anr_lnr_*: that of the ANR full pass.
 * anr_seed: the first number of the ANR random generator, in the leftmost stripe.
 */
struct icp_ipe_stripe_params {
	u32 flags;
	s32 lnr_start[2];
	u16 lnr_scale[2];
	s32 anr_lnr_start[2];
	s32 anr_lnr_scale;
	u32 anr_seed;
};

/* First-frame, unscaled, linear NV12 with the optional IQ modules disabled except ASF. */
struct icp_ipe_stripe_info {
	size_t bytes;
	u32 used_bytes;
	u32 cdm_bytes;
	u32 work_pixels;
	u16 stripes;
};

/* NULL/short data returns -ENOSPC with info filled and no output writes. */
int icp_ipe_stripe_generate(void *data, size_t capacity, u32 width, u32 height,
			    u32 asf, struct icp_ipe_stripe_info *info);
int icp_ipe_stripe_validate(const void *data, size_t bytes, u32 width, u32 height,
			    u32 asf, struct icp_ipe_stripe_info *info);
int icp_ipe_stripe_generate_params(void *data, size_t capacity, u32 width, u32 height,
				   const struct icp_ipe_stripe_params *params,
				   struct icp_ipe_stripe_info *info);
/* Whether the stripes of this geometry carry the LTM image processing enable. */
bool icp_ipe_stripe_ltm_ip(u32 width, u32 height);
int icp_ipe_stripe_validate_params(const void *data, size_t bytes, u32 width, u32 height,
				   const struct icp_ipe_stripe_params *params,
				   struct icp_ipe_stripe_info *info);

#endif
