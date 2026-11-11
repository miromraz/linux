/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_STRIPE_H
#define QCOM_ICP_IPE_STRIPE_H

#include <linux/types.h>

/* First-frame, unscaled, linear NV12 with the optional IQ modules disabled. */
struct icp_ipe_stripe_info {
	size_t bytes;
	u32 used_bytes;
	u32 cdm_bytes;
	u32 work_pixels;
	u16 stripes;
};

/* NULL/short data returns -ENOSPC with info filled and no output writes. */
int icp_ipe_stripe_generate(void *data, size_t capacity, u32 width, u32 height,
			    struct icp_ipe_stripe_info *info);
int icp_ipe_stripe_validate(const void *data, size_t bytes, u32 width, u32 height,
			    struct icp_ipe_stripe_info *info);

#endif
