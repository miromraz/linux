// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/array_size.h>

#include "qcom_jenc_ops.h"
#include "qcom_jenc_res.h"

#include "qcom_jenc_v420_hw_info.h"

const struct qcom_dev_resources qcom_t165_t480_jpeg_drvdata = {
	.hw_ops			= &qcom_jpeg_default_ops,
	.ref_clk_hz		= 600000000UL,
	.ref_throughput_mpps	= 110UL,
};

static const char * const sm7125_opp_pds[] = { "cx" };

const struct qcom_dev_resources qcom_sm7125_jpeg_drvdata = {
	.hw_ops			= &qcom_jpeg_default_ops,
	.ref_clk_hz		= 600000000UL,
	.ref_throughput_mpps	= 110UL,
	.opp_pds		= sm7125_opp_pds,
	.num_opp_pds		= ARRAY_SIZE(sm7125_opp_pds),
};
