/* SPDX-License-Identifier: (GPL-2.0-only WITH Linux-syscall-note) OR BSD-2-Clause */
/*
 * Qualcomm Titan 170 low resolution motion estimation (SM7125), mem2mem node
 * "qcom-lrme".
 *
 * OUTPUT_MPLANE: V4L2_PIX_FMT_QCOM_LRME_PD10, two planes of one frame pair:
 *   0  TAR, the frame whose motion is estimated
 *   1  REF, the frame it is compared with (the previous one)
 *   Each is a W x H packed PD10 image as the IFE writes it for DS4 or DS16:
 *   stride 4 * W rounded up to 192, H / 2 rows rounded up to 4. W and H are
 *   even, 36x24 to 360x540. The default is DS4 of 1440x1080: 360x270, stride
 *   1536, 136 rows. Stock takes DS4 if it fits, else DS16, and only DS16 in the
 *   pipelines of the Samsung camera app.
 * CAPTURE_MPLANE: V4L2_PIX_FMT_QCOM_LRME_MV, one plane of struct
 *   qcom_lrme_vector, ceil(W / 12) in a row, ceil(H / 8) rows (30 x 34 for the
 *   default), as the stock stack consumes them. Block (col, row) is centred on
 *   pixel (min(12 * col, W - 12) + 6, min(8 * row, H - 8) + 4).
 *
 * This interface is private to the driver and may still change.
 */
#ifndef _UAPI_LINUX_QCOM_LRME_H
#define _UAPI_LINUX_QCOM_LRME_H

#include <linux/types.h>
#include <linux/videodev2.h>

#define V4L2_PIX_FMT_QCOM_LRME_PD10	v4l2_fourcc('Q', 'L', 'P', 'D')
#define V4L2_PIX_FMT_QCOM_LRME_MV	v4l2_fourcc('Q', 'L', 'M', 'V')

/**
 * struct qcom_lrme_vector - motion of one block
 * @mvx: horizontal displacement into REF, in 1/16 pixel
 * @mvy: vertical displacement into REF, in 1/16 pixel
 * @value: the vector is valid if @value > 1; @value >> 1 is its score
 */
struct qcom_lrme_vector {
	__le16 mvx;
	__le16 mvy;
	__le16 value;
};

#endif
