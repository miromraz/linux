/* SPDX-License-Identifier: (GPL-2.0-only WITH Linux-syscall-note) OR BSD-2-Clause */
/*
 * Qualcomm Titan 170 low resolution motion estimation, mem2mem node
 * "qcom-lrme".
 *
 * OUTPUT_MPLANE: V4L2_PIX_FMT_QCOM_LRME_PD10, two planes of one frame pair:
 *   0  TAR, the frame whose motion is estimated
 *   1  REF, the frame it is compared with (the previous one)
 *   Each is an IFE DS4 or DS16 image in packed PD10 of the width and height
 *   set on this queue: by default 360x270, stride 1536, 136 rows, the DS4
 *   image of a 1440x1080 stream. Stock takes the DS16 image of its video
 *   streams (150x86 for 2400x1352).
 * CAPTURE_MPLANE: V4L2_PIX_FMT_QCOM_LRME_MV, one plane: a struct
 *   qcom_lrme_vector for each block of 12x8 pixels, row by row, as the stock
 *   stack consumes them (30 x 34 for 360x270). Block (col, row) is centred on
 *   pixel (min(12 * col, width - 12) + 6, min(8 * row, height - 8) + 4).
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
