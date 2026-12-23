/* SPDX-License-Identifier: (GPL-2.0-only WITH Linux-syscall-note) OR BSD-2-Clause */
/*
 * Qualcomm Titan 170 low resolution motion estimation (SM7125), mem2mem node
 * "qcom-lrme".
 *
 * OUTPUT_MPLANE: V4L2_PIX_FMT_QCOM_LRME_PD10, two planes of one frame pair:
 *   0  TAR, the frame whose motion is estimated
 *   1  REF, the frame it is compared with (the previous one)
 *   Each is the IFE DS4 image of a 1440x1080 stream: 360x270 packed PD10,
 *   stride 1536, 136 rows (208896 bytes). DS16 is not used by this block.
 * CAPTURE_MPLANE: V4L2_PIX_FMT_QCOM_LRME_MV, one plane: 30 x 34 vectors of
 *   struct qcom_lrme_vector, row by row (6120 bytes), as the stock stack
 *   consumes them. Block (col, row) is centred on DS4 pixel
 *   (min(12 * col, 348) + 6, min(8 * row, 262) + 4).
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
 * @mvx: horizontal displacement into REF, in 1/16 DS4 pixel
 * @mvy: vertical displacement into REF, in 1/16 DS4 pixel
 * @value: the vector is valid if @value > 1; @value >> 1 is its score
 */
struct qcom_lrme_vector {
	__le16 mvx;
	__le16 mvy;
	__le16 value;
};

#endif
