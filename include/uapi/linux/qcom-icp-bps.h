/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Qualcomm ICP BPS mem2mem node "qcom-icp-bps" (SM7125, 4624x3468 stills).
 *
 * OUTPUT_MPLANE: V4L2_PIX_FMT_SGRBG10P, one plane, bytesperline 5792.
 * CAPTURE_MPLANE: V4L2_PIX_FMT_QCOM_BPS_PYR, four planes:
 *   0  linear NV12, stride 4624: Y 4624x3468, then CbCr 4624x1734
 *   1  DS4  (1156x868) PD10, stride 4800, 436 rows
 *   2  DS16  (290x218) PD10, stride 1344, 112 rows (the last is not written)
 *   3  DS64    (74x56) PD10, stride 384, 28 rows
 * PD10 is the engine's packed 10-bit pyramid format that the IPE reads; its
 * pixel layout is not otherwise documented here.
 *
 * Controls hold hardware field values, never addresses or register offsets.
 * Each block control is a V4L2_CTRL_TYPE_U16 array overlaying one struct
 * below (set it through v4l2_ext_control.ptr). A block is used only while its
 * bit is set in V4L2_CID_QCOM_ICP_BPS_BLOCKS; otherwise it, and the blocks
 * that have no control, keep the values of the driver's template firmware
 * (qcom/sm7125/a52q-bps-still.bin). Out-of-range fields fail with ERANGE.
 *
 * This interface is private to the driver and may still change.
 */
#ifndef _UAPI_LINUX_QCOM_ICP_BPS_H
#define _UAPI_LINUX_QCOM_ICP_BPS_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#define V4L2_PIX_FMT_QCOM_BPS_PYR	v4l2_fourcc('Q', 'B', 'P', 'Y')

#define V4L2_CID_QCOM_ICP_BPS_BASE	(V4L2_CID_USER_BASE + 0x1340)
#define V4L2_CID_QCOM_ICP_BPS_BLOCKS	(V4L2_CID_QCOM_ICP_BPS_BASE + 0)
#define V4L2_CID_QCOM_ICP_BPS_WB	(V4L2_CID_QCOM_ICP_BPS_BASE + 1)
#define V4L2_CID_QCOM_ICP_BPS_DEMUX	(V4L2_CID_QCOM_ICP_BPS_BASE + 2)
#define V4L2_CID_QCOM_ICP_BPS_DEMOSAIC	(V4L2_CID_QCOM_ICP_BPS_BASE + 3)
#define V4L2_CID_QCOM_ICP_BPS_CC	(V4L2_CID_QCOM_ICP_BPS_BASE + 4)
#define V4L2_CID_QCOM_ICP_BPS_CST	(V4L2_CID_QCOM_ICP_BPS_BASE + 5)
#define V4L2_CID_QCOM_ICP_BPS_LIN	(V4L2_CID_QCOM_ICP_BPS_BASE + 6)
#define V4L2_CID_QCOM_ICP_BPS_GAMMA	(V4L2_CID_QCOM_ICP_BPS_BASE + 7)

/* Bits of V4L2_CID_QCOM_ICP_BPS_BLOCKS */
#define QCOM_ICP_BPS_BLOCK_WB		(1U << 0)
#define QCOM_ICP_BPS_BLOCK_DEMUX	(1U << 1)
#define QCOM_ICP_BPS_BLOCK_DEMOSAIC	(1U << 2)
#define QCOM_ICP_BPS_BLOCK_CC		(1U << 3)
#define QCOM_ICP_BPS_BLOCK_CST		(1U << 4)
#define QCOM_ICP_BPS_BLOCK_LIN		(1U << 5)
#define QCOM_ICP_BPS_BLOCK_GAMMA	(1U << 6)

/* White balance gains, Q10, 1..32767 */
struct qcom_icp_bps_wb {
	__u16 r, g, b;
	__u16 reserved;
};

struct qcom_icp_bps_demux {
	__u16 black;		/* 12 bit */
	__u16 gain_r, gain_ge, gain_go, gain_b;	/* Q10, 1..32767 */
	__u16 reserved;
};

struct qcom_icp_bps_demosaic {
	__u16 lambda_g, lambda_rb;	/* <= 255 */
	__s16 edge_weight;		/* Q10, -512..511 */
	__u16 noise;			/* <= 400 */
	__u8 dir_g, dir_rb, clamp_g, clamp_rb;	/* 0 or 1 */
};

struct qcom_icp_bps_cc {
	__s16 matrix[9];	/* RGB row major, Q(7 + q_factor), 12 bit */
	__s16 offset[3];	/* RGB, 13 bit */
	__u16 q_factor;		/* 0..3 */
	__u16 reserved;
};

struct qcom_icp_bps_cst {
	__s16 m[9];		/* rows Y, Cb, Cr; Q10, 13 bit */
	__u16 o[3];		/* 10 bit */
	__s16 s[3];		/* 11 bit */
	__u16 min[3], max[3];	/* clamps, 10 bit */
	__u16 reserved;
};

/* Linearization, channels R, Gr, Gb, B; all 14 bit */
struct qcom_icp_bps_lin {
	__u16 knee[4][8];
	__u16 base[4][9];
	__u16 slope[4][9];	/* Q12 */
};

/* Gamma: 65 knots per channel, 0..1023 (the last up to 1024) */
struct qcom_icp_bps_gamma {
	__u16 g[65], b[65], r[65];
	__u16 reserved;
};

#endif
