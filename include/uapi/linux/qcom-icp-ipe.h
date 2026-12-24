/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Qualcomm ICP IPE mem2mem node "qcom-icp-ipe": linear NV12 in and out.
 *
 * "qcom-icp-ipe-still" is the multi-planar node of the stock multi-pass still:
 * V4L2_PIX_FMT_QCOM_BPS_PYR in, NV12 out, 4624x3468. It has the same controls,
 * takes the ANR_DC ones too and needs the stock stage set (all of CST, CC,
 * gamma, 2D LUT, CV, chroma suppression, ASF with both layers and contrast,
 * ANR, LTM, TF, grain). TF runs there without history.
 *
 * Controls hold hardware field values, never addresses or register offsets.
 * Every control is validated on its own; a stage is used only while its bit is
 * set in V4L2_CID_QCOM_ICP_IPE_STAGES. Out-of-range values fail with ERANGE.
 * Stock-derived parameters are written for the 10-bit domain, which needs
 * eightBitOutputAlignment in the input ICA words (INPUT_ICA).
 *
 * The TDL, CS and GRA controls are V4L2_CTRL_TYPE_U32 arrays overlaying the
 * structs below (set them through v4l2_ext_control.ptr).
 *
 * This interface is private to the driver and may still change.
 */
#ifndef _UAPI_LINUX_QCOM_ICP_IPE_H
#define _UAPI_LINUX_QCOM_ICP_IPE_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>

#define V4L2_CID_QCOM_ICP_IPE_BASE		(V4L2_CID_USER_BASE + 0x1300)
#define V4L2_CID_QCOM_ICP_IPE_STAGES		(V4L2_CID_QCOM_ICP_IPE_BASE + 0)
#define V4L2_CID_QCOM_ICP_IPE_CCM		(V4L2_CID_QCOM_ICP_IPE_BASE + 1)
#define V4L2_CID_QCOM_ICP_IPE_CST		(V4L2_CID_QCOM_ICP_IPE_BASE + 2)
#define V4L2_CID_QCOM_ICP_IPE_CV		(V4L2_CID_QCOM_ICP_IPE_BASE + 3)
#define V4L2_CID_QCOM_ICP_IPE_GAMMA		(V4L2_CID_QCOM_ICP_IPE_BASE + 4)
#define V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS	(V4L2_CID_QCOM_ICP_IPE_BASE + 5)
#define V4L2_CID_QCOM_ICP_IPE_ASF_REGS		(V4L2_CID_QCOM_ICP_IPE_BASE + 6)
#define V4L2_CID_QCOM_ICP_IPE_ASF_LUT		(V4L2_CID_QCOM_ICP_IPE_BASE + 7)
#define V4L2_CID_QCOM_ICP_IPE_ANR_PARAMS	(V4L2_CID_QCOM_ICP_IPE_BASE + 8)
#define V4L2_CID_QCOM_ICP_IPE_ANR_REGS		(V4L2_CID_QCOM_ICP_IPE_BASE + 9)
#define V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS	(V4L2_CID_QCOM_ICP_IPE_BASE + 10)
#define V4L2_CID_QCOM_ICP_IPE_LTM_LUTS		(V4L2_CID_QCOM_ICP_IPE_BASE + 11)
#define V4L2_CID_QCOM_ICP_IPE_TF_PARAMS		(V4L2_CID_QCOM_ICP_IPE_BASE + 12)
#define V4L2_CID_QCOM_ICP_IPE_TF_REGS		(V4L2_CID_QCOM_ICP_IPE_BASE + 13)
#define V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT	(V4L2_CID_QCOM_ICP_IPE_BASE + 14)
#define V4L2_CID_QCOM_ICP_IPE_TF_RESET		(V4L2_CID_QCOM_ICP_IPE_BASE + 15)
#define V4L2_CID_QCOM_ICP_IPE_TF_ICA		(V4L2_CID_QCOM_ICP_IPE_BASE + 16)
#define V4L2_CID_QCOM_ICP_IPE_INPUT_ICA		(V4L2_CID_QCOM_ICP_IPE_BASE + 17)
#define V4L2_CID_QCOM_ICP_IPE_TDL		(V4L2_CID_QCOM_ICP_IPE_BASE + 18)
#define V4L2_CID_QCOM_ICP_IPE_CS		(V4L2_CID_QCOM_ICP_IPE_BASE + 19)
#define V4L2_CID_QCOM_ICP_IPE_GRA		(V4L2_CID_QCOM_ICP_IPE_BASE + 20)
/* ANR over DS4, DS16, DS64: U32 [3][14] and [3][327], as ANR_PARAMS and ANR_REGS. */
#define V4L2_CID_QCOM_ICP_IPE_ANR_DC_PARAMS	(V4L2_CID_QCOM_ICP_IPE_BASE + 21)
#define V4L2_CID_QCOM_ICP_IPE_ANR_DC_REGS	(V4L2_CID_QCOM_ICP_IPE_BASE + 22)
/*
 * "qcom-icp-ipe-video" (stock preview/video topology, 1440x1080): the output
 * queue takes NV12, DS4 and DS16 planes, capture is NV12 of 1440x1088 with
 * bytesperline 1536 (picture is the top 1080 lines). TF keeps a reference
 * pyramid per stream; TF_RESET drops it. It takes the controls above (ANR_DC
 * slots 0, 1 are DS4 and DS16) and these, all per frame.
 * TF over DS4, DS16: U32 [2][86] and [2][94]. ICA2 perspective LUT: U32 [72].
 *
 * Set to 2304x1296 the output queue takes the picture of a stabilised 1080p
 * recording: capture is NV12 of 1920x1088, the picture without a margin of
 * 192 columns and 108 lines on each side, warped by ICA1_GRID, and TF has no
 * history. The grid, U32 [2][832], is the two ICA10 tables: 64 bit points, x in
 * bits 33:17, y in 16:0, two's complement 1/8 pixels of a picture of 8192x6144
 * from its centre, where a place of the picture is taken from. 25 rows of 33
 * points 256 pixels apart and the four corners 4352, 3328 pixels off the centre;
 * even points in the first table, odd ones in the second. All zero: no warp.
 */
#define V4L2_CID_QCOM_ICP_IPE_TF_DC_PARAMS	(V4L2_CID_QCOM_ICP_IPE_BASE + 23)
#define V4L2_CID_QCOM_ICP_IPE_TF_DC_REGS	(V4L2_CID_QCOM_ICP_IPE_BASE + 24)
#define V4L2_CID_QCOM_ICP_IPE_ICA2_LUT		(V4L2_CID_QCOM_ICP_IPE_BASE + 25)
#define V4L2_CID_QCOM_ICP_IPE_ICA1_GRID		(V4L2_CID_QCOM_ICP_IPE_BASE + 26)

/* Bits of V4L2_CID_QCOM_ICP_IPE_STAGES */
#define QCOM_ICP_IPE_STAGE_CCM		(1U << 0)
#define QCOM_ICP_IPE_STAGE_CST		(1U << 1)
#define QCOM_ICP_IPE_STAGE_CV		(1U << 2)
#define QCOM_ICP_IPE_STAGE_GAMMA	(1U << 3)
#define QCOM_ICP_IPE_STAGE_ASF		(1U << 4)
#define QCOM_ICP_IPE_STAGE_ANR		(1U << 5)
#define QCOM_ICP_IPE_STAGE_LTM		(1U << 6)
#define QCOM_ICP_IPE_STAGE_TF		(1U << 7)
#define QCOM_ICP_IPE_STAGE_TDL		(1U << 8)
#define QCOM_ICP_IPE_STAGE_CS		(1U << 9)
#define QCOM_ICP_IPE_STAGE_GRA		(1U << 10)

/* 2D colour LUT (stock tdl10): 11 control registers, then the DMI tables. */
struct qcom_icp_ipe_tdl {
	__u32 control[11];
	__s32 bank[8][112];	/* hue banks 1..4, saturation banks 5..8; -511..511 */
	__s32 inv_hue[24];	/* 0..16383 */
	__s32 inv_sat[15];	/* 0..2047 */
	__s32 hue[25];		/* 0..12288 */
	__s32 sat[16];		/* 0..2048 */
};

/* Chroma suppression (stock cs20) */
struct qcom_icp_ipe_cs {
	__u16 knee[16];		/* 10 bit */
	__u16 weight[16];	/* 11 bit */
	__u16 threshold[16];	/* 9 bit */
	__u16 slope[16];	/* 12 bit */
	__u16 inverse[16];	/* 12 bit */
	__u32 q[2];		/* luma, chroma; 0..3 */
};

/* Grain adder (stock gra10) */
struct qcom_icp_ipe_gra {
	__u32 lut[3][32];	/* Y, Cb, Cr; 0..255 */
	__u32 dither_c, dither_y;	/* 0 or 1 */
	__u32 strength;		/* 0..255 */
	__u32 frame_seed;	/* stock: 6 * request id + 1 */
	__u32 seed[2];
};

#endif
