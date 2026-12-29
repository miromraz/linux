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
 * A photo merged from several frames (4624x3468 only) uses more formats, on this
 * node and on the IPE node "qcom-icp-ipe-mfnr". The pair of formats is the job;
 * the size of every plane is what G_FMT returns:
 *   BPS   SGRBG10P -> BPS_PYR_REG  a frame, noise reduction off
 *   IPE   BPS_PYR  -> MF_AVG       the first frame starts the average
 *   IPE   MF_DS4   -> MF_DS        smaller planes of the average for a merge
 *   IPE   MF_PAIR  -> MF_AVG       the average and a further frame, merged
 *   IPE   MF_PAIR  -> MF_MERGED    the same with the last frame
 *   BPS   MF_MERGED -> BPS_PYR     noise reduction of the merged picture
 * and "qcom-icp-ipe-still" makes the photo from that pyramid.
 *
 * A photo can also be merged from raws, by software between two jobs (4624x3468 only):
 *   BPS   SGRBG10P -> SGRBG10      a frame, the raw blocks only
 *   BPS   SGRBG10  -> BPS_PYR      the merged raw, the other blocks
 * This SGRBG10 has bytesperline 9248, its values are 0..1023 and black is 0. The
 * first job uses BLS, DEMUX, LIN, LSC, ABF, PDPC and GIC*, the second WB, DEMOSAIC,
 * CC, CST, GAMMA, GTM and HNR; either ignores the other's blocks.
 *
 * Controls hold hardware field values, never addresses or register offsets.
 * Each block control is a V4L2_CTRL_TYPE_U16 array overlaying one struct
 * below (set it through v4l2_ext_control.ptr). A block is used only while its
 * bit is set in V4L2_CID_QCOM_ICP_BPS_BLOCKS; otherwise it keeps the values of
 * the driver's template firmware (qcom/sm7125/a52q-bps-still.bin). Blocks with
 * wider fields use the same U16 type: the array is only the carrier of the
 * struct's bytes. Out-of-range fields fail with ERANGE.
 *
 * This interface is private to the driver and may still change.
 */
#ifndef _UAPI_LINUX_QCOM_ICP_BPS_H
#define _UAPI_LINUX_QCOM_ICP_BPS_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>
#include <linux/videodev2.h>

#define V4L2_PIX_FMT_QCOM_BPS_PYR	v4l2_fourcc('Q', 'B', 'P', 'Y')
/* 5 planes: those of BPS_PYR, then the registration image, linear NV12 1600x1216 */
#define V4L2_PIX_FMT_QCOM_BPS_PYR_REG	v4l2_fourcc('Q', 'B', 'P', 'R')
/* 2 planes: average full (UBWC TP10, opaque), average DS4 */
#define V4L2_PIX_FMT_QCOM_MF_AVG	v4l2_fourcc('Q', 'M', 'A', 'V')
/* 1 plane: average DS4 */
#define V4L2_PIX_FMT_QCOM_MF_DS4	v4l2_fourcc('Q', 'M', 'D', '4')
/* 2 planes: average DS16 and DS64 */
#define V4L2_PIX_FMT_QCOM_MF_DS		v4l2_fourcc('Q', 'M', 'D', 'S')
/* 8 planes: average full, DS4, DS16, DS64, then the same of the new frame */
#define V4L2_PIX_FMT_QCOM_MF_PAIR	v4l2_fourcc('Q', 'M', 'P', 'A')
/* 1 plane: the merged picture, full size PD10 */
#define V4L2_PIX_FMT_QCOM_MF_MERGED	v4l2_fourcc('Q', 'M', 'M', 'G')

#define V4L2_CID_QCOM_ICP_BPS_BASE	(V4L2_CID_USER_BASE + 0x1340)
#define V4L2_CID_QCOM_ICP_BPS_BLOCKS	(V4L2_CID_QCOM_ICP_BPS_BASE + 0)
#define V4L2_CID_QCOM_ICP_BPS_WB	(V4L2_CID_QCOM_ICP_BPS_BASE + 1)
#define V4L2_CID_QCOM_ICP_BPS_DEMUX	(V4L2_CID_QCOM_ICP_BPS_BASE + 2)
#define V4L2_CID_QCOM_ICP_BPS_DEMOSAIC	(V4L2_CID_QCOM_ICP_BPS_BASE + 3)
#define V4L2_CID_QCOM_ICP_BPS_CC	(V4L2_CID_QCOM_ICP_BPS_BASE + 4)
#define V4L2_CID_QCOM_ICP_BPS_CST	(V4L2_CID_QCOM_ICP_BPS_BASE + 5)
#define V4L2_CID_QCOM_ICP_BPS_LIN	(V4L2_CID_QCOM_ICP_BPS_BASE + 6)
#define V4L2_CID_QCOM_ICP_BPS_GAMMA	(V4L2_CID_QCOM_ICP_BPS_BASE + 7)
#define V4L2_CID_QCOM_ICP_BPS_LSC	(V4L2_CID_QCOM_ICP_BPS_BASE + 8)
#define V4L2_CID_QCOM_ICP_BPS_BLS	(V4L2_CID_QCOM_ICP_BPS_BASE + 9)
#define V4L2_CID_QCOM_ICP_BPS_GTM	(V4L2_CID_QCOM_ICP_BPS_BASE + 10)
#define V4L2_CID_QCOM_ICP_BPS_ABF	(V4L2_CID_QCOM_ICP_BPS_BASE + 11)
#define V4L2_CID_QCOM_ICP_BPS_PDPC	(V4L2_CID_QCOM_ICP_BPS_BASE + 12)
#define V4L2_CID_QCOM_ICP_BPS_GIC	(V4L2_CID_QCOM_ICP_BPS_BASE + 13)
#define V4L2_CID_QCOM_ICP_BPS_HNR	(V4L2_CID_QCOM_ICP_BPS_BASE + 14)
#define V4L2_CID_QCOM_ICP_BPS_GIC_SCALE	(V4L2_CID_QCOM_ICP_BPS_BASE + 15)
#define V4L2_CID_QCOM_ICP_BPS_GIC_RADIUS	(V4L2_CID_QCOM_ICP_BPS_BASE + 16)
/*
 * Bitmask of blocks to switch off, whatever BLOCKS and the template say: LIN, GTM,
 * HNR and GIC_SCALE. The last one is the noise filter in the green imbalance block
 * ("PNR"); its settings may stay as they are. A photo of 3264x2448 or 2576x1932
 * without it fails, the stock camera always has it on there. Two jobs do not follow
 * the mask: BPS_PYR_REG never runs HNR, and MF_MERGED runs HNR and nothing else.
 * Nor do the jobs with SGRBG10 follow it for a block that they do not use.
 * Without HNR a BPS_PYR job fails.
 */
#define V4L2_CID_QCOM_ICP_BPS_MODULES_OFF	(V4L2_CID_QCOM_ICP_BPS_BASE + 17)

/* Bits of V4L2_CID_QCOM_ICP_BPS_BLOCKS */
#define QCOM_ICP_BPS_BLOCK_WB		(1U << 0)
#define QCOM_ICP_BPS_BLOCK_DEMUX	(1U << 1)
#define QCOM_ICP_BPS_BLOCK_DEMOSAIC	(1U << 2)
#define QCOM_ICP_BPS_BLOCK_CC		(1U << 3)
#define QCOM_ICP_BPS_BLOCK_CST		(1U << 4)
#define QCOM_ICP_BPS_BLOCK_LIN		(1U << 5)
#define QCOM_ICP_BPS_BLOCK_GAMMA	(1U << 6)
#define QCOM_ICP_BPS_BLOCK_LSC		(1U << 7)
#define QCOM_ICP_BPS_BLOCK_BLS		(1U << 8)
#define QCOM_ICP_BPS_BLOCK_GTM		(1U << 9)
#define QCOM_ICP_BPS_BLOCK_ABF		(1U << 10)
#define QCOM_ICP_BPS_BLOCK_PDPC		(1U << 11)
#define QCOM_ICP_BPS_BLOCK_GIC		(1U << 12)
#define QCOM_ICP_BPS_BLOCK_HNR		(1U << 13)
#define QCOM_ICP_BPS_BLOCK_GIC_SCALE	(1U << 14)
#define QCOM_ICP_BPS_BLOCK_GIC_RADIUS	(1U << 15)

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

struct qcom_icp_bps_lsc {		/* 17x13 meshes R, Gr, Gb, B; Q10, 1024..8191 */
	__u16 gain[4][221];
};

struct qcom_icp_bps_bls {		/* black level; also subtracted by PDPC */
	__u16 offset;		/* 14 bit */
	__u16 reserved;
	__u32 scale;		/* Q11, 17 bit */
	__u16 threshold[4];	/* R, Gr, Gb, B; 14 bit */
};

struct qcom_icp_bps_gtm {		/* 64 LUT entries */
	__u32 base[64];		/* 18 bit */
	__s32 slope[64];		/* 26 bit */
};

/* Fields of the 42 ABF registers 0x2268..0x230c, then the three LUTs */
struct qcom_icp_bps_abf {
	__u32 r_square_init;
	__u16 edge_softness[4];
	__u16 distance_level[3][6];
	__u16 curve_offset[4];
	__u16 filter_strength[4];
	__u16 minmax_bls;
	__u16 minmax_max_shift;
	__u16 minmax_min_shift;
	__u16 minmax_offset;
	__s16 bx;
	__s16 by;
	__u16 r_square_scale;
	__u16 r_square_shift;
	__u16 rnr_anchor[4];
	__u16 rnr_base0[4];
	__u16 rnr_slope0[4];
	__u16 rnr_shift0[4];
	__u16 rnr_shift1[4];
	__u16 rnr_base1[4];
	__s16 rnr_slope1[4];
	__u16 nprsv_anchor[4];
	__u16 nprsv_base[2][4];
	__s16 nprsv_slope[2][4];
	__u16 nprsv_shift[2][4];
	__u16 activity_factor0;
	__u16 activity_factor1;
	__u16 activity_threshold0;
	__u16 activity_threshold1;
	__u16 activity_smooth_threshold0;
	__u16 activity_smooth_threshold1;
	__u16 dark_threshold;
	__u16 gr_ratio;
	__u16 rg_ratio;
	__u16 bg_ratio;
	__u16 gb_ratio;
	__u16 br_ratio;
	__u16 rb_ratio;
	__u16 edge_count_low;
	__u16 edge_detect_threshold;
	__u16 edge_detect_noise_scalar;
	__u16 edge_smooth_strength;
	__u16 edge_smooth_noise_scalar[4];
	__u16 noise[65];
	__u16 activity[32];
	__u16 dark[42];
};

struct qcom_icp_bps_pdpc {		/* named by tuning value index */
	__u16 v0, v1;		/* 8 bit */
	__u16 v4, v5, v6, v7, v8, v11;	/* 14 bit */
	__u16 cross;		/* value 10: 0 or 1 */
	__u16 v9;		/* 0 or 1 */
	/* Per shot, not tuning: AEC exposure-gain ratio and AWB ratios */
	__u16 exp_ratio;		/* Q10, not 0; 1024 for one exposure */
	__u16 exp_recip;		/* Q8, not 0 */
	__u32 rg, bg, gr, gb;	/* R/G, B/G, G/R, G/B, Q12, 0x80..0x1ffff */
};

struct qcom_icp_bps_gic {
	__u16 strength;		/* Q8, <= 256 */
	__u16 scale;		/* Q6, 10 bit */
	__u16 offset;		/* 14 bit */
	__u16 pnr;		/* Q8, <= 256 */
	__u16 noise[65];		/* Q2, <= 2048 */
	__u16 reserved;
};

struct qcom_icp_bps_hnr {
	/*
	 * Non-face configuration registers 0x3c8c, 0x3c90, 0x3ca8..0x3cb0 and
	 * 0x3ce4..0x3d24 as words; bits outside the known fields are rejected.
	 */
	__u32 config[22];
	__u8 lnr[33];		/* 6 bit */
	__u8 fnr_gain[17];	/* 6 bit */
	__u8 fnr_clamp[17];
	__u8 fnr_ac[17];		/* 6 bit */
	__u8 snr[17];		/* 5 bit */
	__u8 blend_lnr[17];
	__u8 blend_snr[17];	/* 5 bit */
	__u8 nr_gain[33];
	__u8 cnr_gain[25];	/* 6 bit */
	__u8 smoothing;		/* 0x3ca8 bits 29:28, firmware policy */
	__u8 reserved[2];
};

/*
 * Added after the blocks above, so that their controls keep their size: a
 * userspace that does not know it leaves the template's 1.0 in the registers.
 */
struct qcom_icp_bps_gic_scale {
	/* second noise scale, registers 0x20b4..0x20c0 */
	__u16 pnr_scale[4];		/* Q6, <= 1023; 64 is 1.0 */
};

/*
 * Noise gain of the green imbalance correction by the distance from the picture's
 * centre, registers 0x2078..0x20b0. For a picture of w x h, with r the tuning's
 * radii 0..6 and s its strengths 0..1:
 *   bx, by = -(w / 2), -(h / 2); r_square_init = bx * bx + by * by
 *   r_square_shift: the smallest that leaves m = r_square_init >> shift below 8192
 *   r_square_scale = min(127, 0x3ffc0 / m)
 *   anchor[i] = min(1023, 4095 * (r[i] / r[6])^2)
 *   gain[i] = 256 * (1 + s[i] * (i / 4)^2)
 *   slope[i] / 2^shift[i]: the rise to gain[i + 1] per anchor step, from the anchors
 *   before the clamp, with the largest shift that keeps the slope below 1024
 * A userspace that does not know it keeps the template's, made for 4624x3468.
 */
struct qcom_icp_bps_gic_radius {
	__u32 r_square_init;		/* 28 bit */
	__s16 bx, by;			/* 14 bit */
	__u16 r_square_scale;		/* 7 bit */
	__u16 r_square_shift;		/* 4 bit */
	__u16 anchor[6];		/* 10 bit */
	__u16 gain[6];			/* Q8, 10 bit */
	__s16 slope[6];			/* 11 bit */
	__u16 shift[6];			/* 4 bit */
};

#endif
