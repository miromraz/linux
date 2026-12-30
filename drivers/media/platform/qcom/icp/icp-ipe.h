/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_H
#define QCOM_ICP_IPE_H

#include <linux/build_bug.h>
#include <linux/stddef.h>
#include <linux/types.h>
#include <linux/qcom-icp-ipe.h>
#include "icp-ipe-stripe.h"

#define ICP_IPE_NUM_PORTS		14
#define ICP_IPE_NUM_PLANES		2
#define ICP_IPE_MAX_BATCH		16
#define ICP_IPE_INPUT_FULL		0
/* DS4, DS16 and DS64 inputs (BPS pyramid, PD10) and the full-size video output of a still. */
#define ICP_IPE_INPUT_DS4		1
#define ICP_IPE_OUTPUT_VIDEO		9
#define ICP_IPE_NUM_DS			3
#define ICP_IPE_FORMAT_PD10		10
#define ICP_IPE_FORMAT_UBWC_TP10	14
#define ICP_IPE_OUTPUT_DISPLAY		8
/* TF reference ports: fwdefs.h IPE_IO_IMAGES FULL_REF in/out; absent from the config while TF is off. */
#define ICP_IPE_INPUT_FULL_REF		4
#define ICP_IPE_OUTPUT_FULL_REF		10
/* TF register block: IPE_IPE_0_NPS_CLC_TF_TF_CONFIG_0, IPETFReg17xLength words (camxipetf10titan17x.cpp). */
#define ICP_IPE_TF_REG_BASE		0x2e68
#define ICP_IPE_TF_REGS			94
#define ICP_IPE_FORMAT_LINEAR_NV12	20
#define ICP_IPE_NUM_PROGRAM_ARRAYS	12
#define ICP_IPE_MAX_PROGRAMS		5
#define ICP_IPE_PROGRAM_ICA2_LUT	10
#define ICP_IPE_PROGRAM_LTM_LUT		11
#define ICP_IPE_PROGRAM_GLUT_LUT	12
#define ICP_IPE_PROGRAM_TDL_LUT		13
#define ICP_IPE_PROGRAM_ASF_LUT		14
#define ICP_IPE_PROGRAM_GRA_LUT		15
#define ICP_IPE_PROGRAM_ANR		18
#define ICP_IPE_PROGRAM_TF		19
#define ICP_IPE_PROGRAM_GENERIC		20
#define ICP_IPE_PROGRAM_SKIP		255
#define ICP_IPE_IMAGE_IOVA		0x10c00000U
#define ICP_IPE_IMAGE_SIZE		0xa9c00000U

/*
 * Host configuration. The initial subset is unscaled, linear NV12; input and
 * output share a 32-byte aligned stride from the width up to ALIGN(width, 64),
 * which covers camss frames at stride = width.
 */
struct icp_ipe_config {
	u32 width;
	u32 height;
	u32 stride;
	bool tf_enable;
	/*
	 * Non-NULL: the stock multi-pass still (ANR over DS64, DS16, DS4 and
	 * full, TF without history). The sizes of icp_still_modes only, each
	 * with its own template; tf_enable stays false.
	 */
	const struct icp_ipe_still *still;
	bool twice;	/* still: a picture of twice the width and height comes out */
	/*
	 * Non-NULL: the stock preview/video topology in one of the sizes of
	 * icp_ipe_video_size(): DS4 and DS16 inputs, ANR and TF over three
	 * levels, ICA2, UBWC TP10 reference pyramid. tf_enable is true.
	 */
	const struct icp_ipe_video *video;
	/*
	 * Non-NULL: one job of a photo merged from several frames, in a size of
	 * icp_ipe_mf_layout(). The images are those of icp_ipe_mf_ports;
	 * tf_enable stays false.
	 */
	const struct icp_ipe_mf *mf;
	enum icp_ipe_mf_job {
		ICP_IPE_MF_PREFILTER,	/* first frame -> average */
		ICP_IPE_MF_SCALE,	/* average DS4 -> its DS16 and DS64 */
		ICP_IPE_MF_MERGE,	/* average, next frame -> average */
		ICP_IPE_MF_LAST,	/* average, last frame -> picture for the BPS */
		ICP_IPE_MF_NUM_JOBS,
	} mf_job;
};

/*
 * The private still template file (stock-derived, loaded at run time): the
 * firmware IQ settings and striping of a stock still of one picture size. Module
 * words of iq are zero and filled from the controls; the stripe dither seeds are
 * rescaled from cylpf_base and grain_base to those of the frame, and the lens
 * noise reduction words follow the ANR parameters. The striping has room for 24
 * stripes; its header holds their number. The other stripes of a larger size
 * (icp_still_mode.ipe_more, ipe_twice_more) follow the structure.
 */
#define ICP_IPE_STILL_MAGIC		0x31455049	/* "IPE1" */
#define ICP_IPE_STILL_NO_TF_MAGIC	0x30455049	/* "IPE0", front mode 0 without TF */
#define ICP_IPE_STILL_DISPLAY_WIDTH	1280
#define ICP_IPE_STILL_DISPLAY_HEIGHT	960
#define ICP_IPE_STILL_STRIPES		24
#define ICP_IPE_STILL_ROOM_MAX		71	/* what stock reserves for 9248 columns */
#define ICP_IPE_STILL_STRIPE_HEADER	2292
#define ICP_IPE_STILL_STRIPE_SIZE	628
#define ICP_IPE_STILL_STRIPE_BYTES	(ICP_IPE_STILL_STRIPE_HEADER + \
	ICP_IPE_STILL_STRIPES * ICP_IPE_STILL_STRIPE_SIZE)
/* Offsets in the header: __le16 number of stripes, __le32 passes and pixels of work. */
#define ICP_IPE_STILL_HEADER_STRIPES	16
#define ICP_IPE_STILL_HEADER_ROOM	18	/* __le16: how many the stock code reserves */
#define ICP_IPE_STILL_HEADER_PASSES	20
#define ICP_IPE_STILL_HEADER_WORK	1688
#define ICP_IPE_STILL_HEADER_ENLARGE	2224	/* __le32: the enlarger runs */
struct icp_ipe_still {
	__le32 magic;
	__le32 cylpf_base;
	__le32 grain_base;
	__le32 iq[646];
	u8 stripes[ICP_IPE_STILL_STRIPE_BYTES];
};

#define ICP_IPE_VIDEO_MAGIC		0x31565049	/* "IPV1" */
#define ICP_IPE_VIDEO_WIDTH		1440
#define ICP_IPE_VIDEO_HEIGHT		1080
/* Stock output layout: the chroma plane starts after 1088 lines of 1536 bytes. */
#define ICP_IPE_VIDEO_OUT_STRIDE	1536
#define ICP_IPE_VIDEO_OUT_HEIGHT	1088
#define ICP_IPE_VIDEO_STRIPES		9
#define ICP_IPE_VIDEO_STRIPE_BYTES	(ICP_IPE_STILL_STRIPE_HEADER + \
	ICP_IPE_VIDEO_STRIPES * ICP_IPE_STILL_STRIPE_SIZE)
#define ICP_IPE_VIDEO_DS4_SIZE		(1536 * 136)
#define ICP_IPE_VIDEO_DS16_SIZE		(384 * 36)
/* One reference pyramid: UBWC TP10 full (meta Y, Y, meta C, C), DS4, DS16. */
#define ICP_IPE_VIDEO_REF_META_Y	0
#define ICP_IPE_VIDEO_REF_Y		0x5000
#define ICP_IPE_VIDEO_REF_META_C	0x225000
#define ICP_IPE_VIDEO_REF_C		0x228000
#define ICP_IPE_VIDEO_REF_DS4		0x338000
#define ICP_IPE_VIDEO_REF_DS16		(ICP_IPE_VIDEO_REF_DS4 + ICP_IPE_VIDEO_DS4_SIZE)
#define ICP_IPE_VIDEO_REF_SIZE		(ICP_IPE_VIDEO_REF_DS16 + ICP_IPE_VIDEO_DS16_SIZE)
/* ICA2: the perspective LUT (per frame) and two constant grid tables. */
#define ICP_IPE_ICA2_LUT_WORDS		72
#define ICP_IPE_ICA2_GRID_WORDS		832

/* width, height, stride, lines of a PD10 plane */
struct icp_ipe_video_ds {
	u16 width, height, stride, lines;
};

/*
 * A picture size of the video node; the output is as large as the input. The
 * temporal filter's reference is TP10 UBWC. A stripe is a column of the picture
 * that the hardware processes on its own, counted over the three passes.
 */
struct icp_ipe_video_size {
	u16 width, height;
	u16 out_width, out_height, out_stride, out_lines;
	u16 ref_stride, ref_meta_stride;
	u16 ref_lines[2], ref_meta_lines[2];	/* luma, chroma */
	struct icp_ipe_video_ds ds[2];
	u8 crop;	/* input lines above the first stripe, for another output shape */
	u8 stripes;	/* of the longest striping */
	u8 refinement;	/* TF refinement word 3 of the second steady striping, if any */
};

const struct icp_ipe_video_size *icp_ipe_video_size(u32 width, u32 height);

static inline u32 icp_ipe_video_ds_bytes(const struct icp_ipe_video_ds *ds)
{
	return ds->stride * ds->lines;
}

/* Offsets in the reference pyramid, as ICP_IPE_VIDEO_REF_*. */
static inline u32 icp_ipe_video_ref_y(const struct icp_ipe_video_size *size)
{
	return size->ref_meta_stride * size->ref_meta_lines[0];
}

static inline u32 icp_ipe_video_ref_meta_c(const struct icp_ipe_video_size *size)
{
	return icp_ipe_video_ref_y(size) + size->ref_stride * size->ref_lines[0];
}

static inline u32 icp_ipe_video_ref_c(const struct icp_ipe_video_size *size)
{
	return icp_ipe_video_ref_meta_c(size) +
	       size->ref_meta_stride * size->ref_meta_lines[1];
}

static inline u32 icp_ipe_video_ref_ds4(const struct icp_ipe_video_size *size)
{
	return icp_ipe_video_ref_c(size) + size->ref_stride * size->ref_lines[1];
}

static inline u32 icp_ipe_video_ref_ds16(const struct icp_ipe_video_size *size)
{
	return icp_ipe_video_ref_ds4(size) + icp_ipe_video_ds_bytes(&size->ds[0]);
}

static inline u32 icp_ipe_video_ref_size(const struct icp_ipe_video_size *size)
{
	return icp_ipe_video_ref_ds16(size) + icp_ipe_video_ds_bytes(&size->ds[1]);
}

/*
 * Private stock template file, as struct icp_ipe_still. The tables are the
 * striping in the steady state with the refinement of the temporal filter, that
 * of the first frame (no history, same seed base), where the size has one the
 * steady striping of the second refinement setting, and the two constant ICA2
 * grid tables. Every striping has the room of the longest.
 */
struct icp_ipe_video {
	__le32 magic;
	__le32 cylpf_base;
	__le32 iq[646];
	u8 tables[];
};

static inline size_t icp_ipe_video_stripe_bytes(const struct icp_ipe_video_size *size)
{
	return ICP_IPE_STILL_STRIPE_HEADER + size->stripes * ICP_IPE_STILL_STRIPE_SIZE;
}

static inline size_t icp_ipe_video_grid(const struct icp_ipe_video_size *size)
{
	return (size->refinement ? 3 : 2) * icp_ipe_video_stripe_bytes(size);
}

static inline size_t icp_ipe_video_bytes(const struct icp_ipe_video_size *size)
{
	return sizeof(struct icp_ipe_video) + icp_ipe_video_grid(size) +
	       2 * ICP_IPE_ICA2_GRID_WORDS * sizeof(__le32);
}

#define ICP_IPE_MF_MAGIC		0x314d5049	/* "IPM1" */
#define ICP_IPE_MF_STRIPE_CLASSES	3
#define ICP_IPE_MF_MAX_IMAGES		10
/*
 * Private stock template file, as struct icp_ipe_still, for the jobs of enum
 * icp_ipe_mf_job. The words of iq that the stripes depend on are kept: a frame
 * with others is refused. The merges have a striping per class of TF words 35
 * and 36: both set, 36 only, none.
 */
struct icp_ipe_mf {
	__le32 magic;
	__le32 cylpf_base;
	__le32 iq[ICP_IPE_MF_NUM_JOBS][646];
	u8 stripes[2][ICP_IPE_STILL_STRIPE_BYTES];
	u8 merge_stripes[2][ICP_IPE_MF_STRIPE_CLASSES][ICP_IPE_STILL_STRIPE_BYTES];
	__le32 ica2_grid[2][ICP_IPE_ICA2_GRID_WORDS];
};

/* One image of such a job: strides, rows and places of its two planes and their metadata. */
struct icp_ipe_mf_layout {
	u16 format, width, height;
	u16 stride[ICP_IPE_NUM_PLANES], rows[ICP_IPE_NUM_PLANES];
	u16 meta_stride[ICP_IPE_NUM_PLANES], meta_rows[ICP_IPE_NUM_PLANES];
	u32 offset[ICP_IPE_NUM_PLANES], meta_offset[ICP_IPE_NUM_PLANES];
	u32 size;
};

enum icp_ipe_mf_image {
	ICP_IPE_MF_NV12,
	ICP_IPE_MF_AVERAGE,
	ICP_IPE_MF_DS4,
	ICP_IPE_MF_DS16,
	ICP_IPE_MF_DS64,
	ICP_IPE_MF_MERGED,
	ICP_IPE_MF_NUM_IMAGES,
};

/* The images of each job, the inputs first. */
struct icp_ipe_mf_ports {
	u8 inputs, images;
	struct {
		u8 port;
		u8 image;	/* enum icp_ipe_mf_image */
	} image[ICP_IPE_MF_MAX_IMAGES];
};

extern const struct icp_ipe_mf_ports icp_ipe_mf_ports[ICP_IPE_MF_NUM_JOBS];

/* Image @i of @job; NULL if photos of this size are not merged. */
const struct icp_ipe_mf_layout *icp_ipe_mf_layout(u32 width, u32 height,
						  enum icp_ipe_mf_job job, unsigned int i);

/* Firmware returns these separately for each CONFIG_IO transaction. */
struct icp_ipe_requirements {
	u32 scratch_bytes;
	u32 cdm_bytes;
};

/*
 * Colour correction, out[i] = clamp(sum_j coefficient[i][j] * in[j] / 128
 * + offset[i], 0, 1023) in source matrix order R, G, B (Cr, Y, Cb when the
 * colour transform is disabled). Coefficients are signed 12-bit integers;
 * offsets are signed 11-bit integers. The supported subset requires
 * q_factor = 0, where 128 is unity.
 *
 * 8-bit NV12 enters the 10-bit pipeline unshifted (0..255) and the output is
 * rounded down by 2 bits, so stock 10-bit parameters need the input side
 * scaled by 1/4 and the matrix by 4 (512 = unity) to return to 10 bits.
 * No floating-point conversion or tuning selection is performed by the driver.
 */
struct icp_ipe_ccm {
	s16 coefficient[3][3];
	s16 offset[3];
	u8 q_factor;
};

/* One fixed continuous-register command, separate from firmware CDM workspace. */
struct icp_ipe_ccm_program {
	__le32 header;
	__le32 register_offset;
	__le32 value[9];
};

/*
 * Colour transform (YUV to RGB, before LTM), in hardware channel order:
 * channel 0, 1, 2 is Y, Cb, Cr at the input and G, B, R at the output.
 * out[i] = clamp(round(sum_j coefficient[i][j] * (in[j] - input_offset[j]) /
 * 1024) + output_offset[i], clamp_min[i], clamp_max[i]); chroma is upsampled
 * by repetition. Coefficients are signed 13-bit, input offsets signed 11-bit,
 * the rest 10-bit.
 */
struct icp_ipe_cst {
	s16 coefficient[3][3];
	s16 input_offset[3];
	u16 output_offset[3];
	u16 clamp_min[3];
	u16 clamp_max[3];
};

/*
 * Chroma enhancement (RGB to YUV, after the gamma LUT). luma[] weights R, G
 * and B (signed 12-bit, 256 = 1.0) plus a signed 11-bit luma offset. a, b,
 * c and d are the {positive, negative} chroma coefficient pairs (signed
 * 12-bit, 256 = 1.0), kcb and kcr signed 13-bit chroma offsets:
 *   t = (B - G) + b[R - G < 0] * (R - G) / 256, Cb = a[t < 0] * t / 256 + kcb
 *   t = (R - G) + d[B - G < 0] * (B - G) / 256, Cr = c[t < 0] * t / 256 + kcr
 * Chroma is then downsampled by 2x2 averaging.
 */
struct icp_ipe_cv {
	s16 luma[3];
	s16 luma_offset;
	s16 a[2];
	s16 b[2];
	s16 c[2];
	s16 d[2];
	s16 kcb;
	s16 kcr;
};

/*
 * Gamma LUT, 257 knots per channel in hardware order G, B, R on 10-bit
 * samples. Knots 0..255 are at most 1023 and the end knot at most 1024;
 * neighbouring knots differ by -512..511.
 */
#define ICP_IPE_GLUT_KNOTS		257
struct icp_ipe_glut {
	u16 knot[3][ICP_IPE_GLUT_KNOTS];
};

/*
 * Adaptive sharpening filter (stock asf30). The values are the integer
 * results of the stock calculation, not tuning data; the driver only checks
 * that they fit the hardware fields.
 *
 * params is the module configuration of the firmware (IpeIQSettings
 * AsfParameters), in this order: EN, SP_EFF_EN, SP_EFF_ABS_EN, LAYER_1_EN,
 * LAYER_2_EN, CONTRAST_EN, CHROMA_GRAD_EN, EDGE_ALIGN_EN, SKIN_EN,
 * RNR_ENABLE, NEG_ABS_Y1, SP (smooth percentage, 0..16), FACE_EN. All but SP
 * are 0 or 1 and EN must be 1 for an enabled stage. Layers 1 and 2, contrast
 * and edge alignment also widen the stripe overlap.
 *
 * reg are the 65 ASF registers from 0x6a68 in register order, without the
 * gaps at 0x6ad4, 0x6ae8 and 0x6b4c that the stock code does not write. Bits
 * outside the hardware fields must be zero; signed fields are two's
 * complement.
 *
 * lut are the nine DMI tables as 18 rows of 256 bytes that the driver packs
 * into the table words of the hardware: layer 1 then layer 2 (rows 0..5 and
 * 6..11) soft threshold, negative gain, positive gain, activity
 * normalization, gain weight and soft threshold weight; then chroma gradient
 * negative and positive (12, 13), contrast negative and positive (14, 15)
 * and the skin gain and activity tables (16, 17: 17 entries, the rest zero).
 */
#define ICP_IPE_ASF_PARAMS		13
#define ICP_IPE_ASF_REGS		65
#define ICP_IPE_ASF_LUT_ROWS		18
#define ICP_IPE_ASF_LUT_SIZE		256
#define ICP_IPE_ASF_SKIN_ENTRIES	17
struct icp_ipe_asf {
	u32 params[ICP_IPE_ASF_PARAMS];
	u32 reg[ICP_IPE_ASF_REGS];
	u8 lut[ICP_IPE_ASF_LUT_ROWS][ICP_IPE_ASF_LUT_SIZE];
};

enum icp_ipe_asf_param {
	ICP_IPE_ASF_EN,
	ICP_IPE_ASF_SP_EFF_EN,
	ICP_IPE_ASF_SP_EFF_ABS_EN,
	ICP_IPE_ASF_LAYER_1_EN,
	ICP_IPE_ASF_LAYER_2_EN,
	ICP_IPE_ASF_CONTRAST_EN,
	ICP_IPE_ASF_CHROMA_GRAD_EN,
	ICP_IPE_ASF_EDGE_ALIGN_EN,
	ICP_IPE_ASF_SKIN_EN,
	ICP_IPE_ASF_RNR_EN,
	ICP_IPE_ASF_NEG_ABS_Y1,
	ICP_IPE_ASF_SP,
	ICP_IPE_ASF_FACE_EN,
};

/*
 * Advanced noise reduction, full pass only (stock anr10 with one pass). The
 * values are the integer results of the stock calculation; the driver only
 * checks that they fit the hardware fields.
 *
 * params is the pass 0 module configuration of the firmware (IpeIQSettings
 * AnrParameters.parameters[0]): EN, the two RNF bypass words, the filter 2
 * bypass, the CYLPF bypass and the lens noise reduction lnrXStart, lnrXRelInc,
 * lnrYStart, lnrYExtStart, lnrYRelInc, lnrYExtRelInc, lnrRadiusRange,
 * lnrRadialShape and ditheringSeedFrame. EN must be 1 for an enabled stage.
 *
 * reg are the 327 registers of IPEANRRegCmd (nine continuous runs from
 * 0x1c70, 0x1c80, 0x1d00, 0x1d40, 0x1d70, 0x1dd0, 0x1e28, 0x1edc and 0x20f0
 * of 1, 32, 1, 12, 22, 14, 45, 125 and 75 words), in register order. Bits
 * outside the hardware fields must be zero. The stage widens the stripe
 * overlap by 12 pixels.
 */
#define ICP_IPE_ANR_PARAMS		14
#define ICP_IPE_ANR_REGS		327
#define ICP_IPE_ANR_RUNS		9
struct icp_ipe_anr {
	u32 params[ICP_IPE_ANR_PARAMS];
	u32 reg[ICP_IPE_ANR_REGS];
};

/*
 * Local tone mapping (stock ltm13, IPE LTM v1.3). Only the 13 look-up tables
 * and the firmware LtmParameters are written; the module registers belong to the
 * firmware. The values are the integer results of the stock calculation; the
 * driver only checks that they fit the hardware fields.
 *
 * params is IpeIQSettings LtmParameters: EN, RGAMMA_EN, LA_EN, MASK_EN,
 * dcBinInitCnt, rgb2yC1..C4, ipLceThd, ipYRatioMax, maskD0..D5, maskShift,
 * maskScale, downscaleMNHorTermination, downscaleMNVerTermination,
 * dataCollectionEnabled and ltmImgProcessEn. EN must be 1 for an enabled stage.
 *
 * lut holds the tables back to back in DMI select order (select = index + 1):
 * weight[12], LA0[64], LA1[64], curve[64], scale[64], mask[64], LCE+[16],
 * LCE-[16], reverse gamma 0..4[64 each]; 684 words. Each 64 and 16 entry table
 * word is base | (delta to the next entry << 12) in 24 bits, the reverse gamma
 * words base | (delta << 14) in 28 bits, a weight word is 16 bits.
 */
#define ICP_IPE_LTM_PARAMS		23
#define ICP_IPE_LTM_EN		0
#define ICP_IPE_LTM_DC_EN		21
#define ICP_IPE_LTM_IP_EN		22
#define ICP_IPE_LTM_TABLES		13
#define ICP_IPE_LTM_LUT_WORDS		684
struct icp_ipe_ltm {
	u32 params[ICP_IPE_LTM_PARAMS];
	u32 lut[ICP_IPE_LTM_LUT_WORDS];
};

/*
 * Temporal filter, full pass only. params and refinement are the corresponding
 * firmware fields; reg is the continuous 94-word block at ICP_IPE_TF_REG_BASE.
 * Both ghost-disable switches must agree. Dither and input substitution are
 * outside the qualified linear-NV12 topology and are rejected. Full-reference
 * history is owned by the IPE session, not supplied in this structure.
 */
#define ICP_IPE_TF_PARAMS		86
#define ICP_IPE_TF_REFINEMENT		28
/*
 * ICA settings without the zoom windows: struct icp_ipe_ica_settings from
 * y_interpolation through interpolation_coefficients. For the reference-path
 * ICA2, zero leaves the reference fetch at constant zero samples, so TF then
 * has no history to blend.
 */
#define ICP_IPE_ICA_WORDS		30
struct icp_ipe_tf {
	u32 params[ICP_IPE_TF_PARAMS];
	u32 reg[ICP_IPE_TF_REGS];
	u32 refinement[ICP_IPE_TF_REFINEMENT];
	u32 ica[ICP_IPE_ICA_WORDS];
};

#define ICP_IPE_TF_REFERENCE_CURRENT	2
struct icp_ipe_tf_history {
	unsigned int write;
	bool valid;
};

#define ICP_IPE_TDL_TABLES		12
#define ICP_IPE_TDL_WORDS		(8 * 112 + 24 + 15 + 25 + 16)
#define ICP_IPE_GRA_TABLES		3
#define ICP_IPE_GRA_ENTRIES		32
static_assert(sizeof(struct qcom_icp_ipe_tdl) == 4 * (11 + ICP_IPE_TDL_WORDS));
static_assert(sizeof(struct qcom_icp_ipe_cs) == 168);
static_assert(sizeof(struct qcom_icp_ipe_gra) == 408);

/* Optional per-frame IQ stages. A NULL icp_ipe_iq, or all disabled, is bypass. */
struct icp_ipe_iq {
	bool ccm_enable;
	bool cst_enable;
	bool glut_enable;
	bool cv_enable;
	bool asf_enable;
	bool anr_enable;
	bool ltm_enable;
	bool tf_enable;
	bool tdl_enable;
	bool cs_enable;
	bool gra_enable;
	struct qcom_icp_ipe_tdl tdl;
	struct qcom_icp_ipe_cs cs;
	struct qcom_icp_ipe_gra gra;
	struct icp_ipe_ccm ccm;
	struct icp_ipe_cst cst;
	struct icp_ipe_cv cv;
	struct icp_ipe_glut glut;
	struct icp_ipe_asf asf;
	struct icp_ipe_anr anr;
	/* ANR over DS4, DS16 and DS64; the tuning can switch DS64 off (all zero). */
	struct icp_ipe_anr anr_dc[ICP_IPE_NUM_DS];
	struct icp_ipe_ltm ltm;
	struct icp_ipe_tf tf;
	/*
	 * Video and merge: TF over DS4, DS16 and, in a merge only, DS64 (params and
	 * reg), ICA2 perspective LUT.
	 */
	bool video;
	/* Video only: no IQ word changed since the previous frame, see the stripes. */
	bool repeat;
	struct icp_ipe_tf tf_dc[ICP_IPE_NUM_DS];
	u32 ica2_lut[ICP_IPE_ICA2_LUT_WORDS];
	/*
	 * Input ICA1 settings while any stage is on. Zero leaves 8-bit input
	 * LSB-aligned in the 10-bit pipeline (CST, ANR and TF then see a
	 * quarter of the stock range, the 8-bit TF reference keeps bits 9:2);
	 * stock sets invalid pixel interpolation and eightBitOutputAlignment
	 * (camxipenode.cpp FillIQSetting), the 10-bit domain of its tuning.
	 */
	u32 ica1[ICP_IPE_ICA_WORDS];
};

/*
 * Host CDM programs for the enabled stages, separate from firmware CDM
 * workspace: the pre-LTM colour transform, the post-LTM colour correction,
 * 2D LUT, chroma enhancement, chroma suppression and ASF registers, and the
 * DMI commands of the gamma, 2D LUT, ASF and grain LUTs with their data. The
 * LUT data is 64-byte aligned. The ASF LUT holds eight 256-word tables and the
 * 17-word skin table. The ANR program is its nine register runs, each behind
 * its continuous write header.
 */
#define ICP_IPE_ANR_PROGRAM_WORDS	(2 * ICP_IPE_ANR_RUNS + ICP_IPE_ANR_REGS)
#define ICP_IPE_TF_PROGRAM_WORDS	(ICP_IPE_TF_REGS + 2)
#define ICP_IPE_ASF_DMI_TABLES		9
#define ICP_IPE_ASF_LUT_WORDS		(8 * 256 + ICP_IPE_ASF_SKIN_ENTRIES)
struct icp_ipe_iq_program {
	__le32 pre[14];
	__le32 post[160];
	__le32 glut_dmi[9];
	__le32 asf_dmi[3 * ICP_IPE_ASF_DMI_TABLES];
	__le32 tdl_dmi[3 * ICP_IPE_TDL_TABLES];
	__le32 gra_dmi[3 * ICP_IPE_GRA_TABLES];
	__le32 padding[1];
	__le32 glut_lut[3][256];
	__le32 asf_lut[ICP_IPE_ASF_LUT_WORDS];
	__le32 anr[ICP_IPE_ANR_PROGRAM_WORDS];
	__le32 ltm_dmi[3 * ICP_IPE_LTM_TABLES];
	__le32 padding_ltm[15];
	__le32 ltm_lut[ICP_IPE_LTM_LUT_WORDS];
	__le32 tf[ICP_IPE_TF_PROGRAM_WORDS];
	__le32 padding_tf[4];
	__le32 tdl_lut[ICP_IPE_TDL_WORDS];
	__le32 gra_lut[ICP_IPE_GRA_TABLES * ICP_IPE_GRA_ENTRIES];
	__le32 anr_dc[ICP_IPE_NUM_DS][ICP_IPE_ANR_PROGRAM_WORDS];
	__le32 tf_dc[ICP_IPE_NUM_DS][ICP_IPE_TF_PROGRAM_WORDS];
	__le32 ica2_dmi[3 * 3];
	__le32 padding_ica2[12];
	__le32 ica2_lut[ICP_IPE_ICA2_LUT_WORDS + 2 * ICP_IPE_ICA2_GRID_WORDS];
};

struct icp_ipe_image_info {
	__le32 format;
	__le32 width;
	__le32 height;
	__le32 bayer_order;
	__le32 packing_alignment;
	__le32 yuv422_order;
	__le32 byte_swap;
	__le32 ubwc_version;
	__le32 ubwc_lossy;
	__le32 ubwc_bw_limit;
	__le32 ubwc_lossy_threshold[2];
	__le32 argb_alpha;
};

struct icp_ipe_plane_layout {
	__le32 stride;
	__le32 height;
};

struct icp_ipe_image_descriptor {
	struct icp_ipe_image_info info;
	struct icp_ipe_plane_layout plane[ICP_IPE_NUM_PLANES];
	struct icp_ipe_plane_layout metadata[ICP_IPE_NUM_PLANES];
};

struct icp_ipe_config_io_data {
	struct icp_ipe_image_descriptor image[ICP_IPE_NUM_PORTS];
	__le32 stabilization_margin[2];
	__le32 secure;
	__le32 max_upscale_q16;
	__le32 max_batch;
	__le32 mux_mode;
	__le32 topology;
};

/* Explicit padding preserves the firmware's naturally aligned u64 field. */
struct icp_ipe_config_io {
	struct icp_ipe_config_io_data data;
	__le32 padding;
	__le64 user_arg;
};

struct icp_ipe_image_address {
	__le32 plane[ICP_IPE_NUM_PLANES];
	__le32 metadata[ICP_IPE_NUM_PLANES];
};

struct icp_ipe_frame_set {
	struct icp_ipe_image_address image[ICP_IPE_NUM_PORTS];
	__le32 ica1_program_array;
	__le32 ica2_program_array;
};

struct icp_ipe_frame_data {
	__le32 striping;
	__le32 iq_settings;
	__le32 scratch;
	__le32 scratch_size;
	__le32 ubwc_stats;
	__le32 ubwc_stats_size;
	__le32 cdm;
	__le32 cdm_size;
	__le32 max_cores;
	__le32 target_completion_ns;
	__le32 program_array_base;
	__le32 pre_ltm_program_array;
	__le32 post_ltm_program_array;
	__le32 anr_program_array[4];
	__le32 tf_program_array[4];
	__le32 request_id;
	__le32 batch_count;
	struct icp_ipe_frame_set frame_set[ICP_IPE_MAX_BATCH];
};

struct icp_ipe_frame {
	struct icp_ipe_frame_data data;
	__le32 padding;
	__le64 user_arg;
};

struct icp_ipe_zoom_window {
	__le32 full_width;
	__le32 full_height;
	__le32 left;
	__le32 top;
	__le32 width;
	__le32 height;
};

struct icp_ipe_ica_settings {
	struct icp_ipe_zoom_window zoom;
	struct icp_ipe_zoom_window ife_zoom;
	__le32 y_interpolation;
	__le32 invalid_pixel_interpolation;
	__le32 invalid_pixel_y;
	__le32 invalid_pixel_cb;
	__le32 invalid_pixel_cr;
	__le32 output_alignment;
	__le32 interpolation_coefficients[3][8];
	__le32 shift_x_q16;
	__le32 shift_y_q16;
	__le32 grid_enable;
	__le32 perspective_enable;
	__le32 perspective_m;
	__le32 perspective_n;
};

struct icp_ipe_clamp_settings {
	__le32 luma_min;
	__le32 luma_max;
	__le32 chroma_min;
	__le32 chroma_max;
};

/*
 * Exact IpeIQSettings layout. The optional colour stages and ASF have typed
 * host programs. Other disabled module payloads are zero, never imported tuning or register
 * streams; enabling those modules needs their own typed settings.
 */
struct icp_ipe_iq_settings {
	struct icp_ipe_ica_settings ica[2];
	__le32 anr[ICP_IPE_ANR_PARAMS];
	__le32 disabled_anr_passes[3][ICP_IPE_ANR_PARAMS];
	__le32 tf[4][ICP_IPE_TF_PARAMS];
	__le32 tf_rounding[2];
	__le32 disabled_ds4[20];
	__le32 disabled_cac[3];
	__le32 chroma_upscaler[2];
	__le32 color_transform_enable;
	__le32 ltm[ICP_IPE_LTM_PARAMS];
	__le32 color_correct_enable;
	__le32 gamma_enable;
	__le32 tdl_enable;
	__le32 chroma_enhancement_enable;
	__le32 chroma_suppression_enable;
	__le32 disabled_skin_enhancement;
	__le32 asf[ICP_IPE_ASF_PARAMS];
	__le32 disabled_upscaler[24];
	__le32 disabled_upscaler_lite[5];
	__le32 grain[7];
	__le32 video_scaler[2];
	__le32 display_scaler[2];
	__le32 video_rounding[2];
	__le32 display_rounding[2];
	struct icp_ipe_clamp_settings video_clamp;
	struct icp_ipe_clamp_settings display_clamp;
	__le32 refinement[ICP_IPE_TF_REFINEMENT];
};

struct icp_ipe_program {
	__le64 base_length;
	__le32 type;
	__le32 uid;
	__le32 single_register;
	__le32 allocated_internally;
};

struct icp_ipe_program_array {
	__le32 allocator;
	__le32 count;
	struct icp_ipe_program program[ICP_IPE_MAX_PROGRAMS];
};

/* Full descriptor extents; the stock overlapping block layout is not used. */
struct icp_ipe_frame_package {
	struct icp_ipe_frame frame;
	struct icp_ipe_program_array array[ICP_IPE_NUM_PROGRAM_ARRAYS];
};

/*
 * Borrowed mappings. The session keeps every mapping alive until completion
 * or confirmed hardware quiescence. Size is the owned extent, not an IOVA
 * inferred from another device's DMA mapping.
 */
struct icp_ipe_buffer {
	void *vaddr;
	u64 iova;
	size_t size;
};

struct icp_ipe_frame_buffers {
	struct icp_ipe_buffer package;
	struct icp_ipe_buffer iq;
	struct icp_ipe_buffer stripes;
	struct icp_ipe_buffer scratch;
	struct icp_ipe_buffer cdm;
	struct icp_ipe_buffer iq_program;
	struct icp_ipe_buffer input[ICP_IPE_NUM_PLANES];
	struct icp_ipe_buffer output[ICP_IPE_NUM_PLANES];
	struct icp_ipe_buffer reference_input[ICP_IPE_NUM_PLANES];
	struct icp_ipe_buffer reference_output[ICP_IPE_NUM_PLANES];
	/* Video only: whole reference pyramids; tf_first: nothing to blend yet. */
	struct icp_ipe_buffer video_ref_input;
	struct icp_ipe_buffer video_ref_output;
	bool tf_first;
	/* Still (DS4, DS16, DS64) and video (DS4, DS16) pyramid inputs; */
	/* the still also has the unused stock display output. */
	struct icp_ipe_buffer ds[ICP_IPE_NUM_DS];
	struct icp_ipe_buffer display[ICP_IPE_NUM_PLANES];
	/* Multi-frame jobs only: every image, as icp_ipe_mf_ports. */
	struct icp_ipe_buffer mf[ICP_IPE_MF_MAX_IMAGES];
};

static_assert(sizeof(struct icp_ipe_image_info) == 52);
static_assert(sizeof(struct icp_ipe_plane_layout) == 8);
static_assert(sizeof(struct icp_ipe_image_descriptor) == 84);
static_assert(offsetof(struct icp_ipe_image_descriptor, plane) == 52);
static_assert(offsetof(struct icp_ipe_image_descriptor, metadata) == 68);
static_assert(sizeof(struct icp_ipe_config_io_data) == 1204);
static_assert(offsetof(struct icp_ipe_config_io_data, max_batch) == 1192);
static_assert(sizeof(struct icp_ipe_config_io) == 1216);
static_assert(offsetof(struct icp_ipe_config_io, user_arg) == 1208);
static_assert(sizeof(struct icp_ipe_frame_set) == 232);
static_assert(offsetof(struct icp_ipe_frame_set, ica1_program_array) == 224);
static_assert(sizeof(struct icp_ipe_frame_data) == 3804);
static_assert(offsetof(struct icp_ipe_frame_data, program_array_base) == 40);
static_assert(offsetof(struct icp_ipe_frame_data, request_id) == 84);
static_assert(offsetof(struct icp_ipe_frame_data, frame_set) == 92);
static_assert(sizeof(struct icp_ipe_frame) == 3816);
static_assert(offsetof(struct icp_ipe_frame, user_arg) == 3808);
static_assert(sizeof(struct icp_ipe_zoom_window) == 24);
static_assert(sizeof(struct icp_ipe_ica_settings) == 192);
static_assert(offsetof(struct icp_ipe_ica_settings, grid_enable) == 176);
static_assert(offsetof(struct icp_ipe_ica_settings, shift_x_q16) ==
	      offsetof(struct icp_ipe_ica_settings, y_interpolation) + 4 * ICP_IPE_ICA_WORDS);
static_assert(sizeof(struct icp_ipe_iq_settings) == 2584);
static_assert(offsetof(struct icp_ipe_iq_settings, color_correct_enable) == 2188);
static_assert(sizeof(struct icp_ipe_ccm_program) == 44);
static_assert(offsetof(struct icp_ipe_iq_settings, color_transform_enable) == 2092);
static_assert(offsetof(struct icp_ipe_iq_settings, gamma_enable) == 2192);
static_assert(offsetof(struct icp_ipe_iq_settings, chroma_enhancement_enable) == 2200);
static_assert(offsetof(struct icp_ipe_iq_settings, asf) == 2212);
static_assert(offsetof(struct icp_ipe_iq_program, glut_dmi) == 696);
static_assert(offsetof(struct icp_ipe_iq_program, asf_dmi) == 732);
static_assert(offsetof(struct icp_ipe_iq_program, glut_lut) == 1024);
static_assert(offsetof(struct icp_ipe_iq_program, asf_lut) == 4096);
static_assert(offsetof(struct icp_ipe_iq_program, anr) == 12356);
static_assert(offsetof(struct icp_ipe_iq_program, ltm_dmi) == 13736);
static_assert(offsetof(struct icp_ipe_iq_program, ltm_lut) == 13952);
static_assert(offsetof(struct icp_ipe_iq_program, tf) == 16688);
static_assert(offsetof(struct icp_ipe_iq_program, tdl_lut) == 17088);
static_assert(offsetof(struct icp_ipe_iq_program, gra_lut) == 20992);
static_assert(offsetof(struct icp_ipe_iq_program, ica2_lut) % 64 == 0);
static_assert(sizeof(struct icp_ipe_still) == 19960);
static_assert(sizeof(struct icp_ipe_mf) == 155912);
static_assert(offsetof(struct icp_ipe_iq_settings, ltm) == 2096);
static_assert(offsetof(struct icp_ipe_iq_settings, anr) == 384);
static_assert(offsetof(struct icp_ipe_iq_settings, disabled_anr_passes) == 440);
static_assert(offsetof(struct icp_ipe_iq_settings, tf) == 608);
static_assert(offsetof(struct icp_ipe_iq_settings, video_clamp) == 2440);
static_assert(offsetof(struct icp_ipe_iq_settings, display_clamp) == 2456);
static_assert(sizeof(struct icp_ipe_program) == 24);
static_assert(sizeof(struct icp_ipe_program_array) == 128);
static_assert(offsetof(struct icp_ipe_program_array, program) == 8);
static_assert(sizeof(struct icp_ipe_frame_package) == 5352);
static_assert(offsetof(struct icp_ipe_frame_package, array) == 3816);

void icp_ipe_tf_history_reset(struct icp_ipe_tf_history *history);
void icp_ipe_tf_history_plan(struct icp_ipe_tf_history *history,
			     unsigned int *read, unsigned int *write);
void icp_ipe_tf_history_complete(struct icp_ipe_tf_history *history);

int icp_ipe_config_build(struct icp_ipe_config_io *dst,
			 const struct icp_ipe_config *config, u64 user_arg);
int icp_ipe_iq_validate(const struct icp_ipe_iq *iq);
bool icp_ipe_iq_active(const struct icp_ipe_iq *iq);
u32 icp_ipe_iq_stripe_asf(const struct icp_ipe_iq *iq);
void icp_ipe_iq_stripe_params(const struct icp_ipe_iq *iq,
			      struct icp_ipe_stripe_params *params);
/* As icp_ipe_stripe_generate_params(), for the geometry of config (still or not). */
int icp_ipe_stripe_build(const struct icp_ipe_config *config, const struct icp_ipe_iq *iq,
			 void *data, size_t capacity, bool tf_first,
			 struct icp_ipe_stripe_info *info);
int icp_ipe_frame_build(const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_frame_buffers *buffers,
			const struct icp_ipe_iq *iq,
			u32 request_id, u64 user_arg);
int icp_ipe_frame_validate(const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_frame_buffers *buffers,
			   const struct icp_ipe_iq *iq);

#endif
