/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_BPS_JOB_H
#define QCOM_ICP_BPS_JOB_H

#include <linux/bits.h>
#include <linux/types.h>

/*
 * BPS stills: MIPI RAW10 to linear NV12 plus the PD10 DS4/DS16/DS64 planes,
 * with the stock module enable set, in the picture size of each sensor.
 *
 * The builder is pure: it reads a template and typed values and writes the
 * firmware structures into caller memory. All device addresses come from the
 * kernel (struct icp_bps_addrs); no value from userspace is an address.
 */
enum icp_still_image {
	ICP_STILL_RAW,
	ICP_STILL_NV12,			/* the chroma plane follows the luma rows */
	ICP_STILL_DS4,
	ICP_STILL_DS16,
	ICP_STILL_DS64,
	ICP_BPS_NUM_IMAGES,
	ICP_STILL_REG = ICP_BPS_NUM_IMAGES,	/* NV12, frames to be merged only */
	ICP_BPS_MAX_IMAGES
};

/*
 * Raws are merged between two BPS jobs (stock's night photo): the raw blocks turn
 * each frame into a plain raw, black at 0 and one value in 16 bits, and the picture
 * blocks take the merged one.
 */
enum icp_bps_blocks {
	ICP_BPS_BLOCKS_ALL,
	ICP_BPS_BLOCKS_RAW,		/* two images: the plain raw is in place of the NV12 */
	ICP_BPS_BLOCKS_PICTURE,
};

/*
 * One picture size, as the stock camera configures BPS and IPE for it. The tile
 * layout, the shading grid and the colour order depend on it, so each size has
 * its own template files. The first one is the main sensor's.
 */
struct icp_still_mode {
	struct icp_still_plane {
		u16 width, height;
		u16 stride, rows;	/* bytes, lines (luma) */
	} image[ICP_BPS_MAX_IMAGES];
	bool rggb;			/* else GRBG */
	bool merged;			/* the input is a merged picture, PD10 */
	enum icp_bps_blocks blocks;
	const char *bps_fw, *ipe_fw;
	const char *ipe_fw_no_tf;	/* same capacity as ipe_fw, no temporal filter */
	const char *bps_fw_no_pnr;	/* bps_fw for ICP_BPS_SET_GIC_SCALE off; NULL: never off */
	/* More tiles than the template structures hold: what follows them in the files */
	u16 bps_more;			/* bytes of BPS striping */
	u8 ipe_more;			/* IPE stripes */
	/* The IPE's file for a picture of twice the width and height; NULL: no such picture. */
	const char *ipe_twice_fw;
	u8 ipe_twice_more;		/* its stripes, as above */
};

#define ICP_STILL_NUM_MODES	6
extern const struct icp_still_mode icp_still_modes[ICP_STILL_NUM_MODES];

/*
 * The BPS jobs of a photo merged from several frames, in the first sizes of
 * icp_still_modes; icp_still_mode_*() skip them.
 */
#define ICP_MF_NUM_MODES	4
extern const struct icp_still_mode icp_bps_modes_frame[ICP_MF_NUM_MODES];	/* noise reduction off, with REG */
extern const struct icp_still_mode icp_bps_modes_merged[ICP_MF_NUM_MODES];	/* noise reduction only */
extern const struct icp_still_mode icp_bps_mode_to_plain;	/* ICP_BPS_BLOCKS_RAW */
extern const struct icp_still_mode icp_bps_mode_from_plain;	/* ICP_BPS_BLOCKS_PICTURE */

/* NULL if there is no such size. */
const struct icp_still_mode *icp_still_mode_find(u32 width, u32 height);
/* The nearest size among those with the given colour orders. */
const struct icp_still_mode *icp_still_mode_nearest(u32 width, u32 height, bool grbg, bool rggb);
/* The index of the nearest size that photos are merged in, the first one for a full resolution. */
unsigned int icp_mf_mode_nearest(u32 width, u32 height);

/* Minimum buffer size in bytes, all planes included. */
static inline u32 icp_still_size(const struct icp_still_mode *mode, enum icp_still_image i)
{
	u32 size = mode->image[i].stride * mode->image[i].rows;

	if (mode->blocks == ICP_BPS_BLOCKS_RAW)
		return size;
	return i == ICP_STILL_NV12 || i == ICP_STILL_REG ? size * 3 / 2 : size;
}

static inline unsigned int icp_still_num_images(const struct icp_still_mode *mode)
{
	if (mode->blocks == ICP_BPS_BLOCKS_RAW)
		return ICP_STILL_NV12 + 1;
	return mode->image[ICP_STILL_REG].stride ? ICP_BPS_MAX_IMAGES : ICP_BPS_NUM_IMAGES;
}

/* Only these jobs see linearization, shading and green balance. */
static inline bool icp_bps_raw_blocks(const struct icp_still_mode *mode)
{
	return !mode->merged && mode->blocks != ICP_BPS_BLOCKS_PICTURE;
}

/*
 * Program buffers. FW holds the striping output, the firmware's CDM work
 * memory, the FRAME_PROCESS struct and BpsIQSettings; CDM holds the register
 * program and the DMI command lists; LUT holds the DMI data.
 */
#define ICP_BPS_FW_SIZE		0x160000
#define ICP_BPS_WORK_AT		0x13400
#define ICP_BPS_FRAME_AT	0x14ca00
#define ICP_BPS_IQ_AT		0x14d900
#define ICP_BPS_WORK_MAX	(ICP_BPS_FRAME_AT - ICP_BPS_WORK_AT)
#define ICP_BPS_CDM_SIZE	0x3000
#define ICP_BPS_LUT_SIZE	0xb000

#define ICP_BPS_FRAME_BYTES	464
#define ICP_BPS_IQ_BYTES	684
#define ICP_BPS_STRIPE_BYTES	9824
#define ICP_BPS_MORE_MAX	10528	/* largest icp_still_mode.bps_more */
#define ICP_BPS_REG_WORDS	186
#define ICP_BPS_PROGRAM_BYTES	840	/* with every module on */
#define ICP_BPS_DMI_AT		0x1d00
#define ICP_BPS_NUM_DMI		18
#define ICP_BPS_LUT_BYTES	4728	/* sum of the DMI transfer lengths */
#define ICP_BPS_CONFIG_IO_WORDS	192

/*
 * Stock-derived words that cannot live in the kernel tree (IQ policy words,
 * striping output, default register and LUT values). Loaded at run time with
 * request_firmware(), one file per mode; made from stock captures by
 * cameras/bps/make_blobs.py, kernel-r7/r25-native.py, kernel-r7/r27-mfnr.py and
 * cameras/bps/night-kmd/blobs.py.
 * The rest of a larger striping (icp_still_mode.bps_more) follows the structure.
 */
#define ICP_BPS_TEMPLATE_MAGIC	0x54535042	/* "BPST" */
#define ICP_BPS_TEMPLATE_VERSION 1

struct icp_bps_template {
	__le32 magic;
	__le32 version;
	__le32 regs[ICP_BPS_REG_WORDS];	/* register values, program order */
	u8 iq[ICP_BPS_IQ_BYTES];
	u8 striping[ICP_BPS_STRIPE_BYTES];
	u8 lut[ICP_BPS_LUT_BYTES];	/* DMI list order, packed */
};

/*
 * Per-block field values in hardware fixed point. A block whose bit is clear
 * in @valid keeps the template value. The LSC grid registers and the geometry
 * and policy words of GIC and HNR always come from the template. So does the
 * switch of the noise filter in the GIC block (PNR), because the tiles depend on it:
 * @off has to say what the template has.
 * Out-of-range fields are rejected.
 * The layout has no implicit padding, so it can back compound controls.
 */
#define ICP_BPS_SET_WB		BIT(0)
#define ICP_BPS_SET_DEMUX	BIT(1)
#define ICP_BPS_SET_DEMOSAIC	BIT(2)
#define ICP_BPS_SET_CC		BIT(3)
#define ICP_BPS_SET_CST		BIT(4)
#define ICP_BPS_SET_LIN		BIT(5)
#define ICP_BPS_SET_GAMMA	BIT(6)
#define ICP_BPS_SET_LSC		BIT(7)
#define ICP_BPS_SET_BLS		BIT(8)
#define ICP_BPS_SET_GTM		BIT(9)
#define ICP_BPS_SET_ABF		BIT(10)
#define ICP_BPS_SET_PDPC	BIT(11)
#define ICP_BPS_SET_GIC		BIT(12)
#define ICP_BPS_SET_HNR		BIT(13)
#define ICP_BPS_SET_GIC_SCALE	BIT(14)
#define ICP_BPS_SET_GIC_RADIUS	BIT(15)
#define ICP_BPS_SET_ALL		GENMASK(15, 0)
/* What ICP_BPS_BLOCKS_PICTURE has, and ICP_BPS_BLOCKS_RAW has not */
#define ICP_BPS_SET_PICTURE	(ICP_BPS_SET_WB | ICP_BPS_SET_DEMOSAIC | ICP_BPS_SET_CC | \
				 ICP_BPS_SET_CST | ICP_BPS_SET_GAMMA | ICP_BPS_SET_GTM | \
				 ICP_BPS_SET_HNR)
#define ICP_BPS_OFF_ALL		(ICP_BPS_SET_LIN | ICP_BPS_SET_GTM | ICP_BPS_SET_HNR | \
				 ICP_BPS_SET_GIC_SCALE)

struct icp_bps_wb {
	u16 r, g, b;		/* Q10, 1..32767 */
	u16 reserved;
};

struct icp_bps_demux {
	u16 black;		/* 12 bit */
	u16 gain_r, gain_ge, gain_go, gain_b;	/* Q10, 1..32767 */
	u16 reserved;
};

struct icp_bps_demosaic {
	u16 lambda_g, lambda_rb;	/* <= 255 */
	s16 edge_weight;		/* Q10, -512..511 */
	u16 noise;			/* <= 400 */
	u8 dir_g, dir_rb, clamp_g, clamp_rb;	/* 0 or 1 */
};

struct icp_bps_cc {
	s16 matrix[9];		/* RGB row major, Q(7 + q_factor), 12 bit */
	s16 offset[3];		/* RGB, 13 bit */
	u16 q_factor;		/* 0..3 */
	u16 reserved;
};

struct icp_bps_cst {
	s16 m[9];		/* rows Y, Cb, Cr; Q10, 13 bit */
	u16 o[3];		/* 10 bit */
	s16 s[3];		/* 11 bit */
	u16 min[3], max[3];	/* clamps, 10 bit */
	u16 reserved;
};

struct icp_bps_lin {		/* channels R, Gr, Gb, B; all 14 bit */
	u16 knee[4][8];
	u16 base[4][9];
	u16 slope[4][9];	/* Q12 */
};

struct icp_bps_gamma {		/* 65 knots, 0..1023 (last: 1024) */
	u16 g[65], b[65], r[65];
	u16 reserved;
};

struct icp_bps_lsc {		/* 17x13 meshes R, Gr, Gb, B; Q10, 1024..8191 */
	u16 gain[4][221];
};

struct icp_bps_bls {		/* black level; also subtracted by PDPC */
	u16 offset;		/* 14 bit */
	u16 reserved;
	u32 scale;		/* Q11, 17 bit */
	u16 threshold[4];	/* R, Gr, Gb, B; 14 bit */
};

struct icp_bps_gtm {		/* 64 LUT entries */
	u32 base[64];		/* 18 bit */
	s32 slope[64];		/* 26 bit */
};

/* Fields of the 42 ABF registers 0x2268..0x230c, then the three LUTs */
struct icp_bps_abf {
	u32 r_square_init;
	u16 edge_softness[4];
	u16 distance_level[3][6];
	u16 curve_offset[4];
	u16 filter_strength[4];
	u16 minmax_bls;
	u16 minmax_max_shift;
	u16 minmax_min_shift;
	u16 minmax_offset;
	s16 bx;
	s16 by;
	u16 r_square_scale;
	u16 r_square_shift;
	u16 rnr_anchor[4];
	u16 rnr_base0[4];
	u16 rnr_slope0[4];
	u16 rnr_shift0[4];
	u16 rnr_shift1[4];
	u16 rnr_base1[4];
	s16 rnr_slope1[4];
	u16 nprsv_anchor[4];
	u16 nprsv_base[2][4];
	s16 nprsv_slope[2][4];
	u16 nprsv_shift[2][4];
	u16 activity_factor0;
	u16 activity_factor1;
	u16 activity_threshold0;
	u16 activity_threshold1;
	u16 activity_smooth_threshold0;
	u16 activity_smooth_threshold1;
	u16 dark_threshold;
	u16 gr_ratio;
	u16 rg_ratio;
	u16 bg_ratio;
	u16 gb_ratio;
	u16 br_ratio;
	u16 rb_ratio;
	u16 edge_count_low;
	u16 edge_detect_threshold;
	u16 edge_detect_noise_scalar;
	u16 edge_smooth_strength;
	u16 edge_smooth_noise_scalar[4];
	u16 noise[65];
	u16 activity[32];
	u16 dark[42];
};

struct icp_bps_pdpc {		/* named by tuning value index */
	u16 v0, v1;		/* 8 bit */
	u16 v4, v5, v6, v7, v8, v11;	/* 14 bit */
	u16 cross;		/* value 10: 0 or 1 */
	u16 v9;			/* 0 or 1 */
	/* Per shot, not tuning: AEC exposure-gain ratio and AWB ratios */
	u16 exp_ratio;		/* Q10, not 0; 1024 for one exposure */
	u16 exp_recip;		/* Q8, not 0 */
	u32 rg, bg, gr, gb;	/* R/G, B/G, G/R, G/B, Q12, 0x80..0x1ffff */
};

struct icp_bps_gic {
	u16 strength;		/* Q8, <= 256 */
	u16 scale;		/* Q6, 10 bit */
	u16 offset;		/* 14 bit */
	u16 pnr;		/* Q8, <= 256 */
	u16 noise[65];		/* Q2, <= 2048 */
	u16 reserved;
};

struct icp_bps_hnr {
	/*
	 * Non-face configuration registers 0x3c8c, 0x3c90, 0x3ca8..0x3cb0 and
	 * 0x3ce4..0x3d24 as words; bits outside the known fields are rejected.
	 */
	u32 config[22];
	u8 lnr[33];		/* 6 bit */
	u8 fnr_gain[17];	/* 6 bit */
	u8 fnr_clamp[17];
	u8 fnr_ac[17];		/* 6 bit */
	u8 snr[17];		/* 5 bit */
	u8 blend_lnr[17];
	u8 blend_snr[17];	/* 5 bit */
	u8 nr_gain[33];
	u8 cnr_gain[25];	/* 6 bit */
	u8 smoothing;		/* 0x3ca8 bits 29:28, firmware policy */
	u8 reserved[2];
};

struct icp_bps_gic_scale {
	/* second noise scale, registers 0x20b4..0x20c0 */
	u16 pnr_scale[4];		/* Q6, <= 1023; 64 is 1.0 */
};

struct icp_bps_gic_radius {
	/* noise gain by the distance from the picture's centre, 0x2078..0x20b0 */
	u32 r_square_init;		/* 28 bit */
	s16 bx, by;			/* 14 bit */
	u16 r_square_scale;		/* 7 bit */
	u16 r_square_shift;		/* 4 bit */
	u16 anchor[6];			/* 10 bit */
	u16 gain[6];			/* Q8, 10 bit */
	s16 slope[6];			/* 11 bit */
	u16 shift[6];			/* 4 bit */
};

/* Blocks only ever get appended: userspace knows the offsets of the others. */
struct icp_bps_params {
	u32 valid;		/* ICP_BPS_SET_* */
	struct icp_bps_wb wb;
	struct icp_bps_demux demux;
	struct icp_bps_demosaic demosaic;
	struct icp_bps_cc cc;
	struct icp_bps_cst cst;
	struct icp_bps_lin lin;
	struct icp_bps_gamma gamma;
	struct icp_bps_lsc lsc;
	struct icp_bps_bls bls;
	struct icp_bps_gtm gtm;
	struct icp_bps_abf abf;
	struct icp_bps_pdpc pdpc;
	struct icp_bps_gic gic;
	struct icp_bps_hnr hnr;
	struct icp_bps_gic_scale gic_scale;
	struct icp_bps_gic_radius gic_radius;
	u32 off;		/* modules of ICP_BPS_OFF_ALL that do not run */
};

/* Device addresses, page aligned. Kernel owned. */
struct icp_bps_addrs {
	u32 raw, full, ds4, ds16, ds64;
	u32 fw, cdm, lut;
	u32 work_size;		/* cdmBufferSize of the CONFIG_IO ACK */
	u32 request_id;
	u32 user_arg;
	u32 reg;		/* only in icp_bps_modes_frame */
};

/*
 * CPU views of the program buffers: ICP_BPS_{FW,CDM,LUT}_SIZE bytes. The work
 * area at fw + ICP_BPS_WORK_AT is left alone.
 */
struct icp_bps_buffers {
	void *fw;
	void *cdm;
	void *lut;
};

int icp_bps_template_check(const struct icp_still_mode *mode, const void *data, size_t size);
/* Does the template fit a job with these modules off? */
bool icp_bps_template_fits(const struct icp_still_mode *mode, const struct icp_bps_template *tmpl,
			   u32 off);
int icp_bps_params_check(const struct icp_bps_params *params);
void icp_bps_config_io(const struct icp_still_mode *mode, __le32 cfg[ICP_BPS_CONFIG_IO_WORDS]);
int icp_bps_build(const struct icp_still_mode *mode,
		  const struct icp_bps_template *tmpl,
		  const struct icp_bps_params *params,
		  const struct icp_bps_addrs *addrs,
		  const struct icp_bps_buffers *out);

#endif
