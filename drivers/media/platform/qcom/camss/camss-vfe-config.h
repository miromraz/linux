/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Private Titan170 bring-up protocol shared with the experimental userspace.
 * This is not an exported Linux UAPI or an upstream ABI assignment.
 * WB/CCM/GAMMA64 payloads follow the October 2026 CAMSS proposals, but use
 * private identifiers to avoid claiming their conflicting proposed IDs.
 */
#ifndef CAMSS_VFE_CONFIG_H
#define CAMSS_VFE_CONFIG_H

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>

enum camss_params_block_type {
	CAMSS_PARAMS_WB_GAIN = 0x8101,
	CAMSS_PARAMS_COLOR_CORRECT = 0x8103,
	CAMSS_IFE_PARAMS_GAMMA_64 = 0x8109,
};

/* Gains U15Q10, offsets normalized U16. Titan170 currently accepts zero
 * offsets only and rounds gains to U12Q7, rejecting conversion overflow.
 * All padding must be zero. Channel order is G, B, R.
 */
struct camss_params_wb_gain {
	struct v4l2_isp_params_block_header header;
	__u16 g_gain, b_gain, r_gain;
	__u16 g_sub, b_sub, r_sub;
	__u16 g_add, b_add, r_add;
	__u16 _pad[3];
} __attribute__((aligned(8)));

/* GBR matrix: output[i] = a[i]*G + b[i]*B + c[i]*R + k[i].
 * Coefficients are signed 12-bit two's-complement fields, not sign-extended
 * u16. Precision is Q(7 + qfactor), qfactor 0..3. Titan170 accepts zero k.
 */
struct camss_params_color_correct {
	struct v4l2_isp_params_block_header header;
	__u16 a[3], b[3], c[3], k[3];
	__u16 qfactor;
	__u16 _pad[3];
} __attribute__((aligned(8)));

#define CAMSS_IFE_GAMMA_64_SIZE 64
/* Each word: unsigned 10-bit base, signed 10-bit delta in bits 19:10;
 * upper bits zero. Base+delta is the next knot (0..1024); adjacent knots
 * must agree. This is not the proposed 256-entry OPE gamma layout.
 */
struct camss_ife_params_gamma_64 {
	struct v4l2_isp_params_block_header header;
	__u32 table_r[CAMSS_IFE_GAMMA_64_SIZE];
	__u32 table_g[CAMSS_IFE_GAMMA_64_SIZE];
	__u32 table_b[CAMSS_IFE_GAMMA_64_SIZE];
} __attribute__((aligned(8)));

/* Private experimental QCIP ID, not an upstream assignment. Values are in
 * the BLS hardware domain; no RAW10 alignment/calibration is implied.
 * Offset/thresholds are unsigned 14-bit, scale is unsigned 17-bit Q11
 * (1..131071). Scale and subtraction are independent. Threshold order is
 * R, B, Gr, Gb. All padding must be zero, including for DISABLE.
 */
#define CAMSS_PARAMS_BLS_EXPERIMENTAL 0x8002
struct camss_params_bls {
	struct v4l2_isp_params_block_header header;
	__u16 offset;
	__u16 _pad0;
	__u32 scale_q11;
	__u16 threshold[4];
	__u32 _pad[2];
} __attribute__((aligned(8)));

/* Private Titan170 linearization 3.3 experiment. Single stripe, semantic
 * R/Gr/Gb/B channel order. Eight nondecreasing 14-bit knees delimit nine
 * segments. Bases are 14-bit; slopes are unsigned 26-bit Q11, NOT the Q12
 * format of linearization 3.4. Segment continuity is a userspace policy.
 * All fields are validated even for DISABLE. No sensor calibration implied.
 */
#define CAMSS_PARAMS_LINEARIZATION_EXPERIMENTAL 0x8003
struct camss_params_linearization {
	struct v4l2_isp_params_block_header header;
	__u16 knee[4][8];
	__u16 base[4][9];
	__u32 slope_q11[4][9];
} __attribute__((aligned(8)));

/* Private Titan170 LSC34 experiment. Single stripe, 17x13 row-major nodes
 * per semantic R/Gr/Gb/B channel, unsigned Q10 gains in [1024,8191].
 * Geometry is in Bayer quads (half the pixel dimensions). Each mesh cell
 * has 2^interpolation_factor subgrids per axis. Offsets locate the first
 * image quad within the first mesh cell. Subgrids must be >=9 quads;
 * cell width/height must fit 11/10 bits plus one. The mesh must cover the
 * entire active input. No crop projection or calibration is implied.
 * All fields, including zero padding, are checked even for DISABLE.
 */
#define CAMSS_PARAMS_LSC_EXPERIMENTAL 0x8004
#define CAMSS_LSC_NODES 221
struct camss_params_lsc {
	struct v4l2_isp_params_block_header header;
	__u16 subgrid_width, subgrid_height;
	__u16 offset_x, offset_y;
	__u8 interpolation_factor;
	__u8 _pad[7];
	__u16 gain[4][CAMSS_LSC_NODES];
} __attribute__((aligned(8)));

/* Private Titan170 stock IQ replay experiment. Raw IFE register writes and
 * DMI LUT uploads, accepted only inside the driver's IQ allowlist: module
 * enables (IQ bits only), linearization, demux, BPC/BCC, ABF, BLS, LSC,
 * demosaic/WB, CCM, GTM, gamma, CST and the BHIST/AWB-BG statistics config.
 * Bus, IRQ, CAMIF, clock, scaler and output registers are never accepted.
 * The block holds num_regs struct camss_iq_reg, then num_luts LUTs, each a
 * struct camss_iq_lut immediately followed by its 32-bit words, then zero
 * padding to 8 bytes. A LUT is named by its bank-0 DMI RAM select and a
 * bank; DMI64 entries are low word first. A LUT and its bank-select
 * register must appear together, with matching banks. Live updates must
 * name the bank not currently in use. Only ENABLE is accepted, and no other
 * block may share the buffer.
 */
#define CAMSS_PARAMS_IQ_REPLAY_EXPERIMENTAL 0x8005
#define CAMSS_IQ_REPLAY_MAX_REGS 192
#define CAMSS_IQ_REPLAY_LUT_WORDS 898 /* every LUT once */
#define CAMSS_IQ_REPLAY_MAX_LUTS 8
struct camss_iq_reg {
	__u32 offset;
	__u32 value;
};

struct camss_iq_lut {
	__u8 sel;
	__u8 bank;
	__u16 words;
};

struct camss_params_iq_replay {
	struct v4l2_isp_params_block_header header;
	__u16 num_regs;
	__u16 num_luts;
	__u32 _pad;
	__u32 data[];
} __attribute__((aligned(8)));

/* Private Titan170 demux13 experiment. Single stripe; semantic R/Gr/Gb/B
 * unsigned 15-bit Q10 gains, mirrored to both hardware planes. Black input
 * and output offsets are the same unsigned 12-bit value. Bayer period is 1;
 * CFA selection remains owned by the negotiated sensor format. ENABLE only:
 * demux is required by the Bayer pipeline. All padding must be zero.
 */
#define CAMSS_PARAMS_DEMUX_EXPERIMENTAL 0x8006
struct camss_params_demux {
	struct v4l2_isp_params_block_header header;
	__u16 gain_q10[4];
	__u16 black_offset;
	__u16 _pad[3];
} __attribute__((aligned(8)));

/* Private Titan170 BPCBCC50, ENABLE only. Ratios are unsigned Q12 in
 * R/G, B/G, G/R, G/B order (128..131071). No statistics-counter writes.
 * black_level: 0..4095; offsets: 0..16383; threshold: 0..8191;
 * fmax: 64..127, fmin: 0..64; three boolean controls: 0 or 1.
 * All padding must be zero. */
#define CAMSS_PARAMS_BPC_EXPERIMENTAL 0x8007
struct camss_params_bpc {
	struct v4l2_isp_params_block_header header;
	__u32 ratio_q12[4];
	__u16 black_level;
	__u16 bpc_offset;
	__u16 bcc_offset;
	__u16 threshold;
	__u8 hot_disabled;
	__u8 cold_disabled;
	__u8 same_channel;
	__u8 fmax;
	__u8 fmin;
	__u8 _pad[3];
} __attribute__((aligned(8)));

/* Private Titan170 ABF34, ENABLE only. Hardware bank selection belongs to
 * the driver. Noise table entries are unsigned 9-bit base/absolute delta.
 * Radial channels: coefficient, threshold; noise channels: Gr/Gb, R/B.
 * Curves: Gr/Gb/R/B. Pixel match and distance: Gr/Gb, R/B.
 * All fields are bounded by the original A52q hardware calculation;
 * padding must be zero. This block writes 0x5e8 and 0x5f4..0x648 only.
 */
#define CAMSS_PARAMS_ABF_EXPERIMENTAL 0x8008
struct camss_params_abf {
	struct v4l2_isp_params_block_header header;
	__u16 noise_base[64];
	__u16 noise_delta[64];
	__u32 r_square_init;
	__u16 radial_anchor[4];
	__s16 bx, by;
	__u16 black_level, bpc_offset;
	__u16 noise_anchor, noise_gap;
	__u16 noise_lo[2];
	__s16 noise_slope[2];
	__u8 radial_base[2][4];
	__u8 radial_slope[2][4];
	__u8 radial_shift[2][4];
	__u8 curve_offset[4];
	__u8 noise_shift[2];
	__u8 r_square_shift;
	__u8 pixel_match[2];
	__u8 distance[2][3];
	__u8 fmax, fmin, max_shift, min_shift;
	__u8 cross_plane, single_bpc;
	__u8 _pad[3];
} __attribute__((aligned(8)));

/* Private Titan170 GTM10. Semantic 18-bit bases and signed 26-bit slopes.
 * The driver owns the bank bit at 0x794 and the GTM color-enable bit.
 * No userspace MMIO offset, DMI selector or bank is accepted.
 */
#define CAMSS_PARAMS_GTM_EXPERIMENTAL 0x8009
struct camss_params_gtm {
	struct v4l2_isp_params_block_header header;
	__u32 base[64];
	__s32 slope[64];
} __attribute__((aligned(8)));

/* Private Titan170 BHIST area, ENABLE only: the part of the frame that the
 * Bayer histogram counts, in pixels, all even. A stream starts with the whole
 * frame; a block may move the area live, and it stays until the next one. The
 * bins of a frame sum to a quarter of its area. The smallest area is the one
 * that the 64x48 grid of the stock exposure control still fits on, with its
 * smallest cells, which have even sides (CAECStatsProcessor::AdjustCropROI);
 * the stock histogram alone would go down to 4x2. Refused without the
 * titan170_bhist_live module parameter and with the fixed stock profile
 * (titan170_3a).
 */
#define CAMSS_BHIST_MIN_WIDTH 128
#define CAMSS_BHIST_MIN_HEIGHT 96
#define CAMSS_PARAMS_BHIST_EXPERIMENTAL 0x800b
struct camss_params_bhist {
	struct v4l2_isp_params_block_header header;
	__u16 left, top, width, height;
} __attribute__((aligned(8)));

/* Private experimental QCIS block, NOT an upstream-assigned statistics ID.
 * Keep separate from proposal IDs until the shared BG extension is settled.
 * Native-endian fields, row-major cells, semantic R/B/Gr/Gb channel order.
 */
#define CAMSS_STATS_AWB_BG_EXPERIMENTAL 0x8001
#define CAMSS_STATS_HDR_BE_EXPERIMENTAL 0x8002
#define CAMSS_STATS_HDR_BHIST_EXPERIMENTAL 0x8003
/* Fixed 4624x3468 profile: STATS_CFG=0xf48, nonuniform Y BHIST.
 * Same 1024-bin layout as BHIST, deliberately a different block ID.
 */
#define CAMSS_STATS_STOCK_BHIST_EXPERIMENTAL 0x8004
/* Tintless BG (titan170_tlbg): camss_stats_awb_bg layout, 32x24 regions from
 * (0,0), thresholds 0x3fff. Stock taps it before white balance.
 */
#define CAMSS_STATS_TL_BG_EXPERIMENTAL 0x8005
/* The AWB_BG grid of the same frame, camss_stats_awb_bg layout, with the pixels
 * above the high thresholds in the saturated fields instead of the normal ones.
 * The AWB_BG block keeps the totals of both.
 */
#define CAMSS_STATS_AWB_BG_SAT_EXPERIMENTAL 0x8007
#define CAMSS_AWB_BG_SCALE_UNVERIFIED 1

/* Compatible field layout with the October 7 IFE region proposal. Saturated
 * fields are zero except in CAMSS_STATS_AWB_BG_SAT_EXPERIMENTAL.
 */
struct camss_ife_bg_region_stats {
	__u32 r_sum, b_sum, gr_sum, gb_sum;
	__u16 r_cnt, b_cnt, gr_cnt, gb_cnt;
	__u32 sat_r_sum, sat_b_sum, sat_gr_sum, sat_gb_sum;
	__u16 sat_r_cnt, sat_b_cnt, sat_gr_cnt, sat_gb_cnt;
};

struct camss_stats_awb_bg {
	struct v4l2_isp_params_block_header header;
	__u32 config_flags; /* CAMSS_AWB_BG_SCALE_UNVERIFIED; no Y/saturation mode */
	__u32 mbus_code;
	__u16 left, top, columns, rows, region_width, region_height;
	__u16 low[4], high[4]; /* R, B, Gr, Gb in the hardware threshold domain */
	__u16 sample_pattern;
	__u8 shift;
	__u8 sample_bits; /* 14 only for measured SC7180 mode; otherwise zero */
	struct camss_ife_bg_region_stats regions[];
} __attribute__((aligned(8)));

/* HDR-BE uses camss_stats_awb_bg's layout with its own type and thresholds.
 * HDR-BHIST bins are interleaved R/G/B, 256 bins per channel, 25-bit counts.
 * The green channel and field selection are recorded in stats_cfg.
 */
struct camss_stats_hdr_bhist {
	struct v4l2_isp_params_block_header header;
	__u32 stats_cfg;
	__u32 mbus_code;
	__u16 left, top, width, height;
	__u32 bins[256][3];
} __attribute__((aligned(8)));

/* BF v2.4 experiment: single IFE, one primary ROI, two IIR sections per
 * axis and no FIR. Coefficients are signed two's-complement Q14. Coring
 * gains are 10-bit; thresholds 17-bit.
 *
 * Only a stream that starts with this block has the statistics. With the
 * titan170_baf_live module parameter it also takes later blocks with the
 * same ROI; one with another ROI fails its whole buffer. The statistics
 * repeat the frame_tag of the block they were measured with.
 */
#define CAMSS_PARAMS_BAF_EXPERIMENTAL 0x800a
#define CAMSS_BAF_GAMMA_ENTRIES 32
struct camss_params_baf_filter {
	__u16 coefficient[10]; /* b10,b11,b12,b22,a11,a12,b20,b21,a21,a22 */
	__u8 shift;
	__u8 _pad;
} __attribute__((aligned(8)));

struct camss_params_baf_coring {
	__u32 threshold;
	__u8 index[17];
	__u8 _pad;
	__u16 gain;
	__u16 _pad2;
} __attribute__((aligned(8)));

struct camss_params_baf {
	struct v4l2_isp_params_block_header header;
	__u64 frame_tag; /* Opaque hardware frame tag, not an exposure timestamp. */
	__u16 left, top, width, height; /* Hardware ROI; left/top even, sizes odd. */
	__u8 g_sel, gamma_en, ch_y;
	__u8 _pad[3];
	__u16 y_q11[3];
	__u16 _pad2;
	struct camss_params_baf_filter horizontal, vertical;
	struct camss_params_baf_coring h_coring, v_coring;
	/* Used when gamma_en: 14-bit base [13:0], signed 14-bit delta [27:14]. */
	__u32 gamma[CAMSS_BAF_GAMMA_ENTRIES];
} __attribute__((aligned(8)));

/* BF v2.4 raw statistics. The record after the frame tag is 32 bytes:
 * 37-bit H/V sums, 23-bit counts, 40-bit sharpness, 1-bit region and
 * 8-bit region ID. Reserved bits must be zero. This is not BHIST/BG data.
 */
#define CAMSS_STATS_BAF_EXPERIMENTAL 0x8006
struct camss_stats_baf {
	struct v4l2_isp_params_block_header header;
	__u32 mbus_code;
	__u32 config_flags; /* zero: raw BF v2.4 semantics */
	__u64 frame_tag;
	/* Of the setup the stream started with, 0 for a later one: see its tag. */
	__u16 left, top, width, height;
	__u16 region, region_id;
	__u16 _pad[2];
	__u32 h_num, v_num;
	__u64 h_sum, h_sharpness, v_sum, v_sharpness;
} __attribute__((aligned(8)));

#endif
