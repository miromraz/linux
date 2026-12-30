// SPDX-License-Identifier: GPL-2.0-only
/*
 * A52 (SM7125, Titan170) BPS still job builder.
 *
 * Block packing follows the Pixel 4a BengalOS tools/camera/bps-{demux13,wb13,
 * demosaic36,cc13,gamma16,cst12}.h (SPDX MIT) as ported to Python for the A52
 * in cameras/bps/modules, which also holds the A52 packing of LSC, BLS, GTM,
 * ABF, PDPC, GIC and HNR; the descriptor shape follows BengalOS
 * tools/camera/bps-kernel/icp-bps.c.
 */

#include <linux/array_size.h>
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "icp-bps-job.h"

static_assert(sizeof(struct icp_bps_template) == 15988);
static_assert(ICP_BPS_STRIPE_BYTES + ICP_BPS_MORE_MAX <= ICP_BPS_WORK_AT);
static_assert(offsetof(struct icp_bps_params, off) == 4048);
static_assert(offsetof(struct icp_bps_params, gic_scale) == 3980);

/* Word index of each register block in struct icp_bps_template.regs */
#define BPS_REG_ABF		0
#define BPS_REG_BLS		42
#define BPS_REG_LIN		46
#define BPS_REG_PDPC_BLACK	62
#define BPS_REG_PDPC_EXP	63
#define BPS_REG_PDPC		64
#define BPS_REG_PDPC_WB		66
#define BPS_REG_PDPC_2		72
#define BPS_REG_DEMUX		75
#define BPS_REG_GIC		82
#define BPS_REG_GIC_RADIUS	84
#define BPS_REG_GIC_SCALE	99
#define BPS_REG_GIC_PNR		103
#define BPS_REG_WB		111
#define BPS_REG_DEMOSAIC	115
#define BPS_REG_CC		117
#define BPS_REG_CST		126
#define BPS_REG_HNR		138
#define BPS_REG_HNR_2		169
#define BPS_IQ_LIN		44
#define BPS_IQ_PDPC_CROSS	68
#define BPS_IQ_PDPC_V9		72
#define BPS_IQ_SIZE		108
#define BPS_IQ_PNR		164
#define BPS_IQ_DEMOSAIC		264
#define BPS_IQ_GTM		420
#define BPS_IQ_HNR		440

/* Index of the first DMI entry of the patched LUTs */
#define BPS_DMI_ABF		0
#define BPS_DMI_LIN		4
#define BPS_DMI_GIC		5
#define BPS_DMI_LSC		6
#define BPS_DMI_GTM		8
#define BPS_DMI_GAMMA		9
#define BPS_DMI_HNR		12

/* Firmware ports of these images; the others are numbered as the images. */
#define BPS_PORT_PLAIN		2
#define BPS_PORT_REG		7

#define BPS_CDM_REG_CONT	0x03000000U
#define BPS_CDM_DMI		0x01000000U
#define BPS_CDM_DMI_NEXT	0x00210000U

/* CDM program types with a DMI list; the other modules have registers only. */
enum {
	BPS_REGS_RAW,
	BPS_LIN = 1,
	BPS_GIC = 3,
	BPS_ABF,
	BPS_LSC,
	BPS_GTM,
	BPS_GAMMA,
	BPS_HNR,
	BPS_REGS_PICTURE,
	BPS_PROGRAM_GENERIC = 20
};

static const struct {
	u16 reg;
	u8 words;
	u8 type;
} bps_reg_blocks[] = {
	{ 0x2268, 46, BPS_ABF }, { 0x1868, 16, BPS_LIN }, { 0x1a68, 10 }, { 0x1aac, 3 },
	{ 0x1a90, 7 }, { 0x2070, 22, BPS_GIC }, { 0x2668, 7, BPS_LSC },
	{ 0x2868, 4, BPS_REGS_PICTURE }, { 0x2878, 2, BPS_REGS_PICTURE },
	{ 0x2e68, 9, BPS_REGS_PICTURE }, { 0x3468, 12, BPS_REGS_PICTURE },
	{ 0x3c68, 48, BPS_HNR },
};

static const struct {
	u16 cfg;
	u8 sel;
	u16 bytes;
	u16 at;		/* offset in the LUT buffer */
} bps_dmi[ICP_BPS_NUM_DMI] = {
	{ 0x2208, 1, 256, 0x0000 }, { 0x2208, 2, 256, 0x0100 },
	{ 0x2208, 3, 128, 0x0200 }, { 0x2208, 4, 168, 0x0280 },
	{ 0x1808, 1, 144, 0x1a00 }, { 0x2008, 1, 256, 0x2800 },
	{ 0x2608, 1, 884, 0x3100 }, { 0x2608, 2, 884, 0x3474 },
	{ 0x3008, 1, 512, 0x6900 }, { 0x3208, 1, 256, 0x7a00 },
	{ 0x3208, 2, 256, 0x7b00 }, { 0x3208, 3, 256, 0x7c00 },
	{ 0x3c08, 1, 132, 0x9300 }, { 0x3c08, 2, 68, 0x9384 },
	{ 0x3c08, 3, 68, 0x93c8 }, { 0x3c08, 4, 68, 0x940c },
	{ 0x3c08, 5, 68, 0x9450 }, { 0x3c08, 6, 68, 0x9494 },
};

/* CDM program array after the generic program: type and its DMI list slice */
static const struct {
	u8 type;
	u8 first;
	u8 count;
} bps_programs[] = {
	{ BPS_LIN, 4, 1 }, { BPS_GIC, 5, 1 }, { BPS_ABF, 0, 4 }, { BPS_LSC, 6, 2 },
	{ BPS_GTM, 8, 1 }, { BPS_GAMMA, 9, 3 }, { BPS_HNR, 12, 6 },
};

/* Stock leaves out the registers and tables of a module that is off. */
static u32 bps_modules_on(const struct icp_still_mode *mode, const u8 *iq)
{
	const u32 raw = BIT(BPS_REGS_RAW) | BIT(BPS_LIN) | BIT(BPS_GIC) | BIT(BPS_ABF) |
			BIT(BPS_LSC);
	u32 on = BIT(BPS_REGS_RAW) | BIT(BPS_REGS_PICTURE) | BIT(BPS_GIC) | BIT(BPS_ABF) |
		 BIT(BPS_LSC) | BIT(BPS_GAMMA);

	/* The raw modules ran on the frames that the picture was merged from. */
	if (mode->merged)
		return BIT(BPS_HNR);
	if (get_unaligned_le32(iq + BPS_IQ_LIN))
		on |= BIT(BPS_LIN);
	if (get_unaligned_le32(iq + BPS_IQ_GTM))
		on |= BIT(BPS_GTM);
	if (get_unaligned_le32(iq + BPS_IQ_HNR))
		on |= BIT(BPS_HNR);
	if (mode->blocks == ICP_BPS_BLOCKS_RAW)
		on &= raw;
	else if (mode->blocks == ICP_BPS_BLOCKS_PICTURE)
		on &= ~raw;
	return on;
}

/*
 * One ABF register field: a member of struct icp_bps_abf and its place. The
 * first member (r_square_init) is the only u32, the others are 16 bit.
 */
struct bps_abf_field {
	u16 member;
	u8 sign, reg, shift, width;
};

#define BPS_ABF(m, sign, reg, shift, width)				\
	{ offsetof(struct icp_bps_abf, m), sign, reg, shift, width }

static_assert(!offsetof(struct icp_bps_abf, r_square_init));

static const struct bps_abf_field bps_abf_fields[] = {
	BPS_ABF(r_square_init, 0, 9, 0, 28),
	BPS_ABF(edge_softness[0], 0, 1, 0, 12),
	BPS_ABF(edge_softness[1], 0, 0, 0, 12),
	BPS_ABF(edge_softness[2], 0, 0, 16, 12),
	BPS_ABF(edge_softness[3], 0, 1, 16, 12),
	BPS_ABF(distance_level[0][0], 0, 3, 0, 3),
	BPS_ABF(distance_level[0][1], 0, 3, 4, 2),
	BPS_ABF(distance_level[0][2], 0, 3, 6, 1),
	BPS_ABF(distance_level[0][3], 0, 2, 0, 3),
	BPS_ABF(distance_level[0][4], 0, 2, 4, 2),
	BPS_ABF(distance_level[0][5], 0, 2, 6, 1),
	BPS_ABF(distance_level[1][0], 0, 3, 8, 3),
	BPS_ABF(distance_level[1][1], 0, 3, 12, 2),
	BPS_ABF(distance_level[1][2], 0, 3, 14, 1),
	BPS_ABF(distance_level[1][3], 0, 2, 8, 3),
	BPS_ABF(distance_level[1][4], 0, 2, 12, 2),
	BPS_ABF(distance_level[1][5], 0, 2, 14, 1),
	BPS_ABF(distance_level[2][0], 0, 3, 16, 3),
	BPS_ABF(distance_level[2][1], 0, 3, 20, 2),
	BPS_ABF(distance_level[2][2], 0, 3, 22, 1),
	BPS_ABF(distance_level[2][3], 0, 2, 16, 3),
	BPS_ABF(distance_level[2][4], 0, 2, 20, 2),
	BPS_ABF(distance_level[2][5], 0, 2, 22, 1),
	BPS_ABF(curve_offset[0], 0, 4, 8, 7),
	BPS_ABF(curve_offset[1], 0, 4, 0, 7),
	BPS_ABF(curve_offset[2], 0, 4, 24, 7),
	BPS_ABF(curve_offset[3], 0, 4, 16, 7),
	BPS_ABF(filter_strength[0], 0, 5, 16, 9),
	BPS_ABF(filter_strength[1], 0, 5, 0, 9),
	BPS_ABF(filter_strength[2], 0, 6, 0, 9),
	BPS_ABF(filter_strength[3], 0, 6, 16, 9),
	BPS_ABF(minmax_bls, 0, 7, 20, 12),
	BPS_ABF(minmax_max_shift, 0, 7, 0, 4),
	BPS_ABF(minmax_min_shift, 0, 7, 16, 4),
	BPS_ABF(minmax_offset, 0, 7, 4, 12),
	BPS_ABF(bx, 1, 8, 0, 14),
	BPS_ABF(by, 1, 8, 16, 14),
	BPS_ABF(r_square_scale, 0, 10, 4, 7),
	BPS_ABF(r_square_shift, 0, 10, 0, 4),
	BPS_ABF(rnr_anchor[0], 0, 11, 0, 12),
	BPS_ABF(rnr_anchor[1], 0, 11, 16, 12),
	BPS_ABF(rnr_anchor[2], 0, 12, 0, 12),
	BPS_ABF(rnr_anchor[3], 0, 12, 16, 12),
	BPS_ABF(rnr_base0[0], 0, 13, 0, 12),
	BPS_ABF(rnr_base0[1], 0, 13, 16, 12),
	BPS_ABF(rnr_base0[2], 0, 14, 0, 12),
	BPS_ABF(rnr_base0[3], 0, 14, 16, 12),
	BPS_ABF(rnr_slope0[0], 0, 15, 0, 12),
	BPS_ABF(rnr_slope0[1], 0, 15, 16, 12),
	BPS_ABF(rnr_slope0[2], 0, 16, 0, 12),
	BPS_ABF(rnr_slope0[3], 0, 16, 16, 12),
	BPS_ABF(rnr_shift0[0], 0, 17, 0, 4),
	BPS_ABF(rnr_shift0[1], 0, 17, 4, 4),
	BPS_ABF(rnr_shift0[2], 0, 17, 8, 4),
	BPS_ABF(rnr_shift0[3], 0, 17, 12, 4),
	BPS_ABF(rnr_shift1[0], 0, 17, 16, 4),
	BPS_ABF(rnr_shift1[1], 0, 17, 20, 4),
	BPS_ABF(rnr_shift1[2], 0, 17, 24, 4),
	BPS_ABF(rnr_shift1[3], 0, 17, 28, 4),
	BPS_ABF(rnr_base1[0], 0, 18, 0, 9),
	BPS_ABF(rnr_base1[1], 0, 18, 16, 9),
	BPS_ABF(rnr_base1[2], 0, 19, 0, 9),
	BPS_ABF(rnr_base1[3], 0, 19, 16, 9),
	BPS_ABF(rnr_slope1[0], 1, 20, 0, 10),
	BPS_ABF(rnr_slope1[1], 1, 20, 16, 10),
	BPS_ABF(rnr_slope1[2], 1, 21, 0, 10),
	BPS_ABF(rnr_slope1[3], 1, 21, 16, 10),
	BPS_ABF(nprsv_anchor[0], 0, 22, 0, 12),
	BPS_ABF(nprsv_anchor[1], 0, 22, 16, 12),
	BPS_ABF(nprsv_anchor[2], 0, 23, 0, 12),
	BPS_ABF(nprsv_anchor[3], 0, 23, 16, 12),
	BPS_ABF(nprsv_base[0][0], 0, 24, 0, 9),
	BPS_ABF(nprsv_base[0][1], 0, 24, 16, 9),
	BPS_ABF(nprsv_base[0][2], 0, 25, 0, 9),
	BPS_ABF(nprsv_base[0][3], 0, 25, 16, 9),
	BPS_ABF(nprsv_base[1][0], 0, 29, 0, 9),
	BPS_ABF(nprsv_base[1][1], 0, 29, 16, 9),
	BPS_ABF(nprsv_base[1][2], 0, 30, 0, 9),
	BPS_ABF(nprsv_base[1][3], 0, 30, 16, 9),
	BPS_ABF(nprsv_slope[0][0], 1, 26, 0, 10),
	BPS_ABF(nprsv_slope[0][1], 1, 26, 16, 10),
	BPS_ABF(nprsv_slope[0][2], 1, 27, 0, 10),
	BPS_ABF(nprsv_slope[0][3], 1, 27, 16, 10),
	BPS_ABF(nprsv_slope[1][0], 1, 31, 0, 10),
	BPS_ABF(nprsv_slope[1][1], 1, 31, 16, 10),
	BPS_ABF(nprsv_slope[1][2], 1, 32, 0, 10),
	BPS_ABF(nprsv_slope[1][3], 1, 32, 16, 10),
	BPS_ABF(nprsv_shift[0][0], 0, 28, 0, 4),
	BPS_ABF(nprsv_shift[0][1], 0, 28, 4, 4),
	BPS_ABF(nprsv_shift[0][2], 0, 28, 8, 4),
	BPS_ABF(nprsv_shift[0][3], 0, 28, 12, 4),
	BPS_ABF(nprsv_shift[1][0], 0, 28, 16, 4),
	BPS_ABF(nprsv_shift[1][1], 0, 28, 20, 4),
	BPS_ABF(nprsv_shift[1][2], 0, 28, 24, 4),
	BPS_ABF(nprsv_shift[1][3], 0, 28, 28, 4),
	BPS_ABF(activity_factor0, 0, 33, 0, 13),
	BPS_ABF(activity_factor1, 0, 33, 16, 13),
	BPS_ABF(activity_threshold0, 0, 34, 0, 13),
	BPS_ABF(activity_threshold1, 0, 34, 16, 12),
	BPS_ABF(activity_smooth_threshold0, 0, 35, 0, 8),
	BPS_ABF(activity_smooth_threshold1, 0, 35, 8, 8),
	BPS_ABF(dark_threshold, 0, 35, 16, 12),
	BPS_ABF(gr_ratio, 0, 36, 0, 12),
	BPS_ABF(rg_ratio, 0, 36, 16, 12),
	BPS_ABF(bg_ratio, 0, 37, 16, 12),
	BPS_ABF(gb_ratio, 0, 37, 0, 12),
	BPS_ABF(br_ratio, 0, 38, 16, 12),
	BPS_ABF(rb_ratio, 0, 38, 0, 12),
	BPS_ABF(edge_count_low, 0, 39, 16, 5),
	BPS_ABF(edge_detect_threshold, 0, 39, 0, 4),
	BPS_ABF(edge_detect_noise_scalar, 0, 39, 4, 12),
	BPS_ABF(edge_smooth_strength, 0, 39, 24, 7),
	BPS_ABF(edge_smooth_noise_scalar[0], 0, 40, 16, 12),
	BPS_ABF(edge_smooth_noise_scalar[1], 0, 40, 0, 12),
	BPS_ABF(edge_smooth_noise_scalar[2], 0, 41, 0, 12),
	BPS_ABF(edge_smooth_noise_scalar[3], 0, 41, 16, 12),
};

static const u32 bps_hnr_config_mask[22] = {
	0x00ff7ff7, 0x000003ff, 0x0ff3ffff, 0x0fffffff, 0xffffffff,
	0x03ff03ff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff, 0x03ff03ff,
	0x07ff000f, 0x07ff000f, 0x07ff000f, 0x07ff000f, 0x07ff000f, 0x07ff000f,
	0x3fff3fff, 0x0fffffff, 0x00007f0f, 0x0007ffff, 0x0003333f,
};

#define ICP_STILL_FW(engine, size)	"qcom/sm7125/a52q-" engine "-still" size ".bin"

/*
 * Every number is from the CONFIG_IO of a stock photo with that camera, but for the
 * last two sizes: no stock photo of them was recorded. Theirs follow the rules that
 * give all numbers of the recorded sizes; the stock layout code takes them.
 */
const struct icp_still_mode icp_still_modes[ICP_STILL_NUM_MODES] = {
	{	/* main */
		.image = {
			{ 4624, 3468, 5792, 3468 }, { 4624, 3468, 4624, 3468 },
			{ 1156, 868, 4800, 436 }, { 290, 218, 1344, 112 }, { 74, 56, 384, 28 },
		},
		.bps_fw = ICP_STILL_FW("bps", ""), .ipe_fw = ICP_STILL_FW("ipe", ""),
		.bps_fw_no_pnr = ICP_STILL_FW("bps", "-nopnr"),
		.ipe_twice_fw = ICP_STILL_FW("ipe", "-4624x3468-9248x6936"), .ipe_twice_more = 10,
	}, {	/* ultra-wide */
		.image = {
			{ 4000, 3000, 5008, 3000 }, { 4000, 3000, 4000, 3000 },
			{ 1000, 750, 4032, 376 }, { 250, 188, 1152, 96 }, { 64, 48, 384, 24 },
		},
		.bps_fw = ICP_STILL_FW("bps", "-4000x3000"),
		.bps_fw_no_pnr = ICP_STILL_FW("bps", "-4000x3000-nopnr"),
		.ipe_fw = ICP_STILL_FW("ipe", "-4000x3000"),
	}, {	/* front */
		.image = {
			{ 3264, 2448, 4080, 2448 }, { 3264, 2448, 3264, 2448 },
			{ 816, 612, 3264, 308 }, { 204, 154, 960, 80 }, { 52, 40, 384, 20 },
		},
		.rggb = true,
		.bps_fw = ICP_STILL_FW("bps", "-3264x2448"),
		.ipe_fw = ICP_STILL_FW("ipe", "-3264x2448"),
		.ipe_twice_fw = ICP_STILL_FW("ipe", "-3264x2448-6528x4896"), .ipe_twice_more = 2,
	}, {	/* macro and depth */
		.image = {
			{ 2576, 1932, 3232, 1932 }, { 2576, 1932, 2576, 1932 },
			{ 644, 484, 2688, 244 }, { 162, 122, 768, 64 }, { 42, 32, 192, 16 },
		},
		.bps_fw = ICP_STILL_FW("bps", "-2576x1932"),
		.ipe_fw = ICP_STILL_FW("ipe", "-2576x1932"),
	}, {	/* main, full resolution */
		.image = {
			{ 9248, 6936, 11568, 6936 }, { 9248, 6936, 9248, 6936 },
			{ 2312, 1734, 9408, 868 }, { 578, 434, 2496, 220 }, { 146, 110, 768, 56 },
		},
		.bps_fw = ICP_STILL_FW("bps", "-9248x6936"),
		.bps_fw_no_pnr = ICP_STILL_FW("bps", "-9248x6936-nopnr"),
		.ipe_fw = ICP_STILL_FW("ipe", "-9248x6936"),
		.bps_more = 8648, .ipe_more = 23,
	}, {	/* front, full resolution */
		.image = {
			{ 6528, 4896, 8160, 4896 }, { 6528, 4896, 6528, 4896 },
			{ 1632, 1224, 6528, 612 }, { 408, 306, 1728, 156 }, { 102, 78, 576, 40 },
		},
		.rggb = true,
		.bps_fw = ICP_STILL_FW("bps", "-6528x4896"),
		.bps_fw_no_pnr = ICP_STILL_FW("bps", "-6528x4896-nopnr"),
		.ipe_fw = ICP_STILL_FW("ipe", "-6528x4896"),
		.ipe_fw_no_tf = ICP_STILL_FW("ipe", "-6528x4896-notf"),
		.bps_more = 3384, .ipe_more = 11,
	},
};

/* The recorded merged photos of the Samsung app, in the order of icp_still_modes. */
const struct icp_still_mode icp_bps_modes_frame[ICP_MF_NUM_MODES] = {
	{
		.image = {
			{ 4624, 3468, 5792, 3468 }, { 4624, 3468, 4624, 3468 },
			{ 1156, 868, 4800, 436 }, { 290, 218, 1344, 112 }, { 74, 56, 384, 28 },
			{ 1600, 1216, 1600, 1216 },
		},
		.bps_fw = "qcom/sm7125/a52q-bps-mfnr.bin",
		.bps_fw_no_pnr = "qcom/sm7125/a52q-bps-mfnr-nopnr.bin",
	}, {
		.image = {
			{ 4000, 3000, 5008, 3000 }, { 4000, 3000, 4000, 3000 },
			{ 1000, 750, 4032, 376 }, { 250, 188, 1152, 96 }, { 64, 48, 384, 24 },
			{ 1344, 1024, 1344, 1024 },
		},
		.bps_fw = "qcom/sm7125/a52q-bps-mfnr-4000x3000.bin",
	}, {
		.image = {
			{ 3264, 2448, 4080, 2448 }, { 3264, 2448, 3264, 2448 },
			{ 816, 612, 3264, 308 }, { 204, 154, 960, 80 }, { 52, 40, 384, 20 },
			{ 1088, 832, 1088, 832 },
		},
		.rggb = true,
		.bps_fw = "qcom/sm7125/a52q-bps-mfnr-3264x2448.bin",
	}, {
		.image = {
			{ 2576, 1932, 3232, 1932 }, { 2576, 1932, 2576, 1932 },
			{ 644, 484, 2688, 244 }, { 162, 122, 768, 64 }, { 42, 32, 192, 16 },
			{ 896, 704, 896, 704 },
		},
		.bps_fw = "qcom/sm7125/a52q-bps-mfnr-2576x1932.bin",
	},
};

const struct icp_still_mode icp_bps_modes_merged[ICP_MF_NUM_MODES] = {
	{
		.image = {
			{ 4624, 3468, 18624, 1736 }, { 4624, 3468, 4624, 3468 },
			{ 1156, 868, 4800, 436 }, { 290, 218, 1344, 112 }, { 74, 56, 384, 28 },
		},
		.merged = true,
		.bps_fw = "qcom/sm7125/a52q-bps-merged.bin",
	}, {
		.image = {
			{ 4000, 3000, 16128, 1500 }, { 4000, 3000, 4000, 3000 },
			{ 1000, 750, 4032, 376 }, { 250, 188, 1152, 96 }, { 64, 48, 384, 24 },
		},
		.merged = true,
		.bps_fw = "qcom/sm7125/a52q-bps-merged-4000x3000.bin",
	}, {
		.image = {
			{ 3264, 2448, 13056, 1224 }, { 3264, 2448, 3264, 2448 },
			{ 816, 612, 3264, 308 }, { 204, 154, 960, 80 }, { 52, 40, 384, 20 },
		},
		.merged = true,
		.bps_fw = "qcom/sm7125/a52q-bps-merged-3264x2448.bin",
	}, {
		.image = {
			{ 2576, 1932, 10368, 968 }, { 2576, 1932, 2576, 1932 },
			{ 644, 484, 2688, 244 }, { 162, 122, 768, 64 }, { 42, 32, 192, 16 },
		},
		.merged = true,
		.bps_fw = "qcom/sm7125/a52q-bps-merged-2576x1932.bin",
	},
};

/*
 * BPS profiles 5 and 6 of stock's night photo, with the numbers of its layout code for
 * the main sensor (cameras/bps/ideal-1227).
 */
const struct icp_still_mode icp_bps_mode_to_plain = {
	.image = { { 4624, 3468, 5792, 3468 }, { 4624, 3468, 9248, 3468 } },
	.blocks = ICP_BPS_BLOCKS_RAW,
	.bps_fw = "qcom/sm7125/a52q-bps-to-plain.bin",
	.bps_fw_no_pnr = "qcom/sm7125/a52q-bps-to-plain-nopnr.bin",
	.bps_more = 10528,
};

const struct icp_still_mode icp_bps_mode_from_plain = {
	.image = {
		{ 4624, 3468, 9248, 3468 }, { 4624, 3468, 4624, 3468 },
		{ 1156, 868, 4800, 436 }, { 290, 218, 1344, 112 }, { 74, 56, 384, 28 },
	},
	.blocks = ICP_BPS_BLOCKS_PICTURE,
	.bps_fw = "qcom/sm7125/a52q-bps-from-plain.bin",
};

const struct icp_still_mode *icp_still_mode_find(u32 width, u32 height)
{
	unsigned int i;

	for (i = 0; i < ICP_STILL_NUM_MODES; i++)
		if (icp_still_modes[i].image[ICP_STILL_NV12].width == width &&
		    icp_still_modes[i].image[ICP_STILL_NV12].height == height)
			return &icp_still_modes[i];
	return NULL;
}

const struct icp_still_mode *icp_still_mode_nearest(u32 width, u32 height, bool grbg, bool rggb)
{
	const struct icp_still_mode *best = &icp_still_modes[0];
	u32 best_error = U32_MAX;
	unsigned int i;

	for (i = 0; i < ICP_STILL_NUM_MODES; i++) {
		const struct icp_still_mode *mode = &icp_still_modes[i];
		const struct icp_still_plane *size = &mode->image[ICP_STILL_NV12];
		u32 error = abs_diff((u32)size->width, min(width, U16_MAX)) +
			    abs_diff((u32)size->height, min(height, U16_MAX));

		if ((mode->rggb ? rggb : grbg) && error < best_error) {
			best = mode;
			best_error = error;
		}
	}
	return best;
}

unsigned int icp_mf_mode_nearest(u32 width, u32 height)
{
	const unsigned int i = icp_still_mode_nearest(width, height, true, true) - icp_still_modes;

	return i < ICP_MF_NUM_MODES ? i : 0;
}

/* The tiles depend on it: every job but that of a frame to be merged needs the noise reduction. */
static bool bps_hnr(const struct icp_still_mode *mode)
{
	return icp_still_num_images(mode) == ICP_BPS_NUM_IMAGES;
}

/* The striping starts with its two passes; the stripes of each have to lie inside. */
static bool bps_stripes_inside(const struct icp_bps_template *t, u32 bytes)
{
	static const u16 pass[] = { 8, 212 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(pass); i++) {
		u32 at = get_unaligned_le32(t->striping + pass[i] + 200);
		u32 end = pass[i] + get_unaligned_le16(t->striping + pass[i] + 196) * 376;

		if (end > bytes || at > bytes - end)
			return false;
	}
	return true;
}

int icp_bps_template_check(const struct icp_still_mode *mode, const void *data, size_t size)
{
	/* The words belong to the linearization, which a merged picture does not see. */
	const struct icp_still_plane none = {}, *raw = icp_bps_raw_blocks(mode) ?
						       &mode->image[ICP_STILL_RAW] : &none;
	const struct icp_bps_template *t = data;

	if (!data || size != sizeof(*t) + mode->bps_more ||
	    !bps_stripes_inside(t, ICP_BPS_STRIPE_BYTES + mode->bps_more) ||
	    le32_to_cpu(t->magic) != ICP_BPS_TEMPLATE_MAGIC ||
	    le32_to_cpu(t->version) != ICP_BPS_TEMPLATE_VERSION ||
	    get_unaligned_le32(t->iq + BPS_IQ_SIZE) != raw->width ||
	    get_unaligned_le32(t->iq + BPS_IQ_SIZE + 4) != raw->height)
		return -EINVAL;
	if (!!get_unaligned_le32(t->iq + BPS_IQ_HNR) != bps_hnr(mode))
		return -EINVAL;
	return 0;
}

bool icp_bps_template_fits(const struct icp_still_mode *mode, const struct icp_bps_template *t,
			   u32 off)
{
	/* A merged picture has no green balance. */
	return !icp_bps_raw_blocks(mode) ||
	       !!get_unaligned_le32(t->iq + BPS_IQ_PNR) != !!(off & ICP_BPS_SET_GIC_SCALE);
}

static unsigned int bps_port(const struct icp_still_mode *mode, unsigned int i)
{
	if (i == ICP_STILL_NV12 && mode->blocks == ICP_BPS_BLOCKS_RAW)
		return BPS_PORT_PLAIN;
	return i == ICP_STILL_REG ? BPS_PORT_REG : i;
}

void icp_bps_config_io(const struct icp_still_mode *mode, __le32 cfg[ICP_BPS_CONFIG_IO_WORDS])
{
	/* 9 ImageDescriptors of 21 words: format, width, height, ..., planes */
	static const u8 format[ICP_BPS_MAX_IMAGES] = { 2, 20, 10, 10, 10, 20 };
	const u8 plain = 6;
	unsigned int i;

	memset(cfg, 0, ICP_BPS_CONFIG_IO_WORDS * sizeof(*cfg));
	for (i = 0; i < icp_still_num_images(mode); i++) {
		const struct icp_still_plane *image = &mode->image[i];
		const bool raw = i == ICP_STILL_RAW && !mode->merged;
		__le32 *d = cfg + 21 * bps_port(mode, i);

		d[0] = cpu_to_le32(i == ICP_STILL_RAW && !raw ? 10 : format[i]);
		d[1] = cpu_to_le32(image->width);
		d[2] = cpu_to_le32(image->height);
		d[13] = cpu_to_le32(image->stride);
		if (i == ICP_STILL_NV12 && mode->blocks == ICP_BPS_BLOCKS_RAW) {
			d[0] = cpu_to_le32(plain);
			d[16] = cpu_to_le32(image->rows);	/* as stock, not in word 14 */
			continue;
		}
		if (i == ICP_STILL_RAW && mode->blocks == ICP_BPS_BLOCKS_PICTURE)
			d[0] = cpu_to_le32(plain);
		d[3] = cpu_to_le32(raw && !mode->rggb);
		d[14] = cpu_to_le32(image->rows);
		if (i == ICP_STILL_NV12 || i == ICP_STILL_REG) {
			d[15] = cpu_to_le32(image->stride);
			d[16] = cpu_to_le32(image->rows / 2);
		}
	}
}

static bool bps_in(const u16 *v, size_t n, u16 min, u16 max)
{
	while (n--)
		if (v[n] < min || v[n] > max)
			return false;
	return true;
}

static bool bps_sin(const s16 *v, size_t n, s16 min, s16 max)
{
	while (n--)
		if (v[n] < min || v[n] > max)
			return false;
	return true;
}

static bool bps_gamma_valid(const u16 *t)
{
	unsigned int i;

	for (i = 0; i < 64; i++) {
		int delta = t[i + 1] - t[i];

		if (t[i] > 1023 || delta < -512 || delta > 511)
			return false;
	}
	return t[64] <= 1024;
}

static s32 bps_abf_get(const struct icp_bps_abf *a,
		       const struct bps_abf_field *f)
{
	const void *m = (const u8 *)a + f->member;

	if (!f->member)
		return *(const u32 *)m;
	return f->sign ? *(const s16 *)m : *(const u16 *)m;
}

static bool bps_u8_in(const u8 *v, size_t n, u8 max)
{
	while (n--)
		if (v[n] > max)
			return false;
	return true;
}

static bool bps_abf_valid(const struct icp_bps_abf *a)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bps_abf_fields); i++) {
		const struct bps_abf_field *f = &bps_abf_fields[i];
		s32 v = bps_abf_get(a, f);
		s32 min = f->sign ? -(s32)BIT(f->width - 1) : 0;
		s32 max = f->sign ? BIT(f->width - 1) - 1 : BIT(f->width) - 1;

		if (v < min || v > max)
			return false;
	}
	return bps_in(a->noise, ARRAY_SIZE(a->noise), 0, 511) &&
	       bps_in(a->activity, ARRAY_SIZE(a->activity), 0, 511) &&
	       bps_in(a->dark, ARRAY_SIZE(a->dark), 0, 256);
}

static bool bps_hnr_valid(const struct icp_bps_hnr *h)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(h->config); i++)
		if (h->config[i] & ~bps_hnr_config_mask[i])
			return false;
	return bps_u8_in(h->lnr, ARRAY_SIZE(h->lnr), 63) &&
	       bps_u8_in(h->fnr_gain, ARRAY_SIZE(h->fnr_gain), 63) &&
	       bps_u8_in(h->fnr_ac, ARRAY_SIZE(h->fnr_ac), 63) &&
	       bps_u8_in(h->snr, ARRAY_SIZE(h->snr), 31) &&
	       bps_u8_in(h->blend_snr, ARRAY_SIZE(h->blend_snr), 31) &&
	       bps_u8_in(h->cnr_gain, ARRAY_SIZE(h->cnr_gain), 63) &&
	       h->smoothing <= 3;
}

static bool bps_gic_radius_valid(const struct icp_bps_gic_radius *g)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(g->slope); i++)
		if (g->slope[i] < -1024 || g->slope[i] > 1023)
			return false;
	return g->r_square_init < BIT(28) &&
	       g->bx >= -8192 && g->bx <= 8191 && g->by >= -8192 && g->by <= 8191 &&
	       g->r_square_scale <= 127 && g->r_square_shift <= 15 &&
	       bps_in(g->anchor, ARRAY_SIZE(g->anchor), 0, 1023) &&
	       bps_in(g->gain, ARRAY_SIZE(g->gain), 0, 1023) &&
	       bps_in(g->shift, ARRAY_SIZE(g->shift), 0, 15);
}

static bool bps_ratio_valid(u32 v)
{
	return v >= 0x80 && v <= 0x1ffff;
}

/* The blocks that struct icp_bps_params gained after the first seven */
static int bps_params_check_more(const struct icp_bps_params *p)
{
	const struct icp_bps_pdpc *d = &p->pdpc;
	const struct icp_bps_gic *g = &p->gic;
	unsigned int i;

	if (p->valid & ICP_BPS_SET_LSC &&
	    !bps_in(&p->lsc.gain[0][0], 4 * 221, 1024, 8191))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_BLS &&
	    (p->bls.offset > 16383 || p->bls.scale > 0x1ffff ||
	     !bps_in(p->bls.threshold, 4, 0, 16383)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_GTM)
		for (i = 0; i < 64; i++)
			if (p->gtm.base[i] > 0x3ffff ||
			    p->gtm.slope[i] < -(s32)BIT(25) ||
			    p->gtm.slope[i] >= (s32)BIT(25))
				return -ERANGE;
	if (p->valid & ICP_BPS_SET_ABF && !bps_abf_valid(&p->abf))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_PDPC &&
	    (d->v0 > 255 || d->v1 > 255 || d->v4 > 16383 || d->v5 > 16383 ||
	     d->v6 > 16383 || d->v7 > 16383 || d->v8 > 16383 ||
	     d->v11 > 16383 || d->cross > 1 || d->v9 > 1 ||
	     !d->exp_ratio || !d->exp_recip ||
	     !bps_ratio_valid(d->rg) || !bps_ratio_valid(d->bg) ||
	     !bps_ratio_valid(d->gr) || !bps_ratio_valid(d->gb)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_GIC &&
	    (g->strength > 256 || g->scale > 1023 || g->offset > 16383 ||
	     g->pnr > 256 || !bps_in(g->noise, ARRAY_SIZE(g->noise), 0, 2048)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_HNR && !bps_hnr_valid(&p->hnr))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_GIC_SCALE &&
	    !bps_in(p->gic_scale.pnr_scale, 4, 0, 1023))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_GIC_RADIUS && !bps_gic_radius_valid(&p->gic_radius))
		return -ERANGE;
	return 0;
}

int icp_bps_params_check(const struct icp_bps_params *p)
{
	const struct icp_bps_demosaic *d = &p->demosaic;

	if (p->valid & ~ICP_BPS_SET_ALL || p->off & ~ICP_BPS_OFF_ALL)
		return -EINVAL;
	if (p->valid & ICP_BPS_SET_WB &&
	    (!bps_in(&p->wb.r, 1, 1, 32767) || !bps_in(&p->wb.g, 1, 1, 32767) ||
	     !bps_in(&p->wb.b, 1, 1, 32767)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_DEMUX &&
	    (p->demux.black > 4095 ||
	     !bps_in(&p->demux.gain_r, 1, 1, 32767) ||
	     !bps_in(&p->demux.gain_ge, 1, 1, 32767) ||
	     !bps_in(&p->demux.gain_go, 1, 1, 32767) ||
	     !bps_in(&p->demux.gain_b, 1, 1, 32767)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_DEMOSAIC &&
	    (d->lambda_g > 255 || d->lambda_rb > 255 || d->noise > 400 ||
	     d->edge_weight < -512 || d->edge_weight > 511 ||
	     d->dir_g > 1 || d->dir_rb > 1 || d->clamp_g > 1 || d->clamp_rb > 1))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_CC &&
	    (p->cc.q_factor > 3 ||
	     !bps_sin(p->cc.matrix, 9, -2048, 2047) ||
	     !bps_sin(p->cc.offset, 3, -4096, 4095)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_CST &&
	    (!bps_sin(p->cst.m, 9, -4096, 4095) ||
	     !bps_sin(p->cst.s, 3, -1024, 1023) ||
	     !bps_in(p->cst.o, 3, 0, 1023) || !bps_in(p->cst.min, 3, 0, 1023) ||
	     !bps_in(p->cst.max, 3, 0, 1023)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_LIN &&
	    (!bps_in(&p->lin.knee[0][0], 32, 0, 16383) ||
	     !bps_in(&p->lin.base[0][0], 36, 0, 16383) ||
	     !bps_in(&p->lin.slope[0][0], 36, 0, 16383)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_GAMMA &&
	    (!bps_gamma_valid(p->gamma.g) || !bps_gamma_valid(p->gamma.b) ||
	     !bps_gamma_valid(p->gamma.r)))
		return -ERANGE;
	return bps_params_check_more(p);
}

static int bps_addr_check(u32 iova, u32 size)
{
	if (!iova || !PAGE_ALIGNED(iova) || iova > U32_MAX - size)
		return -ERANGE;
	return 0;
}

/* An image that the job does not have has no size. */
static int bps_addrs_check(const struct icp_still_mode *mode, const struct icp_bps_addrs *a)
{
	const struct {
		u32 iova, size;
	} map[] = {
		{ a->raw, icp_still_size(mode, ICP_STILL_RAW) },
		{ a->full, icp_still_size(mode, ICP_STILL_NV12) },
		{ a->ds4, icp_still_size(mode, ICP_STILL_DS4) },
		{ a->ds16, icp_still_size(mode, ICP_STILL_DS16) },
		{ a->ds64, icp_still_size(mode, ICP_STILL_DS64) },
		{ a->reg, icp_still_size(mode, ICP_STILL_REG) },
		{ a->fw, ICP_BPS_FW_SIZE },
		{ a->cdm, ICP_BPS_CDM_SIZE },
		{ a->lut, ICP_BPS_LUT_SIZE },
	};
	unsigned int i, j;

	if (!a->work_size || a->work_size > ICP_BPS_WORK_MAX)
		return -ERANGE;
	for (i = 0; i < ARRAY_SIZE(map); i++) {
		if (map[i].size && bps_addr_check(map[i].iova, map[i].size))
			return -ERANGE;
		/* Not for photos: the tests replay large ones at the addresses of small. */
		for (j = 0; mode->blocks && map[i].size && j < i; j++)
			if (map[i].iova < map[j].iova + map[j].size &&
			    map[j].iova < map[i].iova + map[i].size)
				return -EINVAL;
	}
	return 0;
}

static void bps_pack_regs(u32 *r, const struct icp_bps_params *p)
{
	unsigned int i;

	if (p->valid & ICP_BPS_SET_WB) {
		r[BPS_REG_WB] = p->wb.g | (u32)p->wb.b << 16;
		r[BPS_REG_WB + 1] = p->wb.r;
		r[BPS_REG_WB + 2] = 0;
		r[BPS_REG_WB + 3] = 0;
	}
	if (p->valid & ICP_BPS_SET_DEMUX) {
		const struct icp_bps_demux *d = &p->demux;
		u32 even = d->gain_ge | (u32)d->gain_go << 16;
		u32 odd = d->gain_b | (u32)d->gain_r << 16;

		/* words 5 and 6 (CFA selects) are the sensor's: template */
		r[BPS_REG_DEMUX] = 1 | (u32)d->black << 4 | (u32)d->black << 20;
		r[BPS_REG_DEMUX + 1] = even;
		r[BPS_REG_DEMUX + 2] = odd;
		r[BPS_REG_DEMUX + 3] = even;
		r[BPS_REG_DEMUX + 4] = odd;
	}
	if (p->valid & ICP_BPS_SET_DEMOSAIC) {
		const struct icp_bps_demosaic *d = &p->demosaic;

		r[BPS_REG_DEMOSAIC] = d->lambda_g | (u32)d->lambda_rb << 16;
		r[BPS_REG_DEMOSAIC + 1] = (d->edge_weight & 1023) |
					  (u32)d->noise << 16;
	}
	if (p->valid & ICP_BPS_SET_CC) {
		const struct icp_bps_cc *c = &p->cc;

		/* hardware rows are G, B, R and columns too */
		for (i = 0; i < 3; i++) {
			unsigned int col = (i + 1) % 3;

			r[BPS_REG_CC + 2 * i] = (c->matrix[3 + col] & 0xfff) |
				(u32)(c->matrix[6 + col] & 0xfff) << 16;
			r[BPS_REG_CC + 2 * i + 1] = c->matrix[col] & 0xfff;
		}
		r[BPS_REG_CC + 6] = (c->offset[1] & 0x1fff) |
				    (u32)(c->offset[2] & 0x1fff) << 16;
		r[BPS_REG_CC + 7] = c->offset[0] & 0x1fff;
		r[BPS_REG_CC + 8] = c->q_factor;
	}
	if (p->valid & ICP_BPS_SET_CST) {
		const struct icp_bps_cst *c = &p->cst;

		for (i = 0; i < 3; i++) {
			u32 *w = &r[BPS_REG_CST + 4 * i];

			w[0] = (c->m[3 * i] & 0x1fff) |
			       (u32)(c->m[3 * i + 1] & 0x1fff) << 16;
			w[1] = c->m[3 * i + 2] & 0x1fff;
			w[2] = (u32)c->o[i] << 16 | (c->s[i] & 0x7ff);
			w[3] = c->min[i] | (u32)c->max[i] << 16;
		}
	}
	if (p->valid & ICP_BPS_SET_LIN) {
		/* register groups are R, Gb, B, Gr */
		static const u8 order[] = { 0, 2, 3, 1 };

		for (i = 0; i < 16; i++) {
			const u16 *k = p->lin.knee[order[i / 4]];
			unsigned int n = 2 * (i % 4);

			r[BPS_REG_LIN + i] = k[n] | (u32)k[n + 1] << 16;
		}
	}
}

static void bps_pack_luts(u8 *lut, const struct icp_bps_params *p)
{
	unsigned int i, c;

	if (p->valid & ICP_BPS_SET_LIN) {
		u8 *w = lut + bps_dmi[BPS_DMI_LIN].at;

		for (i = 0; i < 9; i++)
			for (c = 0; c < 4; c++, w += 4)
				put_unaligned_le32(p->lin.base[c][i] |
						   (u32)p->lin.slope[c][i] << 14, w);
	}
	if (p->valid & ICP_BPS_SET_GAMMA) {
		const u16 *t[] = { p->gamma.g, p->gamma.b, p->gamma.r };

		for (c = 0; c < ARRAY_SIZE(t); c++) {
			u8 *w = lut + bps_dmi[BPS_DMI_GAMMA + c].at;

			for (i = 0; i < 64; i++, w += 4)
				put_unaligned_le32(t[c][i] |
						   (u32)((t[c][i + 1] - t[c][i]) & 1023) << 10, w);
		}
	}
}

/* @n bytes, @per_word to a word, LSB first at @shift bits each */
static void bps_join(u32 *w, const u8 *v, unsigned int n,
		     unsigned int per_word, unsigned int shift)
{
	unsigned int i;

	for (i = 0; i < n; i++) {
		if (!(i % per_word))
			w[i / per_word] = 0;
		w[i / per_word] |= (u32)v[i] << (shift * (i % per_word));
	}
}

static void bps_pack_regs_more(u32 *r, const struct icp_bps_params *p)
{
	unsigned int i;

	if (p->valid & ICP_BPS_SET_ABF) {
		memset(&r[BPS_REG_ABF], 0, 42 * sizeof(*r));
		for (i = 0; i < ARRAY_SIZE(bps_abf_fields); i++) {
			const struct bps_abf_field *f = &bps_abf_fields[i];
			u32 v = bps_abf_get(&p->abf, f);

			r[BPS_REG_ABF + f->reg] |=
				(v & GENMASK(f->width - 1, 0)) << f->shift;
		}
	}
	if (p->valid & ICP_BPS_SET_BLS) {
		const struct icp_bps_bls *b = &p->bls;

		r[BPS_REG_BLS] = b->threshold[1] | (u32)b->threshold[2] << 16;
		r[BPS_REG_BLS + 1] = b->threshold[0] |
				     (u32)b->threshold[3] << 16;
		r[BPS_REG_BLS + 2] = b->offset;
		r[BPS_REG_BLS + 3] = b->scale;
		r[BPS_REG_PDPC_BLACK] = min_t(u32, b->offset, 4095);
	}
	if (p->valid & ICP_BPS_SET_PDPC) {
		const struct icp_bps_pdpc *d = &p->pdpc;

		r[BPS_REG_PDPC] = d->v1 | (u32)d->v0 << 8 | (u32)d->v8 << 16;
		r[BPS_REG_PDPC + 1] = d->v4 | (u32)d->v5 << 16;
		r[BPS_REG_PDPC_2] = d->v6 | (u32)d->v7 << 16;
		r[BPS_REG_PDPC_2 + 1] = d->v11;
		r[BPS_REG_PDPC_EXP] = d->exp_recip | (u32)d->exp_ratio << 16;
		r[BPS_REG_PDPC_WB] = d->rg;
		r[BPS_REG_PDPC_WB + 1] = d->bg;
		r[BPS_REG_PDPC_WB + 2] = d->gr;
		r[BPS_REG_PDPC_WB + 3] = d->gb;
	}
	if (p->valid & ICP_BPS_SET_GIC) {
		r[BPS_REG_GIC] = p->gic.strength | (u32)p->gic.scale << 16;
		r[BPS_REG_GIC + 1] = p->gic.offset;
		r[BPS_REG_GIC_PNR] = p->gic.pnr;
	}
	if (p->valid & ICP_BPS_SET_GIC_SCALE)
		for (i = 0; i < 4; i++)
			r[BPS_REG_GIC_SCALE + i] = p->gic_scale.pnr_scale[i];
	if (p->valid & ICP_BPS_SET_GIC_RADIUS) {
		const struct icp_bps_gic_radius *g = &p->gic_radius;
		u32 *w = &r[BPS_REG_GIC_RADIUS];

		for (i = 0; i < 6; i++) {
			w[i] = g->gain[i] | (u32)g->anchor[i] << 16;
			w[6 + i] = g->shift[i] | (u32)(g->slope[i] & 0x7ff) << 16;
		}
		w[12] = (g->by & 0x3fff) | (u32)(g->bx & 0x3fff) << 16;
		w[13] = g->r_square_init;
		w[14] = g->r_square_shift | (u32)g->r_square_scale << 8;
	}
	if (p->valid & ICP_BPS_SET_HNR) {
		const struct icp_bps_hnr *h = &p->hnr;

		bps_join(&r[BPS_REG_HNR], h->nr_gain, 33, 4, 8);
		r[BPS_REG_HNR + 9] = h->config[0];
		r[BPS_REG_HNR + 10] = h->config[1];
		bps_join(&r[BPS_REG_HNR + 11], h->cnr_gain, 25, 5, 6);
		for (i = 0; i < 3; i++)
			r[BPS_REG_HNR + 16 + i] = h->config[2 + i];
		r[BPS_REG_HNR + 16] |= (u32)h->smoothing << 28;
		for (i = 0; i < 17; i++)
			r[BPS_REG_HNR_2 + i] = h->config[5 + i];
	}
}

/* A knot in the low bits, its successor (the last one: itself) above */
static void bps_pair_lut(u8 *w, const u8 *v, unsigned int n,
			 unsigned int shift)
{
	unsigned int i;

	for (i = 0; i < n; i++, w += 4)
		put_unaligned_le32(v[i] | (u32)v[min(i + 1, n - 1)] << shift,
				   w);
}

static void bps_pack_luts_more(u8 *lut, const struct icp_bps_params *p)
{
	unsigned int i;

	if (p->valid & ICP_BPS_SET_ABF) {
		const struct icp_bps_abf *a = &p->abf;
		u8 *w = lut + bps_dmi[BPS_DMI_ABF].at;

		/* the noise table goes up twice; a falling step saturates */
		for (i = 0; i < 64; i++, w += 4) {
			u32 delta = min_t(u32, a->noise[i + 1] - a->noise[i],
					  511);
			u32 v = a->noise[i] | delta << 9;

			put_unaligned_le32(v, w);
			put_unaligned_le32(v, lut + bps_dmi[BPS_DMI_ABF + 1].at +
					      4 * i);
		}
		for (i = 0; i < ARRAY_SIZE(a->activity); i++)
			put_unaligned_le32(a->activity[i],
					   lut + bps_dmi[BPS_DMI_ABF + 2].at +
					   4 * i);
		for (i = 0; i < ARRAY_SIZE(a->dark); i++)
			put_unaligned_le32(a->dark[i],
					   lut + bps_dmi[BPS_DMI_ABF + 3].at +
					   4 * i);
	}
	if (p->valid & ICP_BPS_SET_GIC) {
		const u16 *n = p->gic.noise;
		u8 *w = lut + bps_dmi[BPS_DMI_GIC].at;

		for (i = 0; i < 64; i++, w += 4)
			put_unaligned_le32(n[i] |
					   (u32)((n[i + 1] - n[i]) & 0x3fff) << 14, w);
	}
	if (p->valid & ICP_BPS_SET_LSC) {
		u8 *rg = lut + bps_dmi[BPS_DMI_LSC].at;
		u8 *bg = lut + bps_dmi[BPS_DMI_LSC + 1].at;

		/* R | Gr << 13 and B | Gb << 13 */
		for (i = 0; i < 221; i++, rg += 4, bg += 4) {
			put_unaligned_le32(p->lsc.gain[0][i] |
					   (u32)p->lsc.gain[1][i] << 13, rg);
			put_unaligned_le32(p->lsc.gain[3][i] |
					   (u32)p->lsc.gain[2][i] << 13, bg);
		}
	}
	if (p->valid & ICP_BPS_SET_GTM) {
		u8 *w = lut + bps_dmi[BPS_DMI_GTM].at;

		for (i = 0; i < 64; i++, w += 8) {
			u64 v = p->gtm.base[i] |
				(u64)(p->gtm.slope[i] & GENMASK(25, 0)) << 18;

			put_unaligned_le64(v, w);
		}
	}
	if (p->valid & ICP_BPS_SET_HNR) {
		const struct icp_bps_hnr *h = &p->hnr;
		u8 *w = lut + bps_dmi[BPS_DMI_HNR + 1].at;

		bps_pair_lut(lut + bps_dmi[BPS_DMI_HNR].at, h->lnr, 33, 6);
		for (i = 0; i < 17; i++, w += 4) {
			unsigned int next = min(i + 1, 16U);
			u32 gain = h->fnr_gain[i] |
				   (u32)h->fnr_gain[next] << 6;
			u32 clamp = h->fnr_clamp[i] |
				    (u32)h->fnr_clamp[next] << 8;

			put_unaligned_le32(gain << 16 | clamp, w);
		}
		bps_pair_lut(lut + bps_dmi[BPS_DMI_HNR + 2].at, h->fnr_ac, 17, 6);
		bps_pair_lut(lut + bps_dmi[BPS_DMI_HNR + 4].at, h->blend_lnr, 17, 8);
		for (i = 0; i < 17; i++) {
			put_unaligned_le32(h->snr[i],
					   lut + bps_dmi[BPS_DMI_HNR + 3].at +
					   4 * i);
			put_unaligned_le32(h->blend_snr[i],
					   lut + bps_dmi[BPS_DMI_HNR + 5].at +
					   4 * i);
		}
	}
}

static void bps_frame(const struct icp_still_mode *mode, __le32 *f, const struct icp_bps_addrs *a)
{
	const struct icp_still_plane *nv12 = &mode->image[ICP_STILL_NV12];
	const struct icp_still_plane *reg = &mode->image[ICP_STILL_REG];

	/* Four words per port. */
	memset(f, 0, ICP_BPS_FRAME_BYTES);
	f[0] = cpu_to_le32(a->raw);
	if (mode->blocks == ICP_BPS_BLOCKS_RAW) {
		f[4 * BPS_PORT_PLAIN] = cpu_to_le32(a->full);
	} else {
		f[4] = cpu_to_le32(a->full);
		f[5] = cpu_to_le32(a->full + nv12->stride * nv12->rows);
		f[8] = cpu_to_le32(a->ds4);
		f[12] = cpu_to_le32(a->ds16);
		f[16] = cpu_to_le32(a->ds64);
	}
	if (reg->stride) {
		f[4 * BPS_PORT_REG] = cpu_to_le32(a->reg);
		f[4 * BPS_PORT_REG + 1] = cpu_to_le32(a->reg + reg->stride * reg->rows);
	}
	f[40] = cpu_to_le32(a->fw + ICP_BPS_WORK_AT);
	f[41] = cpu_to_le32(a->work_size);
	f[42] = cpu_to_le32(a->fw + ICP_BPS_IQ_AT);
	f[43] = cpu_to_le32(a->fw);			/* striping */
	f[44] = cpu_to_le32(a->fw + ICP_BPS_FRAME_AT + 192);
	f[45] = cpu_to_le32(a->request_id);
	f[46] = cpu_to_le32(a->user_arg);
}

/* The program array of the frame: u32 0, u32 count, 6-word entries. */
static void bps_add_program(__le32 *f, u8 type, u32 iova, u32 bytes)
{
	__le32 *e = &f[50 + 6 * le32_to_cpu(f[49])];

	e[0] = cpu_to_le32(iova);
	e[1] = cpu_to_le32((bytes - 1) << 12);
	e[2] = cpu_to_le32(type);
	le32_add_cpu(&f[49], 1);
}

/* The CDM programs: the registers, then one DMI list per module. */
static void bps_program(__le32 *f, __le32 *cdm, const u32 *regs, u32 on,
			const struct icp_bps_addrs *addrs)
{
	__le32 *first = cdm + ICP_BPS_DMI_AT / 4, *dmi = first, *p = cdm;
	u32 list[ICP_BPS_NUM_DMI];
	unsigned int i, j;
	u32 skip = 0;

	for (i = 0; i < ARRAY_SIZE(bps_reg_blocks); regs += bps_reg_blocks[i++].words) {
		if (!(on & BIT(bps_reg_blocks[i].type)))
			continue;
		*p++ = cpu_to_le32(BPS_CDM_REG_CONT | bps_reg_blocks[i].words);
		*p++ = cpu_to_le32(bps_reg_blocks[i].reg);
		for (j = 0; j < bps_reg_blocks[i].words; j++)
			*p++ = cpu_to_le32(regs[j]);
	}
	for (i = 0; i < ARRAY_SIZE(bps_programs); i++)
		if (!(on & BIT(bps_programs[i].type)))
			skip |= GENMASK(bps_programs[i].first + bps_programs[i].count - 1,
					bps_programs[i].first);
	for (i = 0; i < ICP_BPS_NUM_DMI; i++) {
		list[i] = addrs->cdm + (u32)((dmi - cdm) * sizeof(*dmi));
		if (skip & BIT(i))
			continue;
		*dmi = cpu_to_le32(BPS_CDM_DMI | (dmi != first ? BPS_CDM_DMI_NEXT : 0) |
				   (bps_dmi[i].bytes - 1));
		dmi[1] = cpu_to_le32(addrs->lut + bps_dmi[i].at);
		dmi[2] = cpu_to_le32((u32)bps_dmi[i].sel << 24 | bps_dmi[i].cfg);
		dmi += 3;
	}
	bps_add_program(f, BPS_PROGRAM_GENERIC, addrs->cdm, (p - cdm) * sizeof(*p));
	for (i = 0; i < ARRAY_SIZE(bps_programs); i++)
		if (on & BIT(bps_programs[i].type))
			bps_add_program(f, bps_programs[i].type, list[bps_programs[i].first],
					12 * bps_programs[i].count);
}

/* Writes nothing on error. */
int icp_bps_build(const struct icp_still_mode *mode,
		  const struct icp_bps_template *tmpl,
		  const struct icp_bps_params *params,
		  const struct icp_bps_addrs *addrs,
		  const struct icp_bps_buffers *out)
{
	u32 regs[ICP_BPS_REG_WORDS], valid, off;
	u8 *fw, *lut;
	__le32 *cdm;
	unsigned int i, at;
	int ret;

	if (!mode || !tmpl || !params || !addrs || !out || !out->fw || !out->cdm ||
	    !out->lut)
		return -EINVAL;
	ret = icp_bps_params_check(params);
	if (ret)
		return ret;
	ret = bps_addrs_check(mode, addrs);
	if (ret)
		return ret;
	if ((params->off & ICP_BPS_SET_HNR && bps_hnr(mode)) ||
	    !icp_bps_template_fits(mode, tmpl, params->off))
		return -EINVAL;
	/* The IQ words of modules that a merged picture does not see stay the template's. */
	off = mode->merged ? 0 : params->off;
	valid = mode->merged ? 0 : params->valid & ~off;
	/* Nor do the two halves see each other's. */
	if (mode->blocks)
		valid &= mode->blocks == ICP_BPS_BLOCKS_RAW ? ~ICP_BPS_SET_PICTURE :
							      ICP_BPS_SET_PICTURE;

	fw = out->fw;
	cdm = out->cdm;
	lut = out->lut;

	memcpy(fw, tmpl->striping, ICP_BPS_STRIPE_BYTES);
	memcpy(fw + ICP_BPS_STRIPE_BYTES, tmpl + 1, mode->bps_more);
	bps_frame(mode, (__le32 *)(fw + ICP_BPS_FRAME_AT), addrs);
	memcpy(fw + ICP_BPS_IQ_AT, tmpl->iq, ICP_BPS_IQ_BYTES);
	if (valid & ICP_BPS_SET_DEMOSAIC) {
		const struct icp_bps_demosaic *d = &params->demosaic;
		const u32 iq[] = { 1, 0, d->dir_g, d->dir_rb, d->clamp_g,
				   d->clamp_rb };

		for (i = 0; i < ARRAY_SIZE(iq); i++)
			put_unaligned_le32(iq[i], fw + ICP_BPS_IQ_AT +
						  BPS_IQ_DEMOSAIC + 4 * i);
	}

	if (valid & ICP_BPS_SET_PDPC) {
		put_unaligned_le32(params->pdpc.cross,
				   fw + ICP_BPS_IQ_AT + BPS_IQ_PDPC_CROSS);
		put_unaligned_le32(params->pdpc.v9, fw + ICP_BPS_IQ_AT + BPS_IQ_PDPC_V9);
	}
	/*
	 * Off in stock photos of the front camera (linearization) and the macro
	 * camera (both), and so in their templates.
	 */
	if ((valid | off) & ICP_BPS_SET_LIN)
		put_unaligned_le32(!!(valid & ICP_BPS_SET_LIN), fw + ICP_BPS_IQ_AT + BPS_IQ_LIN);
	if ((valid | off) & ICP_BPS_SET_GTM)
		put_unaligned_le32(!!(valid & ICP_BPS_SET_GTM), fw + ICP_BPS_IQ_AT + BPS_IQ_GTM);

	for (i = 0; i < ICP_BPS_REG_WORDS; i++)
		regs[i] = le32_to_cpu(tmpl->regs[i]);
	bps_pack_regs(regs, params);
	bps_pack_regs_more(regs, params);
	memset(cdm, 0, ICP_BPS_CDM_SIZE);
	bps_program((__le32 *)(fw + ICP_BPS_FRAME_AT), cdm, regs,
		    bps_modules_on(mode, fw + ICP_BPS_IQ_AT), addrs);

	memset(lut, 0, ICP_BPS_LUT_SIZE);
	for (i = 0, at = 0; i < ICP_BPS_NUM_DMI; i++) {
		memcpy(lut + bps_dmi[i].at, tmpl->lut + at, bps_dmi[i].bytes);
		at += bps_dmi[i].bytes;
	}
	bps_pack_luts(lut, params);
	bps_pack_luts_more(lut, params);
	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-bps-job-test.c"
#endif
