/* SPDX-License-Identifier: ((GPL-2.0+ WITH Linux-syscall-note) OR MIT) */
/*
 * MediaTek MT6797 ISP pass 1 parameters and statistics
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __UAPI_MT6797_ISP_CONFIG_H
#define __UAPI_MT6797_ISP_CONFIG_H

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>

/*
 * Pass-1 parameter blocks. Their register words and table contents come from
 * the stock tuning image or a stock register capture; none are inferred by
 * the driver.
 */
#define MT6797_ISP_BPC_TABLE_MAX_SIZE	65536
#define MT6797_ISP_LSC_TABLE_MAX_SIZE	65536
#define MT6797_ISP_PARAMS_MAX_DATA_SIZE	135168

/**
 * enum mt6797_isp_block_type - pass-1 parameter block types
 *
 * @MT6797_ISP_BLK_RMG: HDR gain, 2 words at CAM_A 0x5a0
 * @MT6797_ISP_BLK_RMM: HDR merge, 9 words at CAM_A 0x5c0
 * @MT6797_ISP_BLK_OBC: optical black, 8 words at CAM_A 0x5f0
 * @MT6797_ISP_BLK_BNR: BPC/NR1/PDC, 30 words at CAM_A 0x620, with an
 *	optional BPCI table at the end of the block
 * @MT6797_ISP_BLK_LSC: lens shading, 8 words at CAM_A 0x6a0 and an LSCI table
 * @MT6797_ISP_BLK_RPG: white balance pre-gain, 6 words at CAM_A 0x6c0
 * @MT6797_ISP_BLK_AWB: AWB statistics, 37 words at CAM_A 0x920, see
 *	%MT6797_ISP_AWB_WIN_NUM
 * @MT6797_ISP_BLK_AE: AE and histogram statistics, 32 words at CAM_A 0x9c0,
 *	see %MT6797_ISP_AE_STAT_EN
 * @MT6797_ISP_BLK_DBS: dynamic black level, 6 words at CAM_A 0xb40
 * @MT6797_ISP_BLK_NUM: number of block types
 *
 * Blocks not present in a parameter buffer retain their state. A block with
 * %V4L2_ISP_PARAMS_FL_BLOCK_DISABLE must contain only its header. The stock
 * command-queue register lists exclude BNR 0x658 and 0x65c, and DBS 0xb58;
 * those registers are not programmed.
 */
enum mt6797_isp_block_type {
	MT6797_ISP_BLK_RMG,
	MT6797_ISP_BLK_RMM,
	MT6797_ISP_BLK_OBC,
	MT6797_ISP_BLK_BNR,
	MT6797_ISP_BLK_LSC,
	MT6797_ISP_BLK_RPG,
	MT6797_ISP_BLK_AWB,
	MT6797_ISP_BLK_AE,
	MT6797_ISP_BLK_DBS,
	MT6797_ISP_BLK_NUM,
};

/**
 * struct mt6797_isp_params_block - a fixed-size pass-1 parameter block
 *
 * @header: common v4l2-isp header; @header.type is an
 *	&enum mt6797_isp_block_type
 * @regs: register words in the order documented by the block type
 */
struct mt6797_isp_params_block {
	struct v4l2_isp_params_block_header header;
	__u32 regs[];
};

/* Fixed blocks are padded to an 8-byte boundary. */
#define MT6797_ISP_PARAMS_BLOCK_SIZE(words) \
	(sizeof(struct v4l2_isp_params_block_header) + \
	 ((((words) * 4) + 7) & ~7))

/**
 * struct mt6797_isp_bnr_block - BNR parameters and optional BPCI data
 *
 * @header: common v4l2-isp header
 * @regs: 12 BPC, 2 NR1 and 16 PDC register words, in that order
 * @bpci_size: number of BPCI bytes after this structure, 16-bit units in the
 *	stock table format; zero retains the current table and must not be used
 *	to install BPCI for the first time
 * @reserved: must be zero
 * @bpci: BPCI table, padded to an 8-byte block boundary
 */
struct mt6797_isp_bnr_block {
	struct v4l2_isp_params_block_header header;
	__u32 regs[30];
	__u32 bpci_size;
	__u32 reserved;
	__u8 bpci[];
};

#define MT6797_ISP_BNR_BLOCK_SIZE(bpci_size) \
	(sizeof(struct mt6797_isp_bnr_block) + (((bpci_size) + 7) & ~7))

/**
 * struct mt6797_isp_lsc_block - LSC parameters and LSCI table
 *
 * @header: common v4l2-isp header
 * @regs: LSC_CTL1 through LSC_GAIN_TH (0x6a0 through 0x6bc)
 * @xnum: stock LSC horizontal grid dimension, 1 to 31
 * @ynum: stock LSC vertical grid dimension, 1 to 31
 * @table: stock LSCI bytes; (xnum + 1) * 64 bytes per row, ynum + 1 rows
 *
 * The DMA stride is (xnum + 1) * 64 bytes and the table occupies exactly
 * (xnum + 1) * 64 * (ynum + 1) bytes.
 */
struct mt6797_isp_lsc_block {
	struct v4l2_isp_params_block_header header;
	__u32 regs[8];
	__u32 xnum;
	__u32 ynum;
	__u8 table[];
};

#define MT6797_ISP_LSC_TABLE_SIZE(xnum, ynum) \
	(((xnum) + 1) * 64 * ((ynum) + 1))
#define MT6797_ISP_LSC_BLOCK_SIZE(xnum, ynum) \
	(sizeof(struct mt6797_isp_lsc_block) + \
	 MT6797_ISP_LSC_TABLE_SIZE(xnum, ynum))

/* AE/AWB statistics window grid. */
#define MT6797_ISP_AAO_WIN_X		120
#define MT6797_ISP_AAO_WIN_Y		90

#define MT6797_ISP_AE_HIST_NUM		4
#define MT6797_ISP_AE_HIST_BINS		128

/*
 * Words of the AWB block that place the windows. WIN_NUM has to be
 * MT6797_ISP_AWB_WIN_NUM_VAL. The others hold x in bits 15:0 and y in bits
 * 31:16: the windows have to be at least 2 x 2 pixels, lie in the frame and not
 * overlap, with a pitch of at least 4 pixels in x.
 */
#define MT6797_ISP_AWB_WIN_ORG		0
#define MT6797_ISP_AWB_WIN_SIZE		1
#define MT6797_ISP_AWB_WIN_PIT		2
#define MT6797_ISP_AWB_WIN_NUM		3
#define MT6797_ISP_AWB_WIN_NUM_VAL \
	(MT6797_ISP_AAO_WIN_X | MT6797_ISP_AAO_WIN_Y << 16)

/*
 * Words of the AE block that select what &struct mt6797_isp_aao holds: the four
 * pixel histograms, not the window histograms, and all outputs per window. They
 * have to be the values given here.
 *
 * Word 20 configures the pixel histograms: the mode of histogram n in bits
 * 4n+1:4n and its source in bits 4n+18:4n+16, which is 0 for red, 1 for green,
 * 2 for blue, 3 for all three or 4 for the luminance. Words 21 + 2n and 22 + 2n
 * hold the rows, in units of 2 lines, and the columns, in units of 4 pixels, of
 * its area: the first in bits 15:0, the last in bits 31:16.
 */
#define MT6797_ISP_AE_PIX_HST_CTL	19
#define MT6797_ISP_AE_PIX_HST_CTL_VAL	0xf
#define MT6797_ISP_AE_HST_SEL		29
#define MT6797_ISP_AE_HST_SEL_VAL	0
#define MT6797_ISP_AE_STAT_EN		30
#define MT6797_ISP_AE_STAT_EN_VAL	0x7

/* Flicker statistics windows (3 x 3) and the most lines a window covers. */
#define MT6797_ISP_FLK_WIN_X		3
#define MT6797_ISP_FLK_WIN_Y		3
#define MT6797_ISP_FLK_MAX_LINES	638

/**
 * struct mt6797_isp_awb_win - AWB statistics of one window
 *
 * @r: mean of the window's red pixels, 8 bits
 * @g: mean of the window's green pixels, 8 bits
 * @b: mean of the window's blue pixels, 8 bits
 * @flags: bits 3:0: light source box 0 to 7 the window's colour falls in;
 *	0xc to 0xe mark windows without enough valid pixels (not decoded
 *	further). Bits 7:4 are not documented.
 *
 * Pixels outside the low and high thresholds (1 and 254 at 8 bits) do not
 * count.
 */
struct mt6797_isp_awb_win {
	__u8 r;
	__u8 g;
	__u8 b;
	__u8 flags;
};

/**
 * struct mt6797_isp_aao_row - AE/AWB statistics of one row of windows
 *
 * @awb: the AWB means of each window
 * @y: the AE luminance of each window, 8 bits
 * @y_lsb: the 4 low bits of a 12-bit luminance, two windows per byte: window
 *	2i in bits 3:0, window 2i + 1 in bits 7:4. The ISP rounds @y to the
 *	nearest, so the 12-bit value is y * 16 + nibble, minus 16 when the
 *	nibble is 8 or more. The AWB means work the same way.
 * @overexposed: count of overexposed samples per window. The AE block takes one
 *	sample from every 4 x 2 pixels.
 * @awb_lsb: the 4 low bits of 12-bit AWB means: red in bits 3:0 and green in
 *	bits 7:4 of the first byte, blue in bits 3:0 of the second
 */
struct mt6797_isp_aao_row {
	struct mt6797_isp_awb_win awb[MT6797_ISP_AAO_WIN_X];
	__u8 y[MT6797_ISP_AAO_WIN_X];
	__u8 y_lsb[MT6797_ISP_AAO_WIN_X / 2];
	__u8 overexposed[MT6797_ISP_AAO_WIN_X];
	__u8 awb_lsb[MT6797_ISP_AAO_WIN_X][2];
};

/**
 * struct mt6797_isp_aao - the AAO DMA output
 *
 * @rows: the window rows, top first
 * @hist: four 128-bin AE histograms, each bin a 24-bit little-endian count of
 *	AE samples
 *
 * The AE block sets the source, the bins and the area of each histogram. The
 * driver's defaults cover the whole frame and all sample values.
 *
 * Histogram 0 has three groups of 40 bins, for red, green and blue. With mode
 * m, a bin is 4 << m wide in 10-bit samples, and samples beyond the last bin
 * are not counted. The default is mode 3.
 *
 * Histograms 1 to 3 count one source in 128 bins, over all values in modes 0
 * and 1, over the lower half in mode 2 and the upper half in mode 3. The
 * default is the luminance in mode 0.
 */
struct mt6797_isp_aao {
	struct mt6797_isp_aao_row rows[MT6797_ISP_AAO_WIN_Y];
	__u8 hist[MT6797_ISP_AE_HIST_NUM][MT6797_ISP_AE_HIST_BINS][3];
};

/* The statistics a buffer holds. */
#define MT6797_ISP_STATS_AAO		(1U << 0)
#define MT6797_ISP_STATS_FLKO		(1U << 1)
#define MT6797_ISP_STATS_LCSO		(1U << 2)

/* The local contrast grid, in cells. */
#define MT6797_ISP_LCS_GRID_W		64
#define MT6797_ISP_LCS_GRID_H		48

/**
 * struct mt6797_isp_stats_buffer - V4L2_META_FMT_MT6797_ISP_STATS
 *
 * @flags: MT6797_ISP_STATS_* bits of the parts the hardware wrote for this
 *	frame; a part whose bit is clear holds stale data
 * @awb_x: left edge of the first AE/AWB window, in pixels of the input
 * @awb_y: top edge of the first AE/AWB window
 * @awb_w: width of an AE/AWB window
 * @awb_h: height of an AE/AWB window
 * @flk_x: left edge of the first flicker window
 * @flk_y: top edge of the first flicker window
 * @flk_w: width of a flicker window
 * @flk_h: height of a flicker window, which is also the number of row sums
 *	per window in @flko
 * @reserved: not written by the driver
 * @aao: the AE/AWB statistics
 * @pad: unused
 * @flko: per line and window, the 16-bit sum of the window's pixels on that
 *	line, in raster order: line l of the window in row r and column c of
 *	the 3 x 3 grid is flko[(r * flk_h + l) * 3 + c]. Only the first
 *	9 * @flk_h entries are written.
 * @pad2: unused
 * @lcs: the whole frame's luminance, reduced to 64 x 48 cells of 8 bits, for
 *	the local contrast block of pass 2
 *
 * The window geometry follows the input frame size.
 */
struct mt6797_isp_stats_buffer {
	__u32 flags;
	__u16 awb_x;
	__u16 awb_y;
	__u16 awb_w;
	__u16 awb_h;
	__u16 flk_x;
	__u16 flk_y;
	__u16 flk_w;
	__u16 flk_h;
	__u8 reserved[236];
	struct mt6797_isp_aao aao;
	__u8 pad[104];
	__u16 flko[MT6797_ISP_FLK_WIN_X * MT6797_ISP_FLK_WIN_Y *
		   MT6797_ISP_FLK_MAX_LINES];
	__u8 pad2[4];
	__u8 lcs[MT6797_ISP_LCS_GRID_H][MT6797_ISP_LCS_GRID_W];
};

#endif /* __UAPI_MT6797_ISP_CONFIG_H */
