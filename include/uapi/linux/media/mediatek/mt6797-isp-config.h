/* SPDX-License-Identifier: ((GPL-2.0+ WITH Linux-syscall-note) OR MIT) */
/*
 * MediaTek MT6797 ISP pass 1 statistics
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __UAPI_MT6797_ISP_CONFIG_H
#define __UAPI_MT6797_ISP_CONFIG_H

#include <linux/types.h>

/* AE/AWB statistics window grid. */
#define MT6797_ISP_AAO_WIN_X		120
#define MT6797_ISP_AAO_WIN_Y		90

#define MT6797_ISP_AE_HIST_NUM		4
#define MT6797_ISP_AE_HIST_BINS		128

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
 *	2i in bits 3:0, window 2i + 1 in bits 7:4. The 12-bit value is
 *	y << 4 | nibble.
 * @overexposed: count of overexposed pixels per window
 * @tsf: temperature shading statistics, 2 bytes per window; the encoding
 *	is not known yet
 *
 * This is the layout of one AAO line as the hardware writes it with the
 * AE HDR, overexposure count and TSF outputs on.
 */
struct mt6797_isp_aao_row {
	struct mt6797_isp_awb_win awb[MT6797_ISP_AAO_WIN_X];
	__u8 y[MT6797_ISP_AAO_WIN_X];
	__u8 y_lsb[MT6797_ISP_AAO_WIN_X / 2];
	__u8 overexposed[MT6797_ISP_AAO_WIN_X];
	__u8 tsf[MT6797_ISP_AAO_WIN_X][2];
};

/**
 * struct mt6797_isp_aao - the AAO DMA output
 *
 * @rows: the window rows, top first
 * @hist: four 128-bin AE histograms, each bin a 24-bit little-endian count
 */
struct mt6797_isp_aao {
	struct mt6797_isp_aao_row rows[MT6797_ISP_AAO_WIN_Y];
	__u8 hist[MT6797_ISP_AE_HIST_NUM][MT6797_ISP_AE_HIST_BINS][3];
};

/* The statistics a buffer holds. */
#define MT6797_ISP_STATS_AAO		(1U << 0)
#define MT6797_ISP_STATS_FLKO		(1U << 1)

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
 * @flko: per window and line, the 16-bit sum of the window's pixels on that
 *	line; window w (row-major over the 3 x 3 grid) starts at
 *	flko[w * flk_h]. Only the first 9 * @flk_h entries are written.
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
};

#endif /* __UAPI_MT6797_ISP_CONFIG_H */
