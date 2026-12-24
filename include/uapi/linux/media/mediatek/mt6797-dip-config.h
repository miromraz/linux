/* SPDX-License-Identifier: ((GPL-2.0+ WITH Linux-syscall-note) OR MIT) */
/*
 * MediaTek MT6797 DIP (ISP pass 2) parameters
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __UAPI_MT6797_DIP_CONFIG_H
#define __UAPI_MT6797_DIP_CONFIG_H

#include <linux/types.h>
#include <linux/media/v4l2-isp.h>

/**
 * enum mt6797_dip_block_type - DIP parameter block types
 *
 * @MT6797_DIP_BLK_OBC2: optical black, 0x1e40, 8 words
 * @MT6797_DIP_BLK_DBS2: dynamic black level, 0x1e20, 7 words
 * @MT6797_DIP_BLK_BNR2: defect pixel and Bayer noise reduction, 0x1e70,
 *	32 words
 * @MT6797_DIP_BLK_RMG2: HDR gains, 0x1ef0, 2 words
 * @MT6797_DIP_BLK_RMM2: HDR merge, 0x1f10, 9 words
 * @MT6797_DIP_BLK_PGN: white balance gains, 0x720, 6 words
 * @MT6797_DIP_BLK_SL2: radial lens shading, 0x740, 10 words
 * @MT6797_DIP_BLK_UDM: demosaic, 0x780, 19 words
 * @MT6797_DIP_BLK_G2G: colour correction matrix, 0x7f0, 8 words
 * @MT6797_DIP_BLK_GGM: gamma, 0x1000, 289 words: the 288 LUT words, then
 *	the control word at 0x1480
 * @MT6797_DIP_BLK_G2C: RGB to YUV and colour shading, 0x840, 13 words
 * @MT6797_DIP_BLK_NBC: noise reduction (ANR), 0x4000, 292 words: the
 *	256-word table, then the control registers from 0x4400
 * @MT6797_DIP_BLK_ANR2: second noise reduction stage, 0xd30, 30 words
 * @MT6797_DIP_BLK_CCR: chroma suppression, 0xdb0, 9 words
 * @MT6797_DIP_BLK_BOK: bokeh, 0xde0, 3 words
 * @MT6797_DIP_BLK_PCA: hue and saturation (PCA), 0x1800, 391 words: the
 *	table, then the control registers from 0x1e00
 * @MT6797_DIP_BLK_SEEE: edge enhancement and effects, 0x990, 27 words
 * @MT6797_DIP_BLK_LCE: local contrast, see &struct mt6797_dip_lce_block
 * @MT6797_DIP_BLK_NR3D: temporal noise reduction, 0xa48, 31 words
 * @MT6797_DIP_BLK_NUM: number of block types
 *
 * Each block but LCE carries the 32-bit register words of one DIP processing block
 * in register order, from the block's first register, in a
 * &struct mt6797_dip_params_block. The offsets are from the DIP base
 * address; the register ranges are those the DIP command queue loads for
 * the block, and their contents those of the stock camera's tuning data.
 *
 * A block sent with %V4L2_ISP_PARAMS_FL_BLOCK_ENABLE, or with no flag,
 * writes its registers and turns the block on. A block sent with
 * %V4L2_ISP_PARAMS_FL_BLOCK_DISABLE turns it off and may carry only the
 * header. Blocks a buffer does not carry keep their state. Every block
 * starts off, except UDM, G2G, GGM and G2C: these are always on, start with a
 * neutral setting and return to it when they are disabled.
 *
 * NR3D mixes each frame with the one before. It only runs for a frame that
 * goes to the img2o node; the driver keeps the last frame. A disabled block, a
 * failed frame or a new stream starts afresh.
 *
 * ANR2, CCR and BOK make up the NBC2 stage, which runs as soon as one of
 * them is on.
 */
enum mt6797_dip_block_type {
	MT6797_DIP_BLK_OBC2,
	MT6797_DIP_BLK_DBS2,
	MT6797_DIP_BLK_BNR2,
	MT6797_DIP_BLK_RMG2,
	MT6797_DIP_BLK_RMM2,
	MT6797_DIP_BLK_PGN,
	MT6797_DIP_BLK_SL2,
	MT6797_DIP_BLK_UDM,
	MT6797_DIP_BLK_G2G,
	MT6797_DIP_BLK_GGM,
	MT6797_DIP_BLK_G2C,
	MT6797_DIP_BLK_NBC,
	MT6797_DIP_BLK_ANR2,
	MT6797_DIP_BLK_CCR,
	MT6797_DIP_BLK_BOK,
	MT6797_DIP_BLK_PCA,
	MT6797_DIP_BLK_SEEE,
	MT6797_DIP_BLK_LCE,
	MT6797_DIP_BLK_NR3D,
	MT6797_DIP_BLK_NUM,
};

/**
 * struct mt6797_dip_params_block - one DIP parameter block
 *
 * @header: the block header; @header.type is an
 *	&enum mt6797_dip_block_type and @header.size is
 *	MT6797_DIP_BLK_SIZE() of the block's word count
 * @regs: the register words
 */
struct mt6797_dip_params_block {
	struct v4l2_isp_params_block_header header;
	__u32 regs[];
};

/* The luminance grid of LCE, in cells. */
#define MT6797_DIP_LCE_GRID_W		64
#define MT6797_DIP_LCE_GRID_H		48

/**
 * struct mt6797_dip_lce_block - local contrast parameters
 *
 * @header: the block header, with @header.type %MT6797_DIP_BLK_LCE
 * @con: the control word at 0xec8, from the tuning data and the histogram
 * @x: first column of the DIP's input in the picture @grid covers
 * @y: first row of the DIP's input in that picture
 * @width: width of that picture
 * @height: height of that picture
 * @reserved: must be 0
 * @grid: mean luminance of each cell, as pass 1 measures it: the lcs member of
 *	&struct mt6797_isp_stats_buffer
 *
 * The picture is in pixels of the DIP's input and has to contain all of it:
 * when pass 1 crops, the grid covers more than the input.
 */
struct mt6797_dip_lce_block {
	struct v4l2_isp_params_block_header header;
	__u32 con;
	__u16 x;
	__u16 y;
	__u16 width;
	__u16 height;
	__u32 reserved;
	__u8 grid[MT6797_DIP_LCE_GRID_H][MT6797_DIP_LCE_GRID_W];
};

/*
 * Size of a block of @words register words: the header and the words,
 * rounded up to 8 bytes (blocks with an odd word count end in a padding
 * word).
 */
#define MT6797_DIP_BLK_SIZE(words) \
	(sizeof(struct v4l2_isp_params_block_header) + \
	 ((((words) * 4) + 7) & ~7))

/* Room for every block once, in a &struct v4l2_isp_params_buffer. */
#define MT6797_DIP_PARAMS_MAX_SIZE	8704

#endif /* __UAPI_MT6797_DIP_CONFIG_H */
