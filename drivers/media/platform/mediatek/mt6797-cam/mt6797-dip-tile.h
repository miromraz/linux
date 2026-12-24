/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6797 DIP tile (TDR) table generator
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __MT6797_DIP_TILE_H
#define __MT6797_DIP_TILE_H

#include <linux/types.h>
#include <linux/media/mediatek/mt6797-dip-config.h>

/**
 * struct mt6797_dip_tile_cfg - what the tile table of a frame depends on
 * @width: input width
 * @height: input height
 * @out_width: output width
 * @out_height: output height
 * @pixel_id: colour of the first input pixel, as in the FMT_SEL register
 * @scale: CRZ scales the frame and IMG2O writes it, otherwise IMG3O writes it
 *	at the input size
 * @crz_hori_algo: CRZ horizontal algorithm
 * @crz_vert_algo: CRZ vertical algorithm
 * @crz_hori_step: CRZ horizontal coefficient step
 * @dbs2_en: DBS2 is on
 * @obc2_en: OBC2 is on
 * @rmg2_en: RMG2 is on
 * @bnr2_en: BNR2 is on
 * @rmm2_en: RMM2 is on
 * @pgn_en: PGN is on
 * @sl2_en: SL2 is on
 * @nbc_en: NBC is on
 * @nbc2_en: NBC2 is on
 * @pca_en: PCA is on
 * @seee_en: SEEE is on
 * @rmg2_hdr: RMG2 runs in one of its HDR modes
 * @sl2_hrz_comp: horizontal step of SL2 and of its copies
 * @sl2_vrz_comp: vertical step of SL2 and of its copies
 * @udm_bypass: UDM does not interpolate
 * @g2c_shade_en: G2C colour shading is on
 * @g2c_shade_xmid: G2C colour shading centre column
 * @g2c_shade_ymid: G2C colour shading centre row
 * @g2c_shade_var: G2C colour shading step
 * @nbc_filter: NBC filters luma or chroma
 * @nbc_scale_mode: NBC scale mode
 * @nbc2_filter: NBC2 filters luma or chroma
 * @nbc2_scale_mode: NBC2 scale mode
 * @nbc2_mode: NBC2 mode bit
 * @nbc2_bok: NBC2 runs in bokeh mode
 * @seee_edge: SEEE edge mode
 * @pca_filter: PCA runs one of its two filters, CFC and CNV
 * @nr3d_en: NR3D is on: VIPI reads the last frame's reference and IMG3O writes
 *	the next one, both at the input size. Only with @scale.
 * @lce_en: LCE and its input LCEI are on
 * @lce_x: first input column in the picture the luminance grid covers
 * @lce_y: first input row in that picture
 * @lce_width: width of that picture
 * @lce_height: height of that picture
 */
struct mt6797_dip_tile_cfg {
	u32 width;
	u32 height;
	u32 out_width;
	u32 out_height;
	u32 pixel_id;

	bool scale;
	u32 crz_hori_algo;
	u32 crz_vert_algo;
	u32 crz_hori_step;

	bool dbs2_en;
	bool obc2_en;
	bool rmg2_en;
	bool bnr2_en;
	bool rmm2_en;
	bool pgn_en;
	bool sl2_en;
	bool nbc_en;
	bool nbc2_en;
	bool pca_en;
	bool seee_en;

	bool rmg2_hdr;
	u32 sl2_hrz_comp;
	u32 sl2_vrz_comp;
	bool udm_bypass;
	bool g2c_shade_en;
	u32 g2c_shade_xmid;
	u32 g2c_shade_ymid;
	u32 g2c_shade_var;
	bool nbc_filter;
	u32 nbc_scale_mode;
	bool nbc2_filter;
	u32 nbc2_scale_mode;
	bool nbc2_mode;
	bool nbc2_bok;
	u32 seee_edge;
	bool pca_filter;

	bool nr3d_en;

	bool lce_en;
	u32 lce_x;
	u32 lce_y;
	u32 lce_width;
	u32 lce_height;
};

/* Grid cells per pixel, 15 bits of fraction, for @size pixels */
static inline u32 mt6797_dip_lce_zoom(u32 grid, u32 size)
{
	return ((grid - 1) << 15) / (size - 1);
}

/* Width of the DIP line buffers */
#define MT6797_DIP_TILE_MAX_WIDTH	768

/**
 * struct mt6797_dip_tile_info - where one tile sits in the input
 * @in_xs: first input column
 * @in_xe: last input column
 * @in_ys: first input row
 * @in_ye: last input row
 * @word: index of the tile's first word in the table
 */
struct mt6797_dip_tile_info {
	u16 in_xs, in_xe, in_ys, in_ye;
	u32 word;
};

int mt6797_dip_tile_build(const struct mt6797_dip_tile_cfg *cfg, u32 *words,
			  unsigned int max_words, struct mt6797_dip_tile_info *tiles,
			  unsigned int max_tiles, unsigned int *nwords,
			  unsigned int *ntiles);

#endif /* __MT6797_DIP_TILE_H */
