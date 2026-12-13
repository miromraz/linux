/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6797 DIP tile (TDR) table generator
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __MT6797_DIP_TILE_H
#define __MT6797_DIP_TILE_H

#include <linux/types.h>

/*
 * Frame description the tile generator works from. The layout and the field
 * names are those of the MT6797 camera HAL's tile configuration (0x480
 * bytes, one 32-bit field per value), so that a configuration can be checked
 * field by field against the HAL's own tile calculator. Fields are named
 * <block>_<value>; the DIP driver fills them from the frame formats and the
 * DIP register image the way the HAL does.
 */
struct mt6797_dip_tile_cfg {
	s32 top_pixel_id;
	s32 top_cam_in_fmt;
	s32 top_ctl_extension_en;
	s32 top_fg_mode;
	s32 top_ufdi_fmt;
	s32 top_vipi_fmt;
	s32 top_img3o_fmt;
	s32 top_img2o_fmt;
	s32 top_pak2_fmt;
	s32 top_imgi_en;
	s32 top_imgbi_en;
	s32 top_imgci_en;
	s32 top_ufdi_en;
	s32 top_unp_en;
	s32 top_ufd_en;
	s32 rsvd_03c;
	s32 rsvd_040;
	s32 top_lsc2_en;
	s32 top_rcp2_en;
	s32 top_pak2_en;
	s32 top_c24_en;
	s32 top_sl2_en;
	s32 top_udm_en;
	s32 top_vipi_en;
	s32 top_vip2i_en;
	s32 top_vip3i_en;
	s32 top_mfb_en;
	s32 top_mfbw_en;
	s32 top_mfbo_en;
	s32 top_g2c_en;
	s32 top_c42_en;
	s32 top_sl2b_en;
	s32 top_nbc_en;
	s32 top_dmgi_en;
	s32 top_depi_en;
	s32 top_nbc2_en;
	s32 top_srz1_en;
	s32 top_mix1_en;
	s32 top_srz2_en;
	s32 top_mix2_en;
	s32 top_sl2c_en;
	s32 top_sl2d_en;
	s32 top_sl2e_en;
	s32 top_seee_en;
	s32 top_lcei_en;
	s32 top_lce_en;
	s32 top_mix3_en;
	s32 top_crz_en;
	s32 top_img2o_en;
	s32 top_img2bo_en;
	s32 top_fe_en;
	s32 top_feo_en;
	s32 top_c02_en;
	s32 top_c02b_en;
	s32 top_nr3d_en;
	s32 top_crsp_en;
	s32 top_img3o_en;
	s32 top_img3bo_en;
	s32 top_img3co_en;
	s32 top_c24b_en;
	s32 top_mdp_crop_en;
	s32 top_plnr1_en;
	s32 top_plnr2_en;
	s32 top_plnw1_en;
	s32 top_plnw2_en;
	s32 top_dbs2_en;
	s32 top_obc2_en;
	s32 top_rmm2_en;
	s32 top_rmg2_en;
	s32 top_gdr1_en;
	s32 top_gdr2_en;
	s32 top_bnr2_en;
	s32 top_fm_en;
	s32 top_srz3_en;
	s32 top_srz4_en;
	s32 top_interlace_mode;
	s32 top_pgn_sel;
	s32 top_g2g_sel;
	s32 top_g2c_sel;
	s32 top_srz1_sel;
	s32 top_mix1_sel;
	s32 top_crz_sel;
	s32 top_nr3d_sel;
	s32 top_fe_sel;
	s32 top_mdp_sel;
	s32 top_pca_en;
	s32 top_pgn_en;
	s32 top_g2g_en;
	s32 top_ggm_en;
	s32 top_nbcw_sel;
	s32 top_nbc_sel;
	s32 top_rcp2_sel;
	s32 top_mfbo_sel;
	s32 sw_log_en;
	s32 sw_src_width;
	s32 sw_src_height;
	s32 sw_tpipe_irq_mode;
	s32 sw_tpipe_width;
	s32 sw_tpipe_height;
	s32 sw_tpipe_sel_mode;
	s32 imgi_imgi_v_flip_en;
	s32 imgi_imgi_stride;
	s32 imgbi_imgbi_v_flip_en;
	s32 imgbi_imgbi_stride;
	s32 imgci_imgci_v_flip_en;
	s32 imgci_imgci_stride;
	s32 ufdi_ufdi_v_flip_en;
	s32 ufdi_ufdi_xsize;
	s32 ufdi_ufdi_ysize;
	s32 ufdi_ufdi_stride;
	s32 bnr_bpc_en;
	s32 bnr_bpc_tbl_en;
	s32 rmg_rmg_ihdr_en;
	s32 rmg_rmg_zhdr_en;
	s32 lsc2_sdblk_width;
	s32 lsc2_sdblk_xnum;
	s32 lsc2_sdblk_last_width;
	s32 lsc2_sdblk_height;
	s32 lsc2_sdblk_ynum;
	s32 lsc2_sdblk_last_height;
	s32 sl2_sl2_hrz_comp;
	s32 sl2_sl2_vrz_comp;
	s32 udm_bayer_bypass;
	s32 vipi_vipi_v_flip_en;
	s32 vipi_vipi_xsize;
	s32 vipi_vipi_ysize;
	s32 vipi_vipi_stride;
	s32 vip2i_vip2i_v_flip_en;
	s32 vip2i_vip2i_xsize;
	s32 vip2i_vip2i_ysize;
	s32 vip2i_vip2i_stride;
	s32 vip3i_vip3i_v_flip_en;
	s32 vip3i_vip3i_xsize;
	s32 vip3i_vip3i_ysize;
	s32 vip3i_vip3i_stride;
	s32 mfb_bld_deblock_en;
	s32 mfb_bld_brz_en;
	s32 mfbo_mfbo_stride;
	s32 mfbo_mfbo_xoffset;
	s32 mfbo_mfbo_yoffset;
	s32 mfbo_mfbo_xsize;
	s32 mfbo_mfbo_ysize;
	s32 g2c_g2c_shade_en;
	s32 g2c_g2c_shade_xmid;
	s32 g2c_g2c_shade_ymid;
	s32 g2c_g2c_shade_var;
	s32 sl2b_sl2b_hrz_comp;
	s32 sl2b_sl2b_vrz_comp;
	s32 nbc_anr_eny;
	s32 nbc_anr_enc;
	s32 nbc_anr_scale_mode;
	s32 nbc2_anr2_eny;
	s32 nbc2_anr2_enc;
	s32 nbc2_anr2_scale_mode;
	s32 nbc2_anr2_mode;
	s32 nbc2_anr2_bok_mode;
	s32 sl2c_sl2c_hrz_comp;
	s32 sl2c_sl2c_vrz_comp;
	s32 sl2d_sl2d_hrz_comp;
	s32 sl2d_sl2d_vrz_comp;
	s32 sl2e_sl2e_hrz_comp;
	s32 sl2e_sl2e_vrz_comp;
	s32 seee_se_edge;
	s32 seee_itune_see_method;
	s32 lcei_lcei_v_flip_en;
	s32 lcei_lcei_xsize;
	s32 lcei_lcei_ysize;
	s32 lcei_lcei_stride;
	s32 lce_lce_bc_mag_kubnx;
	s32 lce_lce_slm_width;
	s32 lce_lce_bc_mag_kubny;
	s32 lce_lce_slm_height;
	s32 lce_lce_full_xoff;
	s32 lce_lce_full_yoff;
	s32 lce_lce_full_slm_width;
	s32 lce_lce_full_slm_height;
	s32 lce_lce_full_out_height;
	s32 cdrz_cdrz_input_crop_width;
	s32 cdrz_cdrz_input_crop_height;
	s32 cdrz_cdrz_output_width;
	s32 cdrz_cdrz_output_height;
	s32 cdrz_cdrz_luma_horizontal_integer_offset;
	s32 cdrz_cdrz_luma_horizontal_subpixel_offset;
	s32 cdrz_cdrz_luma_vertical_integer_offset;
	s32 cdrz_cdrz_luma_vertical_subpixel_offset;
	s32 cdrz_cdrz_horizontal_luma_algorithm;
	s32 cdrz_cdrz_vertical_luma_algorithm;
	s32 cdrz_cdrz_horizontal_coeff_step;
	s32 cdrz_cdrz_vertical_coeff_step;
	s32 img2o_img2o_stride;
	s32 img2o_img2o_xoffset;
	s32 img2o_img2o_yoffset;
	s32 img2o_img2o_xsize;
	s32 img2o_img2o_ysize;
	s32 img2bo_img2bo_stride;
	s32 img2bo_img2bo_xoffset;
	s32 img2bo_img2bo_yoffset;
	s32 img2bo_img2bo_xsize;
	s32 img2bo_img2bo_ysize;
	s32 srz1_srz_input_crop_width;
	s32 srz1_srz_input_crop_height;
	s32 srz1_srz_output_width;
	s32 srz1_srz_output_height;
	s32 srz1_srz_luma_horizontal_integer_offset;
	s32 srz1_srz_luma_horizontal_subpixel_offset;
	s32 srz1_srz_luma_vertical_integer_offset;
	s32 srz1_srz_luma_vertical_subpixel_offset;
	s32 srz1_srz_horizontal_coeff_step;
	s32 srz1_srz_vertical_coeff_step;
	s32 srz2_srz_input_crop_width;
	s32 srz2_srz_input_crop_height;
	s32 srz2_srz_output_width;
	s32 srz2_srz_output_height;
	s32 srz2_srz_luma_horizontal_integer_offset;
	s32 srz2_srz_luma_horizontal_subpixel_offset;
	s32 srz2_srz_luma_vertical_integer_offset;
	s32 srz2_srz_luma_vertical_subpixel_offset;
	s32 srz2_srz_horizontal_coeff_step;
	s32 srz2_srz_vertical_coeff_step;
	s32 srz3_srz_input_crop_width;
	s32 srz3_srz_input_crop_height;
	s32 srz3_srz_output_width;
	s32 srz3_srz_output_height;
	s32 srz3_srz_luma_horizontal_integer_offset;
	s32 srz3_srz_luma_horizontal_subpixel_offset;
	s32 srz3_srz_luma_vertical_integer_offset;
	s32 srz3_srz_luma_vertical_subpixel_offset;
	s32 srz3_srz_horizontal_coeff_step;
	s32 srz3_srz_vertical_coeff_step;
	s32 srz4_srz_input_crop_width;
	s32 srz4_srz_input_crop_height;
	s32 srz4_srz_output_width;
	s32 srz4_srz_output_height;
	s32 srz4_srz_luma_horizontal_integer_offset;
	s32 srz4_srz_luma_horizontal_subpixel_offset;
	s32 srz4_srz_luma_vertical_integer_offset;
	s32 srz4_srz_luma_vertical_subpixel_offset;
	s32 srz4_srz_horizontal_coeff_step;
	s32 srz4_srz_vertical_coeff_step;
	s32 fe_fe_mode;
	s32 feo_feo_stride;
	s32 nr3d_nr3d_on_en;
	s32 nr3d_nr3d_on_xoffset;
	s32 nr3d_nr3d_on_yoffset;
	s32 nr3d_nr3d_on_width;
	s32 nr3d_nr3d_on_height;
	s32 crsp_crsp_ystep;
	s32 crsp_crsp_xoffset;
	s32 crsp_crsp_yoffset;
	s32 img3o_img3o_stride;
	s32 img3o_img3o_xoffset;
	s32 img3o_img3o_yoffset;
	s32 img3o_img3o_xsize;
	s32 img3o_img3o_ysize;
	s32 img3bo_img3bo_stride;
	s32 img3bo_img3bo_xsize;
	s32 img3bo_img3bo_ysize;
	s32 img3co_img3co_stride;
	s32 img3co_img3co_xsize;
	s32 img3co_img3co_ysize;
	s32 dmgi_dmgi_v_flip_en;
	s32 dmgi_dmgi_stride;
	s32 dmgi_dmgi_offset;
	s32 dmgi_dmgi_xsize;
	s32 dmgi_dmgi_ysize;
	s32 depi_depi_v_flip_en;
	s32 depi_depi_stride;
	s32 depi_depi_xsize;
	s32 depi_depi_ysize;
	s32 pca_pca_cfc_en;
	s32 pca_pca_cnv_en;
	s32 rsvd_43c;
	s32 rsvd_440;
	s32 rsvd_444;
	s32 rsvd_448;
	s32 rsvd_44c;
	s32 rsvd_450;
	s32 rsvd_454;
	s32 rsvd_458;
	s32 rsvd_45c;
	s32 rsvd_460;
	s32 rsvd_464;
	s32 rsvd_468;
	s32 rsvd_46c;
	s32 rsvd_470;
	s32 rsvd_474;
	s32 rsvd_478;
	s32 rsvd_47c;
};

/* Tile limits of the DIP line buffers. */
#define MT6797_DIP_TILE_MAX_WIDTH	768
#define MT6797_DIP_TILE_MAX_HEIGHT	8192
/* Most 32-bit TDR words one tile can take. */
#define MT6797_DIP_TILE_MAX_WORDS	160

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
