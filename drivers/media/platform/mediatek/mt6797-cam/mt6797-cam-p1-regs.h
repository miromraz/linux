/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6797 ISP pass 1: registers
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __MT6797_CAM_P1_REGS_H
#define __MT6797_CAM_P1_REGS_H

#include <linux/bitfield.h>
#include <linux/bits.h>

/* CAM_A */
#define CAM_CTL_EN			0x004
#define CAM_CTL_EN_TG			BIT(0)
/* DMX, BMX, RCP, QBN, PMX and the like: names unknown, always on. */
#define CAM_CTL_EN_PIPE			(BIT(1) | BIT(13) | BIT(20) | BIT(22) | \
					 BIT(23) | BIT(25) | BIT(26))
#define CAM_CTL_EN_RMG			BIT(3)
#define CAM_CTL_EN_RMM			BIT(4)
#define CAM_CTL_EN_OBC			BIT(5)
#define CAM_CTL_EN_BNR			BIT(6)
#define CAM_CTL_EN_LSC			BIT(7)
#define CAM_CTL_EN_RPG			BIT(9)
#define CAM_CTL_EN_RRZ			(BIT(10) | BIT(12))
#define CAM_CTL_EN_RMX			BIT(11)
/* The path to the IMGO DMA: without it the DMA waits for data forever. */
#define CAM_CTL_EN_IMGO			BIT(15)
#define CAM_CTL_EN_AA			BIT(19)
#define CAM_CTL_EN_LCS			BIT(21)
#define CAM_CTL_EN_DBS			BIT(28)
#define CAM_CTL_DMA_EN			0x008
#define CAM_CTL_DMA_EN_LSCI		BIT(8)
#define CAM_CTL_FMT_SEL			0x00c
#define CAM_FMT_SEL_PIX_ID		GENMASK(1, 0)
/* The output formats; the values are those for RAW10. */
#define CAM_FMT_SEL_RRZO		GENMASK(3, 2)
#define CAM_FMT_SEL_IMGO		GENMASK(8, 4)
#define CAM_FMT_SEL_TG			GENMASK(14, 12)
#define CAM_CTL_SEL			0x010
#define CAM_CTL_SEL_VAL			0x00005000
#define CAM_CTL_SEL_RRZ			BIT(4)
/* IMGO takes the pixels from the TG: pure raw. */
#define CAM_CTL_SEL_IMG_PURE		BIT(16)
#define CAM_CTL_MISC			0x014
#define CAM_CTL_MISC_DB_EN		BIT(4)
#define CAM_INT_EN			0x020
#define CAM_INT_STATUS			0x024
#define CAM_INT_TG_ERR			BIT(4)
#define CAM_INT_TG_GBERR		BIT(5)
#define CAM_INT_PASS1_DON		BIT(11)
#define CAM_INT_SOF			BIT(12)
#define CAM_INT_RRZO_ERR		BIT(18)
#define CAM_INT_IMGO_ERR		BIT(20)
#define CAM_INT_AAO_ERR			BIT(21)
#define CAM_INT_LCSO_ERR		BIT(23)
#define CAM_INT_DMA_ERR			BIT(29)
#define CAM_INT_CQ_CODE_ERR		BIT(6)
#define CAM_INT_CQ_APB_ERR		BIT(7)
#define CAM_INT_CQ_VS_ERR		BIT(8)
#define CAM_INT_BNR_ERR			BIT(24)
#define CAM_INT_LSC_ERR			BIT(25)
#define CAM_INT_ERRORS			(CAM_INT_TG_ERR | CAM_INT_TG_GBERR | \
					 CAM_INT_CQ_CODE_ERR | CAM_INT_CQ_APB_ERR | \
					 CAM_INT_CQ_VS_ERR | CAM_INT_RRZO_ERR | \
					 CAM_INT_IMGO_ERR | CAM_INT_AAO_ERR | \
					 CAM_INT_LCSO_ERR | \
					 CAM_INT_BNR_ERR | CAM_INT_LSC_ERR | \
					 CAM_INT_DMA_ERR)
#define CAM_INT2_EN			0x030
#define CAM_INT2_STATUS			0x034
#define CAM_INT2_IMGO_DONE		BIT(0)
#define CAM_INT2_RRZO_DONE		BIT(2)
#define CAM_INT2_FLKO_DONE		BIT(4)
#define CAM_INT2_LCSO_DONE		BIT(6)
#define CAM_INT2_AAO_DONE		BIT(7)
#define CAM_INT2_DONE			(CAM_INT2_IMGO_DONE | CAM_INT2_RRZO_DONE | \
					 CAM_INT2_FLKO_DONE | CAM_INT2_LCSO_DONE | \
					 CAM_INT2_AAO_DONE)
#define CAM_SW_CTL			0x040
#define CAM_SW_CTL_RST_TRIG		BIT(0)
#define CAM_SW_CTL_RST_ST		BIT(1)
#define CAM_SW_CTL_HW_RST		BIT(2)
#define CAM_CTL_SUB_SAMPLE		0x050
#define CAM_FBC_RCNT_INC		0x060
#define CAM_FBC_CTL1_EN			BIT(15)
#define CAM_FBC_CTL1_MODE_QUEUE		BIT(16)
#define CAM_FBC_CTL2_WCNT		GENMASK(21, 16)
#define CAM_CQ_EN			0x160
#define CAM_CQ_EN_DB			BIT(4)
#define CAM_CQ_THR0_CTL			0x164
#define CAM_CQ_THR0_ENABLE		BIT(0)
#define CAM_CQ_THR0_MODE		GENMASK(5, 4)
#define CAM_CQ_THR0_MODE_SOF		FIELD_PREP(CAM_CQ_THR0_MODE, 2)
#define CAM_CQ_THR0_BASE		0x168
#define CAM_CQ_THR0_DESC_SIZE		0x170
#define CAM_SPECIAL_FUN_EN		0x218
#define CAM_SPECIAL_FUN_VAL		0x61000000
#define CAM_BPCI_BASE			0x370
#define CAM_BPCI_OFST			0x378
#define CAM_BPCI_XSIZE			0x380
#define CAM_BPCI_YSIZE			0x384
#define CAM_BPCI_STRIDE			0x388
#define CAM_BPCI_CON			0x38c
#define CAM_BPCI_CON2			0x390
#define CAM_BPCI_CON3			0x394
#define CAM_LSCI_BASE			0x3d0
#define CAM_LSCI_OFST			0x3d8
#define CAM_LSCI_XSIZE			0x3e0
#define CAM_LSCI_YSIZE			0x3e4
#define CAM_LSCI_STRIDE			0x3e8
#define CAM_LSCI_CON			0x3ec
#define CAM_LSCI_CON2			0x3f0
#define CAM_LSCI_CON3			0x3f4
#define CAM_TABLE_DMA_CON		0x80000020
#define CAM_TABLE_DMA_CON2		0
#define CAM_TABLE_DMA_CON3		0
#define CAM_IMGO_ERR_STAT		0x444
#define CAM_DMA_RSV1			0x470
#define CAM_DMA_RSV6			0x484

/* DMA port registers, from the port's BASE_ADDR. */
#define DMA_BASE			0x00
#define DMA_OFST			0x08
#define DMA_XSIZE			0x10
#define DMA_YSIZE			0x14
#define DMA_STRIDE			0x18
#define DMA_CON				0x1c
#define DMA_CROP			0x28

#define CAM_TG_SEN_MODE			0x500
#define CAM_TG_SEN_MODE_CMOS_EN		BIT(0)
/* Two-pixel modes and sub-sampled VSYNC/SOF: all off. */
#define CAM_TG_SEN_MODE_CLR		(BIT(1) | BIT(13) | BIT(17) | BIT(18))
#define CAM_TG_VF_CON			0x504
#define CAM_TG_VF_CON_EN		BIT(0)
#define CAM_TG_VF_CON_SINGLE		BIT(1)
#define CAM_TG_SEN_GRAB_PXL		0x508
#define CAM_TG_SEN_GRAB_LIN		0x50c
#define CAM_TG_ERR_CTL			0x52c
#define CAM_TG_ERR_CTL_VAL		BIT(5)
#define CAM_TG_SUB_PERIOD		0x574

#define CAM_DMX_CTL			0x580
#define CAM_DMX_CTL_VAL			0x000f0360
#define CAM_DMX_CROP			0x584
#define CAM_DMX_VSIZE			0x588
#define CAM_RMG_HDR_CFG			0x5a0
#define CAM_RMM_OSC			0x5c0
#define CAM_OBC_OFFST0			0x5f0	/* through 0x60c: 8 words */
#define CAM_BNR_BPC_CON			0x620	/* through 0x64c: 12 words */
#define CAM_BNR_NR1_CON			0x650	/* through 0x654: 2 words */
#define CAM_BNR_PDC_CON			0x660	/* through 0x69c: 16 words */
#define CAM_LSC_CTL1			0x6a0	/* through 0x6bc: 8 words */
#define CAM_RPG_SATU_1			0x6c0	/* through 0x6d4: 6 words */
#define CAM_RRZ_CTL			0x6e0
#define CAM_RRZ_CTL_EN			(BIT(0) | BIT(1))
#define CAM_RRZ_CTL_COEF_H		GENMASK(20, 16)
#define CAM_RRZ_CTL_COEF_V		GENMASK(28, 24)
#define CAM_RRZ_IN_IMG			0x6e4
#define CAM_RRZ_OUT_IMG			0x6e8
#define CAM_RRZ_HORI_STEP		0x6ec
#define CAM_RRZ_VERT_STEP		0x6f0
#define CAM_RRZ_HORI_INT_OFST		0x6f4
#define CAM_RRZ_HORI_SUB_OFST		0x6f8
#define CAM_RRZ_VERT_INT_OFST		0x6fc
#define CAM_RRZ_VERT_SUB_OFST		0x700
#define CAM_RMX_CTL			0x740
#define CAM_RMX_CTL_VAL			0x001f0240
#define CAM_RMX_CROP			0x744
#define CAM_RMX_VSIZE			0x748
#define CAM_BMX_CTL			0x780
#define CAM_BMX_CTL_VAL			0x001f0360
#define CAM_BMX_CROP			0x784
#define CAM_BMX_VSIZE			0x788
#define CAM_RCP_CROP_CON1		0x8f0
#define CAM_RCP_CROP_CON2		0x8f4
#define CAM_RCP_CROP_END		GENMASK(29, 16)
#define CAM_QBN2_MODE			0x910
#define CAM_QBN1_MODE			0xac0
#define CAM_QBN_MODE_VAL		BIT(4)
#define CAM_PMX_CTL			0xb00
#define CAM_PMX_CTL_VAL			0x001f0180
#define CAM_PMX_CROP			0xb04
#define CAM_PMX_VSIZE			0xb08
#define CAM_DBS_SIGMA			0xb40	/* through 0xb54: 6 words */
#define CAM_BIN_CTL			0xb80
#define CAM_BIN_CTL_VAL			0x00000c00
#define CAM_BIN_FTH			0xb84
#define CAM_BIN_FTH_VAL			0x0c090603
#define CAM_BIN_SPARE			0xb88
#define CAM_DMA_FRAME_HEADER_EN		0xc00

/* Local contrast statistics */
#define CAM_LCS_CON			0x7e0
/* 48 x 64 cells, on */
#define CAM_LCS_CON_VAL			0x30400001
#define CAM_LCS_ST			0x7e4
#define CAM_LCS_AWS			0x7e8
#define CAM_LCS_FLR			0x7ec
#define CAM_LCS_FLR_UNIT		0x8000
/* Cells per pixel: 21 bits of fraction across, 20 down */
#define CAM_LCS_LRZR1			0x7f0
#define CAM_LCS_LRZR2			0x7f4

/* AWB statistics windows */
#define CAM_AWB_WIN_ORG			0x920	/* through 0x9b0: 37 words */
#define CAM_AWB_WIN_SIZE		0x924
#define CAM_AWB_WIN_PIT			0x928
#define CAM_AWB_WIN_NUM			0x92c
#define CAM_AWB_GAIN1_0			0x930
#define CAM_AWB_GAIN1_1			0x934
#define CAM_AWB_LMT1_0			0x938
#define CAM_AWB_LMT1_1			0x93c
#define CAM_AWB_LOW_THR			0x940
#define CAM_AWB_HI_THR			0x944
#define CAM_AWB_PIXEL_CNT0		0x948
#define CAM_AWB_PIXEL_CNT1		0x94c
#define CAM_AWB_PIXEL_CNT2		0x950
#define CAM_AWB_ERR_THR			0x954
#define CAM_AWB_ROT			0x958
#define CAM_AWB_L0_X			0x95c
#define CAM_AWB_L9_Y			0x9a8
#define CAM_AWB_MOTION_THR		0x9b0
/* AE statistics */
#define CAM_AE_HST_CTL			0x9c0	/* through 0xa38: 32 words */
#define CAM_AE_GAIN2_0			0x9c4
#define CAM_AE_GAIN2_1			0x9c8
#define CAM_AE_LMT2_0			0x9cc
#define CAM_AE_LMT2_1			0x9d0
#define CAM_AE_RC_CNV(n)		(0x9d4 + (n) * 4)
#define CAM_AE_YGAMMA_0			0x9e8
#define CAM_AE_YGAMMA_1			0x9ec
#define CAM_AE_OVER_EXPO_CFG		0xa08
#define CAM_AE_PIX_HST_CTL		0xa0c
#define CAM_AE_PIX_HST_SET		0xa10
/* Histogram 0 counts red, green and blue, the others the luminance. */
#define CAM_AE_PIX_HST_SET_VAL		0x44430003
#define CAM_AE_PIX_HST_YRNG(n)		(0xa14 + (n) * 8)	/* 2 lines */
#define CAM_AE_PIX_HST_XRNG(n)		(0xa18 + (n) * 8)	/* 4 pixels */
#define CAM_AE_HST_SEL			0xa34
#define CAM_AE_STAT_EN			0xa38

/*
 * A descriptor of the command queue: the low 16 bits of the physical address of
 * the first register, the number of registers less one, and bits 18:16 of the
 * address, which are 0 for CAM_A; then the address of the values.
 */
#define CAM_CQ_OFFSET(reg)		(0x4000 + (reg))
#define CAM_CQ_COUNT			GENMASK(25, 16)
#define CAM_CQ_END			0x1c000000

/* UNI (CAM top) */
#define UNI_MOD_EN			0x010
#define UNI_MOD_EN_SGG3			BIT(2)
#define UNI_MOD_EN_FLK			BIT(3)
#define UNI_DMA_EN			0x014
#define UNI_DMA_EN_FLKO			BIT(1)
#define UNI_PATH_SEL			0x018
/* HDS2_SEL and FLK2_SEL: the UNI blocks take CAM_A's pixels. */
#define UNI_PATH_SEL_CAM_A		(GENMASK(1, 0) | GENMASK(9, 8))
#define UNI_FLKO_ERR_STAT		0x378
#define UNI_DMA_FRAME_HEADER_EN		0x3c0
#define UNI_SGG3_PGN			0x520
#define UNI_SGG3_PGN_VAL		0x10
#define UNI_SGG3_GMRC_1			0x524
#define UNI_SGG3_GMRC_1_VAL		0x3e2a1d14
#define UNI_SGG3_GMRC_2			0x528
#define UNI_SGG3_GMRC_2_VAL		0x00b47e58
#define UNI_FLK_OFST			0x534
#define UNI_FLK_SIZE			0x538
#define UNI_FLK_NUM			0x53c

#endif /* __MT6797_CAM_P1_REGS_H */
