// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-170.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */

#include <linux/dma-mapping.h>
#include <linux/highmem.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/scatterlist.h>
#include <linux/unaligned.h>
#include <media/v4l2-event.h>

#include <kunit/static_stub.h>

#include "camss.h"
#include "camss-vfe.h"

/* Experimental, fixed-mode uniform-Y histogram alongside PIX. */
bool vfe170_bhist;
module_param_named(titan170_bhist, vfe170_bhist, bool, 0444);
MODULE_PARM_DESC(titan170_bhist, "Enable experimental Titan170 PIX BHIST statistics");
bool vfe170_bhist_live = true;
module_param_named(titan170_bhist_live, vfe170_bhist_live, bool, 0444);
MODULE_PARM_DESC(titan170_bhist_live, "Let parameters move the BHIST area of a stream");

bool vfe170_awbbg;
module_param_named(titan170_awbbg, vfe170_awbbg, bool, 0444);
MODULE_PARM_DESC(titan170_awbbg, "Add experimental centered 64x48 AWB-BG grid to BHIST");

bool vfe170_3a;
module_param_named(titan170_3a, vfe170_3a, bool, 0444);
MODULE_PARM_DESC(titan170_3a, "Stock 3A statistics profile; GRBG10 4624x3468 only");

bool vfe170_tlbg = true;
module_param_named(titan170_tlbg, vfe170_tlbg, bool, 0444);
MODULE_PARM_DESC(titan170_tlbg, "Add stock tintless BG (WM13) to the BG statistics (default on)");

static bool vfe170_ds = true;
module_param_named(titan170_ds, vfe170_ds, bool, 0444);
MODULE_PARM_DESC(titan170_ds, "Add stock DS4/DS16 PD10 outputs to PIX NV12 buffers with room for them");

static bool vfe170_iq_readback;
module_param_named(titan170_iq_readback, vfe170_iq_readback, bool, 0444);
MODULE_PARM_DESC(titan170_iq_readback, "Trace IQ registers and replay LUTs once before the first PIX frame");

/*
 * At 4624x3468 30 fps the composite done precedes the next SOF by as little
 * as 30 us, and the frame-end parameter commit must run in between. A CPU0
 * wake from psci cpu-sleep (1617 us exit) delayed the IRQ by up to 1.2 ms,
 * so done and SOF were serviced together and the commit landed a frame late.
 * Exit latency must stay below that gap; on SM7125 only WFI (1 us) fits.
 */
static int vfe170_cpu_latency_us = 30;
module_param_named(titan170_cpu_latency_us, vfe170_cpu_latency_us, int, 0644);
MODULE_PARM_DESC(titan170_cpu_latency_us,
		 "CPU wakeup latency limit (us) held while PIX streams, read at stream on; negative disables");

#define CREATE_TRACE_POINTS
#include "camss-vfe-17x-trace.h"

#define VFE_GLOBAL_RESET_CMD			(0x018)
#define		GLOBAL_RESET_CMD_CORE		BIT(0)
#define		GLOBAL_RESET_CMD_CAMIF		BIT(1)
#define		GLOBAL_RESET_CMD_BUS		BIT(2)
#define		GLOBAL_RESET_CMD_BUS_BDG	BIT(3)
#define		GLOBAL_RESET_CMD_REGISTER	BIT(4)
#define		GLOBAL_RESET_CMD_PM		BIT(5)
#define		GLOBAL_RESET_CMD_BUS_MISR	BIT(6)
#define		GLOBAL_RESET_CMD_TESTGEN	BIT(7)
#define		GLOBAL_RESET_CMD_DSP		BIT(8)
#define		GLOBAL_RESET_CMD_IDLE_CGC	BIT(9)
#define		GLOBAL_RESET_CMD_RDI0		BIT(10)
#define		GLOBAL_RESET_CMD_RDI1		BIT(11)
#define		GLOBAL_RESET_CMD_RDI2		BIT(12)
#define		GLOBAL_RESET_CMD_RDI3		BIT(13)
#define		GLOBAL_RESET_CMD_VFE_DOMAIN	BIT(30)
#define		GLOBAL_RESET_CMD_RESET_BYPASS	BIT(31)

#define VFE170_RESET_MASK (GLOBAL_RESET_CMD_CORE | GLOBAL_RESET_CMD_CAMIF | \
			   GLOBAL_RESET_CMD_BUS | GLOBAL_RESET_CMD_BUS_BDG | \
			   GLOBAL_RESET_CMD_REGISTER | GLOBAL_RESET_CMD_TESTGEN | \
			   GLOBAL_RESET_CMD_DSP | GLOBAL_RESET_CMD_IDLE_CGC | \
			   GLOBAL_RESET_CMD_RDI0 | GLOBAL_RESET_CMD_RDI1 | \
			   GLOBAL_RESET_CMD_RDI2 | GLOBAL_RESET_CMD_RDI3)

#define VFE_MODULE_CGC_OVERRIDE(n)		(0x02c + (n) * 4) /* lens, stats, color, zoom, bus */
#define VFE_MODULE_LENS_EN			(0x040)
#define		LENS_EN_BPC			BIT(6)
#define		LENS_EN_ABF			BIT(7)
#define VFE_ABF_CFG				(0x5e8)
#define VFE_ABF_CHANNEL_CFG			(0x5f4)
#define VFE_BPC_CFG				(0x5c4)
#define		LENS_EN_LSC			BIT(8)
#define VFE_ROLLOFF_CFG				(0x6bc)
#define		LENS_EN_DEMUX			BIT(2)
#define		LENS_EN_DEMO			BIT(10)
#define		LENS_EN_BLS			BIT(11)
#define VFE_MODULE_STATS_EN			(0x044)
#define VFE_MODULE_COLOR_EN			(0x048)
#define		COLOR_EN_CCM			BIT(1)
#define		COLOR_EN_GTM			BIT(2)
#define		COLOR_EN_RGB_LUT		BIT(3)
#define VFE_MODULE_ZOOM_EN			(0x04c)
#define		ZOOM_EN_CST			BIT(0)
#define		ZOOM_EN_SCALE_VID		BIT(3)
#define		ZOOM_EN_CROP_VID		BIT(4)

#define VFE_CORE_CFG				(0x050)
#define		CFG_PIXEL_PATTERN_RGRGRG	(0x0)
#define		CFG_PIXEL_PATTERN_GRGRGR	(0x1)
#define		CFG_PIXEL_PATTERN_BGBGBG	(0x2)
#define		CFG_PIXEL_PATTERN_GBGBGB	(0x3)
#define		CFG_PIXEL_PATTERN_YCBYCR	(0x4)
#define		CFG_PIXEL_PATTERN_YCRYCB	(0x5)
#define		CFG_PIXEL_PATTERN_CBYCRY	(0x6)
#define		CFG_PIXEL_PATTERN_CRYCBY	(0x7)
#define		CFG_COMPOSITE_REG_UPDATE_EN	BIT(4)

#define VFE_IRQ_CMD				(0x058)
#define		CMD_GLOBAL_CLEAR		BIT(0)

#define VFE_IRQ_MASK_0					(0x05c)
#define		MASK_0_CAMIF_SOF			BIT(0)
#define		MASK_0_CAMIF_EOF			BIT(1)
#define		MASK_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		MASK_0_IMAGE_MASTER_n_PING_PONG(n)	BIT((n) + 8)
#define		MASK_0_IMAGE_COMPOSITE_DONE_n(n)	BIT((n) + 25)
#define		MASK_0_RESET_ACK			BIT(31)

#define VFE_IRQ_MASK_1					(0x060)
#define		MASK_1_CAMIF_ERROR			BIT(0)
#define		MASK_1_VIOLATION			BIT(7)
#define		MASK_1_BUS_BDG_HALT_ACK			BIT(8)
#define		MASK_1_IMAGE_MASTER_n_BUS_OVERFLOW(n)	BIT((n) + 9)
#define		MASK_1_RDI_SOF(n)			BIT((n) + 29)

#define VFE_IRQ_CLEAR_0					(0x064)
#define VFE_IRQ_CLEAR_1					(0x068)

#define VFE_IRQ_STATUS_0				(0x06c)
#define		STATUS_0_CAMIF_SOF			BIT(0)
#define		STATUS_0_PIX_REG_UPDATE			BIT(4)
#define		STATUS_0_RDI_REG_UPDATE(n)		BIT((n) + 5)
#define		STATUS_0_IMAGE_MASTER_PING_PONG(n)	BIT((n) + 8)
#define		STATUS_0_IMAGE_COMPOSITE_DONE(n)	BIT((n) + 25)
#define		STATUS_0_RESET_ACK			BIT(31)

#define VFE_IRQ_STATUS_1				(0x070)
#define		STATUS_1_CAMIF_ERROR			BIT(0)
#define		STATUS_1_VIOLATION			BIT(7)
#define		STATUS_1_IMAGE_MASTER_BUS_OVERFLOW	GENMASK(28, 9)
#define		STATUS_1_BUS_BDG_HALT_ACK		BIT(8)
#define		STATUS_1_RDI_SOF(n)			BIT((n) + 27)

#define VFE_VIOLATION_STATUS			(0x07c)

/* Titan170 stock camif error masks, not the older VFE status definitions. */
#define VFE170_PIX_TOP_ERROR0 0x0003fc00
#define VFE170_PIX_TOP_ERROR1 0x0fff7e80
#define VFE170_NUM_BUS_CLIENTS 20

#define VFE_CAMIF_CMD				(0x478)
#define		CMD_CLEAR_CAMIF_STATUS		BIT(2)

#define VFE_CAMIF_CFG				(0x47c)
#define		CFG_VSYNC_SYNC_EDGE		(0)
#define			VSYNC_ACTIVE_HIGH	(0)
#define			VSYNC_ACTIVE_LOW	(1)
#define		CFG_HSYNC_SYNC_EDGE		(1)
#define			HSYNC_ACTIVE_HIGH	(0)
#define			HSYNC_ACTIVE_LOW	(1)
#define		CFG_VFE_SUBSAMPLE_ENABLE	BIT(4)
#define		CFG_BUS_SUBSAMPLE_ENABLE	BIT(5)
#define		CFG_VFE_OUTPUT_EN		BIT(6)
#define		CFG_BUS_OUTPUT_EN		BIT(7)
#define		CFG_BINNING_EN			BIT(9)
#define		CFG_FRAME_BASED_EN		BIT(10)
#define		CFG_RAW_CROP_EN			BIT(22)

#define VFE_CAMIF_SKIP_PERIOD			(0x490)
#define VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN		(0x49c)
#define VFE_CAMIF_EPOCH_IRQ			(0x4a0)
#define VFE_CAMIF_RAW_CROP_WIDTH_CFG		(0xce4)
#define VFE_CAMIF_RAW_CROP_HEIGHT_CFG		(0xce8)

#define VFE_REG_UPDATE_CMD			(0x4ac)
#define		REG_UPDATE_PIX			BIT(0)
#define		REG_UPDATE_RDI(n)		BIT(1 + (n))

/* Titan 170 pixel pipeline, offsets from the stock cam_vfe170.h / titan170_ife.h */
#define VFE_DEMUX_CFG				(0x560)
#define VFE_DEMUX_GAIN_0			(0x564)
#define VFE_DEMUX_GAIN_1			(0x568)
#define VFE_DEMUX_RIGHT_GAIN_0			(0x56c)
#define VFE_DEMUX_RIGHT_GAIN_1			(0x570)
#define VFE_DEMUX_EVEN_CFG			(0x574)
#define VFE_DEMUX_ODD_CFG			(0x578)
#define		DEMUX_GAIN_UNITY		(0x400) /* Q10 */

#define VFE_BLS_CFG				(0x6b0)
#define VFE_DEMO_CFG				(0x6f8)
#define		DEMO_CFG_DYN_G_CLAMP_EN		BIT(8)
#define VFE_DEMO_WB_LEFT_CFG_0			(0x6fc) /* G [11:0], B [27:16] */
#define VFE_DEMO_WB_LEFT_CFG_1			(0x700) /* R [11:0] */
#define VFE_DEMO_WB_LEFT_OFFSET_CFG_0		(0x704)
#define VFE_DEMO_WB_LEFT_OFFSET_CFG_1		(0x708)
#define		WB_GAIN_UNITY			(0x80) /* U12Q7 */
#define VFE_DEMO_INTERP_COEFF_CFG		(0x71c)
#define VFE_DEMO_INTERP_CLASSIFIER_0		(0x720)

#define VFE_GTM_CFG				(0x794)
#define VFE_RGB_LUT_CFG				(0x798)

#define VFE_SCALE_VID_Y				(0xa3c)
#define VFE_SCALE_VID_CBCR			(0xa68)
#define		SCALE_CFG			(0x00)
#define			SCALE_CFG_H_MN_EN	BIT(0)
#define			SCALE_CFG_V_MN_EN	BIT(1)
#define		SCALE_H				(0x04)
#define		SCALE_V				(0x18)
/* per direction, from SCALE_H / SCALE_V */
#define		SCALE_IMAGE_SIZE		(0x00)
#define		SCALE_PHASE			(0x04)
#define			SCALE_PHASE_INTERP_RESO	28
#define		SCALE_STRIPE_0			(0x08)
#define		SCALE_STRIPE_1			(0x0c)
#define		SCALE_PAD			(0x10)
#define		SCALE_INTERP_SHIFT		14

#define VFE_DMI_CFG				(0xc24)
#define		DMI_CFG_AUTO_INC_EN		BIT(8)
#define		DMI_RAM_SEL_RGBLUT_CH0_BANK0	(0x1a)
#define		DMI_RAM_SEL_RGBLUT_CH1_BANK0	(0x1c)
#define		DMI_RAM_SEL_RGBLUT_CH2_BANK0	(0x1e)
#define VFE_DMI_ADDR				(0xc28)
#define VFE_DMI_DATA_HI				(0xc2c)
#define VFE_DMI_DATA_LO				(0xc30)
#define VFE_LINEAR_CFG				(0x4dc)
#define VFE_LINEAR_KNEE				(0x4e0)
#define LENS_EN_LINEAR				BIT(1)
#define		GAMMA_LUT_ENTRIES		64
#define		GAMMA_LUT_DELTA_SHIFT		10

/* Titan 170 register facts; counter behavior is bounded by the PIX trial. */
#define VFE_DIAG_CFG				(0xc48)
#define		DIAG_CFG_DIAG_EN			BIT(0)
#define		DIAG_CFG_CAMIF_FRM_CNT_EN	BIT(4)
/* CAMIF count in bits 7:0, RDI0/1/2 in the remaining three bytes. */
#define VFE_DIAG_SENSOR_FRM_CNT_STATUS		(0xd58)

#define VFE_FULL_OUT_Y				(0xe0c)
#define VFE_FULL_OUT_C				(0xe2c)
#define		OUT_CROP_RND_CLAMP_CFG		(0x00)
#define			OUT_CROP_EN		BIT(9)
#define			OUT_ROUND_EN		BIT(10)
#define			OUT_CLAMP_EN		BIT(11)
#define		OUT_CROP_LINE_CFG		(0x04)
#define		OUT_CROP_PIXEL_CFG		(0x08)
#define		OUT_CLAMP_CFG			(0x0c)
#define			OUT_CLAMP_MAX_SHIFT	20
#define		OUT_ROUNDING_CFG		(0x10)
#define			OUT_ROUND_INTERLEAVED	BIT(0)
#define			OUT_ROUND_PATTERN(n)	((n) << 1)
#define			OUT_ROUND_OFF_BITS(n)	((n) << 3)

#define VFE_COLOR_XFORM_CH(n)			(0xf30 + (n) * 0x10)
#define		CST_COEFF_CFG_0			(0x00)
#define		CST_COEFF_CFG_1			(0x04)
#define		CST_OFFSET_CFG			(0x08)
#define		CST_CLAMP_CFG			(0x0c)

#define VFE_BUS_COMP_MASK(n)		(0x2010 + (n) * 4)
#define VFE_BUS_IRQ_BANKS		3
#define VFE_BUS_IRQ_MASK(n)		(0x2044 + (n) * 4)
#define VFE_BUS_IRQ_CLEAR(n)		(0x2050 + (n) * 4)
#define VFE_BUS_IRQ_STATUS(n)		(0x205c + (n) * 4)
#define		STATUS0_COMP_RESET_DONE		BIT(0)
#define		STATUS0_COMP_REG_UPDATE0_DONE	BIT(1)
#define		STATUS0_COMP_REG_UPDATE1_DONE	BIT(2)
#define		STATUS0_COMP_REG_UPDATE2_DONE	BIT(3)
#define		STATUS0_COMP_REG_UPDATE3_DONE	BIT(4)
#define		STATUS0_COMP_REG_UPDATE_DONE(n)	BIT((n) + 1)
#define		STATUS0_COMP0_BUF_DONE		BIT(5)
#define		STATUS0_COMP1_BUF_DONE		BIT(6)
#define		STATUS0_COMP2_BUF_DONE		BIT(7)
#define		STATUS0_COMP3_BUF_DONE		BIT(8)
#define		STATUS0_COMP4_BUF_DONE		BIT(9)
#define		STATUS0_COMP5_BUF_DONE		BIT(10)
#define		STATUS0_COMP_BUF_DONE(n)	BIT((n) + 5)
#define		STATUS0_COMP_ERROR		BIT(11)
#define		STATUS0_COMP_OVERWRITE		BIT(12)
#define		STATUS0_OVERFLOW		BIT(13)
#define		STATUS0_VIOLATION		BIT(14)
/* WM_CLIENT_BUF_DONE defined for buffers 0:19 */
#define		STATUS1_WM_CLIENT_BUF_DONE(n)		BIT(n)
#define		STATUS1_EARLY_DONE			BIT(24)
#define		STATUS2_DUAL_COMP0_BUF_DONE		BIT(0)
#define		STATUS2_DUAL_COMP1_BUF_DONE		BIT(1)
#define		STATUS2_DUAL_COMP2_BUF_DONE		BIT(2)
#define		STATUS2_DUAL_COMP3_BUF_DONE		BIT(3)
#define		STATUS2_DUAL_COMP4_BUF_DONE		BIT(4)
#define		STATUS2_DUAL_COMP5_BUF_DONE		BIT(5)
#define		STATUS2_DUAL_COMP_BUF_DONE(n)		BIT(n)
#define		STATUS2_DUAL_COMP_ERROR			BIT(6)
#define		STATUS2_DUAL_COMP_OVERWRITE		BIT(7)

#define VFE_BUS_IRQ_CLEAR_GLOBAL		(0x2068)
#define VFE_BUS_COMP_ERROR_STATUS		(0x206c)
#define VFE_BUS_COMP_OVERWRITE_STATUS		(0x2070)

#define VFE_BUS_WM_DEBUG_STATUS_CFG		(0x226c)
#define		DEBUG_STATUS_CFG_STATUS0(n)	BIT(n)
#define		DEBUG_STATUS_CFG_STATUS1(n)	BIT(8 + (n))
#define VFE_BUS_WM_DEBUG_STATUS_0		(0x2270)

#define VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER	(0x2080)

#define VFE_BUS_WM_ADDR_SYNC_NO_SYNC		(0x2084)
#define		BUS_VER2_MAX_CLIENTS (24)
#define		WM_ADDR_NO_SYNC_DEFAULT_VAL \
				((1 << BUS_VER2_MAX_CLIENTS) - 1)

#define VFE_BUS_WM_CGC_OVERRIDE			(0x200c)
#define		WM_CGC_OVERRIDE_ALL		(0xFFFFF)

#define VFE_BUS_WM_TEST_BUS_CTRL		(0x211c)

#define VFE_BUS_WM_STATUS0(n)			(0x2200 + (n) * 0x100)
#define VFE_BUS_WM_STATUS1(n)			(0x2204 + (n) * 0x100)
#define VFE_BUS_WM_CFG(n)			(0x2208 + (n) * 0x100)
#define		WM_CFG_EN			(0)
#define		WM_CFG_MODE			(1)
#define			MODE_QCOM_PLAIN	(0)
#define			MODE_MIPI_RAW	(1)
#define		WM_CFG_VIRTUALFRAME		(2)
#define VFE_BUS_WM_HEADER_ADDR(n)		(0x220c + (n) * 0x100)
#define VFE_BUS_WM_HEADER_CFG(n)		(0x2210 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR(n)		(0x2214 + (n) * 0x100)
#define VFE_BUS_WM_IMAGE_ADDR_OFFSET(n)		(0x2218 + (n) * 0x100)
#define VFE_BUS_WM_BUFFER_WIDTH_CFG(n)		(0x221c + (n) * 0x100)
#define		WM_BUFFER_DEFAULT_WIDTH		(0xFF01)

#define VFE_BUS_WM_BUFFER_HEIGHT_CFG(n)		(0x2220 + (n) * 0x100)
#define VFE_BUS_WM_PACKER_CFG(n)		(0x2224 + (n) * 0x100)

#define VFE_BUS_WM_STRIDE(n)			(0x2228 + (n) * 0x100)
#define		WM_STRIDE_DEFAULT_STRIDE	(0xFF01)

#define VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(n)	(0x2248 + (n) * 0x100)
#define VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(n)	(0x224c + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PERIOD(n)		(0x2250 + (n) * 0x100)
#define VFE_BUS_WM_FRAMEDROP_PATTERN(n)		(0x2254 + (n) * 0x100)
#define VFE_BUS_WM_FRAME_INC(n)			(0x2258 + (n) * 0x100)

/* FULL output: fixed write masters and composite group on Titan 170 */
#define VFE_PIX_WM_Y			3
#define VFE_PIX_WM_C			4
#define VFE_PIX_WM_DS(n)		(5 + (n))	/* DS4, DS16 */
#define VFE_DS_4TO1_CFG(n)		(0xd60 + (n) * 0x10)	/* Y CFG, COEFF, C CFG, R2PD */
#define VFE_DS_CROP(n, c)		(0xd84 + (n) * 0x40 + (c) * 0x20)
#define		DS_CROP_PRE_LINE		0x00
#define		DS_CROP_PRE_PIXEL		0x04
#define		DS_CROP_RND_CLAMP		0x08
#define		DS_CROP_LINE			0x0c
#define		DS_CROP_PIXEL			0x10
#define		DS_CROP_CLAMP			0x14
#define		DS_CROP_ROUNDING		0x18
/* Stock 4:1 filter taps 125/91/144 (9-bit fields at 0, 10, 20) */
#define VFE_DS_COEFF_STOCK		0x09016c7d
/* The stock value with one IFE. Two IFEs side by side also crop before DS16. */
#define		ZOOM_EN_DS			(GENMASK(15, 10) | BIT(8))
#define		PACKER_FMT_PLAIN_128		0x0
#define VFE_PIX_COMP_GRP		0
#define VFE_STATS_COMP_GRP	1
#define VFE_STATS_WM		16
#define VFE_HDR_BE_WM		11
#define VFE_HDR_BHIST_WM	12
#define VFE_TL_BG_WM		13
#define VFE_BG_WM		15
/* AWB_BG threshold of the stock white balance (com.google.stats.ghawb), all channels */
#define VFE_BG_SATURATION	0x3eff
#define VFE_BAF_WM		14
#define VFE_STATS_CFG		0xaac
#define VFE_BHIST_OFFSET	0xbe4
#define VFE_BHIST_COUNT		0xbe8
#define		WM_CFG_LINE_MODE_EN	(1 << WM_CFG_EN)

#define		PACKER_FMT_PLAIN_8_LSB_MSB_10	(0xe)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	writel_relaxed(BIT(31), vfe->base + VFE_IRQ_MASK_0);

	/* Make sure IRQ mask has been written before resetting */
	wmb();

	writel_relaxed(VFE170_RESET_MASK, vfe->base + VFE_GLOBAL_RESET_CMD);
}

static void vfe_bus_common_init(struct vfe_device *vfe)
{
	u32 val;

	/*Set Debug Registers*/
	val = DEBUG_STATUS_CFG_STATUS0(1) |
	      DEBUG_STATUS_CFG_STATUS0(7);
	writel_relaxed(val, vfe->base + VFE_BUS_WM_DEBUG_STATUS_CFG);

	/* BUS_WM_INPUT_IF_ADDR_SYNC_FRAME_HEADER */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER);

	/* no clock gating at bus input */
	val = WM_CGC_OVERRIDE_ALL;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CGC_OVERRIDE);

	writel_relaxed(0x0, vfe->base + VFE_BUS_WM_TEST_BUS_CTRL);

	/* if addr_no_sync has default value then config the addr no sync reg */
	val = WM_ADDR_NO_SYNC_DEFAULT_VAL;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);
}

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	u32 val;

	vfe_bus_common_init(vfe);

	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));

	val = WM_BUFFER_DEFAULT_WIDTH;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));

	val = 0;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_PACKER_CFG(wm)); // XXX 1 for PLAIN8?

	/* Configure stride for RDIs */
	val = WM_STRIDE_DEFAULT_STRIDE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_STRIDE(wm));

	/* Enable WM */
	val = 1 << WM_CFG_EN |
	      MODE_MIPI_RAW << WM_CFG_MODE;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_stop(struct vfe_device *vfe, u8 wm)
{
	/* Disable WM */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 stride = pix->plane_fmt[0].bytesperline;

	writel_relaxed(addr, vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm));
	writel_relaxed(stride * pix->height, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
}

static u32 vfe_reg_update_bit(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	if (vfe_line_is_pix(&vfe->line[line_id]))
		return REG_UPDATE_PIX;

	return REG_UPDATE_RDI(line_id);
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update |= vfe_reg_update_bit(vfe, line_id);

	/* Enforce ordering between previous reg writes and reg update */
	wmb();

	writel_relaxed(vfe->reg_update, vfe->base + VFE_REG_UPDATE_CMD);

	/* Enforce ordering between reg update and subsequent reg writes */
	wmb();
}

static inline void vfe_reg_update_clear(struct vfe_device *vfe,
					enum vfe_line_id line_id)
{
	vfe->reg_update &= ~vfe_reg_update_bit(vfe, line_id);
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	vfe_reg_set(vfe, VFE_IRQ_MASK_0, ~0u);
	vfe_reg_set(vfe, VFE_IRQ_MASK_1, ~0u);

	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(0));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(1));
	writel_relaxed(~0u, vfe->base + VFE_BUS_IRQ_MASK(2));
}

static void vfe_isr_halt_ack(struct vfe_device *vfe)
{
	complete(&vfe->halt_complete);
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *status0, u32 *status1)
{
	*status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	*status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(*status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(*status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* Enforce ordering between IRQ Clear and Global IRQ Clear */
	wmb();
	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation = readl_relaxed(vfe->base + VFE_VIOLATION_STATUS);

	pr_err_ratelimited("VFE: violation = 0x%08x\n", violation);
}

/*
 * Titan 170 PIX path: CSID IPP -> CAMIF -> demux -> demosaic/WB -> linear
 * RGB LUT -> CST (BT.601 full range) -> MNDS -> crop/round/clamp -> FULL NV12
 * on WM3 (Y) and WM4 (CbCr), completed through bus composite group 0.
 *
 * Register layout from the stock Titan 170 kernel (cam_vfe170.h,
 * cam_vfe_bus_ver2.c) and the generated titan170_ife.h. LSC remains disabled.
 * BLS (default disabled), WB, CCM and gamma use QCIP; BHIST is optional. These
 * transport/control proofs do not establish calibrated image quality.
 */

struct vfe_pix_bayer {
	u32 code;
	u8 core_pattern;
	u8 demux_even;
	u8 demux_odd;
};

static const struct vfe_pix_bayer vfe_pix_bayer[] = {
	{ MEDIA_BUS_FMT_SRGGB10_1X10, CFG_PIXEL_PATTERN_RGRGRG, 0xc9, 0xac },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, CFG_PIXEL_PATTERN_GRGRGR, 0x9c, 0xca },
	{ MEDIA_BUS_FMT_SBGGR10_1X10, CFG_PIXEL_PATTERN_BGBGBG, 0xca, 0x9c },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, CFG_PIXEL_PATTERN_GBGBGB, 0xac, 0xc9 },
};

/* BT.601 full range RGB -> YCbCr, Q10, CST input channel order G, B, R */
static const s16 vfe_pix_cst[3][3] = {
	{  601,  117,  306 },	/* Y */
	{ -339,  512, -173 },	/* Cb */
	{ -429,  -83,  512 },	/* Cr */
};

static const struct vfe_pix_bayer *vfe_pix_find_bayer(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe_pix_bayer); i++)
		if (vfe_pix_bayer[i].code == code)
			return &vfe_pix_bayer[i];

	return NULL;
}

static void vfe_pix_scale_dir(struct vfe_device *vfe, u32 reg, u32 in, u32 out)
{
	u32 ratio = in / out;
	u32 reso = ratio < 4 ? 3 : ratio < 8 ? 2 : ratio < 16 ? 1 : 0;
	u32 phase = div_u64((u64)in << (reso + SCALE_INTERP_SHIFT), out);

	writel_relaxed((in - 1) | (out - 1) << 16, vfe->base + reg + SCALE_IMAGE_SIZE);
	writel_relaxed(phase | reso << SCALE_PHASE_INTERP_RESO,
		       vfe->base + reg + SCALE_PHASE);
	writel_relaxed(0, vfe->base + reg + SCALE_STRIPE_0);
	writel_relaxed(0, vfe->base + reg + SCALE_STRIPE_1);
	/* single stripe: no skip, no padding, input size n-1 */
	writel_relaxed(in - 1, vfe->base + reg + SCALE_PAD);
}

static void vfe_pix_scale(struct vfe_device *vfe, u32 base, u32 in_w, u32 in_h,
			  u32 out_w, u32 out_h)
{
	writel_relaxed(SCALE_CFG_H_MN_EN | SCALE_CFG_V_MN_EN,
		       vfe->base + base + SCALE_CFG);
	vfe_pix_scale_dir(vfe, base + SCALE_H, in_w, out_w);
	vfe_pix_scale_dir(vfe, base + SCALE_V, in_h, out_h);
}

/* 10-bit pipeline to 8-bit output, full output window */
static void vfe_pix_out_rnd_clamp(struct vfe_device *vfe, u32 base, u32 width,
				  u32 height, bool interleaved)
{
	writel_relaxed(OUT_CROP_EN | OUT_ROUND_EN | OUT_CLAMP_EN,
		       vfe->base + base + OUT_CROP_RND_CLAMP_CFG);
	writel_relaxed(height - 1, vfe->base + base + OUT_CROP_LINE_CFG);
	writel_relaxed(width - 1, vfe->base + base + OUT_CROP_PIXEL_CFG);
	writel_relaxed(255 << OUT_CLAMP_MAX_SHIFT, vfe->base + base + OUT_CLAMP_CFG);
	writel_relaxed((interleaved ? OUT_ROUND_INTERLEAVED : 0) |
		       OUT_ROUND_PATTERN(3) | OUT_ROUND_OFF_BITS(10 - 8),
		       vfe->base + base + OUT_ROUNDING_CFG);
}

/*
 * Linear RGB LUT: whatever the internal bit depth after demosaic, CST sees
 * a well defined 10-bit input. Each entry is a 10-bit base and 10-bit delta.
 */
static void vfe_pix_rgb_lut(struct vfe_device *vfe, const u32 gamma[3][64], u8 bank)
{
	static const u8 ram_sel[] = {
		DMI_RAM_SEL_RGBLUT_CH0_BANK0,
		DMI_RAM_SEL_RGBLUT_CH1_BANK0,
		DMI_RAM_SEL_RGBLUT_CH2_BANK0,
	};
	unsigned int c, i;

	for (c = 0; c < ARRAY_SIZE(ram_sel); c++) {
		writel_relaxed(DMI_CFG_AUTO_INC_EN | (ram_sel[c] + bank),
			       vfe->base + VFE_DMI_CFG);
		writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
		for (i = 0; i < GAMMA_LUT_ENTRIES; i++) {
			writel_relaxed(gamma[c][i],
				       vfe->base + VFE_DMI_DATA_LO);
		}
	}
	writel_relaxed(0, vfe->base + VFE_DMI_CFG);
	wmb();
	/* Drain posted DMI writes before another CPU can publish/select the bank. */
	readl(vfe->base + VFE_DMI_CFG);
}

/*
 * One auto-incremented DMI64 entry. The LO write commits {HI, LO} and
 * advances: LO-then-HI stored entry k with entry k-1's HI (GTM readback,
 * 2026-10-28; linearization HI words were zero, so it never showed).
 */
void vfe_dmi64_write(struct vfe_device *vfe, u32 lo, u32 hi)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_dmi64_write, vfe, lo, hi);
	writel(hi, vfe->base + VFE_DMI_DATA_HI);
	writel(lo, vfe->base + VFE_DMI_DATA_LO);
}

static void vfe_pix_abf_lut(struct vfe_device *vfe,
			  const struct vfe_pix_params *config, u8 bank)
{
	unsigned int i;

	writel(DMI_CFG_AUTO_INC_EN | (12 + bank), vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < ARRAY_SIZE(config->abf_lut); i++)
		writel_relaxed(config->abf_lut[i], vfe->base + VFE_DMI_DATA_LO);
	wmb();
	writel(0, vfe->base + VFE_DMI_CFG);
	readl(vfe->base + VFE_DMI_CFG);
}

static void vfe_pix_abf_registers(struct vfe_device *vfe,
				const struct vfe_pix_params *config, u8 bank)
{
	unsigned int i;

	writel_relaxed(config->abf[0] | bank << 1, vfe->base + VFE_ABF_CFG);
	for (i = 1; i < ARRAY_SIZE(config->abf); i++)
		writel_relaxed(config->abf[i], vfe->base + VFE_ABF_CHANNEL_CFG + 4 * (i - 1));
}

static void vfe_pix_linear_lut(struct vfe_device *vfe,
			       const struct vfe_pix_params *config, u8 bank)
{
	unsigned int i;

	writel(DMI_CFG_AUTO_INC_EN | (9 + bank), vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < ARRAY_SIZE(config->linear_lut); i++)
		vfe_dmi64_write(vfe, lower_32_bits(config->linear_lut[i]),
				upper_32_bits(config->linear_lut[i]));
	writel(0, vfe->base + VFE_DMI_CFG);
	readl(vfe->base + VFE_DMI_CFG);
}

static void vfe_pix_linear_registers(struct vfe_device *vfe,
				     const struct vfe_pix_params *config, u8 bank)
{
	unsigned int i;

	writel_relaxed(bank, vfe->base + VFE_LINEAR_CFG);
	/* Mirror left/right knee words for the supported single-stripe path. */
	for (i = 0; i < 32; i++)
		writel_relaxed(config->linear_knee[i % 16],
			       vfe->base + VFE_LINEAR_KNEE + 4 * i);
}

static void vfe_pix_lsc_lut(struct vfe_device *vfe,
			  const struct vfe_pix_params *config, u8 bank)
{
	unsigned int table, i;

	/* IFE single-stripe left tables: R/Gr then B/Gb, 221 32-bit words. */
	for (table = 0; table < 2; table++) {
		writel(DMI_CFG_AUTO_INC_EN | (0xe + 4 * bank + table),
		       vfe->base + VFE_DMI_CFG);
		writel(0, vfe->base + VFE_DMI_ADDR);
		for (i = 0; i < CAMSS_LSC_NODES; i++)
			writel_relaxed(config->lsc_lut[table][i], vfe->base + VFE_DMI_DATA_LO);
		wmb();
	}
	writel(0, vfe->base + VFE_DMI_CFG);
	readl(vfe->base + VFE_DMI_CFG);
}

static void vfe_pix_lsc_registers(struct vfe_device *vfe,
				const struct vfe_pix_params *config, u8 bank)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(config->lsc); i++)
		writel_relaxed(config->lsc[i] | (!i ? bank << 16 : 0),
			       vfe->base + VFE_ROLLOFF_CFG + 4 * i);
}

static void vfe_pix_gtm_lut(struct vfe_device *vfe,
			    const struct vfe_pix_params *config, u8 bank)
{
	unsigned int i;

	writel(DMI_CFG_AUTO_INC_EN | (24 + bank), vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < ARRAY_SIZE(config->gtm); i += 2)
		vfe_dmi64_write(vfe, config->gtm[i], config->gtm[i + 1]);
	writel(0, vfe->base + VFE_DMI_CFG);
	readl(vfe->base + VFE_DMI_CFG);
}

/* Allowlisted replay LUTs into the banks they name, auto-incremented. */
static void vfe_pix_iq_upload(struct vfe_device *vfe, const struct vfe_iq_replay *iq)
{
	unsigned int i, j;

	for (i = 0; i < VFE_IQ_LUTS; i++) {
		const struct vfe_iq_lut *lut = &vfe_iq_luts[i];
		const u32 *data = &iq->lut[lut->offset];
		u8 bank = (iq->banks >> lut->cls) & 1;

		if (!(iq->luts & BIT(i)))
			continue;
		writel(DMI_CFG_AUTO_INC_EN | (lut->sel + bank * lut->step),
		       vfe->base + VFE_DMI_CFG);
		writel(0, vfe->base + VFE_DMI_ADDR);
		if (lut->dmi64) {
			for (j = 0; j < lut->words; j += 2)
				vfe_dmi64_write(vfe, data[j], data[j + 1]);
		} else {
			for (j = 0; j < lut->words; j++)
				writel_relaxed(data[j], vfe->base + VFE_DMI_DATA_LO);
			wmb();
		}
	}
	writel(0, vfe->base + VFE_DMI_CFG);
	readl(vfe->base + VFE_DMI_CFG);
}

static void vfe_pix_iq_registers(struct vfe_device *vfe, const struct vfe_iq_replay *iq)
{
	unsigned int i;

	for (i = 0; i < iq->nregs; i++)
		writel_relaxed(iq->reg[i][1], vfe->base + iq->reg[i][0]);
}

/*
 * Debug readback before the first SOF: every allowlisted IQ register, the
 * video scaler/output windows and the replay's own LUT banks, as trace
 * events (sel 0 = MMIO offset). Never while streaming: earlier broad reads
 * during capture perturbed images.
 */
static void vfe_pix_iq_readback(struct vfe_device *vfe, const struct vfe_iq_replay *iq)
{
	static const u16 extra[][2] = {
		{ 0x040, 0x04c }, { 0xa3c, 0xa90 }, { 0xe0c, 0xe3c },
		{ 0xab8, 0xad8 }, { 0xc0c, 0xc0c }, { 0xc98, 0xc98 },
		{ 0xd60, 0xd7c }, { 0xd84, 0xd9c }, { 0xda4, 0xdbc },
		{ 0xdc4, 0xddc }, { 0xde4, 0xdfc },
	};
	unsigned int i, j;
	u32 off;

	for (i = 0; i < vfe_iq_nranges; i++)
		for (off = vfe_iq_ranges[i][0]; off <= vfe_iq_ranges[i][1]; off += 4)
			trace_camss_iq_reg(vfe->id, 0, off, readl_relaxed(vfe->base + off));
	for (i = 0; i < ARRAY_SIZE(extra); i++)
		for (off = extra[i][0]; off <= extra[i][1]; off += 4)
			trace_camss_iq_reg(vfe->id, 0, off, readl_relaxed(vfe->base + off));
	for (i = 0; i < VFE_IQ_LUTS; i++) {
		const struct vfe_iq_lut *lut = &vfe_iq_luts[i];
		u8 sel = lut->sel + ((iq->banks >> lut->cls) & 1) * lut->step;

		if (!(iq->luts & BIT(i)))
			continue;
		writel(DMI_CFG_AUTO_INC_EN | sel, vfe->base + VFE_DMI_CFG);
		writel(0, vfe->base + VFE_DMI_ADDR);
		for (j = 0; j < lut->words; j += lut->dmi64 ? 2 : 1) {
			trace_camss_iq_reg(vfe->id, sel, j,
					   readl(vfe->base + VFE_DMI_DATA_LO));
			if (lut->dmi64)
				trace_camss_iq_reg(vfe->id, sel, j + 1,
						   readl(vfe->base + VFE_DMI_DATA_HI));
		}
	}
	writel(0, vfe->base + VFE_DMI_CFG);
	readl(vfe->base + VFE_DMI_CFG);
}

static void vfe_pix_config(struct vfe_device *vfe, const struct vfe_pix_bayer *bayer,
			   u32 w, u32 h, u32 ow, u32 oh,
			   const struct vfe_pix_params *params)
{
	unsigned int i;

	/* clock gating off for bring-up, as the stock HAL does */
	for (i = 0; i < 5; i++)
		writel_relaxed(~0u, vfe->base + VFE_MODULE_CGC_OVERRIDE(i));

	writel_relaxed(bayer->core_pattern, vfe->base + VFE_CORE_CFG);

	/* CAMIF: whole frame, no subsampling */
	writel_relaxed(CMD_CLEAR_CAMIF_STATUS, vfe->base + VFE_CAMIF_CMD);
	writel_relaxed(0xf | 0xf << 8, vfe->base + VFE_CAMIF_SKIP_PERIOD);
	writel_relaxed(1, vfe->base + VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed(0x00140014, vfe->base + VFE_CAMIF_EPOCH_IRQ);
	writel_relaxed(w - 1, vfe->base + VFE_CAMIF_RAW_CROP_WIDTH_CFG);
	writel_relaxed(h - 1, vfe->base + VFE_CAMIF_RAW_CROP_HEIGHT_CFG);
	writel_relaxed(CFG_VFE_OUTPUT_EN | CFG_BUS_OUTPUT_EN | CFG_RAW_CROP_EN,
		       vfe->base + VFE_CAMIF_CFG);

	/* demux: Bayer period 1, unity gains, no black level */
	writel_relaxed(1, vfe->base + VFE_DEMUX_CFG);
	writel_relaxed(DEMUX_GAIN_UNITY | DEMUX_GAIN_UNITY << 16,
		       vfe->base + VFE_DEMUX_GAIN_0);
	writel_relaxed(DEMUX_GAIN_UNITY | DEMUX_GAIN_UNITY << 16,
		       vfe->base + VFE_DEMUX_GAIN_1);
	writel_relaxed(DEMUX_GAIN_UNITY | DEMUX_GAIN_UNITY << 16,
		       vfe->base + VFE_DEMUX_RIGHT_GAIN_0);
	writel_relaxed(DEMUX_GAIN_UNITY | DEMUX_GAIN_UNITY << 16,
		       vfe->base + VFE_DEMUX_RIGHT_GAIN_1);
	writel_relaxed(bayer->demux_even, vfe->base + VFE_DEMUX_EVEN_CFG);
	writel_relaxed(bayer->demux_odd, vfe->base + VFE_DEMUX_ODD_CFG);
	if (params->mask & VFE_PARAMS_DEMUX)
		for (i = 0; i < ARRAY_SIZE(params->demux); i++)
			writel_relaxed(params->demux[i], vfe->base + VFE_DEMUX_CFG + 4 * i);
	if (params->mask & VFE_PARAMS_BPC)
		for (i = 0; i < ARRAY_SIZE(params->bpc); i++)
			writel_relaxed(params->bpc[i], vfe->base + VFE_BPC_CFG + 4 * i);

	for (i = 0; i < ARRAY_SIZE(params->bls); i++)
		writel_relaxed(params->bls[i], vfe->base + VFE_BLS_CFG + 4 * i);
	if (params->mask & VFE_PARAMS_GTM) {
		vfe_pix_gtm_lut(vfe, params, 0);
		writel_relaxed(0, vfe->base + VFE_GTM_CFG);
	}
	if (params->mask & VFE_PARAMS_ABF) {
		vfe_pix_abf_lut(vfe, params, 0);
		vfe_pix_abf_registers(vfe, params, 0);
	}
	if (params->linear_enabled) {
		vfe_pix_linear_lut(vfe, params, 0);
		vfe_pix_linear_registers(vfe, params, 0);
	}
	if (params->lsc_enabled) {
		vfe_pix_lsc_lut(vfe, params, 0);
		vfe_pix_lsc_registers(vfe, params, 0);
	}

	/* demosaic with its reset interpolation defaults, unity WB */
	writel_relaxed(DEMO_CFG_DYN_G_CLAMP_EN, vfe->base + VFE_DEMO_CFG);
	writel_relaxed(0x00008000, vfe->base + VFE_DEMO_INTERP_COEFF_CFG);
	writel_relaxed(0x08000066, vfe->base + VFE_DEMO_INTERP_CLASSIFIER_0);
	writel_relaxed(params->wb[0] | params->wb[1] << 16,
		       vfe->base + VFE_DEMO_WB_LEFT_CFG_0);
	writel_relaxed(params->wb[2], vfe->base + VFE_DEMO_WB_LEFT_CFG_1);
	writel_relaxed(0, vfe->base + VFE_DEMO_WB_LEFT_OFFSET_CFG_0);
	writel_relaxed(0, vfe->base + VFE_DEMO_WB_LEFT_OFFSET_CFG_1);

	vfe_pix_rgb_lut(vfe, params->gamma, 0);
	writel_relaxed(0, vfe->base + VFE_RGB_LUT_CFG);
	/* Single stripe, GBR row-major matrix; offsets are validated zero. */
	for (i = 0; i < 9; i++)
		writel_relaxed(params->ccm[i], vfe->base + 0x760 + 4 * i);
	for (i = 0; i < 3; i++)
		writel_relaxed(0, vfe->base + 0x784 + 4 * i);
	writel_relaxed(params->qfactor, vfe->base + 0x790);

	for (i = 0; i < 3; i++) {
		u32 ch = VFE_COLOR_XFORM_CH(i);

		writel_relaxed((vfe_pix_cst[i][0] & 0x1fff) |
			       (vfe_pix_cst[i][1] & 0x1fff) << 16,
			       vfe->base + ch + CST_COEFF_CFG_0);
		writel_relaxed(vfe_pix_cst[i][2] & 0x1fff,
			       vfe->base + ch + CST_COEFF_CFG_1);
		/* chroma centred at 512 in the 10-bit domain */
		writel_relaxed((i ? 512 : 0) << 16, vfe->base + ch + CST_OFFSET_CFG);
		writel_relaxed(1023 << 16, vfe->base + ch + CST_CLAMP_CFG);
	}

	/* Single-stripe MN scale to the source pad, chroma 4:2:0 */
	vfe_pix_scale(vfe, VFE_SCALE_VID_Y, w, h, ow, oh);
	vfe_pix_scale(vfe, VFE_SCALE_VID_CBCR, w, h, ow / 2, oh / 2);

	/* chroma is interleaved CbCr: ow samples per line, oh / 2 lines */
	vfe_pix_out_rnd_clamp(vfe, VFE_FULL_OUT_Y, ow, oh, false);
	vfe_pix_out_rnd_clamp(vfe, VFE_FULL_OUT_C, ow, oh / 2, true);

	writel_relaxed(LENS_EN_DEMUX | LENS_EN_DEMO |
		       (params->mask & VFE_PARAMS_BPC ? LENS_EN_BPC : 0) |
		       (params->mask & VFE_PARAMS_ABF ? LENS_EN_ABF : 0) |
		       (params->lsc_enabled ? LENS_EN_LSC : 0) |
		       (params->linear_enabled ? LENS_EN_LINEAR : 0) |
		       (params->bls_enabled ? LENS_EN_BLS : 0),
		       vfe->base + VFE_MODULE_LENS_EN);
	writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
	writel_relaxed(COLOR_EN_RGB_LUT | (params->ccm_enabled ? COLOR_EN_CCM : 0) |
		       (params->gtm_enabled ? COLOR_EN_GTM : 0),
		       vfe->base + VFE_MODULE_COLOR_EN);
	writel_relaxed(ZOOM_EN_CST | ZOOM_EN_SCALE_VID | ZOOM_EN_CROP_VID,
		       vfe->base + VFE_MODULE_ZOOM_EN);
}

static void vfe_pix_wm_config(struct vfe_device *vfe, u8 wm, u32 width,
			     u32 height, u32 stride)
{
	writel_relaxed(0xf, vfe->base + VFE_BUS_WM_BURST_LIMIT(wm));
	writel_relaxed(width, vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
	writel_relaxed(height, vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
	writel_relaxed(PACKER_FMT_PLAIN_8_LSB_MSB_10,
		       vfe->base + VFE_BUS_WM_PACKER_CFG(wm));
	writel_relaxed(stride, vfe->base + VFE_BUS_WM_STRIDE(wm));
	writel_relaxed(stride * height, vfe->base + VFE_BUS_WM_FRAME_INC(wm));
	/* every frame written, every frame signalled */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_FRAMEDROP_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_FRAMEDROP_PATTERN(wm));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PERIOD(wm));
	writel_relaxed(1, vfe->base + VFE_BUS_WM_IRQ_SUBSAMPLE_PATTERN(wm));
}

/*
 * Stock IFE DS4/DS16 pyramid (stock registers of streams on one IFE): two 4:1
 * stages after the video scaler, packed PD10 by R2PD.
 * PD10 is 8 bytes per 2x2 block, so a write-master line holds two image
 * rows: width = pixels * 4 bytes, height = rows / 2, as cam_vfe_bus_ver2.c.
 * Strides and slice heights are stock IPE_RT's (1536x136, 384x36 at
 * 1440x1080; 1920x180, 576x48 at 1920x1440): bytes rounded up to a
 * multiple of 192, lines to 4. A quarter with an odd number of rows gets one
 * more, as stock has it: 3024 rows make 756 and 190, 720 make 180 and 46.
 * The scaler adds that row, nearly the same as its last one.
 */
struct vfe_pix_ds {
	u32 w, h, bytes, stride, lines;
};

static int vfe_pix_ds_geometry(u32 ow, u32 oh, struct vfe_pix_ds ds[2])
{
	unsigned int i;

	ds[0].w = ow / 4;
	ds[0].h = oh / 4;
	ds[1].w = DIV_ROUND_UP(ds[0].w, 4);
	ds[1].h = round_up(DIV_ROUND_UP(ds[0].h, 4), 2);
	for (i = 0; i < 2; i++) {
		if (ds[i].w % 2 || ds[i].h % 2)
			return -EINVAL;
		ds[i].bytes = ALIGN(ds[i].w * 4, 16);
		ds[i].stride = roundup(ds[i].bytes, 192);
		ds[i].lines = ALIGN(ds[i].h / 2, 4);
	}
	return ow % 16 || oh % 8 ? -EINVAL : 0;
}

/*
 * The pyramid follows the NV12 planes, each image page aligned. It is optional:
 * without room for it in the buffer, or for a size the scalers cannot halve, a
 * stream has the NV12 planes only. Returns the bytes in use.
 */
static size_t vfe_pix_ds_layout(u32 ow, u32 oh, size_t nv12, size_t room,
				struct vfe_pix_ds ds[2], u32 offset[2])
{
	size_t size;

	if (vfe_pix_ds_geometry(ow, oh, ds))
		return nv12;
	size = ALIGN(ALIGN(nv12, PAGE_SIZE) + ds[0].stride * ds[0].lines, PAGE_SIZE) +
	       ds[1].stride * ds[1].lines;
	if (size > room)
		return nv12;
	offset[0] = ALIGN(nv12, PAGE_SIZE);
	offset[1] = size - ds[1].stride * ds[1].lines;
	return size;
}

static void vfe_pix_ds_config(struct vfe_device *vfe, u32 ow, u32 oh,
			      const struct vfe_pix_ds ds[2])
{
	/* Stage inputs: the video output, then the DS4 output. */
	const u32 in_w[2] = { ow, ds[0].w }, in_h[2] = { oh, ds[0].h };
	/* Stock flush pace counts 3 and 15; R2PD pack mode 0. */
	const u32 pace[2] = { 3 << 8, 15 << 8 };
	unsigned int n, c;
	u32 base;

	for (n = 0; n < 2; n++) {
		writel_relaxed(in_h[n] << 16 | pace[n], vfe->base + VFE_DS_4TO1_CFG(n));
		writel_relaxed(VFE_DS_COEFF_STOCK, vfe->base + VFE_DS_4TO1_CFG(n) + 4);
		writel_relaxed(in_h[n] / 2 << 16 | pace[n], vfe->base + VFE_DS_4TO1_CFG(n) + 8);
		writel_relaxed(pace[n], vfe->base + VFE_DS_4TO1_CFG(n) + 12);
		for (c = 0; c < 2; c++) {
			base = VFE_DS_CROP(n, c);
			if (!n) {
				writel_relaxed((in_h[n] >> c) - 1,
					       vfe->base + base + DS_CROP_PRE_LINE);
				writel_relaxed(in_w[n] - 1, vfe->base + base + DS_CROP_PRE_PIXEL);
			}
			writel_relaxed(OUT_CROP_EN | OUT_ROUND_EN | OUT_CLAMP_EN,
				       vfe->base + base + DS_CROP_RND_CLAMP);
			writel_relaxed((ds[n].h >> c) - 1, vfe->base + base + DS_CROP_LINE);
			writel_relaxed(ds[n].w - 1, vfe->base + base + DS_CROP_PIXEL);
			/* 10-bit PD10 output: no round-off bits, clamp 1023 */
			writel_relaxed(1023 << OUT_CLAMP_MAX_SHIFT, vfe->base + base + DS_CROP_CLAMP);
			writel_relaxed((c ? OUT_ROUND_INTERLEAVED : 0) | OUT_ROUND_PATTERN(3),
				       vfe->base + base + DS_CROP_ROUNDING);
		}
		vfe_pix_wm_config(vfe, VFE_PIX_WM_DS(n), ds[n].bytes, ds[n].h / 2,
				  ds[n].stride);
		writel_relaxed(PACKER_FMT_PLAIN_128,
			       vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_PIX_WM_DS(n)));
		writel_relaxed(ds[n].stride * ds[n].lines,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_PIX_WM_DS(n)));
	}
	vfe_reg_set(vfe, VFE_MODULE_ZOOM_EN, ZOOM_EN_DS);
}

/* Program an image frame's plane addresses into the next slot of both WMs */
static void vfe_pix_queue_addr(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			       u8 idx)
{
	dma_addr_t y = ring->frame[idx].dma;

	writel_relaxed(y, vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_Y));
	writel_relaxed(y + ring->line->output.pix.c_offset,
		       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_C));
	trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			     VFE_PIX_WM_Y, idx, y);
	trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			     VFE_PIX_WM_C, idx, y + ring->line->output.pix.c_offset);
	if (ring->line->output.pix.ds_offset[0]) {
		writel_relaxed(y + ring->line->output.pix.ds_offset[0],
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_DS(0)));
		writel_relaxed(y + ring->line->output.pix.ds_offset[1],
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_DS(1)));
	}
}

static void vfe_pix_image_stop(struct vfe_device *vfe, struct vfe_pix_ring *ring)
{
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_Y));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_C));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(0)));
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(1)));
}

/* Stats are a frame-mode PLAIN64 stream, not NV12 scanlines. */
static void vfe_bhist_queue_addr(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			       u8 idx)
{
	writel_relaxed(ring->frame[idx].dma,
		       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_STATS_WM));
	trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			     VFE_STATS_WM, idx, ring->frame[idx].dma);
	if (vfe_stats_has_bg())
		writel_relaxed(ring->frame[idx].dma + VFE_STATS_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_BG_WM));
	if (vfe_stats_has_bg())
		trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
				     VFE_BG_WM, idx, ring->frame[idx].dma + VFE_STATS_DMA_SIZE);
	if (vfe170_3a) {
		writel_relaxed(ring->frame[idx].dma + VFE_HDR_BE_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_HDR_BE_WM));
		writel_relaxed(ring->frame[idx].dma + VFE_HDR_BHIST_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_HDR_BHIST_WM));
		trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			VFE_HDR_BE_WM, idx, ring->frame[idx].dma + VFE_HDR_BE_OFFSET);
		trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			VFE_HDR_BHIST_WM, idx, ring->frame[idx].dma + VFE_HDR_BHIST_OFFSET);
	}
	if (vfe_stats_has_tl()) {
		writel_relaxed(ring->frame[idx].dma + VFE_TL_BG_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_TL_BG_WM));
		trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			VFE_TL_BG_WM, idx, ring->frame[idx].dma + VFE_TL_BG_OFFSET);
	}
	if (ring->line->stats.baf_on) {
		writel_relaxed(ring->frame[idx].dma + VFE_BAF_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_BAF_WM));
		trace_camss_pix_addr(vfe->id, ring->line->output.pix.generation,
			VFE_BAF_WM, idx, ring->frame[idx].dma + VFE_BAF_OFFSET);
	}

}

static void vfe_bhist_stop(struct vfe_device *vfe, struct vfe_pix_ring *ring)
{
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_STATS_WM));
	if (vfe_stats_has_bg())
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_BG_WM));
	if (vfe170_3a) {
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BE_WM));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BHIST_WM));
	}
	if (vfe_stats_has_tl())
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_TL_BG_WM));
	if (ring->line->stats.baf_on)
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_BAF_WM));
	writel_relaxed(0, vfe->base + VFE_BUS_COMP_MASK(VFE_STATS_COMP_GRP));
	writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
}

/* Keep both the ROI origin and cell dimensions on the Bayer period. */
static int vfe_grid_geometry(struct vfe_bg_geometry *grid, u32 width, u32 height,
			     u32 cols, u32 rows)
{
	u32 cell_w = round_down(width / cols, 2);
	u32 cell_h = round_down(height / rows, 2);

	if (cell_w < 2 || cell_h < 2)
		return -EINVAL;

	grid->left = round_down((width - cell_w * cols) / 2, 2);
	grid->top = round_down((height - cell_h * rows) / 2, 2);
	grid->region_width = cell_w;
	grid->region_height = cell_h;
	return 0;
}

static int vfe_bg_geometry(struct vfe_bg_geometry *grid, u32 width, u32 height)
{
	return vfe_grid_geometry(grid, width, height, VFE_BG_COLS, VFE_BG_ROWS);
}

enum vfe_bg_source {
	VFE_BG_SOURCE_UNVERIFIED,
	VFE_BG_SOURCE_SC7180,
	VFE_BG_SOURCE_SM7150,
};

static enum vfe_bg_source vfe_bg_source(const struct camss *camss)
{
	if (camss->res->version == CAMSS_7150)
		return VFE_BG_SOURCE_SM7150;
	if (of_device_is_compatible(camss->dev->of_node, "qcom,sc7180-camss"))
		return VFE_BG_SOURCE_SC7180;
	return VFE_BG_SOURCE_UNVERIFIED;
}

/*
 * Source modes whose grid was measured against a sensor colour-bar pattern:
 * 14-bit samples after BLS, semantic R/B/Gr/Gb channels for this Bayer code.
 */
static bool vfe_bg_mode_verified(enum vfe_bg_source source, u32 code,
				 u32 width, u32 height)
{
	switch (source) {
	case VFE_BG_SOURCE_SC7180:
		/* The A52 2000x1128 mode, measured with bars and fade. */
		return code == MEDIA_BUS_FMT_SGRBG10_1X10 &&
		       width == 2000 && height == 1128;
	case VFE_BG_SOURCE_SM7150:
		/*
		 * Pixel 4a IMX363 4032x3024, its 2x2 binned 2016x1512 and the
		 * binned 16:9 2016x1136, its unbinned 16:9 4032x2272, and IMX355
		 * 3280x2464 and its 3264x2448 crop at (8, 8) and 1920x1080 crop
		 * at (680, 692).
		 */
		return code == MEDIA_BUS_FMT_SRGGB10_1X10 &&
		       ((width == 4032 && height == 3024) ||
			(width == 2016 && height == 1512) ||
			(width == 2016 && height == 1136) ||
			(width == 4032 && height == 2272) ||
			(width == 3280 && height == 2464) ||
			(width == 3264 && height == 2448) ||
			(width == 1920 && height == 1080));
	default:
		return false;
	}
}

static void vfe_bg_capture_snapshot(struct vfe_stats *stats,
				    enum vfe_bg_source source,
				    u32 code, u32 width, u32 height)
{
	stats->bg_mbus_code = code;
	stats->bg_scale_verified = !vfe170_3a &&
		vfe_bg_mode_verified(source, code, width, height);
}

/* Half a region as the hardware writes it: R, B, Gr, Gb of the normal or saturated pixels. */
struct vfe_bg_half {
	u32 sum[4];
	u16 cnt[4];
};

static_assert(2 * sizeof(struct vfe_bg_half) == sizeof(struct camss_ife_bg_region_stats));

static void vfe_bg_add_half(struct vfe_bg_half *dst, const u8 *src)
{
	unsigned int i;

	for (i = 0; i < 4; i++) {
		dst->sum[i] += get_unaligned_le32(src + 4 * i) & GENMASK(29, 0);
		dst->cnt[i] += get_unaligned_le16(src + 16 + 2 * i);
	}
}

static void vfe_bg_serialize(struct camss_stats_awb_bg *dst, const u8 *src,
			     const struct vfe_stats *stats, u16 type)
{
	bool tl = type == CAMSS_STATS_TL_BG_EXPERIMENTAL;
	bool sat = type == CAMSS_STATS_AWB_BG_SAT_EXPERIMENTAL;
	bool halves = !vfe170_3a && !tl;
	unsigned int i, n = tl ? VFE_TL_BG_REGIONS : VFE_BG_REGIONS;
	const struct vfe_bg_geometry *grid;

	/* The caller zeroes the entire container, including all saturated fields. */
	dst->header.type = type;
	dst->header.size = tl ? VFE_TL_BG_BLOCK_SIZE : VFE_BG_BLOCK_SIZE;
	/* Use only the source/mode qualification frozen before DMA starts. */
	if (stats->bg_scale_verified)
		dst->sample_bits = 14;
	else
		dst->config_flags = CAMSS_AWB_BG_SCALE_UNVERIFIED;
	dst->mbus_code = stats->bg_mbus_code;
	grid = tl ? &stats->tl : &stats->bg;
	dst->left = vfe170_3a ? 0 : grid->left;
	dst->top = vfe170_3a ? 0 : grid->top;
	dst->columns = tl ? VFE_TL_BG_COLS : VFE_BG_COLS;
	dst->rows = tl ? VFE_TL_BG_ROWS : VFE_BG_ROWS;
	dst->region_width = vfe170_3a ? (tl ? 144 : 72) : grid->region_width;
	dst->region_height = vfe170_3a ? (tl ? 144 : 72) : grid->region_height;
	for (i = 0; i < 4; i++)
		dst->high[i] = sat ? VFE_BG_SATURATION : (!vfe170_3a || tl) ? 0x3fff :
			type == CAMSS_STATS_HDR_BE_EXPERIMENTAL ? 0x3f9d : 0x3c3f;
	dst->sample_pattern = 0xffff;
	for (i = 0; i < n; i++, src += halves ? 48 : 24) {
		struct vfe_bg_half *r = (struct vfe_bg_half *)&dst->regions[i];

		vfe_bg_add_half(r, src);
		if (halves)
			vfe_bg_add_half(sat ? r + 1 : r, src + 24);
	}
}

static int vfe_bhist_copy(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			struct vfe_pix_frame *frame, struct camss_buffer *buf)
{
	struct vfe_bhist_buffer *dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
	const __le32 *src = frame->cpu;
	size_t size = vfe_stats_payload_size();
	bool baf = vfe170_baf && ring->line->stats.baf_on;
	unsigned int i;
	int ret;

	if (!dst || vb2_plane_size(&buf->vb.vb2_buf, 0) < size)
		return -EINVAL;
	/* Buffers are sized for titan170_baf; only a BAF stream carries the block. */
	if (vfe170_baf && !baf)
		size -= VFE_BAF_BLOCK_SIZE;
	memset(dst, 0, size);
	dst->version = V4L2_ISP_PARAMS_VERSION_V1;
	dst->data_size = size - 8;
	dst->header.type = vfe170_3a ? CAMSS_STATS_STOCK_BHIST_EXPERIMENTAL :
		VFE_STATS_BHIST;
	dst->header.size = sizeof(dst->header) + sizeof(dst->bins);
	for (i = 0; i < VFE_STATS_BINS; i++)
		dst->bins[i] = le32_to_cpu(src[i]);
	if (vfe_stats_has_bg())
		vfe_bg_serialize((void *)(dst + 1), frame->cpu + VFE_STATS_DMA_SIZE,
				 &ring->line->stats,
				 CAMSS_STATS_AWB_BG_EXPERIMENTAL);
	if (vfe170_3a) {
		struct camss_stats_awb_bg *be = (void *)(dst + 1) + VFE_BG_BLOCK_SIZE;
		struct camss_stats_hdr_bhist *hist = (void *)be + VFE_BG_BLOCK_SIZE;
		const u8 *raw = frame->cpu + VFE_HDR_BHIST_OFFSET;
		unsigned int ch;

		vfe_bg_serialize(be, frame->cpu + VFE_HDR_BE_OFFSET,
				 &ring->line->stats,
				 CAMSS_STATS_HDR_BE_EXPERIMENTAL);
		hist->header.type = CAMSS_STATS_HDR_BHIST_EXPERIMENTAL;
		hist->header.size = sizeof(*hist);
		hist->stats_cfg = VFE_STOCK_STATS_CFG;
		hist->mbus_code = ring->line->stats.bg_mbus_code;
		hist->width = 4624;
		hist->height = 3468;
		for (i = 0; i < 256; i++)
			for (ch = 0; ch < 3; ch++, raw += 4)
				hist->bins[i][ch] = get_unaligned_le32(raw) & GENMASK(24, 0);
		if (vfe_stats_has_tl())
			vfe_bg_serialize((void *)(hist + 1), frame->cpu + VFE_TL_BG_OFFSET,
					 &ring->line->stats,
					 CAMSS_STATS_TL_BG_EXPERIMENTAL);
	} else if (vfe_stats_has_tl()) {
		vfe_bg_serialize((void *)(dst + 1) + VFE_BG_BLOCK_SIZE,
				 frame->cpu + VFE_TL_BG_OFFSET, &ring->line->stats,
				 CAMSS_STATS_TL_BG_EXPERIMENTAL);
	}
	if (vfe_stats_has_sat())
		vfe_bg_serialize((void *)(dst + 1) + VFE_BG_BLOCK_SIZE +
				 (vfe_stats_has_tl() ? VFE_TL_BG_BLOCK_SIZE : 0),
				 frame->cpu + VFE_STATS_DMA_SIZE, &ring->line->stats,
				 CAMSS_STATS_AWB_BG_SAT_EXPERIMENTAL);
	if (baf) {
		ret = vfe_baf_serialize((void *)dst + size - VFE_BAF_BLOCK_SIZE,
					frame->cpu + VFE_BAF_OFFSET,
					&ring->line->stats.baf,
					ring->line->stats.bg_mbus_code);
		if (ret)
			return ret;
	}
	vb2_set_plane_payload(&buf->vb.vb2_buf, 0, size);
	return 0;
}

static const struct vfe_pix_ring_ops vfe_bhist_ops = {
	.queue_addr = vfe_bhist_queue_addr,
	.stop = vfe_bhist_stop,
	.copy = vfe_bhist_copy,
};

/* The offset counts pixels, the size 2x2 quads minus one, as in the stock HAL. */
static void vfe_bhist_area(struct vfe_device *vfe, u32 left, u32 top, u32 w, u32 h)
{
	writel_relaxed(left | top << 16, vfe->base + VFE_BHIST_OFFSET);
	writel_relaxed((w / 2 - 1) | (h / 2 - 1) << 16,
		       vfe->base + VFE_BHIST_COUNT);
}

static void vfe_bhist_config(struct vfe_device *vfe, u32 w, u32 h)
{
	unsigned int i, sel;

	/* The stock init packet clears the 1024-entry BHIST RAM through DMI. */
	writel_relaxed(DMI_CFG_AUTO_INC_EN | 0x3a, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < VFE_STATS_BINS; i++)
		writel_relaxed(0, vfe->base + VFE_DMI_DATA_LO);
	writel_relaxed(0, vfe->base + VFE_DMI_CFG);

	if (vfe170_3a) {
		/* Four 256-entry HDR-BHIST RAMs, including the hardware X bank. */
		for (sel = 0x36; sel <= 0x39; sel++) {
			writel_relaxed(DMI_CFG_AUTO_INC_EN | sel, vfe->base + VFE_DMI_CFG);
			writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
			for (i = 0; i < 256; i++)
				writel_relaxed(0, vfe->base + VFE_DMI_DATA_LO);
		}
		writel_relaxed(0, vfe->base + VFE_DMI_CFG);
	}
	/* Stock profile preserves nonuniform BHIST and the shared colour path. */
	writel_relaxed(vfe170_3a ? VFE_STOCK_STATS_CFG : BIT(4),
		       vfe->base + VFE_STATS_CFG);
	vfe_bhist_area(vfe, 0, 0, w, h);
	vfe_pix_wm_config(vfe, VFE_STATS_WM, 0, 0, VFE_STATS_DMA_SIZE);
	writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_STATS_WM));
	writel_relaxed(VFE_STATS_DMA_SIZE,
		       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_STATS_WM));
	if (vfe_stats_has_bg()) {
		const struct vfe_bg_geometry *bg = &vfe->line[VFE_LINE_PIX].stats.bg;

		u32 high = vfe170_3a ? 0x3c3f : VFE_BG_SATURATION;

		/* R/B/Gr/Gb sums, no Y or output shift. Stock splits off the saturated pixels. */
		writel_relaxed(vfe170_3a ? 0 : bg->left | bg->top << 16,
			       vfe->base + 0xbc8);
		writel_relaxed((VFE_BG_COLS - 1) | (VFE_BG_ROWS - 1) << 16,
			       vfe->base + 0xbcc);
		writel_relaxed(vfe170_3a ? 71 | 71 << 16 :
			       (bg->region_width - 1) | (bg->region_height - 1) << 16,
			       vfe->base + 0xbd0);
		writel_relaxed(high | high << 16, vfe->base + 0xbd4);
		writel_relaxed(high | high << 16, vfe->base + 0xbd8);
		writel_relaxed(0, vfe->base + 0xbdc);
		writel_relaxed(0, vfe->base + 0xbe0);
		writel_relaxed(0, vfe->base + 0xc14);
		writel_relaxed(vfe170_3a ? 0xffff00 : 0xffff01, vfe->base + 0xcb0);
		vfe_pix_wm_config(vfe, VFE_BG_WM, 0, 0, VFE_BG_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_BG_WM));
		writel_relaxed(VFE_BG_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_BG_WM));
	}
	if (vfe170_3a) {
		/* Merge stock left 38 and right 26 columns into one 64x48 grid. */
		writel_relaxed(0, vfe->base + 0xab8);
		writel_relaxed(63 | 47 << 16, vfe->base + 0xabc);
		writel_relaxed(71 | 71 << 16, vfe->base + 0xac0);
		writel_relaxed(0x3f9d3f9d, vfe->base + 0xac4);
		writel_relaxed(0x3f9d3f9d, vfe->base + 0xac8);
		writel_relaxed(0, vfe->base + 0xacc);
		writel_relaxed(0, vfe->base + 0xad0);
		writel_relaxed(0x03c96260, vfe->base + 0xc0c);
		writel_relaxed(0xffff00, vfe->base + 0xc98);
		writel_relaxed(0, vfe->base + 0xad4);
		writel_relaxed((w / 2 - 1) | (h / 2 - 1) << 16, vfe->base + 0xad8);
		vfe_pix_wm_config(vfe, VFE_HDR_BE_WM, 0, 0, VFE_BG_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_HDR_BE_WM));
		writel_relaxed(VFE_BG_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_HDR_BE_WM));
		vfe_pix_wm_config(vfe, VFE_HDR_BHIST_WM, 0, 0, VFE_HDR_BHIST_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_HDR_BHIST_WM));
		writel_relaxed(VFE_HDR_BHIST_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_HDR_BHIST_WM));
	}
	if (vfe->line[VFE_LINE_PIX].stats.baf_on) {
		vfe_pix_wm_config(vfe, VFE_BAF_WM, 0, 0, VFE_BAF_DMA_SIZE);
		/* STATS_BF: WM14, PACKER_FMT_PLAIN_64 = 0xA (cam_vfe_bus_ver2.c) */
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_BAF_WM));
		writel_relaxed(VFE_BAF_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_BAF_WM));
	}
	if (vfe_stats_has_tl()) {
		const struct vfe_bg_geometry *tl = &vfe->line[VFE_LINE_PIX].stats.tl;

		/* Stock splits 18/14 columns over two IFEs; one IFE takes all 32. */
		writel_relaxed(vfe170_3a ? 0 : tl->left | tl->top << 16, vfe->base + 0xbac);
		writel_relaxed((VFE_TL_BG_COLS - 1) | (VFE_TL_BG_ROWS - 1) << 16,
			       vfe->base + 0xbb0);
		writel_relaxed(vfe170_3a ? 143 | 143 << 16 :
			       (tl->region_width - 1) | (tl->region_height - 1) << 16,
			       vfe->base + 0xbb4);
		writel_relaxed(0x3fff3fff, vfe->base + 0xbb8);
		writel_relaxed(0x3fff3fff, vfe->base + 0xbbc);
		writel_relaxed(0, vfe->base + 0xbc0);
		writel_relaxed(0, vfe->base + 0xbc4);
		writel_relaxed(0, vfe->base + 0xc10);
		writel_relaxed(0xffff00, vfe->base + 0xcac);
		vfe_pix_wm_config(vfe, VFE_TL_BG_WM, 0, 0, VFE_TL_BG_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_TL_BG_WM));
		writel_relaxed(VFE_TL_BG_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_TL_BG_WM));
	}

}

/* A free staging frame for the hardware, else the drop frame. Locked. */
static u8 vfe_pix_take_frame(struct vfe_pix_ring *ring)
{
	unsigned long idx = find_first_bit(&ring->free, VFE_PIX_STAGING_NUM);

	if (idx >= VFE_PIX_STAGING_NUM)
		return VFE_PIX_DROP;

	clear_bit(idx, &ring->free);
	return idx;
}

/* Delivery runs: the line is on and its completions are trusted. Locked. */
static bool vfe_pix_delivering(struct vfe_output *output)
{
	return output->state == VFE_OUTPUT_ON && !output->pix.faulted;
}

static void *vfe_pix_frame_vmap(struct device *dev, size_t size, struct sg_table *sgt)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_vmap, dev, size, sgt);

	return dma_vmap_noncontiguous(dev, size, sgt);
}

/* DMA frame lifetime, KUnit static stub points */
static int vfe_pix_frame_alloc(struct vfe_device *vfe, size_t size,
			       struct vfe_pix_frame *f)
{
	struct device *dev = vfe->camss->dev;
	struct sg_table *sgt;
	dma_addr_t dma;
	void *cpu;
	int ret = -ENOMEM;

	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_alloc, vfe, size, f);

	if (!size)
		return -EINVAL;

	/* The SMMU supplies a contiguous DMA address without contiguous pages. */
	/* Padding and lost frames reach user space: no old memory in them. */
	sgt = dma_alloc_noncontiguous(dev, size, DMA_FROM_DEVICE,
				      GFP_KERNEL | __GFP_ZERO, 0);
	if (!sgt)
		return -ENOMEM;

	dma = sg_dma_address(sgt->sgl);
	if (sgt->nents != 1 || sg_dma_len(sgt->sgl) < size ||
	    dma > U32_MAX || size - 1 > U32_MAX - dma) {
		ret = -EOVERFLOW;
		goto free_sgt;
	}

	cpu = vfe_pix_frame_vmap(dev, size, sgt);
	if (!cpu)
		goto free_sgt;

	f->cpu = cpu;
	f->dma = dma;
	f->sgt = sgt;
	return 0;

free_sgt:
	dma_free_noncontiguous(dev, size, sgt, DMA_FROM_DEVICE);
	return ret;
}

static void vfe_pix_frame_free(struct vfe_device *vfe, size_t size,
			       struct vfe_pix_frame *f)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_free, vfe, size, f);

	dma_vunmap_noncontiguous(vfe->camss->dev, f->cpu);
	dma_free_noncontiguous(vfe->camss->dev, size, f->sgt, DMA_FROM_DEVICE);
}

/*
 * One ring's DMA frames left to an unconfirmed reset. Kept for the life of
 * the system: the allocations (pages and IOVA mappings) and a reference on
 * the device are never released, and the module pins itself so that an
 * unload cannot tear down the device and its IOMMU domain. With titan170_pix
 * the driver also suppresses sysfs bind/unbind (see camss_init()). This does
 * not make kexec, or removal of the platform device by other means, safe;
 * neither happens in normal operation of the A52 build this targets.
 */
struct vfe_pix_quarantine {
	struct list_head list;
	struct device *dev;
	size_t size;
	struct vfe_pix_frame frame[VFE_PIX_STAGING_NUM + 1];
};

static LIST_HEAD(vfe_pix_quarantine_list);
static DEFINE_MUTEX(vfe_pix_quarantine_lock);

/*
 * vfe_pix_release_frames - Free a ring's DMA frames, or retain them for good
 * @quarantine: the bus was not confirmed idle; the hardware may still
 *              write to any of them, so none may ever be reused or freed
 *
 * Either way the ring is no longer in use afterwards.
 */
static void vfe_pix_release_frames(struct vfe_device *vfe, struct vfe_pix_ring *ring,
				   bool quarantine)
{
	struct vfe_pix_quarantine *q;
	unsigned int i;

	ring->ops = NULL;

	if (!quarantine) {
		for (i = 0; i < ARRAY_SIZE(ring->frame); i++)
			if (ring->frame[i].cpu)
				vfe_pix_frame_free(vfe, ring->size, &ring->frame[i]);
		memset(ring->frame, 0, sizeof(ring->frame));
		return;
	}

	mutex_lock(&vfe_pix_quarantine_lock);
	if (list_empty(&vfe_pix_quarantine_list))
		__module_get(THIS_MODULE);	/* never put */

	/* ponytail: on allocation failure the frames are still never freed */
	q = kzalloc(sizeof(*q), GFP_KERNEL);
	if (q) {
		q->dev = get_device(vfe->camss->dev);
		q->size = ring->size;
		memcpy(q->frame, ring->frame, sizeof(q->frame));
		list_add_tail(&q->list, &vfe_pix_quarantine_list);
	}
	for (i = 0; i < ARRAY_SIZE(ring->frame); i++)
		if (ring->frame[i].cpu)
			vfe->quarantined += ring->size;
	mutex_unlock(&vfe_pix_quarantine_lock);

	memset(ring->frame, 0, sizeof(ring->frame));
}

/*
 * vfe_pix_copy - Copy a completed image frame into a vb2 buffer
 *
 * The PIX video node uses vb2-vmalloc with MMAP/READ only: its buffers are
 * CPU memory with no device mapping and need no cache maintenance. The
 * staging frame is synced for the CPU before reading. DMA-BUF import is not
 * offered: an exporter's CPU access can wait on fences without bound, and
 * this worker must always finish for STREAMOFF to complete.
 */
static int vfe_pix_copy(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			struct vfe_pix_frame *f, struct camss_buffer *buf)
{
	void *dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);

	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_copy, vfe, ring, f, buf);

	if (!dst || vb2_plane_size(&buf->vb.vb2_buf, 0) < ring->size)
		return -EINVAL;

	memcpy(dst, f->cpu, ring->size);

	return 0;
}

static const struct vfe_pix_ring_ops vfe_pix_image_ops = {
	.queue_addr = vfe_pix_queue_addr,
	.stop = vfe_pix_image_stop,
	.copy = vfe_pix_copy,
};

static void vfe_pix_frame_to_cpu(struct vfe_device *vfe, size_t size,
			       struct vfe_pix_frame *f)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_to_cpu, vfe, size, f);

	dma_sync_sgtable_for_cpu(vfe->camss->dev, f->sgt, DMA_FROM_DEVICE);
	invalidate_kernel_vmap_range(f->cpu, size);
}

/*
 * Hand a staging or drop frame to the device: before its address is first
 * published (the allocator leaves CPU cache lines dirty) and after every
 * copy. A KUnit static stub point.
 */
static void vfe_pix_frame_to_device(struct vfe_device *vfe, size_t size,
				    struct vfe_pix_frame *f)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_to_device, vfe, size, f);

	flush_kernel_vmap_range(f->cpu, size);
	dma_sync_sgtable_for_device(vfe->camss->dev, f->sgt, DMA_FROM_DEVICE);
}

/* Fail the vb2 queue after a fault. A KUnit static stub point. */
static void vfe_pix_signal_fault(struct vfe_line *line)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_signal_fault, line);

	vb2_queue_error(&line->video_out.vb2_q);
	vfe_stats_error(line);
	vfe_params_error(line);
}

/* Fail the vb2 queue of an RDI that a reset has stopped. A KUnit static stub point. */
static void vfe_rdi_signal_lost(struct vfe_line *line)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_rdi_signal_lost, line);

	vb2_queue_error(&line->video_out.vb2_q);
}

/* A reset or a fault has stopped every line: tell the RDIs that still stream */
static void vfe_rdi_signal_all_lost(struct vfe_device *vfe)
{
	int i;

	for (i = VFE_LINE_RDI0; i < VFE_LINE_PIX; i++)
		if (vfe->line[i].output.state == VFE_OUTPUT_ON)
			vfe_rdi_signal_lost(&vfe->line[i]);
}

/* vb2 completion, a KUnit static stub point */
static void vfe_pix_return_buf(struct camss_buffer *buf, enum vb2_buffer_state state)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_return_buf, buf, state);

	vb2_buffer_done(&buf->vb.vb2_buf, state);
}

/*
 * vfe_pix_copy_work - Deliver a ring's completed frames, oldest first
 *
 * Each frame goes to the ring's oldest queued vb2 buffer, or is dropped if
 * none is queued. Only then does the staging frame become available to the
 * hardware again.
 */
static void vfe_pix_copy_work(struct work_struct *work)
{
	struct vfe_pix_ring *ring = container_of(work, struct vfe_pix_ring, copy_work);
	struct vfe_output *output = &ring->line->output;
	struct vfe_device *vfe = to_vfe(ring->line);
	struct camss_buffer *buf;
	struct vfe_pix_frame *f;
	bool stats = ring->ops == &vfe_bhist_ops;
	unsigned long flags;
	u8 idx;
	int ret;

	for (;;) {
		spin_lock_irqsave(&vfe->output_lock, flags);
		if (!vfe_pix_delivering(output) || ring->nready == ring->nheld) {
			spin_unlock_irqrestore(&vfe->output_lock, flags);
			return;
		}
		idx = ring->ready[0];
		memmove(&ring->ready[0], &ring->ready[1], --ring->nready);
		buf = !stats || ring->line->stats.streaming ?
			list_first_entry_or_null(ring->bufs, struct camss_buffer, queue) : NULL;
		if (buf) {
			list_del(&buf->queue);
			if (stats)
				atomic_inc(&ring->line->stats.copying);
		}
		spin_unlock_irqrestore(&vfe->output_lock, flags);

		f = &ring->frame[idx];
		if (buf) {
			vfe_pix_frame_to_cpu(vfe, ring->size, f);
			ret = ring->ops->copy(vfe, ring, f, buf);
			buf->vb.vb2_buf.timestamp = f->done_ts;
			buf->vb.sequence = f->token.sequence;
			vfe_pix_return_buf(buf, ret || f->error ? VB2_BUF_STATE_ERROR :
							   VB2_BUF_STATE_DONE);
			if (stats && atomic_dec_and_test(&ring->line->stats.copying))
				wake_up(&ring->line->stats.idle);
		} else {
			dev_dbg_ratelimited(vfe->camss->dev,
					    "VFE%u PIX: frame %u had no buffer\n",
					    vfe->id, f->token.sequence);
		}

		vfe_pix_frame_to_device(vfe, ring->size, f);

		spin_lock_irqsave(&vfe->output_lock, flags);
		set_bit(idx, &ring->free);
		spin_unlock_irqrestore(&vfe->output_lock, flags);
	}
}

/* Free frames that never reached the hardware, newest first */
static void vfe_pix_frames_free(struct vfe_device *vfe, struct vfe_pix_frame *frame,
				size_t size)
{
	unsigned int i = VFE_PIX_STAGING_NUM + 1;

	while (i--)
		if (frame[i].cpu)
			vfe_pix_frame_free(vfe, size, &frame[i]);
	memset(frame, 0, sizeof(*frame) * (VFE_PIX_STAGING_NUM + 1));
}

/*
 * vfe_pix_ring_alloc - Allocate a ring's staging frames and drop frame
 * @frame: VFE_PIX_STAGING_NUM + 1 zeroed entries
 *
 * Each frame is handed to the device before any address is published. On
 * failure nothing stays allocated.
 */
static int vfe_pix_ring_alloc(struct vfe_device *vfe, struct vfe_pix_frame *frame,
			      size_t size)
{
	unsigned int i;
	int ret;

	for (i = 0; i < VFE_PIX_STAGING_NUM + 1; i++) {
		ret = vfe_pix_frame_alloc(vfe, size, &frame[i]);
		if (ret) {
			vfe_pix_frames_free(vfe, frame, size);
			return ret;
		}
		/* clean the allocator's dirty lines before any address is published */
		vfe_pix_frame_to_device(vfe, size, &frame[i]);
	}

	return 0;
}

/*
 * vfe_pix_ring_start - Give a ring its frames, prime both address slots
 * @bufs: the vb2 buffers it fills, protected by output_lock
 *
 * Locked, before the ring's write masters are enabled; any previous copy
 * work must have been joined. From here until vfe_pix_release_frames() the
 * ring is in use and a PIX stop cancels, frees or retains it.
 */
static void vfe_pix_ring_start(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			       const struct vfe_pix_ring_ops *ops, struct list_head *bufs,
			       const struct vfe_pix_frame *frame, size_t size)
{
	unsigned int i;

	memcpy(ring->frame, frame, sizeof(ring->frame));
	ring->size = size;
	ring->free = GENMASK(VFE_PIX_STAGING_NUM - 1, 0);
	ring->nready = 0;
	ring->frame_error = false;
	ring->line = &vfe->line[VFE_LINE_PIX];
	ring->ops = ops;
	ring->bufs = bufs;
	INIT_WORK(&ring->copy_work, vfe_pix_copy_work);

	/* Two frames' addresses in flight, both driver owned */
	for (i = 0; i < ARRAY_SIZE(ring->hw); i++) {
		ring->hw[i] = vfe_pix_take_frame(ring);
		ops->queue_addr(vfe, ring, ring->hw[i]);
	}
}

/*
 * vfe_pix_ring_retire - The frame in hw[0] completed. Locked.
 *
 * Queue it for its copy with @tok and done time @ts, unless it is the drop
 * frame or delivery stopped. Return whether it was queued. The caller must
 * validate the consumer's completion/token association first and advance
 * once afterwards. This helper establishes no hardware frame identity.
 */
static bool vfe_pix_ring_retire(struct vfe_pix_ring *ring,
				const struct vfe_pix_token *tok, u64 ts, bool hold)
{
	u8 head = ring->hw[0];

	if (head == VFE_PIX_DROP || !vfe_pix_delivering(&ring->line->output))
		return false;

	ring->frame[head].token = *tok;
	ring->frame[head].done_ts = ts;
	ring->frame[head].error = ring->frame_error;
	ring->ready[ring->nready++] = head;
	/* Held until the next SOF proves the count belonged to this frame. */
	if (hold)
		ring->nheld++;
	else
		/* under the lock: vfe_pix_disable() cancels after STOPPING */
		queue_work(system_highpri_wq, &ring->copy_work);

	return true;
}

/* hw[1] is now in progress; give the next address slot a frame. Locked. */
static void vfe_pix_ring_advance(struct vfe_device *vfe, struct vfe_pix_ring *ring)
{
	ring->frame_error = false;

	ring->hw[0] = ring->hw[1];
	ring->hw[1] = vfe_pix_delivering(&ring->line->output) ?
		      vfe_pix_take_frame(ring) : VFE_PIX_DROP;
	ring->ops->queue_addr(vfe, ring, ring->hw[1]);
}

static void vfe_pix_diag_enable(struct vfe_device *vfe)
{
	/*
	 * Stock GPL CAMIF debug enables DIAG_EN only. The register description
	 * separately defines CAMIF_FRM_CNT_EN; that bit is not stock-flow proof.
	 * Preserve SENSOR_SEL, all RDI counter enables and every other field.
	 */
	vfe_reg_set(vfe, VFE_DIAG_CFG,
		    DIAG_CFG_DIAG_EN | DIAG_CFG_CAMIF_FRM_CNT_EN);
}

/*
 * vfe_pix_enable - Configure and arm the PIX path
 *
 * Runs before the CSID IPP and the sensor start (the video node starts the
 * pipeline from the VFE upstream); CSID port 3 and VFE line exclusivity keep
 * the IPP of this pipeline the only pixel source, so all writes land before
 * the first SOF.
 */
static int vfe_pix_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	struct vfe_pix_staging *st = &output->pix;
	struct vfe_pix_ring *img = &st->ring[VFE_PIX_RING_IMAGE];
	const struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;
	const struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	const struct v4l2_mbus_framefmt *src = &line->fmt[MSM_VFE_PAD_SRC];
	const struct vfe_pix_bayer *bayer = vfe_pix_find_bayer(sink->code);
	struct vfe_pix_frame frame[VFE_PIX_STAGING_NUM + 1] = {};
	struct vfe_pix_frame stats_frame[VFE_PIX_STAGING_NUM + 1] = {};
	struct vfe_pix_params *params = &line->params.active;
	struct vfe_pix_ds ds[2];
	u32 ds_offset[2] = {};
	u32 w = sink->width, h = sink->height;
	u32 ow = src->width, oh = src->height;
	u32 bpl = pix->plane_fmt[0].bytesperline;
	unsigned long flags;
	size_t size;
	int ret;

	if (vfe_stats_has_tl() && !vfe170_3a) {
		if (vfe_grid_geometry(&line->stats.tl, w, h, VFE_TL_BG_COLS, VFE_TL_BG_ROWS))
			return -EINVAL;
		/* Stock starts the tintless grid at the corner, not centred. */
		line->stats.tl.left = 0;
		line->stats.tl.top = 0;
	}
	if (vfe170_3a && (!vfe170_bhist || vfe170_awbbg ||
			 w != 4624 || h != 3468 || sink->code != MEDIA_BUS_FMT_SGRBG10_1X10))
		return -EINVAL;
	if (vfe170_awbbg && (!vfe170_bhist ||
			     vfe_bg_geometry(&line->stats.bg, w, h)))
		return -EINVAL;
	/* Downscale only, at most 16:1, as vfe_pix_try_format() allows. */
	if (!bayer || ow > w || oh > h || ow * 16 < w || oh * 16 < h ||
	    pix->pixelformat != V4L2_PIX_FMT_NV12 || pix->num_planes != 1 ||
	    pix->width != ow || pix->height != oh || w % 16 || h % 2 ||
	    ow % 16 || oh % 2 || bpl < ow || bpl % 16 ||
	    (u64)bpl * oh * 3 / 2 > pix->plane_fmt[0].sizeimage) {
		dev_err(vfe->camss->dev,
			"VFE%u PIX: unsupported layout %ux%u->%ux%u code 0x%x bpl %u size %u\n",
			vfe->id, w, h, ow, oh, sink->code, bpl,
			pix->plane_fmt[0].sizeimage);
		return -EINVAL;
	}

	size = (size_t)bpl * oh * 3 / 2;
	if (vfe170_ds)
		size = vfe_pix_ds_layout(ow, oh, size, pix->plane_fmt[0].sizeimage, ds, ds_offset);
	ret = vfe_pix_ring_alloc(vfe, frame, size);
	if (ret)
		return ret;


	if (vfe170_bhist) {
		ret = vfe_pix_ring_alloc(vfe, stats_frame, vfe_stats_dma_size());
		if (ret) {
			vfe_pix_frames_free(vfe, frame, size);
			return ret;
		}
	}

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (output->state > VFE_OUTPUT_RESERVED ||
	    vfe->wm_output_map[VFE_PIX_WM_Y] != VFE_LINE_NONE ||
	    vfe->wm_output_map[VFE_PIX_WM_C] != VFE_LINE_NONE ||
	    (ds_offset[0] && (vfe->wm_output_map[VFE_PIX_WM_DS(0)] != VFE_LINE_NONE ||
			      vfe->wm_output_map[VFE_PIX_WM_DS(1)] != VFE_LINE_NONE))) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		dev_err(vfe->camss->dev, "VFE%u PIX: output busy\n", vfe->id);
		/* never handed to the hardware */
		vfe_pix_frames_free(vfe, frame, size);
		vfe_pix_frames_free(vfe, stats_frame, vfe_stats_dma_size());
		return -EBUSY;
	}

	st->generation++;
	ret = vfe_params_take(line, params);
	if (ret) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		vfe_pix_frames_free(vfe, frame, size);
		vfe_pix_frames_free(vfe, stats_frame, vfe_stats_dma_size());
		return ret;
	}

	st->c_offset = bpl * oh;
	memcpy(st->ds_offset, ds_offset, sizeof(ds_offset));
	st->faulted = false;
	st->sof_sequence = 0;
	st->late_end = false;
	st->pending_rings = 0;
	memset(&st->tok, 0, sizeof(st->tok));
	output->wm_num = 2;
	output->wm_idx[0] = VFE_PIX_WM_Y;
	output->wm_idx[1] = VFE_PIX_WM_C;
	vfe->wm_output_map[VFE_PIX_WM_Y] = line->id;
	vfe->wm_output_map[VFE_PIX_WM_C] = line->id;
	if (ds_offset[0]) {
		output->wm_num = 4;
		output->wm_idx[2] = VFE_PIX_WM_DS(0);
		output->wm_idx[3] = VFE_PIX_WM_DS(1);
		vfe->wm_output_map[VFE_PIX_WM_DS(0)] = line->id;
		vfe->wm_output_map[VFE_PIX_WM_DS(1)] = line->id;
	}
	output->state = VFE_OUTPUT_ON;
	output->sequence = 0;
	output->wait_reg_update = 0;

	vfe_pix_config(vfe, bayer, w, h, ow, oh, params);

	vfe_bus_common_init(vfe);
	/* Powered, after reset/config/clock overrides, before arm/RUP/upstream. */
	vfe_pix_diag_enable(vfe);
	vfe_pix_wm_config(vfe, VFE_PIX_WM_Y, ow, oh, bpl);
	vfe_pix_wm_config(vfe, VFE_PIX_WM_C, ow, oh / 2, bpl);
	if (ds_offset[0])
		vfe_pix_ds_config(vfe, ow, oh, ds);

	vfe_pix_ring_start(vfe, img, &vfe_pix_image_ops, &output->pending_bufs,
			   frame, size);


	if (vfe170_bhist) {
		vfe_bg_capture_snapshot(&line->stats, vfe_bg_source(vfe->camss),
					sink->code, w, h);
		/* vfe_params_take() validated a BAF block (params_check_size). */
		line->stats.baf = params->baf;
		line->stats.baf_on = params->mask & VFE_PARAMS_BAF;
		vfe_bhist_config(vfe, w, h);
		if (params->mask & VFE_PARAMS_BHIST)
			vfe_bhist_area(vfe, params->bhist[0], params->bhist[1],
				       params->bhist[2], params->bhist[3]);
		if (line->stats.baf_on) {
			vfe_baf_frame(vfe, w, h);
			vfe_baf_registers(vfe, &line->stats.baf, 0);
			vfe_baf_upload(vfe, &line->stats.baf, 0);
		}
		vfe_pix_ring_start(vfe, &st->ring[VFE_PIX_RING_STATS], &vfe_bhist_ops,
				   &line->stats.pending, stats_frame, vfe_stats_dma_size());
		writel_relaxed(BIT(VFE_STATS_WM) | (vfe_stats_has_bg() ? BIT(VFE_BG_WM) : 0) |
			       (vfe170_3a ? BIT(VFE_HDR_BE_WM) | BIT(VFE_HDR_BHIST_WM) : 0) |
			       (vfe_stats_has_tl() ? BIT(VFE_TL_BG_WM) : 0) |
			       (line->stats.baf_on ? BIT(VFE_BAF_WM) : 0),
			       vfe->base + VFE_BUS_COMP_MASK(VFE_STATS_COMP_GRP));
		wmb();
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_STATS_WM));
		if (vfe_stats_has_bg())
			writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_BG_WM));
		if (vfe170_3a) {
			writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BE_WM));
			writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BHIST_WM));
		}
		if (vfe_stats_has_tl())
			writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_TL_BG_WM));
		if (line->stats.baf_on)
			writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_BAF_WM));
		writel_relaxed(BIT(4) | (vfe_stats_has_bg() ? BIT(3) : 0) |
			       (vfe170_3a ? BIT(0) | BIT(1) : 0) |
			       (vfe_stats_has_tl() ? BIT(8) : 0) |
			       (line->stats.baf_on ? BIT(2) : 0),
			       vfe->base + VFE_MODULE_STATS_EN);
	}

	/* The replay follows every driver default, including statistics. */
	if (params->mask & VFE_PARAMS_IQ) {
		vfe_pix_iq_upload(vfe, &params->iq);
		vfe_pix_iq_registers(vfe, &params->iq);
	}
	if (vfe170_iq_readback)
		vfe_pix_iq_readback(vfe, &params->iq);

	/* Arm only once both address slots of all planes are valid; one
	 * composite done covers NV12 and the DS pyramid of a frame.
	 */
	writel_relaxed(BIT(VFE_PIX_WM_Y) | BIT(VFE_PIX_WM_C) |
		       (ds_offset[0] ? BIT(VFE_PIX_WM_DS(0)) | BIT(VFE_PIX_WM_DS(1)) : 0),
		       vfe->base + VFE_BUS_COMP_MASK(VFE_PIX_COMP_GRP));
	wmb();
	writel_relaxed(WM_CFG_LINE_MODE_EN, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_Y));
	writel_relaxed(WM_CFG_LINE_MODE_EN, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_C));
	if (ds_offset[0]) {
		writel_relaxed(WM_CFG_LINE_MODE_EN, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(0)));
		writel_relaxed(WM_CFG_LINE_MODE_EN, vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(1)));
	}

	vfe_reg_update(vfe, line->id);

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return 0;
}

/* Fail closed, see vfe_pix_error(). Locked; true if this started the fault. */
static bool vfe_pix_fault_locked(struct vfe_output *output)
{
	struct vfe_pix_staging *st = &output->pix;
	unsigned int i;

	if (!vfe_pix_delivering(output))
		return false;

	st->faulted = true;
	for (i = 0; i < VFE_PIX_RINGS; i++)
		st->ring[i].nready = st->ring[i].nheld = 0;
	return true;
}

void vfe170_params_fault(struct vfe_line *line, u64 generation)
{
	struct vfe_device *vfe = to_vfe(line);
	unsigned long flags;
	bool fault = false;

	KUNIT_STATIC_STUB_REDIRECT(vfe170_params_fault, line, generation);
	spin_lock_irqsave(&vfe->output_lock, flags);
	if (line->output.pix.generation == generation)
		fault = vfe_pix_fault_locked(&line->output);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
	if (fault) {
		vfe_pix_signal_fault(line);
		dev_err_ratelimited(vfe->camss->dev,
				    "VFE%u PIX: ISP parameter association failed, capture stopped\n",
				    vfe->id);
	}
}

void vfe170_params_upload(struct vfe_line *line, const struct vfe_pix_params *config,
			 u8 bank)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe170_params_upload, line, config, bank);
	if (config->mask & VFE_PARAMS_GAMMA)
		vfe_pix_rgb_lut(to_vfe(line), config->gamma, bank & 1);
	if (config->mask & VFE_PARAMS_LINEARIZATION)
		vfe_pix_linear_lut(to_vfe(line), config, (bank >> 1) & 1);
	if (config->mask & VFE_PARAMS_LSC)
		vfe_pix_lsc_lut(to_vfe(line), config, (bank >> 2) & 1);
	if (config->mask & VFE_PARAMS_ABF)
		vfe_pix_abf_lut(to_vfe(line), config, (bank >> VFE_BANK_ABF) & 1);
	if (config->mask & VFE_PARAMS_GTM)
		vfe_pix_gtm_lut(to_vfe(line), config, (bank >> VFE_BANK_GTM) & 1);
	if (config->mask & VFE_PARAMS_BAF)
		vfe_baf_upload(to_vfe(line), &config->baf, (bank >> VFE_BANK_BAF) & 1);
	/* Its named banks were checked against ownership by the caller. */
	if (config->mask & VFE_PARAMS_IQ)
		vfe_pix_iq_upload(to_vfe(line), &config->iq);
}

/* Standard frame start event on the PIX subdev, a KUnit static stub point */
static void vfe_pix_frame_sync(struct vfe_line *line, u32 sequence)
{
	struct v4l2_event ev = {
		.type = V4L2_EVENT_FRAME_SYNC,
		.u.frame_sync.frame_sequence = sequence,
	};

	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_sync, line, sequence);

	v4l2_event_queue(line->subdev.devnode, &ev);
}

/* WM STATUS_0 of a PIX plane master, for tracing only */
static u32 vfe_pix_wm_last(struct vfe_device *vfe, u8 wm)
{
	return readl_relaxed(vfe->base + VFE_BUS_WM_STATUS0(wm));
}

/* Read once per SOF/DONE snapshot, with the powered output locked. */
static u32 vfe_pix_diag_frame_count(struct vfe_device *vfe)
{
	return readl_relaxed(vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
}

/*
 * Measured on A52 S5KGW1P 2000x1128 ~30 fps: first count 1, then 1..255,
 * skipping zero at wrap. Do not infer modulo 256 from the register width.
 * A whole 255-frame loss aliases this check; this is not a full frame ID.
 */
static u8 vfe_pix_expected_frame_count(u32 sequence)
{
	return sequence % 255 + 1;
}

static u32 vfe_pix_all_rings(const struct vfe_pix_staging *st)
{
	return BIT(VFE_PIX_RING_IMAGE) |
	       (st->ring[VFE_PIX_RING_STATS].ops == &vfe_bhist_ops ?
		BIT(VFE_PIX_RING_STATS) : 0);
}

/* output_lock held: both image and statistics for the old frame retired, or
 * the SOF of the late window was just processed.
 */
int vfe170_params_commit(struct vfe_line *line, const struct vfe_pix_params *config,
			u8 bank)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_pix_staging *st = &line->output.pix;
	u32 before, after, color, lens;
	bool early;
	int late = 0;
	unsigned int i;

	KUNIT_STATIC_STUB_REDIRECT(vfe170_params_commit, line, config, bank);
	/* Between frames, or (late window) just after a SOF, nothing retired. */
	early = st->tok.valid && st->tok.sequence + 1 == st->sof_sequence &&
		st->pending_rings == vfe_pix_all_rings(st);
	if (!st->sof_sequence || (!early && (st->pending_rings || st->tok.valid)))
		return -EIO;
	before = vfe_pix_diag_frame_count(vfe);
	if (!early && (u8)before == vfe_pix_expected_frame_count(st->sof_sequence))
		late = 1;	/* the next frame already began, see below */
	else if ((u8)before != vfe_pix_expected_frame_count(st->sof_sequence - 1))
		return -EIO;
	if (config->mask & VFE_PARAMS_GTM) {
		writel_relaxed((bank >> VFE_BANK_GTM) & 1, vfe->base + VFE_GTM_CFG);
		color = readl_relaxed(vfe->base + VFE_MODULE_COLOR_EN);
		color &= ~COLOR_EN_GTM;
		if (config->gtm_enabled)
			color |= COLOR_EN_GTM;
		writel_relaxed(color, vfe->base + VFE_MODULE_COLOR_EN);
	}
	if (config->mask & VFE_PARAMS_LSC) {
		vfe_pix_lsc_registers(vfe, config, (bank >> 2) & 1);
		lens = readl_relaxed(vfe->base + VFE_MODULE_LENS_EN);
		lens &= ~LENS_EN_LSC;
		if (config->lsc_enabled)
			lens |= LENS_EN_LSC;
		writel_relaxed(lens, vfe->base + VFE_MODULE_LENS_EN);
	}
	if (config->mask & VFE_PARAMS_LINEARIZATION) {
		vfe_pix_linear_registers(vfe, config, (bank >> 1) & 1);
		lens = readl_relaxed(vfe->base + VFE_MODULE_LENS_EN);
		lens &= ~LENS_EN_LINEAR;
		if (config->linear_enabled)
			lens |= LENS_EN_LINEAR;
		writel_relaxed(lens, vfe->base + VFE_MODULE_LENS_EN);
	}
	if (config->mask & VFE_PARAMS_ABF) {
		vfe_pix_abf_registers(vfe, config, (bank >> VFE_BANK_ABF) & 1);
		lens = readl_relaxed(vfe->base + VFE_MODULE_LENS_EN);
		writel_relaxed(lens | LENS_EN_ABF, vfe->base + VFE_MODULE_LENS_EN);
	}
	if (config->mask & VFE_PARAMS_BPC) {
		for (i = 0; i < ARRAY_SIZE(config->bpc); i++)
			writel_relaxed(config->bpc[i], vfe->base + VFE_BPC_CFG + 4 * i);
		lens = readl_relaxed(vfe->base + VFE_MODULE_LENS_EN);
		writel_relaxed(lens | LENS_EN_BPC, vfe->base + VFE_MODULE_LENS_EN);
	}
	if (config->mask & VFE_PARAMS_DEMUX) {
		for (i = 0; i < ARRAY_SIZE(config->demux); i++)
			writel_relaxed(config->demux[i], vfe->base + VFE_DEMUX_CFG + 4 * i);
		lens = readl_relaxed(vfe->base + VFE_MODULE_LENS_EN);
		writel_relaxed(lens | LENS_EN_DEMUX, vfe->base + VFE_MODULE_LENS_EN);
	}
	if (config->mask & VFE_PARAMS_BLS) {
		for (i = 0; i < ARRAY_SIZE(config->bls); i++)
			writel_relaxed(config->bls[i], vfe->base + VFE_BLS_CFG + 4 * i);
		lens = readl_relaxed(vfe->base + VFE_MODULE_LENS_EN);
		lens &= ~LENS_EN_BLS;
		if (config->bls_enabled)
			lens |= LENS_EN_BLS;
		writel_relaxed(lens, vfe->base + VFE_MODULE_LENS_EN);
	}
	if (config->mask & VFE_PARAMS_WB) {
		writel_relaxed(config->wb[0] | config->wb[1] << 16,
			       vfe->base + VFE_DEMO_WB_LEFT_CFG_0);
		writel_relaxed(config->wb[2], vfe->base + VFE_DEMO_WB_LEFT_CFG_1);
	}
	if (config->mask & VFE_PARAMS_CCM) {
		for (i = 0; i < 9; i++)
			writel_relaxed(config->ccm[i], vfe->base + 0x760 + 4 * i);
		writel_relaxed(config->qfactor, vfe->base + 0x790);
		color = readl_relaxed(vfe->base + VFE_MODULE_COLOR_EN);
		color &= ~COLOR_EN_CCM;
		if (config->ccm_enabled)
			color |= COLOR_EN_CCM;
		writel_relaxed(color, vfe->base + VFE_MODULE_COLOR_EN);
	}
	if (config->mask & VFE_PARAMS_GAMMA)
		writel_relaxed(bank & 1 ? 7 : 0, vfe->base + VFE_RGB_LUT_CFG);
	if (config->mask & VFE_PARAMS_BAF)
		vfe_baf_registers(vfe, &config->baf, (bank >> VFE_BANK_BAF) & 1);
	if (config->mask & VFE_PARAMS_BHIST)
		vfe_bhist_area(vfe, config->bhist[0], config->bhist[1],
			       config->bhist[2], config->bhist[3]);
	if (config->mask & VFE_PARAMS_IQ)
		vfe_pix_iq_registers(vfe, &config->iq);
	vfe_reg_update(vfe, line->id);
	after = vfe_pix_diag_frame_count(vfe);
	if (after == before)
		return late;
	/*
	 * Exactly one frame started during the writes (4624x3468 30 fps: the
	 * done is 0.03-0.16 ms before the next SOF). Shadowed registers then
	 * latch at the SOF that carries the reg-update IRQ, this one or the
	 * next, as for stock's mid-frame CDM writes; the caller labels it by
	 * that IRQ. Anything else stays ambiguous and fails closed.
	 */
	return !late && (u8)after == vfe_pix_expected_frame_count(st->sof_sequence) ? 1 : -EIO;
}

/*
 * vfe_pix_frame_irq - PIX SOF and image composite done of one IRQ snapshot
 * @ts: monotonic time the snapshot was taken
 *
 * Every SOF gets the next sequence of the stream generation and a
 * FRAME_SYNC event, and its token goes to the frame starting in hw[0].
 * The composite done retires hw[0] with that token: the delivered buffer
 * gets the token's sequence and the done snapshot time as its timestamp
 * (the queue's default V4L2 end-of-frame meaning). The token's SOF time
 * stays internal; FRAME_SYNC gets a later host notification timestamp.
 *
 * Strict alternation, fail closed otherwise: at most one frame is started
 * and not retired. A SOF while the previous frame is unretired (its done
 * late, lost, or merged with a later one) and a done with no started frame
 * (a SOF lost or extra done) stop delivery as a bus fault does, before the
 * slot whose content is in doubt is read.
 *
 * The token's completions may also carry a count already one frame
 * ahead: the CAMIF counter advances before the next SOF IRQ is raised,
 * and the SOF can share the snapshot. They are still the token's frame,
 * retired before that SOF is processed; a snapshot holding a SOF must show
 * that advance. The next frame writes the address queued one frame
 * earlier, so the order of its SOF and the old done is immaterial. Any
 * other count fails closed, and no parameter commit starts once the next
 * frame has begun. Measured at 4624x3468 30 fps (vblank 44 lines): done
 * 33.0-33.3 ms after SOF and 0.03-0.16 ms before the next SOF IRQ. The
 * 2000x1128 mode (done 3.8-7.3 ms after SOF) shows neither case.
 *
 * Sample the hardware CAMIF count once under the live-output lock, even
 * with tracing disabled. At SOF require (sequence % 255) + 1, and at done
 * require the same count for the valid token, before queueing any copy.
 * This detects a lost done plus the next lost SOF when the counter advances.
 * First count must be 1; never seed from an unexpected reset/enable phase.
 * The measured nonzero cycle aliases after 255 frames: losses of that
 * size, or other hardware behavior outside this fixed-mode evidence, are
 * not proven safe. WM3/WM4 STATUS_0 remains trace-only, not a DMA drain or
 * retirement guarantee. Both traces reuse the exact checked raw sample.
 */
static void vfe_pix_frame_irq(struct vfe_device *vfe, bool sof, bool done,
			      bool stats_done, bool rup, u64 ts)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_output *output = &line->output;
	struct vfe_pix_staging *st = &output->pix;
	struct vfe_pix_ring *img = &st->ring[VFE_PIX_RING_IMAGE];
	bool fault = false, sync = false, param_end, next;
	unsigned long flags;
	unsigned int i;
	u32 diag_frm_cnt;
	u32 sequence = 0;
	u64 generation;
	u8 head;

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (output->state != VFE_OUTPUT_ON &&
	    output->state != VFE_OUTPUT_STOPPING) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		return;
	}

	if (!sof && !done && !stats_done && !rup) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		return;
	}

	diag_frm_cnt = vfe_pix_diag_frame_count(vfe);
	generation = st->generation;

	/* The frame after the token has already started counting. */
	next = st->tok.valid &&
	       (u8)diag_frm_cnt == vfe_pix_expected_frame_count(st->sof_sequence);
	if (sof && (done || stats_done) && !next)
		fault |= vfe_pix_fault_locked(output);

	if (done) {
		struct vfe_pix_token tok = st->tok;
		bool deliver;

		if (!tok.valid || !(st->pending_rings & BIT(VFE_PIX_RING_IMAGE)) ||
		    (u8)diag_frm_cnt != vfe_pix_expected_frame_count(tok.sequence + next))
			fault |= vfe_pix_fault_locked(output);
		st->pending_rings &= ~BIT(VFE_PIX_RING_IMAGE);
		st->tok.valid = st->pending_rings != 0;

		head = img->hw[0];
		deliver = vfe_pix_ring_retire(img, &tok, ts, next && !sof);
		if (trace_camss_pix_done_enabled())
			trace_camss_pix_done(vfe->id, tok.generation, tok.sequence,
					     tok.valid, head, img->frame[head].dma,
					     deliver,
					     vfe_pix_wm_last(vfe, VFE_PIX_WM_Y),
					     vfe_pix_wm_last(vfe, VFE_PIX_WM_C),
					     diag_frm_cnt);
		vfe_pix_ring_advance(vfe, img);
	}

	if (stats_done) {
		struct vfe_pix_ring *stats = &st->ring[VFE_PIX_RING_STATS];
		struct vfe_pix_token tok = st->tok;
		bool deliver;

		if (!stats->ops || !tok.valid ||
		    !(st->pending_rings & BIT(VFE_PIX_RING_STATS)) ||
		    (u8)diag_frm_cnt != vfe_pix_expected_frame_count(tok.sequence + next))
			fault |= vfe_pix_fault_locked(output);
		st->pending_rings &= ~BIT(VFE_PIX_RING_STATS);
		st->tok.valid = st->pending_rings != 0;
		if (stats->ops) {
			head = stats->hw[0];
			deliver = vfe_pix_ring_retire(stats, &tok, ts, next && !sof);
			trace_camss_bhist_done(vfe->id, tok.generation, tok.sequence,
					      tok.valid, stats->frame[head].dma,
					      vfe_pix_wm_last(vfe, VFE_STATS_WM),
					      diag_frm_cnt, deliver);
			if (vfe_stats_has_bg())
				trace_camss_awbbg_done(vfe->id, tok.generation, tok.sequence,
					stats->frame[head].dma + VFE_STATS_DMA_SIZE,
					vfe_pix_wm_last(vfe, VFE_BG_WM), diag_frm_cnt);
			vfe_pix_ring_advance(vfe, stats);
		}
	}

	/* The old frame retired only after the next one was counted. */
	if ((done || stats_done) && !st->pending_rings && next)
		st->late_end = true;

	if (sof) {
		sequence = st->sof_sequence++;
		sync = true;
		if (trace_camss_pix_sof_enabled())
			trace_camss_pix_sof(vfe->id, st->generation, sequence,
					    st->tok.valid, img->hw[0],
					    img->frame[img->hw[0]].dma,
					    vfe_pix_wm_last(vfe, VFE_PIX_WM_Y),
					    vfe_pix_wm_last(vfe, VFE_PIX_WM_C),
					    diag_frm_cnt);
		if (st->tok.valid ||
		    (u8)diag_frm_cnt != vfe_pix_expected_frame_count(sequence))
			fault |= vfe_pix_fault_locked(output);
		/* This SOF confirms completions held with a next-frame count. */
		for (i = 0; i < VFE_PIX_RINGS; i++)
			if (st->ring[i].nheld && vfe_pix_delivering(output)) {
				st->ring[i].nheld = 0;
				queue_work(system_highpri_wq, &st->ring[i].copy_work);
			}
		st->pending_rings = vfe_pix_all_rings(st);
		st->tok = (struct vfe_pix_token) {
			.generation = st->generation,
			.sequence = sequence,
			.timestamp = ts,
			.valid = true,
		};
	}

	/*
	 * Parameter commit window: the end of a frame whose completions came
	 * before the next frame was counted; otherwise (often at 30 fps full
	 * mode) the SOF that follows them, early in the new frame, where stock
	 * applies its CDM writes. The RUP then latches at the next SOF.
	 */
	param_end = ((done || stats_done) && !st->pending_rings && !sof && !next) ||
		    (sof && st->late_end);
	if (sof)
		st->late_end = false;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (fault) {
		vfe_pix_signal_fault(line);
		dev_err_ratelimited(vfe->camss->dev,
				    "VFE%u PIX: frame identity out of step (counter 0x%08x), capture stopped\n",
				    vfe->id, diag_frm_cnt);
	}
	if (sync)
		vfe_pix_frame_sync(line, sequence);
	if (!fault)
		vfe_params_irq(line, generation, sequence, ts,
			      (sof ? VFE_PARAMS_IRQ_SOF : 0) |
			      (rup ? VFE_PARAMS_IRQ_RUP : 0) |
			      (param_end ? VFE_PARAMS_IRQ_END : 0));
}

/* Bus errors after which completions may no longer match address slots */
#define VFE_PIX_BUS_FAULT	(STATUS0_COMP_ERROR | STATUS0_COMP_OVERWRITE | \
				 STATUS0_OVERFLOW | STATUS0_VIOLATION)

/*
 * vfe_pix_error - Bus or CAMIF error on the PIX line
 *
 * The legacy CAMIF error marks the current frame bad. Titan170 fatal top
 * errors or bus overflow/violation/composite errors invalidate the address
 * association: stop all write masters and fail the queues. Suppress further
 * data/error interrupts, retaining RESET_ACK and all DMA mappings until the
 * normal stop confirms reset. An unconfirmed reset retains the allocations.
 */
static void vfe_pix_error(struct vfe_device *vfe, u32 status0, u32 status1,
			  u32 bus_status0)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_output *output = &line->output;
	struct vfe_pix_staging *st = &output->pix;
	bool fault = false;
	unsigned long flags;
	unsigned int i;
	u32 debug0 = 0, comp_err = 0, comp_ovr = 0;

	/* Which client violated: cam_vfe_bus_err_bottom_half() debug_status_0 */
	if (bus_status0 & VFE_PIX_BUS_FAULT) {
		debug0 = readl_relaxed(vfe->base + VFE_BUS_WM_DEBUG_STATUS_0);
		comp_err = readl_relaxed(vfe->base + VFE_BUS_COMP_ERROR_STATUS);
		comp_ovr = readl_relaxed(vfe->base + VFE_BUS_COMP_OVERWRITE_STATUS);
	}

	spin_lock_irqsave(&vfe->output_lock, flags);
	if (output->state == VFE_OUTPUT_ON) {
		for (i = 0; i < VFE_PIX_RINGS; i++)
			st->ring[i].frame_error = true;
		if ((bus_status0 & VFE_PIX_BUS_FAULT) ||
		    (status0 & VFE170_PIX_TOP_ERROR0) ||
		    (status1 & (VFE170_PIX_TOP_ERROR1 |
				STATUS_1_IMAGE_MASTER_BUS_OVERFLOW)))
			fault = vfe_pix_fault_locked(output);
		if (fault) {
			/* PIX owns the whole VFE. Stop all clients, including a stale
			 * unexpected one, and suppress a level-triggered error storm.
			 * Keep every mapping until the normal confirmed-reset teardown.
			 */
			for (i = 0; i < VFE170_NUM_BUS_CLIENTS; i++)
				writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(i));
			writel_relaxed(MASK_0_RESET_ACK, vfe->base + VFE_IRQ_MASK_0);
			writel_relaxed(0, vfe->base + VFE_IRQ_MASK_1);
			for (i = 0; i < VFE_BUS_IRQ_BANKS; i++)
				writel_relaxed(0, vfe->base + VFE_BUS_IRQ_MASK(i));
			wmb();
			readl(vfe->base + VFE_IRQ_MASK_1);
		}
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (fault) {
		vfe_pix_signal_fault(line);
		vfe_rdi_signal_all_lost(vfe);
	}

	dev_err_ratelimited(vfe->camss->dev,
			    "VFE%u PIX: %s status0 0x%08x status1 0x%08x bus0 0x%08x\n",
			    vfe->id, fault ? "fault, capture stopped:" : "error",
			    status0, status1, bus_status0);
	if (bus_status0 & VFE_PIX_BUS_FAULT)
		dev_err_ratelimited(vfe->camss->dev,
				    "VFE%u PIX: bus debug_status_0 0x%08x comp_error 0x%08x comp_overwrite 0x%08x\n",
				    vfe->id, debug0, comp_err, comp_ovr);
}

/*
 * vfe_isr - VFE module interrupt handler
 * @irq: Interrupt line
 * @dev: VFE device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	bool pix = vfe_line_is_pix(&vfe->line[VFE_LINE_PIX]);
	struct vfe_pix_ring *img = &vfe->line[VFE_LINE_PIX].output.pix.ring[VFE_PIX_RING_IMAGE];
	u64 ts = ktime_get_ns();
	u32 status0, status1, vfe_bus_status[VFE_BUS_IRQ_BANKS];
	int i, wm, rdi_num;

	status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);

	writel_relaxed(status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(status1, vfe->base + VFE_IRQ_CLEAR_1);

	/* The bus has three IRQ banks, independent of the line count */
	for (i = 0; i < VFE_BUS_IRQ_BANKS; i++) {
		vfe_bus_status[i] = readl_relaxed(vfe->base + VFE_BUS_IRQ_STATUS(i));
		writel_relaxed(vfe_bus_status[i], vfe->base + VFE_BUS_IRQ_CLEAR(i));
	}

	/* Enforce ordering between IRQ reading and interpretation */
	wmb();

	writel_relaxed(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
	writel_relaxed(1, vfe->base + VFE_BUS_IRQ_CLEAR_GLOBAL);

	if (pix)
		trace_camss_pix_irq(vfe->id, status0, status1, vfe_bus_status[0],
				    vfe_bus_status[1],
				    READ_ONCE(img->hw[0]), READ_ONCE(img->hw[1]));

	if (status0 & STATUS_0_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	/* With a real PIX line, line 3 is not an RDI */
	rdi_num = pix ? VFE_LINE_PIX : vfe->res->line_num;

	for (i = VFE_LINE_RDI0; i < rdi_num; i++)
		if (status0 & STATUS_0_RDI_REG_UPDATE(i))
			vfe->isr_ops.reg_update(vfe, i);

	for (i = VFE_LINE_RDI0; i < rdi_num; i++)
		if (status0 & STATUS_1_RDI_SOF(i))
			vfe->isr_ops.sof(vfe, i);

	if (pix) {
		if (status0 & STATUS_0_PIX_REG_UPDATE)
			vfe->isr_ops.reg_update(vfe, VFE_LINE_PIX);

		/*
		 * A write-master overflow stays asserted while the master is
		 * stalled and re-raises the interrupt every few microseconds;
		 * mask it until the next enable (vfe_enable_irq_common()), as
		 * the downstream driver does, so the storm cannot starve the
		 * CPU before the stream is stopped.
		 */
		if (status1 & STATUS_1_IMAGE_MASTER_BUS_OVERFLOW)
			writel_relaxed(readl_relaxed(vfe->base + VFE_IRQ_MASK_1) &
				       ~(status1 & STATUS_1_IMAGE_MASTER_BUS_OVERFLOW),
				       vfe->base + VFE_IRQ_MASK_1);

		/* The CAMIF only feeds PIX, but reports errors during RDI streams too */
		if (!READ_ONCE(vfe->pix_active))
			status1 &= ~STATUS_1_CAMIF_ERROR;

		if ((status0 & VFE170_PIX_TOP_ERROR0) ||
		    (status1 & (VFE170_PIX_TOP_ERROR1 | STATUS_1_CAMIF_ERROR |
				STATUS_1_IMAGE_MASTER_BUS_OVERFLOW)) ||
		    (vfe_bus_status[0] & (STATUS0_COMP_ERROR |
					  STATUS0_COMP_OVERWRITE |
					  STATUS0_OVERFLOW |
					  STATUS0_VIOLATION)))
			vfe_pix_error(vfe, status0, status1, vfe_bus_status[0]);

		if (!READ_ONCE(vfe->line[VFE_LINE_PIX].output.pix.faulted))
			vfe_pix_frame_irq(vfe, status0 & STATUS_0_CAMIF_SOF,
				  vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(VFE_PIX_COMP_GRP),
				  vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(VFE_STATS_COMP_GRP),
				  status0 & STATUS_0_PIX_REG_UPDATE, ts);
	}

	for (wm = 0; wm < MSM_VFE_IMAGE_MASTERS_NUM; wm++) {
		if (vfe_bus_status[1] & STATUS1_WM_CLIENT_BUF_DONE(wm))
			vfe->isr_ops.wm_done(vfe, wm);
	}

	return IRQ_HANDLED;
}

/*
 * vfe_halt - Trigger halt on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_halt(struct vfe_device *vfe)
{
	/* rely on vfe_disable_output() to stop the VFE */
	return 0;
}

static int vfe_get_output(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output;
	unsigned long flags;
	int wm_idx;

	spin_lock_irqsave(&vfe->output_lock, flags);

	output = &line->output;
	if (output->state > VFE_OUTPUT_RESERVED) {
		dev_err(vfe->camss->dev, "Output is running\n");
		goto error;
	}

	output->wm_num = 1;

	/*
	 * RDIn is hardwired to WMn (stock cam_vfe_bus_ver2.c). First-free
	 * allocation would hand an RDI another line's client, e.g. a PIX
	 * plane master.
	 */
	wm_idx = line->id;
	if (vfe->wm_output_map[wm_idx] != VFE_LINE_NONE) {
		dev_err(vfe->camss->dev, "Can not reserve wm\n");
		goto error;
	}
	vfe->wm_output_map[wm_idx] = line->id;
	output->wm_idx[0] = wm_idx;

	output->drop_update_idx = 0;

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return 0;

error:
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return -EINVAL;
}

/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	int latency;
	int ret;

	mutex_lock(&vfe->stream_lock);

	/*
	 * With the pixel path enabled, RDI lines stream beside PIX, as stock
	 * runs the phase-detect RDI next to the pixel path of one IFE. An RDI
	 * stops alone (vfe_rdi_disable_shared()); a PIX stop resets the whole
	 * VFE. An RDI that lost its registers that way still gets data from the
	 * CSID, a violation that would end the new stream as well: refuse until
	 * all of them have stopped.
	 *
	 * PIX has to start first. The first line starts the CSID paths of all
	 * linked lines, so vfe_pix_enable() would program the VFE while pixels
	 * already arrive, which now and then ends in a violation, too.
	 */
	if (vfe_line_is_pix(&vfe->line[VFE_LINE_PIX])) {
		if (READ_ONCE(vfe->wedged)) {
			mutex_unlock(&vfe->stream_lock);
			dev_err(vfe->camss->dev, "VFE%u: wedged, reboot required\n",
				vfe->id);
			return -EIO;
		}
	}

	if (!vfe->stream_count) {
		vfe->rdi_lost = false;
		vfe_enable_irq_common(vfe);
	} else if (vfe->rdi_lost || vfe_line_is_pix(line)) {
		mutex_unlock(&vfe->stream_lock);
		dev_dbg(vfe->camss->dev, "VFE%u: stop the running RDI first\n",
			vfe->id);
		return -EBUSY;
	}

	if (vfe_line_is_pix(line))
		vfe->pix_active = true;

	vfe->stream_count++;

	mutex_unlock(&vfe->stream_lock);

	if (vfe_line_is_pix(line)) {
		ret = vfe_pix_enable(line);
		if (ret < 0) {
			mutex_lock(&vfe->stream_lock);
			vfe->pix_active = false;
			vfe->stream_count--;
			mutex_unlock(&vfe->stream_lock);
			return ret;
		}

		/* Released by vfe_pix_disable(), also after a failed start. */
		latency = READ_ONCE(vfe170_cpu_latency_us);
		if (latency >= 0)
			cpu_latency_qos_add_request(&vfe->pix_qos, latency);

		vfe->was_streaming = 1;

		return 0;
	}

	ret = vfe_get_output(line);
	if (ret < 0)
		goto error_get_output;

	ret = vfe_enable_output_v2(line);
	if (ret < 0)
		goto error_enable_output;

	vfe->was_streaming = 1;

	return 0;

error_enable_output:
	vfe_put_output(line);

error_get_output:
	mutex_lock(&vfe->stream_lock);

	vfe->stream_count--;

	mutex_unlock(&vfe->stream_lock);

	return ret;
}

/*
 * vfe_isr_sof - Process start of frame interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_sof(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	/* nop */
}

/*
 * vfe_isr_reg_update - Process reg update interrupt
 * @vfe: VFE Device
 * @line_id: VFE line
 */
static void vfe_isr_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct vfe_output *output;
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update_clear(vfe, line_id);

	output = &vfe->line[line_id].output;

	if (output->wait_reg_update) {
		output->wait_reg_update = 0;
		complete(&output->reg_update);
	}

	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/*
 * vfe_isr_wm_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
static void vfe_isr_wm_done(struct vfe_device *vfe, u8 wm)
{
	enum vfe_line_id id;
	struct vfe_line *line;
	struct camss_buffer *ready_buf;
	struct vfe_output *output;
	unsigned long flags;
	u32 index;
	u64 ts = ktime_get_ns();

	spin_lock_irqsave(&vfe->output_lock, flags);

	id = vfe->wm_output_map[wm];
	if ((unsigned int)id >= ARRAY_SIZE(vfe->line)) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Received wm done for unmapped index\n");
		goto out_unlock;
	}
	line = &vfe->line[id];

	/* PIX planes complete through their composite group only */
	if (vfe_line_is_pix(line))
		goto out_unlock;

	output = &line->output;

	ready_buf = output->buf[0];
	if (!ready_buf) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Missing ready buf %d!\n", output->state);
		goto out_unlock;
	}

	ready_buf->vb.vb2_buf.timestamp = ts;
	ready_buf->vb.sequence = output->sequence++;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
	if (trace_camss_rdi_wm_done_enabled() &&
	    vfe->camss->res->version == CAMSS_7150 && !vfe->id &&
	    line->id == VFE_LINE_RDI0)
		trace_camss_rdi_wm_done(vfe->id, line->id,
				      ready_buf->vb.sequence,
				      ready_buf->vb.vb2_buf.index, ts);
#endif

	index = 0;
	output->buf[0] = output->buf[1];
	if (output->buf[0])
		index = 1;

	/* vfe_rdi_disable_shared() waits until the master has used its addresses */
	if (output->state == VFE_OUTPUT_STOPPING) {
		output->buf[index] = NULL;
		complete(&output->reg_update);
	} else {
		output->buf[index] = vfe_buf_get_pending(output);
	}

	if (output->buf[index])
		vfe_wm_update(vfe, output->wm_idx[0], output->buf[index]->addr[0], line);
	else
		output->gen2.active_num--;

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	vb2_buffer_done(&ready_buf->vb.vb2_buf, VB2_BUF_STATE_DONE);

	return;

out_unlock:
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

/* RESET_ACK status and its clear, KUnit static stub points */
static bool vfe_reset_ack_status(struct vfe_device *vfe)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_reset_ack_status, vfe);

	return readl(vfe->base + VFE_IRQ_STATUS_0) & STATUS_0_RESET_ACK;
}

static void vfe_reset_ack_clear(struct vfe_device *vfe)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_reset_ack_clear, vfe);

	writel_relaxed(STATUS_0_RESET_ACK, vfe->base + VFE_IRQ_CLEAR_0);
	writel(CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);
}

/*
 * vfe_reset_170 - Serialized global reset (titan170_pix)
 *
 * Used for every reset of a PIX capable VFE: stream stop and power-up. The
 * ISR is kept off the line for the whole sequence, so only this function
 * consumes RESET_ACK: drain a stale acknowledge and require it to clear,
 * issue the reset, poll for a fresh acknowledge, clear it.
 *
 * A reset that is not acknowledged leaves the bus state unknown, and a
 * late acknowledge could later pass for a new one. Fail closed: the VFE is
 * wedged until reboot and no further reset is attempted.
 */
static int vfe_reset_170(struct vfe_device *vfe)
{
	bool ack;
	int ret;

	if (READ_ONCE(vfe->wedged))
		return -EIO;

	disable_irq(vfe->irq);

	vfe_reset_ack_clear(vfe);
	if (vfe_reset_ack_status(vfe)) {
		ret = -EIO;
		dev_crit(vfe->camss->dev, "VFE%u: stale reset acknowledge does not clear\n",
			 vfe->id);
		goto out;
	}

	vfe->res->hw_ops->global_reset(vfe);

	ret = read_poll_timeout(vfe_reset_ack_status, ack, ack, 100,
				VFE_RESET_TIMEOUT_US, false, vfe);
	if (!ret)
		vfe_reset_ack_clear(vfe);
	else
		dev_crit(vfe->camss->dev, "VFE%u: reset not acknowledged\n", vfe->id);

out:
	if (ret)
		WRITE_ONCE(vfe->wedged, true);
	enable_irq(vfe->irq);

	return ret;
}

/*
 * vfe_pix_disable - Stop the PIX line
 *
 * Once STOPPING is set under output_lock no IRQ queues copy work, so the
 * cancels below leave none behind. vb2 buffers are never DMA targets (the
 * node uses vb2-vmalloc), so they can always be returned. The driver frames
 * of every ring in use can be freed only once a reset confirmed the bus
 * idle; otherwise all of them are abandoned for good and the VFE stays
 * wedged until reboot.
 */
static int vfe_pix_disable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	struct vfe_pix_staging *st = &output->pix;
	unsigned long flags;
	unsigned int i;
	int ret;

	spin_lock_irqsave(&vfe->output_lock, flags);
	output->state = VFE_OUTPUT_STOPPING;
	writel_relaxed(0, vfe->base + VFE_BUS_COMP_MASK(VFE_PIX_COMP_GRP));
	writel_relaxed(0, vfe->base + VFE_CAMIF_CFG);
	for (i = 0; i < VFE_PIX_RINGS; i++)
		if (st->ring[i].ops)
			st->ring[i].ops->stop(vfe, &st->ring[i]);
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	vfe_stats_error(line);

	/* a copy in progress completes its vb2 buffer; no new ones start */
	vfe_params_error(line);
	vfe_params_stop_hw(line);
	for (i = 0; i < VFE_PIX_RINGS; i++)
		if (st->ring[i].ops)
			cancel_work_sync(&st->ring[i].copy_work);

	ret = vfe_reset(vfe);

	spin_lock_irqsave(&vfe->output_lock, flags);
	output->state = VFE_OUTPUT_IDLE;
	for (i = 0; i < VFE_PIX_RINGS; i++)
		st->ring[i].nready = st->ring[i].nheld = 0;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	/* one reset for the whole bus: no ring is freed unless it is confirmed */
	for (i = 0; i < VFE_PIX_RINGS; i++)
		if (st->ring[i].ops)
			vfe_pix_release_frames(vfe, &st->ring[i], ret);
	vfe_put_output(line);

	if (cpu_latency_qos_request_active(&vfe->pix_qos))
		cpu_latency_qos_remove_request(&vfe->pix_qos);

	mutex_lock(&vfe->stream_lock);
	vfe->pix_active = false;
	vfe->stream_count--;
	vfe->rdi_lost = !ret && vfe->stream_count;
	mutex_unlock(&vfe->stream_lock);

	vfe_rdi_signal_all_lost(vfe);

	if (ret)
		dev_crit(vfe->camss->dev,
			 "VFE%u PIX: reset not confirmed, %zu bytes of DMA frames retained, VFE disabled until reboot\n",
			 vfe->id, vfe->quarantined);

	return ret;
}

/* A frame period with margin: VBLANK stretches a frame to 836 ms */
#define VFE_RDI_STOP_TIMEOUT_MS	1000

/*
 * vfe_rdi_disable_shared - Stop an RDI line while another line streams
 *
 * The global reset of vfe_disable() would stop the other lines too. The write
 * master keeps the image addresses it has not used yet, also when disabled,
 * and would write to them after the next start. Give it no new ones and let
 * it fill those it has, at most two frames. Then disable it as stock
 * cam_vfe_bus_stop_wm() does and latch it with the RDI's register update;
 * once that is acknowledged, at the RDI's next frame boundary, the master
 * writes no more and the buffers can be returned. If a frame or the
 * acknowledge does not come reset after all: that stops every line, but no
 * DMA reaches a returned buffer. The other lines report it, and nothing starts
 * until they have stopped.
 */
static int vfe_rdi_disable_shared(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_line *pix = &vfe->line[VFE_LINE_PIX];
	struct vfe_output *output = &line->output;
	bool reset = false, fault = false;
	unsigned long flags;
	bool filling;
	int ret = 0;

	spin_lock_irqsave(&vfe->output_lock, flags);
	output->state = VFE_OUTPUT_STOPPING;
	reinit_completion(&output->reg_update);
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	do {
		spin_lock_irqsave(&vfe->output_lock, flags);
		filling = output->buf[0];
		if (!filling) {
			vfe_wm_stop(vfe, output->wm_idx[0]);
			reinit_completion(&output->reg_update);
			output->wait_reg_update = 1;
			vfe_reg_update(vfe, line->id);
		}
		spin_unlock_irqrestore(&vfe->output_lock, flags);

		if (!wait_for_completion_timeout(&output->reg_update,
						 msecs_to_jiffies(VFE_RDI_STOP_TIMEOUT_MS))) {
			dev_err(vfe->camss->dev, "VFE%u RDI%u: stop not acknowledged, resetting\n",
				vfe->id, line->id);
			ret = vfe_reset(vfe);
			reset = true;
			break;
		}
	} while (filling);

	spin_lock_irqsave(&vfe->output_lock, flags);
	output->wait_reg_update = 0;
	output->gen2.active_num = 0;
	if (reset && READ_ONCE(vfe->pix_active))
		fault = vfe_pix_fault_locked(&pix->output);
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	vfe_put_output(line);

	mutex_lock(&vfe->stream_lock);
	vfe->stream_count--;
	if (reset)
		vfe->rdi_lost = !ret;
	mutex_unlock(&vfe->stream_lock);

	if (fault)
		vfe_pix_signal_fault(pix);
	if (reset)
		vfe_rdi_signal_all_lost(vfe);

	return ret;
}

/*
 * The video nodes stop one at a time (camss-video.c), so stream_count cannot
 * change between the test and the stop. ponytail: a PIX stop resets the VFE
 * and with it a still running RDI, whose queue then reports an error; stop the
 * RDI first (libcamera does). Its write master is off already.
 */
static int vfe_disable_170(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	bool shared;

	if (vfe_line_is_pix(line))
		return vfe_pix_disable(line);

	mutex_lock(&vfe->stream_lock);
	shared = vfe->stream_count > 1 && !vfe->rdi_lost;
	mutex_unlock(&vfe->stream_lock);

	return shared ? vfe_rdi_disable_shared(line) : vfe_disable(line);
}

static const struct vfe_isr_ops vfe_isr_ops_170 = {
	.reset_ack = vfe_isr_reset_ack,
	.halt_ack = vfe_isr_halt_ack,
	.reg_update = vfe_isr_reg_update,
	.sof = vfe_isr_sof,
	.comp_done = vfe_isr_comp_done,
	.wm_done = vfe_isr_wm_done,
};

static const struct camss_video_ops vfe_video_ops_170 = {
	.queue_buffer = vfe_queue_buffer_v2,
	.flush_buffers = vfe_flush_buffers,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->isr_ops = vfe_isr_ops_170;
	vfe->video_ops = vfe_video_ops_170;
}

const struct vfe_hw_ops vfe_ops_170 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.reset = vfe_reset_170,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_disable_170,
	.vfe_enable = vfe_enable,
	.vfe_halt = vfe_halt,
	.violation_read = vfe_violation_read,
	.vfe_wm_start = vfe_wm_start,
	.vfe_wm_stop = vfe_wm_stop,
	.vfe_wm_update = vfe_wm_update,
};

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_KUNIT_TEST)
#include "camss-vfe-17x-test.c"
#endif
