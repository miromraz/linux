// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-170.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v170
 *
 * Copyright (C) 2020-2021 Linaro Ltd.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/unaligned.h>
#include <media/v4l2-event.h>

#include <kunit/static_stub.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-ife-pack.h"
#include "camss-vfe-stats-pack.h"

/* Experimental, fixed-mode uniform-Y histogram alongside PIX. */
bool vfe170_bhist;
module_param_named(titan170_bhist, vfe170_bhist, bool, 0444);
MODULE_PARM_DESC(titan170_bhist, "Enable experimental Titan170 PIX BHIST statistics");

bool vfe170_awbbg;
module_param_named(titan170_awbbg, vfe170_awbbg, bool, 0444);
MODULE_PARM_DESC(titan170_awbbg, "Add experimental Bayer-even AWB-BG grid to BHIST");

bool vfe170_3a;
module_param_named(titan170_3a, vfe170_3a, bool, 0444);
MODULE_PARM_DESC(titan170_3a, "Stock 3A statistics profile; full-width sensor modes only");

bool vfe170_tlbg;
module_param_named(titan170_tlbg, vfe170_tlbg, bool, 0444);
MODULE_PARM_DESC(titan170_tlbg, "Add stock tintless BG (WM13) to the titan170_3a statistics");

bool vfe170_bf;
module_param_named(titan170_bf, vfe170_bf, bool, 0444);
MODULE_PARM_DESC(titan170_bf, "Add stock BF/AF statistics (WM14, 5x5 windows) to titan170_3a");
/* Tells userspace the parameters take CAMSS_PARAMS_BF_EXPERIMENTAL */
static bool vfe170_bf_params = true;
module_param_named(titan170_bf_params, vfe170_bf_params, bool, 0444);
MODULE_PARM_DESC(titan170_bf_params, "BF windows and filters can be set per frame (read only)");

/* Tells userspace the parameters take CAMSS_PARAMS_CROP_EXPERIMENTAL */
static bool vfe170_crop_params = true;
module_param_named(titan170_crop_params, vfe170_crop_params, bool, 0444);
MODULE_PARM_DESC(titan170_crop_params, "The zoom window can be set per frame (read only)");

bool vfe170_rs;
module_param_named(titan170_rs, vfe170_rs, bool, 0444);
MODULE_PARM_DESC(titan170_rs, "Add row-sum statistics (WM17, 16x867 or 16x868) to titan170_3a");

/* Tells userspace a PIX format with room for DS4/DS16 gets them */
static bool vfe170_ds_sizeimage = true;
module_param_named(titan170_ds_sizeimage, vfe170_ds_sizeimage, bool, 0444);
MODULE_PARM_DESC(titan170_ds_sizeimage, "DS4/DS16 follow NV12 when sizeimage has room for them (read only)");

/* Tells userspace titan170_3a works with every sensor of the statistics table */
static bool vfe170_sensors = true;
module_param_named(titan170_sensors, vfe170_sensors, bool, 0444);
MODULE_PARM_DESC(titan170_sensors, "titan170_3a has a profile for each A52q sensor (read only)");

static bool vfe170_iq_readback;
module_param_named(titan170_iq_readback, vfe170_iq_readback, bool, 0444);
MODULE_PARM_DESC(titan170_iq_readback, "TEMPORARY debug: Trace IQ registers and replay LUTs once before the first PIX frame");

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
#define		STATUS_1_RDI_OVERFLOW			GENMASK(5, 2)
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

#define VFE_BUS_WM_DEBUG_STATUS_CFG		(0x226c)
#define		DEBUG_STATUS_CFG_STATUS0(n)	BIT(n)
#define		DEBUG_STATUS_CFG_STATUS1(n)	BIT(8 + (n))

/*
 * Groups that are done when both IFEs have written them (cam_vfe_bus_ver2.c):
 * the masks are the same in both, only the master reports.
 */
#define VFE_BUS_DUAL_MASTER_COMP_CFG		(0x2028)
#define		DUAL_MASTER_COMP_INTRA(n)	(1 << (n) * 2)
#define VFE_BUS_DUAL_COMP_MASK(n)		(0x202c + (n) * 4)
#define VFE_BUS_WM_ADDR_SYNC_CFG		(0x207c)
#define		ADDR_SYNC_SLAVE(n)		BIT(n)
#define		ADDR_SYNC_INTRA(n)		(1 << ((n) * 2 + 8))
#define VFE_BUS_WM_ADDR_SYNC_MASK(n)		(0x2088 + (n) * 4)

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
#define		ZOOM_EN_DS			(GENMASK(15, 10) | GENMASK(8, 5))
#define		PACKER_FMT_PLAIN_128		0x0
#define VFE_PIX_COMP_GRP		0
#define VFE_STATS_COMP_GRP	1
#define VFE_STATS_WM		16
#define VFE_HDR_BE_WM		11
#define VFE_HDR_BHIST_WM	12
#define VFE_TL_BG_WM		13
#define VFE_BF_WM		14
#define VFE_BG_WM		15
#define VFE_RS_WM		17
#define VFE_STATS_CFG		0xaac
#define VFE_BHIST_OFFSET	0xbe4
#define VFE_BHIST_COUNT		0xbe8
#define		WM_CFG_LINE_MODE_EN	(1 << WM_CFG_EN)

#define		PACKER_FMT_PLAIN_16_16BPP	(0x5)
#define		PACKER_FMT_PLAIN_8_LSB_MSB_10	(0xe)
#define VFE_BUS_WM_BURST_LIMIT(n)		(0x225c + (n) * 0x100)

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	u32 reset_bits = GLOBAL_RESET_CMD_CORE		|
			 GLOBAL_RESET_CMD_CAMIF		|
			 GLOBAL_RESET_CMD_BUS		|
			 GLOBAL_RESET_CMD_BUS_BDG	|
			 GLOBAL_RESET_CMD_REGISTER	|
			 GLOBAL_RESET_CMD_TESTGEN	|
			 GLOBAL_RESET_CMD_DSP		|
			 GLOBAL_RESET_CMD_IDLE_CGC	|
			 GLOBAL_RESET_CMD_RDI0		|
			 GLOBAL_RESET_CMD_RDI1		|
			 GLOBAL_RESET_CMD_RDI2		|
			 GLOBAL_RESET_CMD_RDI3;

	WRITE_ONCE(vfe->error_snapshot_taken, false);

	writel_relaxed(BIT(31), vfe->base + VFE_IRQ_MASK_0);

	/* Make sure IRQ mask has been written before resetting */
	wmb();

	writel_relaxed(reset_bits, vfe->base + VFE_GLOBAL_RESET_CMD);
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
	val = WM_ADDR_NO_SYNC_DEFAULT_VAL & ~vfe->sync_wms;
	writel_relaxed(val, vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);
}

/*
 * A companion RDI line touches the hardware only while PIX streams. Its
 * start before PIX is deferred to vfe_pix_start_companions(), which also
 * restores it after a PIX stop, whose reset takes the whole bus down.
 * Locked.
 */
static bool vfe_line_is_deferred(struct vfe_line *line)
{
	return line->companion &&
	       to_vfe(line)->line[VFE_LINE_PIX].output.state != VFE_OUTPUT_ON;
}

static void vfe_wm_start(struct vfe_device *vfe, u8 wm, struct vfe_line *line)
{
	u32 val;

	if (vfe_line_is_deferred(line))
		return;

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
	/* The address slots keep the old buffers until the next reset. */
	if (wm < VFE_LINE_PIX && vfe->line[wm].companion &&
	    !vfe_line_is_deferred(&vfe->line[wm]))
		vfe->companions_used |= BIT(wm);

	/* Disable WM */
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(wm));
}

static void vfe_wm_update(struct vfe_device *vfe, u8 wm, u32 addr,
			  struct vfe_line *line)
{
	struct v4l2_pix_format_mplane *pix =
		&line->video_out.active_fmt.fmt.pix_mp;
	u32 stride = pix->plane_fmt[0].bytesperline;

	if (vfe_line_is_deferred(line))
		return;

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
	u32 bit = vfe_reg_update_bit(vfe, line_id);

	if (vfe_line_is_deferred(&vfe->line[line_id]))
		return;

	vfe->reg_update |= bit;

	/* Enforce ordering between previous reg writes and reg update */
	wmb();

	/* Each path on its own, as stock, not again those still pending */
	writel_relaxed(bit, vfe->base + VFE_REG_UPDATE_CMD);

	/* Enforce ordering between reg update and subsequent reg writes */
	wmb();
}

/*
 * vfe_pix_group - Write masters whose frame completes as one, over both IFEs
 *
 * One IFE uses a plain composite group. Two share a dual group of the same
 * number and switch to the next address together. Locked, with @wms still off.
 */
static void vfe_pix_group(struct vfe_device *vfe, unsigned int n, u32 wms)
{
	if (vfe->half.side == VFE_WHOLE) {
		writel_relaxed(wms, vfe->base + VFE_BUS_COMP_MASK(n));
		return;
	}
	writel_relaxed(wms, vfe->base + VFE_BUS_DUAL_COMP_MASK(n));
	writel_relaxed(wms, vfe->base + VFE_BUS_WM_ADDR_SYNC_MASK(n));
	vfe_reg_set(vfe, VFE_BUS_WM_ADDR_SYNC_CFG, ADDR_SYNC_INTRA(n) |
		    (vfe->half.side == VFE_RIGHT ? ADDR_SYNC_SLAVE(n) : 0));
	if (vfe->half.side == VFE_LEFT)
		vfe_reg_set(vfe, VFE_BUS_DUAL_MASTER_COMP_CFG,
			    DUAL_MASTER_COMP_INTRA(n));
	vfe->sync_wms |= wms;
	writel_relaxed(WM_ADDR_NO_SYNC_DEFAULT_VAL & ~vfe->sync_wms,
		       vfe->base + VFE_BUS_WM_ADDR_SYNC_NO_SYNC);
}

static void vfe_pix_group_stop(struct vfe_device *vfe, unsigned int n)
{
	writel_relaxed(0, vfe->base + (vfe->half.side == VFE_WHOLE ?
				       VFE_BUS_COMP_MASK(n) : VFE_BUS_DUAL_COMP_MASK(n)));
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

/*
 * The right half of a picture: errors only. The left one reports its frames,
 * and nothing else runs on a borrowed VFE.
 */
static void vfe_enable_irq_borrowed(struct vfe_device *vfe)
{
	writel_relaxed(MASK_0_RESET_ACK | VFE170_PIX_TOP_ERROR0,
		       vfe->base + VFE_IRQ_MASK_0);
	writel_relaxed(VFE170_PIX_TOP_ERROR1 | MASK_1_CAMIF_ERROR,
		       vfe->base + VFE_IRQ_MASK_1);
	writel_relaxed(STATUS0_COMP_ERROR | STATUS0_COMP_OVERWRITE |
		       STATUS0_OVERFLOW | STATUS0_VIOLATION,
		       vfe->base + VFE_BUS_IRQ_MASK(0));
	writel_relaxed(0, vfe->base + VFE_BUS_IRQ_MASK(1));
	writel_relaxed(STATUS2_DUAL_COMP_ERROR | STATUS2_DUAL_COMP_OVERWRITE,
		       vfe->base + VFE_BUS_IRQ_MASK(2));
}

/*
 * A stalled RDI start (SM7125, C1) makes the write master issue writes at
 * IOVA 0, and each such start faults the camss SMMU context bank. The DMA
 * API never allocates IOVA 0; map a zeroed page there so a stalled start
 * costs no context fault.
 */
struct vfe_iova0_guard {
	struct iommu_domain *domain;
	struct page *page;
};

static void vfe_iova0_guard_release(void *data)
{
	struct vfe_iova0_guard *g = data;

	iommu_unmap(g->domain, 0, PAGE_SIZE);
	__free_page(g->page);
}

static void vfe_iova0_guard(struct device *dev)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(dev);
	struct vfe_iova0_guard *g;

	/* Once per camss device: the second VFE finds it mapped */
	if (!domain || iommu_iova_to_phys(domain, 0))
		return;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return;
	g->domain = domain;
	g->page = alloc_page(GFP_KERNEL | __GFP_ZERO);
	if (!g->page)
		return;
	if (iommu_map(domain, 0, page_to_phys(g->page), PAGE_SIZE,
		      IOMMU_READ | IOMMU_WRITE, GFP_KERNEL)) {
		__free_page(g->page);
		dev_warn(dev, "IOVA 0 guard page not mapped\n");
		return;
	}
	if (devm_add_action_or_reset(dev, vfe_iova0_guard_release, g))
		dev_warn(dev, "IOVA 0 guard page not kept\n");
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
 * RGB LUT -> CST (stock BT.601 full range) -> MNDS (isotropic) -> centre
 * crop/round/clamp -> FULL NV12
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

static const struct vfe_pix_bayer *vfe_pix_find_bayer(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe_pix_bayer); i++)
		if (vfe_pix_bayer[i].code == code)
			return &vfe_pix_bayer[i];

	return NULL;
}

static void vfe_pix_scale_dir(struct vfe_device *vfe, u32 reg, u32 in, u32 out,
			      const struct vfe_half *half, u32 org, u32 last)
{
	u32 count, start, pad;
	u32 ratio = in / out;
	u32 reso = ratio < 4 ? 3 : ratio < 8 ? 2 : ratio < 16 ? 1 : 0;
	u32 phase = div_u64((u64)in << (reso + SCALE_INTERP_SHIFT), out);

	writel_relaxed((in - 1) | (out - 1) << 16, vfe->base + reg + SCALE_IMAGE_SIZE);
	writel_relaxed(phase | reso << SCALE_PHASE_INTERP_RESO,
		       vfe->base + reg + SCALE_PHASE);
	/* single stripe: all zero, no skip, no padding, input size n-1 */
	vfe_half_scale(half, in, out, org, last, phase, reso + SCALE_INTERP_SHIFT,
		       &count, &start, &pad);
	writel_relaxed(count, vfe->base + reg + SCALE_STRIPE_0);
	writel_relaxed(start, vfe->base + reg + SCALE_STRIPE_1);
	writel_relaxed(pad, vfe->base + reg + SCALE_PAD);
}

/* @sub: 1 for luma, 2 for chroma, of the @out_w x @out_h luma picture */
static void vfe_pix_scale(struct vfe_device *vfe, u32 base, u32 in_w, u32 in_h,
			  u32 out_w, u32 out_h, u32 sub)
{
	static const struct vfe_half whole;

	writel_relaxed(SCALE_CFG_H_MN_EN | SCALE_CFG_V_MN_EN,
		       vfe->base + base + SCALE_CFG);
	vfe_pix_scale_dir(vfe, base + SCALE_H, in_w, out_w / sub, &vfe->half,
			  vfe_half_origin(&vfe->half, in_w, out_w) / sub,
			  vfe_half_scale_last(&vfe->half, in_w, out_w));
	vfe_pix_scale_dir(vfe, base + SCALE_V, in_h, out_h / sub, &whole, 0, 0);
}

/* 10-bit pipeline to 8-bit output, window of @width x @height at (@x, @y) */
static void vfe_pix_out_rnd_clamp(struct vfe_device *vfe, u32 base, u32 x,
				  u32 y, u32 width, u32 height,
				  bool interleaved)
{
	writel_relaxed(OUT_CROP_EN | OUT_ROUND_EN | OUT_CLAMP_EN,
		       vfe->base + base + OUT_CROP_RND_CLAMP_CFG);
	writel_relaxed(vfe_pix_crop(y, height), vfe->base + base + OUT_CROP_LINE_CFG);
	writel_relaxed(vfe_pix_crop(x, width), vfe->base + base + OUT_CROP_PIXEL_CFG);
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
static void vfe_dmi64_write(struct vfe_device *vfe, u32 lo, u32 hi)
{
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
	u32 lsc[ARRAY_SIZE(config->lsc)];
	unsigned int i;

	memcpy(lsc, config->lsc, sizeof(lsc));
	vfe_half_mesh(&vfe->half, (lsc[1] & 0xffff) + 1, (lsc[3] & 0xfff) + 1,
		      &lsc[7], &lsc[8]);
	for (i = 0; i < ARRAY_SIZE(lsc); i++)
		writel_relaxed(lsc[i] | (!i ? bank << 16 : 0),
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
		{ 0xbac, 0xbc4 }, { 0xc10, 0xc10 }, { 0xcac, 0xcac },
		{ 0xae4, 0xb10 }, { 0xb40, 0xb60 }, { 0xb78, 0xba8 },
		{ 0xbec, 0xbf4 }, { 0xc9c, 0xca8 },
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

static u32 vfe_pix_cols(struct vfe_cols cols)
{
	return vfe_pix_crop(cols.first, cols.len);
}

/*
 * vfe_pix_place(), and the columns of it that this IFE makes. Two IFEs have
 * their window in the middle, where the stock crops hold: vfe_params checked.
 */
static void vfe_pix_place_half(struct vfe_device *vfe, u32 w, u32 h, u32 ow, u32 oh,
			       const u16 crop[4], u32 *sw, u32 *sh, u32 *y,
			       struct vfe_half_out *out)
{
	u32 x;

	vfe_pix_place(w, h, ow, oh, crop, sw, sh, &x, y);
	if (vfe->half.side != VFE_WHOLE)
		vfe_split_place(w, crop[2] ?: min(w, h * ow / oh), ow, sw, &x);
	vfe_half_output(&vfe->half, w, *sw, x, ow, out);
}

/*
 * Single-stripe MN scale covering the source pad at one ratio for both
 * directions, chroma 4:2:0; the output crop takes the window. These, with the
 * pre-crop of the DS outputs, are the registers stock writes for every frame.
 */
static void vfe_pix_window(struct vfe_device *vfe, u32 w, u32 h, u32 ow, u32 oh,
			   const u16 crop[4], bool ds)
{
	struct vfe_half_out out;
	u32 sw, sh, x, y;
	unsigned int c;

	vfe_pix_place_half(vfe, w, h, ow, oh, crop, &sw, &sh, &y, &out);
	x = out.full.first;
	ow = out.full.len;
	vfe_pix_scale(vfe, VFE_SCALE_VID_Y, w, h, sw, sh, 1);
	vfe_pix_scale(vfe, VFE_SCALE_VID_CBCR, w, h, sw, sh, 2);

	/* chroma is interleaved CbCr: ow samples per line, oh / 2 lines */
	vfe_pix_out_rnd_clamp(vfe, VFE_FULL_OUT_Y, x, y, ow, oh, false);
	vfe_pix_out_rnd_clamp(vfe, VFE_FULL_OUT_C, x, y / 2, ow, oh / 2, true);
	for (c = 0; ds && c < 2; c++) {
		writel_relaxed(vfe_pix_crop(y >> c, oh >> c),
			       vfe->base + VFE_DS_CROP(0, c) + DS_CROP_PRE_LINE);
		writel_relaxed(vfe_pix_cols(out.ds_in[0]),
			       vfe->base + VFE_DS_CROP(0, c) + DS_CROP_PRE_PIXEL);
		if (vfe->half.side == VFE_WHOLE)
			continue;
		/* where the halves meet in the pyramid moves with the zoom */
		writel_relaxed(vfe_pix_cols(out.ds[0]),
			       vfe->base + VFE_DS_CROP(0, c) + DS_CROP_PIXEL);
		writel_relaxed(vfe_pix_cols(out.ds_in[1]),
			       vfe->base + VFE_DS_CROP(1, c) + DS_CROP_PRE_PIXEL);
		writel_relaxed(vfe_pix_cols(out.ds[1]),
			       vfe->base + VFE_DS_CROP(1, c) + DS_CROP_PIXEL);
	}
}

static void vfe_pix_config(struct vfe_device *vfe, const struct vfe_pix_bayer *bayer,
			   u32 w, u32 h, u32 ow, u32 oh,
			   const struct vfe_pix_params *params)
{
	unsigned int i;

	/* clock gating off for bring-up, as the stock HAL does */
	for (i = 0; i < 5; i++)
		writel_relaxed(~0u, vfe->base + VFE_MODULE_CGC_OVERRIDE(i));

	/* the right half switches its registers when the left one does */
	writel_relaxed(bayer->core_pattern | (vfe->half.side == VFE_RIGHT ?
					      CFG_COMPOSITE_REG_UPDATE_EN : 0),
		       vfe->base + VFE_CORE_CFG);

	/* CAMIF: whole frame, no subsampling */
	writel_relaxed(CMD_CLEAR_CAMIF_STATUS, vfe->base + VFE_CAMIF_CMD);
	writel_relaxed(0xf | 0xf << 8, vfe->base + VFE_CAMIF_SKIP_PERIOD);
	writel_relaxed(1, vfe->base + VFE_CAMIF_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed(0x00140014, vfe->base + VFE_CAMIF_EPOCH_IRQ);
	writel_relaxed(vfe_half_width(&vfe->half, w) - 1,
		       vfe->base + VFE_CAMIF_RAW_CROP_WIDTH_CFG);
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
		writel_relaxed(vfe_pix_ccm_word(params->ccm[i]),
			       vfe->base + 0x760 + 4 * i);
	for (i = 0; i < 3; i++)
		writel_relaxed(0, vfe->base + 0x784 + 4 * i);
	writel_relaxed(params->qfactor, vfe->base + 0x790);

	for (i = 0; i < 3; i++) {
		u32 ch = VFE_COLOR_XFORM_CH(i), cst[4];

		vfe_pix_cst_words(i, cst);
		writel_relaxed(cst[0], vfe->base + ch + CST_COEFF_CFG_0);
		writel_relaxed(cst[1], vfe->base + ch + CST_COEFF_CFG_1);
		writel_relaxed(cst[2], vfe->base + ch + CST_OFFSET_CFG);
		writel_relaxed(cst[3], vfe->base + ch + CST_CLAMP_CFG);
	}

	vfe_pix_window(vfe, w, h, ow, oh, params->crop, false);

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
 * Stock IFE DS4/DS16 pyramid (stock dual-IFE preview registers, recombined
 * for one IFE): two 4:1 stages after the video scaler, packed PD10 by R2PD.
 * PD10 is 8 bytes per 2x2 block, so a write-master line holds two image
 * rows: width = pixels * 4 bytes, height = rows / 2, as cam_vfe_bus_ver2.c.
 * Strides and slice heights are stock IPE_RT's (1536x136, 384x36 at
 * 1440x1080; 1920x180, 576x48 at 1920x1440): bytes rounded up to a
 * multiple of 192, lines to 4.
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
	ds[1].h = DIV_ROUND_UP(ds[0].h, 4);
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
 * vfe_pix_layout - What the write masters fill for this stream
 *
 * Stock acquires the IFE DS4/DS16 output ports per usecase, only when the
 * pipeline links them to a consumer. A stream asks for them here by giving
 * its format a sizeimage with room for both, page aligned, after NV12; any
 * other stream gets NV12 alone. Returns the bytes of a frame; ds_offset[]
 * stays 0 without DS.
 */
static size_t vfe_pix_layout(u32 ow, u32 oh, u32 bpl, u32 sizeimage,
			     struct vfe_pix_ds ds[2], u32 ds_offset[2])
{
	size_t size = (size_t)bpl * oh * 3 / 2, ds4, ds16, end;

	ds_offset[0] = 0;
	ds_offset[1] = 0;
	if (vfe_pix_ds_geometry(ow, oh, ds))
		return size;
	ds4 = ALIGN(size, PAGE_SIZE);
	ds16 = ALIGN(ds4 + ds[0].stride * ds[0].lines, PAGE_SIZE);
	end = ds16 + ds[1].stride * ds[1].lines;
	if (end > sizeimage)
		return size;
	ds_offset[0] = ds4;
	ds_offset[1] = ds16;
	return end;
}

static void vfe_pix_ds_config(struct vfe_device *vfe, u32 oh, u32 y,
			      const struct vfe_half_out *out,
			      const struct vfe_pix_ds ds[2])
{
	/* Stage inputs: the video output, then the DS4 output. */
	const u32 in_h[2] = { oh, ds[0].h };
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
			writel_relaxed(vfe_pix_crop(n ? 0 : y >> c, in_h[n] >> c),
				       vfe->base + base + DS_CROP_PRE_LINE);
			writel_relaxed(vfe_pix_cols(out->ds_in[n]),
				       vfe->base + base + DS_CROP_PRE_PIXEL);
			writel_relaxed(OUT_CROP_EN | OUT_ROUND_EN | OUT_CLAMP_EN,
				       vfe->base + base + DS_CROP_RND_CLAMP);
			writel_relaxed((ds[n].h >> c) - 1, vfe->base + base + DS_CROP_LINE);
			writel_relaxed(vfe_pix_cols(out->ds[n]),
				       vfe->base + base + DS_CROP_PIXEL);
			/* 10-bit PD10 output: no round-off bits, clamp 1023 */
			writel_relaxed(1023 << OUT_CLAMP_MAX_SHIFT, vfe->base + base + DS_CROP_CLAMP);
			writel_relaxed((c ? OUT_ROUND_INTERLEAVED : 0) | OUT_ROUND_PATTERN(3),
				       vfe->base + base + DS_CROP_ROUNDING);
		}
		vfe_pix_wm_config(vfe, VFE_PIX_WM_DS(n), ALIGN(out->ds[n].len * 4, 16),
				  ds[n].h / 2, ds[n].stride);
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
	const struct vfe_pix_staging *st = &ring->line->output.pix;
	struct vfe_device *hw;

	vfe_for_each_half(hw, vfe) {
		dma_addr_t y = ring->frame[idx].dma + hw->half_offset[0];

		writel_relaxed(y, hw->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_Y));
		writel_relaxed(y + st->c_offset,
			       hw->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_C));
		trace_camss_pix_addr(hw->id, st->generation, VFE_PIX_WM_Y, idx, y);
		trace_camss_pix_addr(hw->id, st->generation, VFE_PIX_WM_C, idx,
				     y + st->c_offset);
		if (!st->ds_offset[0])
			continue;
		y = ring->frame[idx].dma;
		writel_relaxed(y + st->ds_offset[0] + hw->half_offset[1],
			       hw->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_DS(0)));
		writel_relaxed(y + st->ds_offset[1] + hw->half_offset[2],
			       hw->base + VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_DS(1)));
	}
}

static void vfe_pix_image_stop(struct vfe_device *vfe, struct vfe_pix_ring *ring)
{
	struct vfe_device *hw;

	vfe_for_each_half(hw, vfe) {
		writel_relaxed(0, hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_Y));
		writel_relaxed(0, hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_C));
		writel_relaxed(0, hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(0)));
		writel_relaxed(0, hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(1)));
	}
}

/* Stats are a frame-mode PLAIN64 stream, not NV12 scanlines. */
static void vfe_bhist_queue_half(struct vfe_device *vfe, u32 generation,
				 dma_addr_t dma, u8 idx)
{
	writel_relaxed(dma,
		       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_STATS_WM));
	trace_camss_pix_addr(vfe->id, generation,
			     VFE_STATS_WM, idx, dma);
	if (vfe_stats_has_bg())
		writel_relaxed(dma + VFE_STATS_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_BG_WM));
	if (vfe_stats_has_bg())
		trace_camss_pix_addr(vfe->id, generation,
				     VFE_BG_WM, idx, dma + VFE_STATS_DMA_SIZE);
	if (vfe170_3a) {
		writel_relaxed(dma + VFE_HDR_BE_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_HDR_BE_WM));
		writel_relaxed(dma + VFE_HDR_BHIST_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_HDR_BHIST_WM));
		trace_camss_pix_addr(vfe->id, generation,
			VFE_HDR_BE_WM, idx, dma + VFE_HDR_BE_OFFSET);
		trace_camss_pix_addr(vfe->id, generation,
			VFE_HDR_BHIST_WM, idx, dma + VFE_HDR_BHIST_OFFSET);
	}
	if (vfe170_tlbg) {
		writel_relaxed(dma + VFE_TL_BG_OFFSET,
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_TL_BG_WM));
		trace_camss_pix_addr(vfe->id, generation,
			VFE_TL_BG_WM, idx, dma + VFE_TL_BG_OFFSET);
	}
	if (vfe170_bf) {
		writel_relaxed(dma + vfe_stats_bf_dma(),
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_BF_WM));
		trace_camss_pix_addr(vfe->id, generation,
			VFE_BF_WM, idx, dma + vfe_stats_bf_dma());
	}
	if (vfe170_rs) {
		writel_relaxed(dma + vfe_stats_rs_offset(),
			       vfe->base + VFE_BUS_WM_IMAGE_ADDR(VFE_RS_WM));
		trace_camss_pix_addr(vfe->id, generation,
			VFE_RS_WM, idx, dma + vfe_stats_rs_offset());
	}}

/* The right half's tables lie behind the left one's, see vfe_stats_join() */
static void vfe_bhist_queue_addr(struct vfe_device *vfe, struct vfe_pix_ring *ring,
				 u8 idx)
{
	struct vfe_device *hw;

	vfe_for_each_half(hw, vfe)
		vfe_bhist_queue_half(hw, ring->line->output.pix.generation,
				     ring->frame[idx].dma +
				     (hw == vfe ? 0 : vfe_stats_dma_size()), idx);
}

static void vfe_bhist_stop_half(struct vfe_device *vfe)
{
	writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_STATS_WM));
	if (vfe_stats_has_bg())
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_BG_WM));
	if (vfe170_3a) {
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BE_WM));
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BHIST_WM));
	}
	if (vfe170_tlbg)
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_TL_BG_WM));
	if (vfe170_bf)
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_BF_WM));
	if (vfe170_rs)
		writel_relaxed(0, vfe->base + VFE_BUS_WM_CFG(VFE_RS_WM));
	vfe_pix_group_stop(vfe, VFE_STATS_COMP_GRP);
	writel_relaxed(0, vfe->base + VFE_MODULE_STATS_EN);
}

static void vfe_bhist_stop(struct vfe_device *vfe, struct vfe_pix_ring *ring)
{
	struct vfe_device *hw;

	vfe_for_each_half(hw, vfe)
		vfe_bhist_stop_half(hw);
}

/*
 * Each half fills its tables without gaps, @n of a row's @cols cells on the
 * left. Make them whole in the left one's place, from the last row up.
 */
static void vfe_stats_join_rows(void *left, const void *right, u32 n, u32 cols,
				u32 rows, size_t cell)
{
	while (rows--) {
		void *row = left + rows * cols * cell;

		memmove(row, left + rows * n * cell, n * cell);
		memcpy(row + n * cell, right + rows * (cols - n) * cell,
		       (cols - n) * cell);
	}
}

/* 25 bit counters; the halves count no pixel twice */
static void vfe_stats_join_bins(__le32 *left, const __le32 *right, unsigned int n)
{
	while (n--)
		left[n] = cpu_to_le32((le32_to_cpu(left[n]) & GENMASK(24, 0)) +
				      (le32_to_cpu(right[n]) & GENMASK(24, 0)));
}

/*
 * Focus regions carry their window's number in bits 54..61 of the second
 * word. Each half has its own only, the rest of its table is zero: see
 * vfe_stats_recycle().
 */
static void vfe_stats_join_bf(void *left, const void *right)
{
	__le64 all[VFE_BF_REGIONS][4] = {};
	const __le64 *half[2] = { left + 8, right + 8 };
	unsigned int i, h, id;

	for (h = 0; h < 2; h++)
		for (i = 0; i < VFE_BF_REGIONS; i++) {
			const __le64 *r = half[h] + i * 4;

			id = le64_to_cpu(r[1]) >> 54 & 0xff;
			if ((r[0] || r[1]) && id < VFE_BF_REGIONS)
				memcpy(all[id], r, sizeof(all[id]));
		}
	memcpy(left + 8, all, sizeof(all));
}

/* The tables of two IFEs as one IFE would have written them */
static void vfe_stats_join(const struct vfe_half *half, void *left,
			   const struct vfe_stats *stats)
{
	const void *right = left + vfe_stats_dma_size();
	u32 w = stats->width, n;

	vfe_stats_join_bins(left, right, VFE_STATS_BINS);
	if (!stats->stock)
		return;
	n = vfe_half_left_cells(half, w / VFE_BG_COLS, VFE_SPLIT_MARGIN_BG);
	vfe_stats_join_rows(left + VFE_STATS_DMA_SIZE, right + VFE_STATS_DMA_SIZE,
			    n, VFE_BG_COLS, VFE_BG_ROWS, 24);
	vfe_stats_join_rows(left + VFE_HDR_BE_OFFSET, right + VFE_HDR_BE_OFFSET,
			    n, VFE_BG_COLS, VFE_BG_ROWS, 24);
	vfe_stats_join_bins(left + VFE_HDR_BHIST_OFFSET, right + VFE_HDR_BHIST_OFFSET,
			    VFE_HDR_BHIST_DMA_SIZE / 4);
	if (vfe170_tlbg)
		vfe_stats_join_rows(left + VFE_TL_BG_OFFSET, right + VFE_TL_BG_OFFSET,
				    vfe_half_left_cells(half, w / VFE_TL_BG_COLS,
							VFE_SPLIT_MARGIN_BG),
				    VFE_TL_BG_COLS, VFE_TL_BG_ROWS, 24);
	if (vfe_stats_has_bf(stats->stock))
		vfe_stats_join_bf(left + vfe_stats_bf_dma(), right + vfe_stats_bf_dma());
	if (vfe_stats_has_rs(stats->stock))
		vfe_stats_join_rows(left + vfe_stats_rs_offset(),
				    right + vfe_stats_rs_offset(),
				    vfe_half_left_cells(half, w / VFE_RS_COLS,
							VFE_SPLIT_MARGIN_RS),
				    VFE_RS_COLS, vfe_stats_rs_rows(stats->height), 2);
}

/*
 * Before the hardware gets a frame back: a half with fewer focus windows than
 * the last time must not show old ones. The CPU's writes reach memory with
 * vfe_pix_frame_to_device().
 */
static void vfe_stats_recycle(struct vfe_device *vfe, struct vfe_pix_frame *f)
{
	size_t bf = vfe_stats_bf_dma(), len = 8 + VFE_BF_REGIONS * 32;

	if (!vfe->twin || !vfe170_bf)
		return;
	memset(f->cpu + bf, 0, len);
	memset(f->cpu + vfe_stats_dma_size() + bf, 0, len);
}

static void vfe_bg_serialize(struct camss_stats_awb_bg *dst, const u8 *src,
			     u32 mbus_code, u16 type,
			     const struct vfe_bg_geometry *bg, u16 high)
{
	bool tl = type == CAMSS_STATS_TL_BG_EXPERIMENTAL;
	unsigned int i, n = tl ? VFE_TL_BG_REGIONS : VFE_BG_REGIONS;

	/* The caller zeroes the entire container, including all saturated fields. */
	dst->header.type = type;
	dst->header.size = tl ? VFE_TL_BG_BLOCK_SIZE : VFE_BG_BLOCK_SIZE;
	/* Legacy 2000x1128 GRBG10 measured with bars/fade, including post-BLS sums.
	 * New geometries and other phases retain the unverified-domain marker.
	 */
	if (bg->scale_verified && mbus_code == MEDIA_BUS_FMT_SGRBG10_1X10)
		dst->sample_bits = 14;
	else
		dst->config_flags = CAMSS_AWB_BG_SCALE_UNVERIFIED;
	dst->mbus_code = mbus_code;
	dst->left = bg->left;
	dst->top = bg->top;
	dst->columns = tl ? VFE_TL_BG_COLS : VFE_BG_COLS;
	dst->rows = tl ? VFE_TL_BG_ROWS : VFE_BG_ROWS;
	dst->region_width = bg->width;
	dst->region_height = bg->height;
	for (i = 0; i < 4; i++)
		dst->high[i] = high;
	dst->sample_pattern = 0xffff;
	for (i = 0; i < n; i++, src += 24) {
		struct camss_ife_bg_region_stats *r = &dst->regions[i];

		r->r_sum = get_unaligned_le32(src) & GENMASK(29, 0);
		r->b_sum = get_unaligned_le32(src + 4) & GENMASK(29, 0);
		r->gr_sum = get_unaligned_le32(src + 8) & GENMASK(29, 0);
		r->gb_sum = get_unaligned_le32(src + 12) & GENMASK(29, 0);
		r->r_cnt = get_unaligned_le16(src + 16);
		r->b_cnt = get_unaligned_le16(src + 18);
		r->gr_cnt = get_unaligned_le16(src + 20);
		r->gb_cnt = get_unaligned_le16(src + 22);
	}
}

static int vfe_bhist_copy(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			struct vfe_pix_frame *frame, struct camss_buffer *buf)
{
	struct vfe_bhist_buffer *dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
	const struct vfe_stats *stats = &ring->line->stats;
	const struct vfe_stock_stats *stock = stats->stock;
	const __le32 *src = frame->cpu;
	size_t size = vfe_stats_payload_size();
	size_t rs_size = 0;
	void *tail;
	unsigned int i;

	if (!dst || vb2_plane_size(&buf->vb.vb2_buf, 0) < size)
		return -EINVAL;
	if (vfe170_rs) {
		/* the payload ends with the last row of this picture */
		rs_size = offsetof(struct camss_stats_rs, sums) + VFE_RS_COLS * sizeof(__u16) *
			vfe_stats_rs_rows(vfe_stats_has_rs(stock) ? stats->height : VFE_BF_HEIGHT);
		size -= sizeof(struct camss_stats_rs) - rs_size;
	}
	tail = (void *)dst + size;
	if (vfe->twin)
		vfe_stats_join(&vfe->half, frame->cpu, stats);
	memset(dst, 0, size);
	dst->version = V4L2_ISP_VERSION_V1;
	dst->data_size = size - 8;
	dst->header.type = vfe170_3a ? CAMSS_STATS_STOCK_BHIST_EXPERIMENTAL :
		VFE_STATS_BHIST;
	dst->header.size = sizeof(dst->header) + sizeof(dst->bins);
	for (i = 0; i < VFE_STATS_BINS; i++)
		dst->bins[i] = le32_to_cpu(src[i]);
	if (vfe_stats_has_bg())
		vfe_bg_serialize((void *)(dst + 1), frame->cpu + VFE_STATS_DMA_SIZE,
				 stats->bg_mbus_code, CAMSS_STATS_AWB_BG_EXPERIMENTAL,
				 &stats->bg_geometry, stock ? VFE_STOCK_AWB_BG_HIGH : 0x3fff);
	if (stock) {
		struct camss_stats_awb_bg *be = (void *)(dst + 1) + VFE_BG_BLOCK_SIZE;
		struct camss_stats_hdr_bhist *hist = (void *)be + VFE_BG_BLOCK_SIZE;
		const u8 *raw = frame->cpu + VFE_HDR_BHIST_OFFSET;
		unsigned int ch;

		vfe_bg_serialize(be, frame->cpu + VFE_HDR_BE_OFFSET,
				 stats->bg_mbus_code, CAMSS_STATS_HDR_BE_EXPERIMENTAL,
				 &stats->bg_geometry, stock->hdr_be_high);
		hist->header.type = CAMSS_STATS_HDR_BHIST_EXPERIMENTAL;
		hist->header.size = sizeof(*hist);
		hist->stats_cfg = vfe_stats_3a_cfg(stats->width, stats->height);
		hist->mbus_code = stats->bg_mbus_code;
		hist->width = stats->width;
		hist->height = stats->height;
		for (i = 0; i < 256; i++)
			for (ch = 0; ch < 3; ch++, raw += 4)
				hist->bins[i][ch] = get_unaligned_le32(raw) & GENMASK(24, 0);
		if (vfe170_tlbg) {
			struct vfe_bg_geometry tl =
				vfe_3a_geometry(stats->width, stats->height,
						VFE_TL_BG_COLS, VFE_TL_BG_ROWS);

			vfe_bg_serialize((void *)(hist + 1), frame->cpu + VFE_TL_BG_OFFSET,
					 stats->bg_mbus_code,
					 CAMSS_STATS_TL_BG_EXPERIMENTAL, &tl, 0x3fff);
		}
	}
	if (vfe170_rs) {
		struct camss_stats_rs *rs = tail - rs_size;
		const u8 *raw = frame->cpu + vfe_stats_rs_offset();

		tail = rs;
		rs->header.type = CAMSS_STATS_RS_EXPERIMENTAL;
		rs->header.size = rs_size;
		rs->columns = VFE_RS_COLS;
		rs->rows = vfe_stats_has_rs(stock) ? vfe_stats_rs_rows(stats->height) : 0;
		rs->region_width = stats->width / VFE_RS_COLS;
		rs->region_height = vfe_stats_rs_region_height(stats->height);
		for (i = 0; i < rs->rows * VFE_RS_COLS; i++)
			rs->sums[i] = get_unaligned_le16(raw + 2 * i);
	}
	if (vfe170_bf) {
		struct camss_stats_bf *bf = tail - sizeof(*bf);
		/* the first 64 bits are the hardware's tag, zero in stock */
		const u8 *raw = frame->cpu + vfe_stats_bf_dma() + 8;
		unsigned int j;

		bf->header.type = CAMSS_STATS_BF_EXPERIMENTAL;
		bf->header.size = sizeof(*bf);
		bf->num_regions = vfe_stats_has_bf(stock) ? VFE_BF_REGIONS : 0;
		for (i = 0; i < bf->num_regions; i++)
			for (j = 0; j < 4; j++, raw += 8)
				bf->regions[i][j] = get_unaligned_le64(raw);
	}
	vb2_set_plane_payload(&buf->vb.vb2_buf, 0, size);
	return 0;
}

static const struct vfe_pix_ring_ops vfe_bhist_ops = {
	.queue_addr = vfe_bhist_queue_addr,
	.stop = vfe_bhist_stop,
	.copy = vfe_bhist_copy,
};

/* ROI and gamma LUTs of one bank, @w the width of the whole picture */
static void vfe_bf_lut(struct vfe_device *vfe, const u64 *rois, u32 w, u8 bank)
{
	const struct vfe_half *half = &vfe->half;
	u64 own[VFE_BF_REGIONS] = {};
	unsigned int i, n = 0;
	bool right;

	/* two IFEs: each its own windows, numbered as they were, without gaps */
	for (i = 0; i < VFE_BF_REGIONS; i++) {
		vfe_half_window(half, w, rois[i] >> 41 & 0x1fff,
				(rois[i] >> 14 & 0xfff) + 1, &right);
		if (half->side == VFE_WHOLE || right == (half->side == VFE_RIGHT))
			own[n++] = rois[i] - ((u64)vfe_half_first(half) << 41);
	}

	writel(DMI_CFG_AUTO_INC_EN | (0x40 + bank), vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < VFE_BF_ROI_ENTRIES; i++) {
		u64 roi = !i || i > VFE_BF_REGIONS ? 0 : own[i - 1];

		vfe_dmi64_write(vfe, lower_32_bits(roi), upper_32_bits(roi));
	}
	writel(DMI_CFG_AUTO_INC_EN | (0x42 + bank), vfe->base + VFE_DMI_CFG);
	writel(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < ARRAY_SIZE(vfe_bf_gamma); i++)
		writel(vfe_bf_gamma[i], vfe->base + VFE_DMI_DATA_LO);
	writel(0, vfe->base + VFE_DMI_CFG);
}

/* The per-frame part of the profile, see struct camss_params_bf */
static void vfe_bf_registers(struct vfe_device *vfe,
			     const struct vfe_pix_params *params, u8 bank)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(vfe_bf_param_regs); i++)
		writel_relaxed(params->bf_reg[i],
			       vfe->base + vfe_bf_param_regs[i]);
	writel_relaxed(VFE_BF_CFG | (bank ? VFE_BF_CFG_BANK1 : 0),
		       vfe->base + 0xae4);
}

/* Static stock BF profile: ROI and gamma LUTs in bank 0, registers, WM14. */
static void vfe_bf_config(struct vfe_device *vfe, u32 w, u32 h)
{
	u32 half = vfe_half_width(&vfe->half, w);
	u64 rois[VFE_BF_REGIONS];
	unsigned int i;

	for (i = 0; i < VFE_BF_REGIONS; i++)
		rois[i] = vfe_stats_pack_bf_roi(i, w, h);
	vfe_bf_lut(vfe, rois, w, 0);
	for (i = 0; i < ARRAY_SIZE(vfe_bf_stock); i++)
		writel_relaxed(vfe_bf_stock[i].val, vfe->base + vfe_bf_stock[i].off);
	writel_relaxed((w / 2 - 1) | (w / 4 - 1) << 16, vfe->base + 0xb94);
	writel_relaxed(half / 2 - 1, vfe->base + 0xba4);
	writel_relaxed((half - 128) | (h - 32) << 16, vfe->base + 0xca8);
	vfe_pix_wm_config(vfe, VFE_BF_WM, 0, 0, VFE_BF_DMA_SIZE);
	writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_BF_WM));
	writel_relaxed(VFE_BF_DMA_SIZE,
		       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_BF_WM));
}

static void vfe_rs_config(struct vfe_device *vfe, u32 w, u32 h)
{
	u32 grid[3], first = 0, cols = VFE_RS_COLS;

	vfe_half_grid(&vfe->half, w / VFE_RS_COLS, VFE_SPLIT_MARGIN_RS, &first, &cols);
	vfe_stats_pack_grid(first, 0, cols, vfe_stats_rs_rows(h),
			    w / VFE_RS_COLS, vfe_stats_rs_region_height(h), grid);
	writel_relaxed(grid[0], vfe->base + 0xbec);
	writel_relaxed(grid[1], vfe->base + 0xbf0);
	writel_relaxed(grid[2], vfe->base + 0xbf4);
	vfe_pix_wm_config(vfe, VFE_RS_WM, 0, 0, VFE_RS_DMA_SIZE);
	/*
	 * Stock acquires this port as PLAIN16_16. The PLAIN64 packer of the
	 * other statistics writes 8 bytes per sum: 110976 instead of 27744.
	 */
	writel_relaxed(PACKER_FMT_PLAIN_16_16BPP,
		       vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_RS_WM));
	writel_relaxed(VFE_RS_DMA_SIZE,
		       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_RS_WM));
}

static void vfe_bhist_config(struct vfe_device *vfe, u32 w, u32 h,
			     const struct vfe_bg_geometry *bg,
			     const struct vfe_stock_stats *stock)
{
	struct vfe_cols hist = vfe_half_hist(&vfe->half, w);
	u32 first = bg->left, cols = VFE_BG_COLS;
	unsigned int i, sel;
	u32 grid[3], high;

	/* The stock init packet clears the 1024-entry BHIST RAM through DMI. */
	writel_relaxed(DMI_CFG_AUTO_INC_EN | 0x3a, vfe->base + VFE_DMI_CFG);
	writel_relaxed(0, vfe->base + VFE_DMI_ADDR);
	for (i = 0; i < VFE_STATS_BINS; i++)
		writel_relaxed(0, vfe->base + VFE_DMI_DATA_LO);
	writel_relaxed(0, vfe->base + VFE_DMI_CFG);

	if (stock) {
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
	writel_relaxed(stock ? vfe_stats_3a_cfg(w, h) : BIT(4),
		       vfe->base + VFE_STATS_CFG);
	writel_relaxed(hist.first, vfe->base + VFE_BHIST_OFFSET);
	writel_relaxed((hist.len / 2 - 1) | (h / 2 - 1) << 16,
		       vfe->base + VFE_BHIST_COUNT);
	vfe_pix_wm_config(vfe, VFE_STATS_WM, 0, 0, VFE_STATS_DMA_SIZE);
	writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_STATS_WM));
	writel_relaxed(VFE_STATS_DMA_SIZE,
		       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_STATS_WM));
	/* two IFEs: only with the stock profile, whose grids start at 0 */
	vfe_half_grid(&vfe->half, w / VFE_BG_COLS, VFE_SPLIT_MARGIN_BG, &first, &cols);
	if (vfe_stats_has_bg()) {
		/* Immutable Bayer-even grid, also used by metadata serialization.
		 * Normal R/B/Gr/Gb statistics, no Y, no saturation, no shift.
		 * REA stock calls: seven words at 0xbc8, one at c14 and cb0.
		 */
		vfe_stats_pack_grid(first, bg->top, cols, VFE_BG_ROWS,
				    bg->width, bg->height, grid);
		high = (stock ? VFE_STOCK_AWB_BG_HIGH : 0x3fff) * 0x10001;
		writel_relaxed(grid[0], vfe->base + 0xbc8);
		writel_relaxed(grid[1], vfe->base + 0xbcc);
		writel_relaxed(grid[2], vfe->base + 0xbd0);
		writel_relaxed(high, vfe->base + 0xbd4);
		writel_relaxed(high, vfe->base + 0xbd8);
		writel_relaxed(0, vfe->base + 0xbdc);
		writel_relaxed(0, vfe->base + 0xbe0);
		writel_relaxed(0, vfe->base + 0xc14);
		writel_relaxed(0xffff00, vfe->base + 0xcb0);
		vfe_pix_wm_config(vfe, VFE_BG_WM, 0, 0, VFE_BG_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_BG_WM));
		writel_relaxed(VFE_BG_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_BG_WM));
	}
	if (stock) {
		/* Stock's left and right columns (38 + 26 on main) in one grid. */
		vfe_stats_pack_grid(first, bg->top, cols, VFE_BG_ROWS,
				    bg->width, bg->height, grid);
		high = stock->hdr_be_high * 0x10001;
		writel_relaxed(grid[0], vfe->base + 0xab8);
		writel_relaxed(grid[1], vfe->base + 0xabc);
		writel_relaxed(grid[2], vfe->base + 0xac0);
		writel_relaxed(high, vfe->base + 0xac4);
		writel_relaxed(high, vfe->base + 0xac8);
		writel_relaxed(0, vfe->base + 0xacc);
		writel_relaxed(0, vfe->base + 0xad0);
		writel_relaxed(0x03c96260, vfe->base + 0xc0c);
		writel_relaxed(0xffff00, vfe->base + 0xc98);
		writel_relaxed(hist.first, vfe->base + 0xad4);
		writel_relaxed((hist.len / 2 - 1) | (h / 2 - 1) << 16, vfe->base + 0xad8);
		vfe_pix_wm_config(vfe, VFE_HDR_BE_WM, 0, 0, VFE_BG_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_HDR_BE_WM));
		writel_relaxed(VFE_BG_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_HDR_BE_WM));
		vfe_pix_wm_config(vfe, VFE_HDR_BHIST_WM, 0, 0, VFE_HDR_BHIST_DMA_SIZE);
		writel_relaxed(0xa, vfe->base + VFE_BUS_WM_PACKER_CFG(VFE_HDR_BHIST_WM));
		writel_relaxed(VFE_HDR_BHIST_DMA_SIZE,
			       vfe->base + VFE_BUS_WM_FRAME_INC(VFE_HDR_BHIST_WM));
	}
	if (stock && vfe170_tlbg) {
		/* Stock splits 18/14 columns over two IFEs; one IFE takes all 32. */
		first = 0;
		cols = VFE_TL_BG_COLS;
		vfe_half_grid(&vfe->half, w / VFE_TL_BG_COLS, VFE_SPLIT_MARGIN_BG,
			      &first, &cols);
		vfe_stats_pack_grid(first, 0, cols, VFE_TL_BG_ROWS,
				    vfe_stats_cell(w, VFE_TL_BG_COLS),
				    vfe_stats_cell(h, VFE_TL_BG_ROWS), grid);
		writel_relaxed(grid[0], vfe->base + 0xbac);
		writel_relaxed(grid[1], vfe->base + 0xbb0);
		writel_relaxed(grid[2], vfe->base + 0xbb4);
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
	if (vfe_stats_has_bf(stock))
		vfe_bf_config(vfe, w, h);
	if (vfe_stats_has_rs(stock))
		vfe_rs_config(vfe, w, h);
}

/* Enable the engines and their write masters, once both address slots are set */
static void vfe_bhist_start(struct vfe_device *vfe, const struct vfe_stock_stats *stock)
{
	vfe_pix_group(vfe, VFE_STATS_COMP_GRP,
		      BIT(VFE_STATS_WM) | (vfe_stats_has_bg() ? BIT(VFE_BG_WM) : 0) |
		      (vfe170_3a ? BIT(VFE_HDR_BE_WM) | BIT(VFE_HDR_BHIST_WM) : 0) |
		      (vfe170_tlbg ? BIT(VFE_TL_BG_WM) : 0) |
		      (vfe_stats_has_bf(stock) ? BIT(VFE_BF_WM) : 0) |
		      (vfe_stats_has_rs(stock) ? BIT(VFE_RS_WM) : 0));
	wmb();
	writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_STATS_WM));
	if (vfe_stats_has_bg())
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_BG_WM));
	if (vfe170_3a) {
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BE_WM));
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_HDR_BHIST_WM));
	}
	if (vfe170_tlbg)
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_TL_BG_WM));
	if (vfe_stats_has_bf(stock))
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_BF_WM));
	if (vfe_stats_has_rs(stock))
		writel_relaxed(3, vfe->base + VFE_BUS_WM_CFG(VFE_RS_WM));
	writel_relaxed(BIT(4) | (vfe_stats_has_bg() ? BIT(3) : 0) |
		       (vfe170_3a ? BIT(0) | BIT(1) : 0) |
		       (vfe170_tlbg ? BIT(8) : 0) |
		       (vfe_stats_has_bf(stock) ? BIT(2) : 0) |
		       (vfe_stats_has_rs(stock) ? BIT(5) : 0),
		       vfe->base + VFE_MODULE_STATS_EN);
}

/*
 * A free staging frame for the hardware, else the drop frame. A direct ring
 * puts the oldest queued vb2 buffer in the slot. Locked.
 */
static u8 vfe_pix_take_frame(struct vfe_pix_ring *ring)
{
	unsigned long idx = find_first_bit(&ring->free, VFE_PIX_STAGING_NUM);

	if (idx >= VFE_PIX_STAGING_NUM)
		return VFE_PIX_DROP;

	if (!ring->ops->copy) {
		struct camss_buffer *buf =
			list_first_entry_or_null(ring->bufs, struct camss_buffer, queue);

		if (!buf)
			return VFE_PIX_DROP;
		list_del(&buf->queue);
		ring->frame[idx].buf = buf;
		ring->frame[idx].dma = buf->addr[0];
	}

	clear_bit(idx, &ring->free);
	return idx;
}

/* Delivery runs: the line is on and its completions are trusted. Locked. */
static bool vfe_pix_delivering(struct vfe_output *output)
{
	return output->state == VFE_OUTPUT_ON && !output->pix.faulted;
}

/* DMA frame lifetime, KUnit static stub points */
static void *vfe_pix_frame_alloc(struct vfe_device *vfe, size_t size, dma_addr_t *dma)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_alloc, vfe, size, dma);

	return dma_alloc_noncoherent(vfe->camss->dev, size, dma, DMA_FROM_DEVICE,
				     GFP_KERNEL);
}

static void vfe_pix_frame_free(struct vfe_device *vfe, size_t size,
			       struct vfe_pix_frame *f)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_free, vfe, size, f);

	dma_free_noncoherent(vfe->camss->dev, size, f->cpu, f->dma, DMA_FROM_DEVICE);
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
 * Keep a vb2 buffer the hardware may still write to: a DMA-BUF reference that
 * is never dropped. For MMAP it also keeps the device mapping. An imported
 * buffer is unmapped by vb2, so a late write can only fault in the SMMU or hit
 * a later camss mapping; its pages are not reused.
 */
static void vfe_pix_pin_buf(struct camss_buffer *buf)
{
	struct vb2_buffer *vb = &buf->vb.vb2_buf;

	if (vb->planes[0].dbuf)
		get_dma_buf(vb->planes[0].dbuf);
	else
		WARN_ON(IS_ERR_OR_NULL(vb->vb2_queue->mem_ops->get_dmabuf(vb,
						vb->planes[0].mem_priv, O_RDWR)));
}

/* Put a direct ring's buffers back on its queue, for the vb2 flush to return */
static void vfe_pix_release_bufs(struct vfe_device *vfe, struct vfe_pix_ring *ring,
				 bool quarantine)
{
	unsigned long flags;
	unsigned int i;

	for (i = 0; i < VFE_PIX_STAGING_NUM; i++) {
		struct camss_buffer *buf = ring->frame[i].buf;

		if (!buf)
			continue;
		ring->frame[i].buf = NULL;
		if (quarantine)
			vfe_pix_pin_buf(buf);
		spin_lock_irqsave(&vfe->output_lock, flags);
		list_add_tail(&buf->queue, ring->bufs);
		spin_unlock_irqrestore(&vfe->output_lock, flags);
	}
}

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

	if (ring->ops && !ring->ops->copy)
		vfe_pix_release_bufs(vfe, ring, quarantine);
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

	if (!dst)
		return -ENOMEM;

	memcpy(dst, f->cpu, ring->size);

	return 0;
}

static const struct vfe_pix_ring_ops vfe_pix_image_ops = {
	.queue_addr = vfe_pix_queue_addr,
	.stop = vfe_pix_image_stop,
	.copy = vfe_pix_copy,
};

/* titan170_pix_direct: the frames are the vb2 buffers, nothing to copy */
static const struct vfe_pix_ring_ops vfe_pix_direct_ops = {
	.queue_addr = vfe_pix_queue_addr,
	.stop = vfe_pix_image_stop,
};

static void vfe_pix_frame_to_cpu(struct vfe_device *vfe, size_t size,
			       struct vfe_pix_frame *f)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_frame_to_cpu, vfe, size, f);

	dma_sync_single_for_cpu(vfe->camss->dev, f->dma, size, DMA_FROM_DEVICE);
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

	dma_sync_single_for_device(vfe->camss->dev, f->dma, size, DMA_FROM_DEVICE);
}

/* Fail the vb2 queue after a fault. A KUnit static stub point. */
static void vfe_pix_signal_fault(struct vfe_line *line)
{
	KUNIT_STATIC_STUB_REDIRECT(vfe_pix_signal_fault, line);

	vb2_queue_error(&line->video_out.vb2_q);
	vfe_stats_error(line);
	vfe_params_error(line);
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
 * hardware again. A direct ring's frame already is its vb2 buffer.
 */
static void vfe_pix_copy_work(struct work_struct *work)
{
	struct vfe_pix_ring *ring = container_of(work, struct vfe_pix_ring, copy_work);
	struct vfe_output *output = &ring->line->output;
	struct vfe_device *vfe = to_vfe(ring->line);
	struct camss_buffer *buf;
	struct vfe_pix_frame *f;
	bool stats = ring->ops == &vfe_bhist_ops;
	bool direct;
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
		f = &ring->frame[idx];
		direct = !ring->ops->copy;
		if (direct) {
			buf = f->buf;
			f->buf = NULL;
		} else {
			buf = !stats || ring->line->stats.streaming ?
				list_first_entry_or_null(ring->bufs, struct camss_buffer,
							 queue) : NULL;
			if (buf) {
				list_del(&buf->queue);
				if (stats)
					atomic_inc(&ring->line->stats.copying);
			}
		}
		spin_unlock_irqrestore(&vfe->output_lock, flags);

		if (buf) {
			ret = 0;
			if (!direct) {
				vfe_pix_frame_to_cpu(vfe, ring->size, f);
				ret = ring->ops->copy(vfe, ring, f, buf);
			}
			buf->vb.vb2_buf.timestamp = f->token.timestamp;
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

		if (stats)
			vfe_stats_recycle(vfe, f);
		/* vb2 syncs a direct ring's buffers */
		if (!direct)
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
 * @first: first entry to allocate, VFE_PIX_DROP for a direct ring
 *
 * Each frame is handed to the device before any address is published. On
 * failure nothing stays allocated.
 */
static int vfe_pix_ring_alloc(struct vfe_device *vfe, struct vfe_pix_frame *frame,
			      size_t size, unsigned int first)
{
	unsigned int i;

	for (i = first; i < VFE_PIX_STAGING_NUM + 1; i++) {
		frame[i].cpu = vfe_pix_frame_alloc(vfe, size, &frame[i].dma);
		if (!frame[i].cpu) {
			vfe_pix_frames_free(vfe, frame, size);
			return -ENOMEM;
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
 * Queue it for its copy with @tok, unless it is the drop
 * frame or delivery stopped. Return whether it was queued. The caller must
 * validate the consumer's completion/token association first and advance
 * once afterwards. This helper establishes no hardware frame identity.
 */
static bool vfe_pix_ring_retire(struct vfe_pix_ring *ring,
				const struct vfe_pix_token *tok, bool hold)
{
	u8 head = ring->hw[0];

	if (head == VFE_PIX_DROP || !vfe_pix_delivering(&ring->line->output))
		return false;

	ring->frame[head].token = *tok;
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
 * Start the companion lines armed so far, behind PIX and its register
 * update: the order stock starts the pixel path and the RDIs in. Locked.
 */
static void vfe_pix_start_companions(struct vfe_device *vfe)
{
	unsigned int i, j;

	for (i = VFE_LINE_RDI0; i < VFE_LINE_PIX; i++) {
		struct vfe_line *line = &vfe->line[i];
		struct vfe_output *output = &line->output;

		if (!line->companion || output->state != VFE_OUTPUT_ON || !output->buf[0])
			continue;
		vfe_wm_start(vfe, output->wm_idx[0], line);
		/* both slots, see vfe_enable_output_v2() */
		for (j = 0; j < ARRAY_SIZE(output->buf); j++)
			vfe_wm_update(vfe, output->wm_idx[0],
				      (output->buf[j] ?: output->buf[0])->addr[0], line);
		vfe_reg_update(vfe, line->id);
	}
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
	struct vfe_device *vfe = to_vfe(line), *hw;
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
	struct vfe_bg_geometry bg = {};
	const struct vfe_stock_stats *stock = NULL;
	/* the right half's statistics follow the left one's */
	size_t stats_size = vfe_stats_dma_size() * (vfe->twin ? 2 : 1);
	struct vfe_half_out out;
	u32 sw, sh, y;
	unsigned long flags;
	size_t size;
	bool use_ds;
	int ret;

	if ((vfe170_tlbg || vfe170_bf || vfe170_rs) && !vfe170_3a)
		return -EINVAL;
	if (vfe170_3a) {
		stock = vfe_stock_stats_find(w, h, sink->code);
		if (!vfe170_bhist || vfe170_awbbg || !stock) {
			dev_err(vfe->camss->dev,
				"VFE%u PIX: no stock statistics for %ux%u code 0x%x\n",
				vfe->id, w, h, sink->code);
			return -EINVAL;
		}
		bg = vfe_3a_geometry(w, h, VFE_BG_COLS, VFE_BG_ROWS);
	}
	/* The copy fills exactly this much of the vb2 plane */
	if (vfe170_awbbg && (!vfe170_bhist || vfe->twin || vfe_bg_geometry(w, h, &bg)))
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

	size = vfe_pix_layout(ow, oh, bpl, pix->plane_fmt[0].sizeimage, ds, ds_offset);
	use_ds = ds_offset[0];
	ret = vfe_pix_ring_alloc(vfe, frame, size,
				 line->video_out.direct ? VFE_PIX_DROP : 0);
	if (ret)
		return ret;


	if (vfe170_bhist) {
		ret = vfe_pix_ring_alloc(vfe, stats_frame, stats_size, 0);
		if (ret) {
			vfe_pix_frames_free(vfe, frame, size);
			return ret;
		}
	}

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (output->state > VFE_OUTPUT_RESERVED ||
	    vfe->wm_output_map[VFE_PIX_WM_Y] != VFE_LINE_NONE ||
	    vfe->wm_output_map[VFE_PIX_WM_C] != VFE_LINE_NONE ||
	    (use_ds && (vfe->wm_output_map[VFE_PIX_WM_DS(0)] != VFE_LINE_NONE ||
			   vfe->wm_output_map[VFE_PIX_WM_DS(1)] != VFE_LINE_NONE))) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		dev_err(vfe->camss->dev, "VFE%u PIX: output busy\n", vfe->id);
		/* never handed to the hardware */
		vfe_pix_frames_free(vfe, frame, size);
		vfe_pix_frames_free(vfe, stats_frame, stats_size);
		return -EBUSY;
	}

	st->generation++;
	ret = vfe_params_take(line, params);
	if (ret) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		vfe_pix_frames_free(vfe, frame, size);
		vfe_pix_frames_free(vfe, stats_frame, stats_size);
		return ret;
	}

	st->c_offset = bpl * oh;
	memcpy(st->ds_offset, ds_offset, sizeof(ds_offset));
	st->faulted = false;
	st->sof_sequence = 0;
	st->late_end = false;
	st->drift = 0;
	st->pending_rings = 0;
	memset(&st->tok, 0, sizeof(st->tok));
	output->wm_num = 2;
	output->wm_idx[0] = VFE_PIX_WM_Y;
	output->wm_idx[1] = VFE_PIX_WM_C;
	vfe->wm_output_map[VFE_PIX_WM_Y] = line->id;
	vfe->wm_output_map[VFE_PIX_WM_C] = line->id;
	if (use_ds) {
		output->wm_num = 4;
		output->wm_idx[2] = VFE_PIX_WM_DS(0);
		output->wm_idx[3] = VFE_PIX_WM_DS(1);
		vfe->wm_output_map[VFE_PIX_WM_DS(0)] = line->id;
		vfe->wm_output_map[VFE_PIX_WM_DS(1)] = line->id;
	}
	output->state = VFE_OUTPUT_ON;
	output->sequence = 0;
	output->wait_reg_update = 0;

	vfe_for_each_half(hw, vfe) {
		vfe_pix_config(hw, bayer, w, h, ow, oh, params);

		vfe_bus_common_init(hw);
		/* Powered, after reset/config/clock overrides, before arm/RUP/upstream. */
		vfe_pix_diag_enable(hw);
		vfe_pix_place_half(hw, w, h, ow, oh, params->crop, &sw, &sh, &y, &out);
		vfe_pix_wm_config(hw, VFE_PIX_WM_Y, out.full.len, oh, bpl);
		vfe_pix_wm_config(hw, VFE_PIX_WM_C, out.full.len, oh / 2, bpl);
		if (use_ds)
			vfe_pix_ds_config(hw, oh, y, &out, ds);
		/* NV12: a byte per column, PD10: 4 */
		hw->half_offset[0] = out.at[0];
		hw->half_offset[1] = out.at[1] * 4;
		hw->half_offset[2] = out.at[2] * 4;
	}

	vfe_pix_ring_start(vfe, img, line->video_out.direct ?
			   &vfe_pix_direct_ops : &vfe_pix_image_ops,
			   &output->pending_bufs, frame, size);


	if (vfe170_bhist) {
		line->stats.bg_mbus_code = sink->code;
		line->stats.bg_geometry = bg;
		line->stats.width = w;
		line->stats.height = h;
		line->stats.stock = stock;
		vfe_for_each_half(hw, vfe)
			vfe_bhist_config(hw, w, h, &bg, stock);
		vfe_pix_ring_start(vfe, &st->ring[VFE_PIX_RING_STATS], &vfe_bhist_ops,
				   &line->stats.pending, stats_frame, stats_size);
		vfe_for_each_half(hw, vfe)
			vfe_bhist_start(hw, stock);
	}

	vfe_for_each_half(hw, vfe) {
		/* Startup BF windows and filters replace the static profile. */
		if (vfe170_bf && params->mask & VFE_PARAMS_BF) {
			vfe_bf_lut(hw, params->bf_roi, w, 0);
			vfe_bf_registers(hw, params, 0);
		}

		/* The replay follows every driver default, including statistics. */
		if (params->mask & VFE_PARAMS_IQ) {
			vfe_pix_iq_upload(hw, &params->iq);
			vfe_pix_iq_registers(hw, &params->iq);
		}
		if (vfe170_iq_readback)
			vfe_pix_iq_readback(hw, &params->iq);
	}

	/* Arm only once both address slots of all planes are valid; one
	 * composite done covers NV12 and the DS pyramid of a frame.
	 */
	vfe_for_each_half(hw, vfe) {
		vfe_pix_group(hw, VFE_PIX_COMP_GRP, BIT(VFE_PIX_WM_Y) | BIT(VFE_PIX_WM_C) |
			      (use_ds ? BIT(VFE_PIX_WM_DS(0)) | BIT(VFE_PIX_WM_DS(1)) : 0));
		wmb();
		writel_relaxed(WM_CFG_LINE_MODE_EN, hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_Y));
		writel_relaxed(WM_CFG_LINE_MODE_EN, hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_C));
		if (use_ds) {
			writel_relaxed(WM_CFG_LINE_MODE_EN,
				       hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(0)));
			writel_relaxed(WM_CFG_LINE_MODE_EN,
				       hw->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(1)));
		}
	}

	vfe_for_each_half(hw, vfe)
		vfe_reg_update(hw, line->id);
	vfe_pix_start_companions(vfe);

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return 0;
}

/*
 * vfe_pix_fault_locked - Fail closed
 *
 * Locked. Return true if this started the fault. Nothing follows the
 * hardware from here, so stop all write masters, which would otherwise fill
 * the last two buffers over and over and raise an overwrite error for every
 * frame. PIX owns the whole VFE: that takes in the companions and a stale
 * unexpected client. Suppress all further data and error interrupts, some of
 * which are level triggered. RESET_ACK and all DMA mappings stay until the
 * normal stop confirms the reset. A picture split over two IFEs stops in both.
 */
static bool vfe_pix_fault_locked(struct vfe_device *vfe)
{
	struct vfe_output *output = &vfe->line[VFE_LINE_PIX].output;
	struct vfe_pix_staging *st = &output->pix;
	struct vfe_device *hw;
	unsigned int i;

	if (!vfe_pix_delivering(output))
		return false;

	st->faulted = true;
	for (i = 0; i < VFE_PIX_RINGS; i++)
		st->ring[i].nready = st->ring[i].nheld = 0;

	vfe_for_each_half(hw, vfe) {
		for (i = 0; i < VFE170_NUM_BUS_CLIENTS; i++)
			writel_relaxed(0, hw->base + VFE_BUS_WM_CFG(i));
		writel_relaxed(MASK_0_RESET_ACK, hw->base + VFE_IRQ_MASK_0);
		writel_relaxed(0, hw->base + VFE_IRQ_MASK_1);
		for (i = 0; i < VFE_BUS_IRQ_BANKS; i++)
			writel_relaxed(0, hw->base + VFE_BUS_IRQ_MASK(i));
		/* all of it before the read that flushes it */
		wmb();
		readl(hw->base + VFE_IRQ_MASK_1);
	}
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
		fault = vfe_pix_fault_locked(vfe);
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
	struct vfe_device *vfe = to_vfe(line), *hw;

	KUNIT_STATIC_STUB_REDIRECT(vfe170_params_upload, line, config, bank);
	vfe_for_each_half(hw, vfe) {
		if (config->mask & BIT(CAMSS_IFE_PARAMS_GAMMA_64))
			vfe_pix_rgb_lut(hw, config->gamma, bank & 1);
		if (config->mask & VFE_PARAMS_LINEARIZATION)
			vfe_pix_linear_lut(hw, config, (bank >> 1) & 1);
		if (config->mask & VFE_PARAMS_LSC)
			vfe_pix_lsc_lut(hw, config, (bank >> 2) & 1);
		if (config->mask & VFE_PARAMS_ABF)
			vfe_pix_abf_lut(hw, config, (bank >> VFE_BANK_ABF) & 1);
		if (config->mask & VFE_PARAMS_GTM)
			vfe_pix_gtm_lut(hw, config, (bank >> VFE_BANK_GTM) & 1);
		if (vfe170_bf && config->mask & VFE_PARAMS_BF)
			vfe_bf_lut(hw, config->bf_roi, line->fmt[MSM_VFE_PAD_SINK].width,
				   (bank >> VFE_BANK_BF) & 1);
		/* Its named banks were checked against ownership by the caller. */
		if (config->mask & VFE_PARAMS_IQ)
			vfe_pix_iq_upload(hw, &config->iq);
	}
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

/* The registers of one IFE for the next frame, for the PIX line @line */
static void vfe_pix_params_registers(struct vfe_device *vfe, const struct vfe_line *line,
				     const struct vfe_pix_params *config, u8 bank)
{
	u32 color, lens;
	unsigned int i;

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
	if (vfe170_bf && config->mask & VFE_PARAMS_BF)
		vfe_bf_registers(vfe, config, (bank >> VFE_BANK_BF) & 1);
	if (config->mask & VFE_PARAMS_CROP)
		vfe_pix_window(vfe, line->fmt[MSM_VFE_PAD_SINK].width,
			       line->fmt[MSM_VFE_PAD_SINK].height,
			       line->fmt[MSM_VFE_PAD_SRC].width,
			       line->fmt[MSM_VFE_PAD_SRC].height,
			       config->crop, line->output.pix.ds_offset[0]);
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
	if (config->mask & BIT(CAMSS_PARAMS_WB_GAIN)) {
		writel_relaxed(config->wb[0] | config->wb[1] << 16,
			       vfe->base + VFE_DEMO_WB_LEFT_CFG_0);
		writel_relaxed(config->wb[2], vfe->base + VFE_DEMO_WB_LEFT_CFG_1);
	}
	if (config->mask & BIT(CAMSS_PARAMS_COLOR_CORRECT)) {
		for (i = 0; i < 9; i++)
			writel_relaxed(vfe_pix_ccm_word(config->ccm[i]),
				       vfe->base + 0x760 + 4 * i);
		writel_relaxed(config->qfactor, vfe->base + 0x790);
		color = readl_relaxed(vfe->base + VFE_MODULE_COLOR_EN);
		color &= ~COLOR_EN_CCM;
		if (config->ccm_enabled)
			color |= COLOR_EN_CCM;
		writel_relaxed(color, vfe->base + VFE_MODULE_COLOR_EN);
	}
	if (config->mask & BIT(CAMSS_IFE_PARAMS_GAMMA_64))
		writel_relaxed(bank & 1 ? 7 : 0, vfe->base + VFE_RGB_LUT_CFG);
	if (config->mask & VFE_PARAMS_IQ)
		vfe_pix_iq_registers(vfe, &config->iq);
}

/* output_lock held: both image and statistics for the old frame retired, or
 * the SOF of the late window was just processed.
 */
int vfe170_params_commit(struct vfe_line *line, const struct vfe_pix_params *config,
			u8 bank)
{
	struct vfe_device *vfe = to_vfe(line), *hw;
	struct vfe_pix_staging *st = &line->output.pix;
	u32 before, after;
	bool early;
	int late = 0;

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
	vfe_for_each_half(hw, vfe)
		vfe_pix_params_registers(hw, line, config, bank);
	/* The right half waits for the left one's, see vfe_pix_config(). */
	vfe_for_each_half(hw, vfe)
		vfe_reg_update(hw, line->id);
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

#define VFE_PIX_MAX_DRIFT	10

/*
 * vfe_pix_frame_start - A SOF: number the frame starting in hw[0]
 *
 * Locked. Return true if the frame identity is in doubt.
 */
static bool vfe_pix_frame_start(struct vfe_device *vfe, u32 count, u64 ts)
{
	struct vfe_output *output = &vfe->line[VFE_LINE_PIX].output;
	struct vfe_pix_staging *st = &output->pix;
	struct vfe_pix_ring *img = &st->ring[VFE_PIX_RING_IMAGE];
	u32 sequence = st->sof_sequence++;
	bool fault = false;
	unsigned int i;

	if (trace_camss_pix_sof_enabled())
		trace_camss_pix_sof(vfe->id, st->generation, sequence,
				    st->tok.valid, img->hw[0],
				    img->frame[img->hw[0]].dma,
				    vfe_pix_wm_last(vfe, VFE_PIX_WM_Y),
				    vfe_pix_wm_last(vfe, VFE_PIX_WM_C),
				    count);
	if (st->tok.valid || (u8)count != vfe_pix_expected_frame_count(sequence))
		fault = vfe_pix_fault_locked(vfe);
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

	return fault;
}

/*
 * vfe_pix_frame_irq - PIX SOF and image composite done of one IRQ snapshot
 * @ts: monotonic time the snapshot was taken
 *
 * Every SOF gets the next sequence of the stream generation and a
 * FRAME_SYNC event, and its token goes to the frame starting in hw[0].
 * The composite done retires hw[0] with that token: the delivered buffer
 * gets the token's sequence and SOF snapshot time as its timestamp. That is
 * the CSI-2 frame start, sent as the first row's readout begins, i.e. the
 * end of its exposure; FRAME_SYNC gets a later host notification timestamp.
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
 * In such a short-readout mode an interrupt served that much later finds
 * the SOF and the done of one and the same frame. No frame is started then
 * and the counter shows just this SOF, so the SOF goes first; timestamp and
 * FRAME_SYNC are late by the delay.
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
	bool fault = false, param_end, next, late;
	unsigned long flags;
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

	/*
	 * The bus reports a frame once both IFEs have written it. They may be
	 * read a frame apart; stock gives up after more than 10 in a row.
	 */
	if (done && vfe->twin) {
		if ((u8)vfe_pix_diag_frame_count(vfe->twin) == (u8)diag_frm_cnt)
			st->drift = 0;
		else if (++st->drift > VFE_PIX_MAX_DRIFT)
			fault |= vfe_pix_fault_locked(vfe);
	}

	/* The frame after the token has already started counting. */
	next = st->tok.valid &&
	       (u8)diag_frm_cnt == vfe_pix_expected_frame_count(st->sof_sequence);
	/* The frame this SOF starts is the one that completed. */
	late = sof && (done || stats_done) && !st->tok.valid &&
	       (u8)diag_frm_cnt == vfe_pix_expected_frame_count(st->sof_sequence);
	if (sof && (done || stats_done) && !next && !late)
		fault |= vfe_pix_fault_locked(vfe);

	if (sof)
		sequence = st->sof_sequence;
	if (late)
		fault |= vfe_pix_frame_start(vfe, diag_frm_cnt, ts);

	if (done) {
		struct vfe_pix_token tok = st->tok;
		bool deliver;

		if (!tok.valid || !(st->pending_rings & BIT(VFE_PIX_RING_IMAGE)) ||
		    (u8)diag_frm_cnt != vfe_pix_expected_frame_count(tok.sequence + next))
			fault |= vfe_pix_fault_locked(vfe);
		st->pending_rings &= ~BIT(VFE_PIX_RING_IMAGE);
		st->tok.valid = st->pending_rings != 0;

		head = img->hw[0];
		deliver = vfe_pix_ring_retire(img, &tok, next && !sof);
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
			fault |= vfe_pix_fault_locked(vfe);
		st->pending_rings &= ~BIT(VFE_PIX_RING_STATS);
		st->tok.valid = st->pending_rings != 0;
		if (stats->ops) {
			head = stats->hw[0];
			deliver = vfe_pix_ring_retire(stats, &tok, next && !sof);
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

	if (sof && !late)
		fault |= vfe_pix_frame_start(vfe, diag_frm_cnt, ts);

	/*
	 * Parameter commit window: the end of a frame whose completions came
	 * before the next frame was counted; otherwise (often at 30 fps full
	 * mode) the SOF that follows them, early in the new frame, where stock
	 * applies its CDM writes. The RUP then latches at the next SOF.
	 */
	param_end = ((done || stats_done) && !st->pending_rings &&
		     (!sof || late) && !next) ||
		    (sof && !late && st->late_end);
	if (sof)
		st->late_end = false;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (fault) {
		vfe_pix_signal_fault(line);
		dev_err_ratelimited(vfe->camss->dev,
				    "VFE%u PIX: frame identity out of step (counter 0x%08x), capture stopped\n",
				    vfe->id, diag_frm_cnt);
	}
	if (sof)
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
 * association: vfe_pix_fault_locked() and fail the queues. An unconfirmed
 * reset retains the allocations. An error in one half of a picture, reported
 * by @from, takes both halves down.
 */
static void vfe_pix_error(struct vfe_device *vfe, const struct vfe_device *from,
			  u32 status0, u32 status1, u32 bus_status0)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_output *output = &line->output;
	struct vfe_pix_staging *st = &output->pix;
	bool fault = false;
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&vfe->output_lock, flags);
	if (output->state == VFE_OUTPUT_ON) {
		for (i = 0; i < VFE_PIX_RINGS; i++)
			st->ring[i].frame_error = true;
		if ((bus_status0 & VFE_PIX_BUS_FAULT) ||
		    (status0 & VFE170_PIX_TOP_ERROR0) ||
		    (status1 & VFE170_PIX_TOP_ERROR1))
			fault = vfe_pix_fault_locked(vfe);
	}
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	if (fault)
		vfe_pix_signal_fault(line);

	dev_err_ratelimited(vfe->camss->dev,
			    "VFE%u PIX: %s status0 0x%08x status1 0x%08x bus0 0x%08x\n",
			    from->id, fault ? "fault, capture stopped:" : "error",
			    status0, status1, bus_status0);
}

/*
 * Capture the first top/bus error for RAW/RDI as well as PIX, before PIX's
 * fail-closed path zeros client CFG registers. The tracepoint is the opt-in:
 * no extra MMIO on the disabled path, and no printk in an error IRQ storm.
 * The IRQ owns the latch; global reset rearms it with the IRQ quiesced.
 *
 * Top/bus IRQ values are the ISR's original snapshot, not post-clear reads.
 * Other values are sequential read-only observations: IMAGE_ADDR may be a
 * queued address, STATUS0 a previous transfer, and neither identifies the
 * faulting DMA transaction. In particular, IOVA 0 alone does not establish
 * missing address programming. Sample all client addresses/statuses rather
 * than guessing a faulting WM from legacy top error bit assignments.
 */
static void vfe_error_read(struct vfe_device *vfe, u32 offset)
{
	trace_camss_vfe_error_reg(vfe->id, offset,
				 readl_relaxed(vfe->base + offset));
}

static void vfe_error_snapshot(struct vfe_device *vfe, u32 status0,
			       u32 status1, const u32 *bus_status)
{
	static const u32 registers[] = {
		VFE_IRQ_MASK_0, VFE_IRQ_MASK_1, VFE_VIOLATION_STATUS,
		VFE_CORE_CFG, VFE_CAMIF_CFG, VFE_DIAG_SENSOR_FRM_CNT_STATUS,
		VFE_BUS_WM_ADDR_SYNC_FRAME_HEADER, VFE_BUS_WM_ADDR_SYNC_NO_SYNC,
		VFE_BUS_WM_CGC_OVERRIDE, VFE_BUS_WM_DEBUG_STATUS_CFG,
	};
	u32 cfg;
	unsigned int i;

	if (!trace_camss_vfe_error_reg_enabled() ||
	    READ_ONCE(vfe->error_snapshot_taken))
		return;
	/* Diagnostic superset for both RAW/RDI and PIX. Unqualified legacy
	 * bits remain visible here; this predicate does not declare a PIX fault.
	 */
	if (!(status0 & VFE170_PIX_TOP_ERROR0) &&
	    !(status1 & (VFE170_PIX_TOP_ERROR1 | STATUS_1_CAMIF_ERROR |
			 STATUS_1_IMAGE_MASTER_BUS_OVERFLOW)) &&
	    !(bus_status[0] & VFE_PIX_BUS_FAULT))
		return;

	WRITE_ONCE(vfe->error_snapshot_taken, true);
	trace_camss_vfe_error_reg(vfe->id, VFE_IRQ_STATUS_0, status0);
	trace_camss_vfe_error_reg(vfe->id, VFE_IRQ_STATUS_1, status1);
	for (i = 0; i < VFE_BUS_IRQ_BANKS; i++)
		trace_camss_vfe_error_reg(vfe->id, VFE_BUS_IRQ_STATUS(i), bus_status[i]);
	for (i = 0; i < ARRAY_SIZE(registers); i++)
		vfe_error_read(vfe, registers[i]);
	for (i = 0; i < VFE170_NUM_BUS_CLIENTS; i++) {
		cfg = readl_relaxed(vfe->base + VFE_BUS_WM_CFG(i));
		trace_camss_vfe_error_reg(vfe->id, VFE_BUS_WM_CFG(i), cfg);
		vfe_error_read(vfe, VFE_BUS_WM_IMAGE_ADDR(i));
		vfe_error_read(vfe, VFE_BUS_WM_STATUS0(i));
		vfe_error_read(vfe, VFE_BUS_WM_STATUS1(i));
		if (!(cfg & BIT(WM_CFG_EN)))
			continue;
		vfe_error_read(vfe, VFE_BUS_WM_BUFFER_WIDTH_CFG(i));
		vfe_error_read(vfe, VFE_BUS_WM_BUFFER_HEIGHT_CFG(i));
		vfe_error_read(vfe, VFE_BUS_WM_PACKER_CFG(i));
		vfe_error_read(vfe, VFE_BUS_WM_STRIDE(i));
		vfe_error_read(vfe, VFE_BUS_WM_FRAME_INC(i));
	}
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
	struct vfe_line *borrower = READ_ONCE(vfe->borrower);
	bool pix_owner = pix && (borrower || READ_ONCE(vfe->pix_active));
	u32 sticky_error1 = pix_owner ? VFE170_PIX_TOP_ERROR1 :
				       STATUS_1_IMAGE_MASTER_BUS_OVERFLOW;
	struct vfe_pix_ring *img = &vfe->line[VFE_LINE_PIX].output.pix.ring[VFE_PIX_RING_IMAGE];
	u64 ts = ktime_get_ns();
	u32 status0, status1, vfe_bus_status[VFE_BUS_IRQ_BANKS];
	u32 dual;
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

	vfe_error_snapshot(vfe, status0, status1, vfe_bus_status);

	/*
	 * An RDI overflow (IRQ_STATUS_1 bits 2-5, the downstream driver's
	 * rdi_overflow_mask 0x3c) re-asserts after every clear while the write
	 * master is stalled, millions of times a second, and starves the CPU
	 * into a watchdog reset. Nothing here handles it, so mask it until the
	 * next start re-enables every interrupt (vfe_enable_irq_common()).
	 */
	if (status1 & STATUS_1_RDI_OVERFLOW)
		writel_relaxed(readl_relaxed(vfe->base + VFE_IRQ_MASK_1) &
			       ~(status1 & STATUS_1_RDI_OVERFLOW),
			       vfe->base + VFE_IRQ_MASK_1);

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

		/* Only an active PIX owner uses Titan170 stock error masks.
		 * Capability alone is insufficient: preserve the legacy RDI
		 * mask/dispatch when PIX is available but an RDI owns the VFE.
		 */
		if (status1 & sticky_error1)
			writel_relaxed(readl_relaxed(vfe->base + VFE_IRQ_MASK_1) &
				       ~(status1 & sticky_error1),
				       vfe->base + VFE_IRQ_MASK_1);

		/* Two IFEs share dual groups, which report in bank 2. */
		dual = vfe->half.side != VFE_WHOLE ? vfe_bus_status[2] : 0;
		if (dual & STATUS2_DUAL_COMP_ERROR)
			vfe_bus_status[0] |= STATUS0_COMP_ERROR;
		if (dual & STATUS2_DUAL_COMP_OVERWRITE)
			vfe_bus_status[0] |= STATUS0_COMP_OVERWRITE;

		if ((status0 & VFE170_PIX_TOP_ERROR0) ||
		    (status1 & (VFE170_PIX_TOP_ERROR1 | STATUS_1_CAMIF_ERROR |
				sticky_error1)) ||
		    (vfe_bus_status[0] & (STATUS0_COMP_ERROR |
					  STATUS0_COMP_OVERWRITE |
					  STATUS0_OVERFLOW |
					  STATUS0_VIOLATION)))
			vfe_pix_error(borrower ? to_vfe(borrower) : vfe, vfe,
				      status0, status1, vfe_bus_status[0]);

		/* The frames of both are reported by the borrower's interrupt. */
		if (borrower)
			return IRQ_HANDLED;

		if (!READ_ONCE(vfe->line[VFE_LINE_PIX].output.pix.faulted))
			vfe_pix_frame_irq(vfe, status0 & STATUS_0_CAMIF_SOF,
				  (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(VFE_PIX_COMP_GRP)) ||
				  (dual & STATUS2_DUAL_COMP_BUF_DONE(VFE_PIX_COMP_GRP)),
				  (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(VFE_STATS_COMP_GRP)) ||
				  (dual & STATUS2_DUAL_COMP_BUF_DONE(VFE_STATS_COMP_GRP)),
				  status0 & STATUS_0_PIX_REG_UPDATE, ts);
	} else {
		for (i = 0; i < MSM_VFE_COMPOSITE_IRQ_NUM; i++)
			if (vfe_bus_status[0] & STATUS0_COMP_BUF_DONE(i))
				vfe->isr_ops.comp_done(vfe, i);
	}

	for (wm = 0; wm < MSM_VFE_IMAGE_MASTERS_NUM; wm++) {
		/* PIX planes complete through their composite group only */
		if (pix && vfe->wm_output_map[wm] == VFE_LINE_PIX)
			continue;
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

/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
static int vfe_enable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	bool companion = vfe_line_is_companion(line);
	int latency;
	int ret;

	mutex_lock(&vfe->stream_lock);

	/*
	 * A global reset is the only stop this backend has and it takes down
	 * every line, so with the pixel path enabled one line (PIX or RDI)
	 * owns the VFE at a time. Companion RDI lines (PDAF) are the
	 * exception: they get no data once PIX has stopped, so its reset
	 * cuts nothing off. Reserved here, under stream_lock, in either start
	 * order. ponytail: whole-VFE exclusivity until lines can be stopped
	 * individually.
	 */
	if (vfe_line_is_pix(&vfe->line[VFE_LINE_PIX])) {
		ret = 0;
		if (READ_ONCE(vfe->wedged))
			ret = -EIO;
		else if (companion || vfe_line_is_pix(line) ?
			 vfe->stream_count != vfe->companions + vfe->pix_active :
			 vfe->stream_count)
			ret = -EBUSY;
		else if (companion && vfe->companions_used & BIT(line->id))
			ret = -EBUSY;
		if (ret) {
			mutex_unlock(&vfe->stream_lock);
			dev_err(vfe->camss->dev, "VFE%u: %s\n", vfe->id,
				ret == -EIO ? "wedged, reboot required" :
				"busy, one line streams at a time and companions restart with PIX");
			return ret;
		}
		if (vfe_line_is_pix(line))
			vfe->pix_active = true;
	}

	/* a PIX stop masks every interrupt, also with companions left on */
	if (!vfe->stream_count || vfe_line_is_pix(line))
		vfe_enable_irq_common(vfe);

	vfe->stream_count++;
	line->companion = companion;
	vfe->companions += companion;

	mutex_unlock(&vfe->stream_lock);

	if (vfe_line_is_pix(line)) {
		ret = vfe_twin_get(line);
		if (!ret) {
			if (vfe->twin)
				vfe_enable_irq_borrowed(vfe->twin);
			ret = vfe_pix_enable(line);
			if (ret)
				vfe_twin_put(vfe);
		}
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

	ret = vfe_get_output_v2(line);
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
	vfe->companions -= companion;
	line->companion = false;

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
	struct vfe_line *line = &vfe->line[vfe->wm_output_map[wm]];
	struct camss_buffer *ready_buf;
	struct vfe_output *output;
	unsigned long flags;
	u32 index;
	u64 ts = ktime_get_ns();

	spin_lock_irqsave(&vfe->output_lock, flags);

	if (vfe->wm_output_map[wm] == VFE_LINE_NONE) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Received wm done for unmapped index\n");
		goto out_unlock;
	}
	output = &vfe->line[vfe->wm_output_map[wm]].output;

	ready_buf = output->buf[0];
	if (!ready_buf) {
		dev_err_ratelimited(vfe->camss->dev,
				    "Missing ready buf %d!\n", output->state);
		goto out_unlock;
	}

	ready_buf->vb.vb2_buf.timestamp = ts;
	ready_buf->vb.sequence = output->sequence++;

	index = 0;
	output->buf[0] = output->buf[1];
	if (output->buf[0])
		index = 1;

	output->buf[index] = vfe_buf_get_pending(output);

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
 * cancels below leave none behind. The driver frames of every ring in use
 * can be freed only once a reset confirmed the bus idle; otherwise all of
 * them are abandoned for good and the VFE stays wedged until reboot. vb2
 * buffers can always be returned: by default they are never DMA targets (the
 * node uses vb2-vmalloc), and a direct ring pins the ones in its slots first
 * if the reset was not confirmed.
 */
static int vfe_pix_disable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	struct vfe_pix_staging *st = &output->pix;
	struct vfe_device *hw;
	unsigned long flags;
	unsigned int i;
	int ret = 0, err;

	spin_lock_irqsave(&vfe->output_lock, flags);
	output->state = VFE_OUTPUT_STOPPING;
	vfe_for_each_half(hw, vfe) {
		vfe_pix_group_stop(hw, VFE_PIX_COMP_GRP);
		writel_relaxed(0, hw->base + VFE_CAMIF_CFG);
	}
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

	/* both, also if one fails: neither may write on */
	vfe_for_each_half(hw, vfe) {
		err = vfe_reset(hw);
		ret = ret ?: err;
	}

	spin_lock_irqsave(&vfe->output_lock, flags);
	output->state = VFE_OUTPUT_IDLE;
	for (i = 0; i < VFE_PIX_RINGS; i++)
		st->ring[i].nready = st->ring[i].nheld = 0;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	/* the reset takes the whole bus: no ring is freed unless it is confirmed */
	for (i = 0; i < VFE_PIX_RINGS; i++)
		if (st->ring[i].ops)
			vfe_pix_release_frames(vfe, &st->ring[i], ret);
	vfe_put_output(line);
	vfe_twin_put(vfe);

	if (cpu_latency_qos_request_active(&vfe->pix_qos))
		cpu_latency_qos_remove_request(&vfe->pix_qos);

	mutex_lock(&vfe->stream_lock);
	vfe->pix_active = false;
	vfe->companions_used = 0;
	vfe->stream_count--;
	mutex_unlock(&vfe->stream_lock);

	if (ret)
		dev_crit(vfe->camss->dev,
			 "VFE%u PIX: reset not confirmed, %zu bytes of DMA frames retained, VFE disabled until reboot\n",
			 vfe->id, vfe->quarantined);

	return ret;
}

static int vfe_disable_170(struct vfe_line *line)
{
	if (vfe_line_is_pix(line))
		return vfe_pix_disable(line);

	return vfe_disable(line);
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

	vfe_iova0_guard(dev);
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

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_IFE_KUNIT_TEST)
#include "camss-vfe-pix-direct-test.c"
#include "camss-vfe-dual-test.c"
#endif
