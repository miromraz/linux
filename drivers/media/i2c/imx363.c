// SPDX-License-Identifier: GPL-2.0
// Copyright (C) 2018 Intel Corporation
//
// Derived from the Intel imx355 driver and ported to the Sony IMX363 by
// Joel Selvaraj <joelselvaraj.oss@gmail.com>.

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define IMX363_REG_MODE_SELECT	CCI_REG8(0x0100)
#define IMX363_MODE_STANDBY		0x00
#define IMX363_MODE_STREAMING	0x01

#define IMX363_REG_RESET		CCI_REG8(0x0103)
#define IMX363_REG_GROUP_HOLD	CCI_REG8(0x0104)

/* Chip ID */
#define IMX363_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX363_CHIP_ID			0x0363

/* V_TIMING internal (frame length lines) */
#define IMX363_VTS_30FPS		3136
#define IMX363_VTS_30FPS_HD		1296
/* 2x2 binned readout is half the lines, so half the minimum frame length */
#define IMX363_VTS_MIN_BINNED		1568
#define IMX363_VTS_MAX			65525

/* Line length in pixel clocks (0x0342) */
#define IMX363_PPL_DEFAULT		8832
/* Stock's 4032x2272 mode for 1080p30: 836 MHz, 30.02 fps */
#define IMX363_PPL_WIDE			5880
#define IMX363_VTS_WIDE_30FPS		4736
/* Stock sensor mode 2 (2016x1136, 120 fps) */
#define IMX363_PPL_HFR			3144
#define IMX363_VTS_HFR_MIN		1228
/* 30 fps at 464 MHz and 3144 clocks per line */
#define IMX363_VTS_HFR_30FPS		4920
/* 828 MHz / (2776 * 1240) = 240.5 fps */
#define IMX363_PPL_240FPS		2776
#define IMX363_VTS_240FPS		1240
/* 30.00 fps at 840 MHz and 8832 clocks per line */
#define IMX363_VTS_4K_30FPS		3170

/* Exposure control */
#define IMX363_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX363_EXPOSURE_OFFSET	10
#define IMX363_EXPOSURE_MIN		4
#define IMX363_EXPOSURE_STEP	1
#define IMX363_EXPOSURE_DEFAULT	0x640

/* Analog gain = 512 / (512 - code), from 1x to 8x. */
#define IMX363_REG_ANALOG_GAIN	CCI_REG16(0x0204)
#define IMX363_ANA_GAIN_MIN		0
#define IMX363_ANA_GAIN_MAX		448
#define IMX363_ANA_GAIN_STEP	1
#define IMX363_ANA_GAIN_DEFAULT	0x0

/* Digital gain is Q8.8, from 1x to 16x. */
#define IMX363_REG_GR_DIGITAL_GAIN	CCI_REG16(0x020e)
#define IMX363_REG_R_DIGITAL_GAIN	CCI_REG16(0x0210)
#define IMX363_REG_B_DIGITAL_GAIN	CCI_REG16(0x0212)
#define IMX363_REG_GB_DIGITAL_GAIN	CCI_REG16(0x0214)
#define IMX363_DGTL_GAIN_MIN		256
#define IMX363_DGTL_GAIN_MAX		4096
#define IMX363_DGTL_GAIN_DEFAULT	256
#define IMX363_DGTL_GAIN_STEP		1

/* HDR control */
#define IMX363_REG_HDR				CCI_REG8(0x0220)
#define IMX363_HDR_ON				BIT(0)
#define IMX363_REG_HDR_RATIO		CCI_REG8(0x0222)
#define IMX363_HDR_RATIO_MIN		0
#define IMX363_HDR_RATIO_MAX		5
#define IMX363_HDR_RATIO_STEP		1
#define IMX363_HDR_RATIO_DEFAULT	0x0

/* Test Pattern Control */
#define IMX363_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define IMX363_REG_TEST_PATTERN_PREPARE	CCI_REG8(0x780f)

#define IMX363_CLK_BLANK_STOP		CCI_REG8(0x4040)

/* Orientation */
#define REG_MIRROR_FLIP_CONTROL		CCI_REG8(0x0101)
#define REG_CONFIG_MIRROR_HFLIP		0x01
#define REG_CONFIG_MIRROR_VFLIP		0x02

/*
 * Accessible array in the supported modes: analogue window (0, 0) through
 * (4031, 3023), with zero digital crop offsets. Stock module metadata also
 * reports 4032x3024 with no dummy borders. No larger silicon array is known.
 */
#define IMX363_NATIVE_WIDTH			4032U
#define IMX363_NATIVE_HEIGHT		3024U
#define IMX363_PIXEL_ARRAY_LEFT		0U
#define IMX363_PIXEL_ARRAY_TOP		0U
#define IMX363_PIXEL_ARRAY_WIDTH	4032U
#define IMX363_PIXEL_ARRAY_HEIGHT	3024U

/* regs */
#define IMX363_REG_PLL_MULT_DRIV                  CCI_REG8(0x0310)
#define IMX363_REG_IVTPXCK_DIV                    CCI_REG8(0x0301)
#define IMX363_REG_IVTSYCK_DIV                    CCI_REG8(0x0303)
#define IMX363_REG_PREPLLCK_VT_DIV                CCI_REG8(0x0305)
#define IMX363_REG_IOPPXCK_DIV                    CCI_REG8(0x0309)
#define IMX363_REG_IOPSYCK_DIV                    CCI_REG8(0x030b)
#define IMX363_REG_PREPLLCK_OP_DIV                CCI_REG8(0x030d)
#define IMX363_REG_SCALE_MODE                     CCI_REG8(0x0401)
#define IMX363_REG_SCALE_MODE_EXT                 CCI_REG8(0x3038)
#define IMX363_REG_FRM_LENGTH_CTL                 CCI_REG8(0x0350)
#define IMX363_REG_CSI_LANE_MODE                  CCI_REG8(0x0114)
#define IMX363_REG_X_EVN_INC                      CCI_REG8(0x0381)
#define IMX363_REG_X_ODD_INC                      CCI_REG8(0x0383)
#define IMX363_REG_Y_EVN_INC                      CCI_REG8(0x0385)
#define IMX363_REG_Y_ODD_INC                      CCI_REG8(0x0387)
#define IMX363_REG_BINNING_MODE                   CCI_REG8(0x0900)
#define IMX363_REG_BINNING_TYPE_V                 CCI_REG8(0x0901)
#define IMX363_REG_FORCE_FD_SUM                   CCI_REG8(0x300d)
#define IMX363_REG_DIG_CROP_X_OFFSET              CCI_REG16(0x0408)
#define IMX363_REG_DIG_CROP_Y_OFFSET              CCI_REG16(0x040a)
#define IMX363_REG_DIG_CROP_IMAGE_WIDTH           CCI_REG16(0x040c)
#define IMX363_REG_DIG_CROP_IMAGE_HEIGHT          CCI_REG16(0x040e)
#define IMX363_REG_SCALE_M                        CCI_REG16(0x0404)
#define IMX363_REG_X_OUT_SIZE                     CCI_REG16(0x034c)
#define IMX363_REG_Y_OUT_SIZE                     CCI_REG16(0x034e)
#define IMX363_REG_X_ADD_STA                      CCI_REG16(0x0344)
#define IMX363_REG_Y_ADD_STA                      CCI_REG16(0x0346)
#define IMX363_REG_X_ADD_END                      CCI_REG16(0x0348)
#define IMX363_REG_Y_ADD_END                      CCI_REG16(0x034a)
#define IMX363_REG_EXCK_FREQ                      CCI_REG16(0x0136)
#define IMX363_REG_CSI_DT_FMT                     CCI_REG16(0x0112)
#define IMX363_REG_LINE_LENGTH_PCK                CCI_REG16(0x0342)
#define IMX363_REG_SCALE_M_EXT                    CCI_REG16(0x303a)
#define IMX363_REG_FRM_LENGTH_LINES               CCI_REG16(0x0340)
#define IMX363_REG_FINE_INTEG_TIME                CCI_REG8(0x0200)
#define IMX363_REG_PLL_IVT_MPY                    CCI_REG16(0x0306)
#define IMX363_REG_PLL_IOP_MPY                    CCI_REG16(0x030e)
#define IMX363_REG_REQ_LINK_BIT_RATE_MBPS_H       CCI_REG16(0x0820)
#define IMX363_REG_REQ_LINK_BIT_RATE_MBPS_L       CCI_REG16(0x0822)

struct imx363_reg_list {
	u32 num_of_regs;
	const struct cci_reg_sequence *regs;
};

/* Link frequency config */
struct imx363_link_freq_config {
	/* Four-lane configuration for this link frequency. */
	struct imx363_reg_list reg_list;
};

/* Mode : resolution and related config&values */
struct imx363_mode {
	/* Frame width */
	u32 width;
	/* Frame height */
	u32 height;

	/* Pixel-array VT clock, independent of the CSI-2 serializer clock. */
	u64 pixel_rate;

	/* Line length in pixel clocks, as written to 0x0342 by reg_list */
	u32 ppl;

	/* V-timing */
	u32 vts_def;
	u32 vts_min;

	/* Index of Link frequency config to be used */
	u32 link_freq_index;
	/* Default register values */
	struct imx363_reg_list reg_list;

	/* Analog crop rectangle */
	struct v4l2_rect crop;

	/* Image only, without the phase-detect stream */
	bool no_pd;
};

/* Preserve the pre-mode initialization; mode tables set the final PLLs. */
static const struct cci_reg_sequence mode_4lane_24mhz_init_regs[] = {
	{ IMX363_REG_EXCK_FREQ, 0x1800 },
	{ IMX363_REG_IVTPXCK_DIV, 3 },
	{ IMX363_REG_IVTSYCK_DIV, 2 },
	{ IMX363_REG_PREPLLCK_VT_DIV, 4 },
	{ IMX363_REG_PLL_IVT_MPY, 208 },
	{ IMX363_REG_IOPPXCK_DIV, 10 },
	{ IMX363_REG_IOPSYCK_DIV, 1 },
	{ IMX363_REG_PREPLLCK_OP_DIV, 4 },
	{ IMX363_REG_PLL_IOP_MPY, 230 },
	{ IMX363_REG_PLL_MULT_DRIV, 1 },

	{ IMX363_REG_CSI_LANE_MODE, 3 },
};

static const struct cci_reg_sequence mode_common_regs[] = {
	{CCI_REG8(0x0136), 0x18},
	{CCI_REG8(0x0137), 0x00},
	{CCI_REG8(0x31A3), 0x00},
	{CCI_REG8(0x64D4), 0x01},
	{CCI_REG8(0x64D5), 0xAA},
	{CCI_REG8(0x64D6), 0x01},
	{CCI_REG8(0x64D7), 0xA9},
	{CCI_REG8(0x64D8), 0x01},
	{CCI_REG8(0x64D9), 0xA5},
	{CCI_REG8(0x64DA), 0x01},
	{CCI_REG8(0x64DB), 0xA1},
	{CCI_REG8(0x720A), 0x24},
	{CCI_REG8(0x720B), 0x89},
	{CCI_REG8(0x720C), 0x85},
	{CCI_REG8(0x720D), 0xA1},
	{CCI_REG8(0x720E), 0x6E},
	{CCI_REG8(0x729C), 0x59},
	{CCI_REG8(0x817C), 0xFF},
	{CCI_REG8(0x817D), 0x80},
	{CCI_REG8(0x9348), 0x96},
	{CCI_REG8(0x934B), 0x8C},
	{CCI_REG8(0x934C), 0x82},
	{CCI_REG8(0x9353), 0xAA},
	{CCI_REG8(0x9354), 0xAA},
	{CCI_REG8(0x4073), 0x30},
};

static const struct cci_reg_sequence mode_4032x3024_regs[] = {
	{CCI_REG8(0x0112), 0x0A},
	{CCI_REG8(0x0113), 0x0A},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0340), 0x0C},
	{CCI_REG8(0x0341), 0x62},
	{CCI_REG8(0x0342), 0x22},
	{CCI_REG8(0x0343), 0x80},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x30F4), 0x02},
	{CCI_REG8(0x30F5), 0x80},
	{CCI_REG8(0x30F6), 0x00},
	{CCI_REG8(0x30F7), 0xc8},
	{CCI_REG8(0x31A0), 0x00},
	{CCI_REG8(0x31A5), 0x00},
	{CCI_REG8(0x31A6), 0x00},
	{CCI_REG8(0x560F), 0xbe},
	{CCI_REG8(0x5856), 0x08},
	{CCI_REG8(0x58D0), 0x10},
	{CCI_REG8(0x734A), 0x01},
	{CCI_REG8(0x734F), 0x2b},
	{CCI_REG8(0x7441), 0x55},
	{CCI_REG8(0x7914), 0x03},
	{CCI_REG8(0x7928), 0x04},
	{CCI_REG8(0x7929), 0x04},
	{CCI_REG8(0x793F), 0x03},
	{CCI_REG8(0xBC7B), 0x18},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0F},
	{CCI_REG8(0x0349), 0xBF},
	{CCI_REG8(0x034A), 0x0B},
	{CCI_REG8(0x034B), 0xCF},
	{CCI_REG8(0x034C), 0x0F},
	{CCI_REG8(0x034D), 0xC0},
	{CCI_REG8(0x034E), 0x0B},
	{CCI_REG8(0x034F), 0xD0},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040A), 0x00},
	{CCI_REG8(0x040B), 0x00},
	{CCI_REG8(0x040C), 0x0F},
	{CCI_REG8(0x040D), 0xC0},
	{CCI_REG8(0x040E), 0x0B},
	{CCI_REG8(0x040F), 0xD0},
	{CCI_REG8(0x0301), 0x03},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xd2},
	{CCI_REG8(0x0309), 0x0A},
	{CCI_REG8(0x030B), 0x01},
	{CCI_REG8(0x030D), 0x04},
	{CCI_REG8(0x030E), 0x00},
	{CCI_REG8(0x030F), 0xdf},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x0202), 0x0C},
	{CCI_REG8(0x0203), 0x52},
	{CCI_REG8(0x0224), 0x06},
	{CCI_REG8(0x0225), 0x29},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x020E), 0x01},
	{CCI_REG8(0x020F), 0x00},
	{CCI_REG8(0x0226), 0x01},
	{CCI_REG8(0x0227), 0x00},
};

/*
 * 2x2 binned readout of the full pixel array. Identical to the full
 * resolution list except for the binning enable (0x0900/0x0901) and the halved
 * output/digital-crop sizes. The analog window (0x0344..0x034b) still covers
 * the whole array, and the PLL and line length are unchanged, so the link
 * frequency and the frame rate stay the same. Derived from the 2x2 binned mode
 * of imx355, which shares this register layout; no vendor register dump for a
 * binned imx363 mode exists.
 */
static const struct cci_reg_sequence mode_2016x1512_regs[] = {
	{CCI_REG8(0x0112), 0x0A},
	{CCI_REG8(0x0113), 0x0A},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0340), 0x0C},
	{CCI_REG8(0x0341), 0x40},
	{CCI_REG8(0x0342), 0x22},
	{CCI_REG8(0x0343), 0x80},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x30F4), 0x02},
	{CCI_REG8(0x30F5), 0x80},
	{CCI_REG8(0x30F6), 0x00},
	{CCI_REG8(0x30F7), 0xc8},
	{CCI_REG8(0x31A0), 0x00},
	{CCI_REG8(0x31A5), 0x00},
	{CCI_REG8(0x31A6), 0x00},
	{CCI_REG8(0x560F), 0xbe},
	{CCI_REG8(0x5856), 0x08},
	{CCI_REG8(0x58D0), 0x10},
	{CCI_REG8(0x734A), 0x01},
	{CCI_REG8(0x734F), 0x2b},
	{CCI_REG8(0x7441), 0x55},
	{CCI_REG8(0x7914), 0x03},
	{CCI_REG8(0x7928), 0x04},
	{CCI_REG8(0x7929), 0x04},
	{CCI_REG8(0x793F), 0x03},
	{CCI_REG8(0xBC7B), 0x18},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0F},
	{CCI_REG8(0x0349), 0xBF},
	{CCI_REG8(0x034A), 0x0B},
	{CCI_REG8(0x034B), 0xCF},
	{CCI_REG8(0x034C), 0x07},
	{CCI_REG8(0x034D), 0xE0},
	{CCI_REG8(0x034E), 0x05},
	{CCI_REG8(0x034F), 0xE8},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040A), 0x00},
	{CCI_REG8(0x040B), 0x00},
	{CCI_REG8(0x040C), 0x07},
	{CCI_REG8(0x040D), 0xE0},
	{CCI_REG8(0x040E), 0x05},
	{CCI_REG8(0x040F), 0xE8},
	{CCI_REG8(0x0301), 0x03},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xd2},
	{CCI_REG8(0x0309), 0x0A},
	{CCI_REG8(0x030B), 0x01},
	{CCI_REG8(0x030D), 0x04},
	{CCI_REG8(0x030E), 0x00},
	{CCI_REG8(0x030F), 0xdf},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x0202), 0x06},
	{CCI_REG8(0x0203), 0x00},
	{CCI_REG8(0x0224), 0x03},
	{CCI_REG8(0x0225), 0x00},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x020E), 0x01},
	{CCI_REG8(0x020F), 0x00},
	{CCI_REG8(0x0226), 0x01},
	{CCI_REG8(0x0227), 0x00},
};

/*
 * 16:9 2x2 binned readout, 2016x1136, the centred 2272 rows. Stock sensor mode 2
 * of com.qti.sensormodule.metric_imx363.bin (120 fps): every value below is that
 * mode's, except the output PLL multiplier 0x030e/0x030f, which stays at 223
 * (669 MHz link, the only one the board lists) where stock runs 187 (561 MHz).
 * VT clock 24 MHz / 4 * 116 * 4 / (2 * 3) = 464 MHz, 3144 clocks per line, so
 * VBLANK selects any rate up to 120 fps.
 */
static const struct cci_reg_sequence mode_2016x1136_regs[] = {
	{CCI_REG8(0x0112), 0x0A},
	{CCI_REG8(0x0113), 0x0A},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0340), 0x04},
	{CCI_REG8(0x0341), 0xCC},
	{CCI_REG8(0x0342), 0x0C},
	{CCI_REG8(0x0343), 0x48},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x30F4), 0x02},
	{CCI_REG8(0x30F5), 0x58},
	{CCI_REG8(0x30F6), 0x00},
	{CCI_REG8(0x30F7), 0x14},
	{CCI_REG8(0x31A0), 0x00},
	{CCI_REG8(0x31A5), 0x00},
	{CCI_REG8(0x31A6), 0x00},
	{CCI_REG8(0x560F), 0xff},
	{CCI_REG8(0x5856), 0x08},
	{CCI_REG8(0x58D0), 0x10},
	{CCI_REG8(0x734A), 0x01},
	{CCI_REG8(0x734F), 0x2b},
	{CCI_REG8(0x7441), 0x55},
	{CCI_REG8(0x7914), 0x03},
	{CCI_REG8(0x7928), 0x04},
	{CCI_REG8(0x7929), 0x04},
	{CCI_REG8(0x793F), 0x03},
	{CCI_REG8(0xBC7B), 0x18},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0x78},
	{CCI_REG8(0x0348), 0x0F},
	{CCI_REG8(0x0349), 0xBF},
	{CCI_REG8(0x034A), 0x0A},
	{CCI_REG8(0x034B), 0x57},
	{CCI_REG8(0x034C), 0x07},
	{CCI_REG8(0x034D), 0xE0},
	{CCI_REG8(0x034E), 0x04},
	{CCI_REG8(0x034F), 0x70},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040A), 0x00},
	{CCI_REG8(0x040B), 0x00},
	{CCI_REG8(0x040C), 0x07},
	{CCI_REG8(0x040D), 0xE0},
	{CCI_REG8(0x040E), 0x04},
	{CCI_REG8(0x040F), 0x70},
	{CCI_REG8(0x0301), 0x03},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0x74},
	{CCI_REG8(0x0309), 0x0A},
	{CCI_REG8(0x030B), 0x01},
	{CCI_REG8(0x030D), 0x04},
	{CCI_REG8(0x030E), 0x00},
	{CCI_REG8(0x030F), 0xdf},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x0202), 0x04},
	{CCI_REG8(0x0203), 0xBC},
	{CCI_REG8(0x0224), 0x01},
	{CCI_REG8(0x0225), 0xF4},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x020E), 0x01},
	{CCI_REG8(0x020F), 0x00},
	{CCI_REG8(0x0226), 0x01},
	{CCI_REG8(0x0227), 0x00},
};

/*
 * The same readout at up to 240 fps: the 240 fps mode of the stock sensor
 * module data, with its PLLs (828 MHz pixel rate, 918 MHz link). It has no
 * phase-detect stream.
 */
static const struct cci_reg_sequence mode_2016x1136_240fps_regs[] = {
	{CCI_REG8(0x0112), 0x0A},
	{CCI_REG8(0x0113), 0x0A},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0340), 0x04},
	{CCI_REG8(0x0341), 0xD8},
	{CCI_REG8(0x0342), 0x0A},
	{CCI_REG8(0x0343), 0xD8},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x30F4), 0x01},
	{CCI_REG8(0x30F5), 0xCC},
	{CCI_REG8(0x30F6), 0x01},
	{CCI_REG8(0x30F7), 0xEA},
	{CCI_REG8(0x31A0), 0x02},
	{CCI_REG8(0x31A5), 0x00},
	{CCI_REG8(0x31A6), 0x00},
	{CCI_REG8(0x560F), 0xC8},
	{CCI_REG8(0x5856), 0x04},
	{CCI_REG8(0x58D0), 0x0E},
	{CCI_REG8(0x734A), 0x23},
	{CCI_REG8(0x734F), 0x64},
	{CCI_REG8(0x7441), 0x5A},
	{CCI_REG8(0x7914), 0x02},
	{CCI_REG8(0x7928), 0x08},
	{CCI_REG8(0x7929), 0x08},
	{CCI_REG8(0x793F), 0x02},
	{CCI_REG8(0xBC7B), 0x2C},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0x78},
	{CCI_REG8(0x0348), 0x0F},
	{CCI_REG8(0x0349), 0xBF},
	{CCI_REG8(0x034A), 0x0A},
	{CCI_REG8(0x034B), 0x57},
	{CCI_REG8(0x034C), 0x07},
	{CCI_REG8(0x034D), 0xE0},
	{CCI_REG8(0x034E), 0x04},
	{CCI_REG8(0x034F), 0x70},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040A), 0x00},
	{CCI_REG8(0x040B), 0x00},
	{CCI_REG8(0x040C), 0x07},
	{CCI_REG8(0x040D), 0xE0},
	{CCI_REG8(0x040E), 0x04},
	{CCI_REG8(0x040F), 0x70},
	{CCI_REG8(0x0301), 0x03},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xCF},
	{CCI_REG8(0x0309), 0x0A},
	{CCI_REG8(0x030B), 0x01},
	{CCI_REG8(0x030D), 0x04},
	{CCI_REG8(0x030E), 0x01},
	{CCI_REG8(0x030F), 0x32},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x0202), 0x04},
	{CCI_REG8(0x0203), 0xCA},
	{CCI_REG8(0x0224), 0x01},
	{CCI_REG8(0x0225), 0xF4},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x020E), 0x01},
	{CCI_REG8(0x020F), 0x00},
	{CCI_REG8(0x0226), 0x01},
	{CCI_REG8(0x0227), 0x00},
};

/*
 * 16:9 full-width readout, 4032x2272, for 4K recording: the window of the stock
 * 4032x2272 sensor modes (Y_ADD_STA 376, Y_ADD_END 2647) with the PLL and line
 * length of the full-resolution list above, 23.9 ms from the first to the last row.
 */
static const struct cci_reg_sequence mode_4032x2272_regs[] = {
	{CCI_REG8(0x0112), 0x0A},
	{CCI_REG8(0x0113), 0x0A},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0340), 0x0C},
	{CCI_REG8(0x0341), 0x62},
	{CCI_REG8(0x0342), 0x22},
	{CCI_REG8(0x0343), 0x80},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x30F4), 0x02},
	{CCI_REG8(0x30F5), 0x80},
	{CCI_REG8(0x30F6), 0x00},
	{CCI_REG8(0x30F7), 0xc8},
	{CCI_REG8(0x31A0), 0x00},
	{CCI_REG8(0x31A5), 0x00},
	{CCI_REG8(0x31A6), 0x00},
	{CCI_REG8(0x560F), 0xbe},
	{CCI_REG8(0x5856), 0x08},
	{CCI_REG8(0x58D0), 0x10},
	{CCI_REG8(0x734A), 0x01},
	{CCI_REG8(0x734F), 0x2b},
	{CCI_REG8(0x7441), 0x55},
	{CCI_REG8(0x7914), 0x03},
	{CCI_REG8(0x7928), 0x04},
	{CCI_REG8(0x7929), 0x04},
	{CCI_REG8(0x793F), 0x03},
	{CCI_REG8(0xBC7B), 0x18},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0x78},
	{CCI_REG8(0x0348), 0x0F},
	{CCI_REG8(0x0349), 0xBF},
	{CCI_REG8(0x034A), 0x0A},
	{CCI_REG8(0x034B), 0x57},
	{CCI_REG8(0x034C), 0x0F},
	{CCI_REG8(0x034D), 0xC0},
	{CCI_REG8(0x034E), 0x08},
	{CCI_REG8(0x034F), 0xE0},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040A), 0x00},
	{CCI_REG8(0x040B), 0x00},
	{CCI_REG8(0x040C), 0x0F},
	{CCI_REG8(0x040D), 0xC0},
	{CCI_REG8(0x040E), 0x08},
	{CCI_REG8(0x040F), 0xE0},
	{CCI_REG8(0x0301), 0x03},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xd2},
	{CCI_REG8(0x0309), 0x0A},
	{CCI_REG8(0x030B), 0x01},
	{CCI_REG8(0x030D), 0x04},
	{CCI_REG8(0x030E), 0x00},
	{CCI_REG8(0x030F), 0xdf},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x0202), 0x0C},
	{CCI_REG8(0x0203), 0x52},
	{CCI_REG8(0x0224), 0x06},
	{CCI_REG8(0x0225), 0x29},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x020E), 0x01},
	{CCI_REG8(0x020F), 0x00},
	{CCI_REG8(0x0226), 0x01},
	{CCI_REG8(0x0227), 0x00},
};

/*
 * The same readout in 16.0 ms, for 1080p30: stock sensor mode 4, as the stock
 * camera wrote it when it recorded 1080p30, with its PLLs (836 MHz pixel rate,
 * 993 MHz link).
 */
static const struct cci_reg_sequence mode_4032x2272_fast_regs[] = {
	{CCI_REG8(0x0112), 0x0A},
	{CCI_REG8(0x0113), 0x0A},
	{CCI_REG8(0x0114), 0x03},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0340), 0x12},
	{CCI_REG8(0x0341), 0x80},
	{CCI_REG8(0x0342), 0x16},
	{CCI_REG8(0x0343), 0xF8},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x30F4), 0x01},
	{CCI_REG8(0x30F5), 0xF4},
	{CCI_REG8(0x30F6), 0x00},
	{CCI_REG8(0x30F7), 0x14},
	{CCI_REG8(0x31A0), 0x00},
	{CCI_REG8(0x31A5), 0x00},
	{CCI_REG8(0x31A6), 0x00},
	{CCI_REG8(0x560F), 0x64},
	{CCI_REG8(0x5856), 0x08},
	{CCI_REG8(0x58D0), 0x10},
	{CCI_REG8(0x734A), 0x01},
	{CCI_REG8(0x734F), 0x2B},
	{CCI_REG8(0x7441), 0x55},
	{CCI_REG8(0x7914), 0x03},
	{CCI_REG8(0x7928), 0x04},
	{CCI_REG8(0x7929), 0x04},
	{CCI_REG8(0x793F), 0x03},
	{CCI_REG8(0xBC7B), 0x18},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0x78},
	{CCI_REG8(0x0348), 0x0F},
	{CCI_REG8(0x0349), 0xBF},
	{CCI_REG8(0x034A), 0x0A},
	{CCI_REG8(0x034B), 0x57},
	{CCI_REG8(0x034C), 0x0F},
	{CCI_REG8(0x034D), 0xC0},
	{CCI_REG8(0x034E), 0x08},
	{CCI_REG8(0x034F), 0xE0},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040A), 0x00},
	{CCI_REG8(0x040B), 0x00},
	{CCI_REG8(0x040C), 0x0F},
	{CCI_REG8(0x040D), 0xC0},
	{CCI_REG8(0x040E), 0x08},
	{CCI_REG8(0x040F), 0xE0},
	{CCI_REG8(0x0301), 0x03},
	{CCI_REG8(0x0303), 0x02},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xD1},
	{CCI_REG8(0x0309), 0x0A},
	{CCI_REG8(0x030B), 0x01},
	{CCI_REG8(0x030D), 0x04},
	{CCI_REG8(0x030E), 0x01},
	{CCI_REG8(0x030F), 0x4B},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x0202), 0x09},
	{CCI_REG8(0x0203), 0x30},
	{CCI_REG8(0x0224), 0x01},
	{CCI_REG8(0x0225), 0xF4},
	{CCI_REG8(0x0204), 0x00},
	{CCI_REG8(0x0205), 0x00},
	{CCI_REG8(0x0216), 0x00},
	{CCI_REG8(0x0217), 0x00},
	{CCI_REG8(0x020E), 0x01},
	{CCI_REG8(0x020F), 0x00},
	{CCI_REG8(0x0226), 0x01},
	{CCI_REG8(0x0227), 0x00},
};

/*
 * The supported formats.
 * This table MUST contain 4 entries per format, to cover the various flip
 * combinations in the order
 * - no flip
 * - h flip
 * - v flip
 * - h&v flips
 */
static const u32 codes[] = {
	/* 10-bit modes. */
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10
};

static const char * const imx363_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

/* regulator supplies */
static const char * const imx363_supply_name[] = {
	/* Supplies can be enabled in any order */
	"vana",  /* Analog (2.8V) supply */
	"vdig",  /* Digital Core (1.2V) supply */
	"vif",  /* IF (1.8V) supply */
};

#define IMX363_NUM_SUPPLIES ARRAY_SIZE(imx363_supply_name)

enum {
	IMX363_LINK_FREQ_669MHZ,
	IMX363_LINK_FREQ_993MHZ,
	IMX363_LINK_FREQ_918MHZ,
};

/*
 * The mode tables run the four internal VT pixel paths at
 * 24 MHz / pre-VT(4) / VT-system(2) / VT-pixel(3) * multiplier(210).
 * Their combined pixel-array rate is 840 MHz in both supported modes.
 * The independent output PLL runs at multiplier 223 and produces a
 * 669 MHz DDR link on four lanes. FIFO buffering decouples these clocks.
 */
/*
 * Menu items for LINK_FREQ V4L2 control, for a 24 MHz external clock. Userspace
 * takes the last one for 240 fps, so the later 993 MHz stands before it.
 */
static const s64 link_freq_menu_items_24[] = {
	669000000ULL,
	993000000ULL,
	918000000ULL,
};

#define REGS(_list) { .num_of_regs = ARRAY_SIZE(_list), .regs = _list, }

static const struct imx363_link_freq_config link_freq_configs_24[] = {
	[IMX363_LINK_FREQ_669MHZ] = {
		.reg_list = REGS(mode_4lane_24mhz_init_regs),
	},
	[IMX363_LINK_FREQ_993MHZ] = {
		.reg_list = REGS(mode_4lane_24mhz_init_regs),
	},
	[IMX363_LINK_FREQ_918MHZ] = {
		.reg_list = REGS(mode_4lane_24mhz_init_regs),
	},
};

/* Mode configs */
static const struct imx363_mode supported_modes[] = {
	{
		.width = 4032,
		.height = 3024,
		.pixel_rate = 840000000,
		.ppl = IMX363_PPL_DEFAULT,
		.vts_def = IMX363_VTS_30FPS,
		.vts_min = IMX363_VTS_30FPS,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_4032x3024_regs),
			.regs = mode_4032x3024_regs,
		},
		.link_freq_index = IMX363_LINK_FREQ_669MHZ,
		.crop = {
			.left = IMX363_PIXEL_ARRAY_LEFT,
			.top = IMX363_PIXEL_ARRAY_TOP,
			.width = IMX363_PIXEL_ARRAY_WIDTH,
			.height = IMX363_PIXEL_ARRAY_HEIGHT,
		},
	},
	{
		.width = 2016,
		.height = 1512,
		.pixel_rate = 840000000,
		.ppl = IMX363_PPL_DEFAULT,
		/*
		 * Default to the same frame length as full resolution, so a
		 * quarter of the pixels arrive at the same 30fps rather than
		 * twice as many frames at the same cost. Userspace can still
		 * shorten VBLANK down to vts_min for ~61fps.
		 */
		.vts_def = IMX363_VTS_30FPS,
		.vts_min = IMX363_VTS_MIN_BINNED,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_2016x1512_regs),
			.regs = mode_2016x1512_regs,
		},
		.link_freq_index = IMX363_LINK_FREQ_669MHZ,
		.crop = {
			.left = IMX363_PIXEL_ARRAY_LEFT,
			.top = IMX363_PIXEL_ARRAY_TOP,
			.width = IMX363_PIXEL_ARRAY_WIDTH,
			.height = IMX363_PIXEL_ARRAY_HEIGHT,
		},
	},
	{
		.width = 2016,
		.height = 1136,
		.pixel_rate = 464000000,
		.ppl = IMX363_PPL_HFR,
		.vts_def = IMX363_VTS_HFR_30FPS,
		.vts_min = IMX363_VTS_HFR_MIN,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_2016x1136_regs),
			.regs = mode_2016x1136_regs,
		},
		.link_freq_index = IMX363_LINK_FREQ_669MHZ,
		.crop = {
			.left = IMX363_PIXEL_ARRAY_LEFT,
			.top = IMX363_PIXEL_ARRAY_TOP + 376,
			.width = IMX363_PIXEL_ARRAY_WIDTH,
			.height = 2272,
		},
	},
	{
		.width = 4032,
		.height = 2272,
		.pixel_rate = 840000000,
		.ppl = IMX363_PPL_DEFAULT,
		.vts_def = IMX363_VTS_4K_30FPS,
		.vts_min = IMX363_VTS_4K_30FPS,
		.reg_list = REGS(mode_4032x2272_regs),
		.link_freq_index = IMX363_LINK_FREQ_669MHZ,
		.crop = {
			.left = IMX363_PIXEL_ARRAY_LEFT,
			.top = IMX363_PIXEL_ARRAY_TOP + 376,
			.width = IMX363_PIXEL_ARRAY_WIDTH,
			.height = 2272,
		},
	},
};

/*
 * Faster variants of the modes above, with the same size. Setting a format
 * never picks them: they are chosen with V4L2_CID_LINK_FREQ after it.
 */
static const struct imx363_mode fast_modes[] = {
	{
		.width = 2016,
		.height = 1136,
		.pixel_rate = 828000000,
		.ppl = IMX363_PPL_240FPS,
		.vts_def = IMX363_VTS_240FPS,
		.vts_min = IMX363_VTS_240FPS,
		.reg_list = REGS(mode_2016x1136_240fps_regs),
		.link_freq_index = IMX363_LINK_FREQ_918MHZ,
		.crop = {
			.left = IMX363_PIXEL_ARRAY_LEFT,
			.top = IMX363_PIXEL_ARRAY_TOP + 376,
			.width = IMX363_PIXEL_ARRAY_WIDTH,
			.height = 2272,
		},
		.no_pd = true,
	},
	{
		.width = 4032,
		.height = 2272,
		.pixel_rate = 836000000,
		.ppl = IMX363_PPL_WIDE,
		.vts_def = IMX363_VTS_WIDE_30FPS,
		.vts_min = IMX363_VTS_WIDE_30FPS,
		.reg_list = REGS(mode_4032x2272_fast_regs),
		.link_freq_index = IMX363_LINK_FREQ_993MHZ,
		.crop = {
			.left = IMX363_PIXEL_ARRAY_LEFT,
			.top = IMX363_PIXEL_ARRAY_TOP + 376,
			.width = IMX363_PIXEL_ARRAY_WIDTH,
			.height = 2272,
		},
	},
};

struct imx363 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;

	struct v4l2_ctrl_handler ctrl_handler;
	/* V4L2 Controls */
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analogue_gain;
	struct v4l2_ctrl *digital_gain;
	struct v4l2_ctrl *exposure_ctrls[3];
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;

	/* Current mode */
	const struct imx363_mode *cur_mode;
	bool streaming;

	unsigned long link_freq_bitmap;
	const struct imx363_link_freq_config *link_freq_configs;
	const s64 *link_freq_menu_items;
	unsigned int csi2_flags;

	struct gpio_desc *reset_gpio;

	/*
	 * Mutex for serialized access:
	 * Protect sensor module set pad format and start/stop streaming safely.
	 */
	struct mutex mutex;

	struct clk *clk;
	struct regulator_bulk_data supplies[IMX363_NUM_SUPPLIES];
};

static inline struct imx363 *to_imx363(struct v4l2_subdev *_sd)
{
	return container_of(_sd, struct imx363, sd);
}

/* Get bayer order based on flip setting. */
static u32 imx363_get_format_code(const struct imx363 *imx363)
{
	unsigned int i;

	lockdep_assert_held(&imx363->mutex);

	i = (imx363->vflip->val ? 2 : 0) |
	    (imx363->hflip->val ? 1 : 0);

	return codes[i];
}

/* Open sub-device */
static int imx363_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct imx363 *imx363 = to_imx363(sd);
	struct v4l2_mbus_framefmt *try_fmt =
		v4l2_subdev_state_get_format(fh->state, 0);
	struct v4l2_rect *try_crop;

	mutex_lock(&imx363->mutex);

	/* Initialize try_fmt */
	try_fmt->width = supported_modes[0].width;
	try_fmt->height = supported_modes[0].height;
	try_fmt->code = imx363_get_format_code(imx363);
	try_fmt->field = V4L2_FIELD_NONE;

	/* Initialize try_crop */
	try_crop = v4l2_subdev_state_get_crop(fh->state, 0);
	try_crop->left = IMX363_PIXEL_ARRAY_LEFT;
	try_crop->top = IMX363_PIXEL_ARRAY_TOP;
	try_crop->width = IMX363_PIXEL_ARRAY_WIDTH;
	try_crop->height = IMX363_PIXEL_ARRAY_HEIGHT;

	mutex_unlock(&imx363->mutex);

	return 0;
}

static int imx363_update_exposure(struct imx363 *imx363, u32 frame_length,
				  u32 exposure, u32 analogue_gain, u32 digital_gain)
{
	int ret = 0, ret_hold;

	cci_write(imx363->regmap, IMX363_REG_GROUP_HOLD, 1, &ret);
	cci_write(imx363->regmap, IMX363_REG_FRM_LENGTH_LINES, frame_length, &ret);
	cci_write(imx363->regmap, IMX363_REG_EXPOSURE, exposure, &ret);
	cci_write(imx363->regmap, IMX363_REG_ANALOG_GAIN, analogue_gain, &ret);
	cci_write(imx363->regmap, IMX363_REG_GR_DIGITAL_GAIN, digital_gain, &ret);
	cci_write(imx363->regmap, IMX363_REG_GB_DIGITAL_GAIN, digital_gain, &ret);
	cci_write(imx363->regmap, IMX363_REG_R_DIGITAL_GAIN, digital_gain, &ret);
	cci_write(imx363->regmap, IMX363_REG_B_DIGITAL_GAIN, digital_gain, &ret);

	/* A failed transfer may still have reached the sensor. Always release. */
	ret_hold = cci_write(imx363->regmap, IMX363_REG_GROUP_HOLD, 0, NULL);

	return ret ?: ret_hold;
}

static int imx363_adjust_exposure_range(struct imx363 *imx363)
{
	int exposure_max, exposure_def;

	/* Honour the VBLANK limits when setting exposure. */
	exposure_max = imx363->cur_mode->height + imx363->vblank->val -
		       IMX363_EXPOSURE_OFFSET;
	exposure_def = min(exposure_max, imx363->exposure->cur.val);
	return __v4l2_ctrl_modify_range(imx363->exposure,
					imx363->exposure->minimum, exposure_max,
					imx363->exposure->step, exposure_def);
}

/* Select a mode and set the limits and defaults of the controls that follow it. */
static int imx363_set_mode(struct imx363 *imx363, const struct imx363_mode *mode)
{
	s64 h_blank = mode->ppl - mode->width;
	s32 vblank_def = mode->vts_def - mode->height;
	int ret;

	imx363->cur_mode = mode;

	ret = __v4l2_ctrl_modify_range(imx363->pixel_rate, mode->pixel_rate,
				       mode->pixel_rate, 1, mode->pixel_rate);
	if (ret)
		return ret;

	/* Update limits and set FPS to default */
	ret = __v4l2_ctrl_modify_range(imx363->vblank,
				       mode->vts_min - mode->height,
				       IMX363_VTS_MAX - mode->height, 1,
				       vblank_def);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_s_ctrl(imx363->vblank, vblank_def);
	if (ret)
		return ret;

	/* The new mode height matters even if VBLANK did not change. */
	ret = imx363_adjust_exposure_range(imx363);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(imx363->hblank, h_blank, h_blank, 1,
					h_blank);
}

/* Another link frequency selects the variant of the current size that uses it. */
static int imx363_set_link_freq(struct imx363 *imx363, u32 index)
{
	const struct imx363_mode *cur = imx363->cur_mode;
	unsigned int i;

	if (cur->link_freq_index == index)
		return 0;

	for (i = 0; i < ARRAY_SIZE(fast_modes); i++)
		if (fast_modes[i].link_freq_index == index &&
		    fast_modes[i].width == cur->width &&
		    fast_modes[i].height == cur->height)
			return imx363_set_mode(imx363, &fast_modes[i]);

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++)
		if (supported_modes[i].link_freq_index == index &&
		    supported_modes[i].width == cur->width &&
		    supported_modes[i].height == cur->height)
			return imx363_set_mode(imx363, &supported_modes[i]);

	return -EINVAL;
}

static int imx363_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx363 *imx363 =
		container_of(ctrl->handler, struct imx363, ctrl_handler);
	struct device *dev = imx363->sd.dev;
	int ret = 0;

	/*
	 * The VBLANK control may change the limits of usable exposure, so check
	 * and adjust if necessary.
	 */
	if (ctrl->id == V4L2_CID_VBLANK) {
		ret = imx363_adjust_exposure_range(imx363);
		if (ret)
			return ret;
	}
	/* Keep idle control changes cached even while runtime PM is active. */
	if (!imx363->streaming)
		return ctrl->id == V4L2_CID_LINK_FREQ ?
		       imx363_set_link_freq(imx363, ctrl->val) : 0;

	/* Part of the mode, which is written before the controls. */
	if (ctrl->id == V4L2_CID_LINK_FREQ)
		return 0;

	/*
	 * Applying V4L2 control value only happens
	 * when power is up for streaming
	 */
	if (IS_ENABLED(CONFIG_PM)) {
		ret = pm_runtime_get_if_in_use(dev);
		if (ret <= 0)
			return ret;
	}
	ret = 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		/* VBLANK may retain a pending value from TRY or a failed SET. */
		ret = imx363_update_exposure(imx363,
					     imx363->cur_mode->height + imx363->vblank->cur.val,
					     imx363->exposure->val,
					     imx363->analogue_gain->val,
					     imx363->digital_gain->val);
		break;
	case V4L2_CID_TEST_PATTERN:
		/* Stock IMX363 sequences clear this companion register first. */
		cci_write(imx363->regmap, IMX363_REG_TEST_PATTERN_PREPARE, 0, &ret);
		cci_write(imx363->regmap, IMX363_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	case V4L2_CID_WIDE_DYNAMIC_RANGE:
		if (!ctrl->val) {
			ret = cci_write(imx363->regmap, IMX363_REG_HDR,
					IMX363_HDR_RATIO_MIN, NULL);
		} else {
			ret = cci_write(imx363->regmap, IMX363_REG_HDR,
					IMX363_HDR_ON, NULL);
			if (ret)
				break;
			ret = cci_write(imx363->regmap, IMX363_REG_HDR_RATIO,
					BIT(IMX363_HDR_RATIO_MAX), NULL);
		}
		break;
	case V4L2_CID_VBLANK:
		/* Range adjustment above may have committed a shorter exposure. */
		ret = imx363_update_exposure(imx363,
					     imx363->cur_mode->height + ctrl->val,
					     imx363->exposure->cur.val,
					     imx363->analogue_gain->cur.val,
					     imx363->digital_gain->cur.val);
		break;
	case V4L2_CID_VFLIP:
	case V4L2_CID_HFLIP:
		ret = cci_write(imx363->regmap, REG_MIRROR_FLIP_CONTROL,
				(imx363->hflip->val ?
				 REG_CONFIG_MIRROR_HFLIP : 0) |
				(imx363->vflip->val ?
				 REG_CONFIG_MIRROR_VFLIP : 0),
				NULL);
		break;
	default:
		dev_info(dev,
			 "ctrl(id:0x%x,val:0x%x) is not handled\n",
			 ctrl->id, ctrl->val);
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx363_ctrl_ops = {
	.s_ctrl = imx363_set_ctrl,
};

static int imx363_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx363 *imx363 = to_imx363(sd);

	/* Only one bayer format (10 bit) is supported */
	if (code->index > 0)
		return -EINVAL;

	mutex_lock(&imx363->mutex);
	code->code = imx363_get_format_code(imx363);
	mutex_unlock(&imx363->mutex);

	return 0;
}

static int imx363_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx363 *imx363 = to_imx363(sd);
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	mutex_lock(&imx363->mutex);
	if (fse->code != imx363_get_format_code(imx363)) {
		mutex_unlock(&imx363->mutex);
		return -EINVAL;
	}
	mutex_unlock(&imx363->mutex);

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static void imx363_update_pad_format(struct imx363 *imx363,
				     const struct imx363_mode *mode,
				     struct v4l2_subdev_format *fmt)
{
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.code = imx363_get_format_code(imx363);
	fmt->format.field = V4L2_FIELD_NONE;
}

static int __imx363_get_pad_format(struct imx363 *imx363,
				   struct v4l2_subdev_state *sd_state,
				   struct v4l2_subdev_format *fmt)
{
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY)
		fmt->format = *v4l2_subdev_state_get_format(sd_state,
							    fmt->pad);
	else
		imx363_update_pad_format(imx363, imx363->cur_mode, fmt);

	return 0;
}

static int imx363_get_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx363 *imx363 = to_imx363(sd);
	int ret;

	mutex_lock(&imx363->mutex);
	ret = __imx363_get_pad_format(imx363, sd_state, fmt);
	mutex_unlock(&imx363->mutex);

	return ret;
}

static int imx363_set_pad_format(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx363 *imx363 = to_imx363(sd);
	struct v4l2_mbus_framefmt *framefmt;
	const struct imx363_mode *mode;
	int ret = 0;

	mutex_lock(&imx363->mutex);
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx363->streaming) {
		ret = -EBUSY;
		goto out_unlock;
	}

	fmt->format.code = imx363_get_format_code(imx363);

	mode = v4l2_find_nearest_size(supported_modes,
		ARRAY_SIZE(supported_modes), width, height,
		fmt->format.width, fmt->format.height);
	imx363_update_pad_format(imx363, mode, fmt);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		framefmt = v4l2_subdev_state_get_format(sd_state, fmt->pad);
		*framefmt = fmt->format;
	} else {
		ret = imx363_set_mode(imx363, mode);
		if (ret)
			goto out_unlock;
		ret = __v4l2_ctrl_s_ctrl(imx363->link_freq, mode->link_freq_index);
	}

out_unlock:
	mutex_unlock(&imx363->mutex);

	return ret;
}

static const struct v4l2_rect *
__imx363_get_pad_crop(struct imx363 *imx363,
		      struct v4l2_subdev_state *sd_state,
		      unsigned int pad, enum v4l2_subdev_format_whence which)
{
	switch (which) {
	case V4L2_SUBDEV_FORMAT_TRY:
		return v4l2_subdev_state_get_crop(sd_state, pad);
	case V4L2_SUBDEV_FORMAT_ACTIVE:
		return &imx363->cur_mode->crop;
	}

	return NULL;
}

static int imx363_get_selection(struct v4l2_subdev *sd,
				const struct v4l2_subdev_client_info *ci,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP: {
		struct imx363 *imx363 = to_imx363(sd);

		mutex_lock(&imx363->mutex);
		sel->r = *__imx363_get_pad_crop(imx363, sd_state, sel->pad,
						sel->which);
		mutex_unlock(&imx363->mutex);

		return 0;
	}

	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX363_NATIVE_WIDTH;
		sel->r.height = IMX363_NATIVE_HEIGHT;

		return 0;

	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = IMX363_PIXEL_ARRAY_LEFT;
		sel->r.top = IMX363_PIXEL_ARRAY_TOP;
		sel->r.width = IMX363_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX363_PIXEL_ARRAY_HEIGHT;

		return 0;
	}

	return -EINVAL;
}

/* Start streaming */
static int imx363_start_streaming(struct imx363 *imx363)
{
	struct device *dev = imx363->sd.dev;
	const struct imx363_reg_list *reg_list;
	const struct imx363_link_freq_config *link_freq_cfg;
	int ret, link_freq_index;

	ret = cci_write(imx363->regmap, IMX363_REG_RESET, 0x01, NULL);
	if (ret) {
		dev_err(dev, "%s failed to reset sensor\n", __func__);
		return ret;
	}

	/* 12ms is required from poweron to standby */
	fsleep(12000);

	/* Setup PLL */
	link_freq_index = imx363->cur_mode->link_freq_index;
	link_freq_cfg = &imx363->link_freq_configs[link_freq_index];

	reg_list = &link_freq_cfg->reg_list;
	ret = cci_multi_reg_write(imx363->regmap, reg_list->regs, reg_list->num_of_regs, NULL);
	if (ret) {
		dev_err(dev, "%s failed to set plls\n", __func__);
		return ret;
	}

	ret = cci_multi_reg_write(imx363->regmap, mode_common_regs,
				  ARRAY_SIZE(mode_common_regs), NULL);
	if (ret) {
		dev_err(dev, "%s failed to set common regs\n", __func__);
		return ret;
	}

	ret = cci_write(imx363->regmap, IMX363_CLK_BLANK_STOP,
			!!(imx363->csi2_flags & V4L2_MBUS_CSI2_NONCONTINUOUS_CLOCK),
			NULL);
	if (ret) {
		dev_err(dev, "%s failed to set clock lane mode\n", __func__);
		return ret;
	}

	/* Apply default values of current mode */
	reg_list = &imx363->cur_mode->reg_list;
	ret = cci_multi_reg_write(imx363->regmap, reg_list->regs, reg_list->num_of_regs, NULL);
	if (ret) {
		dev_err(dev, "%s failed to set mode\n", __func__);
		return ret;
	}

	/* Apply customized values from user */
	ret =  __v4l2_ctrl_handler_setup(imx363->sd.ctrl_handler);
	if (ret)
		return ret;

	/* set stream on register */
	return cci_write(imx363->regmap, IMX363_REG_MODE_SELECT,
			 IMX363_MODE_STREAMING, NULL);
}

/* Stop streaming */
static int imx363_stop_streaming(struct imx363 *imx363)
{
	struct device *dev = imx363->sd.dev;
	int ret;

	/* set stream off register */
	ret = cci_write(imx363->regmap, IMX363_REG_MODE_SELECT,
			IMX363_MODE_STANDBY, NULL);
	if (ret)
		dev_err(dev, "%s failed to set stream\n", __func__);

	/*
	 * Return success even if it was an error, as there is nothing the
	 * caller can do about it.
	 */
	return 0;
}

static int imx363_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx363 *imx363 = to_imx363(sd);
	int ret;

	ret = regulator_bulk_enable(IMX363_NUM_SUPPLIES,
				    imx363->supplies);
	if (ret) {
		dev_err(dev, "%s: failed to enable regulators\n",
			__func__);
		return ret;
	}

	usleep_range(400, 600);

	ret = clk_prepare_enable(imx363->clk);
	if (ret) {
		dev_err(dev, "failed to enable clock\n");
		regulator_bulk_disable(IMX363_NUM_SUPPLIES, imx363->supplies);
		return ret;
	}

	/* Release XCLR only once the rails and INCK are stable. */
	gpiod_set_value_cansleep(imx363->reset_gpio, 0);

	usleep_range(1000, 1200);

	return 0;
}

static int imx363_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx363 *imx363 = to_imx363(sd);

	clk_disable_unprepare(imx363->clk);

	gpiod_set_value_cansleep(imx363->reset_gpio, 1);

	regulator_bulk_disable(IMX363_NUM_SUPPLIES, imx363->supplies);

	return 0;
}

static int imx363_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx363 *imx363 = to_imx363(sd);
	struct device *dev = sd->dev;
	int ret = 0;

	mutex_lock(&imx363->mutex);
	if (imx363->streaming == !!enable)
		goto err_unlock;

	if (enable) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret < 0)
			goto err_unlock;

		/*
		 * Apply defaults and cached controls, then start streaming. Controls
		 * must be writable during handler_setup() under this same lock.
		 */
		imx363->streaming = true;
		ret = imx363_start_streaming(imx363);
		if (ret)
			goto err_rpm_put;
	} else {
		imx363_stop_streaming(imx363);
		imx363->streaming = false;
		pm_runtime_put(dev);
	}

	/*
	 * HFLIP and VFLIP change the Bayer order of the frames and LINK_FREQ the
	 * mode, so they may not change while the pipeline is running.
	 */
	__v4l2_ctrl_grab(imx363->vflip, enable);
	__v4l2_ctrl_grab(imx363->hflip, enable);
	__v4l2_ctrl_grab(imx363->link_freq, enable);

	mutex_unlock(&imx363->mutex);

	return ret;

err_rpm_put:
	imx363->streaming = false;
	pm_runtime_put(dev);
err_unlock:
	mutex_unlock(&imx363->mutex);

	return ret;
}

#define IMX363_ID_ATTEMPTS	3
#define IMX363_ID_RETRY_MS	50

/* Verify chip ID */
static int imx363_identify_module(struct imx363 *imx363)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx363->sd);
	unsigned int attempt;
	int ret;
	u64 val;

	/*
	 * The rear module shares its CCI bus with the focus coil and the OIS
	 * controller, which are powered up by their own probes at the same
	 * time. An access in the first tens of milliseconds after their rail
	 * comes up can hang the bus (the CCI times out and resets itself) or
	 * read a corrupted ID, so a failed probe-time read is retried.
	 */
	for (attempt = 0; attempt < IMX363_ID_ATTEMPTS; attempt++) {
		if (attempt)
			msleep(IMX363_ID_RETRY_MS);

		ret = cci_read(imx363->regmap, IMX363_REG_CHIP_ID,
			       &val, NULL);
		if (!ret && val == IMX363_CHIP_ID)
			return 0;

		if (attempt < IMX363_ID_ATTEMPTS - 1)
			dev_warn(&client->dev,
				 "chip id read failed (%d, id %llx), retrying\n",
				 ret, ret ? 0 : val);
	}

	if (ret) {
		dev_err(&client->dev, "failed to read chip id %x\n",
			IMX363_CHIP_ID);
		return ret;
	}

	dev_err(&client->dev, "chip id mismatch: %x!=%llx\n",
		IMX363_CHIP_ID, val);
	return -EIO;
}

/*
 * Every mode but the 240 fps one streams the image on VC0 and the dual-pixel
 * phase-detect data, mode width x mode height / 4 RAW10 samples, on VC1 (stream
 * records of the stock com.qti.sensormodule.metric_imx363.bin; the mode tables
 * carry the 0x31a0/0x734a/0x734f values of its PD modes). The PD lines arrive with data
 * type 0x30, measured on the CSID; the stock record says 0x2b.
 */
static int imx363_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	struct imx363 *imx363 = to_imx363(sd);
	unsigned int i;
	u32 code;

	mutex_lock(&imx363->mutex);
	code = imx363_get_format_code(imx363);
	fd->num_entries = imx363->cur_mode->no_pd ? 1 : 2;
	mutex_unlock(&imx363->mutex);

	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	for (i = 0; i < fd->num_entries; i++) {
		fd->entry[i].stream = i;
		fd->entry[i].pixelcode = code;
		fd->entry[i].bus.csi2.vc = i;
	}
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;
	if (fd->num_entries > 1)
		fd->entry[1].bus.csi2.dt = MIPI_CSI2_DT_USER_DEFINED(0);

	return 0;
}

static const struct v4l2_subdev_video_ops imx363_video_ops = {
	.s_stream = imx363_set_stream,
};

static const struct v4l2_subdev_pad_ops imx363_pad_ops = {
	.enum_mbus_code = imx363_enum_mbus_code,
	.get_fmt = imx363_get_pad_format,
	.set_fmt = imx363_set_pad_format,
	.enum_frame_size = imx363_enum_frame_size,
	.get_selection = imx363_get_selection,
	.get_frame_desc = imx363_get_frame_desc,
};

static const struct v4l2_subdev_ops imx363_subdev_ops = {
	.video = &imx363_video_ops,
	.pad = &imx363_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx363_internal_ops = {
	.open = imx363_open,
};

/* Initialize control handlers */
static int imx363_init_controls(struct imx363 *imx363)
{
	struct device *dev = imx363->sd.dev;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrl_hdlr;
	s64 vblank_def;
	s64 vblank_min;
	s64 pixel_rate;
	int ret;

	ctrl_hdlr = &imx363->ctrl_handler;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 13);
	if (ret)
		return ret;

	mutex_init(&imx363->mutex);
	ctrl_hdlr->lock = &imx363->mutex;
	imx363->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr,
				&imx363_ctrl_ops,
				V4L2_CID_LINK_FREQ,
				__fls(imx363->link_freq_bitmap),
				__ffs(imx363->link_freq_bitmap),
				imx363->link_freq_menu_items);

	if (imx363->link_freq) {
		/* Only the links of the board */
		imx363->link_freq->menu_skip_mask = ~(u64)imx363->link_freq_bitmap;
		if (hweight_long(imx363->link_freq_bitmap) == 1)
			imx363->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	}

	imx363->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx363_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx363->hflip)
		imx363->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx363->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx363_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx363->vflip)
		imx363->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	pixel_rate = imx363->cur_mode->pixel_rate;

	/* By default, PIXEL_RATE is read only */
	imx363->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, NULL,
				V4L2_CID_PIXEL_RATE,
				pixel_rate, pixel_rate,
				1, pixel_rate);

	vblank_def = imx363->cur_mode->vts_def - imx363->cur_mode->height;
	vblank_min = imx363->cur_mode->vts_min - imx363->cur_mode->height;
	imx363->vblank = v4l2_ctrl_new_std(
				ctrl_hdlr, &imx363_ctrl_ops, V4L2_CID_VBLANK,
				vblank_min,
				IMX363_VTS_MAX - imx363->cur_mode->height, 1,
				vblank_def);

	imx363->hblank = v4l2_ctrl_new_std(
				ctrl_hdlr, NULL, V4L2_CID_HBLANK,
				imx363->cur_mode->ppl - imx363->cur_mode->width,
				imx363->cur_mode->ppl - imx363->cur_mode->width,
				1,
				imx363->cur_mode->ppl - imx363->cur_mode->width);

	if (imx363->hblank)
		imx363->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx363->exposure = v4l2_ctrl_new_std(
				ctrl_hdlr, &imx363_ctrl_ops,
				V4L2_CID_EXPOSURE, IMX363_EXPOSURE_MIN,
				imx363->cur_mode->vts_def - IMX363_EXPOSURE_OFFSET,
				IMX363_EXPOSURE_STEP,
				IMX363_EXPOSURE_DEFAULT);

	imx363->analogue_gain = v4l2_ctrl_new_std(ctrl_hdlr, &imx363_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  IMX363_ANA_GAIN_MIN, IMX363_ANA_GAIN_MAX,
						  IMX363_ANA_GAIN_STEP,
						  IMX363_ANA_GAIN_DEFAULT);

	imx363->digital_gain = v4l2_ctrl_new_std(ctrl_hdlr, &imx363_ctrl_ops,
						 V4L2_CID_DIGITAL_GAIN,
						 IMX363_DGTL_GAIN_MIN, IMX363_DGTL_GAIN_MAX,
						 IMX363_DGTL_GAIN_STEP,
						 IMX363_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx363_ctrl_ops, V4L2_CID_WIDE_DYNAMIC_RANGE,
				0, 1, 1, IMX363_HDR_RATIO_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx363_ctrl_ops,
				V4L2_CID_TEST_PATTERN,
				ARRAY_SIZE(imx363_test_pattern_menu) - 1,
				0, 0, imx363_test_pattern_menu);

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		dev_err(dev, "%s control init failed (%d)\n",
			__func__, ret);
		goto error;
	}

	/* VBLANK stays separate so its callback can update the exposure range. */
	imx363->exposure_ctrls[0] = imx363->exposure;
	imx363->exposure_ctrls[1] = imx363->analogue_gain;
	imx363->exposure_ctrls[2] = imx363->digital_gain;
	v4l2_ctrl_cluster(ARRAY_SIZE(imx363->exposure_ctrls),
			  imx363->exposure_ctrls);

	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret)
		goto error;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx363_ctrl_ops,
					      &props);
	if (ret)
		goto error;

	imx363->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	mutex_destroy(&imx363->mutex);

	return ret;
}

static void imx363_free_controls(struct imx363 *imx363)
{
	v4l2_ctrl_handler_free(imx363->sd.ctrl_handler);
	mutex_destroy(&imx363->mutex);
}

static int imx363_get_regulators(struct imx363 *imx363,
				 struct i2c_client *client)
{
	unsigned int i;

	for (i = 0; i < IMX363_NUM_SUPPLIES; i++)
		imx363->supplies[i].supply = imx363_supply_name[i];

	return devm_regulator_bulk_get(&client->dev,
				    IMX363_NUM_SUPPLIES, imx363->supplies);
}

static int imx363_probe(struct i2c_client *client)
{
	struct imx363 *imx363;
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint ep = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	int ret;
	u32 val = 0;

	imx363 = devm_kzalloc(&client->dev, sizeof(*imx363), GFP_KERNEL);
	if (!imx363)
		return -ENOMEM;

	imx363->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx363->regmap)) {
		ret = PTR_ERR(imx363->regmap);
		dev_err(&client->dev, "failed to initialize CCI: %d\n", ret);
		return ret;
	}

	ret = imx363_get_regulators(imx363, client);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to get regulators\n");

	imx363->clk = devm_clk_get_optional(&client->dev, NULL);
	if (IS_ERR(imx363->clk))
		return dev_err_probe(&client->dev, PTR_ERR(imx363->clk),
				     "error getting clock\n");

	device_property_read_u32(&client->dev, "clock-frequency", &val);
	ret = clk_set_rate(imx363->clk, val);
	if (ret)
		return dev_err_probe(&client->dev, ret,
						"failed to set clock rate\n");

	switch (val) {
	case 24000000:
		imx363->link_freq_configs = link_freq_configs_24;
		imx363->link_freq_menu_items = link_freq_menu_items_24;
		break;
	default:
		dev_err(&client->dev, "input clock frequency of %u not supported\n",
			val);
		return -EINVAL;
	}

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(&client->dev), NULL);
	if (!endpoint) {
		dev_err(&client->dev, "Endpoint node not found\n");
		return -EINVAL;
	}

	ret = v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret) {
		dev_err(&client->dev, "Parsing endpoint node failed\n");
		return ret;
	}

	ret = v4l2_link_freq_to_bitmap(&client->dev,
				       ep.link_frequencies,
				       ep.nr_of_link_frequencies,
				       imx363->link_freq_menu_items,
				       ARRAY_SIZE(link_freq_menu_items_24),
				       &imx363->link_freq_bitmap);
	if (ret) {
		dev_err(&client->dev, "Link frequency not supported\n");
		goto error_endpoint_free;
	}

	/* Both supported mode tables program a four-lane CSI-2 output. */
	if (ep.bus.mipi_csi2.num_data_lanes != 4) {
		dev_err(&client->dev, "Only four CSI-2 data lanes are supported\n");
		ret = -EINVAL;
		goto error_endpoint_free;
	}

	imx363->csi2_flags = ep.bus.mipi_csi2.flags;

	/* Request the reset line asserted (sensor held in reset). */
	imx363->reset_gpio = devm_gpiod_get_optional(&client->dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx363->reset_gpio)) {
		ret = PTR_ERR(imx363->reset_gpio);
		goto error_endpoint_free;
	}

	/* Initialize subdev */
	v4l2_i2c_subdev_init(&imx363->sd, client, &imx363_subdev_ops);

	/* Will be powered off via pm_runtime_idle */
	ret = imx363_power_on(&client->dev);
	if (ret)
		goto error_endpoint_free;

	/* Check module identity */
	ret = imx363_identify_module(imx363);
	if (ret)
		goto error_identify;

	/* Set default mode to max resolution */
	imx363->cur_mode = &supported_modes[0];

	ret = imx363_init_controls(imx363);
	if (ret)
		goto error_identify;

	/* Initialize subdev */
	imx363->sd.internal_ops = &imx363_internal_ops;
	imx363->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx363->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	/* Initialize source pad */
	imx363->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx363->sd.entity, 1, &imx363->pad);
	if (ret)
		goto error_handler_free;

	/*
	 * Enable runtime PM before registering the subdev: once it is
	 * registered a bound consumer may power the sensor immediately, so
	 * runtime PM must already be active (the device was powered on
	 * manually above).
	 */
	pm_runtime_set_active(&client->dev);
	pm_runtime_enable(&client->dev);

	ret = v4l2_async_register_subdev_sensor(&imx363->sd);
	if (ret < 0)
		goto error_media_entity_runtime_pm;

	pm_runtime_idle(&client->dev);
	v4l2_fwnode_endpoint_free(&ep);

	return 0;

error_media_entity_runtime_pm:
	pm_runtime_disable(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	media_entity_cleanup(&imx363->sd.entity);

error_handler_free:
	imx363_free_controls(imx363);

error_identify:
	imx363_power_off(&client->dev);

error_endpoint_free:
	v4l2_fwnode_endpoint_free(&ep);

	return ret;
}

static void imx363_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx363 *imx363 = to_imx363(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	imx363_free_controls(imx363);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx363_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops imx363_pm_ops = {
	SET_RUNTIME_PM_OPS(imx363_power_off, imx363_power_on, NULL)
};

static const struct of_device_id imx363_dt_ids[] = {
	{ .compatible = "sony,imx363"},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx363_dt_ids);

static struct i2c_driver imx363_i2c_driver = {
	.driver = {
		.name = "imx363",
		.pm = &imx363_pm_ops,
		.of_match_table	= imx363_dt_ids,
	},
	.probe = imx363_probe,
	.remove = imx363_remove,
};

module_i2c_driver(imx363_i2c_driver);

MODULE_AUTHOR("Joel Selvaraj <joelselvaraj.oss@gmail.com>");
MODULE_AUTHOR("Yeh, Andy <andy.yeh@intel.com>");
MODULE_AUTHOR("Chiang, Alan");
MODULE_AUTHOR("Chen, Jason");
MODULE_DESCRIPTION("Sony IMX363 sensor driver");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_VIDEO_IMX363_KUNIT_TEST)
#include "imx363-test.c"
#endif
