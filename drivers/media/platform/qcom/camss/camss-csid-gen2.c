// SPDX-License-Identifier: GPL-2.0
/*
 * camss-csid-4-7.c
 *
 * Qualcomm MSM Camera Subsystem - CSID (CSI Decoder) Module
 *
 * Copyright (C) 2020 Linaro Ltd.
 */
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/of.h>

#include <kunit/static_stub.h>

#include "camss-csid.h"
#include "camss-csid-gen2.h"
#include "camss.h"

/* The CSID 2 IP-block is different from the others,
 * and is of a bare-bones Lite version, with no PIX
 * interface support. As a result of that it has an
 * alternate register layout.
 */

#define CSID_RST_STROBES	0x10
#define		RST_STROBES	0

#define CSID_CSI2_RX_IRQ_STATUS	0x20
#define	CSID_CSI2_RX_IRQ_MASK	0x24
#define CSID_CSI2_RX_IRQ_CLEAR	0x28

#define CSID_CSI2_RDIN_IRQ_STATUS(rdi)		((csid_is_lite(csid) ? 0x30 : 0x40) \
						 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_MASK(rdi)		((csid_is_lite(csid) ? 0x34 : 0x44) \
						 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_CLEAR(rdi)		((csid_is_lite(csid) ? 0x38 : 0x48) \
						 + 0x10 * (rdi))
#define CSID_CSI2_RDIN_IRQ_SET(rdi)		((csid_is_lite(csid) ? 0x3C : 0x4C) \
						 + 0x10 * (rdi))

/* Full CSID 170 pixel path (IPP); CSID lite has no pixel path */
#define CSID_IPP_IRQ_STATUS			0x30
#define CSID_IPP_IRQ_CLEAR			0x38
#define CSID_IPP_CFG0				0x200
#define		IPP_CFG0_PIX_STORE_EN		7
#define CSID_IPP_CFG1				0x204
#define CSID_IPP_CTRL				0x208
#define CSID_IPP_FRM_DROP_PATTERN		0x20c
#define CSID_IPP_FRM_DROP_PERIOD		0x210
#define CSID_IPP_IRQ_SUBSAMPLE_PATTERN		0x214
#define CSID_IPP_IRQ_SUBSAMPLE_PERIOD		0x218
#define CSID_IPP_HCROP				0x21c
#define CSID_IPP_VCROP				0x220
#define		IPP_CROP_LAST				16
#define CSID_IPP_PIX_DROP_PATTERN		0x224
#define CSID_IPP_PIX_DROP_PERIOD		0x228
#define CSID_IPP_LINE_DROP_PATTERN		0x22c
#define CSID_IPP_LINE_DROP_PERIOD		0x230
#define CSID_IPP_STATUS				0x254

/* Source port feeding the VFE PIX line; it is not an RDI on the full CSID */
#define CSID_IPP_PORT				3

#define CSID_TOP_IRQ_STATUS	0x70
#define		TOP_IRQ_STATUS_RESET_DONE 0
#define CSID_TOP_IRQ_MASK	0x74
#define CSID_TOP_IRQ_CLEAR	0x78
#define CSID_TOP_IRQ_SET	0x7C
#define CSID_IRQ_CMD		0x80
#define		IRQ_CMD_CLEAR	0
#define		IRQ_CMD_SET	4

#define CSID_CSI2_RX_CFG0	0x100
#define		CSI2_RX_CFG0_NUM_ACTIVE_LANES	0
#define		CSI2_RX_CFG0_DL0_INPUT_SEL	4
#define		CSI2_RX_CFG0_DL1_INPUT_SEL	8
#define		CSI2_RX_CFG0_DL2_INPUT_SEL	12
#define		CSI2_RX_CFG0_DL3_INPUT_SEL	16
#define		CSI2_RX_CFG0_PHY_NUM_SEL	20
#define		CSI2_RX_CFG0_PHY_TYPE_SEL	24

#define CSID_CSI2_RX_CFG1	0x104
#define		CSI2_RX_CFG1_PACKET_ECC_CORRECTION_EN		0
#define		CSI2_RX_CFG1_DE_SCRAMBLE_EN			1
#define		CSI2_RX_CFG1_VC_MODE				2
#define		CSI2_RX_CFG1_COMPLETE_STREAM_EN			4
#define		CSI2_RX_CFG1_COMPLETE_STREAM_FRAME_TIMING	5
#define		CSI2_RX_CFG1_MISR_EN				6
#define		CSI2_RX_CFG1_CGC_MODE				7
#define			CGC_MODE_DYNAMIC_GATING		0
#define			CGC_MODE_ALWAYS_ON		1

#define CSID_RDI_CFG0(rdi)			((csid_is_lite(csid) ? 0x200 : 0x300) \
						 + 0x100 * (rdi))
#define		RDI_CFG0_BYTE_CNTR_EN		0
#define		RDI_CFG0_FORMAT_MEASURE_EN	1
#define		RDI_CFG0_TIMESTAMP_EN		2
#define		RDI_CFG0_DROP_H_EN		3
#define		RDI_CFG0_DROP_V_EN		4
#define		RDI_CFG0_CROP_H_EN		5
#define		RDI_CFG0_CROP_V_EN		6
#define		RDI_CFG0_MISR_EN		7
#define		RDI_CFG0_CGC_MODE		8
#define			CGC_MODE_DYNAMIC	0
#define			CGC_MODE_ALWAYS_ON	1
#define		RDI_CFG0_PLAIN_ALIGNMENT	9
#define			PLAIN_ALIGNMENT_LSB	0
#define			PLAIN_ALIGNMENT_MSB	1
#define		RDI_CFG0_PLAIN_FORMAT		10
#define		RDI_CFG0_DECODE_FORMAT		12
#define		RDI_CFG0_DATA_TYPE		16
#define		RDI_CFG0_VIRTUAL_CHANNEL	22
#define		RDI_CFG0_DT_ID			27
#define		RDI_CFG0_EARLY_EOF_EN		29
#define		RDI_CFG0_PACKING_FORMAT		30
#define		RDI_CFG0_ENABLE			31

#define CSID_RDI_CFG1(rdi)			((csid_is_lite(csid) ? 0x204 : 0x304)\
						+ 0x100 * (rdi))
#define		RDI_CFG1_TIMESTAMP_STB_SEL	0

#define CSID_RDI_CTRL(rdi)			((csid_is_lite(csid) ? 0x208 : 0x308)\
						+ 0x100 * (rdi))
#define		RDI_CTRL_HALT_CMD		0
#define			HALT_CMD_HALT_AT_FRAME_BOUNDARY		0
#define			HALT_CMD_RESUME_AT_FRAME_BOUNDARY	1
#define			HALT_CMD_HALT_IMMEDIATELY		2
#define		RDI_CTRL_HALT_MODE		2
#define			HALT_MODE_MASTER			2
#define			HALT_MODE_SLAVE				3
#define		RDI_CTRL_HALT_MASTER_SEL	4

#define CSID_RDI_FRM_DROP_PATTERN(rdi)			((csid_is_lite(csid) ? 0x20C : 0x30C)\
							+ 0x100 * (rdi))
#define CSID_RDI_FRM_DROP_PERIOD(rdi)			((csid_is_lite(csid) ? 0x210 : 0x310)\
							+ 0x100 * (rdi))
#define CSID_RDI_IRQ_SUBSAMPLE_PATTERN(rdi)		((csid_is_lite(csid) ? 0x214 : 0x314)\
							+ 0x100 * (rdi))
#define CSID_RDI_IRQ_SUBSAMPLE_PERIOD(rdi)		((csid_is_lite(csid) ? 0x218 : 0x318)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_PIX_DROP_PATTERN(rdi)		((csid_is_lite(csid) ? 0x224 : 0x324)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_PIX_DROP_PERIOD(rdi)		((csid_is_lite(csid) ? 0x228 : 0x328)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_LINE_DROP_PATTERN(rdi)		((csid_is_lite(csid) ? 0x22C : 0x32C)\
							+ 0x100 * (rdi))
#define CSID_RDI_RPP_LINE_DROP_PERIOD(rdi)		((csid_is_lite(csid) ? 0x230 : 0x330)\
							+ 0x100 * (rdi))

/* Full CSID 170 (cam_ife_csid170.h); lite: 0x250 */
#define CSID_RDI_STATUS(rdi)				((csid_is_lite(csid) ? 0x250 : 0x350)\
							+ 0x100 * (rdi))
#define		RDI_STATUS_HALTED		BIT(0)
/* Poll period and limit of the stock driver, 100 ms */
#define		RDI_HALT_POLL_US		1000
#define		RDI_HALT_TIMEOUT_US		100000

#define CSID_TPG_CTRL		0x600
#define		TPG_CTRL_TEST_EN		0
#define		TPG_CTRL_FS_PKT_EN		1
#define		TPG_CTRL_FE_PKT_EN		2
#define		TPG_CTRL_NUM_ACTIVE_LANES	4
#define		TPG_CTRL_CYCLES_BETWEEN_PKTS	8
#define		TPG_CTRL_NUM_TRAIL_BYTES	20

#define CSID_TPG_VC_CFG0	0x604
#define		TPG_VC_CFG0_VC_NUM			0
#define		TPG_VC_CFG0_NUM_ACTIVE_SLOTS		8
#define			NUM_ACTIVE_SLOTS_0_ENABLED	0
#define			NUM_ACTIVE_SLOTS_0_1_ENABLED	1
#define			NUM_ACTIVE_SLOTS_0_1_2_ENABLED	2
#define			NUM_ACTIVE_SLOTS_0_1_3_ENABLED	3
#define		TPG_VC_CFG0_LINE_INTERLEAVING_MODE	10
#define			INTELEAVING_MODE_INTERLEAVED	0
#define			INTELEAVING_MODE_ONE_SHOT	1
#define		TPG_VC_CFG0_NUM_FRAMES			16

#define CSID_TPG_VC_CFG1	0x608
#define		TPG_VC_CFG1_H_BLANKING_COUNT		0
#define		TPG_VC_CFG1_V_BLANKING_COUNT		12
#define		TPG_VC_CFG1_V_BLANK_FRAME_WIDTH_SEL	24

#define CSID_TPG_LFSR_SEED	0x60C

#define CSID_TPG_DT_n_CFG_0(n)	(0x610 + (n) * 0xC)
#define		TPG_DT_n_CFG_0_FRAME_HEIGHT	0
#define		TPG_DT_n_CFG_0_FRAME_WIDTH	16

#define CSID_TPG_DT_n_CFG_1(n)	(0x614 + (n) * 0xC)
#define		TPG_DT_n_CFG_1_DATA_TYPE	0
#define		TPG_DT_n_CFG_1_ECC_XOR_MASK	8
#define		TPG_DT_n_CFG_1_CRC_XOR_MASK	16

#define CSID_TPG_DT_n_CFG_2(n)	(0x618 + (n) * 0xC)
#define		TPG_DT_n_CFG_2_PAYLOAD_MODE		0
#define		TPG_DT_n_CFG_2_USER_SPECIFIED_PAYLOAD	4
#define		TPG_DT_n_CFG_2_ENCODE_FORMAT		16

#define CSID_TPG_COLOR_BARS_CFG	0x640
#define		TPG_COLOR_BARS_CFG_UNICOLOR_BAR_EN	0
#define		TPG_COLOR_BARS_CFG_UNICOLOR_BAR_SEL	4
#define		TPG_COLOR_BARS_CFG_SPLIT_EN		5
#define		TPG_COLOR_BARS_CFG_ROTATE_PERIOD	8

#define CSID_TPG_COLOR_BOX_CFG	0x644
#define		TPG_COLOR_BOX_CFG_MODE		0
#define		TPG_COLOR_BOX_PATTERN_SEL	2

static void __csid_configure_rx(struct csid_device *csid,
				struct csid_phy_config *phy, int vc)
{
	u8 lane_cnt = phy->lane_cnt;
	int val;

	if (!lane_cnt)
		lane_cnt = 4;

	val = (lane_cnt - 1) << CSI2_RX_CFG0_NUM_ACTIVE_LANES;
	val |= phy->lane_assign << CSI2_RX_CFG0_DL0_INPUT_SEL;
	val |= phy->csiphy_id << CSI2_RX_CFG0_PHY_NUM_SEL;
	val |= phy->phy_sel << CSI2_RX_CFG0_PHY_TYPE_SEL;
	writel_relaxed(val, csid->base + CSID_CSI2_RX_CFG0);

	val = 1 << CSI2_RX_CFG1_PACKET_ECC_CORRECTION_EN;
	if (vc > 3)
		val |= 1 << CSI2_RX_CFG1_VC_MODE;
	val |= 1 << CSI2_RX_CFG1_MISR_EN;
	writel_relaxed(val, csid->base + CSID_CSI2_RX_CFG1);
}

static bool csid_port_is_ipp(struct csid_device *csid, u8 port)
{
	return port == CSID_IPP_PORT && csid->res->has_ipp &&
	       camss_titan170_pix;
}

static void __csid_ctrl_rdi(struct csid_device *csid, int enable, u8 rdi)
{
	int val;

	if (enable)
		val = HALT_CMD_RESUME_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	else
		val = HALT_CMD_HALT_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	writel_relaxed(val, csid->base + CSID_RDI_CTRL(rdi));
}

static void __csid_configure_testgen(struct csid_device *csid, u8 enable, u8 port, u8 vc)
{
	struct csid_testgen_config *tg = &csid->testgen;
	struct v4l2_mbus_framefmt *input_format = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + port];
	const struct csid_format_info *format = csid_get_fmt_entry(csid->res->formats->formats,
								   csid->res->formats->nformats,
								   input_format->code);
	u8 lane_cnt = csid->phy.lane_cnt;
	u32 val;

	if (!lane_cnt)
		lane_cnt = 4;

	/* configure one DT, infinite frames */
	val = vc << TPG_VC_CFG0_VC_NUM;
	val |= INTELEAVING_MODE_ONE_SHOT << TPG_VC_CFG0_LINE_INTERLEAVING_MODE;
	val |= 0 << TPG_VC_CFG0_NUM_FRAMES;
	writel_relaxed(val, csid->base + CSID_TPG_VC_CFG0);

	val = 0x740 << TPG_VC_CFG1_H_BLANKING_COUNT;
	val |= 0x3ff << TPG_VC_CFG1_V_BLANKING_COUNT;
	writel_relaxed(val, csid->base + CSID_TPG_VC_CFG1);

	writel_relaxed(0x12345678, csid->base + CSID_TPG_LFSR_SEED);

	val = (input_format->height & 0x1fff) << TPG_DT_n_CFG_0_FRAME_HEIGHT;
	val |= (input_format->width & 0x1fff) << TPG_DT_n_CFG_0_FRAME_WIDTH;
	writel_relaxed(val, csid->base + CSID_TPG_DT_n_CFG_0(0));

	val = format->data_type << TPG_DT_n_CFG_1_DATA_TYPE;
	writel_relaxed(val, csid->base + CSID_TPG_DT_n_CFG_1(0));

	val = (tg->mode - 1) << TPG_DT_n_CFG_2_PAYLOAD_MODE;
	val |= 0xBE << TPG_DT_n_CFG_2_USER_SPECIFIED_PAYLOAD;
	val |= format->decode_format << TPG_DT_n_CFG_2_ENCODE_FORMAT;
	writel_relaxed(val, csid->base + CSID_TPG_DT_n_CFG_2(0));

	writel_relaxed(0, csid->base + CSID_TPG_COLOR_BARS_CFG);

	writel_relaxed(0, csid->base + CSID_TPG_COLOR_BOX_CFG);

	val = enable << TPG_CTRL_TEST_EN;
	val |= 1 << TPG_CTRL_FS_PKT_EN;
	val |= 1 << TPG_CTRL_FE_PKT_EN;
	val |= (lane_cnt - 1) << TPG_CTRL_NUM_ACTIVE_LANES;
	val |= 0x64 << TPG_CTRL_CYCLES_BETWEEN_PKTS;
	val |= 0xA << TPG_CTRL_NUM_TRAIL_BYTES;
	writel_relaxed(val, csid->base + CSID_TPG_CTRL);
}

static void __csid_configure_rdi_stream(struct csid_device *csid, u8 enable, u8 port, u8 vc)
{
	/* Source pads matching RDI channels on hardware. Pad 1 -> RDI0, Pad 2 -> RDI1, etc. */
	struct v4l2_mbus_framefmt *input_format = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + port];
	const struct csid_format_info *format = csid_get_fmt_entry(csid->res->formats->formats,
								   csid->res->formats->nformats,
								   input_format->code);
	u32 val;

	/*
	 * DT_ID is a two bit bitfield that is concatenated with
	 * the four least significant bits of the five bit VC
	 * bitfield to generate an internal CID value.
	 *
	 * CSID_RDI_CFG0(port)
	 * DT_ID : 28:27
	 * VC    : 26:22
	 * DT    : 21:16
	 *
	 * CID   : VC 3:0 << 2 | DT_ID 1:0
	 */
	u8 dt_id = port & 0x03;

	val = 1 << RDI_CFG0_BYTE_CNTR_EN;
	val |= 1 << RDI_CFG0_FORMAT_MEASURE_EN;
	val |= 1 << RDI_CFG0_TIMESTAMP_EN;
	/* note: for non-RDI path, this should be format->decode_format */
	val |= DECODE_FORMAT_PAYLOAD_ONLY << RDI_CFG0_DECODE_FORMAT;
	val |= format->data_type << RDI_CFG0_DATA_TYPE;
	val |= vc << RDI_CFG0_VIRTUAL_CHANNEL;
	val |= dt_id << RDI_CFG0_DT_ID;
	writel_relaxed(val, csid->base + CSID_RDI_CFG0(port));

	/* CSID_TIMESTAMP_STB_POST_IRQ */
	val = 2 << RDI_CFG1_TIMESTAMP_STB_SEL;
	writel_relaxed(val, csid->base + CSID_RDI_CFG1(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_FRM_DROP_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_FRM_DROP_PATTERN(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_IRQ_SUBSAMPLE_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_IRQ_SUBSAMPLE_PATTERN(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_PIX_DROP_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_PIX_DROP_PATTERN(port));

	val = 1;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_LINE_DROP_PERIOD(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_RPP_LINE_DROP_PATTERN(port));

	val = 0;
	writel_relaxed(val, csid->base + CSID_RDI_CTRL(port));

	val = readl_relaxed(csid->base + CSID_RDI_CFG0(port));
	val |=  enable << RDI_CFG0_ENABLE;
	writel_relaxed(val, csid->base + CSID_RDI_CFG0(port));
}

/*
 * The IPP decodes the CSI-2 payload into pixels for the VFE PIX pipeline,
 * unlike the RDIs, which forward payload bytes. Sequence after the stock
 * Titan 170 driver (cam_ife_csid_init_config_pxl_path()): no drop, and a crop
 * only if @csid makes half of the picture. @src is the CSID the sensor is
 * linked to.
 */
static void __csid_configure_ipp_stream(struct csid_device *csid,
					struct csid_device *src, u8 enable, u8 vc)
{
	struct v4l2_mbus_framefmt *input_format =
		&src->fmt[MSM_CSID_PAD_FIRST_SRC + CSID_IPP_PORT];
	const struct vfe_half *half = &csid->half;
	const struct csid_format_info *format = csid_get_fmt_entry(csid->res->formats->formats,
								   csid->res->formats->nformats,
								   input_format->code);
	u32 val;

	if (!enable)
		return;

	val = 1 << RDI_CFG0_BYTE_CNTR_EN;
	val |= 1 << RDI_CFG0_FORMAT_MEASURE_EN;
	val |= 1 << IPP_CFG0_PIX_STORE_EN;
	val |= format->decode_format << RDI_CFG0_DECODE_FORMAT;
	val |= format->data_type << RDI_CFG0_DATA_TYPE;
	val |= vc << RDI_CFG0_VIRTUAL_CHANNEL;
	val |= (CSID_IPP_PORT & 0x03) << RDI_CFG0_DT_ID;
	if (half->side != VFE_WHOLE)
		val |= 1 << RDI_CFG0_CROP_H_EN | 1 << RDI_CFG0_CROP_V_EN;
	writel_relaxed(val, csid->base + CSID_IPP_CFG0);

	/* CSID_TIMESTAMP_STB_POST_IRQ */
	writel_relaxed(2 << RDI_CFG1_TIMESTAMP_STB_SEL, csid->base + CSID_IPP_CFG1);

	if (half->side != VFE_WHOLE) {
		writel_relaxed(vfe_half_last(half, input_format->width) << IPP_CROP_LAST |
			       vfe_half_first(half), csid->base + CSID_IPP_HCROP);
		writel_relaxed((input_format->height - 1) << IPP_CROP_LAST,
			       csid->base + CSID_IPP_VCROP);
		val |= 1 << RDI_CFG0_EARLY_EOF_EN;
	}

	writel_relaxed(1, csid->base + CSID_IPP_FRM_DROP_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_FRM_DROP_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_IRQ_SUBSAMPLE_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_IRQ_SUBSAMPLE_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_PIX_DROP_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_PIX_DROP_PATTERN);
	writel_relaxed(1, csid->base + CSID_IPP_LINE_DROP_PERIOD);
	writel_relaxed(0, csid->base + CSID_IPP_LINE_DROP_PATTERN);
	writel_relaxed(0, csid->base + CSID_IPP_CTRL);

	writel_relaxed(val | 1 << RDI_CFG0_ENABLE, csid->base + CSID_IPP_CFG0);
}

static void __csid_ctrl_ipp(struct csid_device *csid, int enable)
{
	struct csid_device *twin = csid->twin;
	u32 val;

	KUNIT_STATIC_STUB_REDIRECT(__csid_ctrl_ipp, csid, enable);

	if (enable)
		val = HALT_CMD_RESUME_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	else
		val = HALT_CMD_HALT_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	if (twin)
		val |= HALT_MODE_MASTER << RDI_CTRL_HALT_MODE;
	writel_relaxed(val, csid->base + CSID_IPP_CTRL);

	/* The twin has halted with this one before it loses its clocks. */
	if (twin && !enable &&
	    readl_poll_timeout(twin->base + CSID_IPP_STATUS, val,
			       val & RDI_STATUS_HALTED,
			       RDI_HALT_POLL_US, RDI_HALT_TIMEOUT_US))
		dev_warn(csid->camss->dev, "CSID%u IPP did not halt\n", twin->id);
}

/*
 * The right half of @csid's picture. It starts and halts when @csid does, so
 * it is set up first, as in the stock driver, and never gets a command.
 */
static void __csid_configure_ipp_twin(struct csid_device *twin,
				      struct csid_device *csid)
{
	__csid_configure_ipp_stream(twin, csid, 1, 0);
	__csid_configure_rx(twin, &csid->phy, 0);
	writel_relaxed(HALT_MODE_SLAVE << RDI_CTRL_HALT_MODE |
		       csid->id << RDI_CTRL_HALT_MASTER_SEL,
		       twin->base + CSID_IPP_CTRL);
}

/*
 * csid_companion_stream - One RDI port beside a streaming PIX
 *
 * The stop is stock's: halt at the frame boundary and wait for it, so that
 * the VFE line behind the port has no transfer left when it is stopped and
 * its buffers go back. A frame longer than the wait is cut.
 */
static void csid_companion_stream(struct csid_device *csid, u8 port, bool on)
{
	void __iomem *status = csid->base + CSID_RDI_STATUS(port);
	u32 cfg, val;
	int vc;

	if (on) {
		vc = msm_csid_port_vc(csid, port);
		if (vc < 0)
			return;	/* see csid_configure_stream() */
		__csid_configure_rdi_stream(csid, 1, port, vc);
		__csid_ctrl_rdi(csid, 1, port);
		return;
	}

	cfg = readl_relaxed(csid->base + CSID_RDI_CFG0(port));
	if (!(cfg & BIT(RDI_CFG0_ENABLE)))
		return;

	__csid_ctrl_rdi(csid, 0, port);
	if (readl_poll_timeout(status, val, val & RDI_STATUS_HALTED,
			       RDI_HALT_POLL_US, RDI_HALT_TIMEOUT_US)) {
		writel(HALT_CMD_HALT_IMMEDIATELY << RDI_CTRL_HALT_CMD,
		       csid->base + CSID_RDI_CTRL(port));
		if (readl_poll_timeout(status, val, val & RDI_STATUS_HALTED,
				       RDI_HALT_POLL_US, RDI_HALT_TIMEOUT_US))
			dev_warn(csid->camss->dev, "CSID%u RDI%u did not halt\n",
				 csid->id, port);
	}
	writel(cfg & ~BIT(RDI_CFG0_ENABLE), csid->base + CSID_RDI_CFG0(port));
}

static void csid_configure_stream(struct csid_device *csid, u8 enable)
{
	struct csid_testgen_config *tg = &csid->testgen;
	u8 i;
	int vc;

	/* Loop through all enabled ports and configure a stream for each */
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			/*
			 * A companion still armed when PIX stops will get no
			 * later stop callback. Drain it before clearing ENABLE.
			 * Standalone ports only request the halt here.
			 */
			if (!enable && camss_csid_halt_first) {
				if (csid_port_is_ipp(csid, i))
					__csid_ctrl_ipp(csid, 0);
				else if (csid->companions & BIT(i))
					csid_companion_stream(csid, i, false);
				else
					__csid_ctrl_rdi(csid, 0, i);
				continue;
			}

			if (tg->enabled)
				__csid_configure_testgen(csid, enable, i, 0);

			if (csid_port_is_ipp(csid, i)) {
				if (csid->twin && enable)
					__csid_configure_ipp_twin(csid->twin, csid);
				__csid_configure_ipp_stream(csid, csid, enable, 0);
				__csid_configure_rx(csid, &csid->phy, 0);
				__csid_ctrl_ipp(csid, enable);
				continue;
			}

			vc = tg->enabled ? 0 : msm_csid_port_vc(csid, i);
			/*
			 * Beside PIX, a port without a matching stream would
			 * capture the image into a buffer sized for something
			 * else, and one whose video node does not stream has
			 * no buffer at all: leave them off.
			 */
			if (enable && (vc < 0 || !(csid->companions & BIT(i))) &&
			    msm_csid_pad_is_companion(&csid->pads[MSM_CSID_PAD_FIRST_SRC + i]))
				continue;
			if (vc < 0)
				vc = 0;

			__csid_configure_rdi_stream(csid, enable, i, vc);
			__csid_configure_rx(csid, &csid->phy, 0);
			__csid_ctrl_rdi(csid, enable, i);
		}
}

static int csid_configure_testgen_pattern(struct csid_device *csid, s32 val)
{
	if (val > 0 && val <= csid->testgen.nmodes)
		csid->testgen.mode = val;

	return 0;
}

/*
 * csid_isr - CSID module interrupt service routine
 * @irq: Interrupt line
 * @dev: CSID device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t csid_isr(int irq, void *dev)
{
	struct csid_device *csid = dev;
	u32 val;
	u8 reset_done;
	int i;

	val = readl_relaxed(csid->base + CSID_TOP_IRQ_STATUS);
	writel_relaxed(val, csid->base + CSID_TOP_IRQ_CLEAR);
	reset_done = val & BIT(TOP_IRQ_STATUS_RESET_DONE);

	val = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_STATUS);
	writel_relaxed(val, csid->base + CSID_CSI2_RX_IRQ_CLEAR);

	/* Read and clear IRQ status for each enabled RDI channel */
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			if (csid_port_is_ipp(csid, i)) {
				val = readl_relaxed(csid->base + CSID_IPP_IRQ_STATUS);
				writel_relaxed(val, csid->base + CSID_IPP_IRQ_CLEAR);
				continue;
			}
			val = readl_relaxed(csid->base + CSID_CSI2_RDIN_IRQ_STATUS(i));
			writel_relaxed(val, csid->base + CSID_CSI2_RDIN_IRQ_CLEAR(i));
		}

	val = 1 << IRQ_CMD_CLEAR;
	writel_relaxed(val, csid->base + CSID_IRQ_CMD);

	if (reset_done)
		complete(&csid->reset_complete);

	return IRQ_HANDLED;
}

/*
 * csid_reset - Trigger reset on CSID module and wait to complete
 * @csid: CSID device
 *
 * Return 0 on success or a negative error code otherwise
 */
static int csid_reset(struct csid_device *csid)
{
	unsigned long time;
	u32 val;

	reinit_completion(&csid->reset_complete);

	writel_relaxed(1, csid->base + CSID_TOP_IRQ_CLEAR);
	writel_relaxed(1, csid->base + CSID_IRQ_CMD);
	writel_relaxed(1, csid->base + CSID_TOP_IRQ_MASK);
	writel_relaxed(1, csid->base + CSID_IRQ_CMD);

	/* preserve registers */
	val = 0x1e << RST_STROBES;
	writel_relaxed(val, csid->base + CSID_RST_STROBES);

	time = wait_for_completion_timeout(&csid->reset_complete,
					   msecs_to_jiffies(CSID_RESET_TIMEOUT_MS));
	if (!time) {
		dev_err(csid->camss->dev, "CSID reset timeout\n");
		return -EIO;
	}

	return 0;
}

static void csid_subdev_init(struct csid_device *csid)
{
	csid->testgen.modes = csid_testgen_modes;
	csid->testgen.nmodes = CSID_PAYLOAD_MODE_NUM_SUPPORTED_GEN2;
}

const struct csid_hw_ops csid_ops_gen2 = {
	.configure_stream = csid_configure_stream,
	.companion_stream = csid_companion_stream,
	.configure_testgen_pattern = csid_configure_testgen_pattern,
	.hw_version = csid_hw_version,
	.isr = csid_isr,
	.reset = csid_reset,
	.src_pad_code = csid_src_pad_code,
	.subdev_init = csid_subdev_init,
};

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_IFE_KUNIT_TEST)
#include "camss-csid-gen2-test.c"
#endif
