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
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/moduleparam.h>
#include <linux/of.h>

#include "camss-csid.h"
#include "camss-csid-gen2.h"
#include "camss.h"

#define CREATE_TRACE_POINTS
#include "camss-csid-gen2-trace.h"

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
#define CSID_IPP_PIX_DROP_PATTERN		0x224
#define CSID_IPP_PIX_DROP_PERIOD		0x228
#define CSID_IPP_LINE_DROP_PATTERN		0x22c
#define CSID_IPP_LINE_DROP_PERIOD		0x230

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

/* Full Titan 170 receiver diagnostics; not the Lite register layout. */
#define CSID_CSI2_RX_CAPTURE_CTRL	0x108
#define		RX_CAPTURE_LONG_PKT_EN		0
#define		RX_CAPTURE_SHORT_PKT_EN		1
#define		RX_CAPTURE_LONG_PKT_DT		4
#define		RX_CAPTURE_LONG_PKT_VC		10
#define		RX_CAPTURE_SHORT_PKT_VC		15
#define CSID_CSI2_RX_RST_STROBES	0x110
#define		RX_RST_STROBES_CAPTURE		GENMASK(2, 0)
#define CSID_CSI2_RX_CAPTURED_SHORT_PKT	0x128
#define CSID_CSI2_RX_CAPTURED_SHORT_PKT_ECC	0x12c
#define CSID_CSI2_RX_CAPTURED_LONG_PKT_HDR	0x130
#define CSID_CSI2_RX_CAPTURED_LONG_PKT_ECC	0x134
#define CSID_CSI2_RX_CAPTURED_LONG_PKT_FTR	0x138
#define CSID_CSI2_RX_LANE_MISR(lane)	(0x150 + 4 * (lane))
#define CSID_CSI2_RX_TOTAL_PACKETS	0x160
#define CSID_CSI2_RX_STATS_ECC		0x164
#define CSID_CSI2_RX_TOTAL_CRC_ERRORS	0x168
#define CSID_RDI_MISR(rdi, index)		(0x354 + 0x100 * (rdi) + 4 * (index))
#define CSID_RDI_FORMAT_MEASURE_CFG0(rdi)	(0x370 + 0x100 * (rdi))
#define		FORMAT_MEASURE_PIXEL_LINE_CNT_EN	0x3
#define CSID_RDI_FORMAT_MEASURE_CFG1(rdi)	(0x374 + 0x100 * (rdi))
#define CSID_RDI_FORMAT_MEASURE(rdi, index)	(0x378 + 0x100 * (rdi) + 4 * (index))
#define CSID_RDI_BYTE_COUNTER(rdi, index)	(0x3e0 + 0x100 * (rdi) + 4 * (index))

#define CSID_RX_IRQ_LONG_PKT_CAPTURED	BIT(8)
#define CSID_RX_IRQ_SHORT_PKT_CAPTURED	BIT(9)
/* Lane FIFO overflows, CRC, ECC, stream underflow and unbounded frame */
#define CSID_RX_IRQ_PKT_ERRORS		(GENMASK(20, 15) | BIT(23) | BIT(24))
#define CSID_RX_IRQ_CRC		BIT(19)
#define CSID_RDI_IRQ_INPUT_SOF	BIT(12)
#define CSID_RDI_IRQ_INPUT_EOF	BIT(9)
#define CSID_RDI_TIMESTAMP(index)	(0x390 + 4 * (index))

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
#define		RDI_CTRL_HALT_MODE		2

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
	u8 lane_cnt = csid->phy.lane_cnt;
	int val;

	if (!lane_cnt)
		lane_cnt = 4;

	val = (lane_cnt - 1) << CSI2_RX_CFG0_NUM_ACTIVE_LANES;
	val |= phy->lane_assign << CSI2_RX_CFG0_DL0_INPUT_SEL;
	val |= phy->csiphy_id << CSI2_RX_CFG0_PHY_NUM_SEL;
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

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
#define CSID_IRQ_DIAG_BUDGET_MAX 2048

bool camss_sm7150_irq_diag;
module_param_named(sm7150_irq_diag, camss_sm7150_irq_diag, bool, 0644);
MODULE_PARM_DESC(sm7150_irq_diag,
		 "Observe CRC/SOF/EOF IRQs on the next exclusive SM7150 CSID0 RDI0 stream");

static void csid_irq_diag_trace(struct csid_device *csid, u8 reason,
			       u64 ts, u32 top, u32 rx, u32 rdi)
{
	struct csid_gen2_irq_snapshot s = {
		.timestamp_ns = ts,
		.generation = csid->irq_diag.generation,
		.sof = csid->irq_diag.sof,
		.irqs = csid->irq_diag.irqs,
		.csid = csid->id,
		.reason = reason,
		.exhausted = csid->irq_diag.exhausted,
		.top = top,
		.rx = rx,
		.rdi = rdi,
	};
	unsigned int i;

	if (!trace_camss_csid_irq_enabled())
		return;
	s.top_mask = readl_relaxed(csid->base + CSID_TOP_IRQ_MASK);
	s.rx_mask = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_MASK);
	s.rdi_mask = readl_relaxed(csid->base + CSID_CSI2_RDIN_IRQ_MASK(0));
	s.packets = readl_relaxed(csid->base + CSID_CSI2_RX_TOTAL_PACKETS);
	s.ecc = readl_relaxed(csid->base + CSID_CSI2_RX_STATS_ECC);
	s.crc = readl_relaxed(csid->base + CSID_CSI2_RX_TOTAL_CRC_ERRORS);
	s.cfg0 = readl_relaxed(csid->base + CSID_RDI_CFG0(0));
	s.cfg1 = readl_relaxed(csid->base + CSID_RDI_CFG1(0));
	/* Match the stock high-then-low reads; the array stays in lo/hi order. */
	for (i = 0; i < ARRAY_SIZE(s.timestamps); i += 2) {
		s.timestamps[i + 1] = readl_relaxed(csid->base + CSID_RDI_TIMESTAMP(i + 1));
		s.timestamps[i] = readl_relaxed(csid->base + CSID_RDI_TIMESTAMP(i));
	}
	trace_camss_csid_irq(&s);
}

static void csid_irq_diag_pending(struct csid_device *csid, u8 reason)
{
	u64 ts = ktime_get_ns();
	u32 top, rx, rdi;

	if (!trace_camss_csid_irq_enabled())
		return;
	top = readl_relaxed(csid->base + CSID_TOP_IRQ_STATUS);
	rx = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_STATUS);
	rdi = readl_relaxed(csid->base + CSID_CSI2_RDIN_IRQ_STATUS(0));
	csid_irq_diag_trace(csid, reason, ts, top, rx, rdi);
}

/* Caller owns the disabled IRQ, or is the ISR itself. */
static void csid_irq_diag_restore(struct csid_device *csid)
{
	if (!csid->irq_diag.armed)
		return;
	writel_relaxed(csid->irq_diag.rx_mask,
		       csid->base + CSID_CSI2_RX_IRQ_MASK);
	writel_relaxed(csid->irq_diag.rdi_mask,
		       csid->base + CSID_CSI2_RDIN_IRQ_MASK(0));
	/* Complete mask restoration before releasing IRQ serialization. */
	readl(csid->base + CSID_CSI2_RX_IRQ_MASK);
	csid->irq_diag.armed = false;
}

static void csid_set_stream_irq_diag(struct csid_device *csid, bool enable)
{
	if (enable) {
		if (csid->irq_diag.active || !READ_ONCE(camss_sm7150_irq_diag) ||
		    !trace_camss_csid_irq_enabled() ||
		    csid->camss->res->version != CAMSS_7150 ||
		    csid_is_lite(csid) || csid->id || csid->testgen.enabled ||
		    csid->phy.en_vc != BIT(0))
			return;
	} else if (!csid->irq_diag.active) {
		return;
	}

	/* Start/stop occur while powered; never change masks from the trace hook. */
	disable_irq(csid->irq);
	if (enable) {
		csid->irq_diag.rx_mask = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_MASK);
		csid->irq_diag.rdi_mask = readl_relaxed(csid->base + CSID_CSI2_RDIN_IRQ_MASK(0));
		csid->irq_diag.generation++;
		csid->irq_diag.sof = 0;
		csid->irq_diag.irqs = 0;
		csid->irq_diag.exhausted = false;
		csid->irq_diag.active = true;
		csid_irq_diag_pending(csid, CSID_IRQ_DIAG_START);
		csid->irq_diag.armed = true;
		writel_relaxed(csid->irq_diag.rx_mask | CSID_RX_IRQ_CRC,
			       csid->base + CSID_CSI2_RX_IRQ_MASK);
		writel_relaxed(csid->irq_diag.rdi_mask | CSID_RDI_IRQ_INPUT_SOF |
			       CSID_RDI_IRQ_INPUT_EOF,
			       csid->base + CSID_CSI2_RDIN_IRQ_MASK(0));
		readl(csid->base + CSID_CSI2_RX_IRQ_MASK);
	} else {
		csid_irq_diag_pending(csid, CSID_IRQ_DIAG_STOP);
		csid_irq_diag_restore(csid);
		csid->irq_diag.active = false;
	}
	enable_irq(csid->irq);
}

static void csid_irq_diag_observe(struct csid_device *csid, u64 ts,
				  u32 top, u32 rx, u32 rdi)
{
	if (!csid->irq_diag.active || !csid->irq_diag.armed)
		return;
	csid->irq_diag.irqs++;
	if (rdi & CSID_RDI_IRQ_INPUT_SOF)
		csid->irq_diag.sof++;
	csid_irq_diag_trace(csid, CSID_IRQ_DIAG_IRQ, ts, top, rx, rdi);
	if (csid->irq_diag.irqs == CSID_IRQ_DIAG_BUDGET_MAX) {
		csid->irq_diag.exhausted = true;
		csid_irq_diag_trace(csid, CSID_IRQ_DIAG_BUDGET, ts, top, rx, rdi);
		csid_irq_diag_restore(csid);
	}
}
#endif

static void csid_trace_rx_snapshot(struct csid_device *csid, bool enable)
{
	struct csid_gen2_rx_snapshot s;
	unsigned int i, j;

	if (!trace_camss_csid_rx_snapshot_enabled() ||
	    csid->camss->res->version != CAMSS_7150 || csid_is_lite(csid))
		return;

	memset(&s, 0, sizeof(s));
	s.csid = csid->id;
	s.enable = enable;
	s.ports = csid->phy.en_vc;
	s.rx_status = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_STATUS);
	s.rx_cfg0 = readl_relaxed(csid->base + CSID_CSI2_RX_CFG0);
	s.rx_cfg1 = readl_relaxed(csid->base + CSID_CSI2_RX_CFG1);
	for (i = 0; i < ARRAY_SIZE(s.lane_misr); i++)
		s.lane_misr[i] = readl_relaxed(csid->base + CSID_CSI2_RX_LANE_MISR(i));
	s.packets = readl_relaxed(csid->base + CSID_CSI2_RX_TOTAL_PACKETS);
	s.ecc = readl_relaxed(csid->base + CSID_CSI2_RX_STATS_ECC);
	s.crc = readl_relaxed(csid->base + CSID_CSI2_RX_TOTAL_CRC_ERRORS);

	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++) {
		if (!(s.ports & BIT(i)) || csid_port_is_ipp(csid, i) ||
		    i >= ARRAY_SIZE(s.rdi_cfg0))
			continue;
		s.rdi_mask |= BIT(i);
		s.rdi_cfg0[i] = readl_relaxed(csid->base + CSID_RDI_CFG0(i));
		for (j = 0; j < 4; j++)
			s.rdi_misr[4 * i + j] =
				readl_relaxed(csid->base + CSID_RDI_MISR(i, j));
		for (j = 0; j < 3; j++)
			s.rdi_format[3 * i + j] =
				readl_relaxed(csid->base + CSID_RDI_FORMAT_MEASURE(i, j));
		for (j = 0; j < 2; j++)
			s.rdi_bytes[2 * i + j] =
				readl_relaxed(csid->base + CSID_RDI_BYTE_COUNTER(i, j));
	}
	trace_camss_csid_rx_snapshot(&s);
}

static void csid_pkt_trace(struct csid_device *csid, u8 event, u32 rx)
{
	struct csid_gen2_pkt p = {
		.timestamp_ns = ktime_get_ns(),
		.csid = csid->id,
		.event = event,
		.port = csid->pkt_trace.port,
		.rx_status = rx,
	};

	if (rx & CSID_RX_IRQ_SHORT_PKT_CAPTURED) {
		p.short_pkt = readl_relaxed(csid->base + CSID_CSI2_RX_CAPTURED_SHORT_PKT);
		p.short_ecc = readl_relaxed(csid->base + CSID_CSI2_RX_CAPTURED_SHORT_PKT_ECC);
	}
	if (rx & CSID_RX_IRQ_LONG_PKT_CAPTURED) {
		p.long_hdr = readl_relaxed(csid->base + CSID_CSI2_RX_CAPTURED_LONG_PKT_HDR);
		p.long_ecc = readl_relaxed(csid->base + CSID_CSI2_RX_CAPTURED_LONG_PKT_ECC);
		p.long_ftr = readl_relaxed(csid->base + CSID_CSI2_RX_CAPTURED_LONG_PKT_FTR);
	}
	p.packets = readl_relaxed(csid->base + CSID_CSI2_RX_TOTAL_PACKETS);
	p.ecc = readl_relaxed(csid->base + CSID_CSI2_RX_STATS_ECC);
	p.crc = readl_relaxed(csid->base + CSID_CSI2_RX_TOTAL_CRC_ERRORS);
	p.measure = readl_relaxed(csid->base + CSID_RDI_FORMAT_MEASURE(p.port, 0));
	trace_camss_csid_pkt(&p);

	/*
	 * The capture holds its first packet. Re-arm it for the next one:
	 * toggle the enables and pulse the RX reset strobes that measured as
	 * restarting the short and long packet captures without resetting
	 * the receiver counters.
	 */
	if (event == CSID_PKT_IRQ && rx & CSID_RX_IRQ_SHORT_PKT_CAPTURED) {
		writel_relaxed(0, csid->base + CSID_CSI2_RX_CAPTURE_CTRL);
		writel_relaxed(csid->pkt_trace.capture,
			       csid->base + CSID_CSI2_RX_CAPTURE_CTRL);
		writel_relaxed(RX_RST_STROBES_CAPTURE,
			       csid->base + CSID_CSI2_RX_RST_STROBES);
	}
}

/*
 * While the camss_csid_pkt tracepoint is enabled at stream start, capture
 * every Frame Start/End short packet and a long packet of the first RDI's
 * data type, and trace them with the receiver counters from the short
 * packet and error interrupts, and count the RDI's lines and bytes per
 * frame (format measure). The capture keeps the first matching packet, so
 * each short packet interrupt re-arms it. Register layout as in the Titan
 * 175 CSID (cam_ife_csid175_200.h), hence SM7150 only.
 */
/*
 * The capture of the next Frame Start is re-armed from the Frame End
 * interrupt, and on sunfish the vertical blanking between them is 1.5 ms.
 * A CPU waking from power collapse (SM7150 exit latency 901-1854 us, more
 * for the cluster states) delayed that interrupt by up to 3 ms and the
 * Frame Start was lost, so keep the CPUs out of deep idle while tracing.
 */
#define CSID_PKT_TRACE_CPU_LATENCY_US	30

static void csid_pkt_trace_arm(struct csid_device *csid)
{
	const struct csid_format_info *format;
	struct v4l2_mbus_framefmt *fmt;
	u8 port;
	u32 val;

	if (csid->pkt_trace.armed || !trace_camss_csid_pkt_enabled() ||
	    csid->camss->res->version != CAMSS_7150 || csid_is_lite(csid))
		return;

	for (port = 0; port < MSM_CSID_MAX_SRC_STREAMS; port++)
		if ((csid->phy.en_vc & BIT(port)) && !csid_port_is_ipp(csid, port))
			break;
	if (port == MSM_CSID_MAX_SRC_STREAMS)
		return;
	fmt = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + port];
	format = csid_get_fmt_entry(csid->res->formats->formats,
				    csid->res->formats->nformats, fmt->code);

	/* Expected lines and payload bytes, then the pixel and line counters */
	val = (fmt->height & 0xffff) << 16;
	val |= (fmt->width * format->bpp / 8) & 0xffff;
	writel_relaxed(val, csid->base + CSID_RDI_FORMAT_MEASURE_CFG1(port));
	writel_relaxed(FORMAT_MEASURE_PIXEL_LINE_CNT_EN,
		       csid->base + CSID_RDI_FORMAT_MEASURE_CFG0(port));

	/* Capture the packets this port receives. */
	val = 1 << RX_CAPTURE_LONG_PKT_EN | 1 << RX_CAPTURE_SHORT_PKT_EN;
	val |= (csid->phy.dt[port] ?: format->data_type) << RX_CAPTURE_LONG_PKT_DT;
	val |= csid->phy.vc[port] << RX_CAPTURE_LONG_PKT_VC |
	       csid->phy.vc[port] << RX_CAPTURE_SHORT_PKT_VC;
	writel_relaxed(val, csid->base + CSID_CSI2_RX_CAPTURE_CTRL);

	csid->pkt_trace.capture = val;
	csid->pkt_trace.port = port;
	csid->pkt_trace.rx_mask = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_MASK);
	cpu_latency_qos_add_request(&csid->pkt_trace.qos,
				    CSID_PKT_TRACE_CPU_LATENCY_US);
	csid_pkt_trace(csid, CSID_PKT_START,
		       readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_STATUS));
	WRITE_ONCE(csid->pkt_trace.armed, true);
	writel(csid->pkt_trace.rx_mask | CSID_RX_IRQ_SHORT_PKT_CAPTURED |
	       CSID_RX_IRQ_PKT_ERRORS, csid->base + CSID_CSI2_RX_IRQ_MASK);
}

static void csid_pkt_trace_disarm(struct csid_device *csid)
{
	if (!csid->pkt_trace.armed)
		return;

	/* Keep the ISR from tracing and re-arming the capture from here on. */
	WRITE_ONCE(csid->pkt_trace.armed, false);
	synchronize_irq(csid->irq);

	writel_relaxed(csid->pkt_trace.rx_mask, csid->base + CSID_CSI2_RX_IRQ_MASK);
	writel_relaxed(0, csid->base + CSID_CSI2_RX_CAPTURE_CTRL);
	writel_relaxed(0, csid->base +
		       CSID_RDI_FORMAT_MEASURE_CFG0(csid->pkt_trace.port));
	csid_pkt_trace(csid, CSID_PKT_STOP,
		       readl(csid->base + CSID_CSI2_RX_IRQ_STATUS));
	cpu_latency_qos_remove_request(&csid->pkt_trace.qos);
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

static void __csid_configure_rdi_stream(struct csid_device *csid, bool enable,
					u8 port, u8 vc)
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
	u8 dt = csid->phy.dt[port] ?: format->data_type;

	val = 1 << RDI_CFG0_BYTE_CNTR_EN;
	val |= 1 << RDI_CFG0_FORMAT_MEASURE_EN;
	val |= 1 << RDI_CFG0_TIMESTAMP_EN;
	/* note: for non-RDI path, this should be format->decode_format */
	val |= DECODE_FORMAT_PAYLOAD_ONLY << RDI_CFG0_DECODE_FORMAT;
	val |= dt << RDI_CFG0_DATA_TYPE;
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
	if (enable)
		val |= BIT(RDI_CFG0_ENABLE);
	else
		val &= ~BIT(RDI_CFG0_ENABLE);
	writel_relaxed(val, csid->base + CSID_RDI_CFG0(port));
}

/*
 * The IPP decodes the CSI-2 payload into pixels for the VFE PIX pipeline,
 * unlike the RDIs, which forward payload bytes. Sequence after the stock
 * Titan 170 driver (cam_ife_csid_init_config_pxl_path()): no crop, no drop.
 */
static void __csid_configure_ipp_stream(struct csid_device *csid, u8 enable, u8 vc)
{
	struct v4l2_mbus_framefmt *input_format =
		&csid->fmt[MSM_CSID_PAD_FIRST_SRC + CSID_IPP_PORT];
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
	writel_relaxed(val, csid->base + CSID_IPP_CFG0);

	/* CSID_TIMESTAMP_STB_POST_IRQ */
	writel_relaxed(2 << RDI_CFG1_TIMESTAMP_STB_SEL, csid->base + CSID_IPP_CFG1);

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
	u32 val;

	if (enable)
		val = HALT_CMD_RESUME_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	else
		val = HALT_CMD_HALT_AT_FRAME_BOUNDARY << RDI_CTRL_HALT_CMD;
	writel_relaxed(val, csid->base + CSID_IPP_CTRL);
}

static void csid_configure_stream(struct csid_device *csid, u8 enable)
{
	struct csid_testgen_config *tg = &csid->testgen;
	u8 i;

	/* Loop through all enabled ports and configure a stream for each */
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			if (tg->enabled)
				__csid_configure_testgen(csid, enable, i, 0);

			/*
			 * Stop as cam_ife_csid_disable_rdi_path() and
			 * cam_ife_csid_disable_pxl_path() do: halt the path at
			 * the next frame boundary and leave the path and
			 * receiver configuration alone.
			 */
			if (!enable) {
				if (csid_port_is_ipp(csid, i))
					__csid_ctrl_ipp(csid, 0);
				else
					__csid_ctrl_rdi(csid, 0, i);
				continue;
			}

			if (csid_port_is_ipp(csid, i)) {
				__csid_configure_ipp_stream(csid, enable, 0);
				__csid_configure_rx(csid, &csid->phy, 0);
				__csid_ctrl_ipp(csid, enable);
				continue;
			}

			__csid_configure_rdi_stream(csid, enable, i, csid->phy.vc[i]);
			__csid_configure_rx(csid, &csid->phy, csid->phy.vc[i]);
			__csid_ctrl_rdi(csid, enable, i);
		}

	if (enable)
		csid_pkt_trace_arm(csid);
	else
		csid_pkt_trace_disarm(csid);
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
	u32 top, rx, status[MSM_CSID_MAX_SRC_STREAMS] = {};
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
	u64 ts = csid->irq_diag.active ? ktime_get_ns() : 0;
#endif
	int i;

	top = readl_relaxed(csid->base + CSID_TOP_IRQ_STATUS);
	rx = readl_relaxed(csid->base + CSID_CSI2_RX_IRQ_STATUS);
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			if (csid_port_is_ipp(csid, i))
				status[i] = readl_relaxed(csid->base + CSID_IPP_IRQ_STATUS);
			else
				status[i] = readl_relaxed(csid->base +
							CSID_CSI2_RDIN_IRQ_STATUS(i));
		}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
	csid_irq_diag_observe(csid, ts, top, rx, status[0]);
#endif
	if (READ_ONCE(csid->pkt_trace.armed) &&
	    (rx & (CSID_RX_IRQ_SHORT_PKT_CAPTURED | CSID_RX_IRQ_PKT_ERRORS)))
		csid_pkt_trace(csid, CSID_PKT_IRQ, rx);
	/* Acknowledge exactly the captured values, in the existing bank order. */
	writel_relaxed(top, csid->base + CSID_TOP_IRQ_CLEAR);
	writel_relaxed(rx, csid->base + CSID_CSI2_RX_IRQ_CLEAR);
	for (i = 0; i < MSM_CSID_MAX_SRC_STREAMS; i++)
		if (csid->phy.en_vc & BIT(i)) {
			if (csid_port_is_ipp(csid, i))
				writel_relaxed(status[i], csid->base + CSID_IPP_IRQ_CLEAR);
			else
				writel_relaxed(status[i], csid->base + CSID_CSI2_RDIN_IRQ_CLEAR(i));
		}
	writel_relaxed(1 << IRQ_CMD_CLEAR, csid->base + CSID_IRQ_CMD);

	if (top & BIT(TOP_IRQ_STATUS_RESET_DONE))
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
	.trace_stream_state = csid_trace_rx_snapshot,
#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
	.set_stream_irq_diag = csid_set_stream_irq_diag,
#endif
	.configure_testgen_pattern = csid_configure_testgen_pattern,
	.hw_version = csid_hw_version,
	.isr = csid_isr,
	.reset = csid_reset,
	.src_pad_code = csid_src_pad_code,
	.subdev_init = csid_subdev_init,
};
