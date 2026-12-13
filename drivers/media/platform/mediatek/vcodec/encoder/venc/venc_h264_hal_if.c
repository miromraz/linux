// SPDX-License-Identifier: GPL-2.0
/*
 * MT6797 H.264 encoder backend.
 *
 * MT6797 has the MT8173-generation video encoder (same IRQ status layout,
 * same work buffers, same larb ports), but no VPU to run MediaTek's encoder
 * firmware. The CPU therefore programs the hardware itself, following the
 * register program of the vendor Android HAL (libvcodecdrv.so, H264_*):
 * the block is soft-reset and fully reprogrammed for every frame, the
 * hardware writes the slice headers and data, the CPU writes SPS and PPS.
 *
 * Supported: progressive NV12 (two planes), IDR and P frames with one
 * reference, Baseline and High profile, up to level 4.1. The hardware runs
 * in its constant-QP mode: the rate control processor (RCPU) is never
 * enabled, and frame-level rate control, when enabled, picks the QP of each
 * frame from the size of the previous ones.
 */

#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/slab.h>

#include "../mtk_vcodec_enc_drv.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../mtk_vcodec_enc.h"
#include "../venc_drv_base.h"

#define VENC_MODE			0x000
#define VENC_GOP			0x004
#define VENC_ME				0x008
#define VENC_TOOLS			0x00c
#define VENC_FRAME			0x010
#define VENC_FRAME_CNT			0x014
#define VENC_FRAME_NUM			0x018
#define VENC_IDR_IDX			0x01c
#define VENC_SIZE_MB			0x024
#define VENC_SRC_FMT			0x028
#define VENC_TOTAL_MB			0x02c
#define VENC_PROFILE			0x030
#define VENC_RC_BITRATE			0x048
#define VENC_RC_PARAM			0x04c
#define VENC_QP_LIMIT			0x050
#define VENC_RC_CONST			0x054
#define VENC_START			0x058
#define VENC_BS_ADDR			0x064
#define VENC_BS_SIZE			0x068
#define VENC_SRC_Y			0x06c
#define VENC_SRC_C			0x070
#define VENC_REF_Y			0x074
#define VENC_REF_C			0x078
#define VENC_REC_Y			0x07c
#define VENC_REC_C			0x080
#define VENC_MV_WR			0x084
#define VENC_MV_RD			0x088
#define VENC_SRC_CR			0x094
#define VENC_BS_BYTES			0x098
#define VENC_IRQ_MASK			0x0a4
#define VENC_SW_HRST_N			0x0a8
#define VENC_SW_PAUSE			0x0ac
#define VENC_CE				0x0ec
#define VENC_CLK_DCM			0x0f4
#define VENC_CLK_CG			0x0fc
#define VENC_NONREF_P			0x124
#define VENC_FRAME_FLAGS		0x128
#define VENC_DRAM_ULTRA			0x12c

#define VENC_MODE_CQP			0x02000000
#define VENC_START_FRAME		0x4
#define VENC_IRQ_ALL			0x3f
/* 0x008 with the vendor defaults: ME ranges, tool enables and B-QP 24 */
#define VENC_ME_DEFAULT			0x626e5fae
#define VENC_ME_PQP			GENMASK(15, 10)
#define VENC_TOOLS_BASELINE		0x104e0000
#define VENC_TOOLS_HIGH			0x924e0000
#define VENC_PROFILE_HIGH		0x40000000
#define VENC_PROFILE_CABAC		BIT(31)
#define VENC_PROFILE_8X8		BIT(21)
#define VENC_FRAME_BASE			0x8400
#define VENC_FRAME_LATER_P		0x100
#define VENC_FRAME_I			0x3002
#define VENC_FRAME_IDR			0x4
#define VENC_FRAME_IDR_ID		BIT(3)
#define VENC_FRAME_FLAGS_NOT_BASELINE	0x10000
#define VENC_QP_LIMIT_DEFAULT		0x3308	/* max 51, min 8 */
#define VENC_RC_CONST_DEFAULT		0x800
#define VENC_DRAM_ULTRA_DEFAULT		0x0fff0fff

#define H264_HAL_TIMEOUT_MS		100
#define H264_HAL_TRIES			2
#define H264_HAL_BS_ALIGN		128
#define H264_HAL_HDR_MAX		128
#define H264_HAL_QP_DEFAULT		26
#define H264_HAL_QP_MIN			8
#define H264_HAL_FPS_DEFAULT		30

struct venc_h264_hal {
	struct mtk_vcodec_enc_ctx *ctx;
	void __iomem *base;

	struct mtk_vcodec_mem rec_luma[2];
	struct mtk_vcodec_mem rec_chroma[2];
	struct mtk_vcodec_mem mv[2];

	unsigned int width;
	unsigned int height;
	unsigned int chroma_offset;
	unsigned int mbw;
	unsigned int mbh;
	unsigned int profile_idc;
	unsigned int level_idc;
	unsigned int gop;
	unsigned int fps;
	unsigned int bitrate;
	unsigned int max_qp;
	bool rc;

	unsigned int frm_cnt;
	bool idr_id;
	bool force_idr;
	unsigned int qp;
	s64 rc_debt;
};

static void h264_hal_write(struct venc_h264_hal *inst, u32 reg, u32 val)
{
	writel(val, inst->base + reg);
}

static u32 h264_hal_read(struct venc_h264_hal *inst, u32 reg)
{
	return readl(inst->base + reg);
}

/* --- SPS / PPS ------------------------------------------------------------ */

struct h264_hal_bits {
	u8 *buf;
	size_t size;
	size_t pos;	/* bytes written, including emulation prevention */
	u32 cur;	/* bits of the byte being assembled */
	unsigned int n;	/* number of bits in cur */
	unsigned int zeros;
	bool overflow;
};

static void h264_hal_put_byte(struct h264_hal_bits *b, u8 byte)
{
	if (b->zeros == 2 && byte <= 3) {
		if (b->pos < b->size)
			b->buf[b->pos] = 3;
		b->pos++;
		b->zeros = 0;
	}
	if (b->pos < b->size)
		b->buf[b->pos] = byte;
	else
		b->overflow = true;
	b->pos++;
	b->zeros = byte ? 0 : b->zeros + 1;
}

static void h264_hal_u(struct h264_hal_bits *b, unsigned int bits, u32 val)
{
	while (bits--) {
		b->cur = b->cur << 1 | ((val >> bits) & 1);
		if (++b->n == 8) {
			h264_hal_put_byte(b, b->cur);
			b->cur = 0;
			b->n = 0;
		}
	}
}

static void h264_hal_ue(struct h264_hal_bits *b, u32 val)
{
	unsigned int len = fls(val + 1);

	h264_hal_u(b, len - 1, 0);
	h264_hal_u(b, len, val + 1);
}

/* Start code and NAL header, then the RBSP after h264_hal_nal_start(). */
static void h264_hal_nal_start(struct h264_hal_bits *b, u8 nal_header)
{
	static const u8 start[] = { 0, 0, 0, 1 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(start); i++) {
		if (b->pos < b->size)
			b->buf[b->pos] = start[i];
		b->pos++;
	}
	b->zeros = 0;
	h264_hal_u(b, 8, nal_header);
}

static void h264_hal_nal_end(struct h264_hal_bits *b)
{
	h264_hal_u(b, 1, 1);			/* rbsp_stop_one_bit */
	if (b->n)
		h264_hal_u(b, 8 - b->n, 0);	/* rbsp_alignment_zero_bit */
}

/*
 * SPS and PPS as H264_EncodeSPS and H264_EncodePPS write them. The hardware
 * writes slice headers that depend on log2_max_frame_num = 16,
 * pic_order_cnt_type 0 with log2_max_pic_order_cnt_lsb = 16,
 * num_ref_idx_l0_default_active = 2, deblocking_filter_control_present and
 * pic_init_qp 26; entropy_coding_mode and transform_8x8_mode must match
 * VENC_PROFILE.
 */
static int h264_hal_write_headers(struct venc_h264_hal *inst, u8 *buf, size_t size)
{
	struct h264_hal_bits b = { .buf = buf, .size = size };
	bool high = inst->profile_idc == 100;
	unsigned int crop_r = (inst->mbw * 16 - inst->width) / 2;
	unsigned int crop_b = (inst->mbh * 16 - inst->height) / 2;

	h264_hal_nal_start(&b, 0x67);
	h264_hal_u(&b, 8, inst->profile_idc);
	/* constraint_set0/1: the Baseline stream is Constrained Baseline */
	h264_hal_u(&b, 8, high ? 0 : 0xc0);
	h264_hal_u(&b, 8, inst->level_idc);
	h264_hal_ue(&b, 0);			/* seq_parameter_set_id */
	if (high) {
		h264_hal_ue(&b, 1);		/* chroma_format_idc 4:2:0 */
		h264_hal_ue(&b, 0);		/* bit_depth_luma_minus8 */
		h264_hal_ue(&b, 0);		/* bit_depth_chroma_minus8 */
		h264_hal_u(&b, 1, 0);		/* qpprime_y_zero_transform_bypass */
		h264_hal_u(&b, 1, 0);		/* seq_scaling_matrix_present */
	}
	h264_hal_ue(&b, 12);			/* log2_max_frame_num_minus4 */
	h264_hal_ue(&b, 0);			/* pic_order_cnt_type */
	h264_hal_ue(&b, 12);			/* log2_max_pic_order_cnt_lsb_minus4 */
	h264_hal_ue(&b, 1);			/* max_num_ref_frames */
	h264_hal_u(&b, 1, 0);			/* gaps_in_frame_num_allowed */
	h264_hal_ue(&b, inst->mbw - 1);
	h264_hal_ue(&b, inst->mbh - 1);
	h264_hal_u(&b, 1, 1);			/* frame_mbs_only */
	h264_hal_u(&b, 1, 1);			/* direct_8x8_inference */
	h264_hal_u(&b, 1, crop_r || crop_b);	/* frame_cropping */
	if (crop_r || crop_b) {
		h264_hal_ue(&b, 0);
		h264_hal_ue(&b, crop_r);
		h264_hal_ue(&b, 0);
		h264_hal_ue(&b, crop_b);
	}
	h264_hal_u(&b, 1, 1);			/* vui_parameters_present */
	h264_hal_u(&b, 1, 0);			/* aspect_ratio_info_present */
	h264_hal_u(&b, 1, 0);			/* overscan_info_present */
	h264_hal_u(&b, 1, 0);			/* video_signal_type_present */
	h264_hal_u(&b, 1, 0);			/* chroma_loc_info_present */
	h264_hal_u(&b, 1, 1);			/* timing_info_present */
	h264_hal_u(&b, 32, 1);			/* num_units_in_tick */
	h264_hal_u(&b, 32, 2 * inst->fps);	/* time_scale */
	h264_hal_u(&b, 1, 1);			/* fixed_frame_rate */
	h264_hal_u(&b, 1, 0);			/* nal_hrd_parameters_present */
	h264_hal_u(&b, 1, 0);			/* vcl_hrd_parameters_present */
	h264_hal_u(&b, 1, 0);			/* pic_struct_present */
	h264_hal_u(&b, 1, 1);			/* bitstream_restriction */
	h264_hal_u(&b, 1, 1);			/* motion_vectors_over_pic_boundaries */
	h264_hal_ue(&b, 0);			/* max_bytes_per_pic_denom */
	h264_hal_ue(&b, 0);			/* max_bits_per_mb_denom */
	h264_hal_ue(&b, 16);			/* log2_max_mv_length_horizontal */
	h264_hal_ue(&b, 16);			/* log2_max_mv_length_vertical */
	h264_hal_ue(&b, 0);			/* max_num_reorder_frames: P only */
	h264_hal_ue(&b, 1);			/* max_dec_frame_buffering */
	h264_hal_nal_end(&b);

	h264_hal_nal_start(&b, 0x68);
	h264_hal_ue(&b, 0);			/* pic_parameter_set_id */
	h264_hal_ue(&b, 0);			/* seq_parameter_set_id */
	h264_hal_u(&b, 1, high);		/* entropy_coding_mode: CABAC */
	h264_hal_u(&b, 1, 0);			/* bottom_field_pic_order_in_frame */
	h264_hal_ue(&b, 0);			/* num_slice_groups_minus1 */
	h264_hal_ue(&b, 1);			/* num_ref_idx_l0_default_active_minus1 */
	h264_hal_ue(&b, 1);			/* num_ref_idx_l1_default_active_minus1 */
	h264_hal_u(&b, 1, 0);			/* weighted_pred */
	h264_hal_u(&b, 2, 0);			/* weighted_bipred_idc */
	h264_hal_ue(&b, 0);			/* pic_init_qp_minus26: se(0) */
	h264_hal_ue(&b, 0);			/* pic_init_qs_minus26: se(0) */
	h264_hal_ue(&b, 0);			/* chroma_qp_index_offset: se(0) */
	h264_hal_u(&b, 1, 1);			/* deblocking_filter_control_present */
	h264_hal_u(&b, 1, 0);			/* constrained_intra_pred */
	h264_hal_u(&b, 1, 0);			/* redundant_pic_cnt_present */
	if (high) {
		h264_hal_u(&b, 1, 1);		/* transform_8x8_mode */
		h264_hal_u(&b, 1, 0);		/* pic_scaling_matrix_present */
		h264_hal_ue(&b, 0);		/* second_chroma_qp_index_offset */
	}
	h264_hal_nal_end(&b);

	return b.overflow ? -ENOSPC : b.pos;
}

/* Pad the headers with a filler NAL so that the hardware output is aligned. */
static size_t h264_hal_write_filler(u8 *buf, size_t len)
{
	size_t pad = ALIGN(len, H264_HAL_BS_ALIGN) - len;

	if (!pad)
		return 0;
	/* start code, NAL header and rbsp_trailing_bits take 6 bytes */
	if (pad < 6)
		pad += H264_HAL_BS_ALIGN;
	buf += len;
	buf[0] = 0;
	buf[1] = 0;
	buf[2] = 0;
	buf[3] = 1;
	buf[4] = 0x0c;
	memset(buf + 5, 0xff, pad - 6);
	buf[pad - 1] = 0x80;

	return pad;
}

/* --- register program ----------------------------------------------------- */

/* H264_ResetVENC */
static void h264_hal_reset(struct venc_h264_hal *inst)
{
	h264_hal_write(inst, VENC_SW_HRST_N, 0);
	h264_hal_write(inst, VENC_SW_HRST_N, 0);
	h264_hal_read(inst, VENC_SW_HRST_N);
	h264_hal_write(inst, VENC_SW_HRST_N, 1);
	h264_hal_read(inst, VENC_SW_HRST_N);
}

/* H264_CommonMMRSetting_RateCtrl with rate control off (CONFIG_QP) */
static void h264_hal_rate_regs(struct venc_h264_hal *inst)
{
	h264_hal_write(inst, VENC_RC_BITRATE, 0);
	h264_hal_write(inst, VENC_RC_PARAM,
		       (inst->fps == 30 ? 30 : 0) << 16);
	h264_hal_write(inst, VENC_QP_LIMIT, VENC_QP_LIMIT_DEFAULT);
	h264_hal_write(inst, VENC_RC_CONST, VENC_RC_CONST_DEFAULT);
}

/*
 * One frame, in the order of H264_EncodeFrameEnc: soft reset, sequence
 * level (H264_SeqLvlMMRSetting), frame level (H264_FrmLvlMMRSetting),
 * buffers (H264_EncodeFrameEnc_SetBufs and the REF/REC ping-pong), IRQ
 * mask and mode. The caller starts the frame.
 */
static void h264_hal_program(struct venc_h264_hal *inst,
			     const struct venc_frm_buf *frm,
			     dma_addr_t bs_addr, size_t bs_size, bool idr)
{
	unsigned int n = inst->frm_cnt, gop = inst->gop;
	unsigned int cur = n & 1, ref = cur ^ 1;
	bool high = inst->profile_idc == 100;
	u32 val;

	/*
	 * MODE (and with it the RCPU enable) is not cleared by the soft
	 * reset: clear it first.
	 */
	h264_hal_write(inst, VENC_MODE, 0);
	h264_hal_reset(inst);

	/* IDR period, I period (only if it fits, as the HAL does), I-QP */
	val = min(gop, 0x3fffU) | inst->qp << 26;
	if (gop <= 30)
		val |= gop << 14;
	h264_hal_write(inst, VENC_GOP, val);
	h264_hal_write(inst, VENC_ME,
		       (VENC_ME_DEFAULT & ~VENC_ME_PQP) |
		       FIELD_PREP(VENC_ME_PQP, inst->qp));
	h264_hal_write(inst, VENC_TOOLS,
		       high ? VENC_TOOLS_HIGH : VENC_TOOLS_BASELINE);
	h264_hal_write(inst, VENC_SIZE_MB, inst->mbh << 16 | inst->mbw);
	/* NV12 (scan type 0), pitches in 16-pixel units, crop */
	h264_hal_write(inst, VENC_SRC_FMT,
		       inst->mbw << 20 | inst->mbw << 11 |
		       (inst->mbw * 16 - inst->width) << 5 |
		       (inst->mbh * 16 - inst->height));
	h264_hal_write(inst, VENC_TOTAL_MB, inst->mbw * inst->mbh);
	val = inst->level_idc << 22;
	if (high)
		val |= VENC_PROFILE_HIGH | VENC_PROFILE_CABAC | VENC_PROFILE_8X8;
	h264_hal_write(inst, VENC_PROFILE, val);
	h264_hal_rate_regs(inst);
	h264_hal_write(inst, VENC_DRAM_ULTRA, VENC_DRAM_ULTRA_DEFAULT);
	h264_hal_write(inst, VENC_CLK_DCM, 0);
	h264_hal_write(inst, VENC_CLK_CG, 0);

	val = VENC_FRAME_BASE;
	if (gop ? n % gop > 1 : n > 1)
		val |= VENC_FRAME_LATER_P;
	if (idr)
		val |= VENC_FRAME_I | VENC_FRAME_IDR |
		       (inst->idr_id ? VENC_FRAME_IDR_ID : 0);
	h264_hal_write(inst, VENC_FRAME, val);
	h264_hal_write(inst, VENC_FRAME_CNT, n);
	h264_hal_write(inst, VENC_FRAME_NUM, n);
	h264_hal_write(inst, VENC_IDR_IDX, gop ? n / gop * gop : 0);
	h264_hal_rate_regs(inst);
	h264_hal_write(inst, VENC_NONREF_P, 0);
	h264_hal_write(inst, VENC_FRAME_FLAGS,
		       high ? VENC_FRAME_FLAGS_NOT_BASELINE : 0);

	h264_hal_write(inst, VENC_BS_SIZE, bs_size >> 7);
	h264_hal_write(inst, VENC_BS_ADDR, bs_addr >> 4);
	h264_hal_write(inst, VENC_SRC_Y, frm->fb_addr[0].dma_addr >> 4);
	h264_hal_write(inst, VENC_SRC_C,
		       (frm->fb_addr[0].dma_addr + inst->chroma_offset) >> 4);
	h264_hal_write(inst, VENC_SRC_CR, 0);
	h264_hal_write(inst, VENC_REF_Y, inst->rec_luma[ref].dma_addr >> 4);
	h264_hal_write(inst, VENC_REF_C, inst->rec_chroma[ref].dma_addr >> 4);
	h264_hal_write(inst, VENC_REC_Y, inst->rec_luma[cur].dma_addr >> 4);
	h264_hal_write(inst, VENC_REC_C, inst->rec_chroma[cur].dma_addr >> 4);
	h264_hal_write(inst, VENC_MV_WR, inst->mv[cur].dma_addr >> 4);
	h264_hal_write(inst, VENC_MV_RD, inst->mv[ref].dma_addr >> 4);

	h264_hal_write(inst, VENC_IRQ_MASK, VENC_IRQ_ALL);
	h264_hal_write(inst, VENC_MODE, VENC_MODE_CQP);
}

/* Disable the mode and hold the block in reset, before its DMA can go away. */
static void h264_hal_retire(struct venc_h264_hal *inst)
{
	h264_hal_write(inst, VENC_CE, 0);
	h264_hal_write(inst, VENC_MODE, 0);
	h264_hal_read(inst, VENC_MODE);
	h264_hal_write(inst, VENC_SW_HRST_N, 0);
	h264_hal_read(inst, VENC_SW_HRST_N);
}

/* H264_EncodeRepeatReset: pause, wait for it, reset. */
static void h264_hal_recover(struct venc_h264_hal *inst)
{
	struct mtk_vcodec_enc_dev *dev = inst->ctx->dev;
	u32 status;
	int ret;

	disable_irq(dev->enc_irq);
	h264_hal_write(inst, VENC_SW_PAUSE, 1);
	ret = readl_poll_timeout(inst->base + MTK_VENC_IRQ_STATUS_OFFSET, status,
				 status & MTK_VENC_IRQ_STATUS_PAUSE, 10, 2000);
	if (!ret) {
		h264_hal_write(inst, VENC_SW_HRST_N, 0);
		h264_hal_write(inst, VENC_SW_PAUSE, 0);
	} else {
		h264_hal_write(inst, VENC_SW_PAUSE, 0);
		h264_hal_write(inst, VENC_SW_HRST_N, 0);
	}
	h264_hal_write(inst, VENC_SW_HRST_N, 1);
	h264_hal_write(inst, VENC_CE, 0);
	h264_hal_write(inst, MTK_VENC_IRQ_ACK_OFFSET,
		       h264_hal_read(inst, MTK_VENC_IRQ_STATUS_OFFSET));
	enable_irq(dev->enc_irq);
}

static int h264_hal_run(struct venc_h264_hal *inst, const struct venc_frm_buf *frm,
			dma_addr_t bs_addr, size_t bs_size, bool idr,
			unsigned int *bytes)
{
	struct mtk_vcodec_enc_ctx *ctx = inst->ctx;
	unsigned int status;
	int i, ret = -ETIMEDOUT;

	enable_irq(ctx->dev->enc_irq);
	for (i = 0; i < H264_HAL_TRIES; i++) {
		h264_hal_program(inst, frm, bs_addr, bs_size, idr);
		status = 0;
		ctx->irq_status = 0;
		ctx->int_cond[0] = 0;
		h264_hal_write(inst, VENC_CE, 1);
		h264_hal_write(inst, VENC_START, VENC_START_FRAME);

		if (!mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
						  H264_HAL_TIMEOUT_MS, 0))
			status = ctx->irq_status;
		if (status & MTK_VENC_IRQ_STATUS_FRM) {
			*bytes = h264_hal_read(inst, VENC_BS_BYTES);
			ret = *bytes && *bytes <= bs_size ? 0 : -EIO;
			break;
		}

		mtk_venc_err(ctx, "frame %u: irq status 0x%x, try %d",
			     inst->frm_cnt, status, i);
		h264_hal_recover(inst);
		/* Bitstream buffer full: a retry would not fit either. */
		if (status & MTK_VENC_IRQ_STATUS_DRAM) {
			ret = -ENOSPC;
			break;
		}
	}
	h264_hal_retire(inst);
	disable_irq(ctx->dev->enc_irq);

	return ret;
}

/* --- rate control --------------------------------------------------------- */

/*
 * Frame-level rate control without the RCPU: keep the bits spent over the
 * last second close to the budget by moving the QP of the next frame by at
 * most 2. The excess of a key frame is paid back by the following frames.
 */
static void h264_hal_rc_update(struct venc_h264_hal *inst, unsigned int bytes,
			       bool idr)
{
	s64 target, bits = (s64)bytes * 8, demand, window;
	int qp = inst->qp;

	if (!inst->rc || !inst->bitrate)
		return;

	target = inst->bitrate / inst->fps;
	window = target * inst->fps;
	inst->rc_debt = clamp(inst->rc_debt + bits - target, -window, window);
	demand = (idr ? target : bits) + div_s64(inst->rc_debt, inst->fps);

	if (demand * 2 > target * 3)
		qp += 2;
	else if (demand * 10 > target * 11)
		qp += 1;
	else if (demand * 2 < target)
		qp -= 2;
	else if (demand * 10 < target * 9)
		qp -= 1;
	inst->qp = clamp_t(int, qp, H264_HAL_QP_MIN, inst->max_qp);
}

/* --- venc_common_if ------------------------------------------------------- */

static int h264_hal_encode_frame(struct venc_h264_hal *inst,
				 struct venc_frm_buf *frm_buf,
				 struct mtk_vcodec_mem *bs_buf,
				 struct venc_done_result *result)
{
	unsigned int n, bytes;
	size_t hdr = 0;
	bool idr;
	int ret;

	if (!inst->rec_luma[0].va || !bs_buf->va)
		return -EINVAL;
	/* room for the headers, their filler and some frame data */
	if (bs_buf->size < 3 * H264_HAL_BS_ALIGN)
		return -ENOSPC;
	if (frm_buf->fb_addr[0].dma_addr & 15) {
		mtk_venc_err(inst->ctx, "source buffer not 16-byte aligned");
		return -EINVAL;
	}

	if (inst->force_idr) {
		inst->frm_cnt = 0;
		inst->force_idr = false;
	}
	n = inst->frm_cnt;
	idr = inst->gop ? n % inst->gop == 0 : n == 0;

	/* SPS and PPS in front of every IDR */
	if (idr) {
		ret = h264_hal_write_headers(inst, bs_buf->va,
					     min_t(size_t, bs_buf->size, H264_HAL_HDR_MAX));
		if (ret < 0)
			return ret;
		hdr = ret + h264_hal_write_filler(bs_buf->va, ret);
	}

	ret = h264_hal_run(inst, frm_buf, bs_buf->dma_addr + hdr,
			   ALIGN_DOWN(bs_buf->size - hdr, H264_HAL_BS_ALIGN),
			   idr, &bytes);
	if (ret)
		return ret;

	result->bs_size = hdr + bytes;
	result->is_key_frm = idr;
	if (idr)
		inst->idr_id = !inst->idr_id;
	h264_hal_rc_update(inst, bytes, idr);
	inst->frm_cnt++;

	return 0;
}

static int h264_hal_encode(void *handle, enum venc_start_opt opt,
			   struct venc_frm_buf *frm_buf,
			   struct mtk_vcodec_mem *bs_buf,
			   struct venc_done_result *result)
{
	struct venc_h264_hal *inst = handle;
	int ret;

	switch (opt) {
	case VENC_START_OPT_ENCODE_SEQUENCE_HEADER:
		if (!inst->rec_luma[0].va || !bs_buf->va)
			return -EINVAL;
		ret = h264_hal_write_headers(inst, bs_buf->va, bs_buf->size);
		if (ret < 0)
			return ret;
		result->bs_size = ret;
		result->is_key_frm = false;
		return 0;
	case VENC_START_OPT_ENCODE_FRAME:
		return h264_hal_encode_frame(inst, frm_buf, bs_buf, result);
	default:
		return -EINVAL;
	}
}

static void h264_hal_free_mem(struct venc_h264_hal *inst,
			      struct mtk_vcodec_mem *mem)
{
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
}

static void h264_hal_free_bufs(struct venc_h264_hal *inst)
{
	int i;

	for (i = 0; i < 2; i++) {
		h264_hal_free_mem(inst, &inst->rec_luma[i]);
		h264_hal_free_mem(inst, &inst->rec_chroma[i]);
		h264_hal_free_mem(inst, &inst->mv[i]);
	}
}

/* H264_AllocWorkBuf: two reconstructed frames and two MV buffers */
static int h264_hal_alloc_bufs(struct venc_h264_hal *inst)
{
	unsigned int mbh2 = ALIGN(inst->mbh, 2);
	int i, ret = 0;

	for (i = 0; i < 2; i++) {
		inst->rec_luma[i].size = inst->mbw * mbh2 * 256;
		inst->rec_chroma[i].size = inst->mbw * mbh2 * 128;
		inst->mv[i].size = ALIGN(DIV_ROUND_UP(inst->width, 128) *
					 inst->mbh * 64, 128);
	}
	for (i = 0; i < 2 && !ret; i++) {
		ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->rec_luma[i]);
		if (!ret)
			ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->rec_chroma[i]);
		if (!ret)
			ret = mtk_vcodec_mem_alloc(inst->ctx, &inst->mv[i]);
	}
	if (ret)
		h264_hal_free_bufs(inst);

	return ret;
}

static unsigned int h264_hal_level_idc(unsigned int level)
{
	/* H264_GetLevel has no level above 4.1 */
	static const u8 level_idc[] = {
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_0] = 10,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1B] = 11,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_1] = 11,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_2] = 12,
		[V4L2_MPEG_VIDEO_H264_LEVEL_1_3] = 13,
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_0] = 20,
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_1] = 21,
		[V4L2_MPEG_VIDEO_H264_LEVEL_2_2] = 22,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_0] = 30,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 31,
		[V4L2_MPEG_VIDEO_H264_LEVEL_3_2] = 32,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 40,
		[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 41,
	};

	return level < ARRAY_SIZE(level_idc) ? level_idc[level] : 41;
}

static int h264_hal_set_enc(struct venc_h264_hal *inst,
			    struct venc_enc_param *prm)
{
	struct mtk_enc_params *p = &inst->ctx->enc_params;

	if (prm->input_yuv_fmt != VENC_YUV_FORMAT_NV12)
		return -EINVAL;
	inst->width = prm->width;
	inst->height = prm->height;
	inst->mbw = DIV_ROUND_UP(prm->width, 16);
	inst->mbh = DIV_ROUND_UP(prm->height, 16);
	/* The hardware takes the source pitch from the picture width. */
	if (ALIGN(prm->buf_width, 16) != inst->mbw * 16 || prm->buf_height < prm->height) {
		mtk_venc_err(inst->ctx, "unsupported buffer %ux%u for %ux%u",
			     prm->buf_width, prm->buf_height, prm->width,
			     prm->height);
		return -EINVAL;
	}
	inst->chroma_offset = inst->mbw * 16 * prm->buf_height;

	/* Main is encoded as Constrained Baseline, which Main decoders accept. */
	inst->profile_idc =
		prm->h264_profile == V4L2_MPEG_VIDEO_H264_PROFILE_HIGH ? 100 : 66;
	inst->level_idc = h264_hal_level_idc(prm->h264_level);
	inst->gop = prm->gop_size;
	inst->fps = prm->frm_rate ?: H264_HAL_FPS_DEFAULT;
	inst->bitrate = prm->bitrate;
	inst->rc = p->rc_frame;
	inst->max_qp = clamp(p->h264_max_qp, H264_HAL_QP_MIN, 51U);

	inst->frm_cnt = 0;
	inst->idr_id = false;
	inst->force_idr = false;
	inst->qp = min(H264_HAL_QP_DEFAULT, inst->max_qp);
	inst->rc_debt = 0;

	h264_hal_free_bufs(inst);
	return h264_hal_alloc_bufs(inst);
}

/* No register access here: the hardware is only powered inside encode. */
static int h264_hal_set_param(void *handle, enum venc_set_param_type type,
			      struct venc_enc_param *in)
{
	struct venc_h264_hal *inst = handle;

	switch (type) {
	case VENC_SET_PARAM_ENC:
		return h264_hal_set_enc(inst, in);
	case VENC_SET_PARAM_FORCE_INTRA:
		inst->force_idr = true;
		return 0;
	case VENC_SET_PARAM_ADJUST_BITRATE:
		inst->bitrate = in->bitrate;
		return 0;
	case VENC_SET_PARAM_ADJUST_FRAMERATE:
		inst->fps = in->frm_rate ?: H264_HAL_FPS_DEFAULT;
		return 0;
	case VENC_SET_PARAM_GOP_SIZE:
		inst->gop = in->gop_size;
		inst->force_idr = true;
		return 0;
	case VENC_SET_PARAM_PREPEND_HEADER:
		/* SPS and PPS go in front of every IDR anyway. */
		return 0;
	default:
		return -EINVAL;
	}
}

static int h264_hal_init(struct mtk_vcodec_enc_ctx *ctx)
{
	struct venc_h264_hal *inst;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	inst->base = mtk_vcodec_get_reg_addr(ctx->dev->reg_base, VENC_SYS);
	ctx->drv_handle = inst;

	return 0;
}

static int h264_hal_deinit(void *handle)
{
	struct venc_h264_hal *inst = handle;

	/* Every frame ends with the mode cleared and the block in reset. */
	h264_hal_free_bufs(inst);
	kfree(inst);

	return 0;
}

const struct venc_common_if venc_h264_hal_if = {
	.init = h264_hal_init,
	.encode = h264_hal_encode,
	.set_param = h264_hal_set_param,
	.deinit = h264_hal_deinit,
};
