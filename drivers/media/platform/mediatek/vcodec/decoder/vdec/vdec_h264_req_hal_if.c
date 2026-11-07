// SPDX-License-Identifier: GPL-2.0
/*
 * MT6797 H.264 stateless decoder backend.
 *
 * MT6797 has the MT8173-generation VDEC (same register banks), but no VPU
 * to run MediaTek's slice-level firmware. The CPU therefore programs the
 * hardware itself, following the sequence of the vendor Android HAL:
 * reset, point the bitstream shifter at the slice, let the hardware
 * shifter parse the slice header, program SPS/PPS/slice/picture
 * registers and trigger one hardware run per slice.
 *
 * Supported so far: frame pictures with I slices, 8-bit 4:2:0, no scaling
 * matrices, MM21 output.
 *
 * The hardware takes one luma address per reference picture and finds its
 * chroma at the fixed offset of MC 0x55c, so a picture is a single buffer
 * with the chroma right after the luma (single-plane MM21).
 */

#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_drv_if.h"
#include "vdec_h264_req_common.h"

/* VDEC_SYS (vdecsys syscon) */
#define SYS_CKEN_SET			0x00
#define SYS_DCM_CON			0x18

/* VDEC_MISC */
#define MISC_CLK_CON			0x00
#define MISC_IRQ_CON			0x04
#define MISC_DRAM_RANGE_EN		0x28
#define MISC_CUR_PIC_START		0x3c
#define MISC_CUR_PIC_END		0x40
#define MISC_REF_PIC_START		0x54
#define MISC_REF_PIC_END		0x58
#define MISC_SYS_SEL			0x84
#define MISC_SPEC_CON			0xc8
#define MISC_FUNC_CON			0xcc
#define MISC_DCM_CON			0xec
#define MISC_DEC_EN			0xf0
#define MISC_SRST			0xf4
#define MISC_160			0x160
#define MISC_178			0x178

/* VDEC_LD: VLD, bitstream DMA */
#define VLD_PREFETCH			0x8c
#define VLD_RPTR			0xb0
#define VLD_RING_START			0xb4
#define VLD_RING_END			0xb8
#define VLD_C0				0xc0
#define VLD_CC				0xcc
#define VLD_FETCH_STATUS		0xe8
#define VLD_BUSY			0xf4
#define VLD_SRST			0x108
#define VLD_BS_END			0x110

/* VDEC_TOP: VLD_TOP */
#define TOP_28_WORKBUF			0x28
#define TOP_TIMEOUT_THR			0x50
#define TOP_54				0x54
#define TOP_58				0x58
#define TOP_PIC_SIZE_MBS		0x68
#define TOP_TOTAL_MBS			0x6c
#define TOP_PIC_SIZE			0x70
#define TOP_BIT_DEPTH			0x100

/* VDEC_CM: MC */
#define MC_24				0x24
#define MC_LAST_MBX			0x28
#define MC_LAST_MBY			0x2c
#define MC_90				0x90
#define MC_PIC_W			0x208
#define MC_PIC_H			0x20c
#define MC_220				0x220
#define MC_OUT_Y			0x224
#define MC_OUT_C			0x228
#define MC_STRIDE_MBS			0x22c
#define MC_238				0x238
#define MC_250				0x250
#define MC_W_MBS_M1			0x260
#define MC_H_MBS_M1			0x264
#define MC_P_REF_Y(i)			(0x3dc + 4 * (i))
#define MC_B0_REF_Y(i)			(0x45c + 4 * (i))
#define MC_B1_REF_Y(i)			(0x4dc + 4 * (i))
#define MC_C_OFFSET			0x55c
#define MC_Y_ADDR			0x560
#define MC_P_REF_VALID			0x564
#define MC_B0_REF_VALID			0x568
#define MC_B1_REF_VALID			0x56c
#define MC_5E4				0x5e4
#define MC_768				0x768
#define MC_PIC_END			0x850
#define MC_PIC_START			0x854
#define MC_PIC_RANGE_EN			0x858
#define MC_920				0x920
#define MC_STRIDE_MBS2			0x980
#define MC_WORKBUF0			0xa20
#define MC_WORKBUF1			0xa24

/* VDEC_AD: AVC_VLD, H.264 bitstream shifter and slice registers */
#define AVC_PEEK			0x00
#define AVC_SKIP_BITS(n)		(4 * (n))
#define AVC_CFG				0x84
#define AVC_SPS				0x88
#define AVC_SLICE0			0x8c
#define AVC_PPS				0x90
#define AVC_PPS2			0x94
#define AVC_SLICE1			0x98
#define AVC_SLICE2			0x9c
#define AVC_MAX_PIC_NUM			0xa0
#define AVC_CUR_PIC_NUM			0xa4
#define AVC_P_LIST_INIT			0x228
#define AVC_CABAC_INIT			0x234
#define AVC_DEC_START			0x238
#define AVC_UE				0x23c
#define AVC_SE				0x240
#define AVC_25C				0x25c
#define AVC_PIC_DONE			0x278
#define AVC_ERR_MASK			0x280
#define AVC_ERR_STATUS			0x284
#define AVC_SHIFTER_INIT		0x28c
#define AVC_2C8				0x2c8
#define AVC_2D0				0x2d0
#define AVC_2D4				0x2d4
#define AVC_START_CODE_SEARCH		0x2d8

/* VDEC_AV: AVC_MV */
#define MV_COL_BUF(i)			(0x180 + 4 * (i))
#define MV_CUR_POC			0x200
#define MV_CUR_POC_TOP			0x204
#define MV_CUR_POC_BOTTOM		0x208
#define MV_CUR_BUF			0x20c
#define MV_220				0x220

#define AVC_CFG_VAL			0xae00e007
#define POC_MASK			GENMASK(17, 0)

/* Working buffer sizes from the vendor HAL (independent of resolution) */
#define VLD_WORKBUF_SZ			0x8000
#define MC_WORKBUF0_SZ			0xf000
#define MC_WORKBUF1_SZ			0x1e000

/* The vendor HAL marks the end of the slice data with an AUD NAL. */
static const u8 vdec_h264_hal_end_marker[] = { 0, 0, 0, 1, 9 };
/* Room after the slice data: end marker, ring end slack (0x100), alignment */
#define BS_PAD				0x200

#define POLL_TIMEOUT_US			10000

/**
 * struct vdec_h264_hal_slice - slice header fields parsed by the hardware
 * @nal_ref_idc: nal_ref_idc of the slice NAL unit
 * @idr: the slice NAL unit type is 5
 * @first_mb: first_mb_in_slice
 * @slice_type: slice_type (0..9)
 * @frame_num: frame_num
 * @cabac_init_idc: cabac_init_idc
 * @qp_delta: slice_qp_delta
 * @dbk_idc: disable_deblocking_filter_idc
 * @alpha: slice_alpha_c0_offset_div2
 * @beta: slice_beta_offset_div2
 */
struct vdec_h264_hal_slice {
	u32 nal_ref_idc;
	bool idr;
	u32 first_mb;
	u32 slice_type;
	u32 frame_num;
	u32 cabac_init_idc;
	s32 qp_delta;
	u32 dbk_idc;
	s32 alpha;
	s32 beta;
};

/**
 * struct vdec_h264_hal_inst - decoder instance
 * @ctx: mtk v4l2 context
 * @vld_buf: VLD working buffer (VLD_TOP 0x28)
 * @mc_buf0: MC working buffer (MC 0xa20)
 * @mc_buf1: MC working buffer (MC 0xa24)
 * @mv_buf: motion vector buffer of the picture being decoded
 * @bs_buf: bitstream DMA buffer, one slice NAL unit and the end marker
 * @nal_buf: cached copy of the OUTPUT buffer, searched for slices
 * @nal_buf_sz: size of @nal_buf
 */
struct vdec_h264_hal_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	struct mtk_vcodec_mem vld_buf;
	struct mtk_vcodec_mem mc_buf0;
	struct mtk_vcodec_mem mc_buf1;
	struct mtk_vcodec_mem bs_buf;
	u8 *nal_buf;
	size_t nal_buf_sz;
	/* ponytail: one MV buffer for I-only decoding; P/B need one per DPB picture */
	struct mtk_vcodec_mem mv_buf;
};

static void __iomem *hal_reg(struct vdec_h264_hal_inst *inst, int bank, u32 off)
{
	return inst->ctx->dev->reg_base[bank] + off;
}

static u32 hal_read(struct vdec_h264_hal_inst *inst, int bank, u32 off)
{
	return readl(hal_reg(inst, bank, off));
}

static void hal_write(struct vdec_h264_hal_inst *inst, int bank, u32 off, u32 val)
{
	writel(val, hal_reg(inst, bank, off));
}

static void hal_set_bits(struct vdec_h264_hal_inst *inst, int bank, u32 off, u32 bits)
{
	hal_write(inst, bank, off, hal_read(inst, bank, off) | bits);
}

/* Read n (1..32) bits from the hardware bitstream shifter. */
static u32 hal_bits(struct vdec_h264_hal_inst *inst, unsigned int n)
{
	u32 peek = hal_read(inst, VDEC_AD, AVC_PEEK);

	hal_read(inst, VDEC_AD, AVC_SKIP_BITS(n));
	return n == 32 ? peek : peek >> (32 - n);
}

static u32 hal_ue(struct vdec_h264_hal_inst *inst)
{
	return hal_read(inst, VDEC_AD, AVC_UE);
}

static s32 hal_se(struct vdec_h264_hal_inst *inst)
{
	return (s32)hal_read(inst, VDEC_AD, AVC_SE);
}

static void hal_wait_vld_idle(struct vdec_h264_hal_inst *inst)
{
	u32 val;

	if (!(hal_read(inst, VDEC_LD, VLD_BUSY) & BIT(15)))
		return;

	if (readl_poll_timeout(hal_reg(inst, VDEC_LD, VLD_BUSY), val, val & BIT(0),
			       0, POLL_TIMEOUT_US))
		mtk_vdec_err(inst->ctx, "VLD busy: 0x%08x", val);
}

static void hal_reset(struct vdec_h264_hal_inst *inst)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	u32 val;

	mtk_vcodec_write_vdecsys(ctx, SYS_CKEN_SET, 1);
	hal_wait_vld_idle(inst);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x101);
	hal_write(inst, VDEC_MISC, MISC_SYS_SEL, 2);
	val = hal_read(inst, VDEC_MISC, MISC_CLK_CON);
	hal_write(inst, VDEC_MISC, MISC_CLK_CON, (val & 0xff400000) | 0x801ff0);
	hal_write(inst, VDEC_MISC, MISC_SPEC_CON, 0xfff7);
	hal_write(inst, VDEC_MISC, MISC_FUNC_CON, 0x51e30182);
	hal_write(inst, VDEC_MISC, MISC_178, 0xfffffe60);
	hal_write(inst, VDEC_MISC, MISC_SRST, 0);
	hal_write(inst, VDEC_MISC, MISC_SYS_SEL, 2);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);
	mtk_vcodec_write_vdecsys(ctx, SYS_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 0x10);
	hal_write(inst, VDEC_MISC, MISC_160, 0x65ff10);
}

/* Point the bitstream DMA and the shifter at the start of the buffer. */
static int hal_init_shifter(struct vdec_h264_hal_inst *inst, u32 bs, u32 end)
{
	u32 val;
	int ret;

	hal_write(inst, VDEC_LD, VLD_C0, 0x40000);
	hal_write(inst, VDEC_AD, AVC_CFG, AVC_CFG_VAL);
	hal_set_bits(inst, VDEC_TOP, TOP_54, 1);
	hal_write(inst, VDEC_CM, MC_24, 6);
	hal_write(inst, VDEC_LD, VLD_RING_START, bs >> 6);
	hal_write(inst, VDEC_LD, VLD_RING_END, end >> 6);
	hal_write(inst, VDEC_TOP, TOP_28_WORKBUF, inst->vld_buf.dma_addr);
	hal_write(inst, VDEC_AD, AVC_SHIFTER_INIT, 1);
	hal_write(inst, VDEC_AD, AVC_SHIFTER_INIT, 0);

	hal_wait_vld_idle(inst);
	hal_set_bits(inst, VDEC_LD, VLD_BS_END, 1);
	/* The vendor HAL writes the read pointer twice. */
	hal_write(inst, VDEC_LD, VLD_RPTR, bs);
	hal_write(inst, VDEC_LD, VLD_RPTR, bs);
	hal_write(inst, VDEC_LD, VLD_BS_END, end);
	hal_write(inst, VDEC_AD, AVC_SHIFTER_INIT, 1);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x100);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);
	hal_write(inst, VDEC_LD, VLD_CC, 0);
	hal_write(inst, VDEC_LD, VLD_PREFETCH, 0x100000);
	ret = readl_poll_timeout(hal_reg(inst, VDEC_LD, VLD_FETCH_STATUS), val,
				 val & BIT(0), 0, POLL_TIMEOUT_US);
	if (ret) {
		mtk_vdec_err(inst->ctx, "bitstream fetch timeout");
		return ret;
	}
	hal_write(inst, VDEC_LD, VLD_PREFETCH, 0x800000);
	hal_write(inst, VDEC_AD, AVC_SHIFTER_INIT, 0);

	return 0;
}

/*
 * Advance the shifter past the next start code and the NAL header byte of
 * the first slice NAL unit, skipping any other NAL units before it.
 */
static int hal_find_slice(struct vdec_h264_hal_inst *inst, struct vdec_h264_hal_slice *sh)
{
	u32 peek, val, type;
	int i;

	for (i = 0; i < 16; i++) {
		peek = hal_read(inst, VDEC_AD, AVC_PEEK);
		if ((peek & 0xffffff00) != 0x100 ||
		    (hal_read(inst, VDEC_AD, AVC_CFG) & BIT(31))) {
			hal_write(inst, VDEC_AD, AVC_START_CODE_SEARCH, 1);
			if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_START_CODE_SEARCH),
					       val, !(val & BIT(0)), 0, POLL_TIMEOUT_US) &&
			    !(hal_read(inst, VDEC_AD, AVC_2C8) & BIT(11))) {
				mtk_vdec_err(inst->ctx, "no start code found");
				return -EIO;
			}
		}

		peek = hal_bits(inst, 32);
		type = NAL_TYPE(peek);
		mtk_vdec_debug(inst->ctx, "start code + NAL header 0x%08x", peek);
		if ((peek & 0xffffff00) != 0x100) {
			mtk_vdec_err(inst->ctx, "shifter not at a start code: 0x%08x", peek);
			return -EIO;
		}
		if (type == NAL_NON_IDR_SLICE || type == NAL_IDR_SLICE) {
			sh->nal_ref_idc = (peek >> 5) & 3;
			sh->idr = type == NAL_IDR_SLICE;
			return 0;
		}
	}

	mtk_vdec_err(inst->ctx, "no slice NAL unit found");
	return -EINVAL;
}

/* Parse the slice header up to ref_pic_list_modification(). */
static int hal_parse_slice_head(struct vdec_h264_hal_inst *inst,
				const struct v4l2_ctrl_h264_sps *sps,
				const struct v4l2_ctrl_h264_pps *pps,
				struct vdec_h264_hal_slice *sh)
{
	bool field_pic = false;

	sh->first_mb = hal_ue(inst);
	sh->slice_type = hal_ue(inst);
	hal_ue(inst); /* pic_parameter_set_id: the PPS control is the active one */
	if (sps->flags & V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE)
		hal_bits(inst, 2);
	sh->frame_num = hal_bits(inst, sps->log2_max_frame_num_minus4 + 4);
	if (!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY)) {
		field_pic = hal_bits(inst, 1);
		if (field_pic)
			hal_bits(inst, 1);
	}
	if (sh->idr)
		hal_ue(inst);
	if (sps->pic_order_cnt_type == 0) {
		hal_bits(inst, sps->log2_max_pic_order_cnt_lsb_minus4 + 4);
		if ((pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) &&
		    !field_pic)
			hal_se(inst);
	} else if (sps->pic_order_cnt_type == 1 &&
		   !(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO)) {
		hal_se(inst);
		if ((pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) &&
		    !field_pic)
			hal_se(inst);
	}
	if (pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT)
		hal_ue(inst);

	if (field_pic) {
		mtk_vdec_err(inst->ctx, "field pictures are not supported");
		return -EINVAL;
	}
	if (sh->slice_type % 5 != V4L2_H264_SLICE_TYPE_I) {
		mtk_vdec_err(inst->ctx, "slice type %u is not supported", sh->slice_type);
		return -EINVAL;
	}

	return 0;
}

/* Parse the slice header from dec_ref_pic_marking() to its end. */
static int hal_parse_slice_tail(struct vdec_h264_hal_inst *inst,
				const struct v4l2_ctrl_h264_pps *pps,
				struct vdec_h264_hal_slice *sh)
{
	u32 op;
	int i;

	if (sh->nal_ref_idc) {
		if (sh->idr) {
			hal_bits(inst, 1); /* no_output_of_prior_pics_flag */
			hal_bits(inst, 1); /* long_term_reference_flag */
		} else if (hal_bits(inst, 1)) {
			for (i = 0, op = 1; op && i < 66; i++) {
				op = hal_ue(inst);
				if (op == 1 || op == 3)
					hal_ue(inst);
				if (op == 2)
					hal_ue(inst);
				if (op == 3 || op == 6)
					hal_ue(inst);
				if (op == 4)
					hal_ue(inst);
			}
			if (op) {
				mtk_vdec_err(inst->ctx, "bad dec_ref_pic_marking");
				return -EINVAL;
			}
		}
	}

	/* cabac_init_idc is absent in I slices */
	sh->cabac_init_idc = 0;
	sh->qp_delta = hal_se(inst);
	sh->dbk_idc = 0;
	sh->alpha = 0;
	sh->beta = 0;
	if (pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) {
		sh->dbk_idc = hal_ue(inst);
		if (sh->dbk_idc != 1) {
			sh->alpha = hal_se(inst);
			sh->beta = hal_se(inst);
		}
	}

	return 0;
}

static void hal_set_pic_info(struct vdec_h264_hal_inst *inst,
			     const struct v4l2_ctrl_h264_sps *sps,
			     const struct v4l2_ctrl_h264_pps *pps,
			     const struct v4l2_ctrl_h264_decode_params *dec,
			     const struct vdec_h264_hal_slice *sh, u32 y_addr)
{
	u32 mv = inst->mv_buf.dma_addr >> 4;
	u32 val;
	int i;

	/* Reference lists: none are used by I slices, point them at valid memory. */
	hal_write(inst, VDEC_CM, MC_P_REF_VALID, 0);
	hal_write(inst, VDEC_AD, AVC_P_LIST_INIT, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_P_LIST_INIT), val, !(val & BIT(0)),
			       0, POLL_TIMEOUT_US))
		mtk_vdec_err(inst->ctx, "P list init timeout");
	hal_write(inst, VDEC_AD, AVC_MAX_PIC_NUM, 1 << (sps->log2_max_frame_num_minus4 + 4));
	hal_write(inst, VDEC_AD, AVC_CUR_PIC_NUM, sh->frame_num);
	for (i = 0; i < 32; i++) {
		hal_write(inst, VDEC_CM, MC_P_REF_Y(i), y_addr);
		hal_write(inst, VDEC_AV, MV_COL_BUF(i), mv);
	}

	hal_write(inst, VDEC_AV, MV_CUR_POC_TOP, dec->top_field_order_cnt & POC_MASK);
	hal_write(inst, VDEC_AV, MV_CUR_POC_BOTTOM, dec->bottom_field_order_cnt & POC_MASK);
	hal_write(inst, VDEC_AV, MV_CUR_POC,
		  min(dec->top_field_order_cnt, dec->bottom_field_order_cnt) & POC_MASK);

	hal_write(inst, VDEC_CM, MC_B0_REF_VALID, 0);
	hal_write(inst, VDEC_CM, MC_B1_REF_VALID, 0);
	for (i = 0; i < 32; i++) {
		hal_write(inst, VDEC_CM, MC_B0_REF_Y(i), y_addr);
		hal_write(inst, VDEC_CM, MC_B1_REF_Y(i), y_addr);
	}

	hal_write(inst, VDEC_AD, AVC_SPS,
		  (sps->chroma_format_idc & 3) |
		  (sps->log2_max_frame_num_minus4 & 0xf) << 2 |
		  (sps->pic_order_cnt_type & 3) << 6 |
		  (sps->log2_max_pic_order_cnt_lsb_minus4 & 0xf) << 8 |
		  !!(sps->flags & V4L2_H264_SPS_FLAG_DELTA_PIC_ORDER_ALWAYS_ZERO) << 12 |
		  (sps->max_num_ref_frames & 0x1f) << 13 |
		  !!(sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) << 18 |
		  !!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD) << 19 |
		  !!(sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE) << 20 |
		  BIT(21));
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE_MBS,
		  sps->pic_width_in_mbs_minus1 | sps->pic_height_in_map_units_minus1 << 16);
	hal_write(inst, VDEC_TOP, TOP_BIT_DEPTH,
		  (sps->bit_depth_luma_minus8 & 0xf) | (sps->bit_depth_chroma_minus8 & 0xf) << 4);

	hal_write(inst, VDEC_AD, AVC_PPS,
		  (!!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)) |
		  !!(pps->flags & V4L2_H264_PPS_FLAG_BOTTOM_FIELD_PIC_ORDER_IN_FRAME_PRESENT) << 1 |
		  !!(pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED) << 2 |
		  (pps->weighted_bipred_idc & 3) << 3 |
		  (pps->pic_init_qp_minus26 & 0x3f) << 5 |
		  (pps->chroma_qp_index_offset & 0x1f) << 11 |
		  !!(pps->flags & V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT) << 16 |
		  !!(pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED) << 17 |
		  !!(pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE) << 18 |
		  (pps->second_chroma_qp_index_offset & 0x1f) << 19);
	/* Bits 10..18 select scaling lists, which are not supported yet. */
	hal_write(inst, VDEC_AD, AVC_PPS2,
		  pps->num_ref_idx_l0_default_active_minus1 |
		  pps->num_ref_idx_l1_default_active_minus1 << 5);

	val = hal_read(inst, VDEC_AD, AVC_SLICE0);
	hal_write(inst, VDEC_AD, AVC_SLICE0, (val & 0xfffe0000) | (sh->first_mb & 0x1fff));
	/* I slice: list 0 keeps the PPS default size, list 1 is empty. */
	val = hal_read(inst, VDEC_AD, AVC_SLICE1);
	hal_write(inst, VDEC_AD, AVC_SLICE1,
		  (val & 0x1fff) | (sh->slice_type & 0xf) << 13 |
		  (pps->num_ref_idx_l0_default_active_minus1 & 0x1f) << 20);
}

static int hal_dec_start(struct vdec_h264_hal_inst *inst,
			 const struct v4l2_ctrl_h264_sps *sps,
			 const struct v4l2_ctrl_h264_pps *pps,
			 const struct vdec_h264_hal_slice *sh,
			 struct vdec_fb *fb)
{
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	u32 w = (sps->pic_width_in_mbs_minus1 + 1) * 16;
	u32 h_mbs = (sps->pic_height_in_map_units_minus1 + 1) *
		    (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2);
	u32 h = h_mbs * 16;
	u32 y = fb->base_y.dma_addr, c = y + pic->fb_sz[0];
	u32 end = c + pic->fb_sz[1];
	u32 val;

	if (sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)
		hal_set_bits(inst, VDEC_AV, MV_220, 0x20);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 3);
	hal_write(inst, VDEC_CM, MC_90, 4);
	hal_write(inst, VDEC_TOP, TOP_58, 0xffffffff);
	hal_write(inst, VDEC_CM, MC_PIC_W, w);
	hal_write(inst, VDEC_CM, MC_PIC_H, h);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 0x10);
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE, w | h << 16);
	hal_write(inst, VDEC_AD, AVC_ERR_MASK, 0xbfdfb0f7);
	hal_write(inst, VDEC_CM, MC_220, 1);
	hal_write(inst, VDEC_CM, MC_OUT_Y, y >> 9);
	hal_write(inst, VDEC_CM, MC_OUT_C, c >> 8);
	hal_write(inst, VDEC_CM, MC_250, 1);
	hal_write(inst, VDEC_CM, MC_238, 3);
	hal_write(inst, VDEC_CM, MC_W_MBS_M1, sps->pic_width_in_mbs_minus1);
	hal_write(inst, VDEC_CM, MC_H_MBS_M1, h_mbs - 1);
	/* MM21 rows are buf_w bytes long: the vendor "stride override" */
	hal_write(inst, VDEC_CM, MC_STRIDE_MBS, pic->buf_w / 16);
	hal_write(inst, VDEC_CM, MC_PIC_END, end >> 4);
	hal_write(inst, VDEC_CM, MC_PIC_START, y >> 4);
	hal_write(inst, VDEC_CM, MC_PIC_RANGE_EN, 1);
	hal_write(inst, VDEC_CM, MC_5E4, 0x20000);
	hal_write(inst, VDEC_CM, MC_Y_ADDR, y);
	hal_write(inst, VDEC_CM, MC_C_OFFSET, pic->fb_sz[0]);
	hal_write(inst, VDEC_CM, MC_STRIDE_MBS2, pic->buf_w / 16);
	hal_write(inst, VDEC_AD, AVC_2C8, 0xf9040039);
	hal_write(inst, VDEC_AV, MV_CUR_BUF, inst->mv_buf.dma_addr >> 4);
	hal_write(inst, VDEC_AD, AVC_SLICE2,
		  (sh->qp_delta & 0x7f) | (sh->dbk_idc & 3) << 7 |
		  (sh->alpha & 0xf) << 9 | (sh->beta & 0xf) << 13 |
		  (sh->nal_ref_idc & 3) << 17 | sh->idr << 19 |
		  (sh->cabac_init_idc & 3) << 20);
	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
		hal_write(inst, VDEC_AD, AVC_CABAC_INIT, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_25C), val, !(val & BIT(25)),
			       0, POLL_TIMEOUT_US)) {
		mtk_vdec_err(inst->ctx, "AVC_VLD 0x25c stays busy: 0x%08x", val);
		return -ETIMEDOUT;
	}
	hal_set_bits(inst, VDEC_CM, MC_5E4, 0x1000);
	/* Progressive (frame) picture */
	hal_set_bits(inst, VDEC_CM, MC_920, BIT(24));
	val = hal_read(inst, VDEC_CM, MC_768);
	hal_write(inst, VDEC_CM, MC_768, (val & ~7) | 4);
	hal_set_bits(inst, VDEC_MISC, MISC_DEC_EN, 1);
	hal_write(inst, VDEC_TOP, TOP_TOTAL_MBS, (sps->pic_width_in_mbs_minus1 + 1) * h_mbs);
	hal_write(inst, VDEC_TOP, TOP_TIMEOUT_THR, 0xffffffff);
	hal_write(inst, VDEC_CM, MC_WORKBUF0, inst->mc_buf0.dma_addr);
	hal_write(inst, VDEC_CM, MC_WORKBUF1, inst->mc_buf1.dma_addr);
	hal_write(inst, VDEC_AD, AVC_2D0, 0x101);
	hal_write(inst, VDEC_AD, AVC_2D4, 0xc210);
	hal_set_bits(inst, VDEC_MISC, MISC_DRAM_RANGE_EN, 1);
	hal_write(inst, VDEC_MISC, MISC_CUR_PIC_START, y);
	hal_write(inst, VDEC_MISC, MISC_CUR_PIC_END, end);
	/* No references yet: the reference window is the current picture. */
	hal_write(inst, VDEC_MISC, MISC_REF_PIC_START, y);
	hal_write(inst, VDEC_MISC, MISC_REF_PIC_END, end);
	hal_write(inst, VDEC_AD, AVC_CFG, AVC_CFG_VAL);
	hal_write(inst, VDEC_AD, AVC_DEC_START, 1);

	return 0;
}

static int hal_check_result(struct vdec_h264_hal_inst *inst)
{
	u32 err = hal_read(inst, VDEC_AD, AVC_ERR_MASK) & hal_read(inst, VDEC_AD, AVC_ERR_STATUS);
	u32 done = hal_read(inst, VDEC_AD, AVC_PIC_DONE);
	u32 mbx = hal_read(inst, VDEC_CM, MC_LAST_MBX);
	u32 mby = hal_read(inst, VDEC_CM, MC_LAST_MBY);

	mtk_vdec_debug(inst->ctx, "irq 0x%x err 0x%x done 0x%x last MB (%u, %u)",
		       inst->ctx->irq_status, err, done, mbx, mby);

	/* The vendor HAL accepts error 8 when the picture completed. */
	if (err && !(err == 8 && (done & BIT(31)))) {
		mtk_vdec_err(inst->ctx, "decode error 0x%x done 0x%x last MB (%u, %u)",
			     err, done, mbx, mby);
		return -EIO;
	}

	return 0;
}

static int vdec_h264_hal_alloc(struct vdec_h264_hal_inst *inst,
			       struct mtk_vcodec_mem *mem, size_t size)
{
	if (mem->va && mem->size == size)
		return 0;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
	mem->size = size;
	return mtk_vcodec_mem_alloc(inst->ctx, mem);
}

static int vdec_h264_hal_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_h264_hal_inst *inst;
	int err;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	err = vdec_h264_hal_alloc(inst, &inst->vld_buf, VLD_WORKBUF_SZ);
	if (!err)
		err = vdec_h264_hal_alloc(inst, &inst->mc_buf0, MC_WORKBUF0_SZ);
	if (!err)
		err = vdec_h264_hal_alloc(inst, &inst->mc_buf1, MC_WORKBUF1_SZ);
	if (err) {
		if (inst->mc_buf0.va)
			mtk_vcodec_mem_free(ctx, &inst->mc_buf0);
		if (inst->vld_buf.va)
			mtk_vcodec_mem_free(ctx, &inst->vld_buf);
		kfree(inst);
		return err;
	}

	ctx->drv_handle = inst;
	return 0;
}

static void vdec_h264_hal_deinit(void *h_vdec)
{
	struct vdec_h264_hal_inst *inst = h_vdec;

	mtk_vcodec_mem_free(inst->ctx, &inst->vld_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->mc_buf0);
	mtk_vcodec_mem_free(inst->ctx, &inst->mc_buf1);
	if (inst->mv_buf.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf);
	if (inst->bs_buf.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	kvfree(inst->nal_buf);
	kfree(inst);
}

/*
 * Decode one slice NAL unit. Like the vendor HAL (handleSLICENALU), every
 * slice is a separate hardware run: the slice is copied to the start of the
 * bitstream buffer, followed by the end marker, and the hardware is reset
 * and set up again.
 */
static int vdec_h264_hal_decode_slice(struct vdec_h264_hal_inst *inst,
				      const struct v4l2_ctrl_h264_sps *sps,
				      const struct v4l2_ctrl_h264_pps *pps,
				      const struct v4l2_ctrl_h264_decode_params *dec,
				      struct vdec_fb *fb, const u8 *nal, size_t len)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	struct vdec_h264_hal_slice sh = {};
	u32 bs = inst->bs_buf.dma_addr;
	int err;

	memcpy(inst->bs_buf.va, nal, len);
	memcpy(inst->bs_buf.va + len, vdec_h264_hal_end_marker,
	       sizeof(vdec_h264_hal_end_marker));

	hal_reset(inst);
	err = hal_init_shifter(inst, bs, bs + len + sizeof(vdec_h264_hal_end_marker) + 0x100);
	if (!err)
		err = hal_find_slice(inst, &sh);
	if (!err)
		err = hal_parse_slice_head(inst, sps, pps, &sh);
	if (err)
		return err;

	mtk_vdec_debug(ctx, "slice: ref_idc %u idr %d first_mb %u type %u frame_num %u",
		       sh.nal_ref_idc, sh.idr, sh.first_mb, sh.slice_type, sh.frame_num);
	if (sh.frame_num != dec->frame_num || sh.nal_ref_idc != dec->nal_ref_idc ||
	    sh.idr != !!(dec->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC))
		mtk_vdec_err(ctx, "hardware slice parse disagrees with decode params");

	hal_set_pic_info(inst, sps, pps, dec, &sh, fb->base_y.dma_addr);
	err = hal_parse_slice_tail(inst, pps, &sh);
	if (err)
		return err;

	mtk_vdec_debug(ctx, "slice: qp_delta %d dbk %u alpha %d beta %d",
		       sh.qp_delta, sh.dbk_idc, sh.alpha, sh.beta);
	err = hal_dec_start(inst, sps, pps, &sh, fb);
	if (err)
		return err;

	err = mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					   WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE);
	if (err) {
		hal_check_result(inst);
		return -ETIMEDOUT;
	}

	return hal_check_result(inst);
}

/* Offset of the next 00 00 01 start code at or after @pos, or @size */
static size_t hal_next_start_code(const u8 *buf, size_t pos, size_t size)
{
	for (; pos + 3 <= size; pos++)
		if (!buf[pos] && !buf[pos + 1] && buf[pos + 2] == 1)
			return pos;

	return size;
}

static int vdec_h264_hal_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
				struct vdec_fb *unused, bool *res_chg)
{
	struct vdec_h264_hal_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	const struct v4l2_ctrl_h264_decode_params *dec;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	struct mtk_video_dec_buf *src_buf, *dst_buf;
	unsigned int slices = 0;
	struct vdec_fb *fb;
	size_t plane_sz, pos, next;
	u8 *buf;
	int err;

	*res_chg = false;
	/* bs NULL means flush: nothing is buffered in the hardware */
	if (!bs)
		return 0;

	dec = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	sps = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_SPS);
	pps = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_PPS);
	if (IS_ERR(dec) || IS_ERR(sps) || IS_ERR(pps))
		return -EINVAL;

	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8 ||
	    (sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD) ||
	    (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT) ||
	    pps->num_slice_groups_minus1) {
		mtk_vdec_err(ctx, "unsupported stream: sps flags 0x%x pps flags 0x%x",
			     sps->flags, pps->flags);
		return -EINVAL;
	}
	if ((sps->pic_width_in_mbs_minus1 + 1) * 16 > ctx->picinfo.buf_w ||
	    (sps->pic_height_in_map_units_minus1 + 1) * 16 *
	    (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2) > ctx->picinfo.buf_h) {
		mtk_vdec_err(ctx, "SPS size exceeds the %ux%u buffers",
			     ctx->picinfo.buf_w, ctx->picinfo.buf_h);
		return -EINVAL;
	}

	fb = ctx->dev->vdec_pdata->get_cap_buffer(ctx);
	if (!fb)
		return -ENOMEM;

	src_buf = container_of(bs, struct mtk_video_dec_buf, bs_buffer);
	dst_buf = container_of(fb, struct mtk_video_dec_buf, frame_buffer);
	v4l2_m2m_buf_copy_metadata(&src_buf->m2m_buf.vb, &dst_buf->m2m_buf.vb);

	err = vdec_h264_hal_alloc(inst, &inst->mv_buf,
				  mtk_vdec_h264_get_mv_buf_size(ctx->picinfo.buf_w,
								ctx->picinfo.buf_h));
	if (err)
		return err;

	/* Both buffers are sized for the OUTPUT plane, which is fixed per queue. */
	plane_sz = vb2_plane_size(&src_buf->m2m_buf.vb.vb2_buf, 0);
	err = vdec_h264_hal_alloc(inst, &inst->bs_buf, plane_sz + BS_PAD);
	if (err)
		return err;
	if (inst->nal_buf_sz != plane_sz) {
		kvfree(inst->nal_buf);
		inst->nal_buf_sz = 0;
		inst->nal_buf = kvmalloc(plane_sz, GFP_KERNEL);
		if (!inst->nal_buf)
			return -ENOMEM;
		inst->nal_buf_sz = plane_sz;
	}

	/*
	 * The OUTPUT buffer is mapped uncached: copy it once with wide loads
	 * instead of searching it for start codes byte by byte.
	 */
	buf = inst->nal_buf;
	memcpy(buf, bs->va, bs->size);

	for (pos = hal_next_start_code(buf, 0, bs->size); pos < bs->size; pos = next) {
		next = hal_next_start_code(buf, pos + 3, bs->size);
		if (pos + 3 == bs->size ||
		    (NAL_TYPE(buf[pos + 3]) != NAL_NON_IDR_SLICE &&
		     NAL_TYPE(buf[pos + 3]) != NAL_IDR_SLICE))
			continue;

		err = vdec_h264_hal_decode_slice(inst, sps, pps, dec, fb, buf + pos, next - pos);
		if (err)
			return err;
		slices++;
	}

	if (!slices) {
		mtk_vdec_err(ctx, "no slice NAL unit in the OUTPUT buffer");
		return -EINVAL;
	}

	return 0;
}

static int vdec_h264_hal_get_param(void *h_vdec, enum vdec_get_param_type type, void *out)
{
	struct vdec_h264_hal_inst *inst = h_vdec;
	struct vdec_pic_info *pic = &inst->ctx->picinfo;

	if (type != GET_PARAM_PIC_INFO)
		return -EINVAL;

	pic->buf_w = ALIGN(pic->pic_w, VCODEC_DEC_ALIGNED_64);
	pic->buf_h = ALIGN(pic->pic_h, VCODEC_DEC_ALIGNED_64);
	pic->fb_sz[0] = pic->buf_w * pic->buf_h;
	pic->fb_sz[1] = pic->fb_sz[0] >> 1;
	*(struct vdec_pic_info *)out = *pic;

	return 0;
}

const struct vdec_common_if vdec_h264_slice_hal_if = {
	.init		= vdec_h264_hal_init,
	.decode		= vdec_h264_hal_decode,
	.get_param	= vdec_h264_hal_get_param,
	.deinit		= vdec_h264_hal_deinit,
};
