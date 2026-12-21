// SPDX-License-Identifier: GPL-2.0
/*
 * MT6797 H.264 stateless decoder backend.
 *
 * MT6797 has the MT8173-generation VDEC (same register banks), but no VPU
 * to run MediaTek's slice-level firmware. The CPU therefore programs the
 * hardware itself, following the sequence of the vendor Android HAL:
 * reset, point the bitstream shifter at the slice data, let the hardware
 * shifter parse the first slice header, program SPS/PPS/slice/picture
 * registers and trigger one hardware run per picture. The hardware parses
 * the headers of the other slices of the picture itself.
 *
 * Supported so far: frame pictures with I, P and B slices, 8-bit 4:2:0,
 * MM21 output. Live CAPTURE buffers are rebalanced over the 17 hardware
 * picture slots as in ixoo v7.3.8 patch 0936.
 *
 * The driver programs the initial reference lists (8.2.4.2) and the
 * hardware applies ref_pic_list_modification() and parses
 * pred_weight_table() itself (H264_HAL_Reording, H264_HAL_PredWeightTable),
 * as it does for the vendor HAL.
 *
 * The hardware takes one luma address per reference picture and finds its
 * chroma at the fixed offset of MC 0x55c, so a picture is a single buffer
 * with the chroma right after the luma (single-plane MM21).
 */

#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <media/v4l2-h264.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "../mtk_vcodec_dec.h"
#include "../../common/mtk_vcodec_intr.h"
#include "../vdec_drv_base.h"
#include "../vdec_drv_if.h"
#include "vdec_h264_req_common.h"

/*
 * Names not explained by this file are those of the vendor kernel of MT6595,
 * whose decoder has the same registers. The *_UNK_* registers have no name
 * there either; they are written with the values of the vendor HAL.
 */

/* VDEC_SYS (vdecsys syscon) */
#define SYS_CKEN_SET			0x00
#define SYS_DCM_CON			0x18

/* VDEC_MISC */
#define MISC_CLK_CON			0x00
#define MISC_IRQ_CON			0x04
#define MISC_DRAM_RANGE_EN		0x28
#define MISC_CUR_PIC_START		0x3c
#define MISC_CUR_PIC_END		0x40
#define MISC_MV_START			0x54
#define MISC_MV_END			0x58
#define MISC_SYS_SEL			0x84
#define MISC_IRQ_STATUS			0xa4
#define MISC_SPEC_CON			0xc8
#define MISC_FUNC_CON			0xcc
#define MISC_DCM_CON			0xec
#define MISC_LAT_BUF_BYPASS		0xf0
#define MISC_SRST			0xf4
#define MISC_SAFE_BREAK			0x100
#define MISC_SAFE_BREAK_STATUS		0x104
#define MISC_UNK_160			0x160
#define MISC_UNK_178			0x178	/* written along with SPEC_CON and FUNC_CON */

/* VDEC_LD: VLD, bitstream DMA */
#define VLD_PREFETCH			0x8c
#define VLD_RPTR			0xb0
#define VLD_RING_START			0xb4
#define VLD_RING_END			0xb8
#define VLD_RDY_SWITCH			0xc0
#define VLD_BS_SPEEDUP			0xcc
#define VLD_FETCH_STATUS		0xe8
#define VLD_BUSY			0xf4
#define VLD_SRST			0x108
#define VLD_BS_END			0x110
#define VLD_SCALING_ADDR		0x260
#define VLD_SCALING_DATA		0x264

/* VDEC_TOP: VLD_TOP */
#define TOP_28_WORKBUF			0x28
#define TOP_TIMEOUT_THR			0x50
#define TOP_TIMEOUT_SW			0x54	/* bit 0: count decode cycles */
#define TOP_BUSY_THR			0x58
#define TOP_PIC_SIZE_MBS		0x68
#define TOP_TOTAL_MBS			0x6c
#define TOP_PIC_SIZE			0x70
#define TOP_BIT_DEPTH			0x100

/* VDEC_CM: MC */
#define MC_OPBUF			0x24
#define MC_LAST_MBX			0x28
#define MC_LAST_MBY			0x2c
#define MC_ADDR_SWAP			0x90
#define MC_PIC_W			0x208
#define MC_PIC_H			0x20c
#define MC_PP_ENABLE			0x220
#define MC_OUT_Y			0x224
#define MC_OUT_C			0x228
#define MC_STRIDE_MBS			0x22c
#define MC_PP_DBLK_MODE			0x238	/* bit 0: chroma, bit 1: luma */
#define MC_PP_WB_BY_POST		0x250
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
#define MC_MODE_CTL			0x5e4	/* bit 12: merge DRAM requests */
#define MC_NBM_CTRL			0x768	/* bits 2:0: as MC_ADDR_SWAP */
#define MC_PIC_END			0x850
#define MC_PIC_START			0x854
#define MC_PIC_RANGE_EN			0x858
#define MC_UNK_920			0x920	/* bit 24 clear: compact fields */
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
#define AVC_P_REF(i)			(0xa8 + 4 * (i))
#define AVC_B0_REF(i)			(0x128 + 4 * (i))
#define AVC_B1_REF(i)			(0x1a8 + 4 * (i))
#define AVC_P_LIST_INIT			0x228
#define AVC_REORDER			0x22c
#define AVC_PRED_WEIGHT			0x230
#define AVC_CABAC_INIT			0x234
#define AVC_DEC_START			0x238
#define AVC_UE				0x23c
#define AVC_SE				0x240
#define AVC_STATUS			0x25c	/* bit 25: stalled */
#define AVC_PIC_DONE			0x278
#define AVC_ERR_MASK			0x280
#define AVC_ERR_STATUS			0x284
#define AVC_SHIFTER_INIT		0x28c
#define AVC_RM03			0x2c8	/* bit 11: found an 03 byte */
#define AVC_UNK_2D0			0x2d0
#define AVC_UNK_2D4			0x2d4
#define AVC_START_CODE_SEARCH		0x2d8

/* VDEC_AV: AVC_MV */
#define MV_P_REF(i)			(8 * (i))
#define MV_B0_REF(i)			(0x80 + 8 * (i))
#define MV_B1_REF(i)			(0x100 + 8 * (i))
#define MV_COL_BUF(i)			(0x180 + 4 * (i))
#define MV_CUR_POC			0x200
#define MV_CUR_POC_TOP			0x204
#define MV_CUR_POC_BOTTOM		0x208
#define MV_CUR_BUF			0x20c
#define MV_REDUCE_BMV			0x220

#define AVC_CFG_VAL			0xae00e007
#define POC_MASK			GENMASK(17, 0)
#define PIC_NUM_MASK			GENMASK(18, 0)
#define REF_LONG_TERM			BIT(19)
#define MV_REF_LONG_TERM		BIT(20)
#define MV_REF_TOP_FIRST		BIT(21)
#define MV_REF_BOTTOM			BIT(22)
#define MV_REF_ID_SHIFT			23

/* Working buffer sizes from the vendor HAL (independent of resolution) */
#define VLD_WORKBUF_SZ			0x8000
#define MC_WORKBUF0_SZ			0xf000
#define MC_WORKBUF1_SZ			0x1e000

/* The vendor HAL marks the end of the slice data with an AUD NAL. */
static const u8 vdec_h264_hal_end_marker[] = { 0, 0, 0, 1, 9 };
/* Room after the slice data: end marker, ring end slack (0x100), alignment */
#define BS_PAD				0x200

#define POLL_TIMEOUT_US			10000
/* The vendor HAL gives the hardware slice header parsers 1.5 ms. */
#define PARSE_TIMEOUT_US		1500

/**
 * struct vdec_h264_hal_slice - slice header fields parsed by the hardware
 * @nal_ref_idc: nal_ref_idc of the slice NAL unit
 * @idr: the slice NAL unit type is 5
 * @first_mb: first_mb_in_slice
 * @slice_type: slice_type (0..9)
 * @frame_num: frame_num
 * @direct_spatial: direct_spatial_mv_pred_flag
 * @num_ref_l0: num_ref_idx_l0_active_minus1
 * @num_ref_l1: num_ref_idx_l1_active_minus1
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
	bool direct_spatial;
	u32 num_ref_l0;
	u32 num_ref_l1;
	u32 cabac_init_idc;
	s32 qp_delta;
	u32 dbk_idc;
	s32 alpha;
	s32 beta;
};

/**
 * struct vdec_h264_hal_ref - a picture as the reference list registers see it
 * @y: luma address, the chroma follows at the MC 0x55c offset
 * @mv: motion vector buffer address
 * @id: hardware picture slot; the hardware matches co-located references by it
 * @lt: long-term reference
 * @pic_num: FrameNumWrap, or LongTermFrameIdx for a long-term reference
 * @top_poc: TopFieldOrderCnt
 * @bot_poc: BottomFieldOrderCnt
 */
struct vdec_h264_hal_ref {
	u32 y;
	u32 mv;
	u32 id;
	bool lt;
	s32 pic_num;
	s32 top_poc;
	s32 bot_poc;
};

/**
 * struct vdec_h264_hal_inst - decoder instance
 * @ctx: mtk v4l2 context
 * @vld_buf: VLD working buffer (VLD_TOP 0x28)
 * @mc_buf0: MC working buffer (MC 0xa20)
 * @mc_buf1: MC working buffer (MC 0xa24)
 * @mv_buf: motion vector buffer of each CAPTURE buffer, by index
 * @slot: hardware picture slot + 1 for each live CAPTURE buffer
 * @cur: the picture being decoded
 * @p_list: initial P reference list
 * @b0_list: initial B list 0
 * @b1_list: initial B list 1
 * @num_refs: number of entries in each list
 * @bs_buf: bitstream DMA buffer, the slices of a picture and the end marker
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
	struct mtk_vcodec_mem mv_buf[VB2_MAX_FRAME];
	u8 slot[VB2_MAX_FRAME];
	struct vdec_h264_hal_ref cur;
	struct vdec_h264_hal_ref p_list[V4L2_H264_NUM_DPB_ENTRIES];
	struct vdec_h264_hal_ref b0_list[V4L2_H264_NUM_DPB_ENTRIES];
	struct vdec_h264_hal_ref b1_list[V4L2_H264_NUM_DPB_ENTRIES];
	unsigned int num_refs;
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
	hal_write(inst, VDEC_MISC, MISC_UNK_178, 0xfffffe60);
	hal_write(inst, VDEC_MISC, MISC_SRST, 0);
	hal_write(inst, VDEC_MISC, MISC_SYS_SEL, 2);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);
	mtk_vcodec_write_vdecsys(ctx, SYS_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 0x10);
	hal_write(inst, VDEC_MISC, MISC_UNK_160, 0x65ff10);
}

/* Point the bitstream DMA and the shifter at the start of the buffer. */
static int hal_init_shifter(struct vdec_h264_hal_inst *inst, u32 bs, u32 end)
{
	u32 val;
	int ret;

	hal_write(inst, VDEC_LD, VLD_RDY_SWITCH, 0x40000);
	hal_write(inst, VDEC_AD, AVC_CFG, AVC_CFG_VAL);
	hal_set_bits(inst, VDEC_TOP, TOP_TIMEOUT_SW, 1);
	hal_write(inst, VDEC_CM, MC_OPBUF, 6);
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
	hal_write(inst, VDEC_LD, VLD_BS_SPEEDUP, 0);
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
			    !(hal_read(inst, VDEC_AD, AVC_RM03) & BIT(11))) {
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

/*
 * Parse the slice header up to ref_pic_list_modification(). Returns 1 for a
 * redundant slice, which a decoder may ignore when it has the primary one.
 */
static int hal_parse_slice_head(struct vdec_h264_hal_inst *inst,
				const struct v4l2_ctrl_h264_sps *sps,
				const struct v4l2_ctrl_h264_pps *pps,
				struct vdec_h264_hal_slice *sh)
{
	bool field_pic = false;
	u32 type;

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
	if ((pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT) && hal_ue(inst))
		return 1;

	if (field_pic) {
		mtk_vdec_err(inst->ctx, "field pictures are not supported");
		return -EINVAL;
	}
	type = sh->slice_type % 5;
	if (sh->slice_type > 9 || type == V4L2_H264_SLICE_TYPE_SP ||
	    type == V4L2_H264_SLICE_TYPE_SI) {
		mtk_vdec_err(inst->ctx, "slice type %u is not supported", sh->slice_type);
		return -EINVAL;
	}

	if (type == V4L2_H264_SLICE_TYPE_B)
		sh->direct_spatial = hal_bits(inst, 1);
	sh->num_ref_l0 = pps->num_ref_idx_l0_default_active_minus1;
	sh->num_ref_l1 = pps->num_ref_idx_l1_default_active_minus1;
	if (type != V4L2_H264_SLICE_TYPE_I && hal_bits(inst, 1)) {
		sh->num_ref_l0 = hal_ue(inst);
		if (type == V4L2_H264_SLICE_TYPE_B)
			sh->num_ref_l1 = hal_ue(inst);
	}
	/* parseSliceHeaderHW clamps the counts to the 5-bit register fields. */
	sh->num_ref_l0 = min(sh->num_ref_l0, 31U);
	sh->num_ref_l1 = type == V4L2_H264_SLICE_TYPE_B ? min(sh->num_ref_l1, 31U) : 0;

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

	sh->cabac_init_idc = 0;
	if ((pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) &&
	    sh->slice_type % 5 != V4L2_H264_SLICE_TYPE_I)
		sh->cabac_init_idc = hal_ue(inst);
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

/* Picture number register of a list entry (AVC_VLD 0xa8, 0x128, 0x1a8) */
static u32 hal_ref_pic_num(const struct vdec_h264_hal_ref *r)
{
	return (r->pic_num & PIC_NUM_MASK) | (r->lt ? REF_LONG_TERM : 0);
}

/*
 * Field word of a list entry (AVC_MV 0x0, 0x80, 0x100). The B lists add the
 * POC of the field, the P list does not (H264_HAL_SetPRefPicListReg,
 * H264_HAL_SetBRefPicListReg). Bits 18 and 19 flag MBAFF and field
 * pictures, which are not supported.
 */
static u32 hal_ref_field(const struct vdec_h264_hal_ref *r, bool bottom)
{
	u32 val = r->id << MV_REF_ID_SHIFT;

	if (bottom)
		val |= MV_REF_BOTTOM;
	if (r->lt)
		val |= MV_REF_LONG_TERM;
	if (r->top_poc <= r->bot_poc)
		val |= MV_REF_TOP_FIRST;

	return val;
}

/* H264_HAL_SetPRefPicListReg for a frame */
static void hal_set_p_ref(struct vdec_h264_hal_inst *inst, int i,
			  const struct vdec_h264_hal_ref *r)
{
	hal_write(inst, VDEC_CM, MC_P_REF_Y(i), r->y);
	hal_write(inst, VDEC_AD, AVC_P_REF(i), hal_ref_pic_num(r));
	hal_write(inst, VDEC_AV, MV_P_REF(i), hal_ref_field(r, false));
	hal_write(inst, VDEC_AV, MV_P_REF(i) + 4, hal_ref_field(r, true));
}

/* H264_HAL_SetBRefPicListReg for a frame: entry i of both lists */
static void hal_set_b_ref(struct vdec_h264_hal_inst *inst, int i,
			  const struct vdec_h264_hal_ref *r0,
			  const struct vdec_h264_hal_ref *r1, bool direct_8x8)
{
	hal_write(inst, VDEC_CM, MC_B0_REF_Y(i), r0->y);
	hal_write(inst, VDEC_AD, AVC_B0_REF(i), hal_ref_pic_num(r0));
	hal_write(inst, VDEC_AV, MV_B0_REF(i),
		  hal_ref_field(r0, false) | (r0->top_poc & POC_MASK));
	hal_write(inst, VDEC_AV, MV_B0_REF(i) + 4,
		  hal_ref_field(r0, true) | (r0->bot_poc & POC_MASK));

	hal_write(inst, VDEC_CM, MC_B1_REF_Y(i), r1->y);
	hal_write(inst, VDEC_AD, AVC_B1_REF(i), hal_ref_pic_num(r1));
	hal_write(inst, VDEC_AV, MV_B1_REF(i),
		  hal_ref_field(r1, false) | (r1->top_poc & POC_MASK));
	hal_write(inst, VDEC_AV, MV_B1_REF(i) + 4,
		  hal_ref_field(r1, true) | (r1->bot_poc & POC_MASK));

	/* Co-located motion vectors of the list 1 picture, top then bottom */
	hal_write(inst, VDEC_AV, MV_COL_BUF(2 * i), r1->mv >> 4);
	hal_write(inst, VDEC_AV, MV_COL_BUF(2 * i + 1), (r1->mv >> 4) + (direct_8x8 ? 2 : 4));
}

/*
 * H264_HAL_WriteScalingList: lists 0-5 (4x4) are at 16 * i in the scaling
 * list SRAM, list 6 (8x8 intra Y) at 0x60 and 7 (8x8 inter Y) at 0xa0. A
 * word holds four coefficients in raster order, the first one in bits
 * 31:24 (Set_ScalingList stores the parsed lists in raster order, like the
 * V4L2 control).
 */
static void hal_write_scaling_list(struct vdec_h264_hal_inst *inst, unsigned int i,
				   const u8 *list, unsigned int len)
{
	u32 addr = i < 6 ? 16 * i : 0x60 + 0x40 * (i - 6);
	unsigned int j;

	for (j = 0; j < len; j += 4) {
		hal_write(inst, VDEC_LD, VLD_SCALING_ADDR, addr + j + 0x200);
		hal_write(inst, VDEC_LD, VLD_SCALING_DATA, get_unaligned_be32(list + j));
		hal_write(inst, VDEC_LD, VLD_SCALING_ADDR, addr + j + 0x100);
	}
}

/* Vdec_Drv_setDecPicInfo: reference lists, POC, SPS, PPS and slice registers */
static void hal_set_pic_info(struct vdec_h264_hal_inst *inst,
			     const struct v4l2_ctrl_h264_sps *sps,
			     const struct v4l2_ctrl_h264_pps *pps,
			     const struct v4l2_ctrl_h264_decode_params *dec,
			     const struct v4l2_ctrl_h264_scaling_matrix *scaling,
			     const struct vdec_h264_hal_slice *sh)
{
	bool direct_8x8 = sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE;
	u32 y_addr = inst->cur.y;
	u32 mv = inst->cur.mv >> 4;
	u32 val;
	int i;

	/* H264_HAL_InitPRefList */
	hal_write(inst, VDEC_CM, MC_P_REF_VALID, 0);
	hal_write(inst, VDEC_AD, AVC_P_LIST_INIT, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_P_LIST_INIT), val, !(val & BIT(0)),
			       0, POLL_TIMEOUT_US))
		mtk_vdec_err(inst->ctx, "P list init timeout");
	hal_write(inst, VDEC_AD, AVC_MAX_PIC_NUM, 1 << (sps->log2_max_frame_num_minus4 + 4));
	hal_write(inst, VDEC_AD, AVC_CUR_PIC_NUM, sh->frame_num);
	/* H264_HAL_SetPRefPicListReg_Extra: unused entries point at valid memory */
	for (i = 0; i < 32; i++) {
		hal_write(inst, VDEC_CM, MC_P_REF_Y(i), y_addr);
		hal_write(inst, VDEC_AV, MV_COL_BUF(i), mv);
	}
	for (i = 0; i < inst->num_refs; i++)
		hal_set_p_ref(inst, i, &inst->p_list[i]);

	/* H264_HAL_SetPOC */
	hal_write(inst, VDEC_AV, MV_CUR_POC_TOP, dec->top_field_order_cnt & POC_MASK);
	hal_write(inst, VDEC_AV, MV_CUR_POC_BOTTOM, dec->bottom_field_order_cnt & POC_MASK);
	hal_write(inst, VDEC_AV, MV_CUR_POC,
		  min(dec->top_field_order_cnt, dec->bottom_field_order_cnt) & POC_MASK);

	/* H264_HAL_InitBRefList, H264_HAL_SetBRefPicListReg_Extra */
	hal_write(inst, VDEC_CM, MC_B0_REF_VALID, 0);
	hal_write(inst, VDEC_CM, MC_B1_REF_VALID, 0);
	for (i = 0; i < 32; i++) {
		hal_write(inst, VDEC_CM, MC_B0_REF_Y(i), y_addr);
		hal_write(inst, VDEC_CM, MC_B1_REF_Y(i), y_addr);
	}
	/*
	 * The vendor HAL swaps the first two list 1 entries when the lists are
	 * equal (H264_HAL_B1ListSwap); v4l2_h264_build_b_ref_lists() did it.
	 */
	for (i = 0; i < inst->num_refs; i++)
		hal_set_b_ref(inst, i, &inst->b0_list[i], &inst->b1_list[i], direct_8x8);

	/*
	 * The control holds the lists that apply after the fall-back rules,
	 * so all eight are written and flagged as present (AVC_VLD 0x94 bits
	 * 10-17), which the vendor HAL does for lists that come from the
	 * bitstream.
	 */
	if (scaling) {
		for (i = 0; i < 6; i++)
			hal_write_scaling_list(inst, i, scaling->scaling_list_4x4[i], 16);
		for (i = 0; i < 2; i++)
			hal_write_scaling_list(inst, 6 + i, scaling->scaling_list_8x8[i], 64);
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
	hal_write(inst, VDEC_AD, AVC_PPS2,
		  pps->num_ref_idx_l0_default_active_minus1 |
		  pps->num_ref_idx_l1_default_active_minus1 << 5 |
		  (scaling ? GENMASK(18, 10) : 0));

	/* H264_HAL_SetSHDRAVLD1 */
	val = hal_read(inst, VDEC_AD, AVC_SLICE0);
	hal_write(inst, VDEC_AD, AVC_SLICE0, (val & 0xfffe0000) | (sh->first_mb & 0x1fff));
	val = hal_read(inst, VDEC_AD, AVC_SLICE1);
	hal_write(inst, VDEC_AD, AVC_SLICE1,
		  (val & 0x1fff) | (sh->slice_type & 0xf) << 13 |
		  sh->direct_spatial << 19 | sh->num_ref_l0 << 20 | sh->num_ref_l1 << 25);
}

/*
 * Let the hardware parse ref_pic_list_modification() and pred_weight_table()
 * from the bitstream and apply them (Vdec_Drv_Ref_Pic_List_Reordering,
 * H264_HAL_Reording, H264_HAL_PredWeightTable). Each register reads non-zero
 * when the parser is done.
 */
static int hal_parse_ref_lists(struct vdec_h264_hal_inst *inst,
			       const struct v4l2_ctrl_h264_pps *pps,
			       const struct vdec_h264_hal_slice *sh)
{
	u32 type = sh->slice_type % 5;
	u32 val;

	if (type == V4L2_H264_SLICE_TYPE_I)
		return 0;

	hal_write(inst, VDEC_AD, AVC_REORDER, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_REORDER), val, val,
			       0, PARSE_TIMEOUT_US)) {
		mtk_vdec_err(inst->ctx, "ref_pic_list_modification parse timeout");
		return -ETIMEDOUT;
	}

	if (!(type == V4L2_H264_SLICE_TYPE_P && (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED)) &&
	    !(type == V4L2_H264_SLICE_TYPE_B && pps->weighted_bipred_idc == 1))
		return 0;

	/*
	 * The vendor HAL then writes the old MISC 0xf0 value with bit 0 cleared
	 * to AVC_VLD 0xf0, which is P list entry 18 (fields only). That looks
	 * like a slip; MISC 0xf0 bit 0 is set again before the decode starts.
	 */
	hal_set_bits(inst, VDEC_MISC, MISC_LAT_BUF_BYPASS, 1);
	hal_write(inst, VDEC_AD, AVC_PRED_WEIGHT, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_PRED_WEIGHT), val, val,
			       0, PARSE_TIMEOUT_US)) {
		mtk_vdec_err(inst->ctx, "pred_weight_table parse timeout");
		return -ETIMEDOUT;
	}

	return 0;
}

static int hal_dec_start(struct vdec_h264_hal_inst *inst,
			 const struct v4l2_ctrl_h264_sps *sps,
			 const struct v4l2_ctrl_h264_pps *pps,
			 const struct vdec_h264_hal_slice *sh)
{
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	u32 w = (sps->pic_width_in_mbs_minus1 + 1) * 16;
	u32 h_mbs = (sps->pic_height_in_map_units_minus1 + 1) *
		    (sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY ? 1 : 2);
	u32 h = h_mbs * 16;
	u32 y = inst->cur.y, c = y + pic->fb_sz[0];
	u32 end = c + pic->fb_sz[1];
	u32 mv_lo = inst->cur.mv, mv_hi = inst->cur.mv;
	u32 val;
	int i;

	/*
	 * The vendor HAL only sets bit 5 with direct_8x8_inference_flag, on
	 * hardware fresh from a power-up. Clear it for streams without.
	 */
	val = hal_read(inst, VDEC_AV, MV_REDUCE_BMV) & ~0x20;
	if (sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)
		val |= 0x20;
	hal_write(inst, VDEC_AV, MV_REDUCE_BMV, val);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 3);
	hal_write(inst, VDEC_CM, MC_ADDR_SWAP, 4);
	hal_write(inst, VDEC_TOP, TOP_BUSY_THR, 0xffffffff);
	hal_write(inst, VDEC_CM, MC_PIC_W, w);
	hal_write(inst, VDEC_CM, MC_PIC_H, h);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 0x10);
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE, w | h << 16);
	hal_write(inst, VDEC_AD, AVC_ERR_MASK, 0xbfdfb0f7);
	hal_write(inst, VDEC_CM, MC_PP_ENABLE, 1);
	hal_write(inst, VDEC_CM, MC_OUT_Y, y >> 9);
	hal_write(inst, VDEC_CM, MC_OUT_C, c >> 8);
	hal_write(inst, VDEC_CM, MC_PP_WB_BY_POST, 1);
	hal_write(inst, VDEC_CM, MC_PP_DBLK_MODE, 3);
	hal_write(inst, VDEC_CM, MC_W_MBS_M1, sps->pic_width_in_mbs_minus1);
	hal_write(inst, VDEC_CM, MC_H_MBS_M1, h_mbs - 1);
	/* MM21 rows are buf_w bytes long: the vendor "stride override" */
	hal_write(inst, VDEC_CM, MC_STRIDE_MBS, pic->buf_w / 16);
	hal_write(inst, VDEC_CM, MC_PIC_END, end >> 4);
	hal_write(inst, VDEC_CM, MC_PIC_START, y >> 4);
	hal_write(inst, VDEC_CM, MC_PIC_RANGE_EN, 1);
	hal_write(inst, VDEC_CM, MC_MODE_CTL, 0x20000);
	hal_write(inst, VDEC_CM, MC_Y_ADDR, y);
	hal_write(inst, VDEC_CM, MC_C_OFFSET, pic->fb_sz[0]);
	hal_write(inst, VDEC_CM, MC_STRIDE_MBS2, pic->buf_w / 16);
	hal_write(inst, VDEC_AD, AVC_RM03, 0xf9040039);
	hal_write(inst, VDEC_AV, MV_CUR_BUF, inst->cur.mv >> 4);
	hal_write(inst, VDEC_AD, AVC_SLICE2,
		  (sh->qp_delta & 0x7f) | (sh->dbk_idc & 3) << 7 |
		  (sh->alpha & 0xf) << 9 | (sh->beta & 0xf) << 13 |
		  (sh->nal_ref_idc & 3) << 17 | sh->idr << 19 |
		  (sh->cabac_init_idc & 3) << 20);
	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE)
		hal_write(inst, VDEC_AD, AVC_CABAC_INIT, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_AD, AVC_STATUS), val, !(val & BIT(25)),
			       0, POLL_TIMEOUT_US)) {
		mtk_vdec_err(inst->ctx, "AVC_VLD 0x25c stays busy: 0x%08x", val);
		return -ETIMEDOUT;
	}
	hal_set_bits(inst, VDEC_CM, MC_MODE_CTL, 0x1000);
	/* Progressive (frame) picture */
	hal_set_bits(inst, VDEC_CM, MC_UNK_920, BIT(24));
	val = hal_read(inst, VDEC_CM, MC_NBM_CTRL);
	hal_write(inst, VDEC_CM, MC_NBM_CTRL, (val & ~7) | 4);
	hal_set_bits(inst, VDEC_MISC, MISC_LAT_BUF_BYPASS, 1);
	hal_write(inst, VDEC_TOP, TOP_TOTAL_MBS, (sps->pic_width_in_mbs_minus1 + 1) * h_mbs);
	hal_write(inst, VDEC_TOP, TOP_TIMEOUT_THR, 0xffffffff);
	hal_write(inst, VDEC_CM, MC_WORKBUF0, inst->mc_buf0.dma_addr);
	hal_write(inst, VDEC_CM, MC_WORKBUF1, inst->mc_buf1.dma_addr);
	hal_write(inst, VDEC_AD, AVC_UNK_2D0, 0x101);
	hal_write(inst, VDEC_AD, AVC_UNK_2D4, 0xc210);
	hal_set_bits(inst, VDEC_MISC, MISC_DRAM_RANGE_EN, 1);
	hal_write(inst, VDEC_MISC, MISC_CUR_PIC_START, y);
	hal_write(inst, VDEC_MISC, MISC_CUR_PIC_END, end);
	/* The vendor HAL covers all of its motion vector buffers. */
	for (i = 0; i < inst->num_refs; i++) {
		mv_lo = min(mv_lo, inst->b1_list[i].mv);
		mv_hi = max(mv_hi, inst->b1_list[i].mv);
	}
	hal_write(inst, VDEC_MISC, MISC_MV_START, mv_lo);
	hal_write(inst, VDEC_MISC, MISC_MV_END,
		  mv_hi + mtk_vdec_h264_get_mv_buf_size(pic->buf_w, pic->buf_h));
	hal_write(inst, VDEC_AD, AVC_CFG, AVC_CFG_VAL);
	hal_write(inst, VDEC_AD, AVC_DEC_START, 1);

	return 0;
}

/*
 * Stop a decoder that did not finish. The safe break (H264_HAL_SafeBreak)
 * lets it complete its outstanding bus transactions, MISC 0x104 bits 0 and 4
 * report it idle, before the VLD reset of H264_HAL_ResetForError, so that no
 * DMA runs on into buffers that go back to user space or get freed.
 */
static void hal_recover(struct vdec_h264_hal_inst *inst)
{
	u32 val;

	hal_set_bits(inst, VDEC_MISC, MISC_SAFE_BREAK, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_MISC, MISC_SAFE_BREAK_STATUS), val,
			       (val & 0x11) == 0x11, 0, POLL_TIMEOUT_US))
		mtk_vdec_err(inst->ctx, "safe break timeout: 0x%08x", val);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x101);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);

	/*
	 * The vendor driver powers the decoder down after every slice, which
	 * also ends the safe break; here it stays powered. Acknowledge a
	 * decode-done interrupt that may be pending (as the ISR does) and
	 * forget an interrupt that came too late, so that the next run does
	 * not complete on a stale one.
	 */
	val = hal_read(inst, VDEC_MISC, MISC_SAFE_BREAK);
	hal_write(inst, VDEC_MISC, MISC_SAFE_BREAK, val & ~1);
	hal_set_bits(inst, VDEC_MISC, MISC_IRQ_STATUS, 0x11);
	val = hal_read(inst, VDEC_MISC, MISC_IRQ_STATUS);
	hal_write(inst, VDEC_MISC, MISC_IRQ_STATUS, val & ~0x10);
	inst->ctx->int_cond[MTK_VDEC_CORE] = 0;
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
	int i;

	mtk_vcodec_mem_free(inst->ctx, &inst->vld_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->mc_buf0);
	mtk_vcodec_mem_free(inst->ctx, &inst->mc_buf1);
	for (i = 0; i < ARRAY_SIZE(inst->mv_buf); i++)
		if (inst->mv_buf[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);
	if (inst->bs_buf.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	kvfree(inst->nal_buf);
	kfree(inst);
}

/* Describe a CAPTURE buffer, allocating its motion vector buffer if needed. */
static int hal_get_pic(struct vdec_h264_hal_inst *inst, struct vb2_buffer *vb,
		       struct vdec_h264_hal_ref *r)
{
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	struct mtk_vcodec_mem *mv;
	int err;

	/*
	 * The hardware writes and reads fb_sz[0] + fb_sz[1] bytes from the
	 * luma address. The stateless OUTPUT format, and with it the picture
	 * info, may change while CAPTURE buffers of the old size exist.
	 */
	if (vb->index >= ARRAY_SIZE(inst->mv_buf) || !inst->slot[vb->index] ||
	    vb2_plane_size(vb, 0) < pic->fb_sz[0] + pic->fb_sz[1])
		return -EINVAL;

	mv = &inst->mv_buf[vb->index];
	err = vdec_h264_hal_alloc(inst, mv, mtk_vdec_h264_get_mv_buf_size(pic->buf_w,
									  pic->buf_h));
	if (err)
		return err;

	r->y = vb2_dma_contig_plane_dma_addr(vb, 0);
	r->mv = mv->dma_addr;
	r->id = inst->slot[vb->index] - 1;

	return 0;
}

/* Keep the current picture and its DPB in the 17 hardware picture slots. */
static int hal_setup_slots(struct vdec_h264_hal_inst *inst,
			   const struct v4l2_ctrl_h264_decode_params *dec,
			   struct vb2_buffer *dst)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(inst->ctx->m2m_ctx);
	u64 bufs = BIT_ULL(dst->index);
	unsigned int i;

	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		struct vb2_buffer *vb;

		if (!(dec->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;
		vb = vb2_find_buffer(vq, dec->dpb[i].reference_ts);
		if (vb)
			bufs |= BIT_ULL(vb->index);
	}
	return mtk_vdec_hal_map_slots(inst->slot, bufs);
}

/* Build the initial reference lists of the frame from the DPB (8.2.4.2). */
static int hal_setup_refs(struct vdec_h264_hal_inst *inst,
			  const struct v4l2_ctrl_h264_decode_params *dec,
			  const struct v4l2_ctrl_h264_sps *sps,
			  struct vb2_buffer *dst)
{
	struct v4l2_h264_reference p[V4L2_H264_REF_LIST_LEN];
	struct v4l2_h264_reference b0[V4L2_H264_REF_LIST_LEN];
	struct v4l2_h264_reference b1[V4L2_H264_REF_LIST_LEN];
	const struct v4l2_h264_reference *lists[] = { p, b0, b1 };
	struct vdec_h264_hal_ref *out[] = { inst->p_list, inst->b0_list, inst->b1_list };
	struct vdec_h264_hal_ref refs[V4L2_H264_NUM_DPB_ENTRIES];
	struct v4l2_h264_reflist_builder builder;
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(inst->ctx->m2m_ctx);
	unsigned int i, l;
	int err;

	err = hal_setup_slots(inst, dec, dst);
	if (err)
		return err;
	err = hal_get_pic(inst, dst, &inst->cur);
	if (err)
		return err;

	v4l2_h264_init_reflist_builder(&builder, dec, sps, dec->dpb);
	for (i = 0; i < V4L2_H264_NUM_DPB_ENTRIES; i++) {
		const struct v4l2_h264_dpb_entry *e = &dec->dpb[i];
		struct vb2_buffer *vb;

		if (!(e->flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;

		/*
		 * A reference that is gone points at the picture being decoded,
		 * so that the hardware reads valid memory.
		 */
		refs[i] = inst->cur;
		vb = vb2_find_buffer(vq, e->reference_ts);
		if (!vb || hal_get_pic(inst, vb, &refs[i]))
			mtk_vdec_err(inst->ctx, "reference %u (ts %llu) is missing",
				     i, e->reference_ts);
		refs[i].lt = builder.refs[i].longterm;
		refs[i].pic_num = builder.refs[i].frame_num;
		refs[i].top_poc = builder.refs[i].top_field_order_cnt;
		refs[i].bot_poc = builder.refs[i].bottom_field_order_cnt;
	}

	/* One entry per DPB frame: field pictures, two per frame, are rejected earlier. */
	if (WARN_ON(builder.num_valid > ARRAY_SIZE(inst->p_list)))
		return -EINVAL;

	v4l2_h264_build_p_ref_list(&builder, p);
	v4l2_h264_build_b_ref_lists(&builder, b0, b1);
	inst->num_refs = builder.num_valid;
	for (l = 0; l < ARRAY_SIZE(lists); l++)
		for (i = 0; i < inst->num_refs; i++)
			out[l][i] = refs[lists[l][i].index];

	return 0;
}

/*
 * Decode the picture whose slice NAL units are the first @len bytes of the
 * bitstream buffer. Like the vendor HAL (handleSLICENALU), the CPU parses the
 * first slice header and the hardware all following ones: it runs through
 * the slices up to the end marker and raises the interrupt when the picture
 * is complete.
 */
static int vdec_h264_hal_decode_pic(struct vdec_h264_hal_inst *inst,
				    const struct v4l2_ctrl_h264_sps *sps,
				    const struct v4l2_ctrl_h264_pps *pps,
				    const struct v4l2_ctrl_h264_decode_params *dec,
				    const struct v4l2_ctrl_h264_scaling_matrix *scaling,
				    size_t len)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	struct vdec_h264_hal_slice sh = {};
	u32 bs = inst->bs_buf.dma_addr;
	int err;

	memcpy(inst->bs_buf.va + len, vdec_h264_hal_end_marker,
	       sizeof(vdec_h264_hal_end_marker));

	hal_reset(inst);
	err = hal_init_shifter(inst, bs, bs + len + sizeof(vdec_h264_hal_end_marker) + 0x100);
	if (!err)
		err = hal_find_slice(inst, &sh);
	if (!err)
		err = hal_parse_slice_head(inst, sps, pps, &sh);
	if (err > 0)
		return 0;
	if (err)
		goto out;

	mtk_vdec_debug(ctx, "slice: ref_idc %u idr %d first_mb %u type %u frame_num %u",
		       sh.nal_ref_idc, sh.idr, sh.first_mb, sh.slice_type, sh.frame_num);
	if (sh.frame_num != dec->frame_num || sh.nal_ref_idc != dec->nal_ref_idc ||
	    sh.idr != !!(dec->flags & V4L2_H264_DECODE_PARAM_FLAG_IDR_PIC))
		mtk_vdec_err(ctx, "hardware slice parse disagrees with decode params");

	hal_set_pic_info(inst, sps, pps, dec, scaling, &sh);
	err = hal_parse_ref_lists(inst, pps, &sh);
	if (!err)
		err = hal_parse_slice_tail(inst, pps, &sh);
	if (err)
		goto out;

	mtk_vdec_debug(ctx, "slice: qp_delta %d dbk %u alpha %d beta %d",
		       sh.qp_delta, sh.dbk_idc, sh.alpha, sh.beta);
	err = hal_dec_start(inst, sps, pps, &sh);
	if (err)
		goto out;

	if (mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					 WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE)) {
		hal_check_result(inst);
		err = -ETIMEDOUT;
		goto out;
	}

	return hal_check_result(inst);

out:
	/* A timed out step may have left the decoder or its DMA running. */
	if (err == -ETIMEDOUT)
		hal_recover(inst);
	return err;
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
	const struct v4l2_ctrl_h264_scaling_matrix *scaling = NULL;
	const struct v4l2_ctrl_h264_decode_params *dec;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	struct mtk_video_dec_buf *src_buf, *dst_buf;
	struct vdec_fb *fb;
	size_t plane_sz, pos, next, len = 0;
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
	    pps->num_slice_groups_minus1) {
		mtk_vdec_err(ctx, "unsupported stream: sps flags 0x%x pps flags 0x%x",
			     sps->flags, pps->flags);
		return -EINVAL;
	}
	/*
	 * Only frame pictures are supported, and their reference lists hold
	 * one entry per DPB frame; those of a field picture can hold two.
	 */
	if (dec->flags & (V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC |
			  V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD)) {
		mtk_vdec_err(ctx, "field pictures are not supported");
		return -EINVAL;
	}
	if (pps->flags & V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT) {
		scaling = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_H264_SCALING_MATRIX);
		if (IS_ERR(scaling))
			return PTR_ERR(scaling);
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

	err = hal_setup_refs(inst, dec, sps, &dst_buf->m2m_buf.vb.vb2_buf);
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

	/*
	 * Gather the slice NAL units of the picture one after the other, as
	 * Vdec_Drv_H264_decode does before it hands the picture to
	 * handleSLICENALU.
	 */
	for (pos = hal_next_start_code(buf, 0, bs->size); pos < bs->size; pos = next) {
		next = hal_next_start_code(buf, pos + 3, bs->size);
		if (pos + 3 == bs->size ||
		    (NAL_TYPE(buf[pos + 3]) != NAL_NON_IDR_SLICE &&
		     NAL_TYPE(buf[pos + 3]) != NAL_IDR_SLICE))
			continue;

		memcpy(inst->bs_buf.va + len, buf + pos, next - pos);
		len += next - pos;
		/*
		 * The PPS registers have no redundant_pic_cnt_present_flag
		 * (H264_HAL_SetPPSAVLD), so the hardware cannot be expected to
		 * parse the later slice headers of such a picture. Decode the
		 * first slice only: that keeps single-slice primary pictures
		 * right and drops the redundant slices that follow them.
		 */
		if (pps->flags & V4L2_H264_PPS_FLAG_REDUNDANT_PIC_CNT_PRESENT)
			break;
	}

	if (!len) {
		mtk_vdec_err(ctx, "no slice NAL unit in the OUTPUT buffer");
		return -EINVAL;
	}

	return vdec_h264_hal_decode_pic(inst, sps, pps, dec, scaling, len);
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
