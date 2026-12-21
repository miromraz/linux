// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6797 HEVC stateless decoder backend.
 *
 * Like the H.264 backend (vdec_h264_req_hal_if.c), the CPU programs the
 * firmware-less MT6797 VDEC itself, following the vendor Android HAL
 * (libvcodecdrv.so, H265_*): per picture it resets the decoder, points the
 * bitstream DMA at the slice NAL units of the picture, walks the first slice
 * segment header through the HEVC_VLD bit reader, programs the SPS, PPS,
 * slice, reference and output registers and starts the decoder once. The
 * hardware parses ref_pic_lists_modification() and pred_weight_table() when
 * told to, and the headers of all later slice segments itself.
 *
 * HEVC register programming based on the MT6797 HEVC decoder prototype
 * (ixoo gemini-pda-mainline patch 0727, GPL-2.0-only) by Julien Etienne,
 * checked against a decompile of the vendor HAL.
 *
 * Supported: frame-based decoding with Annex-B start codes, Main profile,
 * 8-bit 4:2:0, CTB 16 to 64, single-plane MM21 output. Live CAPTURE buffers
 * are rebalanced over the 17 hardware picture slots as in ixoo v7.3.8
 * patch 0936. Hardware-verified in the prototype for I and P pictures only;
 * B pictures, weighted prediction,
 * list modification, long-term references, scaling lists, tiles and PCM
 * follow the same register model but are untested.
 */

#include <linux/iopoll.h>
#include <linux/log2.h>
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

/*
 * Names not explained by this file are those of the vendor kernel of MT6595,
 * whose decoder has the same registers. The *_UNK_* registers have no name
 * there either; they are written with the values of the vendor HAL.
 */

/* VDEC_SYS (vdecsys syscon) */
#define SYS_DCM_CON			0x18

/* VDEC_MISC */
#define MISC_IRQ_CON			0x04
#define MISC_DRAM_RANGE_EN		0x28
#define MISC_SYS_SEL			0x84
#define MISC_IRQ_STATUS			0xa4
#define MISC_SPEC_CON			0xc8
#define MISC_FUNC_CON			0xcc
#define MISC_DCM_CON			0xec
#define MISC_SRST			0xf4
#define MISC_SAFE_BREAK			0x100
#define MISC_SAFE_BREAK_STATUS		0x104
#define MISC_UNK_178			0x178	/* written along with SPEC_CON and FUNC_CON */

/* VDEC_LD: VLD, bitstream DMA */
#define VLD_PREFETCH			0x8c
#define VLD_RPTR			0xb0
#define VLD_RING_START			0xb4
#define VLD_RING_END			0xb8
#define VLD_FETCH_STATUS		0xe8
#define VLD_UNK_EC			0xec
#define VLD_BUSY			0xf4
#define VLD_SRST			0x108
#define VLD_WPTR			0x110
#define VLD_SCALING_ADDR		0x260
#define VLD_SCALING_DATA		0x264

/* VDEC_TOP: VLD_TOP */
#define TOP_PIC_SIZE_CTBS_M1		0x68
#define TOP_PIC_SIZE			0x70
#define TOP_PIC_SIZE_CTBS		0x94
#define TOP_BIT_DEPTH			0x100

/* VDEC_CM: MC */
#define MC_PIC_W			0x208
#define MC_PIC_H			0x20c
#define MC_PP_ENABLE			0x220
#define MC_OUT_Y			0x224
#define MC_OUT_C			0x228
#define MC_W_CTB_MBS			0x22c
#define MC_PP_DBLK_MODE			0x238	/* bit 0: chroma, bit 1: luma */
#define MC_PP_WB_BY_POST		0x250
#define MC_W_MBS_M1			0x260
#define MC_H_MBS_M1			0x264
#define MC_L0_Y(i)			(0x45c + 4 * (i))
#define MC_L1_Y(i)			(0x4dc + 4 * (i))
#define MC_PIC_RANGE_EN			0x858
#define MC_C_OFFSET			0x934
#define MC_STRIDE			0x980
#define MC_UFO				0xa60
#define MC_UNK_AF8			0xaf8
#define MC_UNK_B5C			0xb5c
#define MC_L0_C(i)			(0xbe0 + 4 * (i))
#define MC_L1_C(i)			(0xc60 + 4 * (i))

/* VDEC_AV: HEVC_MV */
#define MV_L0(i)			(4 * (i))
#define MV_L1(i)			(0x40 + 4 * (i))
#define MV_CUR_BUF			0x20c
#define MV_EC_IDX			0x210
#define MV_NO_BACKWARD			0x320
#define MV_LT_FLAGS			0x324
#define MV_LT_SLOTS			0x328
#define MV_L0_INFO(i)			(0x338 + 4 * (i))
#define MV_L1_INFO(i)			(0x378 + 4 * (i))

/* VDEC_PP */
#define PP_ERR_HANDLING			0x40
#define PP_SCALING_SRAM			0x504
#define PP_SCALING_EN			0x630
#define PP_SCALING_DC0			0x634
#define PP_SCALING_DC1			0x638

/* VDEC_HEVC: HEVC_VLD, bit reader and slice registers */
#define HVLD_PEEK			0x00
#define HVLD_SHIFT(n)			(4 * (n))
#define HVLD_STATUS			0x84
#define HVLD_BITCNT			0x88
#define HVLD_START			0x90
#define HVLD_CMD			0x94
#define HVLD_CMD_PWT			BIT(0)
#define HVLD_CMD_RPL			BIT(4)
#define HVLD_UE				0x98
#define HVLD_SE				0x9c
#define HVLD_SPS0			0xa0
#define HVLD_SPS1			0xa4
#define HVLD_SPS2			0xa8
#define HVLD_PPS0			0xac
#define HVLD_PPS1			0xb0
#define HVLD_TILES			0xb4
#define HVLD_PPS2			0xb8
#define HVLD_SLICE0			0xbc
#define HVLD_SLICE1			0xc0
#define HVLD_SLICE2			0xc4
#define HVLD_RPS			0xc8
#define HVLD_TOTAL_CURR			0xcc
#define HVLD_EC_LEN			0xd0
#define HVLD_ERR_HANDLING		0xd4
#define HVLD_ERR_MASK			0xe0
#define HVLD_ERR0			0xe4
#define HVLD_ERR1			0xe8
#define HVLD_NAL			0xf4
#define HVLD_LAST_CTB			0x12c
#define HVLD_TILE_COL(i)		(0x140 + 4 * (i))
#define HVLD_TILE_ROW(i)		(0x180 + 4 * (i))
#define HVLD_TILE_COL_16		0x1c0
#define HVLD_TILE_ROW_16		0x1d0

#define HEVC_NAL_IDR_W_RADL		19
#define HEVC_NAL_IDR_N_LP		20
#define HEVC_NAL_TYPE(b)		(((b) >> 1) & 0x3f)

#define HEVC_MAX_REFS			16
/* NumPicTotalCurr is at most 8 in Main; HEVC_VLD 0xcc holds 4 bits. */
#define HEVC_MAX_TOTAL_CURR		8
/* Tile bitmap words: 0x140..0x17c and 0x1c0 (rows: 0x180..0x1bc and 0x1d0) */
#define HEVC_BITMAP_WORDS		17
/* The slot id is 5 bits, programmed as slot + 1; the vendor uses 17 slots. */

/* The vendor HAL ends the picture data with this marker. */
static const u8 vdec_hevc_hal_end_marker[] = { 0, 0, 0, 1, 0xff };
/* Ring end slack after the data (vendor: +0x200) and DMA alignment */
#define BS_PAD				0x400

/* The vendor HAL polls VLD 0xf4 50000 times */
#define POLL_TIMEOUT_US			50000
/* The vendor HAL gives the hardware list and weight parsers 1.5 ms. */
#define PARSE_TIMEOUT_US		1500

/**
 * struct vdec_hevc_hal_buf - a CAPTURE buffer as the decoder sees it
 * @y: luma address
 * @c: chroma address, right after the luma (single-plane MM21)
 * @mv: motion vector buffer address
 * @poc: PicOrderCntVal
 * @slot: hardware picture slot for a live DPB buffer, undefined for other EC candidates
 * @lt: long-term reference
 */
struct vdec_hevc_hal_buf {
	u32 y;
	u32 c;
	u32 mv;
	s32 poc;
	u8 slot;
	bool lt;
};

/**
 * struct vdec_hevc_hal_slice - first slice segment header fields
 * @nal_type: nal_unit_type
 * @idr: IDR picture
 * @type: slice_type
 * @nl0: num_ref_idx_l0_active_minus1 + 1, 0 for an I slice
 * @nl1: num_ref_idx_l1_active_minus1 + 1, 0 unless a B slice
 * @tmvp: slice_temporal_mvp_enabled_flag
 * @sao_luma: slice_sao_luma_flag
 * @sao_chroma: slice_sao_chroma_flag
 * @mvd_l1_zero: mvd_l1_zero_flag
 * @cabac_init: cabac_init_flag
 * @col_l0: collocated_from_l0_flag
 * @col_ref_idx: collocated_ref_idx
 * @five_minus_merge: five_minus_max_num_merge_cand
 * @qp_delta: slice_qp_delta
 * @cb_qp_offset: slice_cb_qp_offset
 * @cr_qp_offset: slice_cr_qp_offset
 * @dbk_disabled: slice_deblocking_filter_disabled_flag
 * @beta: slice_beta_offset_div2
 * @tc: slice_tc_offset_div2
 * @lf_across_slices: slice_loop_filter_across_slices_enabled_flag
 * @rps_count: NumDeltaPocs of an explicit, non-predicted slice RPS, or -1
 * @rps_ref_ndp: NumDeltaPocs[RefRpsIdx] of a predicted slice RPS
 * @nlt_sps: num_long_term_sps
 * @nlt_pics: num_long_term_pics
 */
struct vdec_hevc_hal_slice {
	u32 nal_type;
	bool idr;
	u32 type;
	u32 nl0;
	u32 nl1;
	bool tmvp;
	bool sao_luma;
	bool sao_chroma;
	bool mvd_l1_zero;
	bool cabac_init;
	bool col_l0;
	u32 col_ref_idx;
	u32 five_minus_merge;
	s32 qp_delta;
	s32 cb_qp_offset;
	s32 cr_qp_offset;
	bool dbk_disabled;
	s32 beta;
	s32 tc;
	bool lf_across_slices;
	int rps_count;
	u32 rps_ref_ndp;
	u32 nlt_sps;
	u32 nlt_pics;
};

/**
 * struct vdec_hevc_hal_inst - decoder instance
 * @ctx: mtk v4l2 context
 * @bs_buf: bitstream DMA buffer, the slices of a picture and the end marker
 * @nal_buf: cached copy of the OUTPUT buffer, searched for slices
 * @nal_buf_sz: size of @nal_buf
 * @mv_buf: motion vector buffer of each CAPTURE buffer, by index
 * @slot: hardware picture slot + 1 for each live CAPTURE buffer
 * @cur_index: VB2 index of the current picture
 * @held: CAPTURE buffers holding a decoded picture, by index
 * @poc: POC last decoded into each CAPTURE buffer
 * @last_rps_count: HEVC_VLD 0xc8[13:8], kept across pictures
 * @sps: SPS control of the picture
 * @pps: PPS control of the picture
 * @dec: decode parameters control of the picture
 * @sh: first slice segment header of the picture
 * @ctb_log2: CtbLog2SizeY
 * @ctb: CtbSizeY
 * @w: picture width in luma samples
 * @h: picture height in luma samples
 * @wc: PicWidthInCtbsY
 * @hc: PicHeightInCtbsY
 * @n: NumPicTotalCurr
 * @cur: the picture being decoded
 * @ec: error concealment reference
 * @l0: RefPicListTemp0, repeated to 16 entries
 * @l1: RefPicListTemp1, repeated to 16 entries
 * @lt_slots: slots of the long-term pictures in the DPB
 * @num_lt_slots: number of entries in @lt_slots
 */
struct vdec_hevc_hal_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	struct mtk_vcodec_mem bs_buf;
	u8 *nal_buf;
	size_t nal_buf_sz;
	struct mtk_vcodec_mem mv_buf[VB2_MAX_FRAME];
	u8 slot[VB2_MAX_FRAME];
	unsigned int cur_index;
	u64 held;
	s32 poc[VB2_MAX_FRAME];
	u32 last_rps_count;

	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_decode_params *dec;
	struct vdec_hevc_hal_slice sh;
	unsigned int ctb_log2;
	unsigned int ctb;
	unsigned int w, h;
	unsigned int wc, hc;
	unsigned int n;
	struct vdec_hevc_hal_buf cur;
	struct vdec_hevc_hal_buf ec;
	struct vdec_hevc_hal_buf l0[HEVC_MAX_REFS];
	struct vdec_hevc_hal_buf l1[HEVC_MAX_REFS];
	u8 lt_slots[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	unsigned int num_lt_slots;
};

static void __iomem *hal_reg(struct vdec_hevc_hal_inst *inst, int bank, u32 off)
{
	return inst->ctx->dev->reg_base[bank] + off;
}

static u32 hal_read(struct vdec_hevc_hal_inst *inst, int bank, u32 off)
{
	return readl(hal_reg(inst, bank, off));
}

static void hal_write(struct vdec_hevc_hal_inst *inst, int bank, u32 off, u32 val)
{
	writel(val, hal_reg(inst, bank, off));
}

static void hal_set_bits(struct vdec_hevc_hal_inst *inst, int bank, u32 off, u32 bits)
{
	hal_write(inst, bank, off, hal_read(inst, bank, off) | bits);
}

static bool sps_flag(struct vdec_hevc_hal_inst *inst, u64 flag)
{
	return inst->sps->flags & flag;
}

static bool pps_flag(struct vdec_hevc_hal_inst *inst, u64 flag)
{
	return inst->pps->flags & flag;
}

/* Clipped POC distance, as the MV registers take it */
static s32 poc_diff(s32 cur, s32 ref)
{
	return clamp_t(s64, (s64)cur - ref, -128, 127);
}

/* ---- bit reader -------------------------------------------------------- */

static void br_skip(struct vdec_hevc_hal_inst *inst, unsigned int n)
{
	for (; n >= 32; n -= 32)
		hal_read(inst, VDEC_HEVC, HVLD_SHIFT(32));
	if (n)
		hal_read(inst, VDEC_HEVC, HVLD_SHIFT(n));
}

/* u(n), n = 0..32 */
static u32 br_u(struct vdec_hevc_hal_inst *inst, unsigned int n)
{
	u32 v;

	if (!n)
		return 0;
	v = hal_read(inst, VDEC_HEVC, HVLD_PEEK);
	if (n < 32)
		v >>= 32 - n;
	br_skip(inst, n);
	return v;
}

static u32 br_ue(struct vdec_hevc_hal_inst *inst)
{
	return hal_read(inst, VDEC_HEVC, HVLD_UE);
}

static s32 br_se(struct vdec_hevc_hal_inst *inst)
{
	return (s32)hal_read(inst, VDEC_HEVC, HVLD_SE);
}

/* Let the hardware parse a syntax structure and wait until it is done. */
static int hal_cmd(struct vdec_hevc_hal_inst *inst, u32 cmd)
{
	u32 val;
	int ret;

	hal_write(inst, VDEC_HEVC, HVLD_CMD, cmd);
	ret = readl_poll_timeout(hal_reg(inst, VDEC_HEVC, HVLD_CMD), val, !(val & cmd),
				 0, PARSE_TIMEOUT_US);
	if (ret)
		mtk_vdec_err(inst->ctx, "HEVC_VLD command 0x%x timeout", cmd);
	return ret;
}

/* ---- register values ---------------------------------------------------- */

static u32 reg_slice0(struct vdec_hevc_hal_inst *inst)
{
	/* dependent_slice_segment_flag (bit 30) is 0 for the first segment. */
	return (inst->sh.idr ? BIT(31) : 0) | (inst->sh.type & 3) << 28 |
	       (order_base_2(inst->wc * inst->hc) & 0x1f) << 20;
}

static u32 reg_slice2_early(struct vdec_hevc_hal_inst *inst)
{
	/* An absent list encodes as 0xf. */
	return ((inst->sh.nl1 - 1) & 0xf) << 4 | ((inst->sh.nl0 - 1) & 0xf);
}

static u32 reg_total_curr(unsigned int n)
{
	return (order_base_2(n) & 7) << 4 | (n & 0xf);
}

static u32 reg_slice1(struct vdec_hevc_hal_inst *inst)
{
	const struct vdec_hevc_hal_slice *sh = &inst->sh;
	bool sao = sps_flag(inst, V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET);
	int qp = 26 + inst->pps->init_qp_minus26 + sh->qp_delta;
	int cb = sh->cb_qp_offset + inst->pps->pps_cb_qp_offset;
	int cr = sh->cr_qp_offset + inst->pps->pps_cr_qp_offset;
	u32 v = 0;

	if (sao && sh->sao_luma)
		v |= BIT(5);
	if (sao && sh->sao_chroma)
		v |= BIT(6);
	if (sh->cabac_init)
		v |= BIT(7);
	return v | ((u32)qp & 0x7f) << 8 | ((u32)cb & 0x1f) << 16 |
	       ((u32)cr & 0x1f) << 24;
}

static u32 reg_slice2(struct vdec_hevc_hal_inst *inst)
{
	const struct vdec_hevc_hal_slice *sh = &inst->sh;
	bool i_slice = sh->type == V4L2_HEVC_SLICE_TYPE_I;
	u32 merge = i_slice ? 0 : 5 - sh->five_minus_merge;
	u32 v;

	v = reg_slice2_early(inst) | (sh->col_ref_idx & 0xf) << 8 | (merge & 7) << 12 |
	    ((u32)sh->beta & 0x1f) << 16 | ((u32)sh->tc & 0x1f) << 21;
	if (!sh->idr && sh->tmvp)
		v |= BIT(26);
	if (sh->col_l0)
		v |= BIT(27);
	if (sh->mvd_l1_zero)
		v |= BIT(28);
	if (sh->lf_across_slices)
		v |= BIT(29);
	if (sh->dbk_disabled)
		v |= BIT(30);
	return v;
}

/*
 * HEVC_VLD 0xc8. Bits 13:8 are, in the vendor HAL, NumDeltaPocs of the last
 * non-predicted st_ref_pic_set() the CPU parsed, from an SPS or a slice
 * header. V4L2 carries no SPS RPS contents, so this keeps the last value
 * walked in a slice header. Open question (research gap G4): whether the
 * hardware uses the field for SPS-indexed RPS.
 */
static u32 reg_rps(struct vdec_hevc_hal_inst *inst)
{
	const struct vdec_hevc_hal_slice *sh = &inst->sh;

	return (sh->rps_ref_ndp & 0x1f) | (inst->last_rps_count & 0x3f) << 8 |
	       ((sh->nlt_sps + sh->nlt_pics) & 0x1f) << 16 | (sh->nlt_sps & 0x1f) << 24;
}

static u32 reg_sps0(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_sps *sps = inst->sps;
	bool pcm = sps_flag(inst, V4L2_HEVC_SPS_FLAG_PCM_ENABLED);
	/* Without PCM the vendor programs its default sample depth, 7. */
	u32 bl = pcm ? sps->pcm_sample_bit_depth_luma_minus1 : 7;
	u32 bc = pcm ? sps->pcm_sample_bit_depth_chroma_minus1 : 7;
	u32 v = sps->chroma_format_idc & 3;

	if (pcm)
		v |= BIT(2);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT))
		v |= BIT(3);
	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_AMP_ENABLED))
		v |= BIT(4);
	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET))
		v |= BIT(5);
	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED))
		v |= BIT(6);
	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED))
		v |= BIT(7);
	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT))
		v |= BIT(22);
	return v | (bl & 0xf) << 8 | (bc & 0xf) << 12 |
	       (sps->num_long_term_ref_pics_sps & 0x3f) << 16 |
	       (sps->num_short_term_ref_pic_sets & 0x7f) << 24;
}

static u32 reg_sps1(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_sps *sps = inst->sps;
	u32 lt = max_t(u32, 1, order_base_2(sps->num_long_term_ref_pics_sps & 0x3f));
	u32 st = max_t(u32, 1, order_base_2(sps->num_short_term_ref_pic_sets & 0x7f));
	u32 v = (lt & 7) << 12 | (st & 7) << 8 |
		((sps->log2_max_pic_order_cnt_lsb_minus4 + 4) & 0x1f);

	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED))
		v |= BIT(16);
	return v;
}

static u32 reg_sps2(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_sps *sps = inst->sps;
	u32 mintb = sps->log2_min_luma_transform_block_size_minus2 + 2;
	u32 maxtb = mintb + sps->log2_diff_max_min_luma_transform_block_size;
	u32 minpcm = 7, maxpcm = 5;	/* vendor values without PCM */

	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_PCM_ENABLED)) {
		minpcm = sps->log2_min_pcm_luma_coding_block_size_minus3 + 3;
		maxpcm = minpcm + sps->log2_diff_max_min_pcm_luma_coding_block_size;
	}
	return ((sps->log2_min_luma_coding_block_size_minus3 + 3) & 7) |
	       (inst->ctb_log2 & 7) << 4 | (mintb & 7) << 8 | (maxtb & 7) << 12 |
	       (minpcm & 7) << 16 | (maxpcm & 7) << 20 |
	       (sps->max_transform_hierarchy_depth_inter & 7) << 24 |
	       (sps->max_transform_hierarchy_depth_intra & 7) << 28;
}

static u32 reg_pps0(struct vdec_hevc_hal_inst *inst)
{
	static const u64 bits[] = {
		V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED,
		V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT,
		V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED,
		V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED,
		V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED,
		V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED,
		V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT,
		V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED,
		V4L2_HEVC_PPS_FLAG_DEPENDENT_SLICE_SEGMENT_ENABLED,
		V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED,
		0,	/* bit 10 unused */
		V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT,
	};
	const struct v4l2_ctrl_hevc_pps *pps = inst->pps;
	unsigned int i;
	u32 v = 0;

	for (i = 0; i < ARRAY_SIZE(bits); i++)
		if (bits[i] && pps_flag(inst, bits[i]))
			v |= BIT(i);
	return v | (pps->num_ref_idx_l0_default_active_minus1 & 0xf) << 16 |
	       (pps->num_ref_idx_l1_default_active_minus1 & 0xf) << 20 |
	       ((pps->log2_parallel_merge_level_minus2 + 2) & 7) << 24 |
	       (pps->num_extra_slice_header_bits & 7) << 28;
}

static u32 reg_pps1(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_pps *pps = inst->pps;
	u32 v = ((inst->ctb_log2 - pps->diff_cu_qp_delta_depth) & 7) << 4 |
		((u32)(26 + pps->init_qp_minus26) & 0x7f) << 8 |
		((u32)pps->pps_cb_qp_offset & 0x1f) << 16 |
		((u32)pps->pps_cr_qp_offset & 0x1f) << 24;

	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED))
		v |= BIT(0);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT))
		v |= BIT(1);
	return v;
}

static u32 reg_tiles(struct vdec_hevc_hal_inst *inst)
{
	bool tiles = pps_flag(inst, V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
	/* Loop filtering across tiles reads as enabled without tiles. */
	bool lfat = !tiles ||
		    pps_flag(inst, V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED);

	return (tiles ? BIT(0) : 0) | (inst->pps->num_tile_columns_minus1 & 0x1f) << 8 |
	       (inst->pps->num_tile_rows_minus1 & 0x1f) << 16 | (lfat ? BIT(24) : 0);
}

static u32 reg_pps2(struct vdec_hevc_hal_inst *inst)
{
	u32 v = ((u32)inst->pps->pps_beta_offset_div2 & 0x1f) << 4 |
		((u32)inst->pps->pps_tc_offset_div2 & 0x1f) << 9;

	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED))
		v |= BIT(0);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT))
		v |= BIT(1);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED))
		v |= BIT(2);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER))
		v |= BIT(3);
	return v;
}

/*
 * Tile boundary bitmap: bit k is set when a tile column (row) ends at CTB
 * column (row) k. Without tiles the picture is one tile.
 */
static void tile_bitmap(u32 *map, unsigned int ctbs, unsigned int num,
			const u8 *size_minus1, bool uniform)
{
	unsigned int i, end = 0;

	memset(map, 0, HEVC_BITMAP_WORDS * sizeof(*map));
	for (i = 0; i < num; i++) {
		if (uniform)
			end = ((i + 1) * ctbs) / num;
		else if (i < num - 1)
			end += size_minus1[i] + 1;
		else
			end = ctbs;
		map[(end - 1) / 32] |= BIT((end - 1) % 32);
	}
}

/* ---- slice segment header walk ----------------------------------------- */

static int walk_st_rps(struct vdec_hevc_hal_inst *inst)
{
	struct vdec_hevc_hal_slice *sh = &inst->sh;
	u32 idx = inst->sps->num_short_term_ref_pic_sets;
	u32 i, nn, np;

	if (idx && br_u(inst, 1)) {
		/* inter_ref_pic_set_prediction_flag */
		u32 nref = inst->dec->num_delta_pocs_of_ref_rps_idx;

		if (br_ue(inst) >= idx)		/* delta_idx_minus1 */
			return -EINVAL;
		if (nref > 2 * V4L2_HEVC_DPB_ENTRIES_NUM_MAX)
			return -EINVAL;
		br_u(inst, 1);			/* delta_rps_sign */
		br_ue(inst);			/* abs_delta_rps_minus1 */
		for (i = 0; i <= nref; i++)
			if (!br_u(inst, 1))	/* used_by_curr_pic_flag */
				br_u(inst, 1);	/* use_delta_flag */
		sh->rps_ref_ndp = nref;
		return 0;
	}
	nn = br_ue(inst);
	np = br_ue(inst);
	if (nn > V4L2_HEVC_DPB_ENTRIES_NUM_MAX || np > V4L2_HEVC_DPB_ENTRIES_NUM_MAX)
		return -EINVAL;
	for (i = 0; i < nn + np; i++) {
		br_ue(inst);			/* delta_poc_sX_minus1 */
		br_u(inst, 1);			/* used_by_curr_pic_sX_flag */
	}
	sh->rps_count = nn + np;
	return 0;
}

/*
 * Read the first slice segment header through the bit reader, in syntax
 * order, and leave the reader on the first bit of slice_segment_data(). The
 * hardware parses ref_pic_lists_modification() and pred_weight_table()
 * itself when commanded at their first bit.
 */
static int hal_walk(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_sps *sps = inst->sps;
	const struct v4l2_ctrl_hevc_pps *pps = inst->pps;
	struct vdec_hevc_hal_slice *sh = &inst->sh;
	u32 lsb_bits = sps->log2_max_pic_order_cnt_lsb_minus4 + 4;
	u32 i, n, len;
	int ret;

	sh->rps_count = -1;
	hal_write(inst, VDEC_HEVC, HVLD_BITCNT, 0x100);
	hal_write(inst, VDEC_HEVC, HVLD_BITCNT, 0);

	/* first_slice_segment_in_pic_flag: frame-based decoding needs it set. */
	if (!br_u(inst, 1)) {
		mtk_vdec_err(inst->ctx, "picture does not start with its first slice");
		return -EINVAL;
	}
	if (sh->nal_type >= 16 && sh->nal_type <= 23)
		br_u(inst, 1);			/* no_output_of_prior_pics_flag */
	br_ue(inst);				/* slice_pic_parameter_set_id */
	for (i = 0; i < pps->num_extra_slice_header_bits; i++)
		br_u(inst, 1);			/* slice_reserved_flag */
	sh->type = br_ue(inst);
	if (sh->type > V4L2_HEVC_SLICE_TYPE_I) {
		mtk_vdec_err(inst->ctx, "bad slice type %u", sh->type);
		return -EINVAL;
	}
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_OUTPUT_FLAG_PRESENT))
		br_u(inst, 1);			/* pic_output_flag */
	hal_write(inst, VDEC_HEVC, HVLD_SLICE0, reg_slice0(inst));
	/* separate_colour_plane_flag is rejected, so no colour_plane_id. */

	if (!sh->idr) {
		br_u(inst, lsb_bits);		/* slice_pic_order_cnt_lsb */
		if (!br_u(inst, 1)) {		/* short_term_ref_pic_set_sps_flag */
			ret = walk_st_rps(inst);
			if (ret)
				return ret;
		} else if (sps->num_short_term_ref_pic_sets > 1) {
			br_u(inst, order_base_2(sps->num_short_term_ref_pic_sets));
		}
		if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_LONG_TERM_REF_PICS_PRESENT)) {
			if (sps->num_long_term_ref_pics_sps)
				sh->nlt_sps = br_ue(inst);
			sh->nlt_pics = br_ue(inst);
			if (sh->nlt_sps > sps->num_long_term_ref_pics_sps ||
			    sh->nlt_pics > 32 || sh->nlt_sps + sh->nlt_pics > 32)
				return -EINVAL;
			for (i = 0; i < sh->nlt_sps + sh->nlt_pics; i++) {
				if (i < sh->nlt_sps) {
					/* lt_idx_sps */
					br_u(inst, order_base_2(sps->num_long_term_ref_pics_sps));
				} else {
					br_u(inst, lsb_bits);	/* poc_lsb_lt */
					br_u(inst, 1);	/* used_by_curr_pic_lt_flag */
				}
				if (br_u(inst, 1))	/* delta_poc_msb_present_flag */
					br_ue(inst);	/* delta_poc_msb_cycle_lt */
			}
		}
		if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_SPS_TEMPORAL_MVP_ENABLED))
			sh->tmvp = br_u(inst, 1);
	}
	if (sps_flag(inst, V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET)) {
		sh->sao_luma = br_u(inst, 1);
		sh->sao_chroma = br_u(inst, 1);	/* ChromaArrayType is 1 */
	}
	sh->col_l0 = true;
	if (sh->type != V4L2_HEVC_SLICE_TYPE_I) {
		sh->nl0 = pps->num_ref_idx_l0_default_active_minus1 + 1;
		if (sh->type == V4L2_HEVC_SLICE_TYPE_B)
			sh->nl1 = pps->num_ref_idx_l1_default_active_minus1 + 1;
		if (br_u(inst, 1)) {		/* num_ref_idx_active_override_flag */
			sh->nl0 = br_ue(inst) + 1;
			if (sh->type == V4L2_HEVC_SLICE_TYPE_B)
				sh->nl1 = br_ue(inst) + 1;
		}
		if (sh->nl0 > 15 || sh->nl1 > 15)
			return -EINVAL;
		hal_write(inst, VDEC_HEVC, HVLD_SLICE2, reg_slice2_early(inst));
		if (inst->n > 1 && pps_flag(inst, V4L2_HEVC_PPS_FLAG_LISTS_MODIFICATION_PRESENT)) {
			hal_write(inst, VDEC_HEVC, HVLD_TOTAL_CURR, reg_total_curr(inst->n));
			ret = hal_cmd(inst, HVLD_CMD_RPL);
			if (ret)
				return ret;
		}
		if (sh->type == V4L2_HEVC_SLICE_TYPE_B)
			sh->mvd_l1_zero = br_u(inst, 1);
		if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_CABAC_INIT_PRESENT))
			sh->cabac_init = br_u(inst, 1);
		if (sh->tmvp) {
			if (sh->type == V4L2_HEVC_SLICE_TYPE_B)
				sh->col_l0 = br_u(inst, 1);
			if ((sh->col_l0 && sh->nl0 > 1) || (!sh->col_l0 && sh->nl1 > 1))
				sh->col_ref_idx = br_ue(inst);
		}
		if ((pps_flag(inst, V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED) &&
		     sh->type == V4L2_HEVC_SLICE_TYPE_P) ||
		    (pps_flag(inst, V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED) &&
		     sh->type == V4L2_HEVC_SLICE_TYPE_B)) {
			ret = hal_cmd(inst, HVLD_CMD_PWT);
			if (ret)
				return ret;
		}
		sh->five_minus_merge = br_ue(inst);
	}
	sh->qp_delta = br_se(inst);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_PPS_SLICE_CHROMA_QP_OFFSETS_PRESENT)) {
		sh->cb_qp_offset = br_se(inst);
		sh->cr_qp_offset = br_se(inst);
	}
	/* Values absent from the header are inferred from the PPS (7.4.7.1). */
	sh->dbk_disabled = pps_flag(inst, V4L2_HEVC_PPS_FLAG_PPS_DISABLE_DEBLOCKING_FILTER);
	sh->beta = pps->pps_beta_offset_div2;
	sh->tc = pps->pps_tc_offset_div2;
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_OVERRIDE_ENABLED) &&
	    br_u(inst, 1)) {			/* deblocking_filter_override_flag */
		sh->dbk_disabled = br_u(inst, 1);
		if (!sh->dbk_disabled) {
			sh->beta = br_se(inst);
			sh->tc = br_se(inst);
		}
	}
	/* The hardware sees the deblocking offsets only with the control present. */
	if (!pps_flag(inst, V4L2_HEVC_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)) {
		sh->dbk_disabled = false;
		sh->beta = 0;
		sh->tc = 0;
	}
	sh->lf_across_slices =
		pps_flag(inst, V4L2_HEVC_PPS_FLAG_PPS_LOOP_FILTER_ACROSS_SLICES_ENABLED);
	if (sh->lf_across_slices && (sh->sao_luma || sh->sao_chroma || !sh->dbk_disabled))
		sh->lf_across_slices = br_u(inst, 1);
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_TILES_ENABLED) ||
	    pps_flag(inst, V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED)) {
		/* Entry points are read and dropped; the hardware finds them. */
		n = br_ue(inst);
		if (n >= inst->wc * inst->hc)
			return -EINVAL;
		if (n) {
			len = br_ue(inst) + 1;
			if (len > 32)
				return -EINVAL;
			for (i = 0; i < n; i++)
				br_u(inst, len);
		}
	}
	if (pps_flag(inst, V4L2_HEVC_PPS_FLAG_SLICE_SEGMENT_HEADER_EXTENSION_PRESENT)) {
		n = br_ue(inst);
		if (n > 256)
			return -EINVAL;
		for (i = 0; i < n; i++)
			br_u(inst, 8);
	}
	/* byte_alignment(): at least one bit, up to the next byte boundary */
	n = (hal_read(inst, VDEC_HEVC, HVLD_STATUS) >> 8) & 7;
	br_skip(inst, 8 - n);

	return 0;
}

/* ---- hardware sequence ---------------------------------------------------- */

/* Wait for the VLD SRAM: when bit 15 is set, until bit 0 is set. */
static int hal_wait_vld_idle(struct vdec_hevc_hal_inst *inst)
{
	u32 val;
	int ret;

	if (!(hal_read(inst, VDEC_LD, VLD_BUSY) & BIT(15)))
		return 0;

	ret = readl_poll_timeout(hal_reg(inst, VDEC_LD, VLD_BUSY), val, val & BIT(0),
				 0, POLL_TIMEOUT_US);
	if (ret)
		mtk_vdec_err(inst->ctx, "VLD busy: 0x%08x", val);
	return ret;
}

/* H265_HAL_ResetHW with the non-UFO values */
static void hal_reset(struct vdec_hevc_hal_inst *inst)
{
	hal_write(inst, VDEC_LD, VLD_SRST, 0x101);
	hal_write(inst, VDEC_MISC, MISC_SRST, 0);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x101);
	hal_write(inst, VDEC_MISC, MISC_SPEC_CON, 0xfeff);
	hal_write(inst, VDEC_MISC, MISC_FUNC_CON, 0x77e30182);
	hal_write(inst, VDEC_MISC, MISC_UNK_178, 0xfffffa60);
	hal_write(inst, VDEC_MISC, MISC_SYS_SEL, 2);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);
	mtk_vcodec_write_vdecsys(inst->ctx, SYS_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 0x100);
	/*
	 * The vendor decoder runs each picture from a power-up. Here the
	 * H.264 backend may have left its DRAM range checks enabled for one
	 * of its pictures; turn them off.
	 */
	hal_write(inst, VDEC_MISC, MISC_DRAM_RANGE_EN,
		  hal_read(inst, VDEC_MISC, MISC_DRAM_RANGE_EN) & ~1);
	hal_write(inst, VDEC_CM, MC_PIC_RANGE_EN, 0);
}

/*
 * InitH265BarrelShift: bitstream DMA over the buffer, then the shifter past
 * the start code and the NAL header of the first slice.
 */
static int hal_init_shifter(struct vdec_hevc_hal_inst *inst, u32 bs, u32 len)
{
	u32 end = bs + len + 0x200;
	u32 val;
	int ret;

	hal_write(inst, VDEC_HEVC, HVLD_STATUS, 1);
	hal_write(inst, VDEC_LD, VLD_UNK_EC, 0x10000000);
	hal_write(inst, VDEC_LD, VLD_RING_START, bs >> 6);
	hal_write(inst, VDEC_LD, VLD_RING_END, end >> 6);
	ret = hal_wait_vld_idle(inst);
	if (ret)
		return ret;
	hal_write(inst, VDEC_LD, VLD_RPTR, bs);
	hal_write(inst, VDEC_LD, VLD_WPTR, end & ~0x3f);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x100);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);
	hal_write(inst, VDEC_LD, VLD_PREFETCH, 0x100000);
	ret = readl_poll_timeout(hal_reg(inst, VDEC_LD, VLD_FETCH_STATUS), val,
				 val & BIT(0), 0, POLL_TIMEOUT_US);
	if (ret) {
		mtk_vdec_err(inst->ctx, "bitstream fetch timeout");
		return ret;
	}
	hal_write(inst, VDEC_LD, VLD_PREFETCH, 0x800000);

	/* bs_buf is page aligned: no leading bytes to drop. */
	val = hal_read(inst, VDEC_HEVC, HVLD_PEEK);
	if (val == 0x00000001)
		br_skip(inst, 8);
	else if (val >> 8 != 0x000001)
		goto bad;
	br_skip(inst, 8);
	/* 00 01 and the NAL header */
	val = hal_read(inst, VDEC_HEVC, HVLD_PEEK);
	if (val >> 16 != 1 || HEVC_NAL_TYPE(val >> 8) != inst->sh.nal_type)
		goto bad;
	br_skip(inst, 32);

	return 0;

bad:
	mtk_vdec_err(inst->ctx, "shifter not at the first slice: 0x%08x", val);
	return -EIO;
}

/* H265_HAL_SetRefPicListReg, with the error-concealment preset */
static void hal_write_refs(struct vdec_hevc_hal_inst *inst, u32 len)
{
	const struct vdec_hevc_hal_slice *sh = &inst->sh;
	s32 poc = inst->dec->pic_order_cnt_val;
	unsigned int i, j, best = 0;
	s32 d, best_d = S32_MAX;
	u32 word;
	bool nobwd;

	hal_write(inst, VDEC_CM, MC_UFO, 0);

	/* Error-concealment preset: every list entry on the EC picture */
	for (i = 0; i < HEVC_MAX_REFS; i++) {
		hal_write(inst, VDEC_CM, MC_L1_Y(i), inst->ec.y);
		hal_write(inst, VDEC_CM, MC_L0_Y(i), inst->ec.y);
		hal_write(inst, VDEC_CM, MC_L0_C(i), inst->ec.c);
		hal_write(inst, VDEC_CM, MC_L1_C(i), inst->ec.c);
		hal_write(inst, VDEC_AV, MV_L0(i), inst->ec.mv >> 4);
		hal_write(inst, VDEC_AV, MV_L1(i), inst->ec.mv >> 4);
	}
	hal_write(inst, VDEC_HEVC, HVLD_ERR_MASK, 0xfffefffb);
	/* Picture bytes + 5: the last byte of the end marker */
	hal_write(inst, VDEC_HEVC, HVLD_EC_LEN, len + 5);
	hal_write(inst, VDEC_HEVC, HVLD_ERR_HANDLING, 0x04011d01);
	hal_write(inst, VDEC_PP, PP_ERR_HANDLING,
		  pps_flag(inst, V4L2_HEVC_PPS_FLAG_TILES_ENABLED) ? 0x80004011 : 0x7011);

	/* L0 entry with the smallest clipped |POC difference|, first wins */
	for (i = 0; i < inst->n; i++) {
		d = abs(poc_diff(poc, inst->l0[i].poc));
		if (d < best_d) {
			best_d = d;
			best = i;
		}
	}
	hal_write(inst, VDEC_AV, MV_EC_IDX, best << 4);

	/* NoBackwardPredFlag: no active reference follows the current picture */
	nobwd = inst->n;
	for (i = 0; nobwd && i < sh->nl0; i++)
		nobwd = inst->l0[i].poc <= poc;
	for (i = 0; nobwd && i < sh->nl1; i++)
		nobwd = inst->l1[i].poc <= poc;
	hal_write(inst, VDEC_AV, MV_NO_BACKWARD, nobwd);

	if (inst->n) {
		word = 0;
		for (i = 0; i < HEVC_MAX_REFS; i++)
			word |= (u32)inst->l0[i].lt << i | (u32)inst->l1[i].lt << (16 + i);
		hal_write(inst, VDEC_AV, MV_LT_FLAGS, word);
	}
	/*
	 * Long-term DPB slots, four per word. This lists every long-term DPB
	 * picture like the prototype; the vendor list differs for first-time
	 * and dropped long-term pictures (open question, research gap G4).
	 */
	for (i = 0; i < inst->num_lt_slots; i += 4) {
		word = 0;
		for (j = 0; j < 4 && i + j < inst->num_lt_slots; j++)
			word |= ((inst->lt_slots[i + j] + 1) & 0x1f) << (8 * j);
		hal_write(inst, VDEC_AV, MV_LT_SLOTS + i, word);
	}
	if (inst->n) {
		for (i = 0; i < HEVC_MAX_REFS; i++)
			hal_write(inst, VDEC_AV, MV_L0_INFO(i),
				  ((inst->l0[i].slot + 1) & 0x1f) << 8 |
				  ((u32)poc_diff(poc, inst->l0[i].poc) & 0xff));
		for (i = 0; i < HEVC_MAX_REFS; i++)
			hal_write(inst, VDEC_AV, MV_L1_INFO(i),
				  ((inst->l1[i].slot + 1) & 0x1f) << 8 |
				  ((u32)poc_diff(poc, inst->l1[i].poc) & 0xff));
	}
	hal_write(inst, VDEC_AV, MV_CUR_BUF, inst->cur.mv >> 4);
	hal_write(inst, VDEC_CM, MC_UNK_B5C, 1);
	if (!inst->n)
		return;
	for (i = 0; i < HEVC_MAX_REFS; i++) {
		hal_write(inst, VDEC_AV, MV_L0(i), inst->l0[i].mv >> 4);
		hal_write(inst, VDEC_CM, MC_L0_Y(i), inst->l0[i].y);
		hal_write(inst, VDEC_CM, MC_L0_C(i), inst->l0[i].c);
	}
	for (i = 0; i < HEVC_MAX_REFS; i++) {
		hal_write(inst, VDEC_AV, MV_L1(i), inst->l1[i].mv >> 4);
		hal_write(inst, VDEC_CM, MC_L1_Y(i), inst->l1[i].y);
		hal_write(inst, VDEC_CM, MC_L1_C(i), inst->l1[i].c);
	}
}

/* H265_HAL_SetPicInfoReg, 8-bit non-UFO output */
static void hal_write_output(struct vdec_hevc_hal_inst *inst)
{
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	u32 wpix = inst->wc * inst->ctb, hpix = inst->hc * inst->ctb;

	hal_set_bits(inst, VDEC_CM, MC_UNK_AF8, BIT(8));
	hal_write(inst, VDEC_CM, MC_PIC_W, inst->w);
	hal_write(inst, VDEC_CM, MC_PIC_H, inst->h);
	hal_write(inst, VDEC_CM, MC_STRIDE, pic->buf_w >> 4);
	hal_write(inst, VDEC_CM, MC_C_OFFSET, inst->cur.c - inst->cur.y);
	hal_write(inst, VDEC_CM, MC_PP_ENABLE, 1);
	hal_write(inst, VDEC_CM, MC_OUT_Y, inst->cur.y >> 9);
	hal_write(inst, VDEC_CM, MC_OUT_C, inst->cur.c >> 8);
	hal_write(inst, VDEC_CM, MC_W_CTB_MBS, wpix >> 4);
	hal_write(inst, VDEC_CM, MC_PP_DBLK_MODE, 3);
	hal_write(inst, VDEC_CM, MC_PP_WB_BY_POST, 1);
	hal_write(inst, VDEC_CM, MC_W_MBS_M1, (wpix >> 4) - 1);
	hal_write(inst, VDEC_CM, MC_H_MBS_M1, (hpix >> 4) - 1);
}

/* Four coefficients of a column of a raster-order list, first in bits 7:0 */
static u32 sl_word(const u8 *r, unsigned int stride, unsigned int i)
{
	return r[i] | r[i + stride] << 8 | r[i + 2 * stride] << 16 |
	       (u32)r[i + 3 * stride] << 24;
}

static void sl_pair(struct vdec_hevc_hal_inst *inst, unsigned int *idx, u32 word)
{
	hal_write(inst, VDEC_LD, VLD_SCALING_ADDR, (*idx)++);
	hal_write(inst, VDEC_LD, VLD_SCALING_DATA, word);
}

/* 8x8 base matrices: each column of the top half, then of the bottom half */
static void sl_write_8x8(struct vdec_hevc_hal_inst *inst, unsigned int *idx,
			 const u8 (*mats)[64], unsigned int num)
{
	unsigned int i, j;

	for (j = 0; j < num; j++) {
		for (i = 0; i < 8; i++) {
			sl_pair(inst, idx, sl_word(mats[j], 8, i));
			sl_pair(inst, idx, sl_word(mats[j], 8, 32 + i));
		}
	}
}

/* WriteScalingListPP and WriteScalingListVLD; the V4L2 lists are raster. */
static void hal_write_scaling(struct vdec_hevc_hal_inst *inst,
			      const struct v4l2_ctrl_hevc_scaling_matrix *m)
{
	unsigned int i, j, idx = 0;
	const u8 *dc16, *dc32;

	hal_write(inst, VDEC_PP, PP_SCALING_EN, !!m);
	if (!m)
		return;
	dc16 = m->scaling_list_dc_coef_16x16;
	dc32 = m->scaling_list_dc_coef_32x32;
	hal_write(inst, VDEC_PP, PP_SCALING_DC0,
		  dc16[0] | dc16[1] << 8 | dc16[2] << 16 | (u32)dc16[3] << 24);
	hal_write(inst, VDEC_PP, PP_SCALING_DC1,
		  dc16[4] | dc16[5] << 8 | dc32[0] << 16 | (u32)dc32[1] << 24);
	hal_write(inst, VDEC_PP, PP_SCALING_SRAM, 1);
	for (j = 0; j < 6; j++)
		for (i = 0; i < 4; i++)
			sl_pair(inst, &idx, sl_word(m->scaling_list_4x4[j], 4, i));
	sl_write_8x8(inst, &idx, m->scaling_list_8x8, 6);
	sl_write_8x8(inst, &idx, m->scaling_list_16x16, 6);
	sl_write_8x8(inst, &idx, m->scaling_list_32x32, 2);
	hal_write(inst, VDEC_PP, PP_SCALING_SRAM, 0);
}

/* SetSHDRHEVLD, SetSPSHEVLD, SetPPSHEVLD, SetTilesInfo */
static void hal_write_params(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_pps *pps = inst->pps;
	bool tiles = pps_flag(inst, V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
	bool uniform = !tiles || pps_flag(inst, V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING);
	u32 col[HEVC_BITMAP_WORDS], row[HEVC_BITMAP_WORDS];
	unsigned int i;

	hal_write(inst, VDEC_HEVC, HVLD_SLICE1, reg_slice1(inst));
	hal_write(inst, VDEC_HEVC, HVLD_SLICE2, reg_slice2(inst));
	hal_write(inst, VDEC_HEVC, HVLD_RPS, reg_rps(inst));
	hal_write(inst, VDEC_HEVC, HVLD_TOTAL_CURR, reg_total_curr(inst->n));
	hal_write(inst, VDEC_HEVC, HVLD_NAL, 0xffff0015 | inst->sh.nal_type << 8);
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE_CTBS_M1,
		  ((inst->hc - 1) & 0xfff) << 16 | ((inst->wc - 1) & 0xfff));
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE, inst->w | inst->h << 16);
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE_CTBS,
		  (inst->wc & 0xfff) | (inst->hc & 0xfff) << 16);
	/* 8-bit only: both depths are 0 */
	hal_write(inst, VDEC_TOP, TOP_BIT_DEPTH, 0);
	hal_write(inst, VDEC_HEVC, HVLD_SPS0, reg_sps0(inst));
	hal_write(inst, VDEC_HEVC, HVLD_SPS1, reg_sps1(inst));
	hal_write(inst, VDEC_HEVC, HVLD_SPS2, reg_sps2(inst));
	hal_write(inst, VDEC_HEVC, HVLD_PPS0, reg_pps0(inst));
	hal_write(inst, VDEC_HEVC, HVLD_PPS1, reg_pps1(inst));
	hal_write(inst, VDEC_HEVC, HVLD_TILES, reg_tiles(inst));
	hal_write(inst, VDEC_HEVC, HVLD_PPS2, reg_pps2(inst));

	tile_bitmap(col, inst->wc, tiles ? pps->num_tile_columns_minus1 + 1 : 1,
		    pps->column_width_minus1, uniform);
	tile_bitmap(row, inst->hc, tiles ? pps->num_tile_rows_minus1 + 1 : 1,
		    pps->row_height_minus1, uniform);
	for (i = 0; i < 16; i++)
		hal_write(inst, VDEC_HEVC, HVLD_TILE_COL(i), col[i]);
	hal_write(inst, VDEC_HEVC, HVLD_TILE_COL_16, col[16]);
	for (i = 0; i < 16; i++)
		hal_write(inst, VDEC_HEVC, HVLD_TILE_ROW(i), row[i]);
	hal_write(inst, VDEC_HEVC, HVLD_TILE_ROW_16, row[16]);
}

/*
 * Stop a decoder that did not finish, as the H.264 backend does: safe break,
 * VLD reset, acknowledge a pending interrupt and forget a late one.
 */
static void hal_recover(struct vdec_hevc_hal_inst *inst)
{
	u32 val;

	hal_set_bits(inst, VDEC_MISC, MISC_SAFE_BREAK, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_MISC, MISC_SAFE_BREAK_STATUS), val,
			       (val & 0x11) == 0x11, 0, POLL_TIMEOUT_US))
		mtk_vdec_err(inst->ctx, "safe break timeout: 0x%08x", val);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x101);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);

	val = hal_read(inst, VDEC_MISC, MISC_SAFE_BREAK);
	hal_write(inst, VDEC_MISC, MISC_SAFE_BREAK, val & ~1);
	hal_set_bits(inst, VDEC_MISC, MISC_IRQ_STATUS, 0x11);
	val = hal_read(inst, VDEC_MISC, MISC_IRQ_STATUS);
	hal_write(inst, VDEC_MISC, MISC_IRQ_STATUS, val & ~0x10);
	inst->ctx->int_cond[MTK_VDEC_CORE] = 0;
}

/* GetLCUxy and GetErrMsg: the last CTB decoded and no error flagged */
static int hal_check_result(struct vdec_hevc_hal_inst *inst)
{
	u32 ctb = hal_read(inst, VDEC_HEVC, HVLD_LAST_CTB);
	u32 err = (hal_read(inst, VDEC_HEVC, HVLD_ERR1) | hal_read(inst, VDEC_HEVC, HVLD_ERR0)) &
		  hal_read(inst, VDEC_HEVC, HVLD_ERR_MASK);
	u32 x = ctb & 0xffff, y = ctb >> 16;

	mtk_vdec_debug(inst->ctx, "irq 0x%x err 0x%x last CTB (%u, %u)",
		       inst->ctx->irq_status, err, x, y);
	if (err || x != inst->wc - 1 || y != inst->hc - 1) {
		mtk_vdec_err(inst->ctx, "decode error 0x%x, last CTB (%u, %u) of (%u, %u)",
			     err, x, y, inst->wc - 1, inst->hc - 1);
		return -EIO;
	}

	return 0;
}

/* ---- buffers and references ------------------------------------------------ */

static int hal_alloc(struct vdec_hevc_hal_inst *inst, struct mtk_vcodec_mem *mem, size_t size)
{
	if (mem->va && mem->size == size)
		return 0;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
	mem->size = size;
	return mtk_vcodec_mem_alloc(inst->ctx, mem);
}

/* Collocated MV buffer: 64 bytes per 16x16 block, plus 0x200 */
static size_t hal_mv_size(const struct vdec_pic_info *pic)
{
	return (pic->buf_w / 16) * (pic->buf_h / 16) * 64 + 0x200;
}

/* Describe a CAPTURE buffer, allocating its motion vector buffer if needed. */
static int hal_get_pic(struct vdec_hevc_hal_inst *inst, struct vb2_buffer *vb,
		       struct vdec_hevc_hal_buf *b)
{
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	dma_addr_t y;
	int err;

	if (vb->index >= ARRAY_SIZE(inst->mv_buf) ||
	    vb2_plane_size(vb, 0) < pic->fb_sz[0] + pic->fb_sz[1]) {
		mtk_vdec_err(inst->ctx, "CAPTURE buffer %u unusable", vb->index);
		return -EINVAL;
	}
	y = vb2_dma_contig_plane_dma_addr(vb, 0);
	/* MC 0x224 takes Y >> 9 and MC 0x228 C >> 8. */
	if (y & 0x1ff || pic->fb_sz[0] & 0xff)
		return -EINVAL;

	err = hal_alloc(inst, &inst->mv_buf[vb->index], hal_mv_size(pic));
	if (err)
		return err;

	b->y = y;
	b->c = y + pic->fb_sz[0];
	b->mv = inst->mv_buf[vb->index].dma_addr;
	/* Unused for an error-concealment candidate outside the current DPB. */
	b->slot = inst->slot[vb->index] - 1;
	b->lt = false;
	return 0;
}

static int hal_get_ref(struct vdec_hevc_hal_inst *inst, unsigned int idx,
		       struct vdec_hevc_hal_buf *b)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(inst->ctx->m2m_ctx);
	const struct v4l2_hevc_dpb_entry *e;
	struct vb2_buffer *vb;
	int err;

	if (idx >= inst->dec->num_active_dpb_entries)
		return -EINVAL;
	e = &inst->dec->dpb[idx];
	vb = vb2_find_buffer(vq, e->timestamp);
	if (!vb) {
		mtk_vdec_err(inst->ctx, "reference %u (ts %llu) is missing", idx, e->timestamp);
		return -EINVAL;
	}
	err = hal_get_pic(inst, vb, b);
	if (err)
		return err;
	b->poc = e->pic_order_cnt_val;
	b->lt = e->flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE;
	return 0;
}

/* Keep the current picture and every DPB picture in the hardware slots. */
static int hal_setup_slots(struct vdec_hevc_hal_inst *inst, struct vb2_buffer *dst)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(inst->ctx->m2m_ctx);
	const struct v4l2_ctrl_hevc_decode_params *dec = inst->dec;
	u64 bufs = BIT_ULL(dst->index);
	unsigned int i;

	if (dec->num_active_dpb_entries > V4L2_HEVC_DPB_ENTRIES_NUM_MAX)
		return -EINVAL;
	for (i = 0; i < dec->num_active_dpb_entries; i++) {
		struct vb2_buffer *vb = vb2_find_buffer(vq, dec->dpb[i].timestamp);

		if (vb)
			bufs |= BIT_ULL(vb->index);
	}
	return mtk_vdec_hal_map_slots(inst->slot, bufs);
}

/*
 * Reference lists as the hardware wants them: the initial lists
 * (RefPicListTemp0/1, 8.3.4) cycled to 16 entries,
 *   L0 = StCurrBefore, StCurrAfter, LtCurr
 *   L1 = StCurrAfter, StCurrBefore, LtCurr.
 * The hardware applies list_entry_lX from the bitstream itself.
 */
static int hal_setup_refs(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_decode_params *dec = inst->dec;
	unsigned int nb = dec->num_poc_st_curr_before;
	unsigned int na = dec->num_poc_st_curr_after;
	unsigned int nl = dec->num_poc_lt_curr;
	struct vdec_hevc_hal_buf t[HEVC_MAX_TOTAL_CURR];
	unsigned int i, j, k = 0;
	int err = 0;

	inst->n = nb + na + nl;
	if (dec->num_active_dpb_entries > V4L2_HEVC_DPB_ENTRIES_NUM_MAX ||
	    inst->n > HEVC_MAX_TOTAL_CURR)
		return -EINVAL;
	for (i = 0; i < nb && !err; i++)
		err = hal_get_ref(inst, dec->poc_st_curr_before[i], &t[k++]);
	for (i = 0; i < na && !err; i++)
		err = hal_get_ref(inst, dec->poc_st_curr_after[i], &t[k++]);
	for (i = 0; i < nl && !err; i++)
		err = hal_get_ref(inst, dec->poc_lt_curr[i], &t[k++]);
	if (err)
		return err;
	for (i = 0; inst->n && i < HEVC_MAX_REFS; i++) {
		j = i % inst->n;
		inst->l0[i] = t[j];
		if (j < na)
			inst->l1[i] = t[nb + j];
		else if (j < na + nb)
			inst->l1[i] = t[j - na];
		else
			inst->l1[i] = t[j];
	}

	inst->num_lt_slots = 0;
	for (i = 0; i < dec->num_active_dpb_entries; i++) {
		struct vdec_hevc_hal_buf b;

		if (!(dec->dpb[i].flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE))
			continue;
		err = hal_get_ref(inst, i, &b);
		if (err)
			return err;
		inst->lt_slots[inst->num_lt_slots++] = b.slot;
	}

	return 0;
}

/*
 * Error-concealment reference (driver policy, as in the prototype): among
 * the other CAPTURE buffers that hold a decoded picture, the one with the
 * nearest POC, the lowest index winning ties; otherwise the current buffer.
 */
static void hal_choose_ec(struct vdec_hevc_hal_inst *inst, unsigned int cur)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(inst->ctx->m2m_ctx);
	s64 d, best_d = S64_MAX;
	struct vdec_hevc_hal_buf b;
	struct vb2_buffer *vb;
	unsigned int i;

	inst->ec = inst->cur;
	for (i = 0; i < ARRAY_SIZE(inst->mv_buf); i++) {
		if (i == cur || !(inst->held & BIT_ULL(i)))
			continue;
		vb = vb2_get_buffer(vq, i);
		if (!vb || hal_get_pic(inst, vb, &b))
			continue;
		d = abs((s64)inst->dec->pic_order_cnt_val - inst->poc[i]);
		if (d < best_d) {
			best_d = d;
			inst->ec = b;
		}
	}
}

/* Reject what the register model does not cover before touching the hardware. */
static int hal_check_stream(struct vdec_hevc_hal_inst *inst)
{
	const struct v4l2_ctrl_hevc_sps *sps = inst->sps;
	const struct v4l2_ctrl_hevc_pps *pps = inst->pps;
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	unsigned int i, sum;

	/* Main: 8-bit 4:2:0 only, no Main 10, 4:0:0, 4:2:2, 4:4:4 or planes */
	if (sps->chroma_format_idc != 1 || sps->bit_depth_luma_minus8 ||
	    sps->bit_depth_chroma_minus8 ||
	    (sps->flags & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE)) {
		mtk_vdec_err(inst->ctx, "unsupported stream: chroma %u depth %u/%u",
			     sps->chroma_format_idc, sps->bit_depth_luma_minus8 + 8,
			     sps->bit_depth_chroma_minus8 + 8);
		return -EINVAL;
	}
	/*
	 * The CAPTURE buffers follow the OUTPUT format, whose size is capped
	 * at the stepwise maximum (4096x2304), below the vendor's 4096x3136.
	 */
	if (!sps->pic_width_in_luma_samples || !sps->pic_height_in_luma_samples ||
	    sps->pic_width_in_luma_samples > pic->buf_w ||
	    sps->pic_height_in_luma_samples > pic->buf_h) {
		mtk_vdec_err(inst->ctx, "SPS size %ux%u exceeds the %ux%u buffers",
			     sps->pic_width_in_luma_samples, sps->pic_height_in_luma_samples,
			     pic->buf_w, pic->buf_h);
		return -EINVAL;
	}
	if (sps->log2_max_pic_order_cnt_lsb_minus4 > 12 ||
	    sps->num_short_term_ref_pic_sets > 64 ||
	    sps->num_long_term_ref_pics_sps > 32 ||
	    pps->num_extra_slice_header_bits > 7)
		return -EINVAL;
	if (pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED) {
		if (pps->num_tile_columns_minus1 >= min(inst->wc, 20U) ||
		    pps->num_tile_rows_minus1 >= min(inst->hc, 22U))
			return -EINVAL;
		if (!(pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING)) {
			for (i = 0, sum = 0; i < pps->num_tile_columns_minus1; i++)
				sum += pps->column_width_minus1[i] + 1;
			if (sum >= inst->wc)
				return -EINVAL;
			for (i = 0, sum = 0; i < pps->num_tile_rows_minus1; i++)
				sum += pps->row_height_minus1[i] + 1;
			if (sum >= inst->hc)
				return -EINVAL;
		}
	}

	return 0;
}

/*
 * Decode the picture whose slice NAL units are the first @len bytes of the
 * bitstream buffer, in one hardware run (H265_handleSLICENALU).
 */
static int vdec_hevc_hal_decode_pic(struct vdec_hevc_hal_inst *inst,
				    const struct v4l2_ctrl_hevc_scaling_matrix *scaling,
				    size_t len)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	u32 bs = inst->bs_buf.dma_addr;
	u32 prev_rps_count = inst->last_rps_count;
	int err;

	memcpy(inst->bs_buf.va + len, vdec_hevc_hal_end_marker,
	       sizeof(vdec_hevc_hal_end_marker));

	err = hal_wait_vld_idle(inst);
	if (err)
		goto out;
	hal_reset(inst);
	err = hal_init_shifter(inst, bs, len);
	if (!err)
		err = hal_walk(inst);
	if (err)
		goto out;

	if (inst->sh.rps_count >= 0)
		inst->last_rps_count = inst->sh.rps_count;
	mtk_vdec_debug(ctx, "slice: nal %u type %u refs %u/%u qp_delta %d",
		       inst->sh.nal_type, inst->sh.type, inst->sh.nl0, inst->sh.nl1,
		       inst->sh.qp_delta);

	hal_write_refs(inst, len);
	hal_write_output(inst);
	hal_write_scaling(inst, scaling);
	hal_write_params(inst);
	hal_write(inst, VDEC_HEVC, HVLD_START, 1);

	if (mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					 WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE)) {
		hal_check_result(inst);
		err = -ETIMEDOUT;
		goto out;
	}

	err = hal_check_result(inst);
	if (!err) {
		inst->held |= BIT_ULL(inst->cur_index);
		inst->poc[inst->cur_index] = inst->dec->pic_order_cnt_val;
		return 0;
	}
	goto out;

out:
	/* The hardware needed the new value, but a failed frame cannot own it. */
	inst->last_rps_count = prev_rps_count;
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

static int vdec_hevc_hal_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
				struct vdec_fb *unused, bool *res_chg)
{
	struct vdec_hevc_hal_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	const struct v4l2_ctrl_hevc_scaling_matrix *scaling = NULL;
	struct mtk_video_dec_buf *src_buf, *dst_buf;
	size_t plane_sz, pos, next, len = 0;
	const struct v4l2_ctrl_hevc_sps *sps;
	struct vdec_fb *fb;
	u32 type;
	u8 *buf;
	int err;

	*res_chg = false;
	/* bs NULL means flush: nothing is buffered in the hardware */
	if (!bs)
		return 0;

	inst->dec = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
	inst->sps = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_HEVC_SPS);
	inst->pps = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_HEVC_PPS);
	if (IS_ERR(inst->dec) || IS_ERR(inst->sps) || IS_ERR(inst->pps))
		return -EINVAL;
	sps = inst->sps;
	if (sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED) {
		scaling = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
		if (IS_ERR(scaling))
			return PTR_ERR(scaling);
	}

	inst->ctb_log2 = sps->log2_min_luma_coding_block_size_minus3 + 3 +
			 sps->log2_diff_max_min_luma_coding_block_size;
	/* CTB 16..64 (parseSPS); checked before it is used as a shift */
	if (inst->ctb_log2 < 4 || inst->ctb_log2 > 6)
		return -EINVAL;
	inst->ctb = 1 << inst->ctb_log2;
	inst->w = sps->pic_width_in_luma_samples;
	inst->h = sps->pic_height_in_luma_samples;
	inst->wc = DIV_ROUND_UP(inst->w, inst->ctb);
	inst->hc = DIV_ROUND_UP(inst->h, inst->ctb);
	err = hal_check_stream(inst);
	if (err)
		return err;

	fb = ctx->dev->vdec_pdata->get_cap_buffer(ctx);
	if (!fb)
		return -ENOMEM;

	src_buf = container_of(bs, struct mtk_video_dec_buf, bs_buffer);
	dst_buf = container_of(fb, struct mtk_video_dec_buf, frame_buffer);
	v4l2_m2m_buf_copy_metadata(&src_buf->m2m_buf.vb, &dst_buf->m2m_buf.vb);

	inst->cur_index = dst_buf->m2m_buf.vb.vb2_buf.index;
	err = hal_setup_slots(inst, &dst_buf->m2m_buf.vb.vb2_buf);
	if (!err)
		err = hal_get_pic(inst, &dst_buf->m2m_buf.vb.vb2_buf, &inst->cur);
	if (!err)
		err = hal_setup_refs(inst);
	if (err)
		goto err_clear_held;
	hal_choose_ec(inst, inst->cur_index);

	/* Both buffers are sized for the OUTPUT plane, which is fixed per queue. */
	plane_sz = vb2_plane_size(&src_buf->m2m_buf.vb.vb2_buf, 0);
	err = hal_alloc(inst, &inst->bs_buf, plane_sz + BS_PAD);
	if (err)
		goto err_clear_held;
	if (inst->nal_buf_sz != plane_sz) {
		kvfree(inst->nal_buf);
		inst->nal_buf_sz = 0;
		inst->nal_buf = kvmalloc(plane_sz, GFP_KERNEL);
		if (!inst->nal_buf) {
			err = -ENOMEM;
			goto err_clear_held;
		}
		inst->nal_buf_sz = plane_sz;
	}

	/* The OUTPUT buffer is mapped uncached: copy it once with wide loads. */
	buf = inst->nal_buf;
	memcpy(buf, bs->va, bs->size);

	/*
	 * Gather the VCL NAL units of the picture one after the other, as
	 * Vdec_Drv_H265_decode hands one picture to H265_handleSLICENALU.
	 */
	memset(&inst->sh, 0, sizeof(inst->sh));
	for (pos = hal_next_start_code(buf, 0, bs->size); pos < bs->size; pos = next) {
		next = hal_next_start_code(buf, pos + 3, bs->size);
		if (pos + 4 >= bs->size)
			continue;
		type = HEVC_NAL_TYPE(buf[pos + 3]);
		if (type > 31)
			continue;
		if (!len)
			inst->sh.nal_type = type;
		memcpy(inst->bs_buf.va + len, buf + pos, next - pos);
		len += next - pos;
	}

	if (!len) {
		mtk_vdec_err(ctx, "no slice NAL unit in the OUTPUT buffer");
		err = -EINVAL;
		goto err_clear_held;
	}
	/* VCL NAL unit types 0..9 and 16..21 only */
	type = inst->sh.nal_type;
	if ((type > 9 && type < 16) || type > 21) {
		mtk_vdec_err(ctx, "unsupported NAL unit type %u", type);
		err = -EINVAL;
		goto err_clear_held;
	}
	inst->sh.idr = type == HEVC_NAL_IDR_W_RADL || type == HEVC_NAL_IDR_N_LP;
	if (inst->sh.idr != !!(inst->dec->flags & V4L2_HEVC_DECODE_PARAM_FLAG_IDR_PIC))
		mtk_vdec_err(ctx, "slice NAL unit type disagrees with decode params");

	err = vdec_hevc_hal_decode_pic(inst, scaling, len);
	if (err)
		goto err_clear_held;
	return 0;

err_clear_held:
	/* A failed picture must not become an error-concealment reference. */
	inst->held &= ~BIT_ULL(inst->cur_index);
	return err;
}

static int vdec_hevc_hal_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_hevc_hal_inst *inst;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;

	inst->ctx = ctx;
	ctx->drv_handle = inst;
	return 0;
}

static void vdec_hevc_hal_deinit(void *h_vdec)
{
	struct vdec_hevc_hal_inst *inst = h_vdec;
	int i;

	for (i = 0; i < ARRAY_SIZE(inst->mv_buf); i++)
		if (inst->mv_buf[i].va)
			mtk_vcodec_mem_free(inst->ctx, &inst->mv_buf[i]);
	if (inst->bs_buf.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	kvfree(inst->nal_buf);
	kfree(inst);
}

static int vdec_hevc_hal_get_param(void *h_vdec, enum vdec_get_param_type type, void *out)
{
	struct vdec_hevc_hal_inst *inst = h_vdec;
	struct vdec_pic_info *pic = &inst->ctx->picinfo;

	if (type != GET_PARAM_PIC_INFO)
		return -EINVAL;

	/* H265_AllocateFBuf: 64x64-aligned luma, chroma right after it */
	pic->buf_w = ALIGN(pic->pic_w, VCODEC_DEC_ALIGNED_64);
	pic->buf_h = ALIGN(pic->pic_h, VCODEC_DEC_ALIGNED_64);
	pic->fb_sz[0] = pic->buf_w * pic->buf_h;
	pic->fb_sz[1] = pic->fb_sz[0] >> 1;
	*(struct vdec_pic_info *)out = *pic;

	return 0;
}

const struct vdec_common_if vdec_hevc_slice_hal_if = {
	.init		= vdec_hevc_hal_init,
	.decode		= vdec_hevc_hal_decode,
	.get_param	= vdec_hevc_hal_get_param,
	.deinit		= vdec_hevc_hal_deinit,
};
