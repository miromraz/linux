// SPDX-License-Identifier: GPL-2.0
/*
 * MT6797 VP8 stateless decoder backend.
 *
 * MT6797 has the MT8173-generation VDEC but no VPU/SCP firmware.  Follow
 * the vendor Android libvcodecdrv.so CPU sequence: reset the two VLDs,
 * replay the compressed frame header through the hardware bool decoder,
 * apply its probability-update commands, and start one whole-frame decode.
 *
 * The V4L2 buffer/reference plumbing follows vdec_vp8_req_if.c.  The
 * coefficient SRAM layout comes from the MT8173 vdec_vp8_if.c.  Register
 * programming is from the MT6797 vendor HAL; the dequantization tables and
 * update rules are the VP8 reference values also used by libvpx.  Segment
 * map clearing on key frames follows hantro_g1_vp8_dec.c.  This is not an
 * ixoo VP8 port: ixoo's public v7.3.8 series only supplies corroborating
 * VP9 bool-decoder and timeout-recovery sequences.
 */

#include <linux/iopoll.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <uapi/linux/v4l2-controls.h>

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
#define MISC_IRQ_CON			0x04
#define MISC_CRC(i)			(0x08 + 4 * (i))
#define MISC_DRAM_RANGE_EN		0x28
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

/* VDEC_LD and VDEC_HWB: the two input VLDs */
#define VLD_PREFETCH			0x8c
#define VLD_RPTR			0xb0
#define VLD_RING_START			0xb4
#define VLD_RING_END			0xb8
#define VLD_FETCH_STATUS		0xe8
#define VLD_BUSY			0xf4
#define VLD_SRST			0x108
#define VLD_BS_END			0x110
#define VLD_UNK_120			0x120
#define VLD_DEQUANT_ADDR		0x260
#define VLD_DEQUANT_DATA		0x264

/* VDEC_TOP */
#define TOP_VLD_WORKBUF			0x28
#define TOP_PRED_SRAM_CFG		0x2c	/* bit 30: bypass, bit 31: outrange */
#define TOP_SEGID_BUF			0x3c
#define TOP_PRED_MODE			0x40
#define TOP_ERR_CONCEAL			0x5c
#define TOP_PIC_SIZE_MBS		0x68

/* VDEC_CM */
#define MC_LAST_MBX			0x28
#define MC_LAST_MBY			0x2c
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
#define MC_WRAP_Y			0x2c8
#define MC_WRAP_C			0x2cc
#define MC_REF_LAST_Y			0x3e0
#define MC_REF_GOLDEN_Y			0x3e4
#define MC_REF_ALT_Y			0x3e8
#define MC_WRAPPER_SWITCH		0x57c
#define MC_DDR3_EN			0x834
#define MC_PIC_END			0x850
#define MC_PIC_START			0x854
#define MC_PIC_RANGE_EN			0x858
#define MC_UNK_920			0x920	/* bit 24 clear: compact fields */
#define MC_C_OFFSET			0x934
#define MC_VP8_SETTING			0x97c	/* bit 4: six-tap, bit 8: full pel */
#define MC_STRIDE_MBS2			0x980
#define MC_WORKBUF0			0xa20
#define MC_WORKBUF1			0xa24

/* VDEC_AV */
#define MV_REF_SIGN_BIAS		0x2d4

/* VDEC_PP */
#define PP_FILTER			0x20
#define PP_SEG_LEVELS			0x24
#define PP_REF_DELTAS			0x28
#define PP_MODE_DELTAS			0x2c
#define PP_SPECIAL_MODE			0x30

/* VDEC_HWD: VP8 bool decoder and control */
#define HWD_PEEK			0x00
#define HWD_SHIFT(n)			(4 * (n))
#define HWD_LITERAL(n)			(0x80 + 4 * (n))
#define HWD_CTRL			0xa4
#define HWD_FRAME			0xa8
#define HWD_SEGMENT			0xac
#define HWD_PROBS			0xb0
#define HWD_START			0xb8
#define HWD_PART_ADDR(i)		(0xc0 + 4 * (i))
#define HWD_PART_SIZE(i)		(0xe0 + 4 * (i))
#define HWD_COEF_ADDR			0x100
#define HWD_COEF_DATA			0x104
#define HWD_CTX_ADDR			0x108
#define HWD_CTX_DATA			0x10c
#define HWD_BOOL_INIT0			0x110
#define HWD_BOOL_INIT1			0x114
#define HWD_BOOL_READY			BIT(16)
#define HWD_MV_SIMPLE_SIGN		0x120
#define HWD_BITS_RESET			0x144
#define HWD_COEF_UPDATE			0x148
#define HWD_MV_UPDATE			0x14c
#define HWD_ERROR			0x15c
#define HWD_DONE0			0x170
#define HWD_DONE1			0x174
#define HWD_ERROR_MASK			(BIT(0) | BIT(1) | BIT(2) | BIT(4) | \
					 BIT(5) | BIT(12) | BIT(31))

#define VP8_DPB_SIZE			4
#define VP8_SEG_ID_SZ			SZ_256K
#define VP8_PP_WRAP_SZ			SZ_64K
#define VP8_VLD_WORKBUF_SZ		SZ_64K
#define MC_WORKBUF0_SZ			0xf000
#define MC_WORKBUF1_SZ			0x1e000
#define BS_PAD				0x400
#define POLL_TIMEOUT_US			10000

/* RFC 6386 / libvpx quant_common.c lookup tables. */
static const u16 vp8_dc_qlookup[128] = {
	4, 5, 6, 7, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 17,
	17, 18, 19, 20, 20, 21, 21, 22, 22, 23, 23, 24, 25, 25, 26,
	27, 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 37, 38, 39, 40,
	41, 42, 43, 44, 45, 46, 46, 47, 48, 49, 50, 51, 52, 53, 54,
	55, 56, 57, 58, 59, 60, 61, 62, 63, 64, 65, 66, 67, 68, 69,
	70, 71, 72, 73, 74, 75, 76, 76, 77, 78, 79, 80, 81, 82, 83,
	84, 85, 86, 87, 88, 89, 91, 93, 95, 96, 98, 100, 101, 102, 104,
	106, 108, 110, 112, 114, 116, 118, 122, 124, 126, 128, 130, 132, 134, 136,
	138, 140, 143, 145, 148, 151, 154, 157,
};

static const u16 vp8_ac_qlookup[128] = {
	4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18,
	19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 32, 33,
	34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47, 48,
	49, 50, 51, 52, 53, 54, 55, 56, 57, 58, 60, 62, 64, 66, 68,
	70, 72, 74, 76, 78, 80, 82, 84, 86, 88, 90, 92, 94, 96, 98,
	100, 102, 104, 106, 108, 110, 112, 114, 116, 119, 122, 125, 128, 131, 134,
	137, 140, 143, 146, 149, 152, 155, 158, 161, 164, 167, 170, 173, 177, 181,
	185, 189, 193, 197, 201, 205, 209, 213, 217, 221, 225, 229, 234, 239, 245,
	249, 254, 259, 264, 269, 274, 279, 284,
};

struct vdec_vp8_hal_inst {
	struct mtk_vcodec_dec_ctx *ctx;
	struct mtk_vcodec_mem vld_buf;
	struct mtk_vcodec_mem mc_buf0;
	struct mtk_vcodec_mem mc_buf1;
	struct mtk_vcodec_mem seg_id_buf;
	struct mtk_vcodec_mem wrap_y_buf;
	struct mtk_vcodec_mem wrap_c_buf;
	struct mtk_vcodec_mem bs_buf;
	size_t bs_size;
	u32 cur_y;
	u32 refs[3];
	u32 first_part_end;
	u32 token_start;
	u8 clamping;
	u8 log2_parts;
};

static void __iomem *hal_reg(struct vdec_vp8_hal_inst *inst, int bank, u32 off)
{
	return inst->ctx->dev->reg_base[bank] + off;
}

static u32 hal_read(struct vdec_vp8_hal_inst *inst, int bank, u32 off)
{
	return readl(hal_reg(inst, bank, off));
}

static void hal_write(struct vdec_vp8_hal_inst *inst, int bank, u32 off, u32 val)
{
	writel(val, hal_reg(inst, bank, off));
}

static void hal_set_bits(struct vdec_vp8_hal_inst *inst, int bank, u32 off, u32 bits)
{
	hal_write(inst, bank, off, hal_read(inst, bank, off) | bits);
}

static int hal_alloc(struct vdec_vp8_hal_inst *inst, struct mtk_vcodec_mem *mem,
		     size_t size)
{
	if (mem->va && mem->size == size)
		return 0;
	if (mem->va)
		mtk_vcodec_mem_free(inst->ctx, mem);
	mem->size = size;
	return mtk_vcodec_mem_alloc(inst->ctx, mem);
}

static int hal_wait_vld_idle(struct vdec_vp8_hal_inst *inst, int bank)
{
	u32 val;
	int ret;

	if (!(hal_read(inst, bank, VLD_BUSY) & BIT(15)))
		return 0;
	ret = readl_poll_timeout(hal_reg(inst, bank, VLD_BUSY), val, val & BIT(0),
				 0, POLL_TIMEOUT_US);
	if (ret)
		mtk_vdec_err(inst->ctx, "VLD %d busy: 0x%08x",
			     bank == VDEC_HWB, val);
	return ret;
}

/* VP8_ResetVLD(ch): the two channels use the same reset/config sequence. */
static void hal_reset_channel(struct vdec_vp8_hal_inst *inst, int bank)
{
	mtk_vcodec_write_vdecsys(inst->ctx, SYS_CKEN_SET, 1);
	hal_write(inst, bank, VLD_SRST, 0x101);
	mtk_vcodec_write_vdecsys(inst->ctx, SYS_CKEN_SET, 1);
	hal_write(inst, VDEC_MISC, MISC_SRST,
		  hal_read(inst, VDEC_MISC, MISC_SRST) & ~1);
	hal_write(inst, VDEC_MISC, MISC_SYS_SEL, 1);
	hal_write(inst, VDEC_MISC, MISC_SPEC_CON, 0xff7f);
	hal_write(inst, VDEC_MISC, MISC_FUNC_CON, 0x71201102);
	hal_write(inst, VDEC_MISC, MISC_UNK_178, 0xfffffffb);
	hal_set_bits(inst, VDEC_CM, MC_UNK_920, BIT(24));
	hal_write(inst, bank, VLD_SRST, 0);
	mtk_vcodec_write_vdecsys(inst->ctx, SYS_DCM_CON, 1);
	hal_write(inst, VDEC_MISC, MISC_DCM_CON, 1);
	hal_write(inst, VDEC_HWD, HWD_CTRL, 1);
	hal_write(inst, VDEC_MISC, MISC_UNK_160, 0x65ff10);
}

/*
 * VP8_InitBarrelShifter: expose the whole input ring to this VLD and put
 * its shifter at @pos.  The caller drops any leading bytes to the next
 * 16-byte shifter boundary with HWD_SHIFT(8).
 */
static int hal_init_shifter(struct vdec_vp8_hal_inst *inst, int bank,
			    u32 base, u32 pos, u32 end)
{
	unsigned int i;
	u32 val;
	int ret = 0;

	hal_write(inst, bank, VLD_RING_START, base >> 6);
	hal_write(inst, bank, VLD_RING_END, end >> 6);
	for (i = 0; i < 5; i++) {
		ret = hal_wait_vld_idle(inst, bank);
		if (ret)
			return ret;
		hal_write(inst, bank, VLD_RPTR, pos);
		hal_write(inst, bank, VLD_BS_END, end);
		hal_write(inst, bank, VLD_SRST, 0x100);
		hal_write(inst, bank, VLD_SRST, 0);
		hal_write(inst, bank, VLD_PREFETCH, 0x100000);
		ret = readl_poll_timeout(hal_reg(inst, bank, VLD_FETCH_STATUS), val,
					 val & BIT(0), 0, POLL_TIMEOUT_US);
		if (!ret)
			ret = hal_wait_vld_idle(inst, bank);
		if (!ret)
			break;
	}
	if (ret) {
		mtk_vdec_err(inst->ctx, "VLD %d bitstream fetch timeout",
			     bank == VDEC_HWB);
		return ret;
	}
	hal_write(inst, bank, VLD_PREFETCH, 0x800000);
	return 0;
}

static u32 vp8_raw_bits(struct vdec_vp8_hal_inst *inst, unsigned int ch,
			unsigned int n)
{
	u32 base = ch ? 0x200 : 0;
	u32 peek = hal_read(inst, VDEC_HWD, base + HWD_PEEK);

	hal_read(inst, VDEC_HWD, base + HWD_SHIFT(n));
	return n == 32 ? peek : peek >> (32 - n);
}

static u32 vp8_literal(struct vdec_vp8_hal_inst *inst, unsigned int n)
{
	return hal_read(inst, VDEC_HWD, HWD_LITERAL(n));
}

static int vp8_bool_init(struct vdec_vp8_hal_inst *inst, unsigned int ch)
{
	u32 off = ch ? HWD_BOOL_INIT1 : HWD_BOOL_INIT0;
	u32 val;

	/* A read arms the VP8 bool decoder, as in the vendor HAL. */
	val = hal_read(inst, VDEC_HWD, off);
	if (val & HWD_BOOL_READY)
		return 0;
	if (readl_poll_timeout(hal_reg(inst, VDEC_HWD, off), val,
			       val & HWD_BOOL_READY, 0, 1000)) {
		mtk_vdec_err(inst->ctx, "bool decoder %u not ready", ch);
		return -ETIMEDOUT;
	}
	return 0;
}

static int vp8_expect(struct vdec_vp8_hal_inst *inst, const char *field,
		      u32 got, u32 expected)
{
	if (got == expected)
		return 0;
	mtk_vdec_err(inst->ctx, "%s: bitstream 0x%x, control 0x%x",
		     field, got, expected);
	return -EINVAL;
}

static int vp8_literal_eq(struct vdec_vp8_hal_inst *inst, unsigned int n,
			  u32 expected, const char *field)
{
	return vp8_expect(inst, field, vp8_literal(inst, n), expected);
}

/* Read delta_update(): an optional magnitude and sign, or no bits at all. */
static int vp8_delta(struct vdec_vp8_hal_inst *inst, unsigned int bits,
		     s32 expected, const char *field)
{
	u32 magnitude;
	s32 value;

	if (!vp8_literal(inst, 1))
		return 0;
	magnitude = vp8_literal(inst, bits);
	value = vp8_literal(inst, 1) ? -(s32)magnitude : (s32)magnitude;
	return vp8_expect(inst, field, value, expected);
}

static u32 vp8_pack_bytes(const u8 *p, unsigned int n)
{
	u32 val = 0;
	unsigned int i;

	for (i = 0; i < n; i++)
		val |= (u32)p[i] << (8 * i);
	return val;
}

/* MT8173 store_dec_table(), filled from the stateless control. */
static void vp8_flush_coef_probs(struct vdec_vp8_hal_inst *inst,
				 const struct v4l2_ctrl_vp8_frame *hdr)
{
	unsigned int i, j, k;

	for (i = 0; i < 4; i++) {
		for (j = 0; j < 8; j++) {
			for (k = 0; k < 3; k++) {
				const u8 *p = hdr->entropy.coeff_probs[i][j][k];

				hal_write(inst, VDEC_HWD, HWD_COEF_ADDR,
					  i * 0x60 + j * 0xc + k * 4);
				hal_write(inst, VDEC_HWD, HWD_COEF_DATA,
					  vp8_pack_bytes(p, 4));
				hal_write(inst, VDEC_HWD, HWD_COEF_DATA,
					  vp8_pack_bytes(p + 4, 4));
				hal_write(inst, VDEC_HWD, HWD_COEF_DATA,
					  vp8_pack_bytes(p + 8, 3));
			}
		}
	}
}

static void vp8_write_ctx_prob(struct vdec_vp8_hal_inst *inst, u32 addr,
			       const u8 *p, unsigned int n)
{
	hal_write(inst, VDEC_HWD, HWD_CTX_ADDR, addr);
	while (n) {
		unsigned int count = min(n, 4U);

		hal_write(inst, VDEC_HWD, HWD_CTX_DATA,
			  vp8_pack_bytes(p, count));
		p += count;
		n -= count;
	}
}

/* VP8_FlushCtxProbs: segment, intra-mode and motion-vector contexts. */
static void vp8_flush_ctx_probs(struct vdec_vp8_hal_inst *inst,
				const struct v4l2_ctrl_vp8_frame *hdr)
{
	const struct v4l2_vp8_entropy *e = &hdr->entropy;

	vp8_write_ctx_prob(inst, 0x00, hdr->segment.segment_probs, 3);
	vp8_write_ctx_prob(inst, 0x04, e->y_mode_probs, 4);
	vp8_write_ctx_prob(inst, 0x08, e->uv_mode_probs, 3);
	/* Each MV component is is_short/sign, short[7], long[10]. */
	vp8_write_ctx_prob(inst, 0x0c, e->mv_probs[0] + 2, 7);
	vp8_write_ctx_prob(inst, 0x10, e->mv_probs[0] + 9, 10);
	vp8_write_ctx_prob(inst, 0x14, e->mv_probs[1] + 2, 7);
	vp8_write_ctx_prob(inst, 0x18, e->mv_probs[1] + 9, 10);
	hal_write(inst, VDEC_HWD, HWD_MV_SIMPLE_SIGN,
		  e->mv_probs[1][0] | e->mv_probs[0][0] << 8 |
		  e->mv_probs[1][1] << 16 | (u32)e->mv_probs[0][1] << 24);
}

static int vp8_hwacc(struct vdec_vp8_hal_inst *inst, u32 off)
{
	u32 val;

	hal_write(inst, VDEC_HWD, off, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_HWD, off), val, !(val & 1),
			       0, POLL_TIMEOUT_US)) {
		mtk_vdec_err(inst->ctx, "probability update 0x%x timeout", off);
		return -ETIMEDOUT;
	}
	return 0;
}

static int vp8_check_mode_probs(struct vdec_vp8_hal_inst *inst,
				const struct v4l2_ctrl_vp8_frame *hdr)
{
	unsigned int i;
	int err;

	err = vp8_literal_eq(inst, 8, hdr->prob_intra, "prob_intra");
	if (err)
		return err;
	err = vp8_literal_eq(inst, 8, hdr->prob_last, "prob_last");
	if (err)
		return err;
	err = vp8_literal_eq(inst, 8, hdr->prob_gf, "prob_gf");
	if (err)
		return err;

	if (vp8_literal(inst, 1))
		for (i = 0; i < 4; i++) {
			err = vp8_literal_eq(inst, 8, hdr->entropy.y_mode_probs[i],
					     "y_mode_prob");
			if (err)
				return err;
		}
	if (vp8_literal(inst, 1))
		for (i = 0; i < 3; i++) {
			err = vp8_literal_eq(inst, 8, hdr->entropy.uv_mode_probs[i],
					     "uv_mode_prob");
			if (err)
				return err;
		}
	return 0;
}

/*
 * VP8_ParseFrameHeader: consume exactly the compressed header syntax with
 * the hardware bool decoder.  The V4L2 control supplies post-update values,
 * so values explicitly present in the bitstream can be cross-checked.
 */
static int vp8_replay_header(struct vdec_vp8_hal_inst *inst,
			     const struct v4l2_ctrl_vp8_frame *hdr)
{
	const struct v4l2_vp8_segment *seg = &hdr->segment;
	const struct v4l2_vp8_loop_filter *lf = &hdr->lf;
	bool key = V4L2_VP8_FRAME_IS_KEY_FRAME(hdr);
	bool update_map = false, update_data = false;
	unsigned int i;
	u32 val;
	int err;

	if (key) {
		err = vp8_literal_eq(inst, 1, 0, "color_space");
		if (err)
			return err;
		inst->clamping = vp8_literal(inst, 1);
	}

	val = vp8_literal(inst, 1);
	err = vp8_expect(inst, "segmentation_enabled", val,
			 !!(seg->flags & V4L2_VP8_SEGMENT_FLAG_ENABLED));
	if (err)
		return err;
	if (val) {
		update_map = vp8_literal(inst, 1);
		update_data = vp8_literal(inst, 1);
		err = vp8_expect(inst, "update_segmentation_map", update_map,
				 !!(seg->flags & V4L2_VP8_SEGMENT_FLAG_UPDATE_MAP));
		if (err)
			return err;
		err = vp8_expect(inst, "update_segmentation_data", update_data,
				 !!(seg->flags & V4L2_VP8_SEGMENT_FLAG_UPDATE_FEATURE_DATA));
		if (err)
			return err;
		if (update_data) {
			val = vp8_literal(inst, 1);
			err = vp8_expect(inst, "segment_abs_delta", val,
					 !!(seg->flags & V4L2_VP8_SEGMENT_FLAG_DELTA_VALUE_MODE));
			if (err)
				return err;
			for (i = 0; i < 4; i++) {
				err = vp8_delta(inst, 7, seg->quant_update[i],
						"segment_quant_update");
				if (err)
					return err;
			}
			for (i = 0; i < 4; i++) {
				err = vp8_delta(inst, 6, seg->lf_update[i],
						"segment_lf_update");
				if (err)
					return err;
			}
		}
		if (update_map) {
			for (i = 0; i < 3; i++) {
				if (!vp8_literal(inst, 1))
					continue;
				err = vp8_literal_eq(inst, 8, seg->segment_probs[i],
						     "segment_prob");
				if (err)
					return err;
			}
		}
	}

	val = vp8_literal(inst, 1);
	err = vp8_expect(inst, "filter_type", val,
			 !!(lf->flags & V4L2_VP8_LF_FILTER_TYPE_SIMPLE));
	if (err)
		return err;
	err = vp8_literal_eq(inst, 6, lf->level, "loop_filter_level");
	if (err)
		return err;
	err = vp8_literal_eq(inst, 3, lf->sharpness_level, "sharpness_level");
	if (err)
		return err;
	val = vp8_literal(inst, 1);
	err = vp8_expect(inst, "lf_delta_enabled", val,
			 !!(lf->flags & V4L2_VP8_LF_ADJ_ENABLE));
	if (err)
		return err;
	if (val) {
		val = vp8_literal(inst, 1);
		err = vp8_expect(inst, "lf_delta_update", val,
				 !!(lf->flags & V4L2_VP8_LF_DELTA_UPDATE));
		if (err)
			return err;
		if (val) {
			for (i = 0; i < 4; i++) {
				err = vp8_delta(inst, 6, lf->ref_frm_delta[i],
						"ref_lf_delta");
				if (err)
					return err;
			}
			for (i = 0; i < 4; i++) {
				err = vp8_delta(inst, 6, lf->mb_mode_delta[i],
						"mode_lf_delta");
				if (err)
					return err;
			}
		}
	}

	inst->log2_parts = vp8_literal(inst, 2);
	err = vp8_expect(inst, "num_dct_parts", 1U << inst->log2_parts,
			 hdr->num_dct_parts);
	if (err)
		return err;

	err = vp8_literal_eq(inst, 7, hdr->quant.y_ac_qi, "y_ac_qi");
	if (err)
		return err;
	err = vp8_delta(inst, 4, hdr->quant.y_dc_delta, "y_dc_delta");
	if (err)
		return err;
	err = vp8_delta(inst, 4, hdr->quant.y2_dc_delta, "y2_dc_delta");
	if (err)
		return err;
	err = vp8_delta(inst, 4, hdr->quant.y2_ac_delta, "y2_ac_delta");
	if (err)
		return err;
	err = vp8_delta(inst, 4, hdr->quant.uv_dc_delta, "uv_dc_delta");
	if (err)
		return err;
	err = vp8_delta(inst, 4, hdr->quant.uv_ac_delta, "uv_ac_delta");
	if (err)
		return err;

	if (!key) {
		u32 refresh_golden = vp8_literal(inst, 1);
		u32 refresh_alt = vp8_literal(inst, 1);

		if (!refresh_golden)
			vp8_literal(inst, 2);	/* copy_buffer_to_golden */
		if (!refresh_alt)
			vp8_literal(inst, 2);	/* copy_buffer_to_alternate */
		err = vp8_literal_eq(inst, 1,
				     !!(hdr->flags & V4L2_VP8_FRAME_FLAG_SIGN_BIAS_GOLDEN),
				     "sign_bias_golden");
		if (err)
			return err;
		err = vp8_literal_eq(inst, 1,
				     !!(hdr->flags & V4L2_VP8_FRAME_FLAG_SIGN_BIAS_ALT),
				     "sign_bias_alternate");
		if (err)
			return err;
	}
	vp8_literal(inst, 1);		/* refresh_entropy_probs */
	if (!key)
		vp8_literal(inst, 1);	/* refresh_last_frame */

	vp8_flush_coef_probs(inst, hdr);
	err = vp8_hwacc(inst, HWD_COEF_UPDATE);
	if (err)
		return err;

	val = vp8_literal(inst, 1);
	err = vp8_expect(inst, "mb_no_coeff_skip", val,
			 !!(hdr->flags & V4L2_VP8_FRAME_FLAG_MB_NO_SKIP_COEFF));
	if (err)
		return err;
	if (val) {
		err = vp8_literal_eq(inst, 8, hdr->prob_skip_false,
				     "prob_skip_false");
		if (err)
			return err;
	}
	if (!key) {
		err = vp8_check_mode_probs(inst, hdr);
		if (err)
			return err;
	}

	vp8_flush_ctx_probs(inst, hdr);
	if (!key)
		err = vp8_hwacc(inst, HWD_MV_UPDATE);
	return err;
}

/* VP8_InitBarrelShifter(ch1) and the token-partition address/size table. */
static int vp8_setup_partitions(struct vdec_vp8_hal_inst *inst,
				const struct v4l2_ctrl_vp8_frame *hdr,
				size_t bs_size)
{
	u32 base = inst->bs_buf.dma_addr;
	u32 end = base + bs_size + BS_PAD;
	u32 addr = base + inst->token_start;
	unsigned int n = hdr->num_dct_parts;
	size_t pos = inst->token_start;
	unsigned int i;
	int err;

	err = hal_init_shifter(inst, VDEC_HWB, base,
			       base + inst->first_part_end, end);
	if (err)
		return err;
	for (i = 0; i < (inst->first_part_end & 0xf); i++)
		vp8_raw_bits(inst, 1, 8);

	for (i = 0; i < n; i++) {
		u32 size;

		if (i + 1 < n) {
			size_t size_pos = inst->first_part_end + 3 * i;
			const u8 *p = inst->bs_buf.va + size_pos;

			size = p[0] | p[1] << 8 | p[2] << 16;
			/* Advance the hardware shifter across the 24-bit size. */
			vp8_raw_bits(inst, 1, 24);
		} else {
			size = bs_size - pos;
		}
		if (size != hdr->dct_part_sizes[i]) {
			mtk_vdec_err(inst->ctx, "partition %u size %u, control %u",
				     i, size, hdr->dct_part_sizes[i]);
			return -EINVAL;
		}
		if (size > bs_size - pos)
			return -EINVAL;
		hal_write(inst, VDEC_HWD, HWD_PART_ADDR(i), addr);
		hal_write(inst, VDEC_HWD, HWD_PART_SIZE(i), size);
		pos += size;
		addr += size;
	}
	if (pos != bs_size)
		return -EINVAL;

	hal_write(inst, VDEC_HWD, HWD_BITS_RESET, 0x100);
	hal_write(inst, VDEC_HWD, HWD_BITS_RESET, 0);
	return vp8_bool_init(inst, 1);
}

static u32 vp8_dc_quant(unsigned int q, s32 delta)
{
	return vp8_dc_qlookup[clamp((s32)q + delta, 0, 127)];
}

static u32 vp8_ac_quant(unsigned int q, s32 delta)
{
	return vp8_ac_qlookup[clamp((s32)q + delta, 0, 127)];
}

/* VP8_MbInitDequantizer: four segment entries of Y2, Y1 and UV DC/AC. */
static void vp8_write_dequant(struct vdec_vp8_hal_inst *inst,
			      const struct v4l2_ctrl_vp8_frame *hdr)
{
	const struct v4l2_vp8_segment *seg = &hdr->segment;
	const struct v4l2_vp8_quantization *quant = &hdr->quant;
	bool enabled = seg->flags & V4L2_VP8_SEGMENT_FLAG_ENABLED;
	bool delta = seg->flags & V4L2_VP8_SEGMENT_FLAG_DELTA_VALUE_MODE;
	unsigned int s;

	for (s = 0; s < 4; s++) {
		u32 q = quant->y_ac_qi;
		u32 dc, ac;

		if (enabled) {
			if (delta)
				q = clamp((s32)q + seg->quant_update[s], 0, 127);
			else
				q = clamp((s32)seg->quant_update[s], 0, 127);
		}
		dc = 2 * vp8_dc_quant(q, quant->y2_dc_delta);
		ac = max(8U, vp8_ac_quant(q, quant->y2_ac_delta) * 155 / 100);
		hal_write(inst, VDEC_LD, VLD_DEQUANT_ADDR, 16 * s);
		hal_write(inst, VDEC_LD, VLD_DEQUANT_DATA, dc << 16 | ac);

		dc = vp8_dc_quant(q, quant->y_dc_delta);
		ac = vp8_ac_quant(q, 0);
		hal_write(inst, VDEC_LD, VLD_DEQUANT_ADDR, 16 * s + 4);
		hal_write(inst, VDEC_LD, VLD_DEQUANT_DATA, dc << 16 | ac);

		dc = min(132U, vp8_dc_quant(q, quant->uv_dc_delta));
		ac = vp8_ac_quant(q, quant->uv_ac_delta);
		hal_write(inst, VDEC_LD, VLD_DEQUANT_ADDR, 16 * s + 8);
		hal_write(inst, VDEC_LD, VLD_DEQUANT_DATA, dc << 16 | ac);
	}
}

static u32 vp8_pack_s8(const s8 *p)
{
	return (u8)p[0] | (u32)(u8)p[1] << 8 |
	       (u32)(u8)p[2] << 16 | (u32)(u8)p[3] << 24;
}

static void vp8_write_loop_filter(struct vdec_vp8_hal_inst *inst,
				  const struct v4l2_ctrl_vp8_frame *hdr)
{
	const struct v4l2_vp8_segment *seg = &hdr->segment;
	const struct v4l2_vp8_loop_filter *lf = &hdr->lf;
	bool simple = lf->flags & V4L2_VP8_LF_FILTER_TYPE_SIMPLE;
	bool enabled = seg->flags & V4L2_VP8_SEGMENT_FLAG_ENABLED;
	bool delta = seg->flags & V4L2_VP8_SEGMENT_FLAG_DELTA_VALUE_MODE;
	u32 levels = 0;
	unsigned int i;

	if (!lf->level) {
		/* The vendor gets this reset from its per-frame power cycle. */
		hal_write(inst, VDEC_PP, PP_FILTER, 0);
		return;
	}

	for (i = 0; i < 4; i++) {
		s32 level = lf->level;

		if (enabled) {
			if (delta)
				level += seg->lf_update[i];
			else
				level = seg->lf_update[i];
		}
		levels |= (u32)clamp(level, 0, 63) << (8 * i);
	}
	hal_write(inst, VDEC_CM, MC_PP_DBLK_MODE, simple ? 2 : 3);
	hal_write(inst, VDEC_PP, PP_FILTER,
		  BIT(0) | simple << 4 |
		  !!(lf->flags & V4L2_VP8_LF_ADJ_ENABLE) << 8 |
		  (!V4L2_VP8_FRAME_IS_KEY_FRAME(hdr)) << 12 |
		  lf->sharpness_level << 16);
	hal_write(inst, VDEC_PP, PP_SEG_LEVELS, levels);
	hal_write(inst, VDEC_PP, PP_REF_DELTAS,
		  vp8_pack_s8(lf->ref_frm_delta));
	hal_write(inst, VDEC_PP, PP_MODE_DELTAS,
		  vp8_pack_s8(lf->mb_mode_delta));
}

static int vp8_get_pic(struct vdec_vp8_hal_inst *inst, struct vb2_buffer *vb,
		       u32 *y)
{
	struct vdec_pic_info *pic = &inst->ctx->picinfo;

	if (vb2_plane_size(vb, 0) < pic->fb_sz[0] + pic->fb_sz[1])
		return -EINVAL;
	*y = vb2_dma_contig_plane_dma_addr(vb, 0);
	/* MC 0x224 shifts Y by 9; the common C offset must be 128 aligned. */
	if (*y & 0x1ff || pic->fb_sz[0] & 0x7f)
		return -EINVAL;
	return 0;
}

static void vp8_get_ref(struct vdec_vp8_hal_inst *inst, u64 ts,
			unsigned int index, bool key)
{
	struct vb2_queue *vq = v4l2_m2m_get_dst_vq(inst->ctx->m2m_ctx);
	struct vb2_buffer *vb;
	int err = 0;

	inst->refs[index] = inst->cur_y;
	if (key)
		return;
	vb = vb2_find_buffer(vq, ts);
	if (vb)
		err = vp8_get_pic(inst, vb, &inst->refs[index]);
	if (!vb || err) {
		mtk_vdec_err(inst->ctx, "reference %u (ts %llu) is missing",
			     index, ts);
		inst->refs[index] = inst->cur_y;
	}
}

static int vp8_setup_refs(struct vdec_vp8_hal_inst *inst,
			  const struct v4l2_ctrl_vp8_frame *hdr,
			  struct vb2_buffer *dst)
{
	bool key = V4L2_VP8_FRAME_IS_KEY_FRAME(hdr);
	int err;

	err = vp8_get_pic(inst, dst, &inst->cur_y);
	if (err)
		return err;
	vp8_get_ref(inst, hdr->last_frame_ts, 0, key);
	vp8_get_ref(inst, hdr->golden_frame_ts, 1, key);
	vp8_get_ref(inst, hdr->alt_frame_ts, 2, key);
	return 0;
}

static void vp8_write_frame(struct vdec_vp8_hal_inst *inst,
			    const struct v4l2_ctrl_vp8_frame *hdr)
{
	static const u8 version_flags[4] = { 0, 6, 5, 0xf };
	struct vdec_pic_info *pic = &inst->ctx->picinfo;
	bool key = V4L2_VP8_FRAME_IS_KEY_FRAME(hdr);
	bool seg_enabled = hdr->segment.flags & V4L2_VP8_SEGMENT_FLAG_ENABLED;
	u32 w_mbs = DIV_ROUND_UP(hdr->width, 16);
	u32 h_mbs = DIV_ROUND_UP(hdr->height, 16);
	u32 c = inst->cur_y + pic->fb_sz[0];
	u32 end = c + pic->fb_sz[1];
	u32 flags = version_flags[hdr->version];
	u32 val;

	/* VP8_ParseFrameHeader and VP8_DecStart picture registers. */
	hal_write(inst, VDEC_TOP, TOP_PIC_SIZE_MBS,
		  (h_mbs - 1) << 16 | (w_mbs - 1));
	hal_write(inst, VDEC_HWD, HWD_FRAME,
		  (!key) | ((inst->first_part_end & 0x7ffff) << 8));
	val = inst->clamping | seg_enabled << 4 |
	      (seg_enabled &&
	       (hdr->segment.flags & V4L2_VP8_SEGMENT_FLAG_UPDATE_MAP)) << 8 |
	      inst->log2_parts << 12 |
	      !!(hdr->flags & V4L2_VP8_FRAME_FLAG_MB_NO_SKIP_COEFF) << 16;
	hal_write(inst, VDEC_HWD, HWD_SEGMENT, val);
	if (key) {
		hal_write(inst, VDEC_HWD, HWD_PROBS, hdr->prob_skip_false);
	} else {
		hal_write(inst, VDEC_HWD, HWD_PROBS,
			  hdr->prob_skip_false | hdr->prob_intra << 8 |
			  hdr->prob_last << 16 | (u32)hdr->prob_gf << 24);
		hal_write(inst, VDEC_AV, MV_REF_SIGN_BIAS,
			  (!!(hdr->flags & V4L2_VP8_FRAME_FLAG_SIGN_BIAS_GOLDEN)) |
			  (!!(hdr->flags & V4L2_VP8_FRAME_FLAG_SIGN_BIAS_ALT)) << 1);
	}

	hal_write(inst, VDEC_CM, MC_PIC_W, w_mbs * 16);
	hal_write(inst, VDEC_CM, MC_PIC_H, h_mbs * 16);
	hal_write(inst, VDEC_CM, MC_STRIDE_MBS, pic->buf_w / 16);
	hal_write(inst, VDEC_CM, MC_STRIDE_MBS2, pic->buf_w / 16);
	hal_write(inst, VDEC_CM, MC_W_MBS_M1, w_mbs - 1);
	hal_write(inst, VDEC_CM, MC_H_MBS_M1, h_mbs - 1);
	val = hal_read(inst, VDEC_CM, MC_VP8_SETTING);
	hal_write(inst, VDEC_CM, MC_VP8_SETTING,
		  ((val & 1) | (flags & BIT(2)) << 2 | (flags & BIT(3)) << 5) ^ BIT(4));

	/* Wrapper buffers match both the MT6797 stock path and MT8183 sizes. */
	hal_write(inst, VDEC_TOP, TOP_VLD_WORKBUF, inst->vld_buf.dma_addr);
	hal_write(inst, VDEC_TOP, TOP_SEGID_BUF, inst->seg_id_buf.dma_addr);
	hal_write(inst, VDEC_TOP, TOP_PRED_SRAM_CFG, 0xc0000000);
	hal_write(inst, VDEC_TOP, TOP_PRED_MODE, 0x13);
	hal_write(inst, VDEC_CM, MC_DDR3_EN, 1);
	hal_write(inst, VDEC_CM, MC_WRAPPER_SWITCH, 0);
	hal_write(inst, VDEC_CM, MC_WRAPPER_SWITCH, 1);
	hal_set_bits(inst, VDEC_PP, PP_SPECIAL_MODE, BIT(12));
	hal_write(inst, VDEC_CM, MC_WRAP_Y, inst->wrap_y_buf.dma_addr >> 4);
	hal_write(inst, VDEC_CM, MC_WRAP_C, inst->wrap_c_buf.dma_addr >> 4);

	hal_write(inst, VDEC_CM, MC_REF_LAST_Y, inst->refs[0]);
	hal_write(inst, VDEC_CM, MC_REF_GOLDEN_Y, inst->refs[1]);
	hal_write(inst, VDEC_CM, MC_REF_ALT_Y, inst->refs[2]);
	hal_write(inst, VDEC_CM, MC_C_OFFSET, pic->fb_sz[0]);
	hal_write(inst, VDEC_CM, MC_OUT_Y, inst->cur_y >> 9);
	hal_write(inst, VDEC_CM, MC_OUT_C, c >> 8);
	hal_write(inst, VDEC_CM, MC_PP_ENABLE, 1);
	hal_write(inst, VDEC_CM, MC_PP_WB_BY_POST, 1);
	hal_set_bits(inst, VDEC_MISC, MISC_LAT_BUF_BYPASS, 1);
	val = hal_read(inst, VDEC_LD, VLD_UNK_120);
	hal_write(inst, VDEC_TOP, TOP_ERR_CONCEAL, (val & 0x9fffffff) | 0x20000000);
	hal_write(inst, VDEC_CM, MC_PIC_END, end >> 4);
	hal_write(inst, VDEC_CM, MC_PIC_START, inst->cur_y >> 4);
	hal_write(inst, VDEC_CM, MC_PIC_RANGE_EN, 1);
	hal_write(inst, VDEC_CM, MC_WORKBUF0, inst->mc_buf0.dma_addr);
	hal_write(inst, VDEC_CM, MC_WORKBUF1, inst->mc_buf1.dma_addr);
}

static void hal_recover(struct vdec_vp8_hal_inst *inst)
{
	u32 val;

	hal_set_bits(inst, VDEC_MISC, MISC_SAFE_BREAK, 1);
	if (readl_poll_timeout(hal_reg(inst, VDEC_MISC, MISC_SAFE_BREAK_STATUS), val,
			       (val & 0x11) == 0x11, 0, POLL_TIMEOUT_US))
		mtk_vdec_err(inst->ctx, "safe break timeout: 0x%08x", val);
	hal_write(inst, VDEC_LD, VLD_SRST, 0x101);
	hal_write(inst, VDEC_LD, VLD_SRST, 0);
	hal_write(inst, VDEC_HWB, VLD_SRST, 0x101);
	hal_write(inst, VDEC_HWB, VLD_SRST, 0);

	val = hal_read(inst, VDEC_MISC, MISC_SAFE_BREAK);
	hal_write(inst, VDEC_MISC, MISC_SAFE_BREAK, val & ~1);
	hal_set_bits(inst, VDEC_MISC, MISC_IRQ_STATUS, 0x11);
	val = hal_read(inst, VDEC_MISC, MISC_IRQ_STATUS);
	hal_write(inst, VDEC_MISC, MISC_IRQ_STATUS, val & ~0x10);
	inst->ctx->int_cond[MTK_VDEC_CORE] = 0;
}

static int hal_check_result(struct vdec_vp8_hal_inst *inst,
			    const struct v4l2_ctrl_vp8_frame *hdr)
{
	u32 err = hal_read(inst, VDEC_HWD, HWD_ERROR) & HWD_ERROR_MASK;
	u32 done0 = hal_read(inst, VDEC_HWD, HWD_DONE0);
	u32 done1 = hal_read(inst, VDEC_HWD, HWD_DONE1);
	u32 mbx = hal_read(inst, VDEC_CM, MC_LAST_MBX);
	u32 mby = hal_read(inst, VDEC_CM, MC_LAST_MBY);

	mtk_vdec_debug(inst->ctx,
		       "irq 0x%x err 0x%x done 0x%x/0x%x last MB (%u, %u)",
		       inst->ctx->irq_status, err, done0, done1, mbx, mby);
	mtk_vdec_debug(inst->ctx,
		       "crc 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x 0x%x",
		       hal_read(inst, VDEC_MISC, MISC_CRC(0)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(1)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(2)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(3)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(4)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(5)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(6)),
		       hal_read(inst, VDEC_MISC, MISC_CRC(7)));
	if (err || (!(done0 & 1) && !(done1 & 1))) {
		mtk_vdec_err(inst->ctx,
			     "decode error 0x%x done 0x%x/0x%x last MB (%u, %u) of (%u, %u)",
			     err, done0, done1, mbx, mby,
			     DIV_ROUND_UP(hdr->width, 16) - 1,
			     DIV_ROUND_UP(hdr->height, 16) - 1);
		return -EIO;
	}
	return 0;
}

static int vp8_check_frame(struct vdec_vp8_hal_inst *inst,
			   const struct v4l2_ctrl_vp8_frame *hdr,
			   size_t bs_size)
{
	const u8 *buf = inst->bs_buf.va;
	bool key = V4L2_VP8_FRAME_IS_KEY_FRAME(hdr);
	size_t hdr_len = key ? 10 : 3;
	size_t sizes_len;
	u32 tag, first_size;
	u64 total = 0;
	unsigned int i;

	if (bs_size < hdr_len || !hdr->width || !hdr->height ||
	    hdr->version > 3)
		return -EINVAL;
	if (hdr->num_dct_parts != 1 && hdr->num_dct_parts != 2 &&
	    hdr->num_dct_parts != 4 && hdr->num_dct_parts != 8)
		return -EINVAL;
	if (hdr->width > inst->ctx->picinfo.buf_w ||
	    hdr->height > inst->ctx->picinfo.buf_h) {
		mtk_vdec_err(inst->ctx, "frame %ux%u exceeds the %ux%u buffers",
			     hdr->width, hdr->height,
			     inst->ctx->picinfo.buf_w, inst->ctx->picinfo.buf_h);
		return -EINVAL;
	}

	tag = buf[0] | buf[1] << 8 | buf[2] << 16;
	first_size = tag >> 5;
	if (!!(tag & 1) == key || ((tag >> 1) & 7) != hdr->version ||
	    !!(tag & BIT(4)) != !!(hdr->flags & V4L2_VP8_FRAME_FLAG_SHOW_FRAME) ||
	    first_size != hdr->first_part_size)
		return -EINVAL;
	if (key) {
		u32 width, height;

		if (buf[3] != 0x9d || buf[4] != 0x01 || buf[5] != 0x2a)
			return -EINVAL;
		width = get_unaligned_le16(buf + 6);
		height = get_unaligned_le16(buf + 8);
		if ((width & 0x3fff) != hdr->width ||
		    (height & 0x3fff) != hdr->height ||
		    (width >> 14) != hdr->horizontal_scale ||
		    (height >> 14) != hdr->vertical_scale)
			return -EINVAL;
	}
	if (first_size > bs_size - hdr_len)
		return -EINVAL;
	inst->first_part_end = hdr_len + first_size;
	sizes_len = 3 * (hdr->num_dct_parts - 1);
	if (sizes_len > bs_size - inst->first_part_end)
		return -EINVAL;
	inst->token_start = inst->first_part_end + sizes_len;
	for (i = 0; i < hdr->num_dct_parts; i++) {
		if (total + hdr->dct_part_sizes[i] > bs_size - inst->token_start)
			return -EINVAL;
		total += hdr->dct_part_sizes[i];
	}
	if (total != bs_size - inst->token_start)
		return -EINVAL;
	return 0;
}

static int vp8_decode_frame(struct vdec_vp8_hal_inst *inst,
			    const struct v4l2_ctrl_vp8_frame *hdr)
{
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	u32 base = inst->bs_buf.dma_addr;
	u32 end = base + inst->bs_size + BS_PAD;
	bool key = V4L2_VP8_FRAME_IS_KEY_FRAME(hdr);
	unsigned int i;
	int err;

	if (key)
		memset(inst->seg_id_buf.va, 0, inst->seg_id_buf.size);

	hal_reset_channel(inst, VDEC_LD);
	/* H.264's DRAM range check is not used by the VP8 wrapper path. */
	hal_write(inst, VDEC_MISC, MISC_DRAM_RANGE_EN,
		  hal_read(inst, VDEC_MISC, MISC_DRAM_RANGE_EN) & ~1);
	err = hal_init_shifter(inst, VDEC_LD, base, base, end);
	if (err)
		goto out;
	hal_write(inst, VDEC_HWD, HWD_BITS_RESET, 1);
	hal_write(inst, VDEC_HWD, HWD_BITS_RESET, 0);
	hal_reset_channel(inst, VDEC_HWB);
	hal_write(inst, VDEC_HWB, VLD_RING_START, base >> 6);
	hal_write(inst, VDEC_HWB, VLD_RING_END, end >> 6);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON, 1);

	/* Skip the uncompressed frame tag before arming partition zero. */
	for (i = 0; i < (key ? 10 : 3); i++)
		vp8_raw_bits(inst, 0, 8);
	err = vp8_bool_init(inst, 0);
	if (err)
		goto out;
	err = vp8_replay_header(inst, hdr);
	if (err)
		goto out;
	err = vp8_setup_partitions(inst, hdr, inst->bs_size);
	if (err)
		goto out;

	vp8_write_frame(inst, hdr);
	vp8_write_dequant(inst, hdr);
	vp8_write_loop_filter(inst, hdr);
	hal_write(inst, VDEC_MISC, MISC_IRQ_CON,
		  ((hal_read(inst, VDEC_CM, MC_PP_ENABLE) & 1) << 1) | 1);
	hal_write(inst, VDEC_HWD, HWD_START, 1);
	hal_write(inst, VDEC_HWD, HWD_START, 0);

	if (mtk_vcodec_wait_for_done_ctx(ctx, MTK_INST_IRQ_RECEIVED,
					 WAIT_INTR_TIMEOUT_MS, MTK_VDEC_CORE)) {
		hal_check_result(inst, hdr);
		err = -ETIMEDOUT;
		goto out;
	}
	err = hal_check_result(inst, hdr);
	if (err)
		hal_recover(inst);
	return err;

out:
	/* A timed out step may have left either VLD or the decoder running. */
	if (err == -ETIMEDOUT)
		hal_recover(inst);
	return err;
}

static int vdec_vp8_hal_decode(void *h_vdec, struct mtk_vcodec_mem *bs,
			       struct vdec_fb *unused, bool *res_chg)
{
	struct vdec_vp8_hal_inst *inst = h_vdec;
	struct mtk_vcodec_dec_ctx *ctx = inst->ctx;
	const struct v4l2_ctrl_vp8_frame *hdr;
	struct mtk_video_dec_buf *src_buf, *dst_buf;
	struct vdec_fb *fb;
	size_t plane_sz;
	int err;

	*res_chg = false;
	/* bs NULL means flush: there is no queued work in the hardware. */
	if (!bs)
		return 0;

	hdr = mtk_vdec_h264_get_ctrl_ptr(ctx, V4L2_CID_STATELESS_VP8_FRAME);
	if (IS_ERR(hdr))
		return -EINVAL;

	fb = ctx->dev->vdec_pdata->get_cap_buffer(ctx);
	if (!fb)
		return -ENOMEM;
	src_buf = container_of(bs, struct mtk_video_dec_buf, bs_buffer);
	dst_buf = container_of(fb, struct mtk_video_dec_buf, frame_buffer);
	v4l2_m2m_buf_copy_metadata(&src_buf->m2m_buf.vb, &dst_buf->m2m_buf.vb);

	err = vp8_setup_refs(inst, hdr, &dst_buf->m2m_buf.vb.vb2_buf);
	if (err)
		return err;

	plane_sz = vb2_plane_size(&src_buf->m2m_buf.vb.vb2_buf, 0);
	if (bs->size > plane_sz)
		return -EINVAL;
	err = hal_alloc(inst, &inst->bs_buf, plane_sz + BS_PAD);
	if (err)
		return err;
	memcpy(inst->bs_buf.va, bs->va, bs->size);
	memset(inst->bs_buf.va + bs->size, 0, BS_PAD);
	inst->bs_size = bs->size;

	err = vp8_check_frame(inst, hdr, bs->size);
	if (!err)
		err = vp8_decode_frame(inst, hdr);
	return err;
}

static int vdec_vp8_hal_init(struct mtk_vcodec_dec_ctx *ctx)
{
	struct vdec_vp8_hal_inst *inst;
	int err;

	inst = kzalloc_obj(*inst);
	if (!inst)
		return -ENOMEM;
	inst->ctx = ctx;

	err = hal_alloc(inst, &inst->vld_buf, VP8_VLD_WORKBUF_SZ);
	if (!err)
		err = hal_alloc(inst, &inst->mc_buf0, MC_WORKBUF0_SZ);
	if (!err)
		err = hal_alloc(inst, &inst->mc_buf1, MC_WORKBUF1_SZ);
	if (!err)
		err = hal_alloc(inst, &inst->seg_id_buf, VP8_SEG_ID_SZ);
	if (!err)
		err = hal_alloc(inst, &inst->wrap_y_buf, VP8_PP_WRAP_SZ);
	if (!err)
		err = hal_alloc(inst, &inst->wrap_c_buf, VP8_PP_WRAP_SZ);
	if (err)
		goto error_free;
	memset(inst->seg_id_buf.va, 0, inst->seg_id_buf.size);
	ctx->drv_handle = inst;
	return 0;

error_free:
	if (inst->wrap_c_buf.va)
		mtk_vcodec_mem_free(ctx, &inst->wrap_c_buf);
	if (inst->wrap_y_buf.va)
		mtk_vcodec_mem_free(ctx, &inst->wrap_y_buf);
	if (inst->seg_id_buf.va)
		mtk_vcodec_mem_free(ctx, &inst->seg_id_buf);
	if (inst->mc_buf1.va)
		mtk_vcodec_mem_free(ctx, &inst->mc_buf1);
	if (inst->mc_buf0.va)
		mtk_vcodec_mem_free(ctx, &inst->mc_buf0);
	if (inst->vld_buf.va)
		mtk_vcodec_mem_free(ctx, &inst->vld_buf);
	kfree(inst);
	return err;
}

static void vdec_vp8_hal_deinit(void *h_vdec)
{
	struct vdec_vp8_hal_inst *inst = h_vdec;

	mtk_vcodec_mem_free(inst->ctx, &inst->vld_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->mc_buf0);
	mtk_vcodec_mem_free(inst->ctx, &inst->mc_buf1);
	mtk_vcodec_mem_free(inst->ctx, &inst->seg_id_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->wrap_y_buf);
	mtk_vcodec_mem_free(inst->ctx, &inst->wrap_c_buf);
	if (inst->bs_buf.va)
		mtk_vcodec_mem_free(inst->ctx, &inst->bs_buf);
	kfree(inst);
}

static int vdec_vp8_hal_get_param(void *h_vdec, enum vdec_get_param_type type,
				  void *out)
{
	struct vdec_vp8_hal_inst *inst = h_vdec;
	struct vdec_pic_info *pic = &inst->ctx->picinfo;

	switch (type) {
	case GET_PARAM_PIC_INFO:
		/* Single-allocation MM21 matches H.264/HEVC on MT6797. */
		pic->buf_w = ALIGN(pic->pic_w, VCODEC_DEC_ALIGNED_64);
		pic->buf_h = ALIGN(pic->pic_h, VCODEC_DEC_ALIGNED_64);
		pic->fb_sz[0] = pic->buf_w * pic->buf_h;
		pic->fb_sz[1] = pic->fb_sz[0] >> 1;
		*(struct vdec_pic_info *)out = *pic;
		return 0;
	case GET_PARAM_DPB_SIZE:
		*(unsigned int *)out = VP8_DPB_SIZE;
		return 0;
	default:
		return -EINVAL;
	}
}

const struct vdec_common_if vdec_vp8_slice_hal_if = {
	.init		= vdec_vp8_hal_init,
	.decode		= vdec_vp8_hal_decode,
	.get_param	= vdec_vp8_hal_get_param,
	.deinit		= vdec_vp8_hal_deinit,
};
