// SPDX-License-Identifier: GPL-2.0-only
/* The private IPE controls on a bare handler, without a video device. */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>

static struct v4l2_ctrl *ipe_m2m_find(struct icp_m2m_ctx *ctx, u32 id)
{
	return v4l2_ctrl_find(&ctx->ctrls, id);
}

static int ipe_m2m_set(struct icp_m2m_ctx *ctx, u32 id, u32 type, const void *p)
{
	return v4l2_ctrl_s_ctrl_compound(ipe_m2m_find(ctx, id), type, p);
}

static struct icp_m2m_ctx *ipe_m2m_ctx(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_m2m_setup_ctrls(ctx), 0);
	return ctx;
}

static void ipe_m2m_asf_defaults(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	struct v4l2_ctrl *stages = ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_STAGES);

	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS, V4L2_CID_USER_BASE + 0x1305);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_ASF_REGS, V4L2_CID_USER_BASE + 0x1306);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_ASF_LUT, V4L2_CID_USER_BASE + 0x1307);
	KUNIT_EXPECT_EQ(test, stages->maximum, 0x7ff);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_FALSE(test, ctx->iq.asf_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_EN], 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_LUT)->elems,
			ICP_IPE_ASF_LUT_ROWS * ICP_IPE_ASF_LUT_SIZE);
	/* Bit 4 turns the stage on; bit 11 is not a stage and is masked off. */
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, QCOM_ICP_IPE_STAGE_ASF), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.asf_enable);
	KUNIT_EXPECT_FALSE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, BIT(11)), 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_g_ctrl(stages), 0);
	KUNIT_EXPECT_FALSE(test, ctx->iq.asf_enable);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static void ipe_m2m_asf_payloads(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	s32 *params = kunit_kzalloc(test, sizeof(ctx->iq.asf.params), GFP_KERNEL);
	u32 *regs = kunit_kzalloc(test, sizeof(ctx->iq.asf.reg), GFP_KERNEL);
	u8 *lut = kunit_kzalloc(test, sizeof(ctx->iq.asf.lut), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, params);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	KUNIT_ASSERT_NOT_NULL(test, lut);
	params[ICP_IPE_ASF_EN] = 1;
	params[ICP_IPE_ASF_LAYER_1_EN] = 1;
	params[ICP_IPE_ASF_SP] = 16;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS,
					  V4L2_CTRL_TYPE_INTEGER, params), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_SP], 16);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_LAYER_1_EN], 1);
	/* Bits inside the fields of the first words; bit 9 of word 0 is reserved. */
	regs[0] = 0x1ff;
	regs[2] = 0x1;
	regs[3] = 0xff;
	regs[4] = 0xffff;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_REGS,
					  V4L2_CTRL_TYPE_U32, regs), 0);
	KUNIT_EXPECT_EQ(test, memcmp(ctx->iq.asf.reg, regs, sizeof(ctx->iq.asf.reg)), 0);
	for (i = 0; i < sizeof(ctx->iq.asf.lut); i++)
		lut[i] = i * 5;
	memset(&lut[16 * ICP_IPE_ASF_LUT_SIZE + ICP_IPE_ASF_SKIN_ENTRIES], 0,
	       2 * ICP_IPE_ASF_LUT_SIZE - ICP_IPE_ASF_SKIN_ENTRIES);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_LUT,
					  V4L2_CTRL_TYPE_U8, lut), 0);
	KUNIT_EXPECT_EQ(test, memcmp(ctx->iq.asf.lut, lut, sizeof(ctx->iq.asf.lut)), 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_STAGES),
					       QCOM_ICP_IPE_STAGE_ASF), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);

	/* A rejected payload leaves the state alone. */
	params[ICP_IPE_ASF_SP] = 17;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS,
					  V4L2_CTRL_TYPE_INTEGER, params), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_SP], 16);
	params[ICP_IPE_ASF_SP] = 16;
	params[ICP_IPE_ASF_EN] = 0;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS,
					  V4L2_CTRL_TYPE_INTEGER, params), -ERANGE);
	regs[0] |= BIT(9);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_REGS,
					  V4L2_CTRL_TYPE_U32, regs),
			-ERANGE);
	KUNIT_EXPECT_NE(test, ctx->iq.asf.reg[0], regs[0]);
	lut[17 * ICP_IPE_ASF_LUT_SIZE + 200] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_LUT,
					  V4L2_CTRL_TYPE_U8, lut),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.lut[17][200], 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static void ipe_m2m_ltm_payloads(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	u32 *params = kunit_kzalloc(test, sizeof(ctx->iq.ltm.params), GFP_KERNEL);
	u32 *lut = kunit_kzalloc(test, sizeof(ctx->iq.ltm.lut), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, params);
	KUNIT_ASSERT_NOT_NULL(test, lut);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS, V4L2_CID_USER_BASE + 0x130a);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_LTM_LUTS, V4L2_CID_USER_BASE + 0x130b);
	/* The tables can be prepared, but LTM is never enabled by default. */
	KUNIT_EXPECT_FALSE(test, ctx->iq.ltm_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[0], 1);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[ICP_IPE_LTM_DC_EN], 1);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[ICP_IPE_LTM_IP_EN], 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_LTM_LUTS)->elems,
			ICP_IPE_LTM_LUT_WORDS);

	lut[0] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_LTM_LUTS,
					  V4L2_CTRL_TYPE_U32, lut), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.lut[0], 1);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_STAGES),
					       QCOM_ICP_IPE_STAGE_LTM), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ltm_enable);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);

	/* Rejections leave both the typed payload and the active program unchanged. */
	lut[ICP_IPE_LTM_LUT_WORDS - 1] = BIT(28);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_LTM_LUTS,
					  V4L2_CTRL_TYPE_U32, lut), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.lut[ICP_IPE_LTM_LUT_WORDS - 1], 0);
	params[0] = 1;
	params[ICP_IPE_LTM_DC_EN] = 1;
	params[ICP_IPE_LTM_IP_EN] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(&ctx->iq), BIT(5));
	params[10] = 1024;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[10], 0);
	/* A module-disabled payload is also accepted, preserving IDs 0x130a/b. */
	params[0] = params[10] = 0;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[0], 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static void ipe_m2m_ltm_preserves_colour(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	struct v4l2_ctrl *stages = ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_STAGES);

	KUNIT_ASSERT_NOT_NULL(test, stages);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, QCOM_ICP_IPE_STAGE_CCM |
					       QCOM_ICP_IPE_STAGE_LTM), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ltm_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.ccm.coefficient[0][0], 512);
	KUNIT_EXPECT_EQ(test, ctx->iq.ccm.coefficient[1][1], 512);
	KUNIT_EXPECT_EQ(test, ctx->iq.ccm.coefficient[2][2], 512);
	/* The direct client's disabled module retains the 8-bit identity colour stage. */
	ctx->iq.ltm.params[ICP_IPE_LTM_EN] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	KUNIT_EXPECT_EQ(test, stages->val, QCOM_ICP_IPE_STAGE_CCM | QCOM_ICP_IPE_STAGE_LTM);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static void ipe_m2m_format_sizes(struct kunit *test)
{
	struct v4l2_pix_format pix = {
		.width = 2016, .height = 1136, .bytesperline = 2016,
	};

	icp_m2m_prepare_format(&pix);
	KUNIT_EXPECT_EQ(test, pix.width, 2016);
	KUNIT_EXPECT_EQ(test, pix.height, 1136);
	KUNIT_EXPECT_EQ(test, pix.bytesperline, 2016);
	KUNIT_EXPECT_EQ(test, pix.sizeimage, 2016 * 1136 * 3 / 2);
	KUNIT_EXPECT_EQ(test, pix.pixelformat, V4L2_PIX_FMT_NV12);

	/* A BPS capture buffer is imported at its own stride. */
	pix.width = 4624;
	pix.height = 3468;
	pix.bytesperline = 4624;
	icp_m2m_prepare_format(&pix);
	KUNIT_EXPECT_EQ(test, pix.bytesperline, 4624);
	KUNIT_EXPECT_EQ(test, pix.sizeimage, 4624 * 3468 * 3 / 2);
}

static void ipe_m2m_tf_payloads(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	struct v4l2_ctrl *stages = ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_STAGES);
	u32 params[ICP_IPE_TF_PARAMS] = { 1, [4] = 1, [5] = 1, [43] = 256 };
	u32 refinement[ICP_IPE_TF_REFINEMENT] = { [27] = 1 };
	u32 regs[ICP_IPE_TF_REGS] = {};

	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_TF_PARAMS, V4L2_CID_USER_BASE + 0x130c);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_TF_RESET, V4L2_CID_USER_BASE + 0x130f);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_TF_ICA, V4L2_CID_USER_BASE + 0x1310);
	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_INPUT_ICA, V4L2_CID_USER_BASE + 0x1311);
	KUNIT_EXPECT_FALSE(test, ctx->iq.tf_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[0], 1);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[43], 256);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.refinement[27], 1);
	params[38] = (u32)-123456;
	params[39] = (u32)-234567;
	params[40] = 17;
	params[41] = 29;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_TF_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[4], 1);
	KUNIT_EXPECT_EQ(test, (s32)ctx->iq.tf.params[38], -123456);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_TF_REGS,
					  V4L2_CTRL_TYPE_U32, regs), 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT,
					  V4L2_CTRL_TYPE_U32, refinement), 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, QCOM_ICP_IPE_STAGE_TF), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.tf_enable);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	params[30] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_TF_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[30], 0);
	regs[1] = BIT(18);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_TF_REGS,
					  V4L2_CTRL_TYPE_U32, regs), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.reg[1], 0);
	struct v4l2_ctrl *reset = ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_TF_RESET);

	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(reset, 0), 0);
	KUNIT_EXPECT_TRUE(test, ctx->tf_reset);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

/*
 * Stock comparison. The private blob (cameras/ipe/ipe_params.py --golden, never
 * in the tree) holds, per stock still, the control payloads computed from tuning
 * and the registers, DMI tables and IQ words of the captured IPE frame.
 */
#define IPE_T_GOLDEN	"qcom-icp-test/ipe-golden.bin"
#define IPE_T_MAGIC	0x47455049
#define IPE_T_WIDTH	4624
#define IPE_T_HEIGHT	3468
#define IPE_T_STRIPES	SZ_1M
#define IPE_T_REG_MAX	2048
#define IPE_T_DMI_MAX	48
enum { IPE_T_REG, IPE_T_DMI, IPE_T_IQ };

struct ipe_t_emitted {
	struct {
		u32 array, offset, value;
	} reg[IPE_T_REG_MAX];
	struct {
		u32 cfg, sel, bytes;
		const u8 *data;
	} dmi[IPE_T_DMI_MAX];
	unsigned int regs, dmis;
};

static void ipe_t_buffer(struct kunit *test, struct icp_ipe_buffer *b, u32 *iova,
			 size_t size, bool cpu)
{
	if (cpu) {
		b->vaddr = kunit_kzalloc(test, size, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, b->vaddr);
	}
	b->iova = *iova;
	b->size = size;
	*iova += ALIGN(size, SZ_64K) + SZ_64K;
}

static struct icp_ipe_frame_buffers *ipe_t_buffers(struct kunit *test)
{
	struct icp_ipe_frame_buffers *b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	const size_t luma = IPE_T_WIDTH * IPE_T_HEIGHT;
	u32 iova = 0x20000000;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, b);
	ipe_t_buffer(test, &b->package, &iova, sizeof(struct icp_ipe_frame_package), true);
	ipe_t_buffer(test, &b->iq, &iova, sizeof(struct icp_ipe_iq_settings), true);
	ipe_t_buffer(test, &b->stripes, &iova, IPE_T_STRIPES, true);
	ipe_t_buffer(test, &b->iq_program, &iova, sizeof(struct icp_ipe_iq_program), true);
	ipe_t_buffer(test, &b->scratch, &iova, SZ_1M, false);
	ipe_t_buffer(test, &b->cdm, &iova, SZ_1M, false);
	for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
		ipe_t_buffer(test, &b->input[i], &iova, i ? luma / 2 : luma, false);
		ipe_t_buffer(test, &b->output[i], &iova, i ? luma / 2 : luma, false);
		ipe_t_buffer(test, &b->reference_input[i], &iova, i ? luma / 2 : luma, false);
		ipe_t_buffer(test, &b->reference_output[i], &iova, i ? luma / 2 : luma, false);
	}
	return b;
}

/* Read back the programs of a built frame as register writes and DMI uploads. */
static void ipe_t_decode(struct kunit *test, const struct icp_ipe_frame_buffers *b,
			 struct ipe_t_emitted *e)
{
	const struct icp_ipe_frame_package *package = b->package.vaddr;
	const u8 *base = b->iq_program.vaddr;
	unsigned int a, k, i;

	e->regs = 0;
	e->dmis = 0;
	for (a = 0; a < ICP_IPE_NUM_PROGRAM_ARRAYS; a++) {
		const struct icp_ipe_program_array *array = &package->array[a];

		for (k = 0; k < le32_to_cpu(array->count); k++) {
			const struct icp_ipe_program *prog = &array->program[k];
			u64 bl = le64_to_cpu(prog->base_length);
			const __le32 *p, *end;

			if (le32_to_cpu(prog->type) == ICP_IPE_PROGRAM_SKIP)
				continue;
			p = (const void *)(base + ((u32)bl - b->iq_program.iova));
			end = p + ((bl >> 44) + 1) / 4;
			while (p < end) {
				u32 header = le32_to_cpu(*p++);
				u32 count = header & 0xffffff;

				if (header >> 24 == 3) {
					u32 offset = le32_to_cpu(*p++) & 0xffffff;

					KUNIT_ASSERT_LE(test, e->regs + count, IPE_T_REG_MAX);
					for (i = 0; i < count; i++, e->regs++) {
						e->reg[e->regs].array = a;
						e->reg[e->regs].offset = offset + 4 * i;
						e->reg[e->regs].value = le32_to_cpu(*p++);
					}
				} else {
					u32 address = le32_to_cpu(p[0]);
					u32 cfg = le32_to_cpu(p[1]);

					KUNIT_ASSERT_EQ(test, header >> 24, 1);
					KUNIT_ASSERT_LT(test, e->dmis, IPE_T_DMI_MAX);
					e->dmi[e->dmis].cfg = cfg & 0xffffff;
					e->dmi[e->dmis].sel = cfg >> 24;
					e->dmi[e->dmis].bytes = count + 1;
					e->dmi[e->dmis++].data =
						base + (address - b->iq_program.iova);
					p += 2;
				}
			}
		}
	}
}

/* Compare one register run against what array got; returns the words compared. */
static unsigned int ipe_t_regs(struct kunit *test, const struct ipe_t_emitted *e,
			       u32 array, u32 as, u32 offset, const u8 *data, u32 bytes)
{
	unsigned int i, j;

	for (i = 0; i < bytes / 4; i++) {
		for (j = 0; j < e->regs; j++)
			if (e->reg[j].array == array && e->reg[j].offset == offset + 4 * i)
				break;
		if (j == e->regs) {
			KUNIT_FAIL(test, "array %u: register %#x not written", as, offset + 4 * i);
			break;
		}
		if (e->reg[j].value != get_unaligned_le32(data + 4 * i)) {
			KUNIT_FAIL(test, "array %u: register %#x is %#x, stock %#x", as,
				   offset + 4 * i, e->reg[j].value,
				   get_unaligned_le32(data + 4 * i));
			break;
		}
	}
	return bytes / 4;
}

static void ipe_t_build(struct kunit *test, struct icp_m2m_ctx *ctx,
			const struct icp_ipe_frame_buffers *b, struct ipe_t_emitted *e)
{
	const struct icp_ipe_config config = {
		.width = IPE_T_WIDTH, .height = IPE_T_HEIGHT, .stride = IPE_T_WIDTH,
		.tf_enable = ctx->iq.tf_enable,
	};
	const struct icp_ipe_requirements requirements = {
		.scratch_bytes = SZ_1M, .cdm_bytes = SZ_64K,
	};
	struct icp_ipe_frame_buffers buffers = *b;

	if (!config.tf_enable) {
		memset(buffers.reference_input, 0, sizeof(buffers.reference_input));
		memset(buffers.reference_output, 0, sizeof(buffers.reference_output));
	}
	KUNIT_ASSERT_EQ(test, icp_ipe_frame_build(&config, &requirements, &buffers,
						  &ctx->iq, 1, 0), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements, &buffers,
						     &ctx->iq), 0);
	ipe_t_decode(test, &buffers, e);
}

/* Set one block of control records, each through its validator. */
static const u8 *ipe_t_apply(struct kunit *test, struct icp_m2m_ctx *ctx, const u8 *p)
{
	const u8 *end = p + 4 + get_unaligned_le32(p);

	for (p += 4; p < end;) {
		struct v4l2_ctrl *ctrl = ipe_m2m_find(ctx, get_unaligned_le32(p));
		u32 bytes = get_unaligned_le32(p + 4);
		void *value = kunit_kmalloc(test, bytes, GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, ctrl);
		KUNIT_ASSERT_NOT_NULL(test, value);
		KUNIT_ASSERT_EQ(test, bytes, ctrl->elems * ctrl->elem_size);
		memcpy(value, p + 8, bytes);
		if (ctrl->type == V4L2_CTRL_TYPE_BITMASK)
			KUNIT_ASSERT_EQ(test, v4l2_ctrl_s_ctrl(ctrl, *(u32 *)value), 0);
		else
			KUNIT_ASSERT_EQ_MSG(test,
					    v4l2_ctrl_s_ctrl_compound(ctrl, ctrl->type, value), 0,
					    "control %s", ctrl->name);
		kunit_kfree(test, value);
		p += 8 + bytes;
	}
	return p;
}

static void ipe_m2m_stock(struct kunit *test)
{
	struct icp_ipe_frame_buffers *b = ipe_t_buffers(test);
	struct ipe_t_emitted *e = kunit_kzalloc(test, sizeof(*e), GFP_KERNEL);
	const u8 *p, *end;
	const struct firmware *fw;
	struct device *dev;
	u32 *anr[4];
	unsigned int still, n;
	u8 *copy;

	KUNIT_ASSERT_NOT_NULL(test, e);
	for (n = 1; n < 4; n++) {
		anr[n] = kunit_kzalloc(test, 4 * ICP_IPE_ANR_REGS, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, anr[n]);
	}
	dev = kunit_device_register(test, "icp-ipe-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	if (firmware_request_nowarn(&fw, IPE_T_GOLDEN, dev))
		kunit_skip(test, "no private golden blob");
	copy = kunit_kmalloc(test, fw->size, GFP_KERNEL);
	if (copy)
		memcpy(copy, fw->data, fw->size);
	p = copy;
	end = copy + fw->size;
	release_firmware(fw);
	KUNIT_ASSERT_NOT_NULL(test, copy);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p), IPE_T_MAGIC);
	n = get_unaligned_le32(p + 4);
	KUNIT_ASSERT_EQ(test, n, 4);
	p += 8;

	for (still = 0; still < n; still++) {
		struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
		unsigned int i, records, regs = 0, dmis = 0, anr_words[4] = {};
		p = ipe_t_apply(test, ctx, p);
		ipe_t_build(test, ctx, b, e);

		records = get_unaligned_le32(p);
		p += 4;
		for (i = 0; i < records; i++) {
			u32 kind = get_unaligned_le32(p), key = get_unaligned_le32(p + 4);
			u32 sel = get_unaligned_le32(p + 8), bytes = get_unaligned_le32(p + 12);
			unsigned int j;

			p += 16;
			KUNIT_ASSERT_LE(test, bytes, end - p);
			if (kind == IPE_T_IQ) {
				KUNIT_EXPECT_MEMEQ_MSG(test, (u8 *)b->iq.vaddr + key, p, bytes,
						       "still %u IQ %u", still, key);
			} else if (kind == IPE_T_DMI) {
				dmis++;
				for (j = 0; j < e->dmis; j++)
					if (e->dmi[j].cfg == key && e->dmi[j].sel == sel)
						break;
				if (j == e->dmis || e->dmi[j].bytes != bytes)
					KUNIT_FAIL(test, "still %u: DMI %#x:%u missing or short",
						   still, key, sel);
				else
					KUNIT_EXPECT_MEMEQ_MSG(test, e->dmi[j].data, p, bytes,
							       "still %u DMI %#x:%u",
							       still, key, sel);
			} else if (sel >= 1 && sel <= 3) {
				/* The lower ANR passes: kept for their own build below. */
				KUNIT_ASSERT_LE(test, anr_words[sel] + bytes / 4,
						ICP_IPE_ANR_REGS);
				memcpy(anr[sel] + anr_words[sel], p, bytes);
				anr_words[sel] += bytes / 4;
			} else {
				regs += ipe_t_regs(test, e, sel, sel, key, p, bytes);
			}
			p += bytes;
		}
		/* Nothing beyond the stock frame is written. */
		KUNIT_EXPECT_EQ(test, e->regs, regs);
		KUNIT_EXPECT_EQ(test, e->dmis, dmis);

		/*
		 * The node has no DS4/16/64 input, so it emits no lower ANR pass;
		 * their stock registers go through the same packer in the full one.
		 */
		for (i = 1; i < 4; i++) {
			static const struct {
				u16 offset;
				u16 words;
			} run[] = {
				{ 0x1c70, 1 }, { 0x1c80, 33 }, { 0x1d40, 34 }, { 0x1dd0, 14 },
				{ 0x1e28, 170 }, { 0x20f0, 75 },
			};
			unsigned int r, at = 0;

			KUNIT_ASSERT_EQ(test, anr_words[i], ICP_IPE_ANR_REGS);
			KUNIT_ASSERT_EQ(test,
					ipe_m2m_set(ctx, V4L2_CID_QCOM_ICP_IPE_ANR_REGS,
						    V4L2_CTRL_TYPE_U32, anr[i]), 0);
			ipe_t_build(test, ctx, b, e);
			for (r = 0; r < ARRAY_SIZE(run); r++) {
				ipe_t_regs(test, e, 0, i, run[r].offset, (u8 *)(anr[i] + at),
					   4 * run[r].words);
				at += run[r].words;
			}
		}
		kunit_info(test, "stock still %u: %u registers, %u tables\n", still, regs, dmis);
		v4l2_ctrl_handler_free(&ctx->ctrls);
	}
	/* The node's own payloads must be accepted and make a valid frame. */
	n = get_unaligned_le32(p);
	p += 4;
	for (still = 0; still < n; still++) {
		struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);

		p = ipe_t_apply(test, ctx, p);
		ipe_t_build(test, ctx, b, e);
		KUNIT_EXPECT_EQ_MSG(test, e->dmis, 40, "runtime shot %u", still);
		v4l2_ctrl_handler_free(&ctx->ctrls);
	}
	KUNIT_EXPECT_PTR_EQ(test, p, end);
}

static struct kunit_case ipe_m2m_test_cases[] = {
	KUNIT_CASE(ipe_m2m_stock),
	KUNIT_CASE(ipe_m2m_format_sizes),
	KUNIT_CASE(ipe_m2m_asf_defaults),
	KUNIT_CASE(ipe_m2m_asf_payloads),
	KUNIT_CASE(ipe_m2m_ltm_payloads),
	KUNIT_CASE(ipe_m2m_ltm_preserves_colour),
	KUNIT_CASE(ipe_m2m_tf_payloads),
	{}
};

static struct kunit_suite ipe_m2m_test_suite = {
	.name = "qcom-icp-ipe-m2m",
	.test_cases = ipe_m2m_test_cases,
};

kunit_test_suite(ipe_m2m_test_suite);
