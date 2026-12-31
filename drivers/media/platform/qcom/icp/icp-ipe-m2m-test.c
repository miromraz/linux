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

/*
 * The control framework does not call s_ctrl for a control that is set to the
 * value it already has. So what the controls report has to be what the job
 * uses, from the start and after every control was written with its value.
 */
static void ipe_m2m_ctrls_are_the_job(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	struct icp_ipe_iq *want = kunit_kzalloc(test, sizeof(*want), GFP_KERNEL);
	struct v4l2_ctrl *c;
	unsigned int n = 0;

	KUNIT_ASSERT_NOT_NULL(test, want);
	list_for_each_entry(c, &ctx->ctrls.ctrls, node)
		icp_m2m_ctrl_to_iq(want, c, c->p_cur);
	KUNIT_EXPECT_TRUE(test, want->ccm_enable);
	KUNIT_EXPECT_EQ(test, memcmp(&ctx->iq, want, sizeof(*want)), 0);

	list_for_each_entry(c, &ctx->ctrls.ctrls, node) {
		if (c->type == V4L2_CTRL_TYPE_BUTTON || c->type == V4L2_CTRL_TYPE_CTRL_CLASS)
			continue;
		if (c->is_ptr)
			KUNIT_EXPECT_EQ_MSG(test, v4l2_ctrl_s_ctrl_compound(c, c->type, c->p_cur.p),
					    0, "%s", c->name);
		else
			KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(c, *c->p_cur.p_s32), 0);
		n++;
	}
	KUNIT_EXPECT_EQ(test, n, ARRAY_SIZE(icp_m2m_ctrls) - 1);
	KUNIT_EXPECT_EQ(test, memcmp(&ctx->iq, want, sizeof(*want)), 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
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
#define IPE_T_MAGIC	0x32455049
#define IPE_T_NATIVE	"qcom-icp-test/ipe-native-golden.bin"
#define IPE_T_FULL	"qcom-icp-test/ipe-full-golden.bin"
#define IPE_T_TWICE	"qcom-icp-test/ipe-twice-golden.bin"
#define IPE_T_NATIVE_MAGIC	0x33455049
#define IPE_T_WIDTH	4624
#define IPE_T_HEIGHT	3468
#define IPE_T_STRIPES	SZ_1M
#define IPE_T_REG_MAX	2048
#define IPE_T_DMI_MAX	48
enum { IPE_T_REG, IPE_T_DMI, IPE_T_IQ, IPE_T_STRIPE, IPE_T_CONFIG };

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
	const size_t luma = 9248 * 6936;	/* the largest still */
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
		ipe_t_buffer(test, &b->display[i], &iova, SZ_2M, false);
	}
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		ipe_t_buffer(test, &b->ds[i], &iova, SZ_8M, false);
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

/* still is NULL for the one-pass node. Returns the frame build error. */
static int ipe_t_frame(struct kunit *test, struct icp_m2m_ctx *ctx,
		       const struct icp_ipe_frame_buffers *b,
		       const struct icp_ipe_still *still)
{
	const u32 width = still ? le32_to_cpu(still->iq[0]) : IPE_T_WIDTH;
	const struct icp_ipe_config config = {
		.width = width, .stride = width,
		.height = still ? le32_to_cpu(still->iq[1]) : IPE_T_HEIGHT,
		.tf_enable = ctx->iq.tf_enable && !still, .still = still, .twice = ctx->twice,
	};
	const struct icp_ipe_requirements requirements = {
		.scratch_bytes = SZ_1M, .cdm_bytes = SZ_64K,
	};
	struct icp_ipe_frame_buffers buffers = *b;
	int ret;

	if (!config.tf_enable) {
		memset(buffers.reference_input, 0, sizeof(buffers.reference_input));
		memset(buffers.reference_output, 0, sizeof(buffers.reference_output));
	}
	ret = icp_ipe_frame_build(&config, &requirements, &buffers, &ctx->iq, 1, 0);
	if (!ret)
		KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements, &buffers,
							     &ctx->iq), 0);
	return ret;
}

static void ipe_t_build(struct kunit *test, struct icp_m2m_ctx *ctx,
			const struct icp_ipe_frame_buffers *b,
			const struct icp_ipe_still *still, struct ipe_t_emitted *e)
{
	KUNIT_ASSERT_EQ(test, ipe_t_frame(test, ctx, b, still), 0);
	ipe_t_decode(test, b, e);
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

/*
 * Compare the built frame with the stock records at @p: every program register
 * and table of every pass, nothing more, the whole IpeIQSettings, the striping
 * and the CONFIG_IO images. Returns the end of the records.
 */
static const u8 *ipe_t_compare(struct kunit *test, const struct icp_ipe_frame_buffers *b,
			       const struct ipe_t_emitted *e, const struct icp_ipe_config_io *io,
			       unsigned int still, const u8 *p, const u8 *end)
{
	unsigned int i, records, regs = 0, dmis = 0, other = 0;

	records = get_unaligned_le32(p);
	p += 4;
	for (i = 0; i < records; i++) {
		u32 kind = get_unaligned_le32(p), key = get_unaligned_le32(p + 4);
		u32 sel = get_unaligned_le32(p + 8), bytes = get_unaligned_le32(p + 12);
		unsigned int j;

		p += 16;
		KUNIT_ASSERT_LE(test, bytes, end - p);
		if (kind == IPE_T_IQ) {
			KUNIT_EXPECT_EQ(test, bytes, sizeof(struct icp_ipe_iq_settings));
			for (j = 0; j < bytes; j += 4)
				if (memcmp((u8 *)b->iq.vaddr + j, p + j, 4))
					KUNIT_FAIL(test, "still %u IQ %u is %#x, stock %#x",
						   still, j,
						   get_unaligned_le32((u8 *)b->iq.vaddr + j),
						   get_unaligned_le32(p + j));
			other++;
		} else if (kind == IPE_T_STRIPE) {
			KUNIT_EXPECT_GE(test, bytes, ICP_IPE_STILL_STRIPE_BYTES);
			KUNIT_EXPECT_GE(test, bytes, ICP_IPE_STILL_STRIPE_HEADER +
					get_unaligned_le16(p + ICP_IPE_STILL_HEADER_STRIPES) *
					ICP_IPE_STILL_STRIPE_SIZE);
			for (j = 0; j < bytes; j += 4)
				if (memcmp((u8 *)b->stripes.vaddr + j, p + j,
					   min(4U, bytes - j))) {
					KUNIT_FAIL(test, "still %u stripes differ at %u",
						   still, j);
					break;
				}
			other++;
		} else if (kind == IPE_T_CONFIG) {
			KUNIT_EXPECT_MEMEQ(test, (u8 *)&io->data, p, bytes);
			other++;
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
		} else {
			regs += ipe_t_regs(test, e, sel, sel, key, p, bytes);
		}
		p += bytes;
	}
	/* Nothing beyond the stock frame is written. Frames in other light have no registers. */
	if (regs) {
		KUNIT_EXPECT_EQ(test, e->regs, regs);
		KUNIT_EXPECT_EQ(test, e->dmis, dmis);
	}
	KUNIT_EXPECT_EQ(test, other, 3);
	kunit_info(test, "stock still %u: %u registers, %u tables\n", still, regs, dmis);
	return p;
}

/*
 * The still frames built from the controls of each stock shot equal the stock
 * frame.
 */
static void ipe_m2m_stock(struct kunit *test)
{
	struct icp_ipe_frame_buffers *b = ipe_t_buffers(test);
	struct ipe_t_emitted *e = kunit_kzalloc(test, sizeof(*e), GFP_KERNEL);
	struct icp_ipe_config_io *io = kunit_kzalloc(test, sizeof(*io), GFP_KERNEL);
	struct icp_ipe_still *tmpl = kunit_kzalloc(test, sizeof(*tmpl), GFP_KERNEL);
	const u8 *p, *end;
	const struct firmware *fw;
	struct device *dev;
	unsigned int still, n;
	u8 *copy;

	KUNIT_ASSERT_NOT_NULL(test, e);
	KUNIT_ASSERT_NOT_NULL(test, io);
	KUNIT_ASSERT_NOT_NULL(test, tmpl);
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
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p + 8), sizeof(*tmpl));
	memcpy(tmpl, p + 12, sizeof(*tmpl));
	p += 12 + sizeof(*tmpl);

	for (still = 0; still < n; still++) {
		struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
		struct icp_ipe_config config = {
			.width = IPE_T_WIDTH, .height = IPE_T_HEIGHT,
			.stride = IPE_T_WIDTH, .still = tmpl,
		};

		p = ipe_t_apply(test, ctx, p);
		ipe_t_build(test, ctx, b, tmpl, e);
		KUNIT_ASSERT_EQ(test, icp_ipe_config_build(io, &config, 0), 0);

		p = ipe_t_compare(test, b, e, io, still, p, end);

		/* The one-pass node takes neither TF words 33/34, nor the still TF. */
		KUNIT_EXPECT_EQ(test, ipe_t_frame(test, ctx, b, NULL), -EINVAL);
		/* The stock stripes hold for the stock stage classes only. */
		ctx->iq.tf_enable = false;
		KUNIT_EXPECT_EQ(test, ipe_t_frame(test, ctx, b, tmpl), -EINVAL);
		v4l2_ctrl_handler_free(&ctx->ctrls);
	}
	/* What the nodes are given must be accepted and make a valid frame. */
	n = get_unaligned_le32(p);
	p += 4;
	for (still = 0; still < n; still++) {
		struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
		struct icp_m2m_ctx *multi = ipe_m2m_ctx(test);

		p = ipe_t_apply(test, ctx, p);
		ipe_t_build(test, ctx, b, NULL, e);
		KUNIT_EXPECT_EQ_MSG(test, e->dmis, 40, "one-pass shot %u", still);
		p = ipe_t_apply(test, multi, p);
		ipe_t_build(test, multi, b, tmpl, e);
		KUNIT_EXPECT_EQ_MSG(test, e->dmis, 40, "still shot %u", still);
		v4l2_ctrl_handler_free(&ctx->ctrls);
		v4l2_ctrl_handler_free(&multi->ctrls);
	}
	KUNIT_EXPECT_PTR_EQ(test, p, end);
}

/* The private file at @name with the magic @magic, in memory of the test; skips without it. */
static const u8 *ipe_t_load(struct kunit *test, const char *name, u32 magic, const u8 **end)
{
	const struct firmware *fw;
	struct device *dev;
	u8 *copy;

	dev = kunit_device_register(test, "icp-ipe-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	if (firmware_request_nowarn(&fw, name, dev))
		kunit_skip(test, "no private golden blob");
	copy = kunit_kmalloc(test, fw->size, GFP_KERNEL);
	if (copy)
		memcpy(copy, fw->data, fw->size);
	*end = copy + fw->size;
	release_firmware(fw);
	KUNIT_ASSERT_NOT_NULL(test, copy);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(copy), magic);
	return copy + 4;
}

/* As above, with a template per photo: @shots of them. */
static void ipe_t_stock_sizes(struct kunit *test, const char *name, unsigned int shots, bool twice)
{
	struct icp_ipe_frame_buffers *b = ipe_t_buffers(test);
	struct ipe_t_emitted *e = kunit_kzalloc(test, sizeof(*e), GFP_KERNEL);
	struct icp_ipe_config_io *io = kunit_kzalloc(test, sizeof(*io), GFP_KERNEL);
	struct icp_ipe_still *tmpl;
	unsigned int still;
	const u8 *p, *end;

	KUNIT_ASSERT_NOT_NULL(test, e);
	KUNIT_ASSERT_NOT_NULL(test, io);
	p = ipe_t_load(test, name, IPE_T_NATIVE_MAGIC, &end);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p), shots);
	p += 4;
	for (still = 0; still < shots; still++) {
		struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
		struct icp_ipe_config config = {
			.width = get_unaligned_le32(p), .height = get_unaligned_le32(p + 4),
			.stride = get_unaligned_le32(p), .twice = twice,
		};
		const struct icp_still_mode *mode =
			icp_still_mode_find(config.width, config.height);
		size_t size;

		KUNIT_ASSERT_NOT_NULL(test, mode);
		size = sizeof(*tmpl) + ICP_IPE_STILL_STRIPE_SIZE *
		       (twice ? mode->ipe_twice_more : mode->ipe_more);
		ctx->twice = twice;
		KUNIT_ASSERT_LE(test, size, end - p - 8);
		tmpl = kunit_kzalloc(test, size, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, tmpl);
		config.still = tmpl;
		memcpy(tmpl, p + 8, size);
		p = ipe_t_apply(test, ctx, p + 8 + size);
		ipe_t_build(test, ctx, b, tmpl, e);
		KUNIT_ASSERT_EQ(test, icp_ipe_config_build(io, &config, 0), 0);
		p = ipe_t_compare(test, b, e, io, still, p, end);
		/* the stripes are those of one picture size */
		ctx->twice = !twice;
		KUNIT_EXPECT_EQ(test, ipe_t_frame(test, ctx, b, tmpl), -EINVAL);
		ctx->twice = twice;
		/* of a 1/4 pass that bypasses nothing */
		ctx->iq.anr_dc[0].params[1] = 1;
		ctx->iq.anr_dc[0].params[2] = 1;
		ctx->iq.anr_dc[0].params[3] = 1;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
		KUNIT_EXPECT_EQ(test, ipe_t_frame(test, ctx, b, tmpl), -EINVAL);
		ctx->iq.anr_dc[0].params[1] = 0;
		ctx->iq.anr_dc[0].params[2] = 0;
		ctx->iq.anr_dc[0].params[3] = 0;
		KUNIT_EXPECT_EQ(test, ipe_t_frame(test, ctx, b, tmpl), 0);
		/* and of the passes that ran */
		ctx->iq.anr_dc[2].params[0] ^= 1;
		KUNIT_EXPECT_EQ(test, ipe_t_frame(test, ctx, b, tmpl), -EINVAL);
		v4l2_ctrl_handler_free(&ctx->ctrls);
	}
	KUNIT_EXPECT_PTR_EQ(test, p, end);
}

/* One photo each of the ultra-wide, the front and the macro camera. */
static void ipe_m2m_stock_native(struct kunit *test)
{
	ipe_t_stock_sizes(test, IPE_T_NATIVE, 3, false);
}

/* Main and front camera in full resolution: as for the BPS, not recorded. */
static void ipe_m2m_stock_full(struct kunit *test)
{
	ipe_t_stock_sizes(test, IPE_T_FULL, 5, false);
}

/*
 * The normal photos of the main and the front camera, and the merged ones, enlarged
 * to the full resolution: the recorded photos with stock's stripes for that.
 */
static void ipe_m2m_stock_twice(struct kunit *test)
{
	ipe_t_stock_sizes(test, IPE_T_TWICE, 9, true);
}

/* The merged photos in each size of icp_still_modes that has them. */
static const char * const ipe_t_mf[ICP_MF_NUM_MODES] = {
	"", "-4000x3000", "-3264x2448", "-2576x1932",
};

static void ipe_t_mf_desc(const char * const *size, char *desc)
{
	strscpy(desc, **size ? *size + 1 : "4624x3468", KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(ipe_t_mf, ipe_t_mf, ipe_t_mf_desc);

/*
 * The last job of a merged photo: the recorded one, whose stripes the stock layout
 * code made again for our output, and three in other light.
 */
static void ipe_m2m_stock_mf_final(struct kunit *test)
{
	const char * const *size = test->param_value;
	char name[64];

	scnprintf(name, sizeof(name), "qcom-icp-test/ipe-final-golden%s.bin", *size);
	ipe_t_stock_sizes(test, name, 4, false);
}

static int ipe_t_mf_frame(struct kunit *test, const struct icp_ipe_config *config,
			  const struct icp_ipe_frame_buffers *b, const struct icp_ipe_iq *iq)
{
	const struct icp_ipe_requirements requirements = {
		.scratch_bytes = SZ_1M, .cdm_bytes = SZ_64K,
	};
	int ret = icp_ipe_frame_build(config, &requirements, b, iq, 1, 0);

	return ret ?: icp_ipe_frame_validate(config, &requirements, b, iq);
}

/*
 * The other IPE jobs of that photo: the five recorded ones, then all but the scaler
 * in other light, where the parameters are the generator's and the stripes those of the
 * stock layout code. Registers, tables, IQ words, stripes, CONFIG_IO, the place of every
 * plane in its buffer and the list of programs equal stock.
 */
static void ipe_m2m_stock_mf(struct kunit *test)
{
	static const u32 cpu[] = {
		sizeof(struct icp_ipe_frame_package), sizeof(struct icp_ipe_iq_settings),
		IPE_T_STRIPES, sizeof(struct icp_ipe_iq_program),
	};
	struct icp_ipe_frame_buffers *b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	struct ipe_t_emitted *e = kunit_kzalloc(test, sizeof(*e), GFP_KERNEL);
	struct icp_ipe_config_io *io = kunit_kzalloc(test, sizeof(*io), GFP_KERNEL);
	struct icp_ipe_mf *tmpl = kunit_kzalloc(test, sizeof(*tmpl), GFP_KERNEL);
	const struct icp_ipe_frame_package *package;
	const char * const *size = test->param_value;
	const struct icp_still_plane *nv12 =
		&icp_still_modes[size - ipe_t_mf].image[ICP_STILL_NV12];
	struct icp_ipe_buffer program;
	unsigned int job, i, j, n, kinds = 0;
	u32 iova = 0x20000000;
	const u8 *p, *end;
	char name[64];

	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_ASSERT_NOT_NULL(test, e);
	KUNIT_ASSERT_NOT_NULL(test, io);
	KUNIT_ASSERT_NOT_NULL(test, tmpl);
	scnprintf(name, sizeof(name), "qcom-icp-test/ipe-mfnr-golden%s.bin", *size);
	p = ipe_t_load(test, name, 0x324d5049, &end);
	n = get_unaligned_le32(p);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p + 4), sizeof(*tmpl));
	memcpy(tmpl, p + 8, sizeof(*tmpl));
	p += 8 + sizeof(*tmpl);
	ipe_t_buffer(test, &b->package, &iova, cpu[0], true);
	ipe_t_buffer(test, &b->iq, &iova, cpu[1], true);
	ipe_t_buffer(test, &b->stripes, &iova, cpu[2], true);
	ipe_t_buffer(test, &program, &iova, cpu[3], true);
	ipe_t_buffer(test, &b->scratch, &iova, SZ_1M, false);
	ipe_t_buffer(test, &b->cdm, &iova, SZ_1M, false);
	package = b->package.vaddr;
	for (job = 0; job < n; job++) {
		struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
		struct icp_ipe_config config = {
			.width = nv12->width, .height = nv12->height, .stride = nv12->width,
			.mf = tmpl, .mf_job = get_unaligned_le32(p),
		};
		const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[config.mf_job];
		const struct icp_ipe_frame_set *set = &package->frame.data.frame_set[0];
		const struct icp_ipe_iq *iq = &ctx->iq;

		KUNIT_ASSERT_LT(test, config.mf_job, ICP_IPE_MF_NUM_JOBS);
		kinds |= BIT(config.mf_job);
		ctx->iq.video = true;
		p = ipe_t_apply(test, ctx, p + 4);
		b->iq_program = program;
		if (config.mf_job == ICP_IPE_MF_SCALE) {
			iq = NULL;
			memset(&b->iq_program, 0, sizeof(b->iq_program));
		}
		iova = 0x40000000;
		memset(b->mf, 0, sizeof(b->mf));
		for (i = 0; i < ports->images; i++)
			ipe_t_buffer(test, &b->mf[i], &iova,
				     icp_ipe_mf_layout(config.width, config.height,
						       config.mf_job, i)->size, false);
		KUNIT_ASSERT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), 0);
		ipe_t_decode(test, b, e);
		KUNIT_ASSERT_EQ(test, icp_ipe_config_build(io, &config, 0), 0);
		/* Stock has Cr first in these pictures, this driver Cb everywhere. */
		for (i = 0; i < ICP_IPE_NUM_PORTS; i++)
			if (io->data.image[i].info.format ==
			    cpu_to_le32(ICP_IPE_FORMAT_LINEAR_NV12))
				io->data.image[i].info.byte_swap = cpu_to_le32(1);
		p = ipe_t_compare(test, b, e, io, job, p, end);

		/* Per port plane, plane, metadata, metadata from the start of the image, plus 1. */
		for (i = 0; i < ICP_IPE_NUM_PORTS; i++) {
			u32 base = 0;

			for (j = 0; j < ports->images; j++)
				if (ports->image[j].port == i)
					base = b->mf[j].iova;
			for (j = 0; j < 4; j++, p += 4) {
				u32 at = le32_to_cpu(j < 2 ? set->image[i].plane[j] :
							     set->image[i].metadata[j - 2]);

				KUNIT_EXPECT_EQ_MSG(test, at ? at - base + 1 : 0,
						    get_unaligned_le32(p),
						    "job %u port %u address %u", job, i, j);
			}
		}
		/* Per list the number of programs (0 or 1), its type and length. */
		for (i = 0; i < ICP_IPE_NUM_PROGRAM_ARRAYS; i++, p += 12) {
			const struct icp_ipe_program_array *array = &package->array[i];
			u32 type = le32_to_cpu(array->program[0].type);
			u64 bl = le64_to_cpu(array->program[0].base_length);

			KUNIT_EXPECT_EQ_MSG(test, le32_to_cpu(array->count),
					    get_unaligned_le32(p), "job %u list %u", job, i);
			KUNIT_EXPECT_EQ(test, type, get_unaligned_le32(p + 4));
			KUNIT_EXPECT_EQ(test, bl ? (bl >> 44) + 1 : 0, get_unaligned_le32(p + 8));
		}

		/* No image may be short, misplaced or in the way of another buffer. */
		for (i = 0; i < ports->images; i++) {
			struct icp_ipe_buffer good = b->mf[i];

			b->mf[i].size--;
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -ENOSPC);
			b->mf[i] = good;
			b->mf[i].iova += 64;
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
			b->mf[i].iova = i ? b->mf[0].iova + b->mf[0].size - SZ_4K : b->cdm.iova;
			b->mf[i].iova = ALIGN_DOWN(b->mf[i].iova, SZ_4K);
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
			b->mf[i] = good;
		}
		config.height += 4;
		KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
		config.height = nv12->height;
		KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq ? NULL : &ctx->iq),
				-EINVAL);
		if (iq) {
			/* The stripes are not those of a changed layout word. */
			static const u8 word[] = { 2, 30, 38, 41 };

			for (i = 0; i < ARRAY_SIZE(word); i++) {
				ctx->iq.tf.params[word[i]] ^= 1;
				KUNIT_EXPECT_LT(test, ipe_t_mf_frame(test, &config, b, iq), 0);
				ctx->iq.tf.params[word[i]] ^= 1;
			}
			ctx->iq.anr_dc[2].params[0] ^= 1;
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
			ctx->iq.anr_dc[2].params[0] ^= 1;
			ctx->iq.ccm_enable = true;
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
			ctx->iq.ccm_enable = false;
		}
		if (config.mf_job >= ICP_IPE_MF_MERGE) {
			ctx->iq.tf_dc[1].params[2] ^= 1;
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
			ctx->iq.tf_dc[1].params[2] ^= 1;
			/* The filter over DS64 runs where the template has it, and only there. */
			KUNIT_EXPECT_EQ(test, !!ctx->iq.tf_dc[2].params[0], !!**size);
			ctx->iq.tf_dc[2].params[0] ^= 1;
			KUNIT_EXPECT_LT(test, ipe_t_mf_frame(test, &config, b, iq), 0);
			ctx->iq.tf_dc[2].params[0] ^= 1;
			/* DS4 without strengths has other stripes, too. */
			for (i = 35; i <= 36; i++) {
				const u32 strength = ctx->iq.tf_dc[0].params[i];

				ctx->iq.tf_dc[0].params[i] = 0;
				KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq),
						-EINVAL);
				ctx->iq.tf_dc[0].params[i] = strength;
			}
			ctx->iq.tf.params[35] = 1;
			ctx->iq.tf.params[36] = 0;
			KUNIT_EXPECT_EQ(test, ipe_t_mf_frame(test, &config, b, iq), -EINVAL);
		}
		v4l2_ctrl_handler_free(&ctx->ctrls);
	}
	KUNIT_EXPECT_EQ(test, kinds, BIT(ICP_IPE_MF_NUM_JOBS) - 1);
	KUNIT_EXPECT_PTR_EQ(test, p, end);
}

/*
 * Still node: the buffers of both queues in each size, against the strides and
 * rows of the stock photos.
 */
static void ipe_m2m_still_sizes(struct kunit *test)
{
	static const struct {
		u32 width, height, planes[ICP_M2M_PLANES];
	} want[] = {
		{ 4624, 3468, { 24054048, 2092800, 150528, 10752 } },
		{ 4000, 3000, { 18000000, 1516032, 110592, 9216 } },
		{ 3264, 2448, { 11985408, 1005312, 76800, 7680 } },
		{ 2576, 1932, { 7465248, 655872, 49152, 3072 } },
		{ 9248, 6936, { 96216192, 8166144, 549120, 43008 } },
		{ 6528, 4896, { 47941632, 3995136, 269568, 23040 } },
	};
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct icp_m2m_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct vb2_queue *vq = kunit_kzalloc(test, sizeof(*vq), GFP_KERNEL);
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, vq);
	ctx->m2m = kunit_kzalloc(test, sizeof(*ctx->m2m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->m2m);
	ctx->m2m->still = true;
	vq->drv_priv = ctx;
	for (i = 0; i < ARRAY_SIZE(want); i++) {
		unsigned int buffers = 1, planes = 0, sizes[VIDEO_MAX_PLANES] = {};

		icp_m2m_set_still_mode(ctx, icp_still_mode_nearest(want[i].width + 1,
								   want[i].height, true, true));
		vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		f->type = vq->type;
		icp_m2m_fill_still_fmt(ctx, ctx->mode, f);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.width, want[i].width);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.height, want[i].height);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[0].bytesperline, want[i].width);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.num_planes, ICP_M2M_PLANES);
		KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
		KUNIT_ASSERT_EQ(test, planes, ICP_M2M_PLANES);
		for (j = 0; j < ICP_M2M_PLANES; j++) {
			KUNIT_EXPECT_EQ(test, sizes[j], want[i].planes[j]);
			KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[j].sizeimage, sizes[j]);
		}
		vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		f->type = vq->type;
		icp_m2m_fill_still_fmt(ctx, ctx->mode, f);
		planes = 0;
		KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
		KUNIT_EXPECT_EQ(test, planes, 1);
		KUNIT_EXPECT_EQ(test, sizes[0], want[i].planes[0]);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[0].sizeimage, sizes[0]);
	}
}

/*
 * Twice the size is a choice of the capture queue where stock has it, and the output
 * queue ends it.
 */
static void ipe_m2m_twice_formats(struct kunit *test)
{
	static const struct {
		u32 out[2], cap[2], want[2], size;
	} t[] = {
		{ { 4624, 3468 }, { 9248, 6936 }, { 9248, 6936 }, 96216192 },
		{ { 3264, 2448 }, { 6528, 4896 }, { 6528, 4896 }, 47941632 },
		{ { 4624, 3468 }, { 4624, 3468 }, { 4624, 3468 }, 24054048 },
		/* nothing between, not the size of the other camera, and no width alone */
		{ { 4624, 3468 }, { 9246, 6936 }, { 4624, 3468 }, 24054048 },
		{ { 4624, 3468 }, { 6528, 4896 }, { 4624, 3468 }, 24054048 },
		{ { 3264, 2448 }, { 6528, 2448 }, { 3264, 2448 }, 11985408 },
		/* stock enlarges no photo of these */
		{ { 4000, 3000 }, { 8000, 6000 }, { 4000, 3000 }, 18000000 },
		{ { 2576, 1932 }, { 5152, 3864 }, { 2576, 1932 }, 7465248 },
		{ { 9248, 6936 }, { 18496, 13872 }, { 9248, 6936 }, 96216192 },
	};
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct icp_m2m_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct vb2_queue *vq = kunit_kzalloc(test, sizeof(*vq), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, vq);
	ctx->m2m = kunit_kzalloc(test, sizeof(*ctx->m2m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->m2m);
	ctx->m2m->still = true;
	vq->drv_priv = ctx;
	for (i = 0; i < ARRAY_SIZE(t); i++) {
		unsigned int buffers = 1, planes = 0, sizes[VIDEO_MAX_PLANES] = {};
		const struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

		icp_m2m_set_still_mode(ctx, icp_still_mode_find(t[i].out[0], t[i].out[1]));
		KUNIT_EXPECT_FALSE(test, ctx->twice);
		f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		f->fmt.pix_mp.width = t[i].cap[0];
		f->fmt.pix_mp.height = t[i].cap[1];
		ctx->twice = icp_m2m_still_twice(ctx, f);
		icp_m2m_fill_picture_fmt(ctx, ctx->twice, f);
		KUNIT_EXPECT_EQ(test, pix->width, t[i].want[0]);
		KUNIT_EXPECT_EQ(test, pix->height, t[i].want[1]);
		KUNIT_EXPECT_EQ(test, pix->num_planes, 1);
		KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].bytesperline, t[i].want[0]);
		KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, t[i].size);
		vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
		KUNIT_EXPECT_EQ(test, sizes[0], t[i].size);
		/* a buffer of one byte less, as after REQBUFS for the small size */
		sizes[0]--;
		KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes, NULL),
				-EINVAL);
		/* what goes in keeps its size */
		vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		planes = 0;
		KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
		KUNIT_EXPECT_EQ(test, sizes[0], icp_still_size(ctx->mode, ICP_STILL_NV12));
	}
}

/*
 * The jobs of the MFNR node through its format calls: the output format sets the
 * job, the capture format makes a merge the last one, and nothing else is taken.
 */
static void ipe_m2m_mf_formats(struct kunit *test)
{
	static const struct {
		u32 out, cap;
		enum icp_ipe_mf_job job;
		u32 want_out, want_cap;
		unsigned int planes[2];
		u32 size[ICP_IPE_MF_MAX_IMAGES], stride[ICP_IPE_MF_MAX_IMAGES];
	} t[] = {
		{ V4L2_PIX_FMT_QCOM_BPS_PYR, V4L2_PIX_FMT_QCOM_MF_MERGED, ICP_IPE_MF_PREFILTER,
		  V4L2_PIX_FMT_QCOM_BPS_PYR, V4L2_PIX_FMT_QCOM_MF_AVG, { 4, 2 },
		  { 24054048, 2092800, 150528, 10752, 33554432, 2092800 },
		  { 4624, 4800, 1344, 384, 6400, 4800 } },
		{ V4L2_PIX_FMT_QCOM_MF_DS4, V4L2_PIX_FMT_QCOM_MF_AVG, ICP_IPE_MF_SCALE,
		  V4L2_PIX_FMT_QCOM_MF_DS4, V4L2_PIX_FMT_QCOM_MF_DS, { 1, 2 },
		  { 2092800, 150528, 10752 }, { 4800, 1344, 384 } },
		{ V4L2_PIX_FMT_QCOM_MF_PAIR, V4L2_PIX_FMT_QCOM_MF_MERGED, ICP_IPE_MF_LAST,
		  V4L2_PIX_FMT_QCOM_MF_PAIR, V4L2_PIX_FMT_QCOM_MF_MERGED, { 8, 1 },
		  { 33554432, 2092800, 150528, 10752, 24054048, 2092800, 150528, 10752, 32331264 },
		  { 6400, 4800, 1344, 384, 4624, 4800, 1344, 384, 18624 } },
		{ V4L2_PIX_FMT_QCOM_MF_PAIR, V4L2_PIX_FMT_QCOM_MF_AVG, ICP_IPE_MF_MERGE,
		  V4L2_PIX_FMT_QCOM_MF_PAIR, V4L2_PIX_FMT_QCOM_MF_AVG, { 8, 2 },
		  { 33554432, 2092800, 150528, 10752, 24054048, 2092800, 150528, 10752,
		    33554432, 2092800 },
		  { 6400, 4800, 1344, 384, 4624, 4800, 1344, 384, 6400, 4800 } },
		/* No format of the output queue: the first frame's job. */
		{ V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV12, ICP_IPE_MF_PREFILTER,
		  V4L2_PIX_FMT_QCOM_BPS_PYR, V4L2_PIX_FMT_QCOM_MF_AVG, { 4, 2 },
		  { 24054048, 2092800, 150528, 10752, 33554432, 2092800 },
		  { 4624, 4800, 1344, 384, 6400, 4800 } },
	};
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct icp_m2m_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct vb2_queue *vq = kunit_kzalloc(test, sizeof(*vq), GFP_KERNEL);
	unsigned int i, j, q;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, vq);
	ctx->m2m = kunit_kzalloc(test, sizeof(*ctx->m2m), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->m2m);
	ctx->m2m->mfnr = true;
	ctx->mode = &icp_still_modes[0];
	vq->drv_priv = ctx;
	for (i = 0; i < ARRAY_SIZE(t); i++) {
		for (q = 0, j = 0; q < 2; q++) {
			unsigned int buffers = 1, planes = 0, k, sizes[VIDEO_MAX_PLANES] = {};
			const struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

			vq->type = q ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
				       V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
			f->type = vq->type;
			f->fmt.pix_mp.pixelformat = q ? t[i].cap : t[i].out;
			ctx->mf_job = icp_m2m_mf_find(ctx, f);
			icp_m2m_mf_fill_fmt(ctx->mode, ctx->mf_job, f);
			KUNIT_EXPECT_EQ(test, pix->pixelformat, q ? t[i].want_cap : t[i].want_out);
			KUNIT_EXPECT_EQ(test, pix->width, 4624);
			KUNIT_EXPECT_EQ(test, pix->height, 3468);
			KUNIT_EXPECT_EQ(test, pix->num_planes, t[i].planes[q]);
			KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes,
								  NULL), 0);
			KUNIT_ASSERT_EQ(test, planes, t[i].planes[q]);
			for (k = 0; k < planes; k++, j++) {
				KUNIT_EXPECT_EQ(test, sizes[k], t[i].size[j]);
				KUNIT_EXPECT_EQ(test, pix->plane_fmt[k].sizeimage, sizes[k]);
				KUNIT_EXPECT_EQ(test, pix->plane_fmt[k].bytesperline,
						t[i].stride[j]);
			}
			/* REQBUFS with one byte less in the last plane. */
			sizes[planes - 1]--;
			KUNIT_EXPECT_EQ(test, icp_m2m_queue_setup(vq, &buffers, &planes, sizes,
								  NULL), -EINVAL);
		}
		KUNIT_EXPECT_EQ(test, ctx->mf_job, t[i].job);
	}

	/* The output queue chooses the size as well, the capture queue follows. */
	for (i = 0; i < ICP_MF_NUM_MODES; i++) {
		struct v4l2_frmsizeenum fsize = {
			.index = i, .pixel_format = V4L2_PIX_FMT_QCOM_MF_PAIR,
		};

		KUNIT_ASSERT_EQ(test, icp_m2m_mf_enum_framesizes(NULL, NULL, &fsize), 0);
		f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		f->fmt.pix_mp.width = fsize.discrete.width - 1;
		f->fmt.pix_mp.height = fsize.discrete.height;
		KUNIT_EXPECT_PTR_EQ(test, icp_m2m_mf_mode(ctx, f), &icp_still_modes[i]);
		ctx->mode = &icp_still_modes[i];
		f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		f->fmt.pix_mp.width = 4624;
		icp_m2m_mf_fill_fmt(icp_m2m_mf_mode(ctx, f), ICP_IPE_MF_LAST, f);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.width, fsize.discrete.width);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.height, fsize.discrete.height);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[0].sizeimage,
				icp_still_size(&icp_bps_modes_merged[i], ICP_STILL_RAW));
		fsize.index = ICP_MF_NUM_MODES;
		KUNIT_EXPECT_EQ(test, icp_m2m_mf_enum_framesizes(NULL, NULL, &fsize), -EINVAL);
	}
}

/* A job gets the template of its node, its size and, in a merged photo, its passes. */
static void ipe_m2m_templates(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct icp_ipe_m2m *m2m = kunit_kzalloc(test, sizeof(*m2m), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, m2m);
	ctx->m2m = m2m;
	for (i = 0; i < ARRAY_SIZE(m2m->tmpl); i++)
		m2m->tmpl[i] = &m2m->tmpl[i];
	KUNIT_EXPECT_NULL(test, icp_m2m_template(ctx));
	m2m->mfnr = true;
	for (i = 0; i < ICP_MF_NUM_MODES; i++) {
		ctx->mode = &icp_still_modes[i];
		KUNIT_EXPECT_PTR_EQ(test, icp_m2m_template(ctx), m2m->tmpl[i]);
	}
	m2m->mfnr = false;
	m2m->still = true;
	for (i = 0; i < ICP_STILL_NUM_MODES; i++) {
		ctx->mode = &icp_still_modes[i];
		ctx->job_iq.anr_dc[2].params[0] = 1;
		if (ctx->mode->ipe_fw_no_tf) {
			ctx->job_iq.tf_enable = false;
			KUNIT_EXPECT_PTR_EQ(test, icp_m2m_template(ctx),
					    m2m->tmpl[2 * (ICP_STILL_NUM_MODES + 1) + i]);
		}
		ctx->job_iq.tf_enable = true;
		KUNIT_EXPECT_PTR_EQ(test, icp_m2m_template(ctx), m2m->tmpl[i]);
		ctx->job_iq.anr_dc[2].params[0] = 0;
		KUNIT_EXPECT_PTR_EQ(test, icp_m2m_template(ctx),
				    m2m->tmpl[i ? i : ICP_STILL_NUM_MODES]);
		if (!ctx->mode->ipe_twice_fw)
			continue;
		ctx->twice = true;
		KUNIT_EXPECT_PTR_EQ(test, icp_m2m_template(ctx),
				    m2m->tmpl[ICP_STILL_NUM_MODES + 1 +
					      (i ? i : ICP_STILL_NUM_MODES)]);
		ctx->job_iq.anr_dc[2].params[0] = 1;
		KUNIT_EXPECT_PTR_EQ(test, icp_m2m_template(ctx),
				    m2m->tmpl[ICP_STILL_NUM_MODES + 1 + i]);
		ctx->twice = false;
	}
}

#define IPE_T_VIDEO_GOLDEN	"qcom-icp-test/ipe-video-golden.bin"
#define IPE_T_VIDEO_FHD_GOLDEN	"qcom-icp-test/ipe-video-fhd-golden.bin"
#define IPE_T_VIDEO_UHD_GOLDEN	"qcom-icp-test/ipe-video-uhd-golden.bin"
#define IPE_T_VIDEO_FRONT_GOLDEN	"qcom-icp-test/ipe-video-uhd-front-golden.bin"
#define IPE_T_VIDEO_MAGIC	0x32565049

/*
 * Frames of one stock preview session, in order, through one control handler
 * and one reference history: every program register and table, nothing more,
 * IpeIQSettings, the striping and CONFIG_IO equal stock, and each frame reads
 * the reference pyramid the previous one wrote.
 *
 * No recording at the stabiliser's size was captured: that file is the preview
 * session with the picture sizes put in and the striping and grid tables
 * calculated from that by stock's own code.
 */
static void ipe_t_video(struct kunit *test, const struct icp_ipe_video_size *size,
			const char *name)
{
	const u32 dims[] = {
		size->width * size->height, size->width * size->height / 2,
		size->out_stride * size->out_lines, size->out_stride * size->out_lines / 2,
	};
	struct icp_ipe_frame_buffers *b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	struct ipe_t_emitted *e = kunit_kzalloc(test, sizeof(*e), GFP_KERNEL);
	struct icp_ipe_config_io *io = kunit_kzalloc(test, sizeof(*io), GFP_KERNEL);
	const size_t tmpl_bytes = icp_ipe_video_bytes(size);
	struct icp_ipe_video *tmpl = kunit_kzalloc(test, tmpl_bytes, GFP_KERNEL);
	const struct icp_ipe_requirements requirements = {
		.scratch_bytes = SZ_1M, .cdm_bytes = SZ_64K,
	};
	struct icp_ipe_buffer refs[2] = {};
	struct icp_ipe_tf_history history;
	struct icp_m2m_ctx *ctx;
	const u8 *p, *end;
	const struct firmware *fw;
	struct device *dev;
	unsigned int frame, i, n;
	u32 iova = 0x20000000, written = 0;
	u8 *copy;

	KUNIT_ASSERT_NOT_NULL(test, b);
	KUNIT_ASSERT_NOT_NULL(test, e);
	KUNIT_ASSERT_NOT_NULL(test, io);
	KUNIT_ASSERT_NOT_NULL(test, tmpl);
	dev = kunit_device_register(test, "icp-ipe-video-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	if (firmware_request_nowarn(&fw, name, dev))
		kunit_skip(test, "no private golden blob");
	copy = kunit_kmalloc(test, fw->size, GFP_KERNEL);
	if (copy)
		memcpy(copy, fw->data, fw->size);
	p = copy;
	end = copy + fw->size;
	release_firmware(fw);
	KUNIT_ASSERT_NOT_NULL(test, copy);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p), IPE_T_VIDEO_MAGIC);
	n = get_unaligned_le32(p + 4);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p + 8), tmpl_bytes);
	memcpy(tmpl, p + 12, tmpl_bytes);
	p += 12 + tmpl_bytes;

	ipe_t_buffer(test, &b->package, &iova, sizeof(struct icp_ipe_frame_package), true);
	ipe_t_buffer(test, &b->iq, &iova, sizeof(struct icp_ipe_iq_settings), true);
	ipe_t_buffer(test, &b->stripes, &iova, IPE_T_STRIPES, true);
	ipe_t_buffer(test, &b->iq_program, &iova, sizeof(struct icp_ipe_iq_program), true);
	ipe_t_buffer(test, &b->scratch, &iova, SZ_1M, false);
	ipe_t_buffer(test, &b->cdm, &iova, SZ_1M, false);
	for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
		ipe_t_buffer(test, &b->input[i], &iova, dims[i], false);
		ipe_t_buffer(test, &b->output[i], &iova, dims[2 + i], false);
	}
	ipe_t_buffer(test, &b->ds[0], &iova, icp_ipe_video_ds_bytes(&size->ds[0]), false);
	ipe_t_buffer(test, &b->ds[1], &iova, icp_ipe_video_ds_bytes(&size->ds[1]), false);
	for (i = 0; i < 2; i++)
		ipe_t_buffer(test, &refs[i], &iova, icp_ipe_video_ref_size(size), false);

	ctx = ipe_m2m_ctx(test);
	ctx->iq.video = true;
	icp_ipe_tf_history_reset(&history);
	for (frame = 0; frame < n; frame++) {
		const struct icp_ipe_config config = {
			.width = size->width, .height = size->height, .stride = size->width,
			.tf_enable = true, .video = tmpl,
		};
		const struct icp_ipe_frame_set *set;
		const struct icp_ipe_frame_package *package;
		unsigned int records, regs = 0, dmis = 0, other = 0, read, write;
		u32 req = get_unaligned_le32(p);

		p = ipe_t_apply(test, ctx, p + 4);
		ctx->job_iq = ctx->iq;
		ctx->job_iq.repeat = icp_m2m_iq_repeat(ctx);
		icp_ipe_tf_history_plan(&history, &read, &write);
		b->tf_first = read == ICP_IPE_TF_REFERENCE_CURRENT;
		b->video_ref_output = refs[write];
		b->video_ref_input = refs[b->tf_first ? write : read];
		KUNIT_ASSERT_EQ(test, icp_ipe_frame_build(&config, &requirements, b, &ctx->job_iq,
							  req, 0), 0);
		KUNIT_ASSERT_EQ(test, icp_ipe_frame_validate(&config, &requirements, b,
							     &ctx->job_iq), 0);
		ipe_t_decode(test, b, e);
		KUNIT_ASSERT_EQ(test, icp_ipe_config_build(io, &config, 0), 0);
		package = b->package.vaddr;
		set = &package->frame.data.frame_set[0];
		if (!b->tf_first)
			KUNIT_EXPECT_EQ(test,
					le32_to_cpu(set->image[ICP_IPE_INPUT_FULL_REF].plane[0]),
					written);
		written = le32_to_cpu(set->image[ICP_IPE_OUTPUT_FULL_REF].plane[0]);
		icp_ipe_tf_history_complete(&history);

		records = get_unaligned_le32(p);
		p += 4;
		for (i = 0; i < records; i++) {
			u32 kind = get_unaligned_le32(p), key = get_unaligned_le32(p + 4);
			u32 sel = get_unaligned_le32(p + 8), bytes = get_unaligned_le32(p + 12);
			const u8 *got = NULL;
			unsigned int j;

			p += 16;
			KUNIT_ASSERT_LE(test, bytes, end - p);
			switch (kind) {
			case IPE_T_IQ:
				got = b->iq.vaddr;
				other++;
				break;
			case IPE_T_STRIPE:
				got = b->stripes.vaddr;
				other++;
				break;
			case IPE_T_CONFIG:
				got = (const u8 *)&io->data;
				other++;
				break;
			case IPE_T_DMI:
				dmis++;
				for (j = 0; j < e->dmis; j++)
					if (e->dmi[j].cfg == key && e->dmi[j].sel == sel &&
					    e->dmi[j].bytes == bytes)
						got = e->dmi[j].data;
				if (!got)
					KUNIT_FAIL(test, "frame %u: DMI %#x:%u missing", req, key,
						   sel);
				break;
			default:
				regs += ipe_t_regs(test, e, sel, sel, key, p, bytes);
				p += bytes;
				continue;
			}
			for (j = 0; got && j < bytes; j += 4)
				if (memcmp(got + j, p + j, min(4U, bytes - j))) {
					KUNIT_FAIL(test,
						   "frame %u kind %u %#x:%u byte %u: %#x, stock %#x",
						   req, kind, key, sel, j,
						   get_unaligned_le32(got + j),
						   get_unaligned_le32(p + j));
					break;
				}
			p += bytes;
		}
		KUNIT_EXPECT_EQ(test, e->regs, regs);
		KUNIT_EXPECT_EQ(test, e->dmis, dmis);
		KUNIT_EXPECT_EQ(test, other, 3);
		kunit_info(test, "stock preview frame %u: %u registers, %u tables\n", req, regs,
			   dmis);
	}
	v4l2_ctrl_handler_free(&ctx->ctrls);
	KUNIT_EXPECT_PTR_EQ(test, p, end);
}

static void ipe_m2m_video_stock(struct kunit *test)
{
	ipe_t_video(test, icp_ipe_video_size(1440, 1080), IPE_T_VIDEO_GOLDEN);
}

static void ipe_m2m_video_fhd(struct kunit *test)
{
	ipe_t_video(test, icp_ipe_video_size(1920, 1088), IPE_T_VIDEO_FHD_GOLDEN);
}

static void ipe_m2m_video_uhd(struct kunit *test)
{
	ipe_t_video(test, icp_ipe_video_size(3840, 2176), IPE_T_VIDEO_UHD_GOLDEN);
}

static void ipe_m2m_video_uhd_front(struct kunit *test)
{
	ipe_t_video(test, icp_ipe_video_size(3264, 2160), IPE_T_VIDEO_FRONT_GOLDEN);
}

/* What the stabiliser gets; made from a FHD recording, by the rules that give its layout. */
static const struct v4l2_frmsize_discrete ipe_t_steady[] = {
	{ 2400, 1352 }, { 2304, 1296 }, { 1536, 864 }, { 2880, 1296 }, { 1728, 1728 },
	{ 3264, 1840 },
};

static void ipe_t_steady_desc(const struct v4l2_frmsize_discrete *size, char *desc)
{
	snprintf(desc, KUNIT_PARAM_DESC_SIZE, "%ux%u", size->width, size->height);
}

KUNIT_ARRAY_PARAM(ipe_t_steady, ipe_t_steady, ipe_t_steady_desc);

static void ipe_m2m_video_steady(struct kunit *test)
{
	const struct v4l2_frmsize_discrete *size = test->param_value;
	char name[64];

	snprintf(name, sizeof(name), "qcom-icp-test/ipe-video-%ux%u-golden.bin", size->width,
		 size->height);
	ipe_t_video(test, icp_ipe_video_size(size->width, size->height), name);
}

#define IPE_T_LAYOUT_GOLDEN	"qcom-icp-test/ipe-video-layout-golden.bin"
#define IPE_T_LAYOUT_MAGIC	0x4c565049	/* "IPVL" */

/*
 * The striping alone, for the settings of all four cameras from bright to dim
 * light and at every size. Per size: width, height, frames, the template; then per
 * frame a first-frame flag, IpeIQSettings and the striping of stock's own code.
 */
static void ipe_m2m_video_layouts(struct kunit *test)
{
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int frames, frame, kinds[3] = {}, i, p;
	const struct icp_ipe_video_size *size;
	struct icp_ipe_config config = {};
	struct icp_ipe_stripe_info info;
	const struct firmware *fw;
	const u8 *at, *end;
	struct device *dev;
	u8 *copy, *out;
	bool first;

	dev = kunit_device_register(test, "icp-ipe-layout-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	if (firmware_request_nowarn(&fw, IPE_T_LAYOUT_GOLDEN, dev))
		kunit_skip(test, "no private golden blob");
	copy = kunit_kmalloc(test, fw->size, GFP_KERNEL);
	if (copy)
		memcpy(copy, fw->data, fw->size);
	at = copy;
	end = copy + fw->size;
	release_firmware(fw);
	out = kunit_kmalloc(test, IPE_T_STRIPES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, copy);
	KUNIT_ASSERT_NOT_NULL(test, out);
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(at), IPE_T_LAYOUT_MAGIC);
	iq->video = true;
	iq->anr_enable = true;
	iq->tf_enable = true;
	for (at += 4; at < end;) {
		config.width = get_unaligned_le32(at);
		config.height = get_unaligned_le32(at + 4);
		frames = get_unaligned_le32(at + 8);
		config.video = (const struct icp_ipe_video *)(at + 12);
		size = icp_ipe_video_size(config.width, config.height);
		KUNIT_ASSERT_NOT_NULL(test, size);
		at += 12 + icp_ipe_video_bytes(size);
		for (frame = 0; frame < frames; frame++) {
			const u8 *words = at + 4;
			const u8 *stock = words + sizeof(struct icp_ipe_iq_settings);
			const u8 *anr = words + offsetof(struct icp_ipe_iq_settings, anr);
			const u8 *tf = words + offsetof(struct icp_ipe_iq_settings, tf);
			const u8 *refinement = words + offsetof(struct icp_ipe_iq_settings,
								refinement);

			first = get_unaligned_le32(at);
			for (p = 0; p < 3; p++) {
				u32 *noise = p ? iq->anr_dc[p - 1].params : iq->anr.params;
				u32 *temporal = p ? iq->tf_dc[p - 1].params : iq->tf.params;

				for (i = 0; i < ICP_IPE_ANR_PARAMS; i++, anr += 4)
					noise[i] = get_unaligned_le32(anr);
				for (i = 0; i < ICP_IPE_TF_PARAMS; i++, tf += 4)
					temporal[i] = get_unaligned_le32(tf);
			}
			for (i = 0; i < ICP_IPE_TF_REFINEMENT; i++)
				iq->tf.refinement[i] = get_unaligned_le32(refinement + 4 * i);
			KUNIT_ASSERT_EQ(test, icp_ipe_stripe_build(&config, iq, out, IPE_T_STRIPES,
								   first, &info), 0);
			at = stock + info.used_bytes;
			KUNIT_ASSERT_GE(test, end - at, 0);
			for (i = 0; i < info.used_bytes; i += 4)
				if (memcmp(out + i, stock + i, 4))
					break;
			KUNIT_EXPECT_EQ_MSG(test, i, info.used_bytes,
					    "%ux%u frame %u: %#x, stock %#x", config.width,
					    config.height, frame, get_unaligned_le32(out + i),
					    get_unaligned_le32(stock + i));
			kinds[first ? 0 : 1 + !!iq->tf.refinement[0]]++;
		}
	}
	KUNIT_EXPECT_PTR_EQ(test, at, end);
	for (i = 0; i < ARRAY_SIZE(kinds); i++)
		KUNIT_EXPECT_GT(test, kinds[i], 0);
}

/* The output queue picks the size and both queues report it. */
static void ipe_m2m_video_sizes(struct kunit *test)
{
	struct icp_ipe_m2m *m2m = kunit_kzalloc(test, sizeof(*m2m), GFP_KERNEL);
	struct icp_m2m_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	const struct icp_ipe_video_size *size = icp_ipe_video_size(1920, 1088);
	struct v4l2_format f = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE };

	KUNIT_ASSERT_NOT_NULL(test, m2m);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	m2m->video = true;
	ctx->m2m = m2m;
	icp_m2m_set_video_size(ctx, size);
	icp_m2m_fill_video_fmt(ctx, size, &f);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.num_planes, 3);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[0].sizeimage, 3133440);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[1].bytesperline, 1920);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[1].sizeimage, 261120);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[2].sizeimage, 20736);
	KUNIT_EXPECT_EQ(test, icp_m2m_queue_size(ctx, f.type, 1), 261120);
	f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	icp_m2m_fill_video_fmt(ctx, size, &f);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.num_planes, 1);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.width, 1920);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.height, 1088);
	KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[0].sizeimage, 1920 * 1088 * 3 / 2);
	KUNIT_EXPECT_EQ(test, icp_m2m_queue_size(ctx, f.type, 0), 1920 * 1088 * 3 / 2);
}

static struct kunit_case ipe_m2m_test_cases[] = {
	KUNIT_CASE(ipe_m2m_video_stock),
	KUNIT_CASE(ipe_m2m_video_fhd),
	KUNIT_CASE(ipe_m2m_video_uhd),
	KUNIT_CASE(ipe_m2m_video_uhd_front),
	KUNIT_CASE_PARAM(ipe_m2m_video_steady, ipe_t_steady_gen_params),
	KUNIT_CASE(ipe_m2m_video_layouts),
	KUNIT_CASE(ipe_m2m_video_sizes),
	KUNIT_CASE(ipe_m2m_stock),
	KUNIT_CASE(ipe_m2m_stock_native),
	KUNIT_CASE(ipe_m2m_stock_full),
	KUNIT_CASE(ipe_m2m_stock_twice),
	KUNIT_CASE_PARAM(ipe_m2m_stock_mf_final, ipe_t_mf_gen_params),
	KUNIT_CASE_PARAM(ipe_m2m_stock_mf, ipe_t_mf_gen_params),
	KUNIT_CASE(ipe_m2m_still_sizes),
	KUNIT_CASE(ipe_m2m_twice_formats),
	KUNIT_CASE(ipe_m2m_mf_formats),
	KUNIT_CASE(ipe_m2m_templates),
	KUNIT_CASE(ipe_m2m_format_sizes),
	KUNIT_CASE(ipe_m2m_ctrls_are_the_job),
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
