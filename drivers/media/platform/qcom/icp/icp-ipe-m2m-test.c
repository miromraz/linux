// SPDX-License-Identifier: GPL-2.0-only
/* The private IPE controls on a bare handler, without a video device. */
#include <kunit/test.h>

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
	struct v4l2_ctrl *stages = ipe_m2m_find(ctx, ICP_M2M_CID_STAGES);

	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_ASF_PARAMS, V4L2_CID_USER_BASE + 0x1305);
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_ASF_REGS, V4L2_CID_USER_BASE + 0x1306);
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_ASF_LUT, V4L2_CID_USER_BASE + 0x1307);
	KUNIT_EXPECT_EQ(test, stages->maximum, 0xff);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_FALSE(test, ctx->iq.asf_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_EN], 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_find(ctx, ICP_M2M_CID_ASF_LUT)->elems,
			ICP_IPE_ASF_LUT_ROWS * ICP_IPE_ASF_LUT_SIZE);
	/* Bit 4 turns the stage on; bit 8 is not a stage and is masked off. */
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, ICP_M2M_STAGE_ASF), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.asf_enable);
	KUNIT_EXPECT_FALSE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, BIT(8)), 0);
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
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_PARAMS,
					  V4L2_CTRL_TYPE_INTEGER, params), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_SP], 16);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_LAYER_1_EN], 1);
	/* Bits inside the fields of the first words; bit 9 of word 0 is reserved. */
	regs[0] = 0x1ff;
	regs[2] = 0x1;
	regs[3] = 0xff;
	regs[4] = 0xffff;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_REGS, V4L2_CTRL_TYPE_U32, regs), 0);
	KUNIT_EXPECT_EQ(test, memcmp(ctx->iq.asf.reg, regs, sizeof(ctx->iq.asf.reg)), 0);
	for (i = 0; i < sizeof(ctx->iq.asf.lut); i++)
		lut[i] = i * 5;
	memset(&lut[16 * ICP_IPE_ASF_LUT_SIZE + ICP_IPE_ASF_SKIN_ENTRIES], 0,
	       2 * ICP_IPE_ASF_LUT_SIZE - ICP_IPE_ASF_SKIN_ENTRIES);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_LUT, V4L2_CTRL_TYPE_U8, lut), 0);
	KUNIT_EXPECT_EQ(test, memcmp(ctx->iq.asf.lut, lut, sizeof(ctx->iq.asf.lut)), 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(ipe_m2m_find(ctx, ICP_M2M_CID_STAGES),
					       ICP_M2M_STAGE_ASF), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);

	/* A rejected payload leaves the state alone. */
	params[ICP_IPE_ASF_SP] = 17;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_PARAMS,
					  V4L2_CTRL_TYPE_INTEGER, params), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_SP], 16);
	params[ICP_IPE_ASF_SP] = 16;
	params[ICP_IPE_ASF_EN] = 0;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_PARAMS,
					  V4L2_CTRL_TYPE_INTEGER, params), -ERANGE);
	regs[0] |= BIT(9);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_REGS, V4L2_CTRL_TYPE_U32, regs),
			-ERANGE);
	KUNIT_EXPECT_NE(test, ctx->iq.asf.reg[0], regs[0]);
	lut[17 * ICP_IPE_ASF_LUT_SIZE + 200] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_ASF_LUT, V4L2_CTRL_TYPE_U8, lut),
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
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_LTM_PARAMS, V4L2_CID_USER_BASE + 0x130a);
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_LTM_LUTS, V4L2_CID_USER_BASE + 0x130b);
	/* The tables can be prepared, but LTM is never enabled by default. */
	KUNIT_EXPECT_FALSE(test, ctx->iq.ltm_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[0], 1);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[ICP_IPE_LTM_DC_EN], 1);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[ICP_IPE_LTM_IP_EN], 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_find(ctx, ICP_M2M_CID_LTM_LUTS)->elems,
			ICP_IPE_LTM_LUT_WORDS);

	lut[0] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_LTM_LUTS,
					  V4L2_CTRL_TYPE_U32, lut), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.lut[0], 1);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(ipe_m2m_find(ctx, ICP_M2M_CID_STAGES),
					       ICP_M2M_STAGE_LTM), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ltm_enable);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);

	/* Rejections leave both the typed payload and the active program unchanged. */
	lut[ICP_IPE_LTM_LUT_WORDS - 1] = BIT(28);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_LTM_LUTS,
					  V4L2_CTRL_TYPE_U32, lut), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.lut[ICP_IPE_LTM_LUT_WORDS - 1], 0);
	params[0] = 1;
	params[ICP_IPE_LTM_DC_EN] = 1;
	params[ICP_IPE_LTM_IP_EN] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_LTM_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(&ctx->iq), BIT(5));
	params[10] = 1024;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_LTM_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[10], 0);
	/* A module-disabled payload is also accepted, preserving IDs 0x130a/b. */
	params[0] = params[10] = 0;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_LTM_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.ltm.params[0], 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static void ipe_m2m_ltm_preserves_colour(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	struct v4l2_ctrl *stages = ipe_m2m_find(ctx, ICP_M2M_CID_STAGES);

	KUNIT_ASSERT_NOT_NULL(test, stages);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, ICP_M2M_STAGE_CCM |
					       ICP_M2M_STAGE_LTM), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ltm_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.ccm.coefficient[0][0], 512);
	KUNIT_EXPECT_EQ(test, ctx->iq.ccm.coefficient[1][1], 512);
	KUNIT_EXPECT_EQ(test, ctx->iq.ccm.coefficient[2][2], 512);
	/* The direct client's disabled module retains the 8-bit identity colour stage. */
	ctx->iq.ltm.params[ICP_IPE_LTM_EN] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	KUNIT_EXPECT_EQ(test, stages->val, ICP_M2M_STAGE_CCM | ICP_M2M_STAGE_LTM);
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
	struct v4l2_ctrl *stages = ipe_m2m_find(ctx, ICP_M2M_CID_STAGES);
	u32 params[ICP_IPE_TF_PARAMS] = { 1, [4] = 1, [5] = 1, [43] = 256 };
	u32 refinement[ICP_IPE_TF_REFINEMENT] = { [27] = 1 };
	u32 regs[ICP_IPE_TF_REGS] = {};

	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_TF_PARAMS, V4L2_CID_USER_BASE + 0x130c);
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_TF_RESET, V4L2_CID_USER_BASE + 0x130f);
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_TF_ICA, V4L2_CID_USER_BASE + 0x1310);
	KUNIT_EXPECT_EQ(test, ICP_M2M_CID_INPUT_ICA, V4L2_CID_USER_BASE + 0x1311);
	KUNIT_EXPECT_FALSE(test, ctx->iq.tf_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[0], 1);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[43], 256);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.refinement[27], 1);
	params[38] = (u32)-123456;
	params[39] = (u32)-234567;
	params[40] = 17;
	params[41] = 29;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_TF_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[4], 1);
	KUNIT_EXPECT_EQ(test, (s32)ctx->iq.tf.params[38], -123456);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_TF_REGS,
					  V4L2_CTRL_TYPE_U32, regs), 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_TF_REFINEMENT,
					  V4L2_CTRL_TYPE_U32, refinement), 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, ICP_M2M_STAGE_TF), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.tf_enable);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	params[30] = 1;
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_TF_PARAMS,
					  V4L2_CTRL_TYPE_U32, params), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.params[30], 0);
	regs[1] = BIT(18);
	KUNIT_EXPECT_EQ(test, ipe_m2m_set(ctx, ICP_M2M_CID_TF_REGS,
					  V4L2_CTRL_TYPE_U32, regs), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->iq.tf.reg[1], 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(ipe_m2m_find(ctx, ICP_M2M_CID_TF_RESET), 0), 0);
	KUNIT_EXPECT_TRUE(test, ctx->tf_reset);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static struct kunit_case ipe_m2m_test_cases[] = {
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
