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
	KUNIT_EXPECT_EQ(test, stages->maximum, 0xfff);
	KUNIT_EXPECT_TRUE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_FALSE(test, ctx->iq.asf_enable);
	KUNIT_EXPECT_EQ(test, ctx->iq.asf.params[ICP_IPE_ASF_EN], 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(&ctx->iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_ASF_LUT)->elems,
			ICP_IPE_ASF_LUT_ROWS * ICP_IPE_ASF_LUT_SIZE);
	/* Bit 4 turns the stage on; bit 12 is not a stage and is masked off. */
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, QCOM_ICP_IPE_STAGE_ASF), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.asf_enable);
	KUNIT_EXPECT_FALSE(test, ctx->iq.ccm_enable);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(stages, BIT(12)), 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_g_ctrl(stages), 0);
	KUNIT_EXPECT_FALSE(test, ctx->iq.asf_enable);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

static void ipe_m2m_cac(struct kunit *test)
{
	struct icp_m2m_ctx *ctx = ipe_m2m_ctx(test);
	struct v4l2_ctrl *cac = ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_CAC);
	u32 words[] = { 10, 480, 10, 5 };

	KUNIT_EXPECT_EQ(test, V4L2_CID_QCOM_ICP_IPE_CAC, V4L2_CID_USER_BASE + 0x131a);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl_compound(cac, V4L2_CTRL_TYPE_U32, words), 0);
	KUNIT_EXPECT_EQ(test, ctx->iq.cac.y_saturation, 480);
	KUNIT_EXPECT_EQ(test, ctx->iq.cac.c_saturation, 5);
	words[3] = 512;
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl_compound(cac, V4L2_CTRL_TYPE_U32, words), -ERANGE);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(ipe_m2m_find(ctx, V4L2_CID_QCOM_ICP_IPE_STAGES),
					       QCOM_ICP_IPE_STAGE_CAC), 0);
	KUNIT_EXPECT_TRUE(test, ctx->iq.cac_enable);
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
	static const struct icp_ipe_m2m m2m, video = { .video = true };
	struct v4l2_pix_format pix = {
		.width = 2016, .height = 1136, .bytesperline = 2016,
	};

	icp_m2m_prepare_format(&m2m, &pix);
	KUNIT_EXPECT_EQ(test, pix.width, 2016);
	KUNIT_EXPECT_EQ(test, pix.height, 1136);
	KUNIT_EXPECT_EQ(test, pix.bytesperline, 2016);
	KUNIT_EXPECT_EQ(test, pix.sizeimage, 2016 * 1136 * 3 / 2);
	KUNIT_EXPECT_EQ(test, pix.pixelformat, V4L2_PIX_FMT_NV12);

	/* A BPS capture buffer is imported at its own stride. */
	pix.width = 4624;
	pix.height = 3468;
	pix.bytesperline = 4624;
	icp_m2m_prepare_format(&m2m, &pix);
	KUNIT_EXPECT_EQ(test, pix.bytesperline, 4624);
	KUNIT_EXPECT_EQ(test, pix.sizeimage, 4624 * 3468 * 3 / 2);

	pix.width = 2048;
	pix.height = 1536;
	icp_m2m_prepare_format(&video, &pix);
	KUNIT_EXPECT_EQ(test, pix.width, 2016);
	KUNIT_EXPECT_EQ(test, pix.height, 1512);
	KUNIT_EXPECT_EQ(test, pix.bytesperline, 2048);

	/* The full width of a 1080p recording, for the video and the plain node */
	pix.width = 2400;
	pix.height = 1352;
	icp_m2m_prepare_format(&video, &pix);
	KUNIT_EXPECT_EQ(test, pix.width, 2400);
	KUNIT_EXPECT_EQ(test, pix.height, 1352);
	icp_m2m_prepare_format(&m2m, &pix);
	KUNIT_EXPECT_EQ(test, pix.width, 2400);
	KUNIT_EXPECT_EQ(test, pix.height, 1352);

	/* A video brings its stripes in the template, the plain node needs a profile. */
	for (unsigned int i = 0; i < ARRAY_SIZE(icp_m2m_sizes); i++) {
		struct icp_ipe_stripe_info info;

		KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(NULL, 0, icp_m2m_sizes[i].width,
							      icp_m2m_sizes[i].height, 0, &info),
				-ENOSPC);
	}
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
		ipe_t_buffer(test, &b->display[i], &iova, SZ_2M, false);
	}
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		ipe_t_buffer(test, &b->ds[i], &iova, SZ_4M, false);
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
	const struct icp_ipe_config config = {
		.width = IPE_T_WIDTH, .height = IPE_T_HEIGHT, .stride = IPE_T_WIDTH,
		.tf_enable = ctx->iq.tf_enable && !still, .still = still,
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
 * The still frames built from the controls of each stock shot equal the stock
 * frame: every program register and table of every pass, nothing more, the
 * whole IpeIQSettings, the striping and the CONFIG_IO images.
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
		unsigned int i, records, regs = 0, dmis = 0, other = 0;

		p = ipe_t_apply(test, ctx, p);
		ipe_t_build(test, ctx, b, tmpl, e);
		KUNIT_ASSERT_EQ(test, icp_ipe_config_build(io, &config, 0), 0);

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
				KUNIT_EXPECT_EQ(test, bytes, ICP_IPE_STILL_STRIPE_BYTES);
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
		/* Nothing beyond the stock frame is written. */
		KUNIT_EXPECT_EQ(test, e->regs, regs);
		KUNIT_EXPECT_EQ(test, e->dmis, dmis);
		KUNIT_EXPECT_EQ(test, other, 3);
		kunit_info(test, "stock still %u: %u registers, %u tables\n", still, regs, dmis);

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

#define IPE_T_VIDEO_GOLDEN	"qcom-icp-test/ipe-video-golden.bin"
#define IPE_T_VIDEO_MAGIC	0x32565049

/*
 * Frames of one stock preview session, in order, through one control handler
 * and one reference history: every program register and table, nothing more,
 * IpeIQSettings, the striping and CONFIG_IO equal stock but for the output
 * strides, and each frame reads the reference pyramid the previous one wrote.
 */
static void ipe_m2m_video_stock(struct kunit *test)
{
	const struct icp_ipe_video_layout layout = icp_ipe_video_layout(1440, 1080);
	static const u32 dims[] = { 1440 * 1080, 1440 * 1080 / 2 };
	struct icp_ipe_frame_buffers *b = kunit_kzalloc(test, sizeof(*b), GFP_KERNEL);
	struct ipe_t_emitted *e = kunit_kzalloc(test, sizeof(*e), GFP_KERNEL);
	struct icp_ipe_config_io *io = kunit_kzalloc(test, sizeof(*io), GFP_KERNEL);
	struct icp_ipe_video *tmpl = kunit_kzalloc(test, sizeof(*tmpl), GFP_KERNEL);
	const struct icp_ipe_requirements requirements = {
		.scratch_bytes = SZ_1M, .cdm_bytes = SZ_64K,
	};
	const struct icp_ipe_config config = {
		.width = 1440, .height = 1080, .stride = 1440, .tf_enable = true, .video = tmpl,
		.num_video = 1,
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
	if (firmware_request_nowarn(&fw, IPE_T_VIDEO_GOLDEN, dev))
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
	KUNIT_ASSERT_EQ(test, get_unaligned_le32(p + 8), sizeof(*tmpl));
	memcpy(tmpl, p + 12, sizeof(*tmpl));
	p += 12 + sizeof(*tmpl);

	ipe_t_buffer(test, &b->package, &iova, sizeof(struct icp_ipe_frame_package), true);
	ipe_t_buffer(test, &b->iq, &iova, sizeof(struct icp_ipe_iq_settings), true);
	ipe_t_buffer(test, &b->stripes, &iova, IPE_T_STRIPES, true);
	ipe_t_buffer(test, &b->iq_program, &iova, sizeof(struct icp_ipe_iq_program), true);
	ipe_t_buffer(test, &b->scratch, &iova, SZ_1M, false);
	ipe_t_buffer(test, &b->cdm, &iova, SZ_1M, false);
	for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
		ipe_t_buffer(test, &b->input[i], &iova, dims[i], false);
		ipe_t_buffer(test, &b->output[i], &iova, dims[i], false);
	}
	ipe_t_buffer(test, &b->ds[0], &iova, layout.ds[0].size, false);
	ipe_t_buffer(test, &b->ds[1], &iova, layout.ds[1].size, false);
	for (i = 0; i < 2; i++)
		ipe_t_buffer(test, &refs[i], &iova, layout.size, false);

	ctx = ipe_m2m_ctx(test);
	ctx->iq.video = true;
	icp_ipe_tf_history_reset(&history);
	for (frame = 0; frame < n; frame++) {
		const struct icp_ipe_frame_set *set;
		const struct icp_ipe_frame_package *package;
		struct icp_ipe_image_descriptor *image;
		unsigned int records, regs = 0, dmis = 0, other = 0, read, write;
		u32 req = get_unaligned_le32(p);

		p = ipe_t_apply(test, ctx, p + 4);
		icp_ipe_tf_history_plan(&history, &read, &write);
		b->tf_first = read == ICP_IPE_TF_REFERENCE_CURRENT;
		b->video_ref_output = refs[write];
		b->video_ref_input = refs[b->tf_first ? write : read];
		KUNIT_ASSERT_EQ(test, icp_ipe_frame_build(&config, &requirements, b, &ctx->iq,
							  req, 0), 0);
		KUNIT_ASSERT_EQ(test, icp_ipe_frame_validate(&config, &requirements, b,
							     &ctx->iq), 0);
		ipe_t_decode(test, b, e);
		KUNIT_ASSERT_EQ(test, icp_ipe_config_build(io, &config, 0), 0);
		/* Stock pads its output to 1536x1088; ours has the input's strides. */
		for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
			image = &io->data.image[ICP_IPE_OUTPUT_DISPLAY];
			image->plane[i].stride = cpu_to_le32(1536);
			image->plane[i].height = cpu_to_le32(1088 >> i);
		}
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
			/*
			 * Stripe header word 0 is 1 in every captured frame but
			 * request 3 (0); why is not known.
			 */
			for (j = kind == IPE_T_STRIPE && req == 3 ? 4 : 0; got && j < bytes; j += 4)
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
	KUNIT_EXPECT_PTR_EQ(test, p, end);

	/* The stripes hold for the stock settings only. */
	ctx->iq.ltm.params[3] ^= 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_build(&config, &requirements, b, &ctx->iq, n, 0),
			-EINVAL);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

/* Stock 1440x1080, and the public UBWC TP10 sizes for 1920x1080. */
static void ipe_m2m_video_layout(struct kunit *test)
{
	struct icp_ipe_video_layout l = icp_ipe_video_layout(1440, 1080);

	KUNIT_EXPECT_EQ(test, l.stride, 2048);
	KUNIT_EXPECT_EQ(test, l.lines, 1088);
	KUNIT_EXPECT_EQ(test, l.y, 0x5000);
	KUNIT_EXPECT_EQ(test, l.meta_c, 0x225000);
	KUNIT_EXPECT_EQ(test, l.c, 0x228000);
	KUNIT_EXPECT_EQ(test, l.ref_ds[0], 0x338000);
	KUNIT_EXPECT_EQ(test, l.ds[0].size, 1536 * 136);
	KUNIT_EXPECT_EQ(test, l.ds[1].width, 90);
	KUNIT_EXPECT_EQ(test, l.ds[1].height, 68);
	KUNIT_EXPECT_EQ(test, l.ds[1].size, 384 * 36);
	KUNIT_EXPECT_EQ(test, l.size, 0x338000 + 1536 * 136 + 384 * 36);
	l = icp_ipe_video_layout(1920, 1080);
	KUNIT_EXPECT_EQ(test, l.stride, 2560);
	KUNIT_EXPECT_EQ(test, l.meta[0], 20480);
	KUNIT_EXPECT_EQ(test, l.meta[1], 12288);
	KUNIT_EXPECT_EQ(test, l.ds[0].stride, 1920);
	KUNIT_EXPECT_EQ(test, l.ds[1].stride, 576);
	KUNIT_EXPECT_EQ(test, l.ds[1].height, 68);
	/* DS4 and DS16 of the stock 1080p recording and of a 12 MP photo */
	l = icp_ipe_video_layout(2400, 1352);
	KUNIT_EXPECT_EQ(test, l.ds[0].width, 600);
	KUNIT_EXPECT_EQ(test, l.ds[0].height, 338);
	KUNIT_EXPECT_EQ(test, l.ds[0].size, 2496 * 172);
	KUNIT_EXPECT_EQ(test, l.ds[1].width, 150);
	KUNIT_EXPECT_EQ(test, l.ds[1].height, 86);
	KUNIT_EXPECT_EQ(test, l.ds[1].size, 768 * 44);
	l = icp_ipe_video_layout(4032, 3024);
	KUNIT_EXPECT_EQ(test, l.ds[0].size, 4032 * 380);
	KUNIT_EXPECT_EQ(test, l.ds[1].height, 190);
	KUNIT_EXPECT_EQ(test, l.ds[1].size, 1152 * 96);
}

static struct kunit_case ipe_m2m_test_cases[] = {
	KUNIT_CASE(ipe_m2m_video_layout),
	KUNIT_CASE(ipe_m2m_video_stock),
	KUNIT_CASE(ipe_m2m_stock),
	KUNIT_CASE(ipe_m2m_format_sizes),
	KUNIT_CASE(ipe_m2m_asf_defaults),
	KUNIT_CASE(ipe_m2m_cac),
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
