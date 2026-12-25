// SPDX-License-Identifier: GPL-2.0
/* KUnit tests of the S5K3L6XX modes, included by s5k3l6xx.c */
#include "cci-mode-test.h"

static const struct cci_test_case s5k3l6xx_test_cases[] = {
	{ 0, "s5k3l6xx-0", 0x780b60f8 },
	{ 1, NULL, 0xd9a9b1ea },		/* our 2x2 binning */
	{ 2, "s5k3l6xx-1", 0xf70f3a22 },
};

KUNIT_ARRAY_PARAM(s5k3l6xx_test, s5k3l6xx_test_cases, cci_test_case_desc);

static void s5k3l6xx_test_free_ctrls(void *handler)
{
	v4l2_ctrl_handler_free(handler);
}

static void s5k3l6xx_test_mode(struct kunit *test)
{
	const struct cci_test_case *c = test->param_value;
	const struct s5k3l6xx_mode *mode = &s5k3l6xx_modes[c->index];
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.format = { .width = mode->width, .height = mode->height },
	};
	struct v4l2_subdev_selection sel = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.target = V4L2_SEL_TGT_CROP,
	};
	const struct cci_test_stock *stock;
	struct cci_test *t = cci_test_init(test);
	struct v4l2_ctrl *link;
	struct s5k3l6xx *s;

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	mutex_init(&s->lock);
	v4l2_subdev_init(&s->sd, &s5k3l6xx_subdev_ops);
	v4l2_set_subdevdata(&s->sd, &t->client);
	s->regmap = t->regmap;
	s->mode = &s5k3l6xx_modes[0];
	KUNIT_ASSERT_EQ(test, s5k3l6xx_init_ctrls(s), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, s5k3l6xx_test_free_ctrls,
							&s->ctrls), 0);
	KUNIT_ASSERT_EQ(test, s5k3l6xx_set_fmt(&s->sd, NULL, NULL, &fmt), 0);
	KUNIT_ASSERT_PTR_EQ(test, s->mode, mode);

	cci_test_resume(test, t);
	KUNIT_EXPECT_EQ(test, s5k3l6xx_start(s), 0);
	KUNIT_EXPECT_EQ(test, crc32(0, t->log, t->num * sizeof(*t->log)), c->crc);

	/* what the driver tells the others is what the sensor was told */
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x034c), mode->width);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x034e), mode->height);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0342), S5K3L6XX_LLP);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0340), mode->fll_def);
	KUNIT_EXPECT_EQ(test, s->hblank->val, S5K3L6XX_LLP - mode->width);
	KUNIT_EXPECT_EQ(test, s->vblank->val, mode->fll_def - mode->height);
	KUNIT_EXPECT_EQ(test, cci_test_raw_only(S5K3L6XX_PIXEL_RATE, mode->width, S5K3L6XX_LLP),
			c->raw_only);
	link = v4l2_ctrl_find(&s->ctrls, V4L2_CID_LINK_FREQ);
	KUNIT_ASSERT_NOT_NULL(test, link);
	KUNIT_EXPECT_EQ(test, s5k3l6xx_link_freq_menu[link->val],
			19200000ULL / cci_test_reg(t, 0, 0x030c) * cci_test_reg(t, 0, 0x030e));
	KUNIT_EXPECT_EQ(test, s5k3l6xx_get_selection(&s->sd, NULL, NULL, &sel), 0);
	KUNIT_EXPECT_EQ(test, sel.r.left, cci_test_reg(t, 0, 0x0344));
	KUNIT_EXPECT_EQ(test, sel.r.top, cci_test_reg(t, 0, 0x0346));
	KUNIT_EXPECT_EQ(test, sel.r.width, cci_test_reg(t, 0, 0x0348) + 1 - sel.r.left);
	KUNIT_EXPECT_EQ(test, sel.r.height, cci_test_reg(t, 0, 0x034a) + 1 - sel.r.top);

	if (!c->stock)
		return;
	stock = cci_test_stock(test, t, c->stock);
	cci_test_expect_stock(test, t, ARRAY_SIZE(s5k3l6xx_vendor_init), stock, NULL, 0);
	KUNIT_EXPECT_EQ(test, mode->width, stock->width);
	KUNIT_EXPECT_EQ(test, mode->height, stock->height);
	KUNIT_EXPECT_EQ(test, S5K3L6XX_LLP, stock->llp);
	KUNIT_EXPECT_EQ(test, mode->fll_min, stock->fll);
	KUNIT_EXPECT_LE(test, abs((int)div_u64(S5K3L6XX_PIXEL_RATE * 100,
					       S5K3L6XX_LLP * mode->fll_min) -
				  stock->fps100), 5);
}

static struct kunit_case s5k3l6xx_test_list[] = {
	KUNIT_CASE_PARAM(s5k3l6xx_test_mode, s5k3l6xx_test_gen_params),
	{}
};

static struct kunit_suite s5k3l6xx_test_suite = {
	.name = "s5k3l6xx-modes",
	.test_cases = s5k3l6xx_test_list,
};
kunit_test_suite(s5k3l6xx_test_suite);
