// SPDX-License-Identifier: GPL-2.0
/* KUnit tests of the IMX616 modes, included by imx616.c */
#include "cci-mode-test.h"

static const struct cci_test_case imx616_test_cases[] = {
	{ 0, "imx616-2", 0x35a83864 },
	{ 1, "imx616-3", 0x5d303cb5 },
	{ 2, "imx616-0", 0x9cf43150, true },
	{ 3, "imx616-7", 0x8358155f },
};

KUNIT_ARRAY_PARAM(imx616_test, imx616_test_cases, cci_test_case_desc);

static void imx616_test_free_ctrls(void *handler)
{
	v4l2_ctrl_handler_free(handler);
}

static struct imx616 *imx616_test_sensor(struct kunit *test, struct cci_test *t)
{
	struct imx616 *s;

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	mutex_init(&s->lock);
	v4l2_subdev_init(&s->sd, &imx616_subdev_ops);
	v4l2_set_subdevdata(&s->sd, &t->client);
	s->regmap = t->regmap;
	s->mode = &imx616_modes[0];
	KUNIT_ASSERT_EQ(test, imx616_init_ctrls(s), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, imx616_test_free_ctrls,
							&s->ctrls), 0);
	return s;
}

static void imx616_test_video_link(struct kunit *test)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.format = { .width = 3264, .height = 1836 },
	};
	struct v4l2_subdev_selection sel = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.target = V4L2_SEL_TGT_CROP,
	};
	struct cci_test *t = cci_test_init(test);
	struct imx616 *s = imx616_test_sensor(test, t);

	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(s->link_freq, 1), -EINVAL);
	KUNIT_ASSERT_EQ(test, imx616_set_fmt(&s->sd, NULL, NULL, &fmt), 0);
	KUNIT_ASSERT_EQ(test, s->link_freq->val, 2);
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_s_ctrl(s->link_freq, 1), 0);
	KUNIT_ASSERT_PTR_EQ(test, s->mode, &imx616_video_120);
	KUNIT_EXPECT_EQ(test, s->vblank->val, 64);
	KUNIT_EXPECT_EQ(test, s->hblank->val, 504);
	KUNIT_EXPECT_EQ(test, s->pixel_rate->p_cur.p_s64[0], 859200000);
	KUNIT_EXPECT_EQ(test, imx616_get_selection(&s->sd, NULL, NULL, &sel), 0);
	KUNIT_EXPECT_EQ(test, sel.r.top, 624);

	cci_test_resume(test, t);
	mutex_lock(&s->lock);
	KUNIT_EXPECT_EQ(test, imx616_start(s), 0);
	mutex_unlock(&s->lock);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0340), 1900);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0342), 3768);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x030e), 277);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0346), sel.r.top);

	s->streaming = true;
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(s->link_freq, 2), -EBUSY);
	s->streaming = false;
	KUNIT_ASSERT_EQ(test, imx616_set_fmt(&s->sd, NULL, NULL, &fmt), 0);
	KUNIT_EXPECT_PTR_EQ(test, s->mode, &imx616_modes[3]);
	KUNIT_EXPECT_EQ(test, s->link_freq->val, 2);
	KUNIT_EXPECT_EQ(test, s->vblank->val, 678);
	cci_test_expect_stock(test, t, ARRAY_SIZE(imx616_init),
			      cci_test_stock(test, t, "imx616-8"), NULL, 0);
}

static void imx616_test_mode(struct kunit *test)
{
	/* the output PLL at half the stock rate, see imx616_link_freq_menu */
	static const struct cci_reg_sequence half[] = {
		{ CCI_REG8(0x030e), 0 }, { CCI_REG8(0x030f), 129 },
	};
	const struct cci_test_case *c = test->param_value;
	const struct imx616_mode *mode = &imx616_modes[c->index];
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
	struct imx616 *s = imx616_test_sensor(test, t);
	u32 bin;

	KUNIT_ASSERT_EQ(test, imx616_set_fmt(&s->sd, NULL, NULL, &fmt), 0);
	KUNIT_ASSERT_PTR_EQ(test, s->mode, mode);

	cci_test_resume(test, t);
	mutex_lock(&s->lock);
	KUNIT_EXPECT_EQ(test, imx616_start(s), 0);
	mutex_unlock(&s->lock);
	KUNIT_EXPECT_EQ(test, crc32(0, t->log, t->num * sizeof(*t->log)), c->crc);

	/* what the driver tells the others is what the sensor was told */
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x034c), mode->width);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x034e), mode->height);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0342), mode->llp);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0, 0x0340), mode->fll_def);
	KUNIT_EXPECT_EQ(test, s->hblank->val, mode->llp - mode->width);
	KUNIT_EXPECT_EQ(test, s->vblank->val, mode->fll_def - mode->height);
	KUNIT_EXPECT_EQ(test, s->pixel_rate->p_cur.p_s64[0], mode->pixel_rate);
	KUNIT_EXPECT_EQ(test, cci_test_raw_only(mode->pixel_rate, mode->width, mode->llp),
			c->raw_only);
	/* 24 MHz / 3 per lane bit clock, two bits per cycle of the link */
	KUNIT_EXPECT_EQ(test, imx616_link_freq_menu[s->link_freq->val],
			4000000ULL * cci_test_reg(t, 0, 0x030e));
	/* rows left out before the binning and the crop after it */
	bin = 6528 / mode->width;
	KUNIT_EXPECT_EQ(test, imx616_get_selection(&s->sd, NULL, NULL, &sel), 0);
	KUNIT_EXPECT_EQ(test, sel.r.left,
			cci_test_reg(t, 0, 0x0344) + bin * cci_test_reg(t, 0, 0x0408));
	KUNIT_EXPECT_EQ(test, sel.r.top,
			cci_test_reg(t, 0, 0x0346) + bin * cci_test_reg(t, 0, 0x040a));
	KUNIT_EXPECT_EQ(test, sel.r.width, bin * cci_test_reg(t, 0, 0x040c));
	KUNIT_EXPECT_EQ(test, sel.r.height, bin * cci_test_reg(t, 0, 0x040e));

	stock = cci_test_stock(test, t, c->stock);
	cci_test_expect_stock(test, t, ARRAY_SIZE(imx616_init), stock, half,
			      mode->link_freq_index ? 0 : ARRAY_SIZE(half));
	KUNIT_EXPECT_EQ(test, mode->width, stock->width);
	KUNIT_EXPECT_EQ(test, mode->height, stock->height);
	/* not stock->llp: mode[7] says 3784 there, but writes 3768, which fits its rate */
	KUNIT_EXPECT_EQ(test, mode->fll, stock->fll);
	KUNIT_EXPECT_LE(test, abs((int)div_u64(mode->pixel_rate * 100, mode->llp * mode->fll) -
				  stock->fps100), 5);
}

static struct kunit_case imx616_test_list[] = {
	KUNIT_CASE(imx616_test_video_link),
	KUNIT_CASE_PARAM(imx616_test_mode, imx616_test_gen_params),
	{}
};

static struct kunit_suite imx616_test_suite = {
	.name = "imx616-modes",
	.test_cases = imx616_test_list,
};
kunit_test_suite(imx616_test_suite);
