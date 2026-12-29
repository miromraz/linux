// SPDX-License-Identifier: GPL-2.0
/* KUnit tests of the S5KGW1P modes, included by s5kgw1p.c */
#include "cci-mode-test.h"

static const struct cci_test_case s5kgw1p_test_cases[] = {
	{ 0, "s5kgw1p-1", 0xbaec88e2 },
	{ 1, "s5kgw1p-2", 0xcb954618 },
	{ 2, "s5kgw1p-5", 0xb1a45c18 },
	{ 3, "s5kgw1p-4", 0x68e8b757 },
	{ 4, "s5kgw1p-0", 0xf116c1ed, true },
	{ 5, "s5kgw1p-6", 0x2df4166c },
	{ 6, "s5kgw1p-2", 0x34956d18, true },		/* through the link frequency */
};

KUNIT_ARRAY_PARAM(s5kgw1p_test, s5kgw1p_test_cases, cci_test_case_desc);

static void s5kgw1p_test_free_ctrls(void *handler)
{
	v4l2_ctrl_handler_free(handler);
}

static void s5kgw1p_test_mode(struct kunit *test)
{
	const struct cci_test_case *c = test->param_value;
	const bool listed = c->index < ARRAY_SIZE(s5kgw1p_modes);
	const struct s5kgw1p_mode *mode = listed ? &s5kgw1p_modes[c->index] :
						   &s5kgw1p_mode_240fps;
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.format = { .width = mode->width, .height = mode->height },
	};
	const unsigned int first = ARRAY_SIZE(s5kgw1p_init) + ARRAY_SIZE(s5kgw1p_master);
	const struct cci_test_stock *stock;
	struct v4l2_mbus_frame_desc fd = {};
	struct cci_test *t = cci_test_init(test);
	struct s5kgw1p *s;
	u16 x, y;

	s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, s);
	mutex_init(&s->lock);
	v4l2_subdev_init(&s->sd, &s5kgw1p_subdev_ops);
	v4l2_set_subdevdata(&s->sd, &t->client);
	s->regmap = t->regmap;
	s->mode = &s5kgw1p_modes[0];
	KUNIT_ASSERT_EQ(test, s5kgw1p_init_ctrls(s), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, s5kgw1p_test_free_ctrls,
							&s->ctrls), 0);
	KUNIT_ASSERT_EQ(test, s5kgw1p_set_fmt(&s->sd, NULL, NULL, &fmt), 0);
	/* another link frequency is refused, unless this size has it */
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(s->link_freq, mode->link_freq_index ? 0 : 1),
			listed ? -EINVAL : 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(s->link_freq, 3), mode->width == 2000 ? 0 : -EINVAL);
	if (listed)
		KUNIT_ASSERT_EQ(test, s5kgw1p_set_fmt(&s->sd, NULL, NULL, &fmt), 0);
	KUNIT_ASSERT_PTR_EQ(test, s->mode, mode);
	KUNIT_EXPECT_EQ(test, cci_test_raw_only(s->pixel_rate->p_cur.p_s64[0], mode->width,
						mode->llp), c->raw_only);

	cci_test_resume(test, t);
	mutex_lock(&s->lock);
	KUNIT_EXPECT_EQ(test, s5kgw1p_start(s), 0);
	mutex_unlock(&s->lock);
	KUNIT_EXPECT_EQ(test, crc32(0, t->log, t->num * sizeof(*t->log)), c->crc);

	/* what the driver tells the others is what the sensor was told */
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0x4000, 0x034c), mode->width);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0x4000, 0x034e), mode->height);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0x4000, 0x0342), mode->llp);
	KUNIT_EXPECT_EQ(test, cci_test_reg(t, 0x4000, 0x0340), mode->fll_def);
	KUNIT_EXPECT_EQ(test, s->hblank->val, mode->llp - mode->width);
	KUNIT_EXPECT_EQ(test, s->vblank->val, mode->fll_def - mode->height);
	KUNIT_EXPECT_EQ(test, s5kgw1p_link_freq_menu[s->link_freq->val],
			19200000ULL * cci_test_reg(t, 0x4000, 0x0310) /
			cci_test_reg(t, 0x4000, 0x030e) / cci_test_reg(t, 0x4000, 0x0312));
	/*
	 * The crop counts pairs of pixels of the array and starts where the
	 * first mode does, two pairs of rows below the first row. 0x0352 leaves
	 * out rows of the output.
	 */
	x = cci_test_reg(t, 0x4000, 0x0344);
	y = cci_test_reg(t, 0x4000, 0x0346);
	KUNIT_EXPECT_EQ(test, mode->crop.left, (x - 16) / 2);
	KUNIT_EXPECT_EQ(test, mode->crop.top + 2, y / 2 + cci_test_reg(t, 0x4000, 0x0352) *
			mode->crop.height / mode->height);
	KUNIT_EXPECT_EQ(test, mode->crop.width, (cci_test_reg(t, 0x4000, 0x0348) + 1 - x) / 2);

	stock = cci_test_stock(test, t, c->stock);
	cci_test_expect_stock(test, t, first, stock, NULL, 0);
	KUNIT_EXPECT_EQ(test, mode->width, stock->width);
	KUNIT_EXPECT_EQ(test, mode->height, stock->height);
	KUNIT_EXPECT_EQ(test, mode->llp, stock->llp);
	KUNIT_EXPECT_EQ(test, mode->fll, stock->fll);
	/* stock's rate; the slower output PLL of fast_1g also halves it */
	KUNIT_EXPECT_LE(test, abs((int)div_u64(mode->pixel_rate * 100 * (mode->fast_1g ? 2 : 1),
					       mode->llp * mode->fll) - stock->fps100), 5);

	KUNIT_EXPECT_EQ(test, s5kgw1p_get_frame_desc(&s->sd, 0, &fd), 0);
	KUNIT_EXPECT_EQ(test, fd.num_entries, stock->pd_width ? 2 : 1);
	KUNIT_EXPECT_EQ(test, mode->pd_width, stock->pd_width);
	KUNIT_EXPECT_EQ(test, mode->pd_height, stock->pd_height);
}

static struct kunit_case s5kgw1p_test_list[] = {
	KUNIT_CASE_PARAM(s5kgw1p_test_mode, s5kgw1p_test_gen_params),
	{}
};

static struct kunit_suite s5kgw1p_test_suite = {
	.name = "s5kgw1p-modes",
	.test_cases = s5kgw1p_test_list,
};
kunit_test_suite(s5kgw1p_test_suite);
