// SPDX-License-Identifier: GPL-2.0
/* KUnit tests of the params transactions; included by camss-vfe-params.c */
#include <kunit/test.h>

struct params_test {
	enum vb2_buffer_state state;
	unsigned int returned, kicked;
};

static void params_stub_return(struct vfe_params_buffer *buf, enum vb2_buffer_state state)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->state = state;
	t->returned++;
}

static void params_stub_kick(struct vfe_line *line)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->kicked++;
}

static void params_stub_arm(struct vfe_line *line, unsigned long delay)
{
}

/*
 * Two buffers wait, checked for the photo mode, when the format becomes the one
 * of video: the window that leaves the new picture goes back with an error and
 * changes nothing, the next buffer is used.
 */
static void params_size_at_upload(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct vfe_params_buffer *buf = kunit_kcalloc(test, 2, sizeof(*buf), GFP_KERNEL);
	static const u16 low[4] = { 1156, 1600, 2312, 1734 }, centre[4] = { 1156, 651, 2312, 1302 };
	struct params_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct vfe_params *p;
	struct vfe_line *line;

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	kunit_activate_static_stub(test, params_return, params_stub_return);
	kunit_activate_static_stub(test, params_kick, params_stub_kick);
	kunit_activate_static_stub(test, params_arm_timeout, params_stub_arm);

	spin_lock_init(&vfe->output_lock);
	line = &vfe->line[VFE_LINE_PIX];
	line->id = VFE_LINE_PIX;
	line->output.state = VFE_OUTPUT_ON;
	line->fmt[MSM_VFE_PAD_SINK].width = 4624;
	line->fmt[MSM_VFE_PAD_SINK].height = 3468;
	line->fmt[MSM_VFE_PAD_SRC].width = 1440;
	line->fmt[MSM_VFE_PAD_SRC].height = 1080;
	p = &line->params;
	p->streaming = true;
	p->phase = VFE_PARAMS_IDLE;
	INIT_LIST_HEAD(&p->pending);
	INIT_LIST_HEAD(&p->applied);

	vfe_params_defaults(&buf[0].config);
	buf[0].config.mask = VFE_PARAMS_CROP;
	memcpy(buf[0].config.crop, low, sizeof(low));
	buf[1].config = buf[0].config;
	memcpy(buf[1].config.crop, centre, sizeof(centre));
	KUNIT_EXPECT_EQ(test, params_check_size(&buf[0].config, line), 0);
	list_add_tail(&buf[0].list, &p->pending);
	list_add_tail(&buf[1].list, &p->pending);

	line->fmt[MSM_VFE_PAD_SINK].height = 2604;
	line->fmt[MSM_VFE_PAD_SRC].width = 1920;
	params_upload_work(&p->upload_work);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, t->kicked, 1);
	KUNIT_EXPECT_EQ(test, p->phase, VFE_PARAMS_IDLE);
	KUNIT_EXPECT_EQ(test, p->serial, 0);
	KUNIT_EXPECT_EQ(test, p->staged.crop[2], 0);
	KUNIT_EXPECT_TRUE(test, list_is_singular(&p->pending));

	params_upload_work(&p->upload_work);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, p->phase, VFE_PARAMS_READY);
	KUNIT_EXPECT_MEMEQ(test, p->staged.crop, centre, sizeof(centre));
	KUNIT_EXPECT_TRUE(test, list_empty(&p->pending));
	KUNIT_EXPECT_TRUE(test, list_is_singular(&p->applied));
}

static struct kunit_case params_cases[] = {
	KUNIT_CASE(params_size_at_upload),
	{}
};

static struct kunit_suite params_suite = {
	.name = "camss-vfe-params",
	.test_cases = params_cases,
};
kunit_test_suite(params_suite);
