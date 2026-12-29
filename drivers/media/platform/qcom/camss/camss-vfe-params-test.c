// SPDX-License-Identifier: GPL-2.0
/* KUnit tests of the params transactions; included by camss-vfe-params.c */
#include <kunit/test.h>

struct params_test {
	enum vb2_buffer_state state;
	unsigned int returned, kicked, faults;
	int commit;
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

static int params_stub_commit(struct vfe_line *line, const struct vfe_pix_params *config, u8 bank)
{
	struct params_test *t = kunit_get_current_test()->priv;

	return t->commit;
}

static void params_stub_fault(struct vfe_line *line, u64 generation)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->faults++;
}

/*
 * The register update comes with the SOF after the commit, or with the one
 * after that, whatever the commit said. The buffer gets the sequence of the
 * frame that has the settings, also when the update is seen only after that
 * SOF. A third SOF, an update before any SOF and a skipped frame stop the
 * capture.
 */
static void params_ack(struct kunit *test)
{
	const u32 sof = VFE_PARAMS_IRQ_SOF, rup = VFE_PARAMS_IRQ_RUP, both = sof | rup;
	const struct { int commit; u32 event[3]; u32 seq[3]; u32 done, faults; } c[] = {
		{ 0, { both }, { 7 }, 7, 0 },
		{ 1, { both }, { 7 }, 7, 0 },
		{ 0, { sof, both }, { 7, 8 }, 8, 0 },
		{ 1, { sof, both }, { 7, 8 }, 8, 0 },
		{ 0, { sof, rup }, { 7, 0 }, 7, 0 },
		{ 1, { sof, sof, rup }, { 7, 8, 0 }, 8, 0 },
		{ 0, { sof, sof, sof }, { 7, 8, 9 }, 0, 1 },
		{ 0, { sof, sof, both }, { 7, 8, 9 }, 0, 1 },
		{ 0, { sof, both }, { 7, 9 }, 0, 1 },
		{ 0, { rup }, { 7 }, 0, 1 },
		{ 0, { both }, { 8 }, 0, 1 },
		{ -EIO, { 0 }, { 0 }, 0, 1 },
	};
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct vfe_params_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	struct params_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct vfe_line *line;
	struct vfe_params *p;
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	kunit_activate_static_stub(test, params_return, params_stub_return);
	kunit_activate_static_stub(test, params_kick, params_stub_kick);
	kunit_activate_static_stub(test, params_arm_timeout, params_stub_arm);
	kunit_activate_static_stub(test, vfe170_params_commit, params_stub_commit);
	kunit_activate_static_stub(test, vfe170_params_fault, params_stub_fault);

	spin_lock_init(&vfe->output_lock);
	line = &vfe->line[VFE_LINE_PIX];
	line->id = VFE_LINE_PIX;
	line->output.state = VFE_OUTPUT_ON;
	line->output.pix.sof_sequence = 7;
	p = &line->params;
	p->registered = true;
	p->streaming = true;
	init_waitqueue_head(&p->idle);
	INIT_DELAYED_WORK(&p->timeout_work, params_timeout_work);
	INIT_LIST_HEAD(&p->pending);
	INIT_LIST_HEAD(&p->applied);

	for (i = 0; i < ARRAY_SIZE(c); i++) {
		t->returned = 0;
		t->faults = 0;
		t->commit = c[i].commit;
		p->phase = VFE_PARAMS_READY;
		list_add_tail(&buf->list, &p->applied);
		vfe_params_irq(line, 0, 6, 0, VFE_PARAMS_IRQ_END);
		for (j = 0; j < ARRAY_SIZE(c[i].event) && c[i].event[j]; j++)
			vfe_params_irq(line, 0, c[i].seq[j], 100 + c[i].seq[j], c[i].event[j]);
		KUNIT_EXPECT_EQ_MSG(test, t->faults, c[i].faults, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, t->returned, !c[i].faults, "case %u", i);
		if (c[i].faults) {
			list_del_init(&buf->list);
			continue;
		}
		KUNIT_EXPECT_EQ_MSG(test, t->state, VB2_BUF_STATE_DONE, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, buf->vb.sequence, c[i].done, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, buf->vb.vb2_buf.timestamp, 100 + c[i].done, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, p->phase, VFE_PARAMS_IDLE, "case %u", i);
	}
}

static struct kunit_case params_cases[] = {
	KUNIT_CASE(params_size_at_upload),
	KUNIT_CASE(params_ack),
	{}
};

static struct kunit_suite params_suite = {
	.name = "camss-vfe-params",
	.test_cases = params_cases,
};
kunit_test_suite(params_suite);
