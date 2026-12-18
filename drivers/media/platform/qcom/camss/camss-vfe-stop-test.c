// SPDX-License-Identifier: GPL-2.0
/*
 * A failed line stop (any VFE version, through vfe_set_stream()): the
 * buffers given to the write master are retained before vb2 gets them back,
 * and the VFE starts no stream until it powers off. Included by camss-vfe.c.
 * The backend and the vb2 queue are faked; no hardware is involved.
 */
#include <kunit/device.h>
#include <kunit/test-bug.h>
#include <kunit/test.h>

#define STOP_TEST_LEN	4096

struct stop_test {
	struct camss camss;
	struct vfe_device vfe;
	struct vfe_subdev_resources vres;
	struct vfe_hw_ops ops;
	struct vb2_queue q;
	struct vb2_mem_ops mem_ops;
	struct camss_buffer buf[3];
	int disable_ret;
	unsigned int enables;
	struct vb2_buffer *retained[4];
	unsigned int nretained;
};

static struct stop_test *stop_test_ctx(struct kunit *test)
{
	return test->priv;
}

static int stop_test_disable(struct vfe_line *line)
{
	return stop_test_ctx(kunit_get_current_test())->disable_ret;
}

static int stop_test_enable(struct vfe_line *line)
{
	stop_test_ctx(kunit_get_current_test())->enables++;

	return 0;
}

static void stop_test_pm_domain_off(struct vfe_device *vfe)
{
}

/* Records the buffer; the caller only tests the result for NULL */
static struct dma_buf *stop_test_get_dmabuf(struct vb2_buffer *vb, void *buf_priv,
					    unsigned long flags)
{
	struct stop_test *t = stop_test_ctx(kunit_get_current_test());

	t->retained[t->nretained++] = vb;

	return buf_priv;
}

static int stop_test_init(struct kunit *test)
{
	struct stop_test *t;
	struct vfe_line *line;
	struct device *dev;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;

	dev = kunit_device_register(test, "camss-vfe-stop-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t->camss.dev = dev;

	t->ops.vfe_disable = stop_test_disable;
	t->ops.vfe_enable = stop_test_enable;
	t->ops.pm_domain_off = stop_test_pm_domain_off;
	t->vres.hw_ops = &t->ops;
	t->vfe.camss = &t->camss;
	t->vfe.res = &t->vres;
	mutex_init(&t->vfe.power_lock);
	spin_lock_init(&t->vfe.output_lock);

	line = &t->vfe.line[VFE_LINE_RDI0];
	line->id = VFE_LINE_RDI0;
	v4l2_set_subdevdata(&line->subdev, line);
	INIT_LIST_HEAD(&line->output.pending_bufs);

	t->mem_ops.get_dmabuf = stop_test_get_dmabuf;
	t->q.mem_ops = &t->mem_ops;
	spin_lock_init(&t->q.done_lock);
	INIT_LIST_HEAD(&t->q.done_list);
	init_waitqueue_head(&t->q.done_wq);
	for (i = 0; i < ARRAY_SIZE(t->buf); i++) {
		struct vb2_buffer *vb = &t->buf[i].vb.vb2_buf;

		vb->vb2_queue = &t->q;
		vb->index = i;
		vb->memory = VB2_MEMORY_MMAP;
		vb->num_planes = 1;
		vb->planes[0].length = STOP_TEST_LEN;
		vb->planes[0].mem_priv = vb;
		vb->state = VB2_BUF_STATE_ACTIVE;
		atomic_inc(&t->q.owned_by_drv_count);
	}

	/* buf 0 and 1 are in the write master's slots, buf 2 still pending */
	line->output.buf[0] = &t->buf[0];
	line->output.buf[1] = &t->buf[1];
	line->output.gen2.active_num = 2;
	vfe_buf_add_pending(&line->output, &t->buf[2]);

	return 0;
}

static struct vfe_line *stop_test_line(struct stop_test *t)
{
	return &t->vfe.line[VFE_LINE_RDI0];
}

static void stop_test_all_returned(struct kunit *test, struct stop_test *t)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t->buf); i++)
		KUNIT_EXPECT_EQ(test, t->buf[i].vb.vb2_buf.state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, atomic_read(&t->q.owned_by_drv_count), 0);
	KUNIT_EXPECT_NULL(test, stop_test_line(t)->output.buf[0]);
	KUNIT_EXPECT_NULL(test, stop_test_line(t)->output.buf[1]);
}

/* Stop not confirmed: the WM's buffers are retained, the pending one is not */
static void stop_test_unconfirmed(struct kunit *test)
{
	struct stop_test *t = test->priv;
	struct vfe_line *line = stop_test_line(t);

	t->disable_ret = -EIO;
	KUNIT_EXPECT_EQ(test, vfe_set_stream(&line->subdev, 0), -EIO);
	KUNIT_EXPECT_EQ(test, vfe_flush_buffers(&line->video_out, VB2_BUF_STATE_ERROR), 0);

	KUNIT_ASSERT_EQ(test, t->nretained, 2);
	KUNIT_EXPECT_PTR_EQ(test, t->retained[0], &t->buf[0].vb.vb2_buf);
	KUNIT_EXPECT_PTR_EQ(test, t->retained[1], &t->buf[1].vb.vb2_buf);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined, (size_t)2 * STOP_TEST_LEN);
	stop_test_all_returned(test, t);
	KUNIT_EXPECT_FALSE(test, line->output.stop_unconfirmed);

	/* no stream on this VFE until it powers off */
	KUNIT_EXPECT_EQ(test, vfe_set_stream(&line->subdev, 1), -EIO);
	KUNIT_EXPECT_EQ(test, t->enables, 0);

	t->vfe.power_count = 1;
	pm_runtime_get_noresume(t->camss.dev);
	vfe_put(&t->vfe);
	KUNIT_EXPECT_EQ(test, t->vfe.power_count, 0);
	KUNIT_EXPECT_EQ(test, vfe_set_stream(&line->subdev, 1), 0);
	KUNIT_EXPECT_EQ(test, t->enables, 1);
}

/* A confirmed stop returns every buffer without retaining any */
static void stop_test_confirmed(struct kunit *test)
{
	struct stop_test *t = test->priv;
	struct vfe_line *line = stop_test_line(t);

	KUNIT_EXPECT_EQ(test, vfe_set_stream(&line->subdev, 0), 0);
	KUNIT_EXPECT_EQ(test, vfe_flush_buffers(&line->video_out, VB2_BUF_STATE_ERROR), 0);
	KUNIT_EXPECT_EQ(test, t->nretained, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined, 0);
	stop_test_all_returned(test, t);
	KUNIT_EXPECT_EQ(test, vfe_set_stream(&line->subdev, 1), 0);
	KUNIT_EXPECT_EQ(test, t->enables, 1);
}

static struct kunit_case vfe_stop_test_cases[] = {
	KUNIT_CASE(stop_test_unconfirmed),
	KUNIT_CASE(stop_test_confirmed),
	{}
};

static struct kunit_suite vfe_stop_test_suite = {
	.name = "camss-vfe-stop",
	.init = stop_test_init,
	.test_cases = vfe_stop_test_cases,
};

kunit_test_suite(vfe_stop_test_suite);
