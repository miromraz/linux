// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the end of a drain in the Venus decoder with a faked
 * firmware and buffer queues. Included by vdec.c.
 */
#include <kunit/device.h>
#include <kunit/test.h>

struct vdec_test {
	struct venus_core core;
	struct venus_inst inst;
	struct v4l2_m2m_ctx m2m;
	struct vdec_buffer cap;
	struct venus_buffer out;
	unsigned int flushes;
	u32 flush_mode;
	enum vb2_buffer_state cap_at_flush;
	unsigned int frames;
	unsigned int eos;
	int eos_err;
};

static struct vdec_test *to_vdec_test(struct venus_inst *inst)
{
	return container_of(inst, struct vdec_test, inst);
}

static int vdec_test_flush(struct venus_inst *inst, u32 mode)
{
	struct vdec_test *t = to_vdec_test(inst);

	t->flushes++;
	t->flush_mode = mode;
	t->cap_at_flush = t->cap.vbuf.vb.vb2_buf.state;
	complete(&inst->done);

	return 0;
}

static int vdec_test_etb(struct venus_inst *inst, struct hfi_frame_data *fd)
{
	struct vdec_test *t = to_vdec_test(inst);

	if (fd->device_addr != inst->eos_da) {
		t->frames++;
		return 0;
	}
	t->eos++;

	return t->eos_err;
}

static const struct hfi_ops vdec_test_hfi_ops = {
	.session_flush = vdec_test_flush,
	.session_etb = vdec_test_etb,
};

static const struct venus_pm_ops vdec_test_pm_ops = {};
static const struct venus_resources vdec_test_res = {
	.hfi_version = HFI_VERSION_4XX,
};

static void vdec_test_queue(struct v4l2_m2m_ctx *m2m,
			    struct v4l2_m2m_queue_ctx *ctx, unsigned int type,
			    struct vb2_v4l2_buffer *vbuf)
{
	struct vb2_queue *q = &ctx->q;

	q->type = type;
	spin_lock_init(&q->done_lock);
	INIT_LIST_HEAD(&q->done_list);
	init_waitqueue_head(&q->done_wq);
	INIT_LIST_HEAD(&ctx->rdy_queue);
	spin_lock_init(&ctx->rdy_spinlock);

	/* One buffer that the driver owns */
	vbuf->vb2_buf.vb2_queue = q;
	vbuf->vb2_buf.type = type;
	vbuf->vb2_buf.state = VB2_BUF_STATE_ACTIVE;
	atomic_set(&q->owned_by_drv_count, 1);
	v4l2_m2m_buf_queue(m2m, vbuf);
}

static int vdec_test_init(struct kunit *test)
{
	struct vdec_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct venus_inst *inst = &t->inst;

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->core.ops = &vdec_test_hfi_ops;
	t->core.pm_ops = &vdec_test_pm_ops;
	t->core.res = &vdec_test_res;
	inst->core = &t->core;
	inst->m2m_ctx = &t->m2m;
	inst->session_type = VIDC_SESSION_TYPE_DEC;
	init_completion(&inst->done);
	inst->eos_va = t;
	inst->eos_da = 0xe05000;

	vdec_test_queue(&t->m2m, &t->m2m.cap_q_ctx,
			V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE, &t->cap.vbuf.vb);
	vdec_test_queue(&t->m2m, &t->m2m.out_q_ctx,
			V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, &t->out.vb);

	test->priv = t;
	return 0;
}

/* The firmware has to give the buffers back before vb2 gets them */
static void vdec_test_stop_capture_in_drain(struct kunit *test)
{
	struct vdec_test *t = test->priv;
	struct venus_inst *inst = &t->inst;

	inst->codec_state = VENUS_DEC_STATE_DRAIN;
	inst->drain_active = true;
	inst->held_src = &t->out.vb;
	inst->held_eos = true;

	KUNIT_EXPECT_EQ(test, vdec_stop_capture(inst), 0);
	KUNIT_EXPECT_EQ(test, t->flushes, 1);
	KUNIT_EXPECT_EQ(test, t->flush_mode, HFI_FLUSH_ALL);
	KUNIT_EXPECT_EQ(test, t->cap_at_flush, VB2_BUF_STATE_ACTIVE);
	KUNIT_EXPECT_EQ(test, t->cap.vbuf.vb.vb2_buf.state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, inst->codec_state, VENUS_DEC_STATE_STOPPED);
	KUNIT_EXPECT_FALSE(test, inst->drain_active);

	/* The next CAPTURE start sends the held frame, but no end of stream */
	inst->codec_state = VENUS_DEC_STATE_DECODING;
	vdec_release_src(inst);
	KUNIT_EXPECT_EQ(test, t->frames, 1);
	KUNIT_EXPECT_EQ(test, t->eos, 0);
}

/* Nothing is left in the firmware after the LAST buffer */
static void vdec_test_stop_capture_after_drain(struct kunit *test)
{
	struct vdec_test *t = test->priv;

	t->inst.codec_state = VENUS_DEC_STATE_STOPPED;
	KUNIT_EXPECT_EQ(test, vdec_stop_capture(&t->inst), 0);
	KUNIT_EXPECT_EQ(test, t->flushes, 0);
}

static void vdec_test_held_eos(struct kunit *test)
{
	struct vdec_test *t = test->priv;
	struct venus_inst *inst = &t->inst;

	inst->codec_state = VENUS_DEC_STATE_DRAIN;
	inst->held_src = &t->out.vb;
	inst->held_eos = true;

	vdec_release_src(inst);
	KUNIT_EXPECT_EQ(test, t->frames, 1);
	KUNIT_EXPECT_EQ(test, t->eos, 1);
	KUNIT_EXPECT_FALSE(test, inst->held_eos);
	KUNIT_EXPECT_FALSE(test, t->m2m.out_q_ctx.q.error);
	KUNIT_EXPECT_FALSE(test, t->m2m.cap_q_ctx.q.error);

	/* No LAST buffer will come: wake up who waits for it */
	t->eos_err = -ENOMEM;
	inst->held_src = &t->out.vb;
	inst->held_eos = true;
	vdec_release_src(inst);
	KUNIT_EXPECT_EQ(test, t->eos, 2);
	KUNIT_EXPECT_TRUE(test, t->m2m.out_q_ctx.q.error);
	KUNIT_EXPECT_TRUE(test, t->m2m.cap_q_ctx.q.error);
}

/* The core cannot be resumed when a session ends: another one keeps its vote */
static void vdec_test_release_no_power(struct kunit *test)
{
	struct vdec_test *t = test->priv;
	struct venus_inst *inst = &t->inst;
	struct device *dev = kunit_device_register(test, "venus-dec-test");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t->core.dev_dec = dev;
	mutex_init(&t->core.pm_lock);
	mutex_init(&inst->lock);
	INIT_LIST_HEAD(&inst->registeredbufs);
	INIT_LIST_HEAD(&inst->internalbufs);
	INIT_LIST_HEAD(&inst->dpbbufs);
	ida_init(&inst->dpb_ids);

	/* Runtime PM is not enabled here, so each resume fails */
	pm_runtime_get_noresume(dev);
	KUNIT_ASSERT_LT(test, vdec_pm_get(inst), 0);
	KUNIT_ASSERT_EQ(test, atomic_read(&dev->power.usage_count), 1);
	vdec_session_release(inst);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);
	pm_runtime_put_noidle(dev);
}

static struct kunit_case vdec_test_cases[] = {
	KUNIT_CASE(vdec_test_stop_capture_in_drain),
	KUNIT_CASE(vdec_test_stop_capture_after_drain),
	KUNIT_CASE(vdec_test_held_eos),
	KUNIT_CASE(vdec_test_release_no_power),
	{}
};

static struct kunit_suite vdec_test_suite = {
	.name = "venus-vdec",
	.init = vdec_test_init,
	.test_cases = vdec_test_cases,
};

kunit_test_suite(vdec_test_suite);
