// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the end of a drain and of a session in the Venus decoder
 * with a faked firmware and buffer queues. Included by vdec.c.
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
	struct video_device vdev;
	struct v4l2_prio_state prio;
	struct file file;
	int events_at_done;
	unsigned int stops;
	unsigned int late_buf;
	unsigned int late_src;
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

	t->vdev.prio = &t->prio;
	v4l2_prio_init(&t->prio);
	spin_lock_init(&t->vdev.fh_lock);
	INIT_LIST_HEAD(&t->vdev.fh_list);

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

/* vb2 is about to complete the buffer */
static void vdec_test_finish(void *buf_priv)
{
	struct vdec_test *t = buf_priv;

	t->events_at_done = v4l2_event_pending(&t->inst.fh);
}

static const struct vb2_mem_ops vdec_test_mem_ops = {
	.finish = vdec_test_finish,
};

/* Who sees the end of the stream must find the last buffer */
static void vdec_test_eos_after_last_buffer(struct kunit *test)
{
	static const struct v4l2_event_subscription eos = {
		.type = V4L2_EVENT_EOS,
	};
	struct vdec_test *t = test->priv;
	struct venus_inst *inst = &t->inst;
	struct vb2_buffer *vb = &t->cap.vbuf.vb.vb2_buf;
	struct device *dev = kunit_device_register(test, "venus-dec-test");

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t->core.dev_dec = dev;
	t->m2m.cap_q_ctx.q.mem_ops = &vdec_test_mem_ops;
	vb->num_planes = 1;
	vb->planes[0].mem_priv = t;
	vb->synced = 1;
	t->events_at_done = -1;
	inst->codec_state = VENUS_DEC_STATE_DRAIN;
	v4l2_fh_init(&inst->fh, &t->vdev);
	KUNIT_ASSERT_EQ(test, v4l2_event_subscribe(&inst->fh, &eos, 1, NULL), 0);

	vdec_buf_done(inst, HFI_BUFFER_OUTPUT, 0, 0, 0, V4L2_BUF_FLAG_LAST, 0, 0);
	KUNIT_EXPECT_EQ(test, t->events_at_done, 0);
	KUNIT_EXPECT_EQ(test, vb->state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, v4l2_event_pending(&inst->fh), 1);
	KUNIT_EXPECT_EQ(test, inst->codec_state, VENUS_DEC_STATE_STOPPED);

	v4l2_fh_exit(&inst->fh);
}

/*
 * vdec_close() stops the queues last. Until then the firmware can give up the
 * reference to a buffer and return the frame before a held one.
 */
static void vdec_test_stop_late(struct vb2_queue *q)
{
	struct venus_inst *inst = vb2_get_drv_priv(q);
	struct vdec_test *t = container_of(inst->core, struct vdec_test, core);
	struct hfi_event_data data = {
		.event_type = HFI_EVENT_RELEASE_BUFFER_REFERENCE,
	};

	t->stops++;
	/* Neither work can end while the lock is held */
	mutex_lock(&inst->lock);
	vdec_event_notify(inst, EVT_SYS_EVENT_CHANGE, &data);
	t->late_buf = work_busy(&inst->delayed_process_work);
	/* as in vdec_buf_done() */
	queue_work(system_freezable_wq, &inst->held_src_work);
	t->late_src = work_busy(&inst->held_src_work);
	mutex_unlock(&inst->lock);

	/* Fail in the test and not in freed memory */
	cancel_work_sync(&inst->delayed_process_work);
	cancel_work_sync(&inst->held_src_work);
}

static const struct vb2_ops vdec_test_late_ops = {
	.queue_setup = vdec_queue_setup,
	.buf_queue = vdec_vb2_buf_queue,
	.stop_streaming = vdec_test_stop_late,
};

static int vdec_test_queue_init(void *priv, struct vb2_queue *src_vq,
				struct vb2_queue *dst_vq)
{
	int ret = m2m_queue_init(priv, src_vq, dst_vq);

	dst_vq->ops = &vdec_test_late_ops;
	dst_vq->streaming = 1;
	dst_vq->start_streaming_called = 1;

	return ret;
}

static void vdec_test_close(struct kunit *test)
{
	struct vdec_test *t = test->priv;
	struct device *dev = kunit_device_register(test, "venus-dec-test");
	struct venus_inst *inst;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	t->core.dev_dec = dev;
	mutex_init(&t->core.pm_lock);
	mutex_init(&t->core.lock);
	atomic_set(&t->core.insts_count, 1);

	/* As vdec_open() does it, vdec_close() frees it */
	inst = kzalloc_obj(*inst);
	KUNIT_ASSERT_NOT_NULL(test, inst);
	INIT_LIST_HEAD(&inst->dpbbufs);
	INIT_LIST_HEAD(&inst->registeredbufs);
	INIT_LIST_HEAD(&inst->internalbufs);
	INIT_LIST_HEAD(&inst->list);
	mutex_init(&inst->lock);
	mutex_init(&inst->ctx_q_lock);
	inst->core = &t->core;
	inst->session_type = VIDC_SESSION_TYPE_DEC;
	INIT_WORK(&inst->held_src_work, vdec_held_src_work);
	venus_helper_init_instance(inst);
	ida_init(&inst->dpb_ids);
	inst->m2m_dev = v4l2_m2m_init(&vdec_m2m_ops);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, inst->m2m_dev);
	inst->m2m_ctx = v4l2_m2m_ctx_init(inst->m2m_dev, inst,
					  vdec_test_queue_init);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, inst->m2m_ctx);
	v4l2_fh_init(&inst->fh, &t->vdev);
	v4l2_fh_add(&inst->fh, &t->file);
	list_add(&t->cap.vbuf.reg_list, &inst->registeredbufs);

	KUNIT_EXPECT_EQ(test, vdec_close(&t->file), 0);
	KUNIT_EXPECT_EQ(test, t->stops, 1);
	KUNIT_EXPECT_EQ(test, t->late_buf, 0);
	KUNIT_EXPECT_EQ(test, t->late_src, 0);
}

/* The widths and results are those of the clips tried on the Pixel 4a */
static void vdec_test_interlaced_stride(struct kunit *test)
{
	static const struct {
		u32 codec, width, progressive;
		bool told, quirk;
	} c[] = {
		{ HFI_VIDEO_CODEC_H264, 352, 0, true, true },
		{ HFI_VIDEO_CODEC_H264, 544, 0, true, true },
		{ HFI_VIDEO_CODEC_H264, 640, 0, true, true },
		{ HFI_VIDEO_CODEC_H264, 1920, 0, true, true },
		{ HFI_VIDEO_CODEC_H264, 176, 0, true, false },
		{ HFI_VIDEO_CODEC_H264, 720, 0, true, false },
		{ HFI_VIDEO_CODEC_H264, 352, 1, true, false },
		{ HFI_VIDEO_CODEC_H264, 1920, 1, true, false },
		/* the firmware did not say what it is */
		{ HFI_VIDEO_CODEC_H264, 352, 0, false, false },
		{ HFI_VIDEO_CODEC_HEVC, 352, 0, true, false },
	};
	struct venus_resources res = {
		.hfi_version = HFI_VERSION_4XX,
		.broken_h264_field_stride = true,
	};
	struct vdec_test *t = test->priv;
	struct venus_inst *inst = &t->inst;
	unsigned int i;

	t->core.res = &res;
	for (i = 0; i < ARRAY_SIZE(c); i++) {
		struct hfi_event_data data = {
			.width = c[i].width,
			.pic_struct = c[i].progressive,
			.has_pic_struct = c[i].told,
		};

		inst->hfi_codec = c[i].codec;
		KUNIT_EXPECT_EQ_MSG(test, vdec_field_stride_quirk(inst, &data),
				    c[i].quirk, "case %u", i);
	}

	/* Another SoC */
	res.broken_h264_field_stride = false;
	inst->hfi_codec = HFI_VIDEO_CODEC_H264;
	KUNIT_EXPECT_FALSE(test, vdec_field_stride_quirk(inst,
			   &(struct hfi_event_data){ .width = 352,
						     .has_pic_struct = true }));

	/* Refused before the firmware is asked for anything */
	inst->field_stride_quirk = true;
	inst->fmt_cap = &vdec_formats[VENUS_FMT_NV12];
	inst->streamon_out = 1;
	inst->codec_state = VENUS_DEC_STATE_STOPPED;
	KUNIT_EXPECT_EQ(test, vdec_start_capture(inst), -EINVAL);
	KUNIT_EXPECT_EQ(test, inst->codec_state, VENUS_DEC_STATE_STOPPED);

	/* res is on the stack */
	t->core.res = &vdec_test_res;
}

static struct kunit_case vdec_test_cases[] = {
	KUNIT_CASE(vdec_test_stop_capture_in_drain),
	KUNIT_CASE(vdec_test_stop_capture_after_drain),
	KUNIT_CASE(vdec_test_held_eos),
	KUNIT_CASE(vdec_test_release_no_power),
	KUNIT_CASE(vdec_test_eos_after_last_buffer),
	KUNIT_CASE(vdec_test_close),
	KUNIT_CASE(vdec_test_interlaced_stride),
	{}
};

static struct kunit_suite vdec_test_suite = {
	.name = "venus-vdec",
	.init = vdec_test_init,
	.test_cases = vdec_test_cases,
};

kunit_test_suite(vdec_test_suite);
