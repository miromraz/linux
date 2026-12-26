// SPDX-License-Identifier: GPL-2.0
/*
 * KUnit tests for the Titan 170 PIX lifecycle: exclusivity, start failure
 * unwind, staging ownership, copy ordering, starvation and stop with and
 * without a confirmed reset, for the image ring alone and next to a second
 * ring consumer. Included by camss-vfe-17x.c so the production
 * static functions are exercised directly. The VFE is backed by plain
 * memory; reset acknowledges, DMA frame allocation, the vb2 copy and vb2
 * completion are faked. None of this shows how the hardware writes DMA.
 */
#include <kunit/device.h>
#include <kunit/static_stub.h>
#include <kunit/test.h>
#include <linux/delay.h>
#include <linux/dma-map-ops.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#define PIX_TEST_W	2000
#define PIX_TEST_H	1128
#define PIX_TEST_BPL	2000
#define PIX_TEST_SIZE	(PIX_TEST_BPL * PIX_TEST_H * 3 / 2)
#define PIX_TEST_NBUF	5
#define PIX_TEST_MAX_ALLOCS	32
#define PIX_TEST_DMA(n)	(0x80000000u + (n) * 0x01000000u)
/* vb2 buffers are CPU memory; any of these in a WM register is a bug */
#define PIX_TEST_VB2(n)	(0x10000000u + (n) * 0x01000000u)
/* The second ring consumer, test-only: no write master, no statistics */
#define PIX_TEST_RING2_SIZE	4096
#define PIX_TEST_RING2_DMA(n)	PIX_TEST_DMA(VFE_PIX_STAGING_NUM + 1 + (n))

struct pix_test {
	/* BAF tables: the DMI selects, and the DMI64 entries with their select */
	u32 dmi_ram[4];
	unsigned int dmi_selects;
	struct {
		u32 ram;
		u64 value;
	} dmi64[8];
	unsigned int dmi64_writes;

	struct camss camss;
	struct csid_device csid;
	struct vfe_device vfe;
	struct vfe_subdev_resources vres;
	struct vfe_hw_ops ops;
	struct camss_buffer buf[PIX_TEST_NBUF];

	/* emulated RESET_ACK: set by an acknowledged reset, write-1-to-clear */
	bool ack_reset;
	bool ack_pending;
	bool ack_stuck;
	unsigned int resets;

	unsigned int allocs, frees, fail_alloc_at;
	unsigned int to_device;
	unsigned int to_cpu;
	bool cpu_owned[PIX_TEST_MAX_ALLOCS];
	size_t dma_size[PIX_TEST_MAX_ALLOCS];
	unsigned int cpu_handoff[PIX_TEST_MAX_ALLOCS];
	unsigned int device_handoff[PIX_TEST_MAX_ALLOCS];
	unsigned int bad_handoff, early_free, early_reset;
	/* device handoffs seen while no WM was enabled nor address published */
	unsigned int handoff_unpublished;
	dma_addr_t handoff[VFE_PIX_STAGING_NUM + 1];
	unsigned int faults;
	unsigned long lost;
	/* Real DMA API calls use these fake architecture operations. */
	struct {
		struct page *page;
		size_t size;
		dma_addr_t dma;
		bool cpu_owned;
	} dma_alloc[8];
	unsigned int dma_attempts, dma_frees, dma_fail_at, dma_errors;
	unsigned int dma_cpu_syncs, dma_device_syncs, dma_vmaps;
	unsigned int dma_sync_nents, dma_unmaps;
	dma_addr_t dma_next;
	size_t dma_vmap_size;
	/* Independent fake sensor phase; no relation to the driver's sequence. */
	u8 camif_count;

	struct camss_buffer *returned[PIX_TEST_NBUF * 4];
	enum vb2_buffer_state state[PIX_TEST_NBUF * 4];
	u32 seq[PIX_TEST_NBUF * 4];
	u64 ts[PIX_TEST_NBUF * 4];
	unsigned int nreturned;

	u32 syncs[32];
	unsigned int nsyncs;

	/* copies: staging frame dma per copy; optionally block the first */
	dma_addr_t copied[PIX_TEST_NBUF * 2];
	unsigned int ncopied;
	bool block_copy;
	struct completion copy_entered, copy_release;

	/* second ring: own buffers, last programmed frame, copies */
	struct camss_buffer buf2[PIX_TEST_NBUF];
	struct list_head bufs2;
	dma_addr_t addr2;
	unsigned int naddr2;
	unsigned int stops2;
	dma_addr_t copied2[PIX_TEST_NBUF * 2];
	unsigned int ncopied2;
	bool block_copy2;
	struct completion copy2_entered, copy2_release;

	/* both rings' copy workers record handoffs and completions */
	spinlock_t lock;

	struct delayed_work release_work, release2_work;
	/* the ISR's RDI1 register update acknowledge */
	struct delayed_work rdi_ack_work;
	struct vb2_queue rdi_q;
	struct kunit *test;
};

static void pix_test_release_copy(struct work_struct *work);
static void pix_test_release_copy2(struct work_struct *work);
static void pix_test_rdi_ack(struct work_struct *work);

static const struct camss_resources pix_test_res = {
	.csid_num = 1,
};

static struct pix_test *pix_test_ctx(void)
{
	return kunit_get_current_test()->priv;
}

static void pix_test_global_reset(struct vfe_device *vfe)
{
	struct pix_test *t = container_of(vfe, struct pix_test, vfe);

	spin_lock(&t->lock);
	for (unsigned int i = 0; i < ARRAY_SIZE(t->cpu_owned); i++)
		if (t->cpu_owned[i])
			t->early_reset++;
	spin_unlock(&t->lock);
	t->resets++;
	if (t->ack_reset)
		t->ack_pending = true;
}

static bool pix_test_ack_status(struct vfe_device *vfe)
{
	struct pix_test *t = pix_test_ctx();

	return t->ack_pending || t->ack_stuck;
}

static void pix_test_ack_clear(struct vfe_device *vfe)
{
	pix_test_ctx()->ack_pending = false;
}

static void pix_test_signal_fault(struct vfe_line *line)
{
	pix_test_ctx()->faults++;
}

static void pix_test_signal_lost(struct vfe_line *line)
{
	pix_test_ctx()->lost |= BIT(line->id);
}

static int pix_test_frame_alloc(struct vfe_device *vfe, size_t size,
				struct vfe_pix_frame *f)
{
	struct pix_test *t = pix_test_ctx();

	if (t->fail_alloc_at && t->allocs + 1 == t->fail_alloc_at)
		return -ENOMEM;
	if (t->allocs >= PIX_TEST_MAX_ALLOCS)
		return -ENOMEM;
	f->dma = PIX_TEST_DMA(t->allocs);
	t->dma_size[t->allocs] = size;
	t->allocs++;
	/* nothing reads it: copies are faked */
	f->cpu = kunit_kzalloc(kunit_get_current_test(), 16, GFP_KERNEL);
	return f->cpu ? 0 : -ENOMEM;
}

static void pix_test_frame_free(struct vfe_device *vfe, size_t size,
				struct vfe_pix_frame *f)
{
	struct pix_test *t = pix_test_ctx();
	unsigned int idx = (f->dma - PIX_TEST_DMA(0)) / 0x01000000u;

	if (idx < ARRAY_SIZE(t->cpu_owned) && t->cpu_owned[idx])
		t->early_free++;
	t->frees++;
}

static void pix_test_check_cpu_owned(struct pix_test *t, struct vfe_pix_frame *f)
{
	unsigned int idx = (f->dma - PIX_TEST_DMA(0)) / 0x01000000u;

	spin_lock(&t->lock);
	if (idx >= ARRAY_SIZE(t->cpu_owned) || !t->cpu_owned[idx])
		t->bad_handoff++;
	spin_unlock(&t->lock);
}

static int pix_test_copy(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			 struct vfe_pix_frame *f, struct camss_buffer *buf)
{
	struct pix_test *t = pix_test_ctx();

	pix_test_check_cpu_owned(t, f);
	if (t->ncopied < ARRAY_SIZE(t->copied))
		t->copied[t->ncopied] = f->dma;
	t->ncopied++;
	if (t->block_copy) {
		t->block_copy = false;
		complete(&t->copy_entered);
		wait_for_completion(&t->copy_release);
	}
	return 0;
}

static u32 pix_reg(struct pix_test *t, u32 reg);

static void pix_test_to_cpu(struct vfe_device *vfe, size_t size,
			    struct vfe_pix_frame *f)
{
	struct pix_test *t = pix_test_ctx();
	unsigned int idx = (f->dma - PIX_TEST_DMA(0)) / 0x01000000u;

	spin_lock(&t->lock);
	if (idx >= ARRAY_SIZE(t->cpu_owned) ||
	    size != t->dma_size[idx]) {
		t->bad_handoff++;
	} else {
		if (t->cpu_owned[idx])
			t->bad_handoff++;
		t->cpu_owned[idx] = true;
		t->cpu_handoff[idx]++;
	}
	t->to_cpu++;
	spin_unlock(&t->lock);
}

static void pix_test_to_device(struct vfe_device *vfe, size_t size,
			       struct vfe_pix_frame *f)
{
	struct pix_test *t = pix_test_ctx();
	unsigned int idx = (f->dma - PIX_TEST_DMA(0)) / 0x01000000u;

	spin_lock(&t->lock);
	if (idx >= ARRAY_SIZE(t->cpu_owned) || size != t->dma_size[idx]) {
		t->bad_handoff++;
	} else {
		t->cpu_owned[idx] = false;
		t->device_handoff[idx]++;
	}
	if (!pix_reg(t, VFE_BUS_WM_CFG(VFE_PIX_WM_Y)) &&
	    !pix_reg(t, VFE_BUS_WM_CFG(VFE_PIX_WM_C)) &&
	    !pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_Y)) &&
	    !pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_C)) &&
	    t->handoff_unpublished < ARRAY_SIZE(t->handoff))
		t->handoff[t->handoff_unpublished++] = f->dma;
	t->to_device++;
	spin_unlock(&t->lock);
}

static void pix_test_return_buf(struct camss_buffer *buf, enum vb2_buffer_state state)
{
	struct pix_test *t = pix_test_ctx();

	spin_lock(&t->lock);
	if (t->nreturned < ARRAY_SIZE(t->returned)) {
		t->returned[t->nreturned] = buf;
		t->state[t->nreturned] = state;
		t->seq[t->nreturned] = buf->vb.sequence;
		t->ts[t->nreturned] = buf->vb.vb2_buf.timestamp;
	}
	t->nreturned++;
	spin_unlock(&t->lock);
}

/* Second ring hooks: record the programmed frame, copy like the image stub */
static void pix_test_ring2_queue_addr(struct vfe_device *vfe, struct vfe_pix_ring *ring,
				      u8 idx)
{
	struct pix_test *t = container_of(vfe, struct pix_test, vfe);
	unsigned int dma_idx = (ring->frame[idx].dma - PIX_TEST_DMA(0)) / 0x01000000u;

	spin_lock(&t->lock);
	if (dma_idx >= ARRAY_SIZE(t->cpu_owned) || t->cpu_owned[dma_idx] ||
	    !t->device_handoff[dma_idx])
		t->bad_handoff++;
	spin_unlock(&t->lock);
	t->addr2 = ring->frame[idx].dma;
	t->naddr2++;
}

static void pix_test_ring2_stop(struct vfe_device *vfe, struct vfe_pix_ring *ring)
{
	struct pix_test *t = container_of(vfe, struct pix_test, vfe);

	t->stops2++;
}

static int pix_test_ring2_copy(struct vfe_device *vfe, struct vfe_pix_ring *ring,
			       struct vfe_pix_frame *f, struct camss_buffer *buf)
{
	struct pix_test *t = container_of(vfe, struct pix_test, vfe);

	pix_test_check_cpu_owned(t, f);
	if (t->ncopied2 < ARRAY_SIZE(t->copied2))
		t->copied2[t->ncopied2] = f->dma;
	t->ncopied2++;
	if (t->block_copy2) {
		t->block_copy2 = false;
		complete(&t->copy2_entered);
		wait_for_completion(&t->copy2_release);
	}
	return 0;
}

static const struct vfe_pix_ring_ops pix_test_ring2_ops = {
	.queue_addr = pix_test_ring2_queue_addr,
	.stop = pix_test_ring2_stop,
	.copy = pix_test_ring2_copy,
};

static void pix_test_frame_sync(struct vfe_line *line, u32 sequence)
{
	struct pix_test *t = pix_test_ctx();

	if (t->nsyncs < ARRAY_SIZE(t->syncs))
		t->syncs[t->nsyncs] = sequence;
	t->nsyncs++;
}

static u32 pix_reg(struct pix_test *t, u32 reg)
{
	return readl_relaxed(t->vfe.base + reg);
}

static int pix_test_init(struct kunit *test)
{
	struct pix_test *t;
	struct device *dev;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	t->test = test;

	dev = kunit_device_register(test, "camss-pix-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);

	t->camss.res = &pix_test_res;
	t->camss.dev = dev;
	t->camss.csid = &t->csid;
	t->csid.camss = &t->camss;

	t->ops = vfe_ops_170;
	t->ops.subdev_init(dev, &t->vfe);
	t->ops.global_reset = pix_test_global_reset;
	t->vres.has_pix = true;
	t->vres.line_num = 4;
	t->vres.hw_ops = &t->ops;

	t->vfe.camss = &t->camss;
	t->vfe.res = &t->vres;
	t->vfe.base = kunit_kzalloc(test, 0x4000, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->vfe.base);
	mutex_init(&t->vfe.stream_lock);
	spin_lock_init(&t->vfe.output_lock);
	init_completion(&t->vfe.reset_complete);
	for (i = 0; i < ARRAY_SIZE(t->vfe.wm_output_map); i++)
		t->vfe.wm_output_map[i] = VFE_LINE_NONE;

	for (i = 0; i < t->vres.line_num; i++) {
		struct vfe_line *l = &t->vfe.line[i];
		struct v4l2_pix_format_mplane *pix = &l->video_out.active_fmt.fmt.pix_mp;

		l->id = i;
		l->output.state = VFE_OUTPUT_OFF;
		INIT_LIST_HEAD(&l->output.pending_bufs);
		INIT_LIST_HEAD(&l->stats.pending);
		init_waitqueue_head(&l->stats.idle);
		atomic_set(&l->stats.copying, 0);
		vfe_bg_geometry(&l->stats.bg, PIX_TEST_W, PIX_TEST_H);
		init_completion(&l->output.reg_update);
		l->fmt[MSM_VFE_PAD_SINK].code = MEDIA_BUS_FMT_SGRBG10_1X10;
		l->fmt[MSM_VFE_PAD_SINK].width = PIX_TEST_W;
		l->fmt[MSM_VFE_PAD_SINK].height = PIX_TEST_H;
		l->fmt[MSM_VFE_PAD_SRC] = l->fmt[MSM_VFE_PAD_SINK];
		l->fmt[MSM_VFE_PAD_SRC].code = MEDIA_BUS_FMT_YUYV8_1_5X8;
		pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->num_planes = 1;
		pix->width = PIX_TEST_W;
		pix->height = PIX_TEST_H;
		pix->plane_fmt[0].bytesperline = PIX_TEST_BPL;
		pix->plane_fmt[0].sizeimage = PIX_TEST_SIZE;
	}

	for (i = 0; i < PIX_TEST_NBUF; i++) {
		t->buf[i].addr[0] = PIX_TEST_VB2(i);
		t->buf2[i].addr[0] = PIX_TEST_VB2(PIX_TEST_NBUF + i);
	}

	init_completion(&t->copy_entered);
	init_completion(&t->copy_release);
	init_completion(&t->copy2_entered);
	init_completion(&t->copy2_release);
	INIT_LIST_HEAD(&t->bufs2);
	spin_lock_init(&t->lock);
	INIT_DELAYED_WORK(&t->release_work, pix_test_release_copy);
	INIT_DELAYED_WORK(&t->release2_work, pix_test_release_copy2);
	INIT_DELAYED_WORK(&t->rdi_ack_work, pix_test_rdi_ack);

	camss_titan170_pix = true;
	vfe170_bhist = false;
	vfe170_awbbg = false;
	vfe170_3a = false;
	vfe170_tlbg = false;
	vfe170_baf = false;
	vfe170_ds = false;
	vfe170_cpu_latency_us = 30;
	kunit_activate_static_stub(test, vfe_pix_frame_alloc, pix_test_frame_alloc);
	kunit_activate_static_stub(test, vfe_pix_frame_free, pix_test_frame_free);
	kunit_activate_static_stub(test, vfe_pix_copy, pix_test_copy);
	kunit_activate_static_stub(test, vfe_pix_frame_to_cpu, pix_test_to_cpu);
	kunit_activate_static_stub(test, vfe_pix_frame_to_device, pix_test_to_device);
	kunit_activate_static_stub(test, vfe_pix_return_buf, pix_test_return_buf);
	kunit_activate_static_stub(test, vfe_reset_ack_status, pix_test_ack_status);
	kunit_activate_static_stub(test, vfe_reset_ack_clear, pix_test_ack_clear);
	kunit_activate_static_stub(test, vfe_pix_signal_fault, pix_test_signal_fault);
	kunit_activate_static_stub(test, vfe_rdi_signal_lost, pix_test_signal_lost);
	kunit_activate_static_stub(test, vfe_pix_frame_sync, pix_test_frame_sync);

	return 0;
}

/* Test-only: drop this test's retained entries, which production never frees */
static struct vfe_pix_quarantine *pix_test_quarantine(struct pix_test *t)
{
	struct vfe_pix_quarantine *q, *found = NULL;

	mutex_lock(&vfe_pix_quarantine_lock);
	list_for_each_entry(q, &vfe_pix_quarantine_list, list)
		if (q->dev == t->camss.dev)
			found = q;
	mutex_unlock(&vfe_pix_quarantine_lock);

	return found;
}

static void pix_test_exit(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_quarantine *q;

	/* An assertion or a negative control must not strand a blocked worker. */
	complete_all(&t->copy_release);
	complete_all(&t->copy2_release);
	cancel_delayed_work_sync(&t->release_work);
	cancel_delayed_work_sync(&t->release2_work);
	cancel_delayed_work_sync(&t->rdi_ack_work);
	if (t->vfe.pix_active)
		vfe_pix_disable(&t->vfe.line[VFE_LINE_PIX]);
	for (unsigned int i = 0; i < VFE_PIX_RINGS; i++) {
		struct vfe_pix_ring *ring = &t->vfe.line[VFE_LINE_PIX].output.pix.ring[i];

		if (ring->line)
			cancel_work_sync(&ring->copy_work);
	}

	while ((q = pix_test_quarantine(t))) {
		mutex_lock(&vfe_pix_quarantine_lock);
		list_del(&q->list);
		mutex_unlock(&vfe_pix_quarantine_lock);
		put_device(q->dev);
		kfree(q);
	}
	set_dma_ops(t->camss.dev, NULL);
	camss_titan170_pix = false;
	vfe170_bhist = false;
	vfe170_awbbg = false;
	vfe170_3a = false;
	vfe170_tlbg = false;
	vfe170_baf = false;
}

static struct vfe_line *pix_line(struct pix_test *t)
{
	return &t->vfe.line[VFE_LINE_PIX];
}

static struct vfe_pix_staging *pix_st(struct pix_test *t)
{
	return &pix_line(t)->output.pix;
}

static struct vfe_pix_ring *pix_img(struct pix_test *t)
{
	return &pix_st(t)->ring[VFE_PIX_RING_IMAGE];
}

static struct vfe_pix_ring *pix_ring2(struct pix_test *t)
{
	return &pix_st(t)->ring[VFE_PIX_RING_STATS];
}

static void pix_queue(struct pix_test *t, unsigned int i)
{
	unsigned long flags;

	spin_lock_irqsave(&t->vfe.output_lock, flags);
	vfe_buf_add_pending(&pix_line(t)->output, &t->buf[i]);
	spin_unlock_irqrestore(&t->vfe.output_lock, flags);
}

/*
 * The copy worker runs in a kworker, where static stubs would not find the
 * test; run the production worker with the test as current context.
 */
static void pix_test_copy_work(struct work_struct *work)
{
	struct vfe_pix_ring *ring = container_of(work, struct vfe_pix_ring, copy_work);
	struct pix_test *t = container_of(to_vfe(ring->line), struct pix_test, vfe);
	struct kunit *prev = current->kunit_test;

	current->kunit_test = t->test;
	vfe_pix_copy_work(work);
	current->kunit_test = prev;
}

static void *pix_test_mem_vaddr(struct vb2_buffer *vb, void *buf_priv)
{
	return buf_priv;
}

/* A buffer that was queued for a smaller format gets nothing. */
static void pix_test_copy_size(struct kunit *test)
{
	static const struct vb2_mem_ops ops = { .vaddr = pix_test_mem_vaddr };
	struct pix_test *t = test->priv;
	struct vb2_queue q = { .mem_ops = &ops };
	struct vfe_pix_ring ring = { .size = 2 * PAGE_SIZE };
	struct vfe_pix_frame f = {};
	struct vb2_buffer *vb = &t->buf[0].vb.vb2_buf;
	const struct vb2_buffer old = *vb;
	u8 *dst;

	kunit_deactivate_static_stub(test, vfe_pix_copy);
	f.cpu = kunit_kzalloc(test, ring.size, GFP_KERNEL);
	dst = kunit_kzalloc(test, ring.size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f.cpu);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	memset(f.cpu, 0xa5, ring.size);
	vb->vb2_queue = &q;
	vb->num_planes = 1;
	vb->planes[0].mem_priv = dst;

	vb->planes[0].length = PAGE_SIZE;
	KUNIT_EXPECT_EQ(test, vfe_pix_copy(&t->vfe, &ring, &f, &t->buf[0]), -EINVAL);
	KUNIT_EXPECT_NULL(test, memchr_inv(dst, 0, ring.size));

	vb->planes[0].length = ring.size;
	KUNIT_EXPECT_EQ(test, vfe_pix_copy(&t->vfe, &ring, &f, &t->buf[0]), 0);
	KUNIT_EXPECT_MEMEQ(test, dst, f.cpu, ring.size);
	*vb = old;
}

/* What vfe_set_stream() does before calling the backend */
static int pix_start(struct pix_test *t, struct vfe_line *line)
{
	int ret;

	line->output.state = VFE_OUTPUT_RESERVED;
	ret = t->vfe.res->hw_ops->vfe_enable(line);
	if (!ret && vfe_line_is_pix(line)) {
		line->output.pix.ring[VFE_PIX_RING_IMAGE].copy_work.func = pix_test_copy_work;
		t->camif_count = 0;
	}

	return ret;
}

static int pix_stop(struct pix_test *t, struct vfe_line *line)
{
	return t->vfe.res->hw_ops->vfe_disable(line);
}

/* Explicit register sample, including anomalous phase and absent IRQs. */
static void pix_snap_raw(struct pix_test *t, bool sof, bool done, u64 ts, u32 count)
{
	writel_relaxed(count, t->vfe.base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	vfe_pix_frame_irq(&t->vfe, sof, done, false, false, ts);
}

/* Fake hardware progression only; a caller may omit its corresponding IRQ. */
static void pix_counter_advance(struct pix_test *t)
{
	t->camif_count = t->camif_count == 255 ? 1 : t->camif_count + 1;
}

/* One ordinary IRQ snapshot; real hardware phase is not modeled by KUnit. */
static void pix_snap(struct pix_test *t, bool sof, bool done, u64 ts)
{
	if (sof)
		pix_counter_advance(t);
	pix_snap_raw(t, sof, done, ts, t->camif_count);
}

static void pix_sof(struct pix_test *t)
{
	pix_snap(t, true, false, 0);
}

static void pix_done(struct pix_test *t)
{
	pix_snap(t, false, true, 0);
}

/* A frame: SOF, then its composite done; then let the copy worker run */
static void pix_frame(struct pix_test *t)
{
	pix_sof(t);
	pix_done(t);
	flush_work(&pix_img(t)->copy_work);
}

/* The WM address registers only ever hold driver DMA frames */
static void pix_expect_driver_targets(struct kunit *test, struct pix_test *t)
{
	u32 y = pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_Y));
	u32 c = pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_C));

	KUNIT_EXPECT_GE(test, y, PIX_TEST_DMA(0));
	KUNIT_EXPECT_LT(test, y, PIX_TEST_DMA(VFE_PIX_STAGING_NUM + 1));
	KUNIT_EXPECT_EQ(test, c, y + PIX_TEST_BPL * PIX_TEST_H);
}

static void pix_assert_released(struct kunit *test, struct pix_test *t)
{
	struct vfe_output *output = &pix_line(t)->output;
	unsigned int i;

	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 0);
	KUNIT_EXPECT_FALSE(test, t->vfe.pix_active);
	KUNIT_EXPECT_FALSE(test, cpu_latency_qos_request_active(&t->vfe.pix_qos));
	KUNIT_EXPECT_EQ(test, t->vfe.wm_output_map[VFE_PIX_WM_Y], VFE_LINE_NONE);
	KUNIT_EXPECT_EQ(test, t->vfe.wm_output_map[VFE_PIX_WM_C], VFE_LINE_NONE);
	KUNIT_EXPECT_EQ(test, output->state, VFE_OUTPUT_OFF);
	for (i = 0; i < VFE_PIX_RINGS; i++) {
		struct vfe_pix_ring *ring = &output->pix.ring[i];

		KUNIT_EXPECT_NULL(test, ring->ops);
		for (unsigned int j = 0; j <= VFE_PIX_STAGING_NUM; j++)
			KUNIT_EXPECT_NULL(test, ring->frame[j].cpu);
	}
}

/* A frame for each buffer the write master has, then the register update */
static void pix_test_rdi_ack(struct work_struct *work)
{
	struct pix_test *t = container_of(to_delayed_work(work), struct pix_test,
					  rdi_ack_work);

	if (READ_ONCE(t->vfe.line[VFE_LINE_RDI1].output.buf[0])) {
		t->vfe.isr_ops.wm_done(&t->vfe, VFE_LINE_RDI1);
		schedule_delayed_work(&t->rdi_ack_work, msecs_to_jiffies(10));
		return;
	}

	t->vfe.isr_ops.reg_update(&t->vfe, VFE_LINE_RDI1);
}

/* Start RDI1, as the phase-detect stream, with n queued buffers from buf[2] on */
static int pix_rdi_start(struct pix_test *t, unsigned int n)
{
	struct vfe_line *rdi = &t->vfe.line[VFE_LINE_RDI1];
	unsigned long flags;

	spin_lock_init(&t->rdi_q.done_lock);
	INIT_LIST_HEAD(&t->rdi_q.done_list);
	init_waitqueue_head(&t->rdi_q.done_wq);
	atomic_set(&t->rdi_q.owned_by_drv_count, n);

	/* no upstream link: camss_find_sensor_pad() finds no sensor */
	rdi->subdev.entity.pads = rdi->pads;
	spin_lock_irqsave(&t->vfe.output_lock, flags);
	for (unsigned int i = 2; i < 2 + n; i++) {
		t->buf[i].vb.vb2_buf.vb2_queue = &t->rdi_q;
		t->buf[i].vb.vb2_buf.state = VB2_BUF_STATE_ACTIVE;
		vfe_buf_add_pending(&rdi->output, &t->buf[i]);
	}
	spin_unlock_irqrestore(&t->vfe.output_lock, flags);

	return pix_start(t, rdi);
}

/*
 * PIX first, then RDI1 beside it (stock runs the phase-detect RDI next to the
 * pixel path): the RDI stops alone on its register update acknowledge,
 * without the global reset that would stop PIX; the PIX stop resets.
 */
static void pix_test_pix_then_rdi(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_line *rdi = &t->vfe.line[VFE_LINE_RDI1];
	unsigned int resets;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_TRUE(test, t->vfe.pix_active);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_TRUE(test, cpu_latency_qos_request_active(&t->vfe.pix_qos));
	KUNIT_EXPECT_LE(test, cpu_latency_qos_limit(), 30);

	KUNIT_ASSERT_EQ(test, pix_rdi_start(t, 1), 0);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 2);
	KUNIT_EXPECT_EQ(test, t->vfe.wm_output_map[VFE_LINE_RDI1], VFE_LINE_RDI1);
	KUNIT_EXPECT_NE(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_LINE_RDI1)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_LINE_RDI1)), PIX_TEST_VB2(2));

	resets = t->resets;
	schedule_delayed_work(&t->rdi_ack_work, msecs_to_jiffies(10));
	KUNIT_EXPECT_EQ(test, pix_stop(t, rdi), 0);
	KUNIT_EXPECT_EQ(test, t->resets, resets);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_LINE_RDI1)), 0);
	KUNIT_EXPECT_EQ(test, t->vfe.wm_output_map[VFE_LINE_RDI1], VFE_LINE_NONE);
	KUNIT_EXPECT_EQ(test, rdi->output.state, VFE_OUTPUT_OFF);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_TRUE(test, t->vfe.pix_active);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->resets, resets + 1);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/*
 * PIX stops while two RDIs stream: its reset stops them, too. Their queues
 * report it, nothing starts beside them, they stop without waiting for a frame
 * that cannot come, and then all is as before.
 */
static void pix_test_pix_stop_loses_rdi(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_line *rdi = &t->vfe.line[VFE_LINE_RDI1];
	unsigned int resets, allocs;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_rdi_start(t, 1), 0);
	t->vfe.stream_count++;	/* the other RDI */
	KUNIT_EXPECT_EQ(test, t->lost, 0);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->lost, BIT(VFE_LINE_RDI1));
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 2);

	allocs = t->allocs;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->allocs, allocs);
	KUNIT_EXPECT_FALSE(test, t->vfe.pix_active);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 2);

	/* no acknowledge is scheduled: vfe_rdi_disable_shared() would reset */
	resets = t->resets;
	KUNIT_EXPECT_EQ(test, pix_stop(t, rdi), 0);
	KUNIT_EXPECT_EQ(test, t->resets, resets);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EBUSY);

	t->vfe.stream_count = 0;	/* the other RDI has stopped */
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_0), ~0u);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/*
 * The write master keeps unused addresses over a stop: an RDI that stops
 * beside PIX lets it fill the two it has and gives it none of the others.
 */
static void pix_test_rdi_stop_uses_addresses(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_line *rdi = &t->vfe.line[VFE_LINE_RDI1];
	unsigned int resets;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_rdi_start(t, 3), 0);
	KUNIT_EXPECT_EQ(test, rdi->output.gen2.active_num, 2);

	resets = t->resets;
	schedule_delayed_work(&t->rdi_ack_work, msecs_to_jiffies(10));
	KUNIT_EXPECT_EQ(test, pix_stop(t, rdi), 0);
	KUNIT_EXPECT_EQ(test, t->resets, resets);
	KUNIT_EXPECT_EQ(test, t->buf[2].vb.vb2_buf.state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->buf[3].vb.vb2_buf.state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->buf[4].vb.vb2_buf.state, VB2_BUF_STATE_ACTIVE);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_LINE_RDI1)), PIX_TEST_VB2(3));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_LINE_RDI1)), 0);
	KUNIT_EXPECT_EQ(test, rdi->output.gen2.active_num, 0);
	KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&rdi->output), &t->buf[4]);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
}

/* The same beside another RDI on a VFE without PIX, as the lite one */
static void pix_test_lite_rdi_stop_uses_addresses(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_line *rdi = &t->vfe.line[VFE_LINE_RDI1];
	const struct vfe_subdev_resources *full = t->vfe.res;
	struct vfe_subdev_resources lite = *full;

	lite.has_pix = false;
	lite.is_lite = true;
	t->vfe.res = &lite;
	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_rdi_start(t, 3), 0);
	t->vfe.stream_count++;	/* the other RDI */

	schedule_delayed_work(&t->rdi_ack_work, msecs_to_jiffies(10));
	t->resets = 0;
	KUNIT_EXPECT_EQ(test, pix_stop(t, rdi), 0);
	KUNIT_EXPECT_EQ(test, t->resets, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_EQ(test, t->buf[2].vb.vb2_buf.state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->buf[3].vb.vb2_buf.state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->buf[4].vb.vb2_buf.state, VB2_BUF_STATE_ACTIVE);

	cancel_delayed_work_sync(&t->rdi_ack_work);
	t->vfe.stream_count = 0;
	t->vfe.res = full;
}

/*
 * An RDI stop beside PIX that is never acknowledged falls back to the reset.
 * That stops the other lines as well: they report it, and nothing starts until
 * they have stopped.
 */
static void pix_test_rdi_stop_unacknowledged(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_output *other = &t->vfe.line[VFE_LINE_RDI0].output;
	unsigned int resets;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_rdi_start(t, 1), 0);
	other->state = VFE_OUTPUT_ON;
	KUNIT_EXPECT_EQ(test, t->faults, 0);

	resets = t->resets;
	KUNIT_EXPECT_EQ(test, pix_stop(t, &t->vfe.line[VFE_LINE_RDI1]), 0);
	KUNIT_EXPECT_EQ(test, t->resets, resets + 1);
	KUNIT_EXPECT_EQ(test, t->vfe.wm_output_map[VFE_LINE_RDI1], VFE_LINE_NONE);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->lost, BIT(VFE_LINE_RDI0));
	KUNIT_EXPECT_EQ(test, pix_start(t, &t->vfe.line[VFE_LINE_RDI1]), -EBUSY);
	other->state = VFE_OUTPUT_OFF;

	t->ack_reset = true;
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
}

/* RDI first (stream_count as left by vfe_enable()): PIX is refused, no trace left */
static void pix_test_rdi_then_pix(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	t->vfe.stream_count = 1;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_FALSE(test, t->vfe.pix_active);
	KUNIT_EXPECT_EQ(test, t->allocs, 0);

	t->vfe.stream_count = 0;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/* A negative titan170_cpu_latency_us streams without a CPU latency request */
static void pix_test_cpu_latency_disabled(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_cpu_latency_us = -1;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_FALSE(test, cpu_latency_qos_request_active(&t->vfe.pix_qos));
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
}

/*
 * Arming: queued vb2 buffers are not programmed; both slots of both planes
 * hold staging frames when the write masters are enabled.
 */
static void pix_test_arm_driver_frames(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	KUNIT_EXPECT_EQ(test, t->allocs, VFE_PIX_STAGING_NUM + 1);
	/* every staging frame and the drop frame went to the device first */
	KUNIT_ASSERT_EQ(test, t->handoff_unpublished, VFE_PIX_STAGING_NUM + 1);
	for (unsigned int i = 0; i <= VFE_PIX_STAGING_NUM; i++)
		KUNIT_EXPECT_EQ(test, t->handoff[i], PIX_TEST_DMA(i));
	KUNIT_EXPECT_EQ(test, pix_img(t)->frame[VFE_PIX_DROP].dma,
			PIX_TEST_DMA(VFE_PIX_DROP));
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[0], 0);
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[1], 1);
	/* the last programmed slot: staging frame 1 */
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_Y)),
			PIX_TEST_DMA(1));
	pix_expect_driver_targets(test, t);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_PIX_WM_Y)), WM_CFG_LINE_MODE_EN);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_PIX_WM_C)), WM_CFG_LINE_MODE_EN);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(VFE_PIX_COMP_GRP)),
			BIT(VFE_PIX_WM_Y) | BIT(VFE_PIX_WM_C));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_STRIDE(VFE_PIX_WM_C)), PIX_TEST_BPL);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_BUFFER_HEIGHT_CFG(VFE_PIX_WM_C)),
			PIX_TEST_H / 2);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/*
 * Frames are copied in completion order into buffers in queue order; a
 * frame with no queued buffer is dropped, its sequence number is skipped,
 * and every copied frame goes back to the device before reuse.
 */
static void pix_test_copy_order_and_starvation(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_frame(t);	/* frame 0 in staging 0 -> buf 0 */
	pix_frame(t);	/* frame 1 in staging 1 -> buf 1 */
	pix_frame(t);	/* frame 2 in staging 2, no buffer: dropped */
	pix_queue(t, 2);
	pix_frame(t);	/* frame 3 in staging 0 (reused) -> buf 2 */

	KUNIT_ASSERT_EQ(test, t->nreturned, 3);
	KUNIT_EXPECT_PTR_EQ(test, t->returned[0], &t->buf[0]);
	KUNIT_EXPECT_PTR_EQ(test, t->returned[1], &t->buf[1]);
	KUNIT_EXPECT_PTR_EQ(test, t->returned[2], &t->buf[2]);
	KUNIT_EXPECT_EQ(test, t->seq[0], 0);
	KUNIT_EXPECT_EQ(test, t->seq[1], 1);
	KUNIT_EXPECT_EQ(test, t->seq[2], 3);
	KUNIT_EXPECT_EQ(test, t->state[2], VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->copied[0], PIX_TEST_DMA(0));
	KUNIT_EXPECT_EQ(test, t->copied[1], PIX_TEST_DMA(1));
	KUNIT_EXPECT_EQ(test, t->copied[2], PIX_TEST_DMA(0));
	/* four initial handoffs, then one per copied or dropped frame */
	KUNIT_EXPECT_EQ(test, t->to_device, VFE_PIX_STAGING_NUM + 1 + 4);
	pix_expect_driver_targets(test, t);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/* A bus or CAMIF error during a frame fails exactly that frame's buffer */
static void pix_test_frame_error(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	vfe_pix_error(&t->vfe, 0, STATUS_1_CAMIF_ERROR, 0);
	pix_frame(t);
	pix_frame(t);
	KUNIT_ASSERT_EQ(test, t->nreturned, 2);
	KUNIT_EXPECT_EQ(test, t->state[0], VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, t->state[1], VB2_BUF_STATE_DONE);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/*
 * While a frame is being copied it is never handed to the hardware; with
 * every staging frame busy the hardware gets the drop frame.
 */
static void pix_test_no_reuse_during_copy(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_ring *ring = pix_img(t);
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	t->block_copy = true;
	pix_sof(t);
	pix_done(t);			/* staging 0 -> copy, blocked */
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy_entered, HZ));

	for (i = 0; i < 6; i++) {
		pix_sof(t);
		pix_done(t);
		KUNIT_EXPECT_NE(test, ring->hw[0], 0);
		KUNIT_EXPECT_NE(test, ring->hw[1], 0);
		KUNIT_EXPECT_NE(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_PIX_WM_Y)),
				PIX_TEST_DMA(0));
	}
	/* staging 1 and 2 completed and wait behind the blocked copy */
	KUNIT_EXPECT_EQ(test, ring->hw[0], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, ring->hw[1], VFE_PIX_DROP);

	complete(&t->copy_release);
	flush_work(&ring->copy_work);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, ring->free, GENMASK(VFE_PIX_STAGING_NUM - 1, 0));

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
}

static void pix_test_release_copy(struct work_struct *work)
{
	struct pix_test *t = container_of(to_delayed_work(work), struct pix_test,
					  release_work);

	complete(&t->copy_release);
}

static void pix_test_release_copy2(struct work_struct *work)
{
	struct pix_test *t = container_of(to_delayed_work(work), struct pix_test,
					  release2_work);

	complete(&t->copy2_release);
}

/*
 * Stop with a copy in flight: the stop waits for it, the buffer is
 * completed before the stop returns, IRQs after STOPPING queue nothing.
 */
static void pix_test_stop_during_copy(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	t->block_copy = true;
	pix_sof(t);
	pix_done(t);
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy_entered, HZ));
	pix_sof(t);
	pix_done(t);			/* second frame ready, queued behind */

	schedule_delayed_work(&t->release_work, msecs_to_jiffies(50));
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	flush_delayed_work(&t->release_work);

	/* the copy in flight finished; the ready one was not started */
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->ncopied, 1);
	pix_snap(t, true, true, 0);	/* late IRQ */
	KUNIT_EXPECT_FALSE(test, work_pending(&pix_img(t)->copy_work));
	pix_assert_released(test, t);
	/* buf 1 never left the pending list: the caller's flush returns it */
	KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output), &t->buf[1]);
}

/*
 * Downstream start failure: the video node unwinds by stopping the VFE.
 * Ownership is released and a retry restores the IRQ masks the stop
 * reset cleared.
 */
static void pix_test_start_unwind_and_retry(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->nreturned, 0);

	writel_relaxed(MASK_0_RESET_ACK, t->vfe.base + VFE_IRQ_MASK_0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_0), ~0u);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/* Failed starts leave no allocation, count or WM ownership behind */
static void pix_test_start_failures(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct v4l2_pix_format_mplane *pix =
		&pix_line(t)->video_out.active_fmt.fmt.pix_mp;

	t->vfe.wm_output_map[VFE_PIX_WM_C] = VFE_LINE_RDI0;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
	t->vfe.wm_output_map[VFE_PIX_WM_C] = VFE_LINE_NONE;

	t->fail_alloc_at = t->allocs + 3;	/* the third frame of this start */
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -ENOMEM);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
	t->fail_alloc_at = 0;

	pix->plane_fmt[0].bytesperline = 4096;	/* user stride, size kept */
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EINVAL);

	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 0);
	KUNIT_EXPECT_FALSE(test, t->vfe.pix_active);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_PIX_WM_Y)), 0);
}

/*
 * The reset is confirmed from STATUS_0 alone, with the ISR off the line:
 * the IRQ completion plays no part.
 */
static void pix_test_reset_polled(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->resets, 1);
	KUNIT_EXPECT_FALSE(test, completion_done(&t->vfe.reset_complete));
	KUNIT_EXPECT_FALSE(test, t->ack_pending);
	KUNIT_EXPECT_FALSE(test, t->vfe.wedged);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/* The Titan170 stock reset value and 500 ms completion timeout. */
static void pix_test_reset_matches_stock(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	KUNIT_EXPECT_EQ(test, vfe_reset(&t->vfe), 0);
	KUNIT_EXPECT_EQ(test, VFE170_RESET_MASK, 0x3f9f);
	KUNIT_EXPECT_EQ(test, VFE_RESET_TIMEOUT_US, 500 * USEC_PER_MSEC);
	KUNIT_EXPECT_EQ(test, t->resets, 1);
	KUNIT_EXPECT_EQ(test, t->ack_reset, true);
}

/*
 * A stale acknowledge is drained before the reset; one that does not clear
 * fails closed without issuing a reset it could stand in for.
 */
static void pix_test_reset_stale_ack(struct kunit *test)
{
	struct pix_test *t = test->priv;

	/* stale but clearable: drained, then the fresh one is required */
	t->ack_pending = true;
	t->ack_reset = false;
	KUNIT_EXPECT_LT(test, vfe_reset(&t->vfe), 0);
	KUNIT_EXPECT_EQ(test, t->resets, 1);
	KUNIT_EXPECT_TRUE(test, t->vfe.wedged);

	/* after a missing acknowledge nothing is retried, a late one is ignored */
	t->ack_pending = true;
	t->ack_reset = true;
	KUNIT_EXPECT_EQ(test, vfe_reset(&t->vfe), -EIO);
	KUNIT_EXPECT_EQ(test, t->resets, 1);
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EIO);
	KUNIT_EXPECT_EQ(test, pix_start(t, &t->vfe.line[VFE_LINE_RDI0]), -EIO);
}

static void pix_test_reset_stuck_ack(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_stuck = true;
	t->ack_reset = true;
	KUNIT_EXPECT_EQ(test, vfe_reset(&t->vfe), -EIO);
	KUNIT_EXPECT_EQ(test, t->resets, 0);
	KUNIT_EXPECT_TRUE(test, t->vfe.wedged);
}

/*
 * A bus fault reported with a completion in the same interrupt: the real
 * ISR handles the error first, nothing is copied from then on, the queue
 * is failed once, the hardware only gets the drop frame.
 */
static void pix_test_bus_fault_fails_closed(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_ring *ring = pix_img(t);
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	pix_queue(t, 2);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_frame(t);			/* frame 0 delivered */
	KUNIT_ASSERT_EQ(test, t->nreturned, 1);
	pix_sof(t);			/* valid frame 1 token before bus fault */

	writel_relaxed(BIT(9), t->vfe.base + VFE_IRQ_STATUS_0);
	writel_relaxed(STATUS0_OVERFLOW | STATUS0_COMP_BUF_DONE(VFE_PIX_COMP_GRP),
		       t->vfe.base + VFE_BUS_IRQ_STATUS(0));
	vfe_isr(0, &t->vfe);
	writel_relaxed(0, t->vfe.base + VFE_BUS_IRQ_STATUS(0));
	flush_work(&ring->copy_work);

	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
	KUNIT_EXPECT_EQ(test, ring->nready, 0);
	for (i = 0; i < 4; i++)
		pix_frame(t);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->ncopied, 1);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, ring->hw[0], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, ring->hw[1], VFE_PIX_DROP);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/* A fault masks everything against a storm: an RDI that starts then leaves it so */
static void pix_test_rdi_start_after_fault(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_sof(t);
	writel_relaxed(0, t->vfe.base + VFE_IRQ_STATUS_0);
	writel_relaxed(STATUS0_OVERFLOW, t->vfe.base + VFE_BUS_IRQ_STATUS(0));
	vfe_isr(0, &t->vfe);
	writel_relaxed(0, t->vfe.base + VFE_BUS_IRQ_STATUS(0));
	KUNIT_ASSERT_TRUE(test, pix_st(t)->faulted);

	KUNIT_ASSERT_EQ(test, pix_rdi_start(t, 1), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_0), MASK_0_RESET_ACK);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_1), 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_IRQ_MASK(0)), 0u);

	KUNIT_EXPECT_EQ(test, pix_stop(t, &t->vfe.line[VFE_LINE_RDI1]), 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
}

/*
 * A write-master overflow in IRQ_STATUS_1 alone fails closed and is masked.
 * BIT(15) is a WM overflow outside the stock Titan170 top-error mask (bits
 * 11/12 are covered by pix_test_top_error_stops_clients). The fault path
 * masks all of IRQ_MASK_1; the overflow bit must stay masked in any case.
 */
static void pix_test_wm_overflow_masked(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_staging *st = pix_st(t);
	u32 ovf = BIT(15);

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, readl_relaxed(t->vfe.base + VFE_IRQ_MASK_1), ~0u);

	/* a valid SOF first, so only the overflow can fault */
	pix_sof(t);
	KUNIT_ASSERT_EQ(test, t->faults, 0);
	writel_relaxed(0, t->vfe.base + VFE_IRQ_STATUS_0);
	writel_relaxed(ovf, t->vfe.base + VFE_IRQ_STATUS_1);
	vfe_isr(0, &t->vfe);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_TRUE(test, st->faulted);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->vfe.base + VFE_IRQ_MASK_1) & ovf, 0u);

	/* a repeat (were it delivered) neither faults again nor unmasks */
	writel_relaxed(0, t->vfe.base + VFE_IRQ_STATUS_0);
	writel_relaxed(ovf, t->vfe.base + VFE_IRQ_STATUS_1);
	vfe_isr(0, &t->vfe);
	writel_relaxed(0, t->vfe.base + VFE_IRQ_STATUS_1);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->vfe.base + VFE_IRQ_MASK_1) & ovf, 0u);

	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);

	/* the next start restores the full mask */
	pix_queue(t, 2);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->vfe.base + VFE_IRQ_MASK_1), ~0u);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/*
 * Unconfirmed reset: no DMA frame is freed or reused, the VFE refuses to
 * stream, queued vb2 buffers (never DMA targets) remain returnable.
 */
static void pix_test_reset_unconfirmed(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_quarantine *q;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_frame(t);

	t->ack_reset = false;
	KUNIT_EXPECT_LT(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->frees, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined,
			(size_t)(VFE_PIX_STAGING_NUM + 1) * PIX_TEST_SIZE);
	/* the handles stay owned: every frame, with its device reference */
	q = pix_test_quarantine(t);
	KUNIT_ASSERT_NOT_NULL(test, q);
	KUNIT_EXPECT_PTR_EQ(test, q->dev, t->camss.dev);
	KUNIT_EXPECT_EQ(test, q->size, PIX_TEST_SIZE);
	for (unsigned int i = 0; i <= VFE_PIX_STAGING_NUM; i++) {
		KUNIT_EXPECT_NOT_NULL(test, q->frame[i].cpu);
		KUNIT_EXPECT_EQ(test, q->frame[i].dma, PIX_TEST_DMA(i));
	}
	KUNIT_EXPECT_TRUE(test, t->vfe.wedged);
	pix_assert_released(test, t);
	pix_expect_driver_targets(test, t);
	KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output), &t->buf[1]);

	t->ack_reset = true;
	writel_relaxed(0, t->vfe.base + VFE_IRQ_MASK_0);
	writel_relaxed(0, t->vfe.base + VFE_IRQ_MASK_1);
	writel_relaxed(0, t->vfe.base + VFE_BUS_IRQ_MASK(0));
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EIO);
	KUNIT_EXPECT_EQ(test, pix_rdi_start(t, 1), -EIO);
	KUNIT_EXPECT_EQ(test, t->allocs, VFE_PIX_STAGING_NUM + 1);
	KUNIT_EXPECT_EQ(test, t->vfe.stream_count, 0);
	/* no interrupt from hardware that nobody can stop */
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_0), 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_1), 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_IRQ_MASK(0)), 0u);
}

/*
 * Each delivered buffer carries its own SOF sequence and the done time;
 * the token keeps the SOF time. Each restart is a new generation counting
 * from 0.
 */
static void pix_test_token_and_generation(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int run, n;

	t->ack_reset = true;
	for (run = 0; run < 3; run++) {
		t->nreturned = 0;
		for (n = 0; n < 3; n++)
			pix_queue(t, n);
		KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
		KUNIT_EXPECT_EQ(test, pix_st(t)->generation, run + 1);

		for (n = 0; n < 3; n++) {
			pix_snap(t, true, false, 1000 + 100 * n);	/* SOF */
			pix_snap(t, false, true, 1050 + 100 * n);	/* done */
			flush_work(&pix_img(t)->copy_work);
			KUNIT_EXPECT_EQ(test, pix_img(t)->frame[n].token.timestamp,
					1000 + 100 * n);
			KUNIT_EXPECT_EQ(test, pix_img(t)->frame[n].token.generation,
					run + 1);
		}

		KUNIT_ASSERT_EQ(test, t->nreturned, 3);
		for (n = 0; n < 3; n++) {
			KUNIT_EXPECT_EQ(test, t->seq[n], n);
			KUNIT_EXPECT_EQ(test, t->ts[n], 1050 + 100 * n);
			KUNIT_EXPECT_EQ(test, t->state[n], VB2_BUF_STATE_DONE);
		}
		KUNIT_EXPECT_EQ(test, t->faults, 0);
		KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	}
}

/*
 * SOF and done in one snapshot: accepted only when the CAMIF count shows
 * exactly the next frame, so the done is the previous frame's. A count
 * still on the old frame (SOF without count) fails closed.
 */
static void pix_test_same_snapshot_counted(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_sof(t);
	pix_snap(t, true, true, 10);	/* done 0 + SOF 1, count 2 */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_ASSERT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->seq[0], 0u);
	KUNIT_EXPECT_EQ(test, t->nsyncs, 2);
	pix_done(t);			/* frame 1 retires normally */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	pix_sof(t);
	pix_snap_raw(t, true, true, 20, t->camif_count); /* SOF not counted */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* A done whose count already shows the next frame (its SOF IRQ pending). */
static void pix_test_done_after_next_count(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_sof(t);
	pix_counter_advance(t);
	pix_snap_raw(t, false, true, 10, t->camif_count);	/* done 0, count 2 */
	KUNIT_EXPECT_TRUE(test, pix_st(t)->late_end);	/* commit at SOF 1 */
	pix_snap_raw(t, true, false, 11, t->camif_count);	/* SOF 1 */
	KUNIT_EXPECT_FALSE(test, pix_st(t)->late_end);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->nsyncs, 2);
	pix_done(t);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, t->nreturned, 2);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

static void pix_test_same_snapshot_double_count_fails(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_sof(t);
	pix_counter_advance(t);		/* a whole frame lost in between */
	pix_snap(t, true, true, 10);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->nreturned, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Every SOF is a FRAME_SYNC with its sequence, with or without a buffer */
static void pix_test_frame_sync_events(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	for (i = 0; i < 4; i++)
		pix_frame(t);
	KUNIT_ASSERT_EQ(test, t->nsyncs, 4);
	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, t->syncs[i], i);
	/* one buffer: frame 0 delivered, 1..3 dropped but sequenced */
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* A completion with no started frame: fail closed */
static void pix_test_done_without_sof(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_done(t);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
	pix_frame(t);
	KUNIT_EXPECT_EQ(test, t->nreturned, 0);
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[1], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/*
 * The next frame starts while the previous one is unretired: its done is
 * late, lost, or will arrive merged with a later one. Fail closed at that
 * SOF, before the slot in doubt can be read; a done arriving afterwards
 * delivers nothing.
 */
static void pix_test_unretired_at_sof_fails_closed(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	for (i = 0; i < 3; i++)
		pix_queue(t, i);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_frame(t);			/* frame 0 delivered */
	pix_sof(t);			/* frame 1 */
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	pix_sof(t);			/* frame 2, frame 1 not done */
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	pix_done(t);			/* late, or frames 1+2 merged */
	pix_frame(t);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->seq[0], 0);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* A lost SOF shows as a completion without a token: fail closed */
static void pix_test_missed_sof(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_frame(t);		/* frame 0 delivered */
	pix_counter_advance(t);	/* frame 1 starts, its SOF IRQ is lost */
	pix_done(t);		/* frame 1 completes, its SOF was never seen */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_ASSERT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->seq[0], 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/*
 * B/C accepted this paired loss. Hardware count changes without a SOF IRQ:
 * the later done must not queue a copy under the old token. This is a
 * synthetic register/IRQ schedule, not physical IRQ-loss or DMA evidence.
 */
static void pix_test_lost_done_and_sof_fails_closed(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	for (i = 0; i < 3; i++)
		pix_queue(t, i);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);

	pix_sof(t);			/* frame 0; its done is lost */
	pix_counter_advance(t);		/* frame 1's SOF IRQ is lost */
	pix_done(t);			/* frame 1 done, old token: held */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->ncopied, 0);
	KUNIT_EXPECT_EQ(test, pix_img(t)->nheld, 1);
	pix_frame(t);			/* frame 2's SOF shows the loss */
	KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
	KUNIT_EXPECT_EQ(test, pix_img(t)->nready, 0);
	flush_work(&pix_img(t)->copy_work);

	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->nreturned, 0);
	KUNIT_EXPECT_EQ(test, t->ncopied, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* An unexpected first count is never accepted as a new seed, even at 0. */
static void pix_test_counter_first_phase(struct kunit *test)
{
	struct pix_test *t = test->priv;
	const u8 bad[] = { 0, 2, 255 };
	unsigned int i;

	t->ack_reset = true;
	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		pix_queue(t, 0);
		KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
		pix_snap_raw(t, true, false, 0, bad[i]);
		pix_snap_raw(t, false, true, 0, bad[i]);
		flush_work(&pix_img(t)->copy_work);
		KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
		KUNIT_EXPECT_EQ(test, t->faults, i + 1);
		KUNIT_EXPECT_EQ(test, t->ncopied, 0);
		KUNIT_EXPECT_EQ(test, t->nreturned, 0);
		KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
		/* Model the caller returning the still-pending CPU buffer. */
		KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output),
				    &t->buf[0]);
	}
}

/* Reset to zero, a stuck previous count, or a jump at SOF: no next copy. */
static void pix_test_counter_sof_faults(struct kunit *test)
{
	struct pix_test *t = test->priv;
	const u8 bad[] = { 0, 1, 3 };
	unsigned int i;

	t->ack_reset = true;
	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		pix_queue(t, 0);
		pix_queue(t, 1);
		KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
		pix_frame(t);	/* frame 0/count 1 delivered */
		pix_snap_raw(t, true, false, 0, bad[i]); /* expected 2 */
		pix_snap_raw(t, false, true, 0, 2); /* cannot repair SOF fault */
		flush_work(&pix_img(t)->copy_work);
		KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
		KUNIT_EXPECT_EQ(test, t->faults, i + 1);
		KUNIT_EXPECT_EQ(test, t->ncopied, i + 1);
		KUNIT_EXPECT_EQ(test, t->nreturned, i + 1);
		KUNIT_EXPECT_EQ(test, pix_img(t)->nready, 0);
		KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
		KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output),
				    &t->buf[1]);
	}
}

/* Valid SOF/token, but reset/stuck/jump at DONE: reject before copy queue.
 * One count ahead (3) is the pending next SOF, see done_after_next_count.
 */
static void pix_test_counter_done_faults(struct kunit *test)
{
	struct pix_test *t = test->priv;
	const u8 bad[] = { 0, 1, 4 };
	unsigned int i;

	t->ack_reset = true;
	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		pix_queue(t, 0);
		pix_queue(t, 1);
		KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
		pix_frame(t);
		pix_sof(t);	/* frame 1/count 2: token valid */
		pix_snap_raw(t, false, true, 0, bad[i]);
		flush_work(&pix_img(t)->copy_work);
		KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
		KUNIT_EXPECT_EQ(test, t->faults, i + 1);
		KUNIT_EXPECT_EQ(test, t->ncopied, i + 1);
		KUNIT_EXPECT_EQ(test, t->nreturned, i + 1);
		KUNIT_EXPECT_EQ(test, pix_img(t)->nready, 0);
		KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
		KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output),
				    &t->buf[1]);
	}
}

/* Two fake 255->1 transitions; deliveries on both sides retain their IDs. */
static void pix_test_counter_wrap(struct kunit *test)
{
	struct pix_test *t = test->priv;
	const u32 delivered[] = { 254, 255, 509, 510 };
	unsigned int i, n = 0;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	for (i = 0; i < 512; i++) {
		if (n < ARRAY_SIZE(delivered) && i == delivered[n])
			pix_queue(t, n++);
		pix_frame(t);
		if (i == 254 || i == 509)
			KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DIAG_SENSOR_FRM_CNT_STATUS),
					255);
		if (i == 255 || i == 510)
			KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DIAG_SENSOR_FRM_CNT_STATUS),
					1);
	}
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_ASSERT_EQ(test, t->nreturned, ARRAY_SIZE(delivered));
	for (i = 0; i < ARRAY_SIZE(delivered); i++)
		KUNIT_EXPECT_EQ(test, t->seq[i], delivered[i]);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* A new generation must start at 1, including after a rejected restart. */
static void pix_test_counter_restart(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_frame(t);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);

	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_snap_raw(t, true, false, 0, 2); /* stale phase, no reseeding */
	pix_snap_raw(t, false, true, 0, 2);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output), &t->buf[1]);

	pix_queue(t, 2);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_frame(t);
	KUNIT_EXPECT_EQ(test, pix_st(t)->generation, 3);
	KUNIT_EXPECT_FALSE(test, pix_st(t)->faulted);
	KUNIT_ASSERT_EQ(test, t->nreturned, 2);
	KUNIT_EXPECT_EQ(test, t->seq[1], 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DIAG_SENSOR_FRM_CNT_STATUS), 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Upper RDI bytes are retained raw, but are not the CAMIF counter. */
static void pix_test_counter_upper_bytes(struct kunit *test)
{
	struct pix_test *t = test->priv;
	u32 raw = 0xa53ce701;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_snap_raw(t, true, false, 0, raw);
	pix_snap_raw(t, false, true, 0, raw);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DIAG_SENSOR_FRM_CNT_STATUS), raw);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Counter enforcement is independent of the diagnostic trace predicates. */
static void pix_test_counter_trace_off(struct kunit *test)
{
	struct pix_test *t = test->priv;

	KUNIT_ASSERT_FALSE(test, trace_camss_pix_sof_enabled());
	KUNIT_ASSERT_FALSE(test, trace_camss_pix_done_enabled());
	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_sof(t);
	pix_snap_raw(t, false, true, 0, 3);	/* two frames ahead */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->ncopied, 0);
	KUNIT_EXPECT_EQ(test, t->nreturned, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Pair loss across 255->1 must not be mistaken for the previous count 255. */
static void pix_test_lost_done_and_sof_at_wrap(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	for (i = 0; i < 254; i++)
		pix_frame(t);
	pix_queue(t, 0);
	pix_sof(t);		/* frame 254/count 255, DONE lost */
	pix_counter_advance(t);	/* frame 255/count 1, SOF lost */
	pix_done(t);		/* held: looks like the pending next SOF */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, pix_img(t)->nheld, 1);
	pix_sof(t);		/* frame 256/count 2 exposes the loss */
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->ncopied, 0);
	KUNIT_EXPECT_EQ(test, t->nreturned, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Explicit limit: losing a full 255-frame cycle can still alias a token. */
static void pix_test_counter_255_frame_alias(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_sof(t);		/* frame 0/count 1, DONE lost */
	for (i = 0; i < 255; i++)
		pix_counter_advance(t); /* no intervening IRQs in this model */
	pix_done(t);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->camif_count, 1);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->seq[0], 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Fake MMIO proves wiring/preservation only, never counter progression. */
static void pix_test_diag_counter_observation(struct kunit *test)
{
	struct pix_test *t = test->priv;
	/* SENSOR_SEL=RDI1 (2), RDI0/1/2 counters enabled; bits 0/4 clear. */
	u32 cfg = (2u << 1) | BIT(5) | BIT(6) | BIT(7);
	u32 status = 0xa53ce781;

	t->ack_reset = true;
	writel_relaxed(cfg, t->vfe.base + VFE_DIAG_CFG);
	writel_relaxed(status, t->vfe.base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DIAG_CFG),
			cfg | DIAG_CFG_DIAG_EN | DIAG_CFG_CAMIF_FRM_CNT_EN);
	KUNIT_EXPECT_EQ(test, vfe_pix_diag_frame_count(&t->vfe), status);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DIAG_SENSOR_FRM_CNT_STATUS), status);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* Test-only stats-style consumer: no metadata node, engine or IRQ is enabled. */
static int pix_ring2_start(struct pix_test *t)
{
	struct vfe_pix_frame frame[VFE_PIX_STAGING_NUM + 1] = {};
	struct vfe_pix_ring *ring = pix_ring2(t);
	unsigned long flags;
	int ret;

	ret = vfe_pix_ring_alloc(&t->vfe, frame, PIX_TEST_RING2_SIZE);
	if (ret)
		return ret;

	spin_lock_irqsave(&t->vfe.output_lock, flags);
	vfe_pix_ring_start(&t->vfe, ring, &pix_test_ring2_ops, &t->bufs2,
			   frame, PIX_TEST_RING2_SIZE);
	ring->copy_work.func = pix_test_copy_work;
	spin_unlock_irqrestore(&t->vfe.output_lock, flags);
	return 0;
}

static void pix_queue2(struct pix_test *t, unsigned int i)
{
	unsigned long flags;

	spin_lock_irqsave(&t->vfe.output_lock, flags);
	list_add_tail(&t->buf2[i].queue, &t->bufs2);
	spin_unlock_irqrestore(&t->vfe.output_lock, flags);
}

/*
 * Synthetic validated completion supplied by a second consumer, independent
 * of image DONE. This does not model BHIST's token/IRQ association.
 */
static void pix_ring2_done(struct pix_test *t, const struct vfe_pix_token *tok, u64 ts)
{
	unsigned long flags;

	spin_lock_irqsave(&t->vfe.output_lock, flags);
	vfe_pix_ring_retire(pix_ring2(t), tok, ts, false);
	vfe_pix_ring_advance(&t->vfe, pix_ring2(t));
	spin_unlock_irqrestore(&t->vfe.output_lock, flags);
}

static void pix_two_frame(struct pix_test *t, u64 ts)
{
	pix_snap(t, true, false, ts);
	pix_ring2_done(t, &pix_st(t)->tok, ts + 20);
	pix_snap(t, false, true, ts + 10);
	flush_work(&pix_img(t)->copy_work);
	flush_work(&pix_ring2(t)->copy_work);
}

static void pix_expect_return(struct kunit *test, struct pix_test *t,
			      struct camss_buffer *buf, u32 seq, u64 ts,
			      enum vb2_buffer_state state)
{
	unsigned int i, matches = 0;

	for (i = 0; i < min(t->nreturned, (unsigned int)ARRAY_SIZE(t->returned)); i++) {
		if (t->returned[i] != buf)
			continue;
		matches++;
		KUNIT_EXPECT_EQ(test, t->seq[i], seq);
		KUNIT_EXPECT_EQ(test, t->ts[i], ts);
		KUNIT_EXPECT_EQ(test, t->state[i], state);
	}
	KUNIT_EXPECT_EQ(test, matches, 1);
}

/* Each consumer has its own FIFO, vb2 starvation and completion timestamp. */
static void pix_test_two_ring_consumers(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	KUNIT_EXPECT_EQ(test, t->addr2, PIX_TEST_RING2_DMA(1));
	KUNIT_EXPECT_EQ(test, t->naddr2, 2);

	pix_two_frame(t, 100); /* stats has no buffer; only its frame is recycled */
	KUNIT_EXPECT_EQ(test, t->ncopied2, 0);
	KUNIT_EXPECT_EQ(test, t->cpu_handoff[VFE_PIX_STAGING_NUM + 1], 0);
	KUNIT_EXPECT_EQ(test, t->device_handoff[VFE_PIX_STAGING_NUM + 1], 2);
	KUNIT_EXPECT_EQ(test, pix_img(t)->frame[0].token.timestamp, 100);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->frame[0].token.timestamp, 100);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->frame[0].token.generation,
			pix_st(t)->generation);

	pix_queue2(t, 0);
	pix_queue2(t, 1);
	pix_two_frame(t, 200);
	pix_two_frame(t, 300); /* image starved while stats continues */
	pix_queue(t, 2);
	pix_queue2(t, 2);
	pix_two_frame(t, 400);

	KUNIT_ASSERT_EQ(test, t->nreturned, 6);
	pix_expect_return(test, t, &t->buf[0], 0, 110, VB2_BUF_STATE_DONE);
	pix_expect_return(test, t, &t->buf[1], 1, 210, VB2_BUF_STATE_DONE);
	pix_expect_return(test, t, &t->buf[2], 3, 410, VB2_BUF_STATE_DONE);
	pix_expect_return(test, t, &t->buf2[0], 1, 220, VB2_BUF_STATE_DONE);
	pix_expect_return(test, t, &t->buf2[1], 2, 320, VB2_BUF_STATE_DONE);
	pix_expect_return(test, t, &t->buf2[2], 3, 420, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->copied2[0], PIX_TEST_RING2_DMA(1));
	KUNIT_EXPECT_EQ(test, t->copied2[1], PIX_TEST_RING2_DMA(2));
	KUNIT_EXPECT_EQ(test, t->copied2[2], PIX_TEST_RING2_DMA(0));
	KUNIT_EXPECT_EQ(test, t->bad_handoff, 0);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->resets, 1);
	KUNIT_EXPECT_EQ(test, t->stops2, 1);
	KUNIT_EXPECT_EQ(test, t->frees, 2 * (VFE_PIX_STAGING_NUM + 1));
	pix_assert_released(test, t);
}

/* A blocked stats copy drains only its own free slots; image keeps moving. */
static void pix_test_two_ring_stats_copy_stalls(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_ring *ring = pix_ring2(t);
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue2(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	t->block_copy2 = true;
	pix_sof(t);
	pix_ring2_done(t, &pix_st(t)->tok, 1);
	pix_done(t);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy2_entered, HZ));

	for (i = 0; i < 6; i++) {
		pix_queue(t, 0);
		pix_sof(t);
		pix_ring2_done(t, &pix_st(t)->tok, 2 + i);
		pix_done(t);
		flush_work(&pix_img(t)->copy_work);
		KUNIT_EXPECT_NE(test, ring->hw[0], 0);
		KUNIT_EXPECT_NE(test, ring->hw[1], 0);
		KUNIT_EXPECT_NE(test, t->addr2, PIX_TEST_RING2_DMA(0));
		KUNIT_EXPECT_EQ(test, t->ncopied, i + 2);
	}
	KUNIT_EXPECT_EQ(test, ring->hw[0], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, ring->hw[1], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, ring->nready, 2);
	KUNIT_EXPECT_EQ(test, ring->free, 0);
	/* Still CPU owned: no post-copy device handoff has happened. */
	KUNIT_EXPECT_TRUE(test, t->cpu_owned[VFE_PIX_STAGING_NUM + 1]);
	KUNIT_EXPECT_EQ(test, t->device_handoff[VFE_PIX_STAGING_NUM + 1], 1);

	complete(&t->copy2_release);
	flush_work(&ring->copy_work);
	KUNIT_EXPECT_EQ(test, t->ncopied2, 1);
	KUNIT_EXPECT_EQ(test, ring->free, GENMASK(VFE_PIX_STAGING_NUM - 1, 0));
	KUNIT_EXPECT_FALSE(test, t->cpu_owned[VFE_PIX_STAGING_NUM + 1]);
	pix_queue2(t, 1);
	/* Two in-flight drop slots must pass before a normal frame returns. */
	for (i = 0; i < 3; i++)
		pix_two_frame(t, 100 + i);
	pix_expect_return(test, t, &t->buf2[1], 9, 122, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->bad_handoff, 0);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->early_free, 0);
	pix_assert_released(test, t);
}

/* A blocked image copy must not stop the stats-style consumer either. */
static void pix_test_two_ring_image_copy_stalls(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue2(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	t->block_copy = true;
	pix_sof(t);
	pix_ring2_done(t, &pix_st(t)->tok, 1);
	pix_done(t);
	flush_work(&pix_ring2(t)->copy_work);
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy_entered, HZ));
	for (i = 0; i < 6; i++) {
		pix_queue2(t, 0);
		pix_sof(t);
		pix_ring2_done(t, &pix_st(t)->tok, 2 + i);
		pix_done(t);
		flush_work(&pix_ring2(t)->copy_work);
		KUNIT_EXPECT_NE(test, pix_img(t)->hw[0], 0);
		KUNIT_EXPECT_NE(test, pix_img(t)->hw[1], 0);
		KUNIT_EXPECT_EQ(test, t->ncopied2, i + 2);
		pix_expect_driver_targets(test, t);
	}
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[0], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[1], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, t->device_handoff[0], 1);
	complete(&t->copy_release);
	flush_work(&pix_img(t)->copy_work);
	KUNIT_EXPECT_EQ(test, t->ncopied, 1);
	KUNIT_EXPECT_EQ(test, pix_img(t)->free, GENMASK(VFE_PIX_STAGING_NUM - 1, 0));
	KUNIT_EXPECT_EQ(test, t->bad_handoff, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	pix_assert_released(test, t);
}

/* Both copies must finish before either ring is freed or quarantined. */
static void pix_two_ring_stop_copy(struct kunit *test, bool reset_ack)
{
	struct pix_test *t = test->priv;
	unsigned int naddr2;
	int ret;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	pix_queue2(t, 0);
	pix_queue2(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	t->block_copy = true;
	t->block_copy2 = true;
	pix_sof(t);
	pix_ring2_done(t, &pix_st(t)->tok, 20);
	pix_done(t);
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy_entered, HZ));
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy2_entered, HZ));
	pix_sof(t);
	pix_ring2_done(t, &pix_st(t)->tok, 30);
	pix_done(t); /* one more ready in each ring, no copy may start at stop */

	t->ack_reset = reset_ack;
	schedule_delayed_work(&t->release_work, msecs_to_jiffies(50));
	schedule_delayed_work(&t->release2_work, msecs_to_jiffies(100));
	ret = pix_stop(t, pix_line(t));
	if (reset_ack)
		KUNIT_EXPECT_EQ(test, ret, 0);
	else
		KUNIT_EXPECT_LT(test, ret, 0);
	flush_delayed_work(&t->release_work);
	flush_delayed_work(&t->release2_work);
	KUNIT_EXPECT_EQ(test, t->nreturned, 2);
	KUNIT_EXPECT_EQ(test, t->ncopied, 1);
	KUNIT_EXPECT_EQ(test, t->ncopied2, 1);
	KUNIT_EXPECT_EQ(test, t->early_free, 0);
	KUNIT_EXPECT_EQ(test, t->early_reset, 0);
	KUNIT_EXPECT_EQ(test, t->bad_handoff, 0);
	KUNIT_EXPECT_EQ(test, t->stops2, 1);
	KUNIT_EXPECT_EQ(test, t->resets, 1);
	KUNIT_EXPECT_EQ(test, t->frees, reset_ack ? t->allocs : 0);
	KUNIT_EXPECT_EQ(test, pix_img(t)->nready, 0);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->nready, 0);
	KUNIT_EXPECT_PTR_EQ(test, vfe_buf_get_pending(&pix_line(t)->output), &t->buf[1]);
	KUNIT_EXPECT_PTR_EQ(test, list_first_entry(&t->bufs2, struct camss_buffer, queue),
			    &t->buf2[1]);
	naddr2 = t->naddr2;
	pix_snap(t, true, true, 0); /* late image IRQ cannot schedule either worker */
	KUNIT_EXPECT_EQ(test, t->naddr2, naddr2);
	KUNIT_EXPECT_FALSE(test, work_pending(&pix_img(t)->copy_work));
	KUNIT_EXPECT_FALSE(test, work_pending(&pix_ring2(t)->copy_work));
	pix_assert_released(test, t);
}

static void pix_test_two_ring_stop_during_copy(struct kunit *test)
{
	pix_two_ring_stop_copy(test, true);
}

static void pix_test_two_ring_failed_reset_during_copy(struct kunit *test)
{
	pix_two_ring_stop_copy(test, false);
}

/* Inspect every retained handle, rather than accepting the byte count alone. */
static void pix_test_two_ring_reset_unconfirmed(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_quarantine *q;
	unsigned int entries = 0;
	unsigned long retained = 0;

	t->ack_reset = false;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	KUNIT_EXPECT_LT(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->frees, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined,
			(size_t)(VFE_PIX_STAGING_NUM + 1) * (PIX_TEST_SIZE + PIX_TEST_RING2_SIZE));
	mutex_lock(&vfe_pix_quarantine_lock);
	list_for_each_entry(q, &vfe_pix_quarantine_list, list) {
		if (q->dev != t->camss.dev)
			continue;
		entries++;
		for (unsigned int i = 0; i <= VFE_PIX_STAGING_NUM; i++) {
			unsigned int idx = (q->frame[i].dma - PIX_TEST_DMA(0)) / 0x01000000u;

			KUNIT_EXPECT_NOT_NULL(test, q->frame[i].cpu);
			if (idx < 2 * (VFE_PIX_STAGING_NUM + 1)) {
				KUNIT_EXPECT_FALSE(test, test_bit(idx, &retained));
				set_bit(idx, &retained);
				KUNIT_EXPECT_EQ(test, q->size, t->dma_size[idx]);
			} else {
				KUNIT_FAIL(test, "unrecognized retained DMA target");
			}
		}
	}
	mutex_unlock(&vfe_pix_quarantine_lock);
	KUNIT_EXPECT_EQ(test, entries, 2);
	KUNIT_EXPECT_EQ(test, retained, GENMASK(2 * (VFE_PIX_STAGING_NUM + 1) - 1, 0));
	KUNIT_EXPECT_TRUE(test, t->vfe.wedged);
	pix_assert_released(test, t);
	t->ack_reset = true;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EIO);
	KUNIT_EXPECT_EQ(test, pix_start(t, &t->vfe.line[VFE_LINE_RDI0]), -EIO);
	KUNIT_EXPECT_EQ(test, t->allocs, 2 * (VFE_PIX_STAGING_NUM + 1));
}

/* Shared CAMIF errors fail each ring's frame, then both recover next frame. */
static void pix_test_two_ring_frame_error(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	pix_queue2(t, 0);
	pix_queue2(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	vfe_pix_error(&t->vfe, 0, STATUS_1_CAMIF_ERROR, 0);
	pix_two_frame(t, 100);
	pix_two_frame(t, 200);
	pix_expect_return(test, t, &t->buf[0], 0, 110, VB2_BUF_STATE_ERROR);
	pix_expect_return(test, t, &t->buf2[0], 0, 120, VB2_BUF_STATE_ERROR);
	pix_expect_return(test, t, &t->buf[1], 1, 210, VB2_BUF_STATE_DONE);
	pix_expect_return(test, t, &t->buf2[1], 1, 220, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

/* A common bus fault discards both ready FIFOs and forbids new delivery. */
static void pix_test_two_ring_fault_fails_closed(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;

	t->ack_reset = true;
	pix_queue(t, 0);
	pix_queue(t, 1);
	pix_queue2(t, 0);
	pix_queue2(t, 1);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_ASSERT_EQ(test, pix_ring2_start(t), 0);
	t->block_copy = true;
	t->block_copy2 = true;
	pix_sof(t);
	pix_ring2_done(t, &pix_st(t)->tok, 1);
	pix_done(t);
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy_entered, HZ));
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->copy2_entered, HZ));
	pix_sof(t);
	pix_ring2_done(t, &pix_st(t)->tok, 2);
	pix_done(t);
	KUNIT_EXPECT_EQ(test, pix_img(t)->nready, 1);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->nready, 1);
	t->vfe.line[VFE_LINE_RDI0].output.state = VFE_OUTPUT_ON;
	vfe_pix_error(&t->vfe, 0, 0, STATUS0_OVERFLOW);
	/* it stops all write masters, an RDI beside PIX reports it as well */
	KUNIT_EXPECT_EQ(test, t->lost, BIT(VFE_LINE_RDI0));
	t->vfe.line[VFE_LINE_RDI0].output.state = VFE_OUTPUT_OFF;
	KUNIT_EXPECT_EQ(test, pix_img(t)->nready, 0);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->nready, 0);
	complete(&t->copy_release);
	complete(&t->copy2_release);
	flush_work(&pix_img(t)->copy_work);
	flush_work(&pix_ring2(t)->copy_work);
	/* Already selected, validated copies may finish, as they can in D. */
	KUNIT_EXPECT_EQ(test, t->nreturned, 2);
	for (i = 0; i < 4; i++)
		pix_two_frame(t, 100 + i);
	KUNIT_EXPECT_EQ(test, t->nreturned, 2);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[0], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, pix_img(t)->hw[1], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->hw[0], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->hw[1], VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, t->bad_handoff, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

/* Failure to allocate a second ring cannot disturb the running image ring. */
static void pix_test_two_ring_alloc_unwind(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	pix_queue(t, 0);
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	t->fail_alloc_at = t->allocs + 3;
	KUNIT_EXPECT_EQ(test, pix_ring2_start(t), -ENOMEM);
	KUNIT_EXPECT_EQ(test, t->allocs, VFE_PIX_STAGING_NUM + 1 + 2);
	KUNIT_EXPECT_EQ(test, t->frees, 2);
	KUNIT_EXPECT_NULL(test, pix_ring2(t)->ops);
	KUNIT_EXPECT_EQ(test, t->naddr2, 0);
	pix_frame(t);
	KUNIT_EXPECT_EQ(test, t->nreturned, 1);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->stops2, 0);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
	pix_assert_released(test, t);
}

/* Exercise the real BHIST engine's pending-bit protocol in both IRQ orders. */
static void pix_test_bhist_order(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int order;

	t->ack_reset = true;
	vfe170_bhist = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_ring2(t)->copy_work.func = pix_test_copy_work;
	KUNIT_EXPECT_EQ(test, t->allocs, 8);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_STATS_WM)), 3);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(VFE_STATS_WM)),
			PIX_TEST_DMA(5));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_COUNT), 999u | 563u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(1)),
			vfe170_awbbg ? BIT(15) | BIT(16) : BIT(16));
	for (order = 0; order < 3; order++) {
		pix_queue(t, order);
		pix_snap(t, true, false, 100 + order * 10);
		vfe_pix_frame_irq(&t->vfe, false, order != 0, order != 1, false,
				  101 + order * 10);
		if (order < 2) {
			KUNIT_EXPECT_TRUE(test, pix_st(t)->tok.valid);
			vfe_pix_frame_irq(&t->vfe, false, order == 0, order == 1, false,
					  102 + order * 10);
		}
		flush_work(&pix_img(t)->copy_work);
		flush_work(&pix_ring2(t)->copy_work);
		KUNIT_EXPECT_FALSE(test, pix_st(t)->tok.valid);
		KUNIT_EXPECT_EQ(test, pix_st(t)->pending_rings, 0);
	}
	KUNIT_EXPECT_EQ(test, t->nreturned, 3);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, t->frees, 8);
	KUNIT_EXPECT_EQ(test, t->bad_handoff, 0);
}

/* The area moves with the update that names it and stays for the others. */
static void pix_test_bhist_area(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	struct vfe_params_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	static const u16 area[4] = { 1008, 756, 2016, 1512 };

	KUNIT_ASSERT_NOT_NULL(test, config);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	t->ack_reset = true;
	vfe170_bhist = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, line), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_OFFSET), 0);

	line->output.pix.sof_sequence = 1;
	writel(1, t->vfe.base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	vfe_params_defaults(config);
	config->mask = VFE_PARAMS_BHIST;
	memcpy(config->bhist, area, sizeof(area));
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_OFFSET), 1008u | 756u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_COUNT), 1007u | 755u << 16);
	config->mask = VFE_PARAMS_WB;
	config->bhist[0] = 0;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_OFFSET), 1008u | 756u << 16);
	KUNIT_EXPECT_EQ(test, pix_stop(t, line), 0);

	/* The next stream starts with the whole frame, or with its own area. */
	KUNIT_ASSERT_EQ(test, pix_start(t, line), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_OFFSET), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_COUNT), 999u | 563u << 16);
	KUNIT_EXPECT_EQ(test, pix_stop(t, line), 0);

	vfe_params_defaults(&buf->config);
	buf->config.mask = VFE_PARAMS_BHIST;
	memcpy(buf->config.bhist, (u16[]){ 500, 282, 1000, 564 }, sizeof(buf->config.bhist));
	INIT_LIST_HEAD(&line->params.pending);
	INIT_LIST_HEAD(&line->params.applied);
	list_add_tail(&buf->list, &line->params.pending);
	line->params.registered = true;
	line->params.streaming = true;
	KUNIT_EXPECT_EQ(test, pix_start(t, line), 0);
	line->params.registered = false;
	line->params.streaming = false;
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_OFFSET), 500u | 282u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BHIST_COUNT), 499u | 281u << 16);
	KUNIT_EXPECT_EQ(test, pix_stop(t, line), 0);
}

static void pix_test_bhist_missing_done(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_bhist = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_snap(t, true, false, 100);
	pix_snap(t, false, true, 101);
	pix_snap(t, true, false, 102);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
}

static void pix_test_bhist_duplicate_done(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_bhist = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	pix_ring2(t)->copy_work.func = pix_test_copy_work;
	pix_snap(t, true, false, 100);
	vfe_pix_frame_irq(&t->vfe, false, false, true, false, 101);
	flush_work(&pix_ring2(t)->copy_work);
	vfe_pix_frame_irq(&t->vfe, false, false, true, false, 102);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
}

static void pix_test_bhist_alloc_unwind(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_bhist = true;
	t->fail_alloc_at = 7;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -ENOMEM);
	KUNIT_EXPECT_EQ(test, t->allocs, 6);
	KUNIT_EXPECT_EQ(test, t->frees, 6);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_STATS_WM)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_PIX_WM_Y)), 0);
}

static void pix_test_bhist_quarantine(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_bhist = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	t->ack_reset = false;
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->frees, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined,
			(size_t)4 * (PIX_TEST_SIZE + VFE_STATS_DMA_SIZE));
}

static void *bhist_test_vaddr(struct vb2_buffer *vb, void *priv)
{
	return priv;
}

static void pix_test_bhist_serialization(struct kunit *test)
{
	static const struct vb2_mem_ops memops = { .vaddr = bhist_test_vaddr };
	struct vb2_queue queue = { .mem_ops = &memops };
	struct camss_buffer buf = {};
	struct vfe_pix_frame frame = {};
	struct vfe_bhist_buffer *dst;
	__le32 *src;
	unsigned int i;

	dst = kunit_kmalloc(test, sizeof(*dst), GFP_KERNEL);
	src = kunit_kmalloc(test, VFE_STATS_DMA_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, src);
	memset(dst, 0xa5, sizeof(*dst));
	for (i = 0; i < VFE_STATS_BINS; i++)
		src[i] = cpu_to_le32(0xfedc0000u + i);
	frame.cpu = src;
	buf.vb.vb2_buf.vb2_queue = &queue;
	buf.vb.vb2_buf.num_planes = 1;
	buf.vb.vb2_buf.planes[0].mem_priv = dst;
	buf.vb.vb2_buf.planes[0].length = sizeof(*dst);
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, NULL, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, sizeof(*dst), (size_t)4112);
	KUNIT_EXPECT_EQ(test, dst->version, 1);
	KUNIT_EXPECT_EQ(test, dst->data_size, 4104);
	KUNIT_EXPECT_EQ(test, dst->header.size, 4104);
	KUNIT_EXPECT_EQ(test, dst->header.flags, 0);
	KUNIT_EXPECT_EQ(test, dst->header.type, 1);
	KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(&buf.vb.vb2_buf, 0), 4112);
	for (i = 0; i < VFE_STATS_BINS; i++)
		KUNIT_EXPECT_EQ(test, dst->bins[i], 0xfedc0000u + i);
	buf.vb.vb2_buf.planes[0].length--;
	KUNIT_EXPECT_EQ(test, vfe_bhist_copy(NULL, NULL, &frame, &buf), -EINVAL);
}

static void pix_test_bg_registers_and_lifetime(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_awbbg = true;
	vfe170_bhist = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->size, (size_t)151552);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(1)), BIT(15) | BIT(16));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN), BIT(3) | BIT(4));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(15)), 3);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(15)), PIX_TEST_DMA(5) + 4096);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_FRAME_INC(15)), 147456);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbc8), 40u | 36u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbcc), 63u | 47u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbd0), 29u | 21u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbd4), 0x3eff3effu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbd8), 0x3eff3effu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbdc), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xc14), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xcb0), 0xffff01);
	t->ack_reset = false;
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(15)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(16)), 0);
	KUNIT_EXPECT_EQ(test, t->frees, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined, (size_t)4 * (PIX_TEST_SIZE + 151552));
}

/* The default with the BG statistics: 32x24 cells from the corner, as stock. */
static void pix_test_bg_tintless(struct kunit *test)
{
	struct pix_test *t = test->priv;

	t->ack_reset = true;
	vfe170_awbbg = true;
	vfe170_bhist = true;
	vfe170_tlbg = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->size, (size_t)151552 + 18432);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(1)), BIT(13) | BIT(15) | BIT(16));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN), BIT(3) | BIT(4) | BIT(8));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(13)), PIX_TEST_DMA(5) + 151552);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbac), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbb0), 31u | 23u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbb4), (round_down(PIX_TEST_W / 32, 2) - 1) |
						 (round_down(PIX_TEST_H / 24, 2) - 1) << 16);
	/* The AWB grid stays centred. */
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbc8), 40u | 36u << 16);
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), 0);
}

static void pix_test_bg_mode_gate(struct kunit *test)
{
	struct pix_test *t = test->priv;

	vfe170_awbbg = true;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->allocs, 0);
	vfe170_bhist = true;
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].width = 112;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->allocs, 0);
}

/* Main-sensor modes must program an in-bounds ROI without changing phase. */
static void pix_test_bg_pixel_geometry(struct kunit *test)
{
	static const struct {
		u32 width, height, cell, left, top;
	} modes[] = {
		{ 2016, 1512, 30, 48, 36 },
		{ 4032, 3024, 62, 32, 24 },
	};
	struct vfe_bg_geometry bg;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		KUNIT_ASSERT_EQ(test, vfe_bg_geometry(&bg, modes[i].width,
						    modes[i].height), 0);
		KUNIT_EXPECT_EQ(test, bg.region_width, modes[i].cell);
		KUNIT_EXPECT_EQ(test, bg.region_height, modes[i].cell);
		KUNIT_EXPECT_EQ(test, bg.left, modes[i].left);
		KUNIT_EXPECT_EQ(test, bg.top, modes[i].top);
		KUNIT_EXPECT_LE(test, bg.left + VFE_BG_COLS * bg.region_width,
				modes[i].width);
		KUNIT_EXPECT_LE(test, bg.top + VFE_BG_ROWS * bg.region_height,
				modes[i].height);
	}
	KUNIT_EXPECT_EQ(test, vfe_bg_geometry(&bg, 112, 1512), -EINVAL);
	KUNIT_EXPECT_EQ(test, vfe_bg_geometry(&bg, 2016, 94), -EINVAL);
}

static void pix_test_bg_source_qualification(struct kunit *test)
{
	static const struct camss_resources pixel_res = {
		.version = CAMSS_7150, .csid_num = 1,
	};
	static const u32 codes[] = {
		MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10,
		MEDIA_BUS_FMT_SBGGR10_1X10, MEDIA_BUS_FMT_SGBRG10_1X10,
	};
	static const u32 sizes[][2] = {
		{ 2016, 1512 }, { 2016, 1136 }, { 4032, 3024 }, { 2000, 1128 },
		{ 4032, 2272 },
		{ 3280, 2464 }, { 3264, 2448 }, { 3268, 2448 },
		{ 1920, 1080 }, { 1924, 1080 }, { 1920, 1082 },
	};
	struct pix_test *t = test->priv;
	struct vfe_stats *stats = &pix_line(t)->stats;
	struct camss_stats_awb_bg *dst;
	u8 *raw;
	unsigned int i, j;

	dst = kunit_kzalloc(test, VFE_BG_BLOCK_SIZE, GFP_KERNEL);
	raw = kunit_kzalloc(test, VFE_BG_DMA_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	t->camss.res = &pixel_res;
	KUNIT_EXPECT_EQ(test, vfe_bg_source(&t->camss), VFE_BG_SOURCE_SM7150);
	for (j = 0; j < ARRAY_SIZE(sizes); j++) {
		for (i = 0; i < ARRAY_SIZE(codes); i++) {
			/* Only the measured RGGB full modes of the two sensors. */
			bool measured = codes[i] == MEDIA_BUS_FMT_SRGGB10_1X10 &&
				(sizes[j][0] == 4032 || sizes[j][0] == 2016 ||
				 sizes[j][0] == 3280 || sizes[j][0] == 3264 ||
				 (sizes[j][0] == 1920 && sizes[j][1] == 1080));

			vfe_bg_capture_snapshot(stats, vfe_bg_source(&t->camss),
						codes[i], sizes[j][0], sizes[j][1]);
			memset(dst, 0, VFE_BG_BLOCK_SIZE);
			vfe_bg_serialize(dst, raw, stats, CAMSS_STATS_AWB_BG_EXPERIMENTAL);
			KUNIT_EXPECT_EQ(test, dst->sample_bits, measured ? 14 : 0);
			KUNIT_EXPECT_EQ(test, dst->config_flags,
					measured ? 0 : CAMSS_AWB_BG_SCALE_UNVERIFIED);
			KUNIT_EXPECT_EQ(test, dst->mbus_code, codes[i]);
		}
	}

	vfe_bg_capture_snapshot(stats, VFE_BG_SOURCE_SC7180,
				MEDIA_BUS_FMT_SGRBG10_1X10, 2000, 1128);
	/* A worker must use the stream snapshot, not later mutable formats. */
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].code = MEDIA_BUS_FMT_SRGGB10_1X10;
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].width = 4032;
	memset(dst, 0, VFE_BG_BLOCK_SIZE);
	vfe_bg_serialize(dst, raw, stats, CAMSS_STATS_AWB_BG_EXPERIMENTAL);
	KUNIT_EXPECT_EQ(test, dst->sample_bits, 14);
	KUNIT_EXPECT_EQ(test, dst->config_flags, 0);
	vfe_bg_capture_snapshot(stats, VFE_BG_SOURCE_SC7180,
				MEDIA_BUS_FMT_SGRBG10_1X10, 2016, 1512);
	memset(dst, 0, VFE_BG_BLOCK_SIZE);
	vfe_bg_serialize(dst, raw, stats, CAMSS_STATS_AWB_BG_EXPERIMENTAL);
	KUNIT_EXPECT_EQ(test, dst->sample_bits, 0);
	KUNIT_EXPECT_EQ(test, dst->config_flags, CAMSS_AWB_BG_SCALE_UNVERIFIED);
}

static void pix_test_bg_order(struct kunit *test)
{
	vfe170_awbbg = true;
	pix_test_bhist_order(test);
}

static void pix_test_bg_serialization(struct kunit *test)
{
	static const struct vb2_mem_ops memops = { .vaddr = bhist_test_vaddr };
	struct pix_test *t = test->priv;
	struct vb2_queue queue = { .mem_ops = &memops };
	struct camss_buffer buf = {};
	struct vfe_pix_frame frame = {};
	struct vfe_pix_ring ring = { .line = pix_line(t) };
	struct vfe_bhist_buffer *dst;
	struct camss_stats_awb_bg *bg, *sat;
	u8 *src;
	unsigned int i;

	vfe170_awbbg = true;
	vfe170_tlbg = true;
	/* Room for the BAF block, which this stream does not carry. */
	vfe170_baf = true;
	dst = kunit_kmalloc(test, vfe_stats_payload_size(), GFP_KERNEL);
	src = kunit_kzalloc(test, vfe_stats_dma_size(), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, src);
	memset(dst, 0xa5, vfe_stats_payload_size());
	for (i = 0; i < VFE_BG_REGIONS; i++) {
		u8 *r = src + 4096 + i * 48;

		put_unaligned_le32(0xc0000000u | i, r);
		put_unaligned_le32(0xc1000000u | i, r + 4);
		put_unaligned_le32(0xc2000000u | i, r + 8);
		put_unaligned_le32(0xc3000000u | i, r + 12);
		put_unaligned_le16(161, r + 16);
		put_unaligned_le16(162, r + 18);
		put_unaligned_le16(163, r + 20);
		put_unaligned_le16(164, r + 22);
		/* The saturated half of the region. */
		put_unaligned_le32(0xc0000000u | 7 * i, r + 24);
		put_unaligned_le32(0xc0000100u | i << 16, r + 36);
		put_unaligned_le16(11, r + 40);
		put_unaligned_le16(14, r + 46);
	}
	frame.cpu = src;
	vfe_bg_capture_snapshot(&pix_line(t)->stats, VFE_BG_SOURCE_SC7180,
				MEDIA_BUS_FMT_SGRBG10_1X10, PIX_TEST_W, PIX_TEST_H);
	buf.vb.vb2_buf.vb2_queue = &queue;
	buf.vb.vb2_buf.num_planes = 1;
	buf.vb.vb2_buf.planes[0].mem_priv = dst;
	buf.vb.vb2_buf.planes[0].length = vfe_stats_payload_size();
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, sizeof(struct camss_ife_bg_region_stats), (size_t)48);
	KUNIT_EXPECT_EQ(test, sizeof(*bg), (size_t)48);
	KUNIT_EXPECT_EQ(test, dst->data_size, 151608 + 36912 + 147504);
	bg = (void *)(dst + 1);
	KUNIT_EXPECT_EQ(test, bg->header.size, 147504);
	KUNIT_EXPECT_EQ(test, bg->header.type, 0x8001);
	KUNIT_EXPECT_EQ(test, bg->config_flags, 0);
	KUNIT_EXPECT_EQ(test, bg->sample_bits, 14);
	KUNIT_EXPECT_EQ(test, bg->mbus_code, MEDIA_BUS_FMT_SGRBG10_1X10);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].r_sum, 8 * 3071);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].b_sum, 0x1000bff);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].gr_sum, 0x2000bff);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].gb_sum, 0x3000bff + 0xbff0100);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].r_cnt, 161 + 11);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].b_cnt, 162);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].gr_cnt, 163);
	KUNIT_EXPECT_EQ(test, bg->regions[3071].gb_cnt, 164 + 14);
	KUNIT_EXPECT_EQ(test, bg->high[0], 0x3fff);
	for (i = 0; i < VFE_BG_REGIONS; i++) {
		KUNIT_EXPECT_EQ(test, bg->regions[i].sat_r_sum, 0);
		KUNIT_EXPECT_EQ(test, bg->regions[i].sat_gb_cnt, 0);
	}
	/* The same grid again, as the hardware split it. */
	sat = (void *)bg + bg->header.size;
	KUNIT_EXPECT_EQ(test, sat->header.type, 0x8005);
	sat = (void *)sat + sat->header.size;
	KUNIT_EXPECT_EQ(test, sat->header.size, 147504);
	KUNIT_EXPECT_EQ(test, sat->header.type, 0x8007);
	KUNIT_EXPECT_EQ(test, sat->sample_bits, 14);
	KUNIT_EXPECT_EQ(test, sat->high[0], 0x3eff);
	KUNIT_EXPECT_EQ(test, sat->high[3], 0x3eff);
	KUNIT_EXPECT_EQ(test, sat->columns, 64);
	KUNIT_EXPECT_EQ(test, sat->region_width, bg->region_width);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].r_sum, 3071);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].gb_sum, 0x3000bff);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].r_cnt, 161);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].gb_cnt, 164);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].sat_r_sum, 7 * 3071);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].sat_b_sum, 0);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].sat_gb_sum, 0xbff0100);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].sat_r_cnt, 11);
	KUNIT_EXPECT_EQ(test, sat->regions[3071].sat_gb_cnt, 14);
	KUNIT_EXPECT_PTR_EQ(test, (void *)&sat->regions[VFE_BG_REGIONS],
			    (void *)dst + vfe_stats_payload_size() - VFE_BAF_BLOCK_SIZE);
	KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(&buf.vb.vb2_buf, 0),
			vfe_stats_payload_size() - VFE_BAF_BLOCK_SIZE);
	vfe_bg_capture_snapshot(&pix_line(t)->stats, VFE_BG_SOURCE_SC7180,
				MEDIA_BUS_FMT_SRGGB10_1X10, PIX_TEST_W, PIX_TEST_H);
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, bg->config_flags, CAMSS_AWB_BG_SCALE_UNVERIFIED);
	KUNIT_EXPECT_EQ(test, bg->sample_bits, 0);
	buf.vb.vb2_buf.planes[0].length--;
	KUNIT_EXPECT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), -EINVAL);
}

static void pix_stock_stats_mode(struct pix_test *t)
{
	vfe170_3a = true;
	vfe170_bhist = true;
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].width = 4624;
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].height = 3468;
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].code = MEDIA_BUS_FMT_SGRBG10_1X10;
}

static void pix_test_stock_stats_lifetime(struct kunit *test)
{
	struct pix_test *t = test->priv;
	unsigned int i;
	const unsigned int wm[] = { 11, 12, 15, 16 };

	pix_stock_stats_mode(t);
	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->size, (size_t)154624);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(1)), BIT(11) | BIT(12) | BIT(15) | BIT(16));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN), 0x1b);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_STATS_CFG), 0xf48);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(11)), PIX_TEST_DMA(5) + 77824);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(12)), PIX_TEST_DMA(5) + 151552);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_FRAME_INC(11)), 73728);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_FRAME_INC(12)), 3072);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xab8), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xabc), 63u | 47u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xac0), 71u | 71u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xac4), 0x3f9d3f9du);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbc8), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbcc), 63u | 47u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbd0), 71u | 71u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbd4), 0x3c3f3c3fu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xad8), 2311u | 1733u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbe8), 2311u | 1733u << 16);
	for (i = 0; i < ARRAY_SIZE(wm); i++)
		KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(wm[i])), 3);
	/* Failed reset quarantines the entire combined allocation. */
	t->ack_reset = false;
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), -ETIMEDOUT);
	for (i = 0; i < ARRAY_SIZE(wm); i++)
		KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(wm[i])), 0);
	KUNIT_EXPECT_EQ(test, t->frees, 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined, (size_t)4 * (PIX_TEST_SIZE + 154624));
}

/* Tintless BG joins the same allocation, composite group and enables. */
static void pix_test_stock_tlbg_lifetime(struct kunit *test)
{
	struct pix_test *t = test->priv;

	pix_stock_stats_mode(t);
	vfe170_tlbg = true;
	t->ack_reset = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
	KUNIT_EXPECT_EQ(test, pix_ring2(t)->size, (size_t)154624 + 18432);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(1)),
			BIT(11) | BIT(12) | BIT(13) | BIT(15) | BIT(16));
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN), 0x11b);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_IMAGE_ADDR(13)), PIX_TEST_DMA(5) + 154624);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_FRAME_INC(13)), 18432);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(13)), 3);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbac), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbb0), 31u | 23u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbb4), 143u | 143u << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbb8), 0x3fff3fffu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbbc), 0x3fff3fffu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xcac), 0xffff00u);
	/* Unchanged neighbours: AWB-BG and HDR-BE keep their stock profile. */
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbc8), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xbd4), 0x3c3f3c3fu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0xac4), 0x3f9d3f9du);
	t->ack_reset = false;
	KUNIT_EXPECT_EQ(test, pix_stop(t, pix_line(t)), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(13)), 0);
	KUNIT_EXPECT_EQ(test, t->vfe.quarantined, (size_t)4 * (PIX_TEST_SIZE + 154624 + 18432));
}

static void pix_test_stock_stats_gate(struct kunit *test)
{
	struct pix_test *t = test->priv;

	vfe170_tlbg = true;
	KUNIT_EXPECT_EQ(test, vfe_stats_payload_size(), sizeof(struct vfe_bhist_buffer));
	KUNIT_EXPECT_EQ(test, vfe_stats_dma_size(), VFE_STATS_DMA_SIZE);
	KUNIT_EXPECT_FALSE(test, vfe_stats_has_tl());
	vfe170_tlbg = false;
	vfe170_3a = true;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EINVAL);
	pix_stock_stats_mode(t);
	vfe170_awbbg = true;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EINVAL);
	vfe170_awbbg = false;
	pix_line(t)->fmt[MSM_VFE_PAD_SINK].code = MEDIA_BUS_FMT_SRGGB10_1X10;
	KUNIT_EXPECT_EQ(test, pix_start(t, pix_line(t)), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->allocs, 0);
}

static void pix_test_stock_stats_serialization(struct kunit *test)
{
	static const struct vb2_mem_ops memops = { .vaddr = bhist_test_vaddr };
	struct pix_test *t = test->priv;
	struct vb2_queue queue = { .mem_ops = &memops };
	struct camss_buffer buf = {};
	struct vfe_pix_frame frame = {};
	struct vfe_pix_ring ring = { .line = pix_line(t) };
	struct vfe_bhist_buffer *dst;
	struct camss_stats_awb_bg *bg, *be;
	struct camss_stats_hdr_bhist *hist;
	u8 *src;
	unsigned int i;

	pix_stock_stats_mode(t);
	dst = kunit_kmalloc(test, vfe_stats_payload_size(), GFP_KERNEL);
	src = kunit_kzalloc(test, vfe_stats_dma_size(), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, src);
	memset(dst, 0xa5, vfe_stats_payload_size());
	for (i = 0; i < VFE_BG_REGIONS; i++) {
		put_unaligned_le32(i, src + 4096 + i * 24);
		put_unaligned_le32(i + 65536, src + VFE_HDR_BE_OFFSET + i * 24);
		put_unaligned_le16(1296, src + VFE_HDR_BE_OFFSET + i * 24 + 16);
	}
	for (i = 0; i < 768; i++)
		put_unaligned_le32(0xfe000000u | i, src + VFE_HDR_BHIST_OFFSET + i * 4);
	frame.cpu = src;
	pix_line(t)->stats.bg_mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10;
	buf.vb.vb2_buf.vb2_queue = &queue;
	buf.vb.vb2_buf.num_planes = 1;
	buf.vb.vb2_buf.planes[0].mem_priv = dst;
	buf.vb.vb2_buf.planes[0].length = vfe_stats_payload_size();
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, vfe_stats_payload_size(), (size_t)302216);
	KUNIT_EXPECT_EQ(test, dst->header.type, 0x8004);
	KUNIT_EXPECT_EQ(test, dst->data_size, 302208);
	bg = (void *)(dst + 1);
	be = (void *)bg + VFE_BG_BLOCK_SIZE;
	hist = (void *)be + VFE_BG_BLOCK_SIZE;
	KUNIT_EXPECT_EQ(test, bg->header.type, 0x8001);
	KUNIT_EXPECT_EQ(test, bg->config_flags, CAMSS_AWB_BG_SCALE_UNVERIFIED);
	KUNIT_EXPECT_EQ(test, bg->sample_bits, 0);
	KUNIT_EXPECT_EQ(test, bg->region_width, 72);
	KUNIT_EXPECT_EQ(test, bg->left, 0);
	KUNIT_EXPECT_EQ(test, bg->high[0], 15423);
	KUNIT_EXPECT_EQ(test, be->header.type, 0x8002);
	KUNIT_EXPECT_EQ(test, be->high[0], 16285);
	KUNIT_EXPECT_EQ(test, hist->header.size, 3096);
	KUNIT_EXPECT_EQ(test, hist->header.type, 0x8003);
	KUNIT_EXPECT_EQ(test, hist->stats_cfg, 0xf48);
	KUNIT_EXPECT_EQ(test, hist->width, 4624);
	for (i = 0; i < VFE_BG_REGIONS; i++) {
		KUNIT_EXPECT_EQ(test, bg->regions[i].r_sum, i);
		KUNIT_EXPECT_EQ(test, be->regions[i].r_sum, i + 65536);
		KUNIT_EXPECT_EQ(test, be->regions[i].r_cnt, 1296);
		KUNIT_EXPECT_EQ(test, be->regions[i].sat_r_sum, 0);
	}
	for (i = 0; i < 256; i++) {
		KUNIT_EXPECT_EQ(test, hist->bins[i][0], i * 3);
		KUNIT_EXPECT_EQ(test, hist->bins[i][1], i * 3 + 1);
		KUNIT_EXPECT_EQ(test, hist->bins[i][2], i * 3 + 2);
	}
	buf.vb.vb2_buf.planes[0].length--;
	KUNIT_EXPECT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), -EINVAL);
}

/* The TL_BG block follows HDR-BHIST; the earlier blocks keep their offsets. */
static void pix_test_stock_tlbg_serialization(struct kunit *test)
{
	static const struct vb2_mem_ops memops = { .vaddr = bhist_test_vaddr };
	struct pix_test *t = test->priv;
	struct vb2_queue queue = { .mem_ops = &memops };
	struct camss_buffer buf = {};
	struct vfe_pix_frame frame = {};
	struct vfe_pix_ring ring = { .line = pix_line(t) };
	struct vfe_bhist_buffer *dst;
	struct camss_stats_awb_bg *be, *tl;
	struct camss_stats_hdr_bhist *hist;
	u8 *src;
	unsigned int i;

	pix_stock_stats_mode(t);
	vfe170_tlbg = true;
	dst = kunit_kmalloc(test, vfe_stats_payload_size(), GFP_KERNEL);
	src = kunit_kzalloc(test, vfe_stats_dma_size(), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	KUNIT_ASSERT_NOT_NULL(test, src);
	KUNIT_EXPECT_EQ(test, vfe_stats_dma_size(), (size_t)154624 + 18432);
	memset(dst, 0xa5, vfe_stats_payload_size());
	for (i = 0; i < VFE_BG_REGIONS; i++)
		put_unaligned_le32(i + 65536, src + VFE_HDR_BE_OFFSET + i * 24);
	for (i = 0; i < VFE_TL_BG_REGIONS; i++) {
		u8 *r = src + VFE_TL_BG_OFFSET + i * 24;

		put_unaligned_le32(0xc0000000u | i, r);	/* bits 31:30 are reserved */
		put_unaligned_le32(i + 1, r + 4);
		put_unaligned_le32(i + 2, r + 8);
		put_unaligned_le32(i + 3, r + 12);
		put_unaligned_le16(5184, r + 16);
		put_unaligned_le16(5183, r + 18);
		put_unaligned_le16(5182, r + 20);
		put_unaligned_le16(5181, r + 22);
	}
	frame.cpu = src;
	pix_line(t)->stats.bg_mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10;
	buf.vb.vb2_buf.vb2_queue = &queue;
	buf.vb.vb2_buf.num_planes = 1;
	buf.vb.vb2_buf.planes[0].mem_priv = dst;
	buf.vb.vb2_buf.planes[0].length = vfe_stats_payload_size();
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, vfe_stats_payload_size(), (size_t)302216 + 36912);
	KUNIT_EXPECT_EQ(test, dst->data_size, 302208 + 36912);
	be = (void *)(dst + 1) + VFE_BG_BLOCK_SIZE;
	hist = (void *)be + VFE_BG_BLOCK_SIZE;
	tl = (void *)(hist + 1);
	KUNIT_EXPECT_EQ(test, be->header.type, 0x8002);
	KUNIT_EXPECT_EQ(test, be->regions[3071].r_sum, 3071 + 65536);
	KUNIT_EXPECT_EQ(test, hist->header.type, 0x8003);
	KUNIT_EXPECT_EQ(test, tl->header.type, 0x8005);
	KUNIT_EXPECT_EQ(test, tl->header.size, 36912);
	KUNIT_EXPECT_EQ(test, tl->columns, 32);
	KUNIT_EXPECT_EQ(test, tl->rows, 24);
	KUNIT_EXPECT_EQ(test, tl->region_width, 144);
	KUNIT_EXPECT_EQ(test, tl->region_height, 144);
	KUNIT_EXPECT_EQ(test, tl->left, 0);
	KUNIT_EXPECT_EQ(test, tl->high[0], 0x3fff);
	KUNIT_EXPECT_EQ(test, tl->high[3], 0x3fff);
	KUNIT_EXPECT_EQ(test, tl->config_flags, CAMSS_AWB_BG_SCALE_UNVERIFIED);
	for (i = 0; i < VFE_TL_BG_REGIONS; i++) {
		KUNIT_EXPECT_EQ(test, tl->regions[i].r_sum, i);
		KUNIT_EXPECT_EQ(test, tl->regions[i].b_sum, i + 1);
		KUNIT_EXPECT_EQ(test, tl->regions[i].gr_sum, i + 2);
		KUNIT_EXPECT_EQ(test, tl->regions[i].gb_sum, i + 3);
		KUNIT_EXPECT_EQ(test, tl->regions[i].r_cnt, 5184);
		KUNIT_EXPECT_EQ(test, tl->regions[i].gb_cnt, 5181);
		KUNIT_EXPECT_EQ(test, tl->regions[i].sat_r_sum, 0);
	}
	KUNIT_EXPECT_PTR_EQ(test, (void *)&tl->regions[VFE_TL_BG_REGIONS],
			    (void *)dst + vfe_stats_payload_size());
}

static void pix_test_gtm_bank_and_enable(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	u32 siblings = COLOR_EN_CCM | COLOR_EN_RGB_LUT | BIT(7);

	KUNIT_ASSERT_NOT_NULL(test, config);
	vfe_params_defaults(config);
	config->mask = VFE_PARAMS_GTM;
	config->gtm_enabled = true;
	config->gtm[126] = 262143;
	config->gtm[127] = 0x2000000;
	vfe_pix_config(vfe, &vfe_pix_bayer[0], PIX_TEST_W, PIX_TEST_H,
		       PIX_TEST_W, PIX_TEST_H, config);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_GTM_CFG), 0u);
	KUNIT_EXPECT_TRUE(test, readl(vfe->base + VFE_MODULE_COLOR_EN) & COLOR_EN_GTM);
	vfe170_params_upload(line, config, BIT(VFE_BANK_GTM));
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_HI), 0x2000000u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_LO), 262143u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_CFG), 0u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_GTM_CFG), 0u);
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	writel(siblings, vfe->base + VFE_MODULE_COLOR_EN);
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, BIT(VFE_BANK_GTM)), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_GTM_CFG), 1u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_COLOR_EN), siblings | COLOR_EN_GTM);
	config->gtm_enabled = false;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_GTM_CFG), 0u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_COLOR_EN), siblings);
}

static void pix_test_abf_registers_and_lut(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	u32 siblings = BIT(1) | BIT(2) | BIT(6) | BIT(8) | BIT(10) | BIT(11);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, config);
	vfe_params_defaults(config);
	config->mask = VFE_PARAMS_ABF;
	config->abf[0] = 0x06363005;
	for (i = 1; i < 23; i++)
		config->abf[i] = i;
	config->abf_lut[63] = 0x12345;
	writel(0xdeadbeef, vfe->base + 0x5ec);
	writel(0x12345678, vfe->base + 0x5f0);
	vfe_pix_config(vfe, &vfe_pix_bayer[0], PIX_TEST_W, PIX_TEST_H,
		       PIX_TEST_W, PIX_TEST_H, config);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_ABF_CFG), 0x06363005u);
	for (i = 1; i < 23; i++)
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_ABF_CHANNEL_CFG + 4 * (i-1)), i);
	KUNIT_EXPECT_TRUE(test, readl(vfe->base + VFE_MODULE_LENS_EN) & LENS_EN_ABF);
	/* Startup writes other DMI tables afterwards; isolate the ABF upload. */
	vfe170_params_upload(line, config, BIT(VFE_BANK_ABF));
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_LO), 0x12345u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_CFG), 0u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_ADDR), 0u);
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	writel(siblings, vfe->base + VFE_MODULE_LENS_EN);
	config->mask |= VFE_PARAMS_BPC | VFE_PARAMS_WB;
	config->bpc[0] = 8;
	config->wb[0] = 256;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, BIT(VFE_BANK_ABF)), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_ABF_CFG), 0x06363007u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BPC_CFG), 8u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMO_WB_LEFT_CFG_0) & 0xfff, 256u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_LENS_EN), siblings | LENS_EN_ABF);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), BIT(0));
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x5ec), 0xdeadbeefu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x5f0), 0x12345678u);
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_ABF_CFG), 0x06363005u);
	writel(3, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	config->abf[1] = 55;
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, BIT(VFE_BANK_ABF)), -EIO);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_ABF_CHANNEL_CFG), 1u);
}

static void pix_test_bpc_registers(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	struct {
		u32 version, size;
		struct camss_params_bpc bpc;
	} input = { .version = 1, .size = sizeof(struct camss_params_bpc),
		.bpc = { .header = { .type = CAMSS_PARAMS_BPC_EXPERIMENTAL,
			.flags = 2, .size = sizeof(struct camss_params_bpc) },
			.ratio_q12 = { 5870, 8519, 2858, 1969 }, .black_level = 510,
			.bpc_offset = 128, .bcc_offset = 128, .threshold = 128,
			.fmax = 64, .fmin = 64 } };
	u32 expected[] = { 4080, 5870, 8519, 2858, 1969, 8388736, 8405056 };
	u32 siblings = BIT(1) | BIT(2) | BIT(10) | BIT(11);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, config);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(config, &input, sizeof(input)), 0);
	writel(0x12345678, vfe->base + 0x5e0);
	vfe_pix_config(vfe, &vfe_pix_bayer[0], PIX_TEST_W, PIX_TEST_H,
		       PIX_TEST_W, PIX_TEST_H, config);
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BPC_CFG + 4 * i), expected[i]);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x5e0), 0x12345678u);
	KUNIT_EXPECT_TRUE(test, readl(vfe->base + VFE_MODULE_LENS_EN) & LENS_EN_BPC);
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	writel(siblings, vfe->base + VFE_MODULE_LENS_EN);
	config->bpc[0] = 8;
	config->mask |= VFE_PARAMS_WB;
	config->wb[0] = 256;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BPC_CFG), 8u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x5e0), 0x12345678u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_LENS_EN), siblings | LENS_EN_BPC);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMO_WB_LEFT_CFG_0) & 0xfff, 256u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), BIT(0));
	writel(3, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	config->bpc[0] = 16;
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, 0), -EIO);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BPC_CFG), 8u);
}

static void pix_test_demux_registers(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	struct {
		u32 version, size;
		struct camss_params_demux demux;
	} input = { .version = 1, .size = sizeof(struct camss_params_demux),
		.demux = { .header = { .type = CAMSS_PARAMS_DEMUX_EXPERIMENTAL,
			.flags = 2, .size = sizeof(struct camss_params_demux) },
			.gain_q10 = { 11, 22, 33, 44 }, .black_offset = 0xabc } };
	u32 siblings = BIT(1) | BIT(10) | BIT(11);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, config);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(config, &input, sizeof(input)), 0);
	for (i = 0; i < ARRAY_SIZE(vfe_pix_bayer); i++) {
		vfe_pix_config(vfe, &vfe_pix_bayer[i], PIX_TEST_W, PIX_TEST_H,
			       PIX_TEST_W, PIX_TEST_H, config);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_CFG), 0xabc0abc1u);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_GAIN_0), 0x00210016u);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_GAIN_1), 0x000b002cu);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_RIGHT_GAIN_0), 0x00210016u);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_RIGHT_GAIN_1), 0x000b002cu);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_EVEN_CFG), (u32)vfe_pix_bayer[i].demux_even);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_ODD_CFG), (u32)vfe_pix_bayer[i].demux_odd);
	}
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	writel(siblings, vfe->base + VFE_MODULE_LENS_EN);
	writel(0x9c, vfe->base + VFE_DEMUX_EVEN_CFG);
	writel(0xca, vfe->base + VFE_DEMUX_ODD_CFG);
	config->demux[0] = 1;
	config->mask |= VFE_PARAMS_WB;
	config->wb[0] = 256;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_CFG), 1u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_EVEN_CFG), 0x9cu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_ODD_CFG), 0xcau);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_LENS_EN), siblings | LENS_EN_DEMUX);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMO_WB_LEFT_CFG_0) & 0xfff, 256u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), BIT(0));
	writel(3, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	config->demux[0] = 0xabc0abc1;
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, 0), -EIO);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DEMUX_CFG), 1u);
}

static void pix_test_bls_registers(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, config);

	vfe_params_defaults(config);
	vfe_pix_config(vfe, &vfe_pix_bayer[0], PIX_TEST_W, PIX_TEST_H,
		       PIX_TEST_W, PIX_TEST_H, config);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), BIT(2) | BIT(10));
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6b0), 0x04000000u);
	config->mask = VFE_PARAMS_BLS;
	config->bls_enabled = true;
	config->bls[0] = 0x80000400;
	config->bls[1] = 0x002c0021;
	config->bls[2] = 0x0016000b;
	vfe_pix_config(vfe, &vfe_pix_bayer[0], PIX_TEST_W, PIX_TEST_H,
		       PIX_TEST_W, PIX_TEST_H, config);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), BIT(2) | BIT(10) | BIT(11));
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6b0), 0x80000400u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6b4), 0x002c0021u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6b8), 0x0016000bu);
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	/* A sibling lens-enable bit must survive a BLS-only live disable. */
	writel(BIT(2) | BIT(8) | BIT(10) | BIT(11), vfe->base + 0x40);
	config->bls_enabled = false;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), BIT(2) | BIT(8) | BIT(10));
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), BIT(0));
	config->bls_enabled = true;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), BIT(2) | BIT(8) | BIT(10) | BIT(11));
	/* A counter beyond the next frame must reject the update before BLS. */
	writel(3, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	config->bls[0] = 0;
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, 0), -EIO);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6b0), 0x80000400u);
	/* The next frame already counted: committed, reported late. */
	writel(2, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, 0), 1);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6b0), 0u);
	/* Late window: just after SOF 1, frame 1 in flight, nothing retired. */
	line->output.pix.sof_sequence = 2;
	line->output.pix.tok = (struct vfe_pix_token) { .sequence = 1, .valid = true };
	line->output.pix.pending_rings = BIT(VFE_PIX_RING_IMAGE);
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	line->output.pix.tok.sequence = 0;	/* an older frame: not the window */
	KUNIT_EXPECT_EQ(test, vfe170_params_commit(line, config, 0), -EIO);
	line->output.pix.tok.valid = false;
	line->output.pix.pending_rings = 0;
}

/*
 * Single-IFE stock preview geometry: 4624x3468 MN-downscaled to 1440x1080
 * reproduces the stock scaler words except the dual-IFE stripe fields, and
 * replay registers land after every driver default, on startup and commit.
 */
static void pix_test_stock_scaler_and_replay(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	static const u32 stock[][2] = {
		{ 0xa3c, 3 }, { 0xa40, 0x059f120f }, { 0xa44, 0x30066c16 },
		{ 0xa54, 0x04370d8b }, { 0xa58, 0x30066c16 }, { 0xa64, 0xd8b },
		{ 0xa68, 3 }, { 0xa6c, 0x02cf120f }, { 0xa70, 0x20066c16 },
		{ 0xa80, 0x021b0d8b }, { 0xa84, 0x20066c16 }, { 0xa90, 0xd8b },
		{ 0xe0c, 0xe00 }, { 0xe10, 0x437 }, { 0xe1c, 0x16 },
		{ 0xe2c, 0xe00 }, { 0xe30, 0x21b }, { 0xe3c, 0x17 },
	};
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, config);
	vfe_params_defaults(config);
	vfe_pix_config(vfe, &vfe_pix_bayer[0], 4624, 3468, 1440, 1080, config);
	for (i = 0; i < ARRAY_SIZE(stock); i++)
		KUNIT_EXPECT_EQ_MSG(test, readl(vfe->base + stock[i][0]), stock[i][1],
				    "offset 0x%x", stock[i][0]);
	/* Single stripe: the whole 4624 input, no stripe offsets. */
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0xa50), 0x120fu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0xa48), 0u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0xe14), 0x59fu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0xe34), 0x59fu);

	config->mask = VFE_PARAMS_IQ;
	config->iq.nregs = 3;
	config->iq.reg[0][0] = 0x040;
	config->iq.reg[0][1] = 0xdc6;
	config->iq.reg[1][0] = 0xf44;
	config->iq.reg[1][1] = 0x1f54;
	config->iq.reg[2][0] = 0x798;
	config->iq.reg[2][1] = 7;
	config->iq.luts = BIT(5);
	config->iq.classes = config->iq.banks = BIT(VFE_BANK_GAMMA);
	config->iq.lut[706 + 63] = 0x5a5a5;
	vfe_pix_iq_upload(vfe, &config->iq);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_LO), 0x5a5a5u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_CFG), 0u);
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 1), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), 0xdc6u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0xf44), 0x1f54u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x798), 7u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), BIT(0));
}

/*
 * Replayed DMI64 LUTs are low word first (QCIP ABI; camss_iq_replay.py swaps
 * the high-first CDM buffers). The A52 stock GTM entry, slope 0x03ffa700 and
 * base 0x1b3e, must reach DATA_HI/DATA_LO as the native GTM path writes it
 * (GTM RAM = LO[17:0] | HI[25:0] << 18, measured 2026-10-28).
 */
static void pix_test_iq_replay_dmi64_halves(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	const struct vfe_iq_lut *gtm = &vfe_iq_luts[4];
	struct vfe_iq_replay *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_NOT_NULL(test, config);
	KUNIT_ASSERT_EQ(test, gtm->sel, 24);
	KUNIT_ASSERT_TRUE(test, gtm->dmi64);

	iq->luts = BIT(4);
	iq->lut[gtm->offset + gtm->words - 2] = 0x1b3e;
	iq->lut[gtm->offset + gtm->words - 1] = 0x03ffa700;
	vfe_pix_iq_upload(vfe, iq);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_LO), 0x1b3eu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_HI), 0x03ffa700u);

	writel(0, vfe->base + VFE_DMI_DATA_LO);
	writel(0, vfe->base + VFE_DMI_DATA_HI);
	config->gtm[ARRAY_SIZE(config->gtm) - 2] = 0x1b3e;
	config->gtm[ARRAY_SIZE(config->gtm) - 1] = 0x03ffa700;
	vfe_pix_gtm_lut(vfe, config, 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_LO), 0x1b3eu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_DMI_DATA_HI), 0x03ffa700u);
}

/* DS4/DS16 at 1440x1080 reproduce the words of a stock stream on one IFE. */
static void pix_test_ds_stock_registers(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_pix_ds ds[2];
	const size_t nv12 = 1440 * 1080 * 3 / 2, full = 0x26d000 + 384 * 36;
	u32 offset[2] = {};
	static const u32 stock[][2] = {
		{ 0xd60, 0x04380300 }, { 0xd64, 0x09016c7d }, { 0xd68, 0x021c0300 },
		{ 0xd6c, 0x300 }, { 0xd70, 0x010e0f00 }, { 0xd74, 0x09016c7d },
		{ 0xd78, 0x00870f00 }, { 0xd7c, 0xf00 },
		{ 0xd84, 0x437 }, { 0xd88, 0x59f }, { 0xd8c, 0xe00 }, { 0xd90, 0x10d },
		{ 0xd94, 0x167 }, { 0xd98, 0x3ff00000 }, { 0xd9c, 6 }, { 0xda4, 0x21b },
		{ 0xda8, 0x59f }, { 0xdac, 0xe00 }, { 0xdb0, 0x86 }, { 0xdb4, 0x167 },
		{ 0xdb8, 0x3ff00000 }, { 0xdbc, 7 }, { 0xdcc, 0xe00 }, { 0xdd0, 0x43 },
		{ 0xdd4, 0x59 }, { 0xdd8, 0x3ff00000 }, { 0xddc, 6 }, { 0xdec, 0xe00 },
		{ 0xdf0, 0x21 }, { 0xdf4, 0x59 }, { 0xdf8, 0x3ff00000 }, { 0xdfc, 7 },
		/* no crop before DS16 */
		{ 0xdc4, 0xdead }, { 0xdc8, 0xdead }, { 0xde4, 0xdead }, { 0xde8, 0xdead },
		/* stock WM5/WM6 stride and frame increment (IPE_RT slices) */
		{ 0x2728, 0x600 }, { 0x2758, 0x33000 }, { 0x2828, 0x180 }, { 0x2858, 0x3600 },
	};
	unsigned int i;

	/* Stock at 4032x3024, a DS16 of 189 rows: the words that depend on the size. */
	static const u32 odd[][2] = {
		{ 0xd60, 0x0bd00300 }, { 0xd68, 0x05e80300 }, { 0xd70, 0x02f40f00 },
		{ 0xd78, 0x017a0f00 }, { 0xd84, 0xbcf }, { 0xd88, 0xfbf }, { 0xd90, 0x2f3 },
		{ 0xd94, 0x3ef }, { 0xda4, 0x5e7 }, { 0xda8, 0xfbf }, { 0xdb0, 0x179 },
		{ 0xdb4, 0x3ef }, { 0xdd0, 0xbd }, { 0xdd4, 0xfb }, { 0xdf0, 0x5e }, { 0xdf4, 0xfb },
	};

	for (i = 0; i < 4; i++)
		writel(0xdead, vfe->base + 0xdc4 + (i & 1) * 4 + (i & 2) * 0x10);
	KUNIT_ASSERT_EQ(test, vfe_pix_ds_geometry(2400, 1352, ds), 0);
	KUNIT_EXPECT_EQ(test, ds[0].stride, 2496u);
	KUNIT_EXPECT_EQ(test, ds[0].lines, 172u);
	KUNIT_EXPECT_EQ(test, ds[1].w, 150u);
	KUNIT_EXPECT_EQ(test, ds[1].h, 86u);
	KUNIT_EXPECT_EQ(test, ds[1].stride, 768u);
	KUNIT_EXPECT_EQ(test, ds[1].lines, 44u);
	KUNIT_ASSERT_EQ(test, vfe_pix_ds_geometry(4032, 3024, ds), 0);
	KUNIT_EXPECT_EQ(test, ds[1].h, 190u);
	vfe_pix_ds_config(vfe, 4032, 3024, ds);
	for (i = 0; i < ARRAY_SIZE(odd); i++)
		KUNIT_EXPECT_EQ_MSG(test, readl(vfe->base + odd[i][0]), odd[i][1],
				    "offset 0x%x", odd[i][0]);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(6)), 95u);
	KUNIT_ASSERT_EQ(test, vfe_pix_ds_geometry(2016, 1136, ds), 0);
	KUNIT_EXPECT_EQ(test, ds[1].h, 72u);

	KUNIT_EXPECT_EQ(test, vfe_pix_ds_geometry(2000, 1128, ds), -EINVAL);
	/* Stock IPE_RT at 1920x1440: DS4 1920x180, DS16 576x48 (192-byte strides). */
	KUNIT_ASSERT_EQ(test, vfe_pix_ds_geometry(1920, 1440, ds), 0);
	KUNIT_EXPECT_EQ(test, ds[0].stride, 1920u);
	KUNIT_EXPECT_EQ(test, ds[0].lines, 180u);
	KUNIT_EXPECT_EQ(test, ds[1].bytes, 480u);
	KUNIT_EXPECT_EQ(test, ds[1].stride, 576u);
	KUNIT_EXPECT_EQ(test, ds[1].lines, 48u);
	KUNIT_ASSERT_EQ(test, vfe_pix_ds_geometry(1440, 1080, ds), 0);
	KUNIT_EXPECT_EQ(test, ds[0].w, 360u);
	KUNIT_EXPECT_EQ(test, ds[0].h, 270u);
	KUNIT_EXPECT_EQ(test, ds[1].w, 90u);
	KUNIT_EXPECT_EQ(test, ds[1].h, 68u);
	/* No room, or a DS16 of odd width: the NV12 planes alone. */
	KUNIT_EXPECT_EQ(test, vfe_pix_ds_layout(1440, 1080, nv12, full - 1, ds, offset), nv12);
	KUNIT_EXPECT_EQ(test, vfe_pix_ds_layout(2000, 1128, nv12, SZ_16M, ds, offset), nv12);
	KUNIT_EXPECT_EQ(test, offset[0], 0u);
	KUNIT_EXPECT_EQ(test, vfe_pix_ds_layout(1440, 1080, nv12, full, ds, offset), full);
	KUNIT_EXPECT_EQ(test, offset[0], 0x23a000u);
	KUNIT_EXPECT_EQ(test, offset[1], 0x26d000u);
	writel(ZOOM_EN_CST, vfe->base + VFE_MODULE_ZOOM_EN);
	vfe_pix_ds_config(vfe, 1440, 1080, ds);
	for (i = 0; i < ARRAY_SIZE(stock); i++)
		KUNIT_EXPECT_EQ_MSG(test, readl(vfe->base + stock[i][0]), stock[i][1],
				    "offset 0x%x", stock[i][0]);
	/* WM width/height: 4 bytes per pixel, two rows per line, 16-byte width */
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(5)), 1440u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(5)), 135u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(6)), 368u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(6)), 34u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_PACKER_CFG(5)), 0u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_ZOOM_EN), 0xfd01u);
}

static void pix_test_lsc_registers(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	u32 siblings = BIT(1) | BIT(2) | BIT(10) | BIT(11);

	KUNIT_ASSERT_NOT_NULL(test, config);
	config->mask = VFE_PARAMS_LSC;
	config->lsc_enabled = true;
	config->lsc[0] = 0x0b3c0000;
	config->lsc[8] = config->lsc[10] = 0x600c;
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	writel(siblings, vfe->base + VFE_MODULE_LENS_EN);
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 4), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6bc), 0x0b3d0000u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6dc), 0x600cu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6e4), 0x600cu);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), siblings | BIT(8));
	config->lsc_enabled = false;
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 3), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x6bc), 0x0b3c0000u);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + 0x40), siblings);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), BIT(0));
}

/* Replay observed top errors through the real ISR, including an error+SOF.
 * No frame may be labelled successful; mappings survive until reset.
 */
static void pix_test_top_error_stops_clients(struct kunit *test)
{
	struct pix_test *t = test->priv;
	static const u32 errors[][2] = { { 0, 0x1800 }, { BIT(16), 0 },
		{ 0, BIT(23) } };
	unsigned int n, wm, returned, freed, faults, syncs;

	t->ack_reset = true;
	vfe170_bhist = true;
	for (n = 0; n < ARRAY_SIZE(errors); n++) {
		pix_queue(t, 0);
		KUNIT_ASSERT_EQ(test, pix_start(t, pix_line(t)), 0);
		returned = t->nreturned;
		freed = t->frees;
		faults = t->faults;
		syncs = t->nsyncs;
		/* Unexpected enabled RDI client must also be stopped under PIX
		 * exclusivity. Never release its possible mappings here.
		 */
		writel(1, t->vfe.base + VFE_BUS_WM_CFG(0));
		writel(errors[n][0] | STATUS_0_CAMIF_SOF,
		       t->vfe.base + VFE_IRQ_STATUS_0);
		writel(errors[n][1], t->vfe.base + VFE_IRQ_STATUS_1);
		vfe_isr(0, &t->vfe);
		KUNIT_EXPECT_TRUE(test, pix_st(t)->faulted);
		KUNIT_EXPECT_EQ(test, t->faults, faults + 1);
		KUNIT_EXPECT_EQ(test, t->nsyncs, syncs);
		KUNIT_EXPECT_EQ(test, pix_st(t)->sof_sequence, 0);
		KUNIT_EXPECT_EQ(test, t->nreturned, returned);
		KUNIT_EXPECT_EQ(test, t->frees, freed);
		for (wm = 0; wm < VFE170_NUM_BUS_CLIENTS; wm++)
			KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(wm)), 0);
		KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_0), (u32)MASK_0_RESET_ACK);
		KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_IRQ_MASK_1), 0);
		for (wm = 0; wm < VFE_BUS_IRQ_BANKS; wm++)
			KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_IRQ_MASK(wm)), 0);
		vfe_isr(0, &t->vfe);
		KUNIT_EXPECT_EQ(test, t->faults, faults + 1);
		KUNIT_ASSERT_EQ(test, pix_stop(t, pix_line(t)), 0);
		KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
		writel(0, t->vfe.base + VFE_IRQ_STATUS_0);
		writel(0, t->vfe.base + VFE_IRQ_STATUS_1);
	}
}

static struct page *pix_test_dma_alloc_pages(struct device *dev, size_t size,
					   dma_addr_t *dma,
					   enum dma_data_direction dir, gfp_t gfp)
{
	struct pix_test *t = dev_get_drvdata(dev);
	unsigned int i;
	struct page *page;

	if (dir != DMA_FROM_DEVICE)
		t->dma_errors++;
	if (++t->dma_attempts == t->dma_fail_at)
		return NULL;
	for (i = 0; i < ARRAY_SIZE(t->dma_alloc); i++)
		if (!t->dma_alloc[i].page)
			break;
	if (i == ARRAY_SIZE(t->dma_alloc))
		return NULL;
	page = alloc_pages(gfp | __GFP_ZERO, get_order(size));
	if (!page)
		return NULL;
	*dma = t->dma_next;
	t->dma_next += size;
	t->dma_alloc[i].page = page;
	t->dma_alloc[i].size = size;
	t->dma_alloc[i].dma = *dma;
	t->dma_alloc[i].cpu_owned = true;
	return page;
}

static void pix_test_dma_free_pages(struct device *dev, size_t size,
				    struct page *page, dma_addr_t dma,
				    enum dma_data_direction dir)
{
	struct pix_test *t = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(t->dma_alloc); i++)
		if (t->dma_alloc[i].page == page)
			break;
	if (i == ARRAY_SIZE(t->dma_alloc)) {
		t->dma_errors++;
		return;
	}
	if (dir != DMA_FROM_DEVICE || t->dma_alloc[i].size != size ||
	    t->dma_alloc[i].dma != dma)
		t->dma_errors++;
	t->dma_alloc[i].page = NULL;
	t->dma_frees++;
	__free_pages(page, get_order(size));
}

static void pix_test_dma_sync(struct device *dev, struct scatterlist *sg,
			      int nents, enum dma_data_direction dir, bool cpu)
{
	struct pix_test *t = dev_get_drvdata(dev);
	struct scatterlist *entry;
	unsigned int i, j, total = 0;

	if (dir != DMA_FROM_DEVICE || nents != t->dma_sync_nents)
		t->dma_errors++;
	for_each_sg(sg, entry, nents, j) {
		for (i = 0; i < ARRAY_SIZE(t->dma_alloc); i++)
			if (t->dma_alloc[i].page == sg_page(entry))
				break;
		if (i == ARRAY_SIZE(t->dma_alloc)) {
			t->dma_errors++;
			continue;
		}
		if (entry->offset || entry->length != t->dma_alloc[i].size ||
		    (!j && sg_dma_address(sg) != t->dma_alloc[i].dma) ||
		    t->dma_alloc[i].cpu_owned == cpu)
			t->dma_errors++;
		t->dma_alloc[i].cpu_owned = cpu;
		total += entry->length;
	}
	if (sg_dma_len(sg) != total)
		t->dma_errors++;
	if (cpu)
		t->dma_cpu_syncs++;
	else
		t->dma_device_syncs++;
}

static void pix_test_dma_sync_cpu(struct device *dev, struct scatterlist *sg,
				 int nents, enum dma_data_direction dir)
{
	pix_test_dma_sync(dev, sg, nents, dir, true);
}

static void pix_test_dma_sync_device(struct device *dev, struct scatterlist *sg,
				    int nents, enum dma_data_direction dir)
{
	pix_test_dma_sync(dev, sg, nents, dir, false);
}

static int pix_test_dma_map_sg(struct device *dev, struct scatterlist *sg,
			       int nents, enum dma_data_direction dir,
			       unsigned long attrs)
{
	struct pix_test *t = dev_get_drvdata(dev);
	struct scatterlist *entry;
	unsigned int i, size = 0;

	if (dir != DMA_FROM_DEVICE || nents != 2 || attrs)
		t->dma_errors++;
	for_each_sg(sg, entry, nents, i)
		size += entry->length;
	sg_dma_address(sg) = t->dma_alloc[0].dma;
	sg_dma_len(sg) = size;
	return 1;
}

static void pix_test_dma_unmap_sg(struct device *dev, struct scatterlist *sg,
				 int nents, enum dma_data_direction dir,
				 unsigned long attrs)
{
	struct pix_test *t = dev_get_drvdata(dev);

	if (dir != DMA_FROM_DEVICE || nents != 2 || attrs)
		t->dma_errors++;
	t->dma_unmaps++;
}

static const struct dma_map_ops pix_test_dma_ops = {
	.alloc_pages_op = pix_test_dma_alloc_pages,
	.free_pages = pix_test_dma_free_pages,
	.map_sg = pix_test_dma_map_sg,
	.unmap_sg = pix_test_dma_unmap_sg,
	.sync_sg_for_cpu = pix_test_dma_sync_cpu,
	.sync_sg_for_device = pix_test_dma_sync_device,
};

static void pix_test_real_dma(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct device *dev = t->camss.dev;

	if (!IS_ENABLED(CONFIG_ARCH_HAS_DMA_OPS))
		kunit_skip(test, "fake architecture DMA operations unavailable");

	kunit_deactivate_static_stub(test, vfe_pix_frame_alloc);
	kunit_deactivate_static_stub(test, vfe_pix_frame_free);
	kunit_deactivate_static_stub(test, vfe_pix_frame_to_cpu);
	kunit_deactivate_static_stub(test, vfe_pix_frame_to_device);
	dev_set_drvdata(dev, t);
	dev->coherent_dma_mask = DMA_BIT_MASK(64);
	dev->dma_mask = &dev->coherent_dma_mask;
	set_dma_ops(dev, &pix_test_dma_ops);
	t->dma_next = PIX_TEST_DMA(0);
	t->dma_sync_nents = 1;
}

static void *pix_test_dma_vmap_fail(struct device *dev, size_t size,
				  struct sg_table *sgt)
{
	struct pix_test *t = dev_get_drvdata(dev);

	t->dma_vmaps++;
	t->dma_vmap_size = size;
	if (sgt->nents != 1 || sg_page(sgt->sgl) != t->dma_alloc[0].page)
		t->dma_errors++;
	return NULL;
}

/* Exercises the production allocation/sync/free and the real DMA API. */
static void pix_test_dma_frame_lifetime(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_frame frame = {};
	size_t size = PAGE_SIZE + 17;
	int ret;

	pix_test_real_dma(test);
	ret = vfe_pix_frame_alloc(&t->vfe, size, &frame);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_PTR_EQ(test, frame.cpu, page_address(t->dma_alloc[0].page));
	KUNIT_EXPECT_NOT_NULL(test, frame.sgt);
	KUNIT_EXPECT_EQ(test, sg_dma_address(frame.sgt->sgl), frame.dma);
	KUNIT_EXPECT_EQ(test, sg_dma_len(frame.sgt->sgl), PAGE_ALIGN(size));
	vfe_pix_frame_to_device(&t->vfe, size, &frame);
	vfe_pix_frame_to_cpu(&t->vfe, size, &frame);
	vfe_pix_frame_to_device(&t->vfe, size, &frame);
	vfe_pix_frame_free(&t->vfe, size, &frame);
	KUNIT_EXPECT_EQ(test, t->dma_attempts, 1);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 1);
	KUNIT_EXPECT_EQ(test, t->dma_cpu_syncs, 1);
	KUNIT_EXPECT_EQ(test, t->dma_device_syncs, 2);
	KUNIT_EXPECT_EQ(test, t->dma_errors, 0);
}

static void pix_test_dma_alloc_failure(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_frame frame = {};

	pix_test_real_dma(test);
	KUNIT_EXPECT_EQ(test, vfe_pix_frame_alloc(&t->vfe, 0, &frame), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->dma_attempts, 0);
	t->dma_fail_at = 1;
	KUNIT_EXPECT_EQ(test, vfe_pix_frame_alloc(&t->vfe, PAGE_SIZE, &frame), -ENOMEM);
	KUNIT_EXPECT_NULL(test, frame.cpu);
	KUNIT_EXPECT_NULL(test, frame.sgt);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 0);
	KUNIT_EXPECT_EQ(test, t->dma_device_syncs, 0);
}

static void pix_test_dma_sync_original_segments(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct device *dev = t->camss.dev;
	struct scatterlist sg[2];
	struct sg_table sgt = { .sgl = sg, .orig_nents = 2, .nents = 2 };
	struct vfe_pix_frame frame = { .sgt = &sgt };
	struct page *pages[2] = {};
	dma_addr_t dma[2];
	unsigned int i;
	int ret;

	pix_test_real_dma(test);
	t->dma_sync_nents = 2;
	sg_init_table(sg, ARRAY_SIZE(sg));
	for (i = 0; i < ARRAY_SIZE(pages); i++) {
		pages[i] = pix_test_dma_alloc_pages(dev, PAGE_SIZE, &dma[i],
						  DMA_FROM_DEVICE, GFP_KERNEL);
		KUNIT_EXPECT_NOT_NULL(test, pages[i]);
		if (!pages[i])
			goto free_pages;
		sg_set_page(&sg[i], pages[i], PAGE_SIZE, 0);
	}
	ret = dma_map_sgtable(dev, &sgt, DMA_FROM_DEVICE, 0);
	KUNIT_EXPECT_EQ(test, ret, 0);
	if (ret)
		goto free_pages;
	KUNIT_EXPECT_EQ(test, sgt.nents, 1);
	KUNIT_EXPECT_EQ(test, sgt.orig_nents, 2);
	frame.cpu = vmap(pages, ARRAY_SIZE(pages), VM_MAP, PAGE_KERNEL);
	KUNIT_EXPECT_NOT_NULL(test, frame.cpu);
	if (!frame.cpu)
		goto unmap;
	/* Only the first entry describes the merged device-visible segment. */
	vfe_pix_frame_to_device(&t->vfe, 2 * PAGE_SIZE, &frame);
	vfe_pix_frame_to_cpu(&t->vfe, 2 * PAGE_SIZE, &frame);
	vfe_pix_frame_to_device(&t->vfe, 2 * PAGE_SIZE, &frame);
	KUNIT_EXPECT_EQ(test, t->dma_cpu_syncs, 1);
	KUNIT_EXPECT_EQ(test, t->dma_device_syncs, 2);
	vunmap(frame.cpu);
unmap:
	dma_unmap_sgtable(dev, &sgt, DMA_FROM_DEVICE, 0);
	KUNIT_EXPECT_EQ(test, t->dma_unmaps, 1);
free_pages:
	for (i = 0; i < ARRAY_SIZE(pages); i++)
		if (pages[i])
			pix_test_dma_free_pages(dev, PAGE_SIZE, pages[i], dma[i], DMA_FROM_DEVICE);
	KUNIT_EXPECT_EQ(test, t->dma_errors, 0);
}

static void pix_test_dma_vmap_failure(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_frame frame = {};
	size_t size = PAGE_SIZE + 17;

	pix_test_real_dma(test);
	kunit_activate_static_stub(test, vfe_pix_frame_vmap, pix_test_dma_vmap_fail);
	KUNIT_EXPECT_EQ(test, vfe_pix_frame_alloc(&t->vfe, size, &frame), -ENOMEM);
	KUNIT_EXPECT_NULL(test, frame.cpu);
	KUNIT_EXPECT_NULL(test, frame.sgt);
	KUNIT_EXPECT_EQ(test, t->dma_vmaps, 1);
	KUNIT_EXPECT_EQ(test, t->dma_vmap_size, size);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 1);
	KUNIT_EXPECT_EQ(test, t->dma_device_syncs, 0);
	KUNIT_EXPECT_EQ(test, t->dma_errors, 0);
}

static void pix_test_dma_ring_unwind(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_frame frame[VFE_PIX_STAGING_NUM + 1] = {};
	unsigned int i;

	pix_test_real_dma(test);
	t->dma_fail_at = 3;
	KUNIT_EXPECT_EQ(test, vfe_pix_ring_alloc(&t->vfe, frame, PAGE_SIZE + 17), -ENOMEM);
	KUNIT_EXPECT_EQ(test, t->dma_attempts, 3);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 2);
	KUNIT_EXPECT_EQ(test, t->dma_device_syncs, 2);
	KUNIT_EXPECT_EQ(test, t->dma_errors, 0);
	for (i = 0; i < ARRAY_SIZE(frame); i++) {
		KUNIT_EXPECT_NULL(test, frame[i].cpu);
		KUNIT_EXPECT_NULL(test, frame[i].sgt);
	}
}

static void pix_test_dma_address_range(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_frame frame = {};

	pix_test_real_dma(test);
	if (sizeof(dma_addr_t) < sizeof(u64))
		kunit_skip(test, "64-bit DMA addresses unavailable");
	t->dma_next = (dma_addr_t)BIT_ULL(32);
	KUNIT_EXPECT_EQ(test, vfe_pix_frame_alloc(&t->vfe, PAGE_SIZE, &frame), -EOVERFLOW);
	t->dma_next = U32_MAX - PAGE_SIZE / 2;
	KUNIT_EXPECT_EQ(test, vfe_pix_frame_alloc(&t->vfe, PAGE_SIZE, &frame), -EOVERFLOW);
	KUNIT_EXPECT_NULL(test, frame.cpu);
	KUNIT_EXPECT_NULL(test, frame.sgt);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 2);
	t->dma_next = BIT_ULL(32) - PAGE_SIZE;
	KUNIT_ASSERT_EQ(test, vfe_pix_frame_alloc(&t->vfe, PAGE_SIZE, &frame), 0);
	KUNIT_EXPECT_EQ(test, (u64)frame.dma, BIT_ULL(32) - PAGE_SIZE);
	vfe_pix_frame_free(&t->vfe, PAGE_SIZE, &frame);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 3);
	KUNIT_EXPECT_EQ(test, t->dma_errors, 0);
}

static void pix_test_dma_quarantine_owns_tables(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_pix_frame frame[VFE_PIX_STAGING_NUM + 1] = {};
	struct vfe_pix_ring *ring = pix_img(t);
	struct vfe_pix_quarantine *q;
	unsigned int i;
	int ret;

	pix_test_real_dma(test);
	ret = vfe_pix_ring_alloc(&t->vfe, frame, PAGE_SIZE + 17);
	KUNIT_ASSERT_EQ(test, ret, 0);
	vfe_pix_ring_start(&t->vfe, ring, &vfe_pix_image_ops,
			   &pix_line(t)->output.pending_bufs, frame, PAGE_SIZE + 17);
	vfe_pix_release_frames(&t->vfe, ring, true);
	q = pix_test_quarantine(t);
	KUNIT_EXPECT_NOT_NULL(test, q);
	KUNIT_EXPECT_EQ(test, t->dma_frees, 0);
	if (q) {
		KUNIT_EXPECT_EQ(test, q->size, PAGE_SIZE + 17);
		for (i = 0; i < ARRAY_SIZE(frame); i++) {
			KUNIT_EXPECT_PTR_EQ(test, q->frame[i].sgt, frame[i].sgt);
			KUNIT_EXPECT_PTR_EQ(test, q->frame[i].cpu, frame[i].cpu);
			KUNIT_EXPECT_EQ(test, q->frame[i].dma, frame[i].dma);
			KUNIT_EXPECT_NULL(test, ring->frame[i].sgt);
		}
	}
	/* Test-only cleanup: these fake DMA operations have no hardware writer. */
	vfe_pix_frames_free(&t->vfe, frame, PAGE_SIZE + 17);
	KUNIT_EXPECT_EQ(test, t->dma_frees, VFE_PIX_STAGING_NUM + 1);
	KUNIT_EXPECT_EQ(test, t->dma_errors, 0);
}

static void pix_baf_fixture(struct camss_params_baf *p)
{
	static const u16 horizontal[] = {
		1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
	};
	static const u16 vertical[] = {
		31, 32, 33, 34, 35, 36, 37, 38, 39, 40,
	};
	/* A52 stock coring LUT (decoded IFE buffers): 0 0x03081040 0x0b247144 0x40d */
	static const u8 coring[] = {
		0, 0, 0, 0, 0, 0, 1, 1, 2, 3, 4, 5, 7, 9, 11, 13, 16,
	};
	unsigned int i;

	memset(p, 0, sizeof(*p));
	p->header.type = CAMSS_PARAMS_BAF_EXPERIMENTAL;
	p->header.size = sizeof(*p);
	p->header.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;
	p->frame_tag = 0x1122334455667788ULL;
	p->left = 1008;
	p->top = 756;
	p->width = 2015;
	p->height = 751;
	p->g_sel = 0;
	p->gamma_en = 1;
	p->ch_y = 1;
	p->y_q11[0] = 435;
	p->y_q11[1] = 1465;
	p->y_q11[2] = 148;
	for (i = 0; i < ARRAY_SIZE(horizontal); i++) {
		p->horizontal.coefficient[i] = horizontal[i];
		p->vertical.coefficient[i] = vertical[i];
	}
	p->horizontal.shift = 3;
	p->vertical.shift = 5;
	p->h_coring.threshold = 1182;
	p->v_coring.threshold = 2000;
	p->h_coring.gain = 16;
	p->v_coring.gain = 17;
	for (i = 0; i < ARRAY_SIZE(p->h_coring.index); i++) {
		p->h_coring.index[i] = coring[i];
		p->v_coring.index[i] = coring[i];
	}
	/* Identity 14-bit knots with a 512 delta, as CamX packs a linear LUT. */
	for (i = 0; i < CAMSS_BAF_GAMMA_ENTRIES; i++)
		p->gamma[i] = i * 512 | 512 << 14;
}

static void pix_test_baf_parse_and_program(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct camss_params_baf input;
	struct vfe_baf_config config;
	unsigned int i;

	pix_baf_fixture(&input);
	KUNIT_ASSERT_EQ(test, sizeof(struct camss_params_baf_filter), (size_t)24);
	KUNIT_ASSERT_EQ(test, sizeof(struct camss_params_baf_coring), (size_t)32);
	KUNIT_ASSERT_EQ(test, sizeof(input), (size_t)280);
	KUNIT_ASSERT_EQ(test, sizeof(struct camss_stats_baf), (size_t)80);
	KUNIT_ASSERT_EQ(test, vfe_baf_parse(&config, &input), 0);
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), 0);
	KUNIT_EXPECT_EQ(test, config.reg[0], 0x220au);
	KUNIT_EXPECT_EQ(test, config.reg[1], 1465u << 16 | 435);
	KUNIT_EXPECT_EQ(test, config.reg[2], 148u);
	KUNIT_EXPECT_EQ(test, config.reg[7], 0x00020001u);
	KUNIT_EXPECT_EQ(test, config.reg[8], 0x00040003u);
	KUNIT_EXPECT_EQ(test, config.reg[9], 0x00060005u);
	KUNIT_EXPECT_EQ(test, config.reg[10], 0x00080007u);
	KUNIT_EXPECT_EQ(test, config.reg[11], 0x000a0009u);
	KUNIT_EXPECT_EQ(test, config.reg[23], 0x0020001fu);
	KUNIT_EXPECT_EQ(test, config.reg[24], 0x00220021u);
	KUNIT_EXPECT_EQ(test, config.reg[25], 0x00240023u);
	KUNIT_EXPECT_EQ(test, config.reg[110], 0x00260025u);
	KUNIT_EXPECT_EQ(test, config.reg[111], 0x00280027u);
	KUNIT_EXPECT_EQ(test, config.reg[26], 3 | 5 << 16);
	KUNIT_EXPECT_EQ(test, config.reg[27], 1182u);
	KUNIT_EXPECT_EQ(test, config.reg[28], 0u);
	KUNIT_EXPECT_EQ(test, config.reg[29], 0x03081040u);
	KUNIT_EXPECT_EQ(test, config.reg[30], 0x0b247144u);
	KUNIT_EXPECT_EQ(test, config.reg[31], 0x40du);
	KUNIT_EXPECT_EQ(test, config.reg[37], 2000u);
	KUNIT_EXPECT_EQ(test, config.reg[39], 0x03081040u);
	KUNIT_EXPECT_EQ(test, config.reg[40], 0x0b247144u);
	KUNIT_EXPECT_EQ(test, config.reg[41], 0x40du);
	KUNIT_EXPECT_EQ(test, config.reg[42], 16u);
	KUNIT_EXPECT_EQ(test, config.reg[43], 17u);

	writel(0x10, t->vfe.base + VFE_MODULE_STATS_EN);
	vfe_baf_frame(&t->vfe, 4032, 3024);
	vfe_baf_registers(&t->vfe, &config, 0);
	vfe_baf_upload(&t->vfe, &config, 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ae4), 0x220au);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ae8), 1465u << 16 | 435);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0aec), 148u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b00), 0x00020001u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b04), 0x00040003u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b08), 0x00060005u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b0c), 0x00080007u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b10), 0x000a0009u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b40), 0x0020001fu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b44), 0x00220021u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b48), 0x00240023u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0c9c), 0x00260025u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ca0), 0x00280027u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ca4), 128 | 32 << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ca8), 3904 | 2992 << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b4c), 3 | 5 << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b50), 1182u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b78), 2000u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b8c), 16u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b90), 17u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b60), 0x40du);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b94), 2015 | 1007 << 16);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b98), 0x30040000u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ba4), 2015u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ba8), 0u);
	/* vfe_pix_enable() owns STATS_EN; programming leaves it alone. */
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN), 0x10u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DMI_CFG), 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DMI_DATA_LO), input.gamma[31]);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DMI_DATA_HI), 0u);

	for (i = 0; i < CAMSS_BAF_GAMMA_ENTRIES; i++)
		KUNIT_EXPECT_EQ(test, config.gamma[i], input.gamma[i]);
}

static void pix_test_dmi_select(struct vfe_device *vfe, u32 ram)
{
	struct pix_test *t = kunit_get_current_test()->priv;

	if (t->dmi_selects < ARRAY_SIZE(t->dmi_ram))
		t->dmi_ram[t->dmi_selects] = ram;
	t->dmi_selects++;
}

static void pix_test_dmi64_write(struct vfe_device *vfe, u32 lo, u32 hi)
{
	struct pix_test *t = kunit_get_current_test()->priv;

	if (t->dmi64_writes < ARRAY_SIZE(t->dmi64) && t->dmi_selects &&
	    t->dmi_selects <= ARRAY_SIZE(t->dmi_ram)) {
		t->dmi64[t->dmi64_writes].ram = t->dmi_ram[t->dmi_selects - 1];
		t->dmi64[t->dmi64_writes].value = (u64)hi << 32 | lo;
	}
	t->dmi64_writes++;
}

/* The tables of \a config all went to \a bank: tag, window and end, then the gamma. */
static void pix_test_baf_tables(struct kunit *test, const struct vfe_baf_config *config, u8 bank)
{
	struct pix_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, t->dmi_selects, 2u);
	KUNIT_EXPECT_EQ(test, t->dmi_ram[0], 0x40u + bank);
	KUNIT_EXPECT_EQ(test, t->dmi_ram[1], 0x42u + bank);
	KUNIT_ASSERT_EQ(test, t->dmi64_writes, 3u);
	KUNIT_EXPECT_EQ(test, t->dmi64[0].ram, 0x40u + bank);
	KUNIT_EXPECT_EQ(test, t->dmi64[0].value, config->frame_tag);
	KUNIT_EXPECT_EQ(test, t->dmi64[1].ram, 0x40u + bank);
	KUNIT_EXPECT_EQ(test, t->dmi64[1].value,
			1008ULL << 41 | 756ULL << 27 | 2015ULL << 14 | 751);
	KUNIT_EXPECT_EQ(test, t->dmi64[2].value, 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DMI_DATA_LO), config->gamma[31]);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_DMI_CFG), 0u);
	t->dmi_selects = 0;
	t->dmi64_writes = 0;
}

/* A live update fills and selects the bank it is given, and leaves the frame setup alone. */
static void pix_test_baf_live(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_device *vfe = &t->vfe;
	struct vfe_line *line = pix_line(t);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	static struct camss_params_baf input;

	KUNIT_ASSERT_NOT_NULL(test, config);
	pix_baf_fixture(&input);
	vfe_params_defaults(config);
	config->mask = VFE_PARAMS_BAF;
	KUNIT_ASSERT_EQ(test, vfe_baf_parse(&config->baf, &input), 0);
	writel(0x55aa, vfe->base + 0x0ca8);
	writel(0x14, vfe->base + VFE_MODULE_STATS_EN);
	line->output.pix.sof_sequence = 1;
	writel(1, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);

	kunit_activate_static_stub(test, vfe_baf_dmi_select, pix_test_dmi_select);
	kunit_activate_static_stub(test, vfe_dmi64_write, pix_test_dmi64_write);
	vfe170_params_upload(line, config, BIT(VFE_BANK_BAF));
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ae4), 0u);
	pix_test_baf_tables(test, &config->baf, 1);
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, BIT(VFE_BANK_BAF)), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ae4), 0x1220eu);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b50), 1182u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b78), 2000u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ca8), 0x55aau);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN), 0x14u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_REG_UPDATE_CMD), BIT(0));

	config->baf.reg[27] = 3000;
	config->baf.frame_tag++;
	config->baf.gamma[31]--;
	vfe170_params_upload(line, config, 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ae4), 0x1220eu);
	pix_test_baf_tables(test, &config->baf, 0);
	KUNIT_ASSERT_EQ(test, vfe170_params_commit(line, config, 0), 0);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0ae4), 0x220au);
	KUNIT_EXPECT_EQ(test, pix_reg(t, 0x0b50), 3000u);
}

static void pix_test_baf_invalid_inputs(struct kunit *test)
{
	struct camss_params_baf input;
	struct vfe_baf_config config;

	pix_baf_fixture(&input);
	input.y_q11[1] = 0x1000;
	KUNIT_EXPECT_EQ(test, vfe_baf_parse(&config, &input), -ERANGE);
	pix_baf_fixture(&input);
	input.horizontal.shift = 16;
	KUNIT_EXPECT_EQ(test, vfe_baf_parse(&config, &input), -ERANGE);
	pix_baf_fixture(&input);
	input.h_coring.threshold = 0x20000;
	KUNIT_EXPECT_EQ(test, vfe_baf_parse(&config, &input), -ERANGE);
	pix_baf_fixture(&input);
	input.gamma[10] |= BIT(28);
	KUNIT_EXPECT_EQ(test, vfe_baf_parse(&config, &input), -ERANGE);
	input.gamma_en = 0;
	KUNIT_EXPECT_EQ(test, vfe_baf_parse(&config, &input), 0);
	KUNIT_EXPECT_EQ(test, config.reg[0] & BIT(1), 0u);
	KUNIT_EXPECT_EQ(test, config.gamma[10], 0u);
	pix_baf_fixture(&input);
	input._pad2 = 1;
	KUNIT_EXPECT_EQ(test, vfe_baf_parse(&config, &input), -EINVAL);

	pix_baf_fixture(&input);
	KUNIT_ASSERT_EQ(test, vfe_baf_parse(&config, &input), 0);
	config.left = 1007;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), -ERANGE);
	config.left = 1008;
	config.width = 2016;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), -ERANGE);
	config.width = 2015;
	config.left = 152;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), 0);
	config.left = 150;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), -ERANGE);
	config.width = 219;
	config.left = 3788;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), 0);
	config.left = 3790;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), -ERANGE);
	config.width = 2015;
	config.left = 1008;
	config.top = 3020;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), -ERANGE);
	config.left = 1008;
	config.top = 756;
	config.width = 2017;
	KUNIT_EXPECT_EQ(test, vfe_baf_check(&config, 4032, 3024), -ERANGE);
}

static void pix_test_baf_optional(struct kunit *test)
{
	struct pix_test *t = test->priv;
	struct vfe_line *line = pix_line(t);

	/*
	 * titan170_baf without a startup BAF block streams the other stats.
	 * A stale BAF state from an earlier stream must not leak into this one.
	 */
	t->ack_reset = true;
	vfe170_baf = true;
	vfe170_bhist = true;
	line->params.active.mask |= VFE_PARAMS_BAF;
	line->stats.baf_on = true;
	KUNIT_ASSERT_EQ(test, pix_start(t, line), 0);
	KUNIT_EXPECT_FALSE(test, line->stats.baf_on);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_MODULE_STATS_EN) & BIT(2), 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_WM_CFG(VFE_BAF_WM)), 0u);
	KUNIT_EXPECT_EQ(test, pix_reg(t, VFE_BUS_COMP_MASK(VFE_STATS_COMP_GRP)) &
			BIT(VFE_BAF_WM), 0u);
	KUNIT_EXPECT_EQ(test, pix_stop(t, line), 0);
	KUNIT_EXPECT_EQ(test, t->frees, t->allocs);
}

static void pix_test_baf_serialization(struct kunit *test)
{
	static const struct vb2_mem_ops memops = { .vaddr = bhist_test_vaddr };
	struct pix_test *t = test->priv;
	static struct camss_params_baf input;
	static struct vfe_baf_config config;
	struct vb2_queue queue = { .mem_ops = &memops };
	struct camss_buffer buf = {};
	struct vfe_pix_frame frame = {};
	struct vfe_pix_ring ring = { .line = pix_line(t) };
	struct vfe_bhist_buffer *dst;
	struct camss_stats_baf *baf;
	u8 *raw, *baf_data;
	u64 q0, q1, q2, q3;

	vfe170_baf = true;
	vfe170_bhist = true;
	vfe170_baf_window = true;
	raw = kunit_kzalloc(test, vfe_stats_dma_size(), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, raw);
	pix_baf_fixture(&input);
	KUNIT_ASSERT_EQ(test, vfe_baf_parse(&config, &input), 0);
	q0 = 0x12345 | 678ULL << 39 | 1ULL << 63;
	q1 = 0xabcde | 7ULL << 54;
	q2 = 0x23456 | 890ULL << 39;
	q3 = 0xbcdef;
	baf_data = raw + VFE_BAF_OFFSET;
	put_unaligned_le64(0x1122334455667788ULL, baf_data);
	put_unaligned_le64(q0, baf_data + 8);
	put_unaligned_le64(q1, baf_data + 16);
	put_unaligned_le64(q2, baf_data + 24);
	put_unaligned_le64(q3, baf_data + 32);
	frame.cpu = raw;
	dst = kunit_kmalloc(test, vfe_stats_payload_size(), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	buf.vb.vb2_buf.vb2_queue = &queue;
	buf.vb.vb2_buf.num_planes = 1;
	buf.vb.vb2_buf.planes[0].mem_priv = dst;
	buf.vb.vb2_buf.planes[0].length = vfe_stats_payload_size();
	pix_line(t)->stats.baf = config;
	pix_line(t)->stats.baf_on = true;
	pix_line(t)->stats.bg_mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10;
	KUNIT_EXPECT_TRUE(test, vfe170_baf);
	KUNIT_EXPECT_EQ(test, vfe_stats_dma_size(), VFE_STATS_DMA_SIZE + VFE_BAF_DMA_SIZE);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(frame.cpu + VFE_BAF_OFFSET),
			0x1122334455667788ULL);
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(&buf.vb.vb2_buf, 0),
			vfe_stats_payload_size());
	KUNIT_EXPECT_EQ(test, sizeof(*baf), VFE_BAF_BLOCK_SIZE);
	baf = (void *)dst + vfe_stats_payload_size() - VFE_BAF_BLOCK_SIZE;
	KUNIT_EXPECT_EQ(test, baf->header.type, CAMSS_STATS_BAF_EXPERIMENTAL);
	KUNIT_EXPECT_EQ(test, baf->header.size, VFE_BAF_BLOCK_SIZE);
	KUNIT_EXPECT_EQ(test, baf->frame_tag, 0x1122334455667788ULL);
	KUNIT_EXPECT_EQ(test, baf->left, config.left);
	KUNIT_EXPECT_EQ(test, baf->top, config.top);
	KUNIT_EXPECT_EQ(test, baf->width, config.width);
	KUNIT_EXPECT_EQ(test, baf->height, config.height);
	KUNIT_EXPECT_EQ(test, baf->region, 1u);
	KUNIT_EXPECT_EQ(test, baf->region_id, 7u);
	KUNIT_EXPECT_EQ(test, baf->h_num, 678u);
	KUNIT_EXPECT_EQ(test, baf->v_num, 890u);
	KUNIT_EXPECT_EQ(test, baf->h_sum, 0x12345u);
	KUNIT_EXPECT_EQ(test, baf->h_sharpness, 0xabcdeu);
	KUNIT_EXPECT_EQ(test, baf->v_sum, 0x23456u);
	KUNIT_EXPECT_EQ(test, baf->v_sharpness, 0xbcdefu);
	/* A later setup: its window is not known. */
	put_unaligned_le64(1, baf_data);
	KUNIT_EXPECT_EQ(test, vfe_baf_serialize(baf, baf_data, &config,
						MEDIA_BUS_FMT_SGRBG10_1X10), 0);
	KUNIT_EXPECT_EQ(test, baf->frame_tag, 1ULL);
	KUNIT_EXPECT_EQ(test, baf->left | baf->top | baf->width | baf->height, 0);
	q1 |= BIT(53);
	put_unaligned_le64(q1, baf_data + 16);
	memset(baf, 0xa5, sizeof(*baf));
	KUNIT_EXPECT_EQ(test, vfe_baf_serialize(baf, baf_data, &config,
						MEDIA_BUS_FMT_SGRBG10_1X10), -EILSEQ);
	KUNIT_EXPECT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), -EILSEQ);

	/* Stream without BAF: the payload ends before the BAF block. */
	pix_line(t)->stats.baf_on = false;
	memset(dst, 0xa5, vfe_stats_payload_size());
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), 0);
	KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(&buf.vb.vb2_buf, 0),
			vfe_stats_payload_size() - VFE_BAF_BLOCK_SIZE);
	KUNIT_EXPECT_EQ(test, dst->data_size,
			vfe_stats_payload_size() - VFE_BAF_BLOCK_SIZE - 8);
	buf.vb.vb2_buf.planes[0].length--;
	KUNIT_EXPECT_EQ(test, vfe_bhist_copy(NULL, &ring, &frame, &buf), -EINVAL);
}

static struct kunit_case pix_test_cases[] = {
	KUNIT_CASE(pix_test_baf_parse_and_program),
	KUNIT_CASE(pix_test_baf_live),
	KUNIT_CASE(pix_test_baf_invalid_inputs),
	KUNIT_CASE(pix_test_baf_optional),
	KUNIT_CASE(pix_test_baf_serialization),
	KUNIT_CASE(pix_test_dma_frame_lifetime),
	KUNIT_CASE(pix_test_dma_sync_original_segments),
	KUNIT_CASE(pix_test_dma_alloc_failure),
	KUNIT_CASE(pix_test_dma_vmap_failure),
	KUNIT_CASE(pix_test_dma_ring_unwind),
	KUNIT_CASE(pix_test_dma_address_range),
	KUNIT_CASE(pix_test_dma_quarantine_owns_tables),
	KUNIT_CASE(pix_test_stock_stats_lifetime),
	KUNIT_CASE(pix_test_stock_stats_gate),
	KUNIT_CASE(pix_test_stock_tlbg_lifetime),
	KUNIT_CASE(pix_test_stock_tlbg_serialization),
	KUNIT_CASE(pix_test_stock_stats_serialization),
	KUNIT_CASE(pix_test_top_error_stops_clients),
	KUNIT_CASE(pix_test_bls_registers),
	KUNIT_CASE(pix_test_demux_registers),
	KUNIT_CASE(pix_test_bpc_registers),
	KUNIT_CASE(pix_test_gtm_bank_and_enable),
	KUNIT_CASE(pix_test_abf_registers_and_lut),
	KUNIT_CASE(pix_test_lsc_registers),
	KUNIT_CASE(pix_test_stock_scaler_and_replay),
	KUNIT_CASE(pix_test_iq_replay_dmi64_halves),
	KUNIT_CASE(pix_test_ds_stock_registers),
	KUNIT_CASE(pix_test_bg_registers_and_lifetime),
	KUNIT_CASE(pix_test_bg_mode_gate),
	KUNIT_CASE(pix_test_bg_tintless),
	KUNIT_CASE(pix_test_bg_pixel_geometry),
	KUNIT_CASE(pix_test_bg_source_qualification),
	KUNIT_CASE(pix_test_bg_order),
	KUNIT_CASE(pix_test_bg_serialization),
	KUNIT_CASE(pix_test_bhist_serialization),
	KUNIT_CASE(pix_test_bhist_order),
	KUNIT_CASE(pix_test_bhist_area),
	KUNIT_CASE(pix_test_bhist_missing_done),
	KUNIT_CASE(pix_test_bhist_duplicate_done),
	KUNIT_CASE(pix_test_bhist_alloc_unwind),
	KUNIT_CASE(pix_test_bhist_quarantine),
	KUNIT_CASE(pix_test_two_ring_consumers),
	KUNIT_CASE(pix_test_two_ring_stats_copy_stalls),
	KUNIT_CASE(pix_test_two_ring_image_copy_stalls),
	KUNIT_CASE(pix_test_two_ring_stop_during_copy),
	KUNIT_CASE(pix_test_two_ring_failed_reset_during_copy),
	KUNIT_CASE(pix_test_two_ring_reset_unconfirmed),
	KUNIT_CASE(pix_test_two_ring_frame_error),
	KUNIT_CASE(pix_test_two_ring_fault_fails_closed),
	KUNIT_CASE(pix_test_two_ring_alloc_unwind),
	KUNIT_CASE(pix_test_diag_counter_observation),
	KUNIT_CASE(pix_test_pix_then_rdi),
	KUNIT_CASE(pix_test_pix_stop_loses_rdi),
	KUNIT_CASE(pix_test_rdi_then_pix),
	KUNIT_CASE(pix_test_cpu_latency_disabled),
	KUNIT_CASE(pix_test_rdi_stop_uses_addresses),
	KUNIT_CASE(pix_test_lite_rdi_stop_uses_addresses),
	KUNIT_CASE(pix_test_rdi_stop_unacknowledged),
	KUNIT_CASE(pix_test_arm_driver_frames),
	KUNIT_CASE(pix_test_copy_order_and_starvation),
	KUNIT_CASE(pix_test_copy_size),
	KUNIT_CASE(pix_test_frame_error),
	KUNIT_CASE(pix_test_no_reuse_during_copy),
	KUNIT_CASE(pix_test_stop_during_copy),
	KUNIT_CASE(pix_test_start_unwind_and_retry),
	KUNIT_CASE(pix_test_start_failures),
	KUNIT_CASE(pix_test_reset_polled),
	KUNIT_CASE(pix_test_reset_matches_stock),
	KUNIT_CASE(pix_test_reset_stale_ack),
	KUNIT_CASE(pix_test_reset_stuck_ack),
	KUNIT_CASE(pix_test_bus_fault_fails_closed),
	KUNIT_CASE(pix_test_rdi_start_after_fault),
	KUNIT_CASE(pix_test_wm_overflow_masked),
	KUNIT_CASE(pix_test_reset_unconfirmed),
	KUNIT_CASE(pix_test_token_and_generation),
	KUNIT_CASE(pix_test_same_snapshot_counted),
	KUNIT_CASE(pix_test_same_snapshot_double_count_fails),
	KUNIT_CASE(pix_test_done_after_next_count),
	KUNIT_CASE(pix_test_frame_sync_events),
	KUNIT_CASE(pix_test_done_without_sof),
	KUNIT_CASE(pix_test_unretired_at_sof_fails_closed),
	KUNIT_CASE(pix_test_missed_sof),
	KUNIT_CASE(pix_test_lost_done_and_sof_fails_closed),
	KUNIT_CASE(pix_test_counter_first_phase),
	KUNIT_CASE(pix_test_counter_sof_faults),
	KUNIT_CASE(pix_test_counter_done_faults),
	KUNIT_CASE(pix_test_counter_wrap),
	KUNIT_CASE(pix_test_counter_restart),
	KUNIT_CASE(pix_test_counter_upper_bytes),
	KUNIT_CASE(pix_test_counter_trace_off),
	KUNIT_CASE(pix_test_lost_done_and_sof_at_wrap),
	KUNIT_CASE(pix_test_counter_255_frame_alias),
	{}
};

static struct kunit_suite pix_test_suite = {
	.name = "camss-vfe170-pix",
	.init = pix_test_init,
	.exit = pix_test_exit,
	.test_cases = pix_test_cases,
};

kunit_test_suite(pix_test_suite);
