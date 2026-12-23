// SPDX-License-Identifier: GPL-2.0
/* PIX ring slots and per-stream DS outputs; included by camss-vfe-17x.c */
#include <kunit/test.h>
#include <media/v4l2-ctrls.h>

static void pix_direct_slots(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct vfe_pix_ring *ring = kunit_kzalloc(test, sizeof(*ring), GFP_KERNEL);
	struct camss_buffer *bufs = kunit_kcalloc(test, 2, sizeof(*bufs), GFP_KERNEL);
	LIST_HEAD(queued);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	KUNIT_ASSERT_NOT_NULL(test, ring);
	KUNIT_ASSERT_NOT_NULL(test, bufs);
	spin_lock_init(&vfe->output_lock);
	ring->ops = &vfe_pix_direct_ops;
	ring->bufs = &queued;
	ring->free = GENMASK(VFE_PIX_STAGING_NUM - 1, 0);
	for (i = 0; i < 2; i++) {
		bufs[i].addr[0] = 0x100000 * (i + 1);
		list_add_tail(&bufs[i].queue, &queued);
	}

	/* queue order, the buffer's own address in the slot */
	KUNIT_EXPECT_EQ(test, vfe_pix_take_frame(ring), 0);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[0].buf, &bufs[0]);
	KUNIT_EXPECT_EQ(test, ring->frame[0].dma, bufs[0].addr[0]);
	KUNIT_EXPECT_EQ(test, vfe_pix_take_frame(ring), 1);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[1].buf, &bufs[1]);

	/* starved: the drop frame, and the free slot stays free */
	KUNIT_EXPECT_EQ(test, vfe_pix_take_frame(ring), VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, ring->free, BIT(2));

	/* stop: every buffer in a slot is back on the queue, once */
	vfe_pix_release_bufs(vfe, ring, false);
	vfe_pix_release_bufs(vfe, ring, false);
	KUNIT_EXPECT_EQ(test, list_count_nodes(&queued), 2);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[0].buf, NULL);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[1].buf, NULL);
}

static void *pix_stub_alloc(struct vfe_device *vfe, size_t size, dma_addr_t *dma)
{
	struct kunit *test = kunit_get_current_test();

	*dma = 0x10000000;
	return kunit_kzalloc(test, 8, GFP_KERNEL);
}

static void pix_stub_free(struct vfe_device *vfe, size_t size, struct vfe_pix_frame *f)
{
}

static void pix_stub_sync(struct vfe_device *vfe, size_t size, struct vfe_pix_frame *f)
{
}

static void pix_format(struct vfe_line *line, u32 ow, u32 oh, u32 sizeimage)
{
	struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;

	line->fmt[MSM_VFE_PAD_SINK].width = 4624;
	line->fmt[MSM_VFE_PAD_SINK].height = 3468;
	line->fmt[MSM_VFE_PAD_SINK].code = MEDIA_BUS_FMT_SGRBG10_1X10;
	line->fmt[MSM_VFE_PAD_SRC].width = ow;
	line->fmt[MSM_VFE_PAD_SRC].height = oh;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->num_planes = 1;
	pix->width = ow;
	pix->height = oh;
	pix->plane_fmt[0].bytesperline = ow;
	pix->plane_fmt[0].sizeimage = sizeimage;
}

/* Start a PIX stream of @ow x @oh on @vfe, check what it programs, stop it */
static void pix_stream(struct kunit *test, struct vfe_device *vfe, u32 ow, u32 oh,
		       u32 sizeimage, bool ds)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	u32 mask = BIT(VFE_PIX_WM_Y) | BIT(VFE_PIX_WM_C) |
		   (ds ? BIT(VFE_PIX_WM_DS(0)) | BIT(VFE_PIX_WM_DS(1)) : 0);
	unsigned int i;

	pix_format(line, ow, oh, sizeimage);
	KUNIT_ASSERT_EQ(test, vfe_pix_enable(line), 0);
	KUNIT_EXPECT_EQ(test, line->output.wm_num, ds ? 4 : 2);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_COMP_MASK(VFE_PIX_COMP_GRP)), mask);
	KUNIT_EXPECT_EQ(test, !!(readl(vfe->base + VFE_MODULE_ZOOM_EN) & ZOOM_EN_DS), ds);
	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, !!readl(vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_DS(i))), ds);
		KUNIT_EXPECT_EQ(test, vfe->wm_output_map[VFE_PIX_WM_DS(i)],
				ds ? VFE_LINE_PIX : VFE_LINE_NONE);
		KUNIT_EXPECT_EQ(test, !!line->output.pix.ds_offset[i], ds);
	}
	KUNIT_EXPECT_EQ(test, line->output.pix.ring[VFE_PIX_RING_IMAGE].size,
			ds ? 2557440 : (size_t)ow * oh * 3 / 2);

	/* stop */
	vfe_pix_image_stop(vfe, &line->output.pix.ring[VFE_PIX_RING_IMAGE]);
	for (i = 0; i < line->output.wm_num; i++)
		vfe->wm_output_map[line->output.wm_idx[i]] = VFE_LINE_NONE;
	line->output.state = VFE_OUTPUT_OFF;
}

static void pix_restore_param(void *val)
{
	camss_titan170_pix = !!val;
}

/* A powered VFE with a PIX line over plain memory, and no DMA API */
static struct vfe_device *pix_test_vfe(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct camss *camss = kunit_kzalloc(test, sizeof(*camss), GFP_KERNEL);
	void *regs = kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	struct vfe_subdev_resources *res = kunit_kzalloc(test, sizeof(*res), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, res);
	KUNIT_ASSERT_NOT_NULL(test, vfe);
	KUNIT_ASSERT_NOT_NULL(test, camss);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	kunit_activate_static_stub(test, vfe_pix_frame_alloc, pix_stub_alloc);
	kunit_activate_static_stub(test, vfe_pix_frame_free, pix_stub_free);
	kunit_activate_static_stub(test, vfe_pix_frame_to_device, pix_stub_sync);
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test, pix_restore_param,
				(void *)(unsigned long)camss_titan170_pix));
	res->has_pix = true;
	camss_titan170_pix = true;
	vfe->res = res;
	vfe->camss = camss;
	vfe->base = (void __iomem *)regs;
	spin_lock_init(&vfe->output_lock);
	mutex_init(&vfe->stream_lock);
	for (i = 0; i < ARRAY_SIZE(vfe->wm_output_map); i++)
		vfe->wm_output_map[i] = VFE_LINE_NONE;
	for (i = 0; i < ARRAY_SIZE(vfe->line); i++) {
		vfe->line[i].id = i;
		INIT_LIST_HEAD(&vfe->line[i].output.pending_bufs);
		INIT_LIST_HEAD(&vfe->line[i].subdev.entity.links);
	}
	return vfe;
}

/* The IPE preview's DS outputs do not leak into any other stream */
static void pix_ds_per_stream(struct kunit *test)
{
	struct vfe_device *vfe = pix_test_vfe(test);

	/* plain, IPE preview, then the other users' formats on the same VFE */
	pix_stream(test, vfe, 1440, 1080, 1440 * 1080 * 3 / 2, false);
	pix_stream(test, vfe, 1440, 1080, 2557440, true);
	pix_stream(test, vfe, 1440, 1080, 1440 * 1080 * 3 / 2, false);
	pix_stream(test, vfe, 1920, 1088, 1920 * 1088 * 3 / 2, false);
	pix_stream(test, vfe, 2000, 1128, 2000 * 1128 * 3 / 2, false);
	/* one byte short of both planes: none */
	pix_stream(test, vfe, 1440, 1080, 2557439, false);
}

static u32 pix_params_events;
static unsigned int pix_faults;

static void pix_stub_params_irq(struct vfe_line *line, u64 generation, u32 sequence,
				u64 timestamp, u32 events)
{
	pix_params_events = events;
}

static void pix_stub_fault(struct vfe_line *line)
{
	pix_faults++;
}

static void pix_stub_frame_sync(struct vfe_line *line, u32 sequence)
{
}

static void pix_no_work(struct work_struct *work)
{
}

/* One interrupt while the CAMIF counter reads @count */
static void pix_irq(struct vfe_device *vfe, u32 count, bool sof, bool done, bool stats)
{
	writel(count, vfe->base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	pix_params_events = 0;
	vfe_pix_frame_irq(vfe, sof, done, stats, false, count);
}

/*
 * 1080p30 uses a mode read out in 4-7 ms, so an interrupt served that late
 * reports the start and the end of the same frame at once. It is one good
 * frame, not a lost one; a real loss still stops the stream.
 */
static void pix_late_irq(struct kunit *test)
{
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_pix_staging *st = &line->output.pix;
	struct vfe_pix_ring *img = &st->ring[VFE_PIX_RING_IMAGE];
	struct vfe_pix_ring *stats = &st->ring[VFE_PIX_RING_STATS];

	kunit_activate_static_stub(test, vfe_params_irq, pix_stub_params_irq);
	kunit_activate_static_stub(test, vfe_pix_signal_fault, pix_stub_fault);
	kunit_activate_static_stub(test, vfe_pix_frame_sync, pix_stub_frame_sync);
	pix_faults = 0;
	st->ring[VFE_PIX_RING_IMAGE].line = line;
	st->ring[VFE_PIX_RING_STATS].line = line;
	st->ring[VFE_PIX_RING_IMAGE].ops = &vfe_pix_image_ops;
	st->ring[VFE_PIX_RING_STATS].ops = &vfe_bhist_ops;
	img->free = 0;
	stats->free = 0;
	img->hw[0] = 0;
	img->hw[1] = 1;
	stats->hw[0] = 0;
	stats->hw[1] = 1;
	INIT_WORK(&img->copy_work, pix_no_work);
	INIT_WORK(&stats->copy_work, pix_no_work);
	line->output.state = VFE_OUTPUT_ON;

	/* frame 0, served in time */
	pix_irq(vfe, 1, true, false, false);
	KUNIT_EXPECT_EQ(test, pix_params_events, VFE_PARAMS_IRQ_SOF);
	pix_irq(vfe, 1, false, true, true);
	KUNIT_EXPECT_EQ(test, pix_params_events, VFE_PARAMS_IRQ_END);
	/* frame 1, everything in one late interrupt */
	img->hw[1] = 2;
	pix_irq(vfe, 2, true, true, true);
	KUNIT_EXPECT_EQ(test, pix_params_events, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_END);
	KUNIT_EXPECT_EQ(test, pix_faults, 0);
	KUNIT_ASSERT_EQ(test, img->nready, 2);
	KUNIT_EXPECT_EQ(test, img->frame[img->ready[1]].token.sequence, 1);
	KUNIT_EXPECT_EQ(test, stats->nready, 2);
	KUNIT_EXPECT_FALSE(test, st->tok.valid);
	/* frame 2, the statistics follow alone: the frame ends with them */
	st->late_end = true;
	pix_irq(vfe, 3, true, true, false);
	KUNIT_EXPECT_EQ(test, pix_params_events, VFE_PARAMS_IRQ_SOF);
	pix_irq(vfe, 3, false, false, true);
	KUNIT_EXPECT_EQ(test, pix_params_events, VFE_PARAMS_IRQ_END);
	KUNIT_EXPECT_EQ(test, pix_faults, 0);
	/* frame 3 was lost */
	pix_irq(vfe, 5, true, true, true);
	KUNIT_EXPECT_EQ(test, pix_faults, 1);
	KUNIT_EXPECT_TRUE(test, st->faulted);

	cancel_work_sync(&img->copy_work);
	cancel_work_sync(&stats->copy_work);
}

/* Bytes per element a frame mode write master's packer puts in memory */
static u32 pix_packer_bytes(struct vfe_device *vfe, u8 wm)
{
	switch (readl(vfe->base + VFE_BUS_WM_PACKER_CFG(wm))) {
	case PACKER_FMT_PLAIN_16_16BPP:
		return 2;
	case 0xa: /* PLAIN64 */
		return 8;
	}
	return U32_MAX;
}

/* What a statistics engine writes per frame stays inside its DMA area */
static void pix_stats_dma_fit(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	vfe->base = (void __iomem *)kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)vfe->base);

	/* one 16-bit sum per region; the copy reads them as packed __le16 */
	vfe_rs_config(vfe);
	KUNIT_EXPECT_EQ(test, pix_packer_bytes(vfe, VFE_RS_WM), sizeof(__le16));
	KUNIT_EXPECT_LE(test, VFE_RS_COLS * VFE_RS_ROWS * pix_packer_bytes(vfe, VFE_RS_WM),
			VFE_RS_DMA_SIZE);
	/* a 64-bit tag, then four 64-bit words per region */
	vfe_bf_config(vfe);
	KUNIT_EXPECT_EQ(test, pix_packer_bytes(vfe, VFE_BF_WM), sizeof(__le64));
	KUNIT_EXPECT_LE(test, (1 + VFE_BF_REGIONS * 4) * pix_packer_bytes(vfe, VFE_BF_WM),
			VFE_BF_DMA_SIZE);
}

static bool pix_stub_companion(struct vfe_line *line)
{
	return line->id == VFE_LINE_RDI1;
}

/* Phase-detect data on RDI1 beside PIX, in every start and stop order */
static void pix_companion(struct kunit *test)
{
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_subdev_resources *res = (void *)vfe->res;
	struct vfe_line *pd = &vfe->line[VFE_LINE_RDI1], *pix = &vfe->line[VFE_LINE_PIX];
	struct camss_buffer *bufs = kunit_kcalloc(test, 2, sizeof(*bufs), GFP_KERNEL);
	int latency = vfe170_cpu_latency_us;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, bufs);
	kunit_activate_static_stub(test, vfe_line_is_companion, pix_stub_companion);
	res->hw_ops = &vfe_ops_170;
	vfe170_cpu_latency_us = -1;
	pix_format(pix, 1920, 1080, 1920 * 1080 * 3 / 2);
	for (i = 0; i < 2; i++) {
		bufs[i].addr[0] = 0x100000 * (i + 1);
		list_add_tail(&bufs[i].queue, &pd->output.pending_bufs);
	}

	/* armed first: nothing is written before PIX starts */
	pd->output.state = VFE_OUTPUT_RESERVED;
	KUNIT_ASSERT_EQ(test, vfe_enable(pd), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_CFG(1)), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_IMAGE_ADDR(1)), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), 0);

	for (i = 0; i < 2; i++) {
		/* PIX start, the second time after the reset of its stop */
		pix->output.state = VFE_OUTPUT_RESERVED;
		KUNIT_ASSERT_EQ(test, vfe_enable(pix), 0);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_IRQ_MASK_0), ~0u);
		KUNIT_EXPECT_NE(test, readl(vfe->base + VFE_BUS_WM_CFG(1)), 0);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_IMAGE_ADDR(1)),
				bufs[1].addr[0]);
		/* one path per register update, PIX's still pending */
		KUNIT_EXPECT_EQ(test, vfe->reg_update, REG_UPDATE_PIX | REG_UPDATE_RDI(1));
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_REG_UPDATE_CMD), REG_UPDATE_RDI(1));
		if (i)
			break;

		/* PIX stop, short of the reset handshake */
		memset((void __force *)vfe->base, 0, SZ_64K);
		vfe_put_output(pix);
		vfe->pix_active = false;
		vfe->stream_count--;
		vfe->reg_update = 0;
	}

	/* stopped beside PIX: off, and no restart on its stale address slots */
	KUNIT_EXPECT_EQ(test, vfe_disable(pd), 0);
	KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_BUS_WM_CFG(1)), 0);
	KUNIT_EXPECT_NE(test, readl(vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_Y)), 0);
	KUNIT_EXPECT_EQ(test, vfe->stream_count, 1);
	pd->output.state = VFE_OUTPUT_RESERVED;
	KUNIT_EXPECT_EQ(test, vfe_enable(pd), -EBUSY);
	vfe170_cpu_latency_us = latency;
}

static void pix_link(struct media_link *link, struct media_entity *source,
		     struct media_pad *sink)
{
	source->pads[0].entity = source;
	link->source = &source->pads[0];
	link->sink = sink;
	link->flags = MEDIA_LNK_FL_ENABLED;
	list_add_tail(&link->list, &sink->entity->links);
}

/*
 * The PIX line's clock demand comes from the sensor, which it has to find
 * although the parameters node is a second source linked to the line. Without
 * it a linked RDI line alone set the clock, 240 MHz where PIX needs 511.
 */
static void pix_finds_sensor(struct kunit *test)
{
	struct pix_graph {
		struct v4l2_subdev sensor, csid, pix;
		struct media_entity params;
		struct media_pad pads[3], pix_pads[MSM_VFE_PADS_NUM];
		struct media_link link[3];
		struct v4l2_ctrl_handler ctrls;
	} *g = kunit_kzalloc(test, sizeof(*g), GFP_KERNEL);
	u64 rate = 0;

	KUNIT_ASSERT_NOT_NULL(test, g);
	INIT_LIST_HEAD(&g->sensor.entity.links);
	INIT_LIST_HEAD(&g->csid.entity.links);
	INIT_LIST_HEAD(&g->pix.entity.links);
	g->sensor.entity.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV;
	g->sensor.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	g->csid.entity.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV;
	g->pix.entity.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV;
	g->params.obj_type = MEDIA_ENTITY_TYPE_VIDEO_DEVICE;
	g->sensor.entity.pads = &g->pads[0];
	g->csid.entity.pads = &g->pads[1];
	g->params.pads = &g->pads[2];
	g->pix.entity.pads = g->pix_pads;
	g->pix_pads[MSM_VFE_PAD_SINK].entity = &g->pix.entity;
	g->pix_pads[MSM_VFE_PAD_PARAMS].entity = &g->pix.entity;
	g->sensor.ctrl_handler = &g->ctrls;
	v4l2_ctrl_handler_init(&g->ctrls, 1);
	v4l2_ctrl_new_std(&g->ctrls, NULL, V4L2_CID_PIXEL_RATE, 1, 1440000000, 1, 1440000000);

	/* the parameters node links first, as registered */
	pix_link(&g->link[0], &g->params, &g->pix_pads[MSM_VFE_PAD_PARAMS]);
	pix_link(&g->link[1], &g->csid.entity, &g->pix_pads[MSM_VFE_PAD_SINK]);
	KUNIT_EXPECT_NE(test, camss_get_pixel_clock(&g->pix.entity, &rate), 0);
	pix_link(&g->link[2], &g->sensor.entity, &g->csid.entity.pads[0]);
	KUNIT_EXPECT_EQ(test, camss_get_pixel_clock(&g->pix.entity, &rate), 0);
	KUNIT_EXPECT_EQ(test, rate, 1440000000);

	v4l2_ctrl_handler_free(&g->ctrls);
}

static struct kunit_case pix_direct_cases[] = {
	KUNIT_CASE(pix_direct_slots),
	KUNIT_CASE(pix_ds_per_stream),
	KUNIT_CASE(pix_stats_dma_fit),
	KUNIT_CASE(pix_late_irq),
	KUNIT_CASE(pix_companion),
	KUNIT_CASE(pix_finds_sensor),
	{}
};

static struct kunit_suite pix_direct_suite = {
	.name = "camss-vfe-pix-direct",
	.test_cases = pix_direct_cases,
};
kunit_test_suite(pix_direct_suite);
