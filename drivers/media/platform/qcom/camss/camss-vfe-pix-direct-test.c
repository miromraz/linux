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

/* Two powered VFEs with a PIX line over plain memory, and no DMA API */
static struct vfe_device *pix_test_vfe(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kcalloc(test, 2, sizeof(*vfe), GFP_KERNEL);
	struct camss *camss = kunit_kzalloc(test, sizeof(*camss), GFP_KERNEL);
	void *regs = kunit_kzalloc(test, 2 * SZ_64K, GFP_KERNEL);
	struct vfe_subdev_resources *res = kunit_kzalloc(test, sizeof(*res), GFP_KERNEL);
	struct vfe_device *hw;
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
	camss->vfe = vfe;
	for (hw = vfe; hw < vfe + 2; hw++) {
		hw->id = hw - vfe;
		hw->res = res;
		hw->camss = camss;
		hw->base = (void __iomem *)(regs + hw->id * SZ_64K);
		spin_lock_init(&hw->output_lock);
		mutex_init(&hw->stream_lock);
		for (i = 0; i < ARRAY_SIZE(hw->wm_output_map); i++)
			hw->wm_output_map[i] = VFE_LINE_NONE;
		for (i = 0; i < ARRAY_SIZE(hw->line); i++) {
			hw->line[i].id = i;
			INIT_LIST_HEAD(&hw->line[i].output.pending_bufs);
			INIT_LIST_HEAD(&hw->line[i].subdev.entity.links);
		}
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

/* The pictures of the stock 3A profile, 4624 wide */
static const u32 pix_3a_heights[] = { 3468, 2604 };

/* What a statistics engine writes per frame stays inside its DMA area */
static void pix_stats_dma_fit(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	unsigned int i;
	u32 regions;

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	vfe->base = (void __iomem *)kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)vfe->base);

	/* one 16-bit sum per region; the copy reads them as packed __le16 */
	for (i = 0; i <= ARRAY_SIZE(pix_3a_heights); i++) {
		if (i < ARRAY_SIZE(pix_3a_heights))
			vfe_rs_config(vfe, 4624, pix_3a_heights[i]);
		else
			vfe_rs_config(vfe, 3328, 1872);
		regions = readl(vfe->base + 0xbf0);
		regions = ((regions & 0xffff) + 1) * ((regions >> 16) + 1);
		KUNIT_EXPECT_EQ(test, pix_packer_bytes(vfe, VFE_RS_WM), sizeof(__le16));
		KUNIT_EXPECT_LE(test, regions * pix_packer_bytes(vfe, VFE_RS_WM),
				VFE_RS_DMA_SIZE);
		KUNIT_EXPECT_LE(test, regions, ARRAY_SIZE(((struct camss_stats_rs *)NULL)->sums));
	}
	/* a 64-bit tag, then four 64-bit words per region */
	vfe_bf_config(vfe, 4624, 3468);
	KUNIT_EXPECT_EQ(test, pix_packer_bytes(vfe, VFE_BF_WM), sizeof(__le64));
	KUNIT_EXPECT_LE(test, (1 + VFE_BF_REGIONS * 4) * pix_packer_bytes(vfe, VFE_BF_WM),
			VFE_BF_DMA_SIZE);
}

/* Every statistics engine of the stock 3A profile on, until the test ends */
struct pix_stats_saved {
	bool bhist, awbbg, stock_3a, tlbg, bf, rs;
};

static void pix_stats_restore(void *data)
{
	struct pix_stats_saved *s = data;

	vfe170_bhist = s->bhist;
	vfe170_awbbg = s->awbbg;
	vfe170_3a = s->stock_3a;
	vfe170_tlbg = s->tlbg;
	vfe170_bf = s->bf;
	vfe170_rs = s->rs;
}

static void pix_stats_all_on(struct kunit *test)
{
	struct pix_stats_saved *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, s);
	*s = (struct pix_stats_saved) { vfe170_bhist, vfe170_awbbg, vfe170_3a,
					vfe170_tlbg, vfe170_bf, vfe170_rs };
	KUNIT_ASSERT_EQ(test, 0, kunit_add_action_or_reset(test, pix_stats_restore, s));
	vfe170_bhist = true;
	vfe170_awbbg = false;
	vfe170_3a = true;
	vfe170_tlbg = true;
	vfe170_bf = true;
	vfe170_rs = true;
}

/*
 * The statistics registers of the stock main camera, recorded with one IFE in
 * steady state: viewfinder at 4624x3468, 1080p30 video at 4624x2604.
 */
static const struct { u16 off; u32 val[ARRAY_SIZE(pix_3a_heights)]; } pix_stats_stock[] = {
	{ 0xaac, { 0x00000f48, 0x00000d48 } },
	{ 0xab8, { 0x00000000, 0x00000000 } },
	{ 0xabc, { 0x002f003f, 0x002f003f } },
	{ 0xac0, { 0x00470047, 0x00350047 } },
	{ 0xac4, { 0x3f9d3f9d, 0x3f9d3f9d } },
	{ 0xac8, { 0x3f9d3f9d, 0x3f9d3f9d } },
	{ 0xacc, { 0x00000000, 0x00000000 } },
	{ 0xad0, { 0x00000000, 0x00000000 } },
	{ 0xad4, { 0x00000000, 0x00000000 } },
	{ 0xad8, { 0x06c50907, 0x05150907 } },
	{ 0xae4, { 0x00002212, 0x00002212 } },
	{ 0xae8, { 0x00000000, 0x00000000 } },
	{ 0xaec, { 0x00000000, 0x00000000 } },
	{ 0xaf0, { 0x00000000, 0x00000000 } },
	{ 0xaf4, { 0x00000000, 0x00000000 } },
	{ 0xaf8, { 0x00000000, 0x00000000 } },
	{ 0xafc, { 0x00000000, 0x00000000 } },
	{ 0xb00, { 0x00000500, 0x00000500 } },
	{ 0xb04, { 0xef8afb00, 0xef8afb00 } },
	{ 0xb08, { 0xc9ff6f11, 0xc9ff6f11 } },
	{ 0xb0c, { 0x00001076, 0x00001076 } },
	{ 0xb10, { 0xcf5b5e89, 0xcf5b5e89 } },
	{ 0xb40, { 0x00000500, 0x00000500 } },
	{ 0xb44, { 0xef8afb00, 0xef8afb00 } },
	{ 0xb48, { 0xc9ff6f11, 0xc9ff6f11 } },
	{ 0xb4c, { 0x00030003, 0x00030003 } },
	{ 0xb50, { 0x00000190, 0x00000190 } },
	{ 0xb54, { 0x00000000, 0x00000000 } },
	{ 0xb58, { 0x03081040, 0x03081040 } },
	{ 0xb5c, { 0x0b247144, 0x0b247144 } },
	{ 0xb60, { 0x0000040d, 0x0000040d } },
	{ 0xb78, { 0x00000190, 0x00000190 } },
	{ 0xb7c, { 0x00000000, 0x00000000 } },
	{ 0xb80, { 0x03081040, 0x03081040 } },
	{ 0xb84, { 0x0b247144, 0x0b247144 } },
	{ 0xb88, { 0x0000040d, 0x0000040d } },
	{ 0xb8c, { 0x00000010, 0x00000010 } },
	{ 0xb90, { 0x00000010, 0x00000010 } },
	{ 0xb94, { 0x04830907, 0x04830907 } },
	{ 0xb98, { 0x30040000, 0x30040000 } },
	{ 0xb9c, { 0x00000000, 0x00000000 } },
	{ 0xba0, { 0x00000000, 0x00000000 } },
	{ 0xba4, { 0x00000907, 0x00000907 } },
	{ 0xba8, { 0x00000000, 0x00000000 } },
	{ 0xbac, { 0x00000000, 0x00000000 } },
	{ 0xbb0, { 0x0017001f, 0x0017001f } },
	{ 0xbb4, { 0x008f008f, 0x006b008f } },
	{ 0xbb8, { 0x3fff3fff, 0x3fff3fff } },
	{ 0xbbc, { 0x3fff3fff, 0x3fff3fff } },
	{ 0xbc0, { 0x00000000, 0x00000000 } },
	{ 0xbc4, { 0x00000000, 0x00000000 } },
	{ 0xbc8, { 0x00000000, 0x00000000 } },
	{ 0xbcc, { 0x002f003f, 0x002f003f } },
	{ 0xbd0, { 0x00470047, 0x00350047 } },
	{ 0xbd4, { 0x3c3f3c3f, 0x3c3f3c3f } },
	{ 0xbd8, { 0x3c3f3c3f, 0x3c3f3c3f } },
	{ 0xbdc, { 0x00000000, 0x00000000 } },
	{ 0xbe0, { 0x00000000, 0x00000000 } },
	{ 0xbe4, { 0x00000000, 0x00000000 } },
	{ 0xbe8, { 0x06c50907, 0x05150907 } },
	{ 0xbec, { 0x00000000, 0x00000000 } },
	{ 0xbf0, { 0x03620007, 0x03630007 } },
	{ 0xbf4, { 0x00030120, 0x00020120 } },
	{ 0xc0c, { 0x03c96260, 0x03c96260 } },
	{ 0xc10, { 0x00000000, 0x00000000 } },
	{ 0xc14, { 0x00000000, 0x00000000 } },
	{ 0xc98, { 0x00ffff00, 0x00ffff00 } },
	{ 0xc9c, { 0x00001076, 0x00001076 } },
	{ 0xca0, { 0xcf5b5e89, 0xcf5b5e89 } },
	{ 0xca4, { 0x00200080, 0x00200080 } },
	{ 0xca8, { 0x0d6c1190, 0x0a0c1190 } },
	{ 0xcac, { 0x00ffff00, 0x00ffff00 } },
	{ 0xcb0, { 0x00ffff00, 0x00ffff00 } },
};

static void pix_stats_stock_regs(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct vfe_bg_geometry bg;
	unsigned int i, m;
	void *regs;

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	regs = kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	vfe->base = (void __iomem *)regs;
	pix_stats_all_on(test);

	for (m = 0; m < ARRAY_SIZE(pix_3a_heights); m++) {
		/* a register that is not written shows */
		memset(regs, 0xa5, SZ_64K);
		bg = vfe_3a_geometry(4624, pix_3a_heights[m], VFE_BG_COLS, VFE_BG_ROWS);
		vfe_bhist_config(vfe, 4624, pix_3a_heights[m], &bg,
				 vfe_stock_stats_find(4624, pix_3a_heights[m],
						      MEDIA_BUS_FMT_SGRBG10_1X10));
		for (i = 0; i < ARRAY_SIZE(pix_stats_stock); i++) {
			u32 want = pix_stats_stock[i].val[m];

			/* all 16 row-sum columns, stock's steady state has 8 */
			if (pix_stats_stock[i].off == 0xbf0)
				want = (want & ~0xffff) | (VFE_RS_COLS - 1);
			KUNIT_EXPECT_EQ_MSG(test, readl(vfe->base + pix_stats_stock[i].off),
					    want, "register 0x%03x, %u lines",
					    pix_stats_stock[i].off, pix_3a_heights[m]);
		}
	}
}

static void *pix_stub_vaddr(struct vb2_buffer *vb, void *priv)
{
	return priv;
}

/* The metadata container: blocks end to end, each with this picture's geometry */
static void pix_stats_container(struct kunit *test)
{
	static const struct vb2_mem_ops mem_ops = { .vaddr = pix_stub_vaddr };
	static const u16 types[] = {
		CAMSS_STATS_STOCK_BHIST_EXPERIMENTAL, CAMSS_STATS_AWB_BG_EXPERIMENTAL,
		CAMSS_STATS_HDR_BE_EXPERIMENTAL, CAMSS_STATS_HDR_BHIST_EXPERIMENTAL,
		CAMSS_STATS_TL_BG_EXPERIMENTAL, CAMSS_STATS_BF_EXPERIMENTAL,
		CAMSS_STATS_RS_EXPERIMENTAL,
	};
	struct vfe_pix_frame *frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	struct vfe_pix_ring *ring = kunit_kzalloc(test, sizeof(*ring), GFP_KERNEL);
	struct camss_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vb2_queue *q = kunit_kzalloc(test, sizeof(*q), GFP_KERNEL);
	struct vb2_buffer *vb;
	unsigned int i, m;
	size_t size, rs, full = 0;
	__le16 *raw;
	void *dst;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, ring);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, q);
	pix_stats_all_on(test);
	size = vfe_stats_payload_size();
	dst = kunit_kzalloc(test, size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dst);
	frame->cpu = kunit_kzalloc(test, vfe_stats_dma_size(), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, frame->cpu);
	raw = frame->cpu + vfe_stats_rs_offset();
	for (i = 0; i < VFE_RS_DMA_SIZE / 2; i++)
		raw[i] = cpu_to_le16(i);
	q->mem_ops = &mem_ops;
	vb = &buf->vb.vb2_buf;
	vb->vb2_queue = q;
	vb->num_planes = 1;
	vb->planes[0].mem_priv = dst;
	vb->planes[0].length = size;
	ring->line = line;

	for (m = 0; m < ARRAY_SIZE(pix_3a_heights); m++) {
		u32 h = pix_3a_heights[m], pos = 8;
		const struct vfe_bhist_buffer *head = dst;

		line->stats.width = 4624;
		line->stats.height = h;
		line->stats.bg_mbus_code = MEDIA_BUS_FMT_SGRBG10_1X10;
		line->stats.bg_geometry = vfe_3a_geometry(4624, h, VFE_BG_COLS, VFE_BG_ROWS);
		line->stats.stock = vfe_stock_stats_find(4624, h, MEDIA_BUS_FMT_SGRBG10_1X10);
		KUNIT_ASSERT_EQ(test, vfe_bhist_copy(vfe, ring, frame, buf), 0);
		KUNIT_EXPECT_EQ(test, vb2_get_plane_payload(vb, 0), 8 + head->data_size);

		for (i = 0; i < ARRAY_SIZE(types); i++) {
			const struct v4l2_isp_block_header *b = dst + pos;
			const struct camss_stats_awb_bg *bg = (const void *)b;
			const struct camss_stats_hdr_bhist *hist = (const void *)b;
			const struct camss_stats_rs *sums = (const void *)b;

			KUNIT_ASSERT_EQ(test, b->type, types[i]);
			KUNIT_ASSERT_LE(test, pos + b->size, 8 + head->data_size);
			switch (b->type) {
			case CAMSS_STATS_AWB_BG_EXPERIMENTAL:
			case CAMSS_STATS_HDR_BE_EXPERIMENTAL:
				KUNIT_EXPECT_EQ(test, bg->left | bg->top, 0);
				KUNIT_EXPECT_EQ(test, bg->region_width, 72);
				KUNIT_EXPECT_EQ(test, bg->region_height, m ? 54 : 72);
				break;
			case CAMSS_STATS_TL_BG_EXPERIMENTAL:
				KUNIT_EXPECT_EQ(test, bg->region_width, 144);
				KUNIT_EXPECT_EQ(test, bg->region_height, m ? 108 : 144);
				break;
			case CAMSS_STATS_HDR_BHIST_EXPERIMENTAL:
				KUNIT_EXPECT_EQ(test, hist->stats_cfg, m ? 0xd48 : 0xf48);
				KUNIT_EXPECT_EQ(test, hist->width, 4624);
				KUNIT_EXPECT_EQ(test, hist->height, h);
				break;
			case CAMSS_STATS_RS_EXPERIMENTAL:
				rs = m ? 868 : 867;
				KUNIT_EXPECT_EQ(test, sums->rows, rs);
				KUNIT_EXPECT_EQ(test, sums->region_height, m ? 3 : 4);
				KUNIT_EXPECT_EQ(test, sums->header.size, 16 + rs * 32);
				KUNIT_EXPECT_EQ(test, sums->sums[rs * 16 - 1], rs * 16 - 1);
				break;
			}
			pos += b->size;
		}
		KUNIT_EXPECT_EQ(test, pos, 8 + head->data_size);
		if (!m)
			full = pos;
	}

	/* a sensor without a lens: main's layout, no focus windows, no rows */
	line->stats.width = 3264;
	line->stats.height = 2448;
	line->stats.bg_mbus_code = MEDIA_BUS_FMT_SRGGB10_1X10;
	line->stats.bg_geometry = vfe_3a_geometry(3264, 2448, VFE_BG_COLS, VFE_BG_ROWS);
	line->stats.stock = vfe_stock_stats_find(3264, 2448, MEDIA_BUS_FMT_SRGGB10_1X10);
	KUNIT_ASSERT_EQ(test, vfe_bhist_copy(vfe, ring, frame, buf), 0);
	size = 8 + ((struct vfe_bhist_buffer *)dst)->data_size;
	KUNIT_EXPECT_EQ(test, size, full);
	{
		const struct camss_stats_awb_bg *bg = dst + sizeof(struct vfe_bhist_buffer);
		const struct camss_stats_rs *sums = dst + size - 16 - 867 * 32;
		const struct camss_stats_bf *bf = (const void *)sums - sizeof(*bf);

		KUNIT_EXPECT_EQ(test, bg->region_width, 50);
		KUNIT_EXPECT_EQ(test, bg->region_height, 50);
		KUNIT_EXPECT_EQ(test, bg->high[0], 0x3c3f);
		KUNIT_EXPECT_EQ(test, sums->header.type, CAMSS_STATS_RS_EXPERIMENTAL);
		KUNIT_EXPECT_EQ(test, sums->header.size, 16 + 867 * 32);
		KUNIT_EXPECT_EQ(test, sums->rows, 0);
		KUNIT_EXPECT_EQ(test, sums->sums[1], 0);
		KUNIT_EXPECT_EQ(test, bf->header.type, CAMSS_STATS_BF_EXPERIMENTAL);
		KUNIT_EXPECT_EQ(test, bf->num_regions, 0);
	}
}

/* The profile starts in the full-width modes of the sensors and in no other */
static void pix_stats_modes(struct kunit *test)
{
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	struct vfe_pix_staging *st = &line->output.pix;
	unsigned int m, i;
	static const struct { u16 width, height; u32 code, cell, stats_en; } modes[] = {
		{ 4624, 3468, MEDIA_BUS_FMT_SGRBG10_1X10, 0x00470047, 0x13f },
		{ 4624, 2604, MEDIA_BUS_FMT_SGRBG10_1X10, 0x00350047, 0x13f },
		{ 3328, 1872, MEDIA_BUS_FMT_SGRBG10_1X10, 0x00250033, 0x13f },
		{ 2000, 1128, MEDIA_BUS_FMT_SGRBG10_1X10, 0x0015001d, 0x13f },
		{ 4000, 3000, MEDIA_BUS_FMT_SGRBG10_1X10, 0x003d003d, 0x11b },
		{ 4000, 2256, MEDIA_BUS_FMT_SGRBG10_1X10, 0x002d003d, 0x11b },
		{ 3264, 2448, MEDIA_BUS_FMT_SRGGB10_1X10, 0x00310031, 0x11b },
		{ 3264, 1836, MEDIA_BUS_FMT_SRGGB10_1X10, 0x00250031, 0x11b },
		{ 2576, 1932, MEDIA_BUS_FMT_SGRBG10_1X10, 0x00270027, 0x11b },
	};

	pix_stats_all_on(test);
	INIT_LIST_HEAD(&line->stats.pending);
	pix_format(line, 1920, 1080, 1920 * 1080 * 3 / 2);
	for (m = 0; m < ARRAY_SIZE(modes); m++) {
		sink->width = modes[m].width;
		sink->height = modes[m].height;
		sink->code = modes[m].code;
		KUNIT_ASSERT_EQ(test, vfe_pix_enable(line), 0);
		KUNIT_EXPECT_EQ(test, line->stats.width, sink->width);
		KUNIT_EXPECT_EQ(test, line->stats.height, sink->height);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + 0xbd0), modes[m].cell);
		KUNIT_EXPECT_EQ(test, readl(vfe->base + VFE_MODULE_STATS_EN),
				modes[m].stats_en);
		vfe_pix_image_stop(vfe, &st->ring[VFE_PIX_RING_IMAGE]);
		vfe_bhist_stop(vfe, &st->ring[VFE_PIX_RING_STATS]);
		for (i = 0; i < line->output.wm_num; i++)
			vfe->wm_output_map[line->output.wm_idx[i]] = VFE_LINE_NONE;
		line->output.state = VFE_OUTPUT_OFF;
	}
	sink->width = 4624;
	sink->height = 2606;
	sink->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	KUNIT_EXPECT_EQ(test, vfe_pix_enable(line), -EINVAL);
	sink->height = 2604;
	sink->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	KUNIT_EXPECT_EQ(test, vfe_pix_enable(line), -EINVAL);
}

/*
 * What a stream of each sensor makes the write masters fill stays inside its
 * frame, engine by engine, in the sizes the camera handler asks for.
 */
static void pix_dma_bounds(struct kunit *test)
{
	static const struct { u16 width, height; u32 code; } sensors[] = {
		{ 4624, 3468, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 3328, 1872, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 4000, 3000, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 4000, 2256, MEDIA_BUS_FMT_SGRBG10_1X10 },
		{ 3264, 2448, MEDIA_BUS_FMT_SRGGB10_1X10 },
		{ 3264, 1836, MEDIA_BUS_FMT_SRGGB10_1X10 },
		{ 2576, 1932, MEDIA_BUS_FMT_SGRBG10_1X10 },
	};
	static const struct { u16 width, height; u32 size; } outputs[] = {
		{ 1440, 1080, 1440 * 1080 * 3 / 2 },
		{ 1440, 1080, 2557440 },
		{ 1920, 1088, 1920 * 1088 * 3 / 2 },
		{ 3840, 2176, 3840 * 2176 * 3 / 2 },
	};
	/* in the order of their place in a frame, bytes of the frame mode ones */
	static const struct { u8 wm, ring; u32 bytes; } wms[] = {
		{ VFE_PIX_WM_Y, VFE_PIX_RING_IMAGE },
		{ VFE_PIX_WM_C, VFE_PIX_RING_IMAGE },
		{ VFE_PIX_WM_DS(0), VFE_PIX_RING_IMAGE },
		{ VFE_PIX_WM_DS(1), VFE_PIX_RING_IMAGE },
		{ VFE_STATS_WM, VFE_PIX_RING_STATS, 1024 * 4 },
		{ VFE_BG_WM, VFE_PIX_RING_STATS, 64 * 48 * 24 },
		{ VFE_HDR_BE_WM, VFE_PIX_RING_STATS, 64 * 48 * 24 },
		{ VFE_HDR_BHIST_WM, VFE_PIX_RING_STATS, 256 * 3 * 4 },
		{ VFE_TL_BG_WM, VFE_PIX_RING_STATS, 32 * 24 * 24 },
		{ VFE_BF_WM, VFE_PIX_RING_STATS, 8 + 25 * 32 },
		{ VFE_RS_WM, VFE_PIX_RING_STATS, 16 * 936 * 2 },
	};
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct v4l2_mbus_framefmt *sink = &line->fmt[MSM_VFE_PAD_SINK];
	struct vfe_pix_staging *st = &line->output.pix;
	unsigned int m, o, i;
	u32 grid;

	pix_stats_all_on(test);
	INIT_LIST_HEAD(&line->stats.pending);
	for (m = 0; m < ARRAY_SIZE(sensors); m++) {
		for (o = 0; o < ARRAY_SIZE(outputs); o++) {
			u32 end[2] = {}, done[2] = {};

			pix_format(line, outputs[o].width, outputs[o].height,
				   outputs[o].size);
			sink->width = sensors[m].width;
			sink->height = sensors[m].height;
			sink->code = sensors[m].code;
			if (outputs[o].width > sink->width ||
			    outputs[o].height > sink->height) {
				KUNIT_EXPECT_EQ(test, vfe_pix_enable(line), -EINVAL);
				continue;
			}
			KUNIT_ASSERT_EQ(test, vfe_pix_enable(line), 0);
			for (i = 0; i < ARRAY_SIZE(wms); i++) {
				u8 wm = wms[i].wm, r = wms[i].ring;
				u32 cfg = readl(vfe->base + VFE_BUS_WM_CFG(wm));
				u32 stride = readl(vfe->base + VFE_BUS_WM_STRIDE(wm));
				u32 inc = readl(vfe->base + VFE_BUS_WM_FRAME_INC(wm));
				u32 lines = readl(vfe->base + VFE_BUS_WM_BUFFER_HEIGHT_CFG(wm));
				u32 width = readl(vfe->base + VFE_BUS_WM_BUFFER_WIDTH_CFG(wm));
				u32 at = readl(vfe->base + VFE_BUS_WM_IMAGE_ADDR(wm)) -
					 (u32)st->ring[r].frame[0].dma;
				u32 bytes = wms[i].bytes ?: stride * (lines - 1) + width;

				if (!cfg)
					continue;
				kunit_info(test, "DMA|%ux%u|%ux%u|%u|%u|%u|%u|%u|%u|%u|%zu\n",
					   sink->width, sink->height, outputs[o].width,
					   outputs[o].height, wm, at, bytes, width, lines,
					   stride, inc, st->ring[r].size);
				KUNIT_EXPECT_EQ(test, cfg, wms[i].bytes ? 3 : WM_CFG_LINE_MODE_EN);
				KUNIT_EXPECT_GE(test, at, end[r]);
				KUNIT_EXPECT_EQ(test, at % 16, 0);
				KUNIT_EXPECT_LE(test, bytes, inc);
				KUNIT_EXPECT_LE(test, at + inc, st->ring[r].size);
				end[r] = at + inc;
				done[r] |= BIT(wm);
			}
			/* a frame is done when all its write masters are, no other */
			KUNIT_EXPECT_EQ(test, done[VFE_PIX_RING_IMAGE],
					readl(vfe->base + VFE_BUS_COMP_MASK(VFE_PIX_COMP_GRP)));
			KUNIT_EXPECT_EQ(test, done[VFE_PIX_RING_STATS],
					readl(vfe->base + VFE_BUS_COMP_MASK(VFE_STATS_COMP_GRP)));
			KUNIT_EXPECT_LE(test, st->ring[VFE_PIX_RING_IMAGE].size, outputs[o].size);
			/* the grids do not leave the picture either */
			grid = readl(vfe->base + 0xbd0);
			KUNIT_EXPECT_LE(test, 64 * ((grid & 0xffff) + 1), sink->width);
			KUNIT_EXPECT_LE(test, 48 * ((grid >> 16) + 1), sink->height);
			grid = readl(vfe->base + 0xbb4);
			KUNIT_EXPECT_LE(test, 32 * ((grid & 0xffff) + 1), sink->width);
			KUNIT_EXPECT_LE(test, 24 * ((grid >> 16) + 1), sink->height);
			if (line->stats.stock->af) {
				u32 count = readl(vfe->base + 0xbf0);

				grid = readl(vfe->base + 0xbf4);
				KUNIT_EXPECT_LE(test, ((count & 0xffff) + 1) * ((grid & 0xffff) + 1),
						sink->width);
				KUNIT_EXPECT_LE(test, ((count >> 16) + 1) * ((grid >> 16) + 1),
						sink->height);
			}

			vfe_pix_image_stop(vfe, &st->ring[VFE_PIX_RING_IMAGE]);
			vfe_bhist_stop(vfe, &st->ring[VFE_PIX_RING_STATS]);
			for (i = 0; i < ARRAY_SIZE(wms); i++)
				KUNIT_EXPECT_EQ(test, readl(vfe->base +
						VFE_BUS_WM_CFG(wms[i].wm)), 0);
			for (i = 0; i < line->output.wm_num; i++)
				vfe->wm_output_map[line->output.wm_idx[i]] = VFE_LINE_NONE;
			line->output.state = VFE_OUTPUT_OFF;
		}
	}
}

/* Focus windows a client set for the full picture do not reach a 16:9 stream */
static void pix_params_bf_size(struct kunit *test)
{
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_params *p = &line->params;
	struct vfe_params_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, config);
	pix_format(line, 1920, 1080, 1920 * 1080 * 3 / 2);
	INIT_LIST_HEAD(&p->pending);
	INIT_LIST_HEAD(&p->applied);
	p->registered = true;
	p->streaming = true;
	vfe_params_defaults(&buf->config);
	buf->config.mask = VFE_PARAMS_BF;
	for (i = 0; i < VFE_BF_REGIONS; i++)
		buf->config.bf_roi[i] = vfe_stats_pack_bf_window(i, 0, 3258, 276, 210);
	list_add_tail(&buf->list, &p->pending);

	line->fmt[MSM_VFE_PAD_SINK].height = 2604;
	KUNIT_EXPECT_EQ(test, vfe_params_take(line, config), -ERANGE);
	line->fmt[MSM_VFE_PAD_SINK].height = 3468;
	KUNIT_EXPECT_EQ(test, vfe_params_take(line, config), 0);
	KUNIT_EXPECT_EQ(test, config->bf_roi[24], buf->config.bf_roi[24]);
}

/*
 * Zoom of the front, ultra-wide and macro cameras: the window of 1.24x (the
 * narrow angle of the front camera), 2x and the last one before upscaling. No
 * window, or the whole image, leaves the same registers as before a zoom.
 */
static void pix_zoom_cameras(struct kunit *test)
{
	static const struct {
		u32 iw, ih;
		u16 crop[4];
		u32 sw, sh, x, y;
	} t[] = {
		{ 3264, 2448, { 312, 234, 2640, 1980 }, 1780, 1336, 170, 128 },
		{ 3264, 2448, { 912, 684, 1440, 1080 }, 3264, 2448, 912, 684 },
		{ 4000, 3000, { 1000, 750, 2000, 1500 }, 2880, 2160, 720, 540 },
		{ 4000, 3000, { 1280, 960, 1440, 1080 }, 4000, 3000, 1280, 960 },
		{ 2576, 1932, { 568, 426, 1440, 1080 }, 2576, 1932, 568, 426 },
	};
	static const u16 none[4];
	struct vfe_device *vfe = pix_test_vfe(test);
	void *before = kunit_kmalloc(test, SZ_64K, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, before);
	for (i = 0; i < ARRAY_SIZE(t); i++) {
		const u16 whole[4] = { 0, 0, t[i].iw, t[i].ih };
		void *regs = (void __force *)vfe->base;
		u32 sw, sh, x, y;

		memset(regs, 0, SZ_64K);
		vfe_pix_window(vfe, t[i].iw, t[i].ih, 1440, 1080, none, true);
		memcpy(before, regs, SZ_64K);
		vfe_pix_window(vfe, t[i].iw, t[i].ih, 1440, 1080, whole, true);
		KUNIT_EXPECT_MEMEQ_MSG(test, regs, before, SZ_64K, "case %u", i);

		KUNIT_EXPECT_TRUE_MSG(test, vfe_pix_place(t[i].iw, t[i].ih, 1440, 1080,
							  t[i].crop, &sw, &sh, &x, &y),
				      "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, sw, t[i].sw, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, sh, t[i].sh, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, x, t[i].x, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, y, t[i].y, "case %u", i);

		vfe_pix_window(vfe, t[i].iw, t[i].ih, 1440, 1080, t[i].crop, true);
		KUNIT_EXPECT_MEMNEQ_MSG(test, regs, before, SZ_64K, "case %u", i);
		vfe_pix_window(vfe, t[i].iw, t[i].ih, 1440, 1080, none, true);
		KUNIT_EXPECT_MEMEQ_MSG(test, regs, before, SZ_64K, "case %u", i);
	}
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
	KUNIT_CASE(pix_stats_stock_regs),
	KUNIT_CASE(pix_stats_container),
	KUNIT_CASE(pix_stats_modes),
	KUNIT_CASE(pix_dma_bounds),
	KUNIT_CASE(pix_params_bf_size),
	KUNIT_CASE(pix_zoom_cameras),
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
