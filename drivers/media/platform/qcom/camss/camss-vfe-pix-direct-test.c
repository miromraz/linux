// SPDX-License-Identifier: GPL-2.0
/* PIX ring slots and per-stream DS outputs; included by camss-vfe-17x.c */
#include <kunit/test.h>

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

/* Start a PIX stream of @ow x @oh on @vfe, check what it programs, stop it */
static void pix_stream(struct kunit *test, struct vfe_device *vfe, u32 ow, u32 oh,
		       u32 sizeimage, bool ds)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;
	u32 mask = BIT(VFE_PIX_WM_Y) | BIT(VFE_PIX_WM_C) |
		   (ds ? BIT(VFE_PIX_WM_DS(0)) | BIT(VFE_PIX_WM_DS(1)) : 0);
	unsigned int i;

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

/* The IPE preview's DS outputs do not leak into any other stream */
static void pix_ds_per_stream(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct camss *camss = kunit_kzalloc(test, sizeof(*camss), GFP_KERNEL);
	void *regs = kunit_kzalloc(test, SZ_64K, GFP_KERNEL);
	struct vfe_subdev_resources *res = kunit_kzalloc(test, sizeof(*res), GFP_KERNEL);
	bool pix = camss_titan170_pix;
	struct vfe_line *line;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, res);
	KUNIT_ASSERT_NOT_NULL(test, vfe);
	KUNIT_ASSERT_NOT_NULL(test, camss);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	kunit_activate_static_stub(test, vfe_pix_frame_alloc, pix_stub_alloc);
	kunit_activate_static_stub(test, vfe_pix_frame_free, pix_stub_free);
	kunit_activate_static_stub(test, vfe_pix_frame_to_device, pix_stub_sync);
	res->has_pix = true;
	camss_titan170_pix = true;
	vfe->res = res;
	vfe->camss = camss;
	vfe->base = (void __iomem *)regs;
	spin_lock_init(&vfe->output_lock);
	for (i = 0; i < ARRAY_SIZE(vfe->wm_output_map); i++)
		vfe->wm_output_map[i] = VFE_LINE_NONE;
	line = &vfe->line[VFE_LINE_PIX];
	line->id = VFE_LINE_PIX;
	INIT_LIST_HEAD(&line->output.pending_bufs);

	/* plain, IPE preview, then the other users' formats on the same VFE */
	pix_stream(test, vfe, 1440, 1080, 1440 * 1080 * 3 / 2, false);
	pix_stream(test, vfe, 1440, 1080, 2557440, true);
	pix_stream(test, vfe, 1440, 1080, 1440 * 1080 * 3 / 2, false);
	pix_stream(test, vfe, 1920, 1088, 1920 * 1088 * 3 / 2, false);
	pix_stream(test, vfe, 2000, 1128, 2000 * 1128 * 3 / 2, false);
	/* one byte short of both planes: none */
	pix_stream(test, vfe, 1440, 1080, 2557439, false);
	camss_titan170_pix = pix;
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

static struct kunit_case pix_direct_cases[] = {
	KUNIT_CASE(pix_direct_slots),
	KUNIT_CASE(pix_ds_per_stream),
	KUNIT_CASE(pix_stats_dma_fit),
	{}
};

static struct kunit_suite pix_direct_suite = {
	.name = "camss-vfe-pix-direct",
	.test_cases = pix_direct_cases,
};
kunit_test_suite(pix_direct_suite);
