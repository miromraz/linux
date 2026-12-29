// SPDX-License-Identifier: GPL-2.0
/* Sensor discovery and the Titan 170 clock limit. Included by camss-vfe.c. */
#include <kunit/test.h>
#include <media/v4l2-ctrls.h>

static void pix_link(struct media_link *link, struct media_entity *source,
		     struct media_pad *sink)
{
	source->pads[0].entity = source;
	link->source = &source->pads[0];
	link->sink = sink;
	link->flags = MEDIA_LNK_FL_ENABLED;
	list_add_tail(&link->list, &sink->entity->links);
}

/* GW1P at 240 fps, 4160 clocks per line. Only the wider half sets the rate. */
static void pix_fast_clock(struct kunit *test, struct vfe_device *vfe,
			   struct v4l2_ctrl_handler *ctrls)
{
	static const struct {
		u32 width, columns;
	} cases[] = {
		{ 1280, 1340 },
		{ 1920, 1372 },
		{ 1440, 1384 },
	};
	static const struct camss_format_info fmt = { .mbus_bpp = 10 };
	static const struct vfe_subdev_resources res = {
		.has_pix = true,
		.line_num = VFE_LINE_PIX + 1,
	};
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	static u32 steps[] = { 360000000, 432000000, 600000000 };
	u32 limit = 600000000;
	struct camss_clock clock = { .name = "vfe0", .freq = &limit, .nfreqs = 1 };
	bool saved_pix = camss_titan170_pix, saved_dual = vfe_dual_ife;
	u64 rate = 0;
	unsigned int i;

	vfe->camss = kunit_kzalloc(test, sizeof(*vfe->camss), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, vfe->camss);
	vfe->res = &res;
	vfe->clock = &clock;
	vfe->nclocks = 1;
	for (i = 0; i < VFE_LINE_PIX; i++) {
		vfe->line[i].id = i;
		vfe->line[i].formats = &fmt;
		vfe->line[i].nformats = 1;
		INIT_LIST_HEAD(&vfe->line[i].subdev.entity.links);
	}
	line->fmt[MSM_VFE_PAD_SINK].width = 2000;
	line->fmt[MSM_VFE_PAD_SINK].height = 1128;
	v4l2_ctrl_new_std(ctrls, NULL, V4L2_CID_HBLANK, 2160, 2160, 1, 2160);
	KUNIT_ASSERT_EQ(test, ctrls->error, 0);
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_s_ctrl_int64(v4l2_ctrl_find(ctrls, V4L2_CID_PIXEL_RATE),
						    1728000000), 0);
	KUNIT_ASSERT_EQ(test, camss_get_pixel_clock(&line->subdev.entity, &rate), 0);
	KUNIT_ASSERT_EQ(test, rate, 1728000000);

	camss_titan170_pix = true;
	vfe_dual_ife = false;
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		u64 need;

		line->fmt[MSM_VFE_PAD_SRC].width = cases[i].width;
		KUNIT_EXPECT_NULL(test, vfe_pix_split(line, rate / 2));
		KUNIT_EXPECT_NOT_ERR_OR_NULL(test, vfe_pix_split(line, rate));
		need = vfe_pix_line_clock(line, rate);
		KUNIT_EXPECT_EQ(test, need, div_u64(rate * cases[i].columns, 4160));
		camss_add_clock_margin(&need);
		KUNIT_EXPECT_EQ(test, need >= limit, cases[i].width == 1440);
	}
	/* The 1440 case must fail before attempting to program the clock. */
	KUNIT_EXPECT_EQ(test, vfe_set_clock_rates(vfe), -EINVAL);

	/* Front F7 fits one VFE, F8 needs two at the same width. */
	line->fmt[MSM_VFE_PAD_SINK].width = 3264;
	line->fmt[MSM_VFE_PAD_SINK].height = 1836;
	line->fmt[MSM_VFE_PAD_SRC].width = 1280;
	KUNIT_ASSERT_EQ(test, v4l2_ctrl_modify_range(v4l2_ctrl_find(ctrls, V4L2_CID_HBLANK),
						    504, 504, 1, 504), 0);
	KUNIT_EXPECT_NULL(test, vfe_pix_split(line, 568800000));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, vfe_pix_split(line, 859200000));
	rate = vfe_pix_line_clock(line, 859200000);
	camss_add_clock_margin(&rate);
	KUNIT_EXPECT_LT(test, rate, 600000000);

	/* 60 fps needs 273 MHz on average, but its lines come in bursts */
	clock.freq = steps;
	clock.nfreqs = ARRAY_SIZE(steps);
	line->fmt[MSM_VFE_PAD_SINK].width = 3328;
	line->fmt[MSM_VFE_PAD_SRC].width = 1920;
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, vfe_pix_split(line, 720000000));
	rate = vfe_pix_line_clock(line, 720000000);
	camss_add_clock_margin(&rate);
	KUNIT_EXPECT_GT(test, rate, 432000000);
	KUNIT_EXPECT_LT(test, rate, 600000000);
	vfe_dual_ife = saved_dual;
	camss_titan170_pix = saved_pix;
}

/*
 * The PIX line's clock demand comes from the sensor, which it has to find
 * although the parameters node is a second source linked to the line. Without
 * it a linked RDI line alone set the clock, 240 MHz where PIX needs 511.
 */
static void pix_finds_sensor(struct kunit *test)
{
	struct pix_graph {
		struct v4l2_subdev sensor, csid;
		struct media_entity params;
		struct media_pad pads[3];
		struct media_link link[3];
		struct v4l2_ctrl_handler ctrls;
	} *g = kunit_kzalloc(test, sizeof(*g), GFP_KERNEL);
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct vfe_line *line;
	u64 rate = 0;

	KUNIT_ASSERT_NOT_NULL(test, g);
	KUNIT_ASSERT_NOT_NULL(test, vfe);
	line = &vfe->line[VFE_LINE_PIX];
	line->id = VFE_LINE_PIX;
	INIT_LIST_HEAD(&g->sensor.entity.links);
	INIT_LIST_HEAD(&g->csid.entity.links);
	INIT_LIST_HEAD(&line->subdev.entity.links);
	g->sensor.entity.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV;
	g->sensor.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	g->csid.entity.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV;
	line->subdev.entity.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV;
	g->params.obj_type = MEDIA_ENTITY_TYPE_VIDEO_DEVICE;
	g->sensor.entity.pads = &g->pads[0];
	g->csid.entity.pads = &g->pads[1];
	g->params.pads = &g->pads[2];
	line->subdev.entity.pads = line->pads;
	line->pads[MSM_VFE_PAD_SINK].entity = &line->subdev.entity;
	line->pads[MSM_VFE_PAD_PARAMS].entity = &line->subdev.entity;
	g->sensor.ctrl_handler = &g->ctrls;
	v4l2_ctrl_handler_init(&g->ctrls, 2);
	v4l2_ctrl_new_std(&g->ctrls, NULL, V4L2_CID_PIXEL_RATE, 1, 1728000000, 1, 1440000000);

	/* the parameters node links first, as registered */
	pix_link(&g->link[0], &g->params, &line->pads[MSM_VFE_PAD_PARAMS]);
	pix_link(&g->link[1], &g->csid.entity, &line->pads[MSM_VFE_PAD_SINK]);
	KUNIT_EXPECT_NE(test, camss_get_pixel_clock(&line->subdev.entity, &rate), 0);
	pix_link(&g->link[2], &g->sensor.entity, &g->csid.entity.pads[0]);
	KUNIT_EXPECT_EQ(test, camss_get_pixel_clock(&line->subdev.entity, &rate), 0);
	KUNIT_EXPECT_EQ(test, rate, 1440000000);

	pix_fast_clock(test, vfe, &g->ctrls);
	v4l2_ctrl_handler_free(&g->ctrls);
}

static struct kunit_case pix_clock_cases[] = {
	KUNIT_CASE(pix_finds_sensor),
	{}
};

static struct kunit_suite pix_clock_suite = {
	.name = "camss-pix-clock",
	.test_cases = pix_clock_cases,
};

kunit_test_suite(pix_clock_suite);
