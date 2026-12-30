// SPDX-License-Identifier: GPL-2.0-only
/*
 * Formats and controls of the BPS node on a bare handler, without a video
 * device, and the firmware replies of a BPS session.
 */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/unaligned.h>

#include "icp-hfi.h"

static struct icp_bps_ctx *bps_m2m_ctx(struct kunit *test)
{
	struct icp_bps_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_bps_setup_ctrls(ctx), 0);
	return ctx;
}

static int bps_m2m_set(struct icp_bps_ctx *ctx, u32 id, const void *p)
{
	return v4l2_ctrl_s_ctrl_compound(v4l2_ctrl_find(&ctx->ctrls, id),
					 V4L2_CTRL_TYPE_U16, p);
}

static void bps_m2m_formats(struct kunit *test)
{
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct icp_bps_color color = { .colorspace = V4L2_COLORSPACE_RAW };
	static const u32 sizes[] = { 24054048, 2092800, 150528, 10752 };
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->fmt.pix_mp.width = 640;
	f->fmt.pix_mp.plane_fmt[0].bytesperline = 9999;
	icp_bps_fill_format(&icp_still_modes[0], &color, f);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.width, 4624);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.height, 3468);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.pixelformat, V4L2_PIX_FMT_SGRBG10P);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.num_planes, 1);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[0].bytesperline, 5792);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[0].sizeimage, 5792 * 3468);
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	icp_bps_fill_format(&icp_still_modes[0], &color, f);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.pixelformat, V4L2_PIX_FMT_QCOM_BPS_PYR);
	KUNIT_ASSERT_EQ(test, f->fmt.pix_mp.num_planes, 4);
	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[i].sizeimage, sizes[i]);

	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	f->fmt.pix_mp.colorspace = 0xffffffff;
	f->fmt.pix_mp.xfer_func = 0xff;
	KUNIT_EXPECT_EQ(test, icp_bps_try_fmt_out(NULL, NULL, f), 0);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.colorspace, V4L2_COLORSPACE_RAW);
	KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.xfer_func, V4L2_XFER_FUNC_DEFAULT);
}

/*
 * TRY_FMT gives the nearest size of the sensor with that colour order, and the
 * buffers of both queues are what the engine writes and reads in that size.
 */
static void bps_m2m_sizes(struct kunit *test)
{
	static const struct {
		u32 code, width, height, got_code, got_width, got_height, raw, planes[4];
	} want[] = {
		{ V4L2_PIX_FMT_SGRBG10P, 4624, 3468, V4L2_PIX_FMT_SGRBG10P, 4624, 3468,
		  20086656, { 24054048, 2092800, 150528, 10752 } },
		{ V4L2_PIX_FMT_SGRBG10P, 4000, 3000, V4L2_PIX_FMT_SGRBG10P, 4000, 3000,
		  15024000, { 18000000, 1516032, 110592, 9216 } },
		{ V4L2_PIX_FMT_SRGGB10P, 3264, 2448, V4L2_PIX_FMT_SRGGB10P, 3264, 2448,
		  9987840, { 11985408, 1005312, 76800, 7680 } },
		{ V4L2_PIX_FMT_SGRBG10P, 2576, 1932, V4L2_PIX_FMT_SGRBG10P, 2576, 1932,
		  6244224, { 7465248, 655872, 49152, 3072 } },
		/* The front sensor is the only RGGB one, the others never get its size. */
		{ V4L2_PIX_FMT_SRGGB10P, 4624, 3468, V4L2_PIX_FMT_SRGGB10P, 3264, 2448,
		  9987840, { 11985408, 1005312, 76800, 7680 } },
		{ V4L2_PIX_FMT_SGRBG10P, 3264, 2448, V4L2_PIX_FMT_SGRBG10P, 2576, 1932,
		  6244224, { 7465248, 655872, 49152, 3072 } },
		{ V4L2_PIX_FMT_SGRBG10P, U32_MAX, U32_MAX, V4L2_PIX_FMT_SGRBG10P, 9248, 6936,
		  80235648, { 96216192, 8166144, 549120, 43008 } },
		{ V4L2_PIX_FMT_SRGGB10P, 9248, 6936, V4L2_PIX_FMT_SRGGB10P, 6528, 4896,
		  39951360, { 47941632, 3995136, 269568, 23040 } },
		{ V4L2_PIX_FMT_NV12, 0, 0, V4L2_PIX_FMT_SGRBG10P, 2576, 1932,
		  6244224, { 7465248, 655872, 49152, 3072 } },
	};
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct icp_bps_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct vb2_queue *vq = kunit_kzalloc(test, sizeof(*vq), GFP_KERNEL);
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, vq);
	vq->drv_priv = ctx;
	for (i = 0; i < ARRAY_SIZE(want); i++) {
		unsigned int buffers = 1, planes = 0, sizes[VIDEO_MAX_PLANES] = {};

		memset(f, 0, sizeof(*f));
		f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		f->fmt.pix_mp.pixelformat = want[i].code;
		f->fmt.pix_mp.width = want[i].width;
		f->fmt.pix_mp.height = want[i].height;
		ctx->mode = icp_bps_mode(&f->fmt.pix_mp);
		KUNIT_EXPECT_EQ(test, icp_bps_try_fmt_out(NULL, NULL, f), 0);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.pixelformat, want[i].got_code);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.width, want[i].got_width);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.height, want[i].got_height);
		KUNIT_EXPECT_EQ(test, f->fmt.pix_mp.plane_fmt[0].sizeimage, want[i].raw);

		vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
		KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
		KUNIT_EXPECT_EQ(test, planes, 1);
		KUNIT_EXPECT_EQ(test, sizes[0], want[i].raw);
		vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
		planes = 0;
		KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
		KUNIT_EXPECT_EQ(test, planes, 4);
		for (j = 0; j < 4; j++)
			KUNIT_EXPECT_EQ(test, sizes[j], want[i].planes[j]);
		/* CREATE_BUFS with one byte less than the engine writes. */
		sizes[3]--;
		KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL),
				-EINVAL);
	}
}

/* The two jobs of a merged photo, as S_FMT chooses them: output first, then capture. */
static void bps_m2m_merge_formats(struct kunit *test)
{
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct icp_bps_color color = { .colorspace = V4L2_COLORSPACE_RAW };
	struct v4l2_frmsizeenum size = {};
	struct v4l2_fmtdesc desc = {};
	const struct icp_still_mode *mode;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, f);
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	pix->pixelformat = V4L2_PIX_FMT_QCOM_MF_MERGED;
	/* A full resolution is not merged, and a size between two is the nearer one. */
	pix->width = 640;
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_mode(pix), &icp_bps_modes_merged[3]);
	for (i = ICP_STILL_NUM_MODES; i--; ) {
		pix->width = icp_still_modes[i].image[ICP_STILL_NV12].width;
		pix->height = icp_still_modes[i].image[ICP_STILL_NV12].height;
		mode = icp_bps_mode(pix);
		KUNIT_EXPECT_PTR_EQ(test, mode,
				    &icp_bps_modes_merged[i < ICP_MF_NUM_MODES ? i : 0]);
	}
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_QCOM_MF_MERGED);
	KUNIT_EXPECT_EQ(test, pix->width, 4624);
	KUNIT_EXPECT_EQ(test, pix->num_planes, 1);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].bytesperline, 18624);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 32331264);
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(mode, V4L2_PIX_FMT_QCOM_BPS_PYR_REG), mode);
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_QCOM_BPS_PYR);
	KUNIT_EXPECT_EQ(test, pix->num_planes, 4);

	mode = icp_bps_cap_mode(&icp_still_modes[0], V4L2_PIX_FMT_QCOM_BPS_PYR_REG);
	KUNIT_EXPECT_PTR_EQ(test, mode, &icp_bps_modes_frame[0]);
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_QCOM_BPS_PYR_REG);
	KUNIT_ASSERT_EQ(test, pix->num_planes, 5);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 24054048);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[3].sizeimage, 10752);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[4].bytesperline, 1600);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[4].sizeimage, 2918400);
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_SGRBG10P);
	/* ... and back, on every camera; not in full resolution. */
	for (i = 0; i < ICP_STILL_NUM_MODES; i++) {
		mode = icp_bps_cap_mode(&icp_still_modes[i], V4L2_PIX_FMT_QCOM_BPS_PYR_REG);
		KUNIT_EXPECT_PTR_EQ(test, mode, i < ICP_MF_NUM_MODES ? &icp_bps_modes_frame[i] :
								       &icp_still_modes[i]);
		KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(mode, V4L2_PIX_FMT_QCOM_BPS_PYR),
				    &icp_still_modes[i]);
	}

	/* libcamera looks for the format in this list. */
	desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	desc.index = 1;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_fmt(NULL, NULL, &desc), 0);
	KUNIT_EXPECT_EQ(test, desc.pixelformat, V4L2_PIX_FMT_QCOM_BPS_PYR_REG);
	desc.index = 3;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_fmt(NULL, NULL, &desc), -EINVAL);
	size.pixel_format = V4L2_PIX_FMT_QCOM_BPS_PYR_REG;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_framesizes(NULL, NULL, &size), 0);
	KUNIT_EXPECT_EQ(test, size.discrete.width, 4624);
	size.index = 3;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_framesizes(NULL, NULL, &size), 0);
	KUNIT_EXPECT_EQ(test, size.discrete.width, 2576);
	size.index = 4;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_framesizes(NULL, NULL, &size), -EINVAL);
	size.pixel_format = V4L2_PIX_FMT_QCOM_BPS_PYR;
	size.index = 3;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_framesizes(NULL, NULL, &size), 0);
	KUNIT_EXPECT_EQ(test, size.discrete.width, 2576);
}

/* The jobs around a merge of raws: the format pair chooses them, for the main sensor only. */
static void bps_m2m_plain_formats(struct kunit *test)
{
	struct v4l2_format *f = kunit_kzalloc(test, sizeof(*f), GFP_KERNEL);
	struct icp_bps_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct vb2_queue *vq = kunit_kzalloc(test, sizeof(*vq), GFP_KERNEL);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct icp_bps_color color = { .colorspace = V4L2_COLORSPACE_RAW };
	unsigned int buffers = 1, planes = 0, sizes[VIDEO_MAX_PLANES] = {};
	struct v4l2_frmsizeenum size = { .pixel_format = V4L2_PIX_FMT_SGRBG10 };
	struct v4l2_fmtdesc desc = { .index = 2, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE };
	const struct icp_still_mode *mode;

	KUNIT_ASSERT_NOT_NULL(test, f);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, vq);

	/* A frame: packed raw in, one plane of plain raw out */
	mode = icp_bps_cap_mode(&icp_still_modes[0], V4L2_PIX_FMT_SGRBG10);
	KUNIT_EXPECT_PTR_EQ(test, mode, &icp_bps_mode_to_plain);
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_SGRBG10P);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 20086656);
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_SGRBG10);
	KUNIT_EXPECT_EQ(test, pix->num_planes, 1);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].bytesperline, 9248);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 32072064);

	/* The buffer holds the plain raw, not the DS4 plane of the same port in a photo. */
	ctx->mode = mode;
	vq->drv_priv = ctx;
	vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL), 0);
	KUNIT_EXPECT_EQ(test, planes, 1);
	KUNIT_EXPECT_EQ(test, sizes[0], 32072064);
	sizes[0]--;
	KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL), -EINVAL);
	sizes[0] = 2092800;
	KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL), -EINVAL);
	planes = 4;
	sizes[0] = 32072064;
	KUNIT_EXPECT_EQ(test, icp_bps_queue_setup(vq, &buffers, &planes, sizes, NULL), -EINVAL);

	/* ... and from there to each other job of a packed raw; other cameras have none. */
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(mode, V4L2_PIX_FMT_QCOM_BPS_PYR),
			    &icp_still_modes[0]);
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(mode, V4L2_PIX_FMT_QCOM_BPS_PYR_REG),
			    &icp_bps_modes_frame[0]);
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(&icp_bps_modes_frame[0], V4L2_PIX_FMT_SGRBG10),
			    mode);
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(&icp_bps_modes_frame[1], V4L2_PIX_FMT_SGRBG10),
			    &icp_still_modes[1]);
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(&icp_still_modes[1], V4L2_PIX_FMT_SGRBG10),
			    &icp_still_modes[1]);

	/* The merged raw: whatever the caller asks for, its size and the pyramid */
	memset(f, 0, sizeof(*f));
	f->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	pix->pixelformat = V4L2_PIX_FMT_SGRBG10;
	pix->width = 9248;
	pix->height = 6936;
	pix->plane_fmt[0].sizeimage = 1;
	mode = icp_bps_mode(pix);
	KUNIT_EXPECT_PTR_EQ(test, mode, &icp_bps_mode_from_plain);
	KUNIT_EXPECT_EQ(test, icp_bps_try_fmt_out(NULL, NULL, f), 0);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_SGRBG10);
	KUNIT_EXPECT_EQ(test, pix->width, 4624);
	KUNIT_EXPECT_EQ(test, pix->height, 3468);
	KUNIT_EXPECT_EQ(test, pix->num_planes, 1);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].bytesperline, 9248);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 32072064);
	KUNIT_EXPECT_PTR_EQ(test, icp_bps_cap_mode(mode, V4L2_PIX_FMT_SGRBG10), mode);
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	icp_bps_fill_format(mode, &color, f);
	KUNIT_EXPECT_EQ(test, pix->pixelformat, V4L2_PIX_FMT_QCOM_BPS_PYR);
	KUNIT_EXPECT_EQ(test, pix->num_planes, 4);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[0].sizeimage, 24054048);
	KUNIT_EXPECT_EQ(test, pix->plane_fmt[1].sizeimage, 2092800);

	KUNIT_EXPECT_EQ(test, icp_bps_enum_fmt(NULL, NULL, &desc), 0);
	KUNIT_EXPECT_EQ(test, desc.pixelformat, V4L2_PIX_FMT_SGRBG10);
	desc.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	desc.index = 3;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_fmt(NULL, NULL, &desc), 0);
	KUNIT_EXPECT_EQ(test, desc.pixelformat, V4L2_PIX_FMT_SGRBG10);
	KUNIT_EXPECT_EQ(test, icp_bps_enum_framesizes(NULL, NULL, &size), 0);
	KUNIT_EXPECT_EQ(test, size.discrete.width, 4624);
	size.index = 1;
	KUNIT_EXPECT_EQ(test, icp_bps_enum_framesizes(NULL, NULL, &size), -EINVAL);
}

/* The controls of libcamera a52q11 and older keep their sizes and offsets. */
static void bps_m2m_ctrl_old_abi(struct kunit *test)
{
	static const struct {
		u32 id;
		u16 offset, size;
	} old[] = {
		{ V4L2_CID_QCOM_ICP_BPS_WB, 4, 8 },
		{ V4L2_CID_QCOM_ICP_BPS_PDPC, 3516, 40 },
		{ V4L2_CID_QCOM_ICP_BPS_GIC, 3556, 140 },
		{ V4L2_CID_QCOM_ICP_BPS_HNR, 3696, 284 },
		{ V4L2_CID_QCOM_ICP_BPS_GIC_SCALE, 3980, 8 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(old); i++) {
		const struct icp_bps_ctrl *c = icp_bps_ctrl_find(old[i].id);

		KUNIT_ASSERT_NOT_NULL(test, c);
		KUNIT_EXPECT_EQ(test, c->offset, old[i].offset);
		KUNIT_EXPECT_EQ(test, c->size, old[i].size);
	}
}

static void bps_m2m_ctrl_defaults(struct kunit *test)
{
	struct icp_bps_ctx *ctx = bps_m2m_ctx(test);
	unsigned int i;

	/* Nothing applies until asked: the job is the template's. */
	KUNIT_EXPECT_EQ(test, ctx->params.valid, 0);
	/* Every default passes the range check, so it can be written back. */
	for (i = 0; i < ARRAY_SIZE(icp_bps_ctrls); i++) {
		struct v4l2_ctrl *c = v4l2_ctrl_find(&ctx->ctrls, icp_bps_ctrls[i].id);

		KUNIT_ASSERT_NOT_NULL(test, c);
		KUNIT_EXPECT_EQ(test, c->elems * sizeof(u16), icp_bps_ctrls[i].size);
		KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, c->id, c->p_cur.p), 0);
		/* ... and the job sees it, though nothing changed for V4L2 */
		KUNIT_EXPECT_MEMEQ(test, (u8 *)&ctx->params + icp_bps_ctrls[i].offset,
				   c->p_cur.p, icp_bps_ctrls[i].size);
	}
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

/*
 * The control framework does not call s_ctrl for a control that is set to the
 * value it already has. So what the controls report has to be what the job
 * uses, from the start and after every control was written with its default.
 */
static void bps_m2m_ctrls_are_the_job(struct kunit *test)
{
	struct icp_bps_ctx *ctx = bps_m2m_ctx(test);
	struct icp_bps_params *want = kunit_kzalloc(test, sizeof(*want), GFP_KERNEL);
	struct qcom_icp_bps_gic_scale other = { .pnr_scale = { 0, 1, 2, 3 } };
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, want);
	for (i = 0; i < ARRAY_SIZE(icp_bps_ctrls); i++)
		for (j = 0; j < icp_bps_ctrls[i].size; j += sizeof(u16))
			*(u16 *)((u8 *)want + icp_bps_ctrls[i].offset + j) = icp_bps_ctrls[i].def;
	KUNIT_EXPECT_EQ(test, want->wb.r, 1024);
	KUNIT_EXPECT_EQ(test, want->gic_scale.pnr_scale[3], 64);
	KUNIT_EXPECT_EQ(test, memcmp(&ctx->params, want, sizeof(*want)), 0);

	for (i = 0; i < ARRAY_SIZE(icp_bps_ctrls); i++)
		KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, icp_bps_ctrls[i].id,
						  (u8 *)want + icp_bps_ctrls[i].offset), 0);
	KUNIT_EXPECT_EQ(test, memcmp(&ctx->params, want, sizeof(*want)), 0);

	/* There and back: the default is a value like any other. */
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_GIC_SCALE, &other), 0);
	KUNIT_EXPECT_MEMEQ(test, &ctx->params.gic_scale, &other, sizeof(other));
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_GIC_SCALE,
					  &want->gic_scale), 0);
	KUNIT_EXPECT_EQ(test, memcmp(&ctx->params, want, sizeof(*want)), 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

/* A block with fields wider than the U16 carrier. */
static void bps_m2m_ctrl_wide(struct kunit *test)
{
	struct icp_bps_ctx *ctx = bps_m2m_ctx(test);
	struct qcom_icp_bps_gtm *gtm = kunit_kzalloc(test, sizeof(*gtm), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, gtm);
	gtm->base[63] = 0x3ffff;
	gtm->slope[0] = -1;
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_GTM, gtm), 0);
	KUNIT_EXPECT_EQ(test, ctx->params.gtm.base[63], 0x3ffff);
	KUNIT_EXPECT_EQ(test, ctx->params.gtm.slope[0], -1);
	gtm->base[0] = 0x40000;
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_GTM, gtm),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->params.gtm.base[0], 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

/*
 * The node changes to the template that a job's switches need, in place: a session
 * keeps the pointer. Needs the installed (private) files.
 */
static void bps_m2m_template(struct kunit *test)
{
	const struct icp_still_mode *mode[] = {
		&icp_still_modes[0], &icp_still_modes[1], &icp_still_modes[2],
		&icp_still_modes[3], &icp_bps_modes_frame[0], &icp_bps_modes_merged[0],
		&icp_bps_modes_frame[1], &icp_bps_modes_merged[1],
		&icp_bps_modes_frame[2], &icp_bps_modes_merged[2],
		&icp_bps_modes_frame[3], &icp_bps_modes_merged[3],
		&icp_still_modes[4], &icp_still_modes[5],
		&icp_bps_mode_to_plain, &icp_bps_mode_from_plain,
	};
	struct icp_bps_m2m *m2m = kunit_kzalloc(test, sizeof(*m2m), GFP_KERNEL);
	struct icp_bps_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	u8 *tiles = kunit_kmalloc(test, ICP_BPS_STRIPE_BYTES, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, m2m);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_NOT_NULL(test, tiles);
	m2m->provider = kunit_device_register(test, "icp-bps-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, m2m->provider);
	ctx->m2m = m2m;
	for (i = 0; i < ARRAY_SIZE(mode); i++) {
		const struct icp_bps_template *first;
		bool both = mode[i]->bps_fw_no_pnr;
		int ret;

		icp_bps_set_mode(ctx, mode[i]);
		KUNIT_EXPECT_NULL(test, ctx->tmpl);
		ctx->job_params.off = 0;
		ret = icp_bps_load_template(ctx);
		if (ret == -ENOENT)
			kunit_skip(test, "no private template");
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_TRUE(test, icp_bps_template_fits(mode[i], ctx->tmpl, 0));
		first = ctx->tmpl;
		memcpy(tiles, first->striping, ICP_BPS_STRIPE_BYTES);

		ctx->job_params.off = ICP_BPS_SET_GIC_SCALE;
		KUNIT_EXPECT_EQ(test, icp_bps_load_template(ctx),
				both || !icp_bps_raw_blocks(mode[i]) ? 0 : -EINVAL);
		KUNIT_EXPECT_PTR_EQ(test, ctx->tmpl, first);
		KUNIT_EXPECT_EQ(test, icp_bps_template_fits(mode[i], first, 0), !both);
		KUNIT_EXPECT_EQ(test, !!memcmp(tiles, first->striping, ICP_BPS_STRIPE_BYTES), both);

		ctx->job_params.off = 0;
		KUNIT_EXPECT_EQ(test, icp_bps_load_template(ctx), 0);
		KUNIT_EXPECT_PTR_EQ(test, ctx->tmpl, first);
		KUNIT_EXPECT_MEMEQ(test, tiles, first->striping, ICP_BPS_STRIPE_BYTES);
	}
	kfree(ctx->tmpl);
}

static void bps_m2m_ctrl_values(struct kunit *test)
{
	struct icp_bps_ctx *ctx = bps_m2m_ctx(test);
	struct v4l2_ctrl *blocks = v4l2_ctrl_find(&ctx->ctrls,
						  V4L2_CID_QCOM_ICP_BPS_BLOCKS);
	struct qcom_icp_bps_wb wb = { .r = 2000, .g = 1024, .b = 1500 };
	struct qcom_icp_bps_demosaic dm = { .lambda_g = 256 };
	struct qcom_icp_bps_cc cc = { .q_factor = 4 };

	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_WB, &wb), 0);
	KUNIT_EXPECT_EQ(test, ctx->params.wb.r, 2000);
	KUNIT_EXPECT_EQ(test, ctx->params.wb.b, 1500);
	KUNIT_EXPECT_EQ(test, ctx->params.valid, 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(blocks, QCOM_ICP_BPS_BLOCK_WB), 0);
	KUNIT_EXPECT_EQ(test, ctx->params.valid, ICP_BPS_SET_WB);
	KUNIT_EXPECT_EQ(test, icp_bps_params_check(&ctx->params), 0);

	/* A bad value is refused and the old one stays. */
	wb.g = 0;
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_WB, &wb), -ERANGE);
	KUNIT_EXPECT_EQ(test, ctx->params.wb.g, 1024);
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_DEMOSAIC, &dm),
			-ERANGE);
	KUNIT_EXPECT_EQ(test, bps_m2m_set(ctx, V4L2_CID_QCOM_ICP_BPS_CC, &cc), -ERANGE);
	/* Only what stock leaves out can be switched off. */
	KUNIT_EXPECT_EQ(test, ctx->params.off, 0);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(v4l2_ctrl_find(&ctx->ctrls,
						V4L2_CID_QCOM_ICP_BPS_MODULES_OFF),
					       QCOM_ICP_BPS_BLOCK_HNR | QCOM_ICP_BPS_BLOCK_GIC_SCALE |
					       QCOM_ICP_BPS_BLOCK_WB), 0);
	KUNIT_EXPECT_EQ(test, ctx->params.off, ICP_BPS_SET_HNR | ICP_BPS_SET_GIC_SCALE);
	KUNIT_EXPECT_EQ(test, ctx->params.valid, ICP_BPS_SET_WB);
	/* Bit 16 is not a block. */
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_s_ctrl(blocks, BIT(16)), 0);
	KUNIT_EXPECT_EQ(test, ctx->params.valid, 0);
	v4l2_ctrl_handler_free(&ctx->ctrls);
}

/* An ASYNC_ACK of 32 bytes and two payload words. */
static void bps_m2m_reply(u8 *p, u32 type, u32 opcode, u32 err, u32 rc, u32 value)
{
	memset(p, 0, 40);
	put_unaligned_le32(40, p);
	put_unaligned_le32(type, p + 4);
	put_unaligned_le32(opcode, p + 8);
	put_unaligned_le64(11, p + 12);
	put_unaligned_le64(12, p + 20);
	put_unaligned_le32(err, p + 28);
	put_unaligned_le32(rc, p + 32);
	put_unaligned_le32(value, p + 36);
}

static void bps_m2m_replies(struct kunit *test)
{
	const u32 ind = ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK;
	struct icp_hfi_session_result r = {};
	u8 p[40];

	bps_m2m_reply(p, ind, ICP_HFI_OP_BPS_CONFIG_IO, 0, 0, 160416);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_session_response(p, 40, ind, ICP_HFI_OP_BPS_CONFIG_IO,
						       11, 12, &r), 0);
	KUNIT_EXPECT_EQ(test, r.cdm_size, 160416);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_session_response(p, 40, ind, ICP_HFI_OP_BPS_CONFIG_IO,
						       11, 13, &r), -EAGAIN);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_session_response(p, 36, ind, ICP_HFI_OP_BPS_CONFIG_IO,
						       11, 12, &r), -EPROTO);
	bps_m2m_reply(p, ind, ICP_HFI_OP_BPS_FRAME_PROCESS, 0, 5, 0);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_session_response(p, 40, ind, ICP_HFI_OP_BPS_FRAME_PROCESS,
						       11, 12, &r), -EREMOTEIO);
	bps_m2m_reply(p, ind, ICP_HFI_OP_BPS_FRAME_PROCESS, 1, 0, 0);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_session_response(p, 40, ind, ICP_HFI_OP_BPS_FRAME_PROCESS,
						       11, 12, &r), -EREMOTEIO);
	bps_m2m_reply(p, ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, ICP_HFI_OP_BPS_ABORT,
		      ICP_HFI_ERR_ABORTED, 0, 0);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_session_response(p, 40,
						       ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK,
						       ICP_HFI_OP_BPS_ABORT, 11, 12, &r), 0);
}

static struct kunit_case bps_m2m_cases[] = {
	KUNIT_CASE(bps_m2m_formats),
	KUNIT_CASE(bps_m2m_sizes),
	KUNIT_CASE(bps_m2m_merge_formats),
	KUNIT_CASE(bps_m2m_plain_formats),
	KUNIT_CASE(bps_m2m_ctrl_defaults),
	KUNIT_CASE(bps_m2m_ctrls_are_the_job),
	KUNIT_CASE(bps_m2m_ctrl_old_abi),
	KUNIT_CASE(bps_m2m_template),
	KUNIT_CASE(bps_m2m_ctrl_values),
	KUNIT_CASE(bps_m2m_ctrl_wide),
	KUNIT_CASE(bps_m2m_replies),
	{}
};

static struct kunit_suite bps_m2m_suite = {
	.name = "qcom-icp-bps-m2m",
	.test_cases = bps_m2m_cases,
};

kunit_test_suite(bps_m2m_suite);
