// SPDX-License-Identifier: GPL-2.0-only
/*
 * IPE memory-to-memory video device: linear NV12 in, linear NV12 out, one
 * IPE frame per job in a session owned by the streaming context. The stages
 * (CST, LTM, CC, gamma LUT, 2D LUT, CV, chroma suppression, ASF, ANR, grain and
 * opt-in full-pass TF) are set through private array controls, see
 * include/uapi/linux/qcom-icp-ipe.h.
 *
 * A second, multi-planar device runs the stock multi-pass still: the output
 * queue takes the BPS capture layout (V4L2_PIX_FMT_QCOM_BPS_PYR: NV12, DS4,
 * DS16, DS64), capture is NV12, both in the picture size of one of the sensors.
 * Its stripes and the firmware settings the controls do not cover come from a
 * private stock template of that size.
 *
 * A third one, built the same way, runs the stock preview/video frame: NV12,
 * DS4, DS16 in, temporal filter with a per-stream reference pyramid. Its
 * sizes are those of the viewfinder and of the recordings.
 *
 * A fourth one merges several frames into one picture for a photo, one frame per
 * job; <linux/qcom-icp-bps.h> lists its jobs, each a pair of pixel formats.
 */

#include <linux/dma-buf.h>
#include <linux/fcntl.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include <linux/qcom-icp-bps.h>

#include "icp.h"
#include "icp-bps-job.h"
#include "icp-ipe.h"
#include "icp-ipe-m2m.h"

#define ICP_M2M_NAME		"qcom-icp-ipe"
#define ICP_M2M_STILL_NAME	"qcom-icp-ipe-still"
#define ICP_M2M_VIDEO_NAME	"qcom-icp-ipe-video"
#define ICP_M2M_MFNR_NAME	"qcom-icp-ipe-mfnr"
#define ICP_M2M_VIDEO_FW	"qcom/sm7125/a52q-ipe-video.bin"
#define ICP_M2M_VIDEO_FHD_FW	"qcom/sm7125/a52q-ipe-video-fhd.bin"
#define ICP_M2M_VIDEO_UHD_FW	"qcom/sm7125/a52q-ipe-video-uhd.bin"
#define ICP_M2M_VIDEO_UHD_FRONT_FW	"qcom/sm7125/a52q-ipe-video-uhd-front.bin"
#define ICP_M2M_FINAL_TWICE_FW	"qcom/sm7125/a52q-ipe-mfnr-final-9248x6936.bin"
#define ICP_M2M_FINAL_FW	"qcom/sm7125/a52q-ipe-mfnr-final.bin"
#define ICP_M2M_PLANES		(1 + ICP_IPE_NUM_DS)
#define ICP_M2M_VIDEO_PLANES	3	/* NV12, DS4, DS16 */

/* The input sizes of the video node, the default one first. */
static const struct v4l2_frmsize_discrete icp_m2m_video_sizes[] = {
	{ ICP_IPE_VIDEO_WIDTH, ICP_IPE_VIDEO_HEIGHT }, { 1920, 1088 }, { 3840, 2176 },
	{ 3264, 2160 }, { 2400, 1352 }, { 2304, 1296 }, { 1536, 864 }, { 2880, 1296 },
	{ 1728, 1728 }, { 3264, 1840 },
};

static const char * const icp_m2m_video_fw[] = {
	ICP_M2M_VIDEO_FW, ICP_M2M_VIDEO_FHD_FW, ICP_M2M_VIDEO_UHD_FW,
	ICP_M2M_VIDEO_UHD_FRONT_FW,
	"qcom/sm7125/a52q-ipe-video-2400x1352.bin",
	"qcom/sm7125/a52q-ipe-video-2304x1296.bin",
	"qcom/sm7125/a52q-ipe-video-1536x864.bin",
	"qcom/sm7125/a52q-ipe-video-2880x1296.bin",
	"qcom/sm7125/a52q-ipe-video-1728x1728.bin",
	"qcom/sm7125/a52q-ipe-video-3264x1840.bin",
};

static const char * const icp_m2m_mf_fw[ICP_MF_NUM_MODES] = {
	"qcom/sm7125/a52q-ipe-mfnr.bin", "qcom/sm7125/a52q-ipe-mfnr-4000x3000.bin",
	"qcom/sm7125/a52q-ipe-mfnr-3264x2448.bin", "qcom/sm7125/a52q-ipe-mfnr-2576x1932.bin",
};

/* The formats of the MFNR node: OUTPUT, then CAPTURE. */
static const struct {
	u32 format;
	const char *name;
} icp_m2m_mf_formats[2][3] = {
	{
		{ V4L2_PIX_FMT_QCOM_BPS_PYR, "QCOM BPS NV12+PD10 pyramid" },
		{ V4L2_PIX_FMT_QCOM_MF_DS4, "QCOM average DS4" },
		{ V4L2_PIX_FMT_QCOM_MF_PAIR, "QCOM average+new frame" },
	}, {
		{ V4L2_PIX_FMT_QCOM_MF_AVG, "QCOM average TP10+DS4" },
		{ V4L2_PIX_FMT_QCOM_MF_DS, "QCOM average DS16+DS64" },
		{ V4L2_PIX_FMT_QCOM_MF_MERGED, "QCOM merged picture" },
	},
};

/* Each job's pair of them. */
static const u8 icp_m2m_mf_job_formats[ICP_IPE_MF_NUM_JOBS][2] = {
	[ICP_IPE_MF_PREFILTER] = { 0, 0 },
	[ICP_IPE_MF_SCALE] = { 1, 1 },
	[ICP_IPE_MF_MERGE] = { 2, 0 },
	[ICP_IPE_MF_LAST] = { 2, 2 },
};

/* The stripe generator has profiles for these geometries only. */
static const struct v4l2_frmsize_discrete icp_m2m_sizes[] = {
	{ 128, 96 }, { 1280, 960 }, { 1440, 1080 }, { 1920, 1080 }, { 2016, 1136 },
	{ 2016, 1512 }, { 3264, 2448 }, { 4032, 3024 }, { 4624, 3468 },
};

struct icp_ipe_m2m {
	struct device *provider;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct work_struct work;
	/* All but the linear node are multi-planar. */
	bool still, video, mfnr;
	/*
	 * Loaded by the first job that needs them; one job at a time runs per device.
	 * The still node has one per size and that of a merged photo, and as many for
	 * pictures of twice the size. The last group holds layouts without TF.
	 */
	void *tmpl[2 * (ICP_STILL_NUM_MODES + 1) + ICP_STILL_NUM_MODES];
	/* Serializes the video node ioctls and both vb2 queues of every context. */
	struct mutex lock;
};

struct icp_m2m_ctx {
	struct v4l2_fh fh;
	struct icp_ipe_m2m *m2m;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_pix_format fmt;
	const struct icp_still_mode *mode;	/* still and MFNR node; fmt follows it */
	bool twice;				/* its pictures have twice the size of fmt */
	enum icp_ipe_mf_job mf_job;		/* MFNR node */
	struct icp_ipe_session *session;
	const void *session_tmpl;
	u32 sequence;
	bool session_tf;
	bool tf_reset;
	/* Control state (under the handler lock) and the copy for one job. */
	struct icp_ipe_iq iq;
	struct icp_ipe_iq job_iq;
	/* Video: the previous frame's controls, and frames since the TF reset. */
	struct icp_ipe_iq prev_iq;
	unsigned int history;
};

static bool icp_m2m_mplane(const struct icp_ipe_m2m *m2m)
{
	return m2m->still || m2m->video || m2m->mfnr;
}

struct icp_m2m_buffer {
	struct v4l2_m2m_buffer m2m;
	struct dma_buf *exported[VIDEO_MAX_PLANES];
};

static struct icp_m2m_ctx *icp_m2m_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct icp_m2m_ctx, fh);
}

/* NV12 at one stride for both queues: 16-byte aligned, width..ALIGN(width, 64). */
static void icp_m2m_prepare_format(struct v4l2_pix_format *pix)
{
	const struct v4l2_frmsize_discrete *size;
	u32 bpl;

	size = v4l2_find_nearest_size(icp_m2m_sizes, ARRAY_SIZE(icp_m2m_sizes),
				      width, height, pix->width, pix->height);
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->width = size->width;
	pix->height = size->height;
	bpl = pix->bytesperline;
	if (bpl < pix->width || bpl > ALIGN(pix->width, 64) || !IS_ALIGNED(bpl, 16))
		bpl = ALIGN(pix->width, 64);
	pix->bytesperline = bpl;
	pix->sizeimage = bpl * pix->height * 3 / 2;
	pix->field = V4L2_FIELD_NONE;
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
		pix->colorspace = V4L2_COLORSPACE_JPEG;
}

static int icp_m2m_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, KBUILD_MODNAME, sizeof(cap->driver));
	strscpy(cap->card, video_devdata(file)->name, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(icp_m2m_file2ctx(file)->m2m->provider));
	return 0;
}

static int icp_m2m_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;
	return 0;
}

static int icp_m2m_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	if (fsize->pixel_format != V4L2_PIX_FMT_NV12 ||
	    fsize->index >= ARRAY_SIZE(icp_m2m_sizes))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete = icp_m2m_sizes[fsize->index];
	return 0;
}

static int icp_m2m_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix = icp_m2m_file2ctx(file)->fmt;
	return 0;
}

/* The capture format always equals the output format: the IPE does not scale. */
static int icp_m2m_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix = icp_m2m_file2ctx(file)->fmt;
	return 0;
}

static int icp_m2m_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	icp_m2m_prepare_format(&f->fmt.pix);
	return 0;
}

static int icp_m2m_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	f->fmt.pix = ctx->fmt;
	return 0;
}

static int icp_m2m_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	icp_m2m_prepare_format(&f->fmt.pix);
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE)))
		return -EBUSY;
	ctx->fmt = f->fmt.pix;
	return 0;
}

static unsigned int icp_m2m_planes(struct icp_m2m_ctx *ctx, enum v4l2_buf_type type)
{
	if (ctx->m2m->mfnr) {
		const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[ctx->mf_job];

		return V4L2_TYPE_IS_OUTPUT(type) ? ports->inputs : ports->images - ports->inputs;
	}
	if (!icp_m2m_mplane(ctx->m2m) || !V4L2_TYPE_IS_OUTPUT(type))
		return 1;
	return ctx->m2m->video ? ICP_M2M_VIDEO_PLANES : ICP_M2M_PLANES;
}

/* Video node only */
static const struct icp_ipe_video_size *icp_m2m_video_size(struct icp_m2m_ctx *ctx)
{
	return icp_ipe_video_size(ctx->fmt.width, ctx->fmt.height);
}

static u32 icp_m2m_video_out_size(const struct icp_ipe_video_size *size)
{
	return size->out_stride * size->out_lines * 3 / 2;
}

static u32 icp_m2m_plane_size(struct icp_m2m_ctx *ctx, unsigned int plane)
{
	if (!plane)
		return ctx->fmt.sizeimage;
	return ctx->m2m->video ?
		icp_ipe_video_ds_bytes(&icp_m2m_video_size(ctx)->ds[plane - 1]) :
		icp_still_size(ctx->mode, ICP_STILL_NV12 + plane);
}

static const struct icp_ipe_mf_layout *icp_m2m_mf_layout(const struct icp_still_mode *mode,
							 enum icp_ipe_mf_job job,
							 enum v4l2_buf_type type,
							 unsigned int plane)
{
	const struct icp_still_plane *nv12 = &mode->image[ICP_STILL_NV12];

	return icp_ipe_mf_layout(nv12->width, nv12->height, job, plane +
				 (V4L2_TYPE_IS_OUTPUT(type) ? 0 : icp_ipe_mf_ports[job].inputs));
}

static int icp_m2m_still_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		f->pixelformat = V4L2_PIX_FMT_QCOM_BPS_PYR;
		strscpy(f->description, "QCOM BPS NV12+PD10 pyramid",
			sizeof(f->description));
	} else {
		f->pixelformat = V4L2_PIX_FMT_NV12;
	}
	return 0;
}

static int icp_m2m_still_enum_framesizes(struct file *file, void *priv,
					 struct v4l2_frmsizeenum *fsize)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);
	const struct icp_still_plane *size;

	if ((fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
	     fsize->pixel_format != V4L2_PIX_FMT_QCOM_BPS_PYR) ||
	    fsize->index >= (ctx->m2m->video ? ARRAY_SIZE(icp_m2m_video_sizes) :
					       ICP_STILL_NUM_MODES))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	if (ctx->m2m->video) {
		fsize->discrete = icp_m2m_video_sizes[fsize->index];
		return 0;
	}
	size = &icp_still_modes[fsize->index].image[ICP_STILL_NV12];
	fsize->discrete.width = size->width;
	fsize->discrete.height = size->height;
	return 0;
}

static void icp_m2m_fill_video_fmt(struct icp_m2m_ctx *ctx, const struct icp_ipe_video_size *size,
				   struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i;

	memset(pix, 0, sizeof(*pix));
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	pix->num_planes = icp_m2m_planes(ctx, f->type);
	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		pix->pixelformat = V4L2_PIX_FMT_NV12;
		pix->width = size->out_width;
		pix->height = size->out_lines;
		pix->plane_fmt[0].bytesperline = size->out_stride;
		pix->plane_fmt[0].sizeimage = icp_m2m_video_out_size(size);
		return;
	}
	pix->pixelformat = V4L2_PIX_FMT_QCOM_BPS_PYR;
	pix->width = size->width;
	pix->height = size->height;
	pix->plane_fmt[0].bytesperline = size->width;
	pix->plane_fmt[0].sizeimage = size->width * size->height * 3 / 2;
	for (i = 1; i < pix->num_planes; i++) {
		pix->plane_fmt[i].bytesperline = size->ds[i - 1].stride;
		pix->plane_fmt[i].sizeimage = icp_ipe_video_ds_bytes(&size->ds[i - 1]);
	}
}

static void icp_m2m_fill_still_fmt(struct icp_m2m_ctx *ctx, const struct icp_still_mode *mode,
				   struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i;

	memset(pix, 0, sizeof(*pix));
	pix->width = mode->image[ICP_STILL_NV12].width;
	pix->height = mode->image[ICP_STILL_NV12].height;
	pix->pixelformat = V4L2_TYPE_IS_OUTPUT(f->type) ? V4L2_PIX_FMT_QCOM_BPS_PYR :
							  V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	pix->num_planes = icp_m2m_planes(ctx, f->type);
	for (i = 0; i < pix->num_planes; i++) {
		pix->plane_fmt[i].bytesperline = mode->image[ICP_STILL_NV12 + i].stride;
		pix->plane_fmt[i].sizeimage = icp_still_size(mode, ICP_STILL_NV12 + i);
	}
}

static void icp_m2m_fill_picture_fmt(struct icp_m2m_ctx *ctx, bool twice, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	if (ctx->m2m->video) {
		icp_m2m_fill_video_fmt(ctx, icp_m2m_video_size(ctx), f);
		return;
	}
	icp_m2m_fill_still_fmt(ctx, ctx->mode, f);
	pix->width <<= twice;
	pix->height <<= twice;
	pix->plane_fmt[0].bytesperline <<= twice;
	pix->plane_fmt[0].sizeimage <<= 2 * twice;
}

static void icp_m2m_set_video_size(struct icp_m2m_ctx *ctx, const struct icp_ipe_video_size *size)
{
	ctx->fmt.width = size->width;
	ctx->fmt.height = size->height;
	ctx->fmt.bytesperline = size->width;
	ctx->fmt.sizeimage = size->width * size->height * 3 / 2;
}

static void icp_m2m_set_still_mode(struct icp_m2m_ctx *ctx, const struct icp_still_mode *mode)
{
	const struct icp_still_plane *nv12 = &mode->image[ICP_STILL_NV12];

	ctx->mode = mode;
	ctx->twice = false;
	ctx->fmt.width = nv12->width;
	ctx->fmt.height = nv12->height;
	ctx->fmt.bytesperline = nv12->stride;
	ctx->fmt.sizeimage = icp_still_size(mode, ICP_STILL_NV12);
}

static int icp_m2m_still_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	icp_m2m_fill_picture_fmt(ctx, ctx->twice && !V4L2_TYPE_IS_OUTPUT(f->type), f);
	return 0;
}

/* The output queue decides, but for a picture of twice its size where stock has that. */
static bool icp_m2m_still_twice(struct icp_m2m_ctx *ctx, const struct v4l2_format *f)
{
	return ctx->mode && ctx->mode->ipe_twice_fw &&
	       f->fmt.pix_mp.width == 2 * ctx->fmt.width &&
	       f->fmt.pix_mp.height == 2 * ctx->fmt.height;
}

static int icp_m2m_still_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	icp_m2m_fill_picture_fmt(ctx, icp_m2m_still_twice(ctx, f), f);
	return 0;
}

static int icp_m2m_still_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);
	bool twice = icp_m2m_still_twice(ctx, f);

	if (twice != ctx->twice &&
	    (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) ||
	     vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE))))
		return -EBUSY;
	ctx->twice = twice;
	icp_m2m_fill_picture_fmt(ctx, twice, f);
	return 0;
}

static int icp_m2m_still_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	if (ctx->m2m->video) {
		const struct icp_ipe_video_size *size =
			icp_ipe_video_size(f->fmt.pix_mp.width, f->fmt.pix_mp.height);

		if (!size)
			size = icp_ipe_video_size(ICP_IPE_VIDEO_WIDTH, ICP_IPE_VIDEO_HEIGHT);
		icp_m2m_fill_video_fmt(ctx, size, f);
		return 0;
	}
	icp_m2m_fill_still_fmt(ctx, icp_still_mode_nearest(f->fmt.pix_mp.width,
							   f->fmt.pix_mp.height, true, true), f);
	return 0;
}

static int icp_m2m_still_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);
	const struct icp_still_mode *mode;

	icp_m2m_still_try_fmt_out(file, priv, f);
	mode = ctx->m2m->video ? NULL : icp_still_mode_find(f->fmt.pix_mp.width,
							    f->fmt.pix_mp.height);
	if (ctx->m2m->video ? f->fmt.pix_mp.width == ctx->fmt.width : mode == ctx->mode && !ctx->twice)
		return 0;
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	if (ctx->m2m->video)
		icp_m2m_set_video_size(ctx, icp_ipe_video_size(f->fmt.pix_mp.width,
							       f->fmt.pix_mp.height));
	else
		icp_m2m_set_still_mode(ctx, mode);
	return 0;
}

static int icp_m2m_mf_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	const unsigned int queue = !V4L2_TYPE_IS_OUTPUT(f->type);

	if (f->index >= ARRAY_SIZE(icp_m2m_mf_formats[queue]))
		return -EINVAL;
	f->pixelformat = icp_m2m_mf_formats[queue][f->index].format;
	strscpy(f->description, icp_m2m_mf_formats[queue][f->index].name, sizeof(f->description));
	return 0;
}

static int icp_m2m_mf_enum_framesizes(struct file *file, void *priv,
				      struct v4l2_frmsizeenum *fsize)
{
	unsigned int i;

	for (i = 0; i < 2 * ARRAY_SIZE(icp_m2m_mf_formats[0]); i++)
		if (fsize->pixel_format == icp_m2m_mf_formats[i / 3][i % 3].format)
			break;
	if (fsize->index >= ICP_MF_NUM_MODES || i == 2 * ARRAY_SIZE(icp_m2m_mf_formats[0]))
		return -EINVAL;
	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = icp_still_modes[fsize->index].image[ICP_STILL_NV12].width;
	fsize->discrete.height = icp_still_modes[fsize->index].image[ICP_STILL_NV12].height;
	return 0;
}

/*
 * The output format is the size and the job, the first frame's for an unknown one; the
 * capture format can only turn a merge into the last one and back.
 */
static enum icp_ipe_mf_job icp_m2m_mf_find(const struct icp_m2m_ctx *ctx,
					   const struct v4l2_format *f)
{
	const u32 format = f->fmt.pix_mp.pixelformat;

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		return format == V4L2_PIX_FMT_QCOM_MF_PAIR ? ICP_IPE_MF_MERGE :
		       format == V4L2_PIX_FMT_QCOM_MF_DS4 ? ICP_IPE_MF_SCALE :
							    ICP_IPE_MF_PREFILTER;
	if (ctx->mf_job != ICP_IPE_MF_MERGE && ctx->mf_job != ICP_IPE_MF_LAST)
		return ctx->mf_job;
	return format == V4L2_PIX_FMT_QCOM_MF_MERGED ? ICP_IPE_MF_LAST : ICP_IPE_MF_MERGE;
}

static const struct icp_still_mode *icp_m2m_mf_mode(const struct icp_m2m_ctx *ctx,
						    const struct v4l2_format *f)
{
	return !V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->mode :
	       &icp_still_modes[icp_mf_mode_nearest(f->fmt.pix_mp.width, f->fmt.pix_mp.height)];
}

static void icp_m2m_mf_fill_fmt(const struct icp_still_mode *mode, enum icp_ipe_mf_job job,
				struct v4l2_format *f)
{
	const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[job];
	const bool output = V4L2_TYPE_IS_OUTPUT(f->type);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i;

	memset(pix, 0, sizeof(*pix));
	pix->width = mode->image[ICP_STILL_NV12].width;
	pix->height = mode->image[ICP_STILL_NV12].height;
	pix->pixelformat = icp_m2m_mf_formats[!output][icp_m2m_mf_job_formats[job][!output]].format;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_JPEG;
	pix->num_planes = output ? ports->inputs : ports->images - ports->inputs;
	for (i = 0; i < pix->num_planes; i++) {
		const struct icp_ipe_mf_layout *layout = icp_m2m_mf_layout(mode, job, f->type, i);

		pix->plane_fmt[i].bytesperline = layout->stride[0];
		pix->plane_fmt[i].sizeimage = layout->size;
	}
}

static int icp_m2m_mf_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	icp_m2m_mf_fill_fmt(ctx->mode, ctx->mf_job, f);
	return 0;
}

static int icp_m2m_mf_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	icp_m2m_mf_fill_fmt(icp_m2m_mf_mode(ctx, f), icp_m2m_mf_find(ctx, f), f);
	return 0;
}

static int icp_m2m_mf_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);
	const enum icp_ipe_mf_job job = icp_m2m_mf_find(ctx, f);

	/* No session is left of the old job: it ended when the capture queue stopped. */
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	icp_m2m_set_still_mode(ctx, icp_m2m_mf_mode(ctx, f));
	ctx->mf_job = job;
	icp_m2m_mf_fill_fmt(ctx->mode, job, f);
	return 0;
}

static const struct v4l2_ioctl_ops icp_m2m_mf_ioctl_ops = {
	.vidioc_querycap		= icp_m2m_querycap,
	.vidioc_enum_framesizes		= icp_m2m_mf_enum_framesizes,
	.vidioc_enum_fmt_vid_cap	= icp_m2m_mf_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= icp_m2m_mf_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= icp_m2m_mf_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= icp_m2m_mf_s_fmt,
	.vidioc_enum_fmt_vid_out	= icp_m2m_mf_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane	= icp_m2m_mf_g_fmt,
	.vidioc_try_fmt_vid_out_mplane	= icp_m2m_mf_try_fmt,
	.vidioc_s_fmt_vid_out_mplane	= icp_m2m_mf_s_fmt,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_log_status		= v4l2_ctrl_log_status,
	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

static const struct v4l2_ioctl_ops icp_m2m_still_ioctl_ops = {
	.vidioc_querycap		= icp_m2m_querycap,
	.vidioc_enum_framesizes		= icp_m2m_still_enum_framesizes,
	.vidioc_enum_fmt_vid_cap	= icp_m2m_still_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= icp_m2m_still_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= icp_m2m_still_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane	= icp_m2m_still_s_fmt_cap,
	.vidioc_enum_fmt_vid_out	= icp_m2m_still_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane	= icp_m2m_still_fmt,
	.vidioc_try_fmt_vid_out_mplane	= icp_m2m_still_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane	= icp_m2m_still_s_fmt_out,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_log_status		= v4l2_ctrl_log_status,
	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

static const struct v4l2_ioctl_ops icp_m2m_ioctl_ops = {
	.vidioc_querycap		= icp_m2m_querycap,
	.vidioc_enum_framesizes		= icp_m2m_enum_framesizes,
	.vidioc_enum_fmt_vid_cap	= icp_m2m_enum_fmt,
	.vidioc_g_fmt_vid_cap		= icp_m2m_g_fmt,
	.vidioc_try_fmt_vid_cap		= icp_m2m_try_fmt_cap,
	.vidioc_s_fmt_vid_cap		= icp_m2m_s_fmt_cap,
	.vidioc_enum_fmt_vid_out	= icp_m2m_enum_fmt,
	.vidioc_g_fmt_vid_out		= icp_m2m_g_fmt,
	.vidioc_try_fmt_vid_out		= icp_m2m_try_fmt_out,
	.vidioc_s_fmt_vid_out		= icp_m2m_s_fmt_out,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_log_status		= v4l2_ctrl_log_status,
	.vidioc_subscribe_event		= v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* The template is stock-derived and so is loaded at run time. */
static void *icp_m2m_load(struct device *dev, const char *name, size_t size)
{
	const struct firmware *fw;
	void *data;
	int ret;

	ret = request_firmware(&fw, name, dev);
	if (ret)
		return ERR_PTR(ret);
	if (fw->size != size)
		data = ERR_PTR(-EINVAL);
	else
		data = kmemdup(fw->data, size, GFP_KERNEL) ?: ERR_PTR(-ENOMEM);
	release_firmware(fw);
	return data;
}

/* The template of this job; the linear node has none. */
static const void *icp_m2m_template(struct icp_m2m_ctx *ctx)
{
	struct icp_ipe_m2m *m2m = ctx->m2m;
	size_t size = sizeof(struct icp_ipe_mf);
	const char *name = NULL;
	unsigned int i = 0;
	void *data;

	if (!icp_m2m_mplane(m2m))
		return NULL;
	if (m2m->mfnr) {
		i = ctx->mode - icp_still_modes;
		name = icp_m2m_mf_fw[i];
	}
	if (m2m->still) {
		size = sizeof(struct icp_ipe_still) + ICP_IPE_STILL_STRIPE_SIZE *
		       (ctx->twice ? ctx->mode->ipe_twice_more : ctx->mode->ipe_more);
		i = ctx->mode - icp_still_modes;
		name = ctx->twice ? ctx->mode->ipe_twice_fw : ctx->mode->ipe_fw;
		/*
		 * The main camera's settings of a merged photo, and only those, switch the
		 * DS64 pass off. With the others' the job is that of a single photo.
		 */
		if (!i && !ctx->job_iq.anr_dc[ICP_IPE_NUM_DS - 1].params[0]) {
			i = ICP_STILL_NUM_MODES;
			name = ctx->twice ? ICP_M2M_FINAL_TWICE_FW : ICP_M2M_FINAL_FW;
		}
		if (ctx->twice) {
			i += ICP_STILL_NUM_MODES + 1;
		} else if (ctx->mode->ipe_fw_no_tf && !ctx->job_iq.tf_enable) {
			i += 2 * (ICP_STILL_NUM_MODES + 1);
			name = ctx->mode->ipe_fw_no_tf;
		}
	}
	if (m2m->video) {
		size = icp_ipe_video_bytes(icp_m2m_video_size(ctx));
		while (icp_m2m_video_sizes[i].width != ctx->fmt.width ||
		       icp_m2m_video_sizes[i].height != ctx->fmt.height)
			i++;
		name = icp_m2m_video_fw[i];
	}
	if (!m2m->tmpl[i]) {
		data = icp_m2m_load(m2m->provider, name, size);
		if (IS_ERR(data))
			return data;
		m2m->tmpl[i] = data;
	}
	return m2m->tmpl[i];
}

static struct dma_buf *icp_m2m_dmabuf(struct vb2_v4l2_buffer *vbuf, unsigned int plane)
{
	struct icp_m2m_buffer *buf = container_of(vbuf, struct icp_m2m_buffer, m2m.vb);

	if (vbuf->vb2_buf.memory == VB2_MEMORY_DMABUF)
		return vbuf->vb2_buf.planes[plane].dbuf;
	return buf->exported[plane];
}

/*
 * Whether the firmware may keep what it calculated for the previous frame:
 * every control but the ICA2 LUT is unchanged, and the previous frame already
 * had a reference.
 */
static bool icp_m2m_iq_repeat(struct icp_m2m_ctx *ctx)
{
	struct icp_ipe_iq *iq = &ctx->job_iq, *prev = &ctx->prev_iq;
	bool repeat;

	memcpy(prev->ica2_lut, iq->ica2_lut, sizeof(prev->ica2_lut));
	repeat = ctx->history >= 2 && !memcmp(prev, iq, sizeof(*iq));
	memcpy(prev, iq, sizeof(*prev));
	ctx->history = min(ctx->history + 1, 2U);
	return repeat;
}

static u32 icp_m2m_queue_size(struct icp_m2m_ctx *ctx, unsigned int type, unsigned int plane)
{
	if (ctx->m2m->mfnr)
		return icp_m2m_mf_layout(ctx->mode, ctx->mf_job, type, plane)->size;
	if (ctx->m2m->video && !V4L2_TYPE_IS_OUTPUT(type))
		return icp_m2m_video_out_size(icp_m2m_video_size(ctx));
	if (ctx->twice && !V4L2_TYPE_IS_OUTPUT(type))
		return 4 * ctx->fmt.sizeimage;
	return icp_m2m_plane_size(ctx, plane);
}

static void icp_m2m_work(struct work_struct *work)
{
	struct icp_ipe_m2m *m2m = container_of(work, struct icp_ipe_m2m, work);
	struct icp_m2m_ctx *ctx = v4l2_m2m_get_curr_priv(m2m->m2m_dev);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	struct dma_buf *images[ICP_IPE_MF_MAX_IMAGES];
	unsigned int keep = 0, i, n;
	const void *tmpl;
	bool tf;
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct vb2_v4l2_buffer *src, *dst;
	int ret = 0;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	mutex_lock(ctx->ctrls.lock);
	ctx->job_iq = ctx->iq;
	{
		bool reset = ctx->tf_reset;

		ctx->tf_reset = false;
		/*
		 * The snapshot is taken; the firmware round trips below touch only
		 * work-owned state and must not block S_CTRL.
		 */
		mutex_unlock(ctx->ctrls.lock);
		/* The still and the merges run TF without history. */
		tf = m2m->video || (ctx->job_iq.tf_enable && !icp_m2m_mplane(m2m));
		tmpl = icp_m2m_template(ctx);
		if (IS_ERR(tmpl)) {
			ret = PTR_ERR(tmpl);
		} else if (ctx->session &&
			   (ctx->session_tf != tf || ctx->session_tmpl != tmpl)) {
			ret = icp_ipe_session_destroy(ctx->session);
			ctx->session = NULL;
			ctx->session_tf = false;
		}
		if (!ctx->session && !ret) {
			const struct icp_ipe_config config = {
				.width = ctx->fmt.width, .height = ctx->fmt.height,
				.stride = ctx->fmt.bytesperline, .tf_enable = tf,
				.still = m2m->still ? tmpl : NULL, .twice = ctx->twice,
				.video = m2m->video ? tmpl : NULL,
				.mf = m2m->mfnr ? tmpl : NULL, .mf_job = ctx->mf_job,
			};

			ret = m2m->still || m2m->mfnr ?
				icp_ipe_still_session_create(m2m->provider, &ctx->session) :
				icp_ipe_session_create(m2m->provider, &ctx->session);
			if (!ret)
				ret = icp_ipe_session_configure(ctx->session, &config, &requirements);
			if (ret) {
				if (ctx->session)
					icp_ipe_session_destroy(ctx->session);
				ctx->session = NULL;
			} else {
				ctx->session_tf = config.tf_enable;
				ctx->session_tmpl = tmpl;
			}
		}
		if (!ret && reset && ctx->session_tf)
			ret = icp_ipe_session_reset_tf(ctx->session);
		if (reset)
			ctx->history = 0;
		ctx->job_iq.repeat = m2m->video && icp_m2m_iq_repeat(ctx);
	}
	/*
	 * Imported DMA-BUFs stay mapped for the session (the stream): CPU users
	 * sync through their exporter. MMAP exports of our vmalloc memory have no
	 * such protocol and keep the per-frame map, whose sync covers them.
	 */
	if (src->vb2_buf.memory == VB2_MEMORY_DMABUF)
		keep = icp_m2m_mplane(m2m) ? ICP_IPE_KEEP_INPUT | ICP_IPE_KEEP_DS :
						   ICP_IPE_KEEP_INPUT;
	if (dst->vb2_buf.memory == VB2_MEMORY_DMABUF)
		keep |= ICP_IPE_KEEP_OUTPUT;
	n = src->vb2_buf.num_planes;
	for (i = 0; i < n; i++)
		images[i] = icp_m2m_dmabuf(src, i);
	for (i = 0; i < dst->vb2_buf.num_planes; i++)
		images[n + i] = icp_m2m_dmabuf(dst, i);
	if (!ret && m2m->mfnr)
		ret = icp_ipe_session_process_mf(ctx->session, images,
			ctx->mf_job == ICP_IPE_MF_SCALE ? NULL : &ctx->job_iq, ctx->sequence,
			&status);
	else if (!ret)
		ret = icp_ipe_session_process_keep(ctx->session, images[0], images[n],
			icp_m2m_mplane(m2m) ? &images[1] : NULL, &ctx->job_iq, keep,
			ctx->sequence, &status);
	if (ret) {
		dev_err_ratelimited(m2m->provider, "IPE frame %u failed: %d\n", ctx->sequence, ret);
		ctx->history = 0;
		/* The session may have ended with the firmware: the next job opens a new one. */
		if (ctx->session)
			icp_ipe_session_destroy(ctx->session);
		ctx->session = NULL;
		ctx->session_tf = false;
	} else {
		state = VB2_BUF_STATE_DONE;
	}
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	for (i = 0; i < dst->vb2_buf.num_planes; i++)
		vb2_set_plane_payload(&dst->vb2_buf, i,
				      icp_m2m_queue_size(ctx, dst->vb2_buf.type, i));
	/* The session keeps buffers of an uncertain frame; nothing more runs here. */
	if (status.dma_retained || status.dma_uncertain) {
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
	v4l2_m2m_buf_done_and_job_finish(m2m->m2m_dev, ctx->fh.m2m_ctx, state);
}

/* The IPE call sleeps under the provider lock, so it runs from a work item. */
static void icp_m2m_device_run(void *priv)
{
	struct icp_m2m_ctx *ctx = priv;

	queue_work(system_dfl_wq, &ctx->m2m->work);
}

static const struct v4l2_m2m_ops icp_m2m_ops = {
	.device_run = icp_m2m_device_run,
};

static int icp_m2m_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct icp_m2m_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int num = icp_m2m_planes(ctx, vq->type), i;

	if (*nplanes) {
		if (*nplanes != num)
			return -EINVAL;
		for (i = 0; i < num; i++)
			if (sizes[i] < icp_m2m_queue_size(ctx, vq->type, i))
				return -EINVAL;
		return 0;
	}
	for (i = 0; i < num; i++)
		sizes[i] = icp_m2m_queue_size(ctx, vq->type, i);
	*nplanes = num;
	return 0;
}

static void icp_m2m_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct icp_m2m_buffer *buf = container_of(vbuf, struct icp_m2m_buffer, m2m.vb);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(buf->exported); i++) {
		if (buf->exported[i])
			dma_buf_put(buf->exported[i]);
		buf->exported[i] = NULL;
	}
}

/* MMAP buffers are handed to the IPE as their own DMA-BUF exports. */
static int icp_m2m_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct icp_m2m_buffer *buf = container_of(vbuf, struct icp_m2m_buffer, m2m.vb);
	struct dma_buf *dmabuf;
	unsigned int i;

	if (vb->memory != VB2_MEMORY_MMAP)
		return 0;
	for (i = 0; i < vb->num_planes; i++) {
		dmabuf = vb->vb2_queue->mem_ops->get_dmabuf(vb, vb->planes[i].mem_priv,
							    O_RDWR);
		if (IS_ERR_OR_NULL(dmabuf)) {
			icp_m2m_buf_cleanup(vb);
			return dmabuf ? PTR_ERR(dmabuf) : -ENOMEM;
		}
		buf->exported[i] = dmabuf;
	}
	return 0;
}

static int icp_m2m_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int icp_m2m_buf_prepare(struct vb2_buffer *vb)
{
	struct icp_m2m_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	unsigned int i;

	/* The engine addresses every plane from the start of its buffer. */
	for (i = 0; i < vb->num_planes; i++)
		if (vb2_plane_size(vb, i) < icp_m2m_queue_size(ctx, vb->type, i) ||
		    vb->planes[i].data_offset)
			return -EINVAL;
	return 0;
}

static void icp_m2m_buf_queue(struct vb2_buffer *vb)
{
	struct icp_m2m_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int icp_m2m_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct icp_m2m_ctx *ctx = vb2_get_drv_priv(vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ctx->sequence = 0;
	return 0;
}

/* The m2m core has cancelled the running job, so the session is idle. */
static void icp_m2m_stop_streaming(struct vb2_queue *vq)
{
	struct icp_m2m_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
	if (ctx->session) {
		icp_ipe_session_destroy(ctx->session);
		ctx->session = NULL;
		ctx->session_tf = false;
	}
}

static const struct vb2_ops icp_m2m_qops = {
	.queue_setup		= icp_m2m_queue_setup,
	.buf_init		= icp_m2m_buf_init,
	.buf_cleanup		= icp_m2m_buf_cleanup,
	.buf_out_validate	= icp_m2m_buf_out_validate,
	.buf_prepare		= icp_m2m_buf_prepare,
	.buf_queue		= icp_m2m_buf_queue,
	.start_streaming	= icp_m2m_start_streaming,
	.stop_streaming		= icp_m2m_stop_streaming,
};

static int icp_m2m_init_vq(struct icp_m2m_ctx *ctx, struct vb2_queue *vq,
			   enum v4l2_buf_type type)
{
	vq->type = type;
	vq->io_modes = VB2_MMAP | VB2_DMABUF;
	vq->drv_priv = ctx;
	vq->buf_struct_size = sizeof(struct icp_m2m_buffer);
	vq->ops = &icp_m2m_qops;
	/* The IPE maps every image itself through DMA-BUF; no device mapping here. */
	vq->mem_ops = &vb2_vmalloc_memops;
	vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	vq->lock = &ctx->m2m->lock;
	vq->dev = ctx->m2m->provider;
	return vb2_queue_init(vq);
}

static int icp_m2m_queue_init(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	bool still = icp_m2m_mplane(((struct icp_m2m_ctx *)priv)->m2m);
	int ret = icp_m2m_init_vq(priv, src_vq, still ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE :
							 V4L2_BUF_TYPE_VIDEO_OUTPUT);

	return ret ?: icp_m2m_init_vq(priv, dst_vq,
				      still ? V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE :
					      V4L2_BUF_TYPE_VIDEO_CAPTURE);
}

/* Apply one control's integer layout (see the control definitions) to iq. */
static void icp_m2m_ctrl_to_iq(struct icp_ipe_iq *iq, const struct v4l2_ctrl *ctrl,
			       union v4l2_ctrl_ptr p)
{
	const s32 *v = p.p_s32;
	unsigned int i;

	switch (ctrl->id) {
	case V4L2_CID_QCOM_ICP_IPE_STAGES:
		iq->ccm_enable = *v & QCOM_ICP_IPE_STAGE_CCM;
		iq->cst_enable = *v & QCOM_ICP_IPE_STAGE_CST;
		iq->cv_enable = *v & QCOM_ICP_IPE_STAGE_CV;
		iq->glut_enable = *v & QCOM_ICP_IPE_STAGE_GAMMA;
		iq->asf_enable = *v & QCOM_ICP_IPE_STAGE_ASF;
		iq->anr_enable = *v & QCOM_ICP_IPE_STAGE_ANR;
		iq->ltm_enable = *v & QCOM_ICP_IPE_STAGE_LTM;
		iq->tf_enable = *v & QCOM_ICP_IPE_STAGE_TF;
		iq->tdl_enable = *v & QCOM_ICP_IPE_STAGE_TDL;
		iq->cs_enable = *v & QCOM_ICP_IPE_STAGE_CS;
		iq->gra_enable = *v & QCOM_ICP_IPE_STAGE_GRA;
		break;
	case V4L2_CID_QCOM_ICP_IPE_CCM:
		for (i = 0; i < 9; i++)
			iq->ccm.coefficient[i / 3][i % 3] = v[i];
		for (i = 0; i < 3; i++)
			iq->ccm.offset[i] = v[9 + i];
		break;
	case V4L2_CID_QCOM_ICP_IPE_CST:
		for (i = 0; i < 9; i++)
			iq->cst.coefficient[i / 3][i % 3] = v[i];
		for (i = 0; i < 3; i++) {
			iq->cst.input_offset[i] = v[9 + i];
			iq->cst.output_offset[i] = v[12 + i];
			iq->cst.clamp_min[i] = v[15 + i];
			iq->cst.clamp_max[i] = v[18 + i];
		}
		break;
	case V4L2_CID_QCOM_ICP_IPE_CV:
		for (i = 0; i < 3; i++)
			iq->cv.luma[i] = v[i];
		iq->cv.luma_offset = v[3];
		for (i = 0; i < 2; i++) {
			iq->cv.a[i] = v[4 + i];
			iq->cv.b[i] = v[6 + i];
			iq->cv.c[i] = v[8 + i];
			iq->cv.d[i] = v[10 + i];
		}
		iq->cv.kcb = v[12];
		iq->cv.kcr = v[13];
		break;
	case V4L2_CID_QCOM_ICP_IPE_GAMMA:
		memcpy(iq->glut.knot, p.p_u16, sizeof(iq->glut.knot));
		break;
	case V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS:
		for (i = 0; i < ICP_IPE_ASF_PARAMS; i++)
			iq->asf.params[i] = v[i];
		break;
	case V4L2_CID_QCOM_ICP_IPE_ASF_REGS:
		memcpy(iq->asf.reg, p.p_u32, sizeof(iq->asf.reg));
		break;
	case V4L2_CID_QCOM_ICP_IPE_ASF_LUT:
		memcpy(iq->asf.lut, p.p_u8, sizeof(iq->asf.lut));
		break;
	case V4L2_CID_QCOM_ICP_IPE_ANR_PARAMS:
		for (i = 0; i < ICP_IPE_ANR_PARAMS; i++)
			iq->anr.params[i] = v[i];
		break;
	case V4L2_CID_QCOM_ICP_IPE_ANR_REGS:
		memcpy(iq->anr.reg, p.p_u32, sizeof(iq->anr.reg));
		break;
	case V4L2_CID_QCOM_ICP_IPE_ANR_DC_PARAMS:
		for (i = 0; i < ICP_IPE_NUM_DS * ICP_IPE_ANR_PARAMS; i++)
			iq->anr_dc[i / ICP_IPE_ANR_PARAMS].params[i % ICP_IPE_ANR_PARAMS] = v[i];
		break;
	case V4L2_CID_QCOM_ICP_IPE_ANR_DC_REGS:
		for (i = 0; i < ICP_IPE_NUM_DS; i++)
			memcpy(iq->anr_dc[i].reg, p.p_u32 + i * ICP_IPE_ANR_REGS,
			       sizeof(iq->anr_dc[i].reg));
		break;
	case V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS:
		for (i = 0; i < ICP_IPE_LTM_PARAMS; i++)
			iq->ltm.params[i] = v[i];
		break;
	case V4L2_CID_QCOM_ICP_IPE_LTM_LUTS:
		memcpy(iq->ltm.lut, p.p_u32, sizeof(iq->ltm.lut));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_PARAMS:
		for (i = 0; i < ICP_IPE_TF_PARAMS; i++)
			iq->tf.params[i] = v[i];
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_REGS:
		memcpy(iq->tf.reg, p.p_u32, sizeof(iq->tf.reg));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT:
		memcpy(iq->tf.refinement, p.p_u32, sizeof(iq->tf.refinement));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_ICA:
		memcpy(iq->tf.ica, p.p_u32, sizeof(iq->tf.ica));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_DC_PARAMS:
		for (i = 0; i < 2; i++)
			memcpy(iq->tf_dc[i].params, p.p_u32 + i * ICP_IPE_TF_PARAMS,
			       sizeof(iq->tf_dc[i].params));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_DC_REGS:
		for (i = 0; i < 2; i++)
			memcpy(iq->tf_dc[i].reg, p.p_u32 + i * ICP_IPE_TF_REGS,
			       sizeof(iq->tf_dc[i].reg));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_DC64_PARAMS:
		memcpy(iq->tf_dc[2].params, p.p_u32, sizeof(iq->tf_dc[2].params));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TF_DC64_REGS:
		memcpy(iq->tf_dc[2].reg, p.p_u32, sizeof(iq->tf_dc[2].reg));
		break;
	case V4L2_CID_QCOM_ICP_IPE_ICA2_LUT:
		memcpy(iq->ica2_lut, p.p_u32, sizeof(iq->ica2_lut));
		break;
	case V4L2_CID_QCOM_ICP_IPE_INPUT_ICA:
		memcpy(iq->ica1, p.p_u32, sizeof(iq->ica1));
		break;
	case V4L2_CID_QCOM_ICP_IPE_TDL:
		memcpy(&iq->tdl, p.p_u32, sizeof(iq->tdl));
		break;
	case V4L2_CID_QCOM_ICP_IPE_CS:
		memcpy(&iq->cs, p.p_u32, sizeof(iq->cs));
		break;
	case V4L2_CID_QCOM_ICP_IPE_GRA:
		memcpy(&iq->gra, p.p_u32, sizeof(iq->gra));
		break;
	}
}

/* Check a stage on its own, so that any stage set can be enabled later. */
static int icp_m2m_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct icp_m2m_ctx *ctx = container_of(ctrl->handler, struct icp_m2m_ctx, ctrls);
	struct icp_ipe_iq *iq;
	unsigned int i;
	int ret;

	if (ctrl->id == V4L2_CID_QCOM_ICP_IPE_STAGES)
		return 0;
	iq = kzalloc_obj(*iq);
	if (!iq)
		return -ENOMEM;
	icp_m2m_ctrl_to_iq(iq, ctrl, ctrl->p_new);
	iq->video = ctx->iq.video;
	iq->ccm_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_CCM;
	iq->cst_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_CST;
	iq->cv_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_CV;
	iq->glut_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_GAMMA;
	iq->tdl_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_TDL;
	iq->cs_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_CS;
	iq->gra_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_GRA;
	iq->asf_enable = ctrl->id >= V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS &&
			 ctrl->id <= V4L2_CID_QCOM_ICP_IPE_ASF_LUT;
	/* Registers and tables are checked with the stage enabled, as they will be used. */
	if (ctrl->id != V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS)
		iq->asf.params[ICP_IPE_ASF_EN] = 1;
	iq->anr_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_ANR_PARAMS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_ANR_REGS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_ANR_DC_PARAMS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_ANR_DC_REGS;
	/* The lower passes are checked once loaded; registers need a params word. */
	if (ctrl->id == V4L2_CID_QCOM_ICP_IPE_ANR_DC_REGS) {
		for (i = 0; i < ICP_IPE_NUM_DS; i++)
			iq->anr_dc[i].params[0] = 1;
	}
	if (ctrl->id != V4L2_CID_QCOM_ICP_IPE_ANR_PARAMS)
		iq->anr.params[0] = 1;
	iq->ltm_enable = ctrl->id == V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_LTM_LUTS;
	if (ctrl->id != V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS) {
		iq->ltm.params[0] = 1;
		iq->ltm.params[ICP_IPE_LTM_DC_EN] = 1;
	}
	iq->tf_enable = (ctrl->id >= V4L2_CID_QCOM_ICP_IPE_TF_PARAMS &&
			 ctrl->id <= V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT) ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_ICA ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_DC_PARAMS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_DC_REGS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_DC64_PARAMS ||
			ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_DC64_REGS;
	/* The lower passes are checked once loaded; registers need a params word. */
	for (i = 0; iq->tf_enable && i < ARRAY_SIZE(iq->tf_dc); i++) {
		if (ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_DC_REGS ||
		    ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_DC64_REGS) {
			iq->tf_dc[i].params[0] = 1;
			iq->tf_dc[i].params[43] = 256;
		}
	}
	if (iq->tf_enable) {
		if (ctrl->id != V4L2_CID_QCOM_ICP_IPE_TF_PARAMS) {
			iq->tf.params[0] = 1;
			iq->tf.params[43] = 256;
		}
		if (ctrl->id != V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT)
			iq->tf.refinement[27] = 1;
	}
	ret = icp_ipe_iq_validate(iq);
	kfree(iq);
	return ret;
}

static int icp_m2m_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct icp_m2m_ctx *ctx = container_of(ctrl->handler, struct icp_m2m_ctx, ctrls);

	if (ctrl->id == V4L2_CID_QCOM_ICP_IPE_TF_RESET)
		ctx->tf_reset = true;
	else
		icp_m2m_ctrl_to_iq(&ctx->iq, ctrl, ctrl->p_new);
	return 0;
}

static const struct v4l2_ctrl_ops icp_m2m_ctrl_ops = {
	.try_ctrl = icp_m2m_try_ctrl,
	.s_ctrl = icp_m2m_s_ctrl,
};

/*
 * Element layouts: CCM coefficient[3][3] row-major in R, G, B source order,
 * then offset[3] (struct icp_ipe_ccm, q_factor 0); CST coefficient[3][3],
 * input_offset[3], output_offset[3], clamp_min[3], clamp_max[3]; CV luma[3],
 * luma_offset, a[2], b[2], c[2], d[2], kcb, kcr; gamma knot[3][257] for
 * G, B, R. The ASF controls are the arrays of struct icp_ipe_asf: params[13]
 * (S32), reg[65] (U32) and lut[18][256] (U8, row-major). 8-bit NV12 enters
 * the 10-bit pipeline
 * unshifted (struct icp_ipe_ccm), so the default is the CC stage alone at
 * unity 512; the ASF stage is off, with EN set and registers and tables zero,
 * and has to be loaded before bit 4 of the stages is set. The ANR controls
 * are the arrays of struct icp_ipe_anr, params[14] and reg[327] (both U32); the
 * stage (bit 5 of the stages) has to be loaded first, as ASF. The LTM controls
 * are struct icp_ipe_ltm, params[23] and lut[684] (both U32); stage bit 6, loaded
 * first as well. TF adds params[86], reg[94] and refinement[28] U32 controls,
 * stage bit 7 (off by default), a button that resets only session history, and
 * the ICA2 reference-fetch settings ica[30] (U32, struct icp_ipe_tf; zero by default).
 * The input ICA1 settings ica1[30] (U32, same layout) apply while any stage is
 * on; zero by default, which keeps 8-bit input LSB-aligned. The 2D LUT, chroma
 * suppression and grain controls are U32 arrays over struct qcom_icp_ipe_tdl,
 * _cs and _gra (stage bits 8..10); all zero by default.
 */
static const struct v4l2_ctrl_config icp_m2m_ctrls[] = {
	{
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_STAGES,
		.name = "IPE Colour Stages", .type = V4L2_CTRL_TYPE_BITMASK,
		.max = 0x7ff, .def = QCOM_ICP_IPE_STAGE_CCM,
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_CCM,
		.name = "IPE Colour Correction", .type = V4L2_CTRL_TYPE_INTEGER,
		.min = -2048, .max = 2047, .step = 1, .dims = { 12 },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_CST,
		.name = "IPE Colour Transform", .type = V4L2_CTRL_TYPE_INTEGER,
		.min = -4096, .max = 4095, .step = 1, .dims = { 21 },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_CV,
		.name = "IPE Chroma Enhancement", .type = V4L2_CTRL_TYPE_INTEGER,
		.min = -4096, .max = 4095, .step = 1, .dims = { 14 },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_GAMMA,
		.name = "IPE Gamma LUT", .type = V4L2_CTRL_TYPE_U16,
		.max = 1024, .step = 1, .dims = { 3, ICP_IPE_GLUT_KNOTS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS,
		.name = "IPE Sharpening Parameters", .type = V4L2_CTRL_TYPE_INTEGER,
		.max = 255, .step = 1, .dims = { ICP_IPE_ASF_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ASF_REGS,
		.name = "IPE Sharpening Registers", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_ASF_REGS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ASF_LUT,
		.name = "IPE Sharpening Tables", .type = V4L2_CTRL_TYPE_U8,
		.max = 255, .step = 1, .dims = { ICP_IPE_ASF_LUT_ROWS, ICP_IPE_ASF_LUT_SIZE },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ANR_PARAMS,
		.name = "IPE Noise Reduction Parameters", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_ANR_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ANR_REGS,
		.name = "IPE Noise Reduction Registers", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_ANR_REGS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ANR_DC_PARAMS,
		.name = "IPE Still Noise Reduction Params", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_NUM_DS, ICP_IPE_ANR_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ANR_DC_REGS,
		.name = "IPE Still Noise Reduction Regs", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_NUM_DS, ICP_IPE_ANR_REGS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS,
		.name = "IPE Tone Mapping Parameters", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_LTM_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_LTM_LUTS,
		.name = "IPE Tone Mapping Tables", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_LTM_LUT_WORDS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_PARAMS,
		.name = "IPE Temporal Filter Parameters", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_TF_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_REGS,
		.name = "IPE Temporal Filter Registers", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_TF_REGS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT,
		.name = "IPE Temporal Filter Refinement", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_TF_REFINEMENT },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_RESET,
		.name = "Reset IPE Temporal Filter History", .type = V4L2_CTRL_TYPE_BUTTON,
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_ICA,
		.name = "IPE Temporal Filter Reference ICA", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_ICA_WORDS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_INPUT_ICA,
		.name = "IPE Input ICA", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_ICA_WORDS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TDL,
		.name = "IPE 2D Colour LUT", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1,
		.dims = { sizeof(struct qcom_icp_ipe_tdl) / sizeof(u32) },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_CS,
		.name = "IPE Chroma Suppression", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1,
		.dims = { sizeof(struct qcom_icp_ipe_cs) / sizeof(u32) },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_GRA,
		.name = "IPE Grain Adder", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1,
		.dims = { sizeof(struct qcom_icp_ipe_gra) / sizeof(u32) },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_DC_PARAMS,
		.name = "IPE Video Temporal DC Params", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { 2, ICP_IPE_TF_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_DC_REGS,
		.name = "IPE Video Temporal DC Registers", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { 2, ICP_IPE_TF_REGS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_ICA2_LUT,
		.name = "IPE Video Reference Warp LUT", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_ICA2_LUT_WORDS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_DC64_PARAMS,
		.name = "IPE Merge Temporal DS64 Params", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_TF_PARAMS },
	}, {
		.ops = &icp_m2m_ctrl_ops, .id = V4L2_CID_QCOM_ICP_IPE_TF_DC64_REGS,
		.name = "IPE Merge Temporal DS64 Regs", .type = V4L2_CTRL_TYPE_U32,
		.max = U32_MAX, .step = 1, .dims = { ICP_IPE_TF_REGS },
	},
};

static int icp_m2m_setup_ctrls(struct icp_m2m_ctx *ctx)
{
	static const s32 unity[12] = { 512, 0, 0, 0, 512, 0, 0, 0, 512 };
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;
	static const s32 asf_params[ICP_IPE_ASF_PARAMS] = { 1 };
	static const u32 anr_params[ICP_IPE_ANR_PARAMS] = { 1 };
	static const u32 ltm_params[ICP_IPE_LTM_PARAMS] = { [0] = 1, [ICP_IPE_LTM_DC_EN] = 1 };
	struct v4l2_ctrl *ccm = NULL, *asf = NULL, *anr = NULL, *ltm = NULL;
	struct v4l2_ctrl *tf = NULL, *refine = NULL;
	u32 tf_params[ICP_IPE_TF_PARAMS] = { 1, [43] = 256 };
	u32 tf_refinement[ICP_IPE_TF_REFINEMENT] = { [27] = 1 };
	unsigned int i;
	int ret;

	v4l2_ctrl_handler_init(hdl, ARRAY_SIZE(icp_m2m_ctrls));
	for (i = 0; i < ARRAY_SIZE(icp_m2m_ctrls); i++) {
		struct v4l2_ctrl *ctrl = v4l2_ctrl_new_custom(hdl, &icp_m2m_ctrls[i], NULL);

		if (icp_m2m_ctrls[i].id == V4L2_CID_QCOM_ICP_IPE_CCM)
			ccm = ctrl;
		else if (icp_m2m_ctrls[i].id == V4L2_CID_QCOM_ICP_IPE_ASF_PARAMS)
			asf = ctrl;
		else if (icp_m2m_ctrls[i].id == V4L2_CID_QCOM_ICP_IPE_ANR_PARAMS)
			anr = ctrl;
		else if (icp_m2m_ctrls[i].id == V4L2_CID_QCOM_ICP_IPE_LTM_PARAMS)
			ltm = ctrl;
		else if (icp_m2m_ctrls[i].id == V4L2_CID_QCOM_ICP_IPE_TF_PARAMS)
			tf = ctrl;
		else if (icp_m2m_ctrls[i].id == V4L2_CID_QCOM_ICP_IPE_TF_REFINEMENT)
			refine = ctrl;
	}
	ret = hdl->error;
	if (!ret) {
		v4l2_ctrl_lock(ccm);
		ret = __v4l2_ctrl_s_ctrl_compound(ccm, V4L2_CTRL_TYPE_INTEGER, unity);
		v4l2_ctrl_unlock(ccm);
	}
	if (!ret) {
		v4l2_ctrl_lock(asf);
		ret = __v4l2_ctrl_s_ctrl_compound(asf, V4L2_CTRL_TYPE_INTEGER, asf_params);
		v4l2_ctrl_unlock(asf);
	}
	if (!ret) {
		v4l2_ctrl_lock(anr);
		ret = __v4l2_ctrl_s_ctrl_compound(anr, V4L2_CTRL_TYPE_U32, anr_params);
		v4l2_ctrl_unlock(anr);
	}
	if (!ret) {
		v4l2_ctrl_lock(ltm);
		ret = __v4l2_ctrl_s_ctrl_compound(ltm, V4L2_CTRL_TYPE_U32, ltm_params);
		v4l2_ctrl_unlock(ltm);
	}
	if (!ret) {
		v4l2_ctrl_lock(tf);
		ret = __v4l2_ctrl_s_ctrl_compound(tf, V4L2_CTRL_TYPE_U32, tf_params);
		v4l2_ctrl_unlock(tf);
	}
	if (!ret) {
		v4l2_ctrl_lock(refine);
		ret = __v4l2_ctrl_s_ctrl_compound(refine, V4L2_CTRL_TYPE_U32, tf_refinement);
		v4l2_ctrl_unlock(refine);
	}
	if (!ret)
		ret = v4l2_ctrl_handler_setup(hdl);
	if (ret)
		v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int icp_m2m_open(struct file *file)
{
	struct icp_ipe_m2m *m2m = video_drvdata(file);
	struct icp_m2m_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->m2m = m2m;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fmt.width = 2016;
	ctx->fmt.height = 1512;
	/* The controls of all TF passes count, unlike in a still. */
	ctx->iq.video = m2m->video || m2m->mfnr;
	icp_m2m_prepare_format(&ctx->fmt);
	if (m2m->still || m2m->mfnr)
		icp_m2m_set_still_mode(ctx, &icp_still_modes[0]);
	else if (m2m->video)
		icp_m2m_set_video_size(ctx, icp_ipe_video_size(ICP_IPE_VIDEO_WIDTH,
							       ICP_IPE_VIDEO_HEIGHT));
	ret = icp_m2m_setup_ctrls(ctx);
	if (ret)
		goto free;
	ctx->fh.ctrl_handler = &ctx->ctrls;
	mutex_lock(&m2m->lock);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(m2m->m2m_dev, ctx, icp_m2m_queue_init);
	mutex_unlock(&m2m->lock);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrls);
free:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int icp_m2m_release(struct file *file)
{
	struct icp_ipe_m2m *m2m = video_drvdata(file);
	struct icp_m2m_ctx *ctx = icp_m2m_file2ctx(file);

	mutex_lock(&m2m->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&m2m->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations icp_m2m_fops = {
	.owner		= THIS_MODULE,
	.open		= icp_m2m_open,
	.release	= icp_m2m_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* After the last file handle closes, once the device is unregistered. */
static void icp_m2m_vfd_release(struct video_device *vfd)
{
	struct icp_ipe_m2m *m2m = container_of(vfd, struct icp_ipe_m2m, vfd);
	unsigned int i;

	v4l2_m2m_release(m2m->m2m_dev);
	v4l2_device_unregister(&m2m->v4l2_dev);
	put_device(m2m->provider);
	mutex_destroy(&m2m->lock);
	for (i = 0; i < ARRAY_SIZE(m2m->tmpl); i++)
		kfree(m2m->tmpl[i]);
	kfree(m2m);
}

struct icp_ipe_m2m *icp_ipe_m2m_register(struct device *provider, enum icp_ipe_m2m_kind kind)
{
	static const struct {
		const char *name;
		const struct v4l2_ioctl_ops *ops;
	} nodes[] = {
		[ICP_IPE_M2M_LINEAR] = { ICP_M2M_NAME, &icp_m2m_ioctl_ops },
		[ICP_IPE_M2M_STILL] = { ICP_M2M_STILL_NAME, &icp_m2m_still_ioctl_ops },
		[ICP_IPE_M2M_VIDEO] = { ICP_M2M_VIDEO_NAME, &icp_m2m_still_ioctl_ops },
		[ICP_IPE_M2M_MFNR] = { ICP_M2M_MFNR_NAME, &icp_m2m_mf_ioctl_ops },
	};
	const char *name = nodes[kind].name;
	struct icp_ipe_m2m *m2m;
	int ret;

	m2m = kzalloc_obj(*m2m);
	if (!m2m)
		return ERR_PTR(-ENOMEM);
	m2m->still = kind == ICP_IPE_M2M_STILL;
	m2m->video = kind == ICP_IPE_M2M_VIDEO;
	m2m->mfnr = kind == ICP_IPE_M2M_MFNR;
	mutex_init(&m2m->lock);
	INIT_WORK(&m2m->work, icp_m2m_work);
	ret = v4l2_device_register(provider, &m2m->v4l2_dev);
	if (ret)
		goto free;
	m2m->m2m_dev = v4l2_m2m_init(&icp_m2m_ops);
	if (IS_ERR(m2m->m2m_dev)) {
		ret = PTR_ERR(m2m->m2m_dev);
		goto unregister;
	}
	m2m->provider = get_device(provider);
	strscpy(m2m->vfd.name, name, sizeof(m2m->vfd.name));
	m2m->vfd.vfl_dir = VFL_DIR_M2M;
	m2m->vfd.fops = &icp_m2m_fops;
	m2m->vfd.ioctl_ops = nodes[kind].ops;
	m2m->vfd.minor = -1;
	m2m->vfd.release = icp_m2m_vfd_release;
	m2m->vfd.device_caps = V4L2_CAP_STREAMING |
		(icp_m2m_mplane(m2m) ? V4L2_CAP_VIDEO_M2M_MPLANE : V4L2_CAP_VIDEO_M2M);
	m2m->vfd.lock = &m2m->lock;
	m2m->vfd.v4l2_dev = &m2m->v4l2_dev;
	video_set_drvdata(&m2m->vfd, m2m);
	ret = video_register_device(&m2m->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		put_device(m2m->provider);
		v4l2_m2m_release(m2m->m2m_dev);
		goto unregister;
	}
	dev_info(provider, "%s device /dev/video%d\n", name, m2m->vfd.num);
	return m2m;

unregister:
	v4l2_device_unregister(&m2m->v4l2_dev);
free:
	mutex_destroy(&m2m->lock);
	kfree(m2m);
	return ERR_PTR(ret);
}

/*
 * Called from the provider's remove with its device lock held. Open handles
 * keep the structure; their IPE calls then fail with -ENODEV.
 */
void icp_ipe_m2m_unregister(struct icp_ipe_m2m *m2m)
{
	if (!IS_ERR_OR_NULL(m2m))
		video_unregister_device(&m2m->vfd);
}

MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-4000x3000.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-3264x2448.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-2576x1932.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-9248x6936.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-6528x4896.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-6528x4896-notf.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-4624x3468-9248x6936.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-still-3264x2448-6528x4896.bin");
MODULE_FIRMWARE(ICP_M2M_FINAL_TWICE_FW);
MODULE_FIRMWARE(ICP_M2M_VIDEO_FW);
MODULE_FIRMWARE(ICP_M2M_VIDEO_FHD_FW);
MODULE_FIRMWARE(ICP_M2M_VIDEO_UHD_FW);
MODULE_FIRMWARE(ICP_M2M_VIDEO_UHD_FRONT_FW);
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-video-2400x1352.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-video-2304x1296.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-video-1536x864.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-video-2880x1296.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-video-1728x1728.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-video-3264x1840.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-mfnr.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-mfnr-4000x3000.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-mfnr-3264x2448.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-ipe-mfnr-2576x1932.bin");
MODULE_FIRMWARE(ICP_M2M_FINAL_FW);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-ipe-m2m-test.c"
#endif
