// SPDX-License-Identifier: GPL-2.0-only
/*
 * BPS memory-to-memory video device: one RAW10 frame in the picture size of one
 * of the sensors in, linear NV12 plus the DS4/DS16/DS64 pyramid planes out; also
 * the BPS jobs before and after the merge of a photo from several frames. The
 * formats and controls are described in <linux/qcom-icp-bps.h>.
 */

#include <linux/dma-buf.h>
#include <linux/fcntl.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/qcom-icp-bps.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-vmalloc.h>

#include "icp-bps.h"

#define ICP_BPS_M2M_NAME	"qcom-icp-bps"
#define ICP_BPS_CAP_PLANES	(ICP_BPS_MAX_IMAGES - 1)

/* The uAPI structs are the job builder's. */
static_assert(sizeof(struct qcom_icp_bps_wb) == sizeof(struct icp_bps_wb));
static_assert(sizeof(struct qcom_icp_bps_demux) == sizeof(struct icp_bps_demux));
static_assert(sizeof(struct qcom_icp_bps_demosaic) == sizeof(struct icp_bps_demosaic));
static_assert(sizeof(struct qcom_icp_bps_cc) == sizeof(struct icp_bps_cc));
static_assert(sizeof(struct qcom_icp_bps_cst) == sizeof(struct icp_bps_cst));
static_assert(sizeof(struct qcom_icp_bps_lin) == sizeof(struct icp_bps_lin));
static_assert(sizeof(struct qcom_icp_bps_gamma) == sizeof(struct icp_bps_gamma));
static_assert(sizeof(struct qcom_icp_bps_lsc) == sizeof(struct icp_bps_lsc));
static_assert(sizeof(struct qcom_icp_bps_bls) == sizeof(struct icp_bps_bls));
static_assert(sizeof(struct qcom_icp_bps_gtm) == sizeof(struct icp_bps_gtm));
static_assert(sizeof(struct qcom_icp_bps_abf) == sizeof(struct icp_bps_abf));
static_assert(sizeof(struct qcom_icp_bps_pdpc) == sizeof(struct icp_bps_pdpc));
static_assert(sizeof(struct qcom_icp_bps_gic) == sizeof(struct icp_bps_gic));
static_assert(sizeof(struct qcom_icp_bps_hnr) == sizeof(struct icp_bps_hnr));
static_assert(sizeof(struct qcom_icp_bps_gic_scale) == sizeof(struct icp_bps_gic_scale));
static_assert(sizeof(struct qcom_icp_bps_gic_radius) == sizeof(struct icp_bps_gic_radius));
static_assert(QCOM_ICP_BPS_BLOCK_WB == ICP_BPS_SET_WB);
static_assert(QCOM_ICP_BPS_BLOCK_GAMMA == ICP_BPS_SET_GAMMA);
static_assert(QCOM_ICP_BPS_BLOCK_HNR == ICP_BPS_SET_HNR);
static_assert(QCOM_ICP_BPS_BLOCK_GIC_SCALE == ICP_BPS_SET_GIC_SCALE);
static_assert(QCOM_ICP_BPS_BLOCK_GIC_RADIUS == ICP_BPS_SET_GIC_RADIUS);

/*
 * One row per block control; a new block needs only a row here. def is the
 * value of every u16 before userspace sets the control: inside the valid
 * range, otherwise meaningless, as a block applies only when its BLOCKS bit is
 * set.
 */
#define BPS_CTRL(_id, _name, _field, _bit, _def)				\
	{ V4L2_CID_QCOM_ICP_BPS_##_id, "BPS " _name,				\
	  offsetof(struct icp_bps_params, _field),				\
	  sizeof_field(struct icp_bps_params, _field), _bit, _def }

static const struct icp_bps_ctrl {
	u32 id;
	const char *name;
	u16 offset, size;
	u32 bit;
	u16 def;
} icp_bps_ctrls[] = {
	BPS_CTRL(WB, "White Balance", wb, ICP_BPS_SET_WB, 1024),
	BPS_CTRL(DEMUX, "Demux", demux, ICP_BPS_SET_DEMUX, 1024),
	BPS_CTRL(DEMOSAIC, "Demosaic", demosaic, ICP_BPS_SET_DEMOSAIC, 0),
	BPS_CTRL(CC, "Colour Correction", cc, ICP_BPS_SET_CC, 0),
	BPS_CTRL(CST, "Colour Transform", cst, ICP_BPS_SET_CST, 0),
	BPS_CTRL(LIN, "Linearization", lin, ICP_BPS_SET_LIN, 0),
	BPS_CTRL(GAMMA, "Gamma", gamma, ICP_BPS_SET_GAMMA, 0),
	BPS_CTRL(LSC, "Lens Shading", lsc, ICP_BPS_SET_LSC, 1024),
	BPS_CTRL(BLS, "Black Level", bls, ICP_BPS_SET_BLS, 0),
	BPS_CTRL(GTM, "Global Tone Map", gtm, ICP_BPS_SET_GTM, 0),
	BPS_CTRL(ABF, "Bayer Filter", abf, ICP_BPS_SET_ABF, 0),
	BPS_CTRL(PDPC, "Defective Pixels", pdpc, ICP_BPS_SET_PDPC, 1),
	BPS_CTRL(GIC, "Green Imbalance", gic, ICP_BPS_SET_GIC, 0),
	BPS_CTRL(HNR, "Noise Reduction", hnr, ICP_BPS_SET_HNR, 0),
	BPS_CTRL(GIC_SCALE, "Green Imbalance Scale", gic_scale, ICP_BPS_SET_GIC_SCALE, 64),
	BPS_CTRL(GIC_RADIUS, "Green Imbalance Radius", gic_radius, ICP_BPS_SET_GIC_RADIUS, 0),
};

struct icp_bps_m2m {
	struct device *provider;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct work_struct work;
	/* Serializes the video node ioctls and both vb2 queues of every context. */
	struct mutex lock;
};

/* The colorimetry userspace gave the output queue, passed through. */
struct icp_bps_color {
	u32 colorspace, ycbcr_enc, quantization, xfer_func;
};

struct icp_bps_ctx {
	struct v4l2_fh fh;
	struct icp_bps_m2m *m2m;
	struct v4l2_ctrl_handler ctrls;
	const struct icp_still_mode *mode;
	struct icp_bps_color color;
	struct icp_ipe_session *session;
	struct icp_bps_template *tmpl;	/* for mode and the last job; NULL until the first */
	u32 sequence;
	/* Control state (under the handler lock) and the copy for one job. */
	struct icp_bps_params params;
	struct icp_bps_params job_params;
};

struct icp_bps_buffer {
	struct v4l2_m2m_buffer m2m;
	struct dma_buf *exported[ICP_BPS_CAP_PLANES];
};

static struct icp_bps_ctx *icp_bps_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct icp_bps_ctx, fh);
}

static u32 icp_bps_format(const struct icp_still_mode *mode, enum v4l2_buf_type type)
{
	if (mode->blocks == (V4L2_TYPE_IS_OUTPUT(type) ? ICP_BPS_BLOCKS_PICTURE :
							 ICP_BPS_BLOCKS_RAW))
		return V4L2_PIX_FMT_SGRBG10;
	if (!V4L2_TYPE_IS_OUTPUT(type))
		return icp_still_num_images(mode) > ICP_STILL_REG ? V4L2_PIX_FMT_QCOM_BPS_PYR_REG :
								    V4L2_PIX_FMT_QCOM_BPS_PYR;
	if (mode->merged)
		return V4L2_PIX_FMT_QCOM_MF_MERGED;
	return mode->rggb ? V4L2_PIX_FMT_SRGGB10P : V4L2_PIX_FMT_SGRBG10P;
}

/*
 * The output format sets the job to the photo with the nearest size in this
 * colour order; any other pixel format but those of a merged picture and a plain
 * raw counts as GRBG.
 */
static const struct icp_still_mode *icp_bps_mode(const struct v4l2_pix_format_mplane *pix)
{
	const bool rggb = pix->pixelformat == V4L2_PIX_FMT_SRGGB10P;

	if (pix->pixelformat == V4L2_PIX_FMT_QCOM_MF_MERGED)
		return &icp_bps_modes_merged[icp_mf_mode_nearest(pix->width, pix->height)];
	if (pix->pixelformat == V4L2_PIX_FMT_SGRBG10)
		return &icp_bps_mode_from_plain;
	return icp_still_mode_nearest(pix->width, pix->height, !rggb, rggb);
}

/* The capture format can then turn the photo into a frame to be merged. */
static const struct icp_still_mode *icp_bps_cap_mode(const struct icp_still_mode *mode, u32 format)
{
	unsigned int i;

	for (i = 0; i < ICP_MF_NUM_MODES; i++)
		if (mode == &icp_still_modes[i] || mode == &icp_bps_modes_frame[i] ||
		    (!i && mode == &icp_bps_mode_to_plain))
			break;
	if (i == ICP_MF_NUM_MODES)
		return mode;
	/* Raws are merged as such for the main camera only. */
	if (!i && format == V4L2_PIX_FMT_SGRBG10)
		return &icp_bps_mode_to_plain;
	return format == V4L2_PIX_FMT_QCOM_BPS_PYR_REG ? &icp_bps_modes_frame[i] :
							 &icp_still_modes[i];
}

/* The first image and the number of images of a queue. */
static unsigned int icp_bps_images(const struct icp_still_mode *mode, enum v4l2_buf_type type,
				   unsigned int *num)
{
	*num = V4L2_TYPE_IS_OUTPUT(type) ? 1 : icp_still_num_images(mode) - 1;
	return V4L2_TYPE_IS_OUTPUT(type) ? ICP_STILL_RAW : ICP_STILL_NV12;
}

/* Strides and sizes are fixed per mode; only the colorimetry comes from the caller. */
static void icp_bps_fill_format(const struct icp_still_mode *mode,
				const struct icp_bps_color *color, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	unsigned int i, num, first = icp_bps_images(mode, f->type, &num);

	memset(pix, 0, sizeof(*pix));
	pix->width = mode->image[ICP_STILL_RAW].width;
	pix->height = mode->image[ICP_STILL_RAW].height;
	pix->pixelformat = icp_bps_format(mode, f->type);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = color->colorspace;
	pix->ycbcr_enc = color->ycbcr_enc;
	pix->quantization = color->quantization;
	pix->xfer_func = color->xfer_func;
	pix->num_planes = num;
	for (i = 0; i < num; i++) {
		pix->plane_fmt[i].bytesperline = mode->image[first + i].stride;
		pix->plane_fmt[i].sizeimage = icp_still_size(mode, first + i);
	}
}

static int icp_bps_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, KBUILD_MODNAME, sizeof(cap->driver));
	strscpy(cap->card, ICP_BPS_M2M_NAME, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(icp_bps_file2ctx(file)->m2m->provider));
	return 0;
}

static int icp_bps_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	/* The core has no name for a private fourcc. */
	static const struct fmt {
		u32 format;
		const char *name;
	} out[] = {
		{ V4L2_PIX_FMT_SGRBG10P }, { V4L2_PIX_FMT_SRGGB10P },
		{ V4L2_PIX_FMT_QCOM_MF_MERGED, "QCOM merged picture" },
		{ V4L2_PIX_FMT_SGRBG10 },
	}, cap[] = {
		{ V4L2_PIX_FMT_QCOM_BPS_PYR, "QCOM BPS NV12+PD10 pyramid" },
		{ V4L2_PIX_FMT_QCOM_BPS_PYR_REG, "QCOM BPS pyramid+registration" },
		{ V4L2_PIX_FMT_SGRBG10 },
	};
	const struct fmt *fmt = V4L2_TYPE_IS_OUTPUT(f->type) ? out : cap;

	if (f->index >= (V4L2_TYPE_IS_OUTPUT(f->type) ? ARRAY_SIZE(out) : ARRAY_SIZE(cap)))
		return -EINVAL;
	f->pixelformat = fmt[f->index].format;
	if (fmt[f->index].name)
		strscpy(f->description, fmt[f->index].name, sizeof(f->description));
	return 0;
}

static int icp_bps_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	const u32 format = fsize->pixel_format;
	const unsigned int num = format == V4L2_PIX_FMT_SGRBG10 ? 1 :
				 format == V4L2_PIX_FMT_QCOM_BPS_PYR_REG ||
				 format == V4L2_PIX_FMT_QCOM_MF_MERGED ? ICP_MF_NUM_MODES :
									 ICP_STILL_NUM_MODES;
	unsigned int i, index = fsize->index;

	for (i = 0; i < num; i++) {
		const struct icp_still_mode *mode = &icp_still_modes[i];

		if ((num == ICP_STILL_NUM_MODES && format != V4L2_PIX_FMT_QCOM_BPS_PYR &&
		     format != icp_bps_format(mode, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)) || index--)
			continue;
		fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
		fsize->discrete.width = mode->image[ICP_STILL_RAW].width;
		fsize->discrete.height = mode->image[ICP_STILL_RAW].height;
		return 0;
	}
	return -EINVAL;
}

static int icp_bps_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_bps_ctx *ctx = icp_bps_file2ctx(file);

	icp_bps_fill_format(ctx->mode, &ctx->color, f);
	return 0;
}

static int icp_bps_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_bps_ctx *ctx = icp_bps_file2ctx(file);

	icp_bps_fill_format(icp_bps_cap_mode(ctx->mode, f->fmt.pix_mp.pixelformat), &ctx->color, f);
	return 0;
}

static int icp_bps_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	const struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct icp_bps_color tmp = {
		.colorspace = pix->colorspace,
		.ycbcr_enc = pix->ycbcr_enc,
		.quantization = pix->quantization,
		.xfer_func = pix->xfer_func,
	};

	/* Values outside the V4L2 enums are not passed through. */
	if (tmp.colorspace == V4L2_COLORSPACE_DEFAULT ||
	    tmp.colorspace > V4L2_COLORSPACE_DCI_P3)
		tmp.colorspace = V4L2_COLORSPACE_RAW;
	if (tmp.ycbcr_enc > V4L2_YCBCR_ENC_SMPTE240M)
		tmp.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	if (tmp.quantization > V4L2_QUANTIZATION_LIM_RANGE)
		tmp.quantization = V4L2_QUANTIZATION_DEFAULT;
	if (tmp.xfer_func > V4L2_XFER_FUNC_SMPTE2084)
		tmp.xfer_func = V4L2_XFER_FUNC_DEFAULT;
	icp_bps_fill_format(icp_bps_mode(pix), &tmp, f);
	return 0;
}

/* Only while the capture queue has no buffers, so that no session reads the template. */
static void icp_bps_set_mode(struct icp_bps_ctx *ctx, const struct icp_still_mode *mode)
{
	if (ctx->mode == mode)
		return;
	kfree(ctx->tmpl);
	ctx->tmpl = NULL;
	ctx->mode = mode;
}

static int icp_bps_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_bps_ctx *ctx = icp_bps_file2ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	icp_bps_set_mode(ctx, icp_bps_cap_mode(ctx->mode, f->fmt.pix_mp.pixelformat));
	return icp_bps_g_fmt(file, priv, f);
}

static int icp_bps_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct icp_bps_ctx *ctx = icp_bps_file2ctx(file);
	const struct icp_still_mode *mode = icp_bps_mode(&f->fmt.pix_mp);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)) ||
	    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
					V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)))
		return -EBUSY;
	icp_bps_try_fmt_out(file, priv, f);
	icp_bps_set_mode(ctx, mode);
	ctx->color.colorspace = f->fmt.pix_mp.colorspace;
	ctx->color.ycbcr_enc = f->fmt.pix_mp.ycbcr_enc;
	ctx->color.quantization = f->fmt.pix_mp.quantization;
	ctx->color.xfer_func = f->fmt.pix_mp.xfer_func;
	return 0;
}

static const struct v4l2_ioctl_ops icp_bps_ioctl_ops = {
	.vidioc_querycap		= icp_bps_querycap,
	.vidioc_enum_framesizes		= icp_bps_enum_framesizes,
	.vidioc_enum_fmt_vid_cap	= icp_bps_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= icp_bps_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= icp_bps_try_fmt_cap,
	.vidioc_s_fmt_vid_cap_mplane	= icp_bps_s_fmt_cap,
	.vidioc_enum_fmt_vid_out	= icp_bps_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane	= icp_bps_g_fmt,
	.vidioc_try_fmt_vid_out_mplane	= icp_bps_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane	= icp_bps_s_fmt_out,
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

static struct dma_buf *icp_bps_dmabuf(struct vb2_buffer *vb, unsigned int plane)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct icp_bps_buffer *buf = container_of(vbuf, struct icp_bps_buffer, m2m.vb);

	if (vb->memory == VB2_MEMORY_DMABUF)
		return vb->planes[plane].dbuf;
	return buf->exported[plane];
}

/*
 * The template is stock-derived and so is loaded at run time. A session reads it
 * from the same place for every job, and none runs now.
 */
static int icp_bps_load_template(struct icp_bps_ctx *ctx)
{
	const struct icp_still_mode *mode = ctx->mode;
	u32 off = ctx->job_params.off;
	const struct firmware *fw;
	const char *name;
	int ret;

	if (ctx->tmpl && icp_bps_template_fits(mode, ctx->tmpl, off))
		return 0;
	name = mode->bps_fw;
	if (off & ICP_BPS_SET_GIC_SCALE && icp_bps_raw_blocks(mode))
		name = mode->bps_fw_no_pnr;
	if (!name)
		return -EINVAL;
	ret = request_firmware(&fw, name, ctx->m2m->provider);
	if (ret)
		return ret;
	ret = icp_bps_template_check(mode, fw->data, fw->size);
	if (!ret && !ctx->tmpl) {
		ctx->tmpl = kmalloc(sizeof(*ctx->tmpl) + mode->bps_more, GFP_KERNEL);
		if (!ctx->tmpl)
			ret = -ENOMEM;
	}
	if (!ret)
		memcpy(ctx->tmpl, fw->data, sizeof(*ctx->tmpl) + mode->bps_more);
	release_firmware(fw);
	return ret;
}

static void icp_bps_work(struct work_struct *work)
{
	struct icp_bps_m2m *m2m = container_of(work, struct icp_bps_m2m, work);
	struct icp_bps_ctx *ctx = v4l2_m2m_get_curr_priv(m2m->m2m_dev);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	struct icp_ipe_process_status status = {};
	struct dma_buf *images[ICP_BPS_MAX_IMAGES] = {};
	struct vb2_v4l2_buffer *src, *dst;
	unsigned int i;
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	/* The job works on a snapshot: S_CTRL never waits for the firmware. */
	mutex_lock(ctx->ctrls.lock);
	ctx->job_params = ctx->params;
	mutex_unlock(ctx->ctrls.lock);

	ret = icp_bps_load_template(ctx);
	if (!ret && !ctx->session)
		ret = icp_bps_session_create(m2m->provider, ctx->mode, ctx->tmpl, &ctx->session);
	images[0] = icp_bps_dmabuf(&src->vb2_buf, 0);
	for (i = 0; i < dst->vb2_buf.num_planes; i++)
		images[1 + i] = icp_bps_dmabuf(&dst->vb2_buf, i);
	if (!ret)
		ret = icp_bps_session_process(ctx->session, images, &ctx->job_params,
					      ctx->sequence + 1, &status);
	if (ret) {
		dev_err_ratelimited(m2m->provider, "BPS frame %u failed: %d\n",
				    ctx->sequence, ret);
		/* The session may have ended with the firmware: the next job opens a new one. */
		if (ctx->session)
			icp_ipe_session_destroy(ctx->session);
		ctx->session = NULL;
	} else {
		state = VB2_BUF_STATE_DONE;
	}
	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	for (i = 0; i < dst->vb2_buf.num_planes; i++)
		vb2_set_plane_payload(&dst->vb2_buf, i,
				      icp_still_size(ctx->mode, ICP_STILL_NV12 + i));
	/* The session keeps buffers of an uncertain frame; nothing more runs here. */
	if (status.dma_retained || status.dma_uncertain) {
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
	v4l2_m2m_buf_done_and_job_finish(m2m->m2m_dev, ctx->fh.m2m_ctx, state);
}

/* The firmware calls sleep under the provider lock, so they run from a work item. */
static void icp_bps_device_run(void *priv)
{
	struct icp_bps_ctx *ctx = priv;

	queue_work(system_dfl_wq, &ctx->m2m->work);
}

static const struct v4l2_m2m_ops icp_bps_m2m_ops = {
	.device_run = icp_bps_device_run,
};

static int icp_bps_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct icp_bps_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int i, num, first = icp_bps_images(ctx->mode, vq->type, &num);

	if (*nplanes) {
		if (*nplanes != num)
			return -EINVAL;
		for (i = 0; i < num; i++)
			if (sizes[i] < icp_still_size(ctx->mode, first + i))
				return -EINVAL;
		return 0;
	}
	for (i = 0; i < num; i++)
		sizes[i] = icp_still_size(ctx->mode, first + i);
	*nplanes = num;
	return 0;
}

static void icp_bps_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct icp_bps_buffer *buf = container_of(vbuf, struct icp_bps_buffer, m2m.vb);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(buf->exported); i++) {
		if (buf->exported[i])
			dma_buf_put(buf->exported[i]);
		buf->exported[i] = NULL;
	}
}

/* MMAP buffers are handed to the BPS as their own DMA-BUF exports. */
static int icp_bps_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct icp_bps_buffer *buf = container_of(vbuf, struct icp_bps_buffer, m2m.vb);
	struct dma_buf *dmabuf;
	unsigned int i;

	if (vb->memory != VB2_MEMORY_MMAP)
		return 0;
	for (i = 0; i < vb->num_planes; i++) {
		dmabuf = vb->vb2_queue->mem_ops->get_dmabuf(vb, vb->planes[i].mem_priv,
							    O_RDWR);
		if (IS_ERR_OR_NULL(dmabuf)) {
			icp_bps_buf_cleanup(vb);
			return dmabuf ? PTR_ERR(dmabuf) : -ENOMEM;
		}
		buf->exported[i] = dmabuf;
	}
	return 0;
}

static int icp_bps_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int icp_bps_buf_prepare(struct vb2_buffer *vb)
{
	struct icp_bps_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int i, num, first = icp_bps_images(ctx->mode, vb->vb2_queue->type, &num);

	/* The engine addresses every plane from the start of its buffer. */
	for (i = 0; i < vb->num_planes; i++) {
		unsigned int size = icp_still_size(ctx->mode, first + i);

		if (vb2_plane_size(vb, i) < size || vb->planes[i].data_offset)
			return -EINVAL;
		if (V4L2_TYPE_IS_OUTPUT(vb->type) && vb2_get_plane_payload(vb, i) < size)
			return -EINVAL;
	}
	return 0;
}

static void icp_bps_buf_queue(struct vb2_buffer *vb)
{
	struct icp_bps_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int icp_bps_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct icp_bps_ctx *ctx = vb2_get_drv_priv(vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ctx->sequence = 0;
	return 0;
}

/* The m2m core has cancelled the running job, so the session is idle. */
static void icp_bps_stop_streaming(struct vb2_queue *vq)
{
	struct icp_bps_ctx *ctx = vb2_get_drv_priv(vq);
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
	}
}

static const struct vb2_ops icp_bps_qops = {
	.queue_setup		= icp_bps_queue_setup,
	.buf_init		= icp_bps_buf_init,
	.buf_cleanup		= icp_bps_buf_cleanup,
	.buf_out_validate	= icp_bps_buf_out_validate,
	.buf_prepare		= icp_bps_buf_prepare,
	.buf_queue		= icp_bps_buf_queue,
	.start_streaming	= icp_bps_start_streaming,
	.stop_streaming		= icp_bps_stop_streaming,
};

static int icp_bps_init_vq(struct icp_bps_ctx *ctx, struct vb2_queue *vq,
			   enum v4l2_buf_type type)
{
	vq->type = type;
	vq->io_modes = VB2_MMAP | VB2_DMABUF;
	vq->drv_priv = ctx;
	vq->buf_struct_size = sizeof(struct icp_bps_buffer);
	vq->ops = &icp_bps_qops;
	/* The session maps every image itself through DMA-BUF. */
	vq->mem_ops = &vb2_vmalloc_memops;
	vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	vq->lock = &ctx->m2m->lock;
	vq->dev = ctx->m2m->provider;
	return vb2_queue_init(vq);
}

static int icp_bps_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	int ret = icp_bps_init_vq(priv, src_vq, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	return ret ?: icp_bps_init_vq(priv, dst_vq, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

static const struct icp_bps_ctrl *icp_bps_ctrl_find(u32 id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(icp_bps_ctrls); i++)
		if (icp_bps_ctrls[i].id == id)
			return &icp_bps_ctrls[i];
	return NULL;
}

/* The job builder's range check, on this block alone. */
static int icp_bps_try_ctrl(struct v4l2_ctrl *ctrl)
{
	const struct icp_bps_ctrl *c = icp_bps_ctrl_find(ctrl->id);
	struct icp_bps_params *params;
	int ret;

	if (!c)		/* BLOCKS, MODULES_OFF */
		return 0;
	params = kzalloc_obj(*params);
	if (!params)
		return -ENOMEM;
	params->valid = c->bit;
	memcpy((u8 *)params + c->offset, ctrl->p_new.p, c->size);
	ret = icp_bps_params_check(params);
	kfree(params);
	return ret;
}

static int icp_bps_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct icp_bps_ctx *ctx = container_of(ctrl->handler, struct icp_bps_ctx, ctrls);
	const struct icp_bps_ctrl *c = icp_bps_ctrl_find(ctrl->id);

	if (c)
		memcpy((u8 *)&ctx->params + c->offset, ctrl->p_new.p, c->size);
	else if (ctrl->id == V4L2_CID_QCOM_ICP_BPS_MODULES_OFF)
		ctx->params.off = ctrl->val;
	else
		ctx->params.valid = ctrl->val;
	return 0;
}

static const struct v4l2_ctrl_ops icp_bps_ctrl_ops = {
	.try_ctrl = icp_bps_try_ctrl,
	.s_ctrl = icp_bps_s_ctrl,
};

/*
 * The defaults go into params as well: V4L2 does not call s_ctrl for a write
 * that changes nothing. No block applies before its BLOCKS bit is set.
 */
static int icp_bps_setup_ctrls(struct icp_bps_ctx *ctx)
{
	static const struct v4l2_ctrl_config blocks = {
		.ops = &icp_bps_ctrl_ops, .id = V4L2_CID_QCOM_ICP_BPS_BLOCKS,
		.name = "BPS Blocks From Controls", .type = V4L2_CTRL_TYPE_BITMASK,
		.max = ICP_BPS_SET_ALL,
	}, off = {
		.ops = &icp_bps_ctrl_ops, .id = V4L2_CID_QCOM_ICP_BPS_MODULES_OFF,
		.name = "BPS Modules Off", .type = V4L2_CTRL_TYPE_BITMASK,
		.max = ICP_BPS_OFF_ALL,
	};
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;
	unsigned int i;
	int ret;

	v4l2_ctrl_handler_init(hdl, 2 + ARRAY_SIZE(icp_bps_ctrls));
	v4l2_ctrl_new_custom(hdl, &blocks, NULL);
	v4l2_ctrl_new_custom(hdl, &off, NULL);
	for (i = 0; i < ARRAY_SIZE(icp_bps_ctrls); i++) {
		const struct v4l2_ctrl_config cfg = {
			.ops = &icp_bps_ctrl_ops, .id = icp_bps_ctrls[i].id,
			.name = icp_bps_ctrls[i].name, .type = V4L2_CTRL_TYPE_U16,
			.max = U16_MAX, .step = 1, .def = icp_bps_ctrls[i].def,
			.dims = { icp_bps_ctrls[i].size / sizeof(u16) },
		};

		v4l2_ctrl_new_custom(hdl, &cfg, NULL);
	}
	ret = hdl->error ?: v4l2_ctrl_handler_setup(hdl);
	if (ret)
		v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int icp_bps_open(struct file *file)
{
	struct icp_bps_m2m *m2m = video_drvdata(file);
	struct icp_bps_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->m2m = m2m;
	ctx->mode = &icp_still_modes[0];
	ctx->color.colorspace = V4L2_COLORSPACE_RAW;
	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = icp_bps_setup_ctrls(ctx);
	if (ret)
		goto free;
	ctx->fh.ctrl_handler = &ctx->ctrls;
	mutex_lock(&m2m->lock);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(m2m->m2m_dev, ctx, icp_bps_queue_init);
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

static int icp_bps_release_file(struct file *file)
{
	struct icp_bps_m2m *m2m = video_drvdata(file);
	struct icp_bps_ctx *ctx = icp_bps_file2ctx(file);

	mutex_lock(&m2m->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&m2m->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	/* A session retained by a fault no longer reads the template. */
	kfree(ctx->tmpl);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations icp_bps_fops = {
	.owner		= THIS_MODULE,
	.open		= icp_bps_open,
	.release	= icp_bps_release_file,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* After the last file handle closes, once the device is unregistered. */
static void icp_bps_vfd_release(struct video_device *vfd)
{
	struct icp_bps_m2m *m2m = container_of(vfd, struct icp_bps_m2m, vfd);

	v4l2_m2m_release(m2m->m2m_dev);
	v4l2_device_unregister(&m2m->v4l2_dev);
	put_device(m2m->provider);
	mutex_destroy(&m2m->lock);
	kfree(m2m);
}

struct icp_bps_m2m *icp_bps_m2m_register(struct device *provider)
{
	struct icp_bps_m2m *m2m;
	int ret;

	m2m = kzalloc_obj(*m2m);
	if (!m2m)
		return ERR_PTR(-ENOMEM);
	mutex_init(&m2m->lock);
	INIT_WORK(&m2m->work, icp_bps_work);
	ret = v4l2_device_register(provider, &m2m->v4l2_dev);
	if (ret)
		goto free;
	m2m->m2m_dev = v4l2_m2m_init(&icp_bps_m2m_ops);
	if (IS_ERR(m2m->m2m_dev)) {
		ret = PTR_ERR(m2m->m2m_dev);
		goto unregister;
	}
	m2m->provider = get_device(provider);
	strscpy(m2m->vfd.name, ICP_BPS_M2M_NAME, sizeof(m2m->vfd.name));
	m2m->vfd.vfl_dir = VFL_DIR_M2M;
	m2m->vfd.fops = &icp_bps_fops;
	m2m->vfd.ioctl_ops = &icp_bps_ioctl_ops;
	m2m->vfd.minor = -1;
	m2m->vfd.release = icp_bps_vfd_release;
	m2m->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	m2m->vfd.lock = &m2m->lock;
	m2m->vfd.v4l2_dev = &m2m->v4l2_dev;
	video_set_drvdata(&m2m->vfd, m2m);
	ret = video_register_device(&m2m->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		put_device(m2m->provider);
		v4l2_m2m_release(m2m->m2m_dev);
		goto unregister;
	}
	dev_info(provider, "BPS mem2mem device /dev/video%d\n", m2m->vfd.num);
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
 * keep the structure; their session calls then fail with -ENODEV.
 */
void icp_bps_m2m_unregister(struct icp_bps_m2m *m2m)
{
	if (!IS_ERR_OR_NULL(m2m))
		video_unregister_device(&m2m->vfd);
}

MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-4000x3000.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-3264x2448.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-2576x1932.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-9248x6936.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-9248x6936-nopnr.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-6528x4896.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-still-6528x4896-nopnr.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-mfnr.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-mfnr-4000x3000.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-mfnr-3264x2448.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-mfnr-2576x1932.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-merged.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-merged-4000x3000.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-merged-3264x2448.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-merged-2576x1932.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-to-plain.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-to-plain-nopnr.bin");
MODULE_FIRMWARE("qcom/sm7125/a52q-bps-from-plain.bin");

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-bps-m2m-test.c"
#endif
