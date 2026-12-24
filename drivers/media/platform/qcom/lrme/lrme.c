// SPDX-License-Identifier: GPL-2.0-only
/*
 * Titan 170 low resolution motion estimation (LRME) on SM7125 and SM7150: a
 * V4L2 mem2mem device that turns a frame pair into block motion vectors, see
 * include/uapi/linux/qcom-lrme.h.
 *
 * Power, reset, interrupt and GO handling follow the downstream cam_lrme
 * driver. The register program is written by the CPU (downstream has its
 * virtual CDM do the same). The block stays powered while a stream is on.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include <linux/qcom-lrme.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "lrme-prog.h"

#define LRME_NAME		"qcom-lrme"

/* Registers (downstream cam_lrme_hw_reg.h). */
#define LRME_CLC_HW_VERSION	0x000
#define LRME_FE_HW_VERSION	0x200
#define LRME_FE_IRQ_MASK	0x210
#define LRME_FE_IRQ_CLEAR	0x214
#define LRME_FE_IRQ_CMD		0x218
#define LRME_FE_IRQ_STATUS	0x21c
#define LRME_FE_CMD		0x220
#define LRME_WE_HW_VERSION	0x500
#define LRME_WE_IRQ_MASK0	0x544
#define LRME_WE_IRQ_MASK1	0x548
#define LRME_WE_IRQ_CLEAR0	0x550
#define LRME_WE_IRQ_CLEAR1	0x554
#define LRME_WE_IRQ_STATUS0	0x55c
#define LRME_WE_IRQ_STATUS1	0x560
#define LRME_WE_IRQ_CMD		0x568
#define LRME_TOP_HW_VERSION	0x900
#define LRME_TOP_TITAN_VERSION	0x904
#define LRME_TOP_RST_CMD	0x908
#define LRME_TOP_IRQ_STATUS	0x90c
#define LRME_TOP_IRQ_MASK	0x910
#define LRME_TOP_IRQ_CLEAR	0x914
#define LRME_TOP_IRQ_CMD	0x91c
#define LRME_TOP_VIOLATION	0x924

#define LRME_TOP_IRQ_RESET	BIT(0)
#define LRME_TOP_IRQ_ERROR	BIT(3)
#define LRME_TOP_IRQ_IDLE	BIT(4)

/* CAM_LRME_HW_RESET_TIMEOUT downstream; a frame takes about 16 ms. */
#define LRME_RESET_TIMEOUT_MS	3000
#define LRME_JOB_TIMEOUT_MS	1000

/* The downstream "svs" level, the one cam_lrme votes. */
struct lrme_soc {
	unsigned long core_rate;	/* cam_lrme node */
	u32 ahb_kbps;			/* cam_ahb of the CPAS node */
};

enum { LRME_PATH_AHB, LRME_PATH_MEMORY, LRME_PATH_CAMNOC, LRME_PATHS };

static const char * const lrme_paths[LRME_PATHS] = {
	"ahb", "memory", "camnoc",
};

/* cam_lrme_soc_enable_resources(), on the camera NoC and to memory. */
#define LRME_AXI_KBPS		7200

struct lrme {
	struct device *dev;
	void __iomem *base;
	int irq;
	const struct lrme_soc *soc;
	struct clk *core;		/* also in clks */
	struct clk_bulk_data *clks;
	int num_clks;
	struct icc_path *paths[LRME_PATHS];

	struct completion reset_done;
	struct completion done;
	u32 status;		/* top IRQ status that ended the job */

	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct work_struct work;
	/* Serializes the video node ioctls and both queues of every context. */
	struct mutex lock;
};

struct lrme_ctx {
	struct v4l2_fh fh;
	struct lrme *lrme;
	struct lrme_size size;
	u32 sequence;
	/* Set on the OUTPUT queue, mirrored on CAPTURE. */
	u8 colorspace, ycbcr_enc, quantization, xfer_func;
};

static irqreturn_t lrme_irq(int irq, void *data)
{
	struct lrme *l = data;
	void __iomem *b = l->base;
	u32 top, fe, we0, we1;

	top = readl(b + LRME_TOP_IRQ_STATUS);
	writel(top, b + LRME_TOP_IRQ_CLEAR);
	fe = readl(b + LRME_FE_IRQ_STATUS);
	writel(fe, b + LRME_FE_IRQ_CLEAR);
	we0 = readl(b + LRME_WE_IRQ_STATUS0);
	writel(we0, b + LRME_WE_IRQ_CLEAR0);
	we1 = readl(b + LRME_WE_IRQ_STATUS1);
	writel(we1, b + LRME_WE_IRQ_CLEAR1);
	writel(1, b + LRME_TOP_IRQ_CMD);
	writel(1, b + LRME_WE_IRQ_CMD);
	writel(1, b + LRME_FE_IRQ_CMD);

	if (!(top | fe | we0 | we1))
		return IRQ_NONE;

	if (top & LRME_TOP_IRQ_RESET)
		complete(&l->reset_done);
	if (top & (LRME_TOP_IRQ_IDLE | LRME_TOP_IRQ_ERROR)) {
		l->status = top;
		complete(&l->done);
	}

	return IRQ_HANDLED;
}

static void lrme_irq_masks(struct lrme *l, bool on)
{
	writel(on ? 0xffff : 0, l->base + LRME_TOP_IRQ_MASK);
	writel(on ? 0xfffff : 0, l->base + LRME_WE_IRQ_MASK0);
	writel(on ? 0xfffff : 0, l->base + LRME_WE_IRQ_MASK1);
	writel(on ? 0xfffff : 0, l->base + LRME_FE_IRQ_MASK);
}

static int lrme_reset(struct lrme *l)
{
	reinit_completion(&l->reset_done);
	writel(1, l->base + LRME_TOP_RST_CMD);
	if (!wait_for_completion_timeout(&l->reset_done,
					 msecs_to_jiffies(LRME_RESET_TIMEOUT_MS))) {
		dev_err(l->dev, "reset timed out\n");
		return -ETIMEDOUT;
	}
	return 0;
}

static void lrme_bw_off(struct lrme *l)
{
	unsigned int i;

	for (i = 0; i < LRME_PATHS; i++)
		icc_set_bw(l->paths[i], 0, 0);
}

static int lrme_runtime_suspend(struct device *dev)
{
	struct lrme *l = dev_get_drvdata(dev);

	lrme_irq_masks(l, false);
	disable_irq(l->irq);
	clk_bulk_disable_unprepare(l->num_clks, l->clks);
	lrme_bw_off(l);
	return 0;
}

/* cam_lrme_hw_start(): votes, clocks, IRQ masks, HW reset. */
static int lrme_runtime_resume(struct device *dev)
{
	struct lrme *l = dev_get_drvdata(dev);
	unsigned int i;
	int ret;

	ret = icc_set_bw(l->paths[LRME_PATH_AHB], 0, l->soc->ahb_kbps);
	for (i = LRME_PATH_MEMORY; !ret && i < LRME_PATHS; i++)
		ret = icc_set_bw(l->paths[i], LRME_AXI_KBPS, LRME_AXI_KBPS);
	if (ret)
		goto bw_off;
	ret = clk_bulk_prepare_enable(l->num_clks, l->clks);
	if (ret)
		goto bw_off;

	enable_irq(l->irq);
	lrme_irq_masks(l, true);
	ret = lrme_reset(l);
	if (ret)
		lrme_runtime_suspend(dev);
	return ret;

bw_off:
	lrme_bw_off(l);
	return ret;
}

/* One frame pair: program, GO, wait for IDLE. A failure resets the block. */
static int lrme_run(struct lrme *l, const struct lrme_size *size, u32 tar,
		    u32 ref, u32 vectors)
{
	struct lrme_reg prog[LRME_PROG_LEN];
	unsigned int i;
	int ret = 0;

	lrme_prog_build(prog, size, tar, ref, vectors);
	reinit_completion(&l->done);
	for (i = 0; i < LRME_PROG_LEN; i++)
		writel_relaxed(prog[i].val, l->base + prog[i].off);
	/* writel() orders the buffers and the program before GO. */
	writel(1, l->base + LRME_FE_CMD);

	if (!wait_for_completion_timeout(&l->done,
					 msecs_to_jiffies(LRME_JOB_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	else if (l->status & LRME_TOP_IRQ_ERROR)
		ret = -EIO;

	if (ret) {
		dev_err_ratelimited(l->dev, "frame failed: %d, violation %#x\n",
				    ret, readl(l->base + LRME_TOP_VIOLATION));
		lrme_reset(l);
	}
	return ret;
}

static void lrme_work(struct work_struct *work)
{
	struct lrme *l = container_of(work, struct lrme, work);
	struct lrme_ctx *ctx = v4l2_m2m_get_curr_priv(l->m2m_dev);
	struct vb2_v4l2_buffer *src, *dst;
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	ret = lrme_run(l, &ctx->size,
		       vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0),
		       vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 1),
		       vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));

	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;
	vb2_set_plane_payload(&dst->vb2_buf, 0, lrme_mv_size(&ctx->size));
	v4l2_m2m_buf_done_and_job_finish(l->m2m_dev, ctx->fh.m2m_ctx,
					 ret ? VB2_BUF_STATE_ERROR :
					       VB2_BUF_STATE_DONE);
}

static void lrme_device_run(void *priv)
{
	struct lrme_ctx *ctx = priv;

	queue_work(system_dfl_wq, &ctx->lrme->work);
}

static const struct v4l2_m2m_ops lrme_m2m_ops = {
	.device_run = lrme_device_run,
};

static unsigned int lrme_num_planes(unsigned int type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? 2 : 1;
}

static u32 lrme_plane_size(const struct lrme_ctx *ctx, unsigned int type)
{
	const struct lrme_size *size = &ctx->size;

	return V4L2_TYPE_IS_OUTPUT(type) ?
	       lrme_in_stride(size) * lrme_in_rows(size) : lrme_mv_size(size);
}

static int lrme_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	unsigned int num = lrme_num_planes(vq->type), i;
	u32 size = lrme_plane_size(vb2_get_drv_priv(vq), vq->type);

	if (*nplanes) {
		if (*nplanes != num)
			return -EINVAL;
		for (i = 0; i < num; i++)
			if (sizes[i] < size)
				return -EINVAL;
		return 0;
	}
	for (i = 0; i < num; i++)
		sizes[i] = size;
	*nplanes = num;
	return 0;
}

static int lrme_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;
	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int lrme_buf_prepare(struct vb2_buffer *vb)
{
	u32 size = lrme_plane_size(vb2_get_drv_priv(vb->vb2_queue), vb->type);
	unsigned int i;

	for (i = 0; i < vb->num_planes; i++)
		if (vb2_plane_size(vb, i) < size ||
		    vb->planes[i].data_offset)
			return -EINVAL;
	return 0;
}

static void lrme_buf_queue(struct vb2_buffer *vb)
{
	struct lrme_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void lrme_return_buffers(struct vb2_queue *vq, enum vb2_buffer_state state)
{
	struct lrme_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

/* Jobs need both queues on, so the OUTPUT queue alone holds the power. */
static int lrme_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct lrme_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type))
		return 0;
	ctx->sequence = 0;
	ret = pm_runtime_resume_and_get(ctx->lrme->dev);
	if (ret)
		lrme_return_buffers(vq, VB2_BUF_STATE_QUEUED);
	return ret;
}

/* The m2m core has waited for the running job before this. */
static void lrme_stop_streaming(struct vb2_queue *vq)
{
	struct lrme_ctx *ctx = vb2_get_drv_priv(vq);

	lrme_return_buffers(vq, VB2_BUF_STATE_ERROR);
	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		pm_runtime_put_sync(ctx->lrme->dev);
}

static const struct vb2_ops lrme_qops = {
	.queue_setup		= lrme_queue_setup,
	.buf_out_validate	= lrme_buf_out_validate,
	.buf_prepare		= lrme_buf_prepare,
	.buf_queue		= lrme_buf_queue,
	.start_streaming	= lrme_start_streaming,
	.stop_streaming		= lrme_stop_streaming,
};

static int lrme_init_vq(struct lrme_ctx *ctx, struct vb2_queue *vq,
			enum v4l2_buf_type type)
{
	vq->type = type;
	vq->io_modes = VB2_MMAP | VB2_DMABUF;
	vq->drv_priv = ctx;
	vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	vq->ops = &lrme_qops;
	vq->mem_ops = &vb2_dma_contig_memops;
	vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	vq->lock = &ctx->lrme->lock;
	vq->dev = ctx->lrme->dev;
	return vb2_queue_init(vq);
}

static int lrme_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	int ret = lrme_init_vq(priv, src, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

	return ret ?: lrme_init_vq(priv, dst, V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE);
}

static struct lrme_ctx *lrme_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct lrme_ctx, fh);
}

static int lrme_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, LRME_NAME, sizeof(cap->driver));
	strscpy(cap->card, LRME_NAME, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 dev_name(lrme_file2ctx(file)->lrme->dev));
	return 0;
}

static int lrme_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_QCOM_LRME_PD10;
	strscpy(f->description, "QCOM LRME PD10 TAR+REF", sizeof(f->description));
	return 0;
}

static int lrme_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_QCOM_LRME_MV;
	strscpy(f->description, "QCOM LRME Motion Vectors", sizeof(f->description));
	return 0;
}

/* The size of the picture gives the rest of both formats. */
static int lrme_fill_fmt(struct lrme_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	bool out = V4L2_TYPE_IS_OUTPUT(f->type);
	unsigned int i;

	memset(pix, 0, sizeof(*pix));
	pix->pixelformat = out ? V4L2_PIX_FMT_QCOM_LRME_PD10 :
				 V4L2_PIX_FMT_QCOM_LRME_MV;
	pix->width = out ? ctx->size.width : lrme_mv_cols(&ctx->size);
	pix->height = out ? ctx->size.height : lrme_mv_rows(&ctx->size);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = ctx->colorspace;
	pix->ycbcr_enc = ctx->ycbcr_enc;
	pix->quantization = ctx->quantization;
	pix->xfer_func = ctx->xfer_func;
	pix->num_planes = lrme_num_planes(f->type);
	for (i = 0; i < pix->num_planes; i++) {
		pix->plane_fmt[i].sizeimage = lrme_plane_size(ctx, f->type);
		pix->plane_fmt[i].bytesperline =
			out ? lrme_in_stride(&ctx->size) :
			      pix->width * sizeof(struct qcom_lrme_vector);
	}
	return 0;
}

static int lrme_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	return lrme_fill_fmt(lrme_file2ctx(file), f);
}

static int lrme_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lrme_ctx tmp = *lrme_file2ctx(file);
	const struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	tmp.size.width = round_up(clamp(pix->width, LRME_MIN_WIDTH,
					LRME_MAX_WIDTH), 2);
	tmp.size.height = round_up(clamp(pix->height, LRME_MIN_HEIGHT,
					 LRME_MAX_HEIGHT), 2);
	if (pix->colorspace) {
		tmp.colorspace = pix->colorspace;
		tmp.ycbcr_enc = pix->ycbcr_enc;
		tmp.quantization = pix->quantization;
		tmp.xfer_func = pix->xfer_func;
	}
	return lrme_fill_fmt(&tmp, f);
}

static int lrme_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lrme_ctx *ctx = lrme_file2ctx(file);
	const struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

	/* The size also gives the format of the vectors. */
	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	lrme_try_fmt_out(file, priv, f);
	ctx->size.width = pix->width;
	ctx->size.height = pix->height;
	ctx->colorspace = pix->colorspace;
	ctx->ycbcr_enc = pix->ycbcr_enc;
	ctx->quantization = pix->quantization;
	ctx->xfer_func = pix->xfer_func;
	return 0;
}

static int lrme_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct lrme_ctx *ctx = lrme_file2ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;
	return lrme_fill_fmt(ctx, f);
}

static const struct v4l2_ioctl_ops lrme_ioctl_ops = {
	.vidioc_querycap		= lrme_querycap,
	.vidioc_enum_fmt_vid_cap	= lrme_enum_fmt_cap,
	.vidioc_g_fmt_vid_cap_mplane	= lrme_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= lrme_g_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= lrme_s_fmt_cap,
	.vidioc_enum_fmt_vid_out	= lrme_enum_fmt_out,
	.vidioc_g_fmt_vid_out_mplane	= lrme_g_fmt,
	.vidioc_try_fmt_vid_out_mplane	= lrme_try_fmt_out,
	.vidioc_s_fmt_vid_out_mplane	= lrme_s_fmt_out,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
};

static int lrme_open(struct file *file)
{
	struct lrme *l = video_drvdata(file);
	struct lrme_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->lrme = l;
	ctx->size.width = LRME_MAX_WIDTH;
	ctx->size.height = LRME_MAX_HEIGHT;
	ctx->colorspace = V4L2_COLORSPACE_RAW;
	v4l2_fh_init(&ctx->fh, &l->vfd);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(l->m2m_dev, ctx, lrme_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int lrme_release(struct file *file)
{
	struct lrme_ctx *ctx = lrme_file2ctx(file);
	struct lrme *l = ctx->lrme;

	mutex_lock(&l->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&l->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations lrme_fops = {
	.owner		= THIS_MODULE,
	.open		= lrme_open,
	.release	= lrme_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static int lrme_get_resources(struct lrme *l, struct platform_device *pdev)
{
	struct device *dev = l->dev;
	unsigned int i;
	int ret;

	l->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(l->base))
		return PTR_ERR(l->base);

	l->irq = platform_get_irq(pdev, 0);
	if (l->irq < 0)
		return l->irq;
	ret = devm_request_irq(dev, l->irq, lrme_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), l);
	if (ret)
		return ret;

	l->core = devm_clk_get(dev, "lrme");
	if (IS_ERR(l->core))
		return PTR_ERR(l->core);
	l->num_clks = devm_clk_bulk_get_all(dev, &l->clks);
	if (l->num_clks < 0)
		return l->num_clks;
	ret = clk_set_rate(l->core, l->soc->core_rate);
	if (ret)
		return ret;

	for (i = 0; i < LRME_PATHS; i++) {
		l->paths[i] = devm_of_icc_get(dev, lrme_paths[i]);
		if (IS_ERR(l->paths[i]))
			return PTR_ERR(l->paths[i]);
	}

	/* The address registers are 32 bits wide. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	/* An imported buffer must map to one contiguous IOVA range. */
	dma_set_max_seg_size(dev, UINT_MAX);

	return devm_pm_runtime_enable(dev);
}

static int lrme_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lrme *l;
	int ret;

	l = devm_kzalloc(dev, sizeof(*l), GFP_KERNEL);
	if (!l)
		return -ENOMEM;
	l->dev = dev;
	l->soc = of_device_get_match_data(dev);
	platform_set_drvdata(pdev, l);
	init_completion(&l->reset_done);
	init_completion(&l->done);
	INIT_WORK(&l->work, lrme_work);
	ret = devm_mutex_init(dev, &l->lock);
	if (ret)
		return ret;

	ret = lrme_get_resources(l, pdev);
	if (ret)
		return ret;

	/* Power up once: a block that does not reset must not get a node. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power-up failed\n");
	dev_info(dev, "clc %#x fe %#x we %#x top %#x titan %#x, core %lu Hz\n",
		 readl(l->base + LRME_CLC_HW_VERSION),
		 readl(l->base + LRME_FE_HW_VERSION),
		 readl(l->base + LRME_WE_HW_VERSION),
		 readl(l->base + LRME_TOP_HW_VERSION),
		 readl(l->base + LRME_TOP_TITAN_VERSION),
		 clk_get_rate(l->core));
	pm_runtime_put_sync(dev);

	ret = v4l2_device_register(dev, &l->v4l2_dev);
	if (ret)
		return ret;
	l->m2m_dev = v4l2_m2m_init(&lrme_m2m_ops);
	if (IS_ERR(l->m2m_dev)) {
		ret = PTR_ERR(l->m2m_dev);
		goto unregister_v4l2;
	}

	strscpy(l->vfd.name, LRME_NAME, sizeof(l->vfd.name));
	l->vfd.fops = &lrme_fops;
	l->vfd.ioctl_ops = &lrme_ioctl_ops;
	l->vfd.release = video_device_release_empty;
	l->vfd.lock = &l->lock;
	l->vfd.v4l2_dev = &l->v4l2_dev;
	l->vfd.vfl_dir = VFL_DIR_M2M;
	l->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&l->vfd, l);
	ret = video_register_device(&l->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto release_m2m;
	return 0;

release_m2m:
	v4l2_m2m_release(l->m2m_dev);
unregister_v4l2:
	v4l2_device_unregister(&l->v4l2_dev);
	return ret;
}

/* Open files hold the module; unbinding through sysfs is suppressed. */
static void lrme_remove(struct platform_device *pdev)
{
	struct lrme *l = platform_get_drvdata(pdev);

	video_unregister_device(&l->vfd);
	v4l2_m2m_release(l->m2m_dev);
	v4l2_device_unregister(&l->v4l2_dev);
}

static int lrme_suspend(struct device *dev)
{
	struct lrme *l = dev_get_drvdata(dev);
	int ret;

	v4l2_m2m_suspend(l->m2m_dev);
	ret = pm_runtime_force_suspend(dev);
	if (ret)
		v4l2_m2m_resume(l->m2m_dev);
	return ret;
}

static int lrme_resume(struct device *dev)
{
	struct lrme *l = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (!ret)
		v4l2_m2m_resume(l->m2m_dev);
	return ret;
}

static const struct dev_pm_ops lrme_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(lrme_suspend, lrme_resume)
	RUNTIME_PM_OPS(lrme_runtime_suspend, lrme_runtime_resume, NULL)
};

static const struct lrme_soc lrme_sm7125 = {
	.core_rate = 216000000,
	.ahb_kbps = 125000,
};

static const struct lrme_soc lrme_sm7150 = {
	.core_rate = 300000000,
	.ahb_kbps = 150000,
};

static const struct of_device_id lrme_of_match[] = {
	{ .compatible = "qcom,sm7125-lrme", .data = &lrme_sm7125 },
	{ .compatible = "qcom,sm7150-lrme", .data = &lrme_sm7150 },
	{ }
};
MODULE_DEVICE_TABLE(of, lrme_of_match);

static struct platform_driver lrme_driver = {
	.probe = lrme_probe,
	.remove = lrme_remove,
	.driver = {
		.name = LRME_NAME,
		.of_match_table = lrme_of_match,
		.pm = pm_ptr(&lrme_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(lrme_driver);

MODULE_DESCRIPTION("Qualcomm Titan 170 low resolution motion estimation");
MODULE_LICENSE("GPL");
