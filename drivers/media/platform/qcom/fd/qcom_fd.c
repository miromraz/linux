// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm camera face detector (FD core 5.0.1, wrapper 2.0.0, SM7150)
 *
 * V4L2 mem2mem driver: an 8-bit luma frame (GREY, or the luma plane of a
 * single-plane NV12 frame) goes in on the OUTPUT queue and the detected faces
 * come out on a META_CAPTURE queue in a driver-private format, see
 * QCOM_FD_META_FMT below. There is no mainline face detection API, so the
 * format is not part of the V4L2 uAPI.
 *
 * The register map, the halt and reset sequence, the single interrupt erratum
 * and the result readout follow the GPL vendor driver (msm-4.14
 * drivers/media/platform/msm/camera/cam_fd, cam_fd_hw_v501.h and
 * cam_fd_hw_core.c). That driver only adds the buffer addresses and the start
 * bit to a register list the camera HAL builds; the detection setup below is
 * what the SM7150 HAL writes, and the meaning of those registers and of the
 * results comes from the older vendor msm_fd driver
 * (drivers/media/platform/msm/camera_v2/fd), whose core register layout this
 * core keeps.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define QCOM_FD_NAME			"qcom-fd"

/*
 * Capture buffer, QCOM_FD_META_FMT ('QFD0'): 4 + 4 * 35 little-endian u32.
 *   word 0       number of faces, 0 to 35
 *   words 1-3    zero
 *   words 4i+4 to 4i+7, face i < count: the four result registers of the
 *                face as the core left them. In the msm_fd layout:
 *                  centre x, centre y (pixels of the input frame),
 *                  size [8:0] | confidence [12:9],
 *                  angle [8:0] | pose [11:9] (1 front, 2 right diagonal,
 *                  3 right, 4 left diagonal, 5 left).
 * The vendor driver passes the same raw words to user space.
 */
#define QCOM_FD_META_FMT		v4l2_fourcc('Q', 'F', 'D', '0')
#define QCOM_FD_MAX_FACES		35
#define QCOM_FD_META_WORDS		(4 + 4 * QCOM_FD_MAX_FACES)
#define QCOM_FD_META_SIZE		(QCOM_FD_META_WORDS * 4)

/*
 * The core always writes its results to memory as well (vendor errata
 * ro_mode_enable_always, ro_mode_results_invalid): it gets a scratch buffer
 * for them and the driver reads the registers.
 */
#define QCOM_FD_RESULT_BUF_SIZE		(QCOM_FD_MAX_FACES * 4 * 4)

/*
 * Work buffer: the largest size in the HAL's work buffer table (FD versions
 * 0 to 2, all four frame sizes; SM7150 is version 0, 290240 bytes for WVGA).
 */
#define QCOM_FD_WORK_SIZE		300832

/* The lowest vendor clock level, low SVS. The vendor HAL picks per use case. */
#define QCOM_FD_CORE_HZ			380000000

/*
 * Bus votes. The register path as CAMSS votes it. The memory vote is a fixed
 * guess above the traffic of 30 WVGA frames a second through the frame and the
 * work buffer; the vendor driver takes it from the HAL, which was not decoded.
 */
#define QCOM_FD_AHB_AVG_KBPS		60000
#define QCOM_FD_AHB_PEAK_KBPS		120000
#define QCOM_FD_MEM_KBPS		100000

#define QCOM_FD_AUTOSUSPEND_MS		1000
#define QCOM_FD_TIMEOUT_MS		500
#define QCOM_FD_HALT_RESET_TIMEOUT_MS	750	/* CAM_FD_HW_HALT_RESET_TIMEOUT */

/* LINE_BYTES: 13 bits, 8-byte aligned; strides are 16-byte aligned as in msm_fd */
#define QCOM_FD_LINE_ALIGN		16
#define QCOM_FD_MAX_LINE_BYTES		0x1ff0

/* Core registers ("core" region). */
#define FD_CONTROL			0x000
#define  FD_CONTROL_SRST		BIT(0)
#define  FD_CONTROL_RUN			BIT(1)
#define FD_RESULT_CNT			0x004
#define  FD_RESULT_CNT_MASK		GENMASK(5, 0)
#define FD_CONDT			0x008
#define  FD_CONDT_MIN_20		0	/* minimum face size 20 pixels */
#define  FD_CONDT_DIR_ALL		(8 << 2)	/* all directions and angles */
#define FD_START_X			0x00c
#define FD_START_Y			0x010
#define FD_SIZE_X			0x014
#define FD_SIZE_Y			0x018
#define FD_DHINT			0x01c	/* detection threshold */
#define FD_RESULT_ADDR			0x020
#define FD_IMAGE_ADDR			0x024
#define FD_WORK_ADDR			0x028
#define FD_IMAGE_SIZE			0x02c
#define FD_LINE_BYTES			0x030
#define FD_RO_MODE			0x034
#define FD_VERSION			0x038
#define FD_RESULT(n)			(0x400 + 4 * (n))

/* Wrapper registers ("wrapper" region). */
#define FDW_VERSION			0x000
#define FDW_CGC_DISABLE			0x004
#define FDW_HW_STOP			0x008
#define FDW_SW_RESET			0x010
#define FDW_VBIF_REQ_PRIORITY		0x020
#define FDW_VBIF_PRIORITY_LEVEL		0x024
#define FDW_IRQ_MASK			0x050
#define FDW_IRQ_STATUS			0x054
#define FDW_IRQ_CLEAR			0x058
#define  FDW_IRQ_FRAME_DONE		BIT(0)
#define  FDW_IRQ_HALT_DONE		BIT(1)
#define  FDW_IRQ_RESET_DONE		BIT(2)

#define QCOM_FD_QOS_PRIORITY		4	/* both VBIF registers */

/* DHINT, 0..9 as in msm_fd; the HAL scales its tuning value to the same range */
static unsigned int threshold = 5;
module_param(threshold, uint, 0644);
MODULE_PARM_DESC(threshold, "detection threshold, 0-9 (default 5)");

/* The four frame sizes of the core, with their FD_IMAGE_SIZE codes. */
static const struct qcom_fd_size {
	u16 width;
	u16 height;
	u8 mode;
} qcom_fd_sizes[] = {
	{ 320, 240, 0 },	/* QVGA */
	{ 427, 240, 2 },	/* WQVGA */
	{ 640, 480, 1 },	/* VGA */
	{ 854, 480, 3 },	/* WVGA */
};

struct qcom_fd_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;

	struct mutex dev_mutex;		/* serializes ioctls and open/release */

	void __iomem *core;
	void __iomem *wrapper;
	int irq;
	struct clk_bulk_data *clks;
	int num_clks;
	struct icc_bulk_data icc[2];
	struct dev_pm_domain_list *pd_top;
	struct dev_pm_domain_list *pd_cx;

	void *work;
	dma_addr_t work_dma;
	void *result;
	dma_addr_t result_dma;

	struct completion halt_done;
	struct completion reset_done;

	spinlock_t lock;		/* protects curr and deadline */
	struct qcom_fd_ctx *curr;	/* job owned by the hardware, if any */
	unsigned long deadline;
	struct delayed_work timeout_work;
};

struct qcom_fd_ctx {
	struct v4l2_fh fh;
	struct qcom_fd_dev *fd;
	struct v4l2_pix_format pix;
	const struct qcom_fd_size *size;
	u32 sequence;
};

static inline struct qcom_fd_ctx *qcom_fd_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct qcom_fd_ctx, fh);
}

/* ---- hardware ---- */

/*
 * Halt, then reset, as cam_fd_hw_reset() does. The core takes one interrupt
 * source at a time (erratum single_irq_only), so the mask holds only the one
 * waited for. The vendor driver only warns when the interrupt does not come.
 */
static void qcom_fd_hw_reset(struct qcom_fd_dev *fd)
{
	unsigned long timeout = msecs_to_jiffies(QCOM_FD_HALT_RESET_TIMEOUT_MS);

	writel(1, fd->wrapper + FDW_CGC_DISABLE);

	reinit_completion(&fd->halt_done);
	writel(FDW_IRQ_HALT_DONE, fd->wrapper + FDW_IRQ_MASK);
	writel(1, fd->wrapper + FDW_HW_STOP);
	if (!wait_for_completion_timeout(&fd->halt_done, timeout))
		dev_warn(fd->dev, "halt timed out\n");

	reinit_completion(&fd->reset_done);
	writel(FD_CONTROL_SRST, fd->core + FD_CONTROL);
	writel(FDW_IRQ_RESET_DONE, fd->wrapper + FDW_IRQ_MASK);
	writel(1, fd->wrapper + FDW_SW_RESET);
	if (!wait_for_completion_timeout(&fd->reset_done, timeout))
		dev_warn(fd->dev, "reset timed out\n");

	writel(0, fd->wrapper + FDW_CGC_DISABLE);
}

/*
 * One job, in the order the stock camera writes it: the kernel's part
 * (cam_fd_hw_util_processcmd_prestart()), then the HAL's register list, then
 * the start bit. The HAL list is CONDT, START_X, START_Y, DHINT, IMAGE_SIZE,
 * LINE_BYTES, SIZE_X, SIZE_Y; with no search angle set its CONDT direction
 * field is "all" (0x20).
 */
static void qcom_fd_hw_run(struct qcom_fd_dev *fd, struct qcom_fd_ctx *ctx,
			   dma_addr_t image)
{
	const struct qcom_fd_size *size = ctx->size;

	writel(FDW_IRQ_FRAME_DONE, fd->wrapper + FDW_IRQ_MASK);

	writel(FD_CONTROL_SRST, fd->core + FD_CONTROL);
	writel(0, fd->core + FD_CONTROL);
	writel(image, fd->core + FD_IMAGE_ADDR);
	writel(fd->result_dma, fd->core + FD_RESULT_ADDR);
	writel(1, fd->core + FD_RO_MODE);
	writel(fd->work_dma, fd->core + FD_WORK_ADDR);

	writel(FD_CONDT_DIR_ALL | FD_CONDT_MIN_20, fd->core + FD_CONDT);
	writel(0, fd->core + FD_START_X);
	writel(0, fd->core + FD_START_Y);
	writel(min(READ_ONCE(threshold), 9U), fd->core + FD_DHINT);
	writel(size->mode, fd->core + FD_IMAGE_SIZE);
	writel(ctx->pix.bytesperline, fd->core + FD_LINE_BYTES);
	writel(size->width, fd->core + FD_SIZE_X);
	writel(size->height, fd->core + FD_SIZE_Y);

	writel(FD_CONTROL_RUN, fd->core + FD_CONTROL);
}

static void qcom_fd_hw_read_results(struct qcom_fd_dev *fd, __le32 *out)
{
	u32 n = readl(fd->core + FD_RESULT_CNT) & FD_RESULT_CNT_MASK;
	unsigned int i;

	if (n > QCOM_FD_MAX_FACES) {
		dev_warn_ratelimited(fd->dev, "face count %u, using %u\n", n,
				     QCOM_FD_MAX_FACES);
		n = QCOM_FD_MAX_FACES;
	}

	memset(out, 0, QCOM_FD_META_SIZE);
	out[0] = cpu_to_le32(n);
	for (i = 0; i < 4 * n; i++)
		out[4 + i] = cpu_to_le32(readl(fd->core + FD_RESULT(i)));
}

/* ---- jobs ---- */

/*
 * Claim the running job. From the timeout path the job is only claimed once
 * its deadline has passed, so a late timeout for an earlier job can never
 * fail the next one.
 */
static struct qcom_fd_ctx *qcom_fd_take_job(struct qcom_fd_dev *fd,
					    bool timeout)
{
	struct qcom_fd_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&fd->lock, flags);
	ctx = fd->curr;
	if (ctx && (!timeout || time_after_eq(jiffies, fd->deadline)))
		fd->curr = NULL;
	else
		ctx = NULL;
	spin_unlock_irqrestore(&fd->lock, flags);

	return ctx;
}

static void qcom_fd_finish_job(struct qcom_fd_dev *fd, struct qcom_fd_ctx *ctx,
			       enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src, *dst;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (state == VB2_BUF_STATE_DONE) {
		qcom_fd_hw_read_results(fd, vb2_plane_vaddr(&dst->vb2_buf, 0));
		vb2_set_plane_payload(&dst->vb2_buf, 0, QCOM_FD_META_SIZE);
	}

	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(fd->m2m_dev, ctx->fh.m2m_ctx);
}

static void qcom_fd_device_run(void *priv)
{
	struct qcom_fd_ctx *ctx = priv;
	struct qcom_fd_dev *fd = ctx->fd;
	struct vb2_v4l2_buffer *src, *dst;
	unsigned long flags;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence;
	dst->sequence = ctx->sequence++;

	spin_lock_irqsave(&fd->lock, flags);
	fd->curr = ctx;
	fd->deadline = jiffies + msecs_to_jiffies(QCOM_FD_TIMEOUT_MS);
	spin_unlock_irqrestore(&fd->lock, flags);

	schedule_delayed_work(&fd->timeout_work,
			      msecs_to_jiffies(QCOM_FD_TIMEOUT_MS));

	qcom_fd_hw_run(fd, ctx, vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0));
}

/* Only requested while the block is powered: see the runtime PM callbacks. */
static irqreturn_t qcom_fd_irq(int irq, void *data)
{
	struct qcom_fd_dev *fd = data;
	struct qcom_fd_ctx *ctx;
	u32 st;

	st = readl(fd->wrapper + FDW_IRQ_STATUS);
	if (!st)
		return IRQ_NONE;
	writel(st, fd->wrapper + FDW_IRQ_CLEAR);

	if (st & FDW_IRQ_HALT_DONE)
		complete(&fd->halt_done);
	if (st & FDW_IRQ_RESET_DONE)
		complete(&fd->reset_done);
	if (st & FDW_IRQ_FRAME_DONE) {
		ctx = qcom_fd_take_job(fd, false);
		if (ctx) {
			cancel_delayed_work(&fd->timeout_work);
			qcom_fd_finish_job(fd, ctx, VB2_BUF_STATE_DONE);
		}
	}

	return IRQ_HANDLED;
}

static void qcom_fd_timeout_work(struct work_struct *work)
{
	struct qcom_fd_dev *fd = container_of(work, struct qcom_fd_dev,
					      timeout_work.work);
	struct qcom_fd_ctx *ctx;

	ctx = qcom_fd_take_job(fd, true);
	if (!ctx)
		return;

	dev_err(fd->dev, "job timed out, irq status 0x%08x\n",
		readl(fd->wrapper + FDW_IRQ_STATUS));
	qcom_fd_hw_reset(fd);
	qcom_fd_finish_job(fd, ctx, VB2_BUF_STATE_ERROR);
}

/* ---- V4L2 ---- */

static const struct qcom_fd_size *qcom_fd_find_size(u32 width, u32 height)
{
	unsigned int i;

	/* the smallest size that holds the frame, else the largest */
	for (i = 0; i < ARRAY_SIZE(qcom_fd_sizes) - 1; i++)
		if (width <= qcom_fd_sizes[i].width &&
		    height <= qcom_fd_sizes[i].height)
			break;

	return &qcom_fd_sizes[i];
}

static void qcom_fd_prepare_format(struct v4l2_pix_format *pix)
{
	const struct qcom_fd_size *size = qcom_fd_find_size(pix->width,
							    pix->height);
	u32 bpl;

	if (pix->pixelformat != V4L2_PIX_FMT_NV12)
		pix->pixelformat = V4L2_PIX_FMT_GREY;
	pix->width = size->width;
	pix->height = size->height;
	bpl = clamp_t(u32, pix->bytesperline, size->width,
		      QCOM_FD_MAX_LINE_BYTES);
	pix->bytesperline = ALIGN(bpl, QCOM_FD_LINE_ALIGN);
	pix->sizeimage = pix->bytesperline * pix->height;
	/* the core reads the luma plane only */
	if (pix->pixelformat == V4L2_PIX_FMT_NV12)
		pix->sizeimage += pix->sizeimage / 2;
	pix->field = V4L2_FIELD_NONE;
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT)
		pix->colorspace = V4L2_COLORSPACE_SRGB;
}

static int qcom_fd_querycap(struct file *file, void *priv,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, KBUILD_MODNAME, sizeof(cap->driver));
	strscpy(cap->card, QCOM_FD_NAME, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 QCOM_FD_NAME);

	return 0;
}

static int qcom_fd_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index >= ARRAY_SIZE(qcom_fd_sizes))
		return -EINVAL;

	if (fsize->pixel_format != V4L2_PIX_FMT_GREY &&
	    fsize->pixel_format != V4L2_PIX_FMT_NV12)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = qcom_fd_sizes[fsize->index].width;
	fsize->discrete.height = qcom_fd_sizes[fsize->index].height;

	return 0;
}

static int qcom_fd_enum_fmt_vid_out(struct file *file, void *priv,
				    struct v4l2_fmtdesc *f)
{
	static const u32 formats[] = { V4L2_PIX_FMT_GREY, V4L2_PIX_FMT_NV12 };

	if (f->index >= ARRAY_SIZE(formats))
		return -EINVAL;

	f->pixelformat = formats[f->index];

	return 0;
}

static int qcom_fd_g_fmt_vid_out(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	f->fmt.pix = qcom_fd_file2ctx(file)->pix;

	return 0;
}

static int qcom_fd_try_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	qcom_fd_prepare_format(&f->fmt.pix);

	return 0;
}

static int qcom_fd_s_fmt_vid_out(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	struct qcom_fd_ctx *ctx = qcom_fd_file2ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;

	qcom_fd_prepare_format(&f->fmt.pix);
	ctx->pix = f->fmt.pix;
	ctx->size = qcom_fd_find_size(ctx->pix.width, ctx->pix.height);

	return 0;
}

static int qcom_fd_enum_fmt_meta_cap(struct file *file, void *priv,
				     struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = QCOM_FD_META_FMT;
	strscpy(f->description, "Qualcomm FD results", sizeof(f->description));

	return 0;
}

/* The only capture format; G, S and TRY_FMT all return it. */
static int qcom_fd_fmt_meta_cap(struct file *file, void *priv,
				struct v4l2_format *f)
{
	memset(&f->fmt.meta, 0, sizeof(f->fmt.meta));
	f->fmt.meta.dataformat = QCOM_FD_META_FMT;
	f->fmt.meta.buffersize = QCOM_FD_META_SIZE;

	return 0;
}

static const struct v4l2_ioctl_ops qcom_fd_ioctl_ops = {
	.vidioc_querycap		= qcom_fd_querycap,
	.vidioc_enum_framesizes		= qcom_fd_enum_framesizes,

	.vidioc_enum_fmt_vid_out	= qcom_fd_enum_fmt_vid_out,
	.vidioc_g_fmt_vid_out		= qcom_fd_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out		= qcom_fd_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out		= qcom_fd_s_fmt_vid_out,

	.vidioc_enum_fmt_meta_cap	= qcom_fd_enum_fmt_meta_cap,
	.vidioc_g_fmt_meta_cap		= qcom_fd_fmt_meta_cap,
	.vidioc_try_fmt_meta_cap	= qcom_fd_fmt_meta_cap,
	.vidioc_s_fmt_meta_cap		= qcom_fd_fmt_meta_cap,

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

static unsigned int qcom_fd_buf_size(struct vb2_queue *vq)
{
	struct qcom_fd_ctx *ctx = vb2_get_drv_priv(vq);

	return V4L2_TYPE_IS_OUTPUT(vq->type) ? ctx->pix.sizeimage :
					       QCOM_FD_META_SIZE;
}

static int qcom_fd_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	unsigned int size = qcom_fd_buf_size(vq);

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;

	sizes[0] = size;
	*nplanes = 1;

	return 0;
}

static int qcom_fd_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;

	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int qcom_fd_buf_prepare(struct vb2_buffer *vb)
{
	if (vb2_plane_size(vb, 0) < qcom_fd_buf_size(vb->vb2_queue))
		return -EINVAL;

	/* results are written by the CPU, from the interrupt handler */
	if (!V4L2_TYPE_IS_OUTPUT(vb->type) && !vb2_plane_vaddr(vb, 0))
		return -EINVAL;

	return 0;
}

static void qcom_fd_buf_queue(struct vb2_buffer *vb)
{
	struct qcom_fd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void qcom_fd_return_buffers(struct vb2_queue *vq,
				   enum vb2_buffer_state state)
{
	struct qcom_fd_ctx *ctx = vb2_get_drv_priv(vq);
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

static int qcom_fd_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct qcom_fd_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ctx->sequence = 0;

	ret = pm_runtime_resume_and_get(ctx->fd->dev);
	if (ret < 0) {
		qcom_fd_return_buffers(vq, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	return 0;
}

static void qcom_fd_stop_streaming(struct vb2_queue *vq)
{
	struct qcom_fd_ctx *ctx = vb2_get_drv_priv(vq);

	qcom_fd_return_buffers(vq, VB2_BUF_STATE_ERROR);
	pm_runtime_put_autosuspend(ctx->fd->dev);
}

static const struct vb2_ops qcom_fd_qops = {
	.queue_setup		= qcom_fd_queue_setup,
	.buf_out_validate	= qcom_fd_buf_out_validate,
	.buf_prepare		= qcom_fd_buf_prepare,
	.buf_queue		= qcom_fd_buf_queue,
	.start_streaming	= qcom_fd_start_streaming,
	.stop_streaming		= qcom_fd_stop_streaming,
};

static int qcom_fd_init_vq(struct qcom_fd_ctx *ctx, struct vb2_queue *vq,
			   enum v4l2_buf_type type)
{
	vq->type = type;
	vq->io_modes = VB2_MMAP | VB2_DMABUF;
	vq->drv_priv = ctx;
	vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	vq->min_queued_buffers = 1;
	vq->ops = &qcom_fd_qops;
	vq->mem_ops = &vb2_dma_contig_memops;
	vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	vq->lock = &ctx->fd->dev_mutex;
	vq->dev = ctx->fd->dev;

	return vb2_queue_init(vq);
}

static int qcom_fd_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct qcom_fd_ctx *ctx = priv;
	int ret;

	ret = qcom_fd_init_vq(ctx, src_vq, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	if (ret)
		return ret;

	return qcom_fd_init_vq(ctx, dst_vq, V4L2_BUF_TYPE_META_CAPTURE);
}

static int qcom_fd_open(struct file *file)
{
	struct qcom_fd_dev *fd = video_drvdata(file);
	struct qcom_fd_ctx *ctx;
	int ret;

	if (mutex_lock_interruptible(&fd->dev_mutex))
		return -ERESTARTSYS;

	ctx = kzalloc_obj(*ctx);
	if (!ctx) {
		ret = -ENOMEM;
		goto out_unlock;
	}

	ctx->fd = fd;
	v4l2_fh_init(&ctx->fh, video_devdata(file));

	ctx->pix.width = 640;
	ctx->pix.height = 480;
	qcom_fd_prepare_format(&ctx->pix);
	ctx->size = qcom_fd_find_size(ctx->pix.width, ctx->pix.height);

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(fd->m2m_dev, ctx,
					    qcom_fd_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		goto out_unlock;
	}

	v4l2_fh_add(&ctx->fh, file);
	ret = 0;

out_unlock:
	mutex_unlock(&fd->dev_mutex);

	return ret;
}

static int qcom_fd_release(struct file *file)
{
	struct qcom_fd_dev *fd = video_drvdata(file);
	struct qcom_fd_ctx *ctx = qcom_fd_file2ctx(file);

	mutex_lock(&fd->dev_mutex);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	kfree(ctx);

	mutex_unlock(&fd->dev_mutex);

	return 0;
}

static const struct v4l2_file_operations qcom_fd_fops = {
	.owner		= THIS_MODULE,
	.open		= qcom_fd_open,
	.release	= qcom_fd_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* Called when the last file handle is closed after the device is removed. */
static void qcom_fd_vfd_release(struct video_device *vfd)
{
	struct qcom_fd_dev *fd = container_of(vfd, struct qcom_fd_dev, vfd);

	v4l2_m2m_release(fd->m2m_dev);
	v4l2_device_unregister(&fd->v4l2_dev);
	mutex_destroy(&fd->dev_mutex);
	kfree(fd);
}

static const struct video_device qcom_fd_video_device = {
	.name		= QCOM_FD_NAME,
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &qcom_fd_fops,
	.ioctl_ops	= &qcom_fd_ioctl_ops,
	.minor		= -1,
	.release	= qcom_fd_vfd_release,
	.device_caps	= V4L2_CAP_VIDEO_OUTPUT | V4L2_CAP_META_CAPTURE |
			  V4L2_CAP_STREAMING,
};

static const struct v4l2_m2m_ops qcom_fd_m2m_ops = {
	.device_run	= qcom_fd_device_run,
};

/* ---- power ---- */

/*
 * The TITAN top GDSC and the CX level are device-link suppliers, so they are
 * on before this runs and the registers are only touched with the block
 * powered and clocked. The interrupt is enabled only in between as well.
 */
static int qcom_fd_runtime_resume(struct device *dev)
{
	struct qcom_fd_dev *fd = dev_get_drvdata(dev);
	int ret;

	ret = dev_pm_opp_set_rate(dev, QCOM_FD_CORE_HZ);
	if (ret)
		return ret;

	ret = icc_bulk_enable(ARRAY_SIZE(fd->icc), fd->icc);
	if (ret)
		goto err_opp;

	ret = clk_bulk_prepare_enable(fd->num_clks, fd->clks);
	if (ret)
		goto err_icc;

	enable_irq(fd->irq);
	qcom_fd_hw_reset(fd);
	writel(QCOM_FD_QOS_PRIORITY, fd->wrapper + FDW_VBIF_REQ_PRIORITY);
	writel(QCOM_FD_QOS_PRIORITY, fd->wrapper + FDW_VBIF_PRIORITY_LEVEL);

	return 0;

err_icc:
	icc_bulk_disable(ARRAY_SIZE(fd->icc), fd->icc);
err_opp:
	dev_pm_opp_set_rate(dev, 0);
	return ret;
}

static int qcom_fd_runtime_suspend(struct device *dev)
{
	struct qcom_fd_dev *fd = dev_get_drvdata(dev);

	writel(0, fd->wrapper + FDW_IRQ_MASK);
	disable_irq(fd->irq);
	clk_bulk_disable_unprepare(fd->num_clks, fd->clks);
	icc_bulk_disable(ARRAY_SIZE(fd->icc), fd->icc);
	dev_pm_opp_set_rate(dev, 0);

	return 0;
}

static int qcom_fd_suspend(struct device *dev)
{
	struct qcom_fd_dev *fd = dev_get_drvdata(dev);

	v4l2_m2m_suspend(fd->m2m_dev);
	cancel_delayed_work_sync(&fd->timeout_work);

	return pm_runtime_force_suspend(dev);
}

static int qcom_fd_resume(struct device *dev)
{
	struct qcom_fd_dev *fd = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	v4l2_m2m_resume(fd->m2m_dev);

	return 0;
}

/* ---- probe ---- */

static int qcom_fd_init_resources(struct platform_device *pdev,
				  struct qcom_fd_dev *fd)
{
	static const char * const top_name[] = { "top" };
	static const char * const cx_name[] = { "cx" };
	static const struct dev_pm_domain_attach_data top_data = {
		.pd_names = top_name,
		.num_pd_names = 1,
	};
	static const struct dev_pm_domain_attach_data cx_data = {
		.pd_names = cx_name,
		.num_pd_names = 1,
		.pd_flags = PD_FLAG_REQUIRED_OPP,
	};
	struct device *dev = &pdev->dev;
	int ret;

	fd->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(fd->core))
		return PTR_ERR(fd->core);

	fd->wrapper = devm_platform_ioremap_resource_byname(pdev, "wrapper");
	if (IS_ERR(fd->wrapper))
		return PTR_ERR(fd->wrapper);

	fd->irq = platform_get_irq(pdev, 0);
	if (fd->irq < 0)
		return fd->irq;

	fd->num_clks = devm_clk_bulk_get_all(dev, &fd->clks);
	if (fd->num_clks < 0)
		return dev_err_probe(dev, fd->num_clks, "failed to get clocks\n");

	fd->icc[0].name = "ahb";
	fd->icc[0].avg_bw = QCOM_FD_AHB_AVG_KBPS;
	fd->icc[0].peak_bw = QCOM_FD_AHB_PEAK_KBPS;
	fd->icc[1].name = "memory";
	fd->icc[1].avg_bw = QCOM_FD_MEM_KBPS;
	fd->icc[1].peak_bw = QCOM_FD_MEM_KBPS;
	ret = devm_of_icc_bulk_get(dev, ARRAY_SIZE(fd->icc), fd->icc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get interconnects\n");

	/* the votes are stored now and applied while the block is on */
	ret = icc_bulk_set_bw(ARRAY_SIZE(fd->icc), fd->icc);
	if (ret)
		return ret;
	icc_bulk_disable(ARRAY_SIZE(fd->icc), fd->icc);

	ret = devm_pm_domain_attach_list(dev, &top_data, &fd->pd_top);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to attach the top GDSC\n");

	ret = devm_pm_domain_attach_list(dev, &cx_data, &fd->pd_cx);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to attach CX\n");

	ret = devm_pm_opp_set_clkname(dev, "core");
	if (ret)
		return ret;

	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the OPP table\n");

	/* the address registers are 32 bits wide */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	fd->work = dmam_alloc_coherent(dev, QCOM_FD_WORK_SIZE, &fd->work_dma,
				       GFP_KERNEL);
	if (!fd->work)
		return -ENOMEM;

	fd->result = dmam_alloc_coherent(dev, QCOM_FD_RESULT_BUF_SIZE,
					 &fd->result_dma, GFP_KERNEL);
	if (!fd->result)
		return -ENOMEM;

	return 0;
}

static int qcom_fd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_fd_dev *fd;
	struct video_device *vfd;
	u32 core, wrapper;
	int ret;

	/* freed by the video device release, after the last file handle */
	fd = kzalloc_obj(*fd);
	if (!fd)
		return -ENOMEM;

	fd->dev = dev;
	mutex_init(&fd->dev_mutex);
	spin_lock_init(&fd->lock);
	init_completion(&fd->halt_done);
	init_completion(&fd->reset_done);
	INIT_DELAYED_WORK(&fd->timeout_work, qcom_fd_timeout_work);
	platform_set_drvdata(pdev, fd);

	ret = qcom_fd_init_resources(pdev, fd);
	if (ret)
		goto err_free;

	/* enabled by the runtime resume: the halt and reset wait for it */
	ret = request_irq(fd->irq, qcom_fd_irq, IRQF_NO_AUTOEN, dev_name(dev),
			  fd);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto err_free;
	}

	pm_runtime_set_autosuspend_delay(dev, QCOM_FD_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto err_pm;
	core = readl(fd->core + FD_VERSION);
	wrapper = readl(fd->wrapper + FDW_VERSION);
	pm_runtime_put_autosuspend(dev);

	if (!core || core == ~0U) {
		ret = dev_err_probe(dev, -ENODEV, "no face detector (version 0x%08x)\n",
				    core);
		goto err_pm;
	}
	/* the field layout of cam_fd_hw_util_get_hw_caps() */
	dev_info(dev, "face detector core %lu.%lu.%lu (0x%08x), wrapper %lu.%lu.%lu (0x%08x)\n",
		 FIELD_GET(GENMASK(11, 8), core), FIELD_GET(GENMASK(7, 4), core),
		 FIELD_GET(GENMASK(3, 0), core), core,
		 FIELD_GET(GENMASK(31, 28), wrapper),
		 FIELD_GET(GENMASK(27, 16), wrapper),
		 FIELD_GET(GENMASK(15, 0), wrapper), wrapper);

	ret = v4l2_device_register(dev, &fd->v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register V4L2 device\n");
		goto err_pm;
	}

	fd->m2m_dev = v4l2_m2m_init(&qcom_fd_m2m_ops);
	if (IS_ERR(fd->m2m_dev)) {
		ret = PTR_ERR(fd->m2m_dev);
		dev_err(dev, "failed to initialize V4L2 M2M device\n");
		goto err_v4l2;
	}

	fd->vfd = qcom_fd_video_device;
	vfd = &fd->vfd;
	vfd->lock = &fd->dev_mutex;
	vfd->v4l2_dev = &fd->v4l2_dev;
	video_set_drvdata(vfd, fd);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(dev, "failed to register video device\n");
		goto err_m2m;
	}

	dev_info(dev, "registered as /dev/video%d\n", vfd->num);

	return 0;

err_m2m:
	v4l2_m2m_release(fd->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&fd->v4l2_dev);
err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_force_suspend(dev);
	free_irq(fd->irq, fd);
err_free:
	mutex_destroy(&fd->dev_mutex);
	kfree(fd);

	return ret;
}

static void qcom_fd_remove(struct platform_device *pdev)
{
	struct qcom_fd_dev *fd = platform_get_drvdata(pdev);

	/* Let the running job finish and start no new one. */
	v4l2_m2m_suspend(fd->m2m_dev);
	cancel_delayed_work_sync(&fd->timeout_work);

	/* Power down even while a file handle still streams. */
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_force_suspend(&pdev->dev);
	free_irq(fd->irq, fd);

	/* Open file handles keep fd until they are closed. */
	video_unregister_device(&fd->vfd);
}

static const struct of_device_id qcom_fd_dt_match[] = {
	{ .compatible = "qcom,sm7150-fd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, qcom_fd_dt_match);

static const struct dev_pm_ops qcom_fd_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(qcom_fd_suspend, qcom_fd_resume)
	RUNTIME_PM_OPS(qcom_fd_runtime_suspend, qcom_fd_runtime_resume, NULL)
};

static struct platform_driver qcom_fd_driver = {
	.probe		= qcom_fd_probe,
	.remove		= qcom_fd_remove,
	.driver		= {
		.name		= QCOM_FD_NAME,
		.of_match_table	= qcom_fd_dt_match,
		.pm		= pm_ptr(&qcom_fd_pm_ops),
	},
};
module_platform_driver(qcom_fd_driver);

MODULE_DESCRIPTION("Qualcomm camera face detector V4L2 mem2mem driver");
MODULE_LICENSE("GPL");
