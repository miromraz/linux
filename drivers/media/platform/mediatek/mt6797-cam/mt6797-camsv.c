// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 camera SV (CAMSV): raw capture from the sensor interface.
 *
 * A CAMSV block takes one sensor interface mux output through its timing
 * generator (TG) and writes the frames to memory through its IMGO DMA and
 * the M4U. Frame buffer control runs in queue mode: each buffer's address
 * goes into ENQ_ADDR and RCNT_INC hands it to the DMA, which fills the
 * buffers in that order and drops a frame when it holds none.
 *
 * Register names follow the vendor kernel's camera_isp.c; the values and
 * the order they are written in follow the vendor camera library.
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/iommu.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>

#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#define CAMSV_MODULE_EN			0x010
#define CAMSV_MODULE_EN_TG		BIT(0)
#define CAMSV_MODULE_EN_PAK_EN		BIT(2)
#define CAMSV_MODULE_EN_PAK_SEL		BIT(3)
#define CAMSV_MODULE_EN_IMGO		BIT(4)
#define CAMSV_MODULE_EN_DB		BIT(30)
#define CAMSV_FMT_SEL			0x014
#define CAMSV_FMT_SEL_RAW10		1
#define CAMSV_INT_EN			0x018
#define CAMSV_INT_STATUS		0x01c
#define CAMSV_INT_TG_ERR		BIT(4)
#define CAMSV_INT_TG_GBERR		BIT(5)
#define CAMSV_INT_HW_PASS1_DON		BIT(10)
#define CAMSV_INT_IMGO_ERR		BIT(16)
#define CAMSV_INT_IMGO_OVERRUN		BIT(17)
#define CAMSV_INT_ERRORS		(CAMSV_INT_TG_ERR | CAMSV_INT_TG_GBERR | \
					 CAMSV_INT_IMGO_ERR | \
					 CAMSV_INT_IMGO_OVERRUN)
#define CAMSV_SW_CTL			0x020
#define CAMSV_SW_CTL_RST_TRIG		BIT(0)
#define CAMSV_SW_CTL_RST_ST		BIT(1)
#define CAMSV_SW_CTL_SW_RST		BIT(2)
#define CAMSV_IMGO_FBC			0x02c
#define CAMSV_IMGO_FBC_RCNT_INC		BIT(0)
#define CAMSV_CLK_EN			0x030
#define CAMSV_CLK_EN_VAL		(BIT(0) | BIT(2) | BIT(15))
#define CAMSV_PAK			0x04c
#define CAMSV_PAK_MASK			GENMASK(5, 0)
#define CAMSV_FBC_IMGO_CTL1		0x110
#define CAMSV_FBC_IMGO_CTL1_EN		BIT(15)
#define CAMSV_FBC_IMGO_CTL1_MODE_QUEUE	BIT(16)
#define CAMSV_FBC_IMGO_CTL1_DMA_RING_EN	BIT(22)
#define CAMSV_FBC_IMGO_CTL2		0x114
#define CAMSV_FBC_IMGO_CTL2_WCNT	GENMASK(21, 16)
#define CAMSV_FBC_IMGO_ENQ_ADDR		0x118
#define CAMSV_SPECIAL_FUN_EN		0x218
#define CAMSV_SPECIAL_FUN_VAL		0x61000000
#define CAMSV_IMGO_BASE_ADDR		0x220
#define CAMSV_IMGO_OFST_ADDR		0x228
#define CAMSV_IMGO_XSIZE		0x230
#define CAMSV_IMGO_YSIZE		0x234
#define CAMSV_IMGO_STRIDE		0x238
#define CAMSV_IMGO_STRIDE_BUS_SIZE	GENMASK(18, 16)
#define CAMSV_IMGO_STRIDE_BUS_SIZE_EN	BIT(24)
#define CAMSV_IMGO_CROP			0x248
#define CAMSV_IMGO_ERR_STAT		0x444
#define CAMSV_DMA_RSV1			0x470
#define CAMSV_DMA_RSV6			0x484
#define CAMSV_TG_SEN_MODE		0x500
#define CAMSV_TG_SEN_MODE_CMOS_EN	BIT(0)
/* Two-pixel modes and sub-sampled VSYNC/SOF: all off. */
#define CAMSV_TG_SEN_MODE_CLR		(BIT(1) | BIT(13) | BIT(17) | BIT(18))
#define CAMSV_TG_VF_CON			0x504
#define CAMSV_TG_VF_CON_EN		BIT(0)
#define CAMSV_TG_VF_CON_SINGLE		BIT(1)
#define CAMSV_TG_SEN_GRAB_PXL		0x508
#define CAMSV_TG_SEN_GRAB_LIN		0x50c
#define CAMSV_TG_SUB_PERIOD		0x574
#define CAMSV_DMA_FRAME_HEADER_EN	0xc00

/* Buffers the DMA holds at once (stock camera library: up to 0x7f). */
#define CAMSV_HW_BUFS			4
/* A bad line length raises one error per line: stop well before a flood. */
#define CAMSV_MAX_IMGO_ERRORS		8
/* Longer than a frame at the sensor's default rate. */
#define CAMSV_STOP_MS			40

#define CAMSV_MAX_WIDTH			2592
#define CAMSV_MAX_HEIGHT		1944

#define CAMSV_PAD_SINK			0
#define CAMSV_PAD_SOURCE		1
#define CAMSV_NUM_PADS			2

/*
 * How the packer writes 10-bit data. Only the first is known to work; the
 * others are there to find out on hardware which, if any, writes one pixel
 * per 16-bit word, and where in the word.
 */
struct camsv_pak_mode {
	u32 module_en;
	u32 pak;
	u32 stride;
	bool unpacked;
};

static const struct camsv_pak_mode camsv_pak_modes[] = {
	/* MediaTek packing, 4 pixels in 5 bytes (vendor library, RAW10). */
	{
		.module_en = CAMSV_MODULE_EN_PAK_EN,
		.pak = 1,
		.stride = CAMSV_IMGO_STRIDE_BUS_SIZE_EN |
			  FIELD_PREP_CONST(CAMSV_IMGO_STRIDE_BUS_SIZE, 1),
	},
	/* Packer bypassed, as the vendor library does for RAW14 and YUV. */
	{
		.module_en = CAMSV_MODULE_EN_PAK_SEL,
		.pak = 0,
		.stride = CAMSV_IMGO_STRIDE_BUS_SIZE_EN |
			  FIELD_PREP_CONST(CAMSV_IMGO_STRIDE_BUS_SIZE, 1),
		.unpacked = true,
	},
	/* Packer mode 5, as an MT6797 driver for another phone writes it. */
	{
		.module_en = CAMSV_MODULE_EN_PAK_EN,
		.pak = 5,
		.stride = BIT(23) | FIELD_PREP_CONST(CAMSV_IMGO_STRIDE_BUS_SIZE, 3),
		.unpacked = true,
	},
};

static unsigned int pak_mode;
module_param(pak_mode, uint, 0444);
MODULE_PARM_DESC(pak_mode,
		 "TEST ONLY: 0 MediaTek packed RAW10 (default), 1 packer bypassed, 2 packer mode 5; 1 and 2 report 16-bit Bayer");

struct camsv_format {
	u32 code;
	u32 fourcc;
};

/* The sensor's mirror changes the Bayer order; the hardware does not mind. */
static const struct camsv_format camsv_formats_packed[] = {
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_MTISP_SGRBG10 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_MTISP_SRGGB10 },
};

static const struct camsv_format camsv_formats_unpacked[] = {
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_SGRBG16 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_SRGGB16 },
};

#define CAMSV_NUM_FORMATS		ARRAY_SIZE(camsv_formats_packed)

static const char * const camsv_clk_names[] = { "camsys", "camsv" };

struct camsv_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct mt6797_camsv {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data clks[ARRAY_SIZE(camsv_clk_names)];
	int irq;
	const struct camsv_pak_mode *pak;
	const struct camsv_format *formats;

	struct v4l2_subdev sd;
	struct media_pad pads[CAMSV_NUM_PADS];

	struct video_device *vdev;
	struct media_pad vdev_pad;
	struct media_pipeline pipe;
	struct vb2_queue queue;
	/* The video node and its queue. */
	struct mutex lock;
	struct v4l2_pix_format fmt;

	/* The state below, shared with the interrupt handler. */
	spinlock_t buf_lock;
	struct list_head pending;	/* queued, not yet given to the DMA */
	struct list_head hw;		/* given to the DMA, oldest first */
	unsigned int hw_count;
	u32 wcnt;
	u32 sequence;
	u32 dropped;
	unsigned int imgo_errors;
	bool errors_on;
};

static inline struct mt6797_camsv *sd_to_camsv(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mt6797_camsv, sd);
}

static void camsv_update(struct mt6797_camsv *cam, u32 reg, u32 mask, u32 val)
{
	writel((readl(cam->base + reg) & ~mask) | val, cam->base + reg);
}

static u32 camsv_bytesperline(struct mt6797_camsv *cam, u32 width)
{
	return cam->pak->unpacked ? width * 2 : width * 10 / 8;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static int camsv_reset(struct mt6797_camsv *cam)
{
	u32 val;
	int ret;

	writel(CAMSV_SW_CTL_SW_RST, cam->base + CAMSV_SW_CTL);
	writel(0, cam->base + CAMSV_SW_CTL);
	writel(CAMSV_SW_CTL_RST_TRIG, cam->base + CAMSV_SW_CTL);
	ret = readl_poll_timeout(cam->base + CAMSV_SW_CTL, val,
				 val == (CAMSV_SW_CTL_RST_TRIG |
					 CAMSV_SW_CTL_RST_ST),
				 100, 100000);
	writel(0, cam->base + CAMSV_SW_CTL);
	return ret;
}

static dma_addr_t camsv_buf_addr(struct camsv_buffer *buf)
{
	return vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
}

/* Top the DMA's queue up from the pending list. Called with buf_lock held. */
static void camsv_fill(struct mt6797_camsv *cam)
{
	struct camsv_buffer *buf;

	while (cam->hw_count < CAMSV_HW_BUFS) {
		buf = list_first_entry_or_null(&cam->pending,
					       struct camsv_buffer, list);
		if (!buf)
			return;

		list_move_tail(&buf->list, &cam->hw);
		cam->hw_count++;
		writel(lower_32_bits(camsv_buf_addr(buf)),
		       cam->base + CAMSV_FBC_IMGO_ENQ_ADDR);
		camsv_update(cam, CAMSV_IMGO_FBC, 0, CAMSV_IMGO_FBC_RCNT_INC);
	}
}

static void camsv_hw_start(struct mt6797_camsv *cam)
{
	const struct camsv_pak_mode *pak = cam->pak;
	u32 bpl = cam->fmt.bytesperline;
	struct camsv_buffer *first;

	writel(CAMSV_CLK_EN_VAL, cam->base + CAMSV_CLK_EN);
	camsv_update(cam, CAMSV_TG_SEN_MODE, CAMSV_TG_SEN_MODE_CLR, 0);
	writel(0, cam->base + CAMSV_TG_SUB_PERIOD);
	writel(cam->fmt.width << 16, cam->base + CAMSV_TG_SEN_GRAB_PXL);
	writel(cam->fmt.height << 16, cam->base + CAMSV_TG_SEN_GRAB_LIN);
	writel(CAMSV_FMT_SEL_RAW10, cam->base + CAMSV_FMT_SEL);
	camsv_update(cam, CAMSV_PAK, CAMSV_PAK_MASK, pak->pak);
	writel(0, cam->base + CAMSV_DMA_FRAME_HEADER_EN);
	camsv_update(cam, CAMSV_DMA_RSV1, BIT(31), 0);
	writel(0xffffffff, cam->base + CAMSV_DMA_RSV6);
	camsv_update(cam, CAMSV_SPECIAL_FUN_EN, 0, CAMSV_SPECIAL_FUN_VAL);

	writel(0, cam->base + CAMSV_IMGO_OFST_ADDR);
	writel(bpl - 1, cam->base + CAMSV_IMGO_XSIZE);
	writel(cam->fmt.height - 1, cam->base + CAMSV_IMGO_YSIZE);
	writel(bpl | pak->stride, cam->base + CAMSV_IMGO_STRIDE);
	writel(0, cam->base + CAMSV_IMGO_CROP);

	/* Queue mode, no sub-sampling: only an enqueued buffer is written. */
	writel(0, cam->base + CAMSV_FBC_IMGO_CTL1);
	writel(CAMSV_FBC_IMGO_CTL1_MODE_QUEUE, cam->base + CAMSV_FBC_IMGO_CTL1);
	writel(CAMSV_FBC_IMGO_CTL1_MODE_QUEUE | CAMSV_FBC_IMGO_CTL1_EN |
	       CAMSV_FBC_IMGO_CTL1_DMA_RING_EN,
	       cam->base + CAMSV_FBC_IMGO_CTL1);

	spin_lock_irq(&cam->buf_lock);
	cam->wcnt = FIELD_GET(CAMSV_FBC_IMGO_CTL2_WCNT,
			      readl(cam->base + CAMSV_FBC_IMGO_CTL2));
	cam->sequence = 0;
	cam->dropped = 0;
	cam->imgo_errors = 0;
	cam->errors_on = false;
	camsv_fill(cam);
	first = list_first_entry_or_null(&cam->hw, struct camsv_buffer, list);
	if (first)
		writel(lower_32_bits(camsv_buf_addr(first)),
		       cam->base + CAMSV_IMGO_BASE_ADDR);
	spin_unlock_irq(&cam->buf_lock);

	writel(CAMSV_MODULE_EN_TG | pak->module_en | CAMSV_MODULE_EN_IMGO |
	       CAMSV_MODULE_EN_DB, cam->base + CAMSV_MODULE_EN);
	/* Error interrupts wait for the first frame. */
	writel(CAMSV_INT_HW_PASS1_DON, cam->base + CAMSV_INT_EN);
	readl(cam->base + CAMSV_INT_STATUS);
	enable_irq(cam->irq);

	camsv_update(cam, CAMSV_TG_SEN_MODE, 0, CAMSV_TG_SEN_MODE_CMOS_EN);
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_SINGLE,
		     CAMSV_TG_VF_CON_EN);
}

/* Returns with the DMA idle, so buffers can go back to their owner. */
static void camsv_hw_stop(struct mt6797_camsv *cam)
{
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_EN, 0);
	camsv_update(cam, CAMSV_TG_SEN_MODE, CAMSV_TG_SEN_MODE_CMOS_EN, 0);
	msleep(CAMSV_STOP_MS);
	writel(0, cam->base + CAMSV_INT_EN);
	disable_irq(cam->irq);
	writel(0, cam->base + CAMSV_MODULE_EN);
	if (camsv_reset(cam))
		dev_warn(cam->dev, "reset timed out on stop\n");
}

/* Called with buf_lock held. */
static void camsv_frame_done(struct mt6797_camsv *cam)
{
	struct camsv_buffer *buf;
	unsigned int done;
	u64 ts = ktime_get_ns();
	u32 wcnt;

	/* The write count moves once per buffer the DMA filled. */
	wcnt = FIELD_GET(CAMSV_FBC_IMGO_CTL2_WCNT,
			 readl(cam->base + CAMSV_FBC_IMGO_CTL2));
	done = (wcnt - cam->wcnt) &
	       FIELD_MAX(CAMSV_FBC_IMGO_CTL2_WCNT);
	cam->wcnt = wcnt;

	/* No buffer filled: the DMA held none, and dropped the frame. */
	if (!done) {
		cam->sequence++;
		cam->dropped++;
	}

	while (done--) {
		buf = list_first_entry_or_null(&cam->hw, struct camsv_buffer,
					       list);
		if (!buf)
			break;

		list_del(&buf->list);
		cam->hw_count--;
		buf->vb.sequence = cam->sequence++;
		buf->vb.field = V4L2_FIELD_NONE;
		buf->vb.vb2_buf.timestamp = ts;
		vb2_set_plane_payload(&buf->vb.vb2_buf, 0, cam->fmt.sizeimage);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}

	/* Buffers reach the DMA only from here while streaming. */
	camsv_fill(cam);

	if (!cam->errors_on) {
		camsv_update(cam, CAMSV_INT_EN, 0, CAMSV_INT_ERRORS);
		cam->errors_on = true;
	}
}

/* Called with buf_lock held. */
static void camsv_error(struct mt6797_camsv *cam, u32 status)
{
	dev_err_ratelimited(cam->dev, "status %08x, dma error %08x\n", status,
			    readl(cam->base + CAMSV_IMGO_ERR_STAT));

	if (!(status & CAMSV_INT_IMGO_ERR) ||
	    ++cam->imgo_errors < CAMSV_MAX_IMGO_ERRORS)
		return;

	writel(0, cam->base + CAMSV_INT_EN);
	camsv_update(cam, CAMSV_MODULE_EN, CAMSV_MODULE_EN_IMGO, 0);
	camsv_update(cam, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_EN, 0);
	dev_err(cam->dev, "%u DMA errors, capture stopped\n", cam->imgo_errors);
	vb2_queue_error(&cam->queue);
}

static irqreturn_t camsv_irq(int irq, void *data)
{
	struct mt6797_camsv *cam = data;
	u32 status = readl(cam->base + CAMSV_INT_STATUS);

	if (!status)
		return IRQ_NONE;

	spin_lock(&cam->buf_lock);
	if (status & CAMSV_INT_ERRORS)
		camsv_error(cam, status);
	if ((status & CAMSV_INT_HW_PASS1_DON) &&
	    cam->imgo_errors < CAMSV_MAX_IMGO_ERRORS) {
		/* The limit is for errors in one frame, not over a stream. */
		cam->imgo_errors = 0;
		camsv_frame_done(cam);
	}
	spin_unlock(&cam->buf_lock);

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * vb2
 */

static void camsv_return_buffers(struct mt6797_camsv *cam,
				 enum vb2_buffer_state state)
{
	struct camsv_buffer *buf, *tmp;
	LIST_HEAD(buffers);

	spin_lock_irq(&cam->buf_lock);
	list_splice_tail_init(&cam->hw, &buffers);
	list_splice_tail_init(&cam->pending, &buffers);
	cam->hw_count = 0;
	spin_unlock_irq(&cam->buf_lock);

	list_for_each_entry_safe(buf, tmp, &buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int camsv_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			     unsigned int *num_planes, unsigned int sizes[],
			     struct device *alloc_devs[])
{
	struct mt6797_camsv *cam = vb2_get_drv_priv(q);

	if (*num_planes)
		return sizes[0] < cam->fmt.sizeimage ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = cam->fmt.sizeimage;
	return 0;
}

static int camsv_buf_prepare(struct vb2_buffer *vb)
{
	struct mt6797_camsv *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->fmt.sizeimage)
		return -EINVAL;
	/* The DMA address registers are 32 bits wide. */
	if (upper_32_bits(vb2_dma_contig_plane_dma_addr(vb, 0)))
		return -EINVAL;
	return 0;
}

static void camsv_buf_queue(struct vb2_buffer *vb)
{
	struct mt6797_camsv *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct camsv_buffer *buf = container_of(vbuf, struct camsv_buffer, vb);
	unsigned long flags;

	/* The interrupt handler hands it to the DMA. */
	spin_lock_irqsave(&cam->buf_lock, flags);
	list_add_tail(&buf->list, &cam->pending);
	spin_unlock_irqrestore(&cam->buf_lock, flags);
}

static const struct camsv_format *camsv_find_code(struct mt6797_camsv *cam,
						  u32 code)
{
	unsigned int i;

	for (i = 0; i < CAMSV_NUM_FORMATS; i++)
		if (cam->formats[i].code == code)
			return &cam->formats[i];
	return NULL;
}

static const struct camsv_format *camsv_find_fourcc(struct mt6797_camsv *cam,
						    u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < CAMSV_NUM_FORMATS; i++)
		if (cam->formats[i].fourcc == fourcc)
			return &cam->formats[i];
	return NULL;
}

/* The node's format must match the subdev's source pad. */
static int camsv_check_format(struct mt6797_camsv *cam)
{
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	const struct camsv_format *f;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(&cam->sd);
	fmt = v4l2_subdev_state_get_format(state, CAMSV_PAD_SOURCE);
	f = camsv_find_code(cam, fmt->code);
	if (fmt->width != cam->fmt.width || fmt->height != cam->fmt.height ||
	    !f || f->fourcc != cam->fmt.pixelformat)
		ret = -EPIPE;
	v4l2_subdev_unlock_state(state);

	return ret;
}

static int camsv_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct mt6797_camsv *cam = vb2_get_drv_priv(q);
	struct media_pad *remote;
	struct v4l2_subdev *source;
	int ret;

	ret = video_device_pipeline_start(cam->vdev, &cam->pipe);
	if (ret)
		goto err_return;

	ret = camsv_check_format(cam);
	if (ret)
		goto err_pipeline;

	remote = media_pad_remote_pad_unique(&cam->pads[CAMSV_PAD_SINK]);
	if (IS_ERR(remote)) {
		ret = PTR_ERR(remote);
		goto err_pipeline;
	}
	source = media_entity_to_v4l2_subdev(remote->entity);

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret)
		goto err_pipeline;

	ret = v4l2_subdev_enable_streams(source, remote->index, BIT_ULL(0));
	if (ret)
		goto err_pm;

	/* Let the stream settle, so the first frame starts clean. */
	msleep(100);

	ret = camsv_reset(cam);
	if (ret) {
		dev_err(cam->dev, "reset timed out\n");
		goto err_stream;
	}
	camsv_hw_start(cam);

	return 0;

err_stream:
	v4l2_subdev_disable_streams(source, remote->index, BIT_ULL(0));
err_pm:
	pm_runtime_put(cam->dev);
err_pipeline:
	video_device_pipeline_stop(cam->vdev);
err_return:
	camsv_return_buffers(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void camsv_stop_streaming(struct vb2_queue *q)
{
	struct mt6797_camsv *cam = vb2_get_drv_priv(q);
	struct media_pad *remote;

	camsv_hw_stop(cam);

	remote = media_pad_remote_pad_unique(&cam->pads[CAMSV_PAD_SINK]);
	if (!IS_ERR(remote))
		v4l2_subdev_disable_streams(media_entity_to_v4l2_subdev(remote->entity),
					    remote->index, BIT_ULL(0));

	pm_runtime_put(cam->dev);
	video_device_pipeline_stop(cam->vdev);
	camsv_return_buffers(cam, VB2_BUF_STATE_ERROR);

	dev_dbg(cam->dev, "stopped at frame %u, %u dropped, %u DMA errors\n",
		cam->sequence, cam->dropped, cam->imgo_errors);
}

static const struct vb2_ops camsv_vb2_ops = {
	.queue_setup = camsv_queue_setup,
	.buf_prepare = camsv_buf_prepare,
	.buf_queue = camsv_buf_queue,
	.start_streaming = camsv_start_streaming,
	.stop_streaming = camsv_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * Video node
 */

static int camsv_querycap(struct file *file, void *fh,
			  struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mt6797-camsv", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6797 CAMSV", sizeof(cap->card));
	return 0;
}

static int camsv_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct mt6797_camsv *cam = video_drvdata(file);
	const struct camsv_format *fmt;

	if (f->mbus_code) {
		fmt = camsv_find_code(cam, f->mbus_code);
		if (f->index || !fmt)
			return -EINVAL;
		f->pixelformat = fmt->fourcc;
		return 0;
	}

	if (f->index >= CAMSV_NUM_FORMATS)
		return -EINVAL;
	f->pixelformat = cam->formats[f->index].fourcc;
	return 0;
}

static void camsv_fill_fmt(struct mt6797_camsv *cam,
			   struct v4l2_pix_format *fmt)
{
	if (!camsv_find_fourcc(cam, fmt->pixelformat))
		fmt->pixelformat = cam->formats[0].fourcc;
	fmt->width = clamp_t(u32, ALIGN_DOWN(fmt->width, 4), 4,
			     CAMSV_MAX_WIDTH);
	fmt->height = clamp_t(u32, ALIGN_DOWN(fmt->height, 2), 2,
			      CAMSV_MAX_HEIGHT);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	fmt->bytesperline = camsv_bytesperline(cam, fmt->width);
	fmt->sizeimage = fmt->bytesperline * fmt->height;
}

static int camsv_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mt6797_camsv *cam = video_drvdata(file);

	f->fmt.pix = cam->fmt;
	return 0;
}

static int camsv_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	camsv_fill_fmt(video_drvdata(file), &f->fmt.pix);
	return 0;
}

static int camsv_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mt6797_camsv *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;

	camsv_fill_fmt(cam, &f->fmt.pix);
	cam->fmt = f->fmt.pix;
	return 0;
}

static int camsv_enum_framesizes(struct file *file, void *fh,
				 struct v4l2_frmsizeenum *fs)
{
	struct mt6797_camsv *cam = video_drvdata(file);

	if (fs->index || !camsv_find_fourcc(cam, fs->pixel_format))
		return -EINVAL;

	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = 4;
	fs->stepwise.max_width = CAMSV_MAX_WIDTH;
	fs->stepwise.step_width = 4;
	fs->stepwise.min_height = 2;
	fs->stepwise.max_height = CAMSV_MAX_HEIGHT;
	fs->stepwise.step_height = 2;
	return 0;
}

static const struct v4l2_ioctl_ops camsv_ioctl_ops = {
	.vidioc_querycap = camsv_querycap,
	.vidioc_enum_fmt_vid_cap = camsv_enum_fmt,
	.vidioc_g_fmt_vid_cap = camsv_g_fmt,
	.vidioc_try_fmt_vid_cap = camsv_try_fmt,
	.vidioc_s_fmt_vid_cap = camsv_s_fmt,
	.vidioc_enum_framesizes = camsv_enum_framesizes,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations camsv_video_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

/* The node appears once the subdev joins the sensor interface's graph. */
static int camsv_registered(struct v4l2_subdev *sd)
{
	struct mt6797_camsv *cam = sd_to_camsv(sd);
	struct vb2_queue *q = &cam->queue;
	struct video_device *vdev;
	int ret;

	cam->fmt.width = CAMSV_MAX_WIDTH;
	cam->fmt.height = CAMSV_MAX_HEIGHT;
	cam->fmt.pixelformat = cam->formats[0].fourcc;
	camsv_fill_fmt(cam, &cam->fmt);

	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = cam;
	q->buf_struct_size = sizeof(struct camsv_buffer);
	q->ops = &camsv_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC |
			     V4L2_BUF_FLAG_TSTAMP_SRC_EOF;
	q->min_queued_buffers = 2;
	q->lock = &cam->lock;
	q->dev = cam->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto err_queue;
	}

	cam->vdev_pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &cam->vdev_pad);
	if (ret)
		goto err_release;

	snprintf(vdev->name, sizeof(vdev->name), "%s capture", sd->name);
	vdev->fops = &camsv_video_fops;
	vdev->ioctl_ops = &camsv_ioctl_ops;
	vdev->v4l2_dev = sd->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &cam->lock;
	vdev->release = video_device_release;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, cam);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_release;

	ret = media_create_pad_link(&sd->entity, CAMSV_PAD_SOURCE,
				    &vdev->entity, 0,
				    MEDIA_LNK_FL_ENABLED |
				    MEDIA_LNK_FL_IMMUTABLE);
	if (ret) {
		vb2_video_unregister_device(vdev);
		return ret;
	}

	cam->vdev = vdev;
	return 0;

err_release:
	video_device_release(vdev);
err_queue:
	vb2_queue_release(q);
	return ret;
}

static void camsv_unregistered(struct v4l2_subdev *sd)
{
	struct mt6797_camsv *cam = sd_to_camsv(sd);

	vb2_video_unregister_device(cam->vdev);
	cam->vdev = NULL;
}

/* -----------------------------------------------------------------------------
 * Subdev
 */

static const struct v4l2_mbus_framefmt camsv_default_fmt = {
	.width = CAMSV_MAX_WIDTH,
	.height = CAMSV_MAX_HEIGHT,
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_RAW,
};

static int camsv_init_state(struct v4l2_subdev *sd,
			    struct v4l2_subdev_state *state)
{
	*v4l2_subdev_state_get_format(state, CAMSV_PAD_SINK) =
		camsv_default_fmt;
	*v4l2_subdev_state_get_format(state, CAMSV_PAD_SOURCE) =
		camsv_default_fmt;
	return 0;
}

static int camsv_enum_mbus_code(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	struct mt6797_camsv *cam = sd_to_camsv(sd);

	if (code->index >= CAMSV_NUM_FORMATS)
		return -EINVAL;

	code->code = cam->formats[code->index].code;
	return 0;
}

static int camsv_enum_frame_size(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || !camsv_find_code(sd_to_camsv(sd), fse->code))
		return -EINVAL;

	fse->min_width = 4;
	fse->max_width = CAMSV_MAX_WIDTH;
	fse->min_height = 2;
	fse->max_height = CAMSV_MAX_HEIGHT;
	return 0;
}

static int camsv_set_fmt(struct v4l2_subdev *sd,
			 const struct v4l2_subdev_client_info *ci,
			 struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format = &fmt->format;

	/* The source follows the sink. */
	if (fmt->pad == CAMSV_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	if (!camsv_find_code(sd_to_camsv(sd), format->code))
		format->code = camsv_default_fmt.code;
	format->width = clamp_t(u32, ALIGN_DOWN(format->width, 4), 4,
				CAMSV_MAX_WIDTH);
	format->height = clamp_t(u32, ALIGN_DOWN(format->height, 2), 2,
				 CAMSV_MAX_HEIGHT);
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_RAW;
	format->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	format->quantization = V4L2_QUANTIZATION_DEFAULT;
	format->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	*v4l2_subdev_state_get_format(state, CAMSV_PAD_SINK) = *format;
	*v4l2_subdev_state_get_format(state, CAMSV_PAD_SOURCE) = *format;
	return 0;
}

static const struct v4l2_subdev_pad_ops camsv_pad_ops = {
	.enum_mbus_code = camsv_enum_mbus_code,
	.enum_frame_size = camsv_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = camsv_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops camsv_subdev_ops = {
	.pad = &camsv_pad_ops,
};

static const struct v4l2_subdev_internal_ops camsv_internal_ops = {
	.init_state = camsv_init_state,
	.registered = camsv_registered,
	.unregistered = camsv_unregistered,
};

static const struct media_entity_operations camsv_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
};

/* -----------------------------------------------------------------------------
 * Driver
 */

static int camsv_runtime_suspend(struct device *dev)
{
	struct mt6797_camsv *cam = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(cam->clks), cam->clks);
	return 0;
}

static int camsv_runtime_resume(struct device *dev)
{
	struct mt6797_camsv *cam = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(ARRAY_SIZE(cam->clks), cam->clks);
}

/*
 * Nothing stops and restarts a stream across a system sleep, so refuse one
 * while streaming. An idle block is runtime suspended already.
 */
static int camsv_prepare(struct device *dev)
{
	struct mt6797_camsv *cam = dev_get_drvdata(dev);

	if (vb2_is_streaming(&cam->queue)) {
		dev_info(dev, "streaming, refusing to suspend\n");
		return -EBUSY;
	}
	return 0;
}

static const struct dev_pm_ops camsv_pm_ops = {
	RUNTIME_PM_OPS(camsv_runtime_suspend, camsv_runtime_resume, NULL)
	.prepare = pm_sleep_ptr(camsv_prepare),
};

static int camsv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_camsv *cam;
	unsigned int i;
	int ret;

	if (pak_mode >= ARRAY_SIZE(camsv_pak_modes))
		return dev_err_probe(dev, -EINVAL, "no pak_mode %u\n",
				     pak_mode);

	/* Without the M4U, the DMA would write to IOVAs as physical addresses. */
	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the IOMMU\n");

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->dev = dev;
	cam->pak = &camsv_pak_modes[pak_mode];
	cam->formats = cam->pak->unpacked ? camsv_formats_unpacked :
					    camsv_formats_packed;
	spin_lock_init(&cam->buf_lock);
	INIT_LIST_HEAD(&cam->pending);
	INIT_LIST_HEAD(&cam->hw);
	platform_set_drvdata(pdev, cam);

	cam->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cam->base))
		return PTR_ERR(cam->base);

	for (i = 0; i < ARRAY_SIZE(cam->clks); i++)
		cam->clks[i].id = camsv_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cam->clks), cam->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0)
		return cam->irq;
	ret = devm_request_irq(dev, cam->irq, camsv_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), cam);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &cam->lock);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	v4l2_subdev_init(&cam->sd, &camsv_subdev_ops);
	cam->sd.dev = dev;
	cam->sd.owner = THIS_MODULE;
	cam->sd.internal_ops = &camsv_internal_ops;
	cam->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	cam->sd.entity.function = MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER;
	cam->sd.entity.ops = &camsv_entity_ops;
	cam->sd.fwnode = dev_fwnode(dev);
	strscpy(cam->sd.name, dev_name(dev), sizeof(cam->sd.name));
	cam->pads[CAMSV_PAD_SINK].flags = MEDIA_PAD_FL_SINK |
					  MEDIA_PAD_FL_MUST_CONNECT;
	cam->pads[CAMSV_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&cam->sd.entity, CAMSV_NUM_PADS,
				     cam->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(&cam->sd);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev(&cam->sd);
	if (ret)
		goto err_state;

	return 0;

err_state:
	v4l2_subdev_cleanup(&cam->sd);
err_entity:
	media_entity_cleanup(&cam->sd.entity);
	return ret;
}

static void camsv_remove(struct platform_device *pdev)
{
	struct mt6797_camsv *cam = platform_get_drvdata(pdev);

	v4l2_async_unregister_subdev(&cam->sd);
	v4l2_subdev_cleanup(&cam->sd);
	media_entity_cleanup(&cam->sd.entity);
}

static const struct of_device_id camsv_of_match[] = {
	{ .compatible = "mediatek,mt6797-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, camsv_of_match);

static struct platform_driver camsv_driver = {
	.probe = camsv_probe,
	.remove = camsv_remove,
	.driver = {
		.name = "mt6797-camsv",
		.of_match_table = camsv_of_match,
		.pm = pm_ptr(&camsv_pm_ops),
	},
};
module_platform_driver(camsv_driver);

MODULE_DESCRIPTION("MediaTek MT6797 camera SV capture");
MODULE_LICENSE("GPL");
