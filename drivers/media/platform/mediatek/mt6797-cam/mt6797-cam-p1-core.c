// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 ISP pass 1 (CAM_A): raw, resized raw and 3A statistics.
 *
 * CAM_A takes a sensor interface mux output through its timing generator (TG)
 * and writes, through the M4U, the raw frame (IMGO), the frame resized by the
 * RRZ scaler (RRZO), both as packed RAW10, and the AE/AWB statistics (AAO).
 * The flicker statistics (FLKO) come from the shared CAM top block (UNI) next
 * to it. The tuning blocks between the TG and the outputs (OBC, BNR, LSC, RPG,
 * ...) start bypassed and are updated atomically by CQ0 when userspace
 * supplies parameters.
 *
 * Each DMA port's frame buffer control (FBC) runs in queue mode. Unlike
 * CAMSV, CAM has no address queue: the base address registers are double
 * buffered and latched at the start of each frame, so the driver programs
 * the next buffer's address at the start of a frame and counts it in with
 * RCNT_INC. A port with no buffer counted in drops the frame.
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
#include <linux/kref.h>
#include <linux/math64.h>
#include <linux/media/mediatek/mt6797-isp-config.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#include "mt6797-cam-node.h"
#include "mt6797-cam-p1.h"
#include "mt6797-cam-p1-regs.h"

#define CAM_MAX_WIDTH			2592
#define CAM_MAX_HEIGHT			1944
/* Large enough for the smallest AE/AWB window and the flicker windows. */
#define CAM_MIN_WIDTH			(MT6797_ISP_AAO_WIN_X * CAM_AWB_MIN_PITCH_X)
#define CAM_MIN_HEIGHT			240

/* A bad line length raises errors per line: stop well before a flood. */
#define CAM_MAX_ERRORS			8
/* Longer than a frame at the sensor's default rate. */
#define CAM_STOP_MS			40
/* One buffer being written, one programmed for the next frame. */
#define CAM_HW_BUFS			2

/* Offsets in the statistics buffer the AAO, FLKO and LCSO DMA write to. */
#define CAM_AAO_OFFSET		offsetof(struct mt6797_isp_stats_buffer, aao)
#define CAM_FLKO_OFFSET		offsetof(struct mt6797_isp_stats_buffer, flko)
#define CAM_LCSO_OFFSET		offsetof(struct mt6797_isp_stats_buffer, lcs)
static_assert(CAM_AAO_OFFSET == 256 && CAM_FLKO_OFFSET == 93696);
static_assert(CAM_LCSO_OFFSET == 105184);
static_assert(sizeof(struct mt6797_isp_aao_row) == 1020);
static_assert(sizeof(struct mt6797_isp_aao) == 93336);

enum { CAM_NODE_IMGO, CAM_NODE_RRZO, CAM_NODE_STATS, CAM_NUM_NODES };

enum { CAM_IMGO, CAM_RRZO, CAM_AAO, CAM_FLKO, CAM_LCSO, CAM_NUM_PORTS };

struct cam_port {
	bool uni;		/* in the UNI page */
	u32 fbc;		/* FBC_<port>_CTL1; CTL2 follows it */
	u32 dma;		/* <port>_BASE_ADDR */
	u32 rcnt;		/* bit in CAM_FBC_RCNT_INC */
	u32 dma_en;		/* bit in CAM_CTL_DMA_EN or UNI_DMA_EN */
	u32 int2_done;		/* bit in CAM_INT2_STATUS */
	u32 offset;		/* into the buffer */
	u32 con[3];		/* DMA_CON, CON2, CON3 */
};

static const struct cam_port cam_ports[CAM_NUM_PORTS] = {
	[CAM_IMGO] = {
		.fbc = 0x110, .dma = 0x220, .rcnt = BIT(0), .dma_en = BIT(0),
		.int2_done = CAM_INT2_IMGO_DONE,
		.con = { 0x80000100, 0x00400040, 0x00400040 },
	},
	[CAM_RRZO] = {
		.fbc = 0x118, .dma = 0x250, .rcnt = BIT(1), .dma_en = BIT(2),
		.int2_done = CAM_INT2_RRZO_DONE,
		.con = { 0x80000180, 0x00200020, 0x00200020 },
	},
	[CAM_AAO] = {
		.fbc = 0x138, .dma = 0x280, .rcnt = BIT(3), .dma_en = BIT(5),
		.int2_done = CAM_INT2_AAO_DONE, .offset = CAM_AAO_OFFSET,
		.con = { 0x80000040, 0x00200020, 0x00200020 },
	},
	[CAM_FLKO] = {
		.uni = true,
		.fbc = 0x080, .dma = 0x250, .rcnt = BIT(12), .dma_en = BIT(1),
		.int2_done = CAM_INT2_FLKO_DONE, .offset = CAM_FLKO_OFFSET,
		.con = { 0x80000020, 0x00100010, 0x00100010 },
	},
	[CAM_LCSO] = {
		.fbc = 0x128, .dma = 0x2e0, .rcnt = BIT(2), .dma_en = BIT(4),
		.int2_done = CAM_INT2_LCSO_DONE, .offset = CAM_LCSO_OFFSET,
		.con = { 0x80000020, 0x00100010, 0x00100010 },
	},
};

struct cam_format {
	u32 code;
	u32 fourcc;		/* MediaTek packed RAW10 */
	u32 pix_id;		/* first pixel: B 0, Gb 1, Gr 2, R 3 */
};

/* The sensor's mirror changes the Bayer order. */
static const struct cam_format cam_formats[] = {
	{ MEDIA_BUS_FMT_SGRBG10_1X10, V4L2_PIX_FMT_MTISP_SGRBG10, 2 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, V4L2_PIX_FMT_MTISP_SRGGB10, 3 },
};

struct cam_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	u32 written;		/* ports that wrote this buffer */
	bool error;
};

struct mt6797_cam;

struct cam_node {
	struct mt6797_cam *cam;
	unsigned int id;
	unsigned int pad;	/* the subdev's source pad */
	u32 ports;		/* the DMA ports writing this node's buffers */
	struct video_device *vdev;
	struct media_pad vdev_pad;
	struct vb2_queue queue;
	/* The video node and its queue. */
	struct mutex lock;
	struct v4l2_pix_format pix;
	struct v4l2_meta_format meta;
	bool streaming;

	/* Below: under the device's buf_lock. */
	struct list_head pending;	/* queued, not yet given to the DMA */
	struct list_head hw;		/* given to the DMA, oldest first */
	unsigned int hw_count;
};

struct cam_geometry {
	const struct cam_format *fmt;
	u32 width, height;		/* TG */
	struct v4l2_rect crop;		/* of the TG frame, for RRZO */
	u32 rrzo_width, rrzo_height;
	u32 awb_x, awb_y, awb_w, awb_h;
	u32 flk_x, flk_y, flk_w, flk_h;
};

struct mt6797_cam {
	/* Held by the bound driver and by each device node until its last close. */
	struct kref ref;
	struct device *dev;
	void __iomem *base;
	void __iomem *uni;
	struct clk *clk;
	int irq;

	struct v4l2_subdev sd;
	struct media_pad pads[CAM_NUM_PADS];
	struct cam_node nodes[CAM_NUM_NODES];
	struct media_pipeline pipe;
	struct module *node_owner;	/* see mt6797-cam-node.h */
	struct cam_params *params;

	/* Starts and stops the hardware for the nodes. */
	struct mutex stream_lock;
	bool running;			/* written with buf_lock held too */
	struct v4l2_subdev *source;
	u32 source_pad;
	struct cam_geometry geo;

	/* The state below, shared with the interrupt handler. */
	spinlock_t buf_lock;
	struct v4l2_rect new_crop;	/* for the next frame, if it has a width */
	u32 nodes_on;			/* nodes the running stream feeds */
	u32 ports_on;			/* their DMA ports */
	u32 wcnt[CAM_NUM_PORTS];
	u32 next_sequence;
	u32 dropped;
	unsigned int errors;
	bool errors_on;
	bool halted;
};

static inline struct mt6797_cam *sd_to_cam(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mt6797_cam, sd);
}

static void cam_free(struct kref *ref)
{
	struct mt6797_cam *cam = container_of(ref, struct mt6797_cam, ref);
	unsigned int n;

	v4l2_subdev_cleanup(&cam->sd);
	media_entity_cleanup(&cam->sd.entity);
	mt6797_cam_params_free(cam->params);
	for (n = 0; n < CAM_NUM_NODES; n++)
		mutex_destroy(&cam->nodes[n].lock);
	mutex_destroy(&cam->stream_lock);
	kfree(cam);
}

static void cam_put(void *data)
{
	struct mt6797_cam *cam = data;

	kref_put(&cam->ref, cam_free);
}

void mt6797_cam_get(struct v4l2_subdev *sd)
{
	kref_get(&sd_to_cam(sd)->ref);
}

void mt6797_cam_put(struct v4l2_subdev *sd)
{
	cam_put(sd_to_cam(sd));
}

static void __iomem *cam_port_base(struct mt6797_cam *cam, unsigned int p)
{
	return cam_ports[p].uni ? cam->uni : cam->base;
}

static const struct cam_format *cam_find_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cam_formats); i++)
		if (cam_formats[i].code == code)
			return &cam_formats[i];
	return NULL;
}

static const struct cam_format *cam_find_fourcc(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cam_formats); i++)
		if (cam_formats[i].fourcc == fourcc)
			return &cam_formats[i];
	return NULL;
}

/*
 * 4 pixels in 5 bytes. The DMA waits for all the bytes it is told to write, so
 * this must be what the pixels take, without the padding of the line.
 */
static u32 cam_line_bytes(u32 width)
{
	return ALIGN(DIV_ROUND_UP(width * 10, 8), 2);
}

/* Lines are padded to 8 bytes. */
static u32 cam_bpl(u32 width)
{
	return ALIGN(cam_line_bytes(width), 8);
}

/*
 * The RRZ filter coefficient for an in -> out scale, as the vendor library
 * picks it from its table (0x1f for no scaling).
 */
static u32 cam_rrz_coef(u32 in, u32 out)
{
	static const s8 tbl[11][2] = {
		{ 1, 1 }, { 1, 1 }, { 1, 30 }, { 30, 30 }, { 30, 25 },
		{ 30, 19 }, { 24, 13 }, { 18, 8 }, { 12, 4 }, { 7, 0 },
		{ 3, 0 },
	};
	int ratio = out * 100 / in;
	unsigned int i = out * 10 / in;
	int a, b;

	if (out == in)
		return 0x1f;
	if (ratio <= 24 || out > in)
		return 0;

	a = tbl[i][0];
	b = tbl[i][1];
	return clamp((b - a) * ((int)i * 10 + 10 - ratio) / 10 + a, 0, 0x1f);
}

/* The RRZ step: 1.0 = 32768. */
static u32 cam_rrz_step(u32 in, u32 out)
{
	return div_u64((u64)(in - 1) * 32768, out - 1);
}

/* Window geometry, as the vendor 3A library computes it for a frame size. */
static void cam_stats_geometry(struct cam_geometry *geo)
{
	u32 h;

	geo->awb_w = (geo->width / MT6797_ISP_AAO_WIN_X) & ~1;
	geo->awb_h = (geo->height / MT6797_ISP_AAO_WIN_Y) & ~1;
	geo->awb_x = (geo->width - geo->awb_w * MT6797_ISP_AAO_WIN_X) / 2;
	geo->awb_y = (geo->height - geo->awb_h * MT6797_ISP_AAO_WIN_Y) / 2;

	h = min_t(u32, geo->height - 25, 5994);
	geo->flk_x = 0;
	geo->flk_y = 20;
	geo->flk_w = ((geo->width - 3) / 6) * 2;
	geo->flk_h = (h / 6) * 2;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static int cam_reset(struct mt6797_cam *cam)
{
	u32 val;
	int ret;

	writel(0, cam->base + CAM_SW_CTL);
	writel(CAM_SW_CTL_RST_TRIG, cam->base + CAM_SW_CTL);
	ret = readl_poll_timeout(cam->base + CAM_SW_CTL, val,
				 val == CAM_SW_CTL_RST_ST, 100, 100000);
	writel(CAM_SW_CTL_HW_RST, cam->base + CAM_SW_CTL);
	writel(0, cam->base + CAM_SW_CTL);
	return ret;
}

static dma_addr_t cam_buf_addr(struct cam_buffer *buf)
{
	return vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
}

/*
 * Give the DMA the node's next buffer, for the frame after the one that
 * just started. Called with buf_lock held.
 */
static void cam_program(struct mt6797_cam *cam, struct cam_node *node)
{
	struct cam_buffer *buf;
	u32 rcnt = 0;
	unsigned int p;

	if (node->hw_count >= CAM_HW_BUFS)
		return;
	buf = list_first_entry_or_null(&node->pending, struct cam_buffer, list);
	if (!buf)
		return;

	list_move_tail(&buf->list, &node->hw);
	node->hw_count++;
	buf->written = 0;
	buf->error = false;
	buf->vb.sequence = cam->next_sequence;

	/* The address first: it must be in place when the count goes up. */
	for (p = 0; p < CAM_NUM_PORTS; p++) {
		if (!(node->ports & cam->ports_on & BIT(p)))
			continue;
		writel(lower_32_bits(cam_buf_addr(buf)) + cam_ports[p].offset,
		       cam_port_base(cam, p) + cam_ports[p].dma + DMA_BASE);
		rcnt |= cam_ports[p].rcnt;
	}
	cam_update(cam->base, CAM_FBC_RCNT_INC, 0, rcnt);
}

static void cam_dma_config(struct mt6797_cam *cam, unsigned int p, u32 xsize,
			   u32 ysize, u32 stride)
{
	void __iomem *dma = cam_port_base(cam, p) + cam_ports[p].dma;

	writel(0, dma + DMA_OFST);
	writel(xsize - 1, dma + DMA_XSIZE);
	writel(ysize - 1, dma + DMA_YSIZE);
	writel(stride, dma + DMA_STRIDE);
	writel(cam_ports[p].con[0], dma + DMA_CON);
	writel(cam_ports[p].con[1], dma + DMA_CON + 4);
	writel(cam_ports[p].con[2], dma + DMA_CON + 8);
}

/* The pipe from the TG to the outputs, everything between bypassed. */
static void cam_pipe_config(struct mt6797_cam *cam)
{
	const struct cam_geometry *geo = &cam->geo;
	u32 w = geo->width, h = geo->height;

	writel(CAM_DMX_CTL_VAL, cam->base + CAM_DMX_CTL);
	writel((w - 1) << 16, cam->base + CAM_DMX_CROP);
	writel(h, cam->base + CAM_DMX_VSIZE);
	writel(CAM_BMX_CTL_VAL, cam->base + CAM_BMX_CTL);
	writel((w - 1) << 16, cam->base + CAM_BMX_CROP);
	writel(h, cam->base + CAM_BMX_VSIZE);
	writel(CAM_RMX_CTL_VAL, cam->base + CAM_RMX_CTL);
	writel(CAM_PMX_CTL_VAL, cam->base + CAM_PMX_CTL);
	writel((w - 1) << 16, cam->base + CAM_PMX_CROP);
	writel(h, cam->base + CAM_PMX_VSIZE);
	cam_update(cam->base, CAM_RCP_CROP_CON1, CAM_RCP_CROP_END,
		   FIELD_PREP(CAM_RCP_CROP_END, w - 1));
	cam_update(cam->base, CAM_RCP_CROP_CON2, CAM_RCP_CROP_END,
		   FIELD_PREP(CAM_RCP_CROP_END, h - 1));
	/* One pixel per clock. */
	writel(CAM_QBN_MODE_VAL, cam->base + CAM_QBN1_MODE);
	writel(CAM_QBN_MODE_VAL, cam->base + CAM_QBN2_MODE);
	/* Frontal binning stays off (CTL_EN bit 27). */
	writel(CAM_BIN_CTL_VAL, cam->base + CAM_BIN_CTL);
	writel(CAM_BIN_FTH_VAL, cam->base + CAM_BIN_FTH);
	writel(0, cam->base + CAM_BIN_SPARE);
}

/* What RRZ cuts out and how it scales it. Double buffered, see cam_sof(). */
static void cam_rrz_crop(struct mt6797_cam *cam)
{
	const struct cam_geometry *geo = &cam->geo;
	const struct v4l2_rect *crop = &geo->crop;
	u32 ow = geo->rrzo_width, oh = geo->rrzo_height;

	writel(CAM_RRZ_CTL_EN |
	       FIELD_PREP(CAM_RRZ_CTL_COEF_H, cam_rrz_coef(crop->width, ow)) |
	       FIELD_PREP(CAM_RRZ_CTL_COEF_V, cam_rrz_coef(crop->height, oh)),
	       cam->base + CAM_RRZ_CTL);
	writel(cam_rrz_step(crop->width, ow), cam->base + CAM_RRZ_HORI_STEP);
	writel(cam_rrz_step(crop->height, oh), cam->base + CAM_RRZ_VERT_STEP);
	writel(crop->left, cam->base + CAM_RRZ_HORI_INT_OFST);
	writel(crop->top, cam->base + CAM_RRZ_VERT_INT_OFST);
}

static void cam_rrz_config(struct mt6797_cam *cam)
{
	const struct cam_geometry *geo = &cam->geo;
	u32 ow = geo->rrzo_width, oh = geo->rrzo_height;

	writel(geo->width | geo->height << 16, cam->base + CAM_RRZ_IN_IMG);
	writel(ow | oh << 16, cam->base + CAM_RRZ_OUT_IMG);
	cam_rrz_crop(cam);
	writel(0, cam->base + CAM_RRZ_HORI_SUB_OFST);
	writel(0, cam->base + CAM_RRZ_VERT_SUB_OFST);
	writel((ow - 1) << 16, cam->base + CAM_RMX_CROP);
	writel(oh, cam->base + CAM_RMX_VSIZE);
}

/* Reciprocal of a pixel count, as the AWB block averages with it. */
static u32 cam_awb_pixel_cnt(u32 n)
{
	return (BIT(24) + n / 2) / n;
}

static void cam_stats_config(struct mt6797_cam *cam)
{
	const struct cam_geometry *geo = &cam->geo;
	u32 size = geo->awb_w | geo->awb_h << 16;
	u32 n = geo->awb_w * geo->awb_h / 4;
	unsigned int i;

	/* AWB windows: the vendor library's defaults for the front sensor. */
	writel(geo->awb_x | geo->awb_y << 16, cam->base + CAM_AWB_WIN_ORG);
	writel(size, cam->base + CAM_AWB_WIN_SIZE);
	writel(size, cam->base + CAM_AWB_WIN_PIT);
	writel(MT6797_ISP_AAO_WIN_X | MT6797_ISP_AAO_WIN_Y << 16,
	       cam->base + CAM_AWB_WIN_NUM);
	writel(0x200 | 0x200 << 16, cam->base + CAM_AWB_GAIN1_0);
	writel(0x200, cam->base + CAM_AWB_GAIN1_1);
	writel(0xfff | 0xfff << 16, cam->base + CAM_AWB_LMT1_0);
	writel(0xfff, cam->base + CAM_AWB_LMT1_1);
	writel(0x010101, cam->base + CAM_AWB_LOW_THR);
	writel(0xfefefe, cam->base + CAM_AWB_HI_THR);
	/* R and B: a quarter of the window's pixels; G: half. */
	writel(cam_awb_pixel_cnt(n), cam->base + CAM_AWB_PIXEL_CNT0);
	writel(cam_awb_pixel_cnt(2 * n), cam->base + CAM_AWB_PIXEL_CNT1);
	writel(cam_awb_pixel_cnt(n), cam->base + CAM_AWB_PIXEL_CNT2);
	writel(0x14, cam->base + CAM_AWB_ERR_THR);
	/*
	 * The light source boxes and their rotation come from calibration
	 * data (S2 parameters); until then no box and no rotation.
	 */
	writel(0x100, cam->base + CAM_AWB_ROT);
	for (i = CAM_AWB_L0_X; i <= CAM_AWB_L9_Y; i += 4)
		writel(0, cam->base + i);
	writel(0x400, cam->base + CAM_AWB_MOTION_THR);

	/* AE: unit gains, the vendor library's Y conversion. */
	writel(0x200 | 0x200 << 16, cam->base + CAM_AE_GAIN2_0);
	writel(0x200, cam->base + CAM_AE_GAIN2_1);
	writel(0x0fff0fff, cam->base + CAM_AE_LMT2_0);
	writel(0xfff, cam->base + CAM_AE_LMT2_1);
	writel(0x200, cam->base + CAM_AE_RC_CNV(0));
	writel(0, cam->base + CAM_AE_RC_CNV(1));
	writel(0x200, cam->base + CAM_AE_RC_CNV(2));
	writel(0, cam->base + CAM_AE_RC_CNV(3));
	writel(0x90200, cam->base + CAM_AE_RC_CNV(4));
	writel(0x60402010, cam->base + CAM_AE_YGAMMA_0);
	writel(0x80, cam->base + CAM_AE_YGAMMA_1);
	/* Overexposed: luminance above 254. */
	writel(0xfe, cam->base + CAM_AE_OVER_EXPO_CFG);
	/* The pixel histograms, each over the whole frame. */
	writel(MT6797_ISP_AE_PIX_HST_CTL_VAL, cam->base + CAM_AE_PIX_HST_CTL);
	writel(CAM_AE_PIX_HST_SET_VAL, cam->base + CAM_AE_PIX_HST_SET);
	for (i = 0; i < MT6797_ISP_AE_HIST_NUM; i++) {
		writel((geo->height / 2 - 1) << 16,
		       cam->base + CAM_AE_PIX_HST_YRNG(i));
		writel((geo->width / 4 - 1) << 16,
		       cam->base + CAM_AE_PIX_HST_XRNG(i));
	}
	writel(MT6797_ISP_AE_HST_SEL_VAL, cam->base + CAM_AE_HST_SEL);
	writel(MT6797_ISP_AE_STAT_EN_VAL, cam->base + CAM_AE_STAT_EN);

	/*
	 * Flicker: 3 x 3 windows through SGG3 at unit gain. The DMA would also
	 * write a frame header, to an address of its own.
	 */
	cam_update(cam->uni, UNI_DMA_FRAME_HEADER_EN, UNI_DMA_EN_FLKO, 0);
	cam_update(cam->uni, UNI_PATH_SEL, UNI_PATH_SEL_CAM_A, 0);
	writel(UNI_SGG3_PGN_VAL, cam->uni + UNI_SGG3_PGN);
	writel(UNI_SGG3_GMRC_1_VAL, cam->uni + UNI_SGG3_GMRC_1);
	writel(UNI_SGG3_GMRC_2_VAL, cam->uni + UNI_SGG3_GMRC_2);
	cam_update(cam->uni, UNI_FLK_OFST, GENMASK(27, 16) | GENMASK(11, 0),
		   geo->flk_x | geo->flk_y << 16);
	cam_update(cam->uni, UNI_FLK_SIZE, GENMASK(27, 16) | GENMASK(11, 0),
		   geo->flk_w | geo->flk_h << 16);
	cam_update(cam->uni, UNI_FLK_NUM, GENMASK(6, 4) | GENMASK(2, 0),
		   MT6797_ISP_FLK_WIN_X | MT6797_ISP_FLK_WIN_Y << 4);
	cam_update(cam->uni, UNI_MOD_EN, 0, UNI_MOD_EN_SGG3);
	cam_update(cam->uni, UNI_MOD_EN, 0, UNI_MOD_EN_FLK);

	/* Local contrast: the whole frame, no offset, unit gain. */
	writel(CAM_LCS_CON_VAL, cam->base + CAM_LCS_CON);
	writel(0, cam->base + CAM_LCS_ST);
	writel(geo->width | geo->height << 16, cam->base + CAM_LCS_AWS);
	writel(CAM_LCS_FLR_UNIT, cam->base + CAM_LCS_FLR);
	writel(((MT6797_ISP_LCS_GRID_W - 1) << 21) / (geo->width - 1),
	       cam->base + CAM_LCS_LRZR1);
	writel(((MT6797_ISP_LCS_GRID_H - 1) << 20) / (geo->height - 1),
	       cam->base + CAM_LCS_LRZR2);
}

static void cam_hw_start(struct mt6797_cam *cam)
{
	const struct cam_geometry *geo = &cam->geo;
	u32 ctl_en = CAM_CTL_EN_TG | CAM_CTL_EN_PIPE;
	u32 ctl_sel = CAM_CTL_SEL_VAL;
	u32 dma_en = 0, int2 = 0;
	unsigned int p, n;

	cam_update(cam->base, CAM_TG_SEN_MODE,
		   CAM_TG_SEN_MODE_CMOS_EN | CAM_TG_SEN_MODE_CLR, 0);
	writel(0, cam->base + CAM_TG_SUB_PERIOD);
	writel(geo->width << 16, cam->base + CAM_TG_SEN_GRAB_PXL);
	writel(geo->height << 16, cam->base + CAM_TG_SEN_GRAB_LIN);
	cam_update(cam->base, CAM_TG_ERR_CTL, 0, CAM_TG_ERR_CTL_VAL);

	cam_update(cam->base, CAM_CTL_MISC, 0, CAM_CTL_MISC_DB_EN);
	writel(0, cam->base + CAM_CTL_SUB_SAMPLE);
	writel(FIELD_PREP(CAM_FMT_SEL_PIX_ID, geo->fmt->pix_id) |
	       FIELD_PREP(CAM_FMT_SEL_RRZO, 1) | FIELD_PREP(CAM_FMT_SEL_IMGO, 9) |
	       FIELD_PREP(CAM_FMT_SEL_TG, 1), cam->base + CAM_CTL_FMT_SEL);
	writel(0, cam->base + CAM_DMA_FRAME_HEADER_EN);
	cam_update(cam->base, CAM_DMA_RSV1, BIT(31), 0);
	writel(0xffffffff, cam->base + CAM_DMA_RSV6);
	cam_update(cam->base, CAM_SPECIAL_FUN_EN, 0, CAM_SPECIAL_FUN_VAL);
	cam_pipe_config(cam);

	/* With parameters, IMGO gets the frame they correct, as RRZO does. */
	if (!mt6797_cam_params_busy(cam->params))
		ctl_sel |= CAM_CTL_SEL_IMG_PURE;
	if (cam->ports_on & BIT(CAM_IMGO)) {
		cam_dma_config(cam, CAM_IMGO, cam_line_bytes(geo->width),
			       geo->height, cam_bpl(geo->width));
		writel(0, cam->base + cam_ports[CAM_IMGO].dma + DMA_CROP);
		ctl_en |= CAM_CTL_EN_IMGO;
	}
	if (cam->ports_on & BIT(CAM_RRZO)) {
		cam_rrz_config(cam);
		cam_dma_config(cam, CAM_RRZO, cam_line_bytes(geo->rrzo_width),
			       geo->rrzo_height, cam_bpl(geo->rrzo_width));
		ctl_en |= CAM_CTL_EN_RRZ | CAM_CTL_EN_RMX;
		ctl_sel |= CAM_CTL_SEL_RRZ;
	}
	if (cam->ports_on & BIT(CAM_AAO)) {
		cam_stats_config(cam);
		/*
		 * One line. The AA block has to produce exactly this many
		 * bytes: the frame does not end while the DMA waits for more.
		 */
		cam_dma_config(cam, CAM_AAO, sizeof(struct mt6797_isp_aao), 1,
			       sizeof(struct mt6797_isp_aao));
		cam_dma_config(cam, CAM_FLKO, 18 * geo->flk_h, 1,
			       18 * geo->flk_h);
		cam_dma_config(cam, CAM_LCSO, MT6797_ISP_LCS_GRID_W,
			       MT6797_ISP_LCS_GRID_H, MT6797_ISP_LCS_GRID_W);
		ctl_en |= CAM_CTL_EN_AA | CAM_CTL_EN_LCS;
	}
	writel(ctl_sel, cam->base + CAM_CTL_SEL);

	/* Queue mode: only a counted-in buffer is written. */
	for (p = 0; p < CAM_NUM_PORTS; p++) {
		void __iomem *fbc = cam_port_base(cam, p) + cam_ports[p].fbc;

		if (!(cam->ports_on & BIT(p)))
			continue;
		writel(0, fbc);
		writel(CAM_FBC_CTL1_MODE_QUEUE, fbc);
		if (cam_ports[p].uni)
			cam_update(cam->uni, UNI_DMA_EN, 0, cam_ports[p].dma_en);
		else
			dma_en |= cam_ports[p].dma_en;
		int2 |= cam_ports[p].int2_done;
	}

	spin_lock_irq(&cam->buf_lock);
	cam->next_sequence = 0;
	cam->dropped = 0;
	cam->errors = 0;
	cam->errors_on = false;
	cam->halted = false;
	/* Before the parameters arm a buffer: their node must stop us then. */
	cam->running = true;
	for (p = 0; p < CAM_NUM_PORTS; p++) {
		void __iomem *fbc = cam_port_base(cam, p) + cam_ports[p].fbc;

		if (!(cam->ports_on & BIT(p)))
			continue;
		cam_update(fbc, 0, 0, CAM_FBC_CTL1_EN);
		cam->wcnt[p] = FIELD_GET(CAM_FBC_CTL2_WCNT, readl(fbc + 4));
	}
	/* The first buffers, latched at the first frame start. */
	for (n = 0; n < CAM_NUM_NODES; n++)
		if (cam->nodes_on & BIT(n))
			cam_program(cam, &cam->nodes[n]);
	spin_unlock_irq(&cam->buf_lock);

	writel(ctl_en, cam->base + CAM_CTL_EN);
	writel(dma_en, cam->base + CAM_CTL_DMA_EN);
	mt6797_cam_params_start(cam->params, ctl_en, dma_en);
	/* Error interrupts wait for the first frame. */
	writel(CAM_INT_SOF | CAM_INT_PASS1_DON, cam->base + CAM_INT_EN);
	writel(int2, cam->base + CAM_INT2_EN);
	readl(cam->base + CAM_INT_STATUS);
	readl(cam->base + CAM_INT2_STATUS);
	enable_irq(cam->irq);

	cam_update(cam->base, CAM_TG_SEN_MODE, 0, CAM_TG_SEN_MODE_CMOS_EN);
	cam_update(cam->base, CAM_TG_VF_CON, CAM_TG_VF_CON_SINGLE,
		   CAM_TG_VF_CON_EN);
}

/* Returns with the DMA idle, so buffers can go back to their owner. */
static void cam_hw_stop(struct mt6797_cam *cam)
{
	unsigned int p;

	cam_update(cam->base, CAM_TG_VF_CON, CAM_TG_VF_CON_EN, 0);
	cam_update(cam->base, CAM_TG_SEN_MODE, CAM_TG_SEN_MODE_CMOS_EN, 0);
	msleep(CAM_STOP_MS);
	writel(0, cam->base + CAM_INT_EN);
	writel(0, cam->base + CAM_INT2_EN);
	disable_irq(cam->irq);

	writel(0, cam->base + CAM_CTL_DMA_EN);
	cam_update(cam->uni, UNI_DMA_EN, UNI_DMA_EN_FLKO, 0);
	cam_update(cam->uni, UNI_MOD_EN, UNI_MOD_EN_FLK | UNI_MOD_EN_SGG3, 0);
	writel(0, cam->base + CAM_CTL_EN);
	cam_update(cam->base, CAM_CTL_MISC, CAM_CTL_MISC_DB_EN, 0);
	for (p = 0; p < CAM_NUM_PORTS; p++)
		writel(0, cam_port_base(cam, p) + cam_ports[p].fbc);
	if (cam_reset(cam))
		dev_warn(cam->dev, "reset timed out on stop\n");
	mt6797_cam_params_stop(cam->params);
}

/* Called with buf_lock held. */
static void cam_buffer_done(struct mt6797_cam *cam, struct cam_node *node,
			    struct cam_buffer *buf, u64 ts)
{
	struct mt6797_isp_stats_buffer *stats;

	list_del(&buf->list);
	node->hw_count--;
	buf->vb.field = V4L2_FIELD_NONE;
	buf->vb.vb2_buf.timestamp = ts;

	if (node->id == CAM_NODE_STATS) {
		stats = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
		if (stats) {
			stats->flags =
				(buf->written & BIT(CAM_AAO) ?
				 MT6797_ISP_STATS_AAO : 0) |
				(buf->written & BIT(CAM_FLKO) ?
				 MT6797_ISP_STATS_FLKO : 0) |
				(buf->written & BIT(CAM_LCSO) ?
				 MT6797_ISP_STATS_LCSO : 0);
			stats->awb_x = cam->geo.awb_x;
			stats->awb_y = cam->geo.awb_y;
			stats->awb_w = cam->geo.awb_w;
			stats->awb_h = cam->geo.awb_h;
			stats->flk_x = cam->geo.flk_x;
			stats->flk_y = cam->geo.flk_y;
			stats->flk_w = cam->geo.flk_w;
			stats->flk_h = cam->geo.flk_h;
		}
		vb2_set_plane_payload(&buf->vb.vb2_buf, 0, node->meta.buffersize);
	} else {
		vb2_set_plane_payload(&buf->vb.vb2_buf, 0, node->pix.sizeimage);
	}
	vb2_buffer_done(&buf->vb.vb2_buf, buf->error ? VB2_BUF_STATE_ERROR :
						       VB2_BUF_STATE_DONE);
}

/*
 * The write counts move once per buffer a port filled: mark that many of
 * the node's oldest buffers written by the port, then complete the buffers
 * every port of the node wrote. Called with buf_lock held.
 */
static void cam_frame_done(struct mt6797_cam *cam)
{
	struct cam_buffer *buf, *tmp;
	struct cam_node *node;
	u64 ts = ktime_get_ns();
	unsigned int p, n, done;
	u32 wcnt;

	for (p = 0; p < CAM_NUM_PORTS; p++) {
		if (!(cam->ports_on & BIT(p)))
			continue;
		wcnt = FIELD_GET(CAM_FBC_CTL2_WCNT,
				 readl(cam_port_base(cam, p) + cam_ports[p].fbc + 4));
		done = (wcnt - cam->wcnt[p]) & FIELD_MAX(CAM_FBC_CTL2_WCNT);
		cam->wcnt[p] = wcnt;

		for (n = 0; n < CAM_NUM_NODES && done; n++) {
			if (!(cam->nodes[n].ports & BIT(p)))
				continue;
			list_for_each_entry(buf, &cam->nodes[n].hw, list) {
				if (!done)
					break;
				if (buf->written & BIT(p))
					continue;
				buf->written |= BIT(p);
				done--;
			}
		}
	}

	for (n = 0; n < CAM_NUM_NODES; n++) {
		node = &cam->nodes[n];
		if (!(cam->nodes_on & BIT(n)))
			continue;
		list_for_each_entry_safe(buf, tmp, &node->hw, list) {
			if ((buf->written & node->ports & cam->ports_on) !=
			    (node->ports & cam->ports_on))
				break;
			cam_buffer_done(cam, node, buf, ts);
		}
	}
}

/*
 * A frame started: the buffers programmed during the last frame are now
 * being written. Called with buf_lock held.
 */
static void cam_sof(struct mt6797_cam *cam)
{
	struct cam_node *stats = &cam->nodes[CAM_NODE_STATS];
	struct cam_buffer *buf;
	struct v4l2_event event = {
		.type = V4L2_EVENT_FRAME_SYNC,
		.u.frame_sync.frame_sequence = cam->next_sequence,
	};
	unsigned int n;

	v4l2_event_queue(cam->sd.devnode, &event);

	cam->next_sequence++;
	mt6797_cam_params_sof(cam->params);
	if (cam->new_crop.width) {
		cam->geo.crop = cam->new_crop;
		cam->new_crop.width = 0;
		if (cam->ports_on & BIT(CAM_RRZO))
			cam_rrz_crop(cam);
	}
	cam_frame_done(cam);

	/*
	 * A statistics buffer whose AAO is written but whose FLKO is still
	 * missing a frame later: FLKO is not keeping up, and its count would
	 * pair later writes with the wrong buffers. Stop FLKO for the rest of
	 * the stream and hand the buffer out without it.
	 */
	buf = list_first_entry_or_null(&stats->hw, struct cam_buffer, list);
	if (buf && (buf->written & BIT(CAM_AAO)) &&
	    (cam->ports_on & BIT(CAM_FLKO)) && !(buf->written & BIT(CAM_FLKO))) {
		cam_update(cam->uni, UNI_DMA_EN, UNI_DMA_EN_FLKO, 0);
		cam->ports_on &= ~BIT(CAM_FLKO);
		dev_warn(cam->dev, "FLKO fell behind, flicker statistics off\n");
		cam_frame_done(cam);	/* complete it without FLKO */
	}

	/*
	 * This assumes that it runs within the frame it was raised in: an
	 * interrupt delayed by more than a frame programs a buffer one frame
	 * late, and that frame is dropped. The TG frame counter (TG_INTER_ST)
	 * would tell.
	 */
	for (n = 0; n < CAM_NUM_NODES; n++) {
		if (!(cam->nodes_on & BIT(n)))
			continue;
		if (list_empty(&cam->nodes[n].pending) &&
		    cam->nodes[n].hw_count < CAM_HW_BUFS)
			cam->dropped++;
		cam_program(cam, &cam->nodes[n]);
	}
}

/* Reading the error registers clears them. */
static void cam_read_dma_errors(struct mt6797_cam *cam, u32 *err)
{
	err[0] = readl(cam->base + CAM_IMGO_ERR_STAT);
	err[1] = readl(cam->base + CAM_IMGO_ERR_STAT + 4);
	err[2] = readl(cam->base + CAM_IMGO_ERR_STAT + 8);
	err[3] = readl(cam->uni + UNI_FLKO_ERR_STAT);
}

/* Called with buf_lock held. */
static void cam_error(struct mt6797_cam *cam, u32 status)
{
	struct cam_buffer *buf;
	unsigned int n;
	u32 err[4];

	cam_read_dma_errors(cam, err);
	dev_err_ratelimited(cam->dev,
			    "status %08x, dma error imgo %08x rrzo %08x aao %08x flko %08x\n",
			    status, err[0], err[1], err[2], err[3]);

	/* The oldest buffer of each node is the one being written. */
	for (n = 0; n < CAM_NUM_NODES; n++) {
		buf = list_first_entry_or_null(&cam->nodes[n].hw,
					       struct cam_buffer, list);
		if (buf)
			buf->error = true;
	}

	if (++cam->errors < CAM_MAX_ERRORS)
		return;

	writel(0, cam->base + CAM_INT_EN);
	writel(0, cam->base + CAM_INT2_EN);
	writel(0, cam->base + CAM_CTL_DMA_EN);
	cam_update(cam->uni, UNI_DMA_EN, UNI_DMA_EN_FLKO, 0);
	cam_update(cam->base, CAM_TG_VF_CON, CAM_TG_VF_CON_EN, 0);
	cam->halted = true;
	dev_err(cam->dev, "%u errors in a frame, capture stopped\n",
		cam->errors);
	for (n = 0; n < CAM_NUM_NODES; n++)
		if (cam->nodes_on & BIT(n))
			vb2_queue_error(&cam->nodes[n].queue);
	mt6797_cam_params_error(cam->params);
}

static irqreturn_t cam_irq(int irq, void *data)
{
	struct mt6797_cam *cam = data;
	u32 status = readl(cam->base + CAM_INT_STATUS);
	u32 status2 = readl(cam->base + CAM_INT2_STATUS);

	if (!status && !status2)
		return IRQ_NONE;

	spin_lock(&cam->buf_lock);
	if (status & CAM_INT_ERRORS)
		cam_error(cam, status);
	if (!cam->halted) {
		/* Completions first: they free the slot the new frame fills. */
		if ((status & CAM_INT_PASS1_DON) || (status2 & CAM_INT2_DONE))
			cam_frame_done(cam);
		if (status & CAM_INT_PASS1_DON) {
			cam->errors = 0;
			mt6797_cam_params_pass1_done(cam->params);
			/* Error interrupts wait for a clean first frame. */
			if (!cam->errors_on) {
				u32 err[4];

				/* Later reports must not show these again. */
				cam_read_dma_errors(cam, err);
				dev_dbg(cam->dev,
					"first frame: dma error imgo %08x rrzo %08x aao %08x flko %08x\n",
					err[0], err[1], err[2], err[3]);
				cam_update(cam->base, CAM_INT_EN, 0,
					   CAM_INT_ERRORS);
				cam->errors_on = true;
			}
		}
		if (status & CAM_INT_SOF)
			cam_sof(cam);
	}
	spin_unlock(&cam->buf_lock);

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * Streaming
 */

static void cam_return_buffers(struct cam_node *node,
			       enum vb2_buffer_state state)
{
	struct mt6797_cam *cam = node->cam;
	struct cam_buffer *buf, *tmp;
	LIST_HEAD(buffers);

	spin_lock_irq(&cam->buf_lock);
	list_splice_tail_init(&node->hw, &buffers);
	list_splice_tail_init(&node->pending, &buffers);
	node->hw_count = 0;
	spin_unlock_irq(&cam->buf_lock);

	list_for_each_entry_safe(buf, tmp, &buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static bool cam_node_enabled(struct cam_node *node)
{
	struct media_link *link;

	link = media_entity_find_link(&node->cam->pads[node->pad],
				      &node->vdev_pad);
	return link && (link->flags & MEDIA_LNK_FL_ENABLED);
}

/* Takes the formats the stream runs with from the subdev. */
static int cam_get_geometry(struct mt6797_cam *cam)
{
	struct cam_geometry *geo = &cam->geo;
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;

	state = v4l2_subdev_lock_and_get_active_state(&cam->sd);
	fmt = v4l2_subdev_state_get_format(state, CAM_PAD_SINK);
	geo->fmt = cam_find_code(fmt->code);
	geo->width = fmt->width;
	geo->height = fmt->height;
	fmt = v4l2_subdev_state_get_format(state, CAM_PAD_RRZO);
	geo->rrzo_width = fmt->width;
	geo->rrzo_height = fmt->height;
	geo->crop = *v4l2_subdev_state_get_crop(state, CAM_PAD_RRZO);
	cam->new_crop.width = 0;	/* not running yet, the lock isn't needed */
	v4l2_subdev_unlock_state(state);

	if (!geo->fmt)
		return -EPIPE;
	cam_stats_geometry(geo);
	return 0;
}

/* The video nodes' formats must match the subdev's source pads. */
static int cam_check_formats(struct mt6797_cam *cam)
{
	const struct cam_geometry *geo = &cam->geo;
	const struct v4l2_pix_format *pix;

	pix = &cam->nodes[CAM_NODE_IMGO].pix;
	if ((cam->nodes_on & BIT(CAM_NODE_IMGO)) &&
	    (pix->width != geo->width || pix->height != geo->height ||
	     pix->pixelformat != geo->fmt->fourcc))
		return -EPIPE;

	pix = &cam->nodes[CAM_NODE_RRZO].pix;
	if ((cam->nodes_on & BIT(CAM_NODE_RRZO)) &&
	    (pix->width != geo->rrzo_width || pix->height != geo->rrzo_height ||
	     pix->pixelformat != geo->fmt->fourcc))
		return -EPIPE;

	return 0;
}

static int cam_stream_on(struct mt6797_cam *cam)
{
	struct media_pad *remote;
	unsigned int n;
	int ret;

	cam->nodes_on = 0;
	cam->ports_on = 0;
	for (n = 0; n < CAM_NUM_NODES; n++) {
		if (!cam->nodes[n].streaming)
			continue;
		cam->nodes_on |= BIT(n);
		cam->ports_on |= cam->nodes[n].ports;
	}

	ret = cam_get_geometry(cam);
	if (ret)
		return ret;
	ret = cam_check_formats(cam);
	if (ret)
		return ret;

	remote = media_pad_remote_pad_unique(&cam->pads[CAM_PAD_SINK]);
	if (IS_ERR(remote))
		return PTR_ERR(remote);
	cam->source = media_entity_to_v4l2_subdev(remote->entity);
	cam->source_pad = remote->index;

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret)
		return ret;

	ret = v4l2_subdev_enable_streams(cam->source, cam->source_pad,
					 BIT_ULL(0));
	if (ret)
		goto err_pm;

	/* Let the stream settle, so the first frame starts clean. */
	msleep(100);

	ret = cam_reset(cam);
	if (ret) {
		dev_err(cam->dev, "reset timed out\n");
		goto err_stream;
	}
	cam_hw_start(cam);
	return 0;

err_stream:
	v4l2_subdev_disable_streams(cam->source, cam->source_pad, BIT_ULL(0));
err_pm:
	pm_runtime_put(cam->dev);
	return ret;
}

static void cam_stream_off(struct mt6797_cam *cam)
{
	unsigned int n;

	cam_hw_stop(cam);
	v4l2_subdev_disable_streams(cam->source, cam->source_pad, BIT_ULL(0));
	pm_runtime_put(cam->dev);

	/* Buffers the DMA held go back to the front of their queues. */
	spin_lock_irq(&cam->buf_lock);
	cam->running = false;
	for (n = 0; n < CAM_NUM_NODES; n++) {
		list_splice_init(&cam->nodes[n].hw, &cam->nodes[n].pending);
		cam->nodes[n].hw_count = 0;
	}
	spin_unlock_irq(&cam->buf_lock);

	dev_dbg(cam->dev, "stopped at frame %u, %u buffer underruns\n",
		cam->next_sequence, cam->dropped);
}

static int cam_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct cam_node *node = vb2_get_drv_priv(q);
	u32 size = node->id == CAM_NODE_STATS ? node->meta.buffersize :
						 node->pix.sizeimage;

	if (*num_planes)
		return sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int cam_buf_prepare(struct vb2_buffer *vb)
{
	struct cam_node *node = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = node->id == CAM_NODE_STATS ? node->meta.buffersize :
						 node->pix.sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	/* The DMA address registers are 32 bits wide. */
	if (upper_32_bits(vb2_dma_contig_plane_dma_addr(vb, 0) + size))
		return -EINVAL;
	return 0;
}

static void cam_buf_queue(struct vb2_buffer *vb)
{
	struct cam_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct cam_buffer *buf = container_of(vbuf, struct cam_buffer, vb);
	unsigned long flags;

	/* The interrupt handler hands it to the DMA. */
	spin_lock_irqsave(&node->cam->buf_lock, flags);
	list_add_tail(&buf->list, &node->pending);
	spin_unlock_irqrestore(&node->cam->buf_lock, flags);
}

/*
 * The hardware starts once every node with an enabled link streams, and
 * stops when the first of them stops.
 */
static int cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct cam_node *node = vb2_get_drv_priv(q);
	struct mt6797_cam *cam = node->cam;
	unsigned int n;
	int ret;

	mutex_lock(&cam->stream_lock);
	ret = video_device_pipeline_start(node->vdev, &cam->pipe);
	if (ret)
		goto err_unlock;

	node->streaming = true;
	for (n = 0; n < CAM_NUM_NODES; n++)
		if (cam_node_enabled(&cam->nodes[n]) &&
		    !cam->nodes[n].streaming)
			break;
	if (n == CAM_NUM_NODES && !cam->running) {
		ret = cam_stream_on(cam);
		if (ret) {
			node->streaming = false;
			video_device_pipeline_stop(node->vdev);
			goto err_unlock;
		}
	}
	mutex_unlock(&cam->stream_lock);
	return 0;

err_unlock:
	mutex_unlock(&cam->stream_lock);
	cam_return_buffers(node, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void cam_stop_streaming(struct vb2_queue *q)
{
	struct cam_node *node = vb2_get_drv_priv(q);
	struct mt6797_cam *cam = node->cam;

	mutex_lock(&cam->stream_lock);
	if (cam->running)
		cam_stream_off(cam);
	node->streaming = false;
	video_device_pipeline_stop(node->vdev);
	mutex_unlock(&cam->stream_lock);

	cam_return_buffers(node, VB2_BUF_STATE_ERROR);
}

void mt6797_cam_params_halt(struct v4l2_subdev *sd)
{
	struct mt6797_cam *cam = sd_to_cam(sd);
	unsigned int n;

	mutex_lock(&cam->stream_lock);
	if (cam->running) {
		cam_stream_off(cam);
		for (n = 0; n < CAM_NUM_NODES; n++)
			if (cam->nodes_on & BIT(n))
				vb2_queue_error(&cam->nodes[n].queue);
	}
	mutex_unlock(&cam->stream_lock);
}

static const struct vb2_ops cam_vb2_ops = {
	.queue_setup = cam_queue_setup,
	.buf_prepare = cam_buf_prepare,
	.buf_queue = cam_buf_queue,
	.start_streaming = cam_start_streaming,
	.stop_streaming = cam_stop_streaming,
};

/* -----------------------------------------------------------------------------
 * Video nodes
 */

static int cam_querycap(struct file *file, void *fh,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mt6797-cam-p1", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6797 ISP pass 1", sizeof(cap->card));
	return 0;
}

static int cam_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	const struct cam_format *fmt;

	if (f->mbus_code) {
		fmt = cam_find_code(f->mbus_code);
		if (f->index || !fmt)
			return -EINVAL;
		f->pixelformat = fmt->fourcc;
		return 0;
	}

	if (f->index >= ARRAY_SIZE(cam_formats))
		return -EINVAL;
	f->pixelformat = cam_formats[f->index].fourcc;
	return 0;
}

static void cam_fill_fmt(struct cam_node *node, struct v4l2_pix_format *fmt)
{
	if (!cam_find_fourcc(fmt->pixelformat))
		fmt->pixelformat = cam_formats[0].fourcc;
	if (node->id == CAM_NODE_IMGO)
		fmt->width = clamp_t(u32, ALIGN_DOWN(fmt->width, 4),
				     CAM_MIN_WIDTH, CAM_MAX_WIDTH);
	else
		fmt->width = clamp_t(u32, ALIGN_DOWN(fmt->width, 2), 2,
				     CAM_MAX_WIDTH);
	fmt->bytesperline = cam_bpl(fmt->width);
	fmt->height = clamp_t(u32, ALIGN_DOWN(fmt->height, 2), 2,
			      CAM_MAX_HEIGHT);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	fmt->sizeimage = fmt->bytesperline * fmt->height;
}

static int cam_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct cam_node *node = video_drvdata(file);

	f->fmt.pix = node->pix;
	return 0;
}

static int cam_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	cam_fill_fmt(video_drvdata(file), &f->fmt.pix);
	return 0;
}

static int cam_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct cam_node *node = video_drvdata(file);

	if (vb2_is_busy(&node->queue))
		return -EBUSY;

	cam_fill_fmt(node, &f->fmt.pix);
	node->pix = f->fmt.pix;
	return 0;
}

static int cam_enum_framesizes(struct file *file, void *fh,
			       struct v4l2_frmsizeenum *fs)
{
	struct cam_node *node = video_drvdata(file);

	if (fs->index || !cam_find_fourcc(fs->pixel_format))
		return -EINVAL;

	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	if (node->id == CAM_NODE_IMGO) {
		fs->stepwise.min_width = CAM_MIN_WIDTH;
		fs->stepwise.step_width = 4;
	} else {
		fs->stepwise.min_width = 2;
		fs->stepwise.step_width = 2;
	}
	fs->stepwise.max_width = CAM_MAX_WIDTH;
	fs->stepwise.min_height = 2;
	fs->stepwise.max_height = CAM_MAX_HEIGHT;
	fs->stepwise.step_height = 2;
	return 0;
}

static int cam_enum_fmt_meta(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	if (f->index || (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_METADATA_FIXED))
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_MT6797_ISP_STATS;
	return 0;
}

static int cam_g_fmt_meta(struct file *file, void *fh, struct v4l2_format *f)
{
	struct cam_node *node = video_drvdata(file);

	f->fmt.meta = node->meta;
	return 0;
}

static const struct v4l2_ioctl_ops cam_ioctl_ops = {
	.vidioc_querycap = cam_querycap,
	.vidioc_enum_fmt_vid_cap = cam_enum_fmt,
	.vidioc_g_fmt_vid_cap = cam_g_fmt,
	.vidioc_try_fmt_vid_cap = cam_try_fmt,
	.vidioc_s_fmt_vid_cap = cam_s_fmt,
	.vidioc_enum_framesizes = cam_enum_framesizes,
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

static const struct v4l2_ioctl_ops cam_meta_ioctl_ops = {
	.vidioc_querycap = cam_querycap,
	.vidioc_enum_fmt_meta_cap = cam_enum_fmt_meta,
	.vidioc_g_fmt_meta_cap = cam_g_fmt_meta,
	.vidioc_try_fmt_meta_cap = cam_g_fmt_meta,
	.vidioc_s_fmt_meta_cap = cam_g_fmt_meta,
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

static int cam_open(struct file *file)
{
	struct cam_node *node = video_drvdata(file);

	return mt6797_cam_node_open(file, node->cam->node_owner);
}

static int cam_release(struct file *file)
{
	struct cam_node *node = video_drvdata(file);

	return mt6797_cam_node_release(file, node->cam->node_owner);
}

static const struct v4l2_file_operations cam_video_fops = {
	.owner = THIS_MODULE,
	.open = cam_open,
	.release = cam_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

static const char * const cam_node_names[CAM_NUM_NODES] = {
	"imgo", "rrzo", "stats",
};

static void cam_vdev_release(struct video_device *vdev)
{
	struct cam_node *node = video_get_drvdata(vdev);

	video_device_release(vdev);
	cam_put(node->cam);
}

static int cam_register_node(struct mt6797_cam *cam, unsigned int id)
{
	struct cam_node *node = &cam->nodes[id];
	struct vb2_queue *q = &node->queue;
	bool meta = id == CAM_NODE_STATS;
	struct video_device *vdev;
	int ret;

	if (meta) {
		node->meta.dataformat = V4L2_META_FMT_MT6797_ISP_STATS;
		node->meta.buffersize = sizeof(struct mt6797_isp_stats_buffer);
	} else {
		node->pix.width = CAM_MAX_WIDTH;
		node->pix.height = CAM_MAX_HEIGHT;
		node->pix.pixelformat = cam_formats[0].fourcc;
		cam_fill_fmt(node, &node->pix);
	}

	q->type = meta ? V4L2_BUF_TYPE_META_CAPTURE :
			 V4L2_BUF_TYPE_VIDEO_CAPTURE;
	/*
	 * The driver writes the statistics header from its interrupt handler:
	 * that needs the kernel mapping MMAP buffers have, and a DMABUF's
	 * would have to be mapped in a sleeping context.
	 */
	q->io_modes = meta ? VB2_MMAP : VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->buf_struct_size = sizeof(struct cam_buffer);
	q->ops = &cam_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC |
			     V4L2_BUF_FLAG_TSTAMP_SRC_EOF;
	q->min_queued_buffers = 1;
	q->lock = &node->lock;
	q->dev = cam->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto err_queue;
	}

	node->vdev_pad.flags = MEDIA_PAD_FL_SINK | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->vdev_pad);
	if (ret)
		goto err_release;

	snprintf(vdev->name, sizeof(vdev->name), "%s %s", cam->sd.name,
		 cam_node_names[id]);
	vdev->fops = &cam_video_fops;
	vdev->ioctl_ops = meta ? &cam_meta_ioctl_ops : &cam_ioctl_ops;
	vdev->v4l2_dev = cam->sd.v4l2_dev;
	vdev->queue = q;
	vdev->lock = &node->lock;
	vdev->release = cam_vdev_release;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = (meta ? V4L2_CAP_META_CAPTURE :
				    V4L2_CAP_VIDEO_CAPTURE) |
			    V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, node);

	node->vdev = vdev;
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_release;
	kref_get(&cam->ref);

	/* Disable a node's link to run the others without it. */
	ret = media_create_pad_link(&cam->sd.entity, node->pad, &vdev->entity,
				    0, MEDIA_LNK_FL_ENABLED);
	if (ret) {
		vb2_video_unregister_device(vdev);
		return ret;
	}

	return 0;

err_release:
	video_device_release(vdev);
err_queue:
	vb2_queue_release(q);
	return ret;
}

/* The nodes appear once the subdev joins the sensor interface's graph. */
static int cam_registered(struct v4l2_subdev *sd)
{
	struct mt6797_cam *cam = sd_to_cam(sd);
	unsigned int n;
	int ret;

	cam->node_owner = mt6797_cam_node_owner(sd->v4l2_dev);
	for (n = 0; n < CAM_NUM_NODES; n++) {
		ret = cam_register_node(cam, n);
		if (ret)
			goto err;
	}
	ret = mt6797_cam_params_register(cam->params);
	if (ret)
		goto err;

	/* For the subdev node, dropped in cam_subdev_release(). */
	kref_get(&cam->ref);
	return 0;

err:
	while (n--) {
		vb2_video_unregister_device(cam->nodes[n].vdev);
		cam->nodes[n].vdev = NULL;
	}
	return ret;
}

static void cam_unregistered(struct v4l2_subdev *sd)
{
	struct mt6797_cam *cam = sd_to_cam(sd);
	unsigned int n;

	for (n = 0; n < CAM_NUM_NODES; n++) {
		vb2_video_unregister_device(cam->nodes[n].vdev);
		cam->nodes[n].vdev = NULL;
	}
	mt6797_cam_params_unregister(cam->params);
}

static void cam_subdev_release(struct v4l2_subdev *sd)
{
	cam_put(sd_to_cam(sd));
}

/* -----------------------------------------------------------------------------
 * Subdev
 */

static const struct v4l2_mbus_framefmt cam_default_fmt = {
	.width = CAM_MAX_WIDTH,
	.height = CAM_MAX_HEIGHT,
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_RAW,
};

static const struct v4l2_mbus_framefmt cam_stats_fmt = {
	.code = MEDIA_BUS_FMT_METADATA_FIXED,
	.field = V4L2_FIELD_NONE,
};

static int cam_init_state(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state)
{
	*v4l2_subdev_state_get_format(state, CAM_PAD_SINK) = cam_default_fmt;
	*v4l2_subdev_state_get_format(state, CAM_PAD_IMGO) = cam_default_fmt;
	*v4l2_subdev_state_get_format(state, CAM_PAD_RRZO) = cam_default_fmt;
	*v4l2_subdev_state_get_crop(state, CAM_PAD_RRZO) =
		(struct v4l2_rect){ 0, 0, CAM_MAX_WIDTH, CAM_MAX_HEIGHT };
	*v4l2_subdev_state_get_format(state, CAM_PAD_STATS) = cam_stats_fmt;
	*v4l2_subdev_state_get_format(state, CAM_PAD_PARAMS) = cam_stats_fmt;
	return 0;
}

static int cam_enum_mbus_code(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_mbus_code_enum *code)
{
	switch (code->pad) {
	case CAM_PAD_SINK:
		if (code->index >= ARRAY_SIZE(cam_formats))
			return -EINVAL;
		code->code = cam_formats[code->index].code;
		return 0;
	case CAM_PAD_STATS:
	case CAM_PAD_PARAMS:
		if (code->index)
			return -EINVAL;
		code->code = MEDIA_BUS_FMT_METADATA_FIXED;
		return 0;
	default:
		/* The sources pass the sink's Bayer order on. */
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state,
							  CAM_PAD_SINK)->code;
		return 0;
	}
}

static int cam_enum_frame_size(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_frame_size_enum *fse)
{
	const struct v4l2_mbus_framefmt *sink;
	const struct v4l2_rect *crop;

	if (fse->index)
		return -EINVAL;

	switch (fse->pad) {
	case CAM_PAD_SINK:
		if (!cam_find_code(fse->code))
			return -EINVAL;
		fse->min_width = CAM_MIN_WIDTH;
		fse->max_width = CAM_MAX_WIDTH;
		fse->min_height = CAM_MIN_HEIGHT;
		fse->max_height = CAM_MAX_HEIGHT;
		return 0;
	case CAM_PAD_STATS:
	case CAM_PAD_PARAMS:
		return -EINVAL;
	default:
		sink = v4l2_subdev_state_get_format(state, CAM_PAD_SINK);
		if (fse->code != sink->code)
			return -EINVAL;
		fse->max_width = sink->width;
		fse->max_height = sink->height;
		if (fse->pad == CAM_PAD_IMGO) {
			fse->min_width = sink->width;
			fse->min_height = sink->height;
		} else {
			crop = v4l2_subdev_state_get_crop(state, CAM_PAD_RRZO);
			fse->min_width = ALIGN(DIV_ROUND_UP(crop->width, 4), 2);
			fse->max_width = crop->width;
			fse->min_height = ALIGN(DIV_ROUND_UP(crop->height, 4), 2);
			fse->max_height = crop->height;
		}
		return 0;
	}
}

/*
 * RRZ only scales down, and not below a quarter: the vendor library has no
 * filter coefficient below that.
 */
static void cam_rrzo_clamp(struct v4l2_mbus_framefmt *fmt,
			   const struct v4l2_rect *crop, u32 code)
{
	fmt->width = clamp_t(u32, ALIGN_DOWN(fmt->width, 2),
			     ALIGN(DIV_ROUND_UP(crop->width, 4), 2), crop->width);
	fmt->height = clamp_t(u32, ALIGN_DOWN(fmt->height, 2),
			      ALIGN(DIV_ROUND_UP(crop->height, 4), 2),
			      crop->height);
	fmt->code = code;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_DEFAULT;
	fmt->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

static int cam_set_fmt(struct v4l2_subdev *sd,
		       const struct v4l2_subdev_client_info *ci,
		       struct v4l2_subdev_state *state,
		       struct v4l2_subdev_format *fmt)
{
	struct mt6797_cam *cam = sd_to_cam(sd);
	struct v4l2_mbus_framefmt *format = &fmt->format;
	struct v4l2_mbus_framefmt *sink;
	struct v4l2_rect *crop;

	/* Queued parameters were checked against the frame size. */
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    (media_entity_is_streaming(&sd->entity) ||
	     mt6797_cam_params_busy(cam->params)))
		return -EBUSY;

	sink = v4l2_subdev_state_get_format(state, CAM_PAD_SINK);
	crop = v4l2_subdev_state_get_crop(state, CAM_PAD_RRZO);

	switch (fmt->pad) {
	case CAM_PAD_SINK:
		if (!cam_find_code(format->code))
			format->code = cam_default_fmt.code;
		format->width = clamp_t(u32, ALIGN_DOWN(format->width, 4),
					CAM_MIN_WIDTH, CAM_MAX_WIDTH);
		format->height = clamp_t(u32, ALIGN_DOWN(format->height, 2),
					 CAM_MIN_HEIGHT, CAM_MAX_HEIGHT);
		format->field = V4L2_FIELD_NONE;
		format->colorspace = V4L2_COLORSPACE_RAW;
		format->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		format->quantization = V4L2_QUANTIZATION_DEFAULT;
		format->xfer_func = V4L2_XFER_FUNC_DEFAULT;
		*sink = *format;
		/* IMGO is the full frame; RRZO starts uncropped and unscaled. */
		*v4l2_subdev_state_get_format(state, CAM_PAD_IMGO) = *format;
		*v4l2_subdev_state_get_format(state, CAM_PAD_RRZO) = *format;
		*crop = (struct v4l2_rect){ 0, 0, sink->width, sink->height };
		return 0;
	case CAM_PAD_RRZO:
		cam_rrzo_clamp(format, crop, sink->code);
		*v4l2_subdev_state_get_format(state, CAM_PAD_RRZO) = *format;
		return 0;
	default:
		return v4l2_subdev_get_fmt(sd, state, fmt);
	}
}

/* RRZ cuts the crop rectangle out of the sink's frame before it scales. */
static int cam_get_selection(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *sink;

	if (sel->pad != CAM_PAD_RRZO)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, CAM_PAD_RRZO);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sink = v4l2_subdev_state_get_format(state, CAM_PAD_SINK);
		sel->r = (struct v4l2_rect){ 0, 0, sink->width, sink->height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int cam_set_selection(struct v4l2_subdev *sd,
			     const struct v4l2_subdev_client_info *ci,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *sink;
	struct v4l2_mbus_framefmt *format;
	struct v4l2_rect *r = &sel->r;
	struct v4l2_rect min = { .width = CAM_MIN_WIDTH, .height = CAM_MIN_HEIGHT };
	struct v4l2_rect max;
	struct mt6797_cam *cam = sd_to_cam(sd);
	bool streaming = sel->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
			 media_entity_is_streaming(&sd->entity);

	if (sel->pad != CAM_PAD_RRZO || sel->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	sink = v4l2_subdev_state_get_format(state, CAM_PAD_SINK);
	format = v4l2_subdev_state_get_format(state, CAM_PAD_RRZO);
	max.width = sink->width;
	max.height = sink->height;
	if (streaming) {
		/* The size of the pictures stays, within the scales of RRZ. */
		min.width = format->width;
		min.height = format->height;
		max.width = min(max.width, 4 * format->width);
		max.height = min(max.height, 4 * format->height);
	}

	/* Even positions keep the Bayer order. */
	r->width = clamp(ALIGN_DOWN(r->width, 2), min.width, max.width);
	r->height = clamp(ALIGN_DOWN(r->height, 2), min.height, max.height);
	r->left = clamp_t(s32, r->left, 0, sink->width - r->width) & ~1;
	r->top = clamp_t(s32, r->top, 0, sink->height - r->height) & ~1;
	*v4l2_subdev_state_get_crop(state, CAM_PAD_RRZO) = *r;

	if (streaming) {
		spin_lock_irq(&cam->buf_lock);
		cam->new_crop = *r;
		spin_unlock_irq(&cam->buf_lock);
		return 0;
	}

	/* RRZO starts unscaled again. */
	format->width = r->width;
	format->height = r->height;
	return 0;
}

static const struct v4l2_subdev_pad_ops cam_pad_ops = {
	.enum_mbus_code = cam_enum_mbus_code,
	.enum_frame_size = cam_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = cam_set_fmt,
	.get_selection = cam_get_selection,
	.set_selection = cam_set_selection,
	.link_validate = v4l2_subdev_link_validate_default,
};

static int cam_subscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
			       struct v4l2_event_subscription *sub)
{
	/* The event has no id. */
	if (sub->type != V4L2_EVENT_FRAME_SYNC || sub->id)
		return -EINVAL;

	return v4l2_event_subscribe(fh, sub, 0, NULL);
}

static const struct v4l2_subdev_core_ops cam_core_ops = {
	.subscribe_event = cam_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops cam_subdev_ops = {
	.core = &cam_core_ops,
	.pad = &cam_pad_ops,
};

static const struct v4l2_subdev_internal_ops cam_internal_ops = {
	.init_state = cam_init_state,
	.registered = cam_registered,
	.unregistered = cam_unregistered,
	.release = cam_subdev_release,
};

static const struct media_entity_operations cam_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
};

/* -----------------------------------------------------------------------------
 * Driver
 */

static int cam_runtime_suspend(struct device *dev)
{
	struct mt6797_cam *cam = dev_get_drvdata(dev);

	clk_disable_unprepare(cam->clk);
	return 0;
}

static int cam_runtime_resume(struct device *dev)
{
	struct mt6797_cam *cam = dev_get_drvdata(dev);

	return clk_prepare_enable(cam->clk);
}

/*
 * Nothing stops and restarts a stream across a system sleep, so refuse one
 * while streaming. An idle block is runtime suspended already.
 */
static int cam_prepare(struct device *dev)
{
	struct mt6797_cam *cam = dev_get_drvdata(dev);

	if (cam->running) {
		dev_info(dev, "streaming, refusing to suspend\n");
		return -EBUSY;
	}
	return 0;
}

static const struct dev_pm_ops cam_pm_ops = {
	RUNTIME_PM_OPS(cam_runtime_suspend, cam_runtime_resume, NULL)
	.prepare = pm_sleep_ptr(cam_prepare),
};

static int cam_probe(struct platform_device *pdev)
{
	static const unsigned int node_pads[CAM_NUM_NODES] = {
		CAM_PAD_IMGO, CAM_PAD_RRZO, CAM_PAD_STATS,
	};
	static const u32 node_ports[CAM_NUM_NODES] = {
		BIT(CAM_IMGO), BIT(CAM_RRZO), BIT(CAM_AAO) | BIT(CAM_FLKO) |
		BIT(CAM_LCSO),
	};
	struct device *dev = &pdev->dev;
	struct mt6797_cam *cam;
	unsigned int n;
	int ret;

	/* Without the M4U, the DMA would write to IOVAs as physical addresses. */
	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the IOMMU\n");

	/* Not devm: a device node can stay open after the driver is unbound. */
	cam = kzalloc_obj(*cam);
	if (!cam)
		return -ENOMEM;

	kref_init(&cam->ref);
	mutex_init(&cam->stream_lock);
	for (n = 0; n < CAM_NUM_NODES; n++)
		mutex_init(&cam->nodes[n].lock);
	ret = devm_add_action_or_reset(dev, cam_put, cam);
	if (ret)
		return ret;

	cam->dev = dev;
	spin_lock_init(&cam->buf_lock);
	platform_set_drvdata(pdev, cam);

	cam->base = devm_platform_ioremap_resource_byname(pdev, "cam");
	if (IS_ERR(cam->base))
		return PTR_ERR(cam->base);
	cam->uni = devm_platform_ioremap_resource_byname(pdev, "uni");
	if (IS_ERR(cam->uni))
		return PTR_ERR(cam->uni);

	cam->clk = devm_clk_get(dev, "camsys");
	if (IS_ERR(cam->clk))
		return dev_err_probe(dev, PTR_ERR(cam->clk),
				     "failed to get the clock\n");

	cam->irq = platform_get_irq_byname(pdev, "cam");
	if (cam->irq < 0)
		return cam->irq;
	ret = devm_request_irq(dev, cam->irq, cam_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), cam);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	for (n = 0; n < CAM_NUM_NODES; n++) {
		struct cam_node *node = &cam->nodes[n];

		node->cam = cam;
		node->id = n;
		node->pad = node_pads[n];
		node->ports = node_ports[n];
		INIT_LIST_HEAD(&node->pending);
		INIT_LIST_HEAD(&node->hw);
	}

	ret = mt6797_cam_params_init(dev, cam->base, &cam->sd, &cam->pipe,
				     &cam->buf_lock, &cam->running,
				     &cam->next_sequence, &cam->params);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	v4l2_subdev_init(&cam->sd, &cam_subdev_ops);
	cam->sd.dev = dev;
	cam->sd.owner = THIS_MODULE;
	cam->sd.internal_ops = &cam_internal_ops;
	cam->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	cam->sd.entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	cam->sd.entity.ops = &cam_entity_ops;
	cam->sd.fwnode = dev_fwnode(dev);
	strscpy(cam->sd.name, dev_name(dev), sizeof(cam->sd.name));
	cam->pads[CAM_PAD_SINK].flags = MEDIA_PAD_FL_SINK |
					MEDIA_PAD_FL_MUST_CONNECT;
	cam->pads[CAM_PAD_IMGO].flags = MEDIA_PAD_FL_SOURCE;
	cam->pads[CAM_PAD_RRZO].flags = MEDIA_PAD_FL_SOURCE;
	cam->pads[CAM_PAD_STATS].flags = MEDIA_PAD_FL_SOURCE;
	cam->pads[CAM_PAD_PARAMS].flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&cam->sd.entity, CAM_NUM_PADS, cam->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(&cam->sd);
	if (ret)
		return ret;

	return v4l2_async_register_subdev(&cam->sd);
}

static void cam_remove(struct platform_device *pdev)
{
	struct mt6797_cam *cam = platform_get_drvdata(pdev);

	v4l2_async_unregister_subdev(&cam->sd);
}

static const struct of_device_id cam_of_match[] = {
	{ .compatible = "mediatek,mt6797-cam" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, cam_of_match);

static struct platform_driver cam_driver = {
	.probe = cam_probe,
	.remove = cam_remove,
	.driver = {
		.name = "mt6797-cam-p1",
		.of_match_table = cam_of_match,
		.pm = pm_ptr(&cam_pm_ops),
	},
};
module_platform_driver(cam_driver);

MODULE_DESCRIPTION("MediaTek MT6797 ISP pass 1");
MODULE_LICENSE("GPL");
