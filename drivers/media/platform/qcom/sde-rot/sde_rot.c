// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SDE offline rotator (rotator r3, MDSS 5.2.0, SM7150)
 *
 * V4L2 mem2mem driver for the memory-to-memory rotator inside the display
 * subsystem: rotation in 90 degree steps and flips of linear RGB and NV12
 * frames, offline mode with a direct register kick. The structure follows
 * sun8i-rotate; the register programming follows the GPL vendor driver
 * (msm-4.14 drivers/media/platform/msm/sde/rotator/sde_rotator_r3.c), without
 * its command DMA, inline (system cache) mode, UBWC, scaling and secure mode.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define SDE_ROT_NAME			"qcom-sde-rotator"

/*
 * Limits of the offline rotator: source line width 4096 (vendor
 * DEFAULT_MAXLINEWIDTH), even sizes for the 4:2:0 chroma planes, tight strides
 * as the vendor driver programs them.
 */
#define SDE_ROT_MIN_W			16
#define SDE_ROT_MAX_W			4096
#define SDE_ROT_MIN_H			16
#define SDE_ROT_MAX_H			4096
#define SDE_ROT_ALIGN			2

/*
 * Bus bandwidth as the vendor driver votes it: the bytes a job reads plus the
 * bytes it writes, times the frame rate (60 when user space sets none), as an
 * average with no peak, and at least 64000 bytes/s while the block is on.
 */
#define SDE_ROT_FPS			60
#define SDE_ROT_MIN_BW_KBPS		64

/*
 * One fixed core clock, the lowest OPP (low SVS), for every job. The vendor
 * driver scales it per job from the frame size and rate.
 */
#define SDE_ROT_CLK_HZ			200000000

#define SDE_ROT_AUTOSUSPEND_MS		1000
#define SDE_ROT_TIMEOUT_MS		500

/* Registers, as offsets from ROTTOP (MDSS + 0xa8800, the "rot" region). */
#define ROTTOP_HW_VERSION		0x000
#define ROTTOP_SW_RESET_OVERRIDE	0x028
#define ROTTOP_INTR_EN			0x030
#define ROTTOP_INTR_STATUS		0x034
#define ROTTOP_INTR_CLEAR		0x038
#define ROTTOP_START_CTRL		0x040
#define ROTTOP_STATUS			0x044
#define ROTTOP_OP_MODE			0x048
#define ROTTOP_DNSC			0x04c

#define ROTTOP_INTR_DONE		BIT(0)
#define ROTTOP_STATUS_BUSY		BIT(0)
#define ROTTOP_OP_MODE_ROT_EN		BIT(0)
#define ROTTOP_OP_MODE_ROT90		BIT(1)
#define ROTTOP_OP_MODE_INLINE		(BIT(5) | BIT(4))

#define SSPP_SRC_SIZE			0x100
#define SSPP_SRC_IMG_SIZE		0x104
#define SSPP_SRC_XY			0x108
#define SSPP_OUT_SIZE			0x10c
#define SSPP_OUT_XY			0x110
#define SSPP_SRC0_ADDR			0x114
#define SSPP_SRC1_ADDR			0x118
#define SSPP_SRC2_ADDR			0x11c
#define SSPP_SRC3_ADDR			0x120
#define SSPP_SRC_YSTRIDE0		0x124
#define SSPP_SRC_YSTRIDE1		0x128
#define SSPP_TILE_FRAME_SIZE		0x12c
#define SSPP_SRC_FORMAT			0x130
#define SSPP_SRC_UNPACK_PATTERN		0x134
#define SSPP_SRC_OP_MODE		0x138
#define SSPP_UBWC_STATIC_CTRL		0x144
#define SSPP_FETCH_CONFIG		0x148
#define SSPP_DANGER_LUT			0x160
#define SSPP_SAFE_LUT			0x164
#define SSPP_CREQ_LUT			0x168
#define SSPP_SRC_ADDR_SW_STATUS		0x170
#define SSPP_CREQ_LUT_0			0x174
#define SSPP_CREQ_LUT_1			0x178
#define SSPP_CDP_CNTL			0x234

#define SSPP_SRC_FORMAT_ROT90		BIT(11)
#define SSPP_SRC_OP_MODE_FLIP_LR	BIT(13)
#define SSPP_SRC_OP_MODE_FLIP_UD	BIT(14)
#define SSPP_SRC_OP_MODE_PE_OVERRIDE	BIT(31)

#define WB_DST_FORMAT			0x300
#define WB_DST_OP_MODE			0x304
#define WB_DST_PACK_PATTERN		0x308
#define WB_DST0_ADDR			0x30c
#define WB_DST1_ADDR			0x310
#define WB_DST2_ADDR			0x314
#define WB_DST3_ADDR			0x318
#define WB_DST_YSTRIDE0			0x31c
#define WB_DST_YSTRIDE1			0x320
#define WB_TRAFFIC_SHAPER_WR_CLIENT	0x340
#define WB_DST_WRITE_CONFIG		0x348
#define WB_OUT_SIZE			0x374
#define WB_DST_ALPHA_X_VALUE		0x378
#define WB_DANGER_LUT			0x384
#define WB_SAFE_LUT			0x388
#define WB_SYS_CACHE_MODE		0x394
#define WB_CREQ_LUT_0			0x398
#define WB_CREQ_LUT_1			0x39c
#define WB_UBWC_STATIC_CTRL		0x444
#define WB_DST_ADDR_SW_STATUS		0x5b0
#define WB_CDP_CNTL			0x5b4
#define WB_OUT_IMG_SIZE			0x5c0
#define WB_OUT_XY			0x5c4

#define WB_DST_FORMAT_X_FILL		BIT(14)
#define WB_DST_WRITE_CONFIG_NO_PARTIAL	BIT(10)

/* Rotator VBIF (the "vbif" region); client 0 is the fetch, 1 the write-back. */
#define VBIF_WRITE_GATHER_EN		0x0ac
#define VBIF_IN_RD_LIM_CONF0		0x0b0
#define VBIF_IN_WR_LIM_CONF0		0x0c0
#define VBIF_XIN_HALT_CTRL0		0x200
#define VBIF_XIN_HALT_CTRL1		0x204
#define VBIF_OUT_AXI_AMEMTYPE_CONF0	0x160
#define VBIF_QOS_RP_REMAP_000		0x550
#define VBIF_QOS_LVL_REMAP_000		0x590

#define SDE_ROT_XIN_FETCH		0
#define SDE_ROT_XIN_WB			1

/* "qcom,mdss-highest-bank-bit = <1>" in the vendor device tree */
#define SDE_ROT_HIGHEST_BANK		1
/* Outstanding-transaction limit the vendor driver picks up to 1080p30 jobs */
#define SDE_ROT_OT_LIMIT		2
/* Vendor QoS/memtype settings: "qcom,mdss-rot-vbif-qos-setting", "-memtype" */
#define SDE_ROT_VBIF_QOS		3
#define SDE_ROT_VBIF_MEMTYPE		3
/* "qcom,mdss-rot-cdp-setting = <1 1>": CDP enable plus 64-line preload */
#define SDE_ROT_CDP			(BIT(3) | BIT(0))
/* "qcom,mdss-rot-safe-lut" */
#define SDE_ROT_SAFE_LUT		0xffff

/*
 * Format words as the vendor driver builds them (sde_rotator_r3.c), with the
 * unpack/pack elements in memory byte order: 0 = G/Y, 1 = B/Cb, 2 = R/Cr,
 * 3 = A/X. The source word gets ROT90 added per job.
 */
struct sde_rot_fmt {
	u32 fourcc;
	u8 bpp;		/* bytes per pixel of plane 0 */
	u8 planes;	/* NV12: chroma plane follows luma at bpl * height */
	u32 src_format;
	u32 dst_format;
	u32 pattern;
};

static const struct sde_rot_fmt sde_rot_formats[] = {
	{
		/* memory B, G, R, X; X is written as 0 */
		.fourcc = V4L2_PIX_FMT_XBGR32,
		.bpp = 4,
		.planes = 1,
		.src_format = 0x000236ff,
		.dst_format = 0x000277ff,
		.pattern = 0x03020001,
	}, {
		/* memory B, G, R, A */
		.fourcc = V4L2_PIX_FMT_ABGR32,
		.bpp = 4,
		.planes = 1,
		.src_format = 0x000237ff,
		.dst_format = 0x000237ff,
		.pattern = 0x03020001,
	}, {
		/* little-endian R5 G6 B5 */
		.fourcc = V4L2_PIX_FMT_RGB565,
		.bpp = 2,
		.planes = 1,
		.src_format = 0x00022216,
		.dst_format = 0x00022216,
		.pattern = 0x00020001,
	}, {
		/* Y plane, then interleaved Cb/Cr at 4:2:0 */
		.fourcc = V4L2_PIX_FMT_NV12,
		.bpp = 1,
		.planes = 2,
		.src_format = 0x0192923f,
		.dst_format = 0x0192923f,
		.pattern = 0x00000201,
	},
};

struct sde_rot_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;

	struct mutex dev_mutex;		/* serializes ioctls and open/release */

	void __iomem *base;
	void __iomem *vbif;
	struct clk_bulk_data *clks;
	int num_clks;
	struct icc_path *path;
	u32 bw_kbps;			/* current average vote */
	int irq;

	spinlock_t lock;		/* protects curr and deadline */
	struct sde_rot_ctx *curr;	/* job owned by the hardware, if any */
	unsigned long deadline;
	struct delayed_work timeout_work;
};

struct sde_rot_ctx {
	struct v4l2_fh fh;
	struct sde_rot_dev *rot;
	struct v4l2_ctrl_handler ctrl_handler;

	struct v4l2_pix_format src_pix;
	struct v4l2_pix_format dst_pix;

	/* Job parameters, filled in by device_run() for sde_rot_hw_run() */
	const struct sde_rot_fmt *src_fmt;
	const struct sde_rot_fmt *dst_fmt;
	u32 src_w, src_h, src_bpl;
	u32 dst_w, dst_h, dst_bpl;

	u32 rotate;	/* clockwise degrees: 0, 90, 180 or 270 */
	bool hflip;
	bool vflip;

	u32 src_sequence;
	u32 dst_sequence;
};

/* ---- hardware programming (rotator r3, MDSS 5.2.0) ---- */

static void sde_rot_write(struct sde_rot_dev *rot, u32 reg, u32 val)
{
	writel_relaxed(val, rot->base + reg);
}

static void sde_rot_vbif_rmw(struct sde_rot_dev *rot, u32 reg, u32 mask,
			     u32 val)
{
	u32 v = readl_relaxed(rot->vbif + reg);

	writel_relaxed((v & ~mask) | val, rot->vbif + reg);
}

/* Called once with the block powered; returns the ROTTOP version word. */
static u32 sde_rot_hw_version(struct sde_rot_dev *rot)
{
	return readl(rot->base + ROTTOP_HW_VERSION);
}

/*
 * Static setup, redone on every runtime resume because the MDSS GDSC resets
 * the block: VBIF write gather, memory type, QoS remap and OT limits, then the
 * QoS LUTs and CDP of both pipes. The vendor driver writes the same values
 * before each job.
 */
static void sde_rot_hw_init(struct sde_rot_dev *rot)
{
	int i;

	writel_relaxed(BIT(SDE_ROT_XIN_WB), rot->vbif + VBIF_WRITE_GATHER_EN);
	sde_rot_vbif_rmw(rot, VBIF_OUT_AXI_AMEMTYPE_CONF0,
			 0x7 << (4 * SDE_ROT_XIN_FETCH) |
			 0x7 << (4 * SDE_ROT_XIN_WB),
			 SDE_ROT_VBIF_MEMTYPE << (4 * SDE_ROT_XIN_FETCH) |
			 SDE_ROT_VBIF_MEMTYPE << (4 * SDE_ROT_XIN_WB));
	for (i = 0; i < 8; i++) {
		u32 qos = SDE_ROT_VBIF_QOS << (4 * SDE_ROT_XIN_FETCH) |
			  SDE_ROT_VBIF_QOS << (4 * SDE_ROT_XIN_WB);

		sde_rot_vbif_rmw(rot, VBIF_QOS_RP_REMAP_000 + i * 8, 0xff, qos);
		sde_rot_vbif_rmw(rot, VBIF_QOS_LVL_REMAP_000 + i * 8, 0xff, qos);
	}
	sde_rot_vbif_rmw(rot, VBIF_IN_RD_LIM_CONF0,
			 0xff << (8 * SDE_ROT_XIN_FETCH),
			 SDE_ROT_OT_LIMIT << (8 * SDE_ROT_XIN_FETCH));
	sde_rot_vbif_rmw(rot, VBIF_IN_WR_LIM_CONF0,
			 0xff << (8 * SDE_ROT_XIN_WB),
			 SDE_ROT_OT_LIMIT << (8 * SDE_ROT_XIN_WB));

	sde_rot_write(rot, SSPP_CREQ_LUT, 0);
	sde_rot_write(rot, SSPP_CREQ_LUT_0, 0);
	sde_rot_write(rot, SSPP_CREQ_LUT_1, 0);
	sde_rot_write(rot, SSPP_DANGER_LUT, 0);
	sde_rot_write(rot, SSPP_SAFE_LUT, SDE_ROT_SAFE_LUT);
	sde_rot_write(rot, SSPP_CDP_CNTL, SDE_ROT_CDP);
	sde_rot_write(rot, WB_CREQ_LUT_0, 0);
	sde_rot_write(rot, WB_CREQ_LUT_1, 0);
	sde_rot_write(rot, WB_DANGER_LUT, 0);
	sde_rot_write(rot, WB_SAFE_LUT, SDE_ROT_SAFE_LUT);
	sde_rot_write(rot, WB_CDP_CNTL, SDE_ROT_CDP);

	sde_rot_write(rot, ROTTOP_INTR_CLEAR, ROTTOP_INTR_DONE);
	/* make the setup visible before the first job */
	wmb();
}

/*
 * Program and start one job; completion is signalled through the IRQ.
 *
 * The hardware only knows "flip left/right", "flip up/down" (both applied
 * while fetching) and "rotate 90 degrees". Its rotation is clockwise (measured
 * on SM7150; the vendor's inline-rotator header calls it counter-clockwise),
 * so as in the vendor V4L2 driver 90 = rot90, 180 = both flips and
 * 270 = rot90 + both flips. HFLIP and VFLIP toggle the flips on top.
 */
static void sde_rot_hw_run(struct sde_rot_dev *rot, struct sde_rot_ctx *ctx,
			   dma_addr_t src, dma_addr_t dst)
{
	const struct sde_rot_fmt *fmt = ctx->src_fmt;
	bool rot90 = ctx->rotate == 90 || ctx->rotate == 270;
	bool flip180 = ctx->rotate == 180 || ctx->rotate == 270;
	u32 src_stride = ctx->src_bpl, dst_stride = ctx->dst_bpl;
	u32 src_uv = 0, dst_uv = 0, op = SSPP_SRC_OP_MODE_PE_OVERRIDE;
	u32 wcfg = SDE_ROT_HIGHEST_BANK << 8;

	if (flip180 != READ_ONCE(ctx->hflip))
		op |= SSPP_SRC_OP_MODE_FLIP_LR;
	if (flip180 != READ_ONCE(ctx->vflip))
		op |= SSPP_SRC_OP_MODE_FLIP_UD;

	if (fmt->planes > 1) {
		src_uv = src + ctx->src_bpl * ctx->src_h;
		dst_uv = dst + ctx->dst_bpl * ctx->dst_h;
		src_stride |= ctx->src_bpl << 16;
		dst_stride |= ctx->dst_bpl << 16;
	}

	/* full frame: no crop, no downscale, so the dst ROI is the buffer */
	if (!(ctx->dst_bpl & 0x1f))
		wcfg |= WB_DST_WRITE_CONFIG_NO_PARTIAL;

	/* software trigger, offline mode */
	sde_rot_write(rot, ROTTOP_START_CTRL, 0);

	sde_rot_write(rot, SSPP_SRC_SIZE, ctx->src_w | ctx->src_h << 16);
	sde_rot_write(rot, SSPP_SRC_IMG_SIZE, 0);
	sde_rot_write(rot, SSPP_SRC_XY, 0);
	sde_rot_write(rot, SSPP_OUT_SIZE, ctx->src_w | ctx->src_h << 16);
	sde_rot_write(rot, SSPP_OUT_XY, 0);
	sde_rot_write(rot, SSPP_SRC0_ADDR, src);
	sde_rot_write(rot, SSPP_SRC1_ADDR, src_uv);
	sde_rot_write(rot, SSPP_SRC2_ADDR, 0);
	sde_rot_write(rot, SSPP_SRC3_ADDR, 0);
	sde_rot_write(rot, SSPP_SRC_YSTRIDE0, src_stride);
	sde_rot_write(rot, SSPP_SRC_YSTRIDE1, 0);
	sde_rot_write(rot, SSPP_TILE_FRAME_SIZE, 0);
	sde_rot_write(rot, SSPP_SRC_FORMAT, fmt->src_format |
		      (rot90 ? SSPP_SRC_FORMAT_ROT90 : 0));
	sde_rot_write(rot, SSPP_SRC_UNPACK_PATTERN, fmt->pattern);
	sde_rot_write(rot, SSPP_SRC_OP_MODE, op);
	/* 128-pixel fetch blocks, reset value 0x87, highest bank bit */
	sde_rot_write(rot, SSPP_FETCH_CONFIG,
		      0x87 | SDE_ROT_HIGHEST_BANK << 18);
	sde_rot_write(rot, SSPP_UBWC_STATIC_CTRL, SDE_ROT_HIGHEST_BANK << 4);
	sde_rot_write(rot, SSPP_SRC_ADDR_SW_STATUS, 0);

	if (fmt->dst_format & WB_DST_FORMAT_X_FILL)
		sde_rot_write(rot, WB_DST_ALPHA_X_VALUE, 0);
	sde_rot_write(rot, WB_DST_FORMAT, fmt->dst_format);
	sde_rot_write(rot, WB_DST_OP_MODE, 0);
	sde_rot_write(rot, WB_DST_PACK_PATTERN, fmt->pattern);
	sde_rot_write(rot, WB_DST0_ADDR, dst);
	sde_rot_write(rot, WB_DST1_ADDR, dst_uv);
	sde_rot_write(rot, WB_DST2_ADDR, 0);
	sde_rot_write(rot, WB_DST3_ADDR, 0);
	sde_rot_write(rot, WB_DST_YSTRIDE0, dst_stride);
	sde_rot_write(rot, WB_DST_YSTRIDE1, 0);
	sde_rot_write(rot, WB_OUT_IMG_SIZE, ctx->dst_w | ctx->dst_h << 16);
	sde_rot_write(rot, WB_OUT_SIZE, ctx->dst_w | ctx->dst_h << 16);
	sde_rot_write(rot, WB_OUT_XY, 0);
	sde_rot_write(rot, WB_DST_ADDR_SW_STATUS, 0);
	sde_rot_write(rot, ROTTOP_DNSC, 0);
	sde_rot_write(rot, WB_DST_WRITE_CONFIG, wcfg);
	sde_rot_write(rot, WB_UBWC_STATIC_CTRL, SDE_ROT_HIGHEST_BANK << 4);
	sde_rot_write(rot, WB_SYS_CACHE_MODE, 0);
	sde_rot_write(rot, ROTTOP_OP_MODE, ROTTOP_OP_MODE_ROT_EN |
		      (rot90 ? ROTTOP_OP_MODE_ROT90 : 0));
	sde_rot_write(rot, WB_TRAFFIC_SHAPER_WR_CLIENT, 0);

	sde_rot_write(rot, ROTTOP_INTR_EN, ROTTOP_INTR_DONE);
	sde_rot_write(rot, ROTTOP_INTR_CLEAR, ROTTOP_INTR_DONE);
	/* writel orders all of the above before the kick */
	writel(BIT(0), rot->base + ROTTOP_START_CTRL);
}

/*
 * Read and clear the interrupt status; ROTTOP_INTR_DONE marks completion.
 * The interrupt stays disabled until the next kick, as in the vendor driver,
 * so nothing can reach the handler while the block is powered down.
 */
static u32 sde_rot_hw_irq_status(struct sde_rot_dev *rot)
{
	u32 st = readl(rot->base + ROTTOP_INTR_STATUS);

	if (st) {
		writel(0, rot->base + ROTTOP_INTR_EN);
		writel(st, rot->base + ROTTOP_INTR_CLEAR);
	}

	return st;
}

static u32 sde_rot_hw_status(struct sde_rot_dev *rot)
{
	return readl(rot->base + ROTTOP_STATUS);
}

static void sde_rot_hw_halt_xin(struct sde_rot_dev *rot, unsigned int xin)
{
	u32 v;

	sde_rot_vbif_rmw(rot, VBIF_XIN_HALT_CTRL0, 0, BIT(xin));
	if (readl_poll_timeout(rot->vbif + VBIF_XIN_HALT_CTRL1, v,
			       v & BIT(xin), 1000, 16384))
		dev_err(rot->dev, "VBIF client %u did not halt\n", xin);
	sde_rot_vbif_rmw(rot, VBIF_XIN_HALT_CTRL0, BIT(xin), 0);
}

/* Abort the running job and bring the block back to idle. */
static void sde_rot_hw_reset(struct sde_rot_dev *rot)
{
	u32 v;

	sde_rot_write(rot, ROTTOP_SW_RESET_OVERRIDE, 1);
	/* the reset must reach the block before the 10-20 ms wait starts */
	wmb();
	usleep_range(10000, 20000);
	v = readl(rot->base + ROTTOP_OP_MODE);
	v &= ~(ROTTOP_OP_MODE_INLINE | ROTTOP_OP_MODE_ROT90 |
	       ROTTOP_OP_MODE_ROT_EN);
	sde_rot_write(rot, ROTTOP_OP_MODE, v);
	sde_rot_write(rot, ROTTOP_SW_RESET_OVERRIDE, 0);

	sde_rot_hw_halt_xin(rot, SDE_ROT_XIN_FETCH);
	sde_rot_hw_halt_xin(rot, SDE_ROT_XIN_WB);
	sde_rot_hw_init(rot);
}

/* ---- end of hardware programming ---- */

static const struct sde_rot_fmt *sde_rot_find_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sde_rot_formats); i++)
		if (sde_rot_formats[i].fourcc == fourcc)
			return &sde_rot_formats[i];

	return NULL;
}

static inline struct sde_rot_ctx *sde_rot_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct sde_rot_ctx, fh);
}

/*
 * Claim the running job. From the timeout path the job is only claimed once
 * its deadline has passed, so a late timeout for an earlier job can never
 * fail the next one.
 */
static struct sde_rot_ctx *sde_rot_take_job(struct sde_rot_dev *rot,
					    bool timeout)
{
	struct sde_rot_ctx *ctx;
	unsigned long flags;

	spin_lock_irqsave(&rot->lock, flags);
	ctx = rot->curr;
	if (ctx && (!timeout || time_after_eq(jiffies, rot->deadline)))
		rot->curr = NULL;
	else
		ctx = NULL;
	spin_unlock_irqrestore(&rot->lock, flags);

	return ctx;
}

static void sde_rot_finish_job(struct sde_rot_dev *rot,
			       struct sde_rot_ctx *ctx,
			       enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *src, *dst;

	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (state == VB2_BUF_STATE_DONE)
		vb2_set_plane_payload(&dst->vb2_buf, 0, ctx->dst_pix.sizeimage);

	v4l2_m2m_buf_done(src, state);
	v4l2_m2m_buf_done(dst, state);
	v4l2_m2m_job_finish(rot->m2m_dev, ctx->fh.m2m_ctx);
}

/* Vote the job's bus bandwidth; the strides are tight, so sizeimage is it. */
static int sde_rot_set_bw(struct sde_rot_dev *rot, struct sde_rot_ctx *ctx)
{
	u64 bps = ((u64)ctx->src_pix.sizeimage + ctx->dst_pix.sizeimage) *
		  SDE_ROT_FPS;
	u32 kbps = max_t(u32, DIV_ROUND_UP_ULL(bps, 1000), SDE_ROT_MIN_BW_KBPS);
	int ret;

	if (kbps == rot->bw_kbps)
		return 0;

	ret = icc_set_bw(rot->path, kbps, 0);
	if (!ret)
		rot->bw_kbps = kbps;

	return ret;
}

static void sde_rot_device_run(void *priv)
{
	struct sde_rot_ctx *ctx = priv;
	struct sde_rot_dev *rot = ctx->rot;
	struct vb2_v4l2_buffer *src, *dst;
	dma_addr_t src_addr, dst_addr;
	unsigned long flags;
	int ret;

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->src_sequence++;
	dst->sequence = ctx->dst_sequence++;

	src_addr = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dst_addr = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);

	/* The formats were validated when they were set. */
	ctx->src_fmt = sde_rot_find_fmt(ctx->src_pix.pixelformat);
	ctx->dst_fmt = sde_rot_find_fmt(ctx->dst_pix.pixelformat);
	ctx->src_w = ctx->src_pix.width;
	ctx->src_h = ctx->src_pix.height;
	ctx->src_bpl = ctx->src_pix.bytesperline;
	ctx->dst_w = ctx->dst_pix.width;
	ctx->dst_h = ctx->dst_pix.height;
	ctx->dst_bpl = ctx->dst_pix.bytesperline;

	ret = sde_rot_set_bw(rot, ctx);
	if (ret) {
		dev_err_ratelimited(rot->dev, "bandwidth vote failed: %d\n", ret);
		sde_rot_finish_job(rot, ctx, VB2_BUF_STATE_ERROR);
		return;
	}

	spin_lock_irqsave(&rot->lock, flags);
	rot->curr = ctx;
	rot->deadline = jiffies + msecs_to_jiffies(SDE_ROT_TIMEOUT_MS);
	spin_unlock_irqrestore(&rot->lock, flags);

	schedule_delayed_work(&rot->timeout_work,
			      msecs_to_jiffies(SDE_ROT_TIMEOUT_MS));

	sde_rot_hw_run(rot, ctx, src_addr, dst_addr);
}

/*
 * ROTTOP_STATUS bit 8, which the vendor driver's direct (non command DMA) path
 * reads as an error, is set after every job here, including jobs whose output
 * is exact, and stays set until the next job: it says nothing about the job,
 * so neither the interrupt nor the timeout path looks at it.
 */
static irqreturn_t sde_rot_irq(int irq, void *data)
{
	struct sde_rot_dev *rot = data;
	struct sde_rot_ctx *ctx;
	u32 st;

	/* The registers can only be read while the block is powered. */
	if (pm_runtime_get_if_active(rot->dev) <= 0)
		return IRQ_NONE;
	st = sde_rot_hw_irq_status(rot);
	pm_runtime_put_noidle(rot->dev);

	if (!st)
		return IRQ_NONE;

	if (st & ROTTOP_INTR_DONE) {
		ctx = sde_rot_take_job(rot, false);
		if (ctx) {
			cancel_delayed_work(&rot->timeout_work);
			sde_rot_finish_job(rot, ctx, VB2_BUF_STATE_DONE);
		}
	}

	return IRQ_HANDLED;
}

static void sde_rot_timeout_work(struct work_struct *work)
{
	struct sde_rot_dev *rot = container_of(work, struct sde_rot_dev,
					       timeout_work.work);
	struct sde_rot_ctx *ctx;
	u32 st;

	ctx = sde_rot_take_job(rot, true);
	if (!ctx)
		return;

	/* The vendor driver also checks for a job that ended without its IRQ. */
	st = sde_rot_hw_status(rot);
	if (!(st & ROTTOP_STATUS_BUSY)) {
		dev_warn(rot->dev, "interrupt failed, job found done by status poll\n");
		sde_rot_finish_job(rot, ctx, VB2_BUF_STATE_DONE);
		return;
	}

	dev_err(rot->dev, "job timed out, status 0x%08x\n", st);
	sde_rot_hw_reset(rot);
	sde_rot_finish_job(rot, ctx, VB2_BUF_STATE_ERROR);
}

static void sde_rot_prepare_format(struct v4l2_pix_format *pix)
{
	const struct sde_rot_fmt *fmt = sde_rot_find_fmt(pix->pixelformat);
	u32 w, h;

	w = clamp_t(u32, pix->width, SDE_ROT_MIN_W, SDE_ROT_MAX_W);
	h = clamp_t(u32, pix->height, SDE_ROT_MIN_H, SDE_ROT_MAX_H);

	pix->width = ALIGN(w, SDE_ROT_ALIGN);
	pix->height = ALIGN(h, SDE_ROT_ALIGN);
	pix->bytesperline = pix->width * fmt->bpp;
	pix->sizeimage = pix->bytesperline * pix->height;
	if (fmt->planes > 1)
		pix->sizeimage += pix->sizeimage / 2;
	pix->field = V4L2_FIELD_NONE;
}

/* The capture format follows the output format and the rotation. */
static void sde_rot_set_cap_format(struct sde_rot_ctx *ctx,
				   struct v4l2_pix_format *f, u32 rotate)
{
	f->pixelformat = ctx->src_pix.pixelformat;
	f->colorspace = ctx->src_pix.colorspace;
	f->xfer_func = ctx->src_pix.xfer_func;
	f->ycbcr_enc = ctx->src_pix.ycbcr_enc;
	f->quantization = ctx->src_pix.quantization;

	if (rotate == 90 || rotate == 270) {
		f->width = ctx->src_pix.height;
		f->height = ctx->src_pix.width;
	} else {
		f->width = ctx->src_pix.width;
		f->height = ctx->src_pix.height;
	}

	sde_rot_prepare_format(f);
}

static int sde_rot_querycap(struct file *file, void *priv,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, KBUILD_MODNAME, sizeof(cap->driver));
	strscpy(cap->card, SDE_ROT_NAME, sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 SDE_ROT_NAME);

	return 0;
}

static int sde_rot_enum_fmt(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(sde_rot_formats))
		return -EINVAL;

	f->pixelformat = sde_rot_formats[f->index].fourcc;

	return 0;
}

static int sde_rot_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	if (!sde_rot_find_fmt(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = SDE_ROT_MIN_W;
	fsize->stepwise.min_height = SDE_ROT_MIN_H;
	fsize->stepwise.max_width = SDE_ROT_MAX_W;
	fsize->stepwise.max_height = SDE_ROT_MAX_H;
	fsize->stepwise.step_width = SDE_ROT_ALIGN;
	fsize->stepwise.step_height = SDE_ROT_ALIGN;

	return 0;
}

static int sde_rot_g_fmt_vid_cap(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	f->fmt.pix = sde_rot_file2ctx(file)->dst_pix;

	return 0;
}

static int sde_rot_g_fmt_vid_out(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	f->fmt.pix = sde_rot_file2ctx(file)->src_pix;

	return 0;
}

static int sde_rot_try_fmt_vid_cap(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	struct sde_rot_ctx *ctx = sde_rot_file2ctx(file);

	sde_rot_set_cap_format(ctx, &f->fmt.pix, ctx->rotate);

	return 0;
}

static int sde_rot_try_fmt_vid_out(struct file *file, void *priv,
				   struct v4l2_format *f)
{
	if (!sde_rot_find_fmt(f->fmt.pix.pixelformat))
		f->fmt.pix.pixelformat = sde_rot_formats[0].fourcc;

	sde_rot_prepare_format(&f->fmt.pix);

	return 0;
}

static int sde_rot_s_fmt_vid_cap(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	struct sde_rot_ctx *ctx = sde_rot_file2ctx(file);
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	/* The capture format is derived, so this returns it unchanged. */
	sde_rot_set_cap_format(ctx, &f->fmt.pix, ctx->rotate);
	ctx->dst_pix = f->fmt.pix;

	return 0;
}

static int sde_rot_s_fmt_vid_out(struct file *file, void *priv,
				 struct v4l2_format *f)
{
	struct sde_rot_ctx *ctx = sde_rot_file2ctx(file);
	struct vb2_queue *vq;

	sde_rot_try_fmt_vid_out(file, priv, f);

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	/* The capture queue depends on the output format, check it too. */
	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE);
	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->src_pix = f->fmt.pix;
	sde_rot_set_cap_format(ctx, &ctx->dst_pix, ctx->rotate);

	return 0;
}

static const struct v4l2_ioctl_ops sde_rot_ioctl_ops = {
	.vidioc_querycap		= sde_rot_querycap,

	.vidioc_enum_framesizes		= sde_rot_enum_framesizes,

	.vidioc_enum_fmt_vid_cap	= sde_rot_enum_fmt,
	.vidioc_g_fmt_vid_cap		= sde_rot_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap		= sde_rot_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap		= sde_rot_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out	= sde_rot_enum_fmt,
	.vidioc_g_fmt_vid_out		= sde_rot_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out		= sde_rot_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out		= sde_rot_s_fmt_vid_out,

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

static struct v4l2_pix_format *sde_rot_queue_pix(struct sde_rot_ctx *ctx,
						 struct vb2_queue *vq)
{
	return V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_pix : &ctx->dst_pix;
}

static int sde_rot_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct v4l2_pix_format *pix = sde_rot_queue_pix(vb2_get_drv_priv(vq),
							vq);

	if (*nplanes)
		return sizes[0] < pix->sizeimage ? -EINVAL : 0;

	sizes[0] = pix->sizeimage;
	*nplanes = 1;

	return 0;
}

/* Progressive frames only, as vim2m does. */
static int sde_rot_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (vbuf->field == V4L2_FIELD_ANY)
		vbuf->field = V4L2_FIELD_NONE;

	return vbuf->field == V4L2_FIELD_NONE ? 0 : -EINVAL;
}

static int sde_rot_buf_prepare(struct vb2_buffer *vb)
{
	struct v4l2_pix_format *pix =
		sde_rot_queue_pix(vb2_get_drv_priv(vb->vb2_queue),
				  vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < pix->sizeimage)
		return -EINVAL;

	return 0;
}

static void sde_rot_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct sde_rot_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void sde_rot_return_buffers(struct vb2_queue *vq,
				   enum vb2_buffer_state state)
{
	struct sde_rot_ctx *ctx = vb2_get_drv_priv(vq);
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

static int sde_rot_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct sde_rot_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		ctx->src_sequence = 0;
	else
		ctx->dst_sequence = 0;

	ret = pm_runtime_resume_and_get(ctx->rot->dev);
	if (ret < 0) {
		sde_rot_return_buffers(vq, VB2_BUF_STATE_QUEUED);
		return ret;
	}

	return 0;
}

static void sde_rot_stop_streaming(struct vb2_queue *vq)
{
	struct sde_rot_ctx *ctx = vb2_get_drv_priv(vq);

	sde_rot_return_buffers(vq, VB2_BUF_STATE_ERROR);
	pm_runtime_put_autosuspend(ctx->rot->dev);
}

static const struct vb2_ops sde_rot_qops = {
	.queue_setup		= sde_rot_queue_setup,
	.buf_out_validate	= sde_rot_buf_out_validate,
	.buf_prepare		= sde_rot_buf_prepare,
	.buf_queue		= sde_rot_buf_queue,
	.start_streaming	= sde_rot_start_streaming,
	.stop_streaming		= sde_rot_stop_streaming,
};

static int sde_rot_init_vq(struct sde_rot_ctx *ctx, struct vb2_queue *vq,
			   enum v4l2_buf_type type)
{
	vq->type = type;
	vq->io_modes = VB2_MMAP | VB2_DMABUF;
	vq->drv_priv = ctx;
	vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	vq->min_queued_buffers = 1;
	vq->ops = &sde_rot_qops;
	vq->mem_ops = &vb2_dma_contig_memops;
	vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	vq->lock = &ctx->rot->dev_mutex;
	vq->dev = ctx->rot->dev;

	return vb2_queue_init(vq);
}

static int sde_rot_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct sde_rot_ctx *ctx = priv;
	int ret;

	ret = sde_rot_init_vq(ctx, src_vq, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	if (ret)
		return ret;

	return sde_rot_init_vq(ctx, dst_vq, V4L2_BUF_TYPE_VIDEO_CAPTURE);
}

static int sde_rot_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sde_rot_ctx *ctx = container_of(ctrl->handler,
					       struct sde_rot_ctx,
					       ctrl_handler);

	/* Flips take effect from the next job. */
	switch (ctrl->id) {
	case V4L2_CID_HFLIP:
		WRITE_ONCE(ctx->hflip, ctrl->val);
		break;
	case V4L2_CID_VFLIP:
		WRITE_ONCE(ctx->vflip, ctrl->val);
		break;
	case V4L2_CID_ROTATE:
		/* The rotation sets the capture size: no buffers may exist. */
		if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
						V4L2_BUF_TYPE_VIDEO_OUTPUT)) ||
		    vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx,
						V4L2_BUF_TYPE_VIDEO_CAPTURE)))
			return -EBUSY;
		ctx->rotate = ctrl->val;
		sde_rot_set_cap_format(ctx, &ctx->dst_pix, ctx->rotate);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops sde_rot_ctrl_ops = {
	.s_ctrl = sde_rot_s_ctrl,
};

static int sde_rot_setup_ctrls(struct sde_rot_ctx *ctx)
{
	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 3);

	v4l2_ctrl_new_std(&ctx->ctrl_handler, &sde_rot_ctrl_ops,
			  V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &sde_rot_ctrl_ops,
			  V4L2_CID_VFLIP, 0, 1, 1, 0);
	/* V4L2_CID_ROTATE is clockwise, in degrees. */
	v4l2_ctrl_new_std(&ctx->ctrl_handler, &sde_rot_ctrl_ops,
			  V4L2_CID_ROTATE, 0, 270, 90, 0);

	if (ctx->ctrl_handler.error) {
		int err = ctx->ctrl_handler.error;

		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
		return err;
	}

	return v4l2_ctrl_handler_setup(&ctx->ctrl_handler);
}

static int sde_rot_open(struct file *file)
{
	struct sde_rot_dev *rot = video_drvdata(file);
	struct sde_rot_ctx *ctx;
	int ret;

	if (mutex_lock_interruptible(&rot->dev_mutex))
		return -ERESTARTSYS;

	ctx = kzalloc_obj(*ctx);
	if (!ctx) {
		ret = -ENOMEM;
		goto out_unlock;
	}

	ctx->rot = rot;
	v4l2_fh_init(&ctx->fh, video_devdata(file));

	ctx->src_pix.pixelformat = sde_rot_formats[0].fourcc;
	ctx->src_pix.width = 640;
	ctx->src_pix.height = 480;
	sde_rot_prepare_format(&ctx->src_pix);
	sde_rot_set_cap_format(ctx, &ctx->dst_pix, 0);

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(rot->m2m_dev, ctx,
					    sde_rot_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}

	ret = sde_rot_setup_ctrls(ctx);
	if (ret)
		goto err_m2m;

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	v4l2_fh_add(&ctx->fh, file);

	mutex_unlock(&rot->dev_mutex);

	return 0;

err_m2m:
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
out_unlock:
	mutex_unlock(&rot->dev_mutex);

	return ret;
}

static int sde_rot_release(struct file *file)
{
	struct sde_rot_dev *rot = video_drvdata(file);
	struct sde_rot_ctx *ctx = sde_rot_file2ctx(file);

	mutex_lock(&rot->dev_mutex);

	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);

	kfree(ctx);

	mutex_unlock(&rot->dev_mutex);

	return 0;
}

static const struct v4l2_file_operations sde_rot_fops = {
	.owner		= THIS_MODULE,
	.open		= sde_rot_open,
	.release	= sde_rot_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

/* Called when the last file handle is closed after the device is removed. */
static void sde_rot_vfd_release(struct video_device *vfd)
{
	struct sde_rot_dev *rot = container_of(vfd, struct sde_rot_dev, vfd);

	v4l2_m2m_release(rot->m2m_dev);
	v4l2_device_unregister(&rot->v4l2_dev);
	mutex_destroy(&rot->dev_mutex);
	kfree(rot);
}

static const struct video_device sde_rot_video_device = {
	.name		= SDE_ROT_NAME,
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &sde_rot_fops,
	.ioctl_ops	= &sde_rot_ioctl_ops,
	.minor		= -1,
	.release	= sde_rot_vfd_release,
	.device_caps	= V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

static const struct v4l2_m2m_ops sde_rot_m2m_ops = {
	.device_run	= sde_rot_device_run,
};

static int sde_rot_runtime_resume(struct device *dev)
{
	struct sde_rot_dev *rot = dev_get_drvdata(dev);
	int ret;

	/* the clock rate and its CX level come from the OPP table */
	ret = dev_pm_opp_set_rate(dev, SDE_ROT_CLK_HZ);
	if (ret)
		return ret;

	/* as in msm_mdss: bandwidth before the AXI clock, removed after it */
	ret = icc_set_bw(rot->path, SDE_ROT_MIN_BW_KBPS, 0);
	if (ret)
		goto err_opp;
	rot->bw_kbps = SDE_ROT_MIN_BW_KBPS;

	ret = clk_bulk_prepare_enable(rot->num_clks, rot->clks);
	if (ret)
		goto err_icc;

	sde_rot_hw_init(rot);

	return 0;

err_icc:
	icc_set_bw(rot->path, 0, 0);
	rot->bw_kbps = 0;
err_opp:
	dev_pm_opp_set_rate(dev, 0);
	return ret;
}

static int sde_rot_runtime_suspend(struct device *dev)
{
	struct sde_rot_dev *rot = dev_get_drvdata(dev);

	writel(0, rot->base + ROTTOP_INTR_EN);
	writel(ROTTOP_INTR_DONE, rot->base + ROTTOP_INTR_CLEAR);
	clk_bulk_disable_unprepare(rot->num_clks, rot->clks);
	icc_set_bw(rot->path, 0, 0);
	rot->bw_kbps = 0;
	dev_pm_opp_set_rate(dev, 0);

	return 0;
}

/*
 * The MDSS parent powers the block down for system sleep whatever its
 * children do, so finish the running job, stop new ones and power down; the
 * runtime resume reprograms the static setup.
 */
static int sde_rot_suspend(struct device *dev)
{
	struct sde_rot_dev *rot = dev_get_drvdata(dev);

	v4l2_m2m_suspend(rot->m2m_dev);
	cancel_delayed_work_sync(&rot->timeout_work);

	return pm_runtime_force_suspend(dev);
}

static int sde_rot_resume(struct device *dev)
{
	struct sde_rot_dev *rot = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_resume(dev);
	if (ret)
		return ret;

	v4l2_m2m_resume(rot->m2m_dev);

	return 0;
}

static int sde_rot_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sde_rot_dev *rot;
	struct video_device *vfd;
	u32 version;
	int ret;

	/* freed by the video device release, after the last file handle */
	rot = kzalloc_obj(*rot);
	if (!rot)
		return -ENOMEM;

	rot->dev = dev;
	mutex_init(&rot->dev_mutex);
	spin_lock_init(&rot->lock);
	INIT_DELAYED_WORK(&rot->timeout_work, sde_rot_timeout_work);
	platform_set_drvdata(pdev, rot);

	rot->base = devm_platform_ioremap_resource_byname(pdev, "rot");
	if (IS_ERR(rot->base)) {
		ret = PTR_ERR(rot->base);
		goto err_free;
	}

	rot->vbif = devm_platform_ioremap_resource_byname(pdev, "vbif");
	if (IS_ERR(rot->vbif)) {
		ret = PTR_ERR(rot->vbif);
		goto err_free;
	}

	rot->irq = platform_get_irq(pdev, 0);
	if (rot->irq < 0) {
		ret = rot->irq;
		goto err_free;
	}

	rot->num_clks = devm_clk_bulk_get_all(dev, &rot->clks);
	if (rot->num_clks < 0) {
		ret = dev_err_probe(dev, rot->num_clks, "failed to get clocks\n");
		goto err_free;
	}

	rot->path = devm_of_icc_get(dev, "rot-mem");
	if (IS_ERR(rot->path)) {
		ret = dev_err_probe(dev, PTR_ERR(rot->path),
				    "failed to get interconnect path\n");
		goto err_free;
	}

	ret = devm_pm_opp_set_clkname(dev, "rot");
	if (ret)
		goto err_free;

	ret = devm_pm_opp_of_add_table(dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to add OPP table\n");
		goto err_free;
	}

	/* the address registers are 32 bits wide */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;

	/* imported buffers must map to one IOVA range */
	ret = vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_free;

	pm_runtime_set_autosuspend_delay(dev, SDE_ROT_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_enable(dev);

	/* The block must be powered to read its version. */
	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0)
		goto err_pm;
	version = sde_rot_hw_version(rot);
	pm_runtime_put_autosuspend(dev);
	if (!version || version == ~0U) {
		ret = dev_err_probe(dev, -ENODEV, "no rotator (version 0x%08x)\n",
				    version);
		goto err_pm;
	}
	dev_info(dev, "rotator hardware version 0x%08x\n", version);

	ret = request_irq(rot->irq, sde_rot_irq, 0, dev_name(dev), rot);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto err_pm;
	}

	ret = v4l2_device_register(dev, &rot->v4l2_dev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register V4L2 device\n");
		goto err_irq;
	}

	rot->m2m_dev = v4l2_m2m_init(&sde_rot_m2m_ops);
	if (IS_ERR(rot->m2m_dev)) {
		ret = PTR_ERR(rot->m2m_dev);
		dev_err(dev, "failed to initialize V4L2 M2M device\n");
		goto err_v4l2;
	}

	rot->vfd = sde_rot_video_device;
	vfd = &rot->vfd;
	vfd->lock = &rot->dev_mutex;
	vfd->v4l2_dev = &rot->v4l2_dev;
	video_set_drvdata(vfd, rot);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(dev, "failed to register video device\n");
		goto err_m2m;
	}

	dev_info(dev, "registered as /dev/video%d\n", vfd->num);

	return 0;

err_m2m:
	v4l2_m2m_release(rot->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&rot->v4l2_dev);
err_irq:
	free_irq(rot->irq, rot);
err_pm:
	/* suspends the block now if it is still on */
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
err_free:
	mutex_destroy(&rot->dev_mutex);
	kfree(rot);

	return ret;
}

static void sde_rot_remove(struct platform_device *pdev)
{
	struct sde_rot_dev *rot = platform_get_drvdata(pdev);

	/* Let the running job finish and start no new one. */
	v4l2_m2m_suspend(rot->m2m_dev);
	cancel_delayed_work_sync(&rot->timeout_work);
	free_irq(rot->irq, rot);

	/* Power down even while a file handle still streams; balances enable. */
	pm_runtime_dont_use_autosuspend(&pdev->dev);
	pm_runtime_force_suspend(&pdev->dev);

	/* Open file handles keep rot until they are closed. */
	video_unregister_device(&rot->vfd);
}

static const struct of_device_id sde_rot_dt_match[] = {
	{ .compatible = "qcom,sm7150-mdss-rotator" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sde_rot_dt_match);

static const struct dev_pm_ops sde_rot_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(sde_rot_suspend, sde_rot_resume)
	RUNTIME_PM_OPS(sde_rot_runtime_suspend, sde_rot_runtime_resume, NULL)
};

static struct platform_driver sde_rot_driver = {
	.probe		= sde_rot_probe,
	.remove		= sde_rot_remove,
	.driver		= {
		.name		= "qcom-sde-rot",
		.of_match_table	= sde_rot_dt_match,
		.pm		= pm_ptr(&sde_rot_pm_ops),
	},
};
module_platform_driver(sde_rot_driver);

MODULE_DESCRIPTION("Qualcomm SDE offline rotator V4L2 mem2mem driver");
MODULE_LICENSE("GPL");
