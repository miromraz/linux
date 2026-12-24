// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 DIP (ISP pass 2): raw Bayer to YUV, memory to memory.
 *
 * The DIP reads a raw frame through its IMGI DMA, runs it through the raw
 * (DBS2, OBC2, RMG2, BNR2, RMM2), white balance (PGN), lens shading (SL2),
 * demosaic (UDM), colour (G2G, GGM, G2C), noise reduction (NBC, NBC2),
 * hue/saturation (PCA), edge (SEEE) and local contrast (LCE) blocks, and writes YUV through
 * IMG3O at the input size, or through the CRZ resizer and IMG2O.
 *
 * Its line buffers are 768 pixels wide, so a frame runs in vertical tiles.
 * The tile table (TDR) in memory holds, per tile, the DMA windows and the
 * per-block crops; the driver builds it with the tile generator in
 * mt6797-dip-tile.c, which matches the stock camera library's tile
 * calculator word for word.
 *
 * The stock library runs a frame by loading the DIP registers through the
 * DIP command queue (CQ): a list of (register range, memory address)
 * descriptors pointing into a shadow register image. Per tile it sets the
 * tile table address (TDRI) and the START bit of its CQ thread, and waits
 * for the thread to finish. The driver writes the registers itself first,
 * then hands the CQ thread a descriptor list made the same way, over the
 * same values, so START finds what the stock library would give it. The
 * START bit of a CQ thread reads 1 until the thread is done.
 *
 * No output completes without the gamma block (GGM), so the blocks that make
 * YUV out of a raw frame (UDM, G2G, GGM, G2C) are always on.
 *
 * Register names follow the vendor kernel's camera_isp.c; the values and
 * the order they are written in follow the vendor camera library.
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/math64.h>
#include <linux/media/mediatek/mt6797-dip-config.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>

#include "mt6797-dip-tile.h"

/* CTL registers */
#define DIP_START			0x000
#define DIP_START_CQ_THR0		BIT(0)
#define DIP_YUV_EN			0x004
#define DIP_YUV_G2C			BIT(3)
#define DIP_YUV_C42			BIT(4)
#define DIP_YUV_NBC			BIT(5)
#define DIP_YUV_NBC2			BIT(6)
#define DIP_YUV_PCA			BIT(7)
#define DIP_YUV_SEEE			BIT(8)
#define DIP_YUV_NR3D			BIT(10)
#define DIP_YUV_SL2B			BIT(11)
#define DIP_YUV_SL2C			BIT(12)
#define DIP_YUV_SL2D			BIT(13)
#define DIP_YUV_CRZ			BIT(17)
#define DIP_YUV2_EN			0x008
#define DIP_RGB_EN			0x00c
#define DIP_RGB_UNP			BIT(0)
#define DIP_RGB_PGN			BIT(2)
#define DIP_RGB_SL2			BIT(3)
#define DIP_RGB_UDM			BIT(4)
#define DIP_RGB_LCE			BIT(5)
#define DIP_RGB_G2G			BIT(6)
#define DIP_RGB_GGM			BIT(7)
#define DIP_RGB_DBS2			BIT(10)
#define DIP_RGB_OBC2			BIT(11)
#define DIP_RGB_RMG2			BIT(12)
#define DIP_RGB_BNR2			BIT(13)
#define DIP_RGB_RMM2			BIT(14)
#define DIP_DMA_EN			0x010
#define DIP_DMA_IMGI			BIT(0)
#define DIP_DMA_VIPI			BIT(4)
#define DIP_DMA_LCEI			BIT(7)
#define DIP_DMA_IMG2O			BIT(11)
#define DIP_DMA_IMG3O			BIT(13)
#define DIP_FMT_SEL			0x014
#define DIP_FMT_CAM_IN			GENMASK(4, 0)
#define DIP_FMT_IMG3O			GENMASK(22, 20)
#define DIP_FMT_PIX_ID			GENMASK(29, 28)
#define DIP_PATH_SEL			0x018
/* NBC and NBC2 output only zeros with 0. SRZ1 1, CRZ 2, NR3D 1, FE 1, RCP2 1 */
#define DIP_PATH_SEL_VAL		0x36040
#define DIP_MISC_SEL			0x01c
#define DIP_MISC_SEL_VAL		0x9110
#define DIP_INT_EN			0x020
/* Bit 31 would make the status registers clear on write, not on read. */
#define DIP_CQ_INT_EN			0x024
#define DIP_CQ_INT_STATUS		0x034
#define DIP_CQ_INT_THR0_DONE		BIT(0)
#define DIP_TDR_CTL			0x050
/* Load the tiles from the table; DIP_TDR_FRAME is for running without it. */
#define DIP_TDR_CTL_TILE_MODE		(BIT(1) | BIT(3))
#define DIP_TDR_FRAME			0x054
/*
 * The blocks that take their words from a tile's table, in table order. The
 * table must hold the words of just these blocks, or the DIP hangs.
 */
#define DIP_TDR_EN			0x058
#define DIP_TDR_EN2			0x05c
#define DIP_TDR_EN_IMGI			BIT_ULL(1)
#define DIP_TDR_EN_LCEI			BIT_ULL(5)
#define DIP_TDR_EN_VIPI			BIT_ULL(6)
#define DIP_TDR_EN_IMG2O		BIT_ULL(11)
#define DIP_TDR_EN_IMG3O		BIT_ULL(13)
#define DIP_TDR_EN_UNP			BIT_ULL(19)
#define DIP_TDR_EN_CRZ			BIT_ULL(32)
#define DIP_TDR_EN_C42			BIT_ULL(40)
/* The blocks of the current tile, bit reversed */
#define DIP_TDR_BLOCKS			0x060
#define DIP_TDR_BLOCKS2			0x064
#define DIP_CQ_THR0_CTL			0x104
#define DIP_CQ_THR0_BASEADDR		0x108
#define DIP_CQ_THR0_DESC_SIZE		0x110
#define DIP_TDRI_BASE_ADDR		0x204
#define DIP_REG_SIZE			0x5000

/* The CAM_IN_FMT of 10-bit Bayer */
#define DIP_CAM_IN_BAYER10		9
/* IMG3O_FMT */
#define DIP_IMG3O_YUYV			0

/* DMA port registers, from the port's base */
#define DIP_DMA_BASE_ADDR		0x00
#define DIP_DMA_OFST_ADDR		0x08
#define DIP_DMA_XSIZE			0x10
#define DIP_DMA_YSIZE			0x14
#define DIP_DMA_STRIDE			0x18
#define DIP_DMA_CROP			0x28
#define DIP_STRIDE_BUS_SIZE		GENMASK(17, 16)
#define DIP_STRIDE_FORMAT		GENMASK(21, 20)
#define DIP_STRIDE_FORMAT_EN		BIT(23)
#define DIP_STRIDE_BUS_SIZE_EN		BIT(24)
#define DIP_IMG2O			0x230
#define DIP_IMG3O			0x290
#define DIP_IMGI			0x400
#define DIP_VIPI			0x490
#define DIP_LCEI			0x580

/* The temporal noise reduction; its tuning starts at 0xa48 */
#define DIP_NR3D			0xa30
#define DIP_NR3D_CTL_VAL		0x00100f00
#define DIP_NR3D_CTL_ON			BIT(4)
#define DIP_NR3D_ON_OFST		0xa34
#define DIP_NR3D_ON_SIZE		0xa38
#define DIP_NR3D_LOAD_WORDS		39

/* The CRZ resizer */
#define DIP_CRZ				0xc10
#define DIP_CRZ_CONTROL			0xc10
#define DIP_CRZ_CTL_EN			(BIT(0) | BIT(1))
#define DIP_CRZ_CTL_HORI_ALGO		GENMASK(6, 5)
#define DIP_CRZ_CTL_VERT_ALGO		GENMASK(8, 7)
#define DIP_CRZ_CTL_HORI_TBL		GENMASK(20, 16)
#define DIP_CRZ_CTL_VERT_TBL		GENMASK(25, 21)
#define DIP_CRZ_IN_IMG			0xc14
#define DIP_CRZ_OUT_IMG			0xc18
#define DIP_CRZ_HORI_STEP		0xc1c
#define DIP_CRZ_VERT_STEP		0xc20
#define DIP_CRZ_WORDS			14

/*
 * CQ descriptors: word 0 is the register offset from 0x15020000, the count
 * less one and the command, word 1 the address of the values. The stock
 * library keeps one slot per block, in a fixed table of 196 slots ended
 * by an end token, and fills the slots it does not use with a dummy write.
 */
#define DIP_CQ_CMD_WRITE		0x40000000
#define DIP_CQ_COUNT			GENMASK(25, 16)
#define DIP_CQ_OFFSET(off)		(0x2000 + (off))
#define DIP_CQ_DUMMY			0x04004184
#define DIP_CQ_END			0x1c000000
#define DIP_CQ_SLOTS			196
#define DIP_CQ_DESC_SIZE		((DIP_CQ_SLOTS + 1) * 8)
#define DIP_CQ_SLOT_TOP			1
#define DIP_CQ_SLOT_TDR			4
#define DIP_CQ_SLOT_TDRI		8
#define DIP_CQ_SLOT_IMG2O		13
#define DIP_CQ_SLOT_IMG3O		21
#define DIP_CQ_SLOT_IMGI		40
#define DIP_CQ_SLOT_VIPI		49
#define DIP_CQ_SLOT_LCEI		64
#define DIP_CQ_SLOT_NR3D		101
#define DIP_CQ_SLOT_CRZ			116

/* Shared memory: shadow registers, CQ descriptors, tile table, LCE grid. */
#define DIP_SHM_SIZE			SZ_64K
#define DIP_SHM_CQ			DIP_REG_SIZE
#define DIP_SHM_TDR			(DIP_SHM_CQ + SZ_4K)
#define DIP_SHM_LCE			(DIP_SHM_SIZE - SZ_4K)
#define DIP_TDR_MAX_WORDS		((DIP_SHM_LCE - DIP_SHM_TDR) / 4)
#define DIP_MAX_TILES			24

#define DIP_MIN_WIDTH			64
#define DIP_MAX_WIDTH			4224
#define DIP_MIN_HEIGHT			80
#define DIP_MAX_HEIGHT			3168

#define DIP_TILE_TIMEOUT_MS		500

enum {
	DIP_NODE_IMGI,
	DIP_NODE_PARAMS,
	DIP_NODE_IMG3O,
	DIP_NODE_IMG2O,
	DIP_NUM_NODES,
};

/* Register words of each block */
enum {
	DIP_OBC2_WORDS = 8,
	DIP_DBS2_WORDS = 7,
	DIP_BNR2_WORDS = 32,
	DIP_RMG2_WORDS = 2,
	DIP_RMM2_WORDS = 9,
	DIP_PGN_WORDS = 6,
	DIP_SL2_WORDS = 10,
	DIP_UDM_WORDS = 19,
	DIP_G2G_WORDS = 8,
	DIP_GGM_WORDS = 289,
	DIP_G2C_WORDS = 13,
	DIP_NBC_WORDS = 292,
	DIP_ANR2_WORDS = 30,
	DIP_CCR_WORDS = 9,
	DIP_BOK_WORDS = 3,
	DIP_PCA_WORDS = 391,
	DIP_SEEE_WORDS = 27,
	DIP_LCE_WORDS = 9,
	DIP_NR3D_WORDS = 31,
};

struct dip_block {
	u16 offset;
	u16 words;
	u8 slot;		/* stock CQ slot */
	u8 yuv;			/* enable bit in YUV_EN, else in RGB_EN */
	u32 en;
	u64 tdr_en;		/* in DIP_TDR_EN2:DIP_TDR_EN */
};

#define DIP_BLOCK(t, o, s, y, e, tdr) \
	[MT6797_DIP_BLK_ ## t] = { .offset = o, .words = DIP_ ## t ## _WORDS, \
				   .slot = s, .yuv = y, .en = e, \
				   .tdr_en = tdr }

/* ANR2, CCR and BOK share the NBC2 enable. */
static const struct dip_block dip_blocks[MT6797_DIP_BLK_NUM] = {
	DIP_BLOCK(OBC2, 0x1e40, 176, 0, DIP_RGB_OBC2, 0),
	DIP_BLOCK(DBS2, 0x1e20, 173, 0, DIP_RGB_DBS2, BIT_ULL(47)),
	DIP_BLOCK(BNR2, 0x1e70, 179, 0, DIP_RGB_BNR2, BIT_ULL(49)),
	DIP_BLOCK(RMG2, 0x1ef0, 182, 0, DIP_RGB_RMG2, BIT_ULL(48)),
	DIP_BLOCK(RMM2, 0x1f10, 185, 0, DIP_RGB_RMM2, BIT_ULL(50)),
	DIP_BLOCK(PGN, 0x720, 73, 0, DIP_RGB_PGN, 0),
	DIP_BLOCK(SL2, 0x740, 76, 0, DIP_RGB_SL2, BIT_ULL(22)),
	DIP_BLOCK(UDM, 0x780, 79, 0, DIP_RGB_UDM, BIT_ULL(20)),
	DIP_BLOCK(G2G, 0x7f0, 82, 0, DIP_RGB_G2G, 0),
	DIP_BLOCK(GGM, 0x1000, 167, 0, DIP_RGB_GGM, 0),
	DIP_BLOCK(G2C, 0x840, 88, 1, DIP_YUV_G2C, BIT_ULL(27)),
	DIP_BLOCK(NBC, 0x4000, 194, 1, DIP_YUV_NBC, BIT_ULL(45)),
	DIP_BLOCK(ANR2, 0xd30, 137, 1, DIP_YUV_NBC2, BIT_ULL(46)),
	DIP_BLOCK(CCR, 0xdb0, 140, 1, DIP_YUV_NBC2, BIT_ULL(46)),
	DIP_BLOCK(BOK, 0xde0, 143, 1, DIP_YUV_NBC2, BIT_ULL(46)),
	DIP_BLOCK(PCA, 0x1800, 170, 1, DIP_YUV_PCA, BIT_ULL(43)),
	DIP_BLOCK(SEEE, 0x990, 98, 1, DIP_YUV_SEEE, BIT_ULL(44)),
	DIP_BLOCK(LCE, 0xec0, 161, 0, DIP_RGB_LCE, BIT_ULL(31)),
	DIP_BLOCK(NR3D, 0xa48, DIP_CQ_SLOT_NR3D, 1, DIP_YUV_NR3D, BIT_ULL(34)),
};

/*
 * NBC, NBC2 and SEEE each take the distance from the lens centre from a copy
 * of SL2 of their own. The copies run whenever their block does, as in the
 * stock library, with the registers of SL2.
 */
static const struct dip_sl2_copy {
	u16 offset;
	u8 slot;		/* stock CQ slot */
	u32 user;		/* enable bit of the block in YUV_EN */
	u32 en;			/* enable bit of the copy in YUV_EN */
	u64 tdr_en;		/* in DIP_TDR_EN2:DIP_TDR_EN */
} dip_sl2_copies[] = {
	{ 0xb30, 104, DIP_YUV_NBC, DIP_YUV_SL2B, BIT_ULL(23) },
	{ 0xb70, 107, DIP_YUV_NBC2, DIP_YUV_SL2C, BIT_ULL(24) },
	{ 0xca0, 128, DIP_YUV_SEEE, DIP_YUV_SL2D, BIT_ULL(25) },
};

/* The blocks that are always on. */
#define DIP_BASE_BLOCKS		(BIT(MT6797_DIP_BLK_UDM) | \
				 BIT(MT6797_DIP_BLK_G2G) | \
				 BIT(MT6797_DIP_BLK_GGM) | \
				 BIT(MT6797_DIP_BLK_G2C))

/* The blocks of the NBC2 stage: it runs with the registers of all three. */
#define DIP_NBC2_BLOCKS		(BIT(MT6797_DIP_BLK_ANR2) | \
				 BIT(MT6797_DIP_BLK_CCR) | \
				 BIT(MT6797_DIP_BLK_BOK))

#define DIP_BLOCK_INFO(t) \
	[MT6797_DIP_BLK_ ## t] = { .size = MT6797_DIP_BLK_SIZE(DIP_ ## t ## _WORDS) }

/* The block sizes, for the parameters validation. */
static const struct v4l2_isp_params_block_type_info
dip_block_info[MT6797_DIP_BLK_NUM] = {
	DIP_BLOCK_INFO(OBC2),
	DIP_BLOCK_INFO(DBS2),
	DIP_BLOCK_INFO(BNR2),
	DIP_BLOCK_INFO(RMG2),
	DIP_BLOCK_INFO(RMM2),
	DIP_BLOCK_INFO(PGN),
	DIP_BLOCK_INFO(SL2),
	DIP_BLOCK_INFO(UDM),
	DIP_BLOCK_INFO(G2G),
	DIP_BLOCK_INFO(GGM),
	DIP_BLOCK_INFO(G2C),
	DIP_BLOCK_INFO(NBC),
	DIP_BLOCK_INFO(ANR2),
	DIP_BLOCK_INFO(CCR),
	DIP_BLOCK_INFO(BOK),
	DIP_BLOCK_INFO(PCA),
	DIP_BLOCK_INFO(SEEE),
	DIP_BLOCK_INFO(NR3D),
	[MT6797_DIP_BLK_LCE] = { .size = sizeof(struct mt6797_dip_lce_block) },
};

/*
 * Registers the stock library sets once when it opens the DIP: CQ thread
 * 0, which the driver uses, and the DMA FIFO thresholds (CON, CON2, CON3)
 * of every port.
 */
static const struct {
	u16 reg;
	u32 val;
} dip_init_regs[] = {
	{ DIP_CQ_THR0_CTL, 0x11 },
	{ DIP_CQ_THR0_DESC_SIZE, DIP_CQ_DESC_SIZE },
	{ 0x41c, 0x80000080 }, { 0x420, 0x00800080 }, { 0x424, 0x00800080 },
	{ 0x44c, 0x80000040 }, { 0x450, 0x00400040 }, { 0x454, 0x00400040 },
	{ 0x47c, 0x80000040 }, { 0x480, 0x00400040 }, { 0x484, 0x00400040 },
	{ 0x5cc, 0x80000020 }, { 0x5d0, 0x00200020 }, { 0x5d4, 0x00200020 },
	{ 0x59c, 0x80000020 }, { 0x5a0, 0x00200020 }, { 0x5a4, 0x00200020 },
	{ 0x4ac, 0x80000080 }, { 0x4b0, 0x00800080 }, { 0x4b4, 0x00800080 },
	{ 0x4dc, 0x80000040 }, { 0x4e0, 0x00400040 }, { 0x4e4, 0x00400040 },
	{ 0x50c, 0x80000040 }, { 0x510, 0x00400040 }, { 0x514, 0x00400040 },
	{ 0x53c, 0x80000020 }, { 0x540, 0x00200020 }, { 0x544, 0x00200020 },
	{ 0x56c, 0x80000020 }, { 0x570, 0x00200020 }, { 0x574, 0x00200020 },
	{ 0x36c, 0x80000040 }, { 0x370, 0x00400040 }, { 0x374, 0x00400040 },
	{ 0x2ac, 0x80000040 }, { 0x2b0, 0x00400040 }, { 0x2b4, 0x00400040 },
	{ 0x2dc, 0x80000020 }, { 0x2e0, 0x00400040 }, { 0x2e4, 0x00400040 },
	{ 0x30c, 0x80000020 }, { 0x310, 0x00400040 }, { 0x314, 0x00400040 },
	{ 0x33c, 0x80000040 }, { 0x340, 0x00400040 }, { 0x344, 0x00400040 },
	{ 0x24c, 0x80000040 }, { 0x250, 0x00400040 }, { 0x254, 0x00400040 },
	{ 0x27c, 0x80000040 }, { 0x280, 0x00400040 }, { 0x284, 0x00400040 },
};

struct dip_format {
	u32 fourcc;
	u32 hw;			/* PIX_ID for IMGI, IMG3O_FMT for IMG3O */
};

static const struct dip_format dip_imgi_formats[] = {
	{ V4L2_PIX_FMT_MTISP_SGRBG10, 2 },
	{ V4L2_PIX_FMT_MTISP_SRGGB10, 3 },
};

/* NV12 would need IMG3BO and its PLNW1 step in the tile generator. */
static const struct dip_format dip_img3o_formats[] = {
	{ V4L2_PIX_FMT_YUYV, DIP_IMG3O_YUYV },
};

static const struct dip_format dip_img2o_formats[] = {
	{ V4L2_PIX_FMT_YUYV, 0 },
};

struct dip_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	/* params only: the validated copy of the buffer */
	struct v4l2_isp_params_buffer *params;
};

struct mt6797_dip;

struct dip_node {
	struct mt6797_dip *dip;
	unsigned int id;
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	struct mutex lock;	/* the video node and its queue */
	struct v4l2_pix_format pix;
	const struct dip_format *fmt;
	struct list_head pending;	/* protected by dip->lock */
	bool streaming;			/* protected by dip->lock */
};

/*
 * Freed with the last reference to v4l2_dev: the bound driver and every open
 * device node hold one.
 */
struct mt6797_dip {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_subdev sd;
	struct media_pad pads[DIP_NUM_NODES];
	struct dip_node nodes[DIP_NUM_NODES];

	spinlock_t lock;		/* the pending lists and streaming */
	struct work_struct work;
	struct completion tile_done;
	u32 sequence;

	/* Shared memory, see DIP_SHM_*. */
	u32 *shm;
	dma_addr_t shm_dma;

	/* Used by the work function only. */
	unsigned long blk_en;		/* the enabled parameter blocks */
	struct v4l2_rect lce;		/* the input in the LCE picture's size */
	struct {			/* the last and the next NR3D frame */
		void *cookie[2];
		dma_addr_t dma[2];
		size_t size;
		unsigned int last;
		bool valid;
	} ref;
	struct mt6797_dip_tile_cfg tile_cfg;
	struct mt6797_dip_tile_info tiles[DIP_MAX_TILES];
};

static u32 dip_imgi_bpl(u32 width)
{
	return ALIGN(DIV_ROUND_UP(width * 10, 8), 8);
}

static u32 *dip_shadow(struct mt6797_dip *dip, u32 reg)
{
	return &dip->shm[reg / 4];
}

static void dip_set(struct mt6797_dip *dip, u32 reg, u32 val)
{
	*dip_shadow(dip, reg) = val;
}

/* Fill CQ slot @slot with a write of @words registers from @reg. */
static void dip_cq_set(u32 *cq, unsigned int slot, u32 reg, u32 words,
		       dma_addr_t vals)
{
	cq[slot * 2] = DIP_CQ_CMD_WRITE |
		       FIELD_PREP(DIP_CQ_COUNT, words - 1) | DIP_CQ_OFFSET(reg);
	cq[slot * 2 + 1] = vals;
}

/*
 * Write a block's registers from the shadow image, and add the block to
 * the CQ list the way the stock library does: the block in its slot, and
 * its first and last register again on their own in the slots around it.
 */
static void dip_load_block(struct mt6797_dip *dip, unsigned int slot,
			   u32 reg, u32 words)
{
	u32 *cq = &dip->shm[DIP_SHM_CQ / 4];
	dma_addr_t vals = dip->shm_dma + reg;
	unsigned int i;

	for (i = 0; i < words; i++)
		writel(dip->shm[reg / 4 + i], dip->base + reg + i * 4);

	dip_cq_set(cq, slot, reg, words, vals);
	if (words > 1) {
		dip_cq_set(cq, slot - 1, reg, 1, vals);
		dip_cq_set(cq, slot + 1, reg + (words - 1) * 4, 1,
			   vals + (words - 1) * 4);
	}
}

static void dip_cq_reset(struct mt6797_dip *dip)
{
	u32 *cq = &dip->shm[DIP_SHM_CQ / 4];
	unsigned int i;

	for (i = 0; i < DIP_CQ_SLOTS; i++) {
		cq[i * 2] = DIP_CQ_DUMMY;
		cq[i * 2 + 1] = 0;
	}
	cq[DIP_CQ_SLOTS * 2] = DIP_CQ_END;
	cq[DIP_CQ_SLOTS * 2 + 1] = 0;
}

static void dip_hw_init(struct mt6797_dip *dip)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dip_init_regs); i++)
		writel(dip_init_regs[i].val, dip->base + dip_init_regs[i].reg);
	/* Status registers clear on read; the CQ thread's end is all we need. */
	writel(0, dip->base + DIP_INT_EN);
	writel(DIP_CQ_INT_THR0_DONE, dip->base + DIP_CQ_INT_EN);
}

static void dip_hw_stop(struct mt6797_dip *dip)
{
	writel(0, dip->base + DIP_DMA_EN);
	writel(0, dip->base + DIP_YUV_EN);
	writel(0, dip->base + DIP_YUV2_EN);
	writel(0, dip->base + DIP_RGB_EN);
}

/* -----------------------------------------------------------------------------
 * Jobs
 */

struct dip_job {
	struct dip_buffer *imgi;
	struct dip_buffer *params;
	struct dip_buffer *out;
	struct dip_node *out_node;
};

struct dip_crz_axis {
	u32 algo;
	u32 step;
	u32 table;
};

/*
 * The stock library's resizer algorithm, coefficient step and filter table
 * for one axis, scaling @in down to @out.
 */
static void dip_crz_axis(u32 in, u32 out, struct dip_crz_axis *a)
{
	static const u32 thresholds[] = {
		0x8000, 0x8e39, 0xa001, 0xb6dc, 0xd556, 0xe8bb, 0x10001,
	};
	unsigned int i;

	if (in < 2 * out) {
		a->algo = 0;
		a->step = div_u64((u64)(in - 1) * 0x8000 + (out - 1) / 2,
				  out - 1);
		a->table = 0x1b;
		for (i = 0; i < ARRAY_SIZE(thresholds); i++)
			if (a->step > thresholds[i])
				a->table = 0x14 + i;
		return;
	}

	a->algo = in <= 64 * out ? 2 : 1;
	a->step = div_u64(((u64)(out - 1) << 20) + in - 2, in - 1);
	a->table = a->algo == 2 ? 0xf : 0;
}

static void dip_crz_get(const struct v4l2_pix_format *in,
			const struct v4l2_pix_format *out,
			struct dip_crz_axis *h, struct dip_crz_axis *v)
{
	dip_crz_axis(in->width, out->width, h);
	dip_crz_axis(in->height, out->height, v);
}

static dma_addr_t dip_buf_addr(struct dip_buffer *buf)
{
	return vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
}

/*
 * The neutral setting of a block that is always on. These are the values the
 * registers have after a reset, but for GGM. The other blocks are cleared,
 * which for ANR2, CCR and BOK, loaded even when off, is the off state.
 */
static void dip_set_default(struct mt6797_dip *dip, unsigned int type)
{
	/* The unit matrix. Word 6 has the number of fraction bits, 9. */
	static const u32 g2g[] = {
		0x00000200, 0x00000000, 0x02000000, 0x00000000, 0x00000000,
		0x00000200, 0x1fbe0409, 0x1ce729ce,
	};
	/* BT.601, full range, no shading */
	static const u32 g2c[] = {
		0x012d0099, 0x0000003a, 0x075607aa, 0x00000100, 0x072a0100,
		0x000007d6, 0x0460003a, 0x0074b740, 0x00000133, 0x079f0a5a,
		0x00000000, 0x03f70080, 0x1ce539ce,
	};
	const struct dip_block *b = &dip_blocks[type];
	u32 *regs = dip_shadow(dip, b->offset);

	memset(regs, 0, b->words * 4);
	switch (type) {
	case MT6797_DIP_BLK_SL2:
		/* No shading; the steps must not be 0, see dip_sl2_copies. */
		regs[4] = 0x08000800;
		break;
	case MT6797_DIP_BLK_UDM:
		regs[14] = 0xf;
		break;
	case MT6797_DIP_BLK_G2G:
		memcpy(regs, g2g, sizeof(g2g));
		break;
	case MT6797_DIP_BLK_GGM:
		/* Bypass the table. */
		regs[288] = 1;
		break;
	case MT6797_DIP_BLK_G2C:
		memcpy(regs, g2c, sizeof(g2c));
		break;
	}
}

static void dip_reset_params(struct mt6797_dip *dip)
{
	unsigned int n;

	dip->blk_en = DIP_BASE_BLOCKS;
	for (n = 0; n < MT6797_DIP_BLK_NUM; n++)
		dip_set_default(dip, n);
}

/* The last three registers come from the tile table. */
static void dip_apply_lce(struct mt6797_dip *dip,
			  const struct mt6797_dip_lce_block *blk)
{
	u32 *regs = dip_shadow(dip, dip_blocks[MT6797_DIP_BLK_LCE].offset);

	dip->lce.left = blk->x;
	dip->lce.top = blk->y;
	dip->lce.width = blk->width;
	dip->lce.height = blk->height;
	regs[0] = 0xfe;
	regs[2] = blk->con;
	regs[4] = 0x20;
	regs[5] = MT6797_DIP_LCE_GRID_W | MT6797_DIP_LCE_GRID_H << 8;
	memcpy(&dip->shm[DIP_SHM_LCE / 4], blk->grid, sizeof(blk->grid));
}

static void dip_apply_params(struct mt6797_dip *dip,
			     const struct v4l2_isp_params_buffer *params)
{
	size_t offset = 0;

	while (offset < params->data_size) {
		const struct mt6797_dip_params_block *blk =
			(const void *)&params->data[offset];
		unsigned int type = blk->header.type;
		const struct dip_block *b = &dip_blocks[type];

		offset += blk->header.size;
		if (blk->header.flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
			dip_set_default(dip, type);
			if (!(DIP_BASE_BLOCKS & BIT(type)))
				__clear_bit(type, &dip->blk_en);
			continue;
		}
		if (type == MT6797_DIP_BLK_LCE)
			dip_apply_lce(dip, (const void *)blk);
		else
			memcpy(dip_shadow(dip, b->offset), blk->regs,
			       b->words * 4);
		__set_bit(type, &dip->blk_en);
	}
}

/*
 * Describe the job to the tile generator. The stock library's
 * configTpipeData() takes the same values from the same registers.
 */
static void dip_fill_tile_cfg(struct mt6797_dip *dip, const struct dip_job *job)
{
	struct mt6797_dip_tile_cfg *c = &dip->tile_cfg;
	const struct dip_node *imgi = &dip->nodes[DIP_NODE_IMGI];
	const struct v4l2_pix_format *out = &job->out_node->pix;
	u32 yuv = *dip_shadow(dip, DIP_YUV_EN);
	u32 rgb = *dip_shadow(dip, DIP_RGB_EN);
	u32 r;

	memset(c, 0, sizeof(*c));

	c->width = imgi->pix.width;
	c->height = imgi->pix.height;
	c->out_width = out->width;
	c->out_height = out->height;
	c->pixel_id = imgi->fmt->hw;
	c->scale = yuv & DIP_YUV_CRZ;
	if (c->scale) {
		struct dip_crz_axis h, v;

		dip_crz_get(&imgi->pix, out, &h, &v);
		c->crz_hori_algo = h.algo;
		c->crz_vert_algo = v.algo;
		c->crz_hori_step = h.step;
	}

	c->dbs2_en = rgb & DIP_RGB_DBS2;
	c->obc2_en = rgb & DIP_RGB_OBC2;
	c->rmg2_en = rgb & DIP_RGB_RMG2;
	c->bnr2_en = rgb & DIP_RGB_BNR2;
	c->rmm2_en = rgb & DIP_RGB_RMM2;
	c->pgn_en = rgb & DIP_RGB_PGN;
	c->sl2_en = rgb & DIP_RGB_SL2;
	c->nbc_en = yuv & DIP_YUV_NBC;
	c->nbc2_en = yuv & DIP_YUV_NBC2;
	c->pca_en = yuv & DIP_YUV_PCA;
	c->seee_en = yuv & DIP_YUV_SEEE;
	c->nr3d_en = yuv & DIP_YUV_NR3D;

	/* iHDR and zHDR */
	if (c->rmg2_en)
		c->rmg2_hdr = *dip_shadow(dip, 0x1ef0) & (BIT(0) | BIT(4));
	r = *dip_shadow(dip, 0x750);
	c->sl2_hrz_comp = r & 0x3fff;
	c->sl2_vrz_comp = (r >> 16) & 0x3fff;
	c->udm_bypass = *dip_shadow(dip, 0x780) & BIT(30);
	r = *dip_shadow(dip, 0x858);
	c->g2c_shade_en = r & BIT(29);
	c->g2c_shade_var = r & 0x3ffff;
	r = *dip_shadow(dip, 0x864);
	c->g2c_shade_xmid = r & 0x3fff;
	c->g2c_shade_ymid = (r >> 16) & 0x3fff;
	r = *dip_shadow(dip, 0x4400);
	c->nbc_filter = r & (BIT(0) | BIT(1));
	c->nbc_scale_mode = (r >> 4) & 3;
	r = *dip_shadow(dip, 0xd30);
	c->nbc2_filter = r & (BIT(0) | BIT(1));
	c->nbc2_scale_mode = (r >> 4) & 3;
	c->nbc2_mode = r & BIT(12);
	c->nbc2_bok = *dip_shadow(dip, 0xde0) & BIT(0);
	c->seee_edge = *dip_shadow(dip, 0x9dc) & 3;
	c->pca_filter = *dip_shadow(dip, 0x1e00) & (BIT(6) | BIT(7));
	c->lce_en = rgb & DIP_RGB_LCE;
	c->lce_x = dip->lce.left;
	c->lce_y = dip->lce.top;
	c->lce_width = dip->lce.width;
	c->lce_height = dip->lce.height;
}

static void dip_dma_set(struct mt6797_dip *dip, u32 port, dma_addr_t addr,
			u32 xsize, u32 ysize, u32 stride)
{
	dip_set(dip, port + DIP_DMA_BASE_ADDR, addr);
	dip_set(dip, port + DIP_DMA_OFST_ADDR, 0);
	dip_set(dip, port + DIP_DMA_XSIZE, xsize - 1);
	dip_set(dip, port + DIP_DMA_YSIZE, ysize - 1);
	dip_set(dip, port + DIP_DMA_STRIDE, stride);
}

/* YUYV: the stock library's format and bus size for its YUY2 format. */
static u32 dip_stride_yuyv(u32 bpl)
{
	return bpl | FIELD_PREP(DIP_STRIDE_BUS_SIZE, 1) |
	       FIELD_PREP(DIP_STRIDE_FORMAT, 1) | DIP_STRIDE_FORMAT_EN |
	       DIP_STRIDE_BUS_SIZE_EN;
}

static void dip_free_refs(struct mt6797_dip *dip)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dip->ref.cookie); i++)
		if (dip->ref.cookie[i])
			dma_free_attrs(dip->dev, dip->ref.size,
				       dip->ref.cookie[i], dip->ref.dma[i],
				       DMA_ATTR_NO_KERNEL_MAPPING);
	memset(&dip->ref, 0, sizeof(dip->ref));
}

/* The input size is fixed while it streams, and with it that of the frames. */
static int dip_alloc_refs(struct mt6797_dip *dip, size_t size)
{
	unsigned int i;

	if (dip->ref.size)
		return 0;
	dip->ref.size = size;
	for (i = 0; i < ARRAY_SIZE(dip->ref.cookie); i++) {
		dip->ref.cookie[i] = dma_alloc_attrs(dip->dev, size,
						     &dip->ref.dma[i], GFP_KERNEL,
						     DMA_ATTR_NO_KERNEL_MAPPING);
		if (!dip->ref.cookie[i] ||
		    upper_32_bits(dip->ref.dma[i] + size)) {
			dip_free_refs(dip);
			return -ENOMEM;
		}
	}
	return 0;
}

/* Build the register image of a job in the shadow; returns the DMA_EN. */
static int dip_setup(struct mt6797_dip *dip, const struct dip_job *job)
{
	const struct dip_node *imgi = &dip->nodes[DIP_NODE_IMGI];
	const struct v4l2_pix_format *in = &imgi->pix;
	const struct v4l2_pix_format *out = &job->out_node->pix;
	dma_addr_t out_addr = dip_buf_addr(job->out);
	u32 yuv = DIP_YUV_C42, rgb = DIP_RGB_UNP;
	u32 dma = DIP_DMA_IMGI;
	unsigned int n;
	u32 fmt;

	for_each_set_bit(n, &dip->blk_en, MT6797_DIP_BLK_NUM) {
		if (dip_blocks[n].yuv)
			yuv |= dip_blocks[n].en;
		else
			rgb |= dip_blocks[n].en;
	}
	for (n = 0; n < ARRAY_SIZE(dip_sl2_copies); n++) {
		const struct dip_sl2_copy *s = &dip_sl2_copies[n];

		if (!(yuv & s->user))
			continue;
		yuv |= s->en;
		memcpy(dip_shadow(dip, s->offset),
		       dip_shadow(dip, dip_blocks[MT6797_DIP_BLK_SL2].offset),
		       DIP_SL2_WORDS * 4);
	}

	fmt = FIELD_PREP(DIP_FMT_CAM_IN, DIP_CAM_IN_BAYER10) |
	      FIELD_PREP(DIP_FMT_PIX_ID, imgi->fmt->hw);

	/* IMGI: 10-bit Bayer is bus size 1 in the stock library. */
	dip_dma_set(dip, DIP_IMGI, dip_buf_addr(job->imgi),
		    DIV_ROUND_UP(in->width * 10, 8), in->height,
		    in->bytesperline | FIELD_PREP(DIP_STRIDE_BUS_SIZE, 1));

	if (rgb & DIP_RGB_LCE) {
		if (dip->lce.left + in->width > dip->lce.width ||
		    dip->lce.top + in->height > dip->lce.height)
			return -EINVAL;
		dip_set(dip, dip_blocks[MT6797_DIP_BLK_LCE].offset + 4,
			mt6797_dip_lce_zoom(MT6797_DIP_LCE_GRID_W,
					    dip->lce.width) |
			mt6797_dip_lce_zoom(MT6797_DIP_LCE_GRID_H,
					    dip->lce.height) << 16);
		dma |= DIP_DMA_LCEI;
		dip_dma_set(dip, DIP_LCEI, dip->shm_dma + DIP_SHM_LCE,
			    MT6797_DIP_LCE_GRID_W, MT6797_DIP_LCE_GRID_H,
			    MT6797_DIP_LCE_GRID_W);
	}

	if (job->out_node->id == DIP_NODE_IMG2O) {
		struct dip_crz_axis h, v;

		/* The resizer scales down by up to 256 times here. */
		if (out->width > in->width || out->height > in->height ||
		    in->width > 256 * out->width ||
		    in->height > 256 * out->height)
			return -EINVAL;
		dip_crz_get(in, out, &h, &v);
		dip_set(dip, DIP_CRZ_CONTROL, DIP_CRZ_CTL_EN |
			FIELD_PREP(DIP_CRZ_CTL_HORI_ALGO, h.algo) |
			FIELD_PREP(DIP_CRZ_CTL_VERT_ALGO, v.algo) |
			FIELD_PREP(DIP_CRZ_CTL_HORI_TBL, h.table) |
			FIELD_PREP(DIP_CRZ_CTL_VERT_TBL, v.table));
		dip_set(dip, DIP_CRZ_IN_IMG, in->width | in->height << 16);
		dip_set(dip, DIP_CRZ_OUT_IMG, out->width | out->height << 16);
		dip_set(dip, DIP_CRZ_HORI_STEP, h.step);
		dip_set(dip, DIP_CRZ_VERT_STEP, v.step);
		/* Full frame: the luma and chroma offsets stay zero. */
		yuv |= DIP_YUV_CRZ;
		dma |= DIP_DMA_IMG2O;
		dip_dma_set(dip, DIP_IMG2O, out_addr, out->width * 2,
			    out->height, dip_stride_yuyv(out->bytesperline));
		dip_set(dip, DIP_IMG2O + DIP_DMA_CROP, 0);

		if (yuv & DIP_YUV_NR3D &&
		    dip_alloc_refs(dip, in->width * 2 * in->height))
			yuv &= ~DIP_YUV_NR3D;
		if (yuv & DIP_YUV_NR3D) {
			u32 bpl = in->width * 2;

			/* Without a last frame it only writes the next one. */
			dip_set(dip, DIP_NR3D, DIP_NR3D_CTL_VAL |
				(dip->ref.valid ? DIP_NR3D_CTL_ON : 0));
			dip_set(dip, DIP_NR3D_ON_OFST, 0);
			dip_set(dip, DIP_NR3D_ON_SIZE,
				in->width | in->height << 16);
			dma |= DIP_DMA_VIPI | DIP_DMA_IMG3O;
			dip_dma_set(dip, DIP_VIPI, dip->ref.dma[dip->ref.last],
				    bpl, in->height, dip_stride_yuyv(bpl));
			dip_dma_set(dip, DIP_IMG3O, dip->ref.dma[!dip->ref.last],
				    bpl, in->height, dip_stride_yuyv(bpl));
			dip_set(dip, DIP_IMG3O + DIP_DMA_CROP, 0);
		}
	} else {
		if (out->width != in->width || out->height != in->height)
			return -EINVAL;
		yuv &= ~DIP_YUV_NR3D;
		dma |= DIP_DMA_IMG3O;
		fmt |= FIELD_PREP(DIP_FMT_IMG3O, job->out_node->fmt->hw);
		dip_dma_set(dip, DIP_IMG3O, out_addr, out->width * 2,
			    out->height, dip_stride_yuyv(out->bytesperline));
		dip_set(dip, DIP_IMG3O + DIP_DMA_CROP, 0);
	}

	dip_set(dip, DIP_YUV_EN, yuv);
	dip_set(dip, DIP_YUV2_EN, 0);
	dip_set(dip, DIP_RGB_EN, rgb);
	dip_set(dip, DIP_DMA_EN, dma);
	dip_set(dip, DIP_FMT_SEL, fmt);
	dip_set(dip, DIP_PATH_SEL, DIP_PATH_SEL_VAL);
	dip_set(dip, DIP_MISC_SEL, DIP_MISC_SEL_VAL);

	return 0;
}

/* The blocks whose words mt6797_dip_tile_build() puts in the table. */
static u64 dip_tdr_en(struct mt6797_dip *dip)
{
	u32 dma = *dip_shadow(dip, DIP_DMA_EN);
	u64 en = DIP_TDR_EN_IMGI | DIP_TDR_EN_UNP | DIP_TDR_EN_C42;
	unsigned int n;

	if (dma & DIP_DMA_LCEI)
		en |= DIP_TDR_EN_LCEI;
	if (dma & DIP_DMA_VIPI)
		en |= DIP_TDR_EN_VIPI;
	if (dma & DIP_DMA_IMG2O)
		en |= DIP_TDR_EN_IMG2O;
	if (dma & DIP_DMA_IMG3O)
		en |= DIP_TDR_EN_IMG3O;
	if (*dip_shadow(dip, DIP_YUV_EN) & DIP_YUV_CRZ)
		en |= DIP_TDR_EN_CRZ;
	for_each_set_bit(n, &dip->blk_en, MT6797_DIP_BLK_NUM)
		if (n != MT6797_DIP_BLK_NR3D || dma & DIP_DMA_VIPI)
			en |= dip_blocks[n].tdr_en;
	for (n = 0; n < ARRAY_SIZE(dip_sl2_copies); n++)
		if (*dip_shadow(dip, DIP_YUV_EN) & dip_sl2_copies[n].en)
			en |= dip_sl2_copies[n].tdr_en;
	return en;
}

/* Write the register image and the CQ list for the frame. */
static void dip_load(struct mt6797_dip *dip)
{
	u32 yuv = *dip_shadow(dip, DIP_YUV_EN);
	u32 dma = *dip_shadow(dip, DIP_DMA_EN);
	unsigned long blocks = dip->blk_en;
	unsigned int i;
	u64 tdr_en;

	dip_cq_reset(dip);

	/* Load the off state of the ones that are off, too. */
	if (blocks & DIP_NBC2_BLOCKS)
		blocks |= DIP_NBC2_BLOCKS;
	for_each_set_bit(i, &blocks, MT6797_DIP_BLK_NUM) {
		const struct dip_block *b = &dip_blocks[i];

		if (i == MT6797_DIP_BLK_NR3D)
			continue;
		dip_load_block(dip, b->slot, b->offset, b->words);
	}
	for (i = 0; i < ARRAY_SIZE(dip_sl2_copies); i++)
		if (yuv & dip_sl2_copies[i].en)
			dip_load_block(dip, dip_sl2_copies[i].slot,
				       dip_sl2_copies[i].offset, DIP_SL2_WORDS);
	if (yuv & DIP_YUV_CRZ)
		dip_load_block(dip, DIP_CQ_SLOT_CRZ, DIP_CRZ, DIP_CRZ_WORDS);

	dip_load_block(dip, DIP_CQ_SLOT_IMGI, DIP_IMGI, 7);
	if (dma & DIP_DMA_VIPI) {
		dip_load_block(dip, DIP_CQ_SLOT_VIPI, DIP_VIPI, 7);
		dip_load_block(dip, DIP_CQ_SLOT_NR3D, DIP_NR3D,
			       DIP_NR3D_LOAD_WORDS);
	}
	if (dma & DIP_DMA_LCEI)
		dip_load_block(dip, DIP_CQ_SLOT_LCEI, DIP_LCEI, 7);
	if (dma & DIP_DMA_IMG2O) {
		dip_load_block(dip, DIP_CQ_SLOT_IMG2O, DIP_IMG2O, 7);
		writel(0, dip->base + DIP_IMG2O + DIP_DMA_CROP);
	}
	if (dma & DIP_DMA_IMG3O) {
		dip_load_block(dip, DIP_CQ_SLOT_IMG3O, DIP_IMG3O, 7);
		writel(0, dip->base + DIP_IMG3O + DIP_DMA_CROP);
	}

	tdr_en = dip_tdr_en(dip);
	dip_set(dip, DIP_TDR_CTL, DIP_TDR_CTL_TILE_MODE);
	dip_set(dip, DIP_TDR_FRAME, 0);
	dip_set(dip, DIP_TDR_EN, lower_32_bits(tdr_en));
	dip_set(dip, DIP_TDR_EN2, upper_32_bits(tdr_en));
	dip_load_block(dip, DIP_CQ_SLOT_TDR, DIP_TDR_CTL, 4);
	dip_load_block(dip, DIP_CQ_SLOT_TOP, DIP_YUV_EN, 7);

	writel(dip->shm_dma + DIP_SHM_CQ, dip->base + DIP_CQ_THR0_BASEADDR);
}

static int dip_run_tile(struct mt6797_dip *dip, unsigned int t)
{
	dma_addr_t tdr = dip->shm_dma + DIP_SHM_TDR + dip->tiles[t].word * 4;
	u32 val;

	dip_set(dip, DIP_TDRI_BASE_ADDR, tdr);
	dip_set(dip, DIP_TDRI_BASE_ADDR + 4, 0);
	dip_set(dip, DIP_TDRI_BASE_ADDR + 8, 0);
	dip_load_block(dip, DIP_CQ_SLOT_TDRI, DIP_TDRI_BASE_ADDR, 3);

	reinit_completion(&dip->tile_done);
	writel(DIP_START_CQ_THR0, dip->base + DIP_START);
	if (!wait_for_completion_timeout(&dip->tile_done,
					 msecs_to_jiffies(DIP_TILE_TIMEOUT_MS)))
		return -ETIMEDOUT;

	/* START clears about when the interrupt comes. */
	return readl_poll_timeout(dip->base + DIP_START, val,
				  !(val & DIP_START_CQ_THR0), 10, 1000);
}

static void dip_reset(struct mt6797_dip *dip)
{
	dev_err(dip->dev, "tile timed out: START %#x, tile blocks %#x %#x\n",
		readl(dip->base + DIP_START),
		readl(dip->base + DIP_TDR_BLOCKS),
		readl(dip->base + DIP_TDR_BLOCKS2));

	/*
	 * No DIP reset is known: the stock library only dumps the registers
	 * when a frame hangs. Stop every block and DMA, and power the DIP
	 * down; the next job powers it up and loads it again.
	 */
	dip_hw_stop(dip);
	pm_runtime_put_sync_suspend(dip->dev);
	pm_runtime_get_noresume(dip->dev);
}

static int dip_run_job(struct mt6797_dip *dip, const struct dip_job *job)
{
	unsigned int nwords, ntiles, t;
	int ret;

	if (job->params)
		dip_apply_params(dip, job->params->params);

	ret = dip_setup(dip, job);
	if (ret)
		return ret;

	dip_fill_tile_cfg(dip, job);
	ret = mt6797_dip_tile_build(&dip->tile_cfg, &dip->shm[DIP_SHM_TDR / 4],
				    DIP_TDR_MAX_WORDS, dip->tiles,
				    ARRAY_SIZE(dip->tiles), &nwords, &ntiles);
	if (ret) {
		dev_dbg(dip->dev, "no tile table for the job: %d\n", ret);
		return ret;
	}

	ret = pm_runtime_resume_and_get(dip->dev);
	if (ret)
		return ret;

	dip_load(dip);
	for (t = 0; t < ntiles; t++) {
		ret = dip_run_tile(dip, t);
		if (ret) {
			dip_reset(dip);
			break;
		}
	}

	dip->ref.valid = !ret && *dip_shadow(dip, DIP_YUV_EN) & DIP_YUV_NR3D;
	if (dip->ref.valid)
		dip->ref.last ^= 1;

	dev_dbg(dip->dev, "frame %u: %u tiles, %u words\n", dip->sequence,
		ntiles, nwords);

	pm_runtime_mark_last_busy(dip->dev);
	pm_runtime_put_autosuspend(dip->dev);
	return ret;
}

static struct dip_buffer *dip_first(struct dip_node *node)
{
	return list_first_entry_or_null(&node->pending, struct dip_buffer,
					list);
}

/* Take the next job's buffers, if there is a job to run. */
static bool dip_get_job(struct mt6797_dip *dip, struct dip_job *job)
{
	struct dip_node *imgi = &dip->nodes[DIP_NODE_IMGI];
	struct dip_node *params = &dip->nodes[DIP_NODE_PARAMS];
	struct dip_node *out = NULL;
	unsigned int n;

	guard(spinlock_irq)(&dip->lock);

	for (n = DIP_NODE_IMG3O; n < DIP_NUM_NODES; n++)
		if (dip->nodes[n].streaming)
			out = &dip->nodes[n];
	if (!imgi->streaming || !out || !dip_first(imgi) || !dip_first(out))
		return false;

	job->out_node = out;
	job->imgi = dip_first(imgi);
	job->out = dip_first(out);
	list_del(&job->imgi->list);
	list_del(&job->out->list);
	/* A parameters buffer applies to the next frame; none is needed. */
	job->params = params->streaming ? dip_first(params) : NULL;
	if (job->params)
		list_del(&job->params->list);
	return true;
}

static void dip_work(struct work_struct *work)
{
	struct mt6797_dip *dip = container_of(work, struct mt6797_dip, work);
	enum vb2_buffer_state state;
	struct dip_job job;

	while (dip_get_job(dip, &job)) {
		state = dip_run_job(dip, &job) ? VB2_BUF_STATE_ERROR :
						 VB2_BUF_STATE_DONE;

		job.out->vb.vb2_buf.timestamp = job.imgi->vb.vb2_buf.timestamp;
		job.out->vb.sequence = dip->sequence;
		job.imgi->vb.sequence = dip->sequence;
		dip->sequence++;
		if (job.params) {
			job.params->vb.sequence = job.imgi->vb.sequence;
			vb2_buffer_done(&job.params->vb.vb2_buf, state);
		}
		vb2_buffer_done(&job.imgi->vb.vb2_buf, state);
		vb2_buffer_done(&job.out->vb.vb2_buf, state);
	}
}

static irqreturn_t dip_irq(int irq, void *data)
{
	struct mt6797_dip *dip = data;

	/* Read to clear. */
	if (!(readl(dip->base + DIP_CQ_INT_STATUS) & DIP_CQ_INT_THR0_DONE))
		return IRQ_NONE;

	complete(&dip->tile_done);
	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * Video nodes
 */

static bool dip_is_meta(const struct dip_node *node)
{
	return node->id == DIP_NODE_PARAMS;
}

static void dip_formats(const struct dip_node *node,
			const struct dip_format **fmts, unsigned int *num)
{
	switch (node->id) {
	case DIP_NODE_IMGI:
		*fmts = dip_imgi_formats;
		*num = ARRAY_SIZE(dip_imgi_formats);
		break;
	case DIP_NODE_IMG3O:
		*fmts = dip_img3o_formats;
		*num = ARRAY_SIZE(dip_img3o_formats);
		break;
	default:
		*fmts = dip_img2o_formats;
		*num = ARRAY_SIZE(dip_img2o_formats);
		break;
	}
}

static const struct dip_format *dip_find_format(const struct dip_node *node,
						u32 fourcc)
{
	const struct dip_format *fmts;
	unsigned int n, i;

	dip_formats(node, &fmts, &n);
	for (i = 0; i < n; i++)
		if (fmts[i].fourcc == fourcc)
			return &fmts[i];
	return &fmts[0];
}

static void dip_fill_fmt(const struct dip_node *node,
			 struct v4l2_pix_format *pix)
{
	const struct dip_format *fmt = dip_find_format(node, pix->pixelformat);

	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->height = clamp_t(u32, ALIGN_DOWN(pix->height, 2), DIP_MIN_HEIGHT,
			      DIP_MAX_HEIGHT);
	if (node->id == DIP_NODE_IMGI) {
		pix->width = clamp_t(u32, ALIGN_DOWN(pix->width, 4),
				     DIP_MIN_WIDTH, DIP_MAX_WIDTH);
		pix->bytesperline = dip_imgi_bpl(pix->width);
		pix->sizeimage = pix->bytesperline * pix->height;
		pix->colorspace = V4L2_COLORSPACE_RAW;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
		return;
	}

	pix->width = clamp_t(u32, ALIGN_DOWN(pix->width, 2), DIP_MIN_WIDTH,
			     DIP_MAX_WIDTH);
	pix->bytesperline = ALIGN(pix->width * 2, 16);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_SRGB;
}

static u32 dip_size(const struct dip_node *node)
{
	return dip_is_meta(node) ?
	       v4l2_isp_buffer_size(MT6797_DIP_PARAMS_MAX_SIZE) :
	       node->pix.sizeimage;
}

static int dip_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
			   unsigned int *num_planes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct dip_node *node = vb2_get_drv_priv(q);
	u32 size = dip_size(node);

	if (*num_planes)
		return sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;
	return 0;
}

static int dip_buf_init(struct vb2_buffer *vb)
{
	struct dip_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct dip_buffer *buf = container_of(to_vb2_v4l2_buffer(vb),
					      struct dip_buffer, vb);

	if (!dip_is_meta(node))
		return 0;

	buf->params = kvmalloc(dip_size(node), GFP_KERNEL);
	return buf->params ? 0 : -ENOMEM;
}

static void dip_buf_cleanup(struct vb2_buffer *vb)
{
	struct dip_buffer *buf = container_of(to_vb2_v4l2_buffer(vb),
					      struct dip_buffer, vb);

	kvfree(buf->params);
	buf->params = NULL;
}

static int dip_buf_prepare(struct vb2_buffer *vb)
{
	struct dip_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct mt6797_dip *dip = node->dip;
	struct dip_buffer *buf = container_of(to_vb2_v4l2_buffer(vb),
					      struct dip_buffer, vb);
	u32 size = dip_size(node);
	int ret;

	if (dip_is_meta(node)) {
		ret = v4l2_isp_params_validate_buffer_size(dip->dev, vb, size);
		if (ret)
			return ret;
		memcpy(buf->params, vb2_plane_vaddr(vb, 0),
		       vb2_get_plane_payload(vb, 0));
		return v4l2_isp_params_validate_buffer(dip->dev, vb,
						       buf->params,
						       dip_block_info,
						       ARRAY_SIZE(dip_block_info));
	}

	buf->vb.field = V4L2_FIELD_NONE;
	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	/* The DMA address registers are 32 bits wide. */
	if (upper_32_bits(vb2_dma_contig_plane_dma_addr(vb, 0) + size))
		return -EINVAL;
	if (node->id == DIP_NODE_IMGI)
		return vb2_get_plane_payload(vb, 0) < size ? -EINVAL : 0;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void dip_buf_queue(struct vb2_buffer *vb)
{
	struct dip_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct mt6797_dip *dip = node->dip;
	struct dip_buffer *buf = container_of(to_vb2_v4l2_buffer(vb),
					      struct dip_buffer, vb);

	spin_lock_irq(&dip->lock);
	list_add_tail(&buf->list, &node->pending);
	spin_unlock_irq(&dip->lock);

	queue_work(system_dfl_wq, &dip->work);
}

static void dip_return_buffers(struct dip_node *node,
			       enum vb2_buffer_state state)
{
	struct mt6797_dip *dip = node->dip;
	struct dip_buffer *buf, *tmp;
	LIST_HEAD(buffers);

	spin_lock_irq(&dip->lock);
	list_splice_tail_init(&node->pending, &buffers);
	spin_unlock_irq(&dip->lock);

	list_for_each_entry_safe(buf, tmp, &buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int dip_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct dip_node *node = vb2_get_drv_priv(q);
	struct mt6797_dip *dip = node->dip;
	struct dip_node *other = NULL;

	if (node->id == DIP_NODE_IMG3O)
		other = &dip->nodes[DIP_NODE_IMG2O];
	else if (node->id == DIP_NODE_IMG2O)
		other = &dip->nodes[DIP_NODE_IMG3O];

	spin_lock_irq(&dip->lock);
	/*
	 * One output at a time: the stock tile calculator refuses IMG3O and
	 * IMG2O together at different sizes.
	 */
	if (other && other->streaming) {
		spin_unlock_irq(&dip->lock);
		dip_return_buffers(node, VB2_BUF_STATE_QUEUED);
		return -EBUSY;
	}
	/*
	 * A new stream of input frames starts with the default parameters, not with
	 * what the last one, maybe another process, left behind. No job runs
	 * before the input node streams.
	 */
	if (node->id == DIP_NODE_IMGI) {
		dip->sequence = 0;
		dip_reset_params(dip);
	}
	node->streaming = true;
	spin_unlock_irq(&dip->lock);

	queue_work(system_dfl_wq, &dip->work);
	return 0;
}

static void dip_stop_streaming(struct vb2_queue *q)
{
	struct dip_node *node = vb2_get_drv_priv(q);
	struct mt6797_dip *dip = node->dip;

	spin_lock_irq(&dip->lock);
	node->streaming = false;
	spin_unlock_irq(&dip->lock);

	/* A job holding this node's buffers runs to its end or timeout. */
	flush_work(&dip->work);
	if (node->id == DIP_NODE_IMGI)
		dip_free_refs(dip);
	dip_return_buffers(node, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops dip_vb2_ops = {
	.queue_setup = dip_queue_setup,
	.buf_init = dip_buf_init,
	.buf_cleanup = dip_buf_cleanup,
	.buf_prepare = dip_buf_prepare,
	.buf_queue = dip_buf_queue,
	.start_streaming = dip_start_streaming,
	.stop_streaming = dip_stop_streaming,
};

static int dip_querycap(struct file *file, void *fh,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mt6797-dip", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6797 ISP pass 2", sizeof(cap->card));
	return 0;
}

static int dip_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct dip_node *node = video_drvdata(file);
	const struct dip_format *fmts;
	unsigned int n;

	/* The DIP works from memory to memory: its pads have no bus format. */
	if (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_FIXED)
		return -EINVAL;

	dip_formats(node, &fmts, &n);
	if (f->index >= n)
		return -EINVAL;
	f->pixelformat = fmts[f->index].fourcc;
	return 0;
}

static int dip_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct dip_node *node = video_drvdata(file);

	f->fmt.pix = node->pix;
	return 0;
}

static int dip_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	dip_fill_fmt(video_drvdata(file), &f->fmt.pix);
	return 0;
}

static int dip_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct dip_node *node = video_drvdata(file);

	if (vb2_is_busy(&node->queue))
		return -EBUSY;

	dip_fill_fmt(node, &f->fmt.pix);
	node->pix = f->fmt.pix;
	node->fmt = dip_find_format(node, node->pix.pixelformat);
	return 0;
}

static int dip_enum_framesizes(struct file *file, void *fh,
			       struct v4l2_frmsizeenum *fs)
{
	struct dip_node *node = video_drvdata(file);

	if (fs->index ||
	    dip_find_format(node, fs->pixel_format)->fourcc != fs->pixel_format)
		return -EINVAL;

	fs->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fs->stepwise.min_width = DIP_MIN_WIDTH;
	fs->stepwise.max_width = DIP_MAX_WIDTH;
	fs->stepwise.step_width = node->id == DIP_NODE_IMGI ? 4 : 2;
	fs->stepwise.min_height = DIP_MIN_HEIGHT;
	fs->stepwise.max_height = DIP_MAX_HEIGHT;
	fs->stepwise.step_height = 2;
	return 0;
}

static int dip_enum_fmt_meta(struct file *file, void *fh,
			     struct v4l2_fmtdesc *f)
{
	if (f->index || (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_METADATA_FIXED))
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_MT6797_DIP_PARAMS;
	return 0;
}

static int dip_g_fmt_meta(struct file *file, void *fh, struct v4l2_format *f)
{
	struct dip_node *node = video_drvdata(file);

	f->fmt.meta.dataformat = V4L2_META_FMT_MT6797_DIP_PARAMS;
	f->fmt.meta.buffersize = dip_size(node);
	return 0;
}

#define DIP_VB2_IOCTLS \
	.vidioc_reqbufs = vb2_ioctl_reqbufs, \
	.vidioc_create_bufs = vb2_ioctl_create_bufs, \
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf, \
	.vidioc_querybuf = vb2_ioctl_querybuf, \
	.vidioc_qbuf = vb2_ioctl_qbuf, \
	.vidioc_expbuf = vb2_ioctl_expbuf, \
	.vidioc_dqbuf = vb2_ioctl_dqbuf, \
	.vidioc_streamon = vb2_ioctl_streamon, \
	.vidioc_streamoff = vb2_ioctl_streamoff

static const struct v4l2_ioctl_ops dip_out_ioctl_ops = {
	.vidioc_querycap = dip_querycap,
	.vidioc_enum_fmt_vid_out = dip_enum_fmt,
	.vidioc_g_fmt_vid_out = dip_g_fmt,
	.vidioc_try_fmt_vid_out = dip_try_fmt,
	.vidioc_s_fmt_vid_out = dip_s_fmt,
	.vidioc_enum_framesizes = dip_enum_framesizes,
	DIP_VB2_IOCTLS,
};

static const struct v4l2_ioctl_ops dip_cap_ioctl_ops = {
	.vidioc_querycap = dip_querycap,
	.vidioc_enum_fmt_vid_cap = dip_enum_fmt,
	.vidioc_g_fmt_vid_cap = dip_g_fmt,
	.vidioc_try_fmt_vid_cap = dip_try_fmt,
	.vidioc_s_fmt_vid_cap = dip_s_fmt,
	.vidioc_enum_framesizes = dip_enum_framesizes,
	DIP_VB2_IOCTLS,
};

static const struct v4l2_ioctl_ops dip_meta_ioctl_ops = {
	.vidioc_querycap = dip_querycap,
	.vidioc_enum_fmt_meta_out = dip_enum_fmt_meta,
	.vidioc_g_fmt_meta_out = dip_g_fmt_meta,
	.vidioc_try_fmt_meta_out = dip_g_fmt_meta,
	.vidioc_s_fmt_meta_out = dip_g_fmt_meta,
	DIP_VB2_IOCTLS,
};

static const struct v4l2_file_operations dip_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

static const char * const dip_node_names[DIP_NUM_NODES] = {
	"imgi", "params", "img3o", "img2o",
};

static int dip_register_node(struct mt6797_dip *dip, unsigned int id)
{
	struct dip_node *node = &dip->nodes[id];
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	bool output = id <= DIP_NODE_PARAMS;
	int ret;

	node->dip = dip;
	node->id = id;
	INIT_LIST_HEAD(&node->pending);
	mutex_init(&node->lock);

	if (!dip_is_meta(node)) {
		node->pix.width = 2592;
		node->pix.height = 1944;
		dip_fill_fmt(node, &node->pix);
		node->fmt = dip_find_format(node, node->pix.pixelformat);
	}

	if (dip_is_meta(node))
		q->type = V4L2_BUF_TYPE_META_OUTPUT;
	else
		q->type = output ? V4L2_BUF_TYPE_VIDEO_OUTPUT :
				   V4L2_BUF_TYPE_VIDEO_CAPTURE;
	/* Parameters are read by the CPU: no DMABUF there. */
	q->io_modes = dip_is_meta(node) ? VB2_MMAP : VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->buf_struct_size = sizeof(struct dip_buffer);
	q->ops = &dip_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &node->lock;
	q->dev = dip->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	node->pad.flags = output ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		goto err_queue;

	snprintf(vdev->name, sizeof(vdev->name), "mt6797-dip %s",
		 dip_node_names[id]);
	vdev->fops = &dip_fops;
	if (dip_is_meta(node))
		vdev->ioctl_ops = &dip_meta_ioctl_ops;
	else
		vdev->ioctl_ops = output ? &dip_out_ioctl_ops :
					   &dip_cap_ioctl_ops;
	vdev->v4l2_dev = &dip->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &node->lock;
	vdev->release = video_device_release_empty;
	vdev->vfl_dir = output ? VFL_DIR_TX : VFL_DIR_RX;
	if (dip_is_meta(node))
		vdev->device_caps = V4L2_CAP_META_OUTPUT;
	else
		vdev->device_caps = output ? V4L2_CAP_VIDEO_OUTPUT :
					     V4L2_CAP_VIDEO_CAPTURE;
	vdev->device_caps |= V4L2_CAP_STREAMING | V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, node);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_queue;

	if (output)
		ret = media_create_pad_link(&vdev->entity, 0, &dip->sd.entity,
					    id, MEDIA_LNK_FL_ENABLED |
					    MEDIA_LNK_FL_IMMUTABLE);
	else
		ret = media_create_pad_link(&dip->sd.entity, id, &vdev->entity,
					    0, MEDIA_LNK_FL_ENABLED |
					    MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		goto err_unregister;
	return 0;

err_unregister:
	vb2_video_unregister_device(vdev);
	return ret;
err_queue:
	vb2_queue_release(q);
	return ret;
}

static void dip_unregister_nodes(struct mt6797_dip *dip)
{
	unsigned int n;

	for (n = 0; n < DIP_NUM_NODES; n++)
		vb2_video_unregister_device(&dip->nodes[n].vdev);
}

/* -----------------------------------------------------------------------------
 * Driver
 */

static const struct v4l2_subdev_ops dip_subdev_ops = {};

static int dip_runtime_suspend(struct device *dev)
{
	struct mt6797_dip *dip = dev_get_drvdata(dev);

	disable_irq(dip->irq);
	clk_disable_unprepare(dip->clk);
	return 0;
}

static int dip_runtime_resume(struct device *dev)
{
	struct mt6797_dip *dip = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(dip->clk);
	if (ret)
		return ret;
	dip_hw_init(dip);
	enable_irq(dip->irq);
	return 0;
}

/* Nothing holds a job across a system sleep: refuse one while streaming. */
static int dip_prepare(struct device *dev)
{
	struct mt6797_dip *dip = dev_get_drvdata(dev);
	unsigned int n;

	for (n = 0; n < DIP_NUM_NODES; n++)
		if (dip->nodes[n].streaming)
			return -EBUSY;
	return 0;
}

static const struct dev_pm_ops dip_pm_ops = {
	RUNTIME_PM_OPS(dip_runtime_suspend, dip_runtime_resume, NULL)
	.prepare = pm_sleep_ptr(dip_prepare),
	/* Autosuspend may leave the device active when the system sleeps. */
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static void dip_release(struct v4l2_device *v4l2_dev)
{
	struct mt6797_dip *dip = container_of(v4l2_dev, struct mt6797_dip,
					      v4l2_dev);
	unsigned int n;

	for (n = 0; n < DIP_NUM_NODES; n++) {
		media_entity_cleanup(&dip->nodes[n].vdev.entity);
		mutex_destroy(&dip->nodes[n].lock);
	}
	media_entity_cleanup(&dip->sd.entity);
	media_device_cleanup(&dip->mdev);
	kfree(dip);
}

static void dip_put(void *data)
{
	struct mt6797_dip *dip = data;

	v4l2_device_unregister(&dip->v4l2_dev);
	v4l2_device_put(&dip->v4l2_dev);
}

static int dip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_dip *dip;
	unsigned int n;
	int ret;

	/* Without the M4U, the DMA would use IOVAs as physical addresses. */
	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the IOMMU\n");

	/* Not devm: a device node can stay open after the driver is unbound. */
	dip = kzalloc_obj(*dip);
	if (!dip)
		return -ENOMEM;

	dip->dev = dev;
	spin_lock_init(&dip->lock);
	init_completion(&dip->tile_done);
	INIT_WORK(&dip->work, dip_work);
	platform_set_drvdata(pdev, dip);

	dip->mdev.dev = dev;
	strscpy(dip->mdev.model, "mt6797-dip", sizeof(dip->mdev.model));
	media_device_init(&dip->mdev);
	dip->v4l2_dev.mdev = &dip->mdev;
	dip->v4l2_dev.release = dip_release;
	ret = v4l2_device_register(dev, &dip->v4l2_dev);
	if (ret) {
		media_device_cleanup(&dip->mdev);
		kfree(dip);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, dip_put, dip);
	if (ret)
		return ret;

	dip->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dip->base))
		return PTR_ERR(dip->base);

	dip->clk = devm_clk_get(dev, "dip");
	if (IS_ERR(dip->clk))
		return dev_err_probe(dev, PTR_ERR(dip->clk),
				     "failed to get the clock\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, DMA_BIT_MASK(32));

	dip->shm = dmam_alloc_coherent(dev, DIP_SHM_SIZE, &dip->shm_dma,
				       GFP_KERNEL);
	if (!dip->shm)
		return -ENOMEM;

	dip->irq = platform_get_irq(pdev, 0);
	if (dip->irq < 0)
		return dip->irq;
	/* Only read the status registers while the DIP is powered. */
	ret = devm_request_irq(dev, dip->irq, dip_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), dip);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	v4l2_subdev_init(&dip->sd, &dip_subdev_ops);
	dip->sd.dev = dev;
	dip->sd.owner = THIS_MODULE;
	dip->sd.entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	strscpy(dip->sd.name, "mt6797-dip", sizeof(dip->sd.name));
	dip->pads[DIP_NODE_IMGI].flags = MEDIA_PAD_FL_SINK;
	dip->pads[DIP_NODE_PARAMS].flags = MEDIA_PAD_FL_SINK;
	dip->pads[DIP_NODE_IMG3O].flags = MEDIA_PAD_FL_SOURCE;
	dip->pads[DIP_NODE_IMG2O].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&dip->sd.entity, DIP_NUM_NODES, dip->pads);
	if (ret)
		return ret;
	ret = v4l2_device_register_subdev(&dip->v4l2_dev, &dip->sd);
	if (ret)
		return ret;

	for (n = 0; n < DIP_NUM_NODES; n++) {
		ret = dip_register_node(dip, n);
		if (ret)
			goto err_nodes;
	}

	ret = media_device_register(&dip->mdev);
	if (ret)
		goto err_nodes;
	return 0;

err_nodes:
	dip_unregister_nodes(dip);
	return ret;
}

static void dip_remove(struct platform_device *pdev)
{
	struct mt6797_dip *dip = platform_get_drvdata(pdev);

	media_device_unregister(&dip->mdev);
	dip_unregister_nodes(dip);
	cancel_work_sync(&dip->work);
}

static const struct of_device_id dip_of_match[] = {
	{ .compatible = "mediatek,mt6797-dip" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, dip_of_match);

static struct platform_driver dip_driver = {
	.probe = dip_probe,
	.remove = dip_remove,
	.driver = {
		.name = "mt6797-dip",
		.of_match_table = dip_of_match,
		.pm = pm_ptr(&dip_pm_ops),
	},
};
module_platform_driver(dip_driver);

MODULE_DESCRIPTION("MediaTek MT6797 ISP pass 2 (DIP)");
MODULE_LICENSE("GPL");
