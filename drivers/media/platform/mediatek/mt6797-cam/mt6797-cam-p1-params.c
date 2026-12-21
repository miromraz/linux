// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 ISP pass 1: V4L2 parameters and CAM_A command queue
 *
 * Every enabled block is applied by CQ0 at an SOF boundary. The initial
 * register setup remains in mt6797-cam-p1.c; parameter buffers contain only
 * stock-derived register words and tables.
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/media/mediatek/mt6797-isp-config.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-vmalloc.h>

#include "mt6797-cam-p1.h"

#define CAM_CTL_EN			0x004
#define CAM_CTL_DMA_EN			0x008
#define CAM_CQ_EN			0x160
#define CAM_CQ_EN_DB			BIT(4)
#define CAM_CQ_THR0_CTL			0x164
#define CAM_CQ_THR0_ENABLE		BIT(0)
#define CAM_CQ_THR0_MODE		GENMASK(5, 4)
#define CAM_CQ_THR0_MODE_SOF		FIELD_PREP(CAM_CQ_THR0_MODE, 2)
#define CAM_CQ_THR0_BASE		0x168
#define CAM_CQ_THR0_DESC_SIZE		0x170

#define CAM_CTL_EN_RMG			BIT(3)
#define CAM_CTL_EN_RMM			BIT(4)
#define CAM_CTL_EN_OBC			BIT(5)
#define CAM_CTL_EN_BNR			BIT(6)
#define CAM_CTL_EN_LSC			BIT(7)
#define CAM_CTL_EN_RPG			BIT(9)
#define CAM_CTL_EN_AA			BIT(19)
#define CAM_CTL_EN_DBS			BIT(28)

#define CAM_RMG_HDR_CFG			0x5a0
#define CAM_RMM_OSC			0x5c0
#define CAM_OBC_OFFST0			0x5f0	/* through 0x60c: 8 words */
#define CAM_BNR_BPC_CON			0x620	/* through 0x64c: 12 words */
#define CAM_BNR_NR1_CON			0x650	/* through 0x654: 2 words */
#define CAM_BNR_PDC_CON			0x660	/* through 0x69c: 16 words */
#define CAM_LSC_CTL1			0x6a0	/* through 0x6bc: 8 words */
#define CAM_RPG_SATU_1			0x6c0	/* through 0x6d4: 6 words */
#define CAM_AWB_WIN_ORG			0x920	/* through 0x9b0: 37 words */
#define CAM_AE_HST_CTL			0x9c0	/* through 0xa38: 32 words */
#define CAM_DBS_SIGMA			0xb40	/* through 0xb54: 6 words */

#define CAM_BPCI_BASE			0x370
#define CAM_BPCI_OFST			0x378
#define CAM_BPCI_XSIZE			0x380
#define CAM_BPCI_YSIZE			0x384
#define CAM_BPCI_STRIDE			0x388
#define CAM_BPCI_CON			0x38c
#define CAM_BPCI_CON2			0x390
#define CAM_BPCI_CON3			0x394
#define CAM_LSCI_BASE			0x3d0
#define CAM_LSCI_OFST			0x3d8
#define CAM_LSCI_XSIZE			0x3e0
#define CAM_LSCI_YSIZE			0x3e4
#define CAM_LSCI_STRIDE			0x3e8
#define CAM_LSCI_CON			0x3ec
#define CAM_LSCI_CON2			0x3f0
#define CAM_LSCI_CON3			0x3f4
#define CAM_TABLE_DMA_CON		0x80000020
#define CAM_TABLE_DMA_CON2		0
#define CAM_TABLE_DMA_CON3		0

/*
 * A descriptor of the command queue: the low 16 bits of the physical address of
 * the first register, the number of registers less one, and bits 18:16 of the
 * address, which are 0 for CAM_A; then the address of the values.
 */
#define CAM_CQ_OFFSET(reg)		(0x4000 + (reg))
#define CAM_CQ_COUNT			GENMASK(25, 16)
#define CAM_CQ_END			0x1c000000

#define CAM_CQ_MAX_DESCRIPTORS		32	/* with the end */
#define CAM_CQ_MAX_SCRATCH		32
#define CAM_PARAMS_CONFIG_OFFSET	8
#define CAM_PARAMS_DESC_OFFSET \
	(CAM_PARAMS_CONFIG_OFFSET + MT6797_ISP_PARAMS_MAX_DATA_SIZE)
#define CAM_PARAMS_SCRATCH_OFFSET \
	(CAM_PARAMS_DESC_OFFSET + CAM_CQ_MAX_DESCRIPTORS * 8)
#define CAM_PARAMS_ALLOC_SIZE \
	(CAM_PARAMS_SCRATCH_OFFSET + CAM_CQ_MAX_SCRATCH * 4)

#define CAM_PARAMS_BLOCK_SIZE(words) \
	(sizeof(struct v4l2_isp_params_block_header) + \
	 (((words) * 4 + 7) & ~7))

struct cam_cq_desc {
	__le32 command;
	__le32 address;
};

struct cam_param_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	void *cpu;
	dma_addr_t dma;
	struct v4l2_isp_params_buffer *config;
	struct cam_cq_desc *desc;
	__le32 *scratch;
	unsigned int desc_count;
	unsigned int scratch_count;
	s16 ctl_scratch;
	s16 dma_scratch;
	u32 blocks;
	bool has_lsc;
	bool has_bpci;
	bool effective_bpci;
	bool applied;
	bool returning;
};

struct cam_params {
	struct device *dev;
	void __iomem *base;
	struct v4l2_subdev *sd;
	struct video_device *vdev;
	struct media_pad vdev_pad;
	struct media_pipeline *pipe;	/* shared with the capture nodes */
	struct vb2_queue queue;
	struct mutex lock;

	spinlock_t *buf_lock;
	bool *running;
	u32 *sequence;

	struct list_head queued;
	struct cam_param_buf *armed;
	struct cam_param_buf *active;
	struct cam_param_buf *lsc_owner;
	struct cam_param_buf *bpci_owner;
	u32 base_ctl_en;
	u32 base_dma_en;
	u32 actual_blocks;
	u32 next_blocks;
	bool actual_bpci;
	bool next_bpci;
	bool cq_enabled;
};

static const u32 cam_block_enables[MT6797_ISP_BLK_NUM] = {
	[MT6797_ISP_BLK_RMG] = CAM_CTL_EN_RMG,
	[MT6797_ISP_BLK_RMM] = CAM_CTL_EN_RMM,
	[MT6797_ISP_BLK_OBC] = CAM_CTL_EN_OBC,
	[MT6797_ISP_BLK_BNR] = CAM_CTL_EN_BNR,
	[MT6797_ISP_BLK_LSC] = CAM_CTL_EN_LSC,
	[MT6797_ISP_BLK_RPG] = CAM_CTL_EN_RPG,
	[MT6797_ISP_BLK_AWB] = CAM_CTL_EN_AA,
	[MT6797_ISP_BLK_AE] = CAM_CTL_EN_AA,
	[MT6797_ISP_BLK_DBS] = CAM_CTL_EN_DBS,
};

static const u32 cam_block_sizes[MT6797_ISP_BLK_NUM] = {
	[MT6797_ISP_BLK_RMG] = CAM_PARAMS_BLOCK_SIZE(2),
	[MT6797_ISP_BLK_RMM] = CAM_PARAMS_BLOCK_SIZE(9),
	[MT6797_ISP_BLK_OBC] = CAM_PARAMS_BLOCK_SIZE(8),
	[MT6797_ISP_BLK_BNR] = 0,
	[MT6797_ISP_BLK_LSC] = 0,
	[MT6797_ISP_BLK_RPG] = CAM_PARAMS_BLOCK_SIZE(6),
	[MT6797_ISP_BLK_AWB] = CAM_PARAMS_BLOCK_SIZE(37),
	[MT6797_ISP_BLK_AE] = CAM_PARAMS_BLOCK_SIZE(32),
	[MT6797_ISP_BLK_DBS] = CAM_PARAMS_BLOCK_SIZE(6),
};

static void cam_update(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	writel((readl(base + reg) & ~mask) | val, base + reg);
}

static void cam_params_rechain(struct cam_params *params);
static void cam_params_defer_return(struct list_head *buffers,
				    struct cam_param_buf *buf);

static u32 cam_params_ctl_en(const struct cam_params *params, u32 blocks)
{
	u32 val = params->base_ctl_en;
	unsigned int i;

	for (i = 0; i < MT6797_ISP_BLK_NUM; i++)
		if (blocks & BIT(i))
			val |= cam_block_enables[i];
	return val;
}

static struct v4l2_isp_params_block_header *
cam_block_at(struct v4l2_isp_params_buffer *config, size_t offset)
{
	return (void *)(config->data + offset);
}

static int cam_params_desc(struct cam_param_buf *buf, u32 reg,
			   unsigned int words, dma_addr_t address)
{
	struct cam_cq_desc *desc;

	if (buf->desc_count == CAM_CQ_MAX_DESCRIPTORS - 1)
		return -EINVAL;

	desc = &buf->desc[buf->desc_count++];
	desc->command = cpu_to_le32(CAM_CQ_OFFSET(reg) |
				    FIELD_PREP(CAM_CQ_COUNT, words - 1));
	desc->address = cpu_to_le32(lower_32_bits(address));
	return 0;
}

static int cam_params_desc_value(struct cam_param_buf *buf, u32 reg, u32 value)
{
	unsigned int n = buf->scratch_count;
	dma_addr_t address;
	int ret;

	if (n == CAM_CQ_MAX_SCRATCH)
		return -EINVAL;
	buf->scratch[n] = cpu_to_le32(value);
	buf->scratch_count++;
	address = buf->dma + CAM_PARAMS_SCRATCH_OFFSET + n * 4;
	ret = cam_params_desc(buf, reg, 1, address);
	if (ret)
		return ret;
	if (reg == CAM_CTL_EN)
		buf->ctl_scratch = n;
	else if (reg == CAM_CTL_DMA_EN)
		buf->dma_scratch = n;
	return 0;
}

static int cam_params_desc_regs(struct cam_param_buf *buf, u32 reg,
				unsigned int words, size_t config_offset)
{
	return cam_params_desc(buf, reg, words,
			       buf->dma + CAM_PARAMS_CONFIG_OFFSET + config_offset);
}

static int cam_params_bnr(struct cam_param_buf *buf,
			  struct v4l2_isp_params_buffer *config,
			  size_t offset, size_t *block_size, bool have_table)
{
	const struct mt6797_isp_bnr_block *bnr = (void *)cam_block_at(config, offset);
	static const struct {
		u16 reg;
		u16 first;
		u16 words;
	} spans[] = {
		{ CAM_BNR_BPC_CON, 0, 12 },
		{ CAM_BNR_NR1_CON, 12, 2 },
		{ CAM_BNR_PDC_CON, 14, 16 },
	};
	dma_addr_t table;
	unsigned int i;
	int ret;

	if (bnr->reserved || bnr->bpci_size > MT6797_ISP_BPC_TABLE_MAX_SIZE ||
	    (bnr->bpci_size & 1) || (!bnr->bpci_size && !have_table))
		return -EINVAL;
	*block_size = sizeof(*bnr) + ALIGN(bnr->bpci_size, 8);
	if (bnr->header.size != *block_size)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(spans); i++) {
		ret = cam_params_desc_regs(buf, spans[i].reg, spans[i].words,
					   offset + sizeof(bnr->header) +
					   spans[i].first * 4);
		if (ret)
			return ret;
	}
	if (!bnr->bpci_size)
		return 0;

	table = buf->dma + CAM_PARAMS_CONFIG_OFFSET + offset + sizeof(*bnr);
	ret = cam_params_desc_value(buf, CAM_BPCI_BASE, lower_32_bits(table));
	ret |= cam_params_desc_value(buf, CAM_BPCI_OFST, 0);
	ret |= cam_params_desc_value(buf, CAM_BPCI_XSIZE, bnr->bpci_size - 1);
	ret |= cam_params_desc_value(buf, CAM_BPCI_YSIZE, 0);
	ret |= cam_params_desc_value(buf, CAM_BPCI_STRIDE, bnr->bpci_size);
	ret |= cam_params_desc_value(buf, CAM_BPCI_CON, CAM_TABLE_DMA_CON);
	ret |= cam_params_desc_value(buf, CAM_BPCI_CON2, CAM_TABLE_DMA_CON2);
	ret |= cam_params_desc_value(buf, CAM_BPCI_CON3, CAM_TABLE_DMA_CON3);
	if (ret)
		return ret;
	buf->has_bpci = true;
	return 0;
}

static int cam_params_lsc(struct cam_param_buf *buf,
			  struct v4l2_isp_params_buffer *config,
			  size_t offset, size_t *block_size)
{
	const struct mt6797_isp_lsc_block *lsc = (void *)cam_block_at(config, offset);
	u32 table_size, stride;
	dma_addr_t table;
	int ret;

	if (!lsc->xnum || lsc->xnum > 31 || !lsc->ynum || lsc->ynum > 31)
		return -EINVAL;
	stride = (lsc->xnum + 1) * 64;
	table_size = stride * (lsc->ynum + 1);
	if (table_size > MT6797_ISP_LSC_TABLE_MAX_SIZE)
		return -EINVAL;
	*block_size = sizeof(*lsc) + table_size;
	if (lsc->header.size != *block_size)
		return -EINVAL;

	ret = cam_params_desc_regs(buf, CAM_LSC_CTL1, 8,
				   offset + sizeof(lsc->header));
	if (ret)
		return ret;

	table = buf->dma + CAM_PARAMS_CONFIG_OFFSET + offset + sizeof(*lsc);
	ret = cam_params_desc_value(buf, CAM_LSCI_BASE, lower_32_bits(table));
	ret |= cam_params_desc_value(buf, CAM_LSCI_OFST, 0);
	ret |= cam_params_desc_value(buf, CAM_LSCI_XSIZE, table_size - 1);
	ret |= cam_params_desc_value(buf, CAM_LSCI_YSIZE, 0);
	ret |= cam_params_desc_value(buf, CAM_LSCI_STRIDE, stride);
	ret |= cam_params_desc_value(buf, CAM_LSCI_CON, CAM_TABLE_DMA_CON);
	ret |= cam_params_desc_value(buf, CAM_LSCI_CON2, CAM_TABLE_DMA_CON2);
	ret |= cam_params_desc_value(buf, CAM_LSCI_CON3, CAM_TABLE_DMA_CON3);
	if (ret)
		return ret;
	buf->has_lsc = true;
	return 0;
}

/*
 * The AAO DMA waits for the size of struct mt6797_isp_aao and holds up the
 * whole pass until it has it, so refuse everything that changes the amount of
 * data: other outputs or histograms, another grid, and windows that overlap,
 * leave the frame or come faster than the block can write them.
 */
static bool cam_params_ae_valid(const u32 *regs)
{
	return regs[MT6797_ISP_AE_PIX_HST_CTL] == MT6797_ISP_AE_PIX_HST_CTL_VAL &&
	       regs[MT6797_ISP_AE_HST_SEL] == MT6797_ISP_AE_HST_SEL_VAL &&
	       regs[MT6797_ISP_AE_STAT_EN] == MT6797_ISP_AE_STAT_EN_VAL;
}

static bool cam_params_awb_axis_valid(u32 org, u32 size, u32 pitch, u32 num,
				      u32 min_pitch, u32 frame)
{
	return size >= 2 && pitch >= max(size, min_pitch) &&
	       org + (num - 1) * pitch + size <= frame;
}

static bool cam_params_awb_valid(struct cam_params *params, const u32 *regs)
{
	u32 org = regs[MT6797_ISP_AWB_WIN_ORG];
	u32 size = regs[MT6797_ISP_AWB_WIN_SIZE];
	u32 pitch = regs[MT6797_ISP_AWB_WIN_PIT];
	struct v4l2_subdev_state *state;
	u32 width, height;

	state = v4l2_subdev_lock_and_get_active_state(params->sd);
	width = v4l2_subdev_state_get_format(state, 0)->width;
	height = v4l2_subdev_state_get_format(state, 0)->height;
	v4l2_subdev_unlock_state(state);

	return regs[MT6797_ISP_AWB_WIN_NUM] == MT6797_ISP_AWB_WIN_NUM_VAL &&
	       cam_params_awb_axis_valid(org & 0xffff, size & 0xffff,
					 pitch & 0xffff, MT6797_ISP_AAO_WIN_X,
					 CAM_AWB_MIN_PITCH_X, width) &&
	       cam_params_awb_axis_valid(org >> 16, size >> 16, pitch >> 16,
					 MT6797_ISP_AAO_WIN_Y, 2, height);
}

static int cam_params_fixed(struct cam_params *params,
			    struct cam_param_buf *buf,
			    struct v4l2_isp_params_buffer *config,
			    size_t offset, unsigned int type)
{
	static const struct {
		u16 reg;
		u16 words;
	} info[MT6797_ISP_BLK_NUM] = {
		[MT6797_ISP_BLK_RMG] = { CAM_RMG_HDR_CFG, 2 },
		[MT6797_ISP_BLK_RMM] = { CAM_RMM_OSC, 9 },
		[MT6797_ISP_BLK_OBC] = { CAM_OBC_OFFST0, 8 },
		[MT6797_ISP_BLK_RPG] = { CAM_RPG_SATU_1, 6 },
		[MT6797_ISP_BLK_AWB] = { CAM_AWB_WIN_ORG, 37 },
		[MT6797_ISP_BLK_AE] = { CAM_AE_HST_CTL, 32 },
		[MT6797_ISP_BLK_DBS] = { CAM_DBS_SIGMA, 6 },
	};

	const u32 *regs = ((struct mt6797_isp_params_block *)
			   cam_block_at(config, offset))->regs;

	if (type == MT6797_ISP_BLK_AE && !cam_params_ae_valid(regs))
		return -EINVAL;
	if (type == MT6797_ISP_BLK_AWB && !cam_params_awb_valid(params, regs))
		return -EINVAL;

	return cam_params_desc_regs(buf, info[type].reg, info[type].words,
				    offset + sizeof(struct v4l2_isp_params_block_header));
}

static int cam_params_validate_size(struct cam_params *params,
				    struct vb2_buffer *vb,
				    struct v4l2_isp_params_buffer *config)
{
	size_t header_size = CAM_PARAMS_CONFIG_OFFSET;
	size_t payload_size = vb2_get_plane_payload(vb, 0);

	if (config->version != V4L2_ISP_PARAMS_VERSION_V0 &&
	    config->version != V4L2_ISP_PARAMS_VERSION_V1)
		return -EINVAL;
	if (config->data_size > MT6797_ISP_PARAMS_MAX_DATA_SIZE ||
	    header_size + config->data_size != payload_size)
		return -EINVAL;
	return 0;
}

static int cam_params_buf_prepare(struct vb2_buffer *vb)
{
	struct cam_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct cam_param_buf *buf = container_of(vbuf, struct cam_param_buf, vb);
	struct v4l2_isp_params_buffer *config = buf->config;
	unsigned long flags;
	size_t offset = 0, payload = vb2_get_plane_payload(vb, 0);
	u32 seen = 0, blocks;
	bool have_bpci;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(params->dev, vb,
			CAM_PARAMS_CONFIG_OFFSET + MT6797_ISP_PARAMS_MAX_DATA_SIZE);
	if (ret)
		return ret;
	if (payload < CAM_PARAMS_CONFIG_OFFSET || payload > CAM_PARAMS_DESC_OFFSET)
		return -EINVAL;
	memcpy(config, vb2_plane_vaddr(vb, 0), payload);
	ret = cam_params_validate_size(params, vb, config);
	if (ret)
		return ret;

	buf->desc_count = 0;
	buf->scratch_count = 0;
	buf->ctl_scratch = -1;
	buf->dma_scratch = -1;
	buf->has_lsc = false;
	buf->has_bpci = false;
	buf->applied = false;
	buf->returning = false;

	spin_lock_irqsave(params->buf_lock, flags);
	blocks = params->next_blocks;
	have_bpci = params->next_bpci;
	spin_unlock_irqrestore(params->buf_lock, flags);

	while (offset < config->data_size) {
		struct v4l2_isp_params_block_header *header;
		size_t remaining = config->data_size - offset;
		size_t expected;
		unsigned int type;
		bool disable;

		if (remaining < sizeof(*header))
			return -EINVAL;
		header = cam_block_at(config, offset);
		type = header->type;
		disable = header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE;
		if (type >= MT6797_ISP_BLK_NUM || seen & BIT(type) ||
		    header->flags & ~(V4L2_ISP_PARAMS_FL_BLOCK_ENABLE |
				     V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) ||
		    (header->flags & (V4L2_ISP_PARAMS_FL_BLOCK_ENABLE |
				     V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)) ==
		    (V4L2_ISP_PARAMS_FL_BLOCK_ENABLE |
		     V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) ||
		    (header->size & 7) || header->size > remaining ||
		    header->size < sizeof(*header))
			return -EINVAL;
		seen |= BIT(type);

		if (disable) {
			if (header->size != sizeof(*header))
				return -EINVAL;
			blocks &= ~BIT(type);
			if (type == MT6797_ISP_BLK_BNR)
				have_bpci = false;
			offset += header->size;
			continue;
		}
		blocks |= BIT(type);

		switch (type) {
		case MT6797_ISP_BLK_BNR:
			ret = cam_params_bnr(buf, config, offset, &expected, have_bpci);
			break;
		case MT6797_ISP_BLK_LSC:
			ret = cam_params_lsc(buf, config, offset, &expected);
			break;
		default:
			expected = cam_block_sizes[type];
			ret = header->size != expected ? -EINVAL :
			      cam_params_fixed(params, buf, config, offset, type);
			break;
		}
		if (ret)
			return ret;
		if (type == MT6797_ISP_BLK_BNR && buf->has_bpci)
			have_bpci = true;
		offset += header->size;
	}

	ret = cam_params_desc_value(buf, CAM_CTL_EN,
				    cam_params_ctl_en(params, blocks));
	ret |= cam_params_desc_value(buf, CAM_CTL_DMA_EN, params->base_dma_en);
	if (ret)
		return ret;
	buf->desc[buf->desc_count].command = cpu_to_le32(CAM_CQ_END);
	buf->desc[buf->desc_count++].address = 0;

	buf->blocks = blocks;
	buf->effective_bpci = have_bpci;
	spin_lock_irqsave(params->buf_lock, flags);
	params->next_blocks = blocks;
	params->next_bpci = have_bpci;
	spin_unlock_irqrestore(params->buf_lock, flags);
	return 0;
}

static int cam_params_queue_setup(struct vb2_queue *q, unsigned int *num_buffers,
				  unsigned int *num_planes, unsigned int sizes[],
				  struct device *alloc_devs[])
{
	if (*num_planes && *num_planes != 1)
		return -EINVAL;
	if (sizes[0] && sizes[0] < CAM_PARAMS_DESC_OFFSET)
		return -EINVAL;
	*num_planes = 1;
	sizes[0] = CAM_PARAMS_DESC_OFFSET;
	return 0;
}

static int cam_params_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct cam_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct cam_param_buf *buf = container_of(vbuf, struct cam_param_buf, vb);

	buf->cpu = dma_alloc_coherent(params->dev, CAM_PARAMS_ALLOC_SIZE,
				      &buf->dma, GFP_KERNEL);
	if (!buf->cpu)
		return -ENOMEM;
	buf->config = buf->cpu;
	buf->desc = buf->cpu + CAM_PARAMS_DESC_OFFSET;
	buf->scratch = buf->cpu + CAM_PARAMS_SCRATCH_OFFSET;
	INIT_LIST_HEAD(&buf->list);
	return 0;
}

static void cam_params_buf_cleanup(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct cam_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct cam_param_buf *buf = container_of(vbuf, struct cam_param_buf, vb);

	dma_free_coherent(params->dev, CAM_PARAMS_ALLOC_SIZE, buf->cpu, buf->dma);
	buf->cpu = NULL;
}

static void cam_params_disable_cq(struct cam_params *params)
{
	cam_update(params->base, CAM_CQ_THR0_CTL,
		   CAM_CQ_THR0_ENABLE | CAM_CQ_THR0_MODE, 0);
	params->cq_enabled = false;
}

static void cam_params_arm(struct cam_params *params)
{
	struct cam_param_buf *buf;

	if (params->armed)
		return;
	buf = list_first_entry_or_null(&params->queued, struct cam_param_buf, list);
	if (!buf)
		return;
	list_del(&buf->list);
	params->armed = buf;

	/* Rebase controls with the live stream's masks, not QBUF-time masks. */
	if (WARN_ON_ONCE(buf->ctl_scratch < 0 || buf->dma_scratch < 0)) {
		params->armed = NULL;
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		cam_params_rechain(params);
		return;
	}
	buf->scratch[buf->ctl_scratch] =
		cpu_to_le32(cam_params_ctl_en(params, buf->blocks));
	buf->scratch[buf->dma_scratch] = cpu_to_le32(params->base_dma_en);

	writel(lower_32_bits(buf->dma + CAM_PARAMS_DESC_OFFSET),
	       params->base + CAM_CQ_THR0_BASE);
	writel(buf->desc_count * sizeof(*buf->desc),
	       params->base + CAM_CQ_THR0_DESC_SIZE);
	cam_update(params->base, CAM_CQ_EN, 0, CAM_CQ_EN_DB);
	cam_update(params->base, CAM_CQ_THR0_CTL,
		   CAM_CQ_THR0_ENABLE | CAM_CQ_THR0_MODE,
		   CAM_CQ_THR0_ENABLE | CAM_CQ_THR0_MODE_SOF);
	params->cq_enabled = true;
}

static void cam_params_complete(struct cam_param_buf *buf)
{
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static void cam_params_age_active(struct cam_params *params)
{
	struct cam_param_buf *buf = params->active;

	if (!buf)
		return;
	params->active = NULL;
	buf->applied = true;
	if (params->lsc_owner != buf && params->bpci_owner != buf)
		cam_params_complete(buf);
}

static void cam_params_replace_owner(struct cam_params *params,
				     struct cam_param_buf **owner,
				     struct cam_param_buf *new,
				     unsigned int type)
{
	struct cam_param_buf *old = *owner;

	if (old == new)
		return;
	*owner = NULL;
	if (old && old != params->active && old->applied &&
	    params->lsc_owner != old && params->bpci_owner != old)
		cam_params_complete(old);
	if (new && (new->blocks & BIT(type)))
		*owner = new;
}

static void cam_params_rechain(struct cam_params *params)
{
	params->next_blocks = params->armed ? params->armed->blocks :
					    params->actual_blocks;
	params->next_bpci = params->armed ? params->armed->effective_bpci :
					  params->actual_bpci;
}

static void cam_params_buf_queue(struct vb2_buffer *vb)
{
	struct cam_params *params = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct cam_param_buf *buf = container_of(vbuf, struct cam_param_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(params->buf_lock, flags);
	list_add_tail(&buf->list, &params->queued);
	spin_unlock_irqrestore(params->buf_lock, flags);
}

void cam_params_sof(struct cam_params *params)
{
	lockdep_assert_held(params->buf_lock);

	cam_params_age_active(params);
	if (params->armed) {
		struct cam_param_buf *buf = params->armed;

		params->armed = NULL;
		params->active = buf;
		buf->applied = true;
		buf->vb.sequence = *params->sequence;
		if (buf->has_lsc)
			cam_params_replace_owner(params, &params->lsc_owner, buf,
						 MT6797_ISP_BLK_LSC);
		else if (!(buf->blocks & BIT(MT6797_ISP_BLK_LSC)))
			cam_params_replace_owner(params, &params->lsc_owner, NULL,
						 MT6797_ISP_BLK_LSC);
		if (buf->has_bpci)
			cam_params_replace_owner(params, &params->bpci_owner, buf,
						 MT6797_ISP_BLK_BNR);
		else if (!(buf->blocks & BIT(MT6797_ISP_BLK_BNR)))
			cam_params_replace_owner(params, &params->bpci_owner, NULL,
						 MT6797_ISP_BLK_BNR);
		params->actual_blocks = buf->blocks;
		params->actual_bpci = buf->effective_bpci;
	}
}

void cam_params_pass1_done(struct cam_params *params)
{
	lockdep_assert_held(params->buf_lock);

	/* Replace descriptors after the current CQ/frame is complete. */
	cam_params_arm(params);
	if (!params->armed && params->cq_enabled)
		cam_params_disable_cq(params);
}

static int cam_params_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct cam_params *params = vb2_get_drv_priv(q);
	int ret;

	ret = video_device_pipeline_start(params->vdev, params->pipe);
	if (ret) {
		struct cam_param_buf *buf, *tmp;
		unsigned long flags;

		spin_lock_irqsave(params->buf_lock, flags);
		list_for_each_entry_safe(buf, tmp, &params->queued, list) {
			list_del(&buf->list);
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_QUEUED);
		}
		cam_params_rechain(params);
		spin_unlock_irqrestore(params->buf_lock, flags);
		return ret;
	}
	return 0;
}

static void cam_params_stop_streaming(struct vb2_queue *q)
{
	struct cam_params *params = vb2_get_drv_priv(q);
	struct cam_param_buf *buf, *tmp;
	LIST_HEAD(buffers);
	unsigned long flags;
	bool busy;

	video_device_pipeline_stop(params->vdev);

	spin_lock_irqsave(params->buf_lock, flags);
	list_splice_tail_init(&params->queued, &buffers);
	cam_params_rechain(params);
	busy = *params->running && (params->armed || params->active ||
				    params->lsc_owner || params->bpci_owner);
	spin_unlock_irqrestore(params->buf_lock, flags);

	/*
	 * vb2 reclaims every buffer when this returns, but the hardware is
	 * still reading some of them: stop the capture first.
	 */
	if (busy)
		cam_params_halt(params->sd);

	spin_lock_irqsave(params->buf_lock, flags);
	if (!*params->running) {
		/* CAM_A is runtime suspended here; do not touch its MMIO page. */
		params->cq_enabled = false;
		if (params->armed) {
			cam_params_defer_return(&buffers, params->armed);
			params->armed = NULL;
		}
		if (params->active) {
			cam_params_defer_return(&buffers, params->active);
			params->active = NULL;
		}
		if (params->lsc_owner) {
			cam_params_defer_return(&buffers, params->lsc_owner);
			params->lsc_owner = NULL;
		}
		if (params->bpci_owner) {
			cam_params_defer_return(&buffers, params->bpci_owner);
			params->bpci_owner = NULL;
		}
		params->actual_bpci = false;
		cam_params_rechain(params);
	}
	spin_unlock_irqrestore(params->buf_lock, flags);

	list_for_each_entry_safe(buf, tmp, &buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops cam_params_vb2_ops = {
	.queue_setup = cam_params_queue_setup,
	.buf_init = cam_params_buf_init,
	.buf_cleanup = cam_params_buf_cleanup,
	.buf_prepare = cam_params_buf_prepare,
	.buf_queue = cam_params_buf_queue,
	.start_streaming = cam_params_start_streaming,
	.stop_streaming = cam_params_stop_streaming,
};

static int cam_params_querycap(struct file *file, void *fh,
			       struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mt6797-cam-p1", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6797 ISP pass 1", sizeof(cap->card));
	return 0;
}

static int cam_params_enum_fmt(struct file *file, void *fh,
			       struct v4l2_fmtdesc *f)
{
	if (f->index || (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_METADATA_FIXED))
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_MT6797_ISP_PARAMS;
	return 0;
}

static int cam_params_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_MT6797_ISP_PARAMS;
	f->fmt.meta.buffersize = CAM_PARAMS_DESC_OFFSET;
	return 0;
}

static const struct v4l2_ioctl_ops cam_params_ioctl_ops = {
	.vidioc_querycap = cam_params_querycap,
	.vidioc_enum_fmt_meta_out = cam_params_enum_fmt,
	.vidioc_g_fmt_meta_out = cam_params_g_fmt,
	.vidioc_try_fmt_meta_out = cam_params_g_fmt,
	.vidioc_s_fmt_meta_out = cam_params_g_fmt,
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

static const struct v4l2_file_operations cam_params_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
};

/* Metadata has no format that must match the subdev's pad. */
static int cam_params_link_validate(struct media_link *link)
{
	return 0;
}

static const struct media_entity_operations cam_params_entity_ops = {
	.link_validate = cam_params_link_validate,
};

int cam_params_register(struct cam_params *params)
{
	struct vb2_queue *q = &params->queue;
	struct video_device *vdev;
	int ret;

	q->type = V4L2_BUF_TYPE_META_OUTPUT;
	q->io_modes = VB2_MMAP;
	q->drv_priv = params;
	q->buf_struct_size = sizeof(struct cam_param_buf);
	q->ops = &cam_params_vb2_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_queued_buffers = 1;
	q->lock = &params->lock;
	q->dev = params->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	vdev = video_device_alloc();
	if (!vdev) {
		ret = -ENOMEM;
		goto err_queue;
	}
	params->vdev_pad.flags = MEDIA_PAD_FL_SOURCE | MEDIA_PAD_FL_MUST_CONNECT;
	ret = media_entity_pads_init(&vdev->entity, 1, &params->vdev_pad);
	if (ret)
		goto err_release;

	snprintf(vdev->name, sizeof(vdev->name), "%s params", params->sd->name);
	vdev->entity.ops = &cam_params_entity_ops;
	vdev->fops = &cam_params_fops;
	vdev->ioctl_ops = &cam_params_ioctl_ops;
	vdev->v4l2_dev = params->sd->v4l2_dev;
	vdev->queue = &params->queue;
	vdev->lock = &params->lock;
	vdev->release = video_device_release;
	vdev->vfl_dir = VFL_DIR_TX;
	vdev->device_caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	video_set_drvdata(vdev, params);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_release;
	params->vdev = vdev;

	ret = media_create_pad_link(&vdev->entity, 0, &params->sd->entity,
				    CAM_PAD_PARAMS, MEDIA_LNK_FL_ENABLED);
	if (ret) {
		vb2_video_unregister_device(vdev);
		params->vdev = NULL;
		return ret;
	}
	return 0;

err_release:
	video_device_release(vdev);
err_queue:
	vb2_queue_release(q);
	return ret;
}

void cam_params_unregister(struct cam_params *params)
{
	if (!params || !params->vdev)
		return;
	/* vb2_video_unregister_device() releases the queue too. */
	vb2_video_unregister_device(params->vdev);
	params->vdev = NULL;
}

/* Whether there are buffers, which may hold parameters for the frame size. */
bool cam_params_busy(struct cam_params *params)
{
	return vb2_is_busy(&params->queue);
}

void cam_params_start(struct cam_params *params, u32 ctl_en, u32 dma_en)
{
	unsigned long flags;

	spin_lock_irqsave(params->buf_lock, flags);
	/* What the capture nodes need stays on, whatever the parameters do. */
	params->base_ctl_en = ctl_en;
	params->base_dma_en = dma_en;
	cam_params_arm(params);
	spin_unlock_irqrestore(params->buf_lock, flags);
}

static void cam_params_defer_return(struct list_head *buffers,
				    struct cam_param_buf *buf)
{
	if (buf->returning)
		return;
	buf->returning = true;
	list_add_tail(&buf->list, buffers);
}

void cam_params_stop(struct cam_params *params)
{
	struct cam_param_buf *buf, *tmp;
	LIST_HEAD(buffers);
	unsigned long flags;

	spin_lock_irqsave(params->buf_lock, flags);
	cam_params_disable_cq(params);
	cam_update(params->base, CAM_CQ_EN, CAM_CQ_EN_DB, 0);
	list_for_each_entry(buf, &params->queued, list)
		buf->returning = true;
	list_splice_tail_init(&params->queued, &buffers);
	if (params->armed) {
		cam_params_defer_return(&buffers, params->armed);
		params->armed = NULL;
	}
	if (params->active) {
		cam_params_defer_return(&buffers, params->active);
		params->active = NULL;
	}
	if (params->lsc_owner) {
		cam_params_defer_return(&buffers, params->lsc_owner);
		params->lsc_owner = NULL;
	}
	if (params->bpci_owner) {
		cam_params_defer_return(&buffers, params->bpci_owner);
		params->bpci_owner = NULL;
	}
	/* The next start resets the hardware. */
	params->actual_blocks = 0;
	params->actual_bpci = false;
	cam_params_rechain(params);
	spin_unlock_irqrestore(params->buf_lock, flags);

	list_for_each_entry_safe(buf, tmp, &buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

void cam_params_error(struct cam_params *params)
{
	/* Called with buf_lock held; hardware stop returns the buffers. */
	cam_params_disable_cq(params);
	vb2_queue_error(&params->queue);
}

int cam_params_init(struct device *dev, void __iomem *base,
		    struct v4l2_subdev *sd, struct media_pipeline *pipe,
		    spinlock_t *buf_lock, bool *running, u32 *sequence,
		    struct cam_params **out)
{
	struct cam_params *params;
	int ret;

	params = devm_kzalloc(dev, sizeof(*params), GFP_KERNEL);
	if (!params)
		return -ENOMEM;
	params->dev = dev;
	params->base = base;
	params->sd = sd;
	params->pipe = pipe;
	params->buf_lock = buf_lock;
	params->running = running;
	params->sequence = sequence;
	INIT_LIST_HEAD(&params->queued);
	ret = devm_mutex_init(dev, &params->lock);
	if (ret)
		return ret;
	*out = params;
	return 0;
}
