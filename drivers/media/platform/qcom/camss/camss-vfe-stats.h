/* SPDX-License-Identifier: GPL-2.0 */
#ifndef CAMSS_VFE_STATS_H
#define CAMSS_VFE_STATS_H

#include <linux/wait.h>
#include "camss-vfe-config.h"
#include "camss-vfe-baf.h"
#include <linux/media/v4l2-isp.h>
#include "camss-video.h"

/* October 2026 QCIS proposal: one uniform Y histogram block. */
#define VFE_STATS_FOURCC v4l2_fourcc('Q', 'C', 'I', 'S')
#define VFE_STATS_BHIST 1
#define VFE_STATS_BINS 1024
#define VFE_STATS_DMA_SIZE (VFE_STATS_BINS * sizeof(u32))

struct vfe_bhist_buffer {
	__u32 version;
	__u32 data_size;
	struct v4l2_isp_params_block_header header;
	__u32 bins[VFE_STATS_BINS];
};

#define VFE_BG_COLS 64
#define VFE_BG_ROWS 48
#define VFE_BG_REGIONS (VFE_BG_COLS * VFE_BG_ROWS)
/* Saturation statistics write a second half per region, the stock emulation has none. */
#define VFE_BG_DMA_SIZE (VFE_BG_REGIONS * (vfe170_3a ? 24 : 48))
#define VFE_BG_BLOCK_SIZE (sizeof(struct camss_stats_awb_bg) + \
	VFE_BG_REGIONS * sizeof(struct camss_ife_bg_region_stats))

extern bool vfe170_awbbg;
extern bool vfe170_3a;
extern bool vfe170_tlbg;

#define VFE_BAF_OFFSET (vfe_stats_dma_size() - VFE_BAF_DMA_SIZE)
#define VFE_BAF_BLOCK_SIZE sizeof(struct camss_stats_baf)

#define VFE_HDR_BE_OFFSET (VFE_STATS_DMA_SIZE + VFE_BG_DMA_SIZE)
#define VFE_HDR_BHIST_OFFSET (VFE_HDR_BE_OFFSET + VFE_BG_DMA_SIZE)
#define VFE_HDR_BHIST_DMA_SIZE (256 * 3 * sizeof(u32))
#define VFE_STOCK_STATS_CFG 0xf48
#define VFE_TL_BG_COLS 32
#define VFE_TL_BG_ROWS 24
#define VFE_TL_BG_REGIONS (VFE_TL_BG_COLS * VFE_TL_BG_ROWS)
/* Stock emulation puts it after the HDR blocks, the awbbg modes right behind the BG. */
#define VFE_TL_BG_OFFSET (vfe170_3a ? VFE_HDR_BHIST_OFFSET + VFE_HDR_BHIST_DMA_SIZE : \
			  VFE_STATS_DMA_SIZE + VFE_BG_DMA_SIZE)
#define VFE_TL_BG_DMA_SIZE (VFE_TL_BG_REGIONS * 24)
#define VFE_TL_BG_BLOCK_SIZE (sizeof(struct camss_stats_awb_bg) + \
	VFE_TL_BG_REGIONS * sizeof(struct camss_ife_bg_region_stats))

static inline bool vfe_stats_has_bg(void)
{
	return vfe170_awbbg || vfe170_3a;
}

/* The tintless grid comes with the BG statistics, never alone. */
static inline bool vfe_stats_has_tl(void)
{
	return vfe_stats_has_bg() && vfe170_tlbg;
}

/* The BG grid split at the saturation threshold, next to the totals. */
static inline bool vfe_stats_has_sat(void)
{
	return vfe170_awbbg && !vfe170_3a;
}

static inline size_t vfe_stats_payload_size(void)
{
	return sizeof(struct vfe_bhist_buffer) +
		(vfe_stats_has_bg() ? VFE_BG_BLOCK_SIZE : 0) +
		(vfe170_3a ? VFE_BG_BLOCK_SIZE + sizeof(struct camss_stats_hdr_bhist) : 0) +
		(vfe_stats_has_tl() ? VFE_TL_BG_BLOCK_SIZE : 0) +
		(vfe_stats_has_sat() ? VFE_BG_BLOCK_SIZE : 0) +
		(vfe170_baf ? VFE_BAF_BLOCK_SIZE : 0);
}

static inline size_t vfe_stats_dma_size(void)
{
	return VFE_STATS_DMA_SIZE + (vfe_stats_has_bg() ? VFE_BG_DMA_SIZE : 0) +
		(vfe170_3a ? VFE_BG_DMA_SIZE + VFE_HDR_BHIST_DMA_SIZE : 0) +
		(vfe_stats_has_tl() ? VFE_TL_BG_DMA_SIZE : 0) +
		(vfe170_baf ? VFE_BAF_DMA_SIZE : 0);
}

struct vfe_bg_geometry {
	u16 left, top;
	u16 region_width, region_height;
};

struct vfe_line;
struct vfe_stats {
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;
	struct media_pad pad;
	struct list_head pending;
	wait_queue_head_t idle;
	atomic_t copying;
	/* Protected by the parent VFE output_lock. */
	bool streaming;
	bool registered;
	/* Frozen at PIX start, never read mutable formats in the copy worker. */
	u32 bg_mbus_code;
	bool bg_scale_verified;
	struct vfe_bg_geometry bg;
	/* Tintless grid, only used outside the stock emulation. */
	struct vfe_bg_geometry tl;
	struct vfe_baf_config baf;
	/* This stream configured BAF at startup (titan170_baf alone does not). */
	bool baf_on;
};

extern bool vfe170_bhist;
extern bool vfe170_bhist_live;
int vfe_stats_register(struct vfe_line *line, struct v4l2_device *v4l2_dev);
void vfe_stats_unregister(struct vfe_line *line);
void vfe_stats_error(struct vfe_line *line);

#endif
