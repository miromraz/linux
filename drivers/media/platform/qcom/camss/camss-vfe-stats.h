/* SPDX-License-Identifier: GPL-2.0 */
#ifndef CAMSS_VFE_STATS_H
#define CAMSS_VFE_STATS_H

#include <linux/wait.h>
#include <linux/errno.h>
#include <linux/qcom-camss-config.h>
#include <linux/media/v4l2-isp.h>
#include "camss-video.h"
#include "camss-vfe-stats-pack.h"

/* October 2026 QCIS proposal: one uniform Y histogram block. */
#define VFE_STATS_FOURCC v4l2_fourcc('Q', 'C', 'I', 'S')
#define VFE_STATS_BHIST 1
#define VFE_STATS_BINS 1024
#define VFE_STATS_DMA_SIZE (VFE_STATS_BINS * sizeof(u32))

struct vfe_bhist_buffer {
	__u32 version;
	__u32 data_size;
	struct v4l2_isp_block_header header;
	__u32 bins[VFE_STATS_BINS];
};

#define VFE_BG_COLS 64
#define VFE_BG_ROWS 48
#define VFE_BG_REGIONS (VFE_BG_COLS * VFE_BG_ROWS)
#define VFE_BG_DMA_SIZE (VFE_BG_REGIONS * 24)
#define VFE_BG_BLOCK_SIZE (sizeof(struct camss_stats_awb_bg) + \
	VFE_BG_REGIONS * sizeof(struct camss_ife_bg_region_stats))

struct vfe_bg_geometry {
	u16 left, top;
	u16 width, height; /* Bayer-even dimensions of one region. */
	bool scale_verified; /* Numeric tap measured for explicitly listed sizes. */
};

/* Keep the measured legacy grid; center the largest Bayer-even grid otherwise. */
static inline int vfe_bg_geometry(u32 width, u32 height,
				  struct vfe_bg_geometry *bg)
{
	if (width < 2 * VFE_BG_COLS || height < 2 * VFE_BG_ROWS ||
	    width > 8191 || height > 8191 || ((width | height) & 1))
		return -EINVAL;
	if (width == 2000 && height == 1128) {
		*bg = (struct vfe_bg_geometry) { 40, 36, 30, 22, true };
		return 0;
	}
	bg->width = (width / VFE_BG_COLS) & ~1U;
	bg->height = (height / VFE_BG_ROWS) & ~1U;
	bg->left = ((width - bg->width * VFE_BG_COLS) / 2) & ~1U;
	bg->top = ((height - bg->height * VFE_BG_ROWS) / 2) & ~1U;
	/* Matched RAW/pattern3: all 1024 levels, sums = 16 * RAW,
	 * inclusive-zero counts, grid (8,6), cells 72x54. This says
	 * nothing about LSC or the validity of automatic-control policy.
	 * vfe_bg_serialize() additionally gates the GRBG10/non-stock tap.
	 */
	bg->scale_verified = width == 4624 && height == 2604;
	return 0;
}

/* The stock 3A profile's grid, see vfe_stats_cell() */
static inline struct vfe_bg_geometry vfe_3a_geometry(u32 width, u32 height,
						     u32 cols, u32 rows)
{
	return (struct vfe_bg_geometry) {
		.width = vfe_stats_cell(width, cols),
		.height = vfe_stats_cell(height, rows),
	};
}

extern bool vfe170_awbbg;
extern bool vfe170_3a;
extern bool vfe170_tlbg;

#define VFE_HDR_BE_OFFSET (VFE_STATS_DMA_SIZE + VFE_BG_DMA_SIZE)
#define VFE_HDR_BHIST_OFFSET (VFE_HDR_BE_OFFSET + VFE_BG_DMA_SIZE)
#define VFE_HDR_BHIST_DMA_SIZE (256 * 3 * sizeof(u32))
#define VFE_TL_BG_COLS 32
#define VFE_TL_BG_ROWS 24
#define VFE_TL_BG_REGIONS (VFE_TL_BG_COLS * VFE_TL_BG_ROWS)
#define VFE_TL_BG_OFFSET (VFE_HDR_BHIST_OFFSET + VFE_HDR_BHIST_DMA_SIZE)
#define VFE_TL_BG_DMA_SIZE (VFE_TL_BG_REGIONS * 24)
#define VFE_TL_BG_BLOCK_SIZE (sizeof(struct camss_stats_awb_bg) + \
	VFE_TL_BG_REGIONS * sizeof(struct camss_ife_bg_region_stats))

extern bool vfe170_bf;
extern bool vfe170_rs;

#define VFE_STOCK_AWB_BG_HIGH 0x3c3f	/* saturation limit, all sensors */

/* BF: 8-byte tag then 32-byte regions; stock port size. */
#define VFE_BF_DMA_SIZE 12288
#define VFE_RS_DMA_SIZE 32768

static inline bool vfe_stats_has_bg(void)
{
	return vfe170_awbbg || vfe170_3a;
}

/*
 * The payload layout follows the module options and the main sensor's picture.
 * A sensor without BF or RS gets an all-zero block of no regions or rows.
 */
static inline bool vfe_stats_has_bf(const struct vfe_stock_stats *stock)
{
	return vfe170_bf && stock && stock->af;
}

static inline bool vfe_stats_has_rs(const struct vfe_stock_stats *stock)
{
	return vfe170_rs && stock && stock->af;
}

static inline size_t vfe_stats_payload_size(void)
{
	return sizeof(struct vfe_bhist_buffer) +
		(vfe_stats_has_bg() ? VFE_BG_BLOCK_SIZE : 0) +
		(vfe170_3a ? VFE_BG_BLOCK_SIZE + sizeof(struct camss_stats_hdr_bhist) : 0) +
		(vfe170_3a && vfe170_tlbg ? VFE_TL_BG_BLOCK_SIZE : 0) +
		(vfe170_bf ? sizeof(struct camss_stats_bf) : 0) +
		(vfe170_rs ? sizeof(struct camss_stats_rs) : 0);
}

/* BF and RS follow the older engines' frames. */
static inline size_t vfe_stats_bf_offset(void)
{
	return VFE_STATS_DMA_SIZE + (vfe_stats_has_bg() ? VFE_BG_DMA_SIZE : 0) +
		(vfe170_3a ? VFE_BG_DMA_SIZE + VFE_HDR_BHIST_DMA_SIZE : 0) +
		(vfe170_3a && vfe170_tlbg ? VFE_TL_BG_DMA_SIZE : 0);
}

static inline size_t vfe_stats_bf_dma(void)
{
	return ALIGN(vfe_stats_bf_offset(), PAGE_SIZE);
}

static inline size_t vfe_stats_rs_offset(void)
{
	return vfe_stats_bf_dma() + (vfe170_bf ? VFE_BF_DMA_SIZE : 0);
}

static inline size_t vfe_stats_dma_size(void)
{
	return vfe_stats_rs_offset() + (vfe170_rs ? VFE_RS_DMA_SIZE : 0);
}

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
	/* Frozen at PIX start, never read mutable formats in copy. */
	u32 bg_mbus_code;
	struct vfe_bg_geometry bg_geometry;
	u16 width, height;	/* the picture */
	const struct vfe_stock_stats *stock;	/* NULL without titan170_3a */
};

extern bool vfe170_bhist;
int vfe_stats_register(struct vfe_line *line, struct v4l2_device *v4l2_dev);
void vfe_stats_unregister(struct vfe_line *line);
void vfe_stats_error(struct vfe_line *line);

#endif
