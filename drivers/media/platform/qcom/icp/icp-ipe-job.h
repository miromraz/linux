/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_JOB_H
#define QCOM_ICP_IPE_JOB_H

#include <linux/dma-direction.h>
#include <linux/types.h>
#include "icp-ipe.h"

struct device;
struct dma_buf;
struct dma_buf_attachment;
struct sg_table;
struct icp_hfi_frame_result;
struct icp_ipe_config;
struct icp_ipe_iq;
struct icp_ipe_requirements;
struct icp_ipe_job;

/* Resource policy for coherent working memory, not an IPE hardware limit. */
#define ICP_IPE_JOB_WORK_LIMIT	(128UL * 1024 * 1024)
/* Six work buffers and the ten images of a multi-frame merge. */
#define ICP_IPE_JOB_MAX_REGIONS	16

/* One DMA-BUF import: a reference, a static attachment and its DMA mapping. */
struct icp_ipe_job_import {
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	enum dma_data_direction direction;
	u32 iova;
	u32 size;
	u64 used;
};

enum icp_ipe_job_work {
	ICP_IPE_JOB_PACKAGE,
	ICP_IPE_JOB_IQ,
	ICP_IPE_JOB_STRIPES,
	ICP_IPE_JOB_SCRATCH,
	ICP_IPE_JOB_CDM,
	ICP_IPE_JOB_IQ_PROGRAM,
	ICP_IPE_JOB_DISPLAY,
	ICP_IPE_JOB_WORK_COUNT,
};

/* Coherent firmware and engine work memory of one job at a time. */
struct icp_ipe_work {
	struct device *dma_dev;
	struct icp_ipe_buffer buffer[ICP_IPE_JOB_WORK_COUNT];
	bool mapped;	/* maybe by the firmware: neither replace nor free it */
};

void icp_ipe_work_release(struct icp_ipe_work *work);

/*
 * Imports kept across frames, keyed by (dma_buf, direction), as stock
 * cam_smmu keeps a mapping from CAM_REQ_MGR_MAP_BUF until RELEASE_BUF or
 * close. Each entry holds its own dma_buf reference, so a cached pointer is
 * never a freed and reallocated buffer. A job borrows entries: release the
 * cache only where the owning session's job is released (or none exists),
 * never while a frame may still access it. No per-frame cache maintenance is
 * done: CPU access must use the DMA-BUF begin/end_cpu_access protocol.
 * The work memory is kept in the same way, so the firmware maps it only once.
 * ponytail: LRU over a fixed array; buffers freed while streaming stay pinned
 * until eviction or stream stop (a vb2 buf_cleanup hook would release them).
 */
/* A recording cycles 6 input, 4 downscaled and 12 output buffers: one too few evicts them all */
#define ICP_IPE_IMPORT_CACHE_SIZE	32
struct icp_ipe_import_cache {
	struct icp_ipe_job_import entry[ICP_IPE_IMPORT_CACHE_SIZE];
	u64 clock;
	struct icp_ipe_work work;
};

void icp_ipe_import_cache_release(struct icp_ipe_import_cache *cache);

/*
 * One import of at least minimum bytes into a zeroed *image, after waiting for
 * its fences until deadline (jiffies). Put it, even after a failure.
 */
int icp_ipe_job_import_map(struct device *dev, struct dma_buf *dmabuf,
			   enum dma_data_direction direction, size_t minimum,
			   unsigned long deadline, struct icp_ipe_job_import *image);
void icp_ipe_job_import_put(struct icp_ipe_job_import *image);

/* Page-aligned extents of the job. No two of them may overlap. */
struct icp_ipe_job_region {
	u32 iova;
	u32 size;
};

/*
 * dma_dev is the ICP child's ordinary DMA-API device. The owning session pins
 * the provider/module and serializes buffer access/reuse for the entire job.
 * Images are separate linear NV12 dma-bufs; no CPU mapping/copy is performed.
 * The job takes independent references, static attachments and DMA mappings.
 * Producer reservation fences are waited for interruptibly with a shared
 * one-second budget before mapping. Exporter attach/map operations may sleep.
 *
 * No reservation fence is published. As with a serialized V4L2 queue, callers
 * serialize image access until completion. CPU-written inputs must end their
 * DMA-BUF CPU-access interval before queuing. A future vb2 client must make an
 * uncertain-failure queue fatal; returning ERROR buffers at STREAMOFF cannot
 * prevent userspace reusing them elsewhere. Independent job references prevent
 * page reuse by the allocator, but cannot prevent writes to a reused image.
 * Preparation submits no frame and does not consume the caller's references.
 * Optional IQ is copied before any import or wait; NULL preserves bypass.
 * Failure leaves *out unchanged.
 */
int icp_ipe_job_prepare(struct device *dma_dev,
			const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_iq *iq,
			struct dma_buf *input, struct dma_buf *output,
			u32 request_id, u64 user_arg, struct icp_ipe_job **out);
int icp_ipe_job_prepare_tf(struct device *dma_dev,
			const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_iq *iq,
			struct dma_buf *input, struct dma_buf *output,
			const struct icp_ipe_buffer *reference_input,
			const struct icp_ipe_buffer *reference_output,
			u32 request_id, u64 user_arg, struct icp_ipe_job **out);
/*
 * As above; ds holds the DS4, DS16 and DS64 images of a still (config->still),
 * NULL otherwise. The images named in keep (ICP_IPE_KEEP_*, icp.h) are borrowed from cache.
 * So is the work memory; without a cache the job has its own. -ESTALE: the firmware must
 * unmap the kept work memory first, because this job needs more.
 */
int icp_ipe_job_prepare_cached(struct device *dma_dev,
			       const struct icp_ipe_config *config,
			       const struct icp_ipe_requirements *requirements,
			       const struct icp_ipe_iq *iq,
			       struct dma_buf *input, struct dma_buf *output,
			       const struct icp_ipe_buffer *reference_input,
			       const struct icp_ipe_buffer *reference_output,
			       struct dma_buf *const *ds,
			       struct icp_ipe_import_cache *cache, unsigned int keep,
			       u32 request_id, u64 user_arg, struct icp_ipe_job **out);
/*
 * A job of a photo merged from several frames (config->mf): images are the
 * separate dma-bufs in the order of icp_ipe_mf_ports[config->mf_job]. All of them
 * are mapped for this job only. The work memory is that of cache, as above.
 */
int icp_ipe_job_prepare_mf(struct device *dma_dev,
			   const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_iq *iq, struct dma_buf *const *images,
			   struct icp_ipe_import_cache *cache,
			   u32 request_id, u64 user_arg, struct icp_ipe_job **out);
u32 icp_ipe_job_frame_iova(const struct icp_ipe_job *job);
/* Validate returned work-memory ownership only; never dereference device data. */
int icp_ipe_job_result_validate(const struct icp_ipe_job *job,
				const struct icp_hfi_frame_result *result);
/*
 * Caller must prove never submitted, matched successful completion, or an
 * independently safe stop. A timeout, reset ACK or A5 WFI alone is insufficient.
 * Otherwise retain the complete job and its session/provider in quarantine.
 */
void icp_ipe_job_release(struct icp_ipe_job *job);

#endif
