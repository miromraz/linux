/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_JOB_H
#define QCOM_ICP_IPE_JOB_H

#include <linux/types.h>
#include "icp-ipe.h"

struct device;
struct dma_buf;
struct icp_hfi_frame_result;
struct icp_ipe_config;
struct icp_ipe_iq;
struct icp_ipe_requirements;
struct icp_ipe_job;

/* Resource policy for coherent working memory, not an IPE hardware limit. */
#define ICP_IPE_JOB_WORK_LIMIT	(128UL * 1024 * 1024)
#define ICP_IPE_JOB_MAX_REGIONS	10

/* Page-aligned extents owned by the job, for the private firmware MEM_MAP. */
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
u32 icp_ipe_job_frame_iova(const struct icp_ipe_job *job);
const struct icp_ipe_job_region *icp_ipe_job_regions(const struct icp_ipe_job *job,
						 unsigned int *count);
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
