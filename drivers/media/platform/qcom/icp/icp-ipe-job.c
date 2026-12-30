// SPDX-License-Identifier: GPL-2.0-only
/* Owned DMA-API buffers for typed Pixel Titan170 IPE jobs. */

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-resv.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/slab.h>

#include "icp-bps-job.h"
#include "icp-hfi.h"
#include "icp-ipe.h"
#include "icp-ipe-job.h"
#include "icp-ipe-stripe.h"
#include "icp.h"

struct icp_ipe_job_sizes {
	size_t work[ICP_IPE_JOB_WORK_COUNT];
	size_t luma;
	size_t chroma;
	size_t image;
};

static const struct icp_ipe_buffer icp_ipe_job_no_reference;

struct icp_ipe_job {
	struct device *dma_dev;
	struct icp_ipe_work own;	/* only of a job without a cache */
	struct icp_ipe_frame_buffers buffers;
	/*
	 * Input, output and the still pyramid, or the images of a multi-frame job.
	 * Owned imports; a cached image fills only iova/size, so release skips it.
	 */
	struct icp_ipe_job_import image[ICP_IPE_MF_MAX_IMAGES];
	struct icp_ipe_job_region regions[ICP_IPE_JOB_MAX_REGIONS];
	unsigned int num_regions;
	struct icp_ipe_iq iq;
	bool iq_enabled;
};

static struct icp_ipe_buffer *icp_ipe_job_work_buffer(struct icp_ipe_job *job,
						   unsigned int index)
{
	switch (index) {
	case ICP_IPE_JOB_PACKAGE:
		return &job->buffers.package;
	case ICP_IPE_JOB_IQ:
		return &job->buffers.iq;
	case ICP_IPE_JOB_STRIPES:
		return &job->buffers.stripes;
	case ICP_IPE_JOB_SCRATCH:
		return &job->buffers.scratch;
	case ICP_IPE_JOB_CDM:
		return &job->buffers.cdm;
	case ICP_IPE_JOB_DISPLAY:
		return &job->buffers.display[0];
	default:
		return &job->buffers.iq_program;
	}
}

static int icp_ipe_job_page_size(size_t size, size_t *aligned)
{
	size_t rounded;

	if (check_add_overflow(size, (size_t)PAGE_SIZE - 1, &rounded))
		return -EOVERFLOW;
	*aligned = rounded & PAGE_MASK;
	if (*aligned > U32_MAX)
		return -ERANGE;
	return 0;
}

static int icp_ipe_job_layout(const struct icp_ipe_config *config,
			      const struct icp_ipe_requirements *requirements,
			      const struct icp_ipe_iq *iq,
			      struct icp_ipe_job_sizes *sizes)
{
	struct icp_ipe_config_io checked;
	struct icp_ipe_stripe_info info;
	size_t total = 0;
	unsigned int i;
	int ret;

	if (!requirements)
		return -EINVAL;
	ret = icp_ipe_iq_validate(iq);
	if (ret)
		return ret;
	ret = icp_ipe_config_build(&checked, config, 0);
	if (ret)
		return ret;
	ret = icp_ipe_stripe_build(config, iq, NULL, 0, false, &info);
	if (ret != -ENOSPC)
		return ret ?: -EINVAL;

	memset(sizes, 0, sizeof(*sizes));
	sizes->work[ICP_IPE_JOB_PACKAGE] = sizeof(struct icp_ipe_frame_package);
	sizes->work[ICP_IPE_JOB_IQ] = sizeof(struct icp_ipe_iq_settings);
	sizes->work[ICP_IPE_JOB_STRIPES] = info.bytes;
	sizes->work[ICP_IPE_JOB_SCRATCH] = requirements->scratch_bytes;
	sizes->work[ICP_IPE_JOB_CDM] = max(requirements->cdm_bytes, info.cdm_bytes);
	sizes->work[ICP_IPE_JOB_IQ_PROGRAM] = icp_ipe_iq_active(iq) ?
					      sizeof(struct icp_ipe_iq_program) : 0;
	if (config->still)
		sizes->work[ICP_IPE_JOB_DISPLAY] = ICP_IPE_STILL_DISPLAY_WIDTH *
						   ICP_IPE_STILL_DISPLAY_HEIGHT * 3 / 2;
	for (i = 0; i < ARRAY_SIZE(sizes->work); i++) {
		ret = icp_ipe_job_page_size(sizes->work[i], &sizes->work[i]);
		if (ret)
			return ret;
		if (check_add_overflow(total, sizes->work[i], &total))
			return -EOVERFLOW;
		if (total > ICP_IPE_JOB_WORK_LIMIT)
			return -E2BIG;
	}
	if (config->video) {
		sizes->luma = config->width * config->height;
		sizes->chroma = sizes->luma / 2;
		sizes->image = sizes->luma + sizes->chroma;
		return 0;
	}
	if (check_mul_overflow((size_t)config->stride, (size_t)config->height,
			       &sizes->luma))
		return -EOVERFLOW;
	sizes->chroma = sizes->luma / 2;
	if (check_add_overflow(sizes->luma, sizes->chroma, &sizes->image))
		return -EOVERFLOW;
	return 0;
}

static int icp_ipe_job_range(u64 iova, size_t size)
{
	u64 end;

	if (!size || size > U32_MAX || !PAGE_ALIGNED(iova) || !PAGE_ALIGNED(size) ||
	    iova < ICP_IPE_IMAGE_IOVA ||
	    check_add_overflow(iova, (u64)size, &end) ||
	    end > (u64)ICP_IPE_IMAGE_IOVA + ICP_IPE_IMAGE_SIZE)
		return -ERANGE;
	return 0;
}

void icp_ipe_job_import_put(struct icp_ipe_job_import *image)
{
	if (image->sgt)
		dma_buf_unmap_attachment_unlocked(image->attachment, image->sgt,
						 image->direction);
	if (image->attachment)
		dma_buf_detach(image->dmabuf, image->attachment);
	if (image->dmabuf)
		dma_buf_put(image->dmabuf);
	memset(image, 0, sizeof(*image));
}

/* Producer fences: a read waits for writers, a write for every user. */
static int icp_ipe_job_wait(struct dma_buf *dmabuf, enum dma_data_direction direction,
			    unsigned long deadline)
{
	unsigned long now = jiffies;
	long remaining;

	if (time_after_eq(now, deadline))
		return -ETIMEDOUT;
	remaining = dma_resv_wait_timeout(dmabuf->resv,
			dma_resv_usage_rw(direction == DMA_FROM_DEVICE), true,
			deadline - now);
	return remaining > 0 ? 0 : remaining ?: -ETIMEDOUT;
}

int icp_ipe_job_import_map(struct device *dev, struct dma_buf *dmabuf,
			   enum dma_data_direction direction, size_t minimum,
			   unsigned long deadline, struct icp_ipe_job_import *image)
{
	struct dma_buf_attachment *attachment;
	struct sg_table *sgt;
	size_t size;
	int ret;

	if (dmabuf->size < minimum)
		return -ENOSPC;
	ret = icp_ipe_job_page_size(dmabuf->size, &size);
	if (ret)
		return ret;
	if (size > ICP_IPE_IMAGE_SIZE)
		return -ERANGE;
	get_dma_buf(dmabuf);
	image->dmabuf = dmabuf;
	image->direction = direction;
	ret = icp_ipe_job_wait(dmabuf, direction, deadline);
	if (ret)
		return ret;

	attachment = dma_buf_attach(dmabuf, dev);
	if (IS_ERR(attachment))
		return PTR_ERR(attachment);
	image->attachment = attachment;
	sgt = dma_buf_map_attachment_unlocked(attachment, direction);
	if (IS_ERR(sgt))
		return PTR_ERR(sgt);
	image->sgt = sgt;
	/* DMABUF_DEBUG deliberately removes pages: consume only DMA entries. */
	if (sgt->nents != 1 || !sgt->sgl || sg_dma_len(sgt->sgl) < size)
		return -EINVAL;
	ret = icp_ipe_job_range(sg_dma_address(sgt->sgl), sg_dma_len(sgt->sgl));
	if (ret)
		return ret;
	image->iova = sg_dma_address(sgt->sgl);
	image->size = size;
	return 0;
}

/*
 * Borrow (dmabuf, direction) from cache, importing it on a miss into a free or
 * the least recently used entry. The caller's session runs one job at a time
 * and no job holds a cache entry between frames, so any entry may be evicted
 * here except the one just borrowed for this job's other image, which carries
 * the newest stamp. image gets iova/size only and owns nothing.
 */
static int icp_ipe_job_import_cached(struct device *dev, struct icp_ipe_import_cache *cache,
				     struct dma_buf *dmabuf, enum dma_data_direction direction,
				     size_t minimum, unsigned long deadline,
				     struct icp_ipe_job_import *image)
{
	struct icp_ipe_job_import *entry, *victim = &cache->entry[0];
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(cache->entry); i++) {
		entry = &cache->entry[i];
		if (entry->dmabuf == dmabuf && entry->direction == direction)
			break;
		if (victim->dmabuf && (!entry->dmabuf || entry->used < victim->used))
			victim = entry;
	}
	if (i < ARRAY_SIZE(cache->entry)) {
		if (dmabuf->size < minimum)
			return -ENOSPC;
		ret = icp_ipe_job_wait(dmabuf, direction, deadline);
		if (ret)
			return ret;
	} else {
		entry = victim;
		icp_ipe_job_import_put(entry);
		ret = icp_ipe_job_import_map(dev, dmabuf, direction, minimum, deadline, entry);
		if (ret) {
			icp_ipe_job_import_put(entry);
			return ret;
		}
	}
	entry->used = ++cache->clock;
	image->iova = entry->iova;
	image->size = entry->size;
	return 0;
}

void icp_ipe_work_release(struct icp_ipe_work *work)
{
	struct icp_ipe_buffer *buffer;
	unsigned int i;

	for (i = ICP_IPE_JOB_WORK_COUNT; i; i--) {
		buffer = &work->buffer[i - 1];
		if (buffer->vaddr)
			dma_free_coherent(work->dma_dev, buffer->size, buffer->vaddr,
					  buffer->iova);
	}
	put_device(work->dma_dev);
	memset(work, 0, sizeof(*work));
}

void icp_ipe_import_cache_release(struct icp_ipe_import_cache *cache)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cache->entry); i++)
		icp_ipe_job_import_put(&cache->entry[i]);
	cache->clock = 0;
	icp_ipe_work_release(&cache->work);
}

static int icp_ipe_job_add_region(struct icp_ipe_job *job, u64 iova, size_t size)
{
	struct icp_ipe_job_region *region;
	unsigned int i;
	int ret;

	ret = icp_ipe_job_range(iova, size);
	if (ret)
		return ret;
	if (job->num_regions == ARRAY_SIZE(job->regions))
		return -E2BIG;
	for (i = 0; i < job->num_regions; i++) {
		region = &job->regions[i];
		if (iova < (u64)region->iova + region->size &&
		    region->iova < iova + size)
			return -EINVAL;
	}
	region = &job->regions[job->num_regions++];
	region->iova = iova;
	region->size = size;
	return 0;
}

void icp_ipe_job_release(struct icp_ipe_job *job)
{
	unsigned int i;

	if (!job)
		return;
	icp_ipe_work_release(&job->own);
	for (i = ARRAY_SIZE(job->image); i; i--)
		icp_ipe_job_import_put(&job->image[i - 1]);
	put_device(job->dma_dev);
	kfree(job);
}

/* A job without buffers: the caller's IQ is copied before any import or wait. */
static struct icp_ipe_job *icp_ipe_job_alloc(struct device *dma_dev,
					     const struct icp_ipe_config *config,
					     const struct icp_ipe_requirements *requirements,
					     const struct icp_ipe_iq *iq,
					     struct icp_ipe_job_sizes *sizes)
{
	struct icp_ipe_job *job = kzalloc(sizeof(*job), GFP_KERNEL);
	int ret;

	if (!job)
		return ERR_PTR(-ENOMEM);
	if (iq) {
		job->iq = *iq;
		job->iq_enabled = true;
	}
	ret = icp_ipe_job_layout(config, requirements, job->iq_enabled ? &job->iq : NULL, sizes);
	if (ret) {
		kfree(job);
		return ERR_PTR(ret);
	}
	job->dma_dev = get_device(dma_dev);
	return job;
}

static int icp_ipe_work_alloc(struct icp_ipe_work *work, struct device *dma_dev,
			      const struct icp_ipe_job_sizes *sizes)
{
	struct icp_ipe_buffer *buffer;
	dma_addr_t iova;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sizes->work); i++)
		if (work->buffer[i].size < sizes->work[i])
			break;
	if (i == ARRAY_SIZE(sizes->work))
		return 0;
	if (work->mapped)
		return -ESTALE;
	icp_ipe_work_release(work);
	work->dma_dev = get_device(dma_dev);
	for (i = 0; i < ARRAY_SIZE(sizes->work); i++) {
		if (!sizes->work[i])
			continue;
		buffer = &work->buffer[i];
		buffer->vaddr = dma_alloc_coherent(dma_dev, sizes->work[i], &iova, GFP_KERNEL);
		if (!buffer->vaddr) {
			icp_ipe_work_release(work);
			return -ENOMEM;
		}
		buffer->iova = iova;
		buffer->size = sizes->work[i];
		memset(buffer->vaddr, 0, buffer->size);
	}
	return 0;
}

static int icp_ipe_job_get_work(struct icp_ipe_job *job, struct icp_ipe_work *work,
				const struct icp_ipe_job_sizes *sizes)
{
	struct icp_ipe_buffer *buffer;
	unsigned int i;
	int ret;

	ret = icp_ipe_work_alloc(work, job->dma_dev, sizes);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(sizes->work); i++) {
		if (!sizes->work[i])
			continue;
		buffer = icp_ipe_job_work_buffer(job, i);
		*buffer = work->buffer[i];
		/* The rest is written by the firmware or the engine before it is read. */
		if (i == ICP_IPE_JOB_PACKAGE || i == ICP_IPE_JOB_IQ ||
		    i == ICP_IPE_JOB_STRIPES || i == ICP_IPE_JOB_IQ_PROGRAM)
			memset(buffer->vaddr, 0, buffer->size);
		ret = icp_ipe_job_add_region(job, buffer->iova, buffer->size);
		if (ret)
			return ret;
	}
	return 0;
}

int icp_ipe_job_prepare_mf(struct device *dma_dev,
			   const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_iq *iq, struct dma_buf *const *images,
			   struct icp_ipe_import_cache *cache,
			   u32 request_id, u64 user_arg, struct icp_ipe_job **out)
{
	const unsigned long deadline = jiffies + msecs_to_jiffies(1000);
	const struct icp_ipe_mf_ports *ports;
	struct icp_ipe_job_sizes sizes;
	struct icp_ipe_job *job;
	unsigned int i, j;
	int ret;

	if (!dma_dev || !config || !config->mf || config->mf_job >= ICP_IPE_MF_NUM_JOBS ||
	    !images || !out)
		return -EINVAL;
	ports = &icp_ipe_mf_ports[config->mf_job];
	for (i = 0; i < ports->images; i++) {
		if (IS_ERR_OR_NULL(images[i]))
			return -EINVAL;
		for (j = 0; j < i; j++)
			if (images[i] == images[j])
				return -EINVAL;
	}
	job = icp_ipe_job_alloc(dma_dev, config, requirements, iq, &sizes);
	if (IS_ERR(job))
		return PTR_ERR(job);
	ret = icp_ipe_job_get_work(job, cache ? &cache->work : &job->own, &sizes);
	for (i = 0; !ret && i < ports->images; i++) {
		struct icp_ipe_job_import *image = &job->image[i];
		const size_t size = icp_ipe_mf_layout(config->width, config->height,
						      config->mf_job, i)->size;

		ret = icp_ipe_job_import_map(dma_dev, images[i],
					     i < ports->inputs ? DMA_TO_DEVICE : DMA_FROM_DEVICE,
					     size, deadline, image);
		if (!ret)
			ret = icp_ipe_job_add_region(job, image->iova, image->size);
		job->buffers.mf[i].iova = image->iova;
		job->buffers.mf[i].size = size;
	}
	if (!ret)
		ret = icp_ipe_frame_build(config, requirements, &job->buffers,
					  job->iq_enabled ? &job->iq : NULL, request_id, user_arg);
	if (ret) {
		/* No HFI command has been sent, so all partially prepared memory is safe. */
		icp_ipe_job_release(job);
		return ret;
	}
	*out = job;
	return 0;
}

int icp_ipe_job_prepare_cached(struct device *dma_dev,
			       const struct icp_ipe_config *config,
			       const struct icp_ipe_requirements *requirements,
			       const struct icp_ipe_iq *iq,
			       struct dma_buf *input, struct dma_buf *output,
			       const struct icp_ipe_buffer *reference_input,
			       const struct icp_ipe_buffer *reference_output,
			       struct dma_buf *const *ds,
			       struct icp_ipe_import_cache *cache, unsigned int keep,
			       u32 request_id, u64 user_arg, struct icp_ipe_job **out)
{
	struct dma_buf *images[2 + ICP_IPE_NUM_DS] = { input, output };
	size_t ds_bytes[ICP_IPE_NUM_DS] = {};
	const struct icp_ipe_video_size *video = NULL;
	unsigned int num_images = 2, num_ds = ICP_IPE_NUM_DS;
	size_t out_luma, out_image;
	struct icp_ipe_job_sizes sizes;
	struct icp_ipe_job *job;
	unsigned long deadline;
	unsigned int i;
	int ret;

	if (!dma_dev || !config || !out || IS_ERR_OR_NULL(input) || IS_ERR_OR_NULL(output) ||
	    input == output || config->mf)
		return -EINVAL;
	if (!!(config->still || config->video) != !!ds)
		return -EINVAL;
	if (config->video) {
		video = icp_ipe_video_size(config->width, config->height);
		if (!video)
			return -EINVAL;
		num_ds = 2;
		for (i = 0; i < num_ds; i++)
			ds_bytes[i] = icp_ipe_video_ds_bytes(&video->ds[i]);
	}
	if (config->still) {
		const struct icp_still_mode *mode =
			icp_still_mode_find(config->width, config->height);

		if (!mode)
			return -EINVAL;
		for (i = 0; i < num_ds; i++)
			ds_bytes[i] = icp_still_size(mode, ICP_STILL_DS4 + i);
	}
	if (ds) {
		for (i = 0; i < num_ds; i++) {
			if (IS_ERR_OR_NULL(ds[i]))
				return -EINVAL;
			images[2 + i] = ds[i];
		}
		num_images += num_ds;
	}
	if ((keep && !cache) || (iq && iq->tf_enable && !config->still) != config->tf_enable ||
	    (config->tf_enable && !reference_output) ||
	    (!config->tf_enable && (reference_input || reference_output)))
		return -EINVAL;
	job = icp_ipe_job_alloc(dma_dev, config, requirements, iq, &sizes);
	if (IS_ERR(job))
		return PTR_ERR(job);
	out_luma = video ? video->out_stride * video->out_lines :
				   sizes.luma << 2 * config->twice;
	out_image = config->video || config->twice ? out_luma * 3 / 2 : sizes.image;
	deadline = jiffies + msecs_to_jiffies(1000);
	for (i = 0; i < num_images; i++) {
		enum dma_data_direction direction = i == 1 ? DMA_FROM_DEVICE : DMA_TO_DEVICE;
		size_t minimum = i == 0 ? sizes.image : i == 1 ? out_image : ds_bytes[i - 2];
		unsigned int kind = i == 1 ? ICP_IPE_KEEP_OUTPUT :
				    i ? ICP_IPE_KEEP_DS : ICP_IPE_KEEP_INPUT;

		if (keep & kind)
			ret = icp_ipe_job_import_cached(dma_dev, cache, images[i], direction,
							minimum, deadline, &job->image[i]);
		else
			ret = icp_ipe_job_import_map(dma_dev, images[i], direction, minimum,
						     deadline, &job->image[i]);
		if (ret)
			goto fail;
	}
	ret = icp_ipe_job_get_work(job, cache ? &cache->work : &job->own, &sizes);
	if (ret)
		goto fail;
	if (config->still) {
		struct icp_ipe_buffer *display = job->buffers.display;
		const size_t luma = ICP_IPE_STILL_DISPLAY_WIDTH * ICP_IPE_STILL_DISPLAY_HEIGHT;

		display[0].size = luma;
		display[1].iova = display[0].iova + luma;
		display[1].size = luma / 2;
		for (i = 0; i < ICP_IPE_NUM_DS; i++) {
			ret = icp_ipe_job_add_region(job, job->image[2 + i].iova,
						     job->image[2 + i].size);
			if (ret)
				goto fail;
			job->buffers.ds[i].iova = job->image[2 + i].iova;
			job->buffers.ds[i].size = ds_bytes[i];
		}
	}
	for (i = 0; config->video && i < num_ds; i++) {
		ret = icp_ipe_job_add_region(job, job->image[2 + i].iova, job->image[2 + i].size);
		if (ret)
			goto fail;
		job->buffers.ds[i].iova = job->image[2 + i].iova;
		job->buffers.ds[i].size = ds_bytes[i];
	}
	for (i = 0; i < 2; i++) {
		struct icp_ipe_buffer *planes = i ? job->buffers.output : job->buffers.input;

		ret = icp_ipe_job_add_region(job, job->image[i].iova, job->image[i].size);
		if (ret)
			goto fail;
		planes[0].iova = job->image[i].iova;
		planes[0].size = i ? out_luma : sizes.luma;
		planes[1].iova = planes[0].iova + planes[0].size;
		planes[1].size = planes[0].size / 2;
	}
	if (config->video) {
		/* reference_input NULL: the first frame, which blends nothing. */
		const struct icp_ipe_buffer *ref[] = {
			reference_output, reference_input ?: reference_output,
		};
		struct icp_ipe_buffer *dst[] = {
			&job->buffers.video_ref_output, &job->buffers.video_ref_input,
		};

		job->buffers.tf_first = !reference_input;
		for (i = 0; i < 2; i++) {
			if (ref[i]->size < icp_ipe_video_ref_size(video)) {
				ret = -ENOSPC;
				goto fail;
			}
			dst[i]->iova = ref[i]->iova;
			dst[i]->size = ref[i]->size;
			if (i && job->buffers.tf_first)
				break;
			ret = icp_ipe_job_add_region(job, ref[i]->iova, ref[i]->size);
			if (ret)
				goto fail;
		}
	} else if (config->tf_enable) {
		const struct icp_ipe_buffer *input_ref = reference_input;
		size_t plane_offset = 0;
		unsigned int plane;

		if (!input_ref)
			input_ref = &icp_ipe_job_no_reference;
		for (plane = 0; plane < ICP_IPE_NUM_PLANES; plane++) {
			size_t bytes = plane ? sizes.chroma : sizes.luma;

			job->buffers.reference_output[plane].iova = reference_output->iova + plane_offset;
			job->buffers.reference_output[plane].size = bytes;
			if (input_ref->iova) {
				job->buffers.reference_input[plane].iova = input_ref->iova + plane_offset;
				job->buffers.reference_input[plane].size = bytes;
			} else {
				job->buffers.reference_input[plane] = job->buffers.input[plane];
			}
			plane_offset += bytes;
		}
		if (reference_output->size < plane_offset ||
		    (input_ref->iova && input_ref->size < plane_offset)) {
			ret = -ENOSPC;
			goto fail;
		}
		ret = icp_ipe_job_add_region(job, reference_output->iova,
					     reference_output->size);
		if (ret)
			goto fail;
		if (input_ref->iova) {
			ret = icp_ipe_job_add_region(job, input_ref->iova, input_ref->size);
			if (ret)
				goto fail;
		}
	}
	ret = icp_ipe_frame_build(config, requirements, &job->buffers,
				  job->iq_enabled ? &job->iq : NULL, request_id, user_arg);
	if (ret)
		goto fail;
	*out = job;
	return 0;
fail:
	/* No HFI command has been sent, so all partially prepared memory is safe. */
	icp_ipe_job_release(job);
	return ret;
}

int icp_ipe_job_prepare_tf(struct device *dma_dev,
			const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_iq *iq,
			struct dma_buf *input, struct dma_buf *output,
			const struct icp_ipe_buffer *reference_input,
			const struct icp_ipe_buffer *reference_output,
			u32 request_id, u64 user_arg, struct icp_ipe_job **out)
{
	return icp_ipe_job_prepare_cached(dma_dev, config, requirements, iq, input, output,
					  reference_input, reference_output, NULL, NULL, 0,
					  request_id, user_arg, out);
}

int icp_ipe_job_prepare(struct device *dma_dev,
			const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_iq *iq,
			struct dma_buf *input, struct dma_buf *output,
			u32 request_id, u64 user_arg, struct icp_ipe_job **out)
{
	return icp_ipe_job_prepare_tf(dma_dev, config, requirements, iq, input, output,
				      NULL, NULL, request_id, user_arg, out);
}

u32 icp_ipe_job_frame_iova(const struct icp_ipe_job *job)
{
	return job->buffers.package.iova;
}

static bool icp_ipe_job_contains(const struct icp_ipe_buffer *buffer, u64 address, u64 size)
{
	u64 end;

	return size && buffer->size && address >= buffer->iova &&
	       !check_add_overflow(address, size, &end) && end <= buffer->iova + buffer->size;
}

int icp_ipe_job_result_validate(const struct icp_ipe_job *job,
				const struct icp_hfi_frame_result *result)
{
	const struct icp_ipe_frame_buffers *buffers;
	/* A host register program is input, not firmware-owned dump workspace. */
	const struct icp_ipe_buffer *work[ICP_IPE_JOB_CDM + 1];
	unsigned int i;

	if (!job || !result)
		return -EINVAL;
	buffers = &job->buffers;
	if (!result->scratch_address) {
		if (result->pdi_offset || result->tfi_offset || result->tfr_offset)
			return -ERANGE;
	} else {
		/* No zero-length one-past addresses: every returned offset stays inside. */
		if (!icp_ipe_job_contains(&buffers->scratch, result->scratch_address, 1) ||
		    !icp_ipe_job_contains(&buffers->scratch,
			(u64)result->scratch_address + result->pdi_offset, 1) ||
		    !icp_ipe_job_contains(&buffers->scratch,
			(u64)result->scratch_address + result->tfi_offset, 1) ||
		    !icp_ipe_job_contains(&buffers->scratch,
			(u64)result->scratch_address + result->tfr_offset, 1))
			return -ERANGE;
	}
	if (!result->hang_dump_address || !result->hang_dump_size)
		return result->hang_dump_address || result->hang_dump_size ? -ERANGE : 0;
	work[0] = &buffers->package;
	work[1] = &buffers->iq;
	work[2] = &buffers->stripes;
	work[3] = &buffers->scratch;
	work[4] = &buffers->cdm;
	for (i = 0; i < ARRAY_SIZE(work); i++)
		if (icp_ipe_job_contains(work[i], result->hang_dump_address, result->hang_dump_size))
			return 0;
	return -ERANGE;
}

MODULE_IMPORT_NS("DMA_BUF");

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-ipe-job-test.c"
#endif
