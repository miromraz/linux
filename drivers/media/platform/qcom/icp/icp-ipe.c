// SPDX-License-Identifier: GPL-2.0-only
/* Pixel Titan170 firmware payload construction; no userspace command ABI. */

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include <asm/byteorder.h>

#include "icp-ipe.h"
#include "icp-ipe-stripe.h"

enum icp_ipe_array_index {
	ICP_IPE_ARRAY_ANR_FULL,
	ICP_IPE_ARRAY_ANR_DC4,
	ICP_IPE_ARRAY_ANR_DC16,
	ICP_IPE_ARRAY_ANR_DC64,
	ICP_IPE_ARRAY_TF_FULL,
	ICP_IPE_ARRAY_TF_DC4,
	ICP_IPE_ARRAY_TF_DC16,
	ICP_IPE_ARRAY_TF_DC64,
	ICP_IPE_ARRAY_PRE_LTM,
	ICP_IPE_ARRAY_POST_LTM,
	ICP_IPE_ARRAY_ICA1,
	ICP_IPE_ARRAY_ICA2,
};

static int icp_ipe_config_validate(const struct icp_ipe_config *config)
{
	if (!config || config->width < 2 || config->width > 4096 ||
	    config->height < 2 || config->height > 4096 ||
	    (config->width | config->height) & 1 ||
	    config->stride != ALIGN(config->width, 64))
		return -EINVAL;

	return 0;
}

static void icp_ipe_image_init(struct icp_ipe_image_descriptor *image,
			       const struct icp_ipe_config *config)
{
	image->info.format = cpu_to_le32(ICP_IPE_FORMAT_LINEAR_NV12);
	image->info.width = cpu_to_le32(config->width);
	image->info.height = cpu_to_le32(config->height);
	image->plane[0].stride = cpu_to_le32(config->stride);
	image->plane[0].height = cpu_to_le32(config->height);
	image->plane[1].stride = cpu_to_le32(config->stride);
	image->plane[1].height = cpu_to_le32(config->height / 2);
}

int icp_ipe_config_build(struct icp_ipe_config_io *dst,
			 const struct icp_ipe_config *config, u64 user_arg)
{
	int ret;

	if (!dst)
		return -EINVAL;

	ret = icp_ipe_config_validate(config);
	if (ret)
		return ret;

	memset(dst, 0, sizeof(*dst));
	icp_ipe_image_init(&dst->data.image[ICP_IPE_INPUT_FULL], config);
	icp_ipe_image_init(&dst->data.image[ICP_IPE_OUTPUT_DISPLAY], config);
	dst->data.max_batch = cpu_to_le32(1);
	dst->user_arg = cpu_to_le64(user_arg);

	return 0;
}

int icp_ipe_config_result_parse(const void *payload, size_t size,
				struct icp_ipe_requirements *requirements)
{
	const u8 *data = payload;

	/* The session checks the HFI envelope, command rc and cookies first. */
	if (!payload || !requirements || size != 8)
		return -EINVAL;

	requirements->scratch_bytes = get_unaligned_le32(data);
	requirements->cdm_bytes = get_unaligned_le32(data + 4);

	return 0;
}

static int icp_ipe_buffer_validate(const struct icp_ipe_buffer *buffer,
				 size_t minimum, u32 alignment, bool cpu_access)
{
	u64 end;
	unsigned long cpu_end;

	if (!minimum)
		return buffer->vaddr || buffer->iova || buffer->size ? -EINVAL : 0;

	if (buffer->size < minimum)
		return -ENOSPC;
	if (!buffer->iova || !IS_ALIGNED(buffer->iova, alignment) ||
	    (cpu_access && (!buffer->vaddr ||
			   !IS_ALIGNED((unsigned long)buffer->vaddr, 8))))
		return -EINVAL;
	if (buffer->size > U32_MAX ||
	    check_add_overflow(buffer->iova, (u64)buffer->size, &end) ||
	    end > (u64)U32_MAX + 1 ||
	    (buffer->vaddr && check_add_overflow((unsigned long)buffer->vaddr,
					       buffer->size, &cpu_end)))
		return -ERANGE;

	return 0;
}

static bool icp_ipe_buffers_overlap(const struct icp_ipe_buffer *a,
				    const struct icp_ipe_buffer *b)
{
	unsigned long av = (unsigned long)a->vaddr;
	unsigned long bv = (unsigned long)b->vaddr;

	if (!a->size || !b->size)
		return false;
	if (a->iova < b->iova + b->size && b->iova < a->iova + a->size)
		return true;

	return av && bv && av < bv + b->size && bv < av + a->size;
}

static int icp_ipe_frame_preflight(const struct icp_ipe_config *config,
				  const struct icp_ipe_requirements *requirements,
				  const struct icp_ipe_frame_buffers *buffers,
				  struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_buffer *all[9];
	size_t luma, chroma;
	unsigned int i, j;
	int ret;

	ret = icp_ipe_config_validate(config);
	if (ret || !requirements || !buffers)
		return ret ?: -EINVAL;

	/* A size query runs no vendor code and never writes a stripe buffer. */
	ret = icp_ipe_stripe_generate(NULL, 0, config->width, config->height, info);
	if (ret != -ENOSPC)
		return ret ?: -EINVAL;
	if (!info->bytes || info->bytes > U32_MAX ||
	    info->used_bytes > info->bytes || !info->cdm_bytes || !info->stripes)
		return -EINVAL;

	luma = (size_t)config->stride * config->height;
	chroma = luma / 2;
	all[0] = &buffers->package;
	all[1] = &buffers->iq;
	all[2] = &buffers->stripes;
	all[3] = &buffers->scratch;
	all[4] = &buffers->cdm;
	all[5] = &buffers->input[0];
	all[6] = &buffers->input[1];
	all[7] = &buffers->output[0];
	all[8] = &buffers->output[1];

	for (i = 0; i < ARRAY_SIZE(all); i++) {
		size_t minimum;
		u32 alignment = 64;

		switch (i) {
		case 0:
			minimum = sizeof(struct icp_ipe_frame_package);
			alignment = 8;
			break;
		case 1:
			minimum = sizeof(struct icp_ipe_iq_settings);
			alignment = 8;
			break;
		case 2:
			minimum = info->bytes;
			alignment = 8;
			break;
		case 3:
			minimum = requirements->scratch_bytes;
			break;
		case 4:
			minimum = max(requirements->cdm_bytes, info->cdm_bytes);
			alignment = 32;
			break;
		default:
			minimum = i & 1 ? luma : chroma;
			break;
		}
		ret = icp_ipe_buffer_validate(all[i], minimum, alignment, i < 3);
		if (ret)
			return ret;
	}

	/* Borrowed allocation extents must not alias firmware working memory. */
	for (i = 0; i < ARRAY_SIZE(all); i++)
		for (j = i + 1; j < ARRAY_SIZE(all); j++)
			if (icp_ipe_buffers_overlap(all[i], all[j]))
				return -EINVAL;

	return 0;
}

static void icp_ipe_iq_init(struct icp_ipe_iq_settings *iq,
			    const struct icp_ipe_config *config)
{
	struct icp_ipe_zoom_window *zoom = &iq->ica[0].zoom;

	memset(iq, 0, sizeof(*iq));
	zoom->full_width = cpu_to_le32(config->width);
	zoom->full_height = cpu_to_le32(config->height);
	zoom->width = cpu_to_le32(config->width);
	zoom->height = cpu_to_le32(config->height);
	iq->video_clamp.luma_max = cpu_to_le32(255);
	iq->video_clamp.chroma_max = cpu_to_le32(255);
	iq->display_clamp = iq->video_clamp;
}

static bool icp_ipe_iq_valid(const struct icp_ipe_iq_settings *iq,
			     const struct icp_ipe_config *config)
{
	const struct icp_ipe_zoom_window *zoom = &iq->ica[0].zoom;
	const u8 *bytes = (const u8 *)iq;
	unsigned int i;

	if (le32_to_cpu(zoom->full_width) != config->width ||
	    le32_to_cpu(zoom->full_height) != config->height ||
	    zoom->left || zoom->top ||
	    le32_to_cpu(zoom->width) != config->width ||
	    le32_to_cpu(zoom->height) != config->height ||
	    memchr_inv(bytes + 24, 0, 2440 - 24) ||
	    memchr_inv(bytes + 2472, 0, sizeof(*iq) - 2472))
		return false;

	for (i = 0; i < 2; i++) {
		const struct icp_ipe_clamp_settings *clamp;

		clamp = i ? &iq->display_clamp : &iq->video_clamp;
		if (clamp->luma_min || clamp->chroma_min ||
		    le32_to_cpu(clamp->luma_max) != 255 ||
		    le32_to_cpu(clamp->chroma_max) != 255)
			return false;
	}

	return true;
}

static __le32 icp_ipe_array_offset(unsigned int index)
{
	return cpu_to_le32(index * sizeof(struct icp_ipe_program_array));
}

static int icp_ipe_array_validate(const struct icp_ipe_frame_buffers *buffers,
				 u32 base, __le32 selector, unsigned int index)
{
	const struct icp_ipe_frame_package *package = buffers->package.vaddr;
	const struct icp_ipe_program_array *array = &package->array[index];
	const struct icp_ipe_program *program = &array->program;
	u32 offset = le32_to_cpu(selector);
	u32 address;

	/* The firmware adds this base even when the selector itself is zero. */
	if (selector != icp_ipe_array_offset(index) ||
	    check_add_overflow(base, offset, &address) ||
	    (u64)address + sizeof(*array) >
		buffers->package.iova + sizeof(*package))
		return -EINVAL;
	if (array->allocator)
		return -EINVAL;
	if (!array->count)
		return memchr_inv(program, 0, sizeof(*program)) ? -EINVAL : 0;
	if (le32_to_cpu(array->count) != 1 || program->base_length ||
	    le32_to_cpu(program->type) != ICP_IPE_PROGRAM_SKIP ||
	    program->uid || program->single_register || program->allocated_internally)
		return -EINVAL;

	return 0;
}

int icp_ipe_frame_build(const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_frame_buffers *buffers,
			u32 request_id, u64 user_arg)
{
	struct icp_ipe_frame_package *package;
	struct icp_ipe_frame_data *frame;
	struct icp_ipe_frame_set *set;
	struct icp_ipe_stripe_info info;
	unsigned int i;
	int ret;

	ret = icp_ipe_frame_preflight(config, requirements, buffers, &info);
	if (ret)
		return ret;

	ret = icp_ipe_stripe_generate(buffers->stripes.vaddr, buffers->stripes.size,
				      config->width, config->height, &info);
	if (ret)
		return ret;

	icp_ipe_iq_init(buffers->iq.vaddr, config);
	package = buffers->package.vaddr;
	memset(package, 0, sizeof(*package));
	frame = &package->frame.data;
	set = &frame->frame_set[0];
	frame->striping = cpu_to_le32(buffers->stripes.iova);
	frame->iq_settings = cpu_to_le32(buffers->iq.iova);
	frame->scratch = cpu_to_le32(buffers->scratch.iova);
	frame->scratch_size = cpu_to_le32(buffers->scratch.size);
	frame->cdm = cpu_to_le32(buffers->cdm.iova);
	frame->cdm_size = cpu_to_le32(buffers->cdm.size);
	/* Exact Pixel ExecuteProcessRequest at 0x22ec34 also clears the target. */
	frame->max_cores = cpu_to_le32(1);
	frame->program_array_base = cpu_to_le32(buffers->package.iova +
					offsetof(struct icp_ipe_frame_package, array));
	frame->request_id = cpu_to_le32(request_id);
	frame->batch_count = cpu_to_le32(1);
	frame->pre_ltm_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_PRE_LTM);
	frame->post_ltm_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_POST_LTM);
	for (i = 0; i < 4; i++) {
		frame->anr_program_array[i] = icp_ipe_array_offset(i);
		frame->tf_program_array[i] = icp_ipe_array_offset(ICP_IPE_ARRAY_TF_FULL + i);
	}
	set->ica1_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_ICA1);
	set->ica2_program_array = icp_ipe_array_offset(ICP_IPE_ARRAY_ICA2);
	for (i = 0; i < ICP_IPE_NUM_PLANES; i++) {
		set->image[ICP_IPE_INPUT_FULL].plane[i] = cpu_to_le32(buffers->input[i].iova);
		set->image[ICP_IPE_OUTPUT_DISPLAY].plane[i] = cpu_to_le32(buffers->output[i].iova);
	}
	for (i = 0; i < ARRAY_SIZE(package->array); i++) {
		package->array[i].count = cpu_to_le32(1);
		package->array[i].program.type = cpu_to_le32(ICP_IPE_PROGRAM_SKIP);
	}
	package->frame.user_arg = cpu_to_le64(user_arg);

	return 0;
}

int icp_ipe_frame_validate(const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_frame_buffers *buffers)
{
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_frame_data *frame;
	const struct icp_ipe_frame_set *set;
	struct icp_ipe_stripe_info info;
	u32 base;
	unsigned int i, plane;
	int ret;

	ret = icp_ipe_frame_preflight(config, requirements, buffers, &info);
	if (ret)
		return ret;
	ret = icp_ipe_stripe_validate(buffers->stripes.vaddr, info.bytes,
				      config->width, config->height, &info);
	if (ret)
		return ret;
	if (!icp_ipe_iq_valid(buffers->iq.vaddr, config))
		return -EINVAL;

	package = buffers->package.vaddr;
	frame = &package->frame.data;
	set = &frame->frame_set[0];
	base = le32_to_cpu(frame->program_array_base);
	if (le32_to_cpu(frame->striping) != buffers->stripes.iova ||
	    le32_to_cpu(frame->iq_settings) != buffers->iq.iova ||
	    le32_to_cpu(frame->scratch) != buffers->scratch.iova ||
	    le32_to_cpu(frame->scratch_size) != buffers->scratch.size ||
	    le32_to_cpu(frame->cdm) != buffers->cdm.iova ||
	    le32_to_cpu(frame->cdm_size) != buffers->cdm.size ||
	    base != buffers->package.iova + offsetof(struct icp_ipe_frame_package, array) ||
	    frame->ubwc_stats || frame->ubwc_stats_size ||
	    le32_to_cpu(frame->max_cores) != 1 || frame->target_completion_ns ||
	    le32_to_cpu(frame->batch_count) != 1 || package->frame.padding ||
	    memchr_inv(&frame->frame_set[1], 0, sizeof(frame->frame_set) - sizeof(*set)))
		return -EINVAL;

	ret = icp_ipe_array_validate(buffers, base, frame->pre_ltm_program_array,
				     ICP_IPE_ARRAY_PRE_LTM);
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, frame->post_ltm_program_array,
					     ICP_IPE_ARRAY_POST_LTM);
	for (i = 0; !ret && i < 4; i++) {
		ret = icp_ipe_array_validate(buffers, base, frame->anr_program_array[i], i);
		if (!ret)
			ret = icp_ipe_array_validate(buffers, base, frame->tf_program_array[i],
						     ICP_IPE_ARRAY_TF_FULL + i);
	}
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, set->ica1_program_array, ICP_IPE_ARRAY_ICA1);
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, set->ica2_program_array, ICP_IPE_ARRAY_ICA2);
	if (ret)
		return ret;

	for (i = 0; i < ICP_IPE_NUM_PORTS; i++) {
		const struct icp_ipe_image_address *image = &set->image[i];

		for (plane = 0; plane < ICP_IPE_NUM_PLANES; plane++) {
			u64 expected = 0;

			if (i == ICP_IPE_INPUT_FULL)
				expected = buffers->input[plane].iova;
			else if (i == ICP_IPE_OUTPUT_DISPLAY)
				expected = buffers->output[plane].iova;
			if (le32_to_cpu(image->plane[plane]) != expected || image->metadata[plane])
				return -EINVAL;
		}
	}

	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-ipe-test.c"
#endif
