// SPDX-License-Identifier: GPL-2.0-only
/* Pixel Titan170 firmware payload construction; no userspace command ABI. */

#include <linux/align.h>
#include <linux/array_size.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/overflow.h>
#include <linux/string.h>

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

int icp_ipe_ccm_validate(const struct icp_ipe_ccm *ccm)
{
	unsigned int row, col;

	if (!ccm)
		return 0;
	/* Only q=0 has a complete original packing/stripe/descriptor oracle. */
	if (ccm->q_factor)
		return -EINVAL;
	for (row = 0; row < 3; row++) {
		if (ccm->offset[row] < -1024 || ccm->offset[row] > 1023)
			return -ERANGE;
		for (col = 0; col < 3; col++)
			if (ccm->coefficient[row][col] < -2048 ||
			    ccm->coefficient[row][col] > 2047)
				return -ERANGE;
	}
	return 0;
}

static u32 icp_ipe_ccm_pair(s16 low, s16 high, u32 mask)
{
	return ((u32)low & mask) | (((u32)high & mask) << 16);
}

static void icp_ipe_ccm_build(struct icp_ipe_ccm_program *program,
			      const struct icp_ipe_ccm *ccm)
{
	const s16 (*m)[3] = ccm->coefficient;
	const s16 *k = ccm->offset;

	memset(program, 0, sizeof(*program));
	program->header = cpu_to_le32(0x03000009);
	program->register_offset = cpu_to_le32(0x5e68);
	program->value[0] = cpu_to_le32(icp_ipe_ccm_pair(m[1][1], m[2][1], 0xfff));
	program->value[1] = cpu_to_le32((u32)m[0][1] & 0xfff);
	program->value[2] = cpu_to_le32(icp_ipe_ccm_pair(m[1][2], m[2][2], 0xfff));
	program->value[3] = cpu_to_le32((u32)m[0][2] & 0xfff);
	program->value[4] = cpu_to_le32(icp_ipe_ccm_pair(m[1][0], m[2][0], 0xfff));
	program->value[5] = cpu_to_le32((u32)m[0][0] & 0xfff);
	program->value[6] = cpu_to_le32(icp_ipe_ccm_pair(k[1], k[2], 0x7ff));
	program->value[7] = cpu_to_le32((u32)k[0] & 0x7ff);
	program->value[8] = cpu_to_le32(ccm->q_factor);
}

static u64 icp_ipe_ccm_base_length(const struct icp_ipe_buffer *buffer)
{
	return buffer->iova | ((u64)(sizeof(struct icp_ipe_ccm_program) - 1) << 44);
}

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
				  const struct icp_ipe_ccm *ccm,
				  struct icp_ipe_stripe_info *info)
{
	const struct icp_ipe_buffer *all[10];
	size_t luma, chroma;
	unsigned int i, j;
	int ret;

	ret = icp_ipe_config_validate(config);
	if (ret || !requirements || !buffers)
		return ret ?: -EINVAL;

	ret = icp_ipe_ccm_validate(ccm);
	if (ret)
		return ret;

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
	all[9] = &buffers->ccm_program;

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
		case 9:
			minimum = ccm ? sizeof(struct icp_ipe_ccm_program) : 0;
			alignment = 8;
			break;
		default:
			minimum = i & 1 ? luma : chroma;
			break;
		}
		ret = icp_ipe_buffer_validate(all[i], minimum, alignment, i < 3 || i == 9);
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
			    const struct icp_ipe_config *config,
			    bool ccm_enabled)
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
	iq->color_correct_enable = cpu_to_le32(ccm_enabled);
}

static bool icp_ipe_iq_valid(const struct icp_ipe_iq_settings *iq,
			     const struct icp_ipe_config *config,
			     bool ccm_enabled)
{
	const struct icp_ipe_zoom_window *zoom = &iq->ica[0].zoom;
	const u8 *bytes = (const u8 *)iq;
	size_t ccm_offset = offsetof(struct icp_ipe_iq_settings, color_correct_enable);
	unsigned int i;

	if (le32_to_cpu(zoom->full_width) != config->width ||
	    le32_to_cpu(zoom->full_height) != config->height ||
	    zoom->left || zoom->top ||
	    le32_to_cpu(zoom->width) != config->width ||
	    le32_to_cpu(zoom->height) != config->height ||
	    memchr_inv(bytes + 24, 0, ccm_offset - 24) ||
	    le32_to_cpu(iq->color_correct_enable) != ccm_enabled ||
	    memchr_inv(bytes + 2192, 0, 2440 - 2192) ||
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
				 u32 base, __le32 selector, unsigned int index,
				 const struct icp_ipe_ccm *ccm)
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
	if (ccm && index == ICP_IPE_ARRAY_POST_LTM) {
		if (le32_to_cpu(array->count) != 1 ||
		    le64_to_cpu(program->base_length) !=
			icp_ipe_ccm_base_length(&buffers->ccm_program) ||
		    le32_to_cpu(program->type) != ICP_IPE_PROGRAM_GENERIC ||
		    program->uid || program->single_register || program->allocated_internally)
			return -EINVAL;
		return 0;
	}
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
			const struct icp_ipe_ccm *ccm,
			u32 request_id, u64 user_arg)
{
	struct icp_ipe_frame_package *package;
	struct icp_ipe_frame_data *frame;
	struct icp_ipe_frame_set *set;
	struct icp_ipe_stripe_info info;
	unsigned int i;
	int ret;

	ret = icp_ipe_frame_preflight(config, requirements, buffers, ccm, &info);
	if (ret)
		return ret;

	ret = icp_ipe_stripe_generate(buffers->stripes.vaddr, buffers->stripes.size,
				      config->width, config->height, &info);
	if (ret)
		return ret;

	icp_ipe_iq_init(buffers->iq.vaddr, config, !!ccm);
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
	if (ccm) {
		struct icp_ipe_program *program;

		icp_ipe_ccm_build(buffers->ccm_program.vaddr, ccm);
		program = &package->array[ICP_IPE_ARRAY_POST_LTM].program;
		program->base_length = cpu_to_le64(icp_ipe_ccm_base_length(&buffers->ccm_program));
		program->type = cpu_to_le32(ICP_IPE_PROGRAM_GENERIC);
	}
	package->frame.user_arg = cpu_to_le64(user_arg);

	return 0;
}

int icp_ipe_frame_validate(const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_frame_buffers *buffers,
			   const struct icp_ipe_ccm *ccm)
{
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_frame_data *frame;
	const struct icp_ipe_frame_set *set;
	struct icp_ipe_stripe_info info;
	u32 base;
	unsigned int i, plane;
	int ret;

	ret = icp_ipe_frame_preflight(config, requirements, buffers, ccm, &info);
	if (ret)
		return ret;
	ret = icp_ipe_stripe_validate(buffers->stripes.vaddr, info.bytes,
				      config->width, config->height, &info);
	if (ret)
		return ret;
	if (!icp_ipe_iq_valid(buffers->iq.vaddr, config, !!ccm))
		return -EINVAL;

	if (ccm) {
		struct icp_ipe_ccm_program expected;

		icp_ipe_ccm_build(&expected, ccm);
		if (memcmp(buffers->ccm_program.vaddr, &expected, sizeof(expected)))
			return -EINVAL;
	}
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
				     ICP_IPE_ARRAY_PRE_LTM, ccm);
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, frame->post_ltm_program_array,
					     ICP_IPE_ARRAY_POST_LTM, ccm);
	for (i = 0; !ret && i < 4; i++) {
		ret = icp_ipe_array_validate(buffers, base, frame->anr_program_array[i], i, ccm);
		if (!ret)
			ret = icp_ipe_array_validate(buffers, base, frame->tf_program_array[i],
						     ICP_IPE_ARRAY_TF_FULL + i, ccm);
	}
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, set->ica1_program_array,
					     ICP_IPE_ARRAY_ICA1, ccm);
	if (!ret)
		ret = icp_ipe_array_validate(buffers, base, set->ica2_program_array,
					     ICP_IPE_ARRAY_ICA2, ccm);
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
