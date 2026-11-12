// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/align.h>
#include <linux/errno.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "icp-ipe.h"
#include "icp-ipe-stripe.h"

struct ipe_test_frame {
	struct icp_ipe_config config;
	struct icp_ipe_requirements requirements;
	struct icp_ipe_frame_buffers buffers;
};

static struct ipe_test_frame *ipe_test_alloc(struct kunit *test, u32 width, u32 height)
{
	struct icp_ipe_stripe_info info;
	struct ipe_test_frame *frame;
	struct icp_ipe_frame_buffers *b;
	size_t luma;
	unsigned int i;

	frame = kunit_kzalloc(test, sizeof(*frame), GFP_KERNEL);
	if (!frame)
		return NULL;
	frame->config = (struct icp_ipe_config) { width, height, ALIGN(width, 64) };
	frame->requirements = (struct icp_ipe_requirements) { 192, 64 };
	if (icp_ipe_stripe_generate(NULL, 0, width, height, &info) != -ENOSPC)
		return NULL;
	b = &frame->buffers;
	b->package = (struct icp_ipe_buffer) {
		kunit_kzalloc(test, 4200, GFP_KERNEL), 0x10000000, 4200,
	};
	b->iq = (struct icp_ipe_buffer) {
		kunit_kzalloc(test, 2584, GFP_KERNEL), 0x11000000, 2584,
	};
	b->stripes = (struct icp_ipe_buffer) {
		kunit_kzalloc(test, info.bytes, GFP_KERNEL), 0x12000000, info.bytes,
	};
	if (!b->package.vaddr || !b->iq.vaddr || !b->stripes.vaddr)
		return NULL;
	b->scratch = (struct icp_ipe_buffer) { NULL, 0x14000000, 192 };
	b->cdm = (struct icp_ipe_buffer) { NULL, 0x15000000, info.cdm_bytes + 32 };
	luma = (size_t)frame->config.stride * height;
	/* Symbolic DMA mappings: the builder never accesses image/work bytes. */
	for (i = 0; i < 2; i++) {
		b->input[i].iova = 0x20000000 + i * 0x04000000;
		b->input[i].size = i ? luma / 2 : luma;
		b->output[i].iova = 0x28000000 + i * 0x04000000;
		b->output[i].size = i ? luma / 2 : luma;
	}
	return frame;
}

static int ipe_test_build(struct ipe_test_frame *frame)
{
	return icp_ipe_frame_build(&frame->config, &frame->requirements, &frame->buffers,
				   NULL, 0x12345678, 0x1122334455667788ULL);
}

static int ipe_test_validate(struct ipe_test_frame *frame)
{
	return icp_ipe_frame_validate(&frame->config, &frame->requirements, &frame->buffers, NULL);
}

static void ipe_config_layout(struct kunit *test)
{
	const struct icp_ipe_config config = { 2016, 1512, 2048 };
	struct icp_ipe_config_io *wire;
	const u8 *bytes;
	/* Independent numeric offsets from Pixel firmware DWARF. */
	const u32 expected[][2] = {
		{ 0, 20 }, { 4, 2016 }, { 8, 1512 }, { 52, 2048 }, { 56, 1512 },
		{ 60, 2048 }, { 64, 756 }, { 672, 20 }, { 1192, 1 },
	};
	unsigned int i;

	wire = kunit_kmalloc(test, sizeof(*wire), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, wire);
	KUNIT_ASSERT_EQ(test, icp_ipe_config_build(wire, &config, 0x1122334455667788ULL), 0);
	bytes = (const u8 *)wire;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + expected[i][0]), expected[i][1]);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(bytes + 1208), 0x1122334455667788ULL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 84, 0, 588), NULL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 756, 0, 420), NULL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 1204, 0, 4), NULL);
}

static void ipe_config_reject(struct kunit *test)
{
	struct icp_ipe_config config = { 2015, 1512, 2048 };
	struct icp_ipe_config_io *wire = kunit_kmalloc(test, 1216, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, wire);
	memset(wire, 0xa5, 1216);
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(wire, 0xa5, 1216), NULL);
	config.width = 4098;
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), -EINVAL);
	config.width = 2016;
	config.stride = 2016;
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(NULL, &config, 0), -EINVAL);
}

static void ipe_frame_layout(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	const u32 expected[][2] = {
		{ 0, 0x12000000 }, { 4, 0x11000000 }, { 8, 0x14000000 }, { 12, 192 },
		{ 24, 0x15000000 }, { 32, 1 }, { 36, 0 }, { 40, 0x10000ee8 },
		{ 44, 256 }, { 48, 288 }, { 52, 0 }, { 68, 128 }, { 84, 0x12345678 },
		{ 88, 1 }, { 92, 0x20000000 }, { 96, 0x24000000 }, { 220, 0x28000000 },
		{ 224, 0x2c000000 }, { 316, 320 }, { 320, 352 },
	};
	const u8 *bytes;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	KUNIT_ASSERT_EQ(test, ipe_test_validate(frame), 0);
	bytes = frame->buffers.package.vaddr;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + expected[i][0]), expected[i][1]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 324, 0, 3480), NULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(bytes + 3808), 0x1122334455667788ULL);
	for (i = 0; i < 12; i++) {
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 3820 + 32 * i), 1U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 3832 + 32 * i), 255U);
	}
}

static void ipe_main_sizes(struct kunit *test)
{
	const u32 dimensions[][2] = { { 2016, 1512 }, { 4032, 3024 } };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dimensions); i++) {
		struct ipe_test_frame *frame = ipe_test_alloc(test, dimensions[i][0], dimensions[i][1]);

		KUNIT_ASSERT_NOT_NULL(test, frame);
		KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
		KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), 0);
	}
}

static void ipe_work_requirements(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);

	KUNIT_ASSERT_NOT_NULL(test, frame);
	frame->requirements.cdm_bytes = frame->buffers.cdm.size + 32;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -ENOSPC);
	frame->buffers.cdm.size = frame->requirements.cdm_bytes;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), 0);
	frame->requirements.scratch_bytes = 256;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -ENOSPC);
	frame->requirements.scratch_bytes = 0;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	memset(&frame->buffers.scratch, 0, sizeof(frame->buffers.scratch));
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), 0);
}

static void ipe_span_overflow(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);

	KUNIT_ASSERT_NOT_NULL(test, frame);
	frame->buffers.package.iova = 0xfffff000;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -ERANGE);
	frame->buffers.package.iova = 0x10000000;
	frame->buffers.input[0].iova = 0x100000000ULL;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -ERANGE);
	frame->buffers.input[0].iova = 0x20000001;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
}

static void ipe_alias_and_preflight(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	void *iq;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	memset(frame->buffers.package.vaddr, 0xa5, 4200);
	frame->buffers.input[0].iova = frame->buffers.cdm.iova;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.package.vaddr, 0xa5, 4200), NULL);
	frame->buffers.input[0].iova = 0x20000000;
	iq = frame->buffers.iq.vaddr;
	frame->buffers.iq.vaddr = frame->buffers.package.vaddr;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	frame->buffers.iq.vaddr = iq;
	frame->buffers.iq.size = 2583;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -ENOSPC);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.package.vaddr, 0xa5, 4200), NULL);
}

static void ipe_relative_arrays(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	u8 *bytes;
	const u32 invalid[][2] = { { 48, 256 }, { 52, U32_MAX }, { 40, 0 }, { 316, 353 } };
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	for (i = 0; i < ARRAY_SIZE(invalid); i++) {
		KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
		bytes = frame->buffers.package.vaddr;
		put_unaligned_le32(invalid[i][1], bytes + invalid[i][0]);
		KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	}
}

static void ipe_empty_and_skip(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	struct icp_ipe_frame_package *package;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	package = frame->buffers.package.vaddr;
	memset(&package->array[0], 0, 32);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), 0);
	package->array[1].count = cpu_to_le32(2);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->array[1].count = cpu_to_le32(1);
	package->array[1].program.type = cpu_to_le32(20);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->array[1].program.type = cpu_to_le32(255);
	package->array[1].program.allocated_internally = cpu_to_le32(1);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
}

static void ipe_unused_ports_and_iq(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	struct icp_ipe_frame_package *package;
	struct icp_ipe_iq_settings *iq;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	package = frame->buffers.package.vaddr;
	iq = frame->buffers.iq.vaddr;
	package->frame.data.frame_set[0].image[1].plane[0] = cpu_to_le32(0x20000000);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->frame.data.frame_set[0].image[1].plane[0] = 0;
	package->frame.data.batch_count = cpu_to_le32(17);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->frame.data.batch_count = cpu_to_le32(1);
	iq->color_correct_enable = cpu_to_le32(1);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	iq->color_correct_enable = 0;
	iq->display_clamp.luma_max = cpu_to_le32(1023);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
}

static void ipe_stripe_relocation(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	u8 *stripes;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	stripes = frame->buffers.stripes.vaddr;
	put_unaligned_le32(U32_MAX, stripes + 428);
	KUNIT_EXPECT_LT(test, ipe_test_validate(frame), 0);
}

/* Independent synthetic words from the original Pixel CC13/CDM encoders. */
static const struct icp_ipe_ccm ipe_test_ccm = {
	.coefficient = { { 128, 32, -64 }, { 16, 192, -32 }, { 64, 96, 128 } },
	.offset = { -1, 2, -3 },
};

static struct ipe_test_frame *ipe_test_ccm_alloc(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);

	if (!frame)
		return NULL;
	frame->buffers.ccm_program = (struct icp_ipe_buffer) {
		kunit_kmalloc(test, 44 + 8, GFP_KERNEL), 0x16000000, 44,
	};
	if (!frame->buffers.ccm_program.vaddr)
		return NULL;
	memset(frame->buffers.ccm_program.vaddr, 0xa5, 44 + 8);
	return frame;
}

static int ipe_test_ccm_build(struct ipe_test_frame *frame, const struct icp_ipe_ccm *ccm)
{
	return icp_ipe_frame_build(&frame->config, &frame->requirements,
				 &frame->buffers, ccm, 7, 9);
}

static int ipe_test_ccm_validate(struct ipe_test_frame *frame, const struct icp_ipe_ccm *ccm)
{
	return icp_ipe_frame_validate(&frame->config, &frame->requirements,
				    &frame->buffers, ccm);
}

static void ipe_ccm_original_words(struct kunit *test)
{
	static const u32 expected[] = {
		0x03000009, 0x5e68, 6291648, 32, 8392672, 4032, 4194320,
		128, 134021122, 2047, 0,
	};
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_frame_package *package;
	const u8 *bytes;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, &ipe_test_ccm), 0);
	bytes = frame->buffers.ccm_program.vaddr;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 4 * i), expected[i]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 44, 0xa5, 8), NULL);
	bytes = frame->buffers.iq.vaddr;
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2188), 1);
	package = frame->buffers.package.vaddr;
	KUNIT_EXPECT_EQ(test, le64_to_cpu(package->array[9].program.base_length),
			0x0002b00016000000ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[9].program.type), 20);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->frame.data.cdm), 0x15000000);
}

static void ipe_ccm_striping_unchanged(struct kunit *test)
{
	static const u32 dimensions[][2] = {
		{ 128, 96 }, { 2016, 1512 }, { 4032, 3024 },
	};
	struct ipe_test_frame *frame;
	void *baseline;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dimensions); i++) {
		frame = ipe_test_alloc(test, dimensions[i][0], dimensions[i][1]);
		KUNIT_ASSERT_NOT_NULL(test, frame);
		KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
		baseline = kunit_kmalloc(test, frame->buffers.stripes.size, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, baseline);
		memcpy(baseline, frame->buffers.stripes.vaddr, frame->buffers.stripes.size);
		frame->buffers.ccm_program = (struct icp_ipe_buffer) {
			kunit_kzalloc(test, 44, GFP_KERNEL), 0x16000000, 44,
		};
		KUNIT_ASSERT_NOT_NULL(test, frame->buffers.ccm_program.vaddr);
		KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), 0);
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, &ipe_test_ccm), 0);
		KUNIT_EXPECT_MEMEQ(test, frame->buffers.stripes.vaddr, baseline,
				   frame->buffers.stripes.size);
	}
}

static void ipe_ccm_signed_boundaries(struct kunit *test)
{
	static const u32 expected[] = { 128, 2047, 8388608, 0, 0, 2048, 1023, 1024, 0 };
	const struct icp_ipe_ccm ccm = {
		.coefficient = { { -2048, 2047, 0 }, { 0, 128, 0 }, { 0, 0, 128 } },
		.offset = { -1024, 1023, 0 },
	};
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	const struct icp_ipe_ccm_program *program;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, &ccm), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, &ccm), 0);
	program = frame->buffers.ccm_program.vaddr;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, le32_to_cpu(program->value[i]), expected[i]);
}

static void ipe_ccm_reject_unrepresentable(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_ccm ccm;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	memset(frame->buffers.package.vaddr, 0xa5, 4200);
	for (i = 0; i < 5; i++) {
		ccm = ipe_test_ccm;
		if (i < 2)
			ccm.coefficient[0][0] = i ? 2048 : -2049;
		else if (i < 4)
			ccm.offset[0] = i == 2 ? -1025 : 1024;
		else
			ccm.q_factor = 1;
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ccm),
				i == 4 ? -EINVAL : -ERANGE);
		KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.package.vaddr, 0xa5, 4200),
				    NULL);
		KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.ccm_program.vaddr, 0xa5, 52),
				    NULL);
	}
}

static void ipe_ccm_reject_inconsistent_program(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_frame_package *package;
	struct icp_ipe_iq_settings *iq;
	struct icp_ipe_ccm_program *program;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	package = frame->buffers.package.vaddr;
	iq = frame->buffers.iq.vaddr;
	program = frame->buffers.ccm_program.vaddr;
	for (i = 0; i < 8; i++) {
		KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), 0);
		switch (i) {
		case 0:
			iq->color_correct_enable = 0;
			break;
		case 1:
			package->array[9].count = 0;
			break;
		case 2:
			package->array[9].program.base_length = 0;
			break;
		case 3:
			package->array[9].program.type = cpu_to_le32(ICP_IPE_PROGRAM_SKIP);
			break;
		case 4:
			package->array[9].program.base_length ^= cpu_to_le64(1ULL << 44);
			break;
		case 5:
			package->array[9].program.allocated_internally = cpu_to_le32(1);
			break;
		case 6:
			program->header = cpu_to_le32(0x03000008);
			break;
		case 7:
			program->value[0] |= cpu_to_le32(0x80000000);
			break;
		}
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, &ipe_test_ccm), -EINVAL);
	}
}

static void ipe_ccm_owned_extent(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_buffer original;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	original = frame->buffers.ccm_program;
	frame->buffers.ccm_program.size = 43;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -ENOSPC);
	frame->buffers.ccm_program = original;
	frame->buffers.ccm_program.iova = frame->buffers.cdm.iova;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -EINVAL);
	frame->buffers.ccm_program = original;
	frame->buffers.ccm_program.vaddr = frame->buffers.iq.vaddr;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -EINVAL);
	frame->buffers.ccm_program = original;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	memset(&frame->buffers.ccm_program, 0, sizeof(frame->buffers.ccm_program));
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -ENOSPC);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), 0);
}

static struct kunit_case icp_ipe_cases[] = {
	KUNIT_CASE(ipe_ccm_original_words),
	KUNIT_CASE(ipe_ccm_striping_unchanged),
	KUNIT_CASE(ipe_ccm_signed_boundaries),
	KUNIT_CASE(ipe_ccm_reject_unrepresentable),
	KUNIT_CASE(ipe_ccm_reject_inconsistent_program),
	KUNIT_CASE(ipe_ccm_owned_extent),
	KUNIT_CASE(ipe_config_layout),
	KUNIT_CASE(ipe_config_reject),
	KUNIT_CASE(ipe_frame_layout),
	KUNIT_CASE(ipe_main_sizes),
	KUNIT_CASE(ipe_work_requirements),
	KUNIT_CASE(ipe_span_overflow),
	KUNIT_CASE(ipe_alias_and_preflight),
	KUNIT_CASE(ipe_relative_arrays),
	KUNIT_CASE(ipe_empty_and_skip),
	KUNIT_CASE(ipe_unused_ports_and_iq),
	KUNIT_CASE(ipe_stripe_relocation),
	{}
};

static struct kunit_suite icp_ipe_suite = {
	.name = "qcom-icp-ipe",
	.test_cases = icp_ipe_cases,
};

kunit_test_suite(icp_ipe_suite);

MODULE_LICENSE("GPL");
