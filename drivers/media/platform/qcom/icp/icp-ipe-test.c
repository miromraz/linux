// SPDX-License-Identifier: GPL-2.0-only
#include <kunit/test.h>
#include <linux/align.h>
#include <linux/errno.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "icp-ipe.h"
#include "icp-ipe-stripe.h"
#ifdef LTM_DEVICE_FLAT_PRIV
#include "ltm-device-flat.inc"
#endif

#define IPE_TEST_PACKAGE	sizeof(struct icp_ipe_frame_package)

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
	if (icp_ipe_stripe_generate(NULL, 0, width, height, 0, &info) != -ENOSPC)
		return NULL;
	b = &frame->buffers;
	b->package = (struct icp_ipe_buffer) {
		kunit_kzalloc(test, IPE_TEST_PACKAGE, GFP_KERNEL), 0x10000000, IPE_TEST_PACKAGE,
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
	static const u32 bad_stride[] = { 2000, 2024, 2080 };
	struct icp_ipe_config config = { 2015, 1512, 2048 };
	struct icp_ipe_config_io *wire = kunit_kmalloc(test, 1216, GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, wire);
	memset(wire, 0xa5, 1216);
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(wire, 0xa5, 1216), NULL);
	config.width = 4626;
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), -EINVAL);
	config.width = 2016;
	/* The stride is 16-byte aligned, from the width up to ALIGN(width, 64). */
	for (i = 0; i < ARRAY_SIZE(bad_stride); i++) {
		config.stride = bad_stride[i];
		KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), -EINVAL);
	}
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(wire, 0xa5, 1216), NULL);
	config.stride = 2016;
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 52), 2016);
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(NULL, &config, 0), -EINVAL);
	/* The stock still path runs the IPE at stride 4624, as the BPS writes it. */
	config = (struct icp_ipe_config){ 4624, 3468, 4624 };
	KUNIT_EXPECT_EQ(test, icp_ipe_config_build(wire, &config, 0), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)wire + 52), 4624);
}

static void ipe_frame_layout(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	const u32 expected[][2] = {
		{ 0, 0x12000000 }, { 4, 0x11000000 }, { 8, 0x14000000 }, { 12, 192 },
		{ 24, 0x15000000 }, { 32, 1 }, { 36, 0 }, { 40, 0x10000ee8 },
		{ 44, 1024 }, { 48, 1152 }, { 52, 0 }, { 68, 512 }, { 84, 0x12345678 },
		{ 88, 1 }, { 92, 0x20000000 }, { 96, 0x24000000 }, { 220, 0x28000000 },
		{ 224, 0x2c000000 }, { 316, 1280 }, { 320, 1408 },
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
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 3820 + 128 * i), 1U);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 3832 + 128 * i), 255U);
	}
}

static void ipe_main_sizes(struct kunit *test)
{
	const u32 dimensions[][2] = {
		{ 1920, 1080 }, { 2016, 1136 }, { 2016, 1512 }, { 3264, 2448 }, { 4032, 3024 },
		{ 1280, 960 }, { 1440, 1080 }, { 4624, 3468 }, { 3840, 2160 }, { 4032, 2272 },
		{ 2400, 1352 },
	};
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
	memset(frame->buffers.package.vaddr, 0xa5, IPE_TEST_PACKAGE);
	frame->buffers.input[0].iova = frame->buffers.cdm.iova;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.package.vaddr, 0xa5,
					     IPE_TEST_PACKAGE), NULL);
	frame->buffers.input[0].iova = 0x20000000;
	iq = frame->buffers.iq.vaddr;
	frame->buffers.iq.vaddr = frame->buffers.package.vaddr;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	frame->buffers.iq.vaddr = iq;
	frame->buffers.iq.size = 2583;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -ENOSPC);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.package.vaddr, 0xa5,
					     IPE_TEST_PACKAGE), NULL);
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
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[0].count), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[0].program[0].type), 255);
	memset(&package->array[0], 0, sizeof(package->array[0]));
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	package->array[1].count = cpu_to_le32(2);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->array[1].count = cpu_to_le32(1);
	package->array[1].program[0].type = cpu_to_le32(20);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->array[1].program[0].type = cpu_to_le32(255);
	package->array[1].program[0].allocated_internally = cpu_to_le32(1);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
	package->array[1].program[0].allocated_internally = 0;
	package->array[1].program[1].type = cpu_to_le32(255);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), -EINVAL);
}

/* TF names match the stock firmware definitions and a TF-off frame carries no TF state. */
static void ipe_tf_names_and_off(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	struct icp_ipe_frame_package *package;
	unsigned int i;

	KUNIT_EXPECT_EQ(test, ICP_IPE_INPUT_FULL_REF, ICP_IPE_INPUT_FULL + 4);
	KUNIT_EXPECT_EQ(test, ICP_IPE_OUTPUT_FULL_REF, ICP_IPE_OUTPUT_DISPLAY + 2);
	KUNIT_EXPECT_EQ(test, ICP_IPE_PROGRAM_TF, ICP_IPE_PROGRAM_ANR + 1);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	package = frame->buffers.package.vaddr;
	for (i = 4; i < 8; i++) {
		KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[i].count), 1);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[i].program[0].type), ICP_IPE_PROGRAM_SKIP);
	}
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
static const struct icp_ipe_iq ipe_test_ccm = {
	.ccm_enable = true,
	.ccm = {
		.coefficient = { { 128, 32, -64 }, { 16, 192, -32 }, { 64, 96, 128 } },
		.offset = { -1, 2, -3 },
	},
};

/* The post-LTM register stream follows the 72-byte pre-LTM stream. */
#define IPE_TEST_POST		offsetof(struct icp_ipe_iq_program, post)
#define IPE_TEST_PROGRAM	sizeof(struct icp_ipe_iq_program)

static struct ipe_test_frame *ipe_test_ccm_alloc(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);

	if (!frame)
		return NULL;
	frame->buffers.iq_program = (struct icp_ipe_buffer) {
		kunit_kmalloc(test, IPE_TEST_PROGRAM + 8, GFP_KERNEL), 0x16000000, IPE_TEST_PROGRAM,
	};
	if (!frame->buffers.iq_program.vaddr)
		return NULL;
	memset(frame->buffers.iq_program.vaddr, 0xa5, IPE_TEST_PROGRAM + 8);
	return frame;
}

static int ipe_test_ccm_build(struct ipe_test_frame *frame, const struct icp_ipe_iq *ccm)
{
	return icp_ipe_frame_build(&frame->config, &frame->requirements,
				 &frame->buffers, ccm, 7, 9);
}

static int ipe_test_ccm_validate(struct ipe_test_frame *frame, const struct icp_ipe_iq *ccm)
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
	bytes = frame->buffers.iq_program.vaddr;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + IPE_TEST_POST + 4 * i),
				expected[i]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + IPE_TEST_PROGRAM, 0xa5, 8), NULL);
	bytes = frame->buffers.iq.vaddr;
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2188), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2092), 0);
	package = frame->buffers.package.vaddr;
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[9].count), 1);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(package->array[9].program[0].base_length),
			0x0002b00016000048ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[9].program[0].type), 20);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->array[8].program[0].type), 255);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(package->frame.data.cdm), 0x15000000);
}

static void ipe_ccm_striping_unchanged(struct kunit *test)
{
	static const u32 dimensions[][2] = {
		{ 128, 96 }, { 1920, 1080 }, { 2016, 1136 }, { 2016, 1512 },
		{ 3264, 2448 }, { 4032, 3024 }, { 1280, 960 }, { 1440, 1080 }, { 4624, 3468 },
		{ 3840, 2160 }, { 4032, 2272 }, { 2400, 1352 },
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
		frame->buffers.iq_program = (struct icp_ipe_buffer) {
			kunit_kzalloc(test, IPE_TEST_PROGRAM, GFP_KERNEL), 0x16000000,
			IPE_TEST_PROGRAM,
		};
		KUNIT_ASSERT_NOT_NULL(test, frame->buffers.iq_program.vaddr);
		KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), 0);
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, &ipe_test_ccm), 0);
		KUNIT_EXPECT_MEMEQ(test, frame->buffers.stripes.vaddr, baseline,
				   frame->buffers.stripes.size);
	}
}

static void ipe_ccm_signed_boundaries(struct kunit *test)
{
	static const u32 expected[] = { 128, 2047, 8388608, 0, 0, 2048, 1023, 1024, 0 };
	static const struct icp_ipe_iq ccm = {
		.ccm_enable = true,
		.ccm = {
			.coefficient = { { -2048, 2047, 0 }, { 0, 128, 0 }, { 0, 0, 128 } },
			.offset = { -1024, 1023, 0 },
		},
	};
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	const struct icp_ipe_ccm_program *program;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, &ccm), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, &ccm), 0);
	program = frame->buffers.iq_program.vaddr + IPE_TEST_POST;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, le32_to_cpu(program->value[i]), expected[i]);
}

static void ipe_ccm_reject_unrepresentable(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *ccm = kunit_kmalloc(test, sizeof(*ccm), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, ccm);
	memset(frame->buffers.package.vaddr, 0xa5, IPE_TEST_PACKAGE);
	for (i = 0; i < 5; i++) {
		*ccm = ipe_test_ccm;
		if (i < 2)
			ccm->ccm.coefficient[0][0] = i ? 2048 : -2049;
		else if (i < 4)
			ccm->ccm.offset[0] = i == 2 ? -1025 : 1024;
		else
			ccm->ccm.q_factor = 1;
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, ccm),
				i == 4 ? -EINVAL : -ERANGE);
		KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.package.vaddr, 0xa5,
						     IPE_TEST_PACKAGE), NULL);
		KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.iq_program.vaddr, 0xa5,
						     IPE_TEST_PROGRAM + 8), NULL);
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
	program = frame->buffers.iq_program.vaddr + IPE_TEST_POST;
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
			package->array[9].program[0].base_length = 0;
			break;
		case 3:
			package->array[9].program[0].type = cpu_to_le32(ICP_IPE_PROGRAM_SKIP);
			break;
		case 4:
			package->array[9].program[0].base_length ^= cpu_to_le64(1ULL << 44);
			break;
		case 5:
			package->array[9].program[0].allocated_internally = cpu_to_le32(1);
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
	original = frame->buffers.iq_program;
	frame->buffers.iq_program.size = IPE_TEST_PROGRAM - 1;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -ENOSPC);
	frame->buffers.iq_program = original;
	frame->buffers.iq_program.iova = frame->buffers.cdm.iova;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -EINVAL);
	frame->buffers.iq_program = original;
	frame->buffers.iq_program.vaddr = frame->buffers.iq.vaddr;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -EINVAL);
	frame->buffers.iq_program = original;
	KUNIT_EXPECT_EQ(test, ipe_test_build(frame), -EINVAL);
	memset(&frame->buffers.iq_program, 0, sizeof(frame->buffers.iq_program));
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, &ipe_test_ccm), -ENOSPC);
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_validate(frame), 0);
}

/* BT.601-like colour path: CST before LTM, CC and CV after it, then the gamma LUT. */
static struct icp_ipe_iq *ipe_test_stages(struct kunit *test)
{
	static const struct icp_ipe_cv cv = {
		.luma = { 77, 150, 29 }, .luma_offset = -12, .a = { 145, 130 },
		.b = { -80, -70 }, .c = { 183, 170 }, .d = { -30, -20 },
		.kcb = 512, .kcr = 512,
	};
	static const struct icp_ipe_cst cst = {
		.coefficient = { { 1024, -352, -731 }, { 1024, 1815, 0 }, { 1024, 0, 1436 } },
		.input_offset = { 0, 128, 128 },
		.clamp_max = { 255, 255, 255 },
	};
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int i;

	if (!iq)
		return NULL;
	*iq = ipe_test_ccm;
	iq->cst_enable = true;
	iq->cv_enable = true;
	iq->glut_enable = true;
	iq->cst = cst;
	iq->cv = cv;
	for (i = 0; i < 256; i++) {
		iq->glut.knot[0][i] = 4 * i;
		iq->glut.knot[1][i] = 4 * i;
		iq->glut.knot[2][i] = 1023 - 4 * i;
	}
	iq->glut.knot[0][256] = 1023;
	iq->glut.knot[1][256] = 1024;
	iq->glut.knot[2][256] = 0;
	return iq;
}

static void ipe_iq_stage_words(struct kunit *test)
{
	static const u32 pre[] = {
		0x0300000c, 0x5a68,
		0x1ea00400, 0x1d25, 0, 0x00ff0000,
		0x07170400, 0, 0x80, 0x00ff0000,
		0x400, 0x59c, 0x80, 0x00ff0000,
	};
	static const u32 cv[] = {
		0x03000008, 0x6468, 0x0096004d, 0x07f4001d, 0x00820091, 0x0fba0fb0,
		0x00aa00b7, 0x0fec0fe2, 0x200, 0x200,
	};
	static const u32 dmi[] = {
		0x010003ff, 0x16000400, 0x01006008,
		0x010003ff, 0x16000800, 0x02006008,
		0x010003ff, 0x16000c00, 0x03006008,
	};
	/* CST, CC, gamma and CV enables in IpeIQSettings. */
	static const u32 enables[] = { 2092, 2188, 2192, 2200 };
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = ipe_test_stages(test);
	const size_t glut_dmi = offsetof(struct icp_ipe_iq_program, glut_dmi);
	const size_t glut_lut = offsetof(struct icp_ipe_iq_program, glut_lut);
	const struct icp_ipe_program_array *array;
	struct icp_ipe_frame_package *package;
	const u8 *bytes;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	bytes = frame->buffers.iq_program.vaddr;
	for (i = 0; i < ARRAY_SIZE(pre); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 4 * i), pre[i]);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + IPE_TEST_POST), 0x03000009);
	for (i = 0; i < ARRAY_SIZE(cv); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + IPE_TEST_POST + 44 + 4 * i),
				cv[i]);
	for (i = 0; i < ARRAY_SIZE(dmi); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + glut_dmi + 4 * i), dmi[i]);
	/* LUT entry: knot | (next knot - knot) << 10, the delta 10-bit signed. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + glut_lut), 0x1000);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + glut_lut + 4 * 255), 0xffc);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + glut_lut + 1024 + 4 * 255), 0x13fc);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + glut_lut + 2048), 0xff3ff);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + glut_lut + 2048 + 4 * 255), 0xff403);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + IPE_TEST_PROGRAM, 0xa5, 8), NULL);

	bytes = frame->buffers.iq.vaddr;
	for (i = 0; i < ARRAY_SIZE(enables); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + enables[i]), 1);
	package = frame->buffers.package.vaddr;
	array = &package->array[8];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length), 0x0003700016000000ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 20);
	array = &package->array[9];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 2);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length), 0x0005300016000048ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 20);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[1].base_length), 0x00023000160002b8ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[1].type), 12);
	KUNIT_EXPECT_EQ(test, array->program[1].uid, 0);

	/* A changed LUT entry or a dropped stage no longer matches. */
	put_unaligned_le32(0x1001, frame->buffers.iq_program.vaddr + glut_lut);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	iq->glut_enable = false;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);
}

static void ipe_iq_stage_ranges(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = ipe_test_stages(test);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	for (i = 0; i < 7; i++) {
		struct icp_ipe_iq *bad = kunit_kmalloc(test, sizeof(*bad), GFP_KERNEL);

		KUNIT_ASSERT_NOT_NULL(test, bad);
		*bad = *iq;
		switch (i) {
		case 0:
			bad->cst.coefficient[1][1] = 4096;
			break;
		case 1:
			bad->cst.clamp_min[0] = 256;
			break;
		case 2:
			bad->cst.input_offset[2] = -1025;
			break;
		case 3:
			bad->cv.kcb = 4096;
			break;
		case 4:
			bad->cv.d[1] = -2049;
			break;
		case 5:
			bad->glut.knot[0][255] = 1024;
			break;
		case 6:
			bad->glut.knot[2][1] = 1023 - 513;
			break;
		}
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, bad), -ERANGE);
		KUNIT_EXPECT_PTR_EQ(test, memchr_inv(frame->buffers.iq_program.vaddr, 0xa5,
						     IPE_TEST_PROGRAM + 8), NULL);
	}
}

/* Layer 2, edge alignment and RNR on; the registers hold only in-field bits. */
static struct icp_ipe_iq *ipe_test_asf(struct kunit *test)
{
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int i;

	if (!iq)
		return NULL;
	iq->asf_enable = true;
	iq->asf.params[ICP_IPE_ASF_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_LAYER_1_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_LAYER_2_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_EDGE_ALIGN_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_RNR_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_SP] = 8;
	for (i = 0; i < ICP_IPE_ASF_REGS; i++)
		iq->asf.reg[i] = icp_ipe_asf_reg_mask[i] & 0x55555555;
	for (i = 0; i < ICP_IPE_ASF_LUT_ROWS * ICP_IPE_ASF_LUT_SIZE; i++)
		((u8 *)iq->asf.lut)[i] = i * 7;
	memset(&iq->asf.lut[16][ICP_IPE_ASF_SKIN_ENTRIES], 0,
	       ICP_IPE_ASF_LUT_SIZE - ICP_IPE_ASF_SKIN_ENTRIES);
	memset(&iq->asf.lut[17][ICP_IPE_ASF_SKIN_ENTRIES], 0,
	       ICP_IPE_ASF_LUT_SIZE - ICP_IPE_ASF_SKIN_ENTRIES);
	return iq;
}

static void ipe_asf_ranges(struct kunit *test)
{
	struct icp_ipe_iq *iq = ipe_test_asf(test);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	/* Every register word rejects the first bit outside its fields. */
	for (i = 0; i < ICP_IPE_ASF_REGS; i++) {
		u32 saved = iq->asf.reg[i];
		u32 outside = ~icp_ipe_asf_reg_mask[i];

		if (outside) {
			iq->asf.reg[i] |= outside & -outside;
			KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		}
		iq->asf.reg[i] = icp_ipe_asf_reg_mask[i];
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		iq->asf.reg[i] = saved;
	}
	/* The stock packing leaves the bits between and above the fields reserved. */
	iq->asf.reg[0] |= BIT(9);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.reg[0] &= ~BIT(9);
	iq->asf.reg[54] |= BIT(1);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.reg[54] &= ~BIT(1);
	iq->asf.params[ICP_IPE_ASF_SP] = 17;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.params[ICP_IPE_ASF_SP] = 16;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->asf.params[ICP_IPE_ASF_CONTRAST_EN] = 2;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.params[ICP_IPE_ASF_CONTRAST_EN] = 0;
	iq->asf.params[ICP_IPE_ASF_EN] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.params[ICP_IPE_ASF_EN] = 1;
	iq->asf.lut[16][ICP_IPE_ASF_SKIN_ENTRIES] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.lut[16][ICP_IPE_ASF_SKIN_ENTRIES] = 0;
	iq->asf.lut[17][ICP_IPE_ASF_LUT_SIZE - 1] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->asf.lut[17][ICP_IPE_ASF_LUT_SIZE - 1] = 0;
	/* The full range of every other table byte is valid. */
	iq->asf.lut[15][ICP_IPE_ASF_LUT_SIZE - 1] = 255;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	/* A disabled stage is not looked at. */
	iq->asf_enable = false;
	iq->asf.params[ICP_IPE_ASF_EN] = 7;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	KUNIT_EXPECT_FALSE(test, icp_ipe_iq_active(iq));
}

static void ipe_asf_settings_and_stripes(struct kunit *test)
{
	struct icp_ipe_iq *iq = ipe_test_asf(test);
	struct ipe_test_frame *frame = ipe_test_alloc(test, 4032, 3024);
	const struct icp_ipe_iq_settings *settings;
	const u8 *bytes;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	frame->buffers.iq_program = (struct icp_ipe_buffer) {
		kunit_kzalloc(test, sizeof(struct icp_ipe_iq_program), GFP_KERNEL), 0x16000000,
		sizeof(struct icp_ipe_iq_program),
	};
	KUNIT_ASSERT_NOT_NULL(test, frame->buffers.iq_program.vaddr);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(iq),
			ICP_IPE_STRIPE_ASF_LAYER1 | ICP_IPE_STRIPE_ASF_LAYER2 |
			ICP_IPE_STRIPE_ASF_EDGE_ALIGN);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	/* Layer 2 and edge alignment (margin 14) take 14 stripes at 4032 wide. */
	bytes = frame->buffers.stripes.vaddr;
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(bytes + 16), 14);
	settings = frame->buffers.iq.vaddr;
	bytes = frame->buffers.iq.vaddr;
	for (i = 0; i < ICP_IPE_ASF_PARAMS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2212 + 4 * i),
				iq->asf.params[i]);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(settings->asf[ICP_IPE_ASF_SP]), 8);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(settings->color_correct_enable), 0);
	/* The stripes and the settings are checked against the same stage. */
	iq->asf.params[ICP_IPE_ASF_CONTRAST_EN] = 1;
	KUNIT_EXPECT_NE(test, ipe_test_ccm_validate(frame, iq), 0);
	iq->asf.params[ICP_IPE_ASF_CONTRAST_EN] = 0;
	iq->asf.params[ICP_IPE_ASF_SP] = 9;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);
	iq->asf.params[ICP_IPE_ASF_SP] = 8;
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	/* Without the stage the stripes are the base ones again. */
	memset(&frame->buffers.iq_program, 0, sizeof(frame->buffers.iq_program));
	KUNIT_ASSERT_EQ(test, ipe_test_build(frame), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16((u8 *)frame->buffers.stripes.vaddr + 16), 13);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)frame->buffers.iq.vaddr + 2212), 0);
}

/* The ASF registers, DMI commands and table words as the hardware reads them. */
static void ipe_asf_programs(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = ipe_test_asf(test);
	struct icp_ipe_iq *all = ipe_test_stages(test);
	const struct icp_ipe_program_array *array;
	const size_t lut = offsetof(struct icp_ipe_iq_program, asf_lut);
	const struct {
		u32 header, offset;
		unsigned int first, count;
	} runs[] = {
		{ 0x0300001b, 0x6a68, 0, 27 }, { 0x03000004, 0x6ad8, 27, 4 },
		{ 0x03000018, 0x6aec, 31, 24 }, { 0x0300000a, 0x6b50, 55, 10 },
	};
	const u8 *bytes, *words;
	unsigned int i, j, n;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_NOT_NULL(test, all);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	bytes = frame->buffers.iq_program.vaddr;
	words = bytes + IPE_TEST_POST;
	for (n = 0, i = 0; i < ARRAY_SIZE(runs); i++) {
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * n++), runs[i].header);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * n++), runs[i].offset);
		for (j = 0; j < runs[i].count; j++)
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * n++),
					iq->asf.reg[runs[i].first + j]);
	}
	KUNIT_EXPECT_EQ(test, n, 73);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(words + 4 * n, 0, 4), NULL);

	/* Table words: four rows per word in tables 1 and 4, then one, two. */
	words = bytes + lut;
	for (i = 0; i < 256; i++) {
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * i),
				iq->asf.lut[0][i] | iq->asf.lut[1][i] << 8 |
				iq->asf.lut[2][i] << 16 | (u32)iq->asf.lut[3][i] << 24);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 1024 + 4 * i), iq->asf.lut[4][i]);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 2048 + 4 * i), iq->asf.lut[5][i]);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 3072 + 4 * i),
				iq->asf.lut[6][i] | iq->asf.lut[7][i] << 8 |
				iq->asf.lut[8][i] << 16 | (u32)iq->asf.lut[9][i] << 24);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4096 + 4 * i), iq->asf.lut[10][i]);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 5120 + 4 * i), iq->asf.lut[11][i]);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 6144 + 4 * i),
				iq->asf.lut[12][i] | iq->asf.lut[13][i] << 8);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 7168 + 4 * i),
				iq->asf.lut[14][i] | iq->asf.lut[15][i] << 8);
	}
	for (i = 0; i < ICP_IPE_ASF_SKIN_ENTRIES; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 8192 + 4 * i),
				iq->asf.lut[16][i] | iq->asf.lut[17][i] << 8);

	words = bytes + offsetof(struct icp_ipe_iq_program, asf_dmi);
	for (i = 0; i < ICP_IPE_ASF_DMI_TABLES; i++) {
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 12 * i),
				i == 8 ? 0x01000043 : 0x010003ff);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 12 * i + 4),
				0x16000000 + lut + 1024 * i);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 12 * i + 8),
				0x6a08 | (i + 1) << 24);
	}
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + offsetof(struct icp_ipe_iq_program,
								  glut_dmi)), 0);

	array = &((struct icp_ipe_frame_package *)frame->buffers.package.vaddr)->array[9];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 2);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length), 0x0012300016000048ULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 20);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[1].base_length), 0x0006b000160002dcULL);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[1].type), 14);
	KUNIT_EXPECT_EQ(test, array->program[1].uid, 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32((u8 *)frame->buffers.package.vaddr +
				offsetof(struct icp_ipe_frame_package, array[8].count)), 1);

	/* A changed table word no longer matches. */
	put_unaligned_le32(1, frame->buffers.iq_program.vaddr + lut + 8192 + 64);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);

	/* With the other stages the post-LTM order is registers, gamma, ASF. */
	all->asf_enable = true;
	all->asf = iq->asf;
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, all), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, all), 0);
	array = &((struct icp_ipe_frame_package *)frame->buffers.package.vaddr)->array[9];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 3);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 20);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[1].type), 12);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[2].type), 14);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length), 0x0017700016000048ULL);
}


/* Register values that use only the hardware fields of every ANR word. */
static struct icp_ipe_iq *ipe_test_anr(struct kunit *test)
{
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int i;

	if (!iq)
		return NULL;
	iq->anr_enable = true;
	iq->anr.params[0] = 1;
	/* Words 1-4 are the module bypasses: zero, the still configuration. */
	for (i = 5; i < 11; i++)
		iq->anr.params[i] = 0x111 * i;
	iq->anr.params[11] = 5;
	iq->anr.params[12] = 1;
	iq->anr.params[13] = 0xdddddddd;
	for (i = 0; i < ICP_IPE_ANR_REGS; i++)
		iq->anr.reg[i] = icp_ipe_anr_reg_mask[i] & 0x55555555;
	return iq;
}

/* Words of the original for the default tuning of the rear camera at gain 1. */
static void ipe_cac_original_words(struct kunit *test)
{
	static const u32 expected[] = { 0x03000002, 0x5268, 0x01e0000a, 0x0005000a };
	static const struct qcom_icp_ipe_cac bad[] = {
		{ .y_spot = 64 }, { .y_saturation = 1024 }, { .c_spot = 1024 }, { .c_saturation = 512 },
	};
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	struct icp_ipe_program_array *array;
	const u8 *bytes;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	iq->cac_enable = true;
	iq->cac = (struct qcom_icp_ipe_cac) { 10, 480, 10, 5 };
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	bytes = frame->buffers.iq_program.vaddr;
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 4 * i), expected[i]);
	bytes = frame->buffers.iq.vaddr;
	for (i = 0; i < 5; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2072 + 4 * i), i < 3);
	array = &((struct icp_ipe_frame_package *)frame->buffers.package.vaddr)->array[8];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 20);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length), 0x0000f00016000000ULL);

	/* The colour transform follows in the same program. */
	iq->cst_enable = true;
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	bytes = frame->buffers.iq_program.vaddr;
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 4), 0x5268);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 20), 0x5a68);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length), 0x0004700016000000ULL);

	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		iq->cac = bad[i];
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	}
}

static void ipe_anr_ranges(struct kunit *test)
{
	static const struct {
		u8 word;
		s32 min, max;
	} geometry[] = {
		{ 5, -0x800000, 0x800000 - 1 }, { 6, -0x10000, 0x10000 - 1 },
		{ 7, -0x800000, 0x800000 - 1 }, { 8, -0x800000, 0x800000 - 1 },
		{ 9, -0x10000, 0x10000 - 1 }, { 10, -0x10000, 0x10000 - 1 },
		{ 11, 0, 7 }, { 12, 0, 1 },
	};
	struct icp_ipe_iq *iq = ipe_test_anr(test);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	/* Every register word rejects the first bit outside its fields. */
	for (i = 0; i < ICP_IPE_ANR_REGS; i++) {
		u32 saved = iq->anr.reg[i];
		u32 outside = ~icp_ipe_anr_reg_mask[i];

		if (outside) {
			iq->anr.reg[i] |= outside & -outside;
			KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		}
		iq->anr.reg[i] = icp_ipe_anr_reg_mask[i];
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		iq->anr.reg[i] = saved;
	}
	/* The lens noise reduction geometry goes into the stripe arithmetic. */
	for (i = 0; i < ARRAY_SIZE(geometry); i++) {
		u32 *word = &iq->anr.params[geometry[i].word];
		u32 saved = *word;

		*word = geometry[i].min;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		*word = geometry[i].max;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		*word = geometry[i].min - 1;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		*word = geometry[i].max + 1;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		*word = S32_MAX;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		*word = saved;
	}
	/* Preview bypasses RNF and filter 2 together, with narrower stripes. */
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(iq), ICP_IPE_STRIPE_ANR);
	iq->anr.params[1] = 1;
	iq->anr.params[2] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	/* The passes of the video mode have them one by one, still as flags. */
	iq->video = true;
	iq->anr_dc[1].params[0] = 1;
	iq->anr_dc[1].params[3] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->anr_dc[1].params[3] = 2;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->anr_dc[1].params[3] = 1;
	iq->anr_dc[1].params[4] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	memset(&iq->anr_dc[1], 0, sizeof(iq->anr_dc[1]));
	iq->video = false;
	iq->anr.params[3] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(iq),
			ICP_IPE_STRIPE_ANR | ICP_IPE_STRIPE_ANR_BYPASS);
	iq->anr.params[4] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->anr.params[4] = 0;
	iq->anr.params[0] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	/* A disabled stage is not looked at. */
	iq->anr_enable = false;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	KUNIT_EXPECT_FALSE(test, icp_ipe_iq_active(iq));
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(iq), 0);
}

/* The ANR registers, the full pass array and the firmware words as the hardware reads them. */
static void ipe_anr_programs(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = ipe_test_anr(test);
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_program_array *array;
	const struct {
		u32 header, offset;
		unsigned int count;
	} runs[] = {
		{ 0x03000001, 0x1c70, 1 }, { 0x03000020, 0x1c80, 32 }, { 0x03000001, 0x1d00, 1 },
		{ 0x0300000c, 0x1d40, 12 }, { 0x03000016, 0x1d70, 22 }, { 0x0300000e, 0x1dd0, 14 },
		{ 0x0300002d, 0x1e28, 45 }, { 0x0300007d, 0x1edc, 125 }, { 0x0300004b, 0x20f0, 75 },
	};
	const u8 *bytes, *words;
	unsigned int i, j, n, r = 0;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	bytes = frame->buffers.iq_program.vaddr;
	words = bytes + offsetof(struct icp_ipe_iq_program, anr);
	for (n = 0, i = 0; i < ARRAY_SIZE(runs); i++) {
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * n++), runs[i].header);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * n++), runs[i].offset);
		for (j = 0; j < runs[i].count; j++)
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4 * n++), iq->anr.reg[r++]);
	}
	KUNIT_EXPECT_EQ(test, n, ICP_IPE_ANR_PROGRAM_WORDS);
	KUNIT_EXPECT_EQ(test, r, ICP_IPE_ANR_REGS);

	package = frame->buffers.package.vaddr;
	array = &package->array[ICP_IPE_ARRAY_ANR_FULL];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 18);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].uid), 0);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length),
			(0x16000000ULL + offsetof(struct icp_ipe_iq_program, anr)) |
			((u64)(4 * ICP_IPE_ANR_PROGRAM_WORDS - 1) << 44));
	for (i = ICP_IPE_ARRAY_ANR_DC4; i < ICP_IPE_NUM_PROGRAM_ARRAYS; i++) {
		array = &package->array[i];
		KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 255);
	}
	/* The firmware module configuration of pass 0; the other three passes stay zero. */
	bytes = frame->buffers.iq.vaddr;
	for (i = 0; i < ICP_IPE_ANR_PARAMS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 384 + 4 * i), iq->anr.params[i]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 440, 0, 3 * 56), NULL);
	/* A changed program word no longer matches. */
	put_unaligned_le32(1, frame->buffers.iq_program.vaddr +
			   offsetof(struct icp_ipe_iq_program, anr) + 4 * 40);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);
}

static const struct {
	unsigned int words;
	u32 mask;
} ipe_ltm_tables[ICP_IPE_LTM_TABLES] = {
	{ 12, 0xffff },
	{ 64, 0xffffff }, { 64, 0xffffff }, { 64, 0xffffff }, { 64, 0xffffff },
	{ 64, 0xffffff }, { 16, 0xffffff }, { 16, 0xffffff },
	{ 64, 0xfffffff }, { 64, 0xfffffff }, { 64, 0xfffffff }, { 64, 0xfffffff },
	{ 64, 0xfffffff },
};

static struct icp_ipe_iq *ipe_test_ltm(struct kunit *test)
{
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int t, i, n = 0;

	if (!iq)
		return NULL;
	iq->ltm_enable = true;
	iq->ltm.params[0] = 1;
	for (i = 1; i < ICP_IPE_LTM_PARAMS; i++)
		iq->ltm.params[i] = 1;
	for (t = 0; t < ICP_IPE_LTM_TABLES; t++)
		for (i = 0; i < ipe_ltm_tables[t].words; i++, n++)
			iq->ltm.lut[n] = (0x9e3779b9u * (n + 1)) & ipe_ltm_tables[t].mask;
	return iq;
}

/* Every table word and parameter rejects the first bit outside its hardware field. */
static void ipe_ltm_ranges(struct kunit *test)
{
	static const u32 param_max[ICP_IPE_LTM_PARAMS] = {
		1, 1, 1, 1, 0xf, 0x3f, 0x3f, 0x3f, 0x7f, 0x3ff, 0x3ff,
		7, 7, 7, 3, 3, 3, 0x1f, 0xfff, 1, 1, 1, 1,
	};
	struct icp_ipe_iq *iq = ipe_test_ltm(test);
	unsigned int t, i, n = 0;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	for (i = 0; i < ICP_IPE_LTM_PARAMS; i++) {
		u32 saved = iq->ltm.params[i];

		iq->ltm.params[i] = param_max[i];
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		iq->ltm.params[i] = param_max[i] + 1;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		iq->ltm.params[i] = saved;
	}
	for (t = 0; t < ICP_IPE_LTM_TABLES; t++)
		for (i = 0; i < ipe_ltm_tables[t].words; i++, n++) {
			u32 saved = iq->ltm.lut[n];

			iq->ltm.lut[n] = ipe_ltm_tables[t].mask;
			KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
			iq->ltm.lut[n] = ipe_ltm_tables[t].mask + 1;
			KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
			iq->ltm.lut[n] = saved;
		}
	KUNIT_EXPECT_EQ(test, n, ICP_IPE_LTM_LUT_WORDS);
	/* Image processing stays an LTM stripe flag; the original always collects data. */
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(iq), ICP_IPE_STRIPE_LTM);
	iq->ltm.params[ICP_IPE_LTM_IP_EN] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_stripe_asf(iq), 0);
	iq->ltm.params[ICP_IPE_LTM_IP_EN] = 1;
	iq->ltm.params[ICP_IPE_LTM_DC_EN] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->ltm.params[ICP_IPE_LTM_DC_EN] = 1;
	iq->ltm.params[0] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->ltm.params[0] = 2;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->ltm_enable = false;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	KUNIT_EXPECT_FALSE(test, icp_ipe_iq_active(iq));
}

static struct icp_ipe_iq *ipe_test_tf(struct kunit *test)
{
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int i;

	if (!iq)
		return NULL;
	iq->tf_enable = true;
	iq->tf.params[0] = 1;
	iq->tf.params[38] = (u32)-123456;
	iq->tf.params[39] = (u32)-234567;
	iq->tf.params[40] = 17;
	iq->tf.params[41] = 29;
	iq->tf.params[43] = 256;
	iq->tf.refinement[27] = 1;
	for (i = 0; i < ICP_IPE_TF_REGS; i++)
		iq->tf.reg[i] = icp_ipe_tf_reg_mask[i] & 0x55555555;
	return iq;
}

static struct ipe_test_frame *ipe_test_tf_frame(struct kunit *test,
						 struct icp_ipe_iq *iq)
{
	struct ipe_test_frame *frame = ipe_test_alloc(test, 128, 96);
	unsigned int i;

	if (!frame)
		return NULL;
	frame->config.tf_enable = true;
	frame->buffers.iq_program = (struct icp_ipe_buffer) {
		kunit_kzalloc(test, sizeof(struct icp_ipe_iq_program), GFP_KERNEL), 0x16000000,
		sizeof(struct icp_ipe_iq_program),
	};
	if (!frame->buffers.iq_program.vaddr)
		return NULL;
	for (i = 0; i < 2; i++) {
		/* The first frame borrows the current input as its valid reference. */
		frame->buffers.reference_input[i] = frame->buffers.input[i];
		frame->buffers.reference_output[i].iova = 0x30000000 + i * 0x04000000;
		frame->buffers.reference_output[i].size = frame->buffers.output[i].size;
	}
	return frame;
}

static void ipe_tf_ranges(struct kunit *test)
{
	struct icp_ipe_iq *iq = ipe_test_tf(test);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	for (i = 0; i < ICP_IPE_TF_REGS; i++) {
		u32 outside = ~icp_ipe_tf_reg_mask[i];
		u32 saved = iq->tf.reg[i];

		if (outside) {
			iq->tf.reg[i] |= outside & -outside;
			KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
		}
		iq->tf.reg[i] = icp_ipe_tf_reg_mask[i];
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		iq->tf.reg[i] = saved;
	}
	iq->tf.params[4] = iq->tf.params[5] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->tf.params[5] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.params[5] = 1;
	iq->tf.params[30] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.params[30] = 0;
	iq->tf.params[33] = 2;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.params[33] = 0;
	iq->tf.refinement[27] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.refinement[27] = 1;
	iq->tf.refinement[0] = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.refinement[0] = 0;
	/* NCLib emits zero here too; only the 9-bit hardware type bounds it. */
	iq->tf.params[43] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->tf.params[43] = 0x1ff;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->tf.params[43] = 0x200;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.params[43] = 0;
	iq->tf.ica[4] = 0x3ff;
	iq->tf.ica[29] = 0xe0001fff;	/* 8191 low, -8192 high */
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->tf.ica[4] = 0x400;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.ica[4] = 0;
	iq->tf.ica[29] = 0x2000;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.ica[29] = 0xdfff0000;	/* -8193 in the high half */
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf.ica[29] = 0;
	/* The input ICA has the same ranges, checked whatever the stages. */
	iq->ica1[1] = iq->ica1[5] = 1;
	iq->ica1[29] = 0xe0001fff;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	iq->ica1[5] = 2;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf_enable = false;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf_enable = true;
	iq->ica1[5] = 1;
	iq->ica1[29] = 0x2000;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	memset(iq->ica1, 0, sizeof(iq->ica1));
	iq->tf.params[0] = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), -ERANGE);
	iq->tf_enable = false;
	KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
	KUNIT_EXPECT_FALSE(test, icp_ipe_iq_active(iq));
}

/* The thirteen DMI uploads, the pre-LTM program array and the firmware words. */
static void ipe_ltm_programs(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = ipe_test_ltm(test);
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_program_array *array;
	const u8 *bytes;
	unsigned int t, i, n = 0;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	/* 128x96 stripes keep the LTM IP off, so its register may not enable it. */
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_build(frame, iq), -EINVAL);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);
	iq->ltm.params[ICP_IPE_LTM_IP_EN] = 0;
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	bytes = frame->buffers.iq_program.vaddr;
	for (t = 0; t < ICP_IPE_LTM_TABLES; t++) {
		const u8 *dmi = bytes + offsetof(struct icp_ipe_iq_program, ltm_dmi) + 12 * t;

		KUNIT_EXPECT_EQ(test, get_unaligned_le32(dmi),
				0x01000000 | (4 * ipe_ltm_tables[t].words - 1));
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(dmi + 4),
				0x16000000 + offsetof(struct icp_ipe_iq_program, ltm_lut) + 4 * n);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(dmi + 8), 0x5c08 | ((t + 1) << 24));
		for (i = 0; i < ipe_ltm_tables[t].words; i++, n++)
			KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes +
				offsetof(struct icp_ipe_iq_program, ltm_lut) + 4 * n),
					iq->ltm.lut[n]);
	}
	KUNIT_EXPECT_EQ(test, n, ICP_IPE_LTM_LUT_WORDS);

	package = frame->buffers.package.vaddr;
	array = &package->array[ICP_IPE_ARRAY_PRE_LTM];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), 11);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].uid), 0);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length),
			(0x16000000ULL + offsetof(struct icp_ipe_iq_program, ltm_dmi)) |
			((u64)(4 * 3 * ICP_IPE_LTM_TABLES - 1) << 44));
	bytes = frame->buffers.iq.vaddr;
	for (i = 0; i < ICP_IPE_LTM_PARAMS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2096 + 4 * i), iq->ltm.params[i]);
	/* A changed table word no longer matches. */
	put_unaligned_le32(1, frame->buffers.iq_program.vaddr +
			   offsetof(struct icp_ipe_iq_program, ltm_lut) + 4 * 100);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), -EINVAL);
}

#ifdef LTM_DEVICE_FLAT_PRIV
/* Exact qualified hardware payload: active DMI, module-off recovery, then active again. */
static void ipe_ltm_flat_device_vector(struct kunit *test)
{
	struct icp_ipe_iq *iq = ipe_test_ltm(test);
	unsigned int frame_index;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_EQ(test, ARRAY_SIZE(ltm_device_flat_params), ICP_IPE_LTM_PARAMS);
	KUNIT_ASSERT_EQ(test, ARRAY_SIZE(ltm_device_flat_lut), ICP_IPE_LTM_LUT_WORDS);
	memcpy(iq->ltm.params, ltm_device_flat_params, sizeof(iq->ltm.params));
	memcpy(iq->ltm.lut, ltm_device_flat_lut, sizeof(iq->ltm.lut));

	for (frame_index = 0; frame_index < 7; frame_index++) {
		const bool active = frame_index < 3 || frame_index == 6;
		struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
		const struct icp_ipe_frame_package *package;
		const struct icp_ipe_program_array *array;

		KUNIT_ASSERT_NOT_NULL(test, frame);
		iq->ltm.params[ICP_IPE_LTM_EN] = active;
		KUNIT_EXPECT_EQ(test, icp_ipe_iq_validate(iq), 0);
		KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
		KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
		package = frame->buffers.package.vaddr;
		array = &package->array[ICP_IPE_ARRAY_PRE_LTM];
		KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type),
				active ? ICP_IPE_PROGRAM_LTM_LUT : ICP_IPE_PROGRAM_SKIP);
		if (active) {
			KUNIT_EXPECT_EQ(test, memcmp(frame->buffers.iq_program.vaddr +
				offsetof(struct icp_ipe_iq_program, ltm_lut),
				ltm_device_flat_lut, sizeof(ltm_device_flat_lut)), 0);
		} else {
			const u8 *dmi = frame->buffers.iq_program.vaddr +
				offsetof(struct icp_ipe_iq_program, ltm_dmi);

			/* Disabled frames leave no DMI commands or LUT payload behind. */
			KUNIT_EXPECT_PTR_EQ(test, memchr_inv(dmi, 0,
				sizeof_field(struct icp_ipe_iq_program, ltm_dmi) +
				sizeof_field(struct icp_ipe_iq_program, padding_ltm) +
				sizeof_field(struct icp_ipe_iq_program, ltm_lut)), NULL);
		}
	}
}

#endif

static void ipe_ltm_ccm_skip_program(struct kunit *test)
{
	struct ipe_test_frame *frame = ipe_test_ccm_alloc(test);
	struct icp_ipe_iq *iq = ipe_test_ltm(test);
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_program_array *array;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, frame);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	iq->ltm.params[ICP_IPE_LTM_EN] = 0;
	iq->ltm.params[ICP_IPE_LTM_IP_EN] = 0;	/* no LTM IP at 128x96 */
	iq->ccm_enable = true;
	for (i = 0; i < 3; i++)
		iq->ccm.coefficient[i][i] = 512;
	KUNIT_ASSERT_EQ(test, ipe_test_ccm_build(frame, iq), 0);
	KUNIT_EXPECT_EQ(test, ipe_test_ccm_validate(frame, iq), 0);
	package = frame->buffers.package.vaddr;
	array = &package->array[ICP_IPE_ARRAY_PRE_LTM];
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), ICP_IPE_PROGRAM_SKIP);
	/* CC and the disabled LTM have independent enable and array semantics. */
	for (i = 0; i < 3; i++)
		KUNIT_EXPECT_EQ(test, iq->ccm.coefficient[i][i], 512);
}

static void ipe_tf_frame_and_program(struct kunit *test)
{
	struct icp_ipe_iq *iq = ipe_test_tf(test);
	struct ipe_test_frame *frame = ipe_test_tf_frame(test, iq);
	struct icp_ipe_stripe_params stripe;
	const struct icp_ipe_frame_package *package;
	const struct icp_ipe_program_array *array;
	const u8 *bytes, *words;
	u64 base;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_NOT_NULL(test, frame);
	for (i = 0; i < ICP_IPE_ICA_WORDS; i++) {
		iq->tf.ica[i] = i < 6 ? i & 1 : 0x00010000 * i + i;
		iq->ica1[i] = i < 6 ? !(i & 1) : 0x00020000 * i + i;
	}
	icp_ipe_iq_stripe_params(iq, &stripe);
	KUNIT_EXPECT_EQ(test, stripe.flags, ICP_IPE_STRIPE_TF);
	KUNIT_EXPECT_EQ(test, stripe.lnr_start[0], -123456);
	KUNIT_EXPECT_EQ(test, stripe.lnr_scale[0], 17);
	KUNIT_ASSERT_EQ(test, icp_ipe_frame_build(&frame->config, &frame->requirements,
						 &frame->buffers, iq, 0x12345678, 0), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&frame->config, &frame->requirements,
						    &frame->buffers, iq), 0);
	bytes = frame->buffers.iq.vaddr;
	for (i = 0; i < ICP_IPE_TF_PARAMS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 608 + 4 * i), iq->tf.params[i]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 608 + 344, 0, 3 * 344), NULL);
	for (i = 0; i < ICP_IPE_TF_REFINEMENT; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 2472 + 4 * i), iq->tf.refinement[i]);
	/* The second 192-byte ICA record (ICA2) gets the ICA1 zoom window and the reference settings. */
	KUNIT_EXPECT_EQ(test, memcmp(bytes + 192, bytes, 24), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 192), frame->config.width);
	for (i = 0; i < ICP_IPE_ICA_WORDS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 192 + 48 + 4 * i), iq->tf.ica[i]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 192 + 168, 0, 24), NULL);
	/* The first record (ICA1) keeps its zoom window and takes the input settings. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 16), frame->config.width);
	for (i = 0; i < ICP_IPE_ICA_WORDS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(bytes + 48 + 4 * i), iq->ica1[i]);
	KUNIT_EXPECT_PTR_EQ(test, memchr_inv(bytes + 168, 0, 24), NULL);
	words = frame->buffers.iq_program.vaddr + offsetof(struct icp_ipe_iq_program, tf);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(words), 0x0300005e);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 4), ICP_IPE_TF_REG_BASE);
	for (i = 0; i < ICP_IPE_TF_REGS; i++)
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(words + 8 + 4 * i), iq->tf.reg[i]);
	package = frame->buffers.package.vaddr;
	array = &package->array[ICP_IPE_ARRAY_TF_FULL];
	base = 0x16000000ULL + offsetof(struct icp_ipe_iq_program, tf);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->count), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), ICP_IPE_PROGRAM_TF);
	KUNIT_EXPECT_EQ(test, le64_to_cpu(array->program[0].base_length),
			base | ((u64)(4 * ICP_IPE_TF_PROGRAM_WORDS - 1) << 44));
	for (i = ICP_IPE_ARRAY_TF_DC4; i <= ICP_IPE_ARRAY_TF_DC64; i++) {
		array = &package->array[i];
		KUNIT_EXPECT_EQ(test, le32_to_cpu(array->program[0].type), ICP_IPE_PROGRAM_SKIP);
	}
	for (i = 0; i < 2; i++) {
		const struct icp_ipe_image_address *image = &package->frame.data.frame_set[0].image[0];

		KUNIT_EXPECT_EQ(test, le32_to_cpu(image[ICP_IPE_INPUT_FULL_REF].plane[i]),
				frame->buffers.reference_input[i].iova);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(image[ICP_IPE_OUTPUT_FULL_REF].plane[i]),
				frame->buffers.reference_output[i].iova);
	}
	memset(&frame->buffers.reference_output[0], 0, sizeof(frame->buffers.reference_output[0]));
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&frame->config, &frame->requirements,
						    &frame->buffers, iq), -ENOSPC);
}

static void ipe_tf_history_sequence(struct kunit *test)
{
	struct icp_ipe_tf_history history;
	unsigned int read, write, i;

	memset(&history, 0xa5, sizeof(history));
	icp_ipe_tf_history_reset(&history);
	KUNIT_EXPECT_EQ(test, history.write, 0);
	KUNIT_EXPECT_FALSE(test, history.valid);
	for (i = 0; i < 4; i++) {
		icp_ipe_tf_history_plan(&history, &read, &write);
		KUNIT_EXPECT_EQ(test, write, i & 1);
		KUNIT_EXPECT_EQ(test, read, i ? 1 - (i & 1) : ICP_IPE_TF_REFERENCE_CURRENT);
		icp_ipe_tf_history_plan(&history, &read, &write);
		KUNIT_EXPECT_EQ(test, write, i & 1);
		KUNIT_EXPECT_EQ(test, read, i ? 1 - (i & 1) : ICP_IPE_TF_REFERENCE_CURRENT);
		icp_ipe_tf_history_complete(&history);
	}
	icp_ipe_tf_history_reset(&history);
	icp_ipe_tf_history_plan(&history, &read, &write);
	KUNIT_EXPECT_EQ(test, read, ICP_IPE_TF_REFERENCE_CURRENT);
	KUNIT_EXPECT_EQ(test, write, 0);
}

static struct kunit_case icp_ipe_cases[] = {
	KUNIT_CASE(ipe_ltm_ranges),
	KUNIT_CASE(ipe_ltm_programs),
	KUNIT_CASE(ipe_ltm_ccm_skip_program),
#ifdef LTM_DEVICE_FLAT_PRIV
	KUNIT_CASE(ipe_ltm_flat_device_vector),
#endif
	KUNIT_CASE(ipe_tf_history_sequence),
	KUNIT_CASE(ipe_tf_ranges),
	KUNIT_CASE(ipe_tf_frame_and_program),
	KUNIT_CASE(ipe_cac_original_words),
	KUNIT_CASE(ipe_anr_ranges),
	KUNIT_CASE(ipe_anr_programs),
	KUNIT_CASE(ipe_asf_ranges),
	KUNIT_CASE(ipe_asf_settings_and_stripes),
	KUNIT_CASE(ipe_asf_programs),
	KUNIT_CASE(ipe_iq_stage_words),
	KUNIT_CASE(ipe_iq_stage_ranges),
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
	KUNIT_CASE(ipe_tf_names_and_off),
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
