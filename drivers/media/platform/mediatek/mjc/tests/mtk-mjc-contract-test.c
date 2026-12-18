// SPDX-License-Identifier: GPL-2.0-only
/* Contract tests for the MT6797 MJC bounded test-program front end. */

#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/limits.h>

#include "../mtk-mjc-program.h"

#define TEST_REG_SIZE	0x1000

static void valid_write(struct mtk_mjc_test_write *write)
{
	memset(write, 0, sizeof(*write));
	write->offset = 0xc1c;
	write->buffer = MTK_MJC_TEST_LITERAL;
	write->value = 0x12345678;
	write->mask = U32_MAX;
}

static void valid_buffer(struct mtk_mjc_test_buffer *buffer)
{
	memset(buffer, 0, sizeof(*buffer));
	buffer->data = 0x10000;
	buffer->size = 4096;
	buffer->flags = MTK_MJC_TEST_BUFFER_INPUT |
		MTK_MJC_TEST_BUFFER_OUTPUT;
}

static void valid_run(struct mtk_mjc_test_run *run)
{
	memset(run, 0, sizeof(*run));
	run->writes = 0x20000;
	run->buffers = 0x30000;
	run->abi_version = MTK_MJC_TEST_ABI_VERSION;
	run->flags = MTK_MJC_TEST_WAIT_ENGINE_IRQ;
	run->timeout_ms = 1000;
	run->write_count = 1;
	run->buffer_count = 1;
}

static void mjc_valid_contract_test(struct kunit *test)
{
	struct mtk_mjc_test_buffer buffer;
	struct mtk_mjc_test_write write;
	struct mtk_mjc_test_run run;
	struct mtk_mjc_dma_buffer dma = {
		.addr = 0x41000000,
		.size = 4096,
	};
	u32 value = 0;

	valid_run(&run);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE), 0);

	valid_write(&write);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_writes(&write, 1,
						     TEST_REG_SIZE), 0);
	valid_buffer(&buffer);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(&buffer, 1), 0);

	write.buffer = 0;
	write.value = 64;
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, &dma, 1, 1,
						    &value), 0);
	KUNIT_EXPECT_EQ(test, value, 0x41000040);
}

static void mjc_header_validation_test(struct kunit *test)
{
	struct mtk_mjc_test_run run;

	valid_run(&run);
	run.abi_version++;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE),
			-EINVAL);

	valid_run(&run);
	run.flags = BIT(31);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE),
			-EINVAL);

	valid_run(&run);
	run.reserved[2] = 1;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE),
			-EINVAL);

	valid_run(&run);
	run.timeout_ms = MTK_MJC_TEST_MIN_TIMEOUT_MS - 1;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE),
			-EINVAL);

	valid_run(&run);
	run.write_count = 0;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE),
			-EINVAL);

	valid_run(&run);
	run.buffer_count = MTK_MJC_TEST_MAX_BUFFERS + 1;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, TEST_REG_SIZE),
			-EINVAL);

	valid_run(&run);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_run(&run, 3), -EINVAL);
}

static void mjc_write_validation_test(struct kunit *test)
{
	struct mtk_mjc_test_write write;

	valid_write(&write);
	write.offset = 2;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_writes(&write, 1,
						     TEST_REG_SIZE), -EINVAL);

	valid_write(&write);
	write.mask = 0;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_writes(&write, 1,
						     TEST_REG_SIZE), -EINVAL);

	valid_write(&write);
	write.offset = TEST_REG_SIZE - 2;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_writes(&write, 1,
						     TEST_REG_SIZE), -EINVAL);

	valid_write(&write);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_writes(&write, 0,
						     TEST_REG_SIZE), -EINVAL);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_writes(&write,
				MTK_MJC_TEST_MAX_WRITES + 1,
				TEST_REG_SIZE), -EINVAL);
}

static void mjc_buffer_validation_test(struct kunit *test)
{
	struct mtk_mjc_test_buffer buffers[MTK_MJC_TEST_MAX_BUFFERS];
	unsigned int i;

	valid_buffer(&buffers[0]);
	buffers[0].data = 0;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(buffers, 1), -EINVAL);

	valid_buffer(&buffers[0]);
	buffers[0].size = 2;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(buffers, 1), -EINVAL);

	valid_buffer(&buffers[0]);
	buffers[0].size = MTK_MJC_TEST_MAX_BUFFER_SIZE + 4;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(buffers, 1), -EINVAL);

	valid_buffer(&buffers[0]);
	buffers[0].flags = BIT(31);
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(buffers, 1), -EINVAL);

	valid_buffer(&buffers[0]);
	buffers[0].flags = 0;
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(buffers, 1), -EINVAL);

	for (i = 0; i < ARRAY_SIZE(buffers); i++) {
		valid_buffer(&buffers[i]);
		buffers[i].size = MTK_MJC_TEST_MAX_BUFFER_SIZE;
	}
	KUNIT_EXPECT_EQ(test, mtk_mjc_validate_buffers(buffers,
						      ARRAY_SIZE(buffers)),
			-EINVAL);
}

static void mjc_resolve_literal_test(struct kunit *test)
{
	struct mtk_mjc_test_write write;
	u32 value = 0;

	valid_write(&write);
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, NULL, 0, 1,
						    &value), 0);
	KUNIT_EXPECT_EQ(test, value, write.value);
}

static void mjc_resolve_buffer_test(struct kunit *test)
{
	struct mtk_mjc_test_write write;
	struct mtk_mjc_dma_buffer dma = {
		.addr = 0x80000000,
		.size = 4096,
	};
	u32 value = 0;

	valid_write(&write);
	write.buffer = 1;
	write.value = 0;
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, &dma, 1, 1,
						    &value), -EINVAL);

	valid_write(&write);
	write.buffer = 0;
	write.value = 2;
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, &dma, 1, 1,
						    &value), -EINVAL);

	valid_write(&write);
	write.buffer = 0;
	write.value = dma.size - 2;
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, &dma, 1, 1,
						    &value), -EINVAL);

	valid_write(&write);
	write.buffer = 0;
	write.value = 0;
	dma.addr = (dma_addr_t)U32_MAX + 1;
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, &dma, 1, 1,
						    &value), -E2BIG);

	dma.addr = U32_MAX;
	KUNIT_EXPECT_EQ(test, mtk_mjc_resolve_writes(&write, &dma, 1, 1,
						    &value), 0);
	KUNIT_EXPECT_EQ(test, value, U32_MAX);
}

struct emit_capture {
	u32 bases[3];
	u16 offsets[3];
	u32 values[3];
	u32 masks[3];
	u32 count;
	u32 fail_at;
};

static int capture_write(void *priv, u32 pa_base, u16 offset,
			 u32 value, u32 mask)
{
	struct emit_capture *capture = priv;
	u32 i = capture->count++;

	if (capture->fail_at && i + 1 == capture->fail_at)
		return -EIO;
	if (i < ARRAY_SIZE(capture->values)) {
		capture->bases[i] = pa_base;
		capture->offsets[i] = offset;
		capture->values[i] = value;
		capture->masks[i] = mask;
	}
	return 0;
}

static void mjc_emit_sequence_test(struct kunit *test)
{
	struct mtk_mjc_test_write writes[2];
	u32 values[2] = { 0x11223344, 0xa0b0c0d0 };
	struct emit_capture capture = { };

	valid_write(&writes[0]);
	valid_write(&writes[1]);
	writes[0].offset = 0xc3c;
	writes[0].mask = 0xffff0000;
	writes[1].offset = 0xc40;
	writes[1].mask = U32_MAX;

	KUNIT_EXPECT_EQ(test, mtk_mjc_emit_writes(capture_write, &capture,
						 0x12001000, writes,
						 values, 2), 0);
	KUNIT_EXPECT_EQ(test, capture.count, 2);
	KUNIT_EXPECT_EQ(test, capture.bases[0], 0x12001000);
	KUNIT_EXPECT_EQ(test, capture.offsets[0], 0xc3c);
	KUNIT_EXPECT_EQ(test, capture.values[0], values[0]);
	KUNIT_EXPECT_EQ(test, capture.masks[0], 0xffff0000);
	KUNIT_EXPECT_EQ(test, capture.bases[1], 0x12001000);
	KUNIT_EXPECT_EQ(test, capture.offsets[1], 0xc40);
	KUNIT_EXPECT_EQ(test, capture.values[1], values[1]);
	KUNIT_EXPECT_EQ(test, capture.masks[1], U32_MAX);
}

static void mjc_emit_error_test(struct kunit *test)
{
	struct mtk_mjc_test_write write;
	struct emit_capture capture = {
		.fail_at = 1,
	};
	u32 value = 0x12345678;

	valid_write(&write);
	KUNIT_EXPECT_EQ(test, mtk_mjc_emit_writes(capture_write, &capture,
						 0x12001000, &write,
						 &value, 1), -EIO);
	KUNIT_EXPECT_EQ(test, capture.count, 1);
}

static struct kunit_case mjc_contract_tests[] = {
	KUNIT_CASE(mjc_valid_contract_test),
	KUNIT_CASE(mjc_header_validation_test),
	KUNIT_CASE(mjc_write_validation_test),
	KUNIT_CASE(mjc_buffer_validation_test),
	KUNIT_CASE(mjc_resolve_literal_test),
	KUNIT_CASE(mjc_resolve_buffer_test),
	KUNIT_CASE(mjc_emit_sequence_test),
	KUNIT_CASE(mjc_emit_error_test),
	{ }
};

static struct kunit_suite mjc_contract_suite = {
	.name = "mtk-mjc-contract",
	.test_cases = mjc_contract_tests,
};
kunit_test_suite(mjc_contract_suite);

MODULE_DESCRIPTION("MT6797 MJC program validation contract tests");
MODULE_LICENSE("GPL");
