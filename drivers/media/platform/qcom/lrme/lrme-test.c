// SPDX-License-Identifier: GPL-2.0-only
/* KUnit for the LRME program builder against captured stock programs. */

#include <kunit/test.h>
#include <linux/module.h>

#include <linux/qcom-lrme.h>

#include "lrme-prog.h"

/* Stock preview, session s3a5, request 2: register writes in execution order. */
static const struct lrme_reg lrme_stock[] = {
	{ 0x25c, 0x008805a0 },
	{ 0x258, 0xdff80000 },
	{ 0x260, 0x00000600 },
	{ 0x250, 0x00000001 },
	{ 0x264, 0x00000000 },
	{ 0x2fc, 0x008805a0 },
	{ 0x2f8, 0xdffc0000 },
	{ 0x300, 0x00000600 },
	{ 0x2f0, 0x00000001 },
	{ 0x304, 0x00000000 },
	{ 0x808, 0x00000001 },
	{ 0x814, 0xdfef6000 },
	{ 0x81c, 0x000017e8 },
	{ 0x820, 0x00000001 },
	{ 0x824, 0x00000005 },
	{ 0x828, 0x000017e8 },
	{ 0x708, 0x00000000 },
	{ 0x510, 0x00000002 },
	{ 0x060, 0x00002401 },
	{ 0x0a8, 0x00000000 },
	{ 0x068, 0x00008c8c },
	{ 0x06c, 0x00000000 },
	{ 0x070, 0x000004b0 },
	{ 0x074, 0x00000060 },
	{ 0x078, 0x00000005 },
	{ 0x07c, 0x00000180 },
	{ 0x080, 0x00000000 },
	{ 0x084, 0x00000080 },
	{ 0x088, 0x00000080 },
	{ 0x08c, 0x00000080 },
	{ 0x090, 0x00000080 },
	{ 0x094, 0x00000080 },
	{ 0x098, 0x00000080 },
	{ 0x09c, 0x00000080 },
	{ 0x0a0, 0x00000000 },
	{ 0x0a4, 0x00000000 },
	{ 0x0ac, 0x00001680 },
	{ 0x0b0, 0x00001680 },
	{ 0x0b4, 0x00000000 },
	{ 0x0b8, 0x0000010e },
	{ 0x0bc, 0x0000010e },
};

/*
 * What differs in the 2400x1352 video: the CLC registers as captured, the fetch
 * and write engine from the captured buffer descriptions (600 bytes x 44 rows,
 * stride 768; 858 bytes) as downstream programs them.
 */
static const struct lrme_reg lrme_stock_video[] = {
	{ 0x25c, 0x002c0258 },
	{ 0x260, 0x00000300 },
	{ 0x2fc, 0x002c0258 },
	{ 0x300, 0x00000300 },
	{ 0x81c, 0x0000035a },
	{ 0x828, 0x0000035a },
	{ 0x0ac, 0x00000960 },
	{ 0x0b0, 0x00000960 },
	{ 0x0b8, 0x00000056 },
	{ 0x0bc, 0x00000056 },
};

static void lrme_prog_test_stock(struct kunit *test)
{
	const struct lrme_size size = { 360, 270 };
	struct lrme_reg prog[LRME_PROG_LEN];
	unsigned int i;

	KUNIT_ASSERT_EQ(test, ARRAY_SIZE(lrme_stock), LRME_PROG_LEN);
	lrme_prog_build(prog, &size, 0xdff80000, 0xdffc0000, 0xdfef6000);
	for (i = 0; i < LRME_PROG_LEN; i++) {
		KUNIT_EXPECT_EQ_MSG(test, prog[i].off, lrme_stock[i].off,
				    "write %u", i);
		KUNIT_EXPECT_EQ_MSG(test, prog[i].val, lrme_stock[i].val,
				    "write %u, offset %#x", i, lrme_stock[i].off);
	}
	KUNIT_EXPECT_MEMEQ(test, prog, lrme_stock, sizeof(lrme_stock));
}

static void lrme_prog_test_video(struct kunit *test)
{
	const struct lrme_size size = { 150, 86 };
	struct lrme_reg prog[LRME_PROG_LEN];
	unsigned int i, j, changed = 0;

	lrme_prog_build(prog, &size, 0xdff80000, 0xdffc0000, 0xdfef6000);
	for (i = 0; i < LRME_PROG_LEN; i++) {
		u32 val = lrme_stock[i].val;

		for (j = 0; j < ARRAY_SIZE(lrme_stock_video); j++) {
			if (lrme_stock_video[j].off == lrme_stock[i].off) {
				val = lrme_stock_video[j].val;
				changed++;
			}
		}
		KUNIT_EXPECT_EQ(test, prog[i].off, lrme_stock[i].off);
		KUNIT_EXPECT_EQ_MSG(test, prog[i].val, val, "offset %#x",
				    lrme_stock[i].off);
	}
	KUNIT_EXPECT_EQ(test, changed, ARRAY_SIZE(lrme_stock_video));
}

static void lrme_prog_test_layout(struct kunit *test)
{
	static const struct {
		struct lrme_size size;
		u32 stride, rows, cols, lines;
	} cases[] = {
		{ { 360, 270 }, 1536, 136, 30, 34 },	/* stock */
		{ { 150, 86 }, 768, 44, 13, 11 },	/* stock */
		{ { 126, 72 }, 576, 36, 11, 9 },
		{ { 252, 142 }, 1152, 72, 21, 18 },
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, sizeof(struct qcom_lrme_vector), 6);
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		const struct lrme_size *size = &cases[i].size;

		KUNIT_EXPECT_EQ(test, lrme_in_stride(size), cases[i].stride);
		KUNIT_EXPECT_EQ(test, lrme_in_rows(size), cases[i].rows);
		KUNIT_EXPECT_EQ(test, lrme_mv_cols(size), cases[i].cols);
		KUNIT_EXPECT_EQ(test, lrme_mv_rows(size), cases[i].lines);
	}
}

static struct kunit_case lrme_prog_test_cases[] = {
	KUNIT_CASE(lrme_prog_test_stock),
	KUNIT_CASE(lrme_prog_test_video),
	KUNIT_CASE(lrme_prog_test_layout),
	{}
};

static struct kunit_suite lrme_prog_test_suite = {
	.name = "qcom-lrme",
	.test_cases = lrme_prog_test_cases,
};
kunit_test_suite(lrme_prog_test_suite);
