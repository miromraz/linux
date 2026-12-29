// SPDX-License-Identifier: GPL-2.0-only
/* KUnit for the LRME program builder against a captured stock program. */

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

static void lrme_prog_test_stock(struct kunit *test)
{
	struct lrme_reg prog[LRME_PROG_LEN];
	unsigned int i;

	KUNIT_ASSERT_EQ(test, ARRAY_SIZE(lrme_stock), LRME_PROG_LEN);
	lrme_prog_build(prog, 360, 270, 0xdff80000, 0xdffc0000, 0xdfef6000);
	for (i = 0; i < LRME_PROG_LEN; i++) {
		KUNIT_EXPECT_EQ_MSG(test, prog[i].off, lrme_stock[i].off,
				    "write %u", i);
		KUNIT_EXPECT_EQ_MSG(test, prog[i].val, lrme_stock[i].val,
				    "write %u, offset %#x", i, lrme_stock[i].off);
	}
	KUNIT_EXPECT_MEMEQ(test, prog, lrme_stock, sizeof(lrme_stock));
}

/*
 * DS16 of the 2400x1352 video frame: not captured. The CLC values are those of
 * the port of stock's LRMENode (tools/camss_lrme.py), the FE and WE values
 * follow from the PD10 planes stock's IFE and IPE packets have for other sizes.
 */
static void lrme_prog_test_ds16(struct kunit *test)
{
	static const struct lrme_reg diff[] = {
		{ 0x25c, 0x002c0258 }, { 0x260, 0x300 }, { 0x2fc, 0x002c0258 },
		{ 0x300, 0x300 }, { 0x81c, 858 }, { 0x828, 858 }, { 0x0ac, 0x960 },
		{ 0x0b0, 0x960 }, { 0x0b8, 86 }, { 0x0bc, 86 },
	};
	struct lrme_reg prog[LRME_PROG_LEN], want[LRME_PROG_LEN];
	unsigned int i, k, n = 0;

	memcpy(want, lrme_stock, sizeof(want));
	for (i = 0; i < LRME_PROG_LEN; i++)
		for (k = 0; k < ARRAY_SIZE(diff); k++)
			if (want[i].off == diff[k].off) {
				want[i].val = diff[k].val;
				n++;
			}
	KUNIT_ASSERT_EQ(test, n, ARRAY_SIZE(diff));
	lrme_prog_build(prog, 150, 86, 0xdff80000, 0xdffc0000, 0xdfef6000);
	KUNIT_EXPECT_MEMEQ(test, prog, want, sizeof(want));
}

static void lrme_prog_test_layout(struct kunit *test)
{
	/* DS4 and DS16 of 1440x1080, 1920x1440 and 2400x1352, as the IFE writes them */
	static const struct { u32 w, h, stride, size, mv; } s[] = {
		{ 360, 270, 1536, 1536 * 136, 30 * 34 * 6 },
		{ 90, 68, 384, 384 * 36, 8 * 9 * 6 },
		{ 120, 68, 576, 576 * 36, 10 * 9 * 6 },
		{ 120, 90, 576, 576 * 48, 10 * 12 * 6 },
		{ 150, 86, 768, 768 * 44, 13 * 11 * 6 },
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, sizeof(struct qcom_lrme_vector), 6);
	for (i = 0; i < ARRAY_SIZE(s); i++) {
		KUNIT_EXPECT_EQ(test, lrme_in_stride(s[i].w), s[i].stride);
		KUNIT_EXPECT_EQ(test, lrme_in_size(s[i].w, s[i].h), s[i].size);
		KUNIT_EXPECT_EQ(test, lrme_mv_size(s[i].w, s[i].h), s[i].mv);
	}
}

static struct kunit_case lrme_prog_test_cases[] = {
	KUNIT_CASE(lrme_prog_test_stock),
	KUNIT_CASE(lrme_prog_test_ds16),
	KUNIT_CASE(lrme_prog_test_layout),
	{}
};

static struct kunit_suite lrme_prog_test_suite = {
	.name = "qcom-lrme",
	.test_cases = lrme_prog_test_cases,
};
kunit_test_suite(lrme_prog_test_suite);
