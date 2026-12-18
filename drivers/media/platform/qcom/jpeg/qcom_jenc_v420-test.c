// SPDX-License-Identifier: GPL-2.0-only
/* Included from qcom_jenc_v420.c: exercise real setup routines over RAM MMIO. */
#include <kunit/test.h>
#ifdef CONFIG_INDIRECT_IOMEM
#include <linux/logic_iomem.h>
#endif

#define QCOM_JENC_TEST_MMIO_SIZE 0x400

struct qcom_jenc_geometry_test {
	struct device dev;
	struct qcom_jenc_dev jenc;
	struct jenc_context ctx;
	u32 *regs;
};

static u32 qcom_jenc_test_regs[QCOM_JENC_TEST_MMIO_SIZE / sizeof(u32)];

#ifdef CONFIG_INDIRECT_IOMEM
static unsigned long qcom_jenc_test_read(void *priv, unsigned int offset, int size)
{
	u32 *regs = priv;

	return size == sizeof(u32) ? regs[offset / sizeof(u32)] : 0;
}

static void qcom_jenc_test_write(void *priv, unsigned int offset, int size, unsigned long val)
{
	u32 *regs = priv;

	if (size == sizeof(u32))
		regs[offset / sizeof(u32)] = val;
}

static const struct logic_iomem_ops qcom_jenc_test_io_ops = {
	.read = qcom_jenc_test_read,
	.write = qcom_jenc_test_write,
};

static long qcom_jenc_test_map(unsigned long offset, size_t size,
			       const struct logic_iomem_ops **ops, void **priv)
{
	*ops = &qcom_jenc_test_io_ops;
	*priv = qcom_jenc_test_regs;
	return offset;
}

static const struct logic_iomem_region_ops qcom_jenc_test_region_ops = {
	.map = qcom_jenc_test_map,
};

static struct resource qcom_jenc_test_resource =
	DEFINE_RES_MEM(0xac4e000, QCOM_JENC_TEST_MMIO_SIZE);

static void qcom_jenc_test_iounmap(void *base)
{
	iounmap(base);
}
#endif

static u32 qcom_jenc_test_bsize(u32 width, u32 height)
{
	return ((height - 1) << 16) | (width - 1);
}

static void qcom_jenc_test_geometry_init(struct kunit *test, struct qcom_jenc_geometry_test *t)
{
	struct qcom_jenc_queue *q = &t->ctx.bufq[JENC_SRC_QUEUE];

	t->dev.init_name = "qcom-jenc-kunit";
	t->jenc.dev = &t->dev;
	t->regs = qcom_jenc_test_regs;
	memset(t->regs, 0, QCOM_JENC_TEST_MMIO_SIZE);
	t->jenc.jpeg_base = (void __iomem *)t->regs;
#ifdef CONFIG_INDIRECT_IOMEM
	{
		static bool registered;
		int rc;

		if (!registered) {
			rc = logic_iomem_add_region(&qcom_jenc_test_resource,
						    &qcom_jenc_test_region_ops);
			KUNIT_ASSERT_EQ(test, rc, 0);
			registered = true;
		}
		t->jenc.jpeg_base = ioremap(qcom_jenc_test_resource.start,
					    QCOM_JENC_TEST_MMIO_SIZE);
		KUNIT_ASSERT_NOT_NULL(test, t->jenc.jpeg_base);
		rc = kunit_add_action_or_reset(test, qcom_jenc_test_iounmap,
					       t->jenc.jpeg_base);
		KUNIT_ASSERT_EQ(test, rc, 0);
	}
#endif
	t->ctx.dev = &t->dev;
	t->ctx.jenc = &t->jenc;
	q->vf.pixelformat = V4L2_PIX_FMT_NV12M;
	q->vf.num_planes = 2;
	q->vf.plane_fmt[0].bytesperline = q->vf.width;
	q->vf.plane_fmt[1].bytesperline = q->vf.width;
}

static void qcom_jenc_h2v2_fetch_and_encode_geometry(struct kunit *test)
{
	static const u32 dimensions[][2] = {
		{ 1920, 1080 },
		{ 2016, 1512 },
		{ 2016, 1504 },
		{ 2016, 1536 },
	};
	struct qcom_jenc_geometry_test *t;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);

	for (i = 0; i < ARRAY_SIZE(dimensions); i++) {
		u32 width = dimensions[i][0];
		u32 height = dimensions[i][1];
		struct qcom_jenc_queue *q;

		memset(t, 0, sizeof(*t));
		q = &t->ctx.bufq[JENC_SRC_QUEUE];
		q->vf.width = width;
		q->vf.height = height;
		qcom_jenc_test_geometry_init(test, t);
		KUNIT_ASSERT_EQ(test, jpeg_setup_fe(&t->ctx, q), 0);
		KUNIT_ASSERT_EQ(test, jpeg_setup_encode(&t->ctx), 0);

		KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_BSIZE_0 / sizeof(u32)],
				qcom_jenc_test_bsize(width, height));
		KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_BSIZE_1 / sizeof(u32)],
				qcom_jenc_test_bsize(width / 2, height / 2));
		KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_BSIZE_2 / sizeof(u32)], 0);
		KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_VBPAD_CFG / sizeof(u32)],
				DIV_ROUND_UP(height, JPEG_MCU_BLOCK_16));
		KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_ENC_IMG_SIZE / sizeof(u32)],
				((DIV_ROUND_UP(height, JPEG_MCU_BLOCK_16) - 1) << 16) |
				(width / JPEG_MCU_BLOCK_16 - 1));
	}
}

static void qcom_jenc_grey_fetch_geometry_unchanged(struct kunit *test)
{
	struct qcom_jenc_geometry_test *t;
	struct qcom_jenc_queue *q;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	q = &t->ctx.bufq[JENC_SRC_QUEUE];
	q->vf.pixelformat = V4L2_PIX_FMT_GREY;
	q->vf.num_planes = 1;
	q->vf.width = 2016;
	q->vf.height = 1512;
	qcom_jenc_test_geometry_init(test, t);
	q->vf.pixelformat = V4L2_PIX_FMT_GREY;
	q->vf.num_planes = 1;

	KUNIT_ASSERT_EQ(test, jpeg_setup_fe(&t->ctx, q), 0);
	KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_BSIZE_0 / sizeof(u32)],
			qcom_jenc_test_bsize(q->vf.width, q->vf.height));
	KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_BSIZE_1 / sizeof(u32)], 0);
	KUNIT_EXPECT_EQ(test, t->regs[JPEG_V420_REG_FE_VBPAD_CFG / sizeof(u32)],
			DIV_ROUND_UP(q->vf.height, JPEG_MCU_BLOCK_8));
}

static struct kunit_case qcom_jenc_v420_cases[] = {
	KUNIT_CASE(qcom_jenc_h2v2_fetch_and_encode_geometry),
	KUNIT_CASE(qcom_jenc_grey_fetch_geometry_unchanged),
	{}
};

static struct kunit_suite qcom_jenc_v420_suite = {
	.name = "qcom-jenc-v420-geometry",
	.test_cases = qcom_jenc_v420_cases,
};

kunit_test_suite(qcom_jenc_v420_suite);
