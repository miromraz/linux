// SPDX-License-Identifier: GPL-2.0-only
/* Included from qcom_jenc_v4l2.c: verify padded allocation, visible crop. */
#include <kunit/test.h>

static void qcom_jenc_nv12_buffer_geometry(struct kunit *test)
{
	static const u32 dimensions[][2] = {
		{ 1920, 1080 },
		{ 2016, 1512 },
		{ 2016, 1504 },
		{ 2016, 1536 },
	};
	struct jenc_context ctx = { };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dimensions); i++) {
		u32 width = dimensions[i][0];
		u32 height = dimensions[i][1];
		u32 buffer_height = round_up(height, 16);
		struct v4l2_format f = {
			.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
		};

		f.fmt.pix_mp.width = width;
		f.fmt.pix_mp.height = height;
		f.fmt.pix_mp.pixelformat = V4L2_PIX_FMT_NV12M;
		KUNIT_ASSERT_EQ(test, jpeg_v4l2_try_format(&ctx, &f), 0);

		/* The visible image is unchanged; only the backing store grows. */
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.width, width);
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.height, height);
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.num_planes, 2);
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[0].bytesperline, width);
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[1].bytesperline, width);
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[0].sizeimage,
				width * buffer_height);
		KUNIT_EXPECT_EQ(test, f.fmt.pix_mp.plane_fmt[1].sizeimage,
				width * buffer_height / 2);
	}
}

static struct kunit_case qcom_jenc_v4l2_cases[] = {
	KUNIT_CASE(qcom_jenc_nv12_buffer_geometry),
	{}
};

static struct kunit_suite qcom_jenc_v4l2_suite = {
	.name = "qcom-jenc-v4l2-geometry",
	.test_cases = qcom_jenc_v4l2_cases,
};

kunit_test_suite(qcom_jenc_v4l2_suite);
