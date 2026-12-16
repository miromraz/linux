// SPDX-License-Identifier: GPL-2.0-only
/* Included from icp-ipe-stripe.c to check the firmware-private wire layout. */
#include <kunit/test.h>
#include <linux/unaligned.h>

struct ipe_native_geometry {
	u32 width;
	u32 height;
	u32 bytes;
	u32 used;
	u32 cdm;
	u32 pixels;
	u16 stripes;
	u16 radial_shift;
	u16 radial_scale;
};

/* Measured original Pixel host outputs, not expectations computed by the DUT. */
static const struct ipe_native_geometry ipe_native[] = {
	{ 128, 96, 7984, 2924, 121184, 12288, 1, 0, 40 },
	{ 1920, 1080, 13672, 6064, 229760, 2116800, 6, 8, 55 },
	{ 2016, 1512, 14304, 6692, 241824, 3120768, 7, 8, 42 },
	{ 3264, 2448, 18096, 8576, 314208, 8166528, 10, 9, 32 },
	{ 4032, 3024, 20624, 10460, 362464, 12483072, 13, 10, 42 },
};

static void ipe_stripe_native_sizes(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ipe_native); i++) {
		const struct ipe_native_geometry *native = &ipe_native[i];

		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(NULL, 0, native->width,
						    native->height, &info), -ENOSPC);
		KUNIT_EXPECT_EQ(test, info.bytes, native->bytes);
		KUNIT_EXPECT_EQ(test, info.used_bytes, native->used);
		KUNIT_EXPECT_EQ(test, info.cdm_bytes, native->cdm);
		KUNIT_EXPECT_EQ(test, info.work_pixels, native->pixels);
		KUNIT_EXPECT_EQ(test, info.stripes, native->stripes);
	}
}

static void ipe_stripe_native_fields(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	struct ipe_striping *data;
	u8 *raw;
	unsigned int i;

	data = kunit_kzalloc(test, 20624, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	raw = (u8 *)data;
	KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, 20624, 4032, 3024, &info), 0);
	/* Firmware offsets checked independently of the host C declarations. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 4), 20);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 428), 22);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 436), 2272);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 1688), 12483072);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 1820), 190U << 16);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2296), 3716);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2298), 4031);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2312), 3720);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2314), 4031);
	for (i = 0; i < info.stripes; i++) {
		const struct ipe_stripe *stripe = &data->stripes[i];

		KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->asf.radial_shift), 10);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->asf.radial_scale), 42);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->hnr.radial.scale), 42);
	}
	KUNIT_EXPECT_EQ(test, le32_to_cpu(data->stripes[12].asf.radius_squared), 6350400);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(data->stripes[12].hnr.radial.radius_squared), 6336296);
}

static void ipe_stripe_radial_profiles(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ipe_native); i++) {
		const struct ipe_native_geometry *native = &ipe_native[i];
		struct ipe_striping *data;

		data = kunit_kzalloc(test, native->bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		ret = icp_ipe_stripe_generate(data, native->bytes, native->width,
					      native->height, &info);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(data->stripes[0].asf.radial_shift),
				native->radial_shift);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(data->stripes[0].asf.radial_scale),
				native->radial_scale);
	}
}

static void ipe_stripe_output_partition(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(ipe_native); i++) {
		const struct ipe_native_geometry *native = &ipe_native[i];
		struct ipe_striping *data;
		u32 output_end = native->width;
		u32 work = 0;

		data = kunit_kzalloc(test, native->bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, native->bytes,
						    native->width, native->height, &info), 0);
		for (j = 0; j < info.stripes; j++) {
			const struct ipe_stripe *stripe = &data->stripes[j];
			u32 start = le16_to_cpu(stripe->pixels[4].first);
			u32 end = le16_to_cpu(stripe->pixels[4].last) + 1;
			u32 fetch_start = le16_to_cpu(stripe->pixels[0].first);
			u32 fetch_end = le16_to_cpu(stripe->pixels[0].last) + 1;

			KUNIT_EXPECT_EQ(test, end, output_end);
			KUNIT_EXPECT_LT(test, start, end);
			KUNIT_EXPECT_EQ(test, start - fetch_start, start ? 4 : 0);
			KUNIT_EXPECT_EQ(test, fetch_end - end, end == native->width ? 0 : 4);
			KUNIT_EXPECT_EQ(test, stripe->edge[0][0], !start);
			KUNIT_EXPECT_EQ(test, stripe->edge[0][1], !j);
			work += le32_to_cpu(stripe->work_pixels);
			output_end = start;
		}
		KUNIT_EXPECT_EQ(test, output_end, 0);
		KUNIT_EXPECT_EQ(test, work, native->pixels);
	}
}

static void ipe_stripe_failure_preserves_output(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	u8 *data;
	unsigned int i;

	data = kunit_kmalloc(test, 7984, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	memset(data, 0xa5, 7984);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data, 7983, 128, 96, &info), -ENOSPC);
	KUNIT_EXPECT_EQ(test, info.bytes, 7984);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data, 7984, 130, 96, &info), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, info.bytes, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data + 1, 7984, 128, 96, &info), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data, 7984, 128, 96, NULL), -EINVAL);
	for (i = 0; i < 7984; i++)
		KUNIT_ASSERT_EQ(test, data[i], 0xa5);
}

static void ipe_stripe_rejects_noncanonical(struct kunit *test)
{
	/* Count, relative formats, fetch, module enable, unused pass and slack. */
	static const unsigned int offsets[] = { 16, 428, 2296, 2912, 440, 7983 };
	struct icp_ipe_stripe_info info;
	u8 *data;
	unsigned int i;

	data = kunit_kzalloc(test, 7984, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, 7984, 128, 96, &info), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(data, 7984, 128, 96, &info), 0);
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		data[offsets[i]] ^= 1;
		KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(data, 7984, 128, 96, &info), -EINVAL);
		KUNIT_EXPECT_EQ(test, info.bytes, 0);
		data[offsets[i]] ^= 1;
	}
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(data, 7983, 128, 96, &info), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(NULL, 7984, 128, 96, &info), -EINVAL);
}

static struct kunit_case ipe_stripe_cases[] = {
	KUNIT_CASE(ipe_stripe_native_sizes),
	KUNIT_CASE(ipe_stripe_native_fields),
	KUNIT_CASE(ipe_stripe_radial_profiles),
	KUNIT_CASE(ipe_stripe_output_partition),
	KUNIT_CASE(ipe_stripe_failure_preserves_output),
	KUNIT_CASE(ipe_stripe_rejects_noncanonical),
	{}
};

static struct kunit_suite ipe_stripe_suite = {
	.name = "qcom-icp-ipe-stripe",
	.test_cases = ipe_stripe_cases,
};

kunit_test_suite(ipe_stripe_suite);
