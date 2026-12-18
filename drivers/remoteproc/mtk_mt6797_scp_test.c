// SPDX-License-Identifier: GPL-2.0
/* KUnit tests for the MT6797 two-section SCP partition-image parser. */

#include <kunit/test.h>
#include <linux/firmware.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "mtk_mt6797_scp.h"

#define TEST_HEADER(index)	((index) * MT6797_SCP_FW_HEADER_SIZE)
#define TEST_IMAGE_SIZE		(TEST_HEADER(3) + 8)
#define TEST_STOCK_IMAGE_SIZE	(TEST_HEADER(4) + 32)

static u8 test_data[TEST_STOCK_IMAGE_SIZE];

static void put_header(u8 *data, size_t offset, u32 size, const char *name)
{
	memset(data + offset, 0, MT6797_SCP_FW_HEADER_SIZE);
	put_unaligned_le32(MT6797_SCP_FW_MAGIC, data + offset);
	put_unaligned_le32(size, data + offset + 4);
	strscpy((char *)data + offset + 8, name, MT6797_SCP_FW_HEADER_NAME_SIZE);
}

static void make_valid_image(u8 *data, size_t size)
{
	memset(data, 0, size);
	put_header(data, 0, 16, MT6797_SCP_LOADER_NAME);
	put_header(data, TEST_HEADER(2), 8, MT6797_SCP_FIRMWARE_NAME);
}

static void valid_image(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 8 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), 0);
	KUNIT_EXPECT_EQ(test, image.loader.size, 16);
	KUNIT_EXPECT_PTR_EQ(test, image.loader.data,
			    data + MT6797_SCP_FW_HEADER_SIZE);
	KUNIT_EXPECT_EQ(test, image.firmware.size, 8);
	KUNIT_EXPECT_PTR_EQ(test, image.firmware.data,
			    data + TEST_HEADER(3));
}

static void stock_aligned_image(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(4) + 32 };
	u8 *data = test_data;

	memset(data, 0, TEST_STOCK_IMAGE_SIZE);
	put_header(data, 0, 1024, MT6797_SCP_LOADER_NAME);
	put_header(data, TEST_HEADER(3), 32, MT6797_SCP_FIRMWARE_NAME);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), 0);
	KUNIT_EXPECT_EQ(test, image.loader.size, 1024);
	KUNIT_EXPECT_PTR_EQ(test, image.firmware.data,
			    data + TEST_HEADER(4));
}

static void reject_bad_magic(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 8 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	put_unaligned_le32(0, data);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static void reject_truncated_loader(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = MT6797_SCP_FW_HEADER_SIZE + 8 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static void reject_truncated_firmware(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 4 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static void reject_wrong_section_order(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 8 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	put_header(data, 0, 16, MT6797_SCP_FIRMWARE_NAME);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static void reject_unterminated_name(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 8 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	memset(data + 8, 'A', MT6797_SCP_FW_HEADER_NAME_SIZE);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static void reject_unaligned_loader(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_IMAGE_SIZE };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	put_unaligned_le32(17, data + 4);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static void accept_unaligned_firmware(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 7 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	put_unaligned_le32(7, data + TEST_HEADER(2) + 4);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), 0);
	KUNIT_EXPECT_EQ(test, image.loader.size, 16);
	KUNIT_EXPECT_EQ(test, image.firmware.size, 7);
}

static void reject_zero_length_part(struct kunit *test)
{
	struct mt6797_scp_fw_image image;
	struct firmware fw = { .size = TEST_HEADER(3) + 8 };
	u8 *data = test_data;

	make_valid_image(data, TEST_IMAGE_SIZE);
	put_unaligned_le32(0, data + 4);
	fw.data = data;
	KUNIT_EXPECT_EQ(test, mt6797_scp_fw_parse(&fw, &image), -EINVAL);
}

static struct kunit_case mt6797_scp_fw_test_cases[] = {
	KUNIT_CASE(valid_image),
	KUNIT_CASE(stock_aligned_image),
	KUNIT_CASE(reject_bad_magic),
	KUNIT_CASE(reject_truncated_loader),
	KUNIT_CASE(reject_truncated_firmware),
	KUNIT_CASE(reject_wrong_section_order),
	KUNIT_CASE(reject_unterminated_name),
	KUNIT_CASE(reject_unaligned_loader),
	KUNIT_CASE(accept_unaligned_firmware),
	KUNIT_CASE(reject_zero_length_part),
	{}
};

static struct kunit_suite mt6797_scp_fw_test_suite = {
	.name = "mtk-mt6797-scp-firmware",
	.test_cases = mt6797_scp_fw_test_cases,
};
kunit_test_suite(mt6797_scp_fw_test_suite);

MODULE_DESCRIPTION("MT6797 SCP firmware parser KUnit tests");
MODULE_LICENSE("GPL");
