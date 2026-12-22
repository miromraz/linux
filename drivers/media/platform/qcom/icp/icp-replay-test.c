// SPDX-License-Identifier: GPL-2.0-only
/* Bounds checks of the debug replay request parser. */
#include <kunit/test.h>

#define T_DATA	0x2000
#define T_REQ	(8 + 1216 + 32 + 2 * 16 + 16 + T_DATA)

/* An IPE request: a shared-aperture FW command buffer, one output, one patch. */
static u8 *icp_replay_test_req(struct kunit *test, __le32 **hdr)
{
	u8 *req = kunit_kzalloc(test, T_REQ, GFP_KERNEL);
	__le32 *w;

	KUNIT_ASSERT_NOT_NULL(test, req);
	w = (__le32 *)req;
	w[0] = cpu_to_le32(ICP_HFI_HANDLE_IPE_RT);
	w[1] = cpu_to_le32(1216);
	w = (__le32 *)(req + 8 + 1216);
	*hdr = w;
	memcpy(w, (__le32[]){ cpu_to_le32(ICP_REPLAY_MAGIC), cpu_to_le32(1),
	       cpu_to_le32(ICP_HFI_OP_IPE_FRAME_PROCESS), 0, cpu_to_le32(7), 0,
	       cpu_to_le32(2), cpu_to_le32(1),
	       /* buffers */
	       cpu_to_le32(7), cpu_to_le32(ICP_REPLAY_SHARED_LO), cpu_to_le32(T_DATA), 0,
	       cpu_to_le32(9), cpu_to_le32(ICP_IMAGE_IOVA), cpu_to_le32(0x1000), cpu_to_le32(1),
	       /* patch: FW command word 1 = output */
	       cpu_to_le32(7), cpu_to_le32(4), cpu_to_le32(9), 0 }, 20 * 4);
	return req;
}

static void icp_replay_parse_test(struct kunit *test)
{
	static const struct {
		unsigned int word;	/* from the blob header */
		u32 value;
	} bad[] = {
		{ 0, 0 },				/* magic */
		{ 1, 2 },				/* version */
		{ 2, ICP_HFI_OP_BPS_FRAME_PROCESS },	/* not this handle's opcode */
		{ 4, 8 },				/* FW command handle */
		{ 5, T_DATA - 4 },			/* FW command past its buffer */
		{ 6, ICP_REPLAY_MAX_BUFS + 1 },
		{ 7, ICP_REPLAY_MAX_PATCHES + 1 },
		{ 9, ICP_SHARED_IOVA },			/* over the HFI queues */
		{ 9, ICP_SECHEAP_IOVA },
		{ 9, 0 },				/* firmware */
		{ 9, ICP_REPLAY_SHARED_LO + 4 },	/* unaligned */
		{ 9, 0xfffff000 },
		{ 10, 0xffffffff },			/* length */
		{ 11, 1 },				/* output in the shared aperture */
		{ 11, 2 },				/* role */
		{ 12, 7 },				/* duplicate handle */
		{ 13, 0xdff00000 },
		{ 16, 8 },				/* patch destination handle */
		{ 17, T_DATA - 3 },			/* patch past the destination */
		{ 17, 0xfffffffc },
		{ 18, 8 },				/* patch source handle */
		{ 19, 0x1000 },				/* past the source */
	};
	struct icp_replay r;
	__le32 *hdr;
	u8 *req = icp_replay_test_req(test, &hdr);
	unsigned int i;

	KUNIT_ASSERT_EQ(test, icp_replay_parse(req, T_REQ, &r), 0);
	KUNIT_EXPECT_EQ(test, icp_replay_parse(req, T_REQ - 1, &r), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_replay_parse(req, 4, &r), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_replay_parse(req, 1256, &r), -EINVAL);
	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		__le32 old = hdr[bad[i].word];

		hdr[bad[i].word] = cpu_to_le32(bad[i].value);
		KUNIT_EXPECT_EQ_MSG(test, icp_replay_parse(req, T_REQ, &r), -EINVAL,
				    "word %u value %#x", bad[i].word, bad[i].value);
		hdr[bad[i].word] = old;
	}
	req[4]++;	/* CONFIG_IO length */
	KUNIT_EXPECT_EQ(test, icp_replay_parse(req, T_REQ, &r), -EINVAL);
}

static struct kunit_case icp_replay_test_cases[] = {
	KUNIT_CASE(icp_replay_parse_test),
	{}
};

static struct kunit_suite icp_replay_test_suite = {
	.name = "qcom-icp-replay",
	.test_cases = icp_replay_test_cases,
};

kunit_test_suite(icp_replay_test_suite);
