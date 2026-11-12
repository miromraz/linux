// SPDX-License-Identifier: GPL-2.0-only
/* The actual outstanding-command dispatcher, without hardware access. */
#include <kunit/test.h>

static struct icp_a5 *icp_dispatch_test_init(struct kunit *test)
{
	struct icp_a5 *icp = kunit_kzalloc(test, sizeof(*icp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, icp);
	spin_lock_init(&icp->reply_lock);
	init_completion(&icp->reply);
	icp->waiting = true;
	icp->expected_type = ICP_HFI_MSG_SYS_PING_ACK;
	icp->expected_cookie = 0x1234567800000002ULL;
	icp->result = -ETIMEDOUT;
	return icp;
}

static void icp_dispatch_stale_cookie(struct kunit *test)
{
	struct icp_a5 *icp = icp_dispatch_test_init(test);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(0x1234567800000001ULL),
	};

	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_FALSE(test, completion_done(&icp->reply));
	KUNIT_EXPECT_TRUE(test, icp->waiting);
	ack.user_data = cpu_to_le64(icp->expected_cookie);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_TRUE(test, completion_done(&icp->reply));
	KUNIT_EXPECT_FALSE(test, icp->waiting);
	KUNIT_EXPECT_EQ(test, icp->result, 0);
}

static void icp_dispatch_fault_cancels(struct kunit *test)
{
	struct icp_a5 *icp = icp_dispatch_test_init(test);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(icp->expected_cookie),
	};

	icp_fail(icp, -EFAULT);
	KUNIT_EXPECT_TRUE(test, completion_done(&icp->reply));
	KUNIT_EXPECT_FALSE(test, icp->waiting);
	KUNIT_EXPECT_EQ(test, icp->result, -EFAULT);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_EQ(test, icp->result, -EFAULT);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -EFAULT);
}

static void icp_dispatch_malformed_reply(struct kunit *test)
{
	struct icp_a5 *icp = icp_dispatch_test_init(test);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack) - 4),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(icp->expected_cookie),
	};

	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_TRUE(test, completion_done(&icp->reply));
	KUNIT_EXPECT_EQ(test, icp->result, -EPROTO);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -EPROTO);
}

static void icp_dispatch_timeout_race(struct kunit *test)
{
	struct icp_a5 *icp = icp_dispatch_test_init(test);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(icp->expected_cookie),
	};

	icp_expire(icp);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_EQ(test, icp->result, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -ETIMEDOUT);
	/* A reply that already won must not be poisoned by a late timeout. */
	icp->waiting = true;
	atomic_set(&icp->fault, 0);
	icp_receive(icp, &ack, sizeof(ack));
	icp_expire(icp);
	KUNIT_EXPECT_EQ(test, icp->result, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), 0);
}

static struct kunit_case icp_dispatch_cases[] = {
	KUNIT_CASE(icp_dispatch_stale_cookie),
	KUNIT_CASE(icp_dispatch_fault_cancels),
	KUNIT_CASE(icp_dispatch_malformed_reply),
	KUNIT_CASE(icp_dispatch_timeout_race),
	{}
};

static struct kunit_suite icp_dispatch_suite = {
	.name = "qcom-icp-dispatch",
	.test_cases = icp_dispatch_cases,
};
kunit_test_suite(icp_dispatch_suite);
