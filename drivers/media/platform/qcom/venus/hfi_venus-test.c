// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit test for the command queue of the Venus firmware interface with
 * memory in place of the registers. Included by hfi_venus.c.
 */
#include <kunit/test.h>

static const struct venus_resources venus_hfi_test_res = {
	.hfi_version = HFI_VERSION_4XX,
};

/* A command for a core without power must not touch its registers */
static void venus_hfi_test_no_power(struct kunit *test)
{
	struct hfi_pkt_hdr pkt = { .size = sizeof(pkt) };
	struct venus_hfi_device *hdev;
	struct hfi_queue_header *qhdr;
	struct iface_queue *queue;
	struct venus_core *core;
	u32 *regs, *doorbell;

	core = kunit_kzalloc(test, sizeof(*core), GFP_KERNEL);
	hdev = kunit_kzalloc(test, sizeof(*hdev), GFP_KERNEL);
	qhdr = kunit_kzalloc(test, sizeof(*qhdr), GFP_KERNEL);
	regs = kunit_kzalloc(test, SZ_256, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, core);
	KUNIT_ASSERT_NOT_NULL(test, hdev);
	KUNIT_ASSERT_NOT_NULL(test, qhdr);
	KUNIT_ASSERT_NOT_NULL(test, regs);
	doorbell = regs + CPU_IC_SOFTINT / sizeof(*regs);

	core->res = &venus_hfi_test_res;
	core->cpu_ic_base = (void __iomem *)regs;
	hdev->core = core;
	hdev->state = VENUS_STATE_INIT;
	mutex_init(&hdev->lock);
	queue = &hdev->queues[IFACEQ_CMD_IDX];
	queue->qhdr = qhdr;
	queue->qmem.size = SZ_256;
	queue->qmem.kva = kunit_kzalloc(test, queue->qmem.size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, queue->qmem.kva);
	qhdr->q_size = queue->qmem.size / sizeof(u32);
	qhdr->rx_req = 1;

	KUNIT_EXPECT_EQ(test, venus_iface_cmdq_write(hdev, &pkt, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, *doorbell, 0);
	KUNIT_EXPECT_EQ(test, qhdr->write_idx, 0);

	hdev->power_enabled = true;
	KUNIT_EXPECT_EQ(test, venus_iface_cmdq_write(hdev, &pkt, false), 0);
	KUNIT_EXPECT_EQ(test, *doorbell, BIT(CPU_IC_SOFTINT_H2A_SHIFT));
	KUNIT_EXPECT_EQ(test, qhdr->write_idx, sizeof(pkt) / sizeof(u32));
}

static struct kunit_case venus_hfi_test_cases[] = {
	KUNIT_CASE(venus_hfi_test_no_power),
	{}
};

static struct kunit_suite venus_hfi_test_suite = {
	.name = "venus-hfi",
	.test_cases = venus_hfi_test_cases,
};

kunit_test_suite(venus_hfi_test_suite);
