// SPDX-License-Identifier: GPL-2.0
/* Slot bookkeeping of a direct PIX ring; included by camss-vfe-17x.c */
#include <kunit/test.h>

static void pix_direct_slots(struct kunit *test)
{
	struct vfe_device *vfe = kunit_kzalloc(test, sizeof(*vfe), GFP_KERNEL);
	struct vfe_pix_ring *ring = kunit_kzalloc(test, sizeof(*ring), GFP_KERNEL);
	struct camss_buffer *bufs = kunit_kcalloc(test, 2, sizeof(*bufs), GFP_KERNEL);
	LIST_HEAD(queued);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, vfe);
	KUNIT_ASSERT_NOT_NULL(test, ring);
	KUNIT_ASSERT_NOT_NULL(test, bufs);
	spin_lock_init(&vfe->output_lock);
	ring->ops = &vfe_pix_direct_ops;
	ring->bufs = &queued;
	ring->free = GENMASK(VFE_PIX_STAGING_NUM - 1, 0);
	for (i = 0; i < 2; i++) {
		bufs[i].addr[0] = 0x100000 * (i + 1);
		list_add_tail(&bufs[i].queue, &queued);
	}

	/* queue order, the buffer's own address in the slot */
	KUNIT_EXPECT_EQ(test, vfe_pix_take_frame(ring), 0);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[0].buf, &bufs[0]);
	KUNIT_EXPECT_EQ(test, ring->frame[0].dma, bufs[0].addr[0]);
	KUNIT_EXPECT_EQ(test, vfe_pix_take_frame(ring), 1);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[1].buf, &bufs[1]);

	/* starved: the drop frame, and the free slot stays free */
	KUNIT_EXPECT_EQ(test, vfe_pix_take_frame(ring), VFE_PIX_DROP);
	KUNIT_EXPECT_EQ(test, ring->free, BIT(2));

	/* stop: every buffer in a slot is back on the queue, once */
	vfe_pix_release_bufs(vfe, ring, false);
	vfe_pix_release_bufs(vfe, ring, false);
	KUNIT_EXPECT_EQ(test, list_count_nodes(&queued), 2);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[0].buf, NULL);
	KUNIT_EXPECT_PTR_EQ(test, ring->frame[1].buf, NULL);
}

static struct kunit_case pix_direct_cases[] = {
	KUNIT_CASE(pix_direct_slots),
	{}
};

static struct kunit_suite pix_direct_suite = {
	.name = "camss-vfe-pix-direct",
	.test_cases = pix_direct_cases,
};
kunit_test_suite(pix_direct_suite);
