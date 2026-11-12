// SPDX-License-Identifier: GPL-2.0
/* Shared stream/power lifecycle and real ISR over RAM-backed registers. */
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/pm_runtime.h>

struct csid_irq_test {
	struct camss camss;
	struct camss_resources resources;
	struct camss_subdev_resources subdev[2];
	struct csid_device csid;
	struct media_link link;
	struct media_pad remote_pad;
	struct csid_gen2_irq_snapshot last;
	unsigned int records;
	unsigned int budget_records;
	unsigned int puts;
	u32 clears[4];
	u32 stop_rx_mask;
	bool stop_active;
	bool probed;
	bool snapshot_probed;
	bool saved_option;
	bool change_status;
};

static void csid_irq_test_probe(void *data, const struct csid_gen2_irq_snapshot *s)
{
	struct csid_irq_test *t = data;

	t->last = *s;
	t->records++;
	if (s->reason == CSID_IRQ_DIAG_BUDGET)
		t->budget_records++;
	t->clears[0] = readl_relaxed(t->csid.base + 0x78);
	t->clears[1] = readl_relaxed(t->csid.base + 0x28);
	t->clears[2] = readl_relaxed(t->csid.base + 0x48);
	t->clears[3] = readl_relaxed(t->csid.base + 0x80);
	if (t->change_status && s->reason == CSID_IRQ_DIAG_IRQ) {
		/* Acknowledge the sampled status, not a later reread. */
		writel_relaxed(0xf0000000, t->csid.base + 0x20);
		writel_relaxed(0xe0000000, t->csid.base + 0x40);
	}
}

static void csid_irq_test_snapshot(void *data, const struct csid_gen2_rx_snapshot *s)
{
	struct csid_irq_test *t = data;

	if (!s->enable) {
		t->stop_rx_mask = readl_relaxed(t->csid.base + 0x24);
		t->stop_active = t->csid.irq_diag.active;
	}
}

static void csid_irq_test_unprobe(void *data)
{
	struct csid_irq_test *t = data;

	if (t->probed)
		unregister_trace_camss_csid_irq(csid_irq_test_probe, t);
	if (t->snapshot_probed)
		unregister_trace_camss_csid_rx_snapshot(csid_irq_test_snapshot, t);
	tracepoint_synchronize_unregister();
	camss_sm7150_irq_diag = t->saved_option;
}

static void csid_irq_test_free_irq(void *data)
{
	struct csid_irq_test *t = data;

	csid_ops_gen2.set_stream_irq_diag(&t->csid, false);
	free_irq(t->csid.irq, &t->csid);
	irq_set_chip_and_handler(t->csid.irq, &no_irq_chip, handle_bad_irq);
	irq_free_descs(t->csid.irq, 1);
}

static int csid_irq_test_init(struct kunit *test)
{
	struct csid_irq_test *t;
	int irq, ret;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	t->resources.version = CAMSS_7150;
	t->resources.csid_res = t->subdev;
	t->camss.res = &t->resources;
	t->subdev[0].csid.has_ipp = true;
	t->subdev[0].csid.formats = &csid_snapshot_formats;
	t->subdev[0].csid.hw_ops = &csid_ops_gen2;
	t->subdev[1] = t->subdev[0];
	t->csid.camss = &t->camss;
	t->csid.res = &t->subdev[0].csid;
	t->csid.base = kunit_kzalloc(test, 0x800, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->csid.base);
	t->csid.phy.lane_cnt = 4;
	t->csid.phy.en_vc = BIT(0);
	t->csid.phy.need_vc_update = true;
	init_completion(&t->csid.reset_complete);
	v4l2_set_subdevdata(&t->csid.subdev, &t->csid);
	INIT_LIST_HEAD(&t->csid.subdev.entity.links);
	t->csid.pads[0].entity = &t->csid.subdev.entity;
	t->link.source = &t->remote_pad;
	t->link.sink = &t->csid.pads[0];
	t->link.flags = MEDIA_LNK_FL_ENABLED;
	list_add(&t->link.list, &t->csid.subdev.entity.links);
	for (i = 0; i < MSM_CSID_PADS_NUM; i++) {
		t->csid.fmt[i].code = MEDIA_BUS_FMT_SRGGB10_1X10;
		t->csid.fmt[i].width = 32;
		t->csid.fmt[i].height = 24;
	}
	writel_relaxed(1, t->csid.base + 0x74);
	writel_relaxed(BIT(14), t->csid.base + 0x24);
	writel_relaxed(BIT(2), t->csid.base + 0x44);

	irq = irq_alloc_descs(-1, 0, 1, NUMA_NO_NODE);
	KUNIT_ASSERT_GE(test, irq, 0);
	t->csid.irq = irq;
	irq_set_chip_and_handler(irq, &dummy_irq_chip, handle_simple_irq);
	irq_clear_status_flags(irq, IRQ_NOREQUEST | IRQ_NOPROBE);
	ret = request_irq(irq, csid_ops_gen2.isr, 0, "camss-csid-irq-test", &t->csid);
	if (ret) {
		irq_set_chip_and_handler(irq, &no_irq_chip, handle_bad_irq);
		irq_free_descs(irq, 1);
		return ret;
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, csid_irq_test_free_irq, t), 0);
	t->saved_option = camss_sm7150_irq_diag;
	camss_sm7150_irq_diag = true;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, csid_irq_test_unprobe, t), 0);
	ret = register_trace_camss_csid_irq(csid_irq_test_probe, t);
	KUNIT_ASSERT_EQ(test, ret, 0);
	t->probed = true;
	return 0;
}

static void csid_irq_test_start(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, true), 0);
	KUNIT_ASSERT_TRUE(test, t->csid.irq_diag.active);
	KUNIT_ASSERT_TRUE(test, t->csid.irq_diag.armed);
	KUNIT_ASSERT_EQ(test, t->last.reason, CSID_IRQ_DIAG_START);
	KUNIT_EXPECT_EQ(test, t->last.rx_mask, BIT(14));
	KUNIT_EXPECT_EQ(test, t->last.rdi_mask, BIT(2));
	KUNIT_EXPECT_EQ(test, t->last.cfg0 & BIT(31), BIT(31));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x24), BIT(14) | BIT(19));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x44), BIT(2) | BIT(12) | BIT(9));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x74), 1);
}

static void csid_irq_test_lifecycle(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, register_trace_camss_csid_rx_snapshot(csid_irq_test_snapshot, t), 0);
	t->snapshot_probed = true;
	writel_relaxed(BIT(19), t->csid.base + 0x20);
	writel_relaxed(3, t->csid.base + 0x168);
	csid_irq_test_start(test);
	KUNIT_EXPECT_EQ(test, t->last.rx, BIT(19));
	KUNIT_EXPECT_EQ(test, t->last.crc, 3);
	KUNIT_EXPECT_FALSE(test, t->csid.phy.need_vc_update);
	/* The parameter is a next-start choice, not live mask ownership. */
	camss_sm7150_irq_diag = false;
	writel_relaxed(7, t->csid.base + 0x168);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_TRUE(test, t->stop_active);
	KUNIT_EXPECT_EQ(test, t->stop_rx_mask, BIT(14) | BIT(19));
	KUNIT_EXPECT_EQ(test, t->last.reason, CSID_IRQ_DIAG_STOP);
	KUNIT_EXPECT_EQ(test, t->last.crc, 7);
	KUNIT_EXPECT_EQ(test, t->last.rx_mask, BIT(14) | BIT(19));
	KUNIT_EXPECT_FALSE(test, t->csid.irq_diag.active);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x24), BIT(14));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x44), BIT(2));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x74), 1);
	KUNIT_EXPECT_EQ(test, t->records, 2);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_EQ(test, t->records, 2);
}

static void csid_irq_test_failed_start_and_unwind(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;
	void __iomem *base = t->csid.base;

	list_del(&t->link.list);
	t->csid.base = NULL;
	KUNIT_EXPECT_EQ(test, csid_set_stream(&t->csid.subdev, true), -ENOLINK);
	KUNIT_EXPECT_EQ(test, t->records, 0);
	KUNIT_EXPECT_FALSE(test, t->csid.irq_diag.active);
	t->csid.base = base;
	list_add(&t->link.list, &t->csid.subdev.entity.links);
	csid_irq_test_start(test);
	/* A downstream sensor-start failure unwinds through this shared stop. */
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_EQ(test, readl_relaxed(base + 0x24), BIT(14));
	KUNIT_EXPECT_EQ(test, readl_relaxed(base + 0x44), BIT(2));
}

static void csid_irq_test_gates(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;
	void __iomem *base = t->csid.base;

	/* Any admitted attempt would dereference NULL or change the IRQ depth. */
	t->csid.base = NULL;
	camss_sm7150_irq_diag = false;
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	camss_sm7150_irq_diag = true;
	t->resources.version = CAMSS_845;
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	t->resources.version = CAMSS_7150;
	t->subdev[0].csid.is_lite = true;
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	t->subdev[0].csid.is_lite = false;
	t->csid.id = 1;
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	t->csid.id = 0;
	t->csid.testgen.enabled = true;
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	t->csid.testgen.enabled = false;
	t->csid.phy.en_vc = BIT(3);
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	t->csid.phy.en_vc = BIT(0) | BIT(1);
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	t->csid.phy.en_vc = BIT(0);
	unregister_trace_camss_csid_irq(csid_irq_test_probe, t);
	t->probed = false;
	tracepoint_synchronize_unregister();
	csid_ops_gen2.set_stream_irq_diag(&t->csid, true);
	csid_ops_gen2.set_stream_irq_diag(&t->csid, false);
	KUNIT_EXPECT_FALSE(test, t->csid.irq_diag.active);
	KUNIT_EXPECT_EQ(test, t->records, 0);
	t->csid.base = base;
}

static void csid_irq_test_preclear_and_coalesced(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;
	unsigned int i;

	csid_irq_test_start(test);
	writel_relaxed(0x10, t->csid.base + 0x70);
	writel_relaxed(BIT(19) | BIT(22), t->csid.base + 0x20);
	writel_relaxed(BIT(12) | BIT(9), t->csid.base + 0x40);
	writel_relaxed(0xa1, t->csid.base + 0x78);
	writel_relaxed(0xa2, t->csid.base + 0x28);
	writel_relaxed(0xa3, t->csid.base + 0x48);
	writel_relaxed(0xa4, t->csid.base + 0x80);
	writel_relaxed(123, t->csid.base + 0x160);
	writel_relaxed(2, t->csid.base + 0x164);
	writel_relaxed(5, t->csid.base + 0x168);
	for (i = 0; i < 8; i++)
		writel_relaxed(0x12340000 + i, t->csid.base + 0x390 + 4 * i);
	t->change_status = true;
	KUNIT_ASSERT_EQ(test, generic_handle_irq_safe(t->csid.irq), 0);
	KUNIT_EXPECT_EQ(test, t->last.reason, CSID_IRQ_DIAG_IRQ);
	KUNIT_EXPECT_EQ(test, t->last.top, 0x10);
	KUNIT_EXPECT_EQ(test, t->last.rx, BIT(19) | BIT(22));
	KUNIT_EXPECT_EQ(test, t->last.rdi, BIT(12) | BIT(9));
	KUNIT_EXPECT_EQ(test, t->last.sof, 1);
	KUNIT_EXPECT_EQ(test, t->last.irqs, 1);
	KUNIT_EXPECT_GT(test, t->last.timestamp_ns, 0);
	KUNIT_EXPECT_EQ(test, t->last.packets, 123);
	KUNIT_EXPECT_EQ(test, t->last.ecc, 2);
	KUNIT_EXPECT_EQ(test, t->last.crc, 5);
	for (i = 0; i < 8; i++)
		KUNIT_EXPECT_EQ(test, t->last.timestamps[i], 0x12340000 + i);
	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, t->clears[i], 0xa1 + i);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x78), 0x10);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x28), BIT(19) | BIT(22));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x48), BIT(12) | BIT(9));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x80), 1);
}

static void csid_irq_test_trace_disabled_after_start(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;

	csid_irq_test_start(test);
	unregister_trace_camss_csid_irq(csid_irq_test_probe, t);
	t->probed = false;
	tracepoint_synchronize_unregister();
	camss_sm7150_irq_diag = false;
	writel_relaxed(BIT(19), t->csid.base + 0x20);
	KUNIT_ASSERT_EQ(test, generic_handle_irq_safe(t->csid.irq), 0);
	KUNIT_EXPECT_EQ(test, t->records, 1);
	KUNIT_EXPECT_EQ(test, t->csid.irq_diag.irqs, 1);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x24), BIT(14));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x44), BIT(2));
}

static void csid_irq_test_budget(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;
	unsigned int i;

	csid_irq_test_start(test);
	writel_relaxed(BIT(19), t->csid.base + 0x20);
	for (i = 0; i < 2048; i++)
		KUNIT_ASSERT_EQ(test, generic_handle_irq_safe(t->csid.irq), 0);
	KUNIT_EXPECT_EQ(test, t->last.reason, CSID_IRQ_DIAG_BUDGET);
	KUNIT_EXPECT_TRUE(test, t->last.exhausted);
	KUNIT_EXPECT_TRUE(test, t->csid.irq_diag.active);
	KUNIT_EXPECT_FALSE(test, t->csid.irq_diag.armed);
	KUNIT_EXPECT_EQ(test, t->csid.irq_diag.irqs, 2048);
	KUNIT_EXPECT_EQ(test, t->budget_records, 1);
	KUNIT_EXPECT_EQ(test, t->records, 2050);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x24), BIT(14));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x44), BIT(2));
	KUNIT_ASSERT_EQ(test, generic_handle_irq_safe(t->csid.irq), 0);
	KUNIT_EXPECT_EQ(test, t->records, 2050);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_EQ(test, t->last.reason, CSID_IRQ_DIAG_STOP);
	KUNIT_EXPECT_TRUE(test, t->last.exhausted);
	KUNIT_EXPECT_EQ(test, t->records, 2051);
}

static void csid_irq_test_restart_and_original_bits(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;

	csid_irq_test_start(test);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	writel_relaxed(BIT(19) | BIT(20), t->csid.base + 0x24);
	writel_relaxed(BIT(12) | BIT(13), t->csid.base + 0x44);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, true), 0);
	KUNIT_EXPECT_EQ(test, t->last.generation, 2);
	KUNIT_EXPECT_EQ(test, t->last.sof, 0);
	KUNIT_EXPECT_EQ(test, t->last.irqs, 0);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x24), BIT(19) | BIT(20));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x44), BIT(12) | BIT(13));
}

static int csid_irq_test_parent_put(struct camss *camss, int id)
{
	struct csid_irq_test *t = container_of(camss, struct csid_irq_test, camss);

	t->puts++;
	return 0;
}

static const struct parent_dev_ops csid_irq_test_parent_ops = {
	.put = csid_irq_test_parent_put,
};

static void csid_irq_test_unregister_device(void *data)
{
	struct device *dev = data;

	pm_runtime_disable(dev);
	root_device_unregister(dev);
}

static void csid_irq_test_power_off_fallback(struct kunit *test)
{
	struct csid_irq_test *t = test->priv;
	struct device *dev;

	dev = root_device_register("camss-csid-irq-test");
	KUNIT_ASSERT_FALSE(test, IS_ERR(dev));
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
			csid_irq_test_unregister_device, dev), 0);
	t->camss.dev = dev;
	t->subdev[0].csid.parent_dev_ops = &csid_irq_test_parent_ops;
	KUNIT_ASSERT_EQ(test, pm_runtime_set_active(dev), 0);
	pm_runtime_enable(dev);
	pm_runtime_get_noresume(dev);
	csid_irq_test_start(test);
	/* Exercise the real power-off path without a preceding stream stop. */
	KUNIT_ASSERT_EQ(test, csid_set_power(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_FALSE(test, t->csid.irq_diag.active);
	KUNIT_EXPECT_EQ(test, t->last.reason, CSID_IRQ_DIAG_STOP);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x24), BIT(14));
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + 0x44), BIT(2));
	KUNIT_EXPECT_EQ(test, t->puts, 1);
	KUNIT_EXPECT_TRUE(test, irqd_irq_disabled(irq_get_irq_data(t->csid.irq)));
}

static struct kunit_case csid_irq_test_cases[] = {
	KUNIT_CASE(csid_irq_test_lifecycle),
	KUNIT_CASE(csid_irq_test_failed_start_and_unwind),
	KUNIT_CASE(csid_irq_test_gates),
	KUNIT_CASE(csid_irq_test_preclear_and_coalesced),
	KUNIT_CASE(csid_irq_test_trace_disabled_after_start),
	KUNIT_CASE(csid_irq_test_budget),
	KUNIT_CASE(csid_irq_test_restart_and_original_bits),
	KUNIT_CASE(csid_irq_test_power_off_fallback),
	{}
};

static struct kunit_suite csid_irq_test_suite = {
	.name = "camss-csid-gen2-irq",
	.init = csid_irq_test_init,
	.test_cases = csid_irq_test_cases,
};

kunit_test_suite(csid_irq_test_suite);
