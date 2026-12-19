// SPDX-License-Identifier: GPL-2.0
/* Real tracepoint callbacks over RAM-backed registers; no CSI hardware. */
#include <kunit/test.h>
#include "camss-csid-gen2-trace.h"

/* Full Titan 170 fixture offsets, independent of the implementation macros. */
#define SNAPSHOT_RX_CFG1		0x104
#define SNAPSHOT_IPP_CTRL	0x208
#define SNAPSHOT_RDI_CFG0		0x300
#define SNAPSHOT_RDI_CTRL		0x308
#define SNAPSHOT_TPG_CTRL		0x600
#define SNAPSHOT_TPG_CFG0		0x604

struct csid_snapshot_test {
	struct camss camss;
	struct camss_resources resources;
	struct camss_subdev_resources subdev[2];
	struct csid_device csid;
	struct csid_gen2_rx_snapshot seen[2];
	u32 tpg_cfg0[2];
	u32 rdi_ctrl[2];
	u32 ipp_ctrl[2];
	unsigned int count;
};

static const struct csid_format_info csid_snapshot_format = {
	.code = MEDIA_BUS_FMT_SRGGB10_1X10,
	.data_type = 0x2b,
	.decode_format = DECODE_FORMAT_UNCOMPRESSED_10_BIT,
	.bpp = 10,
	.spp = 1,
};

static const struct csid_formats csid_snapshot_formats = {
	.nformats = 1,
	.formats = &csid_snapshot_format,
};

static int csid_snapshot_test_init(struct kunit *test)
{
	struct csid_snapshot_test *t;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	t->resources.version = CAMSS_7150;
	t->resources.csid_res = t->subdev;
	t->camss.res = &t->resources;
	t->subdev[1].csid.has_ipp = true;
	t->subdev[1].csid.formats = &csid_snapshot_formats;
	t->subdev[1].csid.hw_ops = &csid_ops_gen2;
	t->csid.camss = &t->camss;
	t->csid.id = 1;
	t->csid.res = &t->subdev[1].csid;
	t->csid.base = kunit_kzalloc(test, 0x800, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->csid.base);
	t->csid.phy.lane_cnt = 4;
	t->csid.phy.lane_assign = 0x3210;
	t->csid.phy.csiphy_id = 2;
	v4l2_set_subdevdata(&t->csid.subdev, &t->csid);
	INIT_LIST_HEAD(&t->csid.subdev.entity.links);
	t->csid.pads[MSM_CSID_PAD_SINK].entity = &t->csid.subdev.entity;
	for (i = 0; i < MSM_CSID_PADS_NUM; i++) {
		t->csid.fmt[i].code = csid_snapshot_format.code;
		t->csid.fmt[i].width = 32;
		t->csid.fmt[i].height = 24;
	}
	return 0;
}

static void csid_snapshot_probe(void *data, const struct csid_gen2_rx_snapshot *s)
{
	struct csid_snapshot_test *t = data;
	unsigned int i = t->count++;

	if (i < ARRAY_SIZE(t->seen)) {
		t->seen[i] = *s;
		t->tpg_cfg0[i] = readl_relaxed(t->csid.base + SNAPSHOT_TPG_CFG0);
		t->rdi_ctrl[i] = readl_relaxed(t->csid.base + SNAPSHOT_RDI_CTRL);
		t->ipp_ctrl[i] = readl_relaxed(t->csid.base + SNAPSHOT_IPP_CTRL);
	}
}

static void csid_snapshot_unprobe(void *data)
{
	unregister_trace_camss_csid_rx_snapshot(csid_snapshot_probe, data);
	tracepoint_synchronize_unregister();
}

static void csid_snapshot_register(struct kunit *test)
{
	int ret;

	if (!IS_ENABLED(CONFIG_TRACEPOINTS))
		kunit_skip(test, "tracepoint support unavailable");

	ret = register_trace_camss_csid_rx_snapshot(csid_snapshot_probe, test->priv);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, csid_snapshot_unprobe,
						     test->priv), 0);
	KUNIT_ASSERT_TRUE(test, trace_camss_csid_rx_snapshot_enabled());
}

static void csid_snapshot_test_read_only(struct kunit *test)
{
	struct csid_snapshot_test *t = test->priv;
	struct csid_gen2_rx_snapshot *s = &t->seen[0];
	void *before;
	unsigned int i;

	csid_snapshot_register(test);
	for (i = 0; i < 0x800; i += 4)
		writel_relaxed(0x70000000 + i, t->csid.base + i);
	before = kunit_kmalloc(test, 0x800, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);
	memcpy(before, (void *)t->csid.base, 0x800);
	t->csid.phy.en_vc = BIT(0) | BIT(2) | BIT(3);
	csid_ops_gen2.trace_stream_state(&t->csid, false);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	KUNIT_EXPECT_MEMEQ(test, before, (void *)t->csid.base, 0x800);
	KUNIT_EXPECT_EQ(test, s->csid, 1);
	KUNIT_EXPECT_EQ(test, s->ports, BIT(0) | BIT(2) | BIT(3));
	KUNIT_EXPECT_EQ(test, s->rdi_mask, BIT(0) | BIT(2));
	KUNIT_EXPECT_EQ(test, s->rx_status, 0x70000020);
	KUNIT_EXPECT_EQ(test, s->rx_cfg0, 0x70000100);
	KUNIT_EXPECT_EQ(test, s->rx_cfg1, 0x70000104);
	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, s->lane_misr[i], 0x70000150 + 4 * i);
	KUNIT_EXPECT_EQ(test, s->packets, 0x70000160);
	KUNIT_EXPECT_EQ(test, s->ecc, 0x70000164);
	KUNIT_EXPECT_EQ(test, s->crc, 0x70000168);
	KUNIT_EXPECT_EQ(test, s->rdi_cfg0[0], 0x70000300);
	KUNIT_EXPECT_EQ(test, s->rdi_cfg0[1], 0);
	KUNIT_EXPECT_EQ(test, s->rdi_cfg0[2], 0x70000500);
	for (i = 0; i < 4; i++) {
		KUNIT_EXPECT_EQ(test, s->rdi_misr[i], 0x70000354 + 4 * i);
		KUNIT_EXPECT_EQ(test, s->rdi_misr[4 + i], 0);
		KUNIT_EXPECT_EQ(test, s->rdi_misr[8 + i], 0x70000554 + 4 * i);
	}
	for (i = 0; i < 3; i++) {
		KUNIT_EXPECT_EQ(test, s->rdi_format[i], 0x70000378 + 4 * i);
		KUNIT_EXPECT_EQ(test, s->rdi_format[3 + i], 0);
		KUNIT_EXPECT_EQ(test, s->rdi_format[6 + i], 0x70000578 + 4 * i);
	}
	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, s->rdi_bytes[i], 0x700003e0 + 4 * i);
		KUNIT_EXPECT_EQ(test, s->rdi_bytes[2 + i], 0);
		KUNIT_EXPECT_EQ(test, s->rdi_bytes[4 + i], 0x700005e0 + 4 * i);
	}
}

static void csid_snapshot_test_configured_stop_order(struct kunit *test)
{
	struct csid_snapshot_test *t = test->priv;

	csid_snapshot_register(test);
	t->csid.phy.en_vc = BIT(0);
	t->csid.testgen.enabled = true;
	t->csid.testgen.mode = CSID_PAYLOAD_MODE_INCREMENTING;
	t->csid.phy.need_vc_update = true;
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, true), 0);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	KUNIT_EXPECT_TRUE(test, t->seen[0].enable);
	KUNIT_EXPECT_EQ(test, t->seen[0].rx_cfg1, BIT(0) | BIT(6));
	KUNIT_EXPECT_TRUE(test, t->seen[0].rdi_cfg0[0] & BIT(31));
	KUNIT_EXPECT_EQ(test, t->rdi_ctrl[0], 1);
	writel_relaxed(0x13579bdf, t->csid.base + SNAPSHOT_RX_CFG1);
	writel_relaxed(0xabcdef00, t->csid.base + SNAPSHOT_RDI_CFG0);
	writel_relaxed(0x13572468, t->csid.base + SNAPSHOT_TPG_CFG0);
	writel_relaxed(0x76543210, t->csid.base + SNAPSHOT_RDI_CTRL);
	t->csid.phy.need_vc_update = true;
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_ASSERT_EQ(test, t->count, 2);
	KUNIT_EXPECT_FALSE(test, t->seen[1].enable);
	KUNIT_EXPECT_EQ(test, t->seen[1].rx_cfg1, 0x13579bdf);
	KUNIT_EXPECT_EQ(test, t->seen[1].rdi_cfg0[0], 0xabcdef00);
	KUNIT_EXPECT_EQ(test, t->tpg_cfg0[1], 0x13572468);
	KUNIT_EXPECT_EQ(test, t->rdi_ctrl[1], 0x76543210);
	/* The stop halts the RDI; path and receiver configuration stay. */
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_RX_CFG1), 0x13579bdf);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_RDI_CFG0), 0xabcdef00);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_RDI_CTRL), 0);
	KUNIT_EXPECT_TRUE(test, t->csid.phy.need_vc_update);
}

static void csid_snapshot_test_cached_rdi_stop(struct kunit *test)
{
	struct csid_snapshot_test *t = test->priv;
	void *before;

	csid_snapshot_register(test);
	t->csid.phy.en_vc = BIT(0);
	t->csid.phy.need_vc_update = true;
	t->csid.testgen.enabled = true;
	t->csid.testgen.mode = CSID_PAYLOAD_MODE_INCREMENTING;
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, true), 0);
	KUNIT_ASSERT_FALSE(test, t->csid.phy.need_vc_update);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	writel_relaxed(0x12345678, t->csid.base + 0x160);
	before = kunit_kmalloc(test, 0x800, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);
	memcpy(before, (void *)t->csid.base, 0x800);

	/*
	 * A normal RDI stop, without a pending VC update, still halts the
	 * RDI at the frame boundary and the test generator; nothing else
	 * below the TPG block changes. The snapshot sees the running state.
	 */
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_RDI_CTRL), 1);
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_ASSERT_EQ(test, t->count, 2);
	KUNIT_EXPECT_FALSE(test, t->seen[1].enable);
	KUNIT_EXPECT_EQ(test, t->seen[1].rdi_mask, BIT(0));
	KUNIT_EXPECT_EQ(test, t->seen[1].packets, 0x12345678);
	KUNIT_EXPECT_EQ(test, t->rdi_ctrl[1], 1);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_RDI_CTRL), 0);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_TPG_CTRL) & BIT(0), 0);
	KUNIT_EXPECT_TRUE(test, t->csid.phy.need_vc_update);
	writel_relaxed(1, (void *)before + SNAPSHOT_RDI_CTRL);
	writel_relaxed(1, t->csid.base + SNAPSHOT_RDI_CTRL);
	KUNIT_EXPECT_MEMEQ(test, before, (void *)t->csid.base, SNAPSHOT_TPG_CTRL);
}

static void csid_snapshot_restore_pix(void *data)
{
	camss_titan170_pix = *(bool *)data;
}

static void csid_snapshot_test_pix_stop_order(struct kunit *test)
{
	struct csid_snapshot_test *t = test->priv;
	bool *saved;

	saved = kunit_kmalloc(test, sizeof(*saved), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, saved);
	*saved = camss_titan170_pix;
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, csid_snapshot_restore_pix,
						     saved), 0);
	camss_titan170_pix = true;
	csid_snapshot_register(test);
	t->csid.phy.en_vc = BIT(3);
	t->csid.phy.need_vc_update = true;
	t->csid.testgen.enabled = true;
	t->csid.testgen.mode = CSID_PAYLOAD_MODE_INCREMENTING;
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, true), 0);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	KUNIT_EXPECT_TRUE(test, t->seen[0].enable);
	KUNIT_EXPECT_EQ(test, t->seen[0].rdi_mask, 0);
	KUNIT_EXPECT_EQ(test, t->ipp_ctrl[0], 1);
	KUNIT_ASSERT_FALSE(test, t->csid.phy.need_vc_update);
	writel_relaxed(0x12345678, t->csid.base + SNAPSHOT_IPP_CTRL);
	writel_relaxed(0xabcdef00, t->csid.base + SNAPSHOT_TPG_CFG0);

	/* PIX stop takes an early return after the hardware halt. */
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_ASSERT_EQ(test, t->count, 2);
	KUNIT_EXPECT_FALSE(test, t->seen[1].enable);
	KUNIT_EXPECT_EQ(test, t->seen[1].ports, BIT(3));
	KUNIT_EXPECT_EQ(test, t->seen[1].rdi_mask, 0);
	KUNIT_EXPECT_EQ(test, t->ipp_ctrl[1], 0x12345678);
	KUNIT_EXPECT_EQ(test, t->tpg_cfg0[1], 0xabcdef00);
	KUNIT_EXPECT_EQ(test, readl_relaxed(t->csid.base + SNAPSHOT_IPP_CTRL), 0);
	KUNIT_EXPECT_TRUE(test, t->csid.phy.need_vc_update);
}

static void csid_snapshot_test_failed_start(struct kunit *test)
{
	struct csid_snapshot_test *t = test->priv;

	csid_snapshot_register(test);
	t->csid.phy.need_vc_update = true;
	t->csid.phy.en_vc = BIT(0);
	t->csid.base = NULL;
	KUNIT_EXPECT_EQ(test, csid_set_stream(&t->csid.subdev, true), -ENOLINK);
	KUNIT_EXPECT_TRUE(test, t->csid.phy.need_vc_update);
	KUNIT_EXPECT_EQ(test, t->count, 0);
}

static void csid_snapshot_test_gates(struct kunit *test)
{
	struct csid_snapshot_test *t = test->priv;

	/* Any MMIO access would fault; disabled tracing must perform no reads. */
	t->csid.base = NULL;
	KUNIT_ASSERT_FALSE(test, trace_camss_csid_rx_snapshot_enabled());
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	csid_snapshot_register(test);
	t->resources.version = CAMSS_845;
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	t->resources.version = CAMSS_7150;
	t->subdev[1].csid.is_lite = true;
	KUNIT_ASSERT_EQ(test, csid_set_stream(&t->csid.subdev, false), 0);
	KUNIT_EXPECT_EQ(test, t->count, 0);
}

static struct kunit_case csid_snapshot_test_cases[] = {
	KUNIT_CASE(csid_snapshot_test_read_only),
	KUNIT_CASE(csid_snapshot_test_configured_stop_order),
	KUNIT_CASE(csid_snapshot_test_cached_rdi_stop),
	KUNIT_CASE(csid_snapshot_test_pix_stop_order),
	KUNIT_CASE(csid_snapshot_test_failed_start),
	KUNIT_CASE(csid_snapshot_test_gates),
	{}
};

static struct kunit_suite csid_snapshot_test_suite = {
	.name = "camss-csid-gen2-snapshot",
	.init = csid_snapshot_test_init,
	.test_cases = csid_snapshot_test_cases,
};

kunit_test_suite(csid_snapshot_test_suite);
