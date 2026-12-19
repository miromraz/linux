// SPDX-License-Identifier: GPL-2.0
/* The real table programmer and trace callbacks over RAM-backed MMIO. */
#include <kunit/test.h>

#define CSIPHY_DIAG_REGISTER_BYTES 0x1000

/* Independent normal-mode sunfish v1.2 source fixture, not a second table. */
static const struct {
	u16 offset;
	u32 original;
	u32 stock;
} csiphy_diag_changes[] = {
	{ 0x0900, 0x0f, 0x06 },
	{ 0x0908, 0x06, 0x07 },
	{ 0x0c88, 0x06, 0x14 },
	{ 0x0a00, 0x0f, 0x0b },
	{ 0x0a08, 0x06, 0x01 },
	{ 0x0b00, 0x0f, 0x01 },
	{ 0x0b08, 0x06, 0x03 },
	{ 0x0c00, 0x0f, 0x0e },
	{ 0x0c08, 0x06, 0x1d },
};

static const u16 csiphy_diag_aux_offsets[] = {
	0x0900, 0x0908, 0x0c80, 0x0c88, 0x0a00,
	0x0a08, 0x0b00, 0x0b08, 0x0c00, 0x0c08,
};
static const u16 csiphy_diag_settle_offsets[] = { 0x0008, 0x0708, 0x0208, 0x0408, 0x0608 };

struct csiphy_diag_test {
	struct camss camss;
	struct camss_resources resources;
	struct csiphy_device csiphy;
	struct csiphy_device_regs regs;
	struct csiphy_csi2_cfg csi2;
	struct csiphy_lane lanes[4];
	u32 *registers;
	struct csiphy_sm7150_config_snapshot seen[4];
	bool final_masks[4];
	bool actual_readback[4];
	bool flip_request;
	bool request_before;
	bool err_irq_before;
	int settle_before;
	unsigned int count;
};

static void csiphy_diag_restore(void *data)
{
	struct csiphy_diag_test *t = data;

	WRITE_ONCE(sm7150_phy_stock_aux, t->request_before);
	WRITE_ONCE(sm7150_phy_err_irq, t->err_irq_before);
	WRITE_ONCE(sm7150_phy_settle, t->settle_before);
}

static int csiphy_diag_init(struct kunit *test)
{
	struct csiphy_diag_test *t;
	unsigned int i;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	t->request_before = READ_ONCE(sm7150_phy_stock_aux);
	t->err_irq_before = READ_ONCE(sm7150_phy_err_irq);
	t->settle_before = READ_ONCE(sm7150_phy_settle);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, csiphy_diag_restore, t), 0);
	WRITE_ONCE(sm7150_phy_stock_aux, false);
	WRITE_ONCE(sm7150_phy_err_irq, false);
	WRITE_ONCE(sm7150_phy_settle, -1);
	t->resources.version = CAMSS_7150;
	t->camss.res = &t->resources;
	t->csiphy.camss = &t->camss;
	t->csiphy.id = 2;
	t->csiphy.regs = &t->regs;
	spin_lock_init(&t->csiphy.err.lock);
	t->csiphy.timer_clk_rate = 300000000;
	t->csiphy.cfg.csi2 = &t->csi2;
	t->csi2.lane_cfg.num_data = ARRAY_SIZE(t->lanes);
	t->csi2.lane_cfg.data = t->lanes;
	for (i = 0; i < ARRAY_SIZE(t->lanes); i++)
		t->lanes[i].pos = i;
	t->regs.offset = 0x800;
	t->regs.common_status_offset = 0xb0;
	t->regs.lane_regs = lane_regs_sm7150;
	t->regs.lane_array_size = ARRAY_SIZE(lane_regs_sm7150);
	t->registers = kunit_kmalloc(test, CSIPHY_DIAG_REGISTER_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t->registers);
	t->csiphy.base = (void __iomem *)t->registers;
	return 0;
}

static void csiphy_diag_request(struct kunit *test, bool stock)
{
	const struct kernel_param parameter = { .arg = &sm7150_phy_stock_aux };
	int ret;

	kernel_param_lock(THIS_MODULE);
	ret = param_set_bool(stock ? "1" : "0", &parameter);
	kernel_param_unlock(THIS_MODULE);
	KUNIT_ASSERT_EQ(test, ret, 0);
}

static void csiphy_diag_seed(struct csiphy_diag_test *t)
{
	unsigned int i;

	for (i = 0; i < CSIPHY_DIAG_REGISTER_BYTES / sizeof(u32); i++)
		t->registers[i] = 0x99000000 + i * sizeof(u32);
}

static void csiphy_diag_enable(struct csiphy_diag_test *t)
{
	csiphy_ops_3ph_1_0.lanes_enable(&t->csiphy, &t->csiphy.cfg, 669000000,
				       csiphy_get_lane_mask(&t->csi2.lane_cfg));
}

static void csiphy_diag_probe(void *data, const struct csiphy_sm7150_config_snapshot *s)
{
	struct csiphy_diag_test *t = data;
	unsigned int i = t->count++, j;

	if (i >= ARRAY_SIZE(t->seen))
		return;
	t->seen[i] = *s;
	t->final_masks[i] = true;
	for (j = 0; j < 11; j++)
		if (readl(t->csiphy.base + 0x82c + 4 * j))
			t->final_masks[i] = false;
	t->actual_readback[i] = true;
	for (j = 0; j < ARRAY_SIZE(csiphy_diag_aux_offsets); j++)
		if (s->aux[j] != readl(t->csiphy.base + csiphy_diag_aux_offsets[j]))
			t->actual_readback[i] = false;
	for (j = 0; j < ARRAY_SIZE(csiphy_diag_settle_offsets); j++)
		if (s->settle[j] != readl(t->csiphy.base + csiphy_diag_settle_offsets[j]))
			t->actual_readback[i] = false;
	if (t->flip_request) {
		WRITE_ONCE(sm7150_phy_stock_aux, !s->stock_aux);
		t->flip_request = false;
	}
}

static void csiphy_diag_unprobe(void *data)
{
	unregister_trace_camss_csiphy_sm7150_config(csiphy_diag_probe, data);
	tracepoint_synchronize_unregister();
}

static void csiphy_diag_register(struct kunit *test)
{
	int ret;

	if (!IS_ENABLED(CONFIG_TRACEPOINTS))
		kunit_skip(test, "tracepoint support unavailable");
	ret = register_trace_camss_csiphy_sm7150_config(csiphy_diag_probe, test->priv);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, csiphy_diag_unprobe,
						     test->priv), 0);
	KUNIT_ASSERT_TRUE(test, trace_camss_csiphy_sm7150_config_enabled());
}

static void csiphy_diag_expect_profile(struct kunit *test, bool stock)
{
	struct csiphy_diag_test *t = test->priv;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(csiphy_diag_changes); i++)
		KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + csiphy_diag_changes[i].offset),
				stock ? csiphy_diag_changes[i].stock : csiphy_diag_changes[i].original);
	KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + 0x0c80), 0x0f);
}

static void csiphy_diag_profiles(struct kunit *test)
{
	struct csiphy_diag_test *t = test->priv;
	u32 *expected;
	unsigned int i;

	csiphy_diag_seed(t);
	csiphy_diag_enable(t);
	csiphy_diag_expect_profile(test, false);
	expected = kunit_kmalloc(test, CSIPHY_DIAG_REGISTER_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, expected);
	memcpy(expected, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
	for (i = 0; i < ARRAY_SIZE(csiphy_diag_changes); i++)
		expected[csiphy_diag_changes[i].offset / sizeof(u32)] = csiphy_diag_changes[i].stock;

	csiphy_diag_request(test, true);
	csiphy_diag_seed(t);
	csiphy_diag_enable(t);
	csiphy_diag_expect_profile(test, true);
	/* The full register image may differ only at the nine independent offsets. */
	KUNIT_EXPECT_MEMEQ(test, expected, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
	for (i = 0; i < ARRAY_SIZE(csiphy_diag_settle_offsets); i++)
		KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + csiphy_diag_settle_offsets[i]), 0x14);
	KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + 0x065c), 0xc0);
	KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + 0x0660), 0x0d);
	KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + 0x06c4), 0x990006c4);
	KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + 0x0628), 0);
}

static void csiphy_diag_next_start(struct kunit *test)
{
	struct csiphy_diag_test *t = test->priv;
	void *before;
	unsigned int i;

	csiphy_diag_register(test);
	csiphy_diag_seed(t);
	/* A late request change must not change the selection reported for this start. */
	t->flip_request = true;
	csiphy_diag_enable(t);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	KUNIT_EXPECT_FALSE(test, t->seen[0].stock_aux);
	KUNIT_EXPECT_TRUE(test, READ_ONCE(sm7150_phy_stock_aux));
	csiphy_diag_expect_profile(test, false);
	before = kunit_kmalloc(test, CSIPHY_DIAG_REGISTER_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);

	for (i = 1; i < 4; i++) {
		memcpy(before, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
		csiphy_diag_request(test, i % 2);
		KUNIT_EXPECT_MEMEQ(test, before, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
		csiphy_ops_3ph_1_0.lanes_disable(&t->csiphy, &t->csiphy.cfg);
		csiphy_diag_enable(t);
		csiphy_diag_expect_profile(test, i % 2);
		KUNIT_ASSERT_EQ(test, t->count, i + 1);
		KUNIT_EXPECT_EQ(test, t->seen[i].stock_aux, (bool)(i % 2));
	}
}

static void csiphy_diag_captured_choice(struct kunit *test)
{
	struct csiphy_diag_test *t = test->priv;
	unsigned int i;

	/* Exercise the real table walk with the next request opposite to its latch. */
	csiphy_diag_request(test, false);
	csiphy_diag_seed(t);
	csiphy_gen2_config_lanes(&t->csiphy, 0x31, true);
	csiphy_diag_expect_profile(test, true);
	csiphy_diag_request(test, true);
	csiphy_gen2_config_lanes(&t->csiphy, 0x31, false);
	csiphy_diag_expect_profile(test, false);
	for (i = 0; i < ARRAY_SIZE(csiphy_diag_settle_offsets); i++)
		KUNIT_EXPECT_EQ(test, readl(t->csiphy.base + csiphy_diag_settle_offsets[i]), 0x31);
}

static void csiphy_diag_exclusions(struct kunit *test)
{
	struct csiphy_diag_test *t = test->priv;
	void *before;
	unsigned int i;

	csiphy_diag_register(test);
	before = kunit_kmalloc(test, CSIPHY_DIAG_REGISTER_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);
	for (i = 0; i < 2; i++) {
		if (!i) {
			t->csiphy.cfg.combo_mode = 1;
		} else {
			t->csiphy.cfg.combo_mode = 0;
			t->resources.version = CAMSS_845;
			t->regs.lane_regs = lane_regs_sdm845;
			t->regs.lane_array_size = ARRAY_SIZE(lane_regs_sdm845);
		}
		csiphy_diag_request(test, false);
		csiphy_diag_seed(t);
		csiphy_diag_enable(t);
		memcpy(before, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
		csiphy_diag_request(test, true);
		csiphy_diag_seed(t);
		csiphy_diag_enable(t);
		KUNIT_EXPECT_MEMEQ(test, before, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
		KUNIT_EXPECT_EQ(test, t->count, 0);
	}
}

static void csiphy_diag_readback(struct kunit *test)
{
	struct csiphy_diag_test *t = test->priv;
	struct csiphy_sm7150_config_snapshot *s = &t->seen[0];
	void *before;
	unsigned int i;

	csiphy_diag_register(test);
	csiphy_diag_seed(t);
	before = kunit_kmalloc(test, CSIPHY_DIAG_REGISTER_BYTES, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, before);
	memcpy(before, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
	csiphy_sm7150_trace_config(&t->csiphy, &t->csiphy.cfg, 669000000, 0x8f, false);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	KUNIT_EXPECT_MEMEQ(test, before, t->registers, CSIPHY_DIAG_REGISTER_BYTES);
	KUNIT_EXPECT_TRUE(test, t->actual_readback[0]);
	KUNIT_EXPECT_EQ(test, s->csiphy, 2);
	KUNIT_EXPECT_FALSE(test, s->stock_aux);
	KUNIT_EXPECT_EQ(test, s->lane_mask, 0x8f);
	KUNIT_EXPECT_EQ(test, s->link_freq, 669000000);
	KUNIT_EXPECT_EQ(test, s->timer_hz, 300000000);
	for (i = 0; i < ARRAY_SIZE(csiphy_diag_aux_offsets); i++)
		KUNIT_EXPECT_EQ(test, s->aux[i], 0x99000000 + csiphy_diag_aux_offsets[i]);
	for (i = 0; i < ARRAY_SIZE(csiphy_diag_settle_offsets); i++)
		KUNIT_EXPECT_EQ(test, s->settle[i], 0x99000000 + csiphy_diag_settle_offsets[i]);
}

static void csiphy_diag_final_snapshot(struct kunit *test)
{
	struct csiphy_diag_test *t = test->priv;
	unsigned int i;

	csiphy_diag_register(test);
	csiphy_diag_request(test, true);
	csiphy_diag_seed(t);
	csiphy_diag_enable(t);
	KUNIT_ASSERT_EQ(test, t->count, 1);
	KUNIT_EXPECT_TRUE(test, t->seen[0].stock_aux);
	KUNIT_EXPECT_TRUE(test, t->final_masks[0]);
	KUNIT_EXPECT_TRUE(test, t->actual_readback[0]);
	KUNIT_EXPECT_EQ(test, t->seen[0].aux[2], 0x0f);
	KUNIT_EXPECT_EQ(test, t->seen[0].aux[9], 0x1d);
	for (i = 0; i < ARRAY_SIZE(t->seen[0].settle); i++)
		KUNIT_EXPECT_EQ(test, t->seen[0].settle[i], 0x14);
}

static struct kunit_case csiphy_diag_cases[] = {
	KUNIT_CASE(csiphy_diag_profiles),
	KUNIT_CASE(csiphy_diag_next_start),
	KUNIT_CASE(csiphy_diag_captured_choice),
	KUNIT_CASE(csiphy_diag_exclusions),
	KUNIT_CASE(csiphy_diag_readback),
	KUNIT_CASE(csiphy_diag_final_snapshot),
	{}
};

static struct kunit_suite csiphy_diag_suite = {
	.name = "qcom-camss-sm7150-phy",
	.init = csiphy_diag_init,
	.test_cases = csiphy_diag_cases,
};

kunit_test_suite(csiphy_diag_suite);
