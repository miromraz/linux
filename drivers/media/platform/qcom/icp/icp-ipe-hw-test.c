// SPDX-License-Identifier: GPL-2.0-only
/* Exercise the actual regmap reset helper; no physical power or DMA claims. */
#include <kunit/device.h>
#include <kunit/test.h>

struct ipe_hw_test_core {
	unsigned int writes, reads, fail_write, fail_read;
	u32 regs[(IPE_TOP_IRQ_CLEAR_CMD + 4) / 4];
	u32 trace_reg[32], trace_value[32];
	bool pending[2], never_done[2], stuck_clear[2];
	unsigned int resets[2], delays[2], remaining[2];
};

struct ipe_hw_test_context {
	struct icp_ipe_hw hw;
	struct ipe_hw_test_core core[ICP_IPE_NUM_CORES];
	int software_error[ICP_IPE_NUM_CORES];
	unsigned int software_calls[ICP_IPE_NUM_CORES];
};

static int ipe_hw_test_read(void *data, unsigned int reg, unsigned int *value)
{
	struct ipe_hw_test_core *core = data;
	unsigned int block;

	if (++core->reads == core->fail_read)
		return -EIO;
	if (reg == IPE_CDM_IRQ_STATUS || reg == IPE_TOP_IRQ_STATUS) {
		block = reg == IPE_TOP_IRQ_STATUS;
		if (core->pending[block] && !core->never_done[block]) {
			if (core->remaining[block]) {
				core->remaining[block]--;
			} else {
				core->regs[reg / 4] |= IPE_RESET_DONE;
				core->pending[block] = false;
			}
		}
	}
	*value = core->regs[reg / 4];
	return 0;
}

static int ipe_hw_test_write(void *data, unsigned int reg, unsigned int value)
{
	struct ipe_hw_test_core *core = data;
	unsigned int block, status;

	if (core->writes < ARRAY_SIZE(core->trace_reg)) {
		core->trace_reg[core->writes] = reg;
		core->trace_value[core->writes] = value;
	}
	if (++core->writes == core->fail_write)
		return -EIO;
	core->regs[reg / 4] = value;
	if (reg == IPE_CDM_IRQ_CLEAR_CMD || reg == IPE_TOP_IRQ_CLEAR_CMD) {
		block = reg == IPE_TOP_IRQ_CLEAR_CMD;
		status = block ? IPE_TOP_IRQ_STATUS : IPE_CDM_IRQ_STATUS;
		if (!core->stuck_clear[block])
			core->regs[status / 4] &= ~IPE_RESET_DONE;
	} else if (reg == IPE_CDM_RESET || reg == IPE_TOP_RESET) {
		block = reg == IPE_TOP_RESET;
		core->resets[block]++;
		core->remaining[block] = core->delays[block];
		core->pending[block] = true;
	}
	return 0;
}

static const struct regmap_bus ipe_hw_test_bus = {
	.reg_read = ipe_hw_test_read,
	.reg_write = ipe_hw_test_write,
};

static int ipe_hw_test_software_control(struct icp_ipe_hw *hw, unsigned int core)
{
	struct ipe_hw_test_context *ctx = container_of(hw, typeof(*ctx), hw);

	ctx->software_calls[core]++;
	return ctx->software_error[core];
}

static void ipe_hw_test_regmap_exit(void *map)
{
	regmap_exit(map);
}

static struct ipe_hw_test_context *ipe_hw_test_init(struct kunit *test)
{
	static const char * const names[] = { "ipe0", "ipe1" };
	struct regmap_config config = icp_ipe_regmap_config;
	struct ipe_hw_test_context *ctx;
	unsigned int core;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->hw.dev = kunit_device_register(test, "ipe-reset");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->hw.dev);
	mutex_init(&ctx->hw.lock);
	ctx->hw.num_cores = ICP_IPE_NUM_CORES;
	ctx->hw.software_control = ipe_hw_test_software_control;
	for (core = 0; core < ICP_IPE_NUM_CORES; core++) {
		config.name = names[core];
		ctx->hw.map[core] = regmap_init(ctx->hw.dev, &ipe_hw_test_bus,
					       &ctx->core[core], &config);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->hw.map[core]);
		ret = kunit_add_action_or_reset(test, ipe_hw_test_regmap_exit, ctx->hw.map[core]);
		KUNIT_ASSERT_EQ(test, ret, 0);
	}
	return ctx;
}

static void ipe_hw_one_core_stays_on_core0(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->hw.num_cores = 1;
	KUNIT_ASSERT_EQ(test, icp_ipe_hw_start(&ctx->hw, &result), 0);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 1);
	KUNIT_EXPECT_EQ(test, result.top_done, 1);
	KUNIT_EXPECT_EQ(test, ctx->core[1].writes, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_reset(&ctx->hw, BIT(1), &result), -EINVAL);
}

static void ipe_hw_start_resets_both_cores(struct kunit *test)
{
	static const u32 offsets[] = { 0x34, 0x38, 0x10, 0x34, 0x38,
		0x1014, 0x101c, 0x1008, 0x1014, 0x101c };
	static const u32 values[] = { 1, 1, 0xf, 1, 1, 1, 1, 3, 1, 1 };
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;
	unsigned int core, i;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	for (core = 0; core < ICP_IPE_NUM_CORES; core++) {
		ctx->core[core].regs[0x44 / 4] = 0x101;
		ctx->core[core].regs[0x100c / 4] = 0x101;
		ctx->core[core].delays[0] = 2;
		ctx->core[core].delays[1] = 3;
	}
	KUNIT_ASSERT_EQ(test, icp_ipe_hw_start(&ctx->hw, &result), 0);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 3);
	KUNIT_EXPECT_EQ(test, result.top_done, 3);
	for (core = 0; core < ICP_IPE_NUM_CORES; core++) {
		KUNIT_EXPECT_EQ(test, ctx->software_calls[core], 1);
		KUNIT_ASSERT_EQ(test, ctx->core[core].writes, ARRAY_SIZE(offsets));
		for (i = 0; i < ARRAY_SIZE(offsets); i++) {
			KUNIT_EXPECT_EQ(test, ctx->core[core].trace_reg[i], offsets[i]);
			KUNIT_EXPECT_EQ(test, ctx->core[core].trace_value[i], values[i]);
		}
		KUNIT_EXPECT_EQ(test, ctx->core[core].regs[0x44 / 4], 0x100);
		KUNIT_EXPECT_EQ(test, ctx->core[core].regs[0x100c / 4], 0x100);
	}
}

static void ipe_hw_selected_core_only(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_hw_reset(&ctx->hw, BIT(1), &result), 0);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 2);
	KUNIT_EXPECT_EQ(test, result.top_done, 2);
	KUNIT_EXPECT_EQ(test, ctx->software_calls[0], 0);
	KUNIT_EXPECT_EQ(test, ctx->core[0].reads, 0);
	KUNIT_EXPECT_EQ(test, ctx->core[0].writes, 0);
}

static void ipe_hw_invalid_mask_has_no_io(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result = { 99, 88 };

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_reset(&ctx->hw, 0, &result), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_reset(&ctx->hw, BIT(2), &result), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_start(&ctx->hw, NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_start(NULL, &result), -EINVAL);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 99);
	KUNIT_EXPECT_EQ(test, result.top_done, 88);
	KUNIT_EXPECT_EQ(test, ctx->software_calls[0], 0);
	KUNIT_EXPECT_EQ(test, ctx->core[0].writes, 0);
}

static void ipe_hw_ownership_failure_skips_core(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->software_error[0] = -EOPNOTSUPP;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_start(&ctx->hw, &result), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, ctx->core[0].writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->core[0].reads, 0);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 2);
	KUNIT_EXPECT_EQ(test, result.top_done, 2);
}

static void ipe_hw_real_genpd_requires_provider(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->hw.software_control = icp_ipe_software_control;
	ctx->hw.domain[0] = ctx->hw.dev;
	ctx->hw.domain[1] = ctx->hw.dev;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_start(&ctx->hw, &result), -ENODEV);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 0);
	KUNIT_EXPECT_EQ(test, result.top_done, 0);
	KUNIT_EXPECT_EQ(test, ctx->core[0].writes + ctx->core[1].writes, 0);
}

static void ipe_hw_cdm_timeout_still_attempts_top(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->core[0].never_done[0] = true;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_start(&ctx->hw, &result), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 2);
	KUNIT_EXPECT_EQ(test, result.top_done, 3);
	KUNIT_EXPECT_EQ(test, ctx->core[0].resets[1], 1);
}

static void ipe_hw_top_timeout_propagates(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->core[0].never_done[1] = true;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_stop(&ctx->hw, &result), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 3);
	KUNIT_EXPECT_EQ(test, result.top_done, 2);
}

static void ipe_hw_stale_done_is_not_completion(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->core[0].regs[IPE_CDM_IRQ_STATUS / 4] = 1;
	ctx->core[0].stuck_clear[0] = true;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_reset(&ctx->hw, BIT(0), &result), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, ctx->core[0].resets[0], 0);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 0);
	KUNIT_EXPECT_EQ(test, result.top_done, 1);
}

static void ipe_hw_write_errors_propagate(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;
	unsigned int failure;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	for (failure = 1; failure <= 10; failure++) {
		memset(&ctx->core[0], 0, sizeof(ctx->core[0]));
		ctx->core[0].fail_write = failure;
		KUNIT_EXPECT_EQ_MSG(test, icp_ipe_hw_reset(&ctx->hw, BIT(0), &result),
				    -EIO, "transfer %u", failure);
	}
}

static void ipe_hw_read_errors_propagate(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;
	unsigned int failure;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	for (failure = 1; failure <= 6; failure++) {
		memset(&ctx->core[0], 0, sizeof(ctx->core[0]));
		ctx->core[0].fail_read = failure;
		KUNIT_EXPECT_EQ_MSG(test, icp_ipe_hw_reset(&ctx->hw, BIT(0), &result),
				    -EIO, "read %u", failure);
	}
}

static void ipe_hw_first_failure_survives_second(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->core[0].fail_write = 1;
	ctx->core[0].never_done[1] = true;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_reset(&ctx->hw, BIT(0), &result), -EIO);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 0);
	KUNIT_EXPECT_EQ(test, result.top_done, 0);
}

static void ipe_hw_ack_scope_survives_clear_error(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->core[0].fail_write = 4;
	KUNIT_EXPECT_EQ(test, icp_ipe_hw_reset(&ctx->hw, BIT(0), &result), -EIO);
	KUNIT_EXPECT_EQ(test, result.cdm_done, 1);
	KUNIT_EXPECT_EQ(test, result.top_done, 1);
}

static void ipe_hw_repeated_start_stop_resets_again(struct kunit *test)
{
	struct ipe_hw_test_context *ctx = ipe_hw_test_init(test);
	struct icp_ipe_reset_result result;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_hw_start(&ctx->hw, &result), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_hw_stop(&ctx->hw, &result), 0);
	KUNIT_EXPECT_EQ(test, ctx->core[0].resets[0], 2);
	KUNIT_EXPECT_EQ(test, ctx->core[0].resets[1], 2);
	KUNIT_EXPECT_EQ(test, ctx->core[1].resets[0], 2);
	KUNIT_EXPECT_EQ(test, ctx->core[1].resets[1], 2);
}

static struct kunit_case ipe_hw_test_cases[] = {
	KUNIT_CASE(ipe_hw_one_core_stays_on_core0),
	KUNIT_CASE(ipe_hw_start_resets_both_cores),
	KUNIT_CASE(ipe_hw_selected_core_only),
	KUNIT_CASE(ipe_hw_invalid_mask_has_no_io),
	KUNIT_CASE(ipe_hw_ownership_failure_skips_core),
	KUNIT_CASE(ipe_hw_real_genpd_requires_provider),
	KUNIT_CASE(ipe_hw_cdm_timeout_still_attempts_top),
	KUNIT_CASE(ipe_hw_top_timeout_propagates),
	KUNIT_CASE(ipe_hw_stale_done_is_not_completion),
	KUNIT_CASE(ipe_hw_write_errors_propagate),
	KUNIT_CASE(ipe_hw_read_errors_propagate),
	KUNIT_CASE(ipe_hw_first_failure_survives_second),
	KUNIT_CASE(ipe_hw_ack_scope_survives_clear_error),
	KUNIT_CASE(ipe_hw_repeated_start_stop_resets_again),
	{}
};

static struct kunit_suite ipe_hw_test_suite = {
	.name = "qcom-icp-ipe-hw",
	.test_cases = ipe_hw_test_cases,
};
kunit_test_suite(ipe_hw_test_suite);
