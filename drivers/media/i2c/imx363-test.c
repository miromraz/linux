// SPDX-License-Identifier: GPL-2.0
/* Included by imx363.c to exercise its actual control implementation. */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

struct imx363_test_write {
	u16 address;
	u16 value;
	u8 bytes;
};

struct imx363_test_context {
	struct imx363 sensor;
	struct imx363_test_write writes[32];
	int errors[32];
	unsigned int num_writes;
};

static int imx363_test_bus_write(void *context, const void *data, size_t count)
{
	struct imx363_test_context *ctx = context;
	struct imx363_test_write *write;
	const u8 *bytes = data;
	unsigned int index = ctx->num_writes++;

	if (index >= ARRAY_SIZE(ctx->writes) || count < 3 || count > 4)
		return -EINVAL;

	write = &ctx->writes[index];
	write->address = get_unaligned_be16(bytes);
	write->bytes = count - 2;
	write->value = count == 4 ? get_unaligned_be16(bytes + 2) : bytes[2];

	return ctx->errors[index];
}

static int imx363_test_bus_read(void *context, const void *reg, size_t reg_size,
				void *val, size_t val_size)
{
	return -EOPNOTSUPP;
}

static const struct regmap_bus imx363_test_bus = {
	.write = imx363_test_bus_write,
	.read = imx363_test_bus_read,
	.reg_format_endian_default = REGMAP_ENDIAN_BIG,
};

static const struct regmap_config imx363_test_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0xffff,
	.cache_type = REGCACHE_NONE,
};

static void imx363_test_regmap_exit(void *map)
{
	regmap_exit(map);
}

static void imx363_test_controls_exit(void *sensor)
{
	imx363_free_controls(sensor);
}

static void imx363_test_power_exit(void *data)
{
	struct device *dev = data;

	pm_runtime_disable(dev);
	if (atomic_read(&dev->power.usage_count))
		pm_runtime_put_noidle(dev);
	pm_runtime_set_suspended(dev);
}

static int imx363_test_init(struct kunit *test)
{
	struct imx363_test_context *ctx;
	struct device *dev;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	test->priv = ctx;

	dev = kunit_device_register(test, "imx363-controls");
	if (IS_ERR(dev))
		return PTR_ERR(dev);

	ctx->sensor.regmap = regmap_init(dev, &imx363_test_bus, ctx,
					 &imx363_test_regmap_config);
	if (IS_ERR(ctx->sensor.regmap))
		return PTR_ERR(ctx->sensor.regmap);

	ret = kunit_add_action_or_reset(test, imx363_test_regmap_exit,
					ctx->sensor.regmap);
	if (ret)
		return ret;

	v4l2_subdev_init(&ctx->sensor.sd, &imx363_subdev_ops);
	ctx->sensor.sd.dev = dev;
	ctx->sensor.cur_mode = &supported_modes[0];
	ctx->sensor.link_freq_configs = link_freq_configs_24;
	ctx->sensor.link_freq_menu_items = link_freq_menu_items_24;
	ctx->sensor.link_freq_bitmap = BIT(IMX363_LINK_FREQ_669MHZ);
	ret = imx363_init_controls(&ctx->sensor);
	if (ret)
		return ret;
	ret = kunit_add_action_or_reset(test, imx363_test_controls_exit, &ctx->sensor);
	if (ret)
		return ret;

	ret = pm_runtime_set_active(dev);
	if (ret)
		return ret;
	pm_runtime_enable(dev);
	pm_runtime_get_noresume(dev);
	return kunit_add_action_or_reset(test, imx363_test_power_exit, dev);
}

static void imx363_test_expect_write(struct kunit *test, unsigned int index,
				     u16 address, u16 value, u8 bytes)
{
	struct imx363_test_context *ctx = test->priv;

	KUNIT_ASSERT_LT(test, index, ctx->num_writes);
	KUNIT_EXPECT_EQ(test, ctx->writes[index].address, address);
	KUNIT_EXPECT_EQ(test, ctx->writes[index].value, value);
	KUNIT_EXPECT_EQ(test, ctx->writes[index].bytes, bytes);
}

static void imx363_test_held_transaction(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	int ret;

	ret = imx363_update_exposure(&ctx->sensor, 0x1234, 0x0234, 0x0156, 0x0123);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 0, 0x0104, 1, 1);
	imx363_test_expect_write(test, 1, 0x0340, 0x1234, 2);
	imx363_test_expect_write(test, 2, 0x0202, 0x0234, 2);
	imx363_test_expect_write(test, 3, 0x0204, 0x0156, 2);
	imx363_test_expect_write(test, 4, 0x020e, 0x0123, 2);
	imx363_test_expect_write(test, 5, 0x0214, 0x0123, 2);
	imx363_test_expect_write(test, 6, 0x0210, 0x0123, 2);
	imx363_test_expect_write(test, 7, 0x0212, 0x0123, 2);
	imx363_test_expect_write(test, 8, 0x0104, 0, 1);
}

static void imx363_test_release_after_each_failure(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	unsigned int index;
	int ret;

	for (index = 0; index < 9; index++) {
		memset(ctx->errors, 0, sizeof(ctx->errors));
		ctx->num_writes = 0;
		ctx->errors[index] = -EIO;

		ret = imx363_update_exposure(&ctx->sensor, 3136, 1600, 0, 256);
		KUNIT_EXPECT_EQ_MSG(test, ret, -EIO, "transfer %u", index);
		KUNIT_ASSERT_EQ(test, ctx->num_writes, min(index + 2, 9U));
		imx363_test_expect_write(test, ctx->num_writes - 1, 0x0104, 0, 1);
	}
}

static void imx363_test_first_error_survives_release_failure(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	int ret;

	ctx->errors[2] = -EIO;
	ctx->errors[3] = -EREMOTEIO;
	ret = imx363_update_exposure(&ctx->sensor, 3136, 1600, 0, 256);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 4);
	imx363_test_expect_write(test, 3, 0x0104, 0, 1);
}

static void imx363_test_stock_gain_limits_unchanged(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	int ret;

	ret = imx363_update_exposure(&ctx->sensor, 65525, 65515, 448, 4096);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 1, 0x0340, 65525, 2);
	imx363_test_expect_write(test, 2, 0x0202, 65515, 2);
	imx363_test_expect_write(test, 3, 0x0204, 448, 2);
	imx363_test_expect_write(test, 4, 0x020e, 4096, 2);
}

static void imx363_test_ext_controls_one_transaction(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_ext_control controls[] = {
		{ .id = V4L2_CID_DIGITAL_GAIN, .value = 513 },
		{ .id = V4L2_CID_ANALOGUE_GAIN, .value = 256 },
		{ .id = V4L2_CID_EXPOSURE, .value = 1000 },
	};
	struct v4l2_ext_controls cs = {
		.count = ARRAY_SIZE(controls),
		.controls = controls,
	};
	int ret;

	ret = v4l2_s_ext_ctrls(NULL, &ctx->sensor.ctrl_handler, NULL, NULL, &cs);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 1, 0x0340, 3136, 2);
	imx363_test_expect_write(test, 2, 0x0202, 1000, 2);
	imx363_test_expect_write(test, 3, 0x0204, 256, 2);
	imx363_test_expect_write(test, 4, 0x020e, 513, 2);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->cur.val, 1000);
	KUNIT_EXPECT_EQ(test, ctx->sensor.analogue_gain->cur.val, 256);
	KUNIT_EXPECT_EQ(test, ctx->sensor.digital_gain->cur.val, 513);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->sensor.sd.dev->power.usage_count), 1);
}

static void imx363_test_vblank_clamp_coherent_transactions(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	int ret;

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 1000);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.exposure, 3800);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ctx->num_writes = 0;

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 112);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 18);
	/* Clamp exposure in the old frame before shortening the frame itself. */
	imx363_test_expect_write(test, 1, 0x0340, 4024, 2);
	imx363_test_expect_write(test, 2, 0x0202, 3126, 2);
	imx363_test_expect_write(test, 10, 0x0340, 3136, 2);
	imx363_test_expect_write(test, 11, 0x0202, 3126, 2);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->cur.val, 3126);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->maximum, 3126);
	KUNIT_EXPECT_EQ(test, ctx->sensor.vblank->cur.val, 112);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->sensor.sd.dev->power.usage_count), 1);
}

static void imx363_test_try_vblank_does_not_change_frame(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_ext_control control = { .id = V4L2_CID_VBLANK, .value = 1000 };
	struct v4l2_ext_controls cs = { .count = 1, .controls = &control };
	int ret;

	ret = v4l2_try_ext_ctrls(&ctx->sensor.ctrl_handler, NULL, NULL, &cs);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 0);
	KUNIT_ASSERT_EQ(test, ctx->sensor.vblank->val, 1000);
	KUNIT_ASSERT_EQ(test, ctx->sensor.vblank->cur.val, 112);

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.exposure, 1000);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 1, 0x0340, 3136, 2);
}

static void imx363_test_failed_vblank_does_not_change_frame(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	int ret;

	ctx->errors[1] = -EIO;
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 1000);
	KUNIT_ASSERT_EQ(test, ret, -EIO);
	KUNIT_ASSERT_EQ(test, ctx->sensor.vblank->cur.val, 112);
	memset(ctx->errors, 0, sizeof(ctx->errors));
	ctx->num_writes = 0;
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.exposure, 1000);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 1, 0x0340, 3136, 2);
}

static void imx363_test_nested_clamp_failure_propagates(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	int ret;

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 1000);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.exposure, 3800);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ctx->num_writes = 0;
	ctx->errors[2] = -EIO;

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 112);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 4);
	imx363_test_expect_write(test, 1, 0x0340, 4024, 2);
	imx363_test_expect_write(test, 3, 0x0104, 0, 1);
	KUNIT_EXPECT_EQ(test, ctx->sensor.vblank->cur.val, 1000);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->cur.val, 3800);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->sensor.sd.dev->power.usage_count), 1);
}

static void imx363_test_inactive_controls_only_update_cache(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct device *dev = ctx->sensor.sd.dev;
	int ret;

	pm_runtime_put_noidle(dev);
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 1000);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.analogue_gain, 128);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, ctx->num_writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->maximum, 4014);
	KUNIT_EXPECT_EQ(test, ctx->sensor.analogue_gain->cur.val, 128);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
}

static void imx363_test_disabled_pm_error_has_no_writes_or_put(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct device *dev = ctx->sensor.sd.dev;
	int ret;

	pm_runtime_disable(dev);
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.analogue_gain, 128);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->num_writes, 0);
	KUNIT_EXPECT_EQ(test, ctx->sensor.analogue_gain->cur.val, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 1);
}

static void imx363_test_mixed_controls_keep_separate_windows(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_ext_control controls[] = {
		{ .id = V4L2_CID_VBLANK, .value = 112 },
		{ .id = V4L2_CID_EXPOSURE, .value = 1000 },
		{ .id = V4L2_CID_ANALOGUE_GAIN, .value = 256 },
		{ .id = V4L2_CID_DIGITAL_GAIN, .value = 512 },
	};
	struct v4l2_ext_controls cs = {
		.count = ARRAY_SIZE(controls),
		.controls = controls,
	};
	int ret;

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 1000);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ret = v4l2_ctrl_s_ctrl(ctx->sensor.exposure, 3800);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ctx->num_writes = 0;

	ret = v4l2_s_ext_ctrls(NULL, &ctx->sensor.ctrl_handler, NULL, NULL, &cs);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 27);
	imx363_test_expect_write(test, 1, 0x0340, 4024, 2);
	imx363_test_expect_write(test, 2, 0x0202, 3126, 2);
	imx363_test_expect_write(test, 10, 0x0340, 3136, 2);
	imx363_test_expect_write(test, 11, 0x0202, 3126, 2);
	imx363_test_expect_write(test, 19, 0x0340, 3136, 2);
	imx363_test_expect_write(test, 20, 0x0202, 1000, 2);
	imx363_test_expect_write(test, 21, 0x0204, 256, 2);
	imx363_test_expect_write(test, 22, 0x020e, 512, 2);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->cur.val, 1000);
	KUNIT_EXPECT_EQ(test, ctx->sensor.analogue_gain->cur.val, 256);
	KUNIT_EXPECT_EQ(test, ctx->sensor.digital_gain->cur.val, 512);
}

static void imx363_test_binned_mode_range_and_frame(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_subdev_format format = {
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
		.format = { .width = 2016, .height = 1512 },
	};
	int ret;

	ret = imx363_set_pad_format(&ctx->sensor.sd, NULL, &format);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_PTR_EQ(test, ctx->sensor.cur_mode, &supported_modes[1]);
	ctx->num_writes = 0;

	ret = v4l2_ctrl_s_ctrl(ctx->sensor.vblank, 56);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 18);
	imx363_test_expect_write(test, 1, 0x0340, 3136, 2);
	imx363_test_expect_write(test, 2, 0x0202, 1558, 2);
	imx363_test_expect_write(test, 10, 0x0340, 1568, 2);
	imx363_test_expect_write(test, 11, 0x0202, 1558, 2);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->maximum, 1558);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->sensor.sd.dev->power.usage_count), 1);
}

static void imx363_test_other_controls_keep_own_sequence(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_ctrl *pattern;
	int ret;

	pattern = v4l2_ctrl_find(&ctx->sensor.ctrl_handler, V4L2_CID_TEST_PATTERN);
	KUNIT_ASSERT_NOT_NULL(test, pattern);
	ret = v4l2_ctrl_s_ctrl(pattern, 1);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 2);
	imx363_test_expect_write(test, 0, 0x780f, 0, 1);
	imx363_test_expect_write(test, 1, 0x0600, 1, 2);
}

static void imx363_test_control_path_preserves_native_gain_codes(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_ext_control controls[] = {
		{ .id = V4L2_CID_EXPOSURE, .value = 1000 },
		{ .id = V4L2_CID_ANALOGUE_GAIN, .value = 0 },
		{ .id = V4L2_CID_DIGITAL_GAIN, .value = 256 },
	};
	struct v4l2_ext_controls cs = {
		.count = ARRAY_SIZE(controls),
		.controls = controls,
	};
	unsigned int index;
	int ret;

	ret = v4l2_s_ext_ctrls(NULL, &ctx->sensor.ctrl_handler, NULL, NULL, &cs);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 3, 0x0204, 0, 2);
	for (index = 4; index < 8; index++)
		KUNIT_EXPECT_EQ(test, ctx->writes[index].value, 256);

	ctx->num_writes = 0;
	controls[1].value = 448;
	controls[2].value = 4096;
	ret = v4l2_s_ext_ctrls(NULL, &ctx->sensor.ctrl_handler, NULL, NULL, &cs);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 3, 0x0204, 448, 2);
	for (index = 4; index < 8; index++)
		KUNIT_EXPECT_EQ(test, ctx->writes[index].value, 4096);
}

static void imx363_test_cluster_failure_keeps_cached_values(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_ext_control controls[] = {
		{ .id = V4L2_CID_EXPOSURE, .value = 1000 },
		{ .id = V4L2_CID_ANALOGUE_GAIN, .value = 256 },
		{ .id = V4L2_CID_DIGITAL_GAIN, .value = 512 },
	};
	struct v4l2_ext_controls cs = {
		.count = ARRAY_SIZE(controls),
		.controls = controls,
	};
	int ret;

	ctx->errors[6] = -EIO;
	ret = v4l2_s_ext_ctrls(NULL, &ctx->sensor.ctrl_handler, NULL, NULL, &cs);
	KUNIT_EXPECT_EQ(test, ret, -EIO);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 8);
	imx363_test_expect_write(test, 7, 0x0104, 0, 1);
	KUNIT_EXPECT_EQ(test, ctx->sensor.exposure->cur.val, 1600);
	KUNIT_EXPECT_EQ(test, ctx->sensor.analogue_gain->cur.val, 0);
	KUNIT_EXPECT_EQ(test, ctx->sensor.digital_gain->cur.val, 256);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->sensor.sd.dev->power.usage_count), 1);
}

static void imx363_test_initial_exposure_range_matches_frame(struct kunit *test)
{
	struct imx363_test_context *ctx = test->priv;
	struct v4l2_control control = { .id = V4L2_CID_EXPOSURE, .value = 65515 };
	int ret;

	KUNIT_ASSERT_EQ(test, ctx->sensor.exposure->maximum, 3126);
	KUNIT_ASSERT_EQ(test, ctx->sensor.exposure->default_value, 1600);
	ret = v4l2_s_ctrl(NULL, &ctx->sensor.ctrl_handler, &control);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, control.value, 3126);
	KUNIT_EXPECT_EQ(test, v4l2_ctrl_g_ctrl(ctx->sensor.exposure), 3126);
	KUNIT_ASSERT_EQ(test, ctx->num_writes, 9);
	imx363_test_expect_write(test, 1, 0x0340, 3136, 2);
	imx363_test_expect_write(test, 2, 0x0202, 3126, 2);
}

static struct kunit_case imx363_control_test_cases[] = {
	KUNIT_CASE(imx363_test_held_transaction),
	KUNIT_CASE(imx363_test_release_after_each_failure),
	KUNIT_CASE(imx363_test_first_error_survives_release_failure),
	KUNIT_CASE(imx363_test_stock_gain_limits_unchanged),
	KUNIT_CASE(imx363_test_ext_controls_one_transaction),
	KUNIT_CASE(imx363_test_vblank_clamp_coherent_transactions),
	KUNIT_CASE(imx363_test_try_vblank_does_not_change_frame),
	KUNIT_CASE(imx363_test_failed_vblank_does_not_change_frame),
	KUNIT_CASE(imx363_test_nested_clamp_failure_propagates),
	KUNIT_CASE(imx363_test_inactive_controls_only_update_cache),
	KUNIT_CASE(imx363_test_disabled_pm_error_has_no_writes_or_put),
	KUNIT_CASE(imx363_test_mixed_controls_keep_separate_windows),
	KUNIT_CASE(imx363_test_binned_mode_range_and_frame),
	KUNIT_CASE(imx363_test_other_controls_keep_own_sequence),
	KUNIT_CASE(imx363_test_control_path_preserves_native_gain_codes),
	KUNIT_CASE(imx363_test_cluster_failure_keeps_cached_values),
	KUNIT_CASE(imx363_test_initial_exposure_range_matches_frame),
	{}
};

static struct kunit_suite imx363_control_test_suite = {
	.name = "imx363-controls",
	.init = imx363_test_init,
	.test_cases = imx363_control_test_cases,
};

kunit_test_suite(imx363_control_test_suite);
