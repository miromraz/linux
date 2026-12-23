// SPDX-License-Identifier: GPL-2.0-only
/*
 * Richtek RT5735 regulator driver
 *
 * The RT5735 contract in this driver is limited to the VSEL0 output used by
 * the MT6797 Gemini GPU. External-buck GPIO workarounds from downstream
 * kernels remain board-specific and are not part of this driver.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#if IS_REACHABLE(CONFIG_KUNIT)
#include <kunit/test.h>
#endif

#define RT5735_REG_PRODUCT_ID		0x03
#define RT5735_REG_VSEL0		0x11
#define RT5735_REG_PGOOD		0x12
#define RT5735_REG_TIME			0x13
#define RT5735_REG_COMMAND		0x14
#define RT5735_REG_LIMCONF		0x16

#define RT5735_PRODUCT_ID		0x10
#define RT5735_VSEL_MASK		GENMASK(6, 0)
#define RT5735_ENABLE_MASK		BIT(7)
#define RT5735_ACTIVE_DISCHARGE_MASK	BIT(4)
#define RT5735_DVSUP_MASK		GENMASK(4, 2)
#define RT5735_DVSUP_32MV_US		FIELD_PREP(RT5735_DVSUP_MASK, 6)
#define RT5735_DVSDOWN_MASK		GENMASK(2, 1)
#define RT5735_PWMSEL0_MASK		BIT(7)
#define RT5735_IOC_MASK			GENMASK(7, 6)
#define RT5735_TPWTH_MASK		GENMASK(5, 4)
#define RT5735_REARM_MASK		BIT(0)

/*
 * Vendor init values, not claimed chip reset values. LIMCONF selects DVS-down
 * code 0 (32 mV/us), IOC code 1, TPWTH code 2, and enables REARM.
 */
#define RT5735_LIMCONF_VENDOR_INIT \
	(FIELD_PREP(RT5735_IOC_MASK, 1) | FIELD_PREP(RT5735_TPWTH_MASK, 2) | \
	 FIELD_PREP(RT5735_REARM_MASK, 1))

#define RT5735_MIN_UV			600000
#define RT5735_STEP_UV			6250
#define RT5735_N_VOLTAGES		128

static int rt5735_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	return regmap_update_bits(rdev->regmap, RT5735_REG_COMMAND,
				  RT5735_PWMSEL0_MASK,
				  mode == REGULATOR_MODE_FAST ?
				  RT5735_PWMSEL0_MASK : 0);
}

static unsigned int rt5735_get_mode(struct regulator_dev *rdev)
{
	unsigned int val;

	if (regmap_read(rdev->regmap, RT5735_REG_COMMAND, &val))
		return REGULATOR_MODE_INVALID;

	return val & RT5735_PWMSEL0_MASK ? REGULATOR_MODE_FAST :
					   REGULATOR_MODE_NORMAL;
}

static unsigned int rt5735_of_map_mode(unsigned int mode)
{
	switch (mode) {
	case 0:
		return REGULATOR_MODE_NORMAL;
	case 1:
		return REGULATOR_MODE_FAST;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static const struct regulator_ops rt5735_regulator_ops = {
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.set_mode = rt5735_set_mode,
	.get_mode = rt5735_get_mode,
	.set_active_discharge = regulator_set_active_discharge_regmap,
};

static const struct regulator_desc rt5735_regulator_desc = {
	.name = "rt5735-vsel0",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &rt5735_regulator_ops,
	.min_uV = RT5735_MIN_UV,
	.uV_step = RT5735_STEP_UV,
	.n_voltages = RT5735_N_VOLTAGES,
	.vsel_reg = RT5735_REG_VSEL0,
	.vsel_mask = RT5735_VSEL_MASK,
	.enable_reg = RT5735_REG_VSEL0,
	.enable_mask = RT5735_ENABLE_MASK,
	.active_discharge_reg = RT5735_REG_PGOOD,
	.active_discharge_mask = RT5735_ACTIVE_DISCHARGE_MASK,
	.active_discharge_on = RT5735_ACTIVE_DISCHARGE_MASK,
	.of_map_mode = rt5735_of_map_mode,
};

static const struct regmap_config rt5735_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x16,
};

static int rt5735_probe(struct i2c_client *client)
{
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	struct regmap *regmap;
	unsigned int product_id;
	int ret;

	regmap = devm_regmap_init_i2c(client, &rt5735_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(&client->dev, PTR_ERR(regmap),
				     "failed to initialize regmap\n");

	ret = regmap_read(regmap, RT5735_REG_PRODUCT_ID, &product_id);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to read product ID\n");

	if (product_id != RT5735_PRODUCT_ID)
		return dev_err_probe(&client->dev, -ENODEV,
				     "unexpected product ID 0x%02x\n", product_id);

	/*
	 * Program DVSUP code 6, one of the vendor's two 32 mV/us encodings,
	 * matching its init value (TIME = 0x19). The board keeps the vendor
	 * settling contract by describing regulator-ramp-delay as 32000 uV/us;
	 * the regulator core then waits for every upward selector change.
	 */
	ret = regmap_update_bits(regmap, RT5735_REG_TIME, RT5735_DVSUP_MASK,
				 RT5735_DVSUP_32MV_US);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to program DVS up-slew\n");

	ret = regmap_write(regmap, RT5735_REG_LIMCONF,
			   RT5735_LIMCONF_VENDOR_INIT);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to program DVS down-slew and protection\n");

	config.dev = &client->dev;
	config.of_node = dev_of_node(&client->dev);
	config.regmap = regmap;
	config.init_data = of_get_regulator_init_data(&client->dev,
							config.of_node,
							&rt5735_regulator_desc);

	rdev = devm_regulator_register(&client->dev, &rt5735_regulator_desc,
					       &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&client->dev, PTR_ERR(rdev),
				     "failed to register regulator\n");

	return 0;
}

static const struct of_device_id rt5735_of_match[] = {
	{ .compatible = "richtek,rt5735" },
	{ }
};
MODULE_DEVICE_TABLE(of, rt5735_of_match);

static const struct i2c_device_id rt5735_i2c_ids[] = {
	{ "rt5735", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rt5735_i2c_ids);

static struct i2c_driver rt5735_driver = {
	.driver = {
		.name = "rt5735-regulator",
		.of_match_table = rt5735_of_match,
	},
	.probe = rt5735_probe,
	.id_table = rt5735_i2c_ids,
};
module_i2c_driver(rt5735_driver);

MODULE_AUTHOR("Gemini PDA mainline contributors");
MODULE_DESCRIPTION("Richtek RT5735 VSEL0 regulator driver");
MODULE_LICENSE("GPL");

#if IS_REACHABLE(CONFIG_KUNIT)
static const u8 rt5735_test_dvs_up_mv_us[] = {
	64, 16, 32, 8, 4, 4, 32, 8,
};

static const u8 rt5735_test_dvs_down_mv_us[] = {
	32, 4, 8, 16,
};

static void rt5735_test_vendor_init_fields(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, FIELD_GET(RT5735_DVSUP_MASK, 0x19), 6);
	KUNIT_EXPECT_EQ(test, RT5735_DVSUP_32MV_US, 0x18);
	KUNIT_EXPECT_EQ(test, RT5735_LIMCONF_VENDOR_INIT, 0x61);
	KUNIT_EXPECT_EQ(test,
			FIELD_GET(RT5735_DVSDOWN_MASK,
				  RT5735_LIMCONF_VENDOR_INIT), 0);
	KUNIT_EXPECT_EQ(test,
			FIELD_GET(RT5735_IOC_MASK,
				  RT5735_LIMCONF_VENDOR_INIT), 1);
	KUNIT_EXPECT_EQ(test,
			FIELD_GET(RT5735_TPWTH_MASK,
				  RT5735_LIMCONF_VENDOR_INIT), 2);
	KUNIT_EXPECT_EQ(test,
			FIELD_GET(RT5735_REARM_MASK,
				  RT5735_LIMCONF_VENDOR_INIT), 1);
	KUNIT_EXPECT_EQ(test,
			RT5735_MIN_UV +
			(RT5735_N_VOLTAGES - 1) * RT5735_STEP_UV,
			1393750);
}

static void rt5735_test_vendor_slew_decoding(struct kunit *test)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rt5735_test_dvs_up_mv_us); i++) {
		u32 time = FIELD_PREP(RT5735_DVSUP_MASK, i);

		KUNIT_EXPECT_EQ_MSG(test,
				    rt5735_test_dvs_up_mv_us[
					    FIELD_GET(RT5735_DVSUP_MASK, time)],
				    rt5735_test_dvs_up_mv_us[i],
				    "DVSUP code %u", i);
	}

	for (i = 0; i < ARRAY_SIZE(rt5735_test_dvs_down_mv_us); i++) {
		u32 limconf = FIELD_PREP(RT5735_DVSDOWN_MASK, i);

		KUNIT_EXPECT_EQ_MSG(test,
				    rt5735_test_dvs_down_mv_us[
					    FIELD_GET(RT5735_DVSDOWN_MASK, limconf)],
				    rt5735_test_dvs_down_mv_us[i],
				    "DVSDOWN code %u", i);
	}
}

static void rt5735_test_upward_settle_math(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, DIV_ROUND_UP(RT5735_STEP_UV, 32000), 1);
	KUNIT_EXPECT_EQ(test, DIV_ROUND_UP(47 * RT5735_STEP_UV, 32000), 10);
}

static struct kunit_case rt5735_test_cases[] = {
	KUNIT_CASE(rt5735_test_vendor_init_fields),
	KUNIT_CASE(rt5735_test_vendor_slew_decoding),
	KUNIT_CASE(rt5735_test_upward_settle_math),
	{}
};

static struct kunit_suite rt5735_test_suite = {
	.name = "rt5735-regulator",
	.test_cases = rt5735_test_cases,
};
kunit_test_suite(rt5735_test_suite);
#endif
