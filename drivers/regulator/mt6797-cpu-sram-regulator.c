// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 CPU SRAM LDO regulators
 *
 * The little (LL) and big (L) Cortex-A53 clusters and the CCI are fed from a
 * bank of eight on-SoC SRAM LDOs in the always-on infracfg block (INFRACFG_AO
 * at 0x10001000). The vendor CPU DVFS driver programs all eight to one voltage
 * and uses it as the Vsram rail that must stay at or above Vproc (the DA9214
 * buck A rail) during a frequency change (drivers/misc/mediatek/base/power/
 * mt6797/mt_cpufreq.c, set_cur_volt_sram_l()/get_cur_volt_sram_l()). Exposing
 * it as a regulator lets mediatek-cpufreq and mtk-cci-devfreq use it as the
 * "sram"/"mem" supply and do the usual Vsram/Vproc tracking, which is what
 * allows CPU OPPs above the fixed-LDO 1.09 V cap.
 *
 * Register layout (offsets from INFRACFG_AO):
 *   CTRL_0 0xf98  [7:0]  per-LDO enable, 0xff = all eight on
 *   CTRL_1 0xf9c  four LDO voltage fields, one per byte, value in [3:0]
 *   CTRL_2 0xfa0  four more LDO voltage fields, same layout
 * All eight fields carry the same value. The voltage code maps linearly as
 * 25 mV per step from 0.90 V at code 3 (vendor VOLT_TO_PMIC_VAL), so the
 * 1.00-1.20 V operating range the vendor allows (MIN/MAX_VSRAM_VOLT) is
 * codes 7..15.
 *
 * The Cortex-A72 cluster has a separate LDO inside the iDVFS block with the
 * same voltage code. The vendor kernel sets it with a secure firmware call
 * and reads it back with the firmware's secure register read (mt_idvfs.c,
 * BigiDVFSSRAMLDOSet()/BigiDVFSSRAMLDOGet()).
 */

#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/cpu.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>

#define MT6797_CPULDO_CTRL_0		0xf98
#define MT6797_CPULDO_CTRL_1		0xf9c
#define MT6797_CPULDO_CTRL_2		0xfa0

#define MT6797_CPULDO_EN_MASK		GENMASK(7, 0)
#define MT6797_CPULDO_VOLT_MASK		GENMASK(3, 0)
/*
 * One CTRL word packs four per-LDO VOLT fields, each in bits [3:0] of its byte.
 * Update only those fields; a full-word write would clobber the [7:4] nibbles.
 */
#define MT6797_CPULDO_VOLT_FIELDS_MASK	(MT6797_CPULDO_VOLT_MASK | \
					 (MT6797_CPULDO_VOLT_MASK << 8) | \
					 (MT6797_CPULDO_VOLT_MASK << 16) | \
					 (MT6797_CPULDO_VOLT_MASK << 24))

/* Voltage code 7 == 1.00 V, 25 mV per code, up to code 15 == 1.20 V. */
#define MT6797_CPULDO_MIN_SEL		7
#define MT6797_CPULDO_MIN_UV		1000000
#define MT6797_CPULDO_STEP_UV		25000
#define MT6797_CPULDO_N_VOLTAGES	9

static int mt6797_cpu_sram_set_voltage_sel(struct regulator_dev *rdev,
					   unsigned int sel)
{
	unsigned int code = sel + MT6797_CPULDO_MIN_SEL;
	unsigned int packed = code | (code << 8) | (code << 16) | (code << 24);
	int ret;

	ret = regmap_update_bits(rdev->regmap, MT6797_CPULDO_CTRL_1,
				 MT6797_CPULDO_VOLT_FIELDS_MASK, packed);
	if (ret)
		return ret;

	return regmap_update_bits(rdev->regmap, MT6797_CPULDO_CTRL_2,
				  MT6797_CPULDO_VOLT_FIELDS_MASK, packed);
}

static int mt6797_cpu_sram_get_voltage_sel(struct regulator_dev *rdev)
{
	unsigned int val, code;
	int ret;

	/*
	 * Only CTRL_1 is read: this driver and the vendor firmware always
	 * program the LDO fields of CTRL_1 and CTRL_2 in lockstep to the same
	 * code (see set_voltage_sel()), so CTRL_1 field 0 is representative.
	 */
	ret = regmap_read(rdev->regmap, MT6797_CPULDO_CTRL_1, &val);
	if (ret)
		return ret;

	code = val & MT6797_CPULDO_VOLT_MASK;
	/* The vendor maps code 0 to 1.05 V (get_cur_volt_sram_l); report it. */
	if (code == 0)
		return (1050000 - MT6797_CPULDO_MIN_UV) / MT6797_CPULDO_STEP_UV;
	/*
	 * Codes 1..6 are below this regulator's 1.00 V table minimum and can be
	 * left by the bootloader. The rail is always-on with a >= 1.15 V
	 * constraint, so get_voltage_sel() must return a valid selector or
	 * registration fails; report the nearest in-table value (selector 0,
	 * 1.00 V) and let the core raise the rail into its constraint.
	 */
	if (code < MT6797_CPULDO_MIN_SEL)
		return 0;

	return code - MT6797_CPULDO_MIN_SEL;
}

/*
 * Vendor mt_cpufreq.c, _calc_pmic_settle_time(): wait at least 25 us
 * after changing either supply. Vproc can have settled already, or
 * another consumer might be holding it constant.
 */
static int mt6797_sram_settle_time(struct regulator_dev *rdev, int old_uv, int new_uv)
{
	int slew;

	if (old_uv < 0)
		slew = (MT6797_CPULDO_N_VOLTAGES - 1) * MT6797_CPULDO_STEP_UV / 3125;
	else if (new_uv > old_uv)
		slew = DIV_ROUND_UP(new_uv - old_uv, 12500);
	else
		slew = (old_uv - new_uv) / 3125;

	return max(25, slew + 5);
}

static const struct regulator_ops mt6797_cpu_sram_ops = {
	.set_voltage_time	= mt6797_sram_settle_time,
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.set_voltage_sel	= mt6797_cpu_sram_set_voltage_sel,
	.get_voltage_sel	= mt6797_cpu_sram_get_voltage_sel,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
};

static const struct regulator_desc mt6797_cpu_sram_desc = {
	.name		= "vsram-cpu",
	.ops		= &mt6797_cpu_sram_ops,
	.type		= REGULATOR_VOLTAGE,
	.owner		= THIS_MODULE,
	.n_voltages	= MT6797_CPULDO_N_VOLTAGES,
	.min_uV		= MT6797_CPULDO_MIN_UV,
	.uV_step	= MT6797_CPULDO_STEP_UV,
	.enable_reg	= MT6797_CPULDO_CTRL_0,
	.enable_mask	= MT6797_CPULDO_EN_MASK,
	.enable_val	= MT6797_CPULDO_EN_MASK,
};

#define MT6797_SIP_BIG_SRAM_SET		MTK_SIP_SMC_CMD(0x3bf)
#define MT6797_SIP_SECURE_READ		MTK_SIP_SMC_CMD(0x35f)
#define MT6797_BIG_SRAM_LDO_PHYS	0x102222b0
/* The voltage the Cortex-A72 power-on sequence programs: 1.10 V. */
#define MT6797_BIG_SRAM_BOOT_SEL	4

/*
 * The LDO is part of the Cortex-A72 cluster's block, which is only known to be
 * powered while one of its CPUs is online; the vendor does not read it
 * otherwise. When it is powered up again the LDO is at BOOT_SEL, and cpufreq
 * goes there before it lets the cluster go.
 */
static bool mt6797_big_cluster_online(void)
{
	unsigned int cpu;

	for_each_online_cpu(cpu) {
		struct device_node *np __free(device_node) =
			of_get_cpu_node(cpu, NULL);

		if (of_device_is_compatible(np, "arm,cortex-a72"))
			return true;
	}

	return false;
}

static int mt6797_big_sram_set_voltage_sel(struct regulator_dev *rdev,
					   unsigned int sel)
{
	unsigned int uv = MT6797_CPULDO_MIN_UV + sel * MT6797_CPULDO_STEP_UV;
	struct arm_smccc_res res;

	if (!mt6797_big_cluster_online())
		return -ENODEV;

	/* The call takes the voltage in units of 10 uV. */
	arm_smccc_smc(MT6797_SIP_BIG_SRAM_SET, uv / 10, 0, 0, 0, 0, 0, 0, &res);

	return (s32)res.a0 < 0 ? -EIO : 0;
}

static int mt6797_big_sram_get_voltage_sel(struct regulator_dev *rdev)
{
	struct arm_smccc_res res;
	unsigned int code;

	if (!mt6797_big_cluster_online())
		return MT6797_BIG_SRAM_BOOT_SEL;

	arm_smccc_smc(MT6797_SIP_SECURE_READ, MT6797_BIG_SRAM_LDO_PHYS,
		      0, 0, 0, 0, 0, 0, &res);
	if ((s32)res.a0 < 0)
		return -EIO;

	code = res.a0 & MT6797_CPULDO_VOLT_MASK;
	/* Lower codes are under this table: let the core raise the rail. */
	if (code < MT6797_CPULDO_MIN_SEL)
		return 0;

	return code - MT6797_CPULDO_MIN_SEL;
}

static const struct regulator_ops mt6797_big_sram_ops = {
	.set_voltage_time	= mt6797_sram_settle_time,
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.set_voltage_sel	= mt6797_big_sram_set_voltage_sel,
	.get_voltage_sel	= mt6797_big_sram_get_voltage_sel,
};

static const struct regulator_desc mt6797_big_sram_desc = {
	.name		= "vsram-cpu-big",
	.ops		= &mt6797_big_sram_ops,
	.type		= REGULATOR_VOLTAGE,
	.owner		= THIS_MODULE,
	.n_voltages	= MT6797_CPULDO_N_VOLTAGES,
	.min_uV		= MT6797_CPULDO_MIN_UV,
	.uV_step	= MT6797_CPULDO_STEP_UV,
};

static int mt6797_cpu_sram_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct regulator_desc *desc = device_get_match_data(dev);
	struct device_node *np = dev->of_node;
	struct regulator_config config = { };
	struct regulator_dev *rdev;

	/* The Cortex-A53 bank is a child of infracfg and uses its registers. */
	if (desc == &mt6797_cpu_sram_desc) {
		config.regmap = syscon_node_to_regmap(dev->parent->of_node);
		if (IS_ERR(config.regmap))
			return dev_err_probe(dev, PTR_ERR(config.regmap),
					     "failed to get parent infracfg regmap\n");
	}

	config.dev = dev;
	config.of_node = np;
	config.init_data = of_get_regulator_init_data(dev, np, desc);

	rdev = devm_regulator_register(dev, desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register regulator\n");

	return 0;
}

static const struct of_device_id mt6797_cpu_sram_of_match[] = {
	{
		.compatible = "mediatek,mt6797-cpu-big-sram",
		.data = &mt6797_big_sram_desc,
	}, {
		.compatible = "mediatek,mt6797-cpu-sram",
		.data = &mt6797_cpu_sram_desc,
	},
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6797_cpu_sram_of_match);

static struct platform_driver mt6797_cpu_sram_driver = {
	.probe = mt6797_cpu_sram_probe,
	.driver = {
		.name = "mt6797-cpu-sram-regulator",
		.of_match_table = mt6797_cpu_sram_of_match,
		/* This is a live CPU rail; do not allow unbind. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mt6797_cpu_sram_driver);

MODULE_DESCRIPTION("MediaTek MT6797 CPU SRAM LDO regulators");
MODULE_LICENSE("GPL");
