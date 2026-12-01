// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 Cortex-A72 ("big"/CL2) cluster hotplug sequencing
 *
 * The stock MT6797 BL31 (TF-A v1.0 fork) splits CPU_OFF of a Cortex-A72 core:
 * the dying core only flushes its caches and enters WFI, and the physical
 * power-off runs on the control CPU inside PSCI AFFINITY_INFO. That routine
 * first polls the SPM CPU_IDLE_STA2 STANDBYWFI bit of the target core with no
 * timeout, and for the last core also powers the whole cluster down (isolation
 * set, MP2_CPUSYS reset asserted). Its CPU_ON path does not undo the latter;
 * the stock 3.18 kernel does that before CPU_ON (cpu_power_on_buck()) and
 * disables the MP2 synchronous DCM before AFFINITY_INFO of the last core.
 *
 * Unless psci_allow_broken_cpu_off=0, this driver provides those kernel-side
 * steps:
 *
 *  - before AFFINITY_INFO: wait, bounded, for the core's STANDBYWFI so the
 *    firmware poll cannot spin forever with interrupts masked, then for the
 *    last core turn the MP2 synchronous DCM off (stock cpu_psci_cpu_kill()).
 *  - before CPU_ON of the first core into a powered-off cluster: the stock
 *    cpu_power_on_buck() sequence (MP2_CPUSYS reset release, PWRAP-SPI reset
 *    latch around the buck B enable and the isolation release, B SRAM LDO).
 *  - after CPU_ON of that core, on the core itself: the MP2 synchronous DCM
 *    configuration U-Boot applies at boot. The stock kernel does this after
 *    CPU_ON as well (psci.c, only for the first A72 into an empty cluster);
 *    MCUCFG2 reads back 0 while the cluster is off, so a write before
 *    CPU_ON would likely be lost.
 *
 * Only CPU8 (core 0 of the cluster) first into a powered-off cluster has been
 * tested, and the stock hotplug policy always starts with it, so onlining
 * CPU9 first is refused with -EBUSY.
 *
 * Buck B is enabled once and left on; the stock kernel also turns it and the
 * SRAM LDO off after the last core, which is not needed for correctness.
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/seq_file.h>

#include <asm/cputype.h>
#include <asm/smp.h>
#include <asm/smp_plat.h>

#define MT6797_CL2_AFF1			2	/* cpu@200, cpu@201 */

/* iDVFS SIP call (vendor mt_idvfs.h); argument in units of 10 uV. */
#define MTK_SIP_IDVFS_SRAMLDOSET	0xC20003BFUL
#define MT6797_CL2_SRAM_LDO_10UV	110000

/* SPM (syscon@10006000) registers, vendor mt_spm_reg_mt6797.h names. */
#define SPM_CPU_IDLE_STA2		0x178
#define SPM_CPU_PWR_STATUS		0x188
#define SPM_CPU_PWR_STATUS_2ND		0x18c
#define MP2_CPU_STANDBYWFI(n)		BIT(10 + (n))
#define SPM_MP2_CPUSYS_PWR_CON		0x218
#define MP2_CPUTOP_PWR_RST_B		BIT(0)
#define MP2_CPUTOP_PWR_ON		BIT(2)
#define SPM_MP2_CPU0_PWR_CON		0x240
#define SPM_MP2_CPU1_PWR_CON		0x244
#define SPM_CPU_EXT_BUCK_ISO		0x290
#define CPU_EXT_BUCK_ISO_MP2		GENMASK(1, 0)

/* MCUCFG2 window (base 0x10222000). */
#define IDVFS_ARMPLL_CON0		0x4a0
#define MCUCFG_SYNC_DCM_MP2		0x274
#define SYNC_DCM_MP2_MASK		GENMASK(6, 0)
#define SYNC_DCM_MP2_ON			BIT(0)
#define SYNC_DCM_MP2_TOG		BIT(1)
#define SYNC_DCM_MP2_DIV_SEL4		(0x3 << 2)

#define CL2_WFI_TIMEOUT_US		100000

struct mt6797_cl2 {
	struct device *dev;
	struct regmap *spm;
	void __iomem *mcucfg;
	struct reset_control *pwrap_rst;
	struct regulator *vproc;
	bool vproc_on;
	bool repowered;		/* cluster re-powered, sync DCM still to enable */
};

static struct mt6797_cl2 *mt6797_cl2;

static bool mt6797_cl2_cpu(unsigned int cpu)
{
	return MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) == MT6797_CL2_AFF1;
}

static bool mt6797_cl2_any_online(void)
{
	unsigned int cpu;

	for_each_online_cpu(cpu)
		if (mt6797_cl2_cpu(cpu))
			return true;

	return false;
}

/* Vendor dcm_mcusys_mp2_sync_dcm(): set the field with TOG high, then low. */
static void mt6797_cl2_sync_dcm(struct mt6797_cl2 *cl2, bool on)
{
	u32 val = readl(cl2->mcucfg + MCUCFG_SYNC_DCM_MP2) & ~SYNC_DCM_MP2_MASK;

	if (on)
		val |= SYNC_DCM_MP2_ON | SYNC_DCM_MP2_DIV_SEL4;
	writel(val | SYNC_DCM_MP2_TOG, cl2->mcucfg + MCUCFG_SYNC_DCM_MP2);
	writel(val, cl2->mcucfg + MCUCFG_SYNC_DCM_MP2);
}

/* Control CPU, after the dying core reported dead, before AFFINITY_INFO. */
static int mt6797_cl2_kill_prepare(unsigned int cpu)
{
	struct mt6797_cl2 *cl2 = mt6797_cl2;
	u32 wfi = MP2_CPU_STANDBYWFI(MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0));
	u32 val = 0;
	int ret;

	ret = regmap_read_poll_timeout(cl2->spm, SPM_CPU_IDLE_STA2, val,
				       val & wfi, 10, CL2_WFI_TIMEOUT_US);
	if (ret) {
		dev_err(cl2->dev, "CPU%u never reached WFI (CPU_IDLE_STA2 %#x)\n",
			cpu, val);
		return ret;
	}

	/* The dying core is already out of the online mask. */
	if (!mt6797_cl2_any_online())
		mt6797_cl2_sync_dcm(cl2, false);

	return 0;
}

/* Control CPU, before CPU_ON. Vendor cpu_power_on_buck(cpu, hotplug=1). */
static int mt6797_cl2_cpu_prepare(unsigned int cpu)
{
	struct mt6797_cl2 *cl2 = mt6797_cl2;
	struct arm_smccc_res res;
	u32 val;
	int ret = 0;

	if (!mt6797_cl2_cpu(cpu))
		return 0;

	/* Powered by U-Boot at boot, or the other core is still up. */
	regmap_read(cl2->spm, SPM_MP2_CPUSYS_PWR_CON, &val);
	if (val & MP2_CPUTOP_PWR_ON)
		return 0;

	/* Only CPU8 first into a powered-off cluster has been tested. */
	if (MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0)) {
		dev_info_ratelimited(cl2->dev,
				     "CPU%u cannot power up the A72 cluster; bring CPU8 up first\n",
				     cpu);
		return -EBUSY;
	}

	regmap_set_bits(cl2->spm, SPM_MP2_CPUSYS_PWR_CON, MP2_CPUTOP_PWR_RST_B);
	readl(cl2->mcucfg + IDVFS_ARMPLL_CON0);	/* vendor dummy read */

	reset_control_assert(cl2->pwrap_rst);
	if (!cl2->vproc_on) {
		ret = regulator_enable(cl2->vproc);
		if (!ret) {
			cl2->vproc_on = true;
			usleep_range(1000, 1100);
		}
	}
	if (!ret)
		regmap_clear_bits(cl2->spm, SPM_CPU_EXT_BUCK_ISO,
				  CPU_EXT_BUCK_ISO_MP2);
	reset_control_deassert(cl2->pwrap_rst);
	if (ret) {
		dev_err(cl2->dev, "failed to enable the A72 supply: %d\n", ret);
		return ret;
	}

	/* The SIP return convention is undocumented; stock ignores it too. */
	udelay(240);
	arm_smccc_smc(MTK_SIP_IDVFS_SRAMLDOSET, MT6797_CL2_SRAM_LDO_10UV,
		      0, 0, 0, 0, 0, 0, &res);
	udelay(240);

	cl2->repowered = true;
	dev_dbg(cl2->dev, "cluster power prepared for CPU%u\n", cpu);

	return 0;
}

/* Incoming CPU, after CPU_ON: the cluster power domain is up now. */
static int mt6797_cl2_cpu_online(unsigned int cpu)
{
	struct mt6797_cl2 *cl2 = mt6797_cl2;

	if (mt6797_cl2_cpu(cpu) && cl2->repowered) {
		mt6797_cl2_sync_dcm(cl2, true);
		cl2->repowered = false;
	}

	return 0;
}

/* Read-only power state of the cluster, for debugging hotplug. */
static int mt6797_cl2_status_show(struct seq_file *m, void *unused)
{
	static const struct {
		const char *name;
		unsigned int reg;
	} regs[] = {
		{ "spm_cpu_idle_sta2", SPM_CPU_IDLE_STA2 },
		{ "spm_cpu_pwr_status", SPM_CPU_PWR_STATUS },
		{ "spm_cpu_pwr_status_2nd", SPM_CPU_PWR_STATUS_2ND },
		{ "spm_mp2_cpusys_pwr_con", SPM_MP2_CPUSYS_PWR_CON },
		{ "spm_mp2_cpu0_pwr_con", SPM_MP2_CPU0_PWR_CON },
		{ "spm_mp2_cpu1_pwr_con", SPM_MP2_CPU1_PWR_CON },
		{ "spm_cpu_ext_buck_iso", SPM_CPU_EXT_BUCK_ISO },
	};
	struct mt6797_cl2 *cl2 = m->private;
	u32 val, top = 0;
	int i, ret = 0;

	/* No cluster power transition while the registers are read. */
	cpus_read_lock();
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		ret = regmap_read(cl2->spm, regs[i].reg, &val);
		if (ret)
			goto unlock;
		if (regs[i].reg == SPM_MP2_CPUSYS_PWR_CON)
			top = val;
		seq_printf(m, "%s 0x%08x\n", regs[i].name, val);
	}

	/* MCUCFG2 is in the cluster power domain: only read it when powered. */
	if (top & MP2_CPUTOP_PWR_ON)
		seq_printf(m, "mcucfg_sync_dcm_mp2 0x%08x\n",
			   readl(cl2->mcucfg + MCUCFG_SYNC_DCM_MP2));
	else
		seq_puts(m, "mcucfg_sync_dcm_mp2 off\n");

unlock:
	cpus_read_unlock();

	return ret;
}
DEFINE_SHOW_ATTRIBUTE(mt6797_cl2_status);

static int mt6797_cl2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_cl2 *cl2;
	int ret, prepare_state;

	cl2 = devm_kzalloc(dev, sizeof(*cl2), GFP_KERNEL);
	if (!cl2)
		return -ENOMEM;
	cl2->dev = dev;

	cl2->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(cl2->spm))
		return dev_err_probe(dev, PTR_ERR(cl2->spm), "no SPM syscon\n");

	cl2->mcucfg = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cl2->mcucfg))
		return PTR_ERR(cl2->mcucfg);

	cl2->pwrap_rst = devm_reset_control_get_exclusive(dev, "pwrap");
	if (IS_ERR(cl2->pwrap_rst))
		return dev_err_probe(dev, PTR_ERR(cl2->pwrap_rst),
				     "no PWRAP reset\n");

	cl2->vproc = devm_regulator_get(dev, "vproc");
	if (IS_ERR(cl2->vproc))
		return dev_err_probe(dev, PTR_ERR(cl2->vproc), "no vproc\n");

	mt6797_cl2 = cl2;

	/* Re-power must be in place before CPU_OFF of the cluster is allowed. */
	ret = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
					"soc/mt6797-cl2:prepare",
					mt6797_cl2_cpu_prepare, NULL);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to add cpuhp state\n");
	prepare_state = ret;

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					"soc/mt6797-cl2:online",
					mt6797_cl2_cpu_online, NULL);
	if (ret < 0) {
		cpuhp_remove_state_nocalls(prepare_state);
		return dev_err_probe(dev, ret, "failed to add cpuhp state\n");
	}

	ret = psci_set_cpu_kill_prepare(mt6797_cl2_kill_prepare);
	if (ret)
		dev_info(dev, "A72 CPU_OFF not allowed (psci_allow_broken_cpu_off=0)\n");
	else
		dev_warn(dev, "A72 hotplug enabled (experimental)\n");

	debugfs_create_file("mt6797-cpu-cl2", 0400, NULL, cl2,
			    &mt6797_cl2_status_fops);

	return 0;
}

static const struct of_device_id mt6797_cl2_of_match[] = {
	{ .compatible = "mediatek,mt6797-a72-power" },
	{ /* sentinel */ }
};

static struct platform_driver mt6797_cl2_driver = {
	.probe = mt6797_cl2_probe,
	.driver = {
		.name = "mt6797-cpu-cl2",
		.of_match_table = mt6797_cl2_of_match,
		/* Owns CPU-hotplug hooks for the lifetime of the boot. */
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(mt6797_cl2_driver);
