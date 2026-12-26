// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797: CPU hotplug of the Cortex-A72 cluster
 *
 * The secure firmware of this SoC implements PSCI CPU_OFF for the Cortex-A72
 * cluster only in part:
 *
 * - The dying CPU only flushes its caches and waits in WFI. The calling CPU
 *   removes the power inside AFFINITY_INFO, with waits that never time out.
 * - With the last CPU it also puts the cluster into reset and isolates it from
 *   its external supply. CPU_ON does not undo that: the boot loader does it at
 *   boot and MediaTek's kernel for every power-up after that.
 *
 * Without help both hang the SoC until the watchdog resets it. The sequencer
 * below does what MediaTek's kernel does around these calls. As long as it is
 * not bound, refuse to take these CPUs down, and to bring one up that the boot
 * left off. The Cortex-A53 CPUs are not affected.
 *
 * Vendor references are to arch/arm64/kernel/psci.c of MediaTek's 3.18 kernel.
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/cpuhotplug.h>
#include <linux/cpuidle.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/suspend.h>

#include <uapi/linux/psci.h>

#include <asm/cputype.h>
#include <asm/cpuidle.h>
#include <asm/smp_plat.h>

#include "mt6797-spm.h"

#define MT6797_A72_CLUSTER	2

/* The cluster's SRAM LDO, in units of 10 uV: 1.10 V, :547 */
#define MT6797_SIP_BIG_SRAM_SET		MTK_SIP_SMC_CMD(0x3bf)
#define A72_SRAM_LDO_BOOT		110000
/* The voltage of the opp-suspend OPPs, in uV: it covers the PLL after CPU_ON */
#define A72_VPROC_BOOT			1000000

/* MCUCFG2 window */
#define MCUCFG2_SYNC_DCM_MP2		0x274
#define  SYNC_DCM_MP2_MASK		GENMASK(6, 0)
#define  SYNC_DCM_MP2_ON		BIT(0)
#define  SYNC_DCM_MP2_TOG		BIT(1)
#define  SYNC_DCM_MP2_DIV_SEL4		(0x3 << 2)
#define MCUCFG2_ARMPLL_CON0		0x4a0

/* CPU DVFS processor: its hardware semaphore 3, slot of the secure firmware */
#define DVFSP_POWERON_CONFIG_EN		0x000
#define DVFSP_SEMA3_M2			0x448

struct a72_power {
	struct device *dev;
	struct regmap *spm;
	void __iomem *mcucfg;
	struct reset_control *pwrap_rst;
	struct regulator *vproc;	/* only to read the voltage */
	bool repowered;		/* cluster powered up again, DCM still off */
};

static bool sequencer = true;
module_param(sequencer, bool, 0444);
MODULE_PARM_DESC(sequencer,
		 "Let the Cortex-A72 CPUs go offline (default on; 0 refuses it)");

/* Set once the sequencer is bound, which is for good. */
static struct a72_power *a72_power;
static int (*firmware_affinity_info)(unsigned long target_affinity,
				     unsigned long lowest_affinity_level);

static bool is_a72(unsigned long mpidr)
{
	return MPIDR_AFFINITY_LEVEL(mpidr, 1) == MT6797_A72_CLUSTER;
}

static bool any_a72_online(void)
{
	unsigned int cpu;

	for_each_online_cpu(cpu)
		if (is_a72(cpu_logical_map(cpu)))
			return true;

	return false;
}

/* Suspend-to-RAM has to take every CPU but the boot CPU offline. */
bool mt6797_cpus_can_power_off(void)
{
	return a72_power || !any_a72_online();
}
EXPORT_SYMBOL_GPL(mt6797_cpus_can_power_off);

/* dcm_mcusys_mp2_sync_dcm(), mt_dcm.c:987: TOG latches the new setting */
static void a72_sync_dcm(struct a72_power *a72, bool on)
{
	u32 val = readl(a72->mcucfg + MCUCFG2_SYNC_DCM_MP2) & ~SYNC_DCM_MP2_MASK;

	if (on)
		val |= SYNC_DCM_MP2_ON | SYNC_DCM_MP2_DIV_SEL4;
	writel(val | SYNC_DCM_MP2_TOG, a72->mcucfg + MCUCFG2_SYNC_DCM_MP2);
	writel(val, a72->mcucfg + MCUCFG2_SYNC_DCM_MP2);
}

/*
 * The firmware starts with waiting for the dying CPU to be in WFI, with
 * interrupts off and without a timeout. Only call it once that is the case.
 * Until then report the CPU as still on: the caller tries again for 100 ms and
 * then gives up, with a CPU that is lost but a system that still runs.
 */
static int a72_affinity_info(unsigned long mpidr, unsigned long level)
{
	struct a72_power *a72 = a72_power;
	u32 val = 0;

	if (is_a72(mpidr)) {
		regmap_read(a72->spm, SPM_CPU_IDLE_STA2, &val);
		if (!(val & MP2_CPU_STANDBYWFI(MPIDR_AFFINITY_LEVEL(mpidr, 0))))
			return PSCI_0_2_AFFINITY_LEVEL_ON;

		/* the cluster goes with its last CPU, :849 */
		if (!any_a72_online())
			a72_sync_dcm(a72, false);
	}

	return firmware_affinity_info(mpidr, level);
}

/* cpu_power_on_buck(), :505. The supply is never turned off here. */
static int a72_power_up(struct a72_power *a72, unsigned int cpu)
{
	struct arm_smccc_res res;
	u32 val;
	int ret;

	ret = regmap_read(a72->spm, SPM_MP2_CPUSYS_PWR_CON, &val);
	if (ret)
		return ret;
	if (val & PWR_CON_ON)
		return 0;

	/* MediaTek's kernel always starts with the first CPU of the cluster. */
	if (MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0)) {
		dev_info(a72->dev, "CPU%u cannot be the first of its cluster\n",
			 cpu);
		return -EBUSY;
	}

	regmap_set_bits(a72->spm, SPM_MP2_CPUSYS_PWR_CON, PWR_CON_RST_B);
	readl(a72->mcucfg + MCUCFG2_ARMPLL_CON0);	/* dummy read, :519 */

	/* The vendor holds this line while it ends the isolation, :523-541. */
	ret = reset_control_assert(a72->pwrap_rst);
	if (ret)
		return ret;
	regmap_clear_bits(a72->spm, SPM_CPU_EXT_BUCK_ISO, MP2_EXT_BUCK_ISO);
	reset_control_deassert(a72->pwrap_rst);

	udelay(240);
	/* What the call returns is not documented, and ignored by the vendor. */
	arm_smccc_smc(MT6797_SIP_BIG_SRAM_SET, A72_SRAM_LDO_BOOT,
		      0, 0, 0, 0, 0, 0, &res);
	udelay(240);
	a72->repowered = true;

	return 0;
}

static int mt6797_cpu_prepare(unsigned int cpu)
{
	if (!is_a72(cpu_logical_map(cpu)))
		return 0;

	return a72_power ? a72_power_up(a72_power, cpu) : -EBUSY;
}

static int mt6797_cpu_online(unsigned int cpu)
{
	struct a72_power *a72 = a72_power;

	/* only after CPU_ON, :641: the register is lost with the cluster */
	if (a72 && a72->repowered && is_a72(cpu_logical_map(cpu))) {
		a72_sync_dcm(a72, true);
		a72->repowered = false;
	}

	return 0;
}

/*
 * The cluster comes back with the voltage it has when its last CPU goes, and
 * with a PLL rate that may need more than the lowest OPPs. cpufreq raises the
 * voltage just before this, but its core ignores an error.
 */
static int mt6797_cpu_offline(unsigned int cpu)
{
	unsigned int other;
	int uv;

	if (!is_a72(cpu_logical_map(cpu)))
		return 0;
	if (!a72_power)
		return -EBUSY;

	for_each_online_cpu(other)
		if (other != cpu && is_a72(cpu_logical_map(other)))
			return 0;

	uv = regulator_get_voltage(a72_power->vproc);
	/* Firmware also resets SRAM to 1.10 V before CPU_ON. */
	if (uv == A72_VPROC_BOOT)
		return 0;

	dev_err(a72_power->dev, "CPU%u stays on, its supply is at %d uV\n",
		cpu, uv);

	return -EBUSY;
}

/*
 * The firmware takes this semaphore whenever it switches the cluster on or
 * off, and spins until it gets it. Make sure that works: a write of 1 takes a
 * free semaphore and gives back one that is held.
 */
static int a72_check_semaphore(struct platform_device *pdev)
{
	void __iomem *dvfsp;
	struct resource *res;
	bool taken;

	/* shared with the other users of the semaphores, so not requested */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dvfsp");
	if (!res)
		return -EINVAL;
	dvfsp = ioremap(res->start, resource_size(res));
	if (!dvfsp)
		return -ENOMEM;

	writel(SPM_REGWR_CFG_KEY | BIT(0), dvfsp + DVFSP_POWERON_CONFIG_EN);
	writel(1, dvfsp + DVFSP_SEMA3_M2);
	taken = readl(dvfsp + DVFSP_SEMA3_M2) & BIT(0);
	if (taken)
		writel(1, dvfsp + DVFSP_SEMA3_M2);
	iounmap(dvfsp);

	return taken ? 0 : -EBUSY;
}

static void a72_disable_supply(void *data)
{
	regulator_disable(data);
}

static int a72_power_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct a72_power *a72;
	struct clk *clk;
	int ret;

	if (!sequencer)
		return -ENODEV;

	a72 = devm_kzalloc(dev, sizeof(*a72), GFP_KERNEL);
	if (!a72)
		return -ENOMEM;
	a72->dev = dev;

	a72->spm = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "mediatek,scpsys");
	if (IS_ERR(a72->spm))
		return dev_err_probe(dev, PTR_ERR(a72->spm), "no SPM\n");

	a72->mcucfg = devm_platform_ioremap_resource_byname(pdev, "mcucfg");
	if (IS_ERR(a72->mcucfg))
		return PTR_ERR(a72->mcucfg);

	a72->pwrap_rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(a72->pwrap_rst))
		return dev_err_probe(dev, PTR_ERR(a72->pwrap_rst),
				     "no reset line\n");

	/* The firmware's semaphore needs this clock on every power switch. */
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no clock\n");
	ret = a72_check_semaphore(pdev);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware semaphore\n");

	/*
	 * On since the boot loader. Keep it on while the cluster is off: on
	 * resume the CPUs come back before the I2C bus of the regulator does.
	 */
	a72->vproc = devm_regulator_get_optional(dev, "vproc");
	if (IS_ERR(a72->vproc))
		return dev_err_probe(dev, PTR_ERR(a72->vproc), "no supply\n");
	ret = regulator_enable(a72->vproc);
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable supply\n");
	ret = devm_add_action_or_reset(dev, a72_disable_supply, a72->vproc);
	if (ret)
		return ret;

	cpus_read_lock();
	firmware_affinity_info = psci_ops.affinity_info;
	if (firmware_affinity_info) {
		psci_ops.affinity_info = a72_affinity_info;
		a72_power = a72;
	}
	cpus_read_unlock();

	return a72_power ? 0 : -ENODEV;
}

static const struct of_device_id a72_power_of_match[] = {
	{ .compatible = "mediatek,mt6797-a72-power" },
	{ }
};

static struct platform_driver a72_power_driver = {
	.probe = a72_power_probe,
	.driver = {
		.name = "mt6797-a72-power",
		.of_match_table = a72_power_of_match,
		.suppress_bind_attrs = true,
	},
};

#ifdef CONFIG_SUSPEND
static bool s2idle_hotplug;
module_param(s2idle_hotplug, bool, 0644);
MODULE_PARM_DESC(s2idle_hotplug,
		 "Only CPU0 stays online in suspend-to-idle (experimental, default off)");

static bool s2idle_frozen;

static bool s2idle_idle;
static unsigned int s2idle_wakeups;

static __cpuidle int s2idle_enter_wfi(struct cpuidle_device *dev,
				      struct cpuidle_driver *drv, int index)
{
	cpu_do_idle();

	return index;
}

static __cpuidle int s2idle_enter_frozen(struct cpuidle_device *dev,
					 struct cpuidle_driver *drv, int index)
{
	s2idle_wakeups++;
	cpu_do_idle();

	return index;
}

/*
 * Without a cpuidle driver the idle loop never freezes the tick, and every
 * kernel timer wakes the CPU. The cpuidle core does not use state 0 for that.
 */
static struct cpuidle_driver s2idle_driver = {
	.name = "mt6797_s2idle",
	.states = {
		{
			.name = "WFI",
			.desc = "ARM WFI",
			.enter = s2idle_enter_wfi,
			.exit_latency = 1,
			.target_residency = 1,
		}, {
			.name = "s2idle",
			.desc = "ARM WFI without a tick",
			.enter = s2idle_enter_wfi,
			.enter_s2idle = s2idle_enter_frozen,
			.exit_latency = 1,
			.target_residency = 1,
		},
	},
	.state_count = 2,
};

/* One for each Cortex-A53 cluster. They share a supply. */
static struct a53_limit {
	struct cpufreq_policy *policy;
	struct freq_qos_request req;
} a53_limits[MT6797_A72_CLUSTER];

/* Without this the sleep only needs more power, so errors do not matter. */
static void a53_limit_freq(unsigned int cpu)
{
	struct a53_limit *limit =
		&a53_limits[MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1)];
	struct cpufreq_policy *policy = cpufreq_cpu_get(cpu);

	if (!policy)
		return;
	if (freq_qos_add_request(&policy->constraints, &limit->req, FREQ_QOS_MAX,
				 policy->cpuinfo.min_freq) < 0) {
		cpufreq_cpu_put(policy);
		return;
	}
	limit->policy = policy;
	/* The new limit takes effect in this work. */
	flush_work(&policy->update);
}

static void a53_unlimit_freq(struct a53_limit *limit)
{
	if (!limit->policy)
		return;
	freq_qos_remove_request(&limit->req);
	cpufreq_cpu_put(limit->policy);
	limit->policy = NULL;
}

/*
 * Runs before the devices suspend: the last Cortex-A72 can only go offline
 * while the I2C bus of its regulator still works. The PM core calls .end in any
 * case, also when this fails.
 */
static int mt6797_s2idle_begin(void)
{
	unsigned int cpu;
	int ret;

	if (!s2idle_hotplug)
		return 0;
	if (!mt6797_cpus_can_power_off())
		return -EBUSY;

	/* They come back in ascending order, see a72_power_up(). */
	for_each_online_cpu(cpu) {
		if (!is_a72(cpu_logical_map(cpu)))
			continue;
		if (MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 0))
			return -EBUSY;
		break;
	}

	/* An offline cluster keeps the voltage request of its last frequency. */
	for_each_online_cpu(cpu) {
		if (MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) == 1) {
			a53_limit_freq(cpu);
			break;
		}
	}

	/* This has to be undone also when it fails or stops half way. */
	s2idle_frozen = true;
	ret = freeze_secondary_cpus(0);
	if (ret)
		return ret;

	/* Not earlier, CPU0 does the work above. */
	a53_limit_freq(0);

	/* This fails while SODI has a driver of its own. Then the tick stays. */
	s2idle_wakeups = 0;
	s2idle_driver.cpumask = (struct cpumask *)cpumask_of(0);
	s2idle_idle = !cpuidle_register(&s2idle_driver, NULL);

	return 0;
}

static void mt6797_s2idle_end(void)
{
	if (s2idle_idle) {
		cpuidle_unregister(&s2idle_driver);
		pr_info("mt6797: CPU0 idled %u times in suspend-to-idle\n",
			s2idle_wakeups);
	}
	s2idle_idle = false;
	a53_unlimit_freq(&a53_limits[0]);
	if (s2idle_frozen)
		thaw_secondary_cpus();
	s2idle_frozen = false;
	a53_unlimit_freq(&a53_limits[1]);
}

static const struct platform_s2idle_ops mt6797_s2idle_ops = {
	.begin = mt6797_s2idle_begin,
	.end = mt6797_s2idle_end,
};
#endif

static int __init mt6797_cpu_hotplug_init(void)
{
	int ret;

	if (!of_machine_is_compatible("mediatek,mt6797"))
		return 0;

#ifdef CONFIG_SUSPEND
	/*
	 * With a suspend-to-RAM driver the PM core would prefer that over
	 * suspend-to-idle. It is not proven enough here for that, so leave the
	 * choice to mem_sleep_default= or /sys/power/mem_sleep.
	 */
	if (mem_sleep_default == PM_SUSPEND_MAX)
		mem_sleep_default = PM_SUSPEND_TO_IDLE;

	s2idle_set_ops(&mt6797_s2idle_ops);
#endif

	ret = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
					"soc/mt6797:prepare",
					mt6797_cpu_prepare, NULL);
	if (ret < 0)
		return ret;

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					"soc/mt6797:online",
					mt6797_cpu_online, mt6797_cpu_offline);
	if (ret < 0)
		return ret;

	return platform_driver_register(&a72_power_driver);
}
/* Before the clock and cpufreq drivers add their own online callbacks. */
subsys_initcall(mt6797_cpu_hotplug_init);
