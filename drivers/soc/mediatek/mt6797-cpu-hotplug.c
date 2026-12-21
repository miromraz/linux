// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797: keep the Cortex-A72 CPUs where the boot left them
 *
 * The secure firmware of this SoC implements PSCI CPU_OFF for the Cortex-A72
 * cluster only in part. It does the power-down inside AFFINITY_INFO, on the
 * calling CPU, with waits that never time out, and CPU_ON does not release the
 * reset and isolation of a cluster that was powered down (the boot loader or
 * MediaTek's kernel has to). Both hang the SoC until the watchdog resets it.
 *
 * Refuse to take these CPUs down, and to bring one up that the boot left off.
 * The Cortex-A53 CPUs are not affected.
 */

#include <linux/cpuhotplug.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/of.h>

#include <asm/cputype.h>
#include <asm/smp_plat.h>

#define MT6797_A72_CLUSTER	2

static int mt6797_refuse_a72(unsigned int cpu)
{
	if (MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) == MT6797_A72_CLUSTER)
		return -EBUSY;

	return 0;
}

static int __init mt6797_cpu_hotplug_init(void)
{
	int ret;

	if (!of_machine_is_compatible("mediatek,mt6797"))
		return 0;

	ret = cpuhp_setup_state_nocalls(CPUHP_BP_PREPARE_DYN,
					"soc/mt6797:prepare",
					mt6797_refuse_a72, NULL);
	if (ret < 0)
		return ret;

	ret = cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					"soc/mt6797:online",
					NULL, mt6797_refuse_a72);

	return ret < 0 ? ret : 0;
}
device_initcall(mt6797_cpu_hotplug_init);
