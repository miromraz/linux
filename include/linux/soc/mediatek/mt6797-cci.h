/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MT6797_CCI_H
#define __MT6797_CCI_H

#include <linux/errno.h>
#include <linux/kconfig.h>

#if IS_REACHABLE(CONFIG_ARM_MEDIATEK_CPUFREQ)
int mt6797_cci_set_voltage(int uv);
#else
static inline int mt6797_cci_set_voltage(int uv)
{
	return -ENODEV;
}
#endif

#endif
