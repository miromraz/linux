/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_AUXADC_THERMAL_H
#define __SOC_MEDIATEK_AUXADC_THERMAL_H

struct device;

#if IS_REACHABLE(CONFIG_MTK_THERMAL)
void auxadc_thermal_lock_banks(struct device *dev);
void auxadc_thermal_unlock_banks(struct device *dev);
#else
static inline void auxadc_thermal_lock_banks(struct device *dev) { }
static inline void auxadc_thermal_unlock_banks(struct device *dev) { }
#endif

#endif /* __SOC_MEDIATEK_AUXADC_THERMAL_H */
