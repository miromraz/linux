/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MT6797_SPM_H
#define _MT6797_SPM_H

#include <linux/bits.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "mt6797-spm-pcm.h"

/*
 * Register map: vendor 3.18
 * drivers/misc/mediatek/base/power/include/spm_v2/mt_spm_reg_mt6797.h:28-346.
 */
#define SPM_POWERON_CONFIG_EN		0x000
#define  SPM_BCLK_CG_EN			BIT(0)
#define SPM_PCM_CON0			0x018
#define  PCM_KICK_L			BIT(0)
#define  IM_KICK_L			BIT(1)
#define  PCM_CK_EN			BIT(2)
#define  EN_IM_SLEEP_DVS		BIT(3)
#define  PCM_SW_RESET			BIT(15)
#define SPM_PCM_CON1			0x01c
#define  MIF_APBEN			BIT(3)
#define  PCM_TIMER_EN			BIT(5)
#define  IM_NONRP_EN			BIT(6)
#define  PCM_WDT_EN			BIT(8)
#define  PCM_WDT_WAKE_MODE		BIT(9)
#define  SPM_SRAM_SLEEP_B		BIT(10)
#define  SPM_SRAM_ISOINT_B		BIT(11)
#define  EVENT_LOCK_EN			BIT(12)
#define  SCP_APB_INTERNAL_EN		BIT(14)
#define SPM_PCM_IM_PTR			0x020
#define SPM_PCM_IM_LEN			0x024
#define SPM_PCM_PWR_IO_EN		0x02c
#define SPM_PCM_IM_HOST_RW_PTR		0x038
#define  PCM_IM_HOST_EN			BIT(31)
#define SPM_PCM_IM_HOST_RW_DAT		0x03c
#define SPM_PCM_REG1_DATA		0x104
#define SPM_PCM_FSM_STA			0x17c
#define  PCM_FSM_STA_MASK		GENMASK(22, 0)
#define  PCM_FSM_IM_STATE		GENMASK(9, 7)
#define  PCM_FSM_PCM_KICK		BIT(21)
#define SPM_CPU_IDLE_STA2		0x178
#define  MP2_CPU_STANDBYWFI(n)		BIT(10 + (n))
#define SPM_MP2_CPUSYS_PWR_CON		0x218
#define  PWR_CON_RST_B			BIT(0)
#define  PWR_CON_ON			BIT(2)
#define SPM_CPU_EXT_BUCK_ISO		0x290
#define  MP2_EXT_BUCK_ISO		GENMASK(1, 0)
/* PCM_FSM_STA after a PCM reset, include/spm_v2/mt_spm_internal.h:39 */
#define PCM_FSM_STA_DEF			0x48490

/* IM_STATE "ready" bit, named FSM_IM_REDY in mt6797/mt_cpufreq_hybrid.c:432 */
#define PCM_FSM_IM_READY		4
/* PCM_REG1_DATA value while the VCORE DVFS program runs, mt_spm_internal.c:312 */
#define PCM_REG1_VCOREFS		1

/* POWERON_CONFIG_EN and PCM_CON0/1 writes need the project code in [31:16]. */
#define SPM_REGWR_CFG_KEY		(0xb16 << 16)

struct mt6797_spm {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *infracfg;
};

/* The one PCM is shared by every program loaded by this module. */
extern struct mutex mt6797_spm_pcm_lock;

int mt6797_spm_reset_pcm(struct mt6797_spm *spm);
int mt6797_spm_im_addr(struct mt6797_spm *spm, dma_addr_t dma, size_t len,
		       u32 *addr);
int mt6797_spm_load_verify(struct mt6797_spm *spm,
			   const struct mt6797_pcm_image *img);

extern struct platform_driver mt6797_vcorefs_driver;

bool mt6797_cpus_can_power_off(void);

#endif
