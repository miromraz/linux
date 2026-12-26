/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MT6797_SPM_H
#define _MT6797_SPM_H

#include <linux/bits.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>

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
#define SPM_POWER_ON_VAL0		0x004
#define SPM_POWER_ON_VAL1		0x008
#define  POWER_ON_VAL1_DEF		0x00015820
#define SPM_CLK_CON			0x00c
#define  CC_SYSCLK1_EN			GENMASK(3, 2)
#define  SPM_LOCK_INFRA_DCM		BIT(5)
#define  CC_SRCLKENA_MASK_0		BIT(6)
#define  CLKSQ1_SEL_CTRL		BIT(12)
#define  SYSCLK0_SRC_MASK_B		BIT(16)
#define  CC_SYSCLK1_SRC_MASK_B_MD2	BIT(27)
#define SPM_AP_STANDBY_CON		0x014
#define  MD1_REQ_MASK_B			BIT(19)
#define  MD2_REQ_MASK_B			BIT(20)
#define  SRCCLKENI_MASK_B		BIT(23)
#define SPM_PCM_REG_DATA_INI		0x028
#define SPM_PCM_TIMER_VAL		0x030
#define  PCM_TIMER_MAX			(0xffffffff - 30 * 32768)
#define  PCM_RF_SYNC_R0			BIT(16)
#define  PCM_RF_SYNC_R7			BIT(23)
#define  PCM_PWRIO_EN_R0		BIT(0)
#define  PCM_PWRIO_EN_R7		BIT(7)
#define SPM_PCM_EVENT_VECTOR(n)		(0x040 + 4 * (n))
#define SPM_SW_INT_CLEAR		0x094
#define SPM_SCP_MAILBOX			0x098
#define  PCM_SW_INT_ALL			GENMASK(9, 0)
#define SPM_CPU_WAKEUP_EVENT		0x0b0
#define SPM_IRQ_MASK			0x0b4
#define  ISRM_TWAM			BIT(2)
#define  ISRM_RET_IRQ_AUX		GENMASK(17, 9)
#define SPM_SRC_REQ			0x0b8
#define  SPM_DVFS_REQ			BIT(5)
#define  SPM_DVFS_FORCE_DOWN		BIT(6)
#define SPM_SRC_MASK			0x0bc
#define  EMI_BW_DVFS_REQ_MASK		BIT(28)
#define SPM_SRC2_MASK			0x0c0
#define  DVFS_HALT_MASK_B		GENMASK(2, 0)
#define  CPU_MD_DVFS_REQ_MERGE_MASK_B	BIT(8)
#define  CPU_MD_EMI_DVFS_REQ_PROT_DIS	BIT(26)
#define SPM_WAKEUP_EVENT_MASK		0x0c4
#define  WAKEUP_EVENT_MASK_DEF		0xf0f83ebb
/* PCM timer, AP watchdog and MD32 wake the program (vcorefs.c:92) */
#define  VCOREFS_WAKE_SRC		(BIT(0) | BIT(3) | BIT(10))
#define SPM_PCM_REG0_DATA		0x100
#define SPM_PCM_REG6_DATA		0x118
/* word address the program is at, mt_spm_internal.c:1157 ("r15") */
#define SPM_PCM_REG15_DATA		0x13c
#define  PCM_DVFS_IN_PROGRESS		BIT(22)
#define  PCM_VCORE_STA			GENMASK(24, 23)
#define  VCORE_STA_HPM			3
#define  VCORE_STA_LPM			2
#define SPM_IRQ_STA			0x158
#define  ISRS_PCM_RETURN		BIT(3)
#define  ISRC_ALL			(BIT(2) | ISRS_PCM_RETURN)
#define SPM_WAKEUP_STA			0x15c
#define SPM_LITTLE_CLK_CON		0x2c4
#define SPM_DVFS_CON			0x400
#define  DVFS_CON_ACK			BIT(31)
#define SPM_MAS_PAUSE_MASK_B		0x408
#define SPM_MAS_PAUSE2_MASK_B		0x40c
#define SPM_EMI_BW_MODE			0x450
#define SPM_NUM_CPUS			10
#define SPM_WFI_EN_FIRST		0x540
#define SPM_WFI_EN_LAST			0x56c
#define SPM_PCM_WDT_LATCH_0		0x190
#define SPM_PCM_WDT_LATCH_3		0x1c4
#define SPM_SW_FLAG			0x600
#define  FLAG_RUN_COMMON_SCENARIO	BIT(10)
/* R0_SC_DPY_VREF_CH0_EN, _DLL_EN, _2ND_DLL_EN, _DLL_CK_CH0_EN */
#define  R0_STOCK			(BIT(27) | GENMASK(31, 29))
#define SPM_SW_RSV(n)			(0x608 + 4 * (n))
/* SPM_SW_RSV_1[3:0] handshake, include/spm_v2/mt_spm_vcore_dvfs_mt6797.h */
#define  RSV1_CMD			GENMASK(3, 0)
#define   CMD_DVFS_NORMAL		0x1
#define   CMD_CLEAN_DONE		0xa
#define   CMD_SCREEN_DONE		0xb
#define   CMD_OFFLOAD			0xf
#define  RSV1_MD_DVFS_REQ		BIT(4)
#define SPM_PASR_DPD_1			0x634
#define SPM_PASR_DPD_2			0x638
#define SPM_PASR_DPD_3			0x63c
/* PCM_FSM_STA after a PCM reset, include/spm_v2/mt_spm_internal.h:39 */
#define PCM_FSM_STA_DEF			0x48490

/* IM_STATE "ready" bit, named FSM_IM_REDY in mt6797/mt_cpufreq_hybrid.c:432 */
#define PCM_FSM_IM_READY		4
/* PCM_REG1_DATA value while the VCORE DVFS program runs, mt_spm_internal.c:312 */
#define PCM_REG1_VCOREFS		1

/* SPM_SW_FLAG bits, include/spm_v2/sleep_def_mt6797.h:22-44 */
#define SPM_FLAG_DIS_CPU_PDN		BIT(0)
#define SPM_FLAG_DIS_INFRA_PDN		BIT(1)
#define SPM_FLAG_DIS_VCORE_DVS		BIT(3)
#define SPM_FLAG_DIS_VCORE_DFS		BIT(4)
#define SPM_FLAG_DIS_DPD		BIT(5)
#define SPM_FLAG_DIS_MD_INFRA_PDN	BIT(7)
#define SPM_FLAG_DIS_VPROC_VSRAM_DVS	BIT(9)
#define SPM_FLAG_DIS_SYSRAM_SLEEP	BIT(16)
#define SPM_FLAG_EN_SEGMENT2		BIT(18)

/*
 * mt_cpu_dormant(CPU_SHUTDOWN_MODE) (mt_spm_sleep.c:642) is cpu_suspend(2) on
 * arm64 (cpuidle_v1/mt_cpuidle.c:885), i.e. PSCI CPU_SUSPEND with the second
 * idle state of the vendor DT: cluster_sleep_0, power-down at affinity level 1
 * (vendor arch/arm64/boot/dts/mt6797.dtsi:260-262).
 */
#define MT6797_PSCI_CLUSTER_PDN		0x1010000

/* POWERON_CONFIG_EN and PCM_CON0/1 writes need the project code in [31:16]. */
#define SPM_REGWR_CFG_KEY		(0xb16 << 16)

/* PMIC wrapper DVFS command slots, pmic_wrap/mt6797/pwrap_hal.h:256 */
#define PWRAP_DVFS_ADR(n)		(0x10c + 8 * (n))
#define PWRAP_DVFS_WDATA(n)		(0x110 + 8 * (n))
#define PWRAP_DVFS_SLOTS		16

/* Values for debugfs: registers of the SPM, then clock gates of INFRACFG_AO */
#define SPM_STATUS_PWR			0
#define SPM_STATUS_R13			7
#define SPM_STATUS_SPM_REGS		17
#define SPM_STATUS_CG_REGS		3
#define SPM_STATUS_REGS			(SPM_STATUS_SPM_REGS + SPM_STATUS_CG_REGS)

struct mt6797_spm {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *infracfg;
	struct dentry *debugfs;
	u32 sleep_status[SPM_STATUS_REGS];
	bool slept;

	/* For the programs which run while the CPUs sleep */
	void __iomem *gicd, *mcucfg;
	unsigned int gic_regs, spm_intid;
	u32 gic_enable[32];
	u32 chip_flags;
};

/* A program in its place in memory, and what it needs set up */
struct mt6797_spm_prog {
	u32 im_addr, vectors[MT6797_PCM_VECTOR_COUNT];
	u32 standby_con, src_req, src2_mask, wake_src;
	unsigned int num_wfi;
	u16 code_words;
	u8 replace;
	bool wdt;
	bool check_wake_src;
	struct spm_sleep *guard;	/* TOPRGU counter to pause during a long sleep */
};

struct mt6797_spm_wake {
	u32 assert_pc, r12, r12_ext, raw_sta, raw_ext_sta, wake_misc;
	u32 timer_out, r13, idle_sta, debug_flag, event_reg, isr, r0, r7;
	u32 flags, md_settle, cg[SPM_STATUS_CG_REGS];
	int pdn_ret, wait_ret;
	u64 ticks;
};

/* The one PCM is shared by every program loaded by this module. */
extern struct mutex mt6797_spm_pcm_lock;

u32 mt6797_spm_read(struct mt6797_spm *spm, unsigned int reg);
int mt6797_spm_reset_pcm(struct mt6797_spm *spm);
int mt6797_spm_im_addr(struct mt6797_spm *spm, dma_addr_t dma, size_t len,
		       u32 *addr);
int mt6797_spm_load_im(struct mt6797_spm *spm, u32 addr, unsigned int words,
		       bool replace);
bool mt6797_spm_pcm_in_use(struct mt6797_spm *spm);
int mt6797_spm_load_verify(struct mt6797_spm *spm,
			   const struct mt6797_pcm_image *img);
void mt6797_spm_read_status(struct mt6797_spm *spm, u32 *val);
void mt6797_spm_show_clocks(struct seq_file *s, const char *title, const u32 *on);
extern const char * const mt6797_spm_r13_names[32];

#ifdef CONFIG_MTK_MT6797_SPM_SUSPEND
int mt6797_spm_prog_load(struct mt6797_spm *spm, const struct mt6797_pcm_image *img,
			 struct mt6797_spm_prog *prog);
int mt6797_spm_kick(struct mt6797_spm *spm, const struct mt6797_spm_prog *prog,
		    u32 flags, u32 timer, struct mt6797_spm_wake *w);
int mt6797_spm_collect(struct mt6797_spm *spm, struct mt6797_spm_wake *w);
void mt6797_spm_gic_mask(struct mt6797_spm *spm);
void mt6797_spm_gic_restore(struct mt6797_spm *spm);
int mt6797_spm_suspend_init(struct platform_device *pdev,
			    struct mt6797_spm *spm,
			    const struct mt6797_pcm_image *img);
#else
static inline int mt6797_spm_suspend_init(struct platform_device *pdev,
					  struct mt6797_spm *spm,
					  const struct mt6797_pcm_image *img)
{
	return 0;
}
#endif

#ifdef CONFIG_MTK_MT6797_SPM_SODI
void mt6797_spm_sodi_remove(struct platform_device *pdev);
int mt6797_spm_sodi_init(struct mt6797_spm *spm);
#else
static inline int mt6797_spm_sodi_init(struct mt6797_spm *spm) { return 0; }
#endif

extern struct platform_driver mt6797_vcorefs_driver;

#ifdef CONFIG_MTK_MT6797_VCOREFS
int mt6797_vcorefs_pause(void);
void mt6797_vcorefs_unpause(void);
#else
static inline int mt6797_vcorefs_pause(void) { return 0; }
static inline void mt6797_vcorefs_unpause(void) { }
#endif

bool mt6797_cpus_can_power_off(void);

#endif
