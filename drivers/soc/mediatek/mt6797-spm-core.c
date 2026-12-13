// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 System Power Manager (SPM)
 *
 * The SPM is an always-on block at 0x10006000 whose PCM microcontroller runs
 * a firmware program that sequences the system low-power states (suspend,
 * deep idle, SODI). Its registers are shared with the power domain
 * controller through the parent syscon.
 *
 * The driver requests and validates the suspend PCM program. With
 * load_verify=1 it also loads that program into the PCM instruction memory
 * (IM) and reads it back without starting it. Unless suspend_mem=0, and only
 * if every online CPU but the boot CPU can go offline, it registers a
 * suspend-to-RAM ("mem") entry that runs the PCM suspend program while the
 * boot CPU waits in plain WFI. With that entry and pcm_sodi.bin it also
 * registers an experimental, default-disabled SODI cpuidle state for CPU0.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqchip/arm-gic-v3.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/string_choices.h>
#include <linux/suspend.h>

#include <asm/arch_timer.h>
#include <asm/barrier.h>

#include "mt6797-spm-pcm.h"

#define MT6797_SPM_FW_SUSPEND		"mediatek/mt6797/pcm_suspend.bin"
#define MT6797_SPM_FW_SODI		"mediatek/mt6797/pcm_sodi.bin"

/*
 * References to the vendor 3.18 kernel below are relative to its
 * drivers/misc/mediatek/base/power/ directory unless they start with
 * drivers/. Register map: include/spm_v2/mt_spm_reg_mt6797.h:28-346, 641-646.
 */
#define SPM_POWERON_CONFIG_EN		0x000
#define  SPM_BCLK_CG_EN			BIT(0)
#define SPM_POWER_ON_VAL0		0x004
#define SPM_POWER_ON_VAL1		0x008
#define SPM_CLK_CON			0x00c
#define  SYS_SETTLE_SEL			BIT(4)
#define  SPM_LOCK_INFRA_DCM		BIT(5)
#define  CC_SRCLKENA_MASK_0		BIT(6)
#define SPM_CLK_SETTLE			0x010
#define SPM_AP_STANDBY_CON		0x014
#define  SRCCLKENI_MASK_B		BIT(23)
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
#define SPM_PCM_REG_DATA_INI		0x028
#define SPM_PCM_PWR_IO_EN		0x02c
#define  PCM_PWRIO_EN_R0		BIT(0)
#define  PCM_PWRIO_EN_R7		BIT(7)
#define  PCM_RF_SYNC_R0			BIT(16)
#define  PCM_RF_SYNC_R7			BIT(23)
#define SPM_PCM_TIMER_VAL		0x030
#define SPM_PCM_WDT_VAL			0x034
#define SPM_PCM_IM_HOST_RW_PTR		0x038
#define  PCM_IM_HOST_EN			BIT(31)
#define SPM_PCM_IM_HOST_RW_DAT		0x03c
#define SPM_PCM_EVENT_VECTOR(n)		(0x040 + 4 * (n))
#define SPM_SW_INT_CLEAR		0x094
#define  PCM_SW_INT0			BIT(0)
#define  PCM_SW_INT_ALL			GENMASK(9, 0)
#define SPM_SCP_MAILBOX			0x098
#define SPM_CPU_WAKEUP_EVENT		0x0b0
#define SPM_IRQ_MASK			0x0b4
#define  ISRM_TWAM			BIT(2)
#define  ISRM_RET_IRQ_AUX		GENMASK(17, 9)
#define SPM_SRC_REQ			0x0b8
#define SPM_SRC_MASK			0x0bc
#define SPM_SRC2_MASK			0x0c0
#define SPM_WAKEUP_EVENT_MASK		0x0c4
#define SPM_PCM_REG0_DATA		0x100
#define SPM_PCM_REG1_DATA		0x104
#define SPM_PCM_REG7_DATA		0x11c
#define SPM_PCM_REG13_DATA		0x134
#define SPM_PCM_REG12_EXT_DATA		0x144
#define SPM_IRQ_STA			0x158
#define  ISRS_PCM_RETURN		BIT(3)
#define SPM_WAKEUP_STA			0x15c
#define SPM_WAKEUP_EXT_STA		0x160
#define SPM_SUBSYS_IDLE_STA		0x170
#define SPM_PCM_FSM_STA			0x17c
#define  PCM_FSM_STA_MASK		GENMASK(22, 0)
#define  PCM_FSM_IM_STATE		GENMASK(9, 7)
#define  PCM_FSM_PCM_KICK		BIT(21)
#define SPM_CPU_PWR_STATUS		0x188
#define SPM_CPU_PWR_STATUS_2ND		0x18c
#define SPM_MD1_PWR_CON			0x320
#define SPM_C2K_PWR_CON			0x328
#define SPM_CONN_PWR_CON		0x32c
#define SPM_MAS_PAUSE_MASK_B		0x408
#define SPM_MAS_PAUSE2_MASK_B		0x40c
#define SPM_BSI_D0_SR			0x41c	/* SLEEP_WAKEUP_MISC backup */
#define SPM_BSI_D1_SR			0x420	/* PCM_TIMER_OUT backup */
#define SPM_BSI_D2_SR			0x424	/* PCM_EVENT_REG_STA backup */
#define SPM_CPU_WFI_EN(n)		(0x540 + 4 * (n)) /* MP0 0-3, MP1 0-3, MP2 0-1 */
#define SPM_SW_FLAG			0x600
#define SPM_SW_DEBUG			0x604
#define SPM_SW_RSV_0			0x608
#define SPM_PASR_DPD_3			0x63c

/* PCM_FSM_STA after a PCM reset, include/spm_v2/mt_spm_internal.h:39 */
#define PCM_FSM_STA_DEF			0x48490
/* IM_STATE "ready" bit, named FSM_IM_REDY in mt6797/mt_cpufreq_hybrid.c:432 */
#define PCM_FSM_IM_READY		4
/* PCM_REG1_DATA value while the VCORE DVFS program runs, mt_spm_internal.c:312 */
#define PCM_REG1_VCOREFS		1

/* POWERON_CONFIG_EN and PCM_CON0/1 writes need the project code in [31:16]. */
#define SPM_REGWR_CFG_KEY		(0xb16 << 16)

/* INFRACFG_AO 4 GiB mode, drivers/misc/mediatek/emi_mpu/mt6797/emi_mpu.c:2421 */
#define INFRA_MISC			0xf00
#define  INFRA_MISC_4GB_MODE		BIT(13)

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
 * Wake sources (PCM R12 bits, include/spm_v2/pcm_def_mt6797.h:188-222).
 * The default is the stock WAKE_SRC_FOR_SUSPEND (mt_spm_sleep.c:166) without
 * the modem, MD32/SCP, SEJ and SYS_CIRQ sources, none of which has a driver
 * here, and without CONN2AP, which Wi-Fi raises within a second when it is
 * not a Linux wakeup source: PCM timer, keypad, EINT, CONN WDT, USB CD/SC and
 * power-down, secure EINT and CSYSPWREQ.
 */
#define WAKE_SRC_PCM_TIMER		BIT(0)
/* TWAM and CPU wake events share the timer's R12 bit (mt_spm_internal.h). */
#define WAKE_MISC_TWAM			BIT(18)
#define WAKE_MISC_PCM_TIMER		BIT(19)
#define WAKE_MISC_CPU_WAKE		BIT(20)
#define WAKE_MISC_REASON_MASK		(WAKE_MISC_TWAM | WAKE_MISC_PCM_TIMER | \
					 WAKE_MISC_CPU_WAKE)
#define WAKE_SRC_DEFAULT		(WAKE_SRC_PCM_TIMER | BIT(2) | BIT(6) | \
					 BIT(7) | BIT(14) | BIT(15) | BIT(17) | \
					 BIT(24))

/*
 * Register values of the stock suspend_ctrl (mt_spm_sleep.c:356-463) as
 * __spm_set_power_control() (mt_spm_internal.c:623-777) writes them.
 * AP_STANDBY_CON: conn_mask_b, scp_req_mask_b, md1_req_mask_b,
 * mp3top_idle_mask, wfi_op AND. SRC_REQ: spm_dvfs_force_down. SRC_MASK:
 * emi_bw_dvfs_req_mask, md_vrf18_req_0, md_ddr_en_0, conn_apsrcreq_infra,
 * md_apsrcreq_0_infra and the six CCIF event masks. SRC2_MASK: the four C2K
 * RCCIF wake masks, conn_ddr_en_mask_b and dvfs_halt_mask_b.
 */
#define SUSPEND_AP_STANDBY_CON		(BIT(26) | BIT(21) | BIT(19) | BIT(4) | BIT(0))
#define SUSPEND_SRC_REQ			BIT(6)
#define SUSPEND_SRC_MASK		0x10aa007e
#define SUSPEND_SRC2_MASK		0x00f1001f

/*
 * mt_cpu_dormant() (mt_spm_sodi.c:331-332 for SODI) is cpu_suspend(2) on
 * arm64 (cpuidle_v1/mt_cpuidle.c:885), i.e. PSCI CPU_SUSPEND with the second
 * idle state of the vendor DT: cluster_sleep_0, power-down at affinity level 1
 * (vendor arch/arm64/boot/dts/mt6797.dtsi:260-262).
 */
#define MT6797_PSCI_CLUSTER_PDN		0x1010000

/*
 * Experimental SODI (screen-on/off deep idle) of CPU0 alone, ported from
 * ixoo's device-tested out-of-tree mt6797-spm-sleep.c (GPL-2.0-only,
 * gemini-pda-mainline ac53e6ef9570, "F:n" = line n of its final file).
 *
 * SODI_FLAGS: ixoo's S1 flags 0x000902b1 (F:193) without DIS_MD_INFRA_PDN
 * (bit 7), with DIS_VCORE_DVS (bit 3), CG_MODE (bit 12) and KEEP_26M (bit 15)
 * (F:252-265, F:2589-2606), DIS_CPU_PDN (bit 0) clear. DIS_VPROC_VSRAM_DVS
 * (bit 9) must stay set: without it the program drives the DA9214 over I2C6.
 */
#define SODI_FLAGS			0x00099238
/* SODI_WAKE_SRC 0x0f57c5f5 (F:205) without APXGPT and CONN2AP (F:684) */
#define SODI_WAKE_SRC			0x0f57c5c5
/* SODI_SRC2_MASK (F:294), without the display mask of F:2456 */
#define SODI_SRC2_MASK			0x08ff009f
/* F:1377, also the vendor suspend value of ixoo's S9 */
#define SODI_AP_STANDBY_CON		0x04080011
/* WFI_EN for MP0 and MP1 only (sc->wfi_count, F:1382-1383, lane-D port map) */
#define SODI_WFI_EN_COUNT		8
/* SODI_PDN_EXIT_US and SODI_PDN_MIN_US, F:1971-1972 */
#define SODI_EXIT_US			2000
#define SODI_MIN_US			20000
/* sodi_idle_max_ms upper clamp, F:2442-2446 */
#define SODI_MAX_US			(2 * USEC_PER_SEC)
/* SODI_SHORT_RUN and SODI_BACKOFF_MS, F:1979-1980 */
#define SODI_SHORT_RUN			8
#define SODI_BACKOFF_MS			1000
/* CPU_PWR_OTHERS, CPU_PWR2_OTHERS: CPU1-9, MP2 and MP1 power (F:722-735) */
#define SODI_CPU_PWR_OTHERS		(GENMASK(14, 6) | BIT(17) | BIT(18))
#define SODI_CPU_PWR2_OTHERS		(SODI_CPU_PWR_OTHERS & ~GENMASK(7, 0))
/*
 * INFRACFG_AO clock gate set/clear/status (a set status bit is gated),
 * F:518-532 and drivers/clk/mediatek/clk-mt6797.c infra0/1/2_cg_regs, and the
 * SODI admission masks of F:1910-1933.
 */
#define INFRA_CG0_SET			0x080
#define INFRA_CG0_CLR			0x084
#define INFRA_CG1_SET			0x088
#define INFRA_CG1_CLR			0x08c
#define INFRA_CG0_STA			0x090
#define INFRA_CG1_STA			0x094
#define INFRA_CG2_SET			0x0a8
#define INFRA_CG2_CLR			0x0ac
#define INFRA_CG2_STA			0x0b0
#define  INFRA_CG0_GCE			BIT(9)
#define  INFRA_CG1_AUXADC		BIT(10)
#define  INFRA_CG2_I2C_APPM		BIT(1)
#define  INFRA_CG1_AP_DMA		BIT(18)
#define  INFRA_CG1_MSDC			(BIT(2) | BIT(4))
#define  INFRA_CG2_SSUSB		(BIT(9) | BIT(18) | BIT(24))
#define INFRA_SODI_CG0			0x03aff900
#define INFRA_SODI_CG1			0x00440802
#define INFRA_SODI_CG2			0x21fe36fd
/*
 * SYS_CIRQ records SPIs while the GIC is masked, wakes the program (wake
 * source 22) and replays them into the GIC when flushed. Layout of the
 * vendor drivers/misc/mediatek/cirq/mt_sys_cirq.h:27-38 and F:213-235; it
 * covers 220 SPIs from SPI 72. Polarity comes from the MCUCFG sysirq
 * inversion words (F:237-238).
 */
#define MT6797_CIRQ_BASE		0x10204000
#define MT6797_CIRQ_SIZE		0x400
#define CIRQ_SPI_FIRST			72
#define CIRQ_LINES			220
#define CIRQ_WORDS			DIV_ROUND_UP(CIRQ_LINES, 32)
#define CIRQ_STA			0x000
#define CIRQ_ACK			0x040
#define CIRQ_MASK_SET			0x0c0
#define CIRQ_MASK_CLR			0x100
#define CIRQ_SENS_SET			0x180
#define CIRQ_SENS_CLR			0x1c0
#define CIRQ_POL_SET			0x240
#define CIRQ_POL_CLR			0x280
#define CIRQ_CON			0x300
#define  CIRQ_EN			BIT(0)
#define  CIRQ_EDGE			BIT(1)
#define  CIRQ_FLUSH			BIT(2)
/* SYS_CIRQ's own output, never recorded (F:233) */
#define CIRQ_OWN_SPI			291
/*
 * In MCUCFG (MT6797_MCUCFG_BASE): GIC INTPOL0/1 0x10220620/0x10220690,
 * vendor mt6797.dtsi:394-395, ixoo F:13 MCUCFG_PHYS.
 */
#define MCUCFG_SYSIRQ_POL0		0x620	/* SPI 0-255 */
#define MCUCFG_SYSIRQ_POL1		0x690	/* SPI 256-383 */

/* The PCM programs soft-reset I2C6 (F:1865-1877) */
#define MT6797_I2C6_PATH		"/i2c@1100e000"

/* 3 ms of 32 kHz cycles, mt_spm_sleep.c:96 */
#define SPM_SYSCLK_SETTLE		99
/* PCM WDT margin after the PCM timer, include/spm_v2/mt_spm_internal.h:42 */
#define PCM_WDT_TIMEOUT			(30 * 32768)

/*
 * Blocks outside the SPM that the experimental suspend entry touches
 * directly, each under a temporary arrangement that a mainline version
 * has to replace with a proper interface:
 *
 * - MCUCFG (no DT node yet, vendor mcucfg@10220000 with the A72 cluster's
 *   MCUCFG2 at 0x10222000, arch/arm64/boot/dts/mt6797.dtsi:2260-2264): the
 *   cluster AXI ACINACTM bits around WFI, mt_spm_sleep.c:77-82 and 655-664.
 * - APHW_VER (vendor chipid@08000000 + 8): the CA01 segment selects
 *   SPM_FLAG_EN_SEGMENT2, include/spm_v2/mt_spm_internal.h:649-655.
 * - GIC distributor: every SPI except SPM IRQ0 is masked across the PCM
 *   sleep (mt_irq_mask_all()/mt_irq_unmask_for_sleep(), mt_spm_sleep.c:884).
 * - TOPRGU: mtk_wdt stops the watchdog for system sleep, so a guard
 *   watchdog is armed over the suspend entry to reset the board if it hangs.
 * - PMIC wrapper DVFS command table: the PCM issues PMIC writes through it
 *   (mt_spm_pmic_wrap.c:220-238, 300-330). It holds zeros on this board,
 *   which would make every such command write 0 to MT6351 STRUP_CON0.
 * - MT6351 registers, through the regmap of the PMIC wrapper device.
 */
#define MT6797_MCUCFG_BASE		0x10220000
#define MT6797_MCUCFG_SIZE		0x3000
#define  MP0_AXI_CONFIG			0x02c
#define  MP1_AXI_CONFIG			0x22c
#define  MP2_AXI_CONFIG			0x220c
#define  ACINACTM			BIT(4)
#define MT6797_APHW_VER			0x08000008
#define  MT6797_HW_VER_CA01		0xca01

#define WDT_MODE			0x00
#define  WDT_MODE_EN			BIT(0)
#define  WDT_MODE_IRQ_EN		BIT(3)
#define  WDT_MODE_DUAL_EN		BIT(6)
#define  WDT_MODE_KEY			0x22000000
#define WDT_LENGTH			0x04
#define  WDT_LENGTH_KEY			0x8
#define WDT_RST				0x08
#define  WDT_RST_RELOAD			0x1971
/* The TOPRGU maximum; WDT_LENGTH counts 1/64 s in bits [15:5]. */
#define MT6797_SPM_GUARD_SEC		31

#define PWRAP_DVFS_ADR(n)		(0x10c + 8 * (n))
#define PWRAP_DVFS_WDATA(n)		(0x110 + 8 * (n))
#define PWRAP_DVFS_CMDS			16

/* MT6351 registers, mt-plat/mt6797/include/mach/upmu_hw.h */
#define MT6351_STRUP_CON4		0x008
#define  STRUP_DIG_IO_PG_FORCE		BIT(15)
#define MT6351_STRUP_CON6		0x00c
#define  RG_STRUP_VIO18_PG_ENB		BIT(9)
#define MT6351_HWCID			0x200
#define MT6351_SMPS_ANA_CON9		0x44a
#define  RG_VCORE_VSLEEP_SEL		GENMASK(9, 8)
#define MT6351_VCORE_ANA_CON7		0x45c
#define  RG_VCORE_VDIFF_ENLOWIQ		BIT(1)
#define MT6351_VGPU_ANA_CON7		0x470
#define  VGPU_LOW_IQ			BIT(1)
#define MT6351_BUCK_VCORE_CON5		0x60a	/* VOSEL_ON */
#define MT6351_BUCK_VCORE_CON6		0x60c	/* VOSEL_SLEEP */
#define MT6351_BUCK_VSRAM_PROC_CON4	0x6a8
#define MT6351_BUCK_VSRAM_PROC_CON5	0x6aa
/* VOLT_TO_PMIC_VAL(), mt_spm_pmic_wrap.c:53 */
#define MT6351_VSEL(uv)			DIV_ROUND_UP((uv) - 600000, 6250)

struct mt6797_spm_wake {
	u32 assert_pc, r12, r12_ext, raw_sta, raw_ext_sta, wake_misc;
	u32 timer_out, r13, idle_sta, debug_flag, event_reg, isr, r0, r7;
	u32 flags, md_settle;
	u64 ticks;
};

/* A PCM program as loaded into its slot of the PCM program memory */
struct mt6797_spm_prog {
	u32 im_addr, vectors[MT6797_PCM_VECTOR_COUNT];
	u16 code_words;
	u8 replace;
	bool sodi;
};

/* SODI idle counters, updated by CPU0 in its idle loop only */
struct mt6797_spm_sodi_stats {
	u64 entries, wakes, errors;
	u64 refused_cpus, refused_busy, refused_short, refused_backoff;
	/* refused_busy split by guard */
	u64 refused_clk, refused_pcm, refused_modem, refused_i2c, refused_irq;
	/* periods after which an infra gate the program flipped was put back */
	u64 gates_restored;
	/* periods in which SYS_CIRQ recorded an interrupt */
	u64 cirq_flushed;
	u64 ticks, backoff_end;
	u32 last_wake_sta;
	unsigned int short_run;
};

struct mt6797_spm {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *infracfg;

	/* Suspend-to-RAM state, only set up with suspend_mem=1. */
	struct regmap *pmic;
	void __iomem *gicd, *wdt, *pwrap, *mcucfg;
	unsigned int gic_regs, spm_intid;
	u32 gic_enable[32];
	u32 wdt_mode, wdt_length;
	u32 pwrap_saved[PWRAP_DVFS_CMDS][2];
	u32 pmic_strup4, pmic_strup6, pmic_vgpu7;
	struct mt6797_spm_prog suspend;
	/* Experimental SODI idle state, only with pcm_sodi.bin */
	struct mt6797_spm_prog sodi;
	struct mt6797_spm_sodi_stats sodi_stats;
	struct i2c_adapter *i2c6;
	/* SYS_CIRQ, only mapped with its bus clock on */
	void __iomem *cirq;
	struct notifier_block pm_nb;
	bool sodi_suspending, sodi_broken;
	/* Serialises the PCM between the suspend entry and the SODI state */
	raw_spinlock_t pcm_lock;
	u32 base_flags, suspend_flags;
	bool prepared;
	bool pmic_saved;
	bool pwrap_prepared;
};

static bool load_verify;
module_param(load_verify, bool, 0444);
MODULE_PARM_DESC(load_verify,
		 "Load the suspend PCM program into the SPM and read it back (touches hardware, default off)");

static bool suspend_mem = true;
module_param(suspend_mem, bool, 0444);
MODULE_PARM_DESC(suspend_mem,
		 "Register the SPM suspend-to-RAM entry if the secondary CPUs can go offline (default on)");

static unsigned int suspend_timer = 20;
module_param(suspend_timer, uint, 0644);
MODULE_PARM_DESC(suspend_timer, "PCM timer wake-up in seconds, 1-25 (default 20)");

static unsigned int suspend_cycles;
module_param(suspend_cycles, uint, 0644);
MODULE_PARM_DESC(suspend_cycles,
		 "PCM sleeps per suspend; after a PCM timer-only wake-up the next one starts at once (default 0 = until another wake-up)");

static unsigned int pcm_flags;
module_param(pcm_flags, hexint, 0644);
MODULE_PARM_DESC(pcm_flags, "SPM_SW_FLAG override, 0 = default (plain WFI, no VCORE DVS)");

static unsigned int wake_src = WAKE_SRC_DEFAULT;
module_param(wake_src, hexint, 0644);
MODULE_PARM_DESC(wake_src, "PCM R12 wake source mask");

/* platform_suspend_ops callbacks carry no context. */
static struct mt6797_spm *mt6797_spm_sleep;

/*
 * For read_poll_timeout_atomic(), which unlike
 * regmap_read_poll_timeout_atomic() does not use ktime_get(): the suspend
 * entry runs with timekeeping suspended.
 */
static u32 mt6797_spm_read(struct mt6797_spm *spm, unsigned int reg)
{
	u32 val;

	regmap_read(spm->regmap, reg, &val);

	return val;
}

/* mt_spm_internal.c:371-382 */
static int mt6797_spm_reset_pcm(struct mt6797_spm *spm)
{
	u32 val;
	int ret;

	regmap_write(spm->regmap, SPM_PCM_CON0,
		     SPM_REGWR_CFG_KEY | PCM_CK_EN | PCM_SW_RESET);
	ret = read_poll_timeout_atomic(mt6797_spm_read, val,
				       (val & PCM_FSM_STA_MASK) == PCM_FSM_STA_DEF,
				       1, 5000, false, spm, SPM_PCM_FSM_STA);
	regmap_write(spm->regmap, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN);
	if (ret)
		dev_err(spm->dev, "PCM reset timed out, FSM_STA %#x\n", val);

	return ret;
}

/*
 * Reset the PCM and make the IM fetch @words program words from @addr:
 * __spm_reset_and_init_pcm() and __spm_kick_im_to_fetch(),
 * mt_spm_internal.c:371-397 and 434-459.
 */
static int mt6797_spm_load_im(struct mt6797_spm *spm, u32 addr,
			      unsigned int words, bool replace)
{
	struct regmap *map = spm->regmap;
	u32 con1, fsm;
	int ret;

	ret = mt6797_spm_reset_pcm(spm);
	if (ret)
		return ret;

	regmap_write(map, SPM_PCM_CON0,
		     SPM_REGWR_CFG_KEY | PCM_CK_EN | EN_IM_SLEEP_DVS);
	regmap_read(map, SPM_PCM_CON1, &con1);
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY |
		     (con1 & (PCM_WDT_WAKE_MODE | PCM_WDT_EN)) |
		     EVENT_LOCK_EN | SPM_SRAM_ISOINT_B | SPM_SRAM_SLEEP_B |
		     (replace ? 0 : IM_NONRP_EN) |
		     MIF_APBEN | SCP_APB_INTERNAL_EN);

	regmap_write(map, SPM_PCM_IM_PTR, addr);
	regmap_write(map, SPM_PCM_IM_LEN, words - 1);
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN |
		     EN_IM_SLEEP_DVS | IM_KICK_L);
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN |
		     EN_IM_SLEEP_DVS);

	ret = read_poll_timeout_atomic(mt6797_spm_read, fsm,
				       FIELD_GET(PCM_FSM_IM_STATE, fsm) == PCM_FSM_IM_READY,
				       10, 10000, false, spm, SPM_PCM_FSM_STA);
	if (ret)
		dev_err(spm->dev, "IM fetch not ready, FSM_STA %#x\n", fsm);

	return ret;
}

/*
 * Return the address the SPM uses to fetch @len bytes at @dma. In 4 GiB mode
 * the SPM sees DRAM 0x40000000-0xbfffffff at +1 GiB and cannot reach the rest
 * (drivers/misc/mediatek/include/mt-plat/mt_lpae.h:20-46).
 */
static int mt6797_spm_im_addr(struct mt6797_spm *spm, dma_addr_t dma,
			      size_t len, u32 *addr)
{
	u32 misc;
	int ret;

	ret = regmap_read(spm->infracfg, INFRA_MISC, &misc);
	if (ret)
		return ret;

	if (misc & INFRA_MISC_4GB_MODE) {
		if (dma < SZ_1G || dma + len > 3ULL * SZ_1G)
			return -ERANGE;
		dma += SZ_1G;
	}
	if (dma + len > SZ_4G)
		return -ERANGE;

	dev_info(spm->dev, "4 GiB mode %s, IM fetch address %pad\n",
		 str_on_off(misc & INFRA_MISC_4GB_MODE), &dma);
	*addr = dma;

	return 0;
}

static bool mt6797_spm_pcm_in_use(u32 fsm, u32 io, u32 r1)
{
	return (fsm & PCM_FSM_PCM_KICK) || io || r1 == PCM_REG1_VCOREFS;
}

/*
 * Load @img into the PCM instruction memory the way the vendor suspend path
 * does (mt_spm_internal.c:305-397 and 434-459), wait for the fetch to finish
 * and read every word back through the IM host port. The PCM program is never
 * kicked, and the PCM is reset and its registers restored afterwards.
 *
 * Unlike the vendor code, refuse to touch a PCM that looks in use: the
 * VCORE DVFS program (PCM_REG1_DATA == 1) or any program driving the power
 * IOs or having been kicked.
 */
static int mt6797_spm_load_verify(struct mt6797_spm *spm,
				  const struct mt6797_pcm_image *img)
{
	size_t len = img->code_words * sizeof(u32);
	struct regmap *map = spm->regmap;
	struct device *dev = spm->dev;
	u32 cfg, con0, con1, ptr, im_len, io, r1, fsm, addr, val, word;
	unsigned int i, bad = 0;
	dma_addr_t dma;
	void *buf;
	int ret;

	regmap_read(map, SPM_POWERON_CONFIG_EN, &cfg);
	regmap_read(map, SPM_PCM_CON0, &con0);
	regmap_read(map, SPM_PCM_CON1, &con1);
	regmap_read(map, SPM_PCM_IM_PTR, &ptr);
	regmap_read(map, SPM_PCM_IM_LEN, &im_len);
	regmap_read(map, SPM_PCM_PWR_IO_EN, &io);
	regmap_read(map, SPM_PCM_REG1_DATA, &r1);
	regmap_read(map, SPM_PCM_FSM_STA, &fsm);
	dev_info(dev, "CONFIG_EN %#x CON0 %#x CON1 %#x IM %#x/%#x PWR_IO_EN %#x R1 %#x FSM %#x\n",
		 cfg, con0, con1, ptr, im_len, io, r1, fsm);

	if (mt6797_spm_pcm_in_use(fsm, io, r1)) {
		dev_err(dev, "PCM is in use, not loading\n");
		return -EBUSY;
	}

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no PCM program memory\n");

	buf = dma_alloc_coherent(dev, len, &dma, GFP_KERNEL);
	if (!buf) {
		ret = -ENOMEM;
		goto release_mem;
	}

	ret = mt6797_spm_im_addr(spm, dma, len, &addr);
	if (ret) {
		dev_err(dev, "PCM program at %pad is out of SPM reach\n", &dma);
		goto free;
	}
	memcpy(buf, img->code, len);

	/* SPM register write enable, vendor spm_v2/mt_spm.c:721 */
	if (!(cfg & SPM_BCLK_CG_EN))
		regmap_write(map, SPM_POWERON_CONFIG_EN,
			     SPM_REGWR_CFG_KEY | SPM_BCLK_CG_EN);

	ret = mt6797_spm_load_im(spm, addr, img->code_words, img->replace);
	if (ret)
		goto restore;

	/* The IM host port is defined in the vendor register map but unused. */
	for (i = 0; i < img->code_words; i++) {
		regmap_write(map, SPM_PCM_IM_HOST_RW_PTR, PCM_IM_HOST_EN | i);
		regmap_read(map, SPM_PCM_IM_HOST_RW_DAT, &val);
		mt6797_pcm_code_word(img, i, &word);
		if (val != word && bad++ < 8)
			dev_err(dev, "IM[%u] = %#010x, expected %#010x\n",
				i, val, word);
	}
	regmap_write(map, SPM_PCM_IM_HOST_RW_PTR, 0);

	dev_info(dev, "IM read-back: %u of %u words match\n",
		 img->code_words - bad, img->code_words);
	ret = bad ? -EIO : 0;

	mt6797_spm_reset_pcm(spm);
restore:
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY |
		     (con0 & (u32)~(PCM_KICK_L | IM_KICK_L | PCM_SW_RESET) & 0xffff));
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | (con1 & 0xffff));
	regmap_write(map, SPM_PCM_IM_PTR, ptr);
	regmap_write(map, SPM_PCM_IM_LEN, im_len);
	if (!(cfg & SPM_BCLK_CG_EN))
		regmap_write(map, SPM_POWERON_CONFIG_EN,
			     SPM_REGWR_CFG_KEY | (cfg & 0xffff));
free:
	dma_free_coherent(dev, len, buf, dma);
release_mem:
	of_reserved_mem_device_release(dev);

	return ret;
}

/* is_md_c2k_conn_power_off(), mt_spm_internal.c:1267-1292 */
static bool mt6797_spm_md_conn_off(struct regmap *map)
{
	static const unsigned int pwr_con[] = {
		SPM_MD1_PWR_CON, SPM_C2K_PWR_CON, SPM_CONN_PWR_CON,
	};
	unsigned int i;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(pwr_con); i++) {
		regmap_read(map, pwr_con[i], &val);
		if ((val & 0x1f) != 0x12)
			return false;
	}

	return true;
}

/*
 * PMIC_WRAP_PHASE_SUSPEND (mt_spm_pmic_wrap.c:220-238) with the read-modify
 * entries of spm_suspend_pre_process() (mt_spm_sleep.c:540-556).
 */
static void mt6797_spm_pwrap_suspend(struct mt6797_spm *spm, u32 vsram,
				     u32 lq, u32 vsleep)
{
	const u32 cmds[PWRAP_DVFS_CMDS][2] = {
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(1000000) },	/* VCORE_HPM */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(983330) },	/* VCORE_TRANS1 */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(966660) },	/* VCORE_TRANS2 */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(949990) },	/* VCORE_TRANS3 */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(933330) },	/* VCORE_TRANS4 */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(916660) },	/* VCORE_TRANS5 */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(900000) },	/* VCORE_LPM */
		{ MT6351_BUCK_VCORE_CON6, MT6351_VSEL(600000) },	/* VCORE_VOSEL_0P6V */
		{ MT6351_SMPS_ANA_CON9, vsleep | RG_VCORE_VSLEEP_SEL },	/* VSLEEP_SEL_0P6V */
		{ MT6351_BUCK_VCORE_CON5, MT6351_VSEL(770000) },	/* VCORE_DPIDLE_SODI */
		{ vsram, MT6351_VSEL(1000000) },			/* VSRAM_CORE_1P0V */
		{ vsram, MT6351_VSEL(1100000) },			/* VSRAM_CORE_1P1V */
		{ MT6351_VCORE_ANA_CON7, lq | RG_VCORE_VDIFF_ENLOWIQ },	/* VCORE_LQ_EN */
		{ MT6351_VCORE_ANA_CON7, lq & ~RG_VCORE_VDIFF_ENLOWIQ },	/* VCORE_LQ_DIS */
		{ MT6351_BUCK_VCORE_CON6, MT6351_VSEL(700000) },	/* VCORE_VOSEL_0P7V */
		{ MT6351_SMPS_ANA_CON9, vsleep & ~RG_VCORE_VSLEEP_SEL },	/* VSLEEP_SEL_0P7V */
	};
	unsigned int i;

	for (i = 0; i < PWRAP_DVFS_CMDS; i++) {
		spm->pwrap_saved[i][0] = readl(spm->pwrap + PWRAP_DVFS_ADR(i));
		spm->pwrap_saved[i][1] = readl(spm->pwrap + PWRAP_DVFS_WDATA(i));
		writel(cmds[i][0], spm->pwrap + PWRAP_DVFS_ADR(i));
		writel(cmds[i][1], spm->pwrap + PWRAP_DVFS_WDATA(i));
	}
	spm->pwrap_prepared = true;
}

static void mt6797_spm_guard_arm(struct mt6797_spm *spm)
{
	spm->wdt_mode = readl(spm->wdt + WDT_MODE);
	spm->wdt_length = readl(spm->wdt + WDT_LENGTH);
	writel(((MT6797_SPM_GUARD_SEC * 64) << 5) | WDT_LENGTH_KEY,
	       spm->wdt + WDT_LENGTH);
	writel(WDT_RST_RELOAD, spm->wdt + WDT_RST);
	writel((spm->wdt_mode & ~(WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN)) |
	       WDT_MODE_EN | WDT_MODE_KEY, spm->wdt + WDT_MODE);
}

static void mt6797_spm_guard_kick(struct mt6797_spm *spm)
{
	writel(WDT_RST_RELOAD, spm->wdt + WDT_RST);
}

static void mt6797_spm_guard_disarm(struct mt6797_spm *spm)
{
	writel(spm->wdt_mode | WDT_MODE_KEY, spm->wdt + WDT_MODE);
	writel((spm->wdt_length & GENMASK(15, 5)) | WDT_LENGTH_KEY,
	       spm->wdt + WDT_LENGTH);
	writel(WDT_RST_RELOAD, spm->wdt + WDT_RST);
}

/*
 * PMIC part of spm_suspend_pre_process(), mt_spm_sleep.c:482-580. The guard
 * watchdog runs from here to .finish, so that a hang while the secondary CPUs
 * go offline or come back (A72 cluster power-down and power-up spin in the
 * firmware with interrupts masked) or in the noirq phases resets the board.
 */
static int mt6797_spm_suspend_prepare(void)
{
	struct mt6797_spm *spm = mt6797_spm_sleep;
	struct regmap *pmic = spm->pmic;
	u32 hwcid, lq, vsleep;
	int ret;

	spm->suspend_flags = pcm_flags ?: spm->base_flags;
	/* Infrastructure power-down requires the vendor UART restore. */
	if (!(spm->suspend_flags & SPM_FLAG_DIS_INFRA_PDN))
		return -EINVAL;

	mt6797_spm_guard_arm(spm);
	spm->prepared = true;

	ret = regmap_read(pmic, MT6351_HWCID, &hwcid) ?:
	      regmap_read(pmic, MT6351_VCORE_ANA_CON7, &lq) ?:
	      regmap_read(pmic, MT6351_SMPS_ANA_CON9, &vsleep) ?:
	      regmap_read(pmic, MT6351_STRUP_CON4, &spm->pmic_strup4) ?:
	      regmap_read(pmic, MT6351_STRUP_CON6, &spm->pmic_strup6) ?:
	      regmap_read(pmic, MT6351_VGPU_ANA_CON7, &spm->pmic_vgpu7);
	if (ret)
		return ret;
	spm->pmic_saved = true;

	/* __spm_pmic_low_iq_mode(1), __spm_pmic_pg_force_on(), mt_spm_internal.c:1384-1445 */
	ret = regmap_set_bits(pmic, MT6351_VGPU_ANA_CON7, VGPU_LOW_IQ) ?:
	      regmap_set_bits(pmic, MT6351_STRUP_CON4, STRUP_DIG_IO_PG_FORCE) ?:
	      regmap_set_bits(pmic, MT6351_STRUP_CON6, RG_STRUP_VIO18_PG_ENB);
	if (ret)
		return ret;

	/* mt_spm_update_pmic_wrap() for HWCID 0x5140, mt_spm.c:1456-1458 */
	mt6797_spm_pwrap_suspend(spm, hwcid == 0x5140 ? MT6351_BUCK_VSRAM_PROC_CON5 :
				 MT6351_BUCK_VSRAM_PROC_CON4, lq, vsleep);

	return 0;
}

/* PMIC part of spm_suspend_post_process(), mt_spm_sleep.c:584-603 */
static void mt6797_spm_suspend_finish(void)
{
	struct mt6797_spm *spm = mt6797_spm_sleep;
	unsigned int i;

	if (!spm->prepared)
		return;
	spm->prepared = false;
	mt6797_spm_guard_disarm(spm);
	if (!spm->pmic_saved)
		return;
	spm->pmic_saved = false;

	/* Restore the wrapper table only if prepare got far enough to save it. */
	for (i = 0; spm->pwrap_prepared && i < PWRAP_DVFS_CMDS; i++) {
		writel(spm->pwrap_saved[i][0], spm->pwrap + PWRAP_DVFS_ADR(i));
		writel(spm->pwrap_saved[i][1], spm->pwrap + PWRAP_DVFS_WDATA(i));
	}
	spm->pwrap_prepared = false;
	regmap_update_bits(spm->pmic, MT6351_VGPU_ANA_CON7, VGPU_LOW_IQ,
			   spm->pmic_vgpu7);
	regmap_update_bits(spm->pmic, MT6351_STRUP_CON4, STRUP_DIG_IO_PG_FORCE,
			   spm->pmic_strup4);
	regmap_update_bits(spm->pmic, MT6351_STRUP_CON6, RG_STRUP_VIO18_PG_ENB,
			   spm->pmic_strup6);
}

static void mt6797_spm_gic_wait_rwp(struct mt6797_spm *spm)
{
	u32 ctlr;

	if (readl_relaxed_poll_timeout_atomic(spm->gicd + GICD_CTLR, ctlr,
					      !(ctlr & GICD_CTLR_RWP), 1, 1000))
		dev_warn(spm->dev, "GICD_CTLR.RWP stuck\n");
}

/* mt_irq_mask_all() and mt_irq_unmask_for_sleep(SPM IRQ0), mt_spm_sleep.c:884-885 */
static void mt6797_spm_gic_mask(struct mt6797_spm *spm)
{
	unsigned int i;

	for (i = 1; i < spm->gic_regs; i++) {
		spm->gic_enable[i] = readl_relaxed(spm->gicd + GICD_ISENABLER + 4 * i);
		writel_relaxed(~0U, spm->gicd + GICD_ICENABLER + 4 * i);
	}
	mt6797_spm_gic_wait_rwp(spm);
	writel_relaxed(BIT(spm->spm_intid % 32),
		       spm->gicd + GICD_ISENABLER + 4 * (spm->spm_intid / 32));
}

static void mt6797_spm_gic_restore(struct mt6797_spm *spm)
{
	unsigned int i;

	for (i = 1; i < spm->gic_regs; i++) {
		writel_relaxed(~spm->gic_enable[i], spm->gicd + GICD_ICENABLER + 4 * i);
		writel_relaxed(spm->gic_enable[i], spm->gicd + GICD_ISENABLER + 4 * i);
	}
	mt6797_spm_gic_wait_rwp(spm);
}

static const char * const mt6797_spm_wake_names[32] = {
	"PCM_TIMER", "MD32_WDT", "KP", "APWDT", "APXGPT1", "CONN2AP", "EINT",
	"CONN_WDT", "CCIF0", "LOWBATTERY", "MD32_SPM", "26M_WAKE", "26M_SLEEP",
	"PCM_WDT", "USB_CDSC", "USB_POWERDWN", "C2K_WDT", "EINT_SECURE",
	"CCIF1", "UART0", "AFE", "THERM", "SYS_CIRQ", "MD2_WDT", "CSYSPWREQ",
	"MD1_WDT", "CLDMA", "SEJ", "ALL_MD32", "CPU_IRQ", "APSRC_WAKE",
	"APSRC_SLEEP",
};

/*
 * Suspend-to-RAM through the PCM suspend program, following spm_go_to_sleep()
 * (mt_spm_sleep.c:805-1017) on its path without CPU power-down: the boot CPU
 * (the other CPUs are offline) waits in WFI with ACINACTM set while the PCM
 * program sequences the rest of the system, and wakes on SPM IRQ0 when the
 * program returns. Differences from the vendor sequence:
 *
 * - SPM_FLAG_DIS_CPU_PDN and SPM_FLAG_DIS_INFRA_PDN are set: the CPU and
 *   MCUSYS stay powered, and the vendor refuses infra power-down without CPU
 *   power-down (mt_sleep.c:352). SPM_FLAG_DIS_VCORE_DVS stays set, unlike
 *   in the vendor (mt_spm_sleep.c:931), because the MT6351 sleep modes of
 *   spm_pmic_power_mode() (mt_spm.c:2022) are not programmed. The pcm_flags
 *   parameter overrides the whole flag word.
 * - SPM_FLAG_DIS_VPROC_VSRAM_DVS is set: without it the suspend program
 *   turns the DA9214 buck A off over I2C6 on entry (and on again on exit),
 *   which the vendor only does with the CPUs powered down. Its debug flag
 *   set for a suspend with powered CPUs sets it too (mt_sleep.c:97-103).
 * - No SYS_CIRQ, UART sleep handshake, AFC DAC, BSI or PMIC clock power-down,
 *   thermal ADC flag or VCORE DVFS re-kick: nothing here uses them.
 * - A TOPRGU guard from .prepare to .finish, so the PCM timer is capped
 *   below it. A PCM timer wake-up only kicks the guard and starts the next
 *   sleep from here, without the CPU hotplug and noirq device phases a
 *   .suspend_again round trip would add (up to suspend_cycles sleeps).
 */
static int mt6797_spm_kick(struct mt6797_spm *spm,
			   const struct mt6797_spm_prog *prog, u32 flags,
			   u32 timer, struct mt6797_spm_wake *w)
{
	struct regmap *map = spm->regmap;
	unsigned int i;
	u32 val;
	int ret;

	regmap_read(map, SPM_POWERON_CONFIG_EN, &val);
	if (!(val & SPM_BCLK_CG_EN))
		regmap_write(map, SPM_POWERON_CONFIG_EN,
			     SPM_REGWR_CFG_KEY | SPM_BCLK_CG_EN);

	/* A stale IRQ0 would end the WFI before the PCM program does. */
	regmap_write(map, SPM_IRQ_STA, ISRS_PCM_RETURN);
	regmap_write(map, SPM_SW_INT_CLEAR, PCM_SW_INT_ALL);
	regmap_write(map, SPM_CPU_WAKEUP_EVENT, 0);

	/* spm_set_sysclk_settle(), mt_spm_sleep.c:605-618 */
	regmap_set_bits(map, SPM_CLK_CON, SYS_SETTLE_SEL);
	regmap_write(map, SPM_CLK_SETTLE, 0);
	regmap_read(map, SPM_CLK_SETTLE, &w->md_settle);
	regmap_write(map, SPM_CLK_SETTLE, SPM_SYSCLK_SETTLE - w->md_settle);

	ret = mt6797_spm_load_im(spm, prog->im_addr, prog->code_words,
				 prog->replace);
	if (ret)
		return ret;
	regmap_write(map, SPM_SW_INT_CLEAR, PCM_SW_INT0);

	/* __spm_init_pcm_register(), mt_spm_internal.c:461-472 */
	regmap_read(map, SPM_POWER_ON_VAL0, &val);
	regmap_write(map, SPM_PCM_REG_DATA_INI, val);
	regmap_write(map, SPM_PCM_PWR_IO_EN, PCM_RF_SYNC_R0);
	regmap_write(map, SPM_PCM_PWR_IO_EN, 0);
	regmap_read(map, SPM_POWER_ON_VAL1, &val);
	regmap_write(map, SPM_PCM_REG_DATA_INI, val);
	regmap_write(map, SPM_PCM_PWR_IO_EN, PCM_RF_SYNC_R7);
	regmap_write(map, SPM_PCM_PWR_IO_EN, 0);

	/* __spm_init_event_vector(), mt_spm_internal.c:474-497 */
	for (i = 0; i < MT6797_PCM_VECTOR_COUNT; i++)
		regmap_write(map, SPM_PCM_EVENT_VECTOR(i), prog->vectors[i]);

	/* __spm_set_power_control(), mt_spm_internal.c:623-777 */
	regmap_update_bits(map, SPM_AP_STANDBY_CON, (u32)~SRCCLKENI_MASK_B,
			   prog->sodi ? SODI_AP_STANDBY_CON : SUSPEND_AP_STANDBY_CON);
	/* SODI: SRC_REQ 0 (sc->src_req, F:1378, lane-D port map) */
	regmap_write(map, SPM_SRC_REQ, prog->sodi ? 0 : SUSPEND_SRC_REQ);
	regmap_write(map, SPM_SRC_MASK, SUSPEND_SRC_MASK);
	regmap_write(map, SPM_SRC2_MASK,
		     prog->sodi ? SODI_SRC2_MASK : SUSPEND_SRC2_MASK);
	regmap_set_bits(map, SPM_CLK_CON, CC_SRCLKENA_MASK_0);
	for (i = 0; i < (prog->sodi ? SODI_WFI_EN_COUNT : 10); i++)
		regmap_write(map, SPM_CPU_WFI_EN(i), 1);

	/* __spm_set_wakeup_event(), mt_spm_internal.c:787-835 */
	regmap_write(map, SPM_PCM_TIMER_VAL, timer);
	regmap_read(map, SPM_PCM_CON1, &val);
	regmap_write(map, SPM_PCM_CON1,
		     SPM_REGWR_CFG_KEY | (val & 0xffff) | PCM_TIMER_EN);
	regmap_write(map, SPM_WAKEUP_EVENT_MASK,
		     prog->sodi ? ~SODI_WAKE_SRC : ~wake_src);
	regmap_read(map, SPM_IRQ_MASK, &val);
	regmap_write(map, SPM_IRQ_MASK, (val & ISRM_TWAM) | ISRM_RET_IRQ_AUX);
	if (prog->sodi) {
		/* The program's timer-wake loop compares these, F:1399-1401 */
		regmap_write(map, SPM_SCP_MAILBOX, 1);
		regmap_write(map, SPM_PASR_DPD_3, 0);
	}

	/*
	 * __spm_set_pcm_wdt(1), mt_spm_internal.c:1447-1460; ixoo leaves the
	 * PCM watchdog off for SODI (sodi_pcm_wdt default off).
	 */
	regmap_read(map, SPM_PCM_CON1, &val);
	val &= 0xffff & ~(PCM_WDT_WAKE_MODE | PCM_WDT_EN);
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | val);
	regmap_write(map, SPM_PCM_WDT_VAL, timer + PCM_WDT_TIMEOUT);
	if (!prog->sodi)
		regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | val | PCM_WDT_EN);

	/* __spm_kick_pcm_to_run(), mt_spm_internal.c:837-862 */
	regmap_write(map, SPM_MAS_PAUSE_MASK_B, ~0U);
	regmap_write(map, SPM_MAS_PAUSE2_MASK_B, ~0U);
	regmap_write(map, SPM_PCM_REG_DATA_INI, 0);
	regmap_write(map, SPM_SW_FLAG, flags);
	w->flags = flags;
	regmap_write(map, SPM_SW_RSV_0, 0);
	regmap_set_bits(map, SPM_CLK_CON, SPM_LOCK_INFRA_DCM);
	regmap_write(map, SPM_PCM_PWR_IO_EN, PCM_PWRIO_EN_R0 | PCM_PWRIO_EN_R7);
	regmap_read(map, SPM_PCM_CON0, &val);
	val &= 0xffff & ~(IM_KICK_L | PCM_KICK_L);
	regmap_write(map, SPM_PCM_CON0,
		     SPM_REGWR_CFG_KEY | val | PCM_CK_EN | PCM_KICK_L);
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | val | PCM_CK_EN);

	return 0;
}

/*
 * Read the wake-up status after a kicked program has ended or been given up
 * on, and leave the SPM as at boot. Returns @ret unless the PCM reset fails.
 */
static int mt6797_spm_collect(struct mt6797_spm *spm,
			      struct mt6797_spm_wake *w, int ret)
{
	struct regmap *map = spm->regmap;
	u32 val;

	/* __spm_get_wakeup_status(), mt_spm_internal.c:864-891 */
	regmap_read(map, SPM_PCM_REG_DATA_INI, &w->assert_pc);
	regmap_read(map, SPM_SW_RSV_0, &w->r12);
	regmap_read(map, SPM_PCM_REG12_EXT_DATA, &w->r12_ext);
	regmap_read(map, SPM_WAKEUP_STA, &w->raw_sta);
	regmap_read(map, SPM_WAKEUP_EXT_STA, &w->raw_ext_sta);
	regmap_read(map, SPM_BSI_D0_SR, &w->wake_misc);
	regmap_read(map, SPM_BSI_D1_SR, &w->timer_out);
	regmap_read(map, SPM_PCM_REG13_DATA, &w->r13);
	regmap_read(map, SPM_SUBSYS_IDLE_STA, &w->idle_sta);
	regmap_read(map, SPM_SW_DEBUG, &w->debug_flag);
	regmap_read(map, SPM_BSI_D2_SR, &w->event_reg);
	regmap_read(map, SPM_IRQ_STA, &w->isr);
	regmap_read(map, SPM_PCM_REG0_DATA, &w->r0);
	regmap_read(map, SPM_PCM_REG7_DATA, &w->r7);

	/* spm_clean_after_wakeup() and __spm_clean_after_wakeup(), mt_spm_internal.c:893-918 */
	regmap_read(map, SPM_PCM_CON1, &val);
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY |
		     (val & 0xffff & ~(PCM_WDT_EN | PCM_TIMER_EN)));
	regmap_write(map, SPM_CPU_WAKEUP_EVENT, 0);
	regmap_write(map, SPM_WAKEUP_EVENT_MASK, ~0U);
	regmap_set_bits(map, SPM_IRQ_MASK, ISRM_RET_IRQ_AUX);
	regmap_write(map, SPM_IRQ_STA, ISRS_PCM_RETURN);
	regmap_write(map, SPM_SW_INT_CLEAR, PCM_SW_INT_ALL);

	/*
	 * Leave the SPM as at boot: hand the power IOs back to POWER_ON_VAL0/1,
	 * keeping the r0 clock and memory control bits as the vendor does
	 * before it resets a running PCM (mt_spm_internal.c:347-355), and
	 * reset the PCM. The vendor keeps the finished program in control
	 * until the next PCM user takes over.
	 */
	if (!w->assert_pc)
		regmap_write(map, SPM_POWER_ON_VAL0, w->r0);
	regmap_write(map, SPM_PCM_PWR_IO_EN, 0);

	return mt6797_spm_reset_pcm(spm) ?: ret;
}

static int mt6797_spm_sleep_once(struct mt6797_spm *spm, u32 flags, u32 timer,
				 struct mt6797_spm_wake *w)
{
	u64 t0;
	int ret;

	mt6797_spm_guard_kick(spm);

	/* __spm_check_md_pdn_power_control(), mt_spm_internal.c:1044-1050 */
	if (mt6797_spm_md_conn_off(spm->regmap))
		flags |= SPM_FLAG_DIS_MD_INFRA_PDN;
	else
		flags &= ~SPM_FLAG_DIS_MD_INFRA_PDN;

	ret = mt6797_spm_kick(spm, &spm->suspend, flags, timer, w);
	if (ret)
		return ret;

	/* spm_trigger_wfi_for_sleep() without CPU power-down, mt_spm_sleep.c:655-664 */
	t0 = __arch_counter_get_cntvct();
	writel(readl(spm->mcucfg + MP0_AXI_CONFIG) | ACINACTM, spm->mcucfg + MP0_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP1_AXI_CONFIG) | ACINACTM, spm->mcucfg + MP1_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP2_AXI_CONFIG) | ACINACTM | BIT(0),
	       spm->mcucfg + MP2_AXI_CONFIG);
	dsb(sy);
	wfi();
	writel(readl(spm->mcucfg + MP0_AXI_CONFIG) & ~ACINACTM, spm->mcucfg + MP0_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP1_AXI_CONFIG) & ~ACINACTM, spm->mcucfg + MP1_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP2_AXI_CONFIG) & ~(ACINACTM | BIT(0)),
	       spm->mcucfg + MP2_AXI_CONFIG);
	w->ticks = __arch_counter_get_cntvct() - t0;

	return mt6797_spm_collect(spm, w, 0);
}

static int mt6797_spm_suspend_enter(suspend_state_t state)
{
	struct mt6797_spm *spm = mt6797_spm_sleep;
	u32 timer = clamp_val(suspend_timer, 1, MT6797_SPM_GUARD_SEC - 6) * 32768;
	struct mt6797_spm_wake w;
	unsigned int i, len = 0, sleeps = 0;
	char names[192] = "";
	u64 ticks = 0, pcm_ticks = 0;
	int ret;

	/* pcm_suspend.bin is the program for a CPU in cluster 0, mt_spm_sleep.c:843 */
	if (smp_processor_id() >= 4)
		return -EINVAL;

	raw_spin_lock(&spm->pcm_lock);
	mt6797_spm_gic_mask(spm);
	do {
		ret = mt6797_spm_sleep_once(spm, spm->suspend_flags, timer, &w);
		if (ret)
			break;
		if (w.assert_pc) {
			dev_err(spm->dev, "PCM assert at %u\n", w.assert_pc);
			ret = -EIO;
			break;
		}
		sleeps++;
		ticks += w.ticks;
		pcm_ticks += w.timer_out;
	} while (w.r12 == WAKE_SRC_PCM_TIMER && !w.r12_ext &&
		 (w.wake_misc & WAKE_MISC_REASON_MASK) == WAKE_MISC_PCM_TIMER &&
		 (!suspend_cycles || sleeps < suspend_cycles) &&
		 !pm_wakeup_pending());
	mt6797_spm_gic_restore(spm);
	raw_spin_unlock(&spm->pcm_lock);
	/* A full guard period for the CPU hotplug and noirq resume phases. */
	mt6797_spm_guard_kick(spm);
	if (ret)
		return ret;

	for (i = 0; i < 32; i++)
		if (w.r12 & BIT(i))
			len += scnprintf(names + len, sizeof(names) - len, " %s",
					 mt6797_spm_wake_names[i]);

	dev_info(spm->dev, "wake-up by%s: r12 %#x r12_ext %#x raw %#x/%#x misc %#x isr %#x\n",
		 names, w.r12, w.r12_ext, w.raw_sta, w.raw_ext_sta,
		 w.wake_misc, w.isr);
	dev_info(spm->dev, "%u sleeps, %llu ms (arch counter), %llu ms total (PCM timer), %u ms last; r13 %#x idle %#x debug %#x event %#x r0 %#x r7 %#x flags %#x md_settle %u\n",
		 sleeps, div_u64(ticks * 1000, arch_timer_get_cntfrq()),
		 div_u64(pcm_ticks * 1000, 32768),
		 (u32)(mul_u32_u32(w.timer_out, 1000) >> 15),
		 w.r13, w.idle_sta, w.debug_flag, w.event_reg, w.r0, w.r7,
		 w.flags, w.md_settle);

	return 0;
}

static const struct platform_suspend_ops mt6797_spm_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.prepare = mt6797_spm_suspend_prepare,
	.enter = mt6797_spm_suspend_enter,
	.finish = mt6797_spm_suspend_finish,
};

/*
 * Never enabled through the IRQ core: the suspend entry enables the line at
 * the GIC directly. Requesting it makes SYS_IRQ program its low polarity.
 */
static irqreturn_t mt6797_spm_irq(int irq, void *data)
{
	struct mt6797_spm *spm = data;

	regmap_write(spm->regmap, SPM_IRQ_STA, ISRS_PCM_RETURN);

	return IRQ_HANDLED;
}

static void mt6797_spm_suspend_unregister(void *data)
{
	suspend_set_ops(NULL);
	mt6797_spm_sleep = NULL;
}

static void mt6797_spm_put_device(void *data)
{
	put_device(data);
}

static void mt6797_spm_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

static void __iomem *mt6797_spm_map_compatible(struct device *dev,
					       const char *compatible)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np)
		return NULL;
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return NULL;

	return devm_ioremap(dev, res.start, resource_size(&res));
}

/* Copy a parsed PCM program into its own slot of the PCM program memory. */
static int mt6797_spm_prog_load(struct mt6797_spm *spm,
				const struct mt6797_pcm_image *img,
				struct mt6797_spm_prog *prog)
{
	size_t len = img->code_words * sizeof(u32);
	struct device *dev = spm->dev;
	dma_addr_t dma;
	void *buf;
	int ret;

	buf = dmam_alloc_coherent(dev, len, &dma, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = mt6797_spm_im_addr(spm, dma, len, &prog->im_addr);
	if (ret)
		return dev_err_probe(dev, ret, "PCM program at %pad is out of SPM reach\n",
				     &dma);
	memcpy(buf, img->code, len);
	prog->code_words = img->code_words;
	prog->replace = img->replace;
	memcpy(prog->vectors, img->vectors, sizeof(prog->vectors));

	return 0;
}

static int mt6797_spm_suspend_init(struct platform_device *pdev,
				   struct mt6797_spm *spm,
				   const struct mt6797_pcm_image *img)
{
	struct device *dev = spm->dev;
	struct platform_device *pwrap;
	struct device_node *np;
	struct irq_data *d;
	void __iomem *ver;
	u32 fsm, io, r1, hw_ver;
	int irq, ret;

	regmap_read(spm->regmap, SPM_PCM_FSM_STA, &fsm);
	regmap_read(spm->regmap, SPM_PCM_PWR_IO_EN, &io);
	regmap_read(spm->regmap, SPM_PCM_REG1_DATA, &r1);
	if (mt6797_spm_pcm_in_use(fsm, io, r1))
		return dev_err_probe(dev, -EBUSY, "PCM is in use\n");

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no PCM program memory\n");
	ret = devm_add_action_or_reset(dev, mt6797_spm_release_mem, dev);
	if (ret)
		return ret;

	ret = mt6797_spm_prog_load(spm, img, &spm->suspend);
	if (ret)
		return ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, mt6797_spm_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), spm);
	if (ret)
		return ret;
	for (d = irq_get_irq_data(irq); d->parent_data; d = d->parent_data)
		;
	spm->spm_intid = irqd_to_hwirq(d);

	spm->gicd = mt6797_spm_map_compatible(dev, "arm,gic-v3");
	spm->wdt = mt6797_spm_map_compatible(dev, "mediatek,mt6797-wdt");
	spm->pwrap = mt6797_spm_map_compatible(dev, "mediatek,mt6797-pwrap");
	spm->mcucfg = devm_ioremap(dev, MT6797_MCUCFG_BASE, MT6797_MCUCFG_SIZE);
	if (!spm->gicd || !spm->wdt || !spm->pwrap || !spm->mcucfg)
		return dev_err_probe(dev, -ENODEV,
				     "cannot map the GIC, TOPRGU, PMIC wrapper or MCUCFG\n");
	spm->gic_regs = GICD_TYPER_SPIS(readl(spm->gicd + GICD_TYPER)) / 32;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6797-pwrap");
	pwrap = of_find_device_by_node(np);
	of_node_put(np);
	if (!pwrap)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, mt6797_spm_put_device, &pwrap->dev);
	if (ret)
		return ret;
	spm->pmic = dev_get_regmap(&pwrap->dev, NULL);
	if (!spm->pmic)
		return -EPROBE_DEFER;

	ver = ioremap(MT6797_APHW_VER, sizeof(u32));
	if (!ver)
		return -ENOMEM;
	hw_ver = readl(ver);
	iounmap(ver);

	/* slp_spm_flags (mt_sleep.c:95-108) with the changes listed above */
	spm->base_flags = SPM_FLAG_DIS_CPU_PDN | SPM_FLAG_DIS_INFRA_PDN |
			  SPM_FLAG_DIS_VCORE_DVS | SPM_FLAG_DIS_VCORE_DFS |
			  SPM_FLAG_DIS_DPD | SPM_FLAG_DIS_VPROC_VSRAM_DVS |
			  SPM_FLAG_DIS_SYSRAM_SLEEP;
	if (hw_ver == MT6797_HW_VER_CA01)
		spm->base_flags |= SPM_FLAG_EN_SEGMENT2;

	mt6797_spm_sleep = spm;
	suspend_set_ops(&mt6797_spm_suspend_ops);
	ret = devm_add_action_or_reset(dev, mt6797_spm_suspend_unregister, NULL);
	if (ret)
		return ret;

	dev_info(dev, "suspend-to-RAM registered: HW %#x, flags %#x, wake sources %#x, IRQ0 = INTID %u\n",
		 hw_ver, spm->base_flags, wake_src, spm->spm_intid);

	return 0;
}

/* "mem" takes every online CPU but the boot CPU offline first. */
static bool mt6797_spm_cpus_removable(struct device *dev)
{
	unsigned int cpu;

	for_each_online_cpu(cpu) {
		if (cpu && !cpu_is_hotpluggable(cpu)) {
			dev_info(dev, "suspend-to-RAM not offered: CPU%u cannot go offline\n",
				 cpu);
			return false;
		}
	}

	return true;
}

/*
 * Experimental SODI idle state of CPU0, see SODI_FLAGS. The cpuidle state
 * callbacks carry no driver context.
 */
static struct mt6797_spm *mt6797_spm_sodi;

/* Counter ticks to the earliest armed local timer, U64_MAX if none (F:2317-2336) */
static u64 mt6797_sodi_timer_left(void)
{
	u64 left = U64_MAX, now, cval;
	u32 ctl;

	isb();
	ctl = read_sysreg(cntv_ctl_el0);
	if ((ctl & ARCH_TIMER_CTRL_ENABLE) && !(ctl & ARCH_TIMER_CTRL_IT_MASK)) {
		now = read_sysreg(cntvct_el0);
		cval = read_sysreg(cntv_cval_el0);
		left = min(left, cval > now ? cval - now : 0);
	}
	ctl = read_sysreg(cntp_ctl_el0);
	if ((ctl & ARCH_TIMER_CTRL_ENABLE) && !(ctl & ARCH_TIMER_CTRL_IT_MASK)) {
		now = read_sysreg(cntpct_el0);
		cval = read_sysreg(cntp_cval_el0);
		left = min(left, cval > now ? cval - now : 0);
	}

	return left;
}

/* CPU0 must be the only powered core, MCUSYS goes off with it (F:1243-1266) */
static bool mt6797_sodi_cpus_alone(struct mt6797_spm *spm)
{
	if (num_online_cpus() != 1 || smp_processor_id())
		return false;

	return !(mt6797_spm_read(spm, SPM_CPU_PWR_STATUS) & SODI_CPU_PWR_OTHERS) &&
	       !(mt6797_spm_read(spm, SPM_CPU_PWR_STATUS_2ND) & SODI_CPU_PWR2_OTHERS);
}

/*
 * The SODI admission checks of F:1246-1251 and sodi_busy(), F:1919-1935:
 * returns the refused_busy sub-counter of the first busy guard, or NULL.
 */
static u64 *mt6797_sodi_busy(struct mt6797_spm *spm)
{
	struct mt6797_spm_sodi_stats *st = &spm->sodi_stats;
	u32 cg0, cg1, cg2;

	/* PCM idle after a reset and not running the VCORE DVFS program */
	if ((mt6797_spm_read(spm, SPM_PCM_FSM_STA) & PCM_FSM_STA_MASK) != PCM_FSM_STA_DEF ||
	    mt6797_spm_read(spm, SPM_PCM_REG1_DATA) == PCM_REG1_VCOREFS)
		return &st->refused_pcm;
	/* MD1 and C2K off, spm_off() F:1044-1047 */
	if ((mt6797_spm_read(spm, SPM_MD1_PWR_CON) & 0x1f) != 0x12 ||
	    (mt6797_spm_read(spm, SPM_C2K_PWR_CON) & 0x1f) != 0x12)
		return &st->refused_modem;

	regmap_read(spm->infracfg, INFRA_CG0_STA, &cg0);
	regmap_read(spm->infracfg, INFRA_CG1_STA, &cg1);
	regmap_read(spm->infracfg, INFRA_CG2_STA, &cg2);

	if (!(cg1 & INFRA_CG1_AP_DMA) || (~cg2 & INFRA_CG2_SSUSB) ||
	    (~cg1 & INFRA_CG1_MSDC) || (~cg0 & INFRA_SODI_CG0) ||
	    (~cg1 & INFRA_SODI_CG1) || (~cg2 & INFRA_SODI_CG2))
		return &st->refused_clk;
	/* An interrupt already pending at CPU0 (ISR_EL1.I/F) would wait up to 2 s */
	if (read_sysreg(isr_el1) & (BIT(7) | BIT(6)))
		return &st->refused_irq;

	return NULL;
}

static void mt6797_sodi_gates_read(struct mt6797_spm *spm, u32 cg[3])
{
	regmap_read(spm->infracfg, INFRA_CG0_STA, &cg[0]);
	regmap_read(spm->infracfg, INFRA_CG1_STA, &cg[1]);
	regmap_read(spm->infracfg, INFRA_CG2_STA, &cg[2]);
}

/* Put back a gate the program flipped; a set status bit means gated. */
static bool mt6797_sodi_gate_restore(struct mt6797_spm *spm, u32 before,
				     u32 after, u32 bit, u32 set, u32 clr)
{
	if (!((before ^ after) & bit))
		return false;
	regmap_write(spm->infracfg, (before & bit) ? set : clr, bit);

	return true;
}

/*
 * The SODI program flips the GCE, AUXADC and I2C_APPM gates; ixoo's
 * spm_gates_restore(), F:1019-1042. Returns whether any was put back.
 */
static bool mt6797_sodi_gates_restore(struct mt6797_spm *spm, const u32 *b,
				      const u32 *a)
{
	bool r;

	r = mt6797_sodi_gate_restore(spm, b[0], a[0], INFRA_CG0_GCE,
				     INFRA_CG0_SET, INFRA_CG0_CLR);
	r |= mt6797_sodi_gate_restore(spm, b[1], a[1], INFRA_CG1_AUXADC,
				      INFRA_CG1_SET, INFRA_CG1_CLR);
	r |= mt6797_sodi_gate_restore(spm, b[2], a[2], INFRA_CG2_I2C_APPM,
				      INFRA_CG2_SET, INFRA_CG2_CLR);

	return r;
}

/* cpu_do_idle() without pseudo-NMI handling, which is not exported */
static void __cpuidle mt6797_sodi_wfi(void)
{
	dsb(sy);
	wfi();
}

/* Count the refusal and wait in WFI; the SODI state handles RCU itself */
static int __cpuidle mt6797_sodi_refuse(u64 *counter)
{
	(*counter)++;
	ct_cpuidle_enter();
	mt6797_sodi_wfi();
	ct_cpuidle_exit();

	return 0;
}

static int mt6797_sodi_refuse_busy(struct mt6797_spm_sodi_stats *st, u64 *why)
{
	(*why)++;

	return mt6797_sodi_refuse(&st->refused_busy);
}

/* Whether the GIC delivers @spi low or falling (sysirq inverts it), F:1141-1147 */
static bool mt6797_sodi_spi_inverted(struct mt6797_spm *spm, unsigned int spi)
{
	u32 off = spi < 256 ? MCUCFG_SYSIRQ_POL0 + 4 * (spi / 32) :
			      MCUCFG_SYSIRQ_POL1 + 4 * ((spi - 256) / 32);

	return readl(spm->mcucfg + off) & BIT(spi % 32);
}

/*
 * After the kick and before the GIC mask, record every enabled SPI in
 * SYS_CIRQ with its sensitivity and polarity: spm_cirq_enable(), F:1157-1200
 * (ixoo's default sodi_cirq_level=1: level SPIs too, not edge-only mode), the
 * vendor mt_cirq_clone_gic() and mt_cirq_enable(), mt_sys_cirq.c:310-323 and
 * 460-556. The SPM's own SPI and SYS_CIRQ's output are skipped.
 */
static void mt6797_sodi_cirq_enable(struct mt6797_spm *spm)
{
	unsigned int w, b, line, intid, spi;
	u32 edge, lvl, rise;

	for (w = 0; w < CIRQ_WORDS; w++) {
		writel(~0U, spm->cirq + CIRQ_MASK_SET + 4 * w);
		writel(~0U, spm->cirq + CIRQ_ACK + 4 * w);
		edge = 0;
		lvl = 0;
		rise = 0;
		for (b = 0; b < 32; b++) {
			line = 32 * w + b;
			if (line >= CIRQ_LINES)
				break;
			spi = CIRQ_SPI_FIRST + line;
			intid = 32 + spi;
			if (intid == spm->spm_intid || spi == CIRQ_OWN_SPI)
				continue;
			if (!(readl(spm->gicd + GICD_ISENABLER + 4 * (intid / 32)) &
			      BIT(intid % 32)))
				continue;
			if (readl(spm->gicd + GICD_ICFGR + 4 * (intid / 16)) &
			    BIT(2 * (intid % 16) + 1))
				edge |= BIT(b);
			else
				lvl |= BIT(b);
			if (!mt6797_sodi_spi_inverted(spm, spi))
				rise |= BIT(b);
		}
		writel(edge, spm->cirq + CIRQ_SENS_CLR + 4 * w);
		writel(lvl, spm->cirq + CIRQ_SENS_SET + 4 * w);
		writel(rise, spm->cirq + CIRQ_POL_SET + 4 * w);
		writel((edge | lvl) & ~rise, spm->cirq + CIRQ_POL_CLR + 4 * w);
		writel(edge | lvl, spm->cirq + CIRQ_MASK_CLR + 4 * w);
	}
	writel((readl(spm->cirq + CIRQ_CON) & ~CIRQ_EDGE) | CIRQ_EN,
	       spm->cirq + CIRQ_CON);
}

/*
 * After the wake-up and before the GIC restore: replay the recorded SPIs,
 * acknowledge, disable and mask (spm_cirq_disable(), F:1203-1221; vendor
 * mt_cirq_flush() and mt_cirq_disable(), mt_sys_cirq.c:350-453). Without the
 * acknowledgment a stale status ends the next period at once (ixoo D5r).
 * Returns whether any line was recorded.
 */
static bool mt6797_sodi_cirq_flush(struct mt6797_spm *spm)
{
	unsigned int w;
	u32 sta = 0;

	for (w = 0; w < CIRQ_WORDS; w++)
		sta |= readl(spm->cirq + CIRQ_STA + 4 * w);
	writel(readl(spm->cirq + CIRQ_CON) | CIRQ_FLUSH, spm->cirq + CIRQ_CON);
	for (w = 0; w < CIRQ_WORDS; w++)
		writel(~0U, spm->cirq + CIRQ_ACK + 4 * w);
	writel(readl(spm->cirq + CIRQ_CON) & ~(CIRQ_EN | CIRQ_EDGE),
	       spm->cirq + CIRQ_CON);
	for (w = 0; w < CIRQ_WORDS; w++)
		writel(~0U, spm->cirq + CIRQ_MASK_SET + 4 * w);

	return sta;
}

static int __cpuidle mt6797_sodi_wfi_enter(struct cpuidle_device *dev,
					   struct cpuidle_driver *drv, int index)
{
	mt6797_sodi_wfi();

	return index;
}

/*
 * One SODI period: sodi_idle_enter() and spm_run(), F:2403-2475 and
 * F:1240-1560, without ixoo's test knobs and display/backlight/audio checks;
 * SYS_CIRQ only with its clock in DT. Interrupts are off. The PCM timer ends the period
 * SODI_EXIT_US before the next local timer event, at most SODI_MAX_US.
 */
static int mt6797_sodi_enter(struct cpuidle_device *dev,
			     struct cpuidle_driver *drv, int index)
{
	struct mt6797_spm *spm = mt6797_spm_sodi;
	struct mt6797_spm_sodi_stats *st = &spm->sodi_stats;
	u64 t0 = __arch_counter_get_cntvct(), left, us, end, cntv_cval, cntp_cval;
	u32 cntv, cntp, ticks, val, flags = SODI_FLAGS;
	struct mt6797_spm_wake w = { };
	u32 cg[3], cg_after[3];
	u64 *busy;
	int ret;

	if (!mt6797_sodi_cpus_alone(spm))
		return mt6797_sodi_refuse(&st->refused_cpus);
	if (READ_ONCE(spm->sodi_suspending) || spm->sodi_broken)
		return mt6797_sodi_refuse_busy(st, &st->refused_pcm);
	if (t0 < st->backoff_end)
		return mt6797_sodi_refuse(&st->refused_backoff);

	left = mt6797_sodi_timer_left();
	us = left == U64_MAX ? U64_MAX :
	     mul_u64_u64_div_u64(left, USEC_PER_SEC, arch_timer_get_cntfrq());
	if (us < SODI_MIN_US)
		return mt6797_sodi_refuse(&st->refused_short);

	if (!i2c_trylock_bus(spm->i2c6, I2C_LOCK_ROOT_ADAPTER))
		return mt6797_sodi_refuse_busy(st, &st->refused_i2c);
	if (!raw_spin_trylock(&spm->pcm_lock)) {
		i2c_unlock_bus(spm->i2c6, I2C_LOCK_ROOT_ADAPTER);
		return mt6797_sodi_refuse_busy(st, &st->refused_pcm);
	}
	busy = mt6797_sodi_busy(spm);
	if (busy) {
		raw_spin_unlock(&spm->pcm_lock);
		i2c_unlock_bus(spm->i2c6, I2C_LOCK_ROOT_ADAPTER);
		return mt6797_sodi_refuse_busy(st, busy);
	}

	/* 32768 Hz PCM timer ticks, F:2442-2446 */
	us = min_t(u64, us - SODI_EXIT_US, SODI_MAX_US);
	ticks = max_t(u64, div_u64(us * 32768, USEC_PER_SEC), 1);
	if (spm->base_flags & SPM_FLAG_EN_SEGMENT2)
		flags |= SPM_FLAG_EN_SEGMENT2;

	/*
	 * The local timers must not end the WFI, and a powered-down CPU0
	 * comes back with its timer registers reset (F:2160-2172).
	 */
	cntv = read_sysreg(cntv_ctl_el0);
	cntp = read_sysreg(cntp_ctl_el0);
	cntv_cval = read_sysreg(cntv_cval_el0);
	cntp_cval = read_sysreg(cntp_cval_el0);
	write_sysreg(cntv | ARCH_TIMER_CTRL_IT_MASK, cntv_ctl_el0);
	write_sysreg(cntp | ARCH_TIMER_CTRL_IT_MASK, cntp_ctl_el0);
	isb();

	mt6797_sodi_gates_read(spm, cg);
	ret = mt6797_spm_kick(spm, &spm->sodi, flags, ticks, &w);
	if (ret)
		goto unlock;
	/*
	 * ixoo's order (F:1460-1473): SYS_CIRQ programmed after the kick (before
	 * the PCM reset, periods stopped returning, D5a), then the GIC mask.
	 */
	if (spm->cirq)
		mt6797_sodi_cirq_enable(spm);
	mt6797_spm_gic_mask(spm);
	st->entries++;
	t0 = __arch_counter_get_cntvct();
	/*
	 * PSCI power-down entry as in F:1517-1531, always: with CPU0 powered
	 * the program's master pause can hang at a low operating point
	 * (F:277-283, F:2597-2603). If it fails, the kicked program still
	 * waits for CPU0's standby with DIS_CPU_PDN clear: no WFI until
	 * mt6797_spm_collect() resets the PCM. The program raises its
	 * interrupt after powering CPU0 back on: give it up to 5 ms.
	 */
	dsb(sy);
	ret = cpu_pm_enter();
	if (!ret) {
		ret = psci_cpu_suspend_enter(MT6797_PSCI_CLUSTER_PDN);
		cpu_pm_exit();
	}
	end = __arch_counter_get_cntvct() + arch_timer_get_cntfrq() / 200;
	while (!ret && !(mt6797_spm_read(spm, SPM_IRQ_STA) & ISRS_PCM_RETURN) &&
	       __arch_counter_get_cntvct() < end)
		cpu_relax();
	w.ticks = __arch_counter_get_cntvct() - t0;
	/* F:1593-1595: SYS_CIRQ flushed before the GIC restore */
	if (spm->cirq && mt6797_sodi_cirq_flush(spm))
		st->cirq_flushed++;
	val = mt6797_spm_read(spm, SPM_IRQ_STA);
	if (!ret && !(val & ISRS_PCM_RETURN))
		ret = -ETIMEDOUT;
	ret = mt6797_spm_collect(spm, &w, ret);
	if (!ret && w.assert_pc)
		ret = -EIO;
	mt6797_sodi_gates_read(spm, cg_after);
	if (mt6797_sodi_gates_restore(spm, cg, cg_after))
		st->gates_restored++;
	mt6797_spm_gic_restore(spm);
unlock:
	write_sysreg(cntv_cval, cntv_cval_el0);
	write_sysreg(cntp_cval, cntp_cval_el0);
	write_sysreg(cntv, cntv_ctl_el0);
	write_sysreg(cntp, cntp_ctl_el0);
	isb();
	raw_spin_unlock(&spm->pcm_lock);
	i2c_unlock_bus(spm->i2c6, I2C_LOCK_ROOT_ADAPTER);

	if (ret) {
		/* Stop using the state after any PCM, PSCI or timeout failure. */
		st->errors++;
		spm->sodi_broken = true;
		return 0;
	}
	st->wakes++;
	st->ticks += w.ticks;
	st->last_wake_sta = w.r12;
	/* Back off after SODI_SHORT_RUN short sleeps in a row (F:2370-2382) */
	if (w.ticks < mul_u64_u64_div_u64(SODI_MIN_US, arch_timer_get_cntfrq(),
					  USEC_PER_SEC)) {
		if (++st->short_run >= SODI_SHORT_RUN) {
			st->short_run = 0;
			st->backoff_end = __arch_counter_get_cntvct() +
				mul_u64_u64_div_u64(SODI_BACKOFF_MS,
						    arch_timer_get_cntfrq(),
						    MSEC_PER_SEC);
		}
	} else {
		st->short_run = 0;
	}

	return index;
}

/* ixoo's sodi_idle_driver, F:2480-2502 */
static struct cpuidle_driver mt6797_sodi_driver = {
	.name = "mt6797_sodi",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = mt6797_sodi_wfi_enter,
			.exit_latency = 1,
			.target_residency = 1,
			.name = "WFI",
			.desc = "ARM WFI",
		},
		{
			.enter = mt6797_sodi_enter,
			.exit_latency = SODI_EXIT_US,
			.target_residency = SODI_MIN_US,
			.flags = CPUIDLE_FLAG_RCU_IDLE | CPUIDLE_FLAG_OFF,
			.name = "SODI",
			.desc = "MT6797 SPM SODI (experimental)",
		},
	},
	.state_count = 2,
	.safe_state_index = 0,
};

static int mt6797_sodi_show(struct seq_file *m, void *data)
{
	struct mt6797_spm *spm = dev_get_drvdata(m->private);
	const struct mt6797_spm_sodi_stats *st = &spm->sodi_stats;
	u32 sta = READ_ONCE(st->last_wake_sta);

	seq_printf(m, "entries %llu\nwakes %llu\nerrors %llu\n",
		   st->entries, st->wakes, st->errors);
	seq_printf(m, "refused_cpus %llu\nrefused_busy %llu\n",
		   st->refused_cpus, st->refused_busy);
	seq_printf(m, "refused_clk %llu\nrefused_pcm %llu\nrefused_modem %llu\n",
		   st->refused_clk, st->refused_pcm, st->refused_modem);
	seq_printf(m, "refused_i2c %llu\nrefused_irq %llu\n",
		   st->refused_i2c, st->refused_irq);
	seq_printf(m, "refused_short %llu\nrefused_backoff %llu\n",
		   st->refused_short, st->refused_backoff);
	seq_printf(m, "last_wake_sta %#x\nlast_wake_reason %s\n", sta,
		   sta ? mt6797_spm_wake_names[__ffs(sta)] : "none");
	seq_printf(m, "gates_restored %llu\n", st->gates_restored);
	seq_printf(m, "cirq %s\ncirq_flushed %llu\n",
		   spm->cirq ? "on" : "off", st->cirq_flushed);
	seq_printf(m, "pcm_time_us %llu\n",
		   mul_u64_u64_div_u64(st->ticks, USEC_PER_SEC,
				       arch_timer_get_cntfrq()));

	return 0;
}

/* Refuse SODI from PM_SUSPEND_PREPARE to PM_POST_SUSPEND (ixoo 0871) */
static int mt6797_sodi_pm_notifier(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct mt6797_spm *spm = container_of(nb, struct mt6797_spm, pm_nb);

	if (action == PM_SUSPEND_PREPARE)
		WRITE_ONCE(spm->sodi_suspending, true);
	else if (action == PM_POST_SUSPEND)
		WRITE_ONCE(spm->sodi_suspending, false);

	return NOTIFY_OK;
}

static void mt6797_sodi_unregister(void *data)
{
	struct mt6797_spm *spm = data;

	cpuidle_unregister(&mt6797_sodi_driver);
	unregister_pm_notifier(&spm->pm_nb);
	mt6797_spm_sodi = NULL;
}

static void mt6797_sodi_put_i2c(void *data)
{
	i2c_put_adapter(data);
}

static void mt6797_sodi_debugfs_remove(void *data)
{
	debugfs_remove_recursive(data);
}

/*
 * Load pcm_sodi.bin into its own slot and register the CPU0 cpuidle driver
 * with the SODI state off. Every failure but a deferred SYS_CIRQ clock leaves
 * the suspend entry working.
 */
static int mt6797_spm_sodi_init(struct mt6797_spm *spm)
{
	struct device *dev = spm->dev;
	struct mt6797_pcm_image img;
	const struct firmware *fw;
	struct device_node *np;
	struct dentry *dir;
	struct clk *clk;
	int ret;

	if (firmware_request_nowarn(&fw, MT6797_SPM_FW_SODI, dev)) {
		dev_info(dev, "no %s, no SODI idle state\n", MT6797_SPM_FW_SODI);
		return 0;
	}
	ret = mt6797_pcm_parse(fw->data, fw->size, &img) ?:
	      mt6797_spm_prog_load(spm, &img, &spm->sodi);
	if (ret)
		dev_err(dev, "cannot load %s (%d)\n", MT6797_SPM_FW_SODI, ret);
	else
		dev_info(dev, "%s: %s, %u words\n", MT6797_SPM_FW_SODI,
			 img.version, img.code_words);
	release_firmware(fw);
	if (ret)
		return 0;
	spm->sodi.sodi = true;
	dev_set_drvdata(dev, spm);

	/* Without its bus clock SYS_CIRQ stays untouched and off. */
	clk = devm_clk_get_optional_enabled(dev, "cirq");
	if (IS_ERR(clk)) {
		if (PTR_ERR(clk) == -EPROBE_DEFER)
			return dev_err_probe(dev, -EPROBE_DEFER, "SYS_CIRQ clock\n");
		dev_warn(dev, "no SYS_CIRQ clock (%pe)\n", clk);
	} else if (clk) {
		spm->cirq = devm_ioremap(dev, MT6797_CIRQ_BASE, MT6797_CIRQ_SIZE);
	}
	dev_info(dev, "SODI SYS_CIRQ %s\n", str_on_off(spm->cirq));

	np = of_find_node_by_path(MT6797_I2C6_PATH);
	spm->i2c6 = of_find_i2c_adapter_by_node(np);
	of_node_put(np);
	if (!spm->i2c6) {
		dev_info(dev, "no I2C6 adapter, no SODI idle state\n");
		return 0;
	}
	if (devm_add_action_or_reset(dev, mt6797_sodi_put_i2c, spm->i2c6))
		return 0;

	spm->pm_nb.notifier_call = mt6797_sodi_pm_notifier;
	ret = register_pm_notifier(&spm->pm_nb);
	if (ret)
		return 0;
	mt6797_spm_sodi = spm;
	mt6797_sodi_driver.cpumask = (struct cpumask *)cpumask_of(0);
	ret = cpuidle_register(&mt6797_sodi_driver, NULL);
	if (ret) {
		dev_err(dev, "cannot register the SODI cpuidle driver (%d)\n", ret);
		unregister_pm_notifier(&spm->pm_nb);
		mt6797_spm_sodi = NULL;
		return 0;
	}
	if (devm_add_action_or_reset(dev, mt6797_sodi_unregister, spm))
		return 0;

	dir = debugfs_create_dir("mt6797_spm", NULL);
	debugfs_create_devm_seqfile(dev, "sodi", dir, mt6797_sodi_show);
	if (devm_add_action_or_reset(dev, mt6797_sodi_debugfs_remove, dir))
		return 0;

	dev_info(dev, "experimental SODI idle state registered for CPU0, disabled\n");

	return 0;
}

static int mt6797_spm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_pcm_image image;
	const struct firmware *fw;
	struct mt6797_spm *spm;
	unsigned int i;
	int ret;

	spm = devm_kzalloc(dev, sizeof(*spm), GFP_KERNEL);
	if (!spm)
		return -ENOMEM;
	spm->dev = dev;
	raw_spin_lock_init(&spm->pcm_lock);

	spm->regmap = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(spm->regmap))
		return dev_err_probe(dev, PTR_ERR(spm->regmap),
				     "failed to get the SPM syscon\n");

	spm->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,infracfg");
	if (IS_ERR(spm->infracfg))
		return dev_err_probe(dev, PTR_ERR(spm->infracfg),
				     "failed to get INFRACFG_AO\n");

	ret = request_firmware(&fw, MT6797_SPM_FW_SUSPEND, dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load %s\n",
				     MT6797_SPM_FW_SUSPEND);

	ret = mt6797_pcm_parse(fw->data, fw->size, &image);
	if (ret) {
		dev_err(dev, "invalid PCM firmware %s\n", MT6797_SPM_FW_SUSPEND);
		goto out;
	}

	dev_info(dev, "%s: %s, %u words, session %u, replace %u, secondary %u\n",
		 MT6797_SPM_FW_SUSPEND, image.version, image.code_words,
		 image.session, image.replace, image.secondary);
	for (i = 0; i < MT6797_PCM_VECTOR_COUNT; i++)
		dev_dbg(dev, "event vector %u: %#010x\n", i, image.vectors[i]);

	if (load_verify)
		ret = mt6797_spm_load_verify(spm, &image);
	if (!ret && suspend_mem && mt6797_spm_cpus_removable(dev)) {
		ret = mt6797_spm_suspend_init(pdev, spm, &image);
		if (!ret)
			ret = mt6797_spm_sodi_init(spm);
	}
	if (!load_verify && !suspend_mem)
		dev_info(dev, "hardware access disabled (load_verify=0, suspend_mem=0)\n");

out:
	release_firmware(fw);
	return ret;
}

static const struct of_device_id mt6797_spm_of_match[] = {
	{ .compatible = "mediatek,mt6797-spm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6797_spm_of_match);

static struct platform_driver mt6797_spm_driver = {
	.probe = mt6797_spm_probe,
	.driver = {
		.name = "mt6797-spm",
		.of_match_table = mt6797_spm_of_match,
	},
};
module_platform_driver(mt6797_spm_driver);

MODULE_FIRMWARE(MT6797_SPM_FW_SUSPEND);
MODULE_FIRMWARE(MT6797_SPM_FW_SODI);
MODULE_DESCRIPTION("MediaTek MT6797 System Power Manager driver");
MODULE_LICENSE("GPL");
