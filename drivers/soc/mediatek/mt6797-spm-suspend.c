// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 suspend-to-RAM through the SPM
 *
 * All CPUs but the boot CPU are offline and the devices are suspended. The PCM
 * suspend program then puts the DRAM into self-refresh and turns the 26 MHz
 * oscillator off, as far as the modem and CONSYS let it, while the boot CPU
 * waits in plain WFI. The module parameters turn on more of what the vendor
 * kernel does, one step at a time.
 *
 * References to the vendor 3.18 kernel are relative to its
 * drivers/misc/mediatek/base/power/ directory. Register map:
 * include/spm_v2/mt_spm_reg_mt6797.h:28-346, 641-646.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqchip/arm-gic-v3.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/suspend.h>

#include <asm/arch_timer.h>
#include <asm/barrier.h>

#include "mt6797-spm.h"

/* SPM registers which only the suspend program needs */
#define  SYS_SETTLE_SEL			BIT(4)		/* SPM_CLK_CON */
#define SPM_CLK_SETTLE			0x010
#define SPM_PCM_WDT_VAL			0x034
#define  PCM_SW_INT0			BIT(0)		/* SPM_SW_INT_CLEAR */
#define SPM_PCM_REG7_DATA		0x11c
#define SPM_PCM_REG13_DATA		0x134
#define SPM_PCM_REG12_EXT_DATA		0x144
#define SPM_WAKEUP_EXT_STA		0x160
#define SPM_SUBSYS_IDLE_STA		0x170
#define SPM_MD1_PWR_CON			0x320
#define SPM_C2K_PWR_CON			0x328
#define SPM_CONN_PWR_CON		0x32c
#define SPM_BSI_D0_SR			0x41c	/* SLEEP_WAKEUP_MISC backup */
#define SPM_BSI_D1_SR			0x420	/* PCM_TIMER_OUT backup */
#define SPM_BSI_D2_SR			0x424	/* PCM_EVENT_REG_STA backup */
#define SPM_SW_DEBUG			0x604

/*
 * Wake sources (PCM R12 bits, include/spm_v2/pcm_def_mt6797.h:188-222).
 * The default is the stock WAKE_SRC_FOR_SUSPEND (mt_spm_sleep.c:166) without
 * the MD32/SCP, C2K, SEJ and SYS_CIRQ sources, none of which has a driver
 * here, and without CONN2AP, which Wi-Fi raises within a second when it is
 * not a Linux wakeup source: PCM timer, keypad, EINT, CONN WDT, CCIF0, USB
 * CD/SC and power-down, secure EINT, CSYSPWREQ, MD1 WDT and CLDMA. CCIF0,
 * MD1 WDT and CLDMA are how the modem calls, for example for a phone call.
 */
#define WAKE_SRC_PCM_TIMER		BIT(0)
#define WAKE_SRC_EINT			BIT(6)
#define WAKE_SRC_DEFAULT		(WAKE_SRC_PCM_TIMER | BIT(2) | WAKE_SRC_EINT | \
					 BIT(7) | BIT(8) | BIT(14) | BIT(15) | \
					 BIT(17) | BIT(24) | BIT(25) | BIT(26))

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
#define SPM_F26M_REQ			BIT(1)
/* For suspend_test: 26 MHz, infra and VRF18, as stock when the SCP wants them */
#define SUSPEND_SRC_REQ_KEEP_ON		(SPM_F26M_REQ | BIT(3) | BIT(4))
#define SUSPEND_SRC_MASK		0x10aa007e
#define SUSPEND_SRC2_MASK		0x00f1001f

/* 3 ms of 32 kHz cycles, mt_spm_sleep.c:96 */
#define SPM_SYSCLK_SETTLE		99
/* PCM WDT margin after the PCM timer, include/spm_v2/mt_spm_internal.h:42 */
#define PCM_WDT_TIMEOUT			(30 * 32768)
/* With the pcm_wdt parameter: before the TOPRGU guard fires */
#define PCM_WDT_TIMEOUT_DEBUG		(2 * 32768)
#define PCM_WDT_SELFTEST		(5 * 32768)
#define WAKE_SRC_PCM_WDT		BIT(13)

/*
 * Blocks outside the SPM that the experimental suspend entry touches
 * directly, each under a temporary arrangement that a mainline version
 * has to replace with a proper interface:
 *
 * - MCUCFG (no DT node yet, vendor mcucfg@10220000): the cluster AXI
 *   ACINACTM bits around WFI, mt_spm_sleep.c:77-82 and 655-664.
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
/*
 * What the reset requests of other blocks do, wd_spmwdt_mode_config() in the
 * stock kernel: bit 1 is the SPM, its interrupt bit has to be clear for a reset.
 */
#define WDT_REQ_MODE			0x30
#define  WDT_REQ_MODE_KEY		0x33000000
#define WDT_REQ_IRQ_EN			0x34
#define  WDT_REQ_IRQ_EN_KEY		0x44000000
#define  WDT_REQ_SPM			BIT(1)
/* The TOPRGU maximum; WDT_LENGTH counts 1/64 s in bits [15:5]. */
#define MT6797_SPM_GUARD_SEC		31
#define SPM_SHORT_SLEEP_SEC		(MT6797_SPM_GUARD_SEC - 6)
/* Vendor _spm_get_wake_period(), spm_v2/mt_spm_internal.c:1472. */
#define SPM_MAX_SLEEP_SEC		(36 * 3600)

static_assert(SPM_MAX_SLEEP_SEC * 32768U <= PCM_TIMER_MAX);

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
#define MT6351_TOP_CON			0x204
#define  RG_SRCLKEN_IN0_HW_MODE		BIT(4)
#define  RG_SRCLKEN_IN1_HW_MODE		BIT(5)
#define  RG_OSC_SEL_HW_MODE		BIT(6)
#define MT6351_TOP_CKPDN_CON1		0x240
#define  RG_RTC_75K_CK_PDN		BIT(2)
#define  RG_RTCDET_CK_PDN		BIT(3)
#define MT6351_TOP_CKPDN_CON2		0x246
#define  RG_RTC_EOSC32_CK_PDN		BIT(13)
#define  RG_TRIM_75K_CK_PDN		BIT(14)
#define MT6351_TOP_CKSEL_CON2		0x26a
#define  RG_SRCVOLTEN_MODE		BIT(4)
#define  RG_VOWEN_MODE			BIT(7)
/* MT6351 analog fields for light load, at the same place for every buck */
#define MT6351_VSRAM_MD_ANA_CON2	0x47a
#define MT6351_VSRAM_MD_ANA_CON4	0x47e
#define MT6351_VSRAM_MD_ANA_CON5	0x480
#define MT6351_VSRAM_MD_ANA_CON7	0x484
#define MT6351_VMODEM_ANA_CON2		0x48e
#define MT6351_VMODEM_ANA_CON4		0x492
#define MT6351_VMODEM_ANA_CON5		0x494
#define MT6351_VMODEM_ANA_CON7		0x498
#define MT6351_VMD1_ANA_CON2		0x4a2
#define MT6351_VMD1_ANA_CON4		0x4a6
#define MT6351_VMD1_ANA_CON5		0x4a8
#define MT6351_VMD1_ANA_CON7		0x4ac
#define MT6351_VS1_ANA_CON2		0x4b6
#define MT6351_VS2_ANA_CON2		0x4ca
#define MT6351_VS2_ANA_CON4		0x4ce
#define MT6351_VS2_ANA_CON5		0x4d0
#define  ANA_PFMOC			GENMASK(8, 6)	/* CON2 */
#define  ANA_NLIM_GATING		BIT(1)		/* CON4 */
#define  ANA_PFM_RIP			GENMASK(6, 4)	/* CON5 */
#define  ANA_VDIFF_ENLOWIQ		BIT(1)		/* CON7 */
/* MT6351 buck CON1 / CON9 offsets from CON0 (spm_pmic_set_buck(), mt_spm.c:1852-1889) */
#define MT6351_BUCK_CON1(con0)		((con0) + 0x2)
#define  BUCK_VOSEL_SEL			GENMASK(5, 3)
#define MT6351_BUCK_CON3(con0)		((con0) + 0x6)
#define  BUCK_SFCHG_RATE		(GENMASK(14, 8) | GENMASK(6, 0))
#define MT6351_BUCK_CON6(con0)		((con0) + 0xc)
#define MT6351_BUCK_CON9(con0)		((con0) + 0x12)
#define  BUCK_TRANS_TD			GENMASK(1, 0)
#define  BUCK_TRANS_CTRL		GENMASK(5, 4)
#define  BUCK_VSLEEP_EN			BIT(8)
#define MT6351_BUCK_VCORE_CON0		0x600
#define MT6351_BUCK_VGPU_CON0		0x614
#define MT6351_BUCK_VMODEM_CON0		0x628
#define MT6351_BUCK_VMD1_CON0		0x63c
#define MT6351_BUCK_VSRAM_MD_CON0	0x650
#define MT6351_BUCK_VS1_CON0		0x664
#define MT6351_BUCK_VS2_CON0		0x678
#define MT6351_BUCK_VSRAM_PROC_CON0	0x6a0
#define  BUCK_VOSEL_CTRL		BIT(1)
#define  VOSEL_SLEEP			GENMASK(6, 0)
/* MT6351 LDO CON0 fields (spm_pmic_set_ldo(), mt_spm.c:1891-1925) */
#define  LDO_EN				BIT(1)
#define  LDO_MODE_CTRL			BIT(2)
#define  LDO_ON_CTRL			BIT(3)
#define  LDO_SRCLK_MODE_SEL		GENMASK(7, 5)
#define  LDO_SRCLK_EN_SEL		GENMASK(13, 11)
#define MT6351_LDO_VA18_CON0		0xa00
#define MT6351_LDO_VUSB33_CON0		0xa16
#define MT6351_LDO_VIO28_CON0		0xa34
#define MT6351_LDO_VIO18_CON0		0xa4c
#define MT6351_LDO_VSRAM_PROC_CON0	0xa5e
#define MT6351_LDO_VA10_CON0		0xa6e
#define MT6351_LDO_VLDO28_CON0		0xa9c
/* VCORE_VOSEL_SLEEP_0P7, mt_spm.c:1766 */
#define MT6351_VCORE_VOSEL_SLEEP_0P7	0x10

/* VOLT_TO_PMIC_VAL(), mt_spm_pmic_wrap.c:53 */
#define MT6351_VSEL(uv)			DIV_ROUND_UP((uv) - 600000, 6250)

/* Groups of PMIC settings, the bits of the pmic_sleep parameter */
#define PMIC_SLEEP_PINS			BIT(0)
#define PMIC_SLEEP_CLOCKS		BIT(1)
#define PMIC_SLEEP_LDOS			BIT(2)
#define PMIC_SLEEP_BUCKS		BIT(3)
#define PMIC_SLEEP_VCORE		BIT(4)
#define PMIC_SLEEP_MODEM		BIT(5)
#define PMIC_SLEEP_VA10_OFF		BIT(6)
#define PMIC_SLEEP_VSRAM		BIT(7)

struct spm_pmic_bits {
	u16 reg, mask, val, group;
};

#define LDO_LOW_POWER_MASK		(LDO_MODE_CTRL | LDO_SRCLK_MODE_SEL)
/* How a buck moves between its normal and its sleep voltage */
#define BUCK_SFCHG_STOCK		0x0411
#define BUCK_TRANS_MASK			(BUCK_TRANS_TD | BUCK_TRANS_CTRL)
#define BUCK_TRANS_STOCK		0x13

/*
 * The sleep settings of the stock kernel. It writes most of them once at boot,
 * in PMIC_INIT_SETTING_V1() (drivers/misc/mediatek/power/mt6797/
 * pmic_initial_setting.c, "init" below), and the others before every suspend,
 * in spm_pmic_power_mode(PMIC_PWR_SUSPEND) (mt_spm.c:2202-2291, "spm" below).
 * Here all of them are only in place during the suspend.
 *
 * Nothing in this table changes a voltage as long as SRCLKEN0 is high, and
 * SRCLKEN0 is only low while the 26 MHz clock is off. The voltages in sleep:
 *
 * - VCORE 0.7 V, what the vendor uses unless the chip is at a moderate
 *   temperature (0.6 V then), spm_vcore_overtemp_ctrl(), mt_spm.c:1953-1981.
 * - VMODEM, VMD1 and VSRAM_MD 0.6 V, the lowest step of these bucks. They only
 *   use it if the modem firmware selects the hardware mode (VOSEL_CTRL).
 * - VSRAM_PROC 0.7 V, only with the CPU cluster powered down.
 * - VS1, VS2, VIO18, VIO28, VA18, VLDO28 and VUSB33 keep their voltage and
 *   change to a mode with a lower quiescent current.
 * - VDRAM, which the vendor also leaves alone here, is not touched.
 *
 * The enable bits stay with the regulator drivers, while the vendor forces
 * every rail on that it touches here. VA18 and VUSB33 are the exception: out
 * of reset they are on through ON_CTRL with a pin selection that is not
 * documented, so nobody knows what they do once the pins count.
 */
static const struct spm_pmic_bits spm_pmic_sleep[] = {
	/* init:236-240 */
	{ MT6351_TOP_CKPDN_CON1, RG_RTC_75K_CK_PDN | RG_RTCDET_CK_PDN,
	  RG_RTC_75K_CK_PDN | RG_RTCDET_CK_PDN, PMIC_SLEEP_CLOCKS },
	{ MT6351_TOP_CKPDN_CON2, RG_RTC_EOSC32_CK_PDN | RG_TRIM_75K_CK_PDN,
	  RG_RTC_EOSC32_CK_PDN | RG_TRIM_75K_CK_PDN, PMIC_SLEEP_CLOCKS },

	/* spm:2276-2281, init:352-353, 363-364, 370-371, 377-378, 386-387, 395-396 */
	{ MT6351_LDO_VUSB33_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_LDOS },
	{ MT6351_LDO_VIO28_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_LDOS },
	{ MT6351_LDO_VLDO28_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_LDOS },
	{ MT6351_LDO_VIO18_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_LDOS },
	{ MT6351_LDO_VA18_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_LDOS },
	{ MT6351_LDO_VA10_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_LDOS },

	/* spm:2260-2271, init:322, 342-343; light load of VS1 and VS2 init:299-304 */
	{ MT6351_BUCK_CON9(MT6351_BUCK_VS1_CON0), BUCK_VSLEEP_EN,
	  BUCK_VSLEEP_EN, PMIC_SLEEP_BUCKS },
	{ MT6351_BUCK_CON1(MT6351_BUCK_VS1_CON0), BUCK_VOSEL_SEL, 0, PMIC_SLEEP_BUCKS },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VS2_CON0), BUCK_VSLEEP_EN,
	  BUCK_VSLEEP_EN, PMIC_SLEEP_BUCKS },
	{ MT6351_BUCK_CON1(MT6351_BUCK_VS2_CON0), BUCK_VOSEL_SEL, 0, PMIC_SLEEP_BUCKS },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VGPU_CON0), BUCK_VSLEEP_EN,
	  BUCK_VSLEEP_EN, PMIC_SLEEP_BUCKS },
	{ MT6351_BUCK_CON1(MT6351_BUCK_VGPU_CON0), BUCK_VOSEL_SEL, 0, PMIC_SLEEP_BUCKS },
	{ MT6351_VS1_ANA_CON2, ANA_PFMOC, FIELD_PREP_CONST(ANA_PFMOC, 6), PMIC_SLEEP_BUCKS },
	{ MT6351_VS2_ANA_CON2, ANA_PFMOC, FIELD_PREP_CONST(ANA_PFMOC, 5), PMIC_SLEEP_BUCKS },
	{ MT6351_VS2_ANA_CON4, ANA_NLIM_GATING, ANA_NLIM_GATING, PMIC_SLEEP_BUCKS },
	{ MT6351_VS2_ANA_CON5, ANA_PFM_RIP, FIELD_PREP_CONST(ANA_PFM_RIP, 1), PMIC_SLEEP_BUCKS },

	/* spm:1968-1970, 2253, init:316 */
	{ MT6351_BUCK_VCORE_CON6, VOSEL_SLEEP, MT6351_VCORE_VOSEL_SLEEP_0P7, PMIC_SLEEP_VCORE },
	{ MT6351_SMPS_ANA_CON9, RG_VCORE_VSLEEP_SEL, 0, PMIC_SLEEP_VCORE },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VCORE_CON0), BUCK_VSLEEP_EN,
	  BUCK_VSLEEP_EN, PMIC_SLEEP_VCORE },
	{ MT6351_BUCK_CON1(MT6351_BUCK_VCORE_CON0), BUCK_VOSEL_SEL, 0, PMIC_SLEEP_VCORE },

	/* init:285-298, 323-341 */
	{ MT6351_BUCK_CON3(MT6351_BUCK_VMODEM_CON0), BUCK_SFCHG_RATE,
	  BUCK_SFCHG_STOCK, PMIC_SLEEP_MODEM },
	{ MT6351_VMODEM_ANA_CON2, ANA_PFMOC, FIELD_PREP_CONST(ANA_PFMOC, 2), PMIC_SLEEP_MODEM },
	{ MT6351_VMODEM_ANA_CON4, ANA_NLIM_GATING, ANA_NLIM_GATING, PMIC_SLEEP_MODEM },
	{ MT6351_VMODEM_ANA_CON5, ANA_PFM_RIP, FIELD_PREP_CONST(ANA_PFM_RIP, 1), PMIC_SLEEP_MODEM },
	{ MT6351_VMODEM_ANA_CON7, ANA_VDIFF_ENLOWIQ, ANA_VDIFF_ENLOWIQ, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON6(MT6351_BUCK_VMODEM_CON0), VOSEL_SLEEP, 0, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VMODEM_CON0), BUCK_TRANS_MASK | BUCK_VSLEEP_EN,
	  BUCK_TRANS_STOCK | BUCK_VSLEEP_EN, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON3(MT6351_BUCK_VMD1_CON0), BUCK_SFCHG_RATE,
	  BUCK_SFCHG_STOCK, PMIC_SLEEP_MODEM },
	{ MT6351_VMD1_ANA_CON2, ANA_PFMOC, FIELD_PREP_CONST(ANA_PFMOC, 2), PMIC_SLEEP_MODEM },
	{ MT6351_VMD1_ANA_CON4, ANA_NLIM_GATING, ANA_NLIM_GATING, PMIC_SLEEP_MODEM },
	{ MT6351_VMD1_ANA_CON5, ANA_PFM_RIP, FIELD_PREP_CONST(ANA_PFM_RIP, 1), PMIC_SLEEP_MODEM },
	{ MT6351_VMD1_ANA_CON7, ANA_VDIFF_ENLOWIQ, ANA_VDIFF_ENLOWIQ, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON6(MT6351_BUCK_VMD1_CON0), VOSEL_SLEEP, 0, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VMD1_CON0), BUCK_TRANS_MASK | BUCK_VSLEEP_EN,
	  BUCK_TRANS_STOCK | BUCK_VSLEEP_EN, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON3(MT6351_BUCK_VSRAM_MD_CON0), BUCK_SFCHG_RATE,
	  BUCK_SFCHG_STOCK, PMIC_SLEEP_MODEM },
	{ MT6351_VSRAM_MD_ANA_CON2, ANA_PFMOC, FIELD_PREP_CONST(ANA_PFMOC, 2), PMIC_SLEEP_MODEM },
	{ MT6351_VSRAM_MD_ANA_CON4, ANA_NLIM_GATING, ANA_NLIM_GATING, PMIC_SLEEP_MODEM },
	{ MT6351_VSRAM_MD_ANA_CON5, ANA_PFM_RIP,
	  FIELD_PREP_CONST(ANA_PFM_RIP, 1), PMIC_SLEEP_MODEM },
	{ MT6351_VSRAM_MD_ANA_CON7, ANA_VDIFF_ENLOWIQ, ANA_VDIFF_ENLOWIQ, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON6(MT6351_BUCK_VSRAM_MD_CON0), VOSEL_SLEEP, 0, PMIC_SLEEP_MODEM },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VSRAM_MD_CON0), BUCK_TRANS_MASK | BUCK_VSLEEP_EN,
	  BUCK_TRANS_STOCK | BUCK_VSLEEP_EN, PMIC_SLEEP_MODEM },

	/* spm:2286, 0x020e: VA10 is off while SRCLKEN0 is low */
	{ MT6351_LDO_VA10_CON0, LDO_ON_CTRL | LDO_SRCLK_EN_SEL, LDO_ON_CTRL, PMIC_SLEEP_VA10_OFF },

	/* spm:1986-2003, init:347-351, 441-444 */
	{ MT6351_BUCK_CON3(MT6351_BUCK_VSRAM_PROC_CON0), BUCK_SFCHG_RATE,
	  BUCK_SFCHG_STOCK, PMIC_SLEEP_VSRAM },
	{ MT6351_BUCK_CON6(MT6351_BUCK_VSRAM_PROC_CON0), VOSEL_SLEEP, 0x10, PMIC_SLEEP_VSRAM },
	{ MT6351_BUCK_CON9(MT6351_BUCK_VSRAM_PROC_CON0), BUCK_TRANS_MASK | BUCK_VSLEEP_EN,
	  BUCK_TRANS_STOCK | BUCK_VSLEEP_EN, PMIC_SLEEP_VSRAM },
	{ MT6351_BUCK_VSRAM_PROC_CON0, BUCK_VOSEL_CTRL, BUCK_VOSEL_CTRL, PMIC_SLEEP_VSRAM },
	{ MT6351_LDO_VSRAM_PROC_CON0, LDO_LOW_POWER_MASK, LDO_MODE_CTRL, PMIC_SLEEP_VSRAM },

	/* spm:2276, 2280 */
	{ MT6351_LDO_VUSB33_CON0, LDO_ON_CTRL | LDO_EN, LDO_EN, PMIC_SLEEP_PINS },
	{ MT6351_LDO_VA18_CON0, LDO_ON_CTRL | LDO_EN, LDO_EN, PMIC_SLEEP_PINS },

	/*
	 * init:226-228, 439-440, spm:2273. Out of reset the PMIC ignores the
	 * SRCLKEN pins and takes them as high, so nothing above has an effect
	 * without this. Last, when everything the pins act on is set up.
	 */
	{ MT6351_TOP_CKSEL_CON2, RG_SRCVOLTEN_MODE | RG_VOWEN_MODE,
	  RG_SRCVOLTEN_MODE | RG_VOWEN_MODE, PMIC_SLEEP_PINS },
	{ MT6351_TOP_CON, RG_SRCLKEN_IN0_HW_MODE | RG_OSC_SEL_HW_MODE,
	  RG_SRCLKEN_IN0_HW_MODE | RG_OSC_SEL_HW_MODE, PMIC_SLEEP_PINS },
	{ MT6351_TOP_CON, RG_SRCLKEN_IN1_HW_MODE, RG_SRCLKEN_IN1_HW_MODE, PMIC_SLEEP_MODEM },
};

/* The table and the two voltages of spm_pmic_prepare() */
#define SPM_PMIC_SLEEP_MAX	(ARRAY_SIZE(spm_pmic_sleep) + 2)

struct spm_sleep {
	struct mt6797_spm *spm;
	struct regmap *pmic;
	void __iomem *wdt, *pwrap;
	u32 wdt_mode, wdt_length;
	u32 wdt_req, wdt_irq;
	u32 pwrap_saved[PWRAP_DVFS_SLOTS][2];
	u32 pmic_strup4, pmic_strup6, pmic_vgpu7;
	struct spm_pmic_bits pmic_sleep_saved[SPM_PMIC_SLEEP_MAX];
	unsigned int pmic_sleep_n;
	struct mt6797_spm_prog prog;
	u32 base_flags, suspend_flags;
	u32 sleep_seconds;
	bool guard_armed;
	bool pmic_saved;
	bool pwrap_prepared;
};

static bool suspend_mem = true;
module_param(suspend_mem, bool, 0444);
MODULE_PARM_DESC(suspend_mem,
		 "Offer suspend-to-RAM through the SPM (default on)");

static unsigned int suspend_timer;
module_param(suspend_timer, uint, 0644);
MODULE_PARM_DESC(suspend_timer,
		 "PCM wake in seconds, 0 = battery policy (default), 1-129600 = override (up to 25 with CPU on)");

static bool cpu_pdn;
module_param(cpu_pdn, bool, 0644);
MODULE_PARM_DESC(cpu_pdn,
		 "Power the boot CPU and its cluster down in the PCM sleep (PSCI CPU_SUSPEND, experimental, default off)");

static unsigned int pmic_sleep;
module_param(pmic_sleep, hexint, 0644);
MODULE_PARM_DESC(pmic_sleep,
		 "MT6351 sleep settings for suspend: 0x1 follow the SRCLKEN pins (the others need it), 0x2 clocks, 0x4 LDOs, 0x8 VS1/VS2/VGPU, 0x10 VCORE 0.7 V, 0x20 modem rails, 0x40 VA10 off, 0x80 VSRAM_PROC (with cpu_pdn) (experimental, default 0)");

static unsigned int pcm_flags;
module_param(pcm_flags, hexint, 0644);
MODULE_PARM_DESC(pcm_flags, "SPM_SW_FLAG override, 0 = default (plain WFI, no VCORE DVS)");

static unsigned int pcm_wdt;
module_param(pcm_wdt, uint, 0644);
MODULE_PARM_DESC(pcm_wdt,
		 "When the program has not returned 2 s after its timer: 1 = reset by the PCM watchdog, which latches the program state in PCM_WDT_LATCH_*, 2 = wake up; 3 = reset 5 s into any sleep, to test the reset (for debugging, default 0 = 30 s PCM reset margin)");

static unsigned int suspend_test;
module_param(suspend_test, uint, 0644);
MODULE_PARM_DESC(suspend_test,
		 "Run the program without a real sleep: 1 = the CPU stays awake, so the program waits at its start until its timer or watchdog ends it, 2 = sleep, but keep the 26 MHz clock and the infra power on (default 0 = off)");

static unsigned int wake_src = WAKE_SRC_DEFAULT;
module_param(wake_src, hexint, 0644);
MODULE_PARM_DESC(wake_src, "PCM R12 wake source mask");

/* platform_suspend_ops callbacks carry no context. */
static struct spm_sleep *spm_sleep;

/* is_md_c2k_conn_power_off(), mt_spm_internal.c:1267-1292 */
static bool spm_md_conn_off(struct regmap *map)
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
static void spm_pwrap_suspend(struct spm_sleep *sl, u32 vsram, u32 lq,
			      u32 vsleep)
{
	const u32 cmds[PWRAP_DVFS_SLOTS][2] = {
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

	for (i = 0; i < PWRAP_DVFS_SLOTS; i++) {
		sl->pwrap_saved[i][0] = readl(sl->pwrap + PWRAP_DVFS_ADR(i));
		sl->pwrap_saved[i][1] = readl(sl->pwrap + PWRAP_DVFS_WDATA(i));
		writel(cmds[i][0], sl->pwrap + PWRAP_DVFS_ADR(i));
		writel(cmds[i][1], sl->pwrap + PWRAP_DVFS_WDATA(i));
	}
	sl->pwrap_prepared = true;
}

/* Neither watchdog may be in doubt when the system goes to sleep. */
static int spm_guard_arm(struct spm_sleep *sl)
{
	u32 mode, length, req, irq;

	sl->wdt_mode = readl(sl->wdt + WDT_MODE);
	sl->wdt_length = readl(sl->wdt + WDT_LENGTH);
	writel(((MT6797_SPM_GUARD_SEC * 64) << 5) | WDT_LENGTH_KEY,
	       sl->wdt + WDT_LENGTH);
	writel(WDT_RST_RELOAD, sl->wdt + WDT_RST);
	writel((sl->wdt_mode & ~(WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN)) |
	       WDT_MODE_EN | WDT_MODE_KEY, sl->wdt + WDT_MODE);

	/* The PCM watchdog resets through the TOPRGU, mt_spm_sleep.c:868 */
	sl->wdt_req = readl(sl->wdt + WDT_REQ_MODE);
	sl->wdt_irq = readl(sl->wdt + WDT_REQ_IRQ_EN);
	writel(sl->wdt_req | WDT_REQ_SPM | WDT_REQ_MODE_KEY,
	       sl->wdt + WDT_REQ_MODE);
	writel((sl->wdt_irq & ~WDT_REQ_SPM) | WDT_REQ_IRQ_EN_KEY,
	       sl->wdt + WDT_REQ_IRQ_EN);

	mode = readl(sl->wdt + WDT_MODE);
	length = readl(sl->wdt + WDT_LENGTH) & GENMASK(15, 5);
	req = readl(sl->wdt + WDT_REQ_MODE);
	irq = readl(sl->wdt + WDT_REQ_IRQ_EN);
	if ((mode & (WDT_MODE_EN | WDT_MODE_IRQ_EN | WDT_MODE_DUAL_EN)) == WDT_MODE_EN &&
	    length == (MT6797_SPM_GUARD_SEC * 64) << 5 &&
	    (req & WDT_REQ_SPM) && !(irq & WDT_REQ_SPM))
		return 0;

	dev_err(sl->spm->dev, "no watchdog for the sleep: mode %#x, length %#x, requests %#x, irq %#x\n",
		mode, length, req, irq);
	return -EIO;
}

static void spm_guard_kick(struct spm_sleep *sl)
{
	writel(WDT_RST_RELOAD, sl->wdt + WDT_RST);
}

/*
 * Stock disables the AP counter but leaves the PCM reset request enabled
 * across sleep (mt_spm_sleep.c:868 and mtk_wd_suspend()). Its 31 s limit
 * does not apply to the PCM watchdog. Never overwrite the saved mode here.
 */
static int spm_guard_count(struct spm_sleep *sl, bool enable)
{
	u32 mode = readl(sl->wdt + WDT_MODE);

	if (enable) {
		spm_guard_kick(sl);
		mode |= WDT_MODE_EN;
	} else {
		mode &= ~WDT_MODE_EN;
	}
	writel(mode | WDT_MODE_KEY, sl->wdt + WDT_MODE);
	if (!!(readl(sl->wdt + WDT_MODE) & WDT_MODE_EN) == enable &&
	    (readl(sl->wdt + WDT_REQ_MODE) & WDT_REQ_SPM) &&
	    !(readl(sl->wdt + WDT_REQ_IRQ_EN) & WDT_REQ_SPM))
		return 0;

	dev_err(sl->spm->dev, "TOPRGU counter or PCM reset route not as requested\n");
	return -EIO;
}

static void spm_guard_disarm(struct spm_sleep *sl)
{
	u32 val;

	/* Release just the SPM request, leaving other requesters alone. */
	val = readl(sl->wdt + WDT_REQ_MODE) & ~WDT_REQ_SPM;
	writel(val | (sl->wdt_req & WDT_REQ_SPM) | WDT_REQ_MODE_KEY,
	       sl->wdt + WDT_REQ_MODE);
	val = readl(sl->wdt + WDT_REQ_IRQ_EN) & ~WDT_REQ_SPM;
	writel(val | (sl->wdt_irq & WDT_REQ_SPM) | WDT_REQ_IRQ_EN_KEY,
	       sl->wdt + WDT_REQ_IRQ_EN);
	writel(sl->wdt_mode | WDT_MODE_KEY, sl->wdt + WDT_MODE);
	writel((sl->wdt_length & GENMASK(15, 5)) | WDT_LENGTH_KEY,
	       sl->wdt + WDT_LENGTH);
	writel(WDT_RST_RELOAD, sl->wdt + WDT_RST);
}

static int spm_pmic_apply(struct spm_sleep *sl, const struct spm_pmic_bits *bits)
{
	struct spm_pmic_bits *saved = &sl->pmic_sleep_saved[sl->pmic_sleep_n];
	unsigned int val;
	int ret;

	ret = regmap_read(sl->pmic, bits->reg, &val);
	if (ret)
		return ret;
	*saved = *bits;
	saved->val = val & bits->mask;
	sl->pmic_sleep_n++;

	return regmap_update_bits(sl->pmic, bits->reg, bits->mask, bits->val);
}

/* Give the field VOSEL_SLEEP of @to the voltage which @from has now */
static int spm_pmic_copy_vosel(struct spm_sleep *sl, u16 from, u16 to)
{
	struct spm_pmic_bits bits = { .reg = to, .mask = VOSEL_SLEEP };
	unsigned int val;
	int ret;

	ret = regmap_read(sl->pmic, from, &val);
	if (ret)
		return ret;
	bits.val = val & VOSEL_SLEEP;

	return spm_pmic_apply(sl, &bits);
}

static int spm_pmic_prepare(struct spm_sleep *sl, u32 hwcid)
{
	unsigned int i, groups = pmic_sleep;
	int ret;

	/*
	 * The VCORE scaling leaves the buck in hardware mode, where it goes to
	 * VOSEL_SLEEP while SRCLKEN0 is low. Nobody has set that field, so make
	 * it the voltage of the active state.
	 */
	ret = spm_pmic_copy_vosel(sl, MT6351_BUCK_VCORE_CON5, MT6351_BUCK_VCORE_CON6);
	if (ret)
		return ret;

	/* The settings are for this version, init:438 */
	if (hwcid != 0x5140)
		return 0;

	/* The SRAM of a CPU cluster with power needs its normal voltage. */
	if (sl->suspend_flags & SPM_FLAG_DIS_CPU_PDN)
		groups &= ~PMIC_SLEEP_VSRAM;

	/* In hardware mode the normal voltage comes from CON5, not from CON4. */
	if (groups & PMIC_SLEEP_VSRAM) {
		ret = spm_pmic_copy_vosel(sl, MT6351_BUCK_VSRAM_PROC_CON4,
					  MT6351_BUCK_VSRAM_PROC_CON5);
		if (ret)
			return ret;
	}

	for (i = 0; i < ARRAY_SIZE(spm_pmic_sleep); i++) {
		if (!(spm_pmic_sleep[i].group & groups))
			continue;
		ret = spm_pmic_apply(sl, &spm_pmic_sleep[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static void spm_pmic_restore(struct spm_sleep *sl)
{
	while (sl->pmic_sleep_n) {
		struct spm_pmic_bits *saved =
			&sl->pmic_sleep_saved[--sl->pmic_sleep_n];

		regmap_update_bits(sl->pmic, saved->reg, saved->mask, saved->val);
	}
}

/*
 * The Gemini uses the MT6351 ISENSE input on the cell side of its
 * power-path charger. The system-side LBAT comparator is disabled in
 * suspend. Follow get_dynamic_period() for SOC_BY_HW_FG + FG_BAT_INT
 * (vendor drivers/power/mediatek/battery_meter.c), shortening the
 * interval also at low indicated charge. Check even with USB connected.
 */
static u32 spm_battery_period(void)
{
	union power_supply_propval uv, cap;
	struct power_supply *psy;
	int ret;

	if (!of_machine_is_compatible("planet,gemini-pda"))
		return 20;
	if (!IS_REACHABLE(CONFIG_POWER_SUPPLY))
		return 30;

	psy = power_supply_get_by_name("mt6351-fuel-gauge");
	if (!psy)
		return 30;

	ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &uv);
	if (!ret)
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_CAPACITY, &cap);
	power_supply_put(psy);

	if (ret || uv.intval <= 3500000 || uv.intval > 4500000 ||
	    cap.intval <= 2 || cap.intval > 100)
		return 30;
	if (uv.intval <= 3600000 || cap.intval <= 5)
		return 300;
	return 900;
}

static int spm_suspend_begin(suspend_state_t state)
{
	struct spm_sleep *sl = spm_sleep;

	if (!mt6797_cpus_can_power_off()) {
		dev_err(sl->spm->dev,
			"no suspend-to-RAM: the Cortex-A72 CPUs cannot go offline\n");
		return -EBUSY;
	}

	/* Both the AUXADC and the gauge may sleep. Read before device suspend. */
	sl->sleep_seconds = min_t(u32, suspend_timer, SPM_MAX_SLEEP_SEC) ?:
			    spm_battery_period();

	return 0;
}

/*
 * The guard watchdog runs from here to .finish, so that a hang while the
 * secondary CPUs go offline or come back or in the noirq phases resets the
 * board.
 */
static int spm_suspend_prepare(void)
{
	struct spm_sleep *sl = spm_sleep;

	sl->suspend_flags = pcm_flags ?: sl->base_flags &
			    ~(cpu_pdn ? SPM_FLAG_DIS_CPU_PDN : 0);

	sl->guard_armed = true;

	return spm_guard_arm(sl);
}

static void spm_suspend_finish(void)
{
	struct spm_sleep *sl = spm_sleep;

	if (sl->guard_armed)
		spm_guard_disarm(sl);
	sl->guard_armed = false;
}

/*
 * Take over the PCM and the wrapper slots, then the PMIC part of
 * spm_suspend_pre_process(), mt_spm_sleep.c:482-580. The VCORE and DRAM scaling
 * stops its program in the late phase of the device suspend and needs its own
 * slots for that, so this cannot run earlier. It starts again, with its own
 * slots, voltage and registers, in the early phase of the resume.
 *
 * The core calls .wake after this in any case, also after an error.
 */
static int spm_suspend_prepare_late(void)
{
	struct spm_sleep *sl = spm_sleep;
	struct regmap *pmic = sl->pmic;
	u32 hwcid, lq, vsleep;
	int ret;

	mutex_lock(&mt6797_spm_pcm_lock);
	if (mt6797_spm_pcm_in_use(sl->spm)) {
		dev_err(sl->spm->dev, "another program is using the PCM\n");
		return -EBUSY;
	}

	ret = regmap_read(pmic, MT6351_HWCID, &hwcid) ?:
	      regmap_read(pmic, MT6351_VCORE_ANA_CON7, &lq) ?:
	      regmap_read(pmic, MT6351_SMPS_ANA_CON9, &vsleep) ?:
	      regmap_read(pmic, MT6351_STRUP_CON4, &sl->pmic_strup4) ?:
	      regmap_read(pmic, MT6351_STRUP_CON6, &sl->pmic_strup6) ?:
	      regmap_read(pmic, MT6351_VGPU_ANA_CON7, &sl->pmic_vgpu7);
	if (ret)
		return ret;
	sl->pmic_saved = true;

	/* __spm_pmic_low_iq_mode(1), __spm_pmic_pg_force_on(), mt_spm_internal.c:1384-1445 */
	ret = regmap_set_bits(pmic, MT6351_VGPU_ANA_CON7, VGPU_LOW_IQ) ?:
	      regmap_set_bits(pmic, MT6351_STRUP_CON4, STRUP_DIG_IO_PG_FORCE) ?:
	      regmap_set_bits(pmic, MT6351_STRUP_CON6, RG_STRUP_VIO18_PG_ENB);
	if (ret)
		return ret;

	/* mt_spm_update_pmic_wrap() for HWCID 0x5140, mt_spm.c:1456-1458 */
	spm_pwrap_suspend(sl, hwcid == 0x5140 ? MT6351_BUCK_VSRAM_PROC_CON5 :
			  MT6351_BUCK_VSRAM_PROC_CON4, lq, vsleep);

	return spm_pmic_prepare(sl, hwcid);
}

/* PMIC part of spm_suspend_post_process(), mt_spm_sleep.c:584-603 */
static void spm_suspend_wake(void)
{
	struct spm_sleep *sl = spm_sleep;
	unsigned int i;

	if (sl->pmic_saved) {
		spm_pmic_restore(sl);
		regmap_update_bits(sl->pmic, MT6351_VGPU_ANA_CON7, VGPU_LOW_IQ,
				   sl->pmic_vgpu7);
		regmap_update_bits(sl->pmic, MT6351_STRUP_CON4,
				   STRUP_DIG_IO_PG_FORCE, sl->pmic_strup4);
		regmap_update_bits(sl->pmic, MT6351_STRUP_CON6,
				   RG_STRUP_VIO18_PG_ENB, sl->pmic_strup6);
	}
	sl->pmic_saved = false;

	for (i = 0; sl->pwrap_prepared && i < PWRAP_DVFS_SLOTS; i++) {
		writel(sl->pwrap_saved[i][0], sl->pwrap + PWRAP_DVFS_ADR(i));
		writel(sl->pwrap_saved[i][1], sl->pwrap + PWRAP_DVFS_WDATA(i));
	}
	sl->pwrap_prepared = false;
	mutex_unlock(&mt6797_spm_pcm_lock);
}

static void spm_gic_wait_rwp(struct mt6797_spm *spm)
{
	u32 ctlr;

	if (readl_relaxed_poll_timeout_atomic(spm->gicd + GICD_CTLR, ctlr,
					      !(ctlr & GICD_CTLR_RWP), 1, 1000))
		dev_warn(spm->dev, "GICD_CTLR.RWP stuck\n");
}

/* mt_irq_mask_all() and mt_irq_unmask_for_sleep(SPM IRQ0), mt_spm_sleep.c:884-885 */
void mt6797_spm_gic_mask(struct mt6797_spm *spm)
{
	unsigned int i;

	for (i = 1; i < spm->gic_regs; i++) {
		spm->gic_enable[i] = readl_relaxed(spm->gicd + GICD_ISENABLER + 4 * i);
		writel_relaxed(~0U, spm->gicd + GICD_ICENABLER + 4 * i);
	}
	spm_gic_wait_rwp(spm);
	writel_relaxed(BIT(spm->spm_intid % 32),
		       spm->gicd + GICD_ISENABLER + 4 * (spm->spm_intid / 32));
}

void mt6797_spm_gic_restore(struct mt6797_spm *spm)
{
	unsigned int i;

	for (i = 1; i < spm->gic_regs; i++) {
		writel_relaxed(~spm->gic_enable[i], spm->gicd + GICD_ICENABLER + 4 * i);
		writel_relaxed(spm->gic_enable[i], spm->gicd + GICD_ISENABLER + 4 * i);
	}
	spm_gic_wait_rwp(spm);
}

static const char * const spm_wake_names[32] = {
	"PCM_TIMER", "MD32_WDT", "KP", "APWDT", "APXGPT1", "CONN2AP", "EINT",
	"CONN_WDT", "CCIF0", "LOWBATTERY", "MD32_SPM", "26M_WAKE", "26M_SLEEP",
	"PCM_WDT", "USB_CDSC", "USB_POWERDWN", "C2K_WDT", "EINT_SECURE",
	"CCIF1", "UART0", "AFE", "THERM", "SYS_CIRQ", "MD2_WDT", "CSYSPWREQ",
	"MD1_WDT", "CLDMA", "SEJ", "ALL_MD32", "CPU_IRQ", "APSRC_WAKE",
	"APSRC_SLEEP",
};

static const char *spm_names(char *buf, size_t size, unsigned long bits,
			     const char * const *names)
{
	unsigned int i, len = 0;

	buf[0] = 0;
	for_each_set_bit(i, &bits, 32)
		if (names[i])
			len += scnprintf(buf + len, size - len, " %s",
					 names[i]);

	return buf;
}

/*
 * INFRACFG_AO clock gates that the programs leave in a state of their own: they
 * stop GCE and AUXADC, and start I2C_APPM and stop it again. The SCP clock is
 * on while a program runs, see mt6797_spm_kick().
 */
#define INFRA_SCP_CG			BIT(4)
static const struct {
	u16 set, clr, sta;
	u32 mask;
} spm_prog_cg[SPM_STATUS_CG_REGS] = {
	{ 0x080, 0x084, 0x090, BIT(9) | INFRA_SCP_CG },	/* GCE, SCP */
	{ 0x088, 0x08c, 0x094, BIT(10) },	/* AUXADC */
	{ 0x0a8, 0x0ac, 0x0b0, BIT(1) },	/* I2C_APPM */
};

/*
 * Set the SPM up for @prog and start it, the first half of spm_go_to_sleep()
 * (mt_spm_sleep.c:805-1017). The caller holds the PCM.
 */
int mt6797_spm_kick(struct mt6797_spm *spm, const struct mt6797_spm_prog *prog,
		    u32 flags, u32 timer, struct mt6797_spm_wake *w)
{
	struct regmap *map = spm->regmap;
	unsigned int i;
	u32 val;
	int ret;

	for (i = 0; i < ARRAY_SIZE(spm_prog_cg); i++)
		regmap_read(spm->infracfg, spm_prog_cg[i].sta, &w->cg[i]);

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

	/*
	 * The programs write to the clock control of the SCP (0x100a4034).
	 * Without its clock the next access of the PCM to the bus never ends.
	 * mt6797_spm_collect() stops it again.
	 */
	regmap_write(spm->infracfg, spm_prog_cg[0].clr, INFRA_SCP_CG);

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
			   prog->standby_con);
	regmap_write(map, SPM_SRC_REQ, prog->src_req);
	regmap_write(map, SPM_SRC_MASK, SUSPEND_SRC_MASK);
	regmap_write(map, SPM_SRC2_MASK, prog->src2_mask);
	regmap_set_bits(map, SPM_CLK_CON, CC_SRCLKENA_MASK_0);
	for (i = 0; i < SPM_NUM_CPUS; i++)
		regmap_write(map, SPM_WFI_EN_FIRST + 4 * i, i < prog->num_wfi);

	/* __spm_set_wakeup_event(), mt_spm_internal.c:787-835 */
	regmap_write(map, SPM_PCM_TIMER_VAL, timer);
	regmap_read(map, SPM_PCM_CON1, &val);
	regmap_write(map, SPM_PCM_CON1,
		     SPM_REGWR_CFG_KEY | (val & 0xffff) | PCM_TIMER_EN);
	regmap_write(map, SPM_WAKEUP_EVENT_MASK, ~prog->wake_src);
	regmap_read(map, SPM_IRQ_MASK, &val);
	regmap_write(map, SPM_IRQ_MASK, (val & ISRM_TWAM) | ISRM_RET_IRQ_AUX);

	/*
	 * spm_save_thermal_adc(), mt_spm.c:1948-1950. The suspend program
	 * sleeps again after a timer wake-up until its count of them, in
	 * SCP_MAILBOX, has gone past PASR_DPD_3.
	 */
	regmap_write(map, SPM_SCP_MAILBOX, 1);
	regmap_write(map, SPM_PASR_DPD_3, 0);

	/* __spm_set_pcm_wdt(1), mt_spm_internal.c:1447-1460 */
	regmap_read(map, SPM_PCM_CON1, &val);
	val &= 0xffff & ~(PCM_WDT_WAKE_MODE | PCM_WDT_EN);
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | val);
	if (prog->wdt) {
		u32 wdt = pcm_wdt == 3 ? PCM_WDT_SELFTEST : timer +
			  (pcm_wdt ? PCM_WDT_TIMEOUT_DEBUG : PCM_WDT_TIMEOUT);

		val |= PCM_TIMER_EN | PCM_WDT_EN | (pcm_wdt == 2 ? PCM_WDT_WAKE_MODE : 0);
		regmap_write(map, SPM_PCM_WDT_VAL, wdt);
		regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | val);

		/* Without these the program may never give the system back. */
		if (((mt6797_spm_read(spm, SPM_PCM_CON1) ^ val) &
		     (PCM_TIMER_EN | PCM_WDT_EN | PCM_WDT_WAKE_MODE)) ||
		    mt6797_spm_read(spm, SPM_PCM_WDT_VAL) != wdt ||
		    mt6797_spm_read(spm, SPM_PCM_TIMER_VAL) != timer ||
		    mt6797_spm_read(spm, SPM_SRC_REQ) != prog->src_req) {
			dev_err(spm->dev, "timer, watchdog or requests did not take the values\n");
			mt6797_spm_collect(spm, w);
			return -EIO;
		}
	}

	/* __spm_kick_pcm_to_run(), mt_spm_internal.c:837-862 */
	regmap_write(map, SPM_MAS_PAUSE_MASK_B, ~0U);
	regmap_write(map, SPM_MAS_PAUSE2_MASK_B, ~0U);
	regmap_write(map, SPM_PCM_REG_DATA_INI, 0);
	regmap_write(map, SPM_SW_FLAG, flags);
	w->flags = flags;
	regmap_write(map, SPM_SW_RSV(0), 0);
	regmap_set_bits(map, SPM_CLK_CON, SPM_LOCK_INFRA_DCM);

	/*
	 * The PCM timer and reset watchdog have both been read back.
	 * Before the AP counter stops, check that the wake sources,
	 * including the timer, are actually enabled.
	 */
	if (prog->guard) {
		ret = regmap_read(map, SPM_WAKEUP_EVENT_MASK, &val);
		if (ret || (val & prog->wake_src)) {
			mt6797_spm_collect(spm, w);
			return ret ?: -EIO;
		}
		ret = spm_guard_count(prog->guard, false);
		if (ret)
			goto abort;
	}

	/*
	 * The earlier check could only see sources enabled by the last
	 * program. Check again with the suspend mask in effect.
	 */
	if (prog->check_wake_src) {
		ret = regmap_read(map, SPM_WAKEUP_STA, &val);
		if (ret || (val & prog->wake_src)) {
			if (!ret)
				dev_info(spm->dev, "wake event pending before PCM start: %#x\n",
					 val & prog->wake_src);
			ret = ret ?: -EBUSY;
			goto abort;
		}
	}
	regmap_write(map, SPM_PCM_PWR_IO_EN, PCM_PWRIO_EN_R0 | PCM_PWRIO_EN_R7);
	regmap_read(map, SPM_PCM_CON0, &val);
	val &= 0xffff & ~(IM_KICK_L | PCM_KICK_L);
	regmap_write(map, SPM_PCM_CON0,
		     SPM_REGWR_CFG_KEY | val | PCM_CK_EN | PCM_KICK_L);
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | val | PCM_CK_EN);

	return 0;

abort:
	if (prog->guard && spm_guard_count(prog->guard, true))
		ret = -EIO;
	return mt6797_spm_collect(spm, w) ?: ret;
}

/* Read out why the program ended, and leave the SPM as at boot */
int mt6797_spm_collect(struct mt6797_spm *spm, struct mt6797_spm_wake *w)
{
	struct regmap *map = spm->regmap;
	unsigned int i;
	u32 val;

	for (i = 0; i < ARRAY_SIZE(spm_prog_cg); i++) {
		regmap_read(spm->infracfg, spm_prog_cg[i].sta, &val);
		val = (val ^ w->cg[i]) & spm_prog_cg[i].mask;
		/* a bit that is set means a stopped clock */
		if (val & w->cg[i])
			regmap_write(spm->infracfg, spm_prog_cg[i].set,
				     val & w->cg[i]);
		if (val & ~w->cg[i])
			regmap_write(spm->infracfg, spm_prog_cg[i].clr,
				     val & ~w->cg[i]);
	}

	/* __spm_get_wakeup_status(), mt_spm_internal.c:864-891 */
	regmap_read(map, SPM_PCM_REG_DATA_INI, &w->assert_pc);
	regmap_read(map, SPM_SW_RSV(0), &w->r12);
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

	return mt6797_spm_reset_pcm(spm);
}

/*
 * Suspend-to-RAM through the PCM suspend program, following spm_go_to_sleep()
 * (mt_spm_sleep.c:805-1017) on its path without CPU power-down: the boot CPU
 * (the other CPUs are offline) waits in WFI with ACINACTM set while the PCM
 * program sequences the rest of the system, and wakes on SPM IRQ0 when the
 * program returns. Differences from the vendor sequence:
 *
 * - SPM_FLAG_DIS_CPU_PDN and SPM_FLAG_DIS_INFRA_PDN are set: the CPU and
 *   MCUSYS stay powered, and the vendor refuses infra power-down without CPU
 *   power-down (mt_sleep.c:352). cpu_pdn=1 clears DIS_CPU_PDN and enters the
 *   vendor's CPU power-down state instead of plain WFI; the vendor's own
 *   cluster/GIC restore after it (mt_cpuidle.c:737-757) is not reproduced.
 *   SPM_FLAG_DIS_VCORE_DVS stays set, unlike in the vendor
 *   (mt_spm_sleep.c:931), because the MT6351 sleep modes of
 *   spm_pmic_power_mode() (mt_spm.c:2022) are not programmed. The pcm_flags
 *   parameter overrides the whole flag word.
 * - SPM_FLAG_DIS_VPROC_VSRAM_DVS is set: without it the suspend program
 *   turns the DA9214 buck A off over I2C6 on entry (and on again on exit),
 *   which the vendor only does with the CPUs powered down. Its debug flag
 *   set for a suspend with powered CPUs sets it too (mt_sleep.c:97-103).
 * - No SYS_CIRQ, UART sleep handshake, AFC DAC, BSI or PMIC clock power-down
 *   and no thermal ADC flag: nothing here uses them. The VCORE DVFS program is
 *   stopped and started again by its own driver.
 * - A TOPRGU guard around entry and exit. During a long sleep the PCM
 *   watchdog alone guards the sleep. There is one sleep per suspend.
 */
static int spm_sleep_once(struct spm_sleep *sl, u32 flags, u32 timer,
			  struct mt6797_spm_wake *w)
{
	struct mt6797_spm *spm = sl->spm;
	u64 t0;
	u32 val;
	int ret, restart = 0;

	/* __spm_check_md_pdn_power_control(), mt_spm_internal.c:1044-1050 */
	if (spm_md_conn_off(spm->regmap))
		flags |= SPM_FLAG_DIS_MD_INFRA_PDN;
	else
		flags &= ~SPM_FLAG_DIS_MD_INFRA_PDN;

	sl->prog.wake_src = wake_src | (pcm_wdt == 2 ? WAKE_SRC_PCM_WDT : 0);
	if (suspend_test == 1)
		flags |= SPM_FLAG_DIS_CPU_PDN | SPM_FLAG_DIS_VPROC_VSRAM_DVS;

	/*
	 * With a wake-up already pending the program neither powers the CPU off
	 * nor on again, and the CPU would stay in the firmware for good.
	 */
	sl->prog.guard = NULL;
	if (timer > SPM_SHORT_SLEEP_SEC * 32768U) {
		/* Do not trade a missing timer wake for a reset or an endless wait. */
		if (!(sl->prog.wake_src & WAKE_SRC_PCM_TIMER) || pcm_wdt == 2 ||
		    (flags & (SPM_FLAG_DIS_CPU_PDN | SPM_FLAG_DIS_INFRA_PDN)) !=
		    SPM_FLAG_DIS_INFRA_PDN)
			return -EINVAL;
		sl->prog.guard = sl;
	}
	sl->prog.check_wake_src = !(flags & SPM_FLAG_DIS_CPU_PDN);
	if (sl->prog.check_wake_src &&
	    (mt6797_spm_read(spm, SPM_WAKEUP_STA) & sl->prog.wake_src))
		return -EBUSY;

	sl->prog.src_req = SUSPEND_SRC_REQ;
	if (suspend_test == 2)
		sl->prog.src_req |= SUSPEND_SRC_REQ_KEEP_ON;
	else if (sl->prog.wake_src & WAKE_SRC_EINT)
		sl->prog.src_req |= SPM_F26M_REQ;

	ret = mt6797_spm_kick(spm, &sl->prog, flags, timer, w);
	if (ret)
		goto out;

	/*
	 * spm_trigger_wfi_for_sleep(), mt_spm_sleep.c:636-671: with CPU
	 * power-down the PCM program powers the cluster off once the CPU is in
	 * the PSCI power-down WFI, and back on at the wake-up; the CPU then
	 * resumes through cpu_resume. The CPU PM notifiers already ran as a
	 * syscore suspend step. There is no plain WFI after a refused
	 * CPU_SUSPEND: the program would cut the power without a saved context.
	 */
	t0 = __arch_counter_get_cntvct();
	w->pdn_ret = 0;
	w->wait_ret = 0;
	if (suspend_test == 1) {
		/* The program cannot go past its wait for the WFI of this CPU. */
		w->wait_ret = read_poll_timeout_atomic(mt6797_spm_read, val,
						       val & ISRS_PCM_RETURN, 1000,
						       (timer / 32768 + 3) * USEC_PER_SEC,
						       false, spm, SPM_IRQ_STA);
		goto woken;
	}
	if (!(flags & SPM_FLAG_DIS_CPU_PDN)) {
		/*
		 * A wake during the kick can let the program finish before
		 * the CPU reaches WFI. In that case stay on and let the PCM
		 * finish, as in the spinning test. Do not enter PSCI once
		 * there is no longer a program to turn the CPU back on.
		 */
		if ((mt6797_spm_read(spm, SPM_WAKEUP_STA) & sl->prog.wake_src) ||
		    (mt6797_spm_read(spm, SPM_IRQ_STA) & ISRS_PCM_RETURN)) {
			w->pdn_ret = -EBUSY;
		} else {
			w->pdn_ret = psci_cpu_suspend_enter(MT6797_PSCI_CLUSTER_PDN);
			if (w->pdn_ret)
				goto woken;
		}

		/* The program still runs for a moment after it powers the CPU on. */
		w->wait_ret = read_poll_timeout_atomic(mt6797_spm_read, val,
						       val & ISRS_PCM_RETURN, 10, 5000,
						       false, spm, SPM_IRQ_STA);
		goto woken;
	}
	writel(readl(spm->mcucfg + MP0_AXI_CONFIG) | ACINACTM, spm->mcucfg + MP0_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP1_AXI_CONFIG) | ACINACTM, spm->mcucfg + MP1_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP2_AXI_CONFIG) | ACINACTM | BIT(0),
	       spm->mcucfg + MP2_AXI_CONFIG);
	/* Nothing may touch the SPM while the program still runs. */
	do {
		dsb(sy);
		wfi();
	} while (!(mt6797_spm_read(spm, SPM_IRQ_STA) & ISRS_PCM_RETURN));
	writel(readl(spm->mcucfg + MP0_AXI_CONFIG) & ~ACINACTM, spm->mcucfg + MP0_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP1_AXI_CONFIG) & ~ACINACTM, spm->mcucfg + MP1_AXI_CONFIG);
	writel(readl(spm->mcucfg + MP2_AXI_CONFIG) & ~(ACINACTM | BIT(0)),
	       spm->mcucfg + MP2_AXI_CONFIG);
woken:
	if (sl->prog.guard)
		restart = spm_guard_count(sl, true);
	w->ticks = __arch_counter_get_cntvct() - t0;
	if (w->wait_ret)
		dev_err(spm->dev, "the program did not end: irq %#x pc %#x\n",
			mt6797_spm_read(spm, SPM_IRQ_STA),
			mt6797_spm_read(spm, SPM_PCM_REG15_DATA));

	ret = mt6797_spm_collect(spm, w) ?: restart;
out:
	regmap_write(spm->regmap, SPM_SRC_REQ, SUSPEND_SRC_REQ);

	return ret;
}

static int spm_suspend_enter(suspend_state_t state)
{
	struct spm_sleep *sl = spm_sleep;
	u32 seconds = sl->sleep_seconds;
	struct mt6797_spm_wake w;
	char names[192];
	int ret;

	/* pcm_suspend.bin is the program for a CPU in cluster 0, mt_spm_sleep.c:843 */
	if (smp_processor_id() >= 4)
		return -EINVAL;

	/* Keep the short guard and bounded poll for CPU-on trials. */
	if ((sl->suspend_flags & SPM_FLAG_DIS_CPU_PDN) || suspend_test == 1)
		seconds = min_t(u32, seconds, SPM_SHORT_SLEEP_SEC);

	/* for debugfs: what is still on when all devices are suspended */
	mt6797_spm_read_status(sl->spm, sl->spm->sleep_status);
	sl->spm->slept = true;

	mt6797_spm_gic_mask(sl->spm);
	/* Start with a full period for PCM setup. */
	spm_guard_kick(sl);
	ret = spm_sleep_once(sl, sl->suspend_flags, seconds * 32768U, &w);
	mt6797_spm_gic_restore(sl->spm);
	/* A full guard period for the CPU hotplug and noirq resume phases. */
	spm_guard_kick(sl);
	if (ret)
		return ret;
	if (w.assert_pc) {
		dev_err(sl->spm->dev, "PCM assert at %u\n", w.assert_pc);
		return -EIO;
	}
	if (w.pdn_ret) {
		if (w.pdn_ret == -EBUSY) {
			dev_info(sl->spm->dev, "wake during PCM start: r12 %#x raw %#x\n",
				 w.r12, w.raw_sta);
			return w.wait_ret ?: -EBUSY;
		}
		dev_err(sl->spm->dev, "CPU_SUSPEND %#x refused (%d)\n",
			MT6797_PSCI_CLUSTER_PDN, w.pdn_ret);
		return w.pdn_ret;
	}

	dev_info(sl->spm->dev, "wake-up by%s: r12 %#x r12_ext %#x raw %#x/%#x misc %#x isr %#x\n",
		 spm_names(names, sizeof(names), w.r12, spm_wake_names),
		 w.r12, w.r12_ext, w.raw_sta, w.raw_ext_sta,
		 w.wake_misc, w.isr);
	dev_info(sl->spm->dev, "slept %llu ms (arch counter), %llu ms (PCM timer); r13 %#x idle %#x debug %#x event %#x r0 %#x r7 %#x flags %#x md_settle %u\n",
		 div_u64(w.ticks * 1000, arch_timer_get_cntfrq()),
		 mul_u32_u32(w.timer_out, 1000) >> 15,
		 w.r13, w.idle_sta, w.debug_flag, w.event_reg, w.r0, w.r7,
		 w.flags, w.md_settle);
	dev_info(sl->spm->dev, "requests at wake-up:%s\n",
		 spm_names(names, sizeof(names), w.r13, mt6797_spm_r13_names));

	return w.wait_ret;
}

static const struct platform_suspend_ops spm_suspend_ops = {
	.valid = suspend_valid_only_mem,
	.begin = spm_suspend_begin,
	.prepare = spm_suspend_prepare,
	.prepare_late = spm_suspend_prepare_late,
	.enter = spm_suspend_enter,
	.wake = spm_suspend_wake,
	.finish = spm_suspend_finish,
};

/*
 * Never enabled through the IRQ core: the suspend entry enables the line at
 * the GIC directly. Requesting it makes SYS_IRQ program its low polarity.
 */
static irqreturn_t spm_irq(int irq, void *data)
{
	struct mt6797_spm *spm = data;

	regmap_write(spm->regmap, SPM_IRQ_STA, ISRS_PCM_RETURN);

	return IRQ_HANDLED;
}

static void spm_suspend_unregister(void *data)
{
	suspend_set_ops(NULL);
	spm_sleep = NULL;
}

static void spm_put_device(void *data)
{
	put_device(data);
}

static void spm_release_mem(void *data)
{
	of_reserved_mem_device_release(data);
}

static void __iomem *spm_map_compatible(struct device *dev,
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

/* Copy a parsed program to its own place in the memory the PCM fetches from */
int mt6797_spm_prog_load(struct mt6797_spm *spm, const struct mt6797_pcm_image *img,
			 struct mt6797_spm_prog *prog)
{
	size_t len = img->code_words * sizeof(u32);
	dma_addr_t dma;
	void *buf;
	int ret;

	buf = dmam_alloc_coherent(spm->dev, len, &dma, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = mt6797_spm_im_addr(spm, dma, len, &prog->im_addr);
	if (ret)
		return dev_err_probe(spm->dev, ret,
				     "PCM program at %pad is out of SPM reach\n", &dma);
	memcpy(buf, img->code, len);
	prog->code_words = img->code_words;
	prog->replace = img->replace;
	memcpy(prog->vectors, img->vectors, sizeof(prog->vectors));

	return 0;
}

int mt6797_spm_suspend_init(struct platform_device *pdev, struct mt6797_spm *spm,
			    const struct mt6797_pcm_image *img)
{
	struct device *dev = spm->dev;
	struct platform_device *pwrap;
	struct device_node *np;
	struct spm_sleep *sl;
	struct irq_data *d;
	void __iomem *ver;
	u32 hw_ver;
	int irq, ret;

	if (!suspend_mem)
		return 0;

	sl = devm_kzalloc(dev, sizeof(*sl), GFP_KERNEL);
	if (!sl)
		return -ENOMEM;
	sl->spm = spm;

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no PCM program memory\n");
	ret = devm_add_action_or_reset(dev, spm_release_mem, dev);
	if (ret)
		return ret;

	ret = mt6797_spm_prog_load(spm, img, &sl->prog);
	if (ret)
		return ret;
	sl->prog.standby_con = SUSPEND_AP_STANDBY_CON;
	sl->prog.src2_mask = SUSPEND_SRC2_MASK;
	sl->prog.num_wfi = SPM_NUM_CPUS;
	sl->prog.wdt = true;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	ret = devm_request_irq(dev, irq, spm_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), spm);
	if (ret)
		return ret;
	for (d = irq_get_irq_data(irq); d->parent_data; d = d->parent_data)
		;
	spm->spm_intid = irqd_to_hwirq(d);

	spm->gicd = spm_map_compatible(dev, "arm,gic-v3");
	sl->wdt = spm_map_compatible(dev, "mediatek,mt6797-wdt");
	sl->pwrap = spm_map_compatible(dev, "mediatek,mt6797-pwrap");
	spm->mcucfg = devm_ioremap(dev, MT6797_MCUCFG_BASE, MT6797_MCUCFG_SIZE);
	if (!spm->gicd || !sl->wdt || !sl->pwrap || !spm->mcucfg)
		return dev_err_probe(dev, -ENODEV,
				     "cannot map the GIC, TOPRGU, PMIC wrapper or MCUCFG\n");
	spm->gic_regs = GICD_TYPER_SPIS(readl(spm->gicd + GICD_TYPER)) / 32;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6797-pwrap");
	pwrap = of_find_device_by_node(np);
	of_node_put(np);
	if (!pwrap)
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, spm_put_device, &pwrap->dev);
	if (ret)
		return ret;
	sl->pmic = dev_get_regmap(&pwrap->dev, NULL);
	if (!sl->pmic)
		return -EPROBE_DEFER;

	ver = ioremap(MT6797_APHW_VER, sizeof(u32));
	if (!ver)
		return -ENOMEM;
	hw_ver = readl(ver);
	iounmap(ver);

	/* slp_spm_flags (mt_sleep.c:95-108) with the changes listed above */
	sl->base_flags = SPM_FLAG_DIS_CPU_PDN | SPM_FLAG_DIS_INFRA_PDN |
			  SPM_FLAG_DIS_VCORE_DVS | SPM_FLAG_DIS_VCORE_DFS |
			  SPM_FLAG_DIS_DPD | SPM_FLAG_DIS_VPROC_VSRAM_DVS |
			  SPM_FLAG_DIS_SYSRAM_SLEEP;
	if (hw_ver == MT6797_HW_VER_CA01)
		spm->chip_flags = SPM_FLAG_EN_SEGMENT2;
	sl->base_flags |= spm->chip_flags;

	spm_sleep = sl;
	suspend_set_ops(&spm_suspend_ops);
	ret = devm_add_action_or_reset(dev, spm_suspend_unregister, NULL);
	if (ret)
		return ret;

	dev_info(dev, "suspend-to-RAM registered: HW %#x, flags %#x, wake sources %#x, IRQ0 = INTID %u\n",
		 hw_ver, sl->base_flags, wake_src, spm->spm_intid);

	return 0;
}
