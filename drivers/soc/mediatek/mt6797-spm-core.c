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
 * boot CPU waits in plain WFI.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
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
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/string_choices.h>
#include <linux/suspend.h>

#include <asm/arch_timer.h>
#include <asm/barrier.h>

#include "mt6797-spm-pcm.h"

#define MT6797_SPM_FW_SUSPEND		"mediatek/mt6797/pcm_suspend.bin"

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
			   SUSPEND_AP_STANDBY_CON);
	regmap_write(map, SPM_SRC_REQ, SUSPEND_SRC_REQ);
	regmap_write(map, SPM_SRC_MASK, SUSPEND_SRC_MASK);
	regmap_write(map, SPM_SRC2_MASK, SUSPEND_SRC2_MASK);
	regmap_set_bits(map, SPM_CLK_CON, CC_SRCLKENA_MASK_0);
	for (i = 0; i < 10; i++)
		regmap_write(map, SPM_CPU_WFI_EN(i), 1);

	/* __spm_set_wakeup_event(), mt_spm_internal.c:787-835 */
	regmap_write(map, SPM_PCM_TIMER_VAL, timer);
	regmap_read(map, SPM_PCM_CON1, &val);
	regmap_write(map, SPM_PCM_CON1,
		     SPM_REGWR_CFG_KEY | (val & 0xffff) | PCM_TIMER_EN);
	regmap_write(map, SPM_WAKEUP_EVENT_MASK, ~wake_src);
	regmap_read(map, SPM_IRQ_MASK, &val);
	regmap_write(map, SPM_IRQ_MASK, (val & ISRM_TWAM) | ISRM_RET_IRQ_AUX);

	/* __spm_set_pcm_wdt(1), mt_spm_internal.c:1447-1460 */
	regmap_read(map, SPM_PCM_CON1, &val);
	val &= 0xffff & ~(PCM_WDT_WAKE_MODE | PCM_WDT_EN);
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | val);
	regmap_write(map, SPM_PCM_WDT_VAL, timer + PCM_WDT_TIMEOUT);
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

static int mt6797_spm_suspend_init(struct platform_device *pdev,
				   struct mt6797_spm *spm,
				   const struct mt6797_pcm_image *img)
{
	size_t len = img->code_words * sizeof(u32);
	struct device *dev = spm->dev;
	struct platform_device *pwrap;
	struct device_node *np;
	struct irq_data *d;
	void __iomem *ver;
	u32 fsm, io, r1, hw_ver;
	dma_addr_t dma;
	void *buf;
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

	buf = dmam_alloc_coherent(dev, len, &dma, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = mt6797_spm_im_addr(spm, dma, len, &spm->suspend.im_addr);
	if (ret)
		return dev_err_probe(dev, ret, "PCM program at %pad is out of SPM reach\n",
				     &dma);
	memcpy(buf, img->code, len);
	spm->suspend.code_words = img->code_words;
	spm->suspend.replace = img->replace;
	memcpy(spm->suspend.vectors, img->vectors, sizeof(spm->suspend.vectors));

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
	if (!ret && suspend_mem && mt6797_spm_cpus_removable(dev))
		ret = mt6797_spm_suspend_init(pdev, spm, &image);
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
MODULE_DESCRIPTION("MediaTek MT6797 System Power Manager driver");
MODULE_LICENSE("GPL");
