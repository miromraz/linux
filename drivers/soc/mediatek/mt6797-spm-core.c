// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 System Power Manager (SPM)
 *
 * The SPM is an always-on block at 0x10006000 whose PCM microcontroller runs
 * a firmware program that sequences the system low-power states (suspend,
 * deep idle, SODI). Its registers are shared with the power domain
 * controller through the parent syscon.
 *
 * For now the driver only requests and validates the suspend PCM program.
 * With load_verify=1 it also loads that program into the PCM instruction
 * memory (IM) and reads it back. It never starts the PCM program and never
 * enters a low-power state.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/string_choices.h>

#include "mt6797-spm-pcm.h"

#define MT6797_SPM_FW_SUSPEND		"mediatek/mt6797/pcm_suspend.bin"

/*
 * References to the vendor 3.18 kernel below are relative to its
 * drivers/misc/mediatek/base/power/ directory unless they start with
 * drivers/. Register map: include/spm_v2/mt_spm_reg_mt6797.h:28-346, 641-646.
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

struct mt6797_spm {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *infracfg;
};

static bool load_verify;
module_param(load_verify, bool, 0444);
MODULE_PARM_DESC(load_verify,
		 "Load the suspend PCM program into the SPM and read it back (touches hardware, default off)");

/* mt_spm_internal.c:371-382 */
static int mt6797_spm_reset_pcm(struct mt6797_spm *spm)
{
	u32 val;
	int ret;

	regmap_write(spm->regmap, SPM_PCM_CON0,
		     SPM_REGWR_CFG_KEY | PCM_CK_EN | PCM_SW_RESET);
	ret = regmap_read_poll_timeout(spm->regmap, SPM_PCM_FSM_STA, val,
				       (val & PCM_FSM_STA_MASK) == PCM_FSM_STA_DEF,
				       1, 5000);
	regmap_write(spm->regmap, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN);
	if (ret)
		dev_err(spm->dev, "PCM reset timed out, FSM_STA %#x\n", val);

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

	if ((fsm & PCM_FSM_PCM_KICK) || io || r1 == PCM_REG1_VCOREFS) {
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

	ret = mt6797_spm_reset_pcm(spm);
	if (ret)
		goto restore;

	regmap_write(map, SPM_PCM_CON0,
		     SPM_REGWR_CFG_KEY | PCM_CK_EN | EN_IM_SLEEP_DVS);
	regmap_write(map, SPM_PCM_CON1, SPM_REGWR_CFG_KEY |
		     (con1 & (PCM_WDT_WAKE_MODE | PCM_WDT_EN)) |
		     EVENT_LOCK_EN | SPM_SRAM_ISOINT_B | SPM_SRAM_SLEEP_B |
		     (img->replace ? 0 : IM_NONRP_EN) |
		     MIF_APBEN | SCP_APB_INTERNAL_EN);

	regmap_write(map, SPM_PCM_IM_PTR, addr);
	regmap_write(map, SPM_PCM_IM_LEN, img->code_words - 1);
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN |
		     EN_IM_SLEEP_DVS | IM_KICK_L);
	regmap_write(map, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN |
		     EN_IM_SLEEP_DVS);

	if (regmap_read_poll_timeout(map, SPM_PCM_FSM_STA, fsm,
				     FIELD_GET(PCM_FSM_IM_STATE, fsm) == PCM_FSM_IM_READY,
				     10, 10000))
		dev_warn(dev, "IM fetch not ready, FSM_STA %#x\n", fsm);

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

/*
 * System suspend entry: NOT IMPLEMENTED and not wired to suspend_set_ops().
 *
 * The vendor kernel enters suspend-to-RAM from platform_suspend_ops.enter
 * (spm_v2/mt_sleep.c:294, registered at :482) through spm_go_to_sleep()
 * (spm_v2/mt_spm_sleep.c:805), or spm_go_to_sleep_dpidle() (:373) when 26 MHz
 * must stay on. With the secondary CPUs already offline it does, in order:
 *
 *  1. Pick pcm_suspend.bin for a CPU in cluster 0, pcm_suspend_by_mp1.bin
 *     otherwise (mt_spm_sleep.c:843), and set the PCM timer to
 *     seconds * 32768 (:863, 32 kHz clock).
 *  2. Let TOPRGU accept SPM reset requests and notify the watchdog
 *     (:868-870).
 *  3. PMIC preparation (spm_suspend_pre_process(), :482-580): VCORE low-IQ and
 *     sleep voltage commands in the PMIC wrapper SUSPEND phase table, wrapper
 *     phase switch, clock buffer AFC DAC, BSI/PMIC clock power-down when
 *     MD1/C2K/CONN are off.
 *  4. Under the SPM lock with IRQs off: mask every GIC interrupt except SPM
 *     IRQ0, keep edge-triggered ones visible to SYS_CIRQ, clone the GIC into
 *     SYS_CIRQ and enable it (:884-895), set the SYSCLK settle time (:897,
 *     :605-618) and ask the UART to sleep (:902).
 *  5. __spm_reset_and_init_pcm(), __spm_kick_im_to_fetch(),
 *     __spm_init_pcm_register() (r0/r7 from POWER_ON_VAL0/1) and
 *     __spm_init_event_vector() (:906-912, mt_spm_internal.c:305-497). The IM
 *     load part of this is mt6797_spm_load_verify() above.
 *  6. __spm_set_power_control() (mt_spm_internal.c:623) from suspend_ctrl
 *     (mt_spm_sleep.c:356): SPM_AP_STANDBY_CON WFI/idle masks, SPM_SRC_REQ
 *     and source masks, per-CPU WFI enables for MP0/MP1/MP2.
 *  7. __spm_set_wakeup_event() (mt_spm_internal.c:778): PCM_TIMER_VAL,
 *     PCM_CON1.PCM_TIMER_EN, SPM_WAKEUP_EVENT_MASK = ~WAKE_SRC_FOR_SUSPEND
 *     (mt_spm_sleep.c:166; R12 bits in include/spm_v2/pcm_def_mt6797.h:188,
 *     PCM_TIMER bit 0, EINT bit 6, SYS_CIRQ bit 22) and SPM_IRQ_MASK.
 *  8. __spm_kick_pcm_to_run() (mt_spm_internal.c:837, via
 *     mt_spm_sleep.c:621): SPM_SW_FLAG = pcm_flags (defaults
 *     spm_v2/mt_sleep.c:95), SPM_SW_RSV_0, PCM_PWR_IO_EN r0/r7, pulse
 *     PCM_KICK.
 *  9. spm_trigger_wfi_for_sleep() (mt_spm_sleep.c:636): with CPU power-down
 *     in pcm_flags, mt_cpu_dormant(CPU_SHUTDOWN_MODE)
 *     (cpuidle_v1/mt_cpuidle.c:862) saves the CPU context and calls
 *     cpu_suspend(2) (:886). The vendor arm64 PSCI glue
 *     (arch/arm64/kernel/psci.c:914) maps that to PSCI CPU_SUSPEND with the
 *     second idle state, cluster-sleep-0, power_state 0x1010000
 *     (arch/arm64/boot/dts/mt6797.dtsi:260-262), entry point cpu_resume. The
 *     closed ATF powers the CPU and cluster down; the already running PCM
 *     program sees the WFI/standby signals and sequences the rest of the
 *     system. Without CPU power-down the CPU sets ACINACTM in the MP0/1/2
 *     AXI_CONFIG registers and executes plain WFI.
 * 10. On wake: __spm_get_wakeup_status() (mt_spm_internal.c:864),
 *     __spm_clean_after_wakeup() (:893), UART wake, SYS_CIRQ flush and
 *     disable, GIC mask restore, PMIC wrapper NORMAL phase
 *     (mt_spm_sleep.c:946-974), watchdog restore (:976-984).
 * 11. Re-kick the VCORE DVFS program if it was running (:991-1013); not
 *     applicable while no VCORE DVFS program is loaded.
 *
 * An earlier one-CPU idle test of plain PSCI CPU_SUSPEND 0x1010000, without
 * any PCM program, ended in a watchdog reset. Whether the closed ATF relies on
 * the kicked PCM program of step 8 is not known. The SoC DT describes PSCI
 * 0.2, and PSCI SYSTEM_SUSPEND support has not been probed.
 */
static int __maybe_unused mt6797_spm_suspend_enter(struct mt6797_spm *spm)
{
	return -EOPNOTSUPP;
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
	else
		dev_info(dev, "hardware access disabled (load_verify=0)\n");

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
