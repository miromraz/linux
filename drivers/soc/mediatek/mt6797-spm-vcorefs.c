// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 VCORE and DRAM frequency scaling ("VCOREFS")
 *
 * A vendor PCM program running on the SPM switches the DRAM between its
 * pre-trained frequency sets and steps VCORE on the MT6351 through the PMIC
 * wrapper DVFS command slots. Linux loads the program, fills the slots with
 * voltages and asks for one of two operating points. There is no public
 * documentation: every sequence and value here comes from the vendor 3.18
 * kernel, drivers/misc/mediatek/. Below, "vcorefs.c" is
 * base/power/spm_v2/mt_spm_vcorefs_mt6797.c, "internal.c" and "spm.c" are
 * mt_spm_internal.c and mt_spm.c next to it.
 *
 * By default the DRAM is raised to its top rate and left there. The "mode"
 * module parameter can turn this off, limit it to a readout or allow scaling.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/mfd/mt6351/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pm_opp.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/units.h>
#include <crypto/sha2.h>

#include "mt6797-spm.h"

/* SPM registers only the VCORE DVFS program needs */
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
#define SPM_LITTLE_CLK_CON		0x2c4
#define SPM_DVFS_CON			0x400
#define  DVFS_CON_ACK			BIT(31)
#define SPM_MAS_PAUSE_MASK_B		0x408
#define SPM_MAS_PAUSE2_MASK_B		0x40c
#define SPM_EMI_BW_MODE			0x450
#define SPM_WFI_EN_FIRST		0x540
#define SPM_WFI_EN_LAST			0x56c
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

/*
 * The CPU DVFS processor (vendor "CSPM", second SPM-like block): the program
 * takes two of its hardware semaphores, mt6797/mt_cpufreq_hybrid.c:282-293.
 */
#define DVFSP_POWERON_CONFIG_EN		0x000
#define DVFSP_SEMA1_M0			0x420
#define DVFSP_SEMA2_M0			0x430

/* INFRACFG_AO 4 GiB mode */
#define INFRA_MISC			0xf00
#define  INFRA_MISC_4GB_MODE		BIT(13)

/* PMIC wrapper DVFS command slots, pmic_wrap/mt6797/pwrap_hal.h:256 */
#define PWRAP_DVFS_ADR(n)		(0x10c + 8 * (n))
#define PWRAP_DVFS_WDATA(n)		(0x110 + 8 * (n))
#define PWRAP_DVFS_SLOTS		16

/* MT6351 analog trims the slots rewrite, mach/upmu_hw.h:234-243 */
#define MT6351_VCORE_ANA_CON1		0x450
#define MT6351_VCORE_ANA_CON2		0x452
#define MT6351_VGPU_ANA_CON0		0x462
#define MT6351_VOSEL_CTRL		BIT(1)
/* not in mfd/mt6351/registers.h, names from the vendor upmu_hw.h */
#define MT6351_VCORE_ANA_CON4		0x456
#define MT6351_VCORE_ANA_CON5		0x458
#define MT6351_VCORE_ANA_CON8		0x45e
#define MT6351_BUCK_VCORE_CON3		0x606	/* soft change rates */
#define MT6351_BUCK_VCORE_CON7		0x60e	/* code the buck outputs */
#define MT6351_BUCK_VCORE_CON9		0x612	/* DVS transition timing */
#define  VCORE_SEL_MASK			GENMASK(6, 0)
#define VCORE_UV(sel)			(600000 + 6250 * (sel))
#define VCORE_SEL_LPM			0x30	/* 0.90 V */

/* DRAM rate readout, dramc/mt6797/mt_dramc.c:1224-1330 */
#define DRAMC_SHU			0x028
#define  DRAMC_SHU_INVALID		BIT(17)
#define  DRAMC_SHU_MPDIV		GENMASK(10, 8)
#define DDRPHY_PLL1			0x400
#define  PLL1_PREDIV			GENMASK(19, 18)
#define  PLL1_FBKSEL			GENMASK(21, 20)
#define  PLL1_FBKDIV			GENMASK(30, 24)
#define DDRPHY_FBKSEL3			0x43c
#define DDRPHY_SHUFFLE			0x63c
#define  SHUFFLE_SEL			GENMASK(1, 0)

/* EMI bus monitor, emi_mbw/mt_emi_bm.c */
#define EMI_BMEN			0x400
#define  BMEN_EN			BIT(0)
#define  BMEN_PAUSE			BIT(1)
#define  BMEN_OVERRUN			BIT(8)
#define EMI_WACT			0x420	/* 8-byte words, all masters */

#define HPM_UV_1866			1050000
#define HPM_UV				1000000
#define LPM_UV				900000
#define LPM_RATE			1270
#define DVFS_TIMEOUT_US			(10 * USEC_PER_MSEC)

enum { MODE_OFF, MODE_READ, MODE_VERIFY, MODE_RUN_FIXED, MODE_RUN };

static int mode = MODE_RUN_FIXED;
module_param(mode, int, 0444);
MODULE_PARM_DESC(mode,
		 "0: off, 1: read out state, 2: also load and verify the program, 3: run it, raise to the top level and stay (default), 4: also allow switching");

/*
 * The program is chosen by the top DRAM rate, not by the operating point
 * (spm.c, set_vcorefs_fw_mode()). HPM and ultra hard-code the top rate's PLL
 * setting, so a wrong one would reprogram the DRAM: only the exact images
 * these sequences were traced against are accepted.
 */
static const struct vcorefs_grade {
	unsigned int rate;
	const char *fw;
	u8 sha256[SHA256_DIGEST_SIZE];
} vcorefs_grades[] = {
#define VCOREFS_FW(n)	"mediatek/mt6797/pcm_vcorefs_" n ".bin"
	{ 1600, VCOREFS_FW("lpm"), {
		0xb7, 0x56, 0xfb, 0x01, 0x23, 0x9e, 0xa5, 0xd8,
		0x57, 0xd0, 0x1e, 0x05, 0x16, 0xa8, 0x6a, 0x12,
		0xb4, 0x1d, 0xdf, 0x4f, 0xa0, 0x40, 0x06, 0x29,
		0x7f, 0xef, 0x93, 0xe6, 0xb1, 0xa4, 0xc3, 0xc3 } },
	{ 1700, VCOREFS_FW("hpm"), {
		0xc0, 0xf6, 0x76, 0x00, 0x3f, 0xfa, 0x69, 0x34,
		0x14, 0x02, 0xf2, 0x9a, 0x58, 0xa1, 0xd1, 0xfd,
		0x75, 0x30, 0x35, 0xd1, 0xd3, 0xa5, 0x2f, 0x5c,
		0xc7, 0x30, 0x6f, 0x30, 0x54, 0x12, 0xe5, 0x84 } },
	{ 1866, VCOREFS_FW("ultra"), {
		0xa5, 0x2e, 0xa0, 0x60, 0xd3, 0x01, 0x10, 0xa5,
		0x2c, 0x18, 0xd3, 0x1a, 0xb7, 0x0b, 0x3b, 0x96,
		0x00, 0xc9, 0x0d, 0x67, 0x28, 0x7a, 0x1a, 0xcb,
		0x83, 0xeb, 0xbd, 0x41, 0xc1, 0x96, 0x67, 0x30 } },
};

enum {
	CLK_DRAMC_A, CLK_DRAMC_B, CLK_AXI, CLK_AXI_LOW, CLK_AXI_LOW_PARENT,
	CLK_DVFSP2, VCOREFS_NUM_CLKS
};

struct vcorefs {
	struct mt6797_spm spm;
	struct regmap *pmic;
	void __iomem *dramc;
	void __iomem *ddrphy;
	void __iomem *emi;
	void __iomem *pwrap;
	void __iomem *dvfsp;
	struct clk_bulk_data clks[VCOREFS_NUM_CLKS];
	struct clk *axi_boot;
	phys_addr_t dummy_read[2];

	const struct vcorefs_grade *grade;
	struct devfreq *devfreq;
	struct devfreq_dev_profile profile;
	struct devfreq_simple_ondemand_data ondemand;
	struct dentry *debugfs;
	ktime_t sample_time;

	void *code;
	dma_addr_t code_dma;
	u32 code_addr;
	u32 code_words;
	u32 vectors[MT6797_PCM_VECTOR_COUNT];
	bool replace;
	bool running;
	bool failed;
	bool hpm;
};

static u32 spm_rd(struct vcorefs *vc, u32 reg)
{
	u32 val = 0;

	regmap_read(vc->spm.regmap, reg, &val);
	return val;
}

static void spm_wr(struct vcorefs *vc, u32 reg, u32 val)
{
	regmap_write(vc->spm.regmap, reg, val);
}

static void spm_rmw(struct vcorefs *vc, u32 reg, u32 clear, u32 set)
{
	regmap_update_bits(vc->spm.regmap, reg, clear | set, set);
}

#define spm_poll(vc, reg, val, cond, us) \
	regmap_read_poll_timeout((vc)->spm.regmap, reg, val, cond, 5, us)

/*
 * DRAM data rate in MT/s from the PHY PLL registers, 0 if unreadable. @top
 * gives the rate of frequency set 0, which identifies the speed grade.
 */
static unsigned int vcorefs_dram_rate(struct vcorefs *vc, bool top)
{
	static const u16 pll12[] = { 0x42c, 0x448, 0x9c4 };
	static const u16 pll3[] = { 0x408, 0x644, 0xa44 };
	static const u16 known[][2] = {
		{ 1820, 1866 }, { 1716, 1700 }, { 1560, 1600 },
		{ 1586, 1600 }, { 1274, 1270 }, { 1040, 1066 }, { 792, 800 },
	};
	u32 shu, pll, div, sel = 0, mpdiv = 0;
	unsigned int rate, i;

	shu = readl(vc->dramc + DRAMC_SHU);
	if (shu & DRAMC_SHU_INVALID)
		return 0;
	if (!top) {
		mpdiv = FIELD_GET(DRAMC_SHU_MPDIV, shu);
		sel = FIELD_GET(SHUFFLE_SEL, readl(vc->ddrphy + DDRPHY_SHUFFLE));
	}
	if (mpdiv >= ARRAY_SIZE(pll12) || sel >= ARRAY_SIZE(pll3))
		return 0;

	div = readl(vc->ddrphy + pll12[mpdiv]);
	if (!(div & BIT(17))) {
		pll = readl(vc->ddrphy + DDRPHY_PLL1);
		i = FIELD_GET(PLL1_PREDIV, pll);
		rate = ((FIELD_GET(PLL1_FBKDIV, pll) + 1) * 52) <<
		       FIELD_GET(PLL1_FBKSEL, pll);
		rate >>= i == 3 ? 2 : i;
	} else {
		pll = readl(vc->ddrphy + pll3[sel]);
		rate = (((pll >> 24) & 0x7f) * 52) <<
		       ((readl(vc->ddrphy + DDRPHY_FBKSEL3) >> 12) & 1);
		rate >>= (pll >> 18) & 3;
		rate >>= (pll >> 16) & 3;
		rate >>= 2;
	}
	rate = (rate >> ((div >> 10) & 3)) * 2;

	for (i = 0; i < ARRAY_SIZE(known); i++)
		if (rate == known[i][0])
			return known[i][1];
	return rate;
}

/*
 * The VOSEL code the buck is putting out right now, or a negative error. The
 * PMIC reports it Gray coded, as BUCK_ALL_CON6 (*_BIN2GRAY_MAP_ENB) is 0: on
 * the Gemini PDA all eight bucks read back the Gray code of their setting.
 */
static int vcorefs_vcore_sel(struct vcorefs *vc)
{
	unsigned int val;
	int ret;

	ret = regmap_read(vc->pmic, MT6351_BUCK_VCORE_CON7, &val);
	if (ret)
		return ret;
	val &= VCORE_SEL_MASK;
	val ^= val >> 4;
	val ^= val >> 2;
	return val ^ val >> 1;
}

static int vcorefs_show(struct seq_file *s, void *unused)
{
	struct vcorefs *vc = s->private;
	static const u16 tune[] = {
		MT6351_VCORE_ANA_CON4, MT6351_VCORE_ANA_CON5,
		MT6351_VCORE_ANA_CON8, MT6351_BUCK_VCORE_CON3,
		MT6351_BUCK_VCORE_CON9,
	};
	unsigned int con0 = 0, on = 0, sw = 0, i;
	int out;

	regmap_read(vc->pmic, MT6351_BUCK_VCORE_CON0, &con0);
	regmap_read(vc->pmic, MT6351_BUCK_VCORE_CON4, &sw);
	regmap_read(vc->pmic, MT6351_BUCK_VCORE_CON5, &on);
	seq_printf(s, "dram_rate %u top %u shuffle %#x\n",
		   vcorefs_dram_rate(vc, false), vcorefs_dram_rate(vc, true),
		   readl(vc->ddrphy + DDRPHY_SHUFFLE));
	seq_printf(s, "vcore_con0 %#x vosel %#x vosel_on %#x\n", con0, sw, on);
	out = vcorefs_vcore_sel(vc);
	seq_printf(s, "vcore_out %#x vcore_uv %d\n", out, VCORE_UV(out));
	for (i = 0; i < ARRAY_SIZE(tune); i++) {
		unsigned int val = 0;

		regmap_read(vc->pmic, tune[i], &val);
		seq_printf(s, "pmic %#x %#x\n", tune[i], val);
	}
	/* the wrapper slots overwrite these three whole registers */
	regmap_read(vc->pmic, MT6351_VGPU_ANA_CON0, &con0);
	regmap_read(vc->pmic, MT6351_VCORE_ANA_CON1, &sw);
	regmap_read(vc->pmic, MT6351_VCORE_ANA_CON2, &on);
	seq_printf(s, "vgpu_ana_con0 %#x vcore_ana_con1 %#x con2 %#x\n", con0,
		   sw, on);
	seq_printf(s, "pcm_reg1 %#x pcm_reg6 %#x fsm %#x pwr_io_en %#x\n",
		   spm_rd(vc, SPM_PCM_REG1_DATA), spm_rd(vc, SPM_PCM_REG6_DATA),
		   spm_rd(vc, SPM_PCM_FSM_STA), spm_rd(vc, SPM_PCM_PWR_IO_EN));
	seq_printf(s, "power_on_val0 %#x val1 %#x clk_con %#x src_req %#x\n",
		   spm_rd(vc, SPM_POWER_ON_VAL0), spm_rd(vc, SPM_POWER_ON_VAL1),
		   spm_rd(vc, SPM_CLK_CON), spm_rd(vc, SPM_SRC_REQ));
	seq_printf(s, "sw_rsv1 %#x sw_rsv4 %#x sw_rsv5 %#x\n",
		   spm_rd(vc, SPM_SW_RSV(1)), spm_rd(vc, SPM_SW_RSV(4)),
		   spm_rd(vc, SPM_SW_RSV(5)));
	seq_printf(s, "dummy_read %pa %pa\n", &vc->dummy_read[0],
		   &vc->dummy_read[1]);
	seq_printf(s, "axi_rate %lu axi_low_rate %lu\n",
		   clk_get_rate(vc->clks[CLK_AXI].clk),
		   clk_get_rate(vc->clks[CLK_AXI_LOW].clk));
	for (i = 0; i < PWRAP_DVFS_SLOTS; i++)
		seq_printf(s, "dvfs_slot%u %#x %#x\n", i,
			   readl(vc->pwrap + PWRAP_DVFS_ADR(i)),
			   readl(vc->pwrap + PWRAP_DVFS_WDATA(i)));
	seq_printf(s, "src2_mask %#x sw_flag %#x\n",
		   spm_rd(vc, SPM_SRC2_MASK), spm_rd(vc, SPM_SW_FLAG));
	seq_printf(s, "mode %d running %d failed %d hpm %d\n", mode, vc->running,
		   vc->failed, vc->hpm);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(vcorefs);

static unsigned int vcorefs_hpm_uv(struct vcorefs *vc)
{
	return vc->grade->rate == 1866 ? HPM_UV_1866 : HPM_UV;
}

static u32 vcorefs_hpm_sel(struct vcorefs *vc)
{
	return (vcorefs_hpm_uv(vc) - 600000) / 6250;
}

/*
 * The boot chain leaves the MT6351 VCORE buck without the settings the
 * vendor kernel applies on every boot (power/mt6797/pmic_initial_setting.c,
 * PMIC_INIT_SETTING_V1): the analog trims and, at line 311, VOSEL_CTRL, which
 * makes the output follow VOSEL_ON, the register the program writes through
 * the PMIC wrapper. Apply them, voltage first: VOSEL_ON holds the top level
 * before the buck starts following it, so VCORE only ever rises here. The
 * sleep settings (VSLEEP_EN, VOSEL_SLEEP) are not needed and left alone.
 */
static int vcorefs_prepare_pmic(struct vcorefs *vc)
{
	static const struct {
		u16 reg, mask, val;
	} init[] = {
		{ MT6351_VCORE_ANA_CON1, 0x7800, 0x7800 },
		{ MT6351_VCORE_ANA_CON2, 0x0008, 0x0008 },
		{ MT6351_VCORE_ANA_CON4, 0x0080, 0x0080 },
		{ MT6351_VCORE_ANA_CON5, 0x0070, 0x0010 },
		{ MT6351_VCORE_ANA_CON8, 0xffff, 0x0400 },
		{ MT6351_BUCK_VCORE_CON3, 0x7f7f, 0x0411 },
		{ MT6351_BUCK_VCORE_CON9, 0x0003, 0x0003 },
	};
	u32 hpm = vcorefs_hpm_sel(vc);
	unsigned int con1 = 0, con2 = 0, i;
	int ret, sel;

	for (i = 0; i < ARRAY_SIZE(init); i++) {
		ret = regmap_update_bits(vc->pmic, init[i].reg, init[i].mask,
					 init[i].val);
		if (ret)
			return ret;
	}
	/* the wrapper slots rewrite these two whole: they must match */
	ret = regmap_read(vc->pmic, MT6351_VCORE_ANA_CON1, &con1);
	if (!ret)
		ret = regmap_read(vc->pmic, MT6351_VCORE_ANA_CON2, &con2);
	if (ret)
		return ret;
	if (con1 != 0x7804 || con2 != 0x560a) {
		dev_err(vc->spm.dev, "unexpected VCORE trims %#x %#x\n", con1,
			con2);
		return -ENODEV;
	}

	ret = regmap_update_bits(vc->pmic, MT6351_BUCK_VCORE_CON5,
				 VCORE_SEL_MASK, hpm);
	if (!ret)
		ret = regmap_set_bits(vc->pmic, MT6351_BUCK_VCORE_CON0,
				      MT6351_VOSEL_CTRL);
	if (ret)
		return ret;
	/* 16 steps of 6.25 mV take far less than this */
	usleep_range(1000, 2000);
	sel = vcorefs_vcore_sel(vc);
	if (sel != hpm) {
		dev_err(vc->spm.dev, "VCORE did not rise to %u uV (%d)\n",
			vcorefs_hpm_uv(vc), sel);
		return sel < 0 ? sel : -EIO;
	}
	return 0;
}

/* base/power/spm_v2/mt_spm_pmic_wrap.c:196-218, PMIC_WRAP_PHASE_NORMAL */
static int vcorefs_fill_slots(struct vcorefs *vc)
{
	unsigned int hpm_uv = vcorefs_hpm_uv(vc);
	u32 hpm = vcorefs_hpm_sel(vc);
	/* TRANS1-5 are sixths between LPM and HPM, mt_vcorefs_governor.c:208 */
	u32 diff = hpm_uv - LPM_UV;
	struct {
		u16 adr, data;
	} slot[PWRAP_DVFS_SLOTS] = {
		[10] = { MT6351_VGPU_ANA_CON0, 6 },	/* PWM mode */
		[11] = { MT6351_VGPU_ANA_CON0, 4 },	/* auto mode */
		[12] = { MT6351_VCORE_ANA_CON1, 0x7800 },
		[13] = { MT6351_VCORE_ANA_CON2, 0x5602 },
		[14] = { MT6351_VCORE_ANA_CON1, 0x7804 },
		[15] = { MT6351_VCORE_ANA_CON2, 0x560a },
	};
	unsigned int i;

	for (i = 0; i <= 9; i++) {
		unsigned int uv = i < 6 ? LPM_UV + diff / 6 * (6 - i) : LPM_UV;

		slot[i].adr = MT6351_BUCK_VCORE_CON5;
		slot[i].data = i ? DIV_ROUND_UP(uv - 600000, 6250) : hpm;
	}

	for (i = 0; i < PWRAP_DVFS_SLOTS; i++) {
		writel(slot[i].adr, vc->pwrap + PWRAP_DVFS_ADR(i));
		writel(slot[i].data, vc->pwrap + PWRAP_DVFS_WDATA(i));
	}
	for (i = 0; i < PWRAP_DVFS_SLOTS; i++)
		if (readl(vc->pwrap + PWRAP_DVFS_ADR(i)) != slot[i].adr ||
		    readl(vc->pwrap + PWRAP_DVFS_WDATA(i)) != slot[i].data) {
			dev_err(vc->spm.dev, "DVFS slot %u did not stick\n", i);
			return -EIO;
		}
	return 0;
}

/* Has the program's HPM switch really happened? */
static int vcorefs_check_top(struct vcorefs *vc)
{
	unsigned int rate = vcorefs_dram_rate(vc, false);
	int sel = vcorefs_vcore_sel(vc);

	if (sel < 0)
		return sel;
	dev_info(vc->spm.dev, "DRAM %u MT/s, VCORE %u uV\n", rate,
		 VCORE_UV(sel));
	return rate == vc->grade->rate && sel == vcorefs_hpm_sel(vc) ? 0 : -EIO;
}

/* vcorefs.c:300-316: tell the program the request is coming */
static int vcorefs_handshake(struct vcorefs *vc)
{
	u32 val;
	int ret;

	spm_rmw(vc, SPM_SW_RSV(1), RSV1_CMD, CMD_DVFS_NORMAL);
	spm_wr(vc, SPM_CPU_WAKEUP_EVENT, 1);
	ret = spm_poll(vc, SPM_SW_RSV(1), val,
		       (val & RSV1_CMD) == CMD_SCREEN_DONE, DVFS_TIMEOUT_US);
	if (!ret)
		spm_rmw(vc, SPM_SW_RSV(1), RSV1_MD_DVFS_REQ, 0);
	spm_wr(vc, SPM_CPU_WAKEUP_EVENT, 0);
	spm_rmw(vc, SPM_SW_RSV(1), RSV1_CMD, CMD_CLEAN_DONE);
	return ret;
}

/* vcorefs.c:327-418, without the BUG() on timeout */
static int vcorefs_request(struct vcorefs *vc, bool hpm)
{
	u32 sta = hpm ? VCORE_STA_HPM : VCORE_STA_LPM;
	u32 val;
	int ret;

	ret = spm_poll(vc, SPM_PCM_REG6_DATA, val,
		       !(val & PCM_DVFS_IN_PROGRESS), DVFS_TIMEOUT_US);
	if (ret)
		return ret;
	ret = vcorefs_handshake(vc);
	if (ret)
		return ret;
	spm_rmw(vc, SPM_SRC_REQ, SPM_DVFS_REQ, hpm ? SPM_DVFS_REQ : 0);
	return spm_poll(vc, SPM_PCM_REG6_DATA, val,
			FIELD_GET(PCM_VCORE_STA, val) == sta &&
			!(val & PCM_DVFS_IN_PROGRESS), DVFS_TIMEOUT_US);
}

/*
 * Say where the program is waiting. MMIO only: after a failed switch the PMIC
 * wrapper can take seconds per read and the machine may not live long.
 * Names and offsets: mt_spm_reg_mt6797.h.
 */
static void vcorefs_dump(struct vcorefs *vc)
{
	static const struct {
		const char *name;
		u16 reg;
	} regs[] = {
		{ "fsm", SPM_PCM_FSM_STA },	{ "event_sta", 0x14c },
		{ "irq_sta", SPM_IRQ_STA },	{ "wake_sta", 0x15c },
		{ "wake_ext_sta", 0x160 },	{ "subsys_idle_sta", 0x170 },
		{ "cpu_idle_sta", 0x174 },	{ "src_rdy_sta", 0x1d0 },
		{ "src_req", SPM_SRC_REQ },	{ "src_mask", SPM_SRC_MASK },
		{ "src2_mask", SPM_SRC2_MASK },	{ "dvfs_con", SPM_DVFS_CON },
		{ "ap_sema", 0x428 },		{ "spm_sema", 0x42c },
		{ "md_dvfs_con", 0x43c },	{ "cpu_dvfs_req", 0x448 },
		{ "sw_rsv1", SPM_SW_RSV(1) },	{ "sw_rsv5", SPM_SW_RSV(5) },
		{ "rsv_sta", 0x624 },
	};
	struct device *dev = vc->spm.dev;
	u32 r[16], infra7c = 0, infra_a4 = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(r); i++)
		r[i] = spm_rd(vc, SPM_PCM_REG0_DATA + 4 * i);
	dev_err(dev, "PC %#x (REG15) REG6 %#x\n", r[15], r[6]);
	for (i = 0; i < ARRAY_SIZE(r); i += 4)
		dev_err(dev, "REG%u..%u %#x %#x %#x %#x\n", i, i + 3, r[i],
			r[i + 1], r[i + 2], r[i + 3]);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		dev_err(dev, "%s %#x\n", regs[i].name, spm_rd(vc, regs[i].reg));

	/* registers the program writes on the way, meaning not documented */
	regmap_read(vc->spm.infracfg, 0x07c, &infra7c);
	regmap_read(vc->spm.infracfg, 0x0a4, &infra_a4);
	dev_err(dev, "infra_07c %#x infra_0a4 %#x\n", infra7c, infra_a4);
	dev_err(dev, "dramc_028 %#x dramc_16c %#x shuffle %#x\n",
		readl(vc->dramc + DRAMC_SHU), readl(vc->dramc + 0x16c),
		readl(vc->ddrphy + DDRPHY_SHUFFLE));
}

/* Give up on scaling and leave the program asked for the highest level. */
static void vcorefs_fail(struct vcorefs *vc, const char *what, int err)
{
	u32 val;

	if (!vc->failed) {
		dev_err(vc->spm.dev,
			"%s failed (%d): staying at HPM, scaling off\n", what,
			err);
		vcorefs_dump(vc);
	}
	vc->failed = true;
	/*
	 * A program waiting for a halt source goes on once the source is
	 * masked, and releases what it holds (mt_spm_internal.c,
	 * __check_dvfs_halt_source()).
	 */
	spm_rmw(vc, SPM_SRC2_MASK, DVFS_HALT_MASK_B, 0);
	vcorefs_handshake(vc);
	spm_rmw(vc, SPM_SRC_REQ, 0, SPM_DVFS_REQ);
	/* raise AXI again only once VCORE is known to be back */
	if (!spm_poll(vc, SPM_PCM_REG6_DATA, val,
		      FIELD_GET(PCM_VCORE_STA, val) == VCORE_STA_HPM,
		      DVFS_TIMEOUT_US))
		clk_set_parent(vc->clks[CLK_AXI].clk, vc->axi_boot);
	dev_err(vc->spm.dev, "left at PC %#x REG6 %#x\n",
		spm_rd(vc, SPM_PCM_REG15_DATA),
		spm_rd(vc, SPM_PCM_REG6_DATA));
	vc->hpm = true;
}

/* AXI follows the level: raised after VCORE, lowered before it (governor.c:733) */
static int vcorefs_set_level(struct vcorefs *vc, bool hpm)
{
	int ret;

	if (!hpm) {
		ret = clk_set_parent(vc->clks[CLK_AXI].clk,
				     vc->clks[CLK_AXI_LOW].clk);
		if (ret)
			goto fail;
	}
	ret = vcorefs_request(vc, hpm);
	if (ret)
		goto fail;
	if (hpm) {
		ret = clk_set_parent(vc->clks[CLK_AXI].clk, vc->axi_boot);
		if (ret)
			goto fail;
	}
	vc->hpm = hpm;
	return 0;
fail:
	vcorefs_fail(vc, "level switch", ret);
	return ret;
}

/*
 * Stop the program through its offload handshake, internal.c:305-390. On the
 * way out it goes to the low level. If the program does not acknowledge, it
 * may be in the middle of a switch: it is then left running.
 */
static int vcorefs_stop(struct vcorefs *vc)
{
	u32 mask, val;
	int ret = 0;

	mutex_lock(&mt6797_spm_pcm_lock);
	if (!vc->running)
		goto unlock;

	if (mode == MODE_RUN && !vc->failed)
		vcorefs_set_level(vc, true);

	spm_wr(vc, SPM_IRQ_STA, ISRC_ALL);
	mask = spm_rd(vc, SPM_WAKEUP_EVENT_MASK);
	spm_wr(vc, SPM_WAKEUP_EVENT_MASK, mask & ~BIT(0));
	spm_rmw(vc, SPM_SW_RSV(1), RSV1_CMD, CMD_OFFLOAD);
	spm_wr(vc, SPM_CPU_WAKEUP_EVENT, 1);
	ret = spm_poll(vc, SPM_IRQ_STA, val, val & ISRS_PCM_RETURN, 5000);
	spm_wr(vc, SPM_CPU_WAKEUP_EVENT, 0);
	spm_wr(vc, SPM_WAKEUP_EVENT_MASK, mask);
	spm_rmw(vc, SPM_SW_RSV(1), RSV1_CMD, CMD_CLEAN_DONE);
	if (ret) {
		dev_err(vc->spm.dev, "program did not offload, left running\n");
		goto unlock;
	}

	spm_wr(vc, SPM_POWER_ON_VAL0, spm_rd(vc, SPM_PCM_REG0_DATA));
	spm_wr(vc, SPM_PCM_PWR_IO_EN, 0);
	spm_wr(vc, SPM_PCM_CON1, SPM_REGWR_CFG_KEY |
	       (spm_rd(vc, SPM_PCM_CON1) & 0xffff & ~PCM_TIMER_EN));
	spm_rmw(vc, SPM_SW_RSV(5), PCM_VCORE_STA,
		spm_rd(vc, SPM_PCM_REG6_DATA) & PCM_VCORE_STA);
	ret = mt6797_spm_reset_pcm(&vc->spm);
	if (!ret)
		vc->running = false;
unlock:
	mutex_unlock(&mt6797_spm_pcm_lock);
	return ret;
}

/*
 * The program spins until it gets these semaphores, with whatever it gated on
 * the way still gated, and it does not enable writes to the block itself. The
 * vendor kernel does that at boot (mt6797/mt_eem.c:6495). Check here, before
 * anything is started, that they can be taken.
 */
static int vcorefs_check_sema(struct vcorefs *vc)
{
	static const u16 sema[] = { DVFSP_SEMA1_M0, DVFSP_SEMA2_M0 };
	unsigned int i;

	writel(SPM_REGWR_CFG_KEY | BIT(0),
	       vc->dvfsp + DVFSP_POWERON_CONFIG_EN);
	for (i = 0; i < ARRAY_SIZE(sema); i++) {
		/* writing 1 requests a free semaphore or releases a held one */
		writel(1, vc->dvfsp + sema[i]);
		if (!(readl(vc->dvfsp + sema[i]) & BIT(0))) {
			dev_err(vc->spm.dev,
				"DVFS processor semaphore %#x is not free\n",
				sema[i]);
			return -EBUSY;
		}
		writel(1, vc->dvfsp + sema[i]);
	}
	return 0;
}

/*
 * Load the program and start it: spm.c spm_register_init(), then
 * vcorefs.c __go_to_vcore_dvfs() with its default pwr_ctrl. It starts with
 * the high level requested.
 */
static int vcorefs_start(struct vcorefs *vc)
{
	u32 con1, con0, val, shuffle, i;
	int ret;

	ret = vcorefs_check_sema(vc);
	if (ret)
		return ret;
	ret = vcorefs_prepare_pmic(vc);
	if (ret)
		return ret;

	mutex_lock(&mt6797_spm_pcm_lock);

	spm_wr(vc, SPM_POWERON_CONFIG_EN, SPM_REGWR_CFG_KEY | SPM_BCLK_CG_EN);
	spm_wr(vc, SPM_POWER_ON_VAL1, POWER_ON_VAL1_DEF);
	spm_wr(vc, SPM_PCM_PWR_IO_EN, 0);
	spm_rmw(vc, SPM_CLK_CON, 0, CC_SYSCLK1_EN | CC_SRCLKENA_MASK_0 |
		CLKSQ1_SEL_CTRL | SYSCLK0_SRC_MASK_B |
		CC_SYSCLK1_SRC_MASK_B_MD2);
	spm_rmw(vc, SPM_LITTLE_CLK_CON, 0, 0x1f);
	spm_wr(vc, SPM_WAKEUP_EVENT_MASK, ~0);
	spm_wr(vc, SPM_IRQ_MASK, ISRM_RET_IRQ_AUX | ISRM_TWAM);
	spm_wr(vc, SPM_IRQ_STA, ISRC_ALL);
	spm_wr(vc, SPM_SW_INT_CLEAR, PCM_SW_INT_ALL);
	spm_wr(vc, SPM_CPU_WAKEUP_EVENT, 0);

	ret = vcorefs_fill_slots(vc);
	if (ret)
		goto unlock;

	/* seed the program with the level the DRAM is at, spm.c:869 */
	shuffle = FIELD_GET(SHUFFLE_SEL, readl(vc->ddrphy + DDRPHY_SHUFFLE));
	val = shuffle == 0 ? VCORE_STA_HPM :
	      shuffle == 1 ? VCORE_STA_LPM : 0;
	spm_rmw(vc, SPM_SW_RSV(5), PCM_VCORE_STA,
		FIELD_PREP(PCM_VCORE_STA, val));

	/* pages the program reads to train the gating window, internal.c:1238 */
	regmap_read(vc->spm.infracfg, INFRA_MISC, &val);
	for (i = 0; i < 2; i++) {
		phys_addr_t pa = vc->dummy_read[i];

		if ((val & INFRA_MISC_4GB_MODE) &&
		    pa >= SZ_1G && pa < 3ULL * SZ_1G)
			pa += SZ_1G;
		spm_wr(vc, i ? SPM_PASR_DPD_2 : SPM_PASR_DPD_1, pa);
	}

	spm_wr(vc, SPM_DVFS_CON, 0);
	ret = spm_poll(vc, SPM_DVFS_CON, val, val & DVFS_CON_ACK, 2000);
	if (ret) {
		dev_err(vc->spm.dev, "no PMIC wrapper acknowledge\n");
		goto unlock;
	}
	spm_rmw(vc, SPM_EMI_BW_MODE, GENMASK(1, 0), 0);

	ret = mt6797_spm_reset_pcm(&vc->spm);
	if (ret)
		goto unlock;
	con1 = spm_rd(vc, SPM_PCM_CON1) & (PCM_WDT_WAKE_MODE | PCM_WDT_EN);
	spm_wr(vc, SPM_PCM_CON0,
	       SPM_REGWR_CFG_KEY | PCM_CK_EN | EN_IM_SLEEP_DVS);
	con1 |= EVENT_LOCK_EN | SPM_SRAM_ISOINT_B | SPM_SRAM_SLEEP_B |
		MIF_APBEN | SCP_APB_INTERNAL_EN |
		(vc->replace ? 0 : IM_NONRP_EN);
	spm_wr(vc, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | con1);
	spm_wr(vc, SPM_SW_INT_CLEAR, BIT(0));

	spm_wr(vc, SPM_PCM_IM_PTR, vc->code_addr);
	spm_wr(vc, SPM_PCM_IM_LEN, vc->code_words - 1);
	spm_wr(vc, SPM_PCM_CON0, SPM_REGWR_CFG_KEY | PCM_CK_EN |
	       EN_IM_SLEEP_DVS | IM_KICK_L);
	spm_wr(vc, SPM_PCM_CON0,
	       SPM_REGWR_CFG_KEY | PCM_CK_EN | EN_IM_SLEEP_DVS);
	ret = spm_poll(vc, SPM_PCM_FSM_STA, val,
		       FIELD_GET(PCM_FSM_IM_STATE, val) == PCM_FSM_IM_READY,
		       10000);
	if (ret) {
		dev_err(vc->spm.dev, "program fetch timed out, FSM %#x\n", val);
		goto reset;
	}

	/*
	 * r0 drives the memory clock and PHY controls while PWR_IO_EN[0] is
	 * set (pcm_def_mt6797.h, "R0 Define") and the program changes only
	 * its bits 12 and 13. After a stop POWER_ON_VAL0 holds what r0 was.
	 * Before the first start it is 0, as in the vendor kernel, whose r0
	 * was nevertheless found to be R0_STOCK on this board: the PHY, VREF
	 * and DLL enables, nothing turned off. Seed that rather than rely on
	 * the enables not mattering.
	 */
	val = spm_rd(vc, SPM_POWER_ON_VAL0);
	spm_wr(vc, SPM_PCM_REG_DATA_INI, val ? val : R0_STOCK);
	spm_wr(vc, SPM_PCM_PWR_IO_EN, PCM_RF_SYNC_R0);
	spm_wr(vc, SPM_PCM_PWR_IO_EN, 0);
	spm_wr(vc, SPM_PCM_REG_DATA_INI, POWER_ON_VAL1_DEF);
	spm_wr(vc, SPM_PCM_PWR_IO_EN, PCM_RF_SYNC_R7);
	spm_wr(vc, SPM_PCM_PWR_IO_EN, 0);

	for (i = 0; i < MT6797_PCM_VECTOR_COUNT; i++)
		spm_wr(vc, SPM_PCM_EVENT_VECTOR(i), vc->vectors[i]);

	/* internal.c __spm_set_power_control() with vcorefs.c:88-130 */
	val = spm_rd(vc, SPM_AP_STANDBY_CON) & SRCCLKENI_MASK_B;
	spm_wr(vc, SPM_AP_STANDBY_CON, val | MD1_REQ_MASK_B | MD2_REQ_MASK_B);
	spm_wr(vc, SPM_SRC_REQ, SPM_DVFS_FORCE_DOWN | SPM_DVFS_REQ);
	spm_wr(vc, SPM_SRC_MASK, EMI_BW_DVFS_REQ_MASK);
	/*
	 * Before a switch the program waits for CPU_DVFS_REQ[16], the halt
	 * status of the sources DVFS_HALT_MASK_B lets through: display (DISP0,
	 * DISP1) and camera (ISP). The vendor lets all three through and its
	 * drivers for them configure when they halt. Nothing here does, so let
	 * none through: the panel may flicker during a switch.
	 */
	spm_wr(vc, SPM_SRC2_MASK, CPU_MD_EMI_DVFS_REQ_PROT_DIS |
	       CPU_MD_DVFS_REQ_MERGE_MASK_B);
	spm_rmw(vc, SPM_CLK_CON, CC_SRCLKENA_MASK_0 | SPM_LOCK_INFRA_DCM, 0);
	for (i = SPM_WFI_EN_FIRST; i <= SPM_WFI_EN_LAST; i += 4)
		spm_wr(vc, i, 0);

	spm_wr(vc, SPM_PCM_TIMER_VAL, PCM_TIMER_MAX);
	spm_wr(vc, SPM_PCM_CON1, SPM_REGWR_CFG_KEY | con1 | PCM_TIMER_EN);
	spm_wr(vc, SPM_WAKEUP_EVENT_MASK, (u32)~VCOREFS_WAKE_SRC);
	spm_wr(vc, SPM_IRQ_MASK, ISRM_RET_IRQ_AUX |
	       (spm_rd(vc, SPM_IRQ_MASK) & ISRM_TWAM));

	spm_wr(vc, SPM_MAS_PAUSE_MASK_B, ~0);
	spm_wr(vc, SPM_MAS_PAUSE2_MASK_B, ~0);
	spm_wr(vc, SPM_PCM_REG_DATA_INI, 0);
	spm_wr(vc, SPM_SW_FLAG, FLAG_RUN_COMMON_SCENARIO);
	spm_wr(vc, SPM_SW_RSV(0), 0);
	spm_wr(vc, SPM_PCM_PWR_IO_EN, PCM_PWRIO_EN_R0 | PCM_PWRIO_EN_R7);
	con0 = SPM_REGWR_CFG_KEY | PCM_CK_EN | EN_IM_SLEEP_DVS;
	spm_wr(vc, SPM_PCM_CON0, con0 | PCM_KICK_L);
	spm_wr(vc, SPM_PCM_CON0, con0);
	vc->running = true;
	vc->hpm = true;

	ret = spm_poll(vc, SPM_PCM_REG1_DATA, val, val == PCM_REG1_VCOREFS,
		       10000);
	if (ret)
		dev_err(vc->spm.dev,
			"program started but REG1 is %#x: state unknown\n", val);
	else
		ret = vcorefs_request(vc, true);
	if (!ret)
		ret = vcorefs_check_top(vc);
	if (ret)
		vcorefs_fail(vc, "start", ret);
	goto unlock;

reset:
	mt6797_spm_reset_pcm(&vc->spm);
unlock:
	mutex_unlock(&mt6797_spm_pcm_lock);
	return ret;
}

/* Refuse to start from any state the sequences above were not traced for. */
static int vcorefs_check_state(struct vcorefs *vc)
{
	struct device *dev = vc->spm.dev;
	u32 fsm = spm_rd(vc, SPM_PCM_FSM_STA) & PCM_FSM_STA_MASK;
	int sel = vcorefs_vcore_sel(vc);

	if (sel < 0)
		return sel;
	/* above the top level it would be lowered, below 0.9 V is unknown */
	if (sel < VCORE_SEL_LPM || sel > vcorefs_hpm_sel(vc))
		return dev_err_probe(dev, -ENODEV, "unexpected VCORE %u uV\n",
				     VCORE_UV(sel));
	if (FIELD_GET(SHUFFLE_SEL, readl(vc->ddrphy + DDRPHY_SHUFFLE)) > 1)
		return dev_err_probe(dev, -ENODEV, "unexpected DRAM level\n");
	/* REG1 may survive a PCM reset, so it only counts with a moved FSM */
	if ((fsm & PCM_FSM_PCM_KICK) || spm_rd(vc, SPM_PCM_PWR_IO_EN) ||
	    (spm_rd(vc, SPM_PCM_REG1_DATA) == PCM_REG1_VCOREFS &&
	     fsm != PCM_FSM_STA_DEF))
		return dev_err_probe(dev, -EBUSY, "PCM is in use\n");
	if (!vc->dummy_read[0] || !vc->dummy_read[1])
		return dev_err_probe(dev, -ENODEV,
				     "no dummy read pages from the bootloader\n");
	return 0;
}

static int vcorefs_load(struct vcorefs *vc)
{
	struct device *dev = vc->spm.dev;
	u8 digest[SHA256_DIGEST_SIZE];
	struct mt6797_pcm_image img;
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, vc->grade->fw, dev);
	if (ret)
		return ret;

	sha256(fw->data, fw->size, digest);
	ret = -EINVAL;
	if (memcmp(digest, vc->grade->sha256, sizeof(digest))) {
		dev_err(dev, "%s: not the expected program\n", vc->grade->fw);
		goto out;
	}
	ret = mt6797_pcm_parse(fw->data, fw->size, &img);
	if (ret)
		goto out;

	if (mode == MODE_VERIFY) {
		mutex_lock(&mt6797_spm_pcm_lock);
		ret = mt6797_spm_load_verify(&vc->spm, &img);
		mutex_unlock(&mt6797_spm_pcm_lock);
		goto out;
	}

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		goto out;
	vc->code = dma_alloc_coherent(dev, SZ_8K, &vc->code_dma, GFP_KERNEL);
	if (!vc->code) {
		ret = -ENOMEM;
		goto release;
	}
	ret = mt6797_spm_im_addr(&vc->spm, vc->code_dma, SZ_8K, &vc->code_addr);
	if (ret)
		goto free;

	memcpy(vc->code, img.code, img.code_words * sizeof(u32));
	vc->code_words = img.code_words;
	vc->replace = img.replace;
	memcpy(vc->vectors, img.vectors, sizeof(vc->vectors));
	goto out;

free:
	dma_free_coherent(dev, SZ_8K, vc->code, vc->code_dma);
	vc->code = NULL;
release:
	of_reserved_mem_device_release(dev);
out:
	release_firmware(fw);
	return ret;
}

static void vcorefs_unload(struct vcorefs *vc)
{
	if (!vc->code)
		return;
	dma_free_coherent(vc->spm.dev, SZ_8K, vc->code, vc->code_dma);
	of_reserved_mem_device_release(vc->spm.dev);
}

static int vcorefs_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct vcorefs *vc = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	bool hpm;
	int ret = 0;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);
	hpm = *freq > LPM_RATE * HZ_PER_MHZ;

	mutex_lock(&mt6797_spm_pcm_lock);
	if (vc->failed || !vc->running)
		ret = -EIO;
	else if (hpm != vc->hpm)
		ret = vcorefs_set_level(vc, hpm);
	mutex_unlock(&mt6797_spm_pcm_lock);
	return ret;
}

static void vcorefs_restart_monitor(struct vcorefs *vc)
{
	u32 en = readl(vc->emi + EMI_BMEN) & ~(BMEN_EN | BMEN_PAUSE);

	writel(en, vc->emi + EMI_BMEN);	/* clears the counters */
	writel(en | BMEN_EN, vc->emi + EMI_BMEN);
	vc->sample_time = ktime_get();
}

static int vcorefs_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct vcorefs *vc = dev_get_drvdata(dev);

	*freq = vcorefs_dram_rate(vc, false) * HZ_PER_MHZ;
	return 0;
}

static int vcorefs_get_dev_status(struct device *dev,
				  struct devfreq_dev_status *stat)
{
	struct vcorefs *vc = dev_get_drvdata(dev);
	unsigned int rate = vcorefs_dram_rate(vc, false);
	u32 words, en;
	u64 us;

	en = readl(vc->emi + EMI_BMEN);
	writel(en | BMEN_PAUSE, vc->emi + EMI_BMEN);
	words = readl(vc->emi + EMI_WACT);
	us = ktime_us_delta(ktime_get(), vc->sample_time);
	vcorefs_restart_monitor(vc);

	/* MT/s on a 64-bit bus (two 32-bit channels) is bytes per us * 8 */
	stat->total_time = rate * 8 * us;
	stat->busy_time = (en & BMEN_OVERRUN) && words == ~0U ?
			  stat->total_time : words * 8ULL;
	stat->current_frequency = rate * HZ_PER_MHZ;
	return 0;
}

/* LK creates one page per rank and U-Boot hands them on; mt_dummy_read.c */
static void vcorefs_find_dummy_read(struct vcorefs *vc)
{
	static const char * const names[] = {
		"reserve-memory-dram_r0_dummy_read",
		"reserve-memory-dram_r1_dummy_read",
	};
	struct device_node *parent = of_find_node_by_path("/reserved-memory");
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(names); i++) {
		struct device_node *np = of_get_child_by_name(parent, names[i]);
		struct reserved_mem *rmem = NULL;

		/* the nodes have no "reg": the kernel picked the address */
		if (np)
			rmem = of_reserved_mem_lookup(np);
		if (rmem)
			vc->dummy_read[i] = rmem->base;
		of_node_put(np);
	}
	of_node_put(parent);
}

static void __iomem *vcorefs_iomap_phandle(struct device *dev, const char *prop)
{
	struct device_node *np = of_parse_phandle(dev->of_node, prop, 0);
	struct resource res;
	int ret = -ENODEV;

	if (np)
		ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return NULL;
	/* the PMIC wrapper driver owns the region; only its DVFS slots here */
	return devm_ioremap(dev, res.start, resource_size(&res));
}

static int vcorefs_get_pmic(struct vcorefs *vc)
{
	struct device *dev = vc->spm.dev;
	struct platform_device *pdev;
	struct mt6397_chip *chip;
	struct device_node *np;
	int ret = 0;

	np = of_parse_phandle(dev->of_node, "mediatek,pmic", 0);
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	chip = platform_get_drvdata(pdev);
	if (chip && device_link_add(dev, &pdev->dev,
				    DL_FLAG_AUTOREMOVE_CONSUMER))
		vc->pmic = chip->regmap;
	else
		ret = -EPROBE_DEFER;
	put_device(&pdev->dev);
	return ret;
}

static int vcorefs_get_resources(struct platform_device *pdev,
				 struct vcorefs *vc)
{
	static const char * const clk_names[VCOREFS_NUM_CLKS] = {
		"dramc-a", "dramc-b", "axi", "axi-low", "axi-low-parent",
		"dvfsp2",
	};
	struct device *dev = &pdev->dev;
	struct resource *res;
	unsigned int i;
	int ret;

	vc->dramc = devm_platform_ioremap_resource_byname(pdev, "dramc");
	if (IS_ERR(vc->dramc))
		return PTR_ERR(vc->dramc);
	vc->ddrphy = devm_platform_ioremap_resource_byname(pdev, "ddrphy");
	if (IS_ERR(vc->ddrphy))
		return PTR_ERR(vc->ddrphy);
	vc->emi = devm_platform_ioremap_resource_byname(pdev, "emi");
	if (IS_ERR(vc->emi))
		return PTR_ERR(vc->emi);

	for (i = 0; i < VCOREFS_NUM_CLKS; i++)
		vc->clks[i].id = clk_names[i];
	ret = devm_clk_bulk_get(dev, VCOREFS_NUM_CLKS, vc->clks);
	if (ret)
		return ret;

	vc->spm.regmap = syscon_regmap_lookup_by_phandle(dev->of_node,
							 "mediatek,scpsys");
	if (IS_ERR(vc->spm.regmap))
		return PTR_ERR(vc->spm.regmap);
	vc->spm.infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							   "mediatek,infracfg");
	if (IS_ERR(vc->spm.infracfg))
		return PTR_ERR(vc->spm.infracfg);
	vc->pwrap = vcorefs_iomap_phandle(dev, "mediatek,pwrap");
	if (!vc->pwrap)
		return -ENODEV;
	/* shared with its other semaphore users, so not requested */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dvfsp");
	if (!res)
		return -ENODEV;
	vc->dvfsp = devm_ioremap(dev, res->start, resource_size(res));
	if (!vc->dvfsp)
		return -ENOMEM;

	vcorefs_find_dummy_read(vc);
	return vcorefs_get_pmic(vc);
}

static void vcorefs_clks_off(struct vcorefs *vc)
{
	clk_bulk_disable_unprepare(VCOREFS_NUM_CLKS, vc->clks);
}

static int vcorefs_add_devfreq(struct vcorefs *vc)
{
	struct device *dev = vc->spm.dev;
	unsigned long top = vc->grade->rate * HZ_PER_MHZ;
	int ret;

	ret = dev_pm_opp_add(dev, LPM_RATE * HZ_PER_MHZ, LPM_UV);
	if (ret)
		return ret;
	ret = dev_pm_opp_add(dev, top,
			     vc->grade->rate == 1866 ? HPM_UV_1866 : HPM_UV);
	if (ret)
		goto remove_opps;

	vc->profile.initial_freq = top;
	vc->profile.polling_ms = 50;
	vc->profile.timer = DEVFREQ_TIMER_DELAYED;
	vc->profile.target = vcorefs_target;
	vc->profile.get_dev_status = vcorefs_get_dev_status;
	vc->profile.get_cur_freq = vcorefs_get_cur_freq;
	/* the vendor's 3000 and 2700 MB/s are about 30 % and 20 % of the bus */
	vc->ondemand.upthreshold = 30;
	vc->ondemand.downdifferential = 10;
	vcorefs_restart_monitor(vc);

	/* "userspace" without a set frequency never switches */
	vc->devfreq = devfreq_add_device(dev, &vc->profile,
					 DEVFREQ_GOV_USERSPACE, &vc->ondemand);
	if (!IS_ERR(vc->devfreq))
		return 0;
	ret = PTR_ERR(vc->devfreq);
	vc->devfreq = NULL;
remove_opps:
	dev_pm_opp_remove_all_dynamic(dev);
	return ret;
}

static int vcorefs_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	unsigned int top, i;
	struct vcorefs *vc;
	int ret;

	if (mode <= MODE_OFF || mode > MODE_RUN)
		return -ENODEV;

	vc = devm_kzalloc(dev, sizeof(*vc), GFP_KERNEL);
	if (!vc)
		return -ENOMEM;
	vc->spm.dev = dev;
	platform_set_drvdata(pdev, vc);

	ret = vcorefs_get_resources(pdev, vc);
	if (ret)
		return dev_err_probe(dev, ret, "missing resources\n");
	/* the DRAM controller registers need their clocks */
	ret = clk_bulk_prepare_enable(VCOREFS_NUM_CLKS, vc->clks);
	if (ret)
		return ret;
	vc->axi_boot = clk_get_parent(vc->clks[CLK_AXI].clk);

	top = vcorefs_dram_rate(vc, true);
	for (i = 0; i < ARRAY_SIZE(vcorefs_grades); i++)
		if (vcorefs_grades[i].rate == top)
			vc->grade = &vcorefs_grades[i];
	dev_info(dev, "DRAM %u MT/s now, top %u MT/s\n",
		 vcorefs_dram_rate(vc, false), top);
	vc->debugfs = debugfs_create_file("mt6797-vcorefs", 0400, NULL, vc,
					  &vcorefs_fops);
	if (mode == MODE_READ)
		return 0;

	ret = -ENODEV;
	if (!vc->grade) {
		dev_err(dev, "unknown DRAM grade\n");
		goto remove;
	}
	if (mode >= MODE_RUN_FIXED) {
		ret = vcorefs_check_state(vc);
		if (ret)
			goto remove;
		/*
		 * The low AXI mux can also select the ULPOSC, which nothing
		 * here turns on. Pin it to the 136.5 MHz system PLL tap.
		 */
		ret = clk_set_parent(vc->clks[CLK_AXI_LOW].clk,
				     vc->clks[CLK_AXI_LOW_PARENT].clk);
		if (ret)
			goto remove;
	}
	ret = vcorefs_load(vc);
	if (ret)
		goto remove;
	if (mode == MODE_VERIFY)
		return 0;

	ret = vcorefs_start(vc);
	if (ret && !vc->running)
		goto unload;
	/* a running program stays bound, so it is stopped on removal */
	if (mode == MODE_RUN && !vc->failed) {
		ret = vcorefs_add_devfreq(vc);
		if (ret)
			dev_err(dev, "no devfreq (%d), staying at HPM\n", ret);
	}
	return 0;

unload:
	vcorefs_unload(vc);
remove:
	debugfs_remove(vc->debugfs);
	vcorefs_clks_off(vc);
	return ret;
}

static void vcorefs_remove(struct platform_device *pdev)
{
	struct vcorefs *vc = platform_get_drvdata(pdev);

	debugfs_remove(vc->debugfs);
	if (vc->devfreq) {
		devfreq_remove_device(vc->devfreq);
		dev_pm_opp_remove_all_dynamic(&pdev->dev);
	}
	/* a program that would not stop keeps its memory and clocks */
	if (vcorefs_stop(vc))
		return;
	vcorefs_unload(vc);
	vcorefs_clks_off(vc);
}

static void vcorefs_shutdown(struct platform_device *pdev)
{
	struct vcorefs *vc = platform_get_drvdata(pdev);

	if (!vc)
		return;
	if (vc->devfreq)
		devfreq_suspend_device(vc->devfreq);
	vcorefs_stop(vc);
}

/*
 * The suspend programs need the PCM for themselves, so stop across suspend and
 * start again afterwards (vendor mt_spm_sleep.c:990). This changes VCORE, and
 * the eMMC controller is tuned for the VCORE it resumed at. So do it in the
 * late and early phases, while the eMMC is suspended.
 */
static int vcorefs_suspend(struct device *dev)
{
	struct vcorefs *vc = dev_get_drvdata(dev);
	bool hpm = vc->hpm;
	int ret;

	if (!vc->running)
		return 0;
	if (vc->devfreq)
		devfreq_suspend_device(vc->devfreq);
	ret = vcorefs_stop(vc);
	if (ret && vc->devfreq)
		devfreq_resume_device(vc->devfreq);
	/* remember the level for resume */
	vc->hpm = hpm;
	return ret;
}

static int vcorefs_resume(struct device *dev)
{
	struct vcorefs *vc = dev_get_drvdata(dev);
	bool hpm = vc->hpm;

	if (mode < MODE_RUN_FIXED || vc->running || vc->failed)
		return 0;
	/* never fail the system resume: the low level works too */
	if (vcorefs_start(vc)) {
		dev_err(dev, "could not restart, scaling off\n");
		vc->failed = true;
		return 0;
	}
	if (vc->devfreq && !vc->failed) {
		mutex_lock(&mt6797_spm_pcm_lock);
		if (!hpm)
			vcorefs_set_level(vc, false);
		mutex_unlock(&mt6797_spm_pcm_lock);
		devfreq_resume_device(vc->devfreq);
	}
	return 0;
}

static const struct dev_pm_ops vcorefs_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(vcorefs_suspend, vcorefs_resume)
};

static const struct of_device_id vcorefs_of_match[] = {
	{ .compatible = "mediatek,mt6797-vcorefs" },
	{ }
};
MODULE_DEVICE_TABLE(of, vcorefs_of_match);

struct platform_driver mt6797_vcorefs_driver = {
	.probe = vcorefs_probe,
	.remove = vcorefs_remove,
	.shutdown = vcorefs_shutdown,
	.driver = {
		.name = "mt6797-vcorefs",
		.of_match_table = vcorefs_of_match,
		.pm = pm_sleep_ptr(&vcorefs_pm_ops),
		.suppress_bind_attrs = true,
	},
};

MODULE_FIRMWARE(VCOREFS_FW("lpm"));
MODULE_FIRMWARE(VCOREFS_FW("hpm"));
MODULE_FIRMWARE(VCOREFS_FW("ultra"));
