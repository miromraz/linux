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
 * (IM) and reads it back without starting it. The entry into suspend-to-RAM
 * is in mt6797-spm-suspend.c, the idle state of the boot CPU in
 * mt6797-spm-sodi.c, VCORE and DRAM scaling in mt6797-spm-vcorefs.c.
 * A read-only debugfs file shows what the SPM and the infrastructure clock
 * gates say is still on.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/string_choices.h>

#include "mt6797-spm.h"

#define MT6797_SPM_FW_SUSPEND		"mediatek/mt6797/pcm_suspend.bin"

/*
 * References to the vendor 3.18 kernel below are relative to its
 * drivers/misc/mediatek/base/power/ directory unless they start with
 * drivers/.
 */

/* INFRACFG_AO 4 GiB mode, drivers/misc/mediatek/emi_mpu/mt6797/emi_mpu.c:2421 */
#define INFRA_MISC			0xf00
#define  INFRA_MISC_4GB_MODE		BIT(13)

/* one PCM: held over every program load, start, stop and request */
DEFINE_MUTEX(mt6797_spm_pcm_lock);

static bool load_verify;
module_param(load_verify, bool, 0444);
MODULE_PARM_DESC(load_verify,
		 "Load the suspend PCM program into the SPM and read it back (touches hardware, default off)");

/*
 * For read_poll_timeout_atomic(), which unlike
 * regmap_read_poll_timeout_atomic() does not use ktime_get(): the suspend
 * entry runs with timekeeping suspended.
 */
u32 mt6797_spm_read(struct mt6797_spm *spm, unsigned int reg)
{
	u32 val;

	regmap_read(spm->regmap, reg, &val);

	return val;
}

/* mt_spm_internal.c:371-382 */
int mt6797_spm_reset_pcm(struct mt6797_spm *spm)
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
int mt6797_spm_load_im(struct mt6797_spm *spm, u32 addr, unsigned int words,
		       bool replace)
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
int mt6797_spm_im_addr(struct mt6797_spm *spm, dma_addr_t dma,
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

/* Is a program running, or was one left in control of the power IOs? */
bool mt6797_spm_pcm_in_use(struct mt6797_spm *spm)
{
	u32 fsm = mt6797_spm_read(spm, SPM_PCM_FSM_STA) & PCM_FSM_STA_MASK;

	/* REG1 may survive a PCM reset, so it only counts with a moved FSM */
	return (fsm & PCM_FSM_PCM_KICK) ||
	       mt6797_spm_read(spm, SPM_PCM_PWR_IO_EN) ||
	       (mt6797_spm_read(spm, SPM_PCM_REG1_DATA) == PCM_REG1_VCOREFS &&
		fsm != PCM_FSM_STA_DEF);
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
int mt6797_spm_load_verify(struct mt6797_spm *spm,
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

	if (mt6797_spm_pcm_in_use(spm)) {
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

/*
 * What to show in debugfs: the power states, what the modem and CONSYS ask for
 * and, for reference, the switches of the blocks which matter. Names and
 * offsets: include/spm_v2/mt_spm_reg_mt6797.h.
 */
static const struct {
	u16 reg;
	const char *name;
} mt6797_spm_status_regs[] = {
	[SPM_STATUS_PWR] = { 0x180, "PWR_STATUS" },
	{ 0x184, "PWR_STATUS_2ND" },
	{ 0x188, "CPU_PWR_STATUS" },
	{ 0x18c, "CPU_PWR_STATUS_2ND" },
	{ 0x174, "CPU_IDLE_STA" },
	{ 0x178, "CPU_IDLE_STA2" },
	{ 0x170, "SUBSYS_IDLE_STA" },
	[SPM_STATUS_R13] = { 0x134, "PCM_REG13_DATA" },
	{ 0x1e4, "CPU_RET_STATUS" },
	{ 0x214, "MP1_CPUSYS_PWR_CON" },
	{ 0x218, "MP2_CPUSYS_PWR_CON" },
	{ 0x240, "MP2_CPU0_PWR_CON" },
	{ 0x244, "MP2_CPU1_PWR_CON" },
	{ 0x290, "CPU_EXT_BUCK_ISO" },
	{ 0x320, "MD1_PWR_CON" },
	{ 0x328, "C2K_PWR_CON" },
	{ 0x32c, "CONN_PWR_CON" },
};
static_assert(ARRAY_SIZE(mt6797_spm_status_regs) == SPM_STATUS_SPM_REGS);

/* INFRACFG_AO clock gate status: a set bit is a stopped clock */
static const u16 mt6797_infra_cg_regs[SPM_STATUS_CG_REGS] = { 0x90, 0x94, 0xb0 };

/* PWR_STATUS bits of the domains in drivers/pmdomain/mediatek/mtk-scpsys.c */
static const char * const mt6797_pwr_names[32] = {
	[0] = "md1", [1] = "conn", [3] = "mm", [5] = "isp", [7] = "vdec",
	[8] = "mfg_core3", [9] = "mfg_core2", [10] = "mfg_core1",
	[11] = "mfg_core0", [12] = "mfg", [13] = "mfg_async", [20] = "mjc",
	[21] = "venc", [24] = "audio",
};

/* Requests in r13, include/spm_v2/pcm_def_mt6797.h */
const char * const mt6797_spm_r13_names[32] = {
	[2] = "MD1_SRCCLKENA", [3] = "MD1_APSRC_REQ", [4] = "CONN_DDR_EN",
	[5] = "MD2_SRCCLKENA", [6] = "MD32_SRCCLKENA", [7] = "MD32_APSRC_REQ",
	[8] = "MD_STATE", [13] = "CONN_STATE", [14] = "CONN_SRCCLKENA",
	[15] = "CONN_APSRC_REQ", [17] = "WAKE_EVENT", [18] = "EMI_IDLE",
	[29] = "LTE_SRCCLKENA", [30] = "MD1_VRF18_REQ", [31] = "C2K_VRF18_REQ",
};

/* The clock gates by the names they have in clk-mt6797.c, without "infra_" */
static const char * const mt6797_infra_cg_names[SPM_STATUS_CG_REGS][32] = {
	{
		[0] = "pmic_tmr", [1] = "pmic_ap", [2] = "pmic_md",
		[3] = "pmic_conn", [4] = "scp", [5] = "sej", [6] = "apxgpt",
		[7] = "sej_13m", [8] = "icusb", [9] = "gce", [10] = "therm",
		[11] = "i2c0", [12] = "i2c1", [13] = "i2c2", [14] = "i2c3",
		[15] = "pwm_hclk", [16] = "pwm1", [17] = "pwm2", [18] = "pwm3",
		[19] = "pwm4", [21] = "pwm", [22] = "uart0", [23] = "uart1",
		[24] = "uart2", [25] = "uart3", [27] = "md2md_ccif_0",
		[28] = "md2md_ccif_1", [29] = "md2md_ccif_2", [30] = "fhctl",
		[31] = "btif",
	}, {
		[0] = "md2md_ccif_3", [1] = "spi", [2] = "msdc0",
		[3] = "md2md_ccif_4", [4] = "msdc1", [5] = "msdc2",
		[7] = "md2md_ccif_5", [8] = "gcpu", [9] = "trng",
		[10] = "auxadc", [11] = "cpum", [12] = "ap_c2k_ccif_0",
		[13] = "ap_c2k_ccif_1", [14] = "mfg_vcg", [16] = "cldma",
		[17] = "disp_pwm", [18] = "ap_dma", [20] = "device_apc",
		[22] = "l2c_sram", [23] = "ccif_ap", [25] = "audio",
		[26] = "ccif_md", [31] = "dramc_f26m",
	}, {
		[0] = "i2c4", [1] = "i2c_appm", [2] = "i2c_gpupm",
		[3] = "i2c2_imm", [4] = "i2c2_arb", [5] = "i2c3_imm",
		[6] = "i2c3_arb", [7] = "i2c5", [8] = "sys_cirq",
		[9] = "ssusb_ref", [10] = "spi1", [11] = "dramc_b_f26m",
		[12] = "anc_md32", [13] = "anc_md32_32k", [15] = "dvfs_spm1",
		[16] = "aes_top0", [17] = "aes_top1", [18] = "ssusb_bus",
		[19] = "spi2", [20] = "spi3", [21] = "spi4", [22] = "spi5",
		[23] = "irtx", [24] = "ssusb_sys", [26] = "audio_26m",
		[27] = "audio_26m_pad_top", [28] = "modem_temp_share",
		[29] = "vad_wrap_soc", [30] = "dramc_conf",
		[31] = "dramc_b_conf",
	}
};

void mt6797_spm_read_status(struct mt6797_spm *spm, u32 *val)
{
	unsigned int i;

	for (i = 0; i < SPM_STATUS_SPM_REGS; i++)
		regmap_read(spm->regmap, mt6797_spm_status_regs[i].reg, val++);
	for (i = 0; i < SPM_STATUS_CG_REGS; i++)
		regmap_read(spm->infracfg, mt6797_infra_cg_regs[i], val++);
}

static void mt6797_spm_show_bits(struct seq_file *s, const char *title,
				 unsigned long bits, const char * const *names)
{
	unsigned int i;

	seq_printf(s, "%s:", title);
	for_each_set_bit(i, &bits, 32) {
		if (names[i])
			seq_printf(s, " %s", names[i]);
		else
			seq_printf(s, " bit%u", i);
	}
	seq_putc(s, '\n');
}

/* The clocks in the three words of @on by name, the others have no known one */
void mt6797_spm_show_clocks(struct seq_file *s, const char *title, const u32 *on)
{
	unsigned int i, bit;

	for (i = 0; i < SPM_STATUS_CG_REGS; i++) {
		seq_printf(s, "%s (%u):", title, i);
		for (bit = 0; bit < 32; bit++)
			if (mt6797_infra_cg_names[i][bit] && (on[i] & BIT(bit)))
				seq_printf(s, " %s", mt6797_infra_cg_names[i][bit]);
		seq_putc(s, '\n');
	}
}

static void mt6797_spm_show_status(struct seq_file *s, const u32 *val)
{
	u32 on[SPM_STATUS_CG_REGS];
	unsigned int i;

	for (i = 0; i < SPM_STATUS_SPM_REGS; i++)
		seq_printf(s, "%-18s %#010x\n", mt6797_spm_status_regs[i].name,
			   val[i]);
	for (i = 0; i < SPM_STATUS_CG_REGS; i++)
		seq_printf(s, "INFRA_CG%u_STA      %#010x\n", i,
			   val[SPM_STATUS_SPM_REGS + i]);

	mt6797_spm_show_bits(s, "power domains on", val[SPM_STATUS_PWR],
			     mt6797_pwr_names);
	mt6797_spm_show_bits(s, "requests (r13)", val[SPM_STATUS_R13],
			     mt6797_spm_r13_names);
	for (i = 0; i < SPM_STATUS_CG_REGS; i++)
		on[i] = ~val[SPM_STATUS_SPM_REGS + i];
	mt6797_spm_show_clocks(s, "infra clocks on", on);
}

static int mt6797_spm_status_show(struct seq_file *s, void *unused)
{
	struct mt6797_spm *spm = s->private;
	u32 val[SPM_STATUS_REGS];

	mt6797_spm_read_status(spm, val);
	mt6797_spm_show_status(s, val);
	if (spm->slept) {
		seq_puts(s, "\nJust before the last suspend-to-RAM:\n");
		mt6797_spm_show_status(s, spm->sleep_status);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mt6797_spm_status);

static void mt6797_spm_remove_debugfs(void *data)
{
	struct mt6797_spm *spm = data;

	debugfs_remove(spm->debugfs);
}

static int mt6797_spm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_pcm_image image;
	const struct firmware *fw;
	struct mt6797_spm *spm;
	u32 latch[5];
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

	/* What a hung program was doing, lost as soon as the next one runs */
	regmap_bulk_read(spm->regmap, SPM_PCM_WDT_LATCH_0, latch, 3);
	regmap_bulk_read(spm->regmap, SPM_PCM_WDT_LATCH_3, latch + 3, 2);
	dev_info(dev, "PCM watchdog latches: %08x %08x %08x %08x %08x\n",
		 latch[0], latch[1], latch[2], latch[3], latch[4]);

	spm->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							"mediatek,infracfg");
	if (IS_ERR(spm->infracfg))
		return dev_err_probe(dev, PTR_ERR(spm->infracfg),
				     "failed to get INFRACFG_AO\n");

	spm->debugfs = debugfs_create_file("mt6797-spm", 0400, NULL, spm,
					   &mt6797_spm_status_fops);
	ret = devm_add_action_or_reset(dev, mt6797_spm_remove_debugfs, spm);
	if (ret)
		return ret;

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

	if (load_verify) {
		mutex_lock(&mt6797_spm_pcm_lock);
		ret = mt6797_spm_load_verify(spm, &image);
		mutex_unlock(&mt6797_spm_pcm_lock);
	}
	if (!ret)
		ret = mt6797_spm_suspend_init(pdev, spm, &image);
	if (!ret && spm->gicd)
		ret = mt6797_spm_sodi_init(spm);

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
#ifdef CONFIG_MTK_MT6797_SPM_SODI
	/* The idle program is allocated lazily, after probe devres. */
	.remove = mt6797_spm_sodi_remove,
#endif
	.driver = {
		.name = "mt6797-spm",
		.of_match_table = mt6797_spm_of_match,
	},
};

static struct platform_driver * const mt6797_spm_drivers[] = {
	&mt6797_spm_driver,
#ifdef CONFIG_MTK_MT6797_VCOREFS
	&mt6797_vcorefs_driver,
#endif
};

static int __init mt6797_spm_init(void)
{
	return platform_register_drivers(mt6797_spm_drivers,
					 ARRAY_SIZE(mt6797_spm_drivers));
}
module_init(mt6797_spm_init);

static void __exit mt6797_spm_exit(void)
{
	platform_unregister_drivers(mt6797_spm_drivers,
				    ARRAY_SIZE(mt6797_spm_drivers));
}
module_exit(mt6797_spm_exit);

MODULE_FIRMWARE(MT6797_SPM_FW_SUSPEND);
MODULE_DESCRIPTION("MediaTek MT6797 System Power Manager driver");
MODULE_LICENSE("GPL");
