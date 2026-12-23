// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 MCUMIXED clock driver
 *
 * The MCUMIXED block provides the per-cluster CPU PLLs and the muxes that
 * select each cluster's clock source. The Cortex-A53 little (LL) and big (L)
 * clusters and the CCI use the register-mapped ARMPLLs and ARMPLLDIV muxes
 * directly.
 *
 * The Cortex-A72 ("big") cluster ARMPLL is also exposed here even though it
 * is not in the MCUMIXED register map: it lives inside the iDVFS block and is
 * reachable only through secure-firmware SMC calls (the MT6797 ships the
 * vendor's closed ATF, which has no upstream replacement, so the PLL is driven
 * exactly as the vendor 3.18 BSP does through the iDVFS SIP calls). Its CPU
 * clock mux, by contrast, is the B-cluster field of the same shared ARMPLLDIV
 * register (0x270) this block owns, so it is a normal MCUMIXED cpumux. Keeping
 * both in one driver lets the shared register's regmap serialise the A72 mux
 * switch with the A53 muxes, and lets the generic mediatek-cpufreq driver run
 * A72 DVFS with the flow it already uses for the A53 clusters.
 *
 * MediaTek's kernel wraps every write to this block in a hardware semaphore of
 * the CPU DVFS processor (0x11015440 for the kernel, +4 for the processor's own
 * firmware, +8 for the secure firmware). Of the registers used here only the
 * mux register is shared: the secure firmware switches the Cortex-A72 mux, with
 * the semaphore held, when it powers that cluster on or off for CPU hotplug.
 * Another CPU may switch one of the other muxes at that time, so take the
 * semaphore for every access to the mux register. The PLL registers have no
 * other user: the DVFS processor runs only firmware that the kernel loads, and
 * none is.
 */

#include <dt-bindings/clock/mt6797-clk.h>
#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpuhotplug.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mtk_sip_svc.h>
#include <linux/units.h>

#include <asm/cputype.h>
#include <asm/smp_plat.h>

#include "clk-cpumux.h"
#include "clk-mtk.h"
#include "clk-pll.h"

/* Highest Cortex-A53 cluster frequency the vendor programs (L cluster, SB). */
#define MT6797_MCU_PLL_FMAX	(2002UL * MHZ)
/*
 * Keep the VCO at or above 1 GHz so mtk_pll_calc_values() never selects a
 * post divider larger than /2; the vendor reaches lower frequencies with the
 * (unmodelled) ARMPLLDIV_CKDIV divider instead, so the OPP tables stop above
 * the point where /4 would be needed.
 */
#define MT6797_MCU_PLL_FMIN	(1000UL * MHZ)

/*
 * CPU DVFS processor: the slot of the kernel in hardware semaphore 3. Writing 1
 * takes a free semaphore and gives back one that is held. The first register
 * enables writes to the block.
 */
#define DVFSP_POWERON_CONFIG_EN	0x000
#define DVFSP_REGWR_EN		0x0b160001
#define DVFSP_SEMA3_M0		0x440
#define DVFSP_SEMA_TIMEOUT_US	2000

/* Never freed: the syscon list has no way to remove a regmap. */
static struct {
	void __iomem *base;
	spinlock_t lock;
	unsigned long flags;
} mcu_sema;

static void mt6797_mcu_sema_lock(void *unused)
{
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&mcu_sema.lock, flags);
	mcu_sema.flags = flags;

	writel(DVFSP_REGWR_EN, mcu_sema.base + DVFSP_POWERON_CONFIG_EN);
	for (i = 0; i < DVFSP_SEMA_TIMEOUT_US / 10; i++) {
		writel(1, mcu_sema.base + DVFSP_SEMA3_M0);
		if (readl(mcu_sema.base + DVFSP_SEMA3_M0) & BIT(0))
			return;
		udelay(10);
	}
	/* The firmware needs a few microseconds. Go on as without it. */
	WARN_ONCE(1, "mt6797-mcu: hardware semaphore is stuck\n");
}

static void mt6797_mcu_sema_unlock(void *unused)
{
	/* A read right after a write may return the old value, see below. */
	ndelay(200);
	if (readl(mcu_sema.base + DVFSP_SEMA3_M0) & BIT(0))
		writel(1, mcu_sema.base + DVFSP_SEMA3_M0);
	spin_unlock_irqrestore(&mcu_sema.lock, mcu_sema.flags);
}

/* Let the muxes, which look this regmap up, access it under the semaphore. */
static int mt6797_mcu_sema_init(struct platform_device *pdev)
{
	static const struct regmap_config config = {
		.name = "mcumixed",
		.reg_bits = 32,
		.val_bits = 32,
		.reg_stride = 4,
		.max_register = 0xffc,
		.lock = mt6797_mcu_sema_lock,
		.unlock = mt6797_mcu_sema_unlock,
	};
	struct resource *res;
	struct regmap *map;
	void __iomem *base;
	struct clk *clk;
	int ret;

	/* a device tree without it has no Cortex-A72 power sequencer either */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res)
		return 0;

	clk = devm_clk_get_enabled(&pdev->dev, "dvfsp");
	if (IS_ERR(clk))
		return PTR_ERR(clk);
	if (mcu_sema.base)
		return 0;

	base = of_iomap(pdev->dev.of_node, 0);
	/* shared with the other users of the semaphores, so not requested */
	mcu_sema.base = ioremap(res->start, resource_size(res));
	if (!base || !mcu_sema.base) {
		ret = -ENOMEM;
		goto unmap;
	}
	spin_lock_init(&mcu_sema.lock);

	map = regmap_init_mmio(NULL, base, &config);
	if (IS_ERR(map)) {
		ret = PTR_ERR(map);
		goto unmap;
	}
	ret = of_syscon_register_regmap(pdev->dev.of_node, map);
	if (!ret) {
		__module_get(THIS_MODULE);
		return 0;
	}

	regmap_exit(map);
unmap:
	if (mcu_sema.base)
		iounmap(mcu_sema.base);
	mcu_sema.base = NULL;
	if (base)
		iounmap(base);
	return ret;
}

/* CON1 bit 31 is the PLL "change" bit. */
#define MT6797_MCU_PCW_CHG_BIT	31

/*
 * Program the post divider, pcw and the change bit of an ARMPLL in a single
 * write. The generic mtk_pll_set_rate_regs() writes the new pcw and then does
 * readl(CON1) | CHG; on MCUMIXED that read can return the stale value (the
 * vendor wraps every 0x1001Axxx write with ndelay(200), see
 * drivers/misc/.../freqhopping/mt6797/mt_freqhopping.c), which would write the
 * old pcw back with CHG set and leave the PLL at its previous rate while
 * cpufreq lowers the voltage. A single write avoids the read-after-write,
 * exactly as the vendor adjust_armpll_dds() does. The read-modify-write
 * preserves CON1 bit 30, an undocumented bit the vendor also keeps.
 */
static int mt6797_mcu_pll_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct mtk_clk_pll *pll = to_mtk_clk_pll(hw);
	u32 pcw = 0, postdiv, con1;

	mtk_pll_calc_values(pll, &pcw, &postdiv, rate, parent_rate);

	/*
	 * cpufreq parks the cluster on clk26m (a cpumux regmap write to 0x270)
	 * right before this; honour the MCUMIXED "first read after write" delay
	 * before reading CON1, as the vendor reg_write() does.
	 */
	ndelay(200);
	con1 = readl(pll->pcw_addr);
	con1 &= ~(POSTDIV_MASK << pll->data->pd_shift);
	con1 |= (ffs(postdiv) - 1) << pll->data->pd_shift;
	con1 &= ~GENMASK(pll->data->pcw_shift + pll->data->pcwbits - 1,
			 pll->data->pcw_shift);
	con1 |= pcw << pll->data->pcw_shift;
	con1 |= BIT(MT6797_MCU_PCW_CHG_BIT);
	writel(con1, pll->pcw_addr);

	udelay(20);

	return 0;
}

static const struct clk_ops mt6797_mcu_pll_ops = {
	.is_prepared	= mtk_pll_is_prepared,
	.prepare	= mtk_pll_prepare,
	.unprepare	= mtk_pll_unprepare,
	.recalc_rate	= mtk_pll_recalc_rate,
	.determine_rate	= mtk_pll_determine_rate,
	.set_rate	= mt6797_mcu_pll_set_rate,
};

#define PLL(_id, _name, _reg, _pwr_reg, _pd_reg, _pcw_reg) {	\
		.id = _id,					\
		.name = _name,					\
		.reg = _reg,					\
		.pwr_reg = _pwr_reg,				\
		.en_mask = 0,					\
		.flags = PLL_AO,				\
		.ops = &mt6797_mcu_pll_ops,			\
		.fmin = MT6797_MCU_PLL_FMIN,			\
		.fmax = MT6797_MCU_PLL_FMAX,			\
		.pcwbits = 21,					\
		.pd_reg = _pd_reg,				\
		.pd_shift = 24,					\
		.tuner_reg = 0,					\
		.pcw_reg = _pcw_reg,				\
		.pcw_shift = 0,					\
	}

/*
 * CON0 is at the base offset, CON1 (holding both the post-divider and the
 * pcw) at +4, and PWR_CON0 at +0xc, matching the vendor register map
 * (ARMCAXPLL{0,1,2}_CON1 = 0x204/0x214/0x224).
 */
static const struct mtk_pll_data mcu_plls[] = {
	PLL(CLK_MCU_ARMPLL_LL, "armpll_ll", 0x200, 0x20c, 0x204, 0x204),
	PLL(CLK_MCU_ARMPLL_L, "armpll_l", 0x210, 0x21c, 0x214, 0x214),
	PLL(CLK_MCU_CCIPLL, "ccipll", 0x220, 0x22c, 0x224, 0x224),
};

/*
 * Cortex-A72 ("big") cluster ARMPLL, driven through the iDVFS SIP call
 * (vendor mt_idvfs.h BigiDVFSPllSetFreq, frequency in MHz). The PLL is powered
 * and relocked by firmware, so it has no Linux gate and no parent; cpufreq
 * parks the cluster on clk26m (through the ARMPLLDIV mux below) while the SMC
 * relocks it, exactly as the A53 clusters do on this register.
 */
#define MTK_SIP_IDVFS_PLLSETFREQ	MTK_SIP_SMC_CMD(0x3B8)

/*
 * Vendor BigiDVFSPllSetFreq accepts 250..3000 MHz; the OPP tables stay well
 * inside this range.
 */
#define MT6797_ARMPLL_B_FMIN_MHZ	250U
#define MT6797_ARMPLL_B_FMAX_MHZ	3000U

/*
 * The A72 ARMPLL has no Linux-visible register (it lives in the iDVFS block,
 * reachable only through the secure SIP calls), so its rate cannot be computed
 * from hardware like the register-mapped A53/CCI PLLs, and the iDVFS GetFreq
 * SIP is unreliable here (it returns a live rate only once firmware has enabled
 * iDVFS, which a bootloader-powered cluster has not). So .recalc_rate reports
 * the last rate programmed through .set_rate, cached here. The rate is unknown
 * until the first .set_rate -- the cache starts at 0 (reported honestly, rather
 * than inventing a boot rate) and the mediatek-cpufreq driver programs a real
 * OPP at policy .init, so a CPU clock backing a live A72 policy is never read
 * back as 0. While a Cortex-A72 is online only .set_rate changes the rate, so
 * the cache mirrors the hardware.
 *
 * With the last Cortex-A72 the firmware powers the PLL off, and the next CPU_ON
 * starts it at about 750 MHz. The hotplug callback below then programs the
 * cached rate again. If that fails it sets the cache back to 0: the clock is
 * CLK_GET_RATE_NOCACHE to let the clock core notice.
 */
struct mt6797_armpll_b {
	struct clk_hw	hw;
	unsigned long	rate;
};

static inline struct mt6797_armpll_b *to_armpll_b(struct clk_hw *hw)
{
	return container_of(hw, struct mt6797_armpll_b, hw);
}

static unsigned long mt6797_armpll_b_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	return to_armpll_b(hw)->rate;
}

static int mt6797_armpll_b_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	unsigned int mhz = DIV_ROUND_CLOSEST_ULL(req->rate, HZ_PER_MHZ);
	unsigned long rate;

	/*
	 * The SIP programs an integer number of MHz. Round the request to the
	 * nearest MHz within the PLL's own frequency range, and reject it if
	 * that lands outside the caller's [min_rate, max_rate] window.
	 */
	mhz = clamp(mhz, MT6797_ARMPLL_B_FMIN_MHZ, MT6797_ARMPLL_B_FMAX_MHZ);
	rate = mhz * HZ_PER_MHZ;
	if (rate < req->min_rate || rate > req->max_rate)
		return -EINVAL;

	req->rate = rate;

	return 0;
}

static int mt6797_armpll_b_set_rate(struct clk_hw *hw, unsigned long rate,
				    unsigned long parent_rate)
{
	struct mt6797_armpll_b *armpll = to_armpll_b(hw);
	unsigned int mhz = DIV_ROUND_CLOSEST_ULL(rate, HZ_PER_MHZ);
	struct arm_smccc_res res;

	mhz = clamp(mhz, MT6797_ARMPLL_B_FMIN_MHZ, MT6797_ARMPLL_B_FMAX_MHZ);

	arm_smccc_smc(MTK_SIP_IDVFS_PLLSETFREQ, mhz, 0, 0, 0, 0, 0, 0, &res);
	/*
	 * The iDVFS SIP returns an SMCCC-style 32-bit status (the vendor casts
	 * the result to int). Any negative value -- NOT_SUPPORTED, INVALID_
	 * PARAMETER or a firmware error -- means the rate was not programmed.
	 */
	if ((s32)res.a0 < 0)
		return -EIO;

	armpll->rate = mhz * HZ_PER_MHZ;

	return 0;
}

static const struct clk_ops mt6797_armpll_b_ops = {
	.recalc_rate	= mt6797_armpll_b_recalc_rate,
	.determine_rate	= mt6797_armpll_b_determine_rate,
	.set_rate	= mt6797_armpll_b_set_rate,
};

/* The Cortex-A72 cores are cpu@200 and cpu@201. */
#define MT6797_ARMPLL_B_CLUSTER	2

static struct {
	struct mt6797_armpll_b *pll;
	struct clk *pll_clk, *mux, *park;
	int state;
} armpll_b_hotplug;

static bool mt6797_cpu_is_a72(unsigned int cpu)
{
	return MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1) ==
	       MT6797_ARMPLL_B_CLUSTER;
}

/*
 * Runs on the new CPU. If it is the first of its cluster, set the PLL to the
 * rate it had before the cluster was powered off, parked on clk26m as cpufreq
 * does it. The clock core would skip a clk_set_rate() to the cached rate. The
 * voltage has not changed: this must not touch a regulator, because on resume
 * from suspend the CPUs come back before the I2C buses.
 */
static int mt6797_armpll_b_cpu_online(unsigned int cpu)
{
	struct mt6797_armpll_b *pll = armpll_b_hotplug.pll;
	unsigned int other;
	int ret;

	if (!pll->rate || !mt6797_cpu_is_a72(cpu))
		return 0;

	for_each_online_cpu(other)
		if (other != cpu && mt6797_cpu_is_a72(other))
			return 0;

	ret = clk_set_parent(armpll_b_hotplug.mux, armpll_b_hotplug.park);
	if (!ret)
		ret = mt6797_armpll_b_set_rate(&pll->hw, pll->rate, 0);
	if (clk_set_parent(armpll_b_hotplug.mux, armpll_b_hotplug.pll_clk))
		pr_err("mt6797-mcu: Cortex-A72 clock left on clk26m\n");
	if (ret) {
		pr_err("mt6797-mcu: cannot restore the Cortex-A72 PLL: %d\n",
		       ret);
		pll->rate = 0;
		clk_get_rate(armpll_b_hotplug.pll_clk);
	}

	return 0;
}

static int mt6797_armpll_b_hotplug_init(struct device *dev,
					struct clk_hw_onecell_data *clk_data)
{
	struct clk_hw *pll = clk_data->hws[CLK_MCU_ARMPLL_B];
	struct clk_hw *mux = clk_data->hws[CLK_MCU_ARMPLLDIV_B];

	armpll_b_hotplug.pll = to_armpll_b(pll);
	armpll_b_hotplug.pll_clk = devm_clk_hw_get_clk(dev, pll, "hotplug");
	if (IS_ERR(armpll_b_hotplug.pll_clk))
		return PTR_ERR(armpll_b_hotplug.pll_clk);
	armpll_b_hotplug.mux = devm_clk_hw_get_clk(dev, mux, "hotplug");
	if (IS_ERR(armpll_b_hotplug.mux))
		return PTR_ERR(armpll_b_hotplug.mux);
	armpll_b_hotplug.park = devm_clk_get(dev, "clk26m");
	if (IS_ERR(armpll_b_hotplug.park))
		return PTR_ERR(armpll_b_hotplug.park);

	armpll_b_hotplug.state =
		cpuhp_setup_state_nocalls(CPUHP_AP_ONLINE_DYN,
					  "clk/mt6797-armpll-b:online",
					  mt6797_armpll_b_cpu_online, NULL);

	return min(armpll_b_hotplug.state, 0);
}

static int mt6797_register_armpll_b(struct device *dev,
				    struct clk_hw_onecell_data *clk_data)
{
	static const struct clk_init_data init = {
		.name		= "armpll_b",
		.ops		= &mt6797_armpll_b_ops,
		.flags		= CLK_GET_RATE_NOCACHE,
		.num_parents	= 0,
	};
	struct mt6797_armpll_b *armpll;
	int ret;

	armpll = devm_kzalloc(dev, sizeof(*armpll), GFP_KERNEL);
	if (!armpll)
		return -ENOMEM;

	/*
	 * Start with the rate unknown (0): the clock core calls .recalc_rate
	 * during registration, and no SMC may be issued here -- the cluster may
	 * still be off (firmware/the bootloader powers it, not this driver), and
	 * the iDVFS GetFreq SIP is unreliable, so the power-on rate cannot be
	 * read back. mediatek-cpufreq forces a real .set_rate() (the first SMC)
	 * at policy .init, once the cluster is online, which is what makes the
	 * cache start mirroring the hardware.
	 */
	armpll->rate = 0;
	armpll->hw.init = &init;

	ret = devm_clk_hw_register(dev, &armpll->hw);
	if (ret)
		return ret;

	clk_data->hws[CLK_MCU_ARMPLL_B] = &armpll->hw;

	return 0;
}

/*
 * Each ARMPLLDIV mux can select clk26m, its own ARMPLL, mainpll or univpll,
 * but the mainpll/univpll inputs are only valid with a TOPCKGEN alternate
 * clock this driver does not model, so every mux here exposes only clk26m and
 * the cluster's own ARMPLL. cpufreq parks the cluster on clk26m while the
 * ARMPLL relocks.
 */
static const char * const armpll_ll_parents[] = { "clk26m", "armpll_ll" };
static const char * const armpll_l_parents[] = { "clk26m", "armpll_l" };
static const char * const ccipll_parents[] = { "clk26m", "ccipll" };

/*
 * The A72 mux exposes the same two parents. mediatek-cpufreq takes
 * clk_get_parent() of the CPU clock as the ARMPLL and calls clk_set_rate() on
 * it, so mainpll/univpll must not be reachable here -- retuning a system PLL
 * would be catastrophic. Listing only {clk26m, armpll_b} guarantees that: if
 * the bootloader leaves the 2-bit ARMPLLDIV field on the mainpll/univpll
 * selector (2 or 3), the generic cpumux .get_parent returns an out-of-range
 * index and the clock reads back with no parent, which mediatek-cpufreq
 * rejects at init. The A72 policy only comes up once the cluster is online and
 * the cl2/bootloader power-on path has selected armpll_b (selector 1).
 */
static const char * const armpll_b_parents[] = { "clk26m", "armpll_b" };

/* ARMPLLDIV_MUXSEL (0x270): B = [1:0], LL = [3:2], L = [5:4], CCI = [7:6] */
static const struct mtk_composite cpu_muxes[] = {
	MUX(CLK_MCU_ARMPLLDIV_LL, "armpll_ll_sel", armpll_ll_parents, 0x270, 2, 2),
	MUX(CLK_MCU_ARMPLLDIV_L, "armpll_l_sel", armpll_l_parents, 0x270, 4, 2),
	MUX(CLK_MCU_ARMPLLDIV_CCI, "ccipll_sel", ccipll_parents, 0x270, 6, 2),
	MUX(CLK_MCU_ARMPLLDIV_B, "armpll_b_sel", armpll_b_parents, 0x270, 0, 2),
};

#define MT6797_MCU_NR_CLK	(CLK_MCU_ARMPLLDIV_B + 1)

static int clk_mt6797_mcu_probe(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	struct clk_hw_onecell_data *clk_data;
	int ret;

	ret = mt6797_mcu_sema_init(pdev);
	if (ret)
		return dev_err_probe(&pdev->dev, ret, "no semaphore\n");

	clk_data = mtk_alloc_clk_data(MT6797_MCU_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_plls(&pdev->dev, mcu_plls, ARRAY_SIZE(mcu_plls),
				    clk_data);
	if (ret)
		goto free_clk_data;

	/* Register "armpll_b" before the cpumuxes: the B mux is its consumer. */
	ret = mt6797_register_armpll_b(&pdev->dev, clk_data);
	if (ret)
		goto unregister_plls;

	ret = mtk_clk_register_cpumuxes(&pdev->dev, node, cpu_muxes,
					ARRAY_SIZE(cpu_muxes), clk_data);
	if (ret)
		goto unregister_plls;

	/*
	 * Before the provider: cpufreq waits for these clocks, so its hotplug
	 * callback comes later than this one and finds the PLL restored.
	 */
	ret = mt6797_armpll_b_hotplug_init(&pdev->dev, clk_data);
	if (ret)
		goto unregister_cpumuxes;

	ret = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto remove_hp_state;

	platform_set_drvdata(pdev, clk_data);

	return 0;

remove_hp_state:
	cpuhp_remove_state_nocalls(armpll_b_hotplug.state);
unregister_cpumuxes:
	mtk_clk_unregister_cpumuxes(cpu_muxes, ARRAY_SIZE(cpu_muxes), clk_data);
unregister_plls:
	mtk_clk_unregister_plls(mcu_plls, ARRAY_SIZE(mcu_plls), clk_data);
free_clk_data:
	mtk_free_clk_data(clk_data);

	return ret;
}

static void clk_mt6797_mcu_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);
	struct device_node *node = pdev->dev.of_node;

	of_clk_del_provider(node);
	cpuhp_remove_state_nocalls(armpll_b_hotplug.state);
	mtk_clk_unregister_cpumuxes(cpu_muxes, ARRAY_SIZE(cpu_muxes), clk_data);
	mtk_clk_unregister_plls(mcu_plls, ARRAY_SIZE(mcu_plls), clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id of_match_clk_mt6797_mcu[] = {
	{ .compatible = "mediatek,mt6797-mcumixed" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6797_mcu);

static struct platform_driver clk_mt6797_mcu_drv = {
	.probe = clk_mt6797_mcu_probe,
	.remove = clk_mt6797_mcu_remove,
	.driver = {
		.name = "clk-mt6797-mcu",
		.of_match_table = of_match_clk_mt6797_mcu,
		/* These clocks back a live cpufreq policy; do not allow unbind. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(clk_mt6797_mcu_drv);

MODULE_DESCRIPTION("MediaTek MT6797 MCUMIXED clock driver");
MODULE_LICENSE("GPL");
