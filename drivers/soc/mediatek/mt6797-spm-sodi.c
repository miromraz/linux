// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 idle state of the boot CPU through the SPM ("SODI")
 *
 * When CPU0 is the only CPU online and idle, the PCM idle program turns its
 * cluster off, puts the DRAM into self-refresh and wakes everything up again
 * for an interrupt or shortly before the next timer event. The system does not
 * notice, except for the 2 ms this takes.
 *
 * The hardware sequence is the one of mt6797-spm-sleep.c by "ixoo"
 * (gemini-pda-mainline ac53e6ef9570, GPL-2.0-only), which has run thousands of
 * these periods on this SoC. "F:n" below is a line of that file. References to
 * the vendor 3.18 kernel are relative to its drivers/misc/mediatek/base/power/
 * directory unless they start with drivers/.
 *
 * The state needs the PCM for itself, which stops the VCORE and DRAM scaling.
 * It is therefore off until somebody sets the module parameter "sodi", which
 * makes sense with a dark screen and the other CPUs offline.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/cpuidle.h>
#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/irqchip/arm-gic-v3.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/psci.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/suspend.h>

#include <asm/arch_timer.h>
#include <asm/barrier.h>
#include <asm/sysreg.h>

#include "mt6797-spm.h"

#define MT6797_SPM_FW_SODI		"mediatek/mt6797/pcm_sodi.bin"

#define SPM_SCP_MAILBOX			0x098
#define SPM_PWR_STATUS			0x180
#define SPM_PWR_STATUS_2ND		0x184
#define SPM_CPU_PWR_STATUS		0x188
#define SPM_CPU_PWR_STATUS_2ND		0x18c
#define SPM_MD1_PWR_CON			0x320
#define SPM_C2K_PWR_CON			0x328
#define SPM_PASR_DPD_3			0x63c

/*
 * F:193 and F:252-265 without DIS_CPU_PDN: with the CPU powered the program
 * can hang when it stops the bus masters (F:277-283). DIS_VPROC_VSRAM_DVS has
 * to be set, or the program drives the CPU buck over I2C6.
 */
#define SODI_FLAGS			(SPM_FLAG_DIS_VCORE_DVS | \
					 SPM_FLAG_DIS_VCORE_DFS | \
					 SPM_FLAG_DIS_DPD | \
					 SPM_FLAG_DIS_VPROC_VSRAM_DVS | \
					 BIT(12) |	/* SODI_CG_MODE */ \
					 BIT(15) |	/* DIS_SRCCLKEN_LOW */ \
					 SPM_FLAG_DIS_SYSRAM_SLEEP | \
					 BIT(19))	/* no DMA in LPMP3 */
/* F:205 without APXGPT and CONN2AP (F:684) */
#define SODI_WAKE_SRC			0x0f57c5c5
/* F:1377, F:294, F:1382: only the CPUs of the two A53 clusters count */
#define SODI_AP_STANDBY_CON		0x04080011
#define SODI_SRC2_MASK			0x08ff009f
#define SODI_NUM_CPUS			8

/* F:1971-1972, F:2442-2446 */
#define SODI_EXIT_US			2000
#define SODI_MIN_US			20000
#define SODI_MAX_US			(2 * USEC_PER_SEC)
/* After this many short periods in a row leave the state alone, F:1979-1980 */
#define SODI_SHORT_RUN			8
#define SODI_BACKOFF_US			USEC_PER_SEC

/* CPU1-9 and the clusters of CPU4-7 and CPU8-9, F:722-735 */
#define CPU_PWR_OTHERS			(GENMASK(14, 6) | BIT(17) | BIT(18))
#define CPU_PWR_2ND_OTHERS		(CPU_PWR_OTHERS & ~GENMASK(7, 0))
/*
 * Power domains with bus masters: mm, isp, vdec, mfg, mjc and venc as in
 * cg_check_idle_can_enter(), spm_v2/mt_idle_mt6797.c:290-316, and audio, whose
 * DMA the program does not wait for (F:1885-1890).
 */
#define PWR_STA_MASTERS			(BIT(3) | BIT(5) | BIT(7) | GENMASK(13, 8) | \
					 BIT(20) | BIT(21) | BIT(24))

/* INFRACFG_AO clock gates, a set status bit is a stopped clock */
static const struct {
	u16 set, clr, sta;
	/* the state is refused with one of these on, F:1910-1933 and F:518-532 */
	u32 blocking;
	/* the program leaves these in a state of its own, F:1019-1042 */
	u32 restore;
} sodi_cg[SPM_STATUS_CG_REGS] = {
	{ 0x080, 0x084, 0x090, 0x03aff900, BIT(9) },	/* GCE */
	/*
	 * Without L2C_SRAM (bit 22), which is in the vendor's mask: the SoC
	 * hangs here when it stops, see clk-mt6797.c.
	 */
	{ 0x088, 0x08c, 0x094, 0x00040816, BIT(10) },	/* AUXADC */
	{ 0x0a8, 0x0ac, 0x0b0, 0x21fe36fd, BIT(1) },	/* I2C_APPM */
};

/*
 * The SYS_CIRQ, drivers/misc/mediatek/cirq/mt_sys_cirq.h:27-38. It watches the
 * lines from SPI 72 on and raises SPI 291 itself (F:213-235).
 */
#define MT6797_CIRQ_BASE		0x10204000
#define MT6797_CIRQ_SIZE		0x400
#define CIRQ_SPI_FIRST			72
#define CIRQ_LINES			220
#define CIRQ_WORDS			DIV_ROUND_UP(CIRQ_LINES, 32)
#define CIRQ_OWN_SPI			291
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

/* MCUCFG: which SPIs are inverted, vendor mt6797.dtsi:394-395 */
#define MCUCFG_INT_POL0			0x620	/* SPI 0-255 */
#define MCUCFG_INT_POL1			0x690	/* SPI 256-383 */

/* The program may reset this controller (F:1865-1877) */
#define MT6797_I2C6_PATH		"/i2c@1100e000"

enum sodi_refusal {
	REFUSED_CPUS, REFUSED_SHORT, REFUSED_BACKOFF, REFUSED_PM, REFUSED_PCM,
	REFUSED_I2C, REFUSED_MODEM, REFUSED_POWER, REFUSED_CLOCK, REFUSED_IRQ,
	NUM_REFUSALS
};

static const char * const sodi_refusal_names[NUM_REFUSALS] = {
	"another CPU is on", "timer too close", "back-off", "system sleep",
	"PCM in use", "I2C6 in use", "modem on", "power domain on", "clock on",
	"interrupt pending",
};

struct sodi {
	struct mt6797_spm *spm;
	struct mt6797_spm_prog prog;
	struct i2c_adapter *i2c6;
	struct clk *cirq_clk;
	void __iomem *cirq;
	struct dentry *debugfs;
	bool enabled;
	bool broken;

	/* Written by CPU0 when idle */
	unsigned int short_run;
	u64 backoff_end;
	u64 entries, errors, ticks;
	u64 refused[NUM_REFUSALS];
	u32 blocking[SPM_STATUS_CG_REGS];
	u32 pwr_blocking;
	u32 wake_sources, last_r12;
};

/* The callbacks of cpuidle and of the module parameter carry no context. */
static struct sodi *sodi;

static u64 sodi_us_to_ticks(u64 us)
{
	return mul_u64_u32_div(us, arch_timer_get_cntfrq(), USEC_PER_SEC);
}

/* Ticks until the next event of the timers of this CPU (F:2317-2336) */
static u64 sodi_timer_left(void)
{
	u64 left = U64_MAX, now, cval;
	u32 ctl;

	isb();
	ctl = read_sysreg(cntv_ctl_el0);
	if ((ctl & ARCH_TIMER_CTRL_ENABLE) && !(ctl & ARCH_TIMER_CTRL_IT_MASK)) {
		now = read_sysreg(cntvct_el0);
		cval = read_sysreg(cntv_cval_el0);
		left = cval > now ? cval - now : 0;
	}
	ctl = read_sysreg(cntp_ctl_el0);
	if ((ctl & ARCH_TIMER_CTRL_ENABLE) && !(ctl & ARCH_TIMER_CTRL_IT_MASK)) {
		now = read_sysreg(cntpct_el0);
		cval = read_sysreg(cntp_cval_el0);
		left = min(left, cval > now ? cval - now : 0);
	}

	return left;
}

/* May the program run now? F:1243-1266, F:1919-1935 and the vendor's checks */
static int sodi_check(struct sodi *so)
{
	struct mt6797_spm *spm = so->spm;
	bool clocks = false;
	unsigned int i;
	u32 val;

	if (num_online_cpus() != 1 || smp_processor_id())
		return REFUSED_CPUS;
	if (__arch_counter_get_cntvct() < so->backoff_end)
		return REFUSED_BACKOFF;
	if (sodi_timer_left() < sodi_us_to_ticks(SODI_MIN_US))
		return REFUSED_SHORT;

	/*
	 * No other CPU is online and the interrupts are off. What is free now
	 * stays free until the end of the period.
	 */
	if (pm_suspend_in_progress())
		return REFUSED_PM;
	if (!cpus_read_trylock())
		return REFUSED_CPUS;
	cpus_read_unlock();
	if (mutex_is_locked(&mt6797_spm_pcm_lock) || mt6797_spm_pcm_in_use(spm))
		return REFUSED_PCM;
	if (rt_mutex_base_is_locked(&so->i2c6->bus_lock.rtmutex))
		return REFUSED_I2C;

	if ((mt6797_spm_read(spm, SPM_CPU_PWR_STATUS) & CPU_PWR_OTHERS) ||
	    (mt6797_spm_read(spm, SPM_CPU_PWR_STATUS_2ND) & CPU_PWR_2ND_OTHERS))
		return REFUSED_CPUS;
	if ((mt6797_spm_read(spm, SPM_MD1_PWR_CON) & 0x1f) != 0x12 ||
	    (mt6797_spm_read(spm, SPM_C2K_PWR_CON) & 0x1f) != 0x12)
		return REFUSED_MODEM;
	val = (mt6797_spm_read(spm, SPM_PWR_STATUS) |
	       mt6797_spm_read(spm, SPM_PWR_STATUS_2ND)) & PWR_STA_MASTERS;
	if (val) {
		so->pwr_blocking = val;
		return REFUSED_POWER;
	}
	for (i = 0; i < ARRAY_SIZE(sodi_cg); i++) {
		regmap_read(spm->infracfg, sodi_cg[i].sta, &val);
		so->blocking[i] = ~val & sodi_cg[i].blocking;
		clocks |= so->blocking[i];
	}
	if (clocks)
		return REFUSED_CLOCK;

	/*
	 * With a wake-up pending the program neither powers the CPU off nor on
	 * again, and the CPU would stay in the firmware for good.
	 */
	if (read_sysreg(isr_el1) ||
	    (mt6797_spm_read(spm, SPM_WAKEUP_STA) & SODI_WAKE_SRC))
		return REFUSED_IRQ;

	return -1;
}

/* mt_cirq_clone_gic() and mt_cirq_enable(), mt_sys_cirq.c:310-323, 460-556 */
static void sodi_cirq_enable(struct sodi *so)
{
	struct mt6797_spm *spm = so->spm;
	unsigned int w, b;

	for (w = 0; w < CIRQ_WORDS; w++) {
		u32 edge = 0, level = 0, high = 0;

		writel(~0U, so->cirq + CIRQ_MASK_SET + 4 * w);
		writel(~0U, so->cirq + CIRQ_ACK + 4 * w);
		for (b = 0; b < 32 && 32 * w + b < CIRQ_LINES; b++) {
			unsigned int spi = CIRQ_SPI_FIRST + 32 * w + b;
			unsigned int intid = 32 + spi;
			u32 pol = spi < 256 ? MCUCFG_INT_POL0 + 4 * (spi / 32) :
				  MCUCFG_INT_POL1 + 4 * ((spi - 256) / 32);

			if (intid == spm->spm_intid || spi == CIRQ_OWN_SPI ||
			    !(readl(spm->gicd + GICD_ISENABLER + 4 * (intid / 32)) &
			      BIT(intid % 32)))
				continue;
			if (readl(spm->gicd + GICD_ICFGR + 4 * (intid / 16)) &
			    BIT(2 * (intid % 16) + 1))
				edge |= BIT(b);
			else
				level |= BIT(b);
			if (!(readl(spm->mcucfg + pol) & BIT(spi % 32)))
				high |= BIT(b);
		}
		writel(edge, so->cirq + CIRQ_SENS_CLR + 4 * w);
		writel(level, so->cirq + CIRQ_SENS_SET + 4 * w);
		writel(high, so->cirq + CIRQ_POL_SET + 4 * w);
		writel((edge | level) & ~high, so->cirq + CIRQ_POL_CLR + 4 * w);
		writel(edge | level, so->cirq + CIRQ_MASK_CLR + 4 * w);
	}
	writel((readl(so->cirq + CIRQ_CON) & ~CIRQ_EDGE) | CIRQ_EN,
	       so->cirq + CIRQ_CON);
}

/*
 * Hand what was recorded to the GIC, mt_cirq_flush() and mt_cirq_disable(),
 * mt_sys_cirq.c:350-453. A status that is not acknowledged ends the next period
 * at once.
 */
static void sodi_cirq_flush(struct sodi *so)
{
	unsigned int w;

	writel(readl(so->cirq + CIRQ_CON) | CIRQ_FLUSH, so->cirq + CIRQ_CON);
	for (w = 0; w < CIRQ_WORDS; w++)
		writel(~0U, so->cirq + CIRQ_ACK + 4 * w);
	writel(readl(so->cirq + CIRQ_CON) & ~(CIRQ_EN | CIRQ_EDGE),
	       so->cirq + CIRQ_CON);
	for (w = 0; w < CIRQ_WORDS; w++)
		writel(~0U, so->cirq + CIRQ_MASK_SET + 4 * w);
}

/* One period, F:1240-1560 and F:2403-2475. Returns how long it was in ticks. */
static int sodi_run(struct sodi *so, u64 *ticks)
{
	u64 us = div_u64(min(sodi_timer_left(), sodi_us_to_ticks(SODI_MAX_US)) *
			 USEC_PER_SEC, arch_timer_get_cntfrq()) - SODI_EXIT_US;
	struct mt6797_spm *spm = so->spm;
	struct mt6797_spm_wake w = { };
	u32 cntv, cntp, val, cg[ARRAY_SIZE(sodi_cg)];
	u64 cntv_cval, cntp_cval, t0;
	unsigned int i;
	int ret, err;

	/* The CPU comes back with these reset, and they must not wake it. */
	cntv = read_sysreg(cntv_ctl_el0);
	cntp = read_sysreg(cntp_ctl_el0);
	cntv_cval = read_sysreg(cntv_cval_el0);
	cntp_cval = read_sysreg(cntp_cval_el0);
	write_sysreg(cntv | ARCH_TIMER_CTRL_IT_MASK, cntv_ctl_el0);
	write_sysreg(cntp | ARCH_TIMER_CTRL_IT_MASK, cntp_ctl_el0);
	isb();
	for (i = 0; i < ARRAY_SIZE(sodi_cg); i++)
		regmap_read(spm->infracfg, sodi_cg[i].sta, &cg[i]);

	/* The program compares these when its timer ends, F:1399-1401 */
	regmap_write(spm->regmap, SPM_SCP_MAILBOX, 1);
	regmap_write(spm->regmap, SPM_PASR_DPD_3, 0);
	ret = mt6797_spm_kick(spm, &so->prog, SODI_FLAGS | spm->chip_flags,
			      div_u64(us * 32768, USEC_PER_SEC), &w);
	if (ret)
		goto restore_timers;

	/* This order, F:1460-1473. Before the start periods did not return. */
	sodi_cirq_enable(so);
	mt6797_spm_gic_mask(spm);

	t0 = __arch_counter_get_cntvct();
	ret = cpu_pm_enter();
	if (!ret) {
		ret = psci_cpu_suspend_enter(MT6797_PSCI_CLUSTER_PDN);
		cpu_pm_exit();
	}
	/* The program still runs for a moment after it powers the CPU on. */
	if (!ret)
		ret = read_poll_timeout_atomic(mt6797_spm_read, val,
					       val & ISRS_PCM_RETURN, 10, 5000,
					       false, spm, SPM_IRQ_STA);
	*ticks = __arch_counter_get_cntvct() - t0;

	sodi_cirq_flush(so);
	err = mt6797_spm_collect(spm, &w);
	if (!ret)
		ret = err ?: w.assert_pc ? -EIO : 0;
	for (i = 0; i < ARRAY_SIZE(sodi_cg); i++) {
		regmap_read(spm->infracfg, sodi_cg[i].sta, &val);
		if ((val ^ cg[i]) & sodi_cg[i].restore)
			regmap_write(spm->infracfg,
				     cg[i] & sodi_cg[i].restore ?
				     sodi_cg[i].set : sodi_cg[i].clr,
				     sodi_cg[i].restore);
	}
	mt6797_spm_gic_restore(spm);
	so->last_r12 = w.r12;
	so->wake_sources |= w.r12;

restore_timers:
	write_sysreg(cntv_cval, cntv_cval_el0);
	write_sysreg(cntp_cval, cntp_cval_el0);
	write_sysreg(cntv, cntv_ctl_el0);
	write_sysreg(cntp, cntp_ctl_el0);
	isb();

	return ret;
}

/* cpu_do_idle() is not exported */
static __always_inline void sodi_wfi(void)
{
	dsb(sy);
	wfi();
}

static __cpuidle int sodi_wfi_enter(struct cpuidle_device *dev,
				    struct cpuidle_driver *drv, int index)
{
	sodi_wfi();

	return index;
}

static __cpuidle int sodi_enter(struct cpuidle_device *dev,
				struct cpuidle_driver *drv, int index)
{
	struct sodi *so = sodi;
	u64 ticks = 0;
	int why;

	why = so->broken ? REFUSED_PCM : sodi_check(so);
	if (why >= 0) {
		so->refused[why]++;
		ct_cpuidle_enter();
		sodi_wfi();
		ct_cpuidle_exit();
		return 0;
	}

	if (sodi_run(so, &ticks)) {
		so->errors++;
		so->broken = true;
		return -EIO;
	}
	so->entries++;
	so->ticks += ticks;
	if (ticks >= sodi_us_to_ticks(SODI_MIN_US)) {
		so->short_run = 0;
	} else if (++so->short_run >= SODI_SHORT_RUN) {
		so->short_run = 0;
		so->backoff_end = __arch_counter_get_cntvct() +
				  sodi_us_to_ticks(SODI_BACKOFF_US);
	}

	return index;
}

static struct cpuidle_driver sodi_driver = {
	.name = "mt6797_sodi",
	.owner = THIS_MODULE,
	.states = {
		{
			.enter = sodi_wfi_enter,
			.exit_latency = 1,
			.target_residency = 1,
			.name = "WFI",
			.desc = "ARM WFI",
		}, {
			.enter = sodi_enter,
			.exit_latency = SODI_EXIT_US,
			.target_residency = SODI_MIN_US,
			.flags = CPUIDLE_FLAG_RCU_IDLE,
			.name = "SODI",
			.desc = "cluster off, DRAM in self-refresh",
		},
	},
	.state_count = 2,
};

static int sodi_show(struct seq_file *s, void *unused)
{
	struct sodi *so = s->private;
	unsigned int i;

	seq_printf(s, "enabled %d broken %d\n", so->enabled, so->broken);
	seq_printf(s, "periods %llu, %llu ms in total, errors %llu\n",
		   so->entries,
		   div_u64(so->ticks, arch_timer_get_cntfrq() / MSEC_PER_SEC),
		   so->errors);
	seq_printf(s, "wake-up r12 %#x, all so far %#x\n", so->last_r12,
		   so->wake_sources);
	for (i = 0; i < NUM_REFUSALS; i++)
		seq_printf(s, "refused, %s: %llu\n", sodi_refusal_names[i],
			   so->refused[i]);
	seq_printf(s, "last blocking power domains %#x\n", so->pwr_blocking);
	mt6797_spm_show_clocks(s, "last blocking clocks", so->blocking);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sodi);

static int sodi_load(struct sodi *so)
{
	struct mt6797_pcm_image img;
	const struct firmware *fw;
	int ret;

	if (so->prog.im_addr)
		return 0;

	ret = request_firmware(&fw, MT6797_SPM_FW_SODI, so->spm->dev);
	if (ret)
		return ret;
	ret = mt6797_pcm_parse(fw->data, fw->size, &img) ?:
	      mt6797_spm_prog_load(so->spm, &img, &so->prog);
	release_firmware(fw);

	return ret;
}

static int sodi_enable(struct sodi *so)
{
	struct device_node *np;
	int ret;

	ret = sodi_load(so);
	if (ret)
		return ret;

	np = of_find_node_by_path(MT6797_I2C6_PATH);
	so->i2c6 = of_get_i2c_adapter_by_node(np);
	of_node_put(np);
	if (!so->i2c6)
		return -ENODEV;

	ret = clk_prepare_enable(so->cirq_clk);
	if (ret)
		goto put_i2c;
	ret = mt6797_vcorefs_pause();
	if (ret)
		goto disable_clk;

	so->broken = false;
	sodi_driver.cpumask = (struct cpumask *)cpumask_of(0);
	ret = cpuidle_register(&sodi_driver, NULL);
	if (ret)
		goto unpause;
	so->enabled = true;

	return 0;

unpause:
	mt6797_vcorefs_unpause();
disable_clk:
	clk_disable_unprepare(so->cirq_clk);
put_i2c:
	i2c_put_adapter(so->i2c6);

	return ret;
}

static void sodi_disable(struct sodi *so)
{
	if (!so->enabled)
		return;
	so->enabled = false;
	cpuidle_unregister(&sodi_driver);
	mt6797_vcorefs_unpause();
	clk_disable_unprepare(so->cirq_clk);
	i2c_put_adapter(so->i2c6);
}

static int sodi_set(const char *val, const struct kernel_param *kp)
{
	bool on;
	int ret;

	ret = kstrtobool(val, &on);
	if (ret)
		return ret;
	if (!sodi)
		return -ENODEV;
	if (on == sodi->enabled)
		return 0;
	if (on)
		return sodi_enable(sodi);
	sodi_disable(sodi);

	return 0;
}

static int sodi_get(char *buffer, const struct kernel_param *kp)
{
	return sysfs_emit(buffer, "%c\n", sodi && sodi->enabled ? 'Y' : 'N');
}

static const struct kernel_param_ops sodi_param_ops = {
	.set = sodi_set,
	.get = sodi_get,
};
module_param_cb(sodi, &sodi_param_ops, NULL, 0644);
MODULE_PARM_DESC(sodi,
		 "Idle state of CPU0 with its cluster off, stops the VCORE and DRAM scaling (experimental, only at runtime, default off)");

static void sodi_remove(void *data)
{
	struct sodi *so = data;

	kernel_param_lock(THIS_MODULE);
	sodi_disable(so);
	sodi = NULL;
	kernel_param_unlock(THIS_MODULE);
	debugfs_remove(so->debugfs);
}

/* Without the clock there is no idle state, but everything else works. */
int mt6797_spm_sodi_init(struct mt6797_spm *spm)
{
	struct device *dev = spm->dev;
	struct sodi *so;

	so = devm_kzalloc(dev, sizeof(*so), GFP_KERNEL);
	if (!so)
		return -ENOMEM;
	so->spm = spm;
	so->prog.standby_con = SODI_AP_STANDBY_CON;
	so->prog.src2_mask = SODI_SRC2_MASK;
	so->prog.wake_src = SODI_WAKE_SRC;
	so->prog.num_wfi = SODI_NUM_CPUS;

	so->cirq_clk = devm_clk_get_optional(dev, "cirq");
	if (IS_ERR(so->cirq_clk))
		return dev_err_probe(dev, PTR_ERR(so->cirq_clk),
				     "failed to get the SYS_CIRQ clock\n");
	if (!so->cirq_clk)
		return 0;
	so->cirq = devm_ioremap(dev, MT6797_CIRQ_BASE, MT6797_CIRQ_SIZE);
	if (!so->cirq)
		return -ENOMEM;

	so->debugfs = debugfs_create_file("mt6797-spm-sodi", 0400, NULL, so,
					  &sodi_fops);
	sodi = so;

	return devm_add_action_or_reset(dev, sodi_remove, so);
}

MODULE_FIRMWARE(MT6797_SPM_FW_SODI);
