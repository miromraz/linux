// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 bus access tracker ("systracker")
 *
 * This block watches the accesses of the CPUs to the peripheral bus. If one of
 * them gets no answer in time, for example because the target has no clock or
 * no power, the tracker ends it with a bus error. Without it, the CPU waits
 * forever and the watchdog resets the machine with no hint of the cause.
 *
 * It also keeps a list of the accesses in flight. The list outlives a watchdog
 * reset, so the next boot can still show it.
 *
 * This is a debug aid. It does not touch the hardware unless the parameter
 * "enable" is set. The registers and the settings are those of the vendor kernel
 * (drivers/misc/mediatek/systracker, version 2).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/io.h>
#include <linux/kdebug.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/panic_notifier.h>
#include <linux/platform_device.h>
#include <linux/pm.h>

#define TRK_CON			0x000
#define TRK_CON_DBG_EN		BIT(0)
#define TRK_CON_TIMEOUT_EN	BIT(1)
#define TRK_CON_SLV_ERR_EN	BIT(2)
#define TRK_CON_IRQ_AR_EN	BIT(4)
#define TRK_CON_IRQ_AW_EN	BIT(5)
#define TRK_CON_IRQ_CLR		BIT(7)
#define TRK_CON_HALT_ON_EN	BIT(13)
#define TRK_CON_BUS_OT_EN	BIT(14)
#define TRK_CON_SW_RST		BIT(16)
#define TRK_CON_TIMEOUT_CLR	BIT(23)
#define TRK_TIMER_CON0		0x004
#define TRK_TIMER_CON1		0x008
#define TRK_AR			0x100
#define TRK_AW			0x200
#define TRK_ADDR(n)		((n) * 8)
#define TRK_INFO(n)		((n) * 8 + 4)
#define TRK_INFO_LEN		GENMASK(3, 0)
#define TRK_INFO_SIZE		GENMASK(6, 4)
#define TRK_INFO_ID		GENMASK(18, 7)
#define TRK_INFO_VALID		BIT(19)
#define TRK_TID(n)		(0x80 + (n) * 4)
#define TRK_ENTRIES		8

/*
 * The interrupt is not used. The vendor kernel enables it in the tracker all the
 * same, because only then the tracker keeps the state at the timeout.
 */
#define TRK_CON_START		(TRK_CON_DBG_EN | TRK_CON_TIMEOUT_EN |	\
				 TRK_CON_SLV_ERR_EN | TRK_CON_IRQ_AR_EN | \
				 TRK_CON_IRQ_AW_EN | TRK_CON_HALT_ON_EN | \
				 TRK_CON_BUS_OT_EN)

/* The timers count in units of 16 cycles of the 266 MHz bus clock. */
#define TRK_MS(ms)		((ms) * (266 * 1000 / 16))
#define TRK_STAGE1_MS		100
#define TRK_STAGE2_MS		2000

static bool enable;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "End CPU accesses to the bus that hang with an error (default: N)");

struct mt6797_systracker {
	struct device *dev;
	void __iomem *base;
	struct notifier_block die_nb;
	struct notifier_block panic_nb;
};

static void mt6797_systracker_dump(struct mt6797_systracker *trk, const char *when)
{
	unsigned int dir, i;

	for (dir = TRK_AR; dir <= TRK_AW; dir += TRK_AW - TRK_AR) {
		void __iomem *base = trk->base + dir;

		for (i = 0; i < TRK_ENTRIES; i++) {
			u32 info = readl(base + TRK_INFO(i));

			if (!(info & TRK_INFO_VALID))
				continue;

			dev_err(trk->dev,
				"%s: %s 0x%08x, %lu x %lu bytes, id 0x%lx, tid 0x%x\n",
				when, dir == TRK_AR ? "read" : "write",
				readl(base + TRK_ADDR(i)),
				FIELD_GET(TRK_INFO_LEN, info) + 1,
				BIT(FIELD_GET(TRK_INFO_SIZE, info)),
				FIELD_GET(TRK_INFO_ID, info),
				readl(base + TRK_TID(i)));
		}
	}
}

static void mt6797_systracker_reset(struct mt6797_systracker *trk)
{
	void __iomem *con = trk->base + TRK_CON;

	writel(readl(con) | TRK_CON_SW_RST, con);
	writel(readl(con) | TRK_CON_IRQ_CLR, con);
	writel(readl(con) | TRK_CON_TIMEOUT_CLR, con);
}

static void mt6797_systracker_start(struct mt6797_systracker *trk)
{
	mt6797_systracker_reset(trk);

	writel(TRK_MS(TRK_STAGE1_MS), trk->base + TRK_TIMER_CON0);
	writel(TRK_MS(TRK_STAGE2_MS), trk->base + TRK_TIMER_CON1);
	writel(TRK_CON_START, trk->base + TRK_CON);
}

/* A read that timed out is a synchronous external abort: an oops */
static int mt6797_systracker_die(struct notifier_block *nb, unsigned long event, void *data)
{
	mt6797_systracker_dump(container_of(nb, struct mt6797_systracker, die_nb), "oops");

	return NOTIFY_DONE;
}

/* A write that timed out is an SError: a panic */
static int mt6797_systracker_panic(struct notifier_block *nb, unsigned long event, void *data)
{
	mt6797_systracker_dump(container_of(nb, struct mt6797_systracker, panic_nb), "panic");

	return NOTIFY_DONE;
}

static int mt6797_systracker_probe(struct platform_device *pdev)
{
	struct mt6797_systracker *trk;

	if (!enable)
		return -ENODEV;

	trk = devm_kzalloc_obj(&pdev->dev, *trk);
	if (!trk)
		return -ENOMEM;

	trk->dev = &pdev->dev;
	trk->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(trk->base))
		return PTR_ERR(trk->base);

	platform_set_drvdata(pdev, trk);

	mt6797_systracker_dump(trk, "before the reset");
	mt6797_systracker_start(trk);

	trk->die_nb.notifier_call = mt6797_systracker_die;
	register_die_notifier(&trk->die_nb);
	trk->panic_nb.notifier_call = mt6797_systracker_panic;
	atomic_notifier_chain_register(&panic_notifier_list, &trk->panic_nb);

	return 0;
}

static void mt6797_systracker_remove(struct platform_device *pdev)
{
	struct mt6797_systracker *trk = platform_get_drvdata(pdev);

	atomic_notifier_chain_unregister(&panic_notifier_list, &trk->panic_nb);
	unregister_die_notifier(&trk->die_nb);
	mt6797_systracker_reset(trk);
	writel(0, trk->base + TRK_CON);
}

static int mt6797_systracker_resume(struct device *dev)
{
	mt6797_systracker_start(dev_get_drvdata(dev));

	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(mt6797_systracker_pm_ops, NULL, mt6797_systracker_resume);

static const struct of_device_id mt6797_systracker_of_match[] = {
	{ .compatible = "mediatek,mt6797-systracker" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6797_systracker_of_match);

static struct platform_driver mt6797_systracker_driver = {
	.probe = mt6797_systracker_probe,
	.remove = mt6797_systracker_remove,
	.driver = {
		.name = "mt6797-systracker",
		.of_match_table = mt6797_systracker_of_match,
		.pm = pm_sleep_ptr(&mt6797_systracker_pm_ops),
	},
};
module_platform_driver(mt6797_systracker_driver);

MODULE_DESCRIPTION("MediaTek MT6797 bus access tracker");
MODULE_LICENSE("GPL");
