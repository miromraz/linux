// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016 MediaTek Inc.
 * Author: Kevin Chen <kevin-cw.chen@mediatek.com>
 */

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "clk-mtk.h"
#include "clk-pll.h"

#include <dt-bindings/clock/mt6797-clk.h>

#define MT6797_PLL_FMAX		(3000UL * MHZ)

#define CON0_MT6797_RST_BAR	BIT(24)

#define PLL_B(_id, _name, _reg, _pwr_reg, _en_mask, _flags, _pcwbits,	\
			_pd_reg, _pd_shift, _tuner_reg, _pcw_reg,	\
			_pcw_shift, _div_table) {			\
	.id = _id,						\
	.name = _name,						\
	.reg = _reg,						\
	.pwr_reg = _pwr_reg,					\
	.en_mask = _en_mask,					\
	.flags = _flags,					\
	.rst_bar_mask = CON0_MT6797_RST_BAR,			\
	.fmax = MT6797_PLL_FMAX,				\
	.pcwbits = _pcwbits,					\
	.pd_reg = _pd_reg,					\
	.pd_shift = _pd_shift,					\
	.tuner_reg = _tuner_reg,				\
	.pcw_reg = _pcw_reg,					\
	.pcw_shift = _pcw_shift,				\
	.div_table = _div_table,				\
}

#define PLL(_id, _name, _reg, _pwr_reg, _en_mask, _flags, _pcwbits,	\
			_pd_reg, _pd_shift, _tuner_reg, _pcw_reg,	\
			_pcw_shift)					\
		PLL_B(_id, _name, _reg, _pwr_reg, _en_mask, _flags, _pcwbits, \
			_pd_reg, _pd_shift, _tuner_reg, _pcw_reg, _pcw_shift, \
			NULL)

static const struct mtk_pll_data plls[] = {
	PLL(CLK_APMIXED_MAINPLL, "mainpll", 0x0220, 0x022C, 0xF0000100, PLL_AO,
	    21, 0x220, 4, 0x0, 0x224, 0),
	PLL(CLK_APMIXED_UNIVPLL, "univpll", 0x0230, 0x023C, 0xFE000010, 0, 7,
	    0x230, 4, 0x0, 0x234, 14),
	PLL(CLK_APMIXED_MFGPLL, "mfgpll", 0x0240, 0x024C, 0x00000100, 0, 21,
	    0x244, 24, 0x0, 0x244, 0),
	PLL(CLK_APMIXED_MSDCPLL, "msdcpll", 0x0250, 0x025C, 0x00000120, 0, 21,
	    0x250, 4, 0x0, 0x254, 0),
	PLL(CLK_APMIXED_IMGPLL, "imgpll", 0x0260, 0x026C, 0x00000120, 0, 21,
	    0x260, 4, 0x0, 0x264, 0),
	PLL(CLK_APMIXED_TVDPLL, "tvdpll", 0x0270, 0x027C, 0xC0000120, 0, 21,
	    0x270, 4, 0x0, 0x274, 0),
	PLL(CLK_APMIXED_CODECPLL, "codecpll", 0x0290, 0x029C, 0x00000120, 0, 21,
	    0x290, 4, 0x0, 0x294, 0),
	PLL(CLK_APMIXED_VDECPLL, "vdecpll", 0x02E4, 0x02F0, 0x00000120, 0, 21,
	    0x2E4, 4, 0x0, 0x2E8, 0),
	PLL(CLK_APMIXED_APLL1, "apll1", 0x02A0, 0x02B0, 0x00000130, 0, 31,
	    0x2A0, 4, 0x2A8, 0x2A4, 0),
	PLL(CLK_APMIXED_APLL2, "apll2", 0x02B4, 0x02C4, 0x00000130, 0, 31,
	    0x2B4, 4, 0x2BC, 0x2B8, 0),
};

/*
 * SSUSB 26 MHz USB reference clock, enabled through APMIXEDSYS. LK's USB
 * save-current path leaves this gated after boot, so the SSUSB PLL never locks
 * and every T-PHY register access is dropped until it is re-enabled. Mirror the
 * vendor enable_ssusb_xtal_clock() (3.18 mu3phy/mt6797/mtk-phy-asic.c): first
 * AP_PLL_CON0 enables the LTE clock-square source (RG_LTECLKSQ_EN, then after it
 * settles RG_LTECLKSQ_LPF_EN), then AP_PLL_CON2 forwards it to USB
 * (DA_REF2USB_TX_EN, settle, DA_REF2USB_TX_LPF_EN | _OUT_EN). Both stages wait
 * 100 us, matching LK.
 */
#define AP_PLL_CON0			0x0
#define CON0_RG_LTECLKSQ_EN		BIT(0)
#define CON0_RG_LTECLKSQ_LPF_EN		BIT(1)
#define CON0_LTECLKSQ_MASK		(CON0_RG_LTECLKSQ_EN | CON0_RG_LTECLKSQ_LPF_EN)

#define AP_PLL_CON2			0x8
#define CON2_DA_REF2USB_TX_EN		BIT(0)
#define CON2_DA_REF2USB_TX_LPF_EN	BIT(1)
#define CON2_DA_REF2USB_TX_OUT_EN	BIT(2)
#define CON2_REF2USB_MASK		(CON2_DA_REF2USB_TX_EN | \
					 CON2_DA_REF2USB_TX_LPF_EN | \
					 CON2_DA_REF2USB_TX_OUT_EN)

struct mt6797_ssusb_ref {
	struct clk_hw hw;
	void __iomem *base;
};

#define to_mt6797_ssusb_ref(_hw) \
	container_of(_hw, struct mt6797_ssusb_ref, hw)

static int mt6797_ssusb_ref_is_prepared(struct clk_hw *hw)
{
	struct mt6797_ssusb_ref *ref = to_mt6797_ssusb_ref(hw);

	return (readl(ref->base + AP_PLL_CON0) & CON0_LTECLKSQ_MASK) == CON0_LTECLKSQ_MASK &&
	       (readl(ref->base + AP_PLL_CON2) & CON2_REF2USB_MASK) == CON2_REF2USB_MASK;
}

static int mt6797_ssusb_ref_prepare(struct clk_hw *hw)
{
	struct mt6797_ssusb_ref *ref = to_mt6797_ssusb_ref(hw);
	u32 val;

	val = readl(ref->base + AP_PLL_CON0) | CON0_RG_LTECLKSQ_EN;
	writel(val, ref->base + AP_PLL_CON0);
	usleep_range(100, 200);
	writel(val | CON0_RG_LTECLKSQ_LPF_EN, ref->base + AP_PLL_CON0);

	val = readl(ref->base + AP_PLL_CON2) | CON2_DA_REF2USB_TX_EN;
	writel(val, ref->base + AP_PLL_CON2);
	usleep_range(100, 200);
	writel(val | CON2_DA_REF2USB_TX_LPF_EN | CON2_DA_REF2USB_TX_OUT_EN,
	       ref->base + AP_PLL_CON2);

	return 0;
}

/*
 * No .unprepare: AP_PLL_CON0 RG_LTECLKSQ_* is the shared LTE 26 MHz
 * clock-square, not a USB-only gate, and the vendor never turns it (or the
 * CON2 forwarding) off. The clock is also flagged CLK_IGNORE_UNUSED so
 * clk_disable_unused() leaves it alone before the T-PHY binds.
 */
static const struct clk_ops mt6797_ssusb_ref_ops = {
	.is_prepared	= mt6797_ssusb_ref_is_prepared,
	.prepare	= mt6797_ssusb_ref_prepare,
};

static int clk_mt6797_apmixed_probe(struct platform_device *pdev)
{
	struct clk_init_data init = {
		.name = "ssusb_ref",
		.ops = &mt6797_ssusb_ref_ops,
		.flags = CLK_IGNORE_UNUSED,
		.parent_names = (const char *[]){ "clk26m" },
		.num_parents = 1,
	};
	struct clk_hw_onecell_data *clk_data;
	struct mt6797_ssusb_ref *ssusb_ref;
	struct device *dev = &pdev->dev;
	int ret;

	ssusb_ref = devm_kzalloc(dev, sizeof(*ssusb_ref), GFP_KERNEL);
	if (!ssusb_ref)
		return -ENOMEM;

	/* The PLLs map the same registers. */
	ssusb_ref->base = devm_of_iomap(dev, dev->of_node, 0, NULL);
	if (IS_ERR(ssusb_ref->base))
		return PTR_ERR(ssusb_ref->base);

	/* The IDs start at 1. */
	clk_data = mtk_alloc_clk_data(ARRAY_SIZE(plls) + 2);
	if (!clk_data)
		return -ENOMEM;

	ret = mtk_clk_register_plls(dev, plls, ARRAY_SIZE(plls), clk_data);
	if (ret)
		goto free_clk_data;

	ssusb_ref->hw.init = &init;
	ret = clk_hw_register(dev, &ssusb_ref->hw);
	if (ret)
		goto unregister_plls;
	clk_data->hws[CLK_APMIXED_SSUSB_REF] = &ssusb_ref->hw;

	ret = of_clk_add_hw_provider(dev->of_node, of_clk_hw_onecell_get, clk_data);
	if (ret)
		goto unregister_ssusb_ref;

	platform_set_drvdata(pdev, clk_data);

	return 0;

unregister_ssusb_ref:
	clk_hw_unregister(&ssusb_ref->hw);
unregister_plls:
	mtk_clk_unregister_plls(plls, ARRAY_SIZE(plls), clk_data);
free_clk_data:
	mtk_free_clk_data(clk_data);
	return ret;
}

static void clk_mt6797_apmixed_remove(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(pdev->dev.of_node);
	clk_hw_unregister(clk_data->hws[CLK_APMIXED_SSUSB_REF]);
	mtk_clk_unregister_plls(plls, ARRAY_SIZE(plls), clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id of_match_clk_mt6797_apmixed[] = {
	{ .compatible = "mediatek,mt6797-apmixedsys" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6797_apmixed);

static struct platform_driver clk_mt6797_apmixed_drv = {
	.probe = clk_mt6797_apmixed_probe,
	.remove = clk_mt6797_apmixed_remove,
	.driver = {
		.name = "clk-mt6797-apmixed",
		.of_match_table = of_match_clk_mt6797_apmixed,
	},
};
module_platform_driver(clk_mt6797_apmixed_drv);

MODULE_DESCRIPTION("MediaTek MT6797 apmixed clocks driver");
MODULE_LICENSE("GPL");
