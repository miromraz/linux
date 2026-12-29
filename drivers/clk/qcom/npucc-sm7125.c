// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2019-2020, The Linux Foundation. All rights reserved.
 * Derived from the SM7125 npucc-atoll driver.
 */

#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/qcom,sm7125-npucc.h>

#include "clk-alpha-pll.h"
#include "clk-branch.h"
#include "clk-rcg.h"
#include "clk-regmap.h"
#include "common.h"
#include "gdsc.h"
#include "reset.h"

#define CRC_SID_FSM_CTRL	0x11a0
#define CRC_MND_CFG		0x11a4

enum {
	P_BI_TCXO,
	P_GCC_NPU_GPLL0_CLK,
	P_GCC_NPU_GPLL0_DIV_CLK,
	P_NPU_CC_PLL0_OUT_EVEN,
	P_NPU_CC_PLL1_OUT_EVEN,
	P_NPU_Q6SS_PLL_OUT_MAIN,
};

static const struct pll_vco fabia_vco[] = {
	{ 249600000, 2000000000, 0 },
	{ 125000000, 1000000000, 1 },
};

/* The Fabia operations with a prepare that survives a lost configuration. */
static struct clk_ops npu_pll_ops;

static int npu_pll_prepare(struct clk_hw *hw)
{
	struct clk_alpha_pll *pll = container_of(to_clk_regmap(hw), struct clk_alpha_pll, clkr);
	struct regmap *regmap = pll->clkr.regmap;
	unsigned long rate;
	u32 l, config;
	int ret;

	ret = regmap_read(regmap, pll->offset + pll->regs[PLL_OFF_L_VAL], &l);
	if (!ret)
		ret = regmap_read(regmap, pll->offset + pll->regs[PLL_OFF_CONFIG_CTL], &config);
	if (ret)
		return ret;

	if (!l || config != pll->config->config_ctl_val) {
		pr_info("%s: configuration lost, L %#x config %#x, writing it again\n",
			clk_hw_get_name(hw), l, config);
		clk_fabia_pll_configure(pll, regmap, pll->config);
		rate = clk_hw_get_rate(clk_hw_get_parent(hw));
		if (npu_pll_ops.recalc_rate(hw, rate) != clk_hw_get_rate(hw))
			ret = npu_pll_ops.set_rate(hw, clk_hw_get_rate(hw), rate);
		if (ret)
			return ret;
	}

	return clk_alpha_pll_fabia_ops.prepare(hw);
}

/* The shared RCG operations with a disable that survives a lost configuration. */
static struct clk_ops npu_rcg_ops;

static void npu_rcg_disable(struct clk_hw *hw)
{
	struct clk_rcg2 *rcg = to_clk_rcg2(hw);
	u32 parked = rcg->parked_cfg;

	/* This reads CFG to restore it later. No rate has 0, that is a lost one. */
	clk_rcg2_shared_ops.disable(hw);
	if (!rcg->parked_cfg && parked) {
		pr_info("%s: configuration lost, keeping %#x\n", clk_hw_get_name(hw), parked);
		rcg->parked_cfg = parked;
	}
}

static const struct clk_div_table even_div_table[] = {
	{ 0, 1 },
	{ }
};

static const struct alpha_pll_config npu_cc_pll0_config = {
	.l = 0x1c,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002067,
	.user_ctl_val = 0x00000001,
	.user_ctl_hi_val = 0x00004805,
	.test_ctl_hi_val = 0x40000000,
};

static struct clk_alpha_pll npu_cc_pll0 = {
	.offset = 0,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_FABIA],
	.config = &npu_cc_pll0_config,
	.vco_table = fabia_vco,
	.num_vco = ARRAY_SIZE(fabia_vco),
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_cc_pll0",
		.parent_data = &(const struct clk_parent_data){ .fw_name = "xo" },
		.num_parents = 1,
		.ops = &npu_pll_ops,
	},
};

static struct clk_alpha_pll_postdiv npu_cc_pll0_out_even = {
	.offset = 0,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_FABIA],
	.post_div_shift = 8,
	.post_div_table = even_div_table,
	.num_post_div = ARRAY_SIZE(even_div_table),
	.width = 4,
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_cc_pll0_out_even",
		.parent_hws = (const struct clk_hw *[]){ &npu_cc_pll0.clkr.hw },
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
		.ops = &clk_alpha_pll_postdiv_fabia_ops,
	},
};

static const struct alpha_pll_config npu_cc_pll1_config = {
	.l = 0xf,
	.alpha = 0xa000,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002067,
	.user_ctl_val = 0x00000001,
	.user_ctl_hi_val = 0x00004805,
	.test_ctl_hi_val = 0x40000000,
};

static struct clk_alpha_pll npu_cc_pll1 = {
	.offset = 0x400,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_FABIA],
	.config = &npu_cc_pll1_config,
	.vco_table = fabia_vco,
	.num_vco = ARRAY_SIZE(fabia_vco),
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_cc_pll1",
		.parent_data = &(const struct clk_parent_data){ .fw_name = "xo" },
		.num_parents = 1,
		.ops = &npu_pll_ops,
	},
};

static struct clk_alpha_pll_postdiv npu_cc_pll1_out_even = {
	.offset = 0x400,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_FABIA],
	.post_div_shift = 8,
	.post_div_table = even_div_table,
	.num_post_div = ARRAY_SIZE(even_div_table),
	.width = 4,
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_cc_pll1_out_even",
		.parent_hws = (const struct clk_hw *[]){ &npu_cc_pll1.clkr.hw },
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
		.ops = &clk_alpha_pll_postdiv_fabia_ops,
	},
};

static const struct alpha_pll_config npu_q6ss_pll_config = {
	.l = 0xd,
	.alpha = 0x555,
	.config_ctl_val = 0x20485699,
	.config_ctl_hi_val = 0x00002067,
	.user_ctl_val = 0x00000001,
	.user_ctl_hi_val = 0x00004805,
	.test_ctl_hi_val = 0x40000000,
};

static struct clk_alpha_pll npu_q6ss_pll = {
	.offset = 0x10000,
	.regs = clk_alpha_pll_regs[CLK_ALPHA_PLL_TYPE_FABIA],
	.config = &npu_q6ss_pll_config,
	.vco_table = fabia_vco,
	.num_vco = ARRAY_SIZE(fabia_vco),
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_q6ss_pll",
		.parent_data = &(const struct clk_parent_data){ .fw_name = "xo" },
		.num_parents = 1,
		.ops = &npu_pll_ops,
	},
};

static const struct parent_map npu_cc_parent_map[] = {
	{ P_BI_TCXO, 0 },
	{ P_NPU_CC_PLL1_OUT_EVEN, 1 },
	{ P_NPU_CC_PLL0_OUT_EVEN, 2 },
	{ P_GCC_NPU_GPLL0_CLK, 4 },
	{ P_GCC_NPU_GPLL0_DIV_CLK, 5 },
};

static const struct clk_parent_data npu_cc_parent_data[] = {
	{ .fw_name = "xo" },
	{ .hw = &npu_cc_pll1_out_even.clkr.hw },
	{ .hw = &npu_cc_pll0_out_even.clkr.hw },
	{ .fw_name = "gpll0" },
	{ .fw_name = "gpll0-div" },
};

static const struct parent_map npu_dsp_parent_map[] = {
	{ P_BI_TCXO, 0 },
	{ P_NPU_Q6SS_PLL_OUT_MAIN, 2 },
};

static const struct clk_parent_data npu_dsp_parent_data[] = {
	{ .fw_name = "xo" },
	{ .hw = &npu_q6ss_pll.clkr.hw },
};

static const struct freq_tbl ftbl_npu_cc_cal_hm0_clk_src[] = {
	F(19200000, P_BI_TCXO, 1, 0, 0),
	F(100000000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(192000000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(200000000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(268800000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(403200000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(515000000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(650000000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	F(748800000, P_NPU_CC_PLL0_OUT_EVEN, 2, 0, 0),
	{ }
};

static struct clk_rcg2 npu_cc_cal_hm0_clk_src = {
	.cmd_rcgr = 0x1100,
	.hid_width = 5,
	.parent_map = npu_cc_parent_map,
	.freq_tbl = ftbl_npu_cc_cal_hm0_clk_src,
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_cc_cal_hm0_clk_src",
		.parent_data = npu_cc_parent_data,
		.num_parents = ARRAY_SIZE(npu_cc_parent_data),
		.flags = CLK_SET_RATE_PARENT,
		.ops = &npu_rcg_ops,
	},
};

static const struct freq_tbl ftbl_npu_cc_core_clk_src[] = {
	F(60000000, P_GCC_NPU_GPLL0_DIV_CLK, 5, 0, 0),
	F(100000000, P_GCC_NPU_GPLL0_DIV_CLK, 3, 0, 0),
	F(200000000, P_GCC_NPU_GPLL0_CLK, 3, 0, 0),
	F(333333333, P_NPU_CC_PLL1_OUT_EVEN, 4.5, 0, 0),
	F(428571429, P_NPU_CC_PLL1_OUT_EVEN, 3.5, 0, 0),
	F(500000000, P_NPU_CC_PLL1_OUT_EVEN, 3, 0, 0),
	{ }
};

static struct clk_rcg2 npu_cc_core_clk_src = {
	.cmd_rcgr = 0x1010,
	.hid_width = 5,
	.parent_map = npu_cc_parent_map,
	.freq_tbl = ftbl_npu_cc_core_clk_src,
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_cc_core_clk_src",
		.parent_data = npu_cc_parent_data,
		.num_parents = ARRAY_SIZE(npu_cc_parent_data),
		.flags = CLK_SET_RATE_PARENT,
		.ops = &npu_rcg_ops,
	},
};

static const struct freq_tbl ftbl_npu_dsp_core_clk_src[] = {
	F(250000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	F(300000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	F(400000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	F(500000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	F(600000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	F(660000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	F(800000000, P_NPU_Q6SS_PLL_OUT_MAIN, 2, 0, 0),
	{ }
};

static struct clk_rcg2 npu_dsp_core_clk_src = {
	.cmd_rcgr = 0x28,
	.hid_width = 5,
	.parent_map = npu_dsp_parent_map,
	.freq_tbl = ftbl_npu_dsp_core_clk_src,
	.clkr.hw.init = &(const struct clk_init_data){
		.name = "npu_dsp_core_clk_src",
		.parent_data = npu_dsp_parent_data,
		.num_parents = ARRAY_SIZE(npu_dsp_parent_data),
		.flags = CLK_SET_RATE_PARENT,
		.ops = &npu_rcg_ops,
	},
};

/*
 * Use the RCG divide-by-two path instead of the fuse-dependent CRC
 * divider. The MND and SID registers require a running CAL clock.
 * Allow at least 16 cycles even at the 19.2 MHz reference rate.
 */
static int npu_cc_cal_enable(struct clk_hw *hw)
{
	struct regmap *map = to_clk_regmap(hw)->regmap;
	int ret;

	ret = clk_branch2_ops.enable(hw);
	if (ret)
		return ret;

	ret = regmap_write(map, CRC_MND_CFG, 0);
	if (!ret)
		ret = regmap_write(map, CRC_SID_FSM_CTRL, 0);
	if (ret)
		clk_branch2_ops.disable(hw);
	else
		udelay(1);

	return ret;
}

static void npu_cc_cal_disable(struct clk_hw *hw)
{
	clk_branch2_ops.disable(hw);
}

static const struct clk_ops npu_cc_cal_ops = {
	.enable = npu_cc_cal_enable,
	.disable = npu_cc_cal_disable,
	.is_enabled = clk_is_enabled_regmap,
};

static struct clk_branch npu_cc_atb_clk = {
	.halt_reg = 0x10d0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10d0,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_atb_clk",
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_bto_core_clk = {
	.halt_reg = 0x10dc,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10dc,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_bto_core_clk",
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_bwmon_clk = {
	.halt_reg = 0x10d8,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10d8,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_bwmon_clk",
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_cal_hm0_cdc_clk = {
	.halt_reg = 0x1098,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x1098,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_cal_hm0_cdc_clk",
			.parent_hws = (const struct clk_hw *[]){
				&npu_cc_cal_hm0_clk_src.clkr.hw,
			},
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_cal_hm0_clk = {
	.halt_reg = 0x1110,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x1110,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_cal_hm0_clk",
			.parent_hws = (const struct clk_hw *[]){
				&npu_cc_cal_hm0_clk_src.clkr.hw,
			},
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
			.ops = &npu_cc_cal_ops,
		},
	},
};

static struct clk_branch npu_cc_cal_hm0_perf_cnt_clk = {
	.halt_reg = 0x10a0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10a0,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_cal_hm0_perf_cnt_clk",
			.parent_hws = (const struct clk_hw *[]){
				&npu_cc_cal_hm0_clk_src.clkr.hw,
			},
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_core_clk = {
	.halt_reg = 0x1030,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x1030,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_core_clk",
			.parent_hws = (const struct clk_hw *[]){
				&npu_cc_core_clk_src.clkr.hw,
			},
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_dsp_ahbm_clk = {
	.halt_reg = 0x1214,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x1214,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_dsp_ahbm_clk",
			.parent_hws = (const struct clk_hw *[]){
				&npu_cc_core_clk_src.clkr.hw,
			},
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_dsp_ahbs_clk = {
	.halt_reg = 0x1210,
	.halt_check = BRANCH_HALT_VOTED,
	.clkr = {
		.enable_reg = 0x1210,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_dsp_ahbs_clk",
			.parent_hws = (const struct clk_hw *[]){
				&npu_cc_core_clk_src.clkr.hw,
			},
			.num_parents = 1,
			.flags = CLK_SET_RATE_PARENT,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_dsp_axi_clk = {
	.halt_reg = 0x121c,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x121c,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_dsp_axi_clk",
			.parent_data = &(const struct clk_parent_data){
				.fw_name = "axi",
			},
			.num_parents = 1,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_noc_ahb_clk = {
	.halt_reg = 0x10c0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10c0,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_noc_ahb_clk",
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_noc_axi_clk = {
	.halt_reg = 0x10b8,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10b8,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_noc_axi_clk",
			.parent_data = &(const struct clk_parent_data){
				.fw_name = "axi",
			},
			.num_parents = 1,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_noc_dma_clk = {
	.halt_reg = 0x10b0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10b0,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_noc_dma_clk",
			.parent_data = &(const struct clk_parent_data){
				.fw_name = "dma",
			},
			.num_parents = 1,
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_rsc_xo_clk = {
	.halt_reg = 0x10e0,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x10e0,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_rsc_xo_clk",
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_s2p_clk = {
	.halt_reg = 0x10cc,
	.halt_check = BRANCH_HALT_DELAY,
	.clkr = {
		.enable_reg = 0x10cc,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_s2p_clk",
			.ops = &clk_branch2_ops,
		},
	},
};

static struct clk_branch npu_cc_xo_clk = {
	.halt_reg = 0x1410,
	.halt_check = BRANCH_HALT,
	.clkr = {
		.enable_reg = 0x1410,
		.enable_mask = BIT(0),
		.hw.init = &(const struct clk_init_data){
			.name = "npu_cc_xo_clk",
			.ops = &clk_branch2_aon_ops,
		},
	},
};

static struct clk_regmap *npu_cc_sm7125_clocks[] = {
	[NPU_CC_ATB_CLK] = &npu_cc_atb_clk.clkr,
	[NPU_CC_BTO_CORE_CLK] = &npu_cc_bto_core_clk.clkr,
	[NPU_CC_BWMON_CLK] = &npu_cc_bwmon_clk.clkr,
	[NPU_CC_CAL_HM0_CDC_CLK] = &npu_cc_cal_hm0_cdc_clk.clkr,
	[NPU_CC_CAL_HM0_CLK] = &npu_cc_cal_hm0_clk.clkr,
	[NPU_CC_CAL_HM0_CLK_SRC] = &npu_cc_cal_hm0_clk_src.clkr,
	[NPU_CC_CAL_HM0_PERF_CNT_CLK] = &npu_cc_cal_hm0_perf_cnt_clk.clkr,
	[NPU_CC_CORE_CLK] = &npu_cc_core_clk.clkr,
	[NPU_CC_CORE_CLK_SRC] = &npu_cc_core_clk_src.clkr,
	[NPU_CC_DSP_AHBM_CLK] = &npu_cc_dsp_ahbm_clk.clkr,
	[NPU_CC_DSP_AHBS_CLK] = &npu_cc_dsp_ahbs_clk.clkr,
	[NPU_CC_DSP_AXI_CLK] = &npu_cc_dsp_axi_clk.clkr,
	[NPU_CC_NOC_AHB_CLK] = &npu_cc_noc_ahb_clk.clkr,
	[NPU_CC_NOC_AXI_CLK] = &npu_cc_noc_axi_clk.clkr,
	[NPU_CC_NOC_DMA_CLK] = &npu_cc_noc_dma_clk.clkr,
	[NPU_CC_PLL0] = &npu_cc_pll0.clkr,
	[NPU_CC_PLL0_OUT_EVEN] = &npu_cc_pll0_out_even.clkr,
	[NPU_CC_PLL1] = &npu_cc_pll1.clkr,
	[NPU_CC_PLL1_OUT_EVEN] = &npu_cc_pll1_out_even.clkr,
	[NPU_CC_RSC_XO_CLK] = &npu_cc_rsc_xo_clk.clkr,
	[NPU_CC_S2P_CLK] = &npu_cc_s2p_clk.clkr,
	[NPU_CC_XO_CLK] = &npu_cc_xo_clk.clkr,
};

static struct clk_regmap *npu_dsp_clocks[] = {
	[NPU_DSP_CORE_CLK_SRC] = &npu_dsp_core_clk_src.clkr,
	[NPU_Q6SS_PLL] = &npu_q6ss_pll.clkr,
};

static const struct qcom_reset_map npu_cc_sm7125_resets[] = {
	[NPU_CC_CORE_BCR] = { 0x1000 },
	[NPU_CC_CAL_HM0_BCR] = { 0x10f0 },
	[NPU_CC_DSP_BCR] = { 0x1200 },
};

static struct gdsc npu_core_gdsc = {
	.gdscr = 0x1004,
	.pd = { .name = "npu_core_gdsc" },
	.pwrsts = PWRSTS_OFF_ON,
};

static struct gdsc *npu_cc_gdscs[] = {
	[NPU_CC_CORE_GDSC] = &npu_core_gdsc,
};

static const struct regmap_config npu_cc_sm7125_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = 0xa060,
	.fast_io = true,
};

static struct clk_alpha_pll *npu_cc_sm7125_plls[] = {
	&npu_cc_pll0, &npu_cc_pll1,
};

static const u32 npu_cc_sm7125_critical_cbcrs[] = {
	0x1410, /* NPU_CC_XO_CLK */
};

static const struct qcom_cc_driver_data npu_cc_sm7125_data = {
	.clk_cbcrs = npu_cc_sm7125_critical_cbcrs,
	.num_clk_cbcrs = ARRAY_SIZE(npu_cc_sm7125_critical_cbcrs),
	.alpha_plls = npu_cc_sm7125_plls,
	.num_alpha_plls = ARRAY_SIZE(npu_cc_sm7125_plls),
};

static const struct qcom_cc_desc npu_cc_sm7125_desc = {
	.driver_data = &npu_cc_sm7125_data,
	.config = &npu_cc_sm7125_config,
	.clks = npu_cc_sm7125_clocks,
	.num_clks = ARRAY_SIZE(npu_cc_sm7125_clocks),
	.resets = npu_cc_sm7125_resets,
	.num_resets = ARRAY_SIZE(npu_cc_sm7125_resets),
	.gdscs = npu_cc_gdscs,
	.num_gdscs = ARRAY_SIZE(npu_cc_gdscs),
};

static const struct regmap_config npu_dsp_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = 0x10050,
	.fast_io = true,
};

static struct clk_alpha_pll *npu_dsp_plls[] = {
	&npu_q6ss_pll,
};

static const struct qcom_cc_driver_data npu_dsp_data = {
	.alpha_plls = npu_dsp_plls,
	.num_alpha_plls = ARRAY_SIZE(npu_dsp_plls),
};

static const struct qcom_cc_desc npu_dsp_desc = {
	.driver_data = &npu_dsp_data,
	.config = &npu_dsp_config,
	.clks = npu_dsp_clocks,
	.num_clks = ARRAY_SIZE(npu_dsp_clocks),
};

static int npu_cc_sm7125_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk *iface;

	/* Register access, including GDSC transitions, needs this vote. */
	iface = devm_clk_get_enabled(dev, "iface");
	if (IS_ERR(iface))
		return dev_err_probe(dev, PTR_ERR(iface), "failed to enable AHB\n");

	return qcom_cc_probe(pdev, device_get_match_data(dev));
}

static const struct of_device_id npu_cc_sm7125_match_table[] = {
	{ .compatible = "qcom,sm7125-npucc", .data = &npu_cc_sm7125_desc },
	{ .compatible = "qcom,sm7125-npu-dspcc", .data = &npu_dsp_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, npu_cc_sm7125_match_table);

static struct platform_driver npu_cc_sm7125_driver = {
	.probe = npu_cc_sm7125_probe,
	.driver = {
		.name = "sm7125-npucc",
		.of_match_table = npu_cc_sm7125_match_table,
	},
};

static int __init npu_cc_sm7125_init(void)
{
	npu_pll_ops = clk_alpha_pll_fabia_ops;
	npu_pll_ops.prepare = npu_pll_prepare;
	npu_rcg_ops = clk_rcg2_shared_ops;
	npu_rcg_ops.disable = npu_rcg_disable;
	return platform_driver_register(&npu_cc_sm7125_driver);
}
module_init(npu_cc_sm7125_init);

static void __exit npu_cc_sm7125_exit(void)
{
	platform_driver_unregister(&npu_cc_sm7125_driver);
}
module_exit(npu_cc_sm7125_exit);

MODULE_DESCRIPTION("Qualcomm SM7125 NPU clock controllers");
MODULE_LICENSE("GPL");
