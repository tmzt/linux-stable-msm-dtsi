// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm MSM7x30 Global Clock Controller (GCC) driver.
 *
 * Minimum-viable subset covering the MDP4 + MDDI command-mode display
 * path: MDP core clock, MDP AHB (peripheral) clock, MDP→AXI bridge,
 * PMDH (MDDI host) core clock, PMDH AHB clock. Rate control and PLLs
 * are intentionally out of scope for v1 — clocks are gates only,
 * trusting whatever rate HBOOT left configured. Follow-on work will
 * expand to full RCG/PLL modeling once a console exists to verify.
 *
 * Register layout follows downstream arch/arm/mach-msm/clock-7x30.c
 * (Code Aurora Forum 2007-2010). MSM7x30 differs from MSM8660 in that
 * the AP must first claim ownership of each clock via SH2_OWN_APPS{1,
 * 2,3}_REG / SH2_OWN_ROW1_REG bits before issuing enable writes; the
 * modem ARM9 otherwise owns the lines and writes are silently dropped.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/qcom,gcc-msm7x30.h>

#include "clk-branch.h"
#include "clk-regmap.h"
#include "common.h"
#include "reset.h"

/* SH2_OWN ownership register offsets (downstream clock-7x30.c). */
#define SH2_OWN_GLBL_REG	0x0404
#define SH2_OWN_APPS1_REG	0x040c
#define SH2_OWN_APPS2_REG	0x0414
#define SH2_OWN_ROW1_REG	0x041c	/* was 0x0420 — wrong, modem-owned all SDC clocks */
#define SH2_OWN_ROW2_REG	0x0424
#define SH2_OWN_APPS3_REG	0x0444

/* Per-clock control register offsets within the GCC block. */
#define MDP_NS_REG		0x014c
#define PMDH_NS_REG		0x008c
#define USBH_NS_REG		0x02c0
#define SDC1_NS_REG		0x00a4
#define SDC2_NS_REG		0x00ac
#define SDC3_NS_REG		0x00b4
#define SDC4_NS_REG		0x00bc
#define GLBL_CLK_ENA_REG	0x03bc	/* note: distinct from GLBL_CLK_ENA_2 */
#define GLBL_CLK_ENA_2_REG	0x03c0

/*
 * Claim AP ownership of the clocks this driver controls before any
 * enable bits get poked. The downstream framework consults these
 * registers at every clk_enable to decide whether to issue the write
 * locally or send a PCOM request to the modem; we just take AP
 * ownership once at probe and keep it.
 */
struct msm7x30_clk_ownership {
	u32 reg;
	u32 mask;
};

static const struct msm7x30_clk_ownership msm7x30_clock_ownership[] = {
	{ SH2_OWN_APPS3_REG, BIT(0) },	/* MDP core */
	{ SH2_OWN_APPS2_REG, BIT(4) },	/* MDP AHB */
	{ SH2_OWN_ROW1_REG,  BIT(19) },	/* PMDH core + AHB share this bit */
	{ SH2_OWN_ROW2_REG,  BIT(11) },	/* USB_HS core, AHB, source */
	/* SDC core + AHB ownership: shared per controller (downstream
	 * arch/arm/mach-msm/clock-7x30.c msm_clk_owner[] for L_7X30_SDC{1..4}
	 * and L_7X30_SDC{1..4}_P). */
	{ SH2_OWN_ROW1_REG,  BIT(23) },	/* SDC1 core + AHB */
	{ SH2_OWN_ROW1_REG,  BIT(25) },	/* SDC2 core + AHB */
	{ SH2_OWN_ROW1_REG,  BIT(27) },	/* SDC3 core + AHB */
	{ SH2_OWN_ROW1_REG,  BIT(29) },	/* SDC4 core + AHB */
};

static int msm7x30_claim_clock_ownership(struct regmap *regmap)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(msm7x30_clock_ownership); i++) {
		ret = regmap_update_bits(regmap,
					 msm7x30_clock_ownership[i].reg,
					 msm7x30_clock_ownership[i].mask,
					 msm7x30_clock_ownership[i].mask);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Branch clocks. Each is a simple on/off gate at a known bit of a
 * known register. clk_branch_simple_ops doesn't try to read a halt
 * register (MSM7x30 doesn't expose one for these lines) — it just
 * toggles the enable bit.
 */

static struct clk_branch mdp_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = MDP_NS_REG,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_clk",
			.ops = &clk_branch_simple_ops,
		},
	},
};

static struct clk_branch mdp_ahb_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_REG,
		.enable_mask = BIT(6),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_ahb_clk",
			.ops = &clk_branch_simple_ops,
		},
	},
};

static struct clk_branch mdp_axi_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_REG,
		.enable_mask = BIT(29),
		.hw.init = &(struct clk_init_data){
			.name = "mdp_axi_clk",
			.ops = &clk_branch_simple_ops,
		},
	},
};

static struct clk_branch pmdh_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = PMDH_NS_REG,
		.enable_mask = BIT(11),
		.hw.init = &(struct clk_init_data){
			.name = "pmdh_clk",
			.ops = &clk_branch_simple_ops,
		},
	},
};

static struct clk_branch pmdh_ahb_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_2_REG,
		.enable_mask = BIT(4),
		.hw.init = &(struct clk_init_data){
			.name = "pmdh_ahb_clk",
			.ops = &clk_branch_simple_ops,
		},
	},
};

/*
 * SDC controller clocks. Two gates per instance:
 *   SDCn_CLK   - the SDC core / mclk, gated at SDCn_NS bit 9
 *   SDCn_H_CLK - the AHB/pclk, gated at GLBL_CLK_ENA_2_REG (downstream
 *                "GLBL_CLK_ENA_SC")
 *
 * Rate/divider control via the MND8 inside SDCn_NS is out of scope here;
 * we model these as plain gates and trust HBOOT-set rates. msm7x30-sdcc
 * reports clk_get_rate(mclk) as the host's mclk_rate.
 */
#define DECL_SDC_CORE(n, ns_reg)					\
static struct clk_branch sdc##n##_clk = {				\
	.halt_check = BRANCH_HALT_SKIP,					\
	.clkr = {							\
		.enable_reg = (ns_reg),					\
		.enable_mask = BIT(9),					\
		.hw.init = &(struct clk_init_data){			\
			.name = "sdc" #n "_clk",			\
			.ops = &clk_branch_simple_ops,			\
		},							\
	},								\
}

#define DECL_SDC_AHB(n, hbit)						\
static struct clk_branch sdc##n##_h_clk = {				\
	.halt_check = BRANCH_HALT_SKIP,					\
	.clkr = {							\
		.enable_reg = GLBL_CLK_ENA_2_REG,			\
		.enable_mask = BIT(hbit),				\
		.hw.init = &(struct clk_init_data){			\
			.name = "sdc" #n "_h_clk",			\
			.ops = &clk_branch_simple_ops,			\
		},							\
	},								\
}

DECL_SDC_CORE(1, SDC1_NS_REG);
DECL_SDC_CORE(2, SDC2_NS_REG);
DECL_SDC_CORE(3, SDC3_NS_REG);
DECL_SDC_CORE(4, SDC4_NS_REG);
DECL_SDC_AHB(1, 7);
DECL_SDC_AHB(2, 8);
DECL_SDC_AHB(3, 27);
DECL_SDC_AHB(4, 28);

/*
 * USB HS controller and PHY clocks.
 *
 * The chipidea-generic ("chipidea,usb2") binding only takes a single
 * unnamed clock. To make sure the controller actually runs we mark
 * usb_hs_core_clk and usb_hs_ahb_clk as CLK_IS_CRITICAL — the GCC
 * provider turns them on at probe and keeps them on, so consumers
 * that only declare one clock still see a working USB block.
 */
static struct clk_branch usb_hs_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = USBH_NS_REG,
		.enable_mask = BIT(9),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_clk",
			.ops = &clk_branch_simple_ops,
		},
	},
};

static struct clk_branch usb_hs_core_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = USBH_NS_REG,
		.enable_mask = BIT(13),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_core_clk",
			.ops = &clk_branch_simple_ops,
			.flags = CLK_IS_CRITICAL,
		},
	},
};

static struct clk_branch usb_hs_ahb_clk = {
	.halt_check = BRANCH_HALT_SKIP,
	.clkr = {
		.enable_reg = GLBL_CLK_ENA_REG,
		.enable_mask = BIT(25),
		.hw.init = &(struct clk_init_data){
			.name = "usb_hs_ahb_clk",
			.ops = &clk_branch_simple_ops,
			.flags = CLK_IS_CRITICAL,
		},
	},
};

static struct clk_regmap *gcc_msm7x30_clocks[] = {
	[MDP_CLK]	  = &mdp_clk.clkr,
	[MDP_AHB_CLK]	  = &mdp_ahb_clk.clkr,
	[MDP_AXI_CLK]	  = &mdp_axi_clk.clkr,
	[PMDH_CLK]	  = &pmdh_clk.clkr,
	[PMDH_AHB_CLK]	  = &pmdh_ahb_clk.clkr,
	[USB_HS_CLK]	  = &usb_hs_clk.clkr,
	[USB_HS_CORE_CLK] = &usb_hs_core_clk.clkr,
	[USB_HS_AHB_CLK]  = &usb_hs_ahb_clk.clkr,
	[SDC1_CLK]	  = &sdc1_clk.clkr,
	[SDC2_CLK]	  = &sdc2_clk.clkr,
	[SDC3_CLK]	  = &sdc3_clk.clkr,
	[SDC4_CLK]	  = &sdc4_clk.clkr,
	[SDC1_H_CLK]	  = &sdc1_h_clk.clkr,
	[SDC2_H_CLK]	  = &sdc2_h_clk.clkr,
	[SDC3_H_CLK]	  = &sdc3_h_clk.clkr,
	[SDC4_H_CLK]	  = &sdc4_h_clk.clkr,
};

static const struct regmap_config gcc_msm7x30_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= 0x1000,
	.fast_io	= true,
};

static const struct qcom_cc_desc gcc_msm7x30_desc = {
	.config		= &gcc_msm7x30_regmap_config,
	.clks		= gcc_msm7x30_clocks,
	.num_clks	= ARRAY_SIZE(gcc_msm7x30_clocks),
};

static const struct of_device_id gcc_msm7x30_match_table[] = {
	{ .compatible = "qcom,gcc-msm7x30" },
	{ }
};
MODULE_DEVICE_TABLE(of, gcc_msm7x30_match_table);

static int gcc_msm7x30_probe(struct platform_device *pdev)
{
	struct regmap *regmap;
	int ret;

	regmap = qcom_cc_map(pdev, &gcc_msm7x30_desc);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	ret = msm7x30_claim_clock_ownership(regmap);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to claim clock ownership\n");

	return qcom_cc_really_probe(&pdev->dev, &gcc_msm7x30_desc, regmap);
}

static struct platform_driver gcc_msm7x30_driver = {
	.probe		= gcc_msm7x30_probe,
	.driver		= {
		.name		= "gcc-msm7x30",
		.of_match_table	= gcc_msm7x30_match_table,
	},
};

static int __init gcc_msm7x30_init(void)
{
	return platform_driver_register(&gcc_msm7x30_driver);
}
core_initcall(gcc_msm7x30_init);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 Global Clock Controller driver");
MODULE_LICENSE("GPL");
