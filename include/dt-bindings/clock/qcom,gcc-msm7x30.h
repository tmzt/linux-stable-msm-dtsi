/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Clock IDs for Qualcomm MSM7x30 GCC.
 *
 * No GCC clock driver exists yet for MSM7x30; this header establishes the
 * ABI so the SoC DTSI and any future driver agree on numbering. The DTSI
 * currently uses fixed-clock placeholders (bootloader-configured) for the
 * SDC and USB HS gates.
 */

#ifndef _DT_BINDINGS_CLK_MSM_GCC_7X30_H
#define _DT_BINDINGS_CLK_MSM_GCC_7X30_H

/* PLLs */
#define PLL0			0
#define PLL1			1
#define PLL2			2
#define PLL3			3
#define PLL4			4

/* SDC */
#define SDC1_H_CLK		10
#define SDC2_H_CLK		11
#define SDC3_H_CLK		12
#define SDC4_H_CLK		13
#define SDC1_CLK		14
#define SDC2_CLK		15
#define SDC3_CLK		16
#define SDC4_CLK		17

/* USB HS */
#define USB_HS_H_CLK		20	/* alias kept for old DTs */
#define USB_HS_CLK		21
#define USB_HS_AHB_CLK		22	/* GLBL_CLK_ENA bit 25 ("iface") */
#define USB_HS_CORE_CLK		23	/* USBH_NS bit 13 ("core") */

/* TLMM */
#define TLMM_H_CLK		30
#define TLMM_CLK		31

/* GP */
#define GP0_CLK			40
#define GP1_CLK			41
#define GP2_CLK			42

/* PMIC SSBI */
#define PMIC_SSBI2_CLK		50

/* Display path (MDP4 + MDDI command-mode) */
#define MDP_CLK			60
#define MDP_AHB_CLK		61
#define MDP_AXI_CLK		62
#define PMDH_CLK		63
#define PMDH_AHB_CLK		64

#endif
