/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Clock IDs for Qualcomm MSM7x30 modem-owned clocks exposed via PCOM.
 *
 * Numeric values come from downstream arch/arm/mach-msm/clock-pcom.h
 * "P_*" enum -- the modem ARM9 ABI hardcodes these. Keep in sync with
 * include/linux/soc/qcom/pcom.h's PCOM_CLK_* defines (same values).
 */

#ifndef _DT_BINDINGS_CLK_QCOM_PCOM_MSM7X30_H
#define _DT_BINDINGS_CLK_QCOM_PCOM_MSM7X30_H

/* SDC (Secure Digital Controller) clocks -- core + AHB pclk per slot. */
#define PCOM_CLK_SDC1		19
#define PCOM_CLK_SDC1_P		20
#define PCOM_CLK_SDC2		21
#define PCOM_CLK_SDC2_P		22
#define PCOM_CLK_SDC3		23
#define PCOM_CLK_SDC3_P		24
#define PCOM_CLK_SDC4		25
#define PCOM_CLK_SDC4_P		26

#endif /* _DT_BINDINGS_CLK_QCOM_PCOM_MSM7X30_H */
