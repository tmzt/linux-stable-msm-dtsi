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

/*
 * Legacy "PWB" I2C controller clock (the pre-QUP I2C block at 0xACD00000
 * on MSM7x30). Downstream `clock-pcom.h` defines this as P_I2C_CLK = 9.
 * Single id covers both gates from the apps view; consumers acquire one
 * "core" clk handle backed by this PCOM id.
 */
#define PCOM_CLK_I2C		9

/*
 * GSBI / QUP I2C controller clock. Downstream uses a single PCOM id (71)
 * for both the core and the AHB-side gates -- the modem treats them as
 * one logical clock from the apps view, so consumers reference this id
 * twice in their DT `clocks =` list (once as "core", once as "iface")
 * if they need separate clk handles.
 */
#define PCOM_CLK_QUP_I2C	71

#endif /* _DT_BINDINGS_CLK_QCOM_PCOM_MSM7X30_H */
