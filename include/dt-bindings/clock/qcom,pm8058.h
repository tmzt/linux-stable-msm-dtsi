/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm PM8058 PMIC clock buffer outputs.
 *
 * Used to bring up gated outputs such as the 32 kHz LPO that feeds
 * BCM4329 LPO_IN on MSM7x30 boards (HTC Speedy).
 */
#ifndef _DT_BINDINGS_CLOCK_QCOM_PM8058_H
#define _DT_BINDINGS_CLOCK_QCOM_PM8058_H

#define PM8058_CLK_BUF_A0	0
#define PM8058_CLK_BUF_A1	1
#define PM8058_CLK_BUF_A2	2
#define PM8058_CLK_BUF_D0	3
#define PM8058_CLK_BUF_D1	4

#endif
