/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Qualcomm MSM7x30 proc_comm (PCOM) public API.
 *
 * PCOM is the lowest-level shared-memory mailbox between the apps CPU
 * and the modem ARM9 on MSM7x30. Used to request the modem to enable
 * clocks, regulators, and a handful of other modem-owned resources
 * where direct register writes are silently dropped by the modem-side
 * arbiter.
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#ifndef _LINUX_SOC_QCOM_PCOM_H
#define _LINUX_SOC_QCOM_PCOM_H

#include <linux/types.h>

/*
 * PCOM command IDs. Values match downstream
 * arch/arm/mach-msm/proc_comm.h ordinals -- the modem ARM9 hardcodes
 * these so we can't reorder. Only the ones we actually use are
 * defined here; add more as new consumers land.
 */
#define PCOM_CLKCTL_RPC_ENABLE		20
#define PCOM_CLKCTL_RPC_DISABLE		21
#define PCOM_CLKCTL_RPC_RESET		22
#define PCOM_CLKCTL_RPC_SET_RATE	24
#define PCOM_CLKCTL_RPC_RATE		27
#define PCOM_CLKCTL_RPC_ENABLED		29
#define PCOM_VREG_SWITCH		30
#define PCOM_VREG_SET_LEVEL		31
#define PCOM_GET_MODEM_VERSION		45
/* TLMM mux/pull/drive config -- one packed word per pin, encoded via
 * PCOM_GPIO_CFG(gpio, func, dir, pull, drv). See pinctrl-pcom-msm7x30. */
#define PCOM_RPC_GPIO_TLMM_CONFIG_EX	37
/*
 * MSM7x30-era "regime" clock controls. Downstream's clock.c never
 * uses these (it routes everything through CLKCTL_RPC_ENABLE), but
 * on Speedy that command appears to be a no-op for SDC clocks --
 * modem ACKs but SDC2_NS BIT(9) stays 0. The REGIME_SEC family is
 * the SoC-block-level path; trying it as a fallback.
 */
#define PCOM_CLK_REGIME_SEC_RESET	46
#define PCOM_CLK_REGIME_SEC_ENABLE	50
#define PCOM_CLK_REGIME_SEC_DISABLE	51
#define PCOM_CLK_REGIME_SEC_IS_ON	52

/*
 * PCOM clock IDs as understood by the modem. Source:
 * downstream arch/arm/mach-msm/clock-pcom.h "P_*" defines.
 */
#define PCOM_CLK_SDC1			19
#define PCOM_CLK_SDC1_P			20
#define PCOM_CLK_SDC2			21
#define PCOM_CLK_SDC2_P			22
#define PCOM_CLK_SDC3			23
#define PCOM_CLK_SDC3_P			24
#define PCOM_CLK_SDC4			25
#define PCOM_CLK_SDC4_P			26

#if IS_ENABLED(CONFIG_QCOM_PCOM_MSM7X30)
int qcom_pcom_call(unsigned int cmd, unsigned int *data1, unsigned int *data2);
#else
static inline int qcom_pcom_call(unsigned int cmd, unsigned int *data1,
				 unsigned int *data2)
{
	return -ENODEV;
}
#endif

#endif /* _LINUX_SOC_QCOM_PCOM_H */
