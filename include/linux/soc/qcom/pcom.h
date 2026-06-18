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
 * PROC_COMM record layout, offsets within the 32-byte slot at offset
 * 0 of the SMEM region. The modem ARM9 hardcodes these offsets, do
 * not reorder. APP_* are written by the apps CPU; MDM_* are written
 * by the modem.
 */
#define PCOM_APP_COMMAND	0x00
#define PCOM_APP_STATUS		0x04
#define PCOM_APP_DATA1		0x08
#define PCOM_APP_DATA2		0x0c
#define PCOM_MDM_COMMAND	0x10
#define PCOM_MDM_STATUS		0x14
#define PCOM_MDM_DATA1		0x18
#define PCOM_MDM_DATA2		0x1c
#define PCOM_REGION_SZ		0x20

/*
 * Sentinels for APP_COMMAND (apps -> modem) / APP_STATUS (modem
 * write-back) / MDM_STATUS (modem-ready flag). PCOM_CMD_DONE doubles
 * as the modem's ACK value written into APP_COMMAND when the round
 * trip is complete.
 */
#define PCOM_CMD_IDLE		0
#define PCOM_CMD_DONE		1
#define PCOM_READY		1
#define PCOM_CMD_FAIL		4

/*
 * PCOM command IDs. Values match downstream
 * arch/arm/mach-msm/proc_comm.h ordinals -- the modem ARM9 hardcodes
 * these so we can't reorder. Only the ones we actually use are
 * defined here; add more as new consumers land.
 */
#define PCOM_RESET_CHIP			3
#define PCOM_RESET_CHIP_IMM		42
/* Modem-coordinated power-down: tells AMSS to save NV, then asks the
 * PMIC to drop all apps rails. Only a power-button hold wakes the SoC
 * after. data1 and data2 are unused (pass 0/0). */
#define PCOM_POWER_DOWN			10
#define PCOM_CLKCTL_RPC_ENABLE		20
#define PCOM_CLKCTL_RPC_DISABLE		21
#define PCOM_CLKCTL_RPC_RESET		22
#define PCOM_CLKCTL_RPC_SET_RATE	24
#define PCOM_CLKCTL_RPC_RATE		27
#define PCOM_CLKCTL_RPC_ENABLED		29
#define PCOM_VREG_SWITCH		30
#define PCOM_VREG_SET_LEVEL		31
#define PCOM_GET_MODEM_VERSION		45
/*
 * Per-clock-domain RST_N toggle in GCC. Puts the entire IP block
 * (e.g. SDC) into reset -- registers, state machines, FIFO all go
 * to power-on defaults. Used by msm_sdcc.c's reset_and_restore.
 */
#define PCOM_CLKCTL_RPC_RESET_ASSERT	110
#define PCOM_CLKCTL_RPC_RESET_DEASSERT	111
/* TLMM mux/pull/drive config -- one packed word per pin, encoded via
 * PCOM_GPIO_CFG(gpio, func, dir, pull, drv). See pinctrl-pcom-msm7x30. */
#define PCOM_RPC_GPIO_TLMM_CONFIG_EX	37

/* Modem-side GPIO read / drive. data1 = gpio number, data2 = value.
 * Used for runtime value toggles on pins already configured as
 * GPIO/OUTPUT via the pinctrl provider; the modem owns the TLMM
 * output-value register on this SoC. */
#define PCOM_GPIO_IN			59
#define PCOM_GPIO_OUT			60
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

/*
 * PCOM vreg IDs (downstream arch/arm/mach-msm/vreg.c). Only the rails
 * we have current consumers for; add more as needed.
 */
#define PCOM_VREG_WLAN			15	/* BCM4329 1.8V IO buffer    */
#define PCOM_VREG_MMC			18	/* SDC controller IP supply  */
#define PCOM_VREG_GP10			35	/* HTC Speedy uSD slot VDD   */

/*
 * Battery / charger queries. Modem ARM9 owns the PMIC charger and ADC
 * fuel-gauge; we ask it through PCOM. All take no input args and
 * return their value in data1 (data2 ignored).
 *
 *   PCOM_GET_BATT_LEVEL     - integer 0-100 (SoC percentage on Speedy,
 *                             may be quantized 0-7 on other boards)
 *   PCOM_CHG_IS_CHARGING    - 0 = discharging, non-zero = charging
 *   PCOM_GET_BATT_MV_LEVEL  - millivolts (VBAT)
 *   PCOM_CHG_USB_IS_*       - 0/1 booleans for charger plug state
 */
#define PCOM_GET_BATT_LEVEL			8
#define PCOM_CHG_IS_CHARGING			9
#define PCOM_GET_BATT_MV_LEVEL			103
#define PCOM_CHG_USB_IS_PC_CONNECTED		104
#define PCOM_CHG_USB_IS_CHARGER_CONNECTED	105
#define PCOM_CHG_USB_IS_DISCONNECTED		106
#define PCOM_CHG_USB_IS_AVAILABLE		107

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
