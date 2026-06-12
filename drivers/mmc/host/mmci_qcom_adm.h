/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Private state for the qcom_adm mmci variant. Allocated in
 * qcom_adm_variant_init() and stashed in mmci_host->variant_priv.
 */
#ifndef __MMCI_QCOM_ADM_H
#define __MMCI_QCOM_ADM_H

#include <linux/types.h>

/*
 * Registers stashed by qcom_adm_dma_start / qcom_adm_defer_cmd and
 * written by qcom_adm_pre_exec atomically with the ADM channel kick.
 * Single in-flight transfer at a time -- no locking needed beyond
 * mmci_host->lock that already covers the start path.
 */
struct qcom_adm_priv {
	u32  datatimer;
	u32  datalength;
	u32  datactrl;
	u32  cmd_arg;
	u32  cmd_c;
	bool cmd_pending;
};

#endif /* __MMCI_QCOM_ADM_H */
