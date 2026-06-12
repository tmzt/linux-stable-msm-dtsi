// SPDX-License-Identifier: GPL-2.0-only
#ifndef __LINUX_DMA_QCOM_ADM_H
#define __LINUX_DMA_QCOM_ADM_H

#include <linux/types.h>

struct dma_async_tx_descriptor;

struct qcom_adm_peripheral_config {
	u32 crci;
	u32 mux;
};

/*
 * Attach a synchronous callback that fires right before the ADM
 * channel CMD_PTR write. Used by consumers (e.g. mmci on MSM7x30 SDC)
 * that need to land a peripheral register atomically with the DMA
 * kick. Callback runs with IRQs off; must not sleep.
 */
void qcom_adm_desc_set_pre_exec(struct dma_async_tx_descriptor *tx,
				void (*fn)(void *), void *data);

#endif /* __LINUX_DMA_QCOM_ADM_H */
