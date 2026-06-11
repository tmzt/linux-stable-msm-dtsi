// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm SDC variant init for ADM-backed DMA.
 *
 * Copyright (c) 2026, The Linux Foundation. All rights reserved.
 */
#include <linux/scatterlist.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include "mmci.h"

static u32 qcom_adm_get_dctrl_cfg(struct mmci_host *host)
{
	return MCI_DPSM_ENABLE | (host->data->blksz << 4);
}

static struct mmci_host_ops qcom_adm_variant_ops = {
	.prep_data        = mmci_dmae_prep_data,
	.unprep_data      = mmci_dmae_unprep_data,
	.get_datactrl_cfg = qcom_adm_get_dctrl_cfg,
	.get_next_data    = mmci_dmae_get_next_data,
	.dma_setup        = mmci_dmae_setup,
	.dma_release      = mmci_dmae_release,
	.dma_start        = mmci_dmae_start,
	.dma_finalize     = mmci_dmae_finalize,
	.dma_error        = mmci_dmae_error,
};

void qcom_adm_variant_init(struct mmci_host *host)
{
	host->ops = &qcom_adm_variant_ops;
}
