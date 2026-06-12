// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm SDC variant init for ADM-backed DMA.
 *
 * Copyright (c) 2026, The Linux Foundation. All rights reserved.
 */
#include <linux/dma/qcom_adm.h>
#include <linux/dmaengine.h>
#include <linux/scatterlist.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include "mmci.h"

/* MSM7x30 SDC sticky status bits not in mmci.h. */
#define SDC7X30_SDIOINTRCLR	BIT(22)
#define SDC7X30_PROGDONECLR	BIT(23)

static u32 qcom_adm_get_dctrl_cfg(struct mmci_host *host)
{
	return MCI_DPSM_ENABLE | (host->data->blksz << 4);
}

/*
 * pre_exec runs synchronously from adm_start_dma right before the
 * channel CMD_PTR write. We use the hook to land the SDC data-plane
 * registers + the deferred CMD in the order the downstream msm_dmov
 * "exec_func" model uses:
 *
 *   MMCICLEAR (sticky bits) -> DATATIMER -> DATALENGTH -> DATACTRL ->
 *   MMCIARGUMENT -> MMCICOMMAND
 *
 * DATACTRL is written before MMCICOMMAND so the wire CMD is issued
 * with DPSM already armed; the card's response and the streamed data
 * land into a ready DPSM with no in-between window. Without this,
 * mmci's standard order (CMD on wire, kick, then DPSM enable) leaves
 * a small gap where the card may start streaming into a disabled
 * DPSM -- the first bytes drop and CRC fails after one block.
 *
 * Only the sticky SDC7X30_SDIOINTR / PROGDONE bits are cleared; an
 * earlier blanket ~0U MMCICLEAR write perturbed DPSM state and
 * produced DATACRCFAIL on every transfer.
 */
static void qcom_adm_pre_exec(void *data)
{
	struct mmci_host *host = data;
	void __iomem *base = host->base;

	/*
	 * Read-barrier MMCISTATUS before the first writel. Empirically
	 * required: removing it regressed eMMC reads to DATATIMEOUT @
	 * byte 0 -- the strongly-ordered bus round-trip gives DPSM time
	 * to settle after the previous transfer's DATAEND before being
	 * re-armed. Without it, the next CMD/DPSM arm races the SDC's
	 * residual state and the card never starts streaming.
	 */
	(void)readl(base + MMCISTATUS);

	writel(SDC7X30_SDIOINTRCLR | SDC7X30_PROGDONECLR,
	       base + MMCICLEAR);
	writel(host->qcom_adm_datatimer,  base + MMCIDATATIMER);
	writel(host->qcom_adm_datalength, base + MMCIDATALENGTH);
	writel(host->qcom_adm_datactrl,   base + MMCIDATACTRL);

	if (host->qcom_adm_cmd_pending) {
		writel(host->qcom_adm_cmd_arg, base + MMCIARGUMENT);
		writel(host->qcom_adm_cmd_c,   base + MMCICOMMAND);
		host->qcom_adm_cmd_pending = false;
	}
}

/*
 * Submit the descriptor and stash everything pre_exec will need, but
 * neither issue_pending nor enable DPSM yet. mmci_start_command then
 * defers the MMCICOMMAND/ARG writes (see mmci.c), and the variant's
 * kick_dma_after_cmd fires the issue_pending which routes through
 * adm_start_dma to pre_exec.
 *
 * *datactrl is set to 0 on return so mmci_dma_start's subsequent
 * mmci_write_datactrlreg is a no-op against the cached 0; DPSM stays
 * disabled until pre_exec lands the real value.
 */
static int qcom_adm_dma_start(struct mmci_host *host, unsigned int *datactrl)
{
	struct dma_async_tx_descriptor *desc;
	int ret;

	host->qcom_adm_datatimer  = readl(host->base + MMCIDATATIMER);
	host->qcom_adm_datalength = readl(host->base + MMCIDATALENGTH);
	host->qcom_adm_datactrl   = *datactrl | MCI_DPSM_DMAENABLE;
	host->qcom_adm_cmd_pending = true;

	desc = mmci_dmae_get_current_desc(host);
	if (!desc)
		return -EINVAL;

	qcom_adm_desc_set_pre_exec(desc, qcom_adm_pre_exec, host);

	host->dma_in_progress = true;
	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret < 0) {
		host->dma_in_progress = false;
		return ret;
	}

	*datactrl = 0;
	return 0;
}

/*
 * Called from mmci_request (or from cmd_irq for SBC sequences) once
 * the wire CMD has been deferred and stashed. Kicks the ADM channel,
 * which fires pre_exec to write the deferred SDC registers atomically
 * with the channel CMD_PTR write.
 */
static void qcom_adm_kick_dma_after_cmd(struct mmci_host *host)
{
	struct dma_chan *chan;

	if (!host->dma_in_progress)
		return;

	chan = mmci_dmae_get_current_chan(host);
	if (!chan)
		return;

	dma_async_issue_pending(chan);
}

static struct mmci_host_ops qcom_adm_variant_ops = {
	.prep_data          = mmci_dmae_prep_data,
	.unprep_data        = mmci_dmae_unprep_data,
	.get_datactrl_cfg   = qcom_adm_get_dctrl_cfg,
	.get_next_data      = mmci_dmae_get_next_data,
	.dma_setup          = mmci_dmae_setup,
	.dma_release        = mmci_dmae_release,
	.dma_start          = qcom_adm_dma_start,
	.dma_finalize       = mmci_dmae_finalize,
	.dma_error          = mmci_dmae_error,
	.kick_dma_after_cmd = qcom_adm_kick_dma_after_cmd,
};

void qcom_adm_variant_init(struct mmci_host *host)
{
	host->ops = &qcom_adm_variant_ops;
}
