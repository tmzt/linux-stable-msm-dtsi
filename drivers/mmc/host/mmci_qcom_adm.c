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
	u32 status_before, status_after, clk;

	status_before = readl(base + MMCISTATUS);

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

	status_after = readl(base + MMCISTATUS);
	clk = readl(base + MMCICLOCK);
	dev_info(mmc_dev(host->mmc),
		 "qcom_adm pre_exec: STATUS 0x%08x -> 0x%08x CLK=0x%08x; wrote TIMER=0x%08x LEN=%u DATACTRL=0x%08x CMD ARG=0x%08x C=0x%08x\n",
		 status_before, status_after, clk,
		 host->qcom_adm_datatimer, host->qcom_adm_datalength,
		 host->qcom_adm_datactrl, host->qcom_adm_cmd_arg,
		 host->qcom_adm_cmd_c);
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
	struct dma_chan *chan;
	bool is_read = host->data && (host->data->flags & MMC_DATA_READ);
	int ret;

	desc = mmci_dmae_get_current_desc(host);
	if (!desc) {
		dev_info(mmc_dev(host->mmc),
			 "qcom_adm dma_start: no desc_current -- prep_data missed; falling back\n");
		return -EINVAL;
	}

	if (!is_read) {
		/*
		 * WRITE path -- non-deferred.
		 *
		 * mmci_request sends CMD24/25 synchronously (no defer because
		 * mmci_start_data is skipped on variants without
		 * .datactrl_first); cmd_irq's !datactrl_first && !READ branch
		 * then runs mmci_start_data after CMDRESPEND, which lands
		 * here. CMD is already on the wire, card is in "waiting for
		 * data" state, and we just need standard mmci_dmae_start
		 * behaviour: submit + issue_pending immediately, returning
		 * *datactrl | DMA_ENABLE so the caller writes DPSM-enable +
		 * WRITE direction to MMCIDATACTRL. ADM fills the SDC FIFO via
		 * CRCI and DPSM clocks it out as soon as it's enabled.
		 *
		 * No pre_exec attached -- pre_exec is only needed when CMD is
		 * deferred (READ path); for WRITE the CMD already went out.
		 */
		chan = mmci_dmae_get_current_chan(host);
		host->dma_in_progress = true;
		ret = dma_submit_error(dmaengine_submit(desc));
		if (ret < 0) {
			dev_info(mmc_dev(host->mmc),
				 "qcom_adm dma_start (write): dmaengine_submit failed (%d)\n",
				 ret);
			host->dma_in_progress = false;
			return ret;
		}
		dma_async_issue_pending(chan);
		*datactrl |= MCI_DPSM_DMAENABLE;
		dev_info(mmc_dev(host->mmc),
			 "qcom_adm dma_start (write, immediate kick): DATACTRL=0x%08x size=%u\n",
			 *datactrl, host->size);
		return 0;
	}

	/*
	 * READ path -- deferred. Stash the data-plane registers + arm
	 * the descriptor with pre_exec so DATACTRL and CMD land in the
	 * SDC atomically with the ADM channel kick; kick_dma_after_cmd
	 * fires the issue_pending after mmci_start_command stashes ARG/C.
	 */
	host->qcom_adm_datatimer  = readl(host->base + MMCIDATATIMER);
	host->qcom_adm_datalength = readl(host->base + MMCIDATALENGTH);
	host->qcom_adm_datactrl   = *datactrl | MCI_DPSM_DMAENABLE;
	host->qcom_adm_cmd_pending = true;

	qcom_adm_desc_set_pre_exec(desc, qcom_adm_pre_exec, host);

	host->dma_in_progress = true;
	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret < 0) {
		dev_info(mmc_dev(host->mmc),
			 "qcom_adm dma_start: dmaengine_submit failed (%d)\n", ret);
		host->dma_in_progress = false;
		host->qcom_adm_cmd_pending = false;
		return ret;
	}

	dev_info(mmc_dev(host->mmc),
		 "qcom_adm dma_start (deferred): TIMER=0x%08x LEN=%u DATACTRL=0x%08x size=%u\n",
		 host->qcom_adm_datatimer, host->qcom_adm_datalength,
		 host->qcom_adm_datactrl, host->size);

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

	if (!host->dma_in_progress) {
		dev_info(mmc_dev(host->mmc),
			 "qcom_adm kick_dma_after_cmd: skipped -- dma_in_progress=0 (cmd_pending=%d)\n",
			 host->qcom_adm_cmd_pending);
		return;
	}

	chan = mmci_dmae_get_current_chan(host);
	if (!chan) {
		dev_info(mmc_dev(host->mmc),
			 "qcom_adm kick_dma_after_cmd: skipped -- no current chan\n");
		return;
	}

	dev_info(mmc_dev(host->mmc),
		 "qcom_adm kick_dma_after_cmd: issue_pending\n");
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
