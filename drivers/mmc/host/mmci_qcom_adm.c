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
/*
 * Unified deferred path -- both READ and WRITE.
 *
 * variant_qcom_adm sets MCI_CPSM_QCOM_DATCMD on every ADTC command,
 * which makes CPSM gate command issue on DPSM being armed: a non-
 * deferred WRITE CMD24/25 sits in MMCICOMMAND forever, never reaches
 * the wire, and the card never responds. The atomic DPSM+CMD pair
 * landed by pre_exec satisfies the DATCMD ordering for both
 * directions and removes the direction split.
 *
 * Stash DATATIMER/LENGTH (already written by mmci_start_data) and
 * datactrl | DMA_ENABLE, attach pre_exec to the descriptor, submit
 * without issuing pending. Return *datactrl = 0 so mmci_dma_start's
 * mmci_write_datactrlreg is a no-op against the cached 0 -- DPSM
 * stays disabled until pre_exec lands the real value atomically with
 * the CMD register write.
 *
 * Requires .datactrl_first = true on the variant so mmci_request
 * orders mmci_start_data before mmci_start_command for WRITE (READ
 * already takes this order via the MMC_DATA_READ flag). Without
 * datactrl_first, mmci_start_command runs before any data setup and
 * CPSM's DATCMD gate hangs the WRITE CMD.
 */
static int qcom_adm_dma_start(struct mmci_host *host, unsigned int *datactrl)
{
	struct dma_async_tx_descriptor *desc;
	int ret;

	desc = mmci_dmae_get_current_desc(host);
	if (!desc) {
		dev_info(mmc_dev(host->mmc),
			 "qcom_adm dma_start: no desc_current -- prep_data missed; falling back\n");
		return -EINVAL;
	}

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
		 "qcom_adm dma_start (deferred, %s): TIMER=0x%08x LEN=%u DATACTRL=0x%08x size=%u\n",
		 (host->data && (host->data->flags & MMC_DATA_READ)) ? "R" : "W",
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
