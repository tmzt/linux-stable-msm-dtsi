// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm SDC variant init for ADM-backed DMA.
 *
 * Copyright (c) 2026, The Linux Foundation. All rights reserved.
 */
#include <linux/device.h>
#include <linux/dma/qcom_adm.h>
#include <linux/dmaengine.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include "mmci.h"
#include "mmci_qcom_adm.h"

/* MSM7x30 SDC sticky-status clears (above the standard PL18x bits). */
#define SDC7X30_SDIOINTRCLR	BIT(22)
#define SDC7X30_PROGDONECLR	BIT(23)

static u32 qcom_adm_get_dctrl_cfg(struct mmci_host *host)
{
	return MCI_DPSM_ENABLE | (host->data->blksz << 4);
}

/*
 * Fired from adm_start_dma right before the channel CMD_PTR write.
 * Lands DATACTRL and the deferred CMD atomically with the ADM kick,
 * matching downstream msm_dmov exec_func order:
 *
 *   MMCICLEAR (sticky) -> DATATIMER -> DATALENGTH -> DATACTRL ->
 *   MMCIARGUMENT -> MMCICOMMAND
 *
 * Required because MCI_CPSM_QCOM_DATCMD gates CPSM command issue on
 * DPSM being armed; DPSM-after-CMD ordering hangs the wire transfer.
 * Only sticky SDIOINTR / PROGDONE bits are cleared -- a blanket ~0U
 * MMCICLEAR perturbed DPSM and produced DATACRCFAIL on every transfer.
 */
static void qcom_adm_pre_exec(void *data)
{
	struct mmci_host *host = data;
	struct qcom_adm_priv *priv = host->variant_priv;
	void __iomem *base = host->base;
	u32 status_before, status_after, clk;

	status_before = readl(base + MMCISTATUS);

	writel(SDC7X30_SDIOINTRCLR | SDC7X30_PROGDONECLR,
	       base + MMCICLEAR);
	writel(priv->datatimer,  base + MMCIDATATIMER);
	writel(priv->datalength, base + MMCIDATALENGTH);
	writel(priv->datactrl,   base + MMCIDATACTRL);

	if (priv->cmd_pending) {
		writel(priv->cmd_arg, base + MMCIARGUMENT);
		writel(priv->cmd_c,   base + MMCICOMMAND);
		priv->cmd_pending = false;
	}

	status_after = readl(base + MMCISTATUS);
	clk = readl(base + MMCICLOCK);
	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm pre_exec: STATUS 0x%08x -> 0x%08x CLK=0x%08x; wrote TIMER=0x%08x LEN=%u DATACTRL=0x%08x CMD ARG=0x%08x C=0x%08x\n",
		status_before, status_after, clk,
		priv->datatimer, priv->datalength,
		priv->datactrl, priv->cmd_arg, priv->cmd_c);
}

/*
 * Unified deferred path -- both READ and WRITE. Stash the data-plane
 * registers (mmci_start_data has just written them), attach pre_exec,
 * submit without issuing pending. *datactrl=0 leaves DPSM disabled
 * until pre_exec lands the real value atomically with COMMAND.
 *
 * Relies on .datactrl_first=true on the variant so mmci_request calls
 * mmci_start_data before mmci_start_command for WRITE too -- otherwise
 * the WRITE CMD hits the DATCMD gate before DPSM is set up.
 */
static int qcom_adm_dma_start(struct mmci_host *host, unsigned int *datactrl)
{
	struct qcom_adm_priv *priv = host->variant_priv;
	struct dma_async_tx_descriptor *desc;
	int ret;

	desc = mmci_dmae_get_current_desc(host);
	if (!desc) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm dma_start: no desc_current -- prep_data missed; falling back\n");
		return -EINVAL;
	}

	priv->datatimer  = readl(host->base + MMCIDATATIMER);
	priv->datalength = readl(host->base + MMCIDATALENGTH);
	priv->datactrl   = *datactrl | MCI_DPSM_DMAENABLE;
	priv->cmd_pending = true;

	qcom_adm_desc_set_pre_exec(desc, qcom_adm_pre_exec, host);

	host->dma_in_progress = true;
	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret < 0) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm dma_start: dmaengine_submit failed (%d)\n", ret);
		host->dma_in_progress = false;
		priv->cmd_pending = false;
		return ret;
	}

	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm dma_start (deferred, %s): TIMER=0x%08x LEN=%u DATACTRL=0x%08x size=%u\n",
		(host->data && (host->data->flags & MMC_DATA_READ)) ? "R" : "W",
		priv->datatimer, priv->datalength,
		priv->datactrl, host->size);

	*datactrl = 0;
	return 0;
}

/*
 * Stash the wire CMD for pre_exec to land atomically with DATACTRL.
 * Only ADTC (data) commands defer; SBC (CMD23) stays immediate so
 * mmc-core's normal sbc-then-cmd sequencing keeps working.
 */
static bool qcom_adm_defer_cmd(struct mmci_host *host, struct mmc_command *cmd,
			       u32 c)
{
	struct qcom_adm_priv *priv = host->variant_priv;

	if (!priv->cmd_pending || mmc_cmd_type(cmd) != MMC_CMD_ADTC)
		return false;

	priv->cmd_arg = cmd->arg;
	priv->cmd_c   = c;
	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm defer_cmd: CMD%u ARG=0x%08x C=0x%08x\n",
		cmd->opcode, cmd->arg, c);
	return true;
}

/*
 * Called from mmci_request (non-sbc) or from cmd_irq's sbc branch
 * after the wire CMD has been deferred. Kicks the ADM channel, which
 * fires pre_exec to land the deferred registers + CMD atomically.
 */
static void qcom_adm_kick_dma_after_cmd(struct mmci_host *host)
{
	struct qcom_adm_priv *priv = host->variant_priv;
	struct dma_chan *chan;

	if (!host->dma_in_progress) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm kick_dma_after_cmd: skipped -- dma_in_progress=0 (cmd_pending=%d)\n",
			priv->cmd_pending);
		return;
	}

	chan = mmci_dmae_get_current_chan(host);
	if (!chan) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm kick_dma_after_cmd: skipped -- no current chan\n");
		return;
	}

	dev_dbg(mmc_dev(host->mmc),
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
	.defer_cmd          = qcom_adm_defer_cmd,
	.kick_dma_after_cmd = qcom_adm_kick_dma_after_cmd,
};

void qcom_adm_variant_init(struct mmci_host *host)
{
	struct qcom_adm_priv *priv;

	priv = devm_kzalloc(mmc_dev(host->mmc), sizeof(*priv), GFP_KERNEL);
	if (!priv) {
		dev_err(mmc_dev(host->mmc),
			"qcom_adm_variant_init: priv alloc failed; DMA path disabled\n");
		return;
	}
	host->variant_priv = priv;
	host->ops = &qcom_adm_variant_ops;
}
