// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm SDC variant init for ADM-backed DMA.
 *
 * Copyright (c) 2026, The Linux Foundation. All rights reserved.
 */
#include <linux/delay.h>
#include <linux/dma/qcom_adm.h>
#include <linux/dmaengine.h>
#include <linux/of.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/mmc/card.h>
#include <linux/mmc/host.h>
#include "mmci.h"

/*
 * Per-descriptor pre_exec context. Captures the SDC register values
 * pre_exec must write to land DATACTRL + the deferred CMD atomically
 * with the ADM channel kick. Stashing these on the descriptor itself
 * (via desc->callback_param) instead of on host->qcom_adm_* fields
 * eliminates a back-to-back-transfer race: descriptor A's pre_exec
 * would otherwise read whatever B had just written to host, and B's
 * pre_exec (when it eventually fires) would see cmd_pending=false
 * because A's pre_exec already cleared it -- so B's CMD was never
 * written to MMCICOMMAND. Observed in sdccv7-56 as CMD25 issued
 * "spurious -- no CMDSENT/CMDRESPEND/err" then ~44 s of silence.
 */
struct mmci_qcom_adm_xfer_ctx {
	struct mmci_host	*host;
	u32			datatimer;
	u32			datalength;
	u32			datactrl;
	u32			cmd_arg;
	u32			cmd_c;
	bool			cmd_pending;
};

/* MSM7x30 SDC sticky-status clears (above the standard PL18x bits). */
#define SDC7X30_SDIOINTRCLR	BIT(22)
#define SDC7X30_PROGDONECLR	BIT(23)

/*
 * Hot-path settling delays -- empirically load-bearing.
 *
 * Before these were added, the working sdccv7-25 build relied on the
 * cumulative ~2ms-per-line block from inline dev_info printks over
 * the 115200 baud serial console to space the SDC state machine
 * transitions. Demoting those traces to dev_dbg (silent) regressed
 * every eMMC read to DATATIMEOUT at byte 0 (sdccv7-22, sdccv7-26+,
 * sdccv7-28 with only the post-exec udelay).
 *
 * PRE_SETTLE: delay at the top of pre_exec, before any register
 *   writes. Lets the previous transfer's DPSM / FIFO / CRCI residual
 *   state clear before we re-arm.
 *
 * DPSM_SETTLE: delay between writing MMCIDATACTRL (DPSM enable) and
 *   writing MMCICOMMAND. Lets DPSM fully enable before CPSM's DATCMD
 *   gate samples it -- without it CPSM may still see DPSM disabled
 *   and hold the CMD.
 *
 * POST_SETTLE: delay at the tail of pre_exec, before returning to
 *   adm_start_dma's CMD_PTR write. Spaces the wire CMD vs the ADM
 *   channel kick.
 *
 * Values picked to roughly reproduce the cumulative ~6-8ms inline
 * dev_info delay observed in the sdccv7-25 working trace. Trim once
 * the path is reliable.
 */
#define QCOM_ADM_PRE_SETTLE_MS		3
#define QCOM_ADM_DPSM_SETTLE_MS		2
#define QCOM_ADM_POST_SETTLE_MS		2

static u32 qcom_adm_get_dctrl_cfg(struct mmci_host *host)
{
	return MCI_DPSM_ENABLE | (host->data->blksz << 4);
}

/*
 * Safe SDC register snapshot. Reads only PL18x-compatible SDC
 * controller registers (POWER..MMCIFIFOCNT range) -- avoids
 * MMCIFIFO at 0x080 (reading drains it) and the separate ADM CRCI
 * register block (touching those is documented to hang/reboot
 * MSM7x30 in this state). Useful for diagnosing why DATATIMEOUT
 * isn't firing on the EXT_CSD READ during recovery.
 */
static void qcom_adm_dump_sdc_regs(struct mmci_host *host, const char *tag)
{
	void __iomem *b = host->base;

	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm regs %s: POWER=0x%08x CLK=0x%08x ARG=0x%08x CMD=0x%08x RESPCMD=0x%08x\n",
		tag,
		readl(b + MMCIPOWER), readl(b + MMCICLOCK),
		readl(b + MMCIARGUMENT), readl(b + MMCICOMMAND),
		readl(b + MMCIRESPCMD));
	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm regs %s: DATATIMER=0x%08x DATALEN=%u DATACTRL=0x%08x DATACNT=%u\n",
		tag,
		readl(b + MMCIDATATIMER), readl(b + MMCIDATALENGTH),
		readl(b + MMCIDATACTRL), readl(b + MMCIDATACNT));
	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm regs %s: STATUS=0x%08x MASK0=0x%08x MASK1=0x%08x FIFOCNT=%u\n",
		tag,
		readl(b + MMCISTATUS),
		readl(b + MMCIMASK0), readl(b + MMCIMASK1),
		readl(b + MMCIFIFOCNT));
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
	struct mmci_qcom_adm_xfer_ctx *ctx = data;
	struct mmci_host *host = ctx->host;
	void __iomem *base = host->base;
	u32 status_before, status_after, clk;

	qcom_adm_dump_sdc_regs(host, "pre_exec.entry");

	/* Pre-arm: let residual DPSM / FIFO / CRCI state clear. */
	mdelay(QCOM_ADM_PRE_SETTLE_MS);

	status_before = readl(base + MMCISTATUS);

	writel(SDC7X30_SDIOINTRCLR | SDC7X30_PROGDONECLR,
	       base + MMCICLEAR);
	writel(ctx->datatimer,  base + MMCIDATATIMER);
	writel(ctx->datalength, base + MMCIDATALENGTH);
	writel(ctx->datactrl,   base + MMCIDATACTRL);

	/* DPSM enable propagation before CPSM samples the DATCMD gate. */
	mdelay(QCOM_ADM_DPSM_SETTLE_MS);

	if (ctx->cmd_pending) {
		writel(ctx->cmd_arg, base + MMCIARGUMENT);
		writel(ctx->cmd_c,   base + MMCICOMMAND);
		ctx->cmd_pending = false;
	}

	status_after = readl(base + MMCISTATUS);
	clk = readl(base + MMCICLOCK);
	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm pre_exec: STATUS 0x%08x -> 0x%08x CLK=0x%08x; wrote TIMER=0x%08x LEN=%u DATACTRL=0x%08x CMD ARG=0x%08x C=0x%08x\n",
		status_before, status_after, clk,
		ctx->datatimer, ctx->datalength,
		ctx->datactrl, ctx->cmd_arg, ctx->cmd_c);

	/* CMD-on-wire to ADM CMD_PTR kick separation. */
	mdelay(QCOM_ADM_POST_SETTLE_MS);

	qcom_adm_dump_sdc_regs(host, "pre_exec.exit");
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
	struct dma_async_tx_descriptor *desc;
	struct mmci_qcom_adm_xfer_ctx *ctx;
	int ret;

	desc = mmci_dmae_get_current_desc(host);
	if (!desc) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm dma_start: no desc_current -- prep_data missed; falling back\n");
		return -EINVAL;
	}

	/*
	 * Drop any leftover ctx attached to this descriptor. Shouldn't
	 * happen since finalize/error/drop_next_data free it, but be
	 * defensive against half-rolled-back submits.
	 */
	qcom_adm_xfer_ctx_free_for(desc);

	ctx = kzalloc(sizeof(*ctx), GFP_ATOMIC);
	if (!ctx)
		return -ENOMEM;

	ctx->host       = host;
	ctx->datatimer  = readl(host->base + MMCIDATATIMER);
	ctx->datalength = readl(host->base + MMCIDATALENGTH);
	ctx->datactrl   = *datactrl | MCI_DPSM_DMAENABLE;
	/* cmd_pending stays false; mmci_start_command's deferred path will
	 * call qcom_adm_xfer_ctx_set_cmd() if a CMD needs to ride with
	 * pre_exec. Non-deferred (immediate-CMD) callers leave it cleared
	 * and pre_exec only writes the DPSM regs. */
	ctx->cmd_pending = false;

	desc->callback_param = ctx;
	qcom_adm_desc_set_pre_exec(desc, qcom_adm_pre_exec, ctx);

	host->dma_in_progress = true;
	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret < 0) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm dma_start: dmaengine_submit failed (%d)\n", ret);
		host->dma_in_progress = false;
		qcom_adm_xfer_ctx_free_for(desc);
		return ret;
	}

	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm dma_start (deferred, %s): TIMER=0x%08x LEN=%u DATACTRL=0x%08x size=%u\n",
		(host->data && (host->data->flags & MMC_DATA_READ)) ? "R" : "W",
		ctx->datatimer, ctx->datalength,
		ctx->datactrl, host->size);

	*datactrl = 0;
	return 0;
}

/*
 * Called from mmci_request (non-sbc) or from cmd_irq's sbc branch
 * after the wire CMD has been deferred. Kicks the ADM channel, which
 * fires pre_exec to land the deferred registers + CMD atomically.
 */
/*
 * Public helpers used by mmci.c (deferred-CMD path) and by the
 * dmae finalize/error/drop_next_data paths.
 *
 *   _free_for(desc): free the ctx kzalloc'd in qcom_adm_dma_start.
 *     Idempotent and NULL-safe; clears desc->callback_param so a
 *     subsequent _armed() check on the same desc returns false.
 *   _armed(host):     true iff the current desc has a ctx attached.
 *   _set_cmd():       stash ARG+C into the current desc's ctx and mark
 *                     cmd_pending so pre_exec issues them to MMCI.
 */
void qcom_adm_xfer_ctx_free_for(struct dma_async_tx_descriptor *desc)
{
	if (!desc || !desc->callback_param)
		return;
	kfree(desc->callback_param);
	desc->callback_param = NULL;
}

bool qcom_adm_xfer_ctx_armed(struct mmci_host *host)
{
	struct dma_async_tx_descriptor *desc = mmci_dmae_get_current_desc(host);

	return desc && desc->callback_param;
}

void qcom_adm_xfer_ctx_set_cmd(struct mmci_host *host, u32 cmd_arg, u32 cmd_c)
{
	struct dma_async_tx_descriptor *desc = mmci_dmae_get_current_desc(host);
	struct mmci_qcom_adm_xfer_ctx *ctx;

	if (!desc || !desc->callback_param)
		return;

	ctx = desc->callback_param;
	ctx->cmd_arg     = cmd_arg;
	ctx->cmd_c       = cmd_c;
	ctx->cmd_pending = true;
}

static void qcom_adm_kick_dma_after_cmd(struct mmci_host *host)
{
	struct dma_chan *chan;

	if (!host->dma_in_progress) {
		dev_dbg(mmc_dev(host->mmc),
			"qcom_adm kick_dma_after_cmd: skipped -- dma_in_progress=0\n");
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
	qcom_adm_dump_sdc_regs(host, "kick.before_issue");
	dma_async_issue_pending(chan);
}

/*
 * mmc-core calls card_hw_reset during mmc_blk_mq_rw_recovery before the
 * power-cycle + re-init sequence. The card side gets cleaned up by the
 * subsequent regulator cycle + mmc_init_card, but our SDC controller
 * registers and ADM channel survive and can leave DPSM / CRCI / a
 * stashed deferred CMD in a state that wedges the recovery's
 * EXT_CSD READ (seen on Speedy as 152 s of silence after CMD8 R1).
 *
 * Tear down the host-side state explicitly:
 *  - terminate any in-flight ADM DMA on the shared rx/tx channel
 *    (rx-only DT fallback means rx_channel == tx_channel here);
 *  - drop the dma_in_progress flag and our deferred-CMD stash;
 *  - clear MMCISTATUS sticky bits, disable DPSM, and zero MMCICOMMAND
 *    so CPSM doesn't try to dispatch a stale CMD when DPSM next arms.
 *
 * mmci_dma_start's next mmci_prep_data(next=false) will allocate a
 * fresh descriptor; mmci_request will issue any new CMD cleanly.
 */
void qcom_adm_card_hw_reset(struct mmc_host *mmc)
{
	struct mmci_host *host = mmc_priv(mmc);
	struct dma_chan *chan;

	chan = mmci_dmae_get_current_chan(host);
	if (chan)
		dmaengine_terminate_sync(chan);

	/*
	 * Block-layer recovery abandons the in-flight request without
	 * unprep'ing it, so any prep'd-but-unconsumed next_data state
	 * survives into the recovery path. If we don't drop it here the
	 * next request (mmc_init_card -> mmc_get_ext_csd) trips the
	 * cookie WARN in mmci_dmae_get_next_data and skips DPSM setup,
	 * which wedges the data plane silently (DATACTRL=0, no IRQ).
	 */
	mmci_dmae_drop_next_data(host);

	host->dma_in_progress = false;
	/* No host->qcom_adm_cmd_pending = false here -- the deferred-CMD
	 * state lives in the descriptor's per-ctx callback_param now, and
	 * mmci_dmae_drop_next_data() above already terminate_sync'd the
	 * staged channel; any ctx attached to that staged descriptor is
	 * freed by the finalize/error/drop_next_data paths. */

	writel(~0U, host->base + MMCICLEAR);
	writel(0,   host->base + MMCIDATACTRL);
	writel(0,   host->base + MMCICOMMAND);

	dev_dbg(mmc_dev(host->mmc),
		"qcom_adm card_hw_reset: terminated DMA + dropped next_data, cleared SDC state\n");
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
	struct device_node *np = host->mmc->parent->of_node;

	/*
	 * If no DMA channels are declared in DT, dispatch to the
	 * speedy_pio ops shape (literal-byte-count datactrl encoding
	 * for the HTC SDC IP). Lets one variant binding cover both
	 * DMA-equipped (eMMC/SD with ADM) and pure-PIO (BCM4329 SDIO)
	 * SDC instances on MSM7x30 without a separate compatible /
	 * variant struct. The qcom_adm-specific quirks below (MMC_CAP2
	 * tweaks for eMMC SEM02G) intentionally don't apply on the
	 * PIO fallback path -- they target eMMC, not SDIO.
	 */
#if IS_ENABLED(CONFIG_MMC_QCOM_SPEEDY_PIO)
	if (np && !of_property_present(np, "dmas")) {
		mmci_speedy_pio_variant_init(host);
		return;
	}
#endif

	host->ops = &qcom_adm_variant_ops;
	/*
	 * Pre-eMMC-4.5 parts (e.g. Samsung SEM02G shipped on Speedy) advertise
	 * a cache_size but FLUSH_CACHE on this controller path wedges the
	 * request queue. Tell mmc-core to skip the cache enable so block
	 * layer never issues PREFLUSH.
	 */
	host->mmc->caps2 |= MMC_CAP2_NO_CACHE;
	/*
	 * Don't advertise MMC_CAP_HW_RESET. With it, _mmc_hw_reset's
	 * if-branch fires our card_hw_reset op + pwrseq RST_n + keeps
	 * VMMC up; that wasn't enough on SEM02G -- the EXT_CSD READ that
	 * follows kept hanging at "waiting for data IRQ". Forcing the
	 * else-branch makes mmc-core run mmc_power_cycle (full VMMC
	 * off/on) which clears the card's data-plane state machine; our
	 * SDC controller cleanup still runs as part of mmc_power_cycle's
	 * set_ios(MMC_POWER_OFF) (see mmci.c MMC_POWER_OFF hook).
	 */
}
