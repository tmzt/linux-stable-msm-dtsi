// SPDX-License-Identifier: GPL-2.0
/*
 * mmci_qcom_speedy_pio.c -- minimal Qualcomm SDC variant init for the
 * MSM7x30 / HTC Speedy WiFi controller (BCM4329 on SDC3).
 *
 * The standard variant_qcom path uses qcom_variant_init (mmci_qcom_dml.c)
 * to register an ops table backed by the dmaengine + DML hardware. That
 * requires QCOM_BAM_DMA which the MSM7x30 doesn't have; the alternate
 * DMA backend is qcom_adm/DMOV but multi-row BOX descriptors wedge
 * mid-transfer on this silicon and we never resolved it.
 *
 * This file provides a PIO-only alternative: an ops table with
 * dma_setup / dma_start / prep_data all NULL (so mmci.c falls back to
 * its built-in PIO read/write path) and only the unconditionally-
 * referenced get_datactrl_cfg slot wired to a local helper.
 *
 * Two unchecked uses of host->ops in mmci.c make us need a non-NULL
 * ops table at all:
 *   - mmci_start_command():1410 reads ->pre_sig_volt_switch directly
 *     (only the function-pointer is NULL-checked, not host->ops).
 *   - mmci_start_data():1320 unconditionally calls ->get_datactrl_cfg.
 *
 * Layout mirrors drivers/mmc/host/mmci_qcom_dml.c: a public
 * mmci_speedy_pio_variant_init() that the variant_data .init slot
 * points at, gated by CONFIG_MMC_QCOM_SPEEDY_PIO. Without the option
 * the symbol is a no-op stub in mmci.h.
 */

#include <linux/highmem.h>
#include <linux/scatterlist.h>
#include <linux/mmc/host.h>
#include "mmci.h"

/*
 * Qualcomm SDCC widens the DATACTRL block-size field to bits[15:4] and
 * encodes it as a LITERAL byte count, not log2 like stock PL18x. Match
 * qcom_get_dctrl_cfg() in mmci_qcom_dml.c. Using mmci_dctrl_blksz()
 * (the log2 helper) here causes byte-mode CMD53 reads to terminate at
 * exactly 2^N bytes when the SDIO core asked for N bytes -- e.g. a 4-byte
 * read writes 2 into the field, DPSM stops after 2 bytes, treats the
 * remaining bytes from the card as CRC, and DATACRCFAIL fires with
 * MMCIDATACNT=2.
 */
static u32 mmci_speedy_pio_get_dctrl_cfg(struct mmci_host *host)
{
	return MCI_DPSM_ENABLE | (host->data->blksz << 4);
}

/*
 * BCM4329 chip-recognition reads garbage off the backplane (CMD53 R5 ACKs
 * but the data phase CRCs because the chip releases the bus part-way
 * through). Replace the FIFO drain entirely with a sentinel write -- we
 * never touch MMCIFIFO, just fill the caller's sg buffer with 0xdeadbeef
 * and report the full requested length consumed. The intent is to leave
 * the controller / chip handshake undisturbed.
 *
 * In practice this hook does not fire for the early chip-recognition
 * reads because the chip aborts the data phase before any byte hits the
 * RX FIFO -- RXDATAAVLBL never asserts, so mmci_pio_irq() never runs.
 * The actual sentinel fill happens in filter_data_status() below, which
 * runs from the DATACRCFAIL path on the data IRQ. This hook is kept for
 * later transfers where the chip *does* push partial data.
 */
static int mmci_speedy_pio_read(struct mmci_host *host, char *buffer,
				unsigned int remain)
{
	u32 *p = (u32 *)buffer;
	unsigned int words = remain / 4;
	unsigned int i;

	for (i = 0; i < words; i++)
		p[i] = 0xdeadbeef;

	return remain;
}

/*
 * Walk the still-pending sg list and overwrite every 32-bit word with
 * 0xdeadbeef. Called from filter_data_status() on the CRC-fail path so
 * brcmfmac sees recognisable injected data instead of its zero-init'd
 * buffer.
 */
static void mmci_speedy_pio_inject_sentinel(struct mmci_host *host)
{
	struct sg_mapping_iter miter;
	struct mmc_data *data = host->data;

	if (!data || !(data->flags & MMC_DATA_READ))
		return;

	sg_miter_start(&miter, data->sg, data->sg_len,
		       SG_MITER_TO_SG | SG_MITER_ATOMIC);
	while (sg_miter_next(&miter)) {
		u32 *p = miter.addr;
		unsigned int words = miter.length / 4;
		unsigned int i;

		for (i = 0; i < words; i++)
			p[i] = 0xdeadbeef;

		miter.consumed = miter.length;
	}
	sg_miter_stop(&miter);
}

/*
 * Strip MCI_DATACRCFAIL from status_err so the data-error branch is
 * skipped, but inject MCI_DATAEND into status so the success-completion
 * branch (which calls mmci_request_end()) still fires. Without the
 * DATAEND injection the request would hang -- chip aborts mid-transfer
 * so the controller never raises DATAEND on its own. Also fill the sg
 * buffer with our sentinel so brcmfmac sees recognisable data.
 */
static void mmci_speedy_pio_filter_data_status(struct mmci_host *host,
					       u32 *status, u32 *status_err)
{
	if (*status_err & MCI_DATACRCFAIL) {
		mmci_speedy_pio_inject_sentinel(host);
		*status_err &= ~MCI_DATACRCFAIL;
		*status |= MCI_DATAEND;
	}
}

static struct mmci_host_ops mmci_speedy_pio_ops = {
	.get_datactrl_cfg	= mmci_speedy_pio_get_dctrl_cfg,
	/*
	 * Only filter_data_status is the bandaid. On DATACRCFAIL it
	 * strips the error bit AND injects MCI_DATAEND into the status
	 * read, AND fills the sg buffer with 0xdeadbeef sentinel via
	 * mmci_speedy_pio_inject_sentinel(). Without this, mmci's data
	 * IRQ never enters the success-completion branch (chip aborted
	 * mid-transfer, controller never raises DATAEND on its own), and
	 * mmc_wait_for_req_done blocks forever. With the injection, the
	 * request completes with sentinel data and brcmfmac proceeds;
	 * its F1 backplane-read check then detects 0xdeadbeef and bails
	 * with -ENODEV, matching the sdccv7-97 retry-via-scan workflow.
	 *
	 * pio_read deliberately stays NULL: that hook overrides mmci's
	 * default FIFO read on EVERY PIO transfer, so an
	 * unconditional-sentinel implementation would corrupt healthy
	 * reads (chip responds cleanly with real data, hook overwrites
	 * with 0xdeadbeef before mmc-core sees it). The default FIFO
	 * read path is correct; only the CRCFAIL completion needs the
	 * bandaid.
	 */
	.filter_data_status	= mmci_speedy_pio_filter_data_status,
};

void mmci_speedy_pio_variant_init(struct mmci_host *host)
{
	host->ops = &mmci_speedy_pio_ops;
}
