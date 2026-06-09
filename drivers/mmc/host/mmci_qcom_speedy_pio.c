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

static u32 mmci_speedy_pio_get_dctrl_cfg(struct mmci_host *host)
{
	return MCI_DPSM_ENABLE | mmci_dctrl_blksz(host);
}

static struct mmci_host_ops mmci_speedy_pio_ops = {
	.get_datactrl_cfg = mmci_speedy_pio_get_dctrl_cfg,
};

void mmci_speedy_pio_variant_init(struct mmci_host *host)
{
	host->ops = &mmci_speedy_pio_ops;
}
