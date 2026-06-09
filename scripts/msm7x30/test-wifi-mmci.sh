#!/bin/sh
# /bin/test-wifi-mmci -- sdccv5: WiFi bring-up via upstream mmci.c
# (ARM PrimeCell PL18x) instead of the msm7x30-sdcc / qcom_adm stack.
#
# DT change (qcom-msm7630-htc-speedy.dts):
#   &sdcc3 compatible = "htc,speedy-sdcc-pio", "arm,primecell"
#   arm,primecell-periphid = <0x0005aaaa>
#   dmas / dma-names deleted
#
# mmci.c addition: variant_qcom_speedy_pio (PIO-only Qualcomm variant).
# No `init = qcom_variant_init`, no `qcom_dml = true` -- host->ops stays
# NULL, mmci_dma_setup() bails on `!host->ops`, all data goes through
# mmci_pio_read / mmci_pio_write.
#
# Boot.img module is armmmci.ko (drivers/mmc/host/mmci.c -> armmmci-y).
#
# Usage:
#   test-wifi-mmci

set -e

echo 8 > /proc/sys/kernel/printk

# sdccv5: load armmmci FIRST so the BCM4329 enumerates as a known SDIO
# card before brcmfmac is even registered with the SDIO bus. The old
# "brcmfmac first, sdcc later" order existed because other SDCs (eMMC,
# microSD) might enumerate non-WiFi cards we didn't want brcmfmac to
# touch; with sdcc2/4 disabled in sdccv4, only sdcc3 / BCM4329 is in
# play and the simpler order applies.
echo "[test-wifi-mmci] modprobe armmmci"
modprobe armmmci

# Enable mmci.c + brcmfmac dyndbg AFTER armmmci, BEFORE brcmfmac so the
# CMD52/53 stream during chip recognition gets full arg/flags output.
DDC=/sys/kernel/debug/dynamic_debug/control
if [ -w "$DDC" ]; then
	echo 'file drivers/mmc/host/mmci.c +p'                                > "$DDC"
	echo 'file drivers/mmc/core/regulator.c +p'                           > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/chip.c +p' > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/sdio.c +p' > "$DDC"
	echo 'file drivers/base/firmware_loader/* +p'                         > "$DDC"
	echo "[test-wifi-mmci] dyndbg +p enabled (post-armmmci, pre-brcmfmac)"
fi

# sdccv5: add skip_htclk_request=1. brcmfmac's HT-clock request path
# writes SBSDIO_HT_AVAIL_REQ to the chip's CHIPCLKCSR via CMD52, then
# reads back to check that HT became available. On BCM4329 in the
# msm7x30/Speedy power profile that handshake never completes -- the
# chip stays in ALP mode regardless. With this knob brcmfmac short-
# circuits at sdio.c:821: pr_info "lying that HT is granted", sets
# bus->clkstate = CLK_AVAIL, and returns 0 without doing the request
# at all. Effectively tells brcmfmac "treat the chip as if HT is
# already on" -- which it actually is, internally, since the BCM4329
# core has been running on ALP+PMU since WL_REG_ON deassert.
#
# skip_wrapper_readback=1 stays (covers the post-write verify path
# elsewhere). skip_clm=1 stays (no CLM blob shipped).
echo "[test-wifi-mmci] modprobe brcmfmac (skip_htclk_request+skip_wrapper_readback)"
modprobe brcmfmac \
	debug=0xc8000f \
	skip_htclk_request=1 \
	skip_wrapper_readback=1 \
	skip_clm=1

echo "[test-wifi-mmci] done -- watch dmesg for chip recognition + fw download"
echo "[test-wifi-mmci] expected: mmci PrimeCell ID 0x0005aaaa, mmc0 SDIO card,"
echo "[test-wifi-mmci]           brcmf_chip_recognition -> BCM4329, fw request"
