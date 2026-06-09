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

# sdccv5: sequenced load order so the BCM4329 enumerates *after*
# brcmfmac has been registered with the SDIO bus with our quirks
# applied. The chain:
#   1. modprobe armmmci          -> mmci probes a3000000.mmc, chip
#                                   enumerates as generic SDIO once.
#   2. unbind a3000000.mmc       -> wifi_pwrseq drives WL_REG_ON LOW,
#                                   chip in POR-reset.
#   3. modprobe brcmfmac w/ args -> brcmfmac registers as SDIO bus
#                                   driver, our chip quirks live in
#                                   the module's static state.
#   4. dyndbg +p                 -> enable the CMD52/53 trace BEFORE
#                                   the chip wakes back up.
#   5. bind a3000000.mmc         -> wifi_pwrseq drives WL_REG_ON HIGH
#                                   + 300ms settle, chip re-enumerates,
#                                   brcmfmac probes fresh and the
#                                   chip-recognition CMD53s land
#                                   under dyndbg with quirks live.

UNBIND=/sys/bus/amba/drivers/mmci-pl18x/unbind
BIND=/sys/bus/amba/drivers/mmci-pl18x/bind

echo "[test-wifi-mmci] step 1: modprobe armmmci"
modprobe armmmci

if [ -L /sys/bus/amba/drivers/mmci-pl18x/a3000000.mmc ]; then
	echo "[test-wifi-mmci] step 2: unbind a3000000.mmc (WL_REG_ON LOW)"
	(echo a3000000.mmc > "$UNBIND") &
	sleep 1
fi

echo "[test-wifi-mmci] step 3: modprobe brcmfmac with FULL chip-quirk suite"
# Full BCM4329-on-msm7x30 chip-quirk set. We've previously confirmed
# the chip-recognition failure is upstream of where most of these
# quirks fire, but trying them all together in case one has a side
# effect that opens up the backplane:
#   force_ht=1                -- refuse to drop HT clock once granted
#   skip_htclk_request=1      -- bypass HT-request CMD52 + handshake
#   skip_wrapper_readback=1   -- skip post-write CMD52 verify reads
#   sb_wrapper_settle_us=20000      -- blind delay in SB-wrapper paths
#   socram_wrapper_settle_us=200000 -- longer delay after SOCRAM reset
#   socram_io_abort=1         -- CMD52 IO_ABORT after SOCRAM resetcore
#   skip_clm=1                -- no CLM blob shipped
modprobe brcmfmac \
	debug=0xc8000f \
	force_ht=1 \
	skip_htclk_request=1 \
	skip_wrapper_readback=1 \
	sb_wrapper_settle_us=20000 \
	socram_wrapper_settle_us=200000 \
	socram_io_abort=1 \
	skip_clm=1

echo "[test-wifi-mmci] step 4: enable dyndbg (callsites now live)"
DDC=/sys/kernel/debug/dynamic_debug/control
if [ -w "$DDC" ]; then
	echo 'file drivers/mmc/host/mmci.c +p'                                > "$DDC"
	echo 'file drivers/mmc/core/regulator.c +p'                           > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/chip.c +p' > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/sdio.c +p' > "$DDC"
	echo 'file drivers/base/firmware_loader/* +p'                         > "$DDC"
	echo "[test-wifi-mmci] dyndbg +p enabled"
fi

echo "[test-wifi-mmci] step 5: bind a3000000.mmc (WL_REG_ON HIGH, 300ms settle)"
(echo a3000000.mmc > "$BIND") &
sleep 1

echo "[test-wifi-mmci] done -- watch dmesg for chip recognition + fw download"
echo "[test-wifi-mmci] expected: mmci PrimeCell ID 0x0005aaaa, mmc0 SDIO card,"
echo "[test-wifi-mmci]           brcmf_chip_recognition -> BCM4329, fw request"
