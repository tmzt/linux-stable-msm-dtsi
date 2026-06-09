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

echo "[test-wifi-mmci] modprobe brcmfmac (idle, awaiting SDIO card)"
# sdccv5: dropped skip_htclk_request=1 -- on the mmci path we need to
# actually request HT or the BCM4329 backplane stays gated and chip
# recognition reads return 0xffffffff. skip_wrapper_readback stays on
# because the verify readback is what errors out.
modprobe brcmfmac \
	debug=0xc8000f \
	force_ht=1 \
	skip_wrapper_readback=1 \
	sb_wrapper_settle_us=20000 \
	socram_wrapper_settle_us=200000 \
	socram_io_abort=1 \
	skip_clm=1 \
	ramrw_max_chunk=128

# armmmci binds via amba, no module params needed for the variant
# select (variant comes from the matched amba_id table entry).
echo "[test-wifi-mmci] modprobe armmmci"
modprobe armmmci

# Enable dyndbg AFTER the modules are loaded so dynamic_debug/control
# matches the live callsite table.
DDC=/sys/kernel/debug/dynamic_debug/control
if [ -w "$DDC" ]; then
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/chip.c +p' > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/sdio.c +p' > "$DDC"
	echo 'file drivers/mmc/host/mmci.c +p'                                > "$DDC"
	echo 'file drivers/base/firmware_loader/* +p'                         > "$DDC"
	echo "[test-wifi-mmci] dyndbg +p enabled (post-modprobe)"
fi

echo "[test-wifi-mmci] done -- watch dmesg for mmci probe + brcmfmac set_passive"
echo "[test-wifi-mmci] expected: mmci PrimeCell ID 0x0005aaaa,"
echo "[test-wifi-mmci]           then 'brcmfmac4329-sdio.htc,speedy.bin' fw request"
