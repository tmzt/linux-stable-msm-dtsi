#!/bin/sh
# /bin/cycle-wifi-mmci -- power-cycle the BCM4329 (sdcc3) only.
# sdccv5 / mmci variant of cycle-wifi.sh: unbinds the amba mmci
# driver instead of msm7x30-sdcc, and refreshes dyndbg after rebind
# (sysfs-set dyndbg controls don't persist across driver unload).
#
# Assumes armmmci and brcmfmac are already loaded with the right
# module params (do that via test-wifi-mmci once per boot). This
# script doesn't touch params or modprobe anything; it just unbinds
# sdcc3's amba driver instance, waits, and re-binds.
#
# What the unbind/bind cycle does:
#   unbind a3000000.mmc  -> mmci_remove() runs
#                        -> mmc_remove_host (SDIO card removed,
#                           brcmfmac unbound)
#                        -> wifi_pwrseq drives WL_REG_ON LOW
#                        -> chip in POR-reset state
#   sleep 1              -> WL_REG_ON-LOW hold time
#   bind   a3000000.mmc  -> mmci_probe() runs
#                        -> wifi_pwrseq drives WL_REG_ON HIGH
#                           (with post-power-on-delay-ms = 300)
#                        -> BCM4329 boots, SDIO card enumerates
#                        -> brcmfmac probes fresh with current params
#
# Backgrounded sysfs writes -- if brcmfmac remove path wedges on a
# dead chip, the script continues instead of blocking forever.
#
# Usage:
#   cycle-wifi-mmci

set -e

# armmmci.ko binds via amba bus, not platform. The driver subdir name
# is "mmci-pl18x" (set in mmci_driver.drv.name) -- match what
# /sys/bus/amba/drivers shows.
UNBIND=/sys/bus/amba/drivers/mmci-pl18x/unbind
BIND=/sys/bus/amba/drivers/mmci-pl18x/bind

if [ -L /sys/bus/amba/drivers/mmci-pl18x/a3000000.mmc ]; then
	echo "[cycle-wifi-mmci] unbind a3000000.mmc (WL_REG_ON LOW) -- backgrounded"
	(echo a3000000.mmc > "$UNBIND") &
	sleep 1
else
	echo "[cycle-wifi-mmci] a3000000.mmc not currently bound, skipping unbind"
fi

echo "[cycle-wifi-mmci] bind a3000000.mmc (WL_REG_ON HIGH, 300ms post-delay) -- backgrounded"
(echo a3000000.mmc > "$BIND") &
sleep 1

# dyndbg controls live on the driver and get reset across unload of
# the *driver module*, but not across mere unbind/bind of the device.
# Re-applying here is belt-and-suspenders so a manual `rmmod armmmci`
# + cycle-wifi-mmci ordering doesn't lose the callsite enables.
DDC=/sys/kernel/debug/dynamic_debug/control
if [ -w "$DDC" ]; then
	echo 'file drivers/mmc/host/mmci.c +p'                                > "$DDC"
	echo 'file drivers/mmc/core/regulator.c +p'                           > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/chip.c +p' > "$DDC"
	echo 'file drivers/net/wireless/broadcom/brcm80211/brcmfmac/sdio.c +p' > "$DDC"
	echo 'file drivers/base/firmware_loader/* +p'                         > "$DDC"
	echo "[cycle-wifi-mmci] dyndbg +p refreshed"
fi

echo "[cycle-wifi-mmci] done -- tail dmesg for fresh probe with existing params"
