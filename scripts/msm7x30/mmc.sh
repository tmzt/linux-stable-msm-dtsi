#!/bin/sh
# mmc -- bring the eMMC stack up and mount cache + tools sqfs.
#
# Sequence: load the SDC DMA backend (qcom-adm) and ext4, pre-load the
# brcmfmac vendor subdrivers so brcmfmac's request_module("brcmfmac-wcc")
# during probe doesn't ENOENT, then load the mmci PrimeCell host driver
# and turn on the mmci dyndbg traces. After a short bus-settle, mount
# /cache (rootfs partition) and the tools squashfs at /opt.
#
# Designed for manual invocation from a serial console after boot drops
# to a shell. Stops at /opt being mounted; bring WiFi up separately
# (start-wifi + udhcpc) once /opt/bin is reachable.

set -u

log() { echo "mmc: $*"; }

log "modprobe qcom-adm ext4"
modprobe qcom-adm
modprobe ext4

log "debug-brcm load (pre-load brcmfmac vendor subdrivers)"
debug-brcm load

log "modprobe armmmci + debug-mmci on"
modprobe armmmci
debug-mmci on

log "sleep 2 (bus settle)"
sleep 2

log "mount /dev/mmcblk0p28 /cache"
if ! mountpoint -q /cache; then
        mkdir -p /cache
        mount /dev/mmcblk0p28 /cache || {
                log "mount /cache failed; aborting"
                exit 1
        }
fi

log "mount /cache/tools.sqfs /opt"
if ! mountpoint -q /opt; then
        mkdir -p /opt
        mount /cache/tools.sqfs /opt || {
                log "mount /opt failed; aborting"
                exit 1
        }
fi

log "done -- /opt is mounted, next: start-wifi && udhcpc -i wlan0"
