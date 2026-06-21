#!/bin/sh
# wifi: deferred bring-up sequence for BCM4329 SDIO + eMMC.
# Sleeps first so HBOOT residual chip state settles, then loads the
# brcmfmac variants (wcc/bca/cyw), waits again, then armmmci with
# debug-mmci enabled so DAT-line traces land in dmesg from the first
# CMD53. Tuned for the cold-boot path where modprobing too quickly
# leaves the chip wedged.
sleep 10
echo "Loading wifi drivers..."
modprobe brcmfmac-wcc
modprobe brcmfmac-bca
modprobe brcmfmac-cyw
sleep 10
echo "Loading MMCI"
modprobe armmmci && debug-mmci on
