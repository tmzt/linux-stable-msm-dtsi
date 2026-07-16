#!/bin/sh
# wifi: bring-up sequence for BCM4329 SDIO + eMMC.
# With CONFIG_BRCMFMAC_SINGLE=y the wcc/bca/cyw vendor stubs are folded
# into brcmfmac.ko so a single modprobe loads them all. Settle delays
# previously needed for the multi-module fanout are no longer required;
# the chip timing now lives in mmci.dataend_delay_us (per-CMD53 udelay
# in the data IRQ).
echo "Loading wifi drivers..."
modprobe brcmfmac
echo "Loading MMCI"
modprobe armmmci && debug-mmci on
