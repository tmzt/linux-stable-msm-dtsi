#!/bin/sh
# reboot-to.sh -- on-device helper to request a reboot into a named
# target (bootloader/HBOOT, recovery, fastboot, oem-NN). The string is
# passed to reboot(2) restart2; once the kernel has a restart handler
# that interprets these, the device will land in HBOOT directly.
#
# Current state on -usb3: the kernel-side handler isn't wired yet
# (PCOM_RESET_CHIP isn't ported; SMEM-based restart-reason isn't set
# up). So this script does a normal reboot today. The downstream HTC
# magic values for reference, once the kernel side lands:
#
#   bootloader  -> 0x77665500
#   recovery    -> 0x77665502
#   eraseflash  -> 0x776655EF
#   force-hard  -> 0x776655AA
#   default     -> 0x77665501
#   oem-NN      -> 0x6f656d00 | NN  (HTC oem reboot code)
#
# Reference: arch/arm/mach-msm/pm.c::msm_reboot_call() in the downstream
# HTC msm7x30 kernel.
#
# Usage:
#   reboot-to.sh                    # default: bootloader
#   reboot-to.sh bootloader         # HBOOT
#   reboot-to.sh recovery           # /system/recovery if present
#   reboot-to.sh fastboot           # alias for bootloader on HTC
#   reboot-to.sh oem-1f             # HTC OEM mode 0x1f

set -e
target="${1:-bootloader}"

case "$target" in
        fastboot)
                target=bootloader
                ;;
        bootloader|recovery|eraseflash|force-hard)
                ;;
        oem-*)
                # validate the hex suffix
                code=${target#oem-}
                case "$code" in
                        [0-9a-fA-F]|[0-9a-fA-F][0-9a-fA-F]) ;;
                        *)
                                echo "reboot-to.sh: oem code must be 1-2 hex digits, got '$code'" >&2
                                exit 2 ;;
                esac
                ;;
        *)
                echo "reboot-to.sh: unknown target '$target'" >&2
                echo "  known: bootloader, recovery, fastboot, eraseflash, force-hard, oem-NN" >&2
                exit 2 ;;
esac

echo "[reboot-to] requesting reboot target='$target'"
echo "[reboot-to] NOTE: kernel-side restart handler not wired yet;"
echo "            target string is logged but device will cold-boot normally."
echo "            Hold VOL-DOWN + POWER from cold boot to enter HBOOT manually."

sync
sleep 0.2

# busybox/Linux reboot(2): restart2 with the target string. Even though
# our kernel doesn't act on it today, the string IS recorded in the
# kernel restart-handler chain, so once a handler lands the behaviour
# upgrades transparently.
exec reboot -f "$target"
