#!/usr/bin/env bash
#
# flash-via-twrp.sh -- write a boot.img to the eMMC boot partition from
# a TWRP recovery session, bypassing HBOOT's signature gate on
# `fastboot flash boot`.
#
# Workflow:
#   1. On the device: hold VOL-DOWN + POWER to enter HBOOT, select
#      RECOVERY. TWRP loads from the recovery partition.
#   2. Plug in USB. TWRP exposes adb on the host.
#   3. Run this script on the host with the boot image path:
#         ./scripts/msm7x30/flash-via-twrp.sh out/speedy-boot-sdccv2-NN.img
#
# The script:
#   - sanity-checks adb is up and TWRP is the active recovery
#   - resolves the boot partition node (uses /etc/recovery.fstab if
#     present, falls back to interactive selection)
#   - sizes-check the partition vs the image
#   - dd's the image, syncs, and offers to reboot
#
# Why this works while `fastboot flash boot` doesn't:
#   HTC S-ON UNLOCKED state lets fastboot BOOT a transient image but
#   gates fastboot FLASH boot against HTC's signing keys. Inside TWRP
#   we just open /dev/block/mmcblk0pNN as a raw block device and
#   write -- HBOOT only validates on its read path at the next boot.
#   HBOOT loads whatever bytes are on the boot partition, regardless
#   of whether they were placed there by `fastboot flash` (gated) or
#   by `dd` from a running kernel (not gated).
#
# Caveats:
#   - A wrong partition number can brick the device. The size check
#     refuses to write to a partition the image won't fit in, and
#     refuses to write to anything < 4 MiB or > 32 MiB (HBOOT boot
#     partitions are typically 8-16 MiB on Speedy-era devices).
#   - This expects TWRP-flavoured /sbin/dd or busybox dd. Both are
#     present in stock TWRP builds.
#   - If adb returns "device unauthorized" you need to confirm the
#     RSA fingerprint on the device first.

set -eu

IMG=${1:-}
if [ -z "$IMG" ] || [ ! -f "$IMG" ]; then
	echo "usage: $0 <path-to-boot.img>" >&2
	echo "" >&2
	echo "boot image path is required. Build one with:" >&2
	echo "    ./scripts/msm7x30/mk.sh boot" >&2
	echo "and pass the resulting out/speedy-boot-PREFIX-NN.img." >&2
	exit 1
fi

IMG_SIZE=$(stat -c %s "$IMG")
echo "[twrp-flash] local image: $IMG ($IMG_SIZE bytes)"

# --- adb connectivity --------------------------------------------------

if ! command -v adb >/dev/null 2>&1; then
	echo "[twrp-flash] adb not found in PATH" >&2
	exit 1
fi

# Wait briefly for the device to enumerate. TWRP's adb daemon takes
# a beat to come up after the recovery transition.
echo "[twrp-flash] waiting for device (10s)..."
adb wait-for-device

STATE=$(adb get-state 2>/dev/null || echo "unknown")
if [ "$STATE" != "recovery" ] && [ "$STATE" != "device" ]; then
	echo "[twrp-flash] adb state is '$STATE'; need 'recovery' or 'device'" >&2
	echo "[twrp-flash] reboot the device into TWRP and try again." >&2
	exit 1
fi

# Sanity check: are we really in TWRP and not a normal Android shell?
ID_LINE=$(adb shell 'getprop ro.twrp.boot 2>/dev/null; getprop ro.recovery.id 2>/dev/null; uname -a' 2>/dev/null | tr -d '\r')
echo "[twrp-flash] device id: $ID_LINE"

# --- discover the boot partition --------------------------------------

# Strategy A: TWRP's /etc/recovery.fstab maps mount points to block
# device nodes. The line for /boot has the right path on Speedy.
BOOT_DEV=$(adb shell '
	if [ -r /etc/recovery.fstab ]; then
		awk "\$1==\"/boot\" {print \$3}" /etc/recovery.fstab | head -1
	fi
' 2>/dev/null | tr -d '\r')

if [ -z "$BOOT_DEV" ]; then
	# Strategy B: TWRP populates by-name links to mmcblkNpM.
	BOOT_DEV=$(adb shell '
		if [ -L /dev/block/platform/msm_sdcc.2/by-name/boot ]; then
			readlink -f /dev/block/platform/msm_sdcc.2/by-name/boot
		elif [ -L /dev/block/bootdevice/by-name/boot ]; then
			readlink -f /dev/block/bootdevice/by-name/boot
		fi
	' 2>/dev/null | tr -d '\r')
fi

if [ -z "$BOOT_DEV" ]; then
	echo "[twrp-flash] couldn't auto-discover the boot partition." >&2
	echo "[twrp-flash] dumping /proc/partitions and you'll need to pick:" >&2
	adb shell cat /proc/partitions
	printf "boot partition device (e.g. /dev/block/mmcblk0p22): "
	read -r BOOT_DEV </dev/tty
fi

echo "[twrp-flash] target: $BOOT_DEV"

# --- size sanity ------------------------------------------------------

# blockdev --getsize64 isn't always present; use /sys/class/block/
NODE_NAME=$(basename "$BOOT_DEV")
PART_BYTES=$(adb shell "cat /sys/class/block/$NODE_NAME/size 2>/dev/null" | tr -d '\r')
if [ -z "$PART_BYTES" ] || ! [ "$PART_BYTES" -gt 0 ] 2>/dev/null; then
	echo "[twrp-flash] couldn't read partition size for $NODE_NAME" >&2
	exit 1
fi
# /sys reports size in 512-byte sectors.
PART_BYTES=$((PART_BYTES * 512))

if [ "$PART_BYTES" -lt $((4 * 1024 * 1024)) ] || \
   [ "$PART_BYTES" -gt $((32 * 1024 * 1024)) ]; then
	echo "[twrp-flash] partition size $PART_BYTES is outside the 4-32 MiB" >&2
	echo "[twrp-flash] sanity window for an HBOOT boot partition. Refusing." >&2
	exit 1
fi
if [ "$IMG_SIZE" -gt "$PART_BYTES" ]; then
	echo "[twrp-flash] image ($IMG_SIZE B) is larger than partition ($PART_BYTES B)" >&2
	exit 1
fi

echo "[twrp-flash] partition size: $PART_BYTES bytes (image fits, $((PART_BYTES - IMG_SIZE)) bytes slack)"

# --- confirm and write -------------------------------------------------

printf "About to dd %s -> %s on the device.  Continue? [y/N] " "$IMG" "$BOOT_DEV"
read -r REPLY </dev/tty
case "$REPLY" in
	y|Y|yes|YES) ;;
	*) echo "[twrp-flash] aborted."; exit 1 ;;
esac

REMOTE_PATH=/tmp/twrp-flash-boot.img
echo "[twrp-flash] pushing image..."
adb push "$IMG" "$REMOTE_PATH"

echo "[twrp-flash] writing partition..."
adb shell "dd if=$REMOTE_PATH of=$BOOT_DEV bs=4096 conv=fsync && sync"

echo "[twrp-flash] verifying readback (first 1 KiB)..."
LOCAL_HEAD=$(head -c 1024 "$IMG" | sha256sum | cut -d' ' -f1)
REMOTE_HEAD=$(adb shell "dd if=$BOOT_DEV bs=1024 count=1 2>/dev/null | sha256sum" | cut -d' ' -f1 | tr -d '\r')
if [ "$LOCAL_HEAD" = "$REMOTE_HEAD" ]; then
	echo "[twrp-flash] header verified."
else
	echo "[twrp-flash] WARNING: header mismatch." >&2
	echo "  local:  $LOCAL_HEAD" >&2
	echo "  remote: $REMOTE_HEAD" >&2
	echo "  proceeding anyway -- check the device manually before relying on this boot." >&2
fi

adb shell "rm -f $REMOTE_PATH"

printf "Reboot to bootloader now? [y/N] "
read -r REPLY </dev/tty
case "$REPLY" in
	y|Y|yes|YES)
		adb reboot bootloader
		echo "[twrp-flash] device rebooting; pick 'BOOT' from HBOOT to run the new image."
		;;
	*)
		echo "[twrp-flash] not rebooting; image is on the boot partition." ;;
esac
