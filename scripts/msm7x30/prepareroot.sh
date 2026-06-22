#!/bin/sh
# prepareroot [<root-device>]
#
# Mount the eMMC rootfs partition at /mnt/root and bind /dev, /sys, /proc
# from the initramfs into it. After this you can `chroot /mnt/root /bin/sh`
# to poke around in the on-disk userspace without pivoting (PID 1 stays
# as the initramfs shell, so you can back out cleanly).
#
# Pair with `pivot` when you want the full handoff: `prepareroot` first
# to verify the rootfs mounts/binds cleanly, then `pivot` for switch_root.

ROOTDEV="${1:-/dev/mmcblk0p26}"

if [ ! -b "$ROOTDEV" ]; then
        echo "prepareroot: $ROOTDEV is not a block device" >&2
        echo "prepareroot: visible block devs:" >&2
        ls /dev/mmcblk* 2>/dev/null >&2 || true
        exit 1
fi

mkdir -p /mnt/root
if ! mount "$ROOTDEV" /mnt/root; then
        echo "prepareroot: mount $ROOTDEV /mnt/root failed" >&2
        exit 1
fi

for fs in dev sys proc; do
        if ! mount --bind "/$fs" "/mnt/root/$fs"; then
                echo "prepareroot: bind /$fs -> /mnt/root/$fs failed" >&2
        fi
done

echo "prepareroot: $ROOTDEV mounted on /mnt/root with dev/sys/proc binds"
echo "prepareroot: chroot /mnt/root /bin/bash    # to enter"
