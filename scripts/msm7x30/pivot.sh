#!/bin/sh
# pivot <root-device>
#
# Mount a block device as the new root and switch_root into it.
# Loads only the filesystem modules needed for the mount (ext4 + its
# crc32c dependency) -- the bus/driver modules (brcmfmac, armmmci, ...)
# are NOT touched. Run those manually BEFORE invoking pivot, e.g.:
#
#   speedy# modprobe brcmfmac
#   speedy# modprobe armmmci
#   speedy# pivot /dev/mmcblk0p1
#
# Sequence:
#   1. modprobe crc32c (ext4 dependency, must load first).
#   2. modprobe ext4.
#   3. Wait up to 15 s for <root-device> to appear.
#   4. Mount it read-only on /mnt/root.
#   5. Move /dev /proc /sys into the new root.
#   6. switch_root into /sbin/init on the new root.
#
# If <root-device> doesn't appear or mount fails, the script exits
# with non-zero and leaves you back at the shell.

set -u

ROOTDEV="${1:-}"
if [ -z "$ROOTDEV" ]; then
        echo "usage: pivot <root-device>     # e.g. pivot /dev/mmcblk0p1" >&2
        exit 2
fi

# Filesystem modules for the mount. crc32c must load first because ext4
# uses it for metadata checksums and won't load cleanly otherwise.
echo "pivot: modprobe crc32c"
modprobe crc32c || echo "pivot: warning: modprobe crc32c returned non-zero"
echo "pivot: modprobe ext4"
modprobe ext4 || echo "pivot: warning: modprobe ext4 returned non-zero"

# Wait for the root device to appear. mmci enumeration runs async after
# its modprobe completes; eMMC partitions take a moment to show up.
echo "pivot: waiting up to 15 s for $ROOTDEV ..."
i=0
while [ $i -lt 15 ]; do
        if [ -b "$ROOTDEV" ]; then
                break
        fi
        sleep 1
        i=$((i + 1))
done

if [ ! -b "$ROOTDEV" ]; then
        echo "pivot: $ROOTDEV did not appear after 15 s" >&2
        echo "pivot: visible block devices:" >&2
        ls -la /dev/mmcblk* /dev/sd* 2>/dev/null >&2 || true
        exit 1
fi

echo "pivot: mounting $ROOTDEV read-only on /mnt/root"
mkdir -p /mnt/root
if ! mount -o ro "$ROOTDEV" /mnt/root; then
        echo "pivot: mount $ROOTDEV failed" >&2
        exit 1
fi

# Move pseudo-fs's so the new init sees them already mounted.
mount --move /dev  /mnt/root/dev  2>/dev/null || true
mount --move /proc /mnt/root/proc 2>/dev/null || true
mount --move /sys  /mnt/root/sys  2>/dev/null || true

echo "pivot: switch_root -> $ROOTDEV /sbin/init"
exec switch_root /mnt/root /sbin/init
