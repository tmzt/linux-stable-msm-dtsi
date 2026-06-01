#!/bin/bash
# mkinit.sh -- regenerate every artifact under out/ for HTC Speedy MSM7x30
# bring-up testing.
#
# Committed inputs (in this directory):
#   - drm-test.c                       (DRM modesetter test tool source)
#   - mkinit.sh                        (this script -- userspace config is
#                                       heredoc-inlined below for inittab,
#                                       rcS, passwd, group, issue, init.sh,
#                                       initramfs.list)
#
# Generated outputs (all under out/, regenerable, NOT committed):
#   - out/headers/                     (kernel UAPI headers; `make headers_install`)
#   - out/modstaging/                  (`make modules_install` tree, stripped + trimmed)
#   - out/initramfs/busybox            (busybox-static armel, downloaded from Debian)
#   - out/initramfs/drm-test           (compiled, stripped, static-linked ARM)
#   - out/initramfs/{init.sh,etc/*,initramfs.list}   (heredoc-generated each run)
#   - out/zImage-dtb, out/ramdisk-init.xz
#   - out/speedy-boot-<tag>.img        (Android boot.img for fastboot boot)
#
# Usage: scripts/msm7x30/mkinit.sh [tag]
# Env: ARCH, CROSS_COMPILE, SKIP_KERNEL, SKIP_MODULES, SKIP_HEADERS,
#      SKIP_DRMTEST, SKIP_PACKAGE  (each =1 to skip the named phase)
#
# Sibling: scripts/msm7x30/usb_debug.sh (pre-existing USB diagnostic helper)

set -euo pipefail

# Script lives at scripts/msm7x30/, two levels deep from kernel root.
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
[ -f "$ROOT/Makefile" ] && [ -d "$ROOT/arch/arm" ] || {
        echo "mkinit.sh: failed to locate kernel source root from $HERE" >&2
        exit 1
}
cd "$ROOT"

: "${ARCH:=arm}"
: "${CROSS_COMPILE:=arm-linux-gnueabi-}"
: "${KERNEL_VER:=}"
JOBS=$(nproc)

OUT="$ROOT/out"
INITRAMFS="$OUT/initramfs"
MODSTAGE="$OUT/modstaging"
HDRS="$OUT/headers"
BBOX="$INITRAMFS/busybox"
DRMTEST="$INITRAMFS/drm-test"
DRMTEST_SRC="$HERE/drm-test.c"
RPCTEST="$INITRAMFS/rpc-test"
RPCTEST_SRC="$HERE/rpc-test.c"

TAG="${1:-}"
if [ -z "$TAG" ]; then
        # Derive the prefix from the current git branch's trailing suffix.
        # linux-msm7x30-6.12.y-bus      -> bus
        # linux-msm7x30-6.12.y-usb-mddi -> usb-mddi
        # detached HEAD / other         -> "build"
        branch=$(git -C "$ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "")
        case "$branch" in
                linux-msm7x30-6.12.y-*) PREFIX="${branch#linux-msm7x30-6.12.y-}" ;;
                "" | HEAD)              PREFIX="build" ;;
                *)                      PREFIX="$branch" ;;
        esac
        # `ls glob` exits 2 when nothing matches; under -e/pipefail that
        # aborts the build before we ever start. Discard the non-zero so
        # the first-build-on-this-branch case quietly yields last="".
        last=$( { ls "$OUT"/speedy-boot-"$PREFIX"-*.img 2>/dev/null || true; } \
               | sed -E "s|.*speedy-boot-${PREFIX}-0*([0-9]+)\.img|\1|" \
               | sort -n | tail -1)
        next=$(( ${last:-0} + 1 ))
        TAG=$(printf "%s-%02d" "$PREFIX" "$next")
fi
OUT_IMG="$OUT/speedy-boot-$TAG.img"

: "${SKIP_KERNEL:=0}"
: "${SKIP_MODULES:=0}"
: "${SKIP_HEADERS:=0}"
: "${SKIP_DRMTEST:=0}"
: "${SKIP_PACKAGE:=0}"

mkdir -p "$INITRAMFS"

# ---- busybox (downloaded once) ---------------------------------------------

if [ ! -x "$BBOX" ]; then
        echo "[bringup] fetching busybox-static armel..."
        tmp=$(mktemp -d)
        curl -fsSL -o "$tmp/bbox.deb" \
                http://ftp.debian.org/debian/pool/main/b/busybox/busybox-static_1.37.0-6+b8_armel.deb
        dpkg-deb -x "$tmp/bbox.deb" "$tmp/ex"
        install -m 0755 "$tmp/ex/usr/bin/busybox" "$BBOX"
        rm -rf "$tmp"
fi

# ---- kernel + dtb ----------------------------------------------------------

if [ "$SKIP_KERNEL" = 0 ]; then
        echo "[bringup] zImage + dtb..."
        make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" -j"$JOBS" \
             zImage qcom/qcom-msm7630-htc-speedy.dtb >/dev/null
fi
[ -n "$KERNEL_VER" ] || KERNEL_VER=$(make -s ARCH="$ARCH" kernelrelease)

# ---- modules (modstaging) --------------------------------------------------

if [ "$SKIP_MODULES" = 0 ]; then
        echo "[bringup] modules..."
        make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" -j"$JOBS" modules >/dev/null
        rm -rf "$MODSTAGE"
        mkdir -p "$MODSTAGE"
        make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" \
             INSTALL_MOD_PATH="$MODSTAGE" modules_install >/dev/null

        rm -f "$MODSTAGE/lib/modules/$KERNEL_VER/build"
        rm -f "$MODSTAGE/lib/modules/$KERNEL_VER/kernel/drivers/char/hw_random/rng-core.ko"
        # xargs --no-run-if-empty avoids invoking strip without arguments
        # (which under `set -e -o pipefail` aborts the build) when the
        # kernel is configured with no =m modules.
        find "$MODSTAGE" -name '*.ko' -print0 \
                | xargs -0 --no-run-if-empty \
                  "${CROSS_COMPILE}strip" --strip-unneeded --strip-debug

        cd "$MODSTAGE/lib/modules/$KERNEL_VER"
        rm -f modules.symbols modules.symbols.bin \
              modules.alias modules.alias.bin \
              modules.builtin modules.builtin.bin modules.builtin.modinfo \
              modules.builtin.alias.bin \
              modules.devname modules.softdep modules.weakdep modules.order
        cd "$ROOT"
        depmod -b "$MODSTAGE" "$KERNEL_VER" >/dev/null 2>&1 || true
fi

# ---- UAPI headers ----------------------------------------------------------

if [ "$SKIP_HEADERS" = 0 ]; then
        echo "[bringup] headers_install..."
        rm -rf "$HDRS"
        make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" \
             INSTALL_HDR_PATH="$HDRS" headers_install >/dev/null
fi

# ---- drm-test --------------------------------------------------------------

if [ "$SKIP_DRMTEST" = 0 ] && [ -f "$DRMTEST_SRC" ]; then
        echo "[bringup] drm-test..."
        "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                -I"$HDRS/include" \
                -o "$DRMTEST" "$DRMTEST_SRC"
        "${CROSS_COMPILE}strip" "$DRMTEST"
fi

# ---- rpc-test (AF_QCONCRPC RPC tester) -------------------------------------

if [ -f "$RPCTEST_SRC" ]; then
        echo "[bringup] rpc-test..."
        "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                -I"$HDRS/include" \
                -o "$RPCTEST" "$RPCTEST_SRC"
        "${CROSS_COMPILE}strip" "$RPCTEST"
fi

# ---- userspace config (heredoc-generated each run) -------------------------

echo "[bringup] writing initramfs userspace config..."
mkdir -p "$INITRAMFS/etc"

cat > "$INITRAMFS/init.sh" <<'INIT_EOF'
#!/bin/busybox sh
# Minimal: mount the pseudo-fs's, exec busybox init. Everything else is
# pre-staged in the cpio (/etc/inittab, /etc/init.d/rcS, /etc/passwd,
# /etc/group, /etc/issue, applet symlinks).
busybox mount -t proc     proc /proc
busybox mount -t sysfs    sys  /sys
busybox mount -t devtmpfs dev  /dev 2>/dev/null || true
busybox mount -t tmpfs    tmp  /tmp
busybox echo "init.sh: about to exec /sbin/init" > /dev/kmsg 2>/dev/null
exec /sbin/init
INIT_EOF
chmod +x "$INITRAMFS/init.sh"

cat > "$INITRAMFS/etc/inittab" <<'INITTAB_EOF'
::sysinit:/etc/init.d/rcS
# askfirst: print a prompt on ttyGS0 and wait for the host to press Enter,
# then exec the shell directly. No getty, no login -- bring-up only.
# Leading '-' on the command makes it a login shell (reads /etc/profile
# if present, sets $HOME, etc.).
ttyGS0::askfirst:-/bin/sh
ttyGS0::ctrlaltdel:/sbin/reboot
::shutdown:/bin/umount -a -r
INITTAB_EOF

cat > "$INITRAMFS/etc/rcS" <<'RCS_EOF'
#!/bin/sh
# mdev -s intentionally NOT run: CONFIG_DEVTMPFS_MOUNT=y has the kernel
# auto-populate /dev as devices register; the /sys walk that mdev -s does
# is just slow boot-time fat.
hostname speedy
echo 5 > /proc/sys/kernel/printk
RCS_EOF
chmod +x "$INITRAMFS/etc/rcS"

# /etc/passwd, /etc/group, /etc/issue intentionally omitted -- askfirst
# in inittab skips getty + login entirely, so none of them are read. Adding
# them back is a one-line change if we ever want a proper login path.

cat > "$INITRAMFS/initramfs.list" <<INITLIST_EOF
dir /dev 0755 0 0
nod /dev/console 0600 0 0 c 5 1
nod /dev/null 0666 0 0 c 1 3
dir /proc 0755 0 0
dir /sys 0755 0 0
dir /bin 0755 0 0
dir /sbin 0755 0 0
dir /etc 0755 0 0
dir /etc/init.d 0755 0 0
dir /root 0700 0 0
dir /tmp 1777 0 0
file /bin/busybox $INITRAMFS/busybox 0755 0 0
file /bin/drm-test $INITRAMFS/drm-test 0755 0 0
file /bin/rpc-test $INITRAMFS/rpc-test 0755 0 0
file /etc/inittab $INITRAMFS/etc/inittab 0644 0 0
file /etc/init.d/rcS $INITRAMFS/etc/rcS 0755 0 0
slink /sbin/init     /bin/busybox 0755 0 0
slink /bin/sh        /bin/busybox 0755 0 0
slink /sbin/modprobe /bin/busybox 0755 0 0
slink /sbin/insmod   /bin/busybox 0755 0 0
slink /sbin/rmmod    /bin/busybox 0755 0 0
slink /sbin/lsmod    /bin/busybox 0755 0 0
slink /bin/mount     /bin/busybox 0755 0 0
slink /bin/umount    /bin/busybox 0755 0 0
slink /bin/cat       /bin/busybox 0755 0 0
slink /bin/echo      /bin/busybox 0755 0 0
slink /bin/ls        /bin/busybox 0755 0 0
slink /bin/mkdir     /bin/busybox 0755 0 0
slink /bin/chmod     /bin/busybox 0755 0 0
slink /bin/dmesg     /bin/busybox 0755 0 0
slink /sbin/reboot   /bin/busybox 0755 0 0
slink /sbin/mdev     /bin/busybox 0755 0 0
file /init $INITRAMFS/init.sh 0755 0 0
INITLIST_EOF

# ---- cpio + xz + mkbootimg ------------------------------------------------

if [ "$SKIP_PACKAGE" = 0 ]; then
        echo "[bringup] packaging $OUT_IMG..."
        tmpcpio=$(mktemp)
        "$ROOT/usr/gen_initramfs.sh" -o "$tmpcpio" -u squash -g squash \
                "$INITRAMFS/initramfs.list" "$MODSTAGE" >/dev/null
        xz -9e --check=crc32 --lzma2=preset=9e,dict=1MiB -f "$tmpcpio"
        mv "$tmpcpio.xz" "$OUT/ramdisk-init.xz"

        cat arch/arm/boot/zImage \
            arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb \
            > "$OUT/zImage-dtb"

        mkbootimg --kernel "$OUT/zImage-dtb" \
                  --ramdisk "$OUT/ramdisk-init.xz" \
                  --base 0x04000000 \
                  --kernel_offset 0x00008000 \
                  --ramdisk_offset 0x01000000 \
                  --tags_offset 0x00000100 \
                  --pagesize 2048 \
                  -o "$OUT_IMG"
fi

ls -la "$OUT_IMG" "$OUT/ramdisk-init.xz" 2>/dev/null || true
echo
echo "[bringup] done. fastboot boot $OUT_IMG"
