#!/bin/bash
# mk.sh -- unified bring-up build driver for MSM7x30/HTC Speedy.
#
#   mk.sh init    full rebuild: kernel + modules + busybox + drm-test +
#                  rpc-test + cpio + boot.img + modules tgz + per-.ko
#   mk.sh boot    kernel + modules + boot.img + tgz + .ko's
#                  (reuses out/ramdisk-init.xz from a previous init run)
#   mk.sh mod     modules + tgz + .ko's only; no kernel/initramfs build
#
# Outputs (all under out/, tagged):
#   - speedy-boot-<PREFIX>-NN.img       (image)
#   - modules-<PREFIX>-NN.tgz           (modules paired with the image)
#   - modules-<PREFIX>-NN.SS.tgz        (modules-only iteration, SS auto-bumps)
#   - <modname>-<PREFIX>-NN[.SS].ko     (per-module convenience copies)
#
# <PREFIX> derives from the branch suffix (-usb3, -bus, etc).
# NN counts boot.img builds; SS counts modules-only iterations for the
# current image. NN is shared between init/boot; SS is only used by mod
# (a fresh image rebuilds NN+1 and resets SS to "").
#
# Env: ARCH, CROSS_COMPILE, SKIP_KERNEL, SKIP_MODULES, SKIP_HEADERS,
#       SKIP_DRMTEST, SKIP_PACKAGE  (each =1; ignored in some modes)

set -euo pipefail

MODE="${1:-init}"
case "$MODE" in
        init|boot|mod) ;;
        -h|--help|help)
                sed -n 's/^# \?//;3,21p' "$0"; exit 0 ;;
        *)
                echo "mk.sh: unknown mode '$MODE' (init|boot|mod)" >&2
                exit 2 ;;
esac
shift || true

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
[ -f "$ROOT/Makefile" ] && [ -d "$ROOT/arch/arm" ] || {
        echo "mk.sh: failed to locate kernel source root from $HERE" >&2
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
EVDEVWATCH="$INITRAMFS/evdev-watch"
EVDEVWATCH_SRC="$HERE/evdev-watch.c"
GPIOWATCH="$INITRAMFS/gpio-watch"
GPIOWATCH_SRC="$HERE/gpio-watch.c"
KMSGPAGER="$INITRAMFS/kmsg-pager"
KMSGPAGER_SRC="$HERE/kmsg-pager.c"

# ---- TAG derivation -------------------------------------------------------
# PREFIX = branch suffix (-usb3 -> usb3). NN = boot.img counter. SS =
# modules-only sub-counter (only for mode=mod).
#
# init/boot: pick NN as the next free speedy-boot-<PREFIX>-NN.img number,
#            TAG = <PREFIX>-NN, MOD_TAG = <PREFIX>-NN (no sub).
# mod:       use the LATEST existing speedy-boot-<PREFIX>-NN.img as the
#            base (don't increment NN), then bump SS off the last
#            modules-<PREFIX>-NN.SS.tgz. If no image exists at all, fall
#            back to NN=01 SS=01.

branch=$(git -C "$ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "")
case "$branch" in
        linux-msm7x30-6.12.y-*) PREFIX="${branch#linux-msm7x30-6.12.y-}" ;;
        "" | HEAD)              PREFIX="build" ;;
        *)                      PREFIX="$branch" ;;
esac

last_img=$( { ls "$OUT"/speedy-boot-"$PREFIX"-*.img 2>/dev/null || true; } \
            | sed -E "s|.*speedy-boot-${PREFIX}-0*([0-9]+)\.img|\1|" \
            | sort -n | tail -1)

if [ "$MODE" = mod ]; then
        # Number off the existing image (don't increment).
        NN=${last_img:-1}
        last_sub=$( { ls "$OUT"/modules-"$PREFIX"-"$(printf %02d "$NN")".*.tgz 2>/dev/null || true; } \
                    | sed -E "s|.*modules-${PREFIX}-[0-9]+\.0*([0-9]+)\.tgz|\1|" \
                    | sort -n | tail -1)
        SS=$(( ${last_sub:-0} + 1 ))
        IMG_TAG=$(printf "%s-%02d" "$PREFIX" "$NN")
        MOD_TAG=$(printf "%s-%02d.%02d" "$PREFIX" "$NN" "$SS")
else
        NN=$(( ${last_img:-0} + 1 ))
        IMG_TAG=$(printf "%s-%02d" "$PREFIX" "$NN")
        MOD_TAG="$IMG_TAG"
fi

OUT_IMG="$OUT/speedy-boot-$IMG_TAG.img"
MOD_TGZ="$OUT/modules-$MOD_TAG.tgz"

: "${SKIP_KERNEL:=0}"
: "${SKIP_MODULES:=0}"
: "${SKIP_HEADERS:=0}"
: "${SKIP_DRMTEST:=0}"
: "${SKIP_PACKAGE:=0}"

mkdir -p "$INITRAMFS"

# ========================================================================
# Phases
# ========================================================================

phase_busybox() {
        # Built from upstream tarball with CONFIG_STATIC=y + CONFIG_RX=y.
        BBOX_VER=1.37.0
        BBOX_SRC="$OUT/busybox-$BBOX_VER"
        if [ ! -x "$BBOX" ]; then
                echo "[mk] building busybox-$BBOX_VER from source..."
                if [ ! -d "$BBOX_SRC" ]; then
                        tmp=$(mktemp -d)
                        curl -fsSL -o "$tmp/bbox.tar.bz2" \
                                "https://busybox.net/downloads/busybox-${BBOX_VER}.tar.bz2"
                        tar -C "$OUT" -xjf "$tmp/bbox.tar.bz2"
                        rm -rf "$tmp"
                fi
                (
                        cd "$BBOX_SRC"
                        make CROSS_COMPILE="$CROSS_COMPILE" defconfig >/dev/null
                        sed -i 's/^# CONFIG_STATIC is not set$/CONFIG_STATIC=y/' .config
                        sed -i 's/^# CONFIG_RX is not set$/CONFIG_RX=y/' .config
                        sed -i 's/^CONFIG_TC=y/# CONFIG_TC is not set/' .config
                        sed -i 's/^CONFIG_SHA1_HWACCEL=y/# CONFIG_SHA1_HWACCEL is not set/' .config
                        sed -i 's/^CONFIG_SHA256_HWACCEL=y/# CONFIG_SHA256_HWACCEL is not set/' .config
                        make CROSS_COMPILE="$CROSS_COMPILE" \
                             oldconfig </dev/null >/dev/null
                        make -j"$JOBS" CROSS_COMPILE="$CROSS_COMPILE" \
                             busybox >/dev/null
                )
                install -m 0755 "$BBOX_SRC/busybox" "$BBOX"
                "${CROSS_COMPILE}strip" "$BBOX" 2>/dev/null || true
        fi
}

phase_kernel() {
        # Refresh .config from msm7x30_defconfig when the defconfig file is
        # newer (so changes to CONFIG_ values are picked up without a manual
        # "make ARCH=arm msm7x30_defconfig"). For an absent .config, regenerate
        # unconditionally.
        if [ ! -f "$ROOT/.config" ] || \
           [ "$ROOT/arch/arm/configs/msm7x30_defconfig" -nt "$ROOT/.config" ]; then
                echo "[mk] refreshing .config from msm7x30_defconfig..."
                make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" \
                     msm7x30_defconfig >/dev/null
        fi

        if [ "$SKIP_KERNEL" = 0 ]; then
                echo "[mk] zImage + dtb..."
                make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" -j"$JOBS" \
                     zImage qcom/qcom-msm7630-htc-speedy.dtb >/dev/null
        fi
        [ -n "$KERNEL_VER" ] || KERNEL_VER=$(make -s ARCH="$ARCH" kernelrelease)
}

phase_modules() {
        if [ "$SKIP_MODULES" = 0 ]; then
                echo "[mk] modules..."
                make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" -j"$JOBS" \
                     modules >/dev/null
                rm -rf "$MODSTAGE"
                mkdir -p "$MODSTAGE"
                make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" \
                     INSTALL_MOD_PATH="$MODSTAGE" modules_install >/dev/null

                rm -f "$MODSTAGE/lib/modules/$KERNEL_VER/build"
                rm -f "$MODSTAGE/lib/modules/$KERNEL_VER/kernel/drivers/char/hw_random/rng-core.ko"
                find "$MODSTAGE" -name '*.ko' -print0 \
                        | xargs -0 --no-run-if-empty \
                          "${CROSS_COMPILE}strip" --strip-unneeded --strip-debug

                (cd "$MODSTAGE/lib/modules/$KERNEL_VER" && \
                 rm -f modules.symbols modules.symbols.bin \
                       modules.alias modules.alias.bin \
                       modules.builtin modules.builtin.bin modules.builtin.modinfo \
                       modules.builtin.alias.bin \
                       modules.devname modules.softdep modules.weakdep modules.order)
        fi
}

phase_headers() {
        if [ "$SKIP_HEADERS" = 0 ]; then
                echo "[mk] headers_install..."
                rm -rf "$HDRS"
                make ARCH="$ARCH" INSTALL_HDR_PATH="$HDRS" \
                     headers_install >/dev/null
        fi
}

phase_drmtest() {
        if [ "$SKIP_DRMTEST" = 0 ] && [ -f "$DRMTEST_SRC" ]; then
                echo "[mk] drm-test..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -I"$HDRS/include" \
                        -o "$DRMTEST" "$DRMTEST_SRC"
                "${CROSS_COMPILE}strip" "$DRMTEST"
        fi
        if [ -f "$RPCTEST_SRC" ]; then
                echo "[mk] rpc-test..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -I"$HDRS/include" \
                        -o "$RPCTEST" "$RPCTEST_SRC"
                "${CROSS_COMPILE}strip" "$RPCTEST"
        fi
        if [ -f "$EVDEVWATCH_SRC" ]; then
                echo "[mk] evdev-watch..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -I"$HDRS/include" \
                        -o "$EVDEVWATCH" "$EVDEVWATCH_SRC"
                "${CROSS_COMPILE}strip" "$EVDEVWATCH"
        fi
        if [ -f "$GPIOWATCH_SRC" ]; then
                echo "[mk] gpio-watch..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -I"$HDRS/include" \
                        -o "$GPIOWATCH" "$GPIOWATCH_SRC"
                "${CROSS_COMPILE}strip" "$GPIOWATCH"
        fi
        if [ -f "$KMSGPAGER_SRC" ]; then
                echo "[mk] kmsg-pager..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -I"$HDRS/include" \
                        -o "$KMSGPAGER" "$KMSGPAGER_SRC"
                "${CROSS_COMPILE}strip" "$KMSGPAGER"
        fi
}

phase_initramfs_files() {
        echo "[mk] writing initramfs userspace config..."
        mkdir -p "$INITRAMFS/etc"

        cat > "$INITRAMFS/init.sh" <<'INIT_EOF'
#!/bin/busybox sh
# Minimal: mount the pseudo-fs's, exec busybox init. Applet symlinks are
# baked into the cpio archive (see initramfs.list emission below).
busybox mount -t proc     proc /proc
busybox mount -t sysfs    sys  /sys
busybox mount -t devtmpfs dev  /dev 2>/dev/null || true
busybox mount -t tmpfs    tmp  /tmp
busybox echo "init.sh: about to exec /sbin/init" > /dev/kmsg 2>/dev/null
exec /sbin/init
INIT_EOF
        chmod +x "$INITRAMFS/init.sh"

        cat > "$INITRAMFS/etc/inittab" <<'INITTAB_EOF'
# askfirst on ttyGS0 (USB CDC-ACM); tty1 runs kmsg-pager on respawn so
# the panel always has a paged, follow-the-tail view of /dev/kmsg --
# vol-up/down emit plain PgUp/PgDn via speedy-page-keys for paging.
# fbcon's softback was removed upstream in 5.10 so Shift+PgUp no-ops;
# the userspace pager replaces it and also keeps streaming new printks.
::sysinit:/etc/init.d/rcS
ttyGS0::askfirst:-/bin/sh
tty1::respawn:/bin/kmsg-pager
::ctrlaltdel:/sbin/reboot
::shutdown:/bin/umount -a -r
INITTAB_EOF

        cat > "$INITRAMFS/etc/rcS" <<'RCS_EOF'
#!/bin/sh
mount -t proc     proc /proc     2>/dev/null
mount -t sysfs    sys  /sys      2>/dev/null
mount -t devtmpfs dev  /dev      2>/dev/null
mount -t tmpfs    tmp  /tmp      2>/dev/null
# Modules that bring up additional input devices. matrix_keypad is =m
# because it races pm8058_gpio during the deferred-probe pass when
# fw_devlink=off (phase-2 hwspinlock work will let us turn it back on
# and make this =y instead).
modprobe matrix_keypad 2>/dev/null
RCS_EOF
        chmod +x "$INITRAMFS/etc/rcS"

        cat > "$INITRAMFS/initramfs.list" <<INITLIST_EOF
dir /dev 0755 0 0
dir /proc 0755 0 0
dir /sys 0755 0 0
dir /tmp 1777 0 0
dir /bin 0755 0 0
dir /sbin 0755 0 0
dir /etc 0755 0 0
dir /etc/init.d 0755 0 0
dir /root 0700 0 0
file /bin/busybox $INITRAMFS/busybox 0755 0 0
file /bin/drm-test $INITRAMFS/drm-test 0755 0 0
file /bin/rpc-test $INITRAMFS/rpc-test 0755 0 0
file /bin/evdev-watch $INITRAMFS/evdev-watch 0755 0 0
file /bin/gpio-watch $INITRAMFS/gpio-watch 0755 0 0
file /bin/kmsg-pager $INITRAMFS/kmsg-pager 0755 0 0
file /bin/reboot-to $HERE/reboot-to.sh 0755 0 0
file /etc/inittab $INITRAMFS/etc/inittab 0644 0 0
file /etc/init.d/rcS $INITRAMFS/etc/rcS 0755 0 0
slink /sbin/init     /bin/busybox 0755 0 0
slink /bin/sh        /bin/busybox 0755 0 0
slink /sbin/modprobe /bin/busybox 0755 0 0
slink /sbin/insmod   /bin/busybox 0755 0 0
slink /sbin/rmmod    /bin/busybox 0755 0 0
slink /sbin/lsmod    /bin/busybox 0755 0 0
slink /sbin/modinfo  /bin/busybox 0755 0 0
slink /sbin/depmod   /bin/busybox 0755 0 0
slink /bin/mount     /bin/busybox 0755 0 0
slink /bin/umount    /bin/busybox 0755 0 0
slink /bin/cat       /bin/busybox 0755 0 0
slink /bin/rx        /bin/busybox 0755 0 0
slink /bin/echo      /bin/busybox 0755 0 0
slink /bin/ls        /bin/busybox 0755 0 0
slink /bin/mkdir     /bin/busybox 0755 0 0
slink /bin/chmod     /bin/busybox 0755 0 0
slink /bin/dmesg     /bin/busybox 0755 0 0
slink /bin/which     /bin/busybox 0755 0 0
slink /bin/ln        /bin/busybox 0755 0 0
slink /sbin/reboot   /bin/busybox 0755 0 0
slink /sbin/mdev     /bin/busybox 0755 0 0
file /init $INITRAMFS/init.sh 0755 0 0
INITLIST_EOF

        # Bake one /bin/<applet> symlink for every busybox applet not
        # already explicitly listed above.
        busybox_explicit=$(awk '/^slink \/bin\/|^slink \/sbin\// {sub(/^slink /, ""); split($1, a, "/"); print a[length(a)]}' "$INITRAMFS/initramfs.list" | sort -u)
        "$BBOX" --list 2>/dev/null | while read -r applet; do
                case " $busybox_explicit " in
                        *" $applet "*) continue ;;
                esac
                printf 'slink /bin/%s /bin/busybox 0755 0 0\n' "$applet"
        done >> "$INITRAMFS/initramfs.list"
}

phase_package_image() {
        if [ "$SKIP_PACKAGE" = 0 ]; then
                echo "[mk] packaging $OUT_IMG..."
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
}

phase_package_image_reuse() {
        # Like phase_package_image but reuses the existing ramdisk.
        if [ ! -f "$OUT/ramdisk-init.xz" ]; then
                echo "mk.sh: $OUT/ramdisk-init.xz not found -- run 'mk.sh init' first" >&2
                exit 1
        fi
        echo "[mk] packaging $OUT_IMG (reusing ramdisk-init.xz)..."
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
}

phase_stage_modules() {
        if [ -d "$MODSTAGE/lib/modules" ]; then
                find "$MODSTAGE/lib/modules" -name '*.ko' -print | \
                while read -r ko; do
                        base=$(basename "$ko" .ko)
                        cp -f "$ko" "$OUT/${base}-${MOD_TAG}.ko"
                done
                tar -C "$MODSTAGE/lib/modules" -czf "$MOD_TGZ" "$KERNEL_VER"
                echo "[mk] modules tgz: $MOD_TGZ"
        fi
}

# ========================================================================
# Mode dispatch
# ========================================================================

case "$MODE" in
        init)
                phase_busybox
                phase_kernel
                phase_modules
                phase_headers
                phase_drmtest
                phase_initramfs_files
                phase_package_image
                phase_stage_modules
                echo "[mk] done. fastboot boot $OUT_IMG"
                ;;
        boot)
                phase_kernel
                phase_modules
                # Rebake the cpio: kernel version is in the modules tree
                # path (/lib/modules/$KERNEL_VER), so when the kernel
                # changes the cpio's old /lib/modules tree no longer
                # matches and modprobe on the device fails. phase_drmtest
                # + phase_initramfs_files are cheap and let evdev-watch /
                # other helpers land too without needing "mk.sh init".
                phase_drmtest
                phase_initramfs_files
                phase_package_image
                phase_stage_modules
                echo "[mk] done. fastboot boot $OUT_IMG"
                ;;
        mod)
                phase_kernel    # Need KERNEL_VER even in mod mode.
                phase_modules
                phase_stage_modules
                echo "[mk] done. modules tagged $MOD_TAG (image base: $IMG_TAG)"
                ;;
esac
