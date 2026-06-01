#!/bin/bash
# mkboot.sh -- fast iteration: rebuild kernel + modules, repackage the
# boot.img using the EXISTING out/ramdisk-init.xz from a prior mkinit.sh
# run, and tarball the modules tree.
#
# Use this when you're iterating on kernel C code (driver / DRM / qconcrpc)
# and don't need to regenerate the busybox initramfs / drm-test / rpc-test.
# A full mkinit.sh run takes ~30 s of which ~5 s is the initramfs phase;
# mkboot.sh skips that and most of the userspace build.
#
# Outputs (all under out/, all retagged from the current branch):
#   - out/zImage-dtb
#   - out/speedy-boot-<TAG>.img
#   - out/<modname>-<TAG>.ko  -- one per modular .ko under modstaging
#   - out/modules-<TAG>.tgz   -- tarball of the full modstaging tree
#
# Env: ARCH, CROSS_COMPILE, SKIP_KERNEL, SKIP_MODULES
#       (each =1 to skip the named phase; ramdisk is ALWAYS reused)
#
# Refuses to run if out/ramdisk-init.xz doesn't exist -- run mkinit.sh
# at least once first.

set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
[ -f "$ROOT/Makefile" ] && [ -d "$ROOT/arch/arm" ] || {
        echo "mkboot.sh: failed to locate kernel source root from $HERE" >&2
        exit 1
}

cd "$ROOT"

: "${ARCH:=arm}"
: "${CROSS_COMPILE:=arm-linux-gnueabi-}"
: "${SKIP_KERNEL:=0}"
: "${SKIP_MODULES:=0}"

JOBS=$(nproc)

OUT="$ROOT/out"
MODSTAGE="$OUT/modstaging"
RAMDISK="$OUT/ramdisk-init.xz"

if [ ! -f "$RAMDISK" ]; then
        echo "mkboot.sh: $RAMDISK not found -- run scripts/msm7x30/mkinit.sh first" >&2
        exit 1
fi

# ---- TAG derivation (branch-suffix + auto-increment) ----------------------
# Mirrors mkinit.sh so out/ artifacts collate together.
TAG="${1:-}"
if [ -z "$TAG" ]; then
        branch=$(git -C "$ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "")
        case "$branch" in
                linux-msm7x30-6.12.y-*) PREFIX="${branch#linux-msm7x30-6.12.y-}" ;;
                "" | HEAD)              PREFIX="build" ;;
                *)                      PREFIX="$branch" ;;
        esac
        last=$( { ls "$OUT"/speedy-boot-"$PREFIX"-*.img 2>/dev/null || true; } \
               | sed -E "s|.*speedy-boot-${PREFIX}-0*([0-9]+)\.img|\1|" \
               | sort -n | tail -1)
        next=$(( ${last:-0} + 1 ))
        TAG=$(printf "%s-%02d" "$PREFIX" "$next")
fi
OUT_IMG="$OUT/speedy-boot-$TAG.img"
MOD_TGZ="$OUT/modules-$TAG.tgz"

# ---- kernel + dtb ---------------------------------------------------------

if [ "$SKIP_KERNEL" = 0 ]; then
        echo "[mkboot] zImage + dtb..."
        make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" -j"$JOBS" \
             zImage qcom/qcom-msm7630-htc-speedy.dtb >/dev/null
fi
KERNEL_VER=$(make -s ARCH="$ARCH" kernelrelease)

# ---- modules -- rebuild + restage -----------------------------------------

if [ "$SKIP_MODULES" = 0 ]; then
        echo "[mkboot] modules..."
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

# ---- package boot.img using existing ramdisk -------------------------------

echo "[mkboot] packaging $OUT_IMG (reusing $RAMDISK)..."

cat arch/arm/boot/zImage \
    arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb \
    > "$OUT/zImage-dtb"

mkbootimg --kernel "$OUT/zImage-dtb" \
          --ramdisk "$RAMDISK" \
          --base 0x04000000 \
          --kernel_offset 0x00008000 \
          --ramdisk_offset 0x01000000 \
          --tags_offset 0x00000100 \
          --pagesize 2048 \
          -o "$OUT_IMG"

# ---- stage per-module .ko + tarball ----------------------------------------

if [ -d "$MODSTAGE/lib/modules" ]; then
        find "$MODSTAGE/lib/modules" -name '*.ko' -print | while read -r ko; do
                base=$(basename "$ko" .ko)
                cp -f "$ko" "$OUT/${base}-${TAG}.ko"
        done
        tar -C "$MODSTAGE/lib/modules" -czf "$MOD_TGZ" "$KERNEL_VER"
        echo "[mkboot] modules tgz: $MOD_TGZ"
fi

echo "[mkboot] done."
echo "  fastboot boot $OUT_IMG"
echo "  modules: $MOD_TGZ (+ per-module .ko's tagged -$TAG)"
