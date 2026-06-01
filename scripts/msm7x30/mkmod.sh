#!/bin/bash
# mkmod.sh -- fastest iteration: rebuild modules only, package as tgz +
# stage per-module .ko in out/. No kernel build, no boot.img, no
# initramfs rebuild.
#
# Use this when iterating on a modular driver (e.g. drm/tiny/msm7x30_mddi)
# and you can keep running the same boot.img + ramdisk you already have on
# the device -- just sx the new modules tgz over and re-insmod.
#
# Outputs (all under out/, retagged from the current branch):
#   - out/<modname>-<TAG>.ko   one per modular .ko under modstaging
#   - out/modules-<TAG>.tgz    tarball of the full modstaging tree
#
# Env: ARCH, CROSS_COMPILE
#
# Pairs with mkboot.sh (kernel+modules+image) and mkinit.sh (full rebuild).

set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
[ -f "$ROOT/Makefile" ] && [ -d "$ROOT/arch/arm" ] || {
        echo "mkmod.sh: failed to locate kernel source root from $HERE" >&2
        exit 1
}

cd "$ROOT"

: "${ARCH:=arm}"
: "${CROSS_COMPILE:=arm-linux-gnueabi-}"

JOBS=$(nproc)

OUT="$ROOT/out"
MODSTAGE="$OUT/modstaging"

# ---- TAG derivation (mirrors mkboot.sh / mkinit.sh) -----------------------
TAG="${1:-}"
if [ -z "$TAG" ]; then
        branch=$(git -C "$ROOT" rev-parse --abbrev-ref HEAD 2>/dev/null || echo "")
        case "$branch" in
                linux-msm7x30-6.12.y-*) PREFIX="${branch#linux-msm7x30-6.12.y-}" ;;
                "" | HEAD)              PREFIX="build" ;;
                *)                      PREFIX="$branch" ;;
        esac
        # Number off the modules-<PREFIX>-NN.tgz files so the tag still
        # increments even if no matching boot.img exists (mkmod is the
        # only artifact this run).
        last=$( { ls "$OUT"/modules-"$PREFIX"-*.tgz 2>/dev/null || true; } \
               | sed -E "s|.*modules-${PREFIX}-0*([0-9]+)\.tgz|\1|" \
               | sort -n | tail -1)
        next=$(( ${last:-0} + 1 ))
        TAG=$(printf "%s-%02d" "$PREFIX" "$next")
fi
MOD_TGZ="$OUT/modules-$TAG.tgz"

# ---- modules: build + restage --------------------------------------------

echo "[mkmod] modules..."
make ARCH="$ARCH" CROSS_COMPILE="$CROSS_COMPILE" -j"$JOBS" modules >/dev/null
KERNEL_VER=$(make -s ARCH="$ARCH" kernelrelease)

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

# ---- stage per-module .ko + tarball --------------------------------------

if [ -d "$MODSTAGE/lib/modules" ]; then
        find "$MODSTAGE/lib/modules" -name '*.ko' -print | while read -r ko; do
                base=$(basename "$ko" .ko)
                cp -f "$ko" "$OUT/${base}-${TAG}.ko"
                echo "[mkmod] staged $OUT/${base}-${TAG}.ko"
        done
        tar -C "$MODSTAGE/lib/modules" -czf "$MOD_TGZ" "$KERNEL_VER"
        echo "[mkmod] modules tgz: $MOD_TGZ"
fi

echo "[mkmod] done."
