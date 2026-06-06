#!/bin/bash
# mk.sh -- unified bring-up build driver for MSM7x30/HTC Speedy.
#
#   mk.sh init      full rebuild: kernel + modules + busybox + drm-test +
#                    rpc-test + cpio + boot.img + modules tgz + per-.ko
#   mk.sh boot      kernel + modules + boot.img + tgz + .ko's
#                    (reuses out/ramdisk-init.xz from a previous init run)
#   mk.sh boot-min  stripped boot.img sized to fit Speedy's 4 MiB /boot
#                    (mmcblk0p22). Drops dropbear/drm-test/rpc-test/
#                    evdev-watch/gpio-watch/kmsg-pager/init-mmc-root;
#                    /init drops to /bin/sh on the console. For warm-
#                    clock SDC2/eMMC bring-up via flash-via-twrp.sh.
#                    Output: out/speedy-boot-min-<PREFIX>-NN.img
#   mk.sh mod       modules + tgz + .ko's only; no kernel/initramfs build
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
        init|boot|mod|boot-min) ;;
        -h|--help|help)
                sed -n 's/^# \?//;3,23p' "$0"; exit 0 ;;
        *)
                echo "mk.sh: unknown mode '$MODE' (init|boot|mod|boot-min)" >&2
                exit 2 ;;
esac
shift || true

# boot-min: stripped initramfs sized to fit Speedy's 4 MiB /boot (p22).
# No dropbear, no drm-test, no rpc-test, no evdev-watch, no gpio-watch,
# no kmsg-pager, no init-mmc-root, no SSH keys. Just busybox + msm7x30
# modules + a minimal /init that mounts pseudo-fs's and execs /bin/sh
# on the console. Image emitted as speedy-boot-min-<PREFIX>-NN.img to
# avoid colliding with the full-build counter.
if [ "$MODE" = boot-min ]; then
        MIN=1
else
        MIN=0
fi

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
DROPBEARMULTI="$INITRAMFS/dropbearmulti"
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

if [ "$MIN" = 1 ]; then
        OUT_IMG="$OUT/speedy-boot-min-$IMG_TAG.img"
else
        OUT_IMG="$OUT/speedy-boot-$IMG_TAG.img"
fi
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

phase_dropbear() {
        # Static cross-built dropbear in busybox-style multi-call mode.
        # PROGRAMS list compiled into a single dropbearmulti binary; the
        # initramfs.list applet-links it as /sbin/dropbear,
        # /sbin/dropbearkey, /sbin/dbclient (the SSH client), /sbin/ssh
        # (alias for dbclient), /usr/bin/scp, etc. -- so we ship one
        # ~1.5 MB binary instead of 4 separate ones at ~1 MB each.
        DB_VER=2024.86
        DB_SRC="$OUT/dropbear-$DB_VER"
        if [ ! -x "$DROPBEARMULTI" ]; then
                echo "[mk] building dropbear-$DB_VER from source..."
                if [ ! -d "$DB_SRC" ]; then
                        tmp=$(mktemp -d)
                        curl -fsSL -o "$tmp/db.tar.bz2" \
                                "https://matt.ucc.asn.au/dropbear/releases/dropbear-${DB_VER}.tar.bz2"
                        tar -C "$OUT" -xjf "$tmp/db.tar.bz2"
                        rm -rf "$tmp"
                fi
                (
                        cd "$DB_SRC"
                        # Disable PAM, utmp/wtmp, lastlog, and zlib so we
                        # don't pull in glibc subsystems missing on the
                        # statically-linked target. Hard-code key paths so
                        # dropbear knows where to look without arguments.
                        cat > localoptions.h <<'LOC_EOF'
#define DROPBEAR_DSS                  0
#define DROPBEAR_ECDSA                1
#define DROPBEAR_ED25519              1
#define DROPBEAR_RSA                  1
#define DO_MOTD                       0
/* Pubkey-only: static glibc cross-toolchain has no crypt() so
 * DROPBEAR_SVR_PASSWORD_AUTH won't link. /root/.ssh/authorized_keys is
 * pre-seeded from the build host's ~/.ssh/id_*.pub. */
#define DROPBEAR_SVR_PASSWORD_AUTH    0
#define DROPBEAR_SVR_PUBKEY_AUTH      1
#define DEFAULT_PATH                  "/sbin:/bin"
#define DSS_PRIV_FILENAME             "/etc/dropbear/dropbear_dss_host_key"
#define RSA_PRIV_FILENAME             "/etc/dropbear/dropbear_rsa_host_key"
#define ECDSA_PRIV_FILENAME           "/etc/dropbear/dropbear_ecdsa_host_key"
#define ED25519_PRIV_FILENAME         "/etc/dropbear/dropbear_ed25519_host_key"
LOC_EOF
                        # Reconfigure with cross toolchain. --enable-static
                        # tells dropbear's Makefile to add -static at link
                        # time -- merely passing LDFLAGS=-static to
                        # configure isn't enough because the final link
                        # rule rebuilds LDFLAGS from @STATIC@-conditional
                        # logic (Makefile.in:145, "ifeq ($(STATIC), 1)").
                        # --disable-zlib avoids needing libz.a.
                        ./configure --host=arm-linux-gnueabi \
                                CC="${CROSS_COMPILE}gcc" \
                                CFLAGS="-Os" \
                                --enable-static \
                                --disable-zlib \
                                --disable-syslog \
                                --disable-lastlog \
                                --disable-utmp --disable-utmpx \
                                --disable-wtmp --disable-wtmpx \
                                --disable-pututline --disable-pututxline \
                                --disable-pam \
                                >/dev/null
                        make -j"$JOBS" \
                             MULTI=1 SCPPROGRESS=1 \
                             PROGRAMS="dropbear dropbearkey dbclient scp dropbearconvert" \
                             >/dev/null 2>&1 || {
                                echo "[mk] dropbear build failed -- aborting" >&2
                                exit 1
                        }
                )
                install -m 0755 "$DB_SRC/dropbearmulti" "$DROPBEARMULTI"
                "${CROSS_COMPILE}strip" "$DROPBEARMULTI" 2>/dev/null || true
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

                # Keep modules.softdep (MODULE_SOFTDEP needs it at modprobe
                # time -- without it the SDC -> PCOM chain doesn't auto-pull
                # and probe defers silently). Keep modules.alias too so
                # modprobe-by-alias from udev/uevents works. Drop the rest;
                # depmod -a regenerates anything still needed.
                (cd "$MODSTAGE/lib/modules/$KERNEL_VER" && \
                 rm -f modules.symbols modules.symbols.bin \
                       modules.alias.bin \
                       modules.builtin modules.builtin.bin modules.builtin.modinfo \
                       modules.builtin.alias.bin \
                       modules.devname modules.weakdep modules.order)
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

phase_initramfs_files_min() {
        echo "[mk] writing MINIMAL initramfs userspace config..."
        mkdir -p "$INITRAMFS/etc"

        cat > "$INITRAMFS/init.sh" <<'INIT_EOF'
#!/bin/busybox sh
busybox mount -t proc     proc /proc
busybox mount -t sysfs    sys  /sys
busybox mount -t devtmpfs dev  /dev 2>/dev/null || true
busybox mount -t tmpfs    tmp  /tmp
busybox echo "init.sh: dropping to shell" > /dev/kmsg 2>/dev/null
# Pre-modprobe what we typically care about at bring-up time. Errors
# ignored so we still get a shell even if a module is missing.
busybox modprobe qcom_adm        2>/dev/null
busybox modprobe msm7x30_sdcc    2>/dev/null
exec /bin/sh
INIT_EOF
        chmod +x "$INITRAMFS/init.sh"

        # No /etc/inittab, /etc/passwd, /etc/fstab -- we never reach
        # /sbin/init in this image; /init just execs sh directly.

        cat > "$INITRAMFS/initramfs.list" <<INITLIST_EOF
dir /dev 0755 0 0
dir /dev/pts 0755 0 0
dir /proc 0755 0 0
dir /sys 0755 0 0
dir /tmp 1777 0 0
dir /mnt 0755 0 0
dir /bin 0755 0 0
dir /sbin 0755 0 0
dir /etc 0755 0 0
file /bin/busybox $INITRAMFS/busybox 0755 0 0
slink /sbin/init     /bin/busybox 0755 0 0
slink /bin/sh        /bin/busybox 0755 0 0
slink /sbin/modprobe /bin/busybox 0755 0 0
slink /sbin/insmod   /bin/busybox 0755 0 0
slink /sbin/rmmod    /bin/busybox 0755 0 0
slink /sbin/lsmod    /bin/busybox 0755 0 0
slink /sbin/depmod   /bin/busybox 0755 0 0
slink /sbin/reboot   /bin/busybox 0755 0 0
slink /sbin/mdev     /bin/busybox 0755 0 0
slink /bin/mount     /bin/busybox 0755 0 0
slink /bin/umount    /bin/busybox 0755 0 0
slink /bin/cat       /bin/busybox 0755 0 0
slink /bin/ls        /bin/busybox 0755 0 0
slink /bin/mkdir     /bin/busybox 0755 0 0
slink /bin/chmod     /bin/busybox 0755 0 0
slink /bin/dmesg     /bin/busybox 0755 0 0
slink /bin/echo      /bin/busybox 0755 0 0
slink /bin/sleep     /bin/busybox 0755 0 0
slink /bin/ln        /bin/busybox 0755 0 0
file /init $INITRAMFS/init.sh 0755 0 0
INITLIST_EOF

        # All remaining busybox applets as symlinks. The full mode does
        # the same, but here we let busybox surface every applet for
        # interactive use -- we'd rather not chase "command not found"
        # in a bring-up shell.
        busybox_explicit=$(awk '/^slink \/bin\/|^slink \/sbin\// {sub(/^slink /, ""); split($1, a, "/"); print a[length(a)]}' "$INITRAMFS/initramfs.list" | sort -u)
        "$BBOX" --list 2>/dev/null | while read -r applet; do
                case " $busybox_explicit " in
                        *" $applet "*) continue ;;
                esac
                printf 'slink /bin/%s /bin/busybox 0755 0 0\n' "$applet"
        done >> "$INITRAMFS/initramfs.list"
}

phase_initramfs_files() {
        if [ "$MIN" = 1 ]; then
                phase_initramfs_files_min
                return
        fi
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

        # User database. Password field is "*" because dropbear is built
        # pubkey-only (static glibc cross-toolchain lacks crypt() so we
        # can't link DROPBEAR_SVR_PASSWORD_AUTH). Login is via the
        # /root/.ssh/authorized_keys seeded from the build host's pubkey.
        # /etc/fstab for the initramfs. The rcS script does explicit
        # mount(8) calls for the pseudo-fs's; this file is here so
        # `mount -a` works for interactive shells and so the chroot /
        # mmc-root inherits it via init-mmc-root's recursive copy.
        # No rootfs entry -- in the initramfs, / is the initramfs
        # itself; in the mmc-root, init-mmc-root.sh overwrites this
        # file with one that includes /dev/mmcblk0p1 / ext4.
        cat > "$INITRAMFS/etc/fstab" <<'FSTAB_EOF'
proc            /proc      proc    defaults          0  0
sysfs           /sys       sysfs   defaults          0  0
devtmpfs        /dev       devtmpfs defaults         0  0
devpts          /dev/pts   devpts  defaults          0  0
tmpfs           /tmp       tmpfs   defaults          0  0
tmpfs           /run       tmpfs   defaults          0  0
FSTAB_EOF

        cat > "$INITRAMFS/etc/passwd" <<'PASSWD_EOF'
root:x:0:0:root:/root:/bin/sh
PASSWD_EOF
        cat > "$INITRAMFS/etc/shadow" <<'SHADOW_EOF'
root:*:18000:0:99999:7:::
SHADOW_EOF
        cat > "$INITRAMFS/etc/group" <<'GROUP_EOF'
root:x:0:
GROUP_EOF
        # Pre-seed /root/.ssh/authorized_keys with pubkeys for root@device.
        # Sources merged into one file (de-duplicated):
        #   1. $DROPBEAR_AUTHKEY env var (single pubkey, contents raw)
        #   2. $HOME/.ssh/id_ed25519.pub and id_rsa.pub on the build host
        #   3. $HOME/.ssh/authorized_keys on the build host (so any user who
        #      can log into this build host can also reach the device)
        #   4. Auto-generated $OUT/speedy_id_ed25519 keypair if no other key
        #      was found (private half kept in $OUT so `ssh -i ...` works
        #      from this build host straight away)
        mkdir -p "$INITRAMFS/root/.ssh"
        ak="$INITRAMFS/root/.ssh/authorized_keys"
        : > "$ak"
        [ -n "${DROPBEAR_AUTHKEY:-}" ] && printf '%s\n' "$DROPBEAR_AUTHKEY" >> "$ak"
        for k in "$HOME/.ssh/id_ed25519.pub" "$HOME/.ssh/id_rsa.pub" \
                 "$HOME/.ssh/authorized_keys"; do
                [ -s "$k" ] && cat "$k" >> "$ak"
        done
        # De-dup, drop blanks and comment lines.
        if [ -s "$ak" ]; then
                awk 'NF && $1 !~ /^#/ && !seen[$0]++' "$ak" > "$ak.tmp" && \
                        mv "$ak.tmp" "$ak"
        fi
        if [ ! -s "$ak" ]; then
                if [ ! -s "$OUT/speedy_id_ed25519" ]; then
                        echo "[mk] generating $OUT/speedy_id_ed25519 (no host key found)"
                        ssh-keygen -q -t ed25519 -N "" \
                                -C "speedy-bringup" \
                                -f "$OUT/speedy_id_ed25519"
                fi
                cat "$OUT/speedy_id_ed25519.pub" > "$ak"
                echo "[mk] authorized_keys: $OUT/speedy_id_ed25519.pub  ->  ssh -i $OUT/speedy_id_ed25519 root@192.168.7.2"
        else
                echo "[mk] authorized_keys: $(wc -l < "$ak") key(s) merged from id_*.pub + authorized_keys"
        fi

        cat > "$INITRAMFS/etc/inittab" <<'INITTAB_EOF'
# askfirst on ttyGS0 (USB CDC-ACM); tty1 runs kmsg-pager on respawn so
# the panel always has a paged, follow-the-tail view of /dev/kmsg --
# vol-up/down emit plain PgUp/PgDn via speedy-page-keys for paging.
# fbcon's softback was removed upstream in 5.10 so Shift+PgUp no-ops;
# the userspace pager replaces it and also keeps streaming new printks.
::sysinit:/etc/init.d/rcS
ttyGS0::askfirst:-/bin/sh
# tty1 is the on-screen kmsg view. tty2/3/4 are interactive shells the
# user can switch to with Alt+Right / Alt+Left (Linux vt's default
# bindings) from the slide-out qwerty -- speedy-matrix-keypad-poll
# delivers KEY_LEFTALT + KEY_LEFT / KEY_RIGHT and the kbd handler maps
# them to DecrConsole / IncrConsole. Alt+F1..F4 also work.
tty1::respawn:/bin/kmsg-pager
tty2::respawn:-/bin/sh
tty3::respawn:-/bin/sh
tty4::respawn:-/bin/sh
::ctrlaltdel:/sbin/reboot
::shutdown:/bin/umount -a -r
INITTAB_EOF

        cat > "$INITRAMFS/etc/rcS" <<'RCS_EOF'
#!/bin/sh
mount -t proc     proc   /proc     2>/dev/null
mount -t sysfs    sys    /sys      2>/dev/null
mount -t devtmpfs dev    /dev      2>/dev/null
mount -t tmpfs    tmp    /tmp      2>/dev/null
# devtmpfs covers /dev/, hiding any /dev/pts dir staked in the initramfs;
# we have to mkdir it post-mount before devpts can attach there. Without
# this dropbear's openpty() fails with ENOENT (the master /dev/ptmx
# opens fine -- devpts kernel side auto-creates it -- but the slave node
# at /dev/pts/N can't be opened because devpts is unmounted).
mkdir -p /dev/pts
mount -t devpts devpts /dev/pts 2>/dev/null
# Modules that bring up additional input devices. matrix_keypad is =m
# because it races pm8058_gpio during the deferred-probe pass when
# fw_devlink=off (phase-2 hwspinlock work will let us turn it back on
# and make this =y instead).
modprobe matrix_keypad 2>/dev/null

# qcom-pcom-msm7x30 is built-in; no modprobe needed. clk-pcom /
# pinctrl-pcom / vreg-pcom framework providers stay disabled until
# sdccv2 phases 1-3 migrate the SDC driver off raw PCOM RPCs.

# Bring up the USB Ethernet gadget interface and start dropbear so we
# have SSH the moment the cable is plugged.
#
# g_ether is =y in the kernel so the netif is registered as soon as the
# UDC binds; we just need to assign an address. Host side: 192.168.7.1
# on the matching CDC-ECM (Linux/macOS) or RNDIS (Windows) device.
#
# Host keys live in /etc/dropbear -- generated on first boot since the
# initramfs is read-only across reboots and we don't want a static key
# shipped in the image. Once they exist (in a writable overlay one day,
# or just re-generated each boot for now), dropbear is launched as a
# daemon on port 22 listening on all interfaces.
(
        for i in 1 2 3 4 5 6 7 8 9 10; do
                [ -d /sys/class/net/usb0 ] && break
                sleep 1
        done
        if [ ! -d /sys/class/net/usb0 ]; then
                echo "usb0 did not appear after 10s; host did not enumerate the gadget" \
                        > /dev/kmsg
                exit 0
        fi
        ifconfig usb0 192.168.7.2 netmask 255.255.255.0 up
        echo "usb0 up on 192.168.7.2/24 -- host should configure 192.168.7.1" \
                > /dev/kmsg

        # First-boot host-key generation. /etc/dropbear is on the
        # read-only initramfs; the keys persist only until reboot,
        # which is fine for this bring-up loop.
        mkdir -p /etc/dropbear
        [ -s /etc/dropbear/dropbear_ed25519_host_key ] || \
                dropbearkey -t ed25519 \
                        -f /etc/dropbear/dropbear_ed25519_host_key \
                        > /dev/null 2>&1
        [ -s /etc/dropbear/dropbear_rsa_host_key ] || \
                dropbearkey -t rsa -s 2048 \
                        -f /etc/dropbear/dropbear_rsa_host_key \
                        > /dev/null 2>&1

        # Daemonize. -R means accept short RSA keys; -E logs to stderr
        # (-> kmsg since we're a background subshell with stderr open to
        # whatever started us); -p 22 binds the standard SSH port.
        dropbear -R -p 22 > /dev/kmsg 2>&1
        echo "dropbear started: ssh root@192.168.7.2 (pubkey-only)" \
                > /dev/kmsg
) &
RCS_EOF
        chmod +x "$INITRAMFS/etc/rcS"

        cat > "$INITRAMFS/initramfs.list" <<INITLIST_EOF
dir /dev 0755 0 0
dir /proc 0755 0 0
dir /sys 0755 0 0
dir /tmp 1777 0 0
dir /mnt 0755 0 0
dir /bin 0755 0 0
dir /sbin 0755 0 0
dir /etc 0755 0 0
dir /etc/init.d 0755 0 0
dir /root 0700 0 0
file /etc/fstab $INITRAMFS/etc/fstab 0644 0 0
file /bin/busybox $INITRAMFS/busybox 0755 0 0
file /sbin/dropbearmulti $INITRAMFS/dropbearmulti 0755 0 0
slink /sbin/dropbear        /sbin/dropbearmulti 0755 0 0
slink /sbin/dropbearkey     /sbin/dropbearmulti 0755 0 0
slink /sbin/dropbearconvert /sbin/dropbearmulti 0755 0 0
slink /sbin/dbclient        /sbin/dropbearmulti 0755 0 0
slink /sbin/ssh             /sbin/dropbearmulti 0755 0 0
slink /sbin/scp             /sbin/dropbearmulti 0755 0 0
file /bin/drm-test $INITRAMFS/drm-test 0755 0 0
file /bin/rpc-test $INITRAMFS/rpc-test 0755 0 0
file /bin/evdev-watch $INITRAMFS/evdev-watch 0755 0 0
file /bin/gpio-watch $INITRAMFS/gpio-watch 0755 0 0
file /bin/kmsg-pager $INITRAMFS/kmsg-pager 0755 0 0
file /bin/reboot-to $HERE/reboot-to.sh 0755 0 0
file /bin/init-mmc-root $HERE/init-mmc-root.sh 0755 0 0
file /etc/inittab $INITRAMFS/etc/inittab 0644 0 0
file /etc/init.d/rcS $INITRAMFS/etc/rcS 0755 0 0
file /etc/passwd $INITRAMFS/etc/passwd 0644 0 0
file /etc/shadow $INITRAMFS/etc/shadow 0600 0 0
file /etc/group $INITRAMFS/etc/group 0644 0 0
dir  /etc/dropbear 0755 0 0
dir  /root/.ssh 0700 0 0
$( [ -s "$INITRAMFS/root/.ssh/authorized_keys" ] && echo "file /root/.ssh/authorized_keys $INITRAMFS/root/.ssh/authorized_keys 0600 0 0" )
dir  /dev/pts 0755 0 0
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
                phase_dropbear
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
                phase_busybox
                phase_dropbear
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
        boot-min)
                # Stripped initramfs sized to fit Speedy's 4 MiB /boot
                # (mmcblk0p22). Skip dropbear / drm-test / rpc-test /
                # evdev-watch / gpio-watch / kmsg-pager / init-mmc-root
                # / ssh keys. Drop to interactive /bin/sh on the console
                # at boot for ad-hoc bring-up testing (e.g. SDC2/eMMC
                # warm-clock validation via TWRP-flash workflow).
                phase_busybox
                phase_kernel
                phase_modules
                phase_initramfs_files
                phase_package_image
                phase_stage_modules
                sz=$(stat -c %s "$OUT_IMG")
                printf '[mk] done. %s = %s bytes' "$OUT_IMG" "$sz"
                if [ "$sz" -gt $((4 * 1024 * 1024)) ]; then
                        printf ' (TOO BIG for 4 MiB /boot; trim further)\n'
                else
                        printf ' (fits in 4 MiB /boot, %s bytes slack)\n' \
                                "$(( 4*1024*1024 - sz ))"
                fi
                echo "[mk] flash with: scripts/msm7x30/flash-via-twrp.sh $OUT_IMG"
                ;;
esac
