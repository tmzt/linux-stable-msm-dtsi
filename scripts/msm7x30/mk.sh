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
#   mk.sh boot.tgz  like boot, but ALSO produces a /cache-rooted tgz with
#                    zImage + dtb + ramdisk + extlinux.conf for extlinux
#                    boot via lk2nd. Extract with
#                    `tar xzf speedy-boot-<tag>.tgz -C /cache/`.
#                    Output: out/speedy-boot-<PREFIX>-NN.tgz.
#   mk.sh mod       modules + tgz + .ko's only; no kernel/initramfs build
#
# Outputs (all under out/, tagged):
#   - speedy-boot-<PREFIX>-NN.img            (image)
#   - speedy-boot-<PREFIX>-NN.tgz            (extlinux tgz, boot.tgz mode only)
#   - speedy-boot-<PREFIX>-NN-modules.tgz    (modules paired with the image)
#   - speedy-boot-<PREFIX>-NN.SS-modules.tgz (modules-only iteration, SS auto-bumps)
#
# The -modules.tgz uses the boot tag as a prefix so a single
# `scp speedy-boot-<PREFIX>-NN*` wildcard pulls boot + modules together.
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
        init|boot|mod|boot-min|boot-micro|boot.tgz) ;;
        -h|--help|help)
                sed -n 's/^# \?//;3,23p' "$0"; exit 0 ;;
        *)
                echo "mk.sh: unknown mode '$MODE' (init|boot|mod|boot-min|boot-micro|boot.tgz)" >&2
                exit 2 ;;
esac
shift || true

# boot-min: stripped initramfs sized to fit Speedy's 4 MiB /boot (p22).
# Drops drm-test / rpc-test / evdev-watch / gpio-watch / kmsg-pager /
# init-mmc-root. Keeps dropbear + ssh keys + USB ethernet so we can
# scp tools sqfs onto the runtime.
#
# boot-micro: tighter still. Serial-only -- no dropbear, no USB
# ethernet bring-up, no SSH keys. Includes memcat for /dev/mem
# inspection from the shell. Used when even boot-min won't fit
# (e.g., as the LK ext2 ramdisk).
if [ "$MODE" = boot-min ]; then
        MIN=1
        MICRO=0
elif [ "$MODE" = boot-micro ]; then
        MIN=0
        MICRO=1
else
        MIN=0
        MICRO=0
fi

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
[ -f "$ROOT/Makefile" ] && [ -d "$ROOT/arch/arm" ] || {
        echo "mk.sh: failed to locate kernel source root from $HERE" >&2
        exit 1
}

cd "$ROOT"

# Build-time WiFi credentials from out/psk.tsv (TSV, one SSID/PSK pair
# per line, tab-separated). Each pair becomes an iwd .psk INI file at
# /var/lib/iwd/<SSID>.psk on the device so iwd auto-connects to any
# in-range network without an interactive iwctl step. Blank lines and
# `#`-prefixed comment lines are ignored.
#
# Example out/psk.tsv:
#   HomeNetwork	correct horse battery staple
#   coffee-shop	guestwifi123
#
# Retired .env-style single-pair sourcing -- this scales to multiple
# saved networks. The first valid entry is also written to /etc/psk.conf
# in shell-source format for the wpa_supplicant-based pskconnect tool.
PSK_TSV="$ROOT/out/psk.tsv"

stage_wifi_psk() {
        [ -s "$PSK_TSV" ] || return 0

        # Stage to a build-side dir then tar it. We can't put files
        # with spaces in initramfs.list directly (gen_init_cpio splits
        # on whitespace), and SSIDs commonly contain spaces. rcS
        # extracts the tarball into /var/lib/iwd/ at boot.
        local stage="$INITRAMFS/.iwd-psk-stage"
        rm -rf "$stage" && mkdir -p "$stage"

        local count=0 first_ssid="" first_psk=""
        local ssid psk
        while IFS=$'\t' read -r ssid psk; do
                case "$ssid" in
                        ''|\#*) continue ;;
                esac
                [ -n "$psk" ] || continue

                cat > "$stage/${ssid}.psk" <<PSK_EOF
[Security]
Passphrase=$psk
PSK_EOF
                chmod 600 "$stage/${ssid}.psk"

                count=$((count + 1))
                if [ $count -eq 1 ]; then
                        first_ssid="$ssid"
                        first_psk="$psk"
                fi
        done < "$PSK_TSV"

        [ $count -gt 0 ] || { rm -rf "$stage"; return 0; }

        local tarball="$INITRAMFS/iwd-psks.tar"
        # `tar c -C dir .` keeps relative paths so the extract drops
        # files straight into /var/lib/iwd. No compression; the payload
        # is tiny and initramfs is already lzma'd in the kernel build.
        tar -cf "$tarball" -C "$stage" .
        chmod 600 "$tarball"
        rm -rf "$stage"

        local etc_psk="$INITRAMFS/etc/psk.conf"
        cat > "$etc_psk" <<PSK_CONF_EOF
WIFI_SSID="$first_ssid"
WIFI_PSK="$first_psk"
PSK_CONF_EOF
        chmod 600 "$etc_psk"

        cat >> "$INITRAMFS/initramfs.list" <<LIST_EOF
dir /var 0755 0 0
dir /var/lib 0755 0 0
dir /var/lib/iwd 0700 0 0
file /etc/psk.conf $etc_psk 0600 0 0
file /etc/iwd-psks.tar $tarball 0600 0 0
LIST_EOF
        echo "[mk]   psk: staged $count SSID(s) from $PSK_TSV (tarball); first = '$first_ssid'"
}

: "${ARCH:=arm}"
: "${CROSS_COMPILE:=arm-linux-gnueabi-}"
: "${KERNEL_VER:=}"
JOBS=$(nproc)

OUT="$ROOT/out"
INITRAMFS="$OUT/initramfs"
MODSTAGE="$OUT/modstaging"
FWSTAGE="$OUT/firmware"
FW_TGZ="$OUT/firmware.tgz"
LOCALSTAGE="$OUT/local"
LOCAL_TGZ="$OUT/local.tgz"
HDRS="$OUT/headers"
BBOX="$INITRAMFS/busybox"
BBOX_MIN="$INITRAMFS/busybox-min"
DROPBEARMULTI="$INITRAMFS/dropbearmulti"
# iw lives in local.tgz (not the initramfs cpio). Tarball contents are
# rooted at usr/local/ so `tar xzf local.tgz -C /cache` lands the tree
# at /cache/usr/local/{sbin,bin}/...; rcS bind-mounts that onto
# /usr/local if it exists. Keeps the cpio under the HBOOT fastboot-boot
# size cap.
IW="$LOCALSTAGE/usr/local/sbin/iw"
DRMTEST="$INITRAMFS/drm-test"
DRMTEST_SRC="$HERE/drm-test.c"
FBROTATE="$INITRAMFS/fb-rotate"
FBROTATE_SRC="$HERE/fb-rotate.c"
HWDAEMON="$INITRAMFS/hwdaemon"
HWDAEMON_DIR="$HERE/hwdaemon"
RPCTEST="$INITRAMFS/rpc-test"
RPCTEST_SRC="$HERE/rpc-test.c"
EVDEVWATCH="$INITRAMFS/evdev-watch"
EVDEVWATCH_SRC="$HERE/evdev-watch.c"
GPIOWATCH="$INITRAMFS/gpio-watch"
GPIOWATCH_SRC="$HERE/gpio-watch.c"
MEMCAT="$INITRAMFS/memcat"
MEMCAT_SRC="$HERE/memcat.c"
KMSGPAGER="$INITRAMFS/kmsg-pager"
KMSGPAGER_SRC="$HERE/kmsg-pager.c"
MMCBLKFLASH="$INITRAMFS/mmc-blk-flash"
MMCBLKFLASH_SRC="$HERE/mmc-blk-flash.c"

# ---- TAG derivation -------------------------------------------------------
# PREFIX = branch suffix (-usb3 -> usb3). NN = boot.img counter. SS =
# modules-only sub-counter (only for mode=mod).
#
# init/boot: pick NN as the next free speedy-boot-<PREFIX>-NN.img number,
#            TAG = <PREFIX>-NN, MOD_TAG = <PREFIX>-NN (no sub).
# mod:       use the LATEST existing speedy-boot-<PREFIX>-NN.img as the
#            base (don't increment NN), then bump SS off the last
#            speedy-boot-<PREFIX>-NN.SS-modules.tgz. If no image exists at all, fall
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
        last_sub=$( { ls "$OUT"/speedy-boot-"$PREFIX"-"$(printf %02d "$NN")".*-modules.tgz 2>/dev/null || true; } \
                    | sed -E "s|.*speedy-boot-${PREFIX}-[0-9]+\.0*([0-9]+)-modules\.tgz|\1|" \
                    | sort -n | tail -1)
        SS=$(( ${last_sub:-0} + 1 ))
        IMG_TAG=$(printf "%s-%02d" "$PREFIX" "$NN")
        MOD_TAG=$(printf "%s-%02d.%02d" "$PREFIX" "$NN" "$SS")
elif [ "$MODE" = boot-min ] || [ "$MODE" = boot-micro ]; then
        # Pair with the latest full boot image so they share the same NN.
        # If no full image exists yet, fall back to NN=1.
        NN=${last_img:-1}
        IMG_TAG=$(printf "%s-%02d" "$PREFIX" "$NN")
        MOD_TAG="$IMG_TAG"
else
        NN=$(( ${last_img:-0} + 1 ))
        IMG_TAG=$(printf "%s-%02d" "$PREFIX" "$NN")
        MOD_TAG="$IMG_TAG"
fi

if [ "$MIN" = 1 ]; then
        OUT_IMG="$OUT/speedy-boot-min-$IMG_TAG.img"
elif [ "$MICRO" = 1 ]; then
        OUT_IMG="$OUT/speedy-boot-micro-$IMG_TAG.img"
else
        OUT_IMG="$OUT/speedy-boot-$IMG_TAG.img"
fi
MOD_TGZ="$OUT/speedy-boot-$MOD_TAG-modules.tgz"
BOOT_TGZ="$OUT/speedy-boot-$IMG_TAG.tgz"
# Parallel no-ramdisk image with disk-rooted bootargs, sibling to OUT_IMG.
# Boots directly to /dev/mmcblk0p26 with no initramfs intermediate.
DEVUAN_IMG="$OUT/speedy-boot-$IMG_TAG-devuan.img"

: "${SKIP_KERNEL:=0}"
: "${SKIP_MODULES:=0}"
: "${SKIP_HEADERS:=0}"
: "${SKIP_DRMTEST:=0}"
: "${SKIP_PACKAGE:=0}"

mkdir -p "$INITRAMFS"

# ========================================================================
# Phases
# ========================================================================

phase_stage_firmware() {
	# Stage proprietary firmware blobs into $FWSTAGE using the layout
	# the mainline kernel's firmware_class expects (rooted at /), then
	# tar that tree to $FW_TGZ. Both the initramfs.list emission and
	# any out-of-band rootfs deployment consume the same $FWSTAGE tree
	# so there's one source of truth per build.
	#
	# Source blobs (proprietary, not redistributable, not in git):
	#   $WIFI_BLOB_DIR/fw_bcm4329.bin   (BCM4329 STA firmware, ~250 KB)
	#   $WIFI_BLOB_DIR/calibration      (BCM4329 NVRAM, ~700 B ASCII)
	#
	# Default WIFI_BLOB_DIR points at ~/htc-speedy-firmware, the path
	# the user extracts /system/etc/firmware/fw_bcm4329.bin and
	# /system/etc/calibration into off the device.
	WIFI_BLOB_DIR="${WIFI_BLOB_DIR:-$HOME/htc-speedy-firmware}"
	wifi_bin="$WIFI_BLOB_DIR/fw_bcm4329.bin"
	wifi_nvram="$WIFI_BLOB_DIR/calibration"

	rm -rf "$FWSTAGE"
	mkdir -p "$FWSTAGE/lib/firmware/brcm"
	mkdir -p "$FWSTAGE/sbin"

	# Stage the userspace firmware-loader helper alongside the blobs
	# so a tar-extract on the sdcard rootfs (`tar xzf firmware.tgz -C /`)
	# drops /sbin/hotplug + /lib/firmware/... in one go. rcS wires
	# /proc/sys/kernel/hotplug -> /sbin/hotplug for the runtime trigger.
	install -m 0755 "$HERE/firmware-hotplug.sh" "$FWSTAGE/sbin/hotplug"

	if [ -s "$wifi_bin" ] && [ -s "$wifi_nvram" ]; then
		install -m 0644 "$wifi_bin"   "$FWSTAGE/lib/firmware/brcm/brcmfmac4329-sdio.bin.orig"
		install -m 0644 "$wifi_nvram" "$FWSTAGE/lib/firmware/brcm/brcmfmac4329-sdio.txt"
		# Try the LibreELEC firmware as the active brcmfmac4329-sdio.bin;
		# original HTC blob is staged as .orig for fallback. Cached so we
		# don't fetch on every build.
		LIBRE_FW_URL="https://github.com/LibreELEC/brcmfmac_sdio-firmware/raw/refs/heads/master/brcmfmac4329-sdio.bin"
		LIBRE_FW_CACHE="$WIFI_BLOB_DIR/brcmfmac4329-sdio.libreelec.bin"
		if [ ! -s "$LIBRE_FW_CACHE" ]; then
			echo "[mk] downloading LibreELEC brcmfmac4329-sdio.bin -> $LIBRE_FW_CACHE"
			curl -fsSL "$LIBRE_FW_URL" -o "$LIBRE_FW_CACHE.tmp" \
				&& mv "$LIBRE_FW_CACHE.tmp" "$LIBRE_FW_CACHE" \
				|| { echo "[mk] LibreELEC fw download failed; using HTC original"; rm -f "$LIBRE_FW_CACHE.tmp"; }
		fi
		if [ -s "$LIBRE_FW_CACHE" ]; then
			install -m 0644 "$LIBRE_FW_CACHE" "$FWSTAGE/lib/firmware/brcm/brcmfmac4329-sdio.bin"
			echo "[mk] firmware staged: LibreELEC .bin (HTC .orig kept for fallback) + nvram"
		else
			install -m 0644 "$wifi_bin" "$FWSTAGE/lib/firmware/brcm/brcmfmac4329-sdio.bin"
			echo "[mk] firmware staged: HTC original .bin (LibreELEC not available) + nvram"
		fi
		# wireless-regdb: regulatory.db + signature. cfg80211 loads
		# these via request_firmware("regulatory.db") on first
		# wiphy registration; without them every wiphy comes up
		# locked to the "world" regdom. Fetch from a Debian/Ubuntu
		# package, cache, install. Failure-tolerant: skip silently
		# if the download fails (regdom stays world, no functional
		# breakage).
		REGDB_PKG_URL="http://archive.ubuntu.com/ubuntu/pool/main/w/wireless-regdb/wireless-regdb_2025.07.10-0ubuntu1~25.04.1_all.deb"
		REGDB_PKG_CACHE="$WIFI_BLOB_DIR/wireless-regdb.deb"
		REGDB_DIR_CACHE="$WIFI_BLOB_DIR/regdb"
		if [ ! -s "$REGDB_PKG_CACHE" ]; then
			echo "[mk] downloading wireless-regdb -> $REGDB_PKG_CACHE"
			curl -fsSL "$REGDB_PKG_URL" -o "$REGDB_PKG_CACHE.tmp" \
				&& mv "$REGDB_PKG_CACHE.tmp" "$REGDB_PKG_CACHE" \
				|| { echo "[mk] regdb download failed; skipping"; rm -f "$REGDB_PKG_CACHE.tmp"; }
		fi
		if [ -s "$REGDB_PKG_CACHE" ] && [ ! -s "$REGDB_DIR_CACHE/lib/firmware/regulatory.db" ]; then
			rm -rf "$REGDB_DIR_CACHE"
			dpkg-deb -x "$REGDB_PKG_CACHE" "$REGDB_DIR_CACHE" 2>/dev/null || true
		fi
		if [ -s "$REGDB_DIR_CACHE/lib/firmware/regulatory.db" ]; then
			install -m 0644 "$REGDB_DIR_CACHE/lib/firmware/regulatory.db" \
				"$FWSTAGE/lib/firmware/regulatory.db"
			[ -s "$REGDB_DIR_CACHE/lib/firmware/regulatory.db.p7s" ] && \
				install -m 0644 "$REGDB_DIR_CACHE/lib/firmware/regulatory.db.p7s" \
					"$FWSTAGE/lib/firmware/regulatory.db.p7s"
			echo "[mk] wireless-regdb staged: regulatory.db (+ .p7s)"
		fi

		# Tar from $FWSTAGE so the archive's paths are 'lib/firmware/...'
		# + 'sbin/hotplug' rooted at /, ready for `tar xzf firmware.tgz
		# -C /` or `-C out/initramfs/`.
		tar -C "$FWSTAGE" -czf "$FW_TGZ" lib sbin
		echo "[mk] firmware tgz: $FW_TGZ (incl. /sbin/hotplug)"
	else
		echo "[mk] firmware blobs missing in $WIFI_BLOB_DIR (looked for fw_bcm4329.bin + calibration)"
		echo "[mk] continuing without firmware -- brcmfmac will fail firmware-load on the device"
		rm -f "$FW_TGZ"
	fi
}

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
                        # WiFi / network tools. ifconfig is on by default in
                        # defconfig but we force it on for clarity. iwconfig
                        # + iwlist + iwgetid + iwpriv + iwevent give us the
                        # wireless-extensions interface that brcmfmac /
                        # cfg80211 exposes via CFG80211_WEXT (already in
                        # our kernel defconfig).
                        sed -i 's/^# CONFIG_IFCONFIG is not set$/CONFIG_IFCONFIG=y/' .config
                        sed -i 's/^# CONFIG_FEATURE_IFCONFIG_STATUS is not set$/CONFIG_FEATURE_IFCONFIG_STATUS=y/' .config
                        sed -i 's/^# CONFIG_FEATURE_IFCONFIG_HW is not set$/CONFIG_FEATURE_IFCONFIG_HW=y/' .config
                        sed -i 's/^# CONFIG_FEATURE_IFCONFIG_BROADCAST_PLUS is not set$/CONFIG_FEATURE_IFCONFIG_BROADCAST_PLUS=y/' .config
                        sed -i 's/^# CONFIG_IWCONFIG is not set$/CONFIG_IWCONFIG=y/' .config
                        sed -i 's/^# CONFIG_IWLIST is not set$/CONFIG_IWLIST=y/' .config
                        sed -i 's/^# CONFIG_IWGETID is not set$/CONFIG_IWGETID=y/' .config
                        sed -i 's/^# CONFIG_IWPRIV is not set$/CONFIG_IWPRIV=y/' .config
                        sed -i 's/^# CONFIG_IWEVENT is not set$/CONFIG_IWEVENT=y/' .config
                        # udhcpc DHCP client: once wlan0 is up and assoc'd
                        # we want an IP address.
                        sed -i 's/^# CONFIG_UDHCPC is not set$/CONFIG_UDHCPC=y/' .config
                        # i2c-tools applets -- i2cdetect/get/set/dump/transfer
                        # for probing TPS65200 and any other I2C peripherals
                        # once the qup-i2c-msm7x30 driver lands.
                        sed -i 's/^# CONFIG_I2CDETECT is not set$/CONFIG_I2CDETECT=y/' .config
                        sed -i 's/^# CONFIG_I2CGET is not set$/CONFIG_I2CGET=y/' .config
                        sed -i 's/^# CONFIG_I2CSET is not set$/CONFIG_I2CSET=y/' .config
                        sed -i 's/^# CONFIG_I2CDUMP is not set$/CONFIG_I2CDUMP=y/' .config
                        sed -i 's/^# CONFIG_I2CTRANSFER is not set$/CONFIG_I2CTRANSFER=y/' .config
                        make CROSS_COMPILE="$CROSS_COMPILE" \
                             oldconfig </dev/null >/dev/null
                        make -j"$JOBS" CROSS_COMPILE="$CROSS_COMPILE" \
                             busybox >/dev/null
                )
                install -m 0755 "$BBOX_SRC/busybox" "$BBOX"
                "${CROSS_COMPILE}strip" "$BBOX" 2>/dev/null || true
        fi
}

phase_busybox_min() {
	# Stripped busybox for boot-min. Starts from defconfig (which has
	# a clean dep graph -- avoids interactive prompts) and disables a
	# long list of heavy applets we don't need for SDIO/WiFi bring-up.
	# Target: ~600 KB cut vs the 2.17 MB defconfig binary so the
	# boot-min ramdisk drops ~200 KB compressed and fits in the 4 MiB
	# p22 cap with DRM/FB/dropbear still built into the kernel.
	BBOX_VER=1.37.0
	BBOX_MIN_SRC="$OUT/busybox-min-$BBOX_VER"
	if [ -x "$BBOX_MIN" ]; then
		return 0
	fi
	echo "[mk] building busybox-min-$BBOX_VER (slim variant for boot-min)..."

	# Reuse the upstream tarball from phase_busybox if it's already
	# unpacked; otherwise download. Separate srcdir so build artifacts
	# don't collide.
	if [ ! -d "$BBOX_MIN_SRC" ]; then
		tmp=$(mktemp -d)
		curl -fsSL -o "$tmp/bbox.tar.bz2" \
			"https://busybox.net/downloads/busybox-${BBOX_VER}.tar.bz2"
		mkdir -p "$BBOX_MIN_SRC"
		tar -C "$BBOX_MIN_SRC" --strip-components=1 \
			-xjf "$tmp/bbox.tar.bz2"
		rm -rf "$tmp"
	fi
	(
		cd "$BBOX_MIN_SRC"
		make CROSS_COMPILE="$CROSS_COMPILE" defconfig >/dev/null
		sed -i 's/^# CONFIG_STATIC is not set$/CONFIG_STATIC=y/' .config
		sed -i 's/^CONFIG_TC=y/# CONFIG_TC is not set/' .config
		# x86-only SHA hardware-accel symbols are =y in defconfig
		# but reference Intel SHA-NI assembly that breaks ARM build.
		sed -i 's/^CONFIG_SHA1_HWACCEL=y/# CONFIG_SHA1_HWACCEL is not set/' .config
		sed -i 's/^CONFIG_SHA256_HWACCEL=y/# CONFIG_SHA256_HWACCEL is not set/' .config

		# Conservative disable list -- only applets with no internal
		# dependency complications. Targets the obvious bloat:
		# network daemons, mail/print tools, userspace compression
		# (kernel handles initramfs decomp), archive tools, UBI
		# utilities, mkfs/fsck variants. Avoids anything that other
		# applets may depend on (hash functions, base modules, etc.).
		for opt in \
			HTTPD FTPGET FTPPUT FTPD TFTP TFTPD \
			TELNET TELNETD INETD DNSD \
			MAILX POPMAILDIR SENDMAIL MAKEMIME REFORMIME \
			LPD LPQ LPR \
			CROND CRONTAB \
			BZIP2 BUNZIP2 BZCAT LZOP UNLZOP LZOPCAT \
			XZ UNXZ XZCAT LZMA UNLZMA LZCAT \
			COMPRESS UNCOMPRESS \
			TAR CPIO AR DPKG DPKG_DEB RPM RPM2CPIO \
			BRCTL MII_TOOL ARPING \
			TRACEROUTE TRACEROUTE6 ZCIP PSCAN \
			UBIATTACH UBIDETACH UBIMKVOL UBIRMVOL \
			UBIRSVOL UBIUPDATEVOL UBIRENAME MKFS_UBIFS \
			MKFS_EXT2 MKFS_MINIX MKFS_REISER MKFS_VFAT \
			FSCK FSCK_MINIX FSCK_EXT2 FSCK_VFAT TUNE2FS \
			RDATE NTPD SETSERIAL \
			WGET \
		; do
			sed -i "s/^CONFIG_${opt}=y\$/# CONFIG_${opt} is not set/" .config
		done

		make -j"$JOBS" CROSS_COMPILE="$CROSS_COMPILE" \
		     busybox >/dev/null
	)
	install -m 0755 "$BBOX_MIN_SRC/busybox" "$BBOX_MIN"
	"${CROSS_COMPILE}strip" "$BBOX_MIN" 2>/dev/null || true
	echo "[mk] busybox-min built: $(du -h "$BBOX_MIN" | awk '{print $1}')"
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
#define DEFAULT_PATH                  "/usr/local/sbin:/usr/local/bin:/sbin:/bin"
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

phase_iw() {
        # Static cross-built `iw` -- the modern nl80211/cfg80211 userspace
        # tool brcmfmac is designed for. busybox 1.37 dropped iwconfig;
        # WEXT compat works for trivial things but `iw` is required to
        # drive cfg80211-only features (scan, connect with modern auth,
        # etc.). Statically linked against libnl-3 so no glibc-side
        # libnl needed on the target.
        IW_VER=6.9
        NL_VER=3.7.0
        IW_SRC="$OUT/iw-$IW_VER"
        NL_SRC="$OUT/libnl-$NL_VER"
        NL_PREFIX="$OUT/libnl-install"

        if [ -x "$IW" ]; then
                return 0
        fi

        echo "[mk] building libnl-$NL_VER + iw-$IW_VER from source..."

        # ---- libnl ----
        if [ ! -d "$NL_SRC" ]; then
                tmp=$(mktemp -d)
                curl -fsSL -o "$tmp/libnl.tar.gz" \
                        "https://github.com/thom311/libnl/releases/download/libnl${NL_VER//./_}/libnl-${NL_VER}.tar.gz"
                tar -C "$OUT" -xzf "$tmp/libnl.tar.gz"
                rm -rf "$tmp"
        fi
        if [ ! -f "$NL_PREFIX/lib/libnl-3.a" ]; then
                (
                        cd "$NL_SRC"
                        # Disable Python bindings, dynamic libs, and the cli/
                        # docs we won't use. Static-only build keeps iw self-
                        # contained.
                        ./configure \
                                --host="${CROSS_COMPILE%-}" \
                                --prefix="$NL_PREFIX" \
                                --enable-static \
                                --disable-shared \
                                --disable-cli \
                                CFLAGS="-Os -fPIC" \
                                >/dev/null
                        make -j"$JOBS" >/dev/null
                        make install >/dev/null
                )
        fi

        # ---- iw ----
        if [ ! -d "$IW_SRC" ]; then
                tmp=$(mktemp -d)
                curl -fsSL -o "$tmp/iw.tar.gz" \
                        "https://www.kernel.org/pub/software/network/iw/iw-${IW_VER}.tar.gz"
                tar -C "$OUT" -xzf "$tmp/iw.tar.gz"
                rm -rf "$tmp"
        fi
        (
                cd "$IW_SRC"
                # iw uses pkg-config to find libnl. Point PKG_CONFIG_PATH at
                # the static libnl install above so it picks the right .pc.
                # Override the linker to add -static, and CFLAGS to find
                # libnl headers. iw's Makefile honors LDFLAGS/CFLAGS.
                make clean >/dev/null 2>&1 || true
                make \
                        CC="${CROSS_COMPILE}gcc" \
                        PKG_CONFIG_PATH="$NL_PREFIX/lib/pkgconfig" \
                        CFLAGS="-Os -I$NL_PREFIX/include/libnl3" \
                        LDFLAGS="-static -L$NL_PREFIX/lib" \
                        V=0 \
                        iw >/dev/null
        )
        mkdir -p "$(dirname "$IW")"
        install -m 0755 "$IW_SRC/iw" "$IW"
        "${CROSS_COMPILE}strip" "$IW" 2>/dev/null || true

        # Bundle into local.tgz. Tarball is rooted at usr/local/ so the
        # one-shot deploy on-device is `tar xzf local.tgz -C /cache`,
        # landing at /cache/usr/local/sbin/iw. rcS bind-mounts
        # /cache/usr/local -> /usr/local on boot (guarded by -d test),
        # so iw appears at /usr/local/sbin/iw on PATH.
        tar -C "$LOCALSTAGE" -czf "$LOCAL_TGZ" usr
        echo "[mk] iw built: $(du -h "$IW" | awk '{print $1}'); local.tgz: $(du -h "$LOCAL_TGZ" | awk '{print $1}')"
}

phase_iwd() {
        # Cross-built iwd + iwctl: Intel's nl80211 daemon. Lighter and
        # more modern than wpa_supplicant; uses ell internally (bundled in
        # the iwd tarball) and statically links against readline+ncurses
        # for iwctl. On-target deps reduce to libc.so.6 + ld-linux.so.3,
        # already staged in /opt/lib.
        #
        # Build chain (~10 min cold, idempotent on rebuild):
        #   ncurses 6.5 (static, tinfow only) -> readline 8.2 (static)
        #   -> iwd 3.2 (--enable-client)
        #
        # iwd's autotools forgets to wire READLINE_CFLAGS into client/*.c,
        # and the man-page rule fails without rst2man. We work around both
        # locally (stub man-page files, AM_CFLAGS injection) so we don't
        # need to patch the tarball.
        IWD_VER=3.2
        NCURSES_VER=6.5
        READLINE_VER=8.2
        IWD_BLD="$OUT/iwd-build"
        IWD_INSTALL="$IWD_BLD/install"
        IWD_SRC="$IWD_BLD/iwd-$IWD_VER"
        IWD_BIN=/tmp/tools-stage/out/sbin/iwd
        IWCTL_BIN=/tmp/tools-stage/out/sbin/iwctl

        if [ -x "$IWD_BIN" ] && [ -x "$IWCTL_BIN" ]; then
                return 0
        fi

        echo "[mk] building ncurses + readline + iwd-$IWD_VER..."
        mkdir -p "$IWD_BLD" /tmp/tools-stage/out/sbin

        # ---- ncurses (static, tinfow) ----
        if [ ! -f "$IWD_INSTALL/lib/libtinfow.a" ]; then
                if [ ! -d "$IWD_BLD/ncurses-$NCURSES_VER" ]; then
                        curl -fsSL -o "$IWD_BLD/ncurses.tar.gz" \
                                "https://ftp.gnu.org/pub/gnu/ncurses/ncurses-${NCURSES_VER}.tar.gz"
                        tar -C "$IWD_BLD" -xzf "$IWD_BLD/ncurses.tar.gz"
                fi
                (
                        cd "$IWD_BLD/ncurses-$NCURSES_VER"
                        ./configure \
                                --host="${CROSS_COMPILE%-}" \
                                --prefix="$IWD_INSTALL" \
                                --without-progs --without-tests \
                                --without-cxx-binding --without-ada \
                                --without-debug --without-shared \
                                --enable-pc-files --with-termlib \
                                --with-pkg-config-libdir="$IWD_INSTALL/lib/pkgconfig" \
                                --with-default-terminfo-dir=/usr/share/terminfo \
                                CFLAGS='-Os -fPIC' \
                                >/dev/null
                        make -j"$JOBS" >/dev/null 2>&1
                        # `make install` fails on terminfo data step (needs
                        # native tic); the static libs install fine on the
                        # first pass before the failure, which is all iwd
                        # cares about.
                        make install >/dev/null 2>&1 || true
                )
        fi

        # ---- readline (static, against tinfow) ----
        if [ ! -f "$IWD_INSTALL/lib/libreadline.a" ]; then
                if [ ! -d "$IWD_BLD/readline-$READLINE_VER" ]; then
                        curl -fsSL -o "$IWD_BLD/readline.tar.gz" \
                                "https://ftp.gnu.org/pub/gnu/readline/readline-${READLINE_VER}.tar.gz"
                        tar -C "$IWD_BLD" -xzf "$IWD_BLD/readline.tar.gz"
                fi
                (
                        cd "$IWD_BLD/readline-$READLINE_VER"
                        ./configure \
                                --host="${CROSS_COMPILE%-}" \
                                --prefix="$IWD_INSTALL" \
                                --disable-shared --enable-static \
                                --with-curses \
                                bash_cv_wcwidth_broken=no \
                                CFLAGS="-Os -fPIC -I$IWD_INSTALL/include" \
                                LDFLAGS="-L$IWD_INSTALL/lib" \
                                LIBS='-ltinfow' \
                                >/dev/null
                        make -j"$JOBS" >/dev/null 2>&1
                        make install >/dev/null 2>&1 || true
                )
                # readline ships no pkg-config; iwd uses pkg-config to find
                # it, so synthesize a .pc that points at the static install.
                cat > "$IWD_INSTALL/lib/pkgconfig/readline.pc" <<EOF
prefix=$IWD_INSTALL
exec_prefix=\${prefix}
libdir=\${exec_prefix}/lib
includedir=\${prefix}/include

Name: readline
Description: GNU readline (static)
Version: $READLINE_VER
Libs: -L\${libdir} -lreadline -ltinfow
Cflags: -I\${includedir}
EOF
        fi

        # ---- iwd ----
        if [ ! -d "$IWD_SRC" ]; then
                curl -fsSL -o "$IWD_BLD/iwd.tar.xz" \
                        "https://www.kernel.org/pub/linux/network/wireless/iwd-${IWD_VER}.tar.xz"
                tar -C "$IWD_BLD" -xf "$IWD_BLD/iwd.tar.xz"
        fi
        (
                cd "$IWD_SRC"
                make distclean >/dev/null 2>&1 || true
                PKG_CONFIG_PATH="$IWD_INSTALL/lib/pkgconfig" \
                ./configure \
                        --host="${CROSS_COMPILE%-}" \
                        --prefix=/usr \
                        --disable-systemd-service \
                        --disable-dbus-policy \
                        --disable-monitor \
                        >/dev/null
                # rst2man isn't available; the Makefile's man-page rule
                # only checks for file existence. Touch placeholders so
                # the build doesn't trip over them.
                for f in src/iwd.8 src/iwd.debug.7 src/iwd.config.5 \
                         src/iwd.network.5 src/iwd.ap.5 \
                         client/iwctl.1 client/iwd-decrypt-profile.1; do
                        touch "$f"
                done
                # iwd's automake doesn't wire READLINE_CFLAGS into
                # client/*.o compile lines (it conditionalizes on
                # libedit instead). Inject the readline include via
                # AM_CFLAGS at make time, restoring the -fvisibility
                # default the upstream rule sets.
                make -j"$JOBS" V=0 \
                        AM_CFLAGS="-I$IWD_INSTALL/include -fvisibility=hidden" \
                        >/dev/null 2>&1
        )
        install -m 0755 "$IWD_SRC/src/iwd"      "$IWD_BIN"
        install -m 0755 "$IWD_SRC/client/iwctl" "$IWCTL_BIN"
        "${CROSS_COMPILE}strip" "$IWD_BIN" "$IWCTL_BIN" 2>/dev/null || true
        echo "[mk] iwd: $(du -h "$IWD_BIN" | awk '{print $1}'), iwctl: $(du -h "$IWCTL_BIN" | awk '{print $1}')"
}

phase_kernel() {
        # Bake the build tag (e.g. -sdccv7-42) into the kernel version
        # string so uname -r, dmesg's "Linux version", oops dumps,
        # /proc/version, and modules_install dir all carry it.
        # Kbuild combines this with -g<gitsha>-dirty from setlocalversion.
        export LOCALVERSION="-$IMG_TAG"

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
                echo "[mk] zImage + dtb (LOCALVERSION=$LOCALVERSION)..."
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
        if [ -f "$FBROTATE_SRC" ]; then
                echo "[mk] fb-rotate..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -I"$HDRS/include" \
                        -o "$FBROTATE" "$FBROTATE_SRC"
                "${CROSS_COMPILE}strip" "$FBROTATE"
        fi
        if [ -d "$HWDAEMON_DIR" ]; then
                echo "[mk] hwdaemon..."
                # Multi-TU build: one .c per job under hwdaemon/, plus
                # log.c + main.c. Compile-link in one shot.
                "${CROSS_COMPILE}gcc" -static -O2 -Wall -pthread \
                        -I"$HDRS/include" -I"$HWDAEMON_DIR" \
                        -o "$HWDAEMON" "$HWDAEMON_DIR"/*.c
                "${CROSS_COMPILE}strip" "$HWDAEMON"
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
        if [ -f "$MEMCAT_SRC" ]; then
                echo "[mk] memcat..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall \
                        -o "$MEMCAT" "$MEMCAT_SRC"
                "${CROSS_COMPILE}strip" "$MEMCAT"
        fi
}

# Always-built helper (shipped in both full and min initramfs).
phase_mmcblkflash() {
        if [ -f "$MMCBLKFLASH_SRC" ]; then
                echo "[mk] mmc-blk-flash..."
                "${CROSS_COMPILE}gcc" -static -O2 -Wall -Werror \
                        -o "$MMCBLKFLASH" "$MMCBLKFLASH_SRC"
                "${CROSS_COMPILE}strip" "$MMCBLKFLASH"
        fi
}

phase_initramfs_files_micro() {
        echo "[mk] writing MICRO initramfs userspace config..."
        mkdir -p "$INITRAMFS/etc"

        cat > "$INITRAMFS/init.sh" <<'INIT_EOF'
#!/bin/busybox sh
busybox mount -t proc     proc /proc
busybox mount -t sysfs    sys  /sys
busybox mount -t devtmpfs dev  /dev 2>/dev/null || true
busybox mount -t devpts   devpts /dev/pts 2>/dev/null || true
busybox mount -t tmpfs    tmp  /tmp
busybox echo "" > /dev/console 2>/dev/null
busybox echo "=== speedy-boot-micro: shell respawn on ttyGS0 ===" > /dev/console 2>/dev/null

# Bring up USB ethernet so nc-pipe file transfers from the build host
# work. No dropbear in this image -- transfer with:
#   host$ nc -q1 192.168.7.2 9999 < tools.sqfs
#   speedy# nc -l -p 9999 > /tmp/tools.sqfs
(
        for i in 1 2 3 4 5 6 7 8 9 10; do
                [ -d /sys/class/net/usb0 ] && break
                busybox sleep 1
        done
        if [ ! -d /sys/class/net/usb0 ]; then
                busybox echo "boot-micro: usb0 never appeared" > /dev/kmsg
                exit 0
        fi
        # IPv6 off (chipidea NDP timer bug -- same as full build).
        busybox echo 1 > /proc/sys/net/ipv6/conf/all/disable_ipv6     2>/dev/null
        busybox echo 1 > /proc/sys/net/ipv6/conf/default/disable_ipv6 2>/dev/null
        busybox echo 1 > /proc/sys/net/ipv6/conf/usb0/disable_ipv6    2>/dev/null
        busybox ifconfig usb0 192.168.7.2 netmask 255.255.255.0 up
        busybox echo "boot-micro: usb0 up on 192.168.7.2/24 (nc transfers ready)" > /dev/kmsg
) &

# PID 1 must not exit. Respawn /bin/sh on console disconnect /
# user exit so the kernel stays up.
while busybox true; do
        busybox setsid -c /bin/sh < /dev/console > /dev/console 2>&1
        busybox echo "init.sh: shell exited (status $?), respawning" > /dev/kmsg 2>/dev/null
        busybox sleep 1
done
INIT_EOF
        chmod +x "$INITRAMFS/init.sh"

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
dir /opt 0755 0 0
dir /usr 0755 0 0
dir /usr/share 0755 0 0
dir /usr/share/udhcpc 0755 0 0
file /usr/share/udhcpc/default.script $HERE/udhcpc-default.sh 0755 0 0
slink /etc/dbus-1        /opt/etc/dbus-1        0755 0 0
slink /usr/share/dbus-1  /opt/usr/share/dbus-1  0755 0 0
file /bin/busybox $INITRAMFS/busybox-min 0755 0 0
file /bin/memcat $INITRAMFS/memcat 0755 0 0
slink /sbin/init     /bin/busybox 0755 0 0
slink /bin/sh        /bin/busybox 0755 0 0
slink /bin/mount     /bin/busybox 0755 0 0
slink /bin/umount    /bin/busybox 0755 0 0
slink /sbin/modprobe /bin/busybox 0755 0 0
slink /sbin/insmod   /bin/busybox 0755 0 0
slink /sbin/rmmod    /bin/busybox 0755 0 0
slink /sbin/lsmod    /bin/busybox 0755 0 0
slink /sbin/depmod   /bin/busybox 0755 0 0
slink /sbin/i2cdetect /bin/busybox 0755 0 0
slink /sbin/i2cget    /bin/busybox 0755 0 0
slink /sbin/i2cset    /bin/busybox 0755 0 0
slink /sbin/i2cdump   /bin/busybox 0755 0 0
slink /sbin/i2ctransfer /bin/busybox 0755 0 0
slink /sbin/reboot   /bin/busybox 0755 0 0
slink /sbin/mdev     /bin/busybox 0755 0 0
slink /sbin/ifconfig /bin/busybox 0755 0 0
slink /sbin/ip       /bin/busybox 0755 0 0
slink /bin/nc        /bin/busybox 0755 0 0
slink /bin/cat       /bin/busybox 0755 0 0
slink /bin/cp        /bin/busybox 0755 0 0
slink /bin/mv        /bin/busybox 0755 0 0
slink /bin/rm        /bin/busybox 0755 0 0
slink /bin/ls        /bin/busybox 0755 0 0
slink /bin/mkdir     /bin/busybox 0755 0 0
slink /bin/chmod     /bin/busybox 0755 0 0
slink /bin/ln        /bin/busybox 0755 0 0
slink /bin/dd        /bin/busybox 0755 0 0
slink /bin/dmesg     /bin/busybox 0755 0 0
slink /bin/echo      /bin/busybox 0755 0 0
slink /bin/sleep     /bin/busybox 0755 0 0
slink /bin/ps        /bin/busybox 0755 0 0
slink /bin/kill      /bin/busybox 0755 0 0
slink /bin/grep      /bin/busybox 0755 0 0
slink /bin/sed       /bin/busybox 0755 0 0
slink /bin/awk       /bin/busybox 0755 0 0
slink /bin/head      /bin/busybox 0755 0 0
slink /bin/tail      /bin/busybox 0755 0 0
slink /bin/wc        /bin/busybox 0755 0 0
slink /bin/df        /bin/busybox 0755 0 0
slink /bin/free      /bin/busybox 0755 0 0
slink /bin/hexdump   /bin/busybox 0755 0 0
slink /bin/vi        /bin/busybox 0755 0 0
file /init $INITRAMFS/init.sh 0755 0 0
INITLIST_EOF
        stage_wifi_psk
}

phase_initramfs_files_min() {
        echo "[mk] writing MINIMAL initramfs userspace config..."
        mkdir -p "$INITRAMFS/etc"

        cat > "$INITRAMFS/init.sh" <<'INIT_EOF'
#!/bin/busybox sh
busybox mount -t proc     proc /proc
busybox mount -t sysfs    sys  /sys
busybox mount -t devtmpfs dev  /dev 2>/dev/null || true
busybox mount -t devpts   devpts /dev/pts 2>/dev/null || true
busybox mount -t tmpfs    tmp  /tmp
busybox echo "" > /dev/console 2>/dev/null
busybox echo "=== speedy-boot-min: shell respawn on ttyGS0 ===" > /dev/console 2>/dev/null

# Bring up USB ethernet + dropbear in the background so scp from the
# build host works (we use this to push tools sqfs onto a runtime mount
# without rebuilding the cpio).
(
        for i in 1 2 3 4 5 6 7 8 9 10; do
                [ -d /sys/class/net/usb0 ] && break
                busybox sleep 1
        done
        if [ ! -d /sys/class/net/usb0 ]; then
                busybox echo "boot-min: usb0 never appeared" > /dev/kmsg
                exit 0
        fi
        # IPv6 off (chipidea NDP timer bug -- same as full build).
        busybox echo 1 > /proc/sys/net/ipv6/conf/all/disable_ipv6     2>/dev/null
        busybox echo 1 > /proc/sys/net/ipv6/conf/default/disable_ipv6 2>/dev/null
        busybox echo 1 > /proc/sys/net/ipv6/conf/usb0/disable_ipv6    2>/dev/null
        busybox ifconfig usb0 192.168.7.2 netmask 255.255.255.0 up

        busybox mkdir -p /etc/dropbear
        [ -s /etc/dropbear/dropbear_ed25519_host_key ] || \
                /sbin/dropbearkey -t ed25519 \
                        -f /etc/dropbear/dropbear_ed25519_host_key >/dev/null 2>&1
        [ -s /etc/dropbear/dropbear_rsa_host_key ] || \
                /sbin/dropbearkey -t rsa -s 2048 \
                        -f /etc/dropbear/dropbear_rsa_host_key >/dev/null 2>&1
        /sbin/dropbear -R -p 22 > /dev/kmsg 2>&1
        busybox echo "boot-min: dropbear on 192.168.7.2:22, scp ready" > /dev/kmsg
) &

# PID 1 must not exit. Respawn /bin/sh on console disconnect /
# user exit so the kernel stays up. setsid + redirect to /dev/console
# ensures we re-acquire the controlling tty each iteration.
while busybox true; do
        busybox setsid -c /bin/sh < /dev/console > /dev/console 2>&1
        busybox echo "init.sh: shell exited (status $?), respawning" > /dev/kmsg 2>/dev/null
        busybox sleep 1
done
INIT_EOF
        chmod +x "$INITRAMFS/init.sh"

        # Minimal user database: dropbear's PAM-less pubkey path needs an
        # /etc/passwd entry for the login user so the SFTP / scp subsystem
        # can chdir into $HOME. shadow has "*" for the password field
        # because we built dropbear pubkey-only (no crypt()).
        # messagebus user (uid 0, gid 0) for dbus-daemon -- its system.conf
        # declares <user>messagebus</user> for drop-privs. Mapping to root
        # leaves the bus running as root, which is fine for our single-
        # purpose local-only system bus.
        cat > "$INITRAMFS/etc/passwd" <<'PASSWD_EOF'
root:x:0:0:root:/root:/bin/sh
messagebus:x:0:0:DBus messagebus:/var/lib/dbus:/bin/false
PASSWD_EOF
        cat > "$INITRAMFS/etc/shadow" <<'SHADOW_EOF'
root:*:18000:0:99999:7:::
SHADOW_EOF
        # /etc/group: wheel + netdev + messagebus added at gid 0 so the
        # Alpine-shipped dbus system.conf resolves them (its <policy
        # group="wheel"> / "netdev"> blocks would otherwise warn, and
        # the daemon's drop-privs-to-messagebus would fatal-out). All
        # three map to root so no separate uid/gid space is needed.
        cat > "$INITRAMFS/etc/group" <<'GROUP_EOF'
root:x:0:
wheel:x:0:
netdev:x:0:
messagebus:x:0:
GROUP_EOF

        # Authorized keys (same merge policy as the full build) + the
        # device-side outbound keypair from $OUT/.ssh/id_ed25519.
        mkdir -p "$OUT/.ssh"
        if [ ! -s "$OUT/.ssh/id_ed25519" ] || [ ! -s "$OUT/.ssh/id_ed25519.pub" ]; then
                echo "[mk] (min) generating $OUT/.ssh/id_ed25519 (no passphrase)"
                rm -f "$OUT/.ssh/id_ed25519" "$OUT/.ssh/id_ed25519.pub"
                ssh-keygen -q -t ed25519 -N "" -C "speedy-device" \
                        -f "$OUT/.ssh/id_ed25519"
        fi
        mkdir -p "$INITRAMFS/root/.ssh"
        install -m 0600 "$OUT/.ssh/id_ed25519"     "$INITRAMFS/root/.ssh/id_ed25519"
        install -m 0644 "$OUT/.ssh/id_ed25519.pub" "$INITRAMFS/root/.ssh/id_ed25519.pub"

        ak="$INITRAMFS/root/.ssh/authorized_keys"
        : > "$ak"
        [ -n "${DROPBEAR_AUTHKEY:-}" ] && printf '%s\n' "$DROPBEAR_AUTHKEY" >> "$ak"
        for k in "$HOME/.ssh/id_ed25519.pub" "$HOME/.ssh/id_rsa.pub" \
                 "$HOME/.ssh/authorized_keys" \
                 "$OUT/.ssh/authorized_keys" \
                 "$OUT/.ssh/"*.pub; do
                [ -s "$k" ] && cat "$k" >> "$ak"
        done
        if [ -s "$ak" ]; then
                awk 'NF && $1 !~ /^#/ && !seen[$0]++' "$ak" > "$ak.tmp" && \
                        mv "$ak.tmp" "$ak"
        fi
        if [ ! -s "$ak" ]; then
                if [ ! -s "$OUT/speedy_id_ed25519" ]; then
                        ssh-keygen -q -t ed25519 -N "" -C "speedy-bringup" \
                                -f "$OUT/speedy_id_ed25519"
                fi
                cat "$OUT/speedy_id_ed25519.pub" > "$ak"
        fi
        echo "[mk] (min) authorized_keys: $(wc -l < "$ak") key(s)"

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
dir /opt 0755 0 0
dir /usr 0755 0 0
dir /usr/share 0755 0 0
dir /usr/share/udhcpc 0755 0 0
file /usr/share/udhcpc/default.script $HERE/udhcpc-default.sh 0755 0 0
slink /etc/dbus-1        /opt/etc/dbus-1        0755 0 0
slink /usr/share/dbus-1  /opt/usr/share/dbus-1  0755 0 0
dir /root 0700 0 0
dir /root/.ssh 0700 0 0
file /etc/passwd $INITRAMFS/etc/passwd 0644 0 0
file /etc/shadow $INITRAMFS/etc/shadow 0600 0 0
file /etc/group  $INITRAMFS/etc/group  0644 0 0
file /root/.ssh/authorized_keys $INITRAMFS/root/.ssh/authorized_keys 0600 0 0
file /bin/busybox $INITRAMFS/busybox-min 0755 0 0
file /sbin/dropbearmulti $INITRAMFS/dropbearmulti 0755 0 0
slink /sbin/dropbear        /sbin/dropbearmulti 0755 0 0
slink /sbin/dropbearkey     /sbin/dropbearmulti 0755 0 0
slink /sbin/scp             /sbin/dropbearmulti 0755 0 0
slink /sbin/dbclient        /sbin/dropbearmulti 0755 0 0
slink /sbin/ssh             /sbin/dropbearmulti 0755 0 0
# Curated busybox applet set: just enough to fix things from a serial
# shell + accept an scp upload. No coreutils-via-busybox grab-bag.
slink /sbin/init     /bin/busybox 0755 0 0
slink /bin/sh        /bin/busybox 0755 0 0
slink /bin/mount     /bin/busybox 0755 0 0
slink /bin/umount    /bin/busybox 0755 0 0
slink /sbin/modprobe /bin/busybox 0755 0 0
slink /sbin/insmod   /bin/busybox 0755 0 0
slink /sbin/rmmod    /bin/busybox 0755 0 0
slink /sbin/lsmod    /bin/busybox 0755 0 0
slink /sbin/depmod   /bin/busybox 0755 0 0
slink /sbin/i2cdetect /bin/busybox 0755 0 0
slink /sbin/i2cget    /bin/busybox 0755 0 0
slink /sbin/i2cset    /bin/busybox 0755 0 0
slink /sbin/i2cdump   /bin/busybox 0755 0 0
slink /sbin/i2ctransfer /bin/busybox 0755 0 0
slink /sbin/reboot   /bin/busybox 0755 0 0
slink /sbin/mdev     /bin/busybox 0755 0 0
slink /sbin/ifconfig /bin/busybox 0755 0 0
slink /sbin/ip       /bin/busybox 0755 0 0
slink /sbin/route    /bin/busybox 0755 0 0
slink /bin/cat       /bin/busybox 0755 0 0
slink /bin/cp        /bin/busybox 0755 0 0
slink /bin/mv        /bin/busybox 0755 0 0
slink /bin/rm        /bin/busybox 0755 0 0
slink /bin/ls        /bin/busybox 0755 0 0
slink /bin/mkdir     /bin/busybox 0755 0 0
slink /bin/rmdir     /bin/busybox 0755 0 0
slink /bin/chmod     /bin/busybox 0755 0 0
slink /bin/chown     /bin/busybox 0755 0 0
slink /bin/ln        /bin/busybox 0755 0 0
slink /bin/dd        /bin/busybox 0755 0 0
slink /bin/dmesg     /bin/busybox 0755 0 0
slink /bin/echo      /bin/busybox 0755 0 0
slink /bin/sleep     /bin/busybox 0755 0 0
slink /bin/ps        /bin/busybox 0755 0 0
slink /bin/kill      /bin/busybox 0755 0 0
slink /bin/grep      /bin/busybox 0755 0 0
slink /bin/sed       /bin/busybox 0755 0 0
slink /bin/awk       /bin/busybox 0755 0 0
slink /bin/head      /bin/busybox 0755 0 0
slink /bin/tail      /bin/busybox 0755 0 0
slink /bin/find      /bin/busybox 0755 0 0
slink /bin/wc        /bin/busybox 0755 0 0
slink /bin/tar       /bin/busybox 0755 0 0
slink /bin/gunzip    /bin/busybox 0755 0 0
slink /bin/df        /bin/busybox 0755 0 0
slink /bin/free      /bin/busybox 0755 0 0
slink /bin/hexdump   /bin/busybox 0755 0 0
slink /bin/vi        /bin/busybox 0755 0 0
file /sbin/panic $HERE/panic.sh 0755 0 0
file /sbin/debug-mmci $HERE/debug-mmci.sh 0755 0 0
file /sbin/debug-brcm $HERE/debug-brcm.sh 0755 0 0
file /sbin/debug-sdio $HERE/debug-sdio.sh 0755 0 0
file /sbin/debug-wq $HERE/debug-wq.sh 0755 0 0
file /sbin/dump-mmci-regs $HERE/dump-mmci-regs.sh 0755 0 0
file /sbin/dumpstack $HERE/dumpstack.sh 0755 0 0
file /sbin/pskconnect $HERE/pskconnect.sh 0755 0 0
file /sbin/vib-off $HERE/vib-off.sh 0755 0 0
file /init $INITRAMFS/init.sh 0755 0 0
INITLIST_EOF
        stage_wifi_psk
}

phase_initramfs_files() {
        if [ "$MICRO" = 1 ]; then
                phase_initramfs_files_micro
                return
        fi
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
# Pseudo-filesystems. rcS calls `mount -a -t <type>` against this in
# dependency order so the mountpoints under sysfs exist by the time
# debugfs/pstore are reached.
proc            /proc              proc      defaults  0 0
sysfs           /sys               sysfs     defaults  0 0
devtmpfs        /dev               devtmpfs  defaults  0 0
devpts          /dev/pts           devpts    defaults  0 0
tmpfs           /tmp               tmpfs     defaults  0 0
tmpfs           /run               tmpfs     defaults  0 0
# debugfs: /sys/kernel/debug/gpio, /sys/kernel/debug/regmap, sdcc
# verbose trace toggles via debugfs symlinks. Lives under sysfs so
# this entry has to be mounted AFTER /sys above.
debugfs         /sys/kernel/debug  debugfs   defaults  0 0
# pstore: last-boot kmsg / oops capture from the ramoops region
# declared in DT (reserved-memory/ramoops@2fc00000). Required for the
# tty2 last-boot kmsg-pager. Lives under sysfs too.
pstore          /sys/fs/pstore     pstore    defaults  0 0
FSTAB_EOF

        # messagebus user (uid 0, gid 0) for dbus-daemon -- its system.conf
        # declares <user>messagebus</user> for drop-privs. Mapping to root
        # leaves the bus running as root, which is fine for our single-
        # purpose local-only system bus.
        cat > "$INITRAMFS/etc/passwd" <<'PASSWD_EOF'
root:x:0:0:root:/root:/bin/sh
messagebus:x:0:0:DBus messagebus:/var/lib/dbus:/bin/false
PASSWD_EOF
        cat > "$INITRAMFS/etc/shadow" <<'SHADOW_EOF'
root:*:18000:0:99999:7:::
SHADOW_EOF
        # /etc/group: wheel + netdev + messagebus added at gid 0 so the
        # Alpine-shipped dbus system.conf resolves them (its <policy
        # group="wheel"> / "netdev"> blocks would otherwise warn, and
        # the daemon's drop-privs-to-messagebus would fatal-out). All
        # three map to root so no separate uid/gid space is needed.
        cat > "$INITRAMFS/etc/group" <<'GROUP_EOF'
root:x:0:
wheel:x:0:
netdev:x:0:
messagebus:x:0:
GROUP_EOF
        # Login shells (`-/bin/sh` in inittab) source /etc/profile. Put
        # /opt/{sbin,bin} ahead of system paths so tools we drop in via
        # tools-sdccv5-NN.tgz (iw, wpa_supplicant, tailscale, ...) win
        # over older copies, and /usr/local/{sbin,bin} after them as a
        # secondary local-overlay slot. /opt paths are safe in PATH
        # even if /cache/opt isn't bind-mounted yet -- a non-existent
        # directory in PATH is silently skipped by exec(3).
        cat > "$INITRAMFS/etc/profile" <<'PROFILE_EOF'
export PATH=/opt/sbin:/opt/bin:/usr/local/sbin:/usr/local/bin:/sbin:/bin:/usr/sbin:/usr/bin
# busybox ash login shells read /etc/profile but don't resolve HOME from
# /etc/passwd the way login(1) would, so without this `$HOME` falls
# through to whatever init exported (typically `/`). Dropbear sets HOME
# itself from the passwd lookup, so SSH sessions aren't affected; this
# is for serial-console + ttyN logins.
export HOME=/root
cd "$HOME"
PROFILE_EOF
        # Pre-seed /root/.ssh/authorized_keys with pubkeys for root@device.
        # Sources merged into one file (de-duplicated):
        #   1. $DROPBEAR_AUTHKEY env var (single pubkey, contents raw)
        #   2. $HOME/.ssh/id_ed25519.pub and id_rsa.pub on the build host
        #   3. $HOME/.ssh/authorized_keys on the build host (so any user who
        #      can log into this build host can also reach the device)
        #   4. $OUT/.ssh/authorized_keys and $OUT/.ssh/*.pub -- drop keys
        #      here to ship them on the device without touching $HOME
        #   5. Auto-generated $OUT/speedy_id_ed25519 keypair if no other key
        #      was found (private half kept in $OUT so `ssh -i ...` works
        #      from this build host straight away)
        # Ensure $OUT/.ssh/id_ed25519 + .pub exist (regenerate if missing,
        # no passphrase). The keypair lives in $OUT so it persists across
        # `make clean` of the kernel tree but not across explicit OUT
        # wipes; the .pub gets merged into authorized_keys below and the
        # private key is shipped to /root/.ssh/id_ed25519 on the device
        # so it can ssh OUT to other hosts without per-build regen.
        mkdir -p "$OUT/.ssh"
        if [ ! -s "$OUT/.ssh/id_ed25519" ] || [ ! -s "$OUT/.ssh/id_ed25519.pub" ]; then
                echo "[mk] generating $OUT/.ssh/id_ed25519 (no passphrase)"
                rm -f "$OUT/.ssh/id_ed25519" "$OUT/.ssh/id_ed25519.pub"
                ssh-keygen -q -t ed25519 -N "" -C "speedy-device" \
                        -f "$OUT/.ssh/id_ed25519"
        fi

        mkdir -p "$INITRAMFS/root/.ssh"
        # Stage the device-side keypair for outbound ssh.
        install -m 0600 "$OUT/.ssh/id_ed25519"     "$INITRAMFS/root/.ssh/id_ed25519"
        install -m 0644 "$OUT/.ssh/id_ed25519.pub" "$INITRAMFS/root/.ssh/id_ed25519.pub"

        ak="$INITRAMFS/root/.ssh/authorized_keys"
        : > "$ak"
        [ -n "${DROPBEAR_AUTHKEY:-}" ] && printf '%s\n' "$DROPBEAR_AUTHKEY" >> "$ak"
        for k in "$HOME/.ssh/id_ed25519.pub" "$HOME/.ssh/id_rsa.pub" \
                 "$HOME/.ssh/authorized_keys" \
                 "$OUT/.ssh/authorized_keys" \
                 "$OUT/.ssh/"*.pub; do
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
# hwdaemon: userspace glue for input -> display state (slider switch
# -> fbcon rotation, ...). respawn on exit; the daemon is small and
# resyncs initial state on each start so picking up a fresh process
# is harmless.
::respawn:/bin/hwdaemon
# tty1 is the on-screen LIVE kmsg view (/dev/kmsg with tail-follow).
# tty2 is the on-screen LAST-BOOT kmsg from pstore ramoops -- survives
#      hard lockups + warm reboots where the live console never drained
#      the wedge-point printks to USB serial. Falls through to a shell
#      if no pstore data exists yet (first boot, cold reboot).
# tty3/4 are interactive shells. Switch consoles with Alt+Right / Left
# (Alt+F1..F4 also works) via speedy-matrix-keypad-poll's Alt+arrow
# keycodes -> kbd handler's DecrConsole / IncrConsole bindings.
# tty1-4 all run interactive shells. The kmsg-pager / kmsg-pager-pstore
# launches were eating CPU + drawing to the screen for traces we already
# tail via the USB serial console. `dmesg | less` from any tty if you
# want them on-screen on demand.
tty1::respawn:-/bin/sh
tty2::respawn:-/bin/sh
tty3::respawn:-/bin/sh
tty4::respawn:-/bin/sh
::ctrlaltdel:/sbin/reboot
::shutdown:/bin/umount -a -r
INITTAB_EOF

        cat > "$INITRAMFS/etc/rcS" <<'RCS_EOF'
#!/bin/sh
# Mount the pseudo-fs's from /etc/fstab in dependency order. proc has to
# come first because busybox `mount -a` reads /proc/filesystems and
# /proc/mounts; without /proc, `mount -a` won't know what's already
# mounted and will try to remount or fail silently. After proc + sysfs
# are up, one bulk `mount -a` brings up the rest (devtmpfs, devpts,
# tmpfs x2, debugfs, pstore).
#
# devtmpfs is special: when it mounts on /dev, it masks any /dev/pts
# pre-staged in the initramfs cpio, so we have to mkdir post-mount or
# devpts has no mountpoint. mount -a covers the order: devtmpfs before
# devpts in fstab and mkdir -p between them here.
# PATH for all child processes spawned by rcS + non-login respawned
# shells (busybox sh under inittab without the `-` prefix). Login
# shells (`-/bin/sh`) re-set this from /etc/profile, and dropbear
# uses its compiled-in DEFAULT_PATH for SSH sessions -- so this is
# the rcS-side belt to those two suspenders.
export PATH=/usr/local/sbin:/usr/local/bin:/sbin:/bin:/usr/sbin:/usr/bin
mount -t proc  proc /proc  2>/dev/null
mount -t sysfs sys  /sys   2>/dev/null
mount -t devtmpfs dev /dev 2>/dev/null
mkdir -p /dev/pts /sys/kernel/debug /sys/fs/pstore /tmp /run
mount -a 2>/dev/null

# /usr/local from local.tgz (cross-built iw + future statically linked
# helpers). The tarball is rooted at usr/local/ so it deploys via
# `tar xzf local.tgz -C /cache` and we bind-mount the result here.
# Skip silently if /cache isn't mounted yet (sdcc not loaded, eMMC
# bring-up still pending) or the tree wasn't deployed -- the system
# still works, the tools just aren't on PATH.
if [ -d /cache/usr/local ]; then
        mount --bind /cache/usr/local /usr/local 2>/dev/null \
                && echo "/usr/local <- /cache/usr/local" > /dev/kmsg
fi

# Rebuild module dependency database. The initramfs cpio packer doesn't
# run depmod on the host (the kernel version isn't known until kbuild
# finishes), so /lib/modules/<ver>/modules.dep is missing -- modprobe
# would then load modules without resolving deps and we'd see
# "Unknown symbol cfg80211_*" type errors from brcmfmac. depmod -a
# rebuilds the dep graph in-place at boot.
#
# Log diagnostics to /dev/kmsg so an off-target kernel version (the
# usual cause of `modprobe foo: No such module`) is immediately
# obvious in dmesg. Errors from depmod itself also surface.
echo "rcS: kernel=$(uname -r)" > /dev/kmsg
echo "rcS: /lib/modules dirs: $(ls /lib/modules 2>/dev/null | tr '\n' ' ')" > /dev/kmsg
depmod -a > /tmp/depmod.log 2>&1
if [ -s /tmp/depmod.log ]; then
        echo "rcS: depmod -a had output (see /tmp/depmod.log):" > /dev/kmsg
        head -5 /tmp/depmod.log > /dev/kmsg
fi
mod_count=$(find /lib/modules -name '*.ko' 2>/dev/null | wc -l)
echo "rcS: depmod done; $mod_count .ko files visible under /lib/modules" > /dev/kmsg
# Watchdog pinger. softdog (CONFIG_SOFT_WATCHDOG) exposes /dev/watchdog
# which auto-fires emergency_restart() if no userspace ping for the
# configured timeout. busybox watchdog applet opens the device and
# kicks it every T/2 seconds. Default timer 60s -> auto-reboot 60s
# after init or rcS dies. -T 60 sets the device timeout; -t 20 the
# ping interval; & disowns so rcS continues. If softdog isn't loaded
# (e.g. boot-min image), /dev/watchdog doesn't exist and the applet
# silently exits.
# Arm-and-leave hw watchdog without a userspace kicker. Opening
# /dev/watchdog calls qcom_wdt_start() (qcom-wdt has no auto-start in
# probe), which writes WDT_EN=1. The single dd byte kicks it once
# (resetting BARK timer to full timeout). The close-on-dd-exit would
# normally stop the watchdog -- but CONFIG_WATCHDOG_NOWAYOUT=y forces
# the framework to ignore that close, so the hardware stays armed
# with no further kicks. BARK fires (timeout - pretimeout) =
# 30-5 = 25 s after this dd if nothing else opens /dev/watchdog --
# enough to let the auto-modprobe sequence below run to completion
# OR wedge, in either case panic + ramoops + fastboot. Output goes
# to /dev/null to suppress dd's stderr summary.
# DISABLED while we hunt the HBOOT reboot-reason SMEM slot. With
# brcmfmac autoload off (nothing to wedge) and no kicker, BARK would
# spontaneously fire ~25 s after this dd and yank us into fastboot
# every time -- ruins the manual `reboot`/`reboot -f bootloader`
# cycles we need for slot discovery. Re-enable once we have a
# confirmed pre-poke working.
# RE-ENABLED for WiFi bring-up testing. With brcmfmac auto-modprobe still
# off and the user manually running test-wifi from SSH, BARK firing ~25s
# after this dd means: if test-wifi wedges the kernel (current symptom:
# kbd + USB dead), the HW watchdog hard-resets the SoC and HBOOT routes
# us back to fastboot. Without this, the only recovery is battery pull
# (which is awkward on Speedy, takes ~2 min of trying any combo).
[ -c /dev/watchdog ] && dd if=/dev/zero of=/dev/watchdog bs=1 count=1 \
	2>/dev/null

# Magic SysRq runtime gate. CONFIG_MAGIC_SYSRQ=y compiles the handler
# in but /proc/sys/kernel/sysrq defaults to 0 (off) for security on
# stock systems. Enable everything for bring-up so the keypad chord
# (Fn+Ctrl+<letter>) and userspace `echo X > /proc/sysrq-trigger`
# both work. 1 = all, 0 = none, bitmask for per-feature gating.
echo 1 > /proc/sys/kernel/sysrq 2>/dev/null

# Userspace firmware-loader fallback. When CONFIG_FW_LOADER_USER_HELPER
# is on and a request_firmware() call doesn't find /lib/firmware/<file>
# on the direct path, the kernel calls $kernel.hotplug (this path) with
# SUBSYSTEM=firmware ACTION=add + $FIRMWARE/$DEVPATH in the env. Our
# /sbin/hotplug feeds the file via /sys/$DEVPATH/{loading,data}.
# brcmfmac needs this for brcmfmac4329-sdio.bin / .txt when those land
# on an external sdcard mount that isn't in the initramfs.
# DISABLED in sdccv4-16: brcmfmac's request_firmware finds the .bin
# directly in /lib/firmware/brcm/ (embedded in initramfs), so the
# userhelper path is never needed. Leaving it set was wedging the
# request_firmware uevent path; suspected races with the kernel-side
# uevent processing when the helper script doesn't exist or returns
# slowly.
# echo /sbin/hotplug > /proc/sys/kernel/hotplug 2>/dev/null

# Modules that bring up additional input devices. matrix_keypad is =m
# because it races pm8058_gpio during the deferred-probe pass when
# fw_devlink=off (phase-2 hwspinlock work will let us turn it back on
# and make this =y instead).
modprobe matrix_keypad 2>/dev/null

# qcom-pcom-msm7x30 is built-in; no modprobe needed. clk-pcom /
# pinctrl-pcom / vreg-pcom framework providers stay disabled until
# sdccv2 phases 1-3 migrate the SDC driver off raw PCOM RPCs.

# Battery / charger telemetry over the qconcrpc bus. Binds to APP_BATT_PROG
# on the modem (sends GET_BATT_INFO + reads SMEM slot 105) and exposes
# /sys/class/power_supply/{battery,usb,ac}/ + charger_switch. hwdaemon's
# battery-monitor thread waits patiently if this isn't loaded yet, but
# loading it early means the multicolor LED and low-voltage WARN come up
# during boot rather than after the first poll-rescan cycle.
modprobe qconcrpc-battery-msm7x30 2>/dev/null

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
        # Disable IPv6 on usb0 before bringing it up. IPv6 NDP router
        # solicitation timer (addrconf_rs_timer) fires periodically and
        # triggers ndisc_send_skb -> eth_start_xmit -> chipidea
        # _ep_queue -> add_td_to_list -> dma_pool_alloc, which has a
        # NULL/corrupt deref bug under load on this driver (pstore
        # captured the oops twice). IPv4-only over usb-net is plenty
        # for the bring-up SSH session and skipping IPv6 keeps the
        # chipidea code path quiet.
        # Also disable IPv6 on `all` and `default` so any future
        # netdev (or a re-creation of usb0 after a disconnect) starts
        # IPv6-off. Without this, a chipidea disconnect/reconnect
        # rearms addrconf_rs_timer on the freshly-created usb0.
        echo 1 > /proc/sys/net/ipv6/conf/all/disable_ipv6 2>/dev/null
        echo 1 > /proc/sys/net/ipv6/conf/default/disable_ipv6 2>/dev/null
        echo 1 > /proc/sys/net/ipv6/conf/usb0/disable_ipv6 2>/dev/null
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

# Extract the iwd PSK tarball into /var/lib/iwd so iwd auto-associates.
# Files are tar-shipped instead of put in initramfs.list because SSIDs
# can contain spaces and gen_init_cpio splits paths on whitespace.
if [ -f /etc/iwd-psks.tar ]; then
        mkdir -p /var/lib/iwd
        chmod 0700 /var/lib/iwd
        tar -xf /etc/iwd-psks.tar -C /var/lib/iwd \
                && echo "iwd: PSKs extracted to /var/lib/iwd" > /dev/kmsg
        # Don't `rm` the tarball -- keeps the source available for
        # re-extract / inspection on a warm reboot or if iwd is
        # rmmod'd and restarted. Tarball is in tmpfs anyway, the
        # whole tree disappears at reboot.
fi

# Convert the build-host openssh-format id_ed25519 to dropbear's native
# format so dbclient picks it up automatically (its default identity is
# ~/.ssh/id_dropbear, parsed in dropbear-native format -- openssh format
# trips a "string too long" parser error). One-shot: skips if the
# converted key already exists. Backgrounded in its own subshell so the
# CRNG-init wait inside dropbearconvert doesn't stall foreground rcS;
# `ssh host` from the device just works once this completes (which is
# typically well before the user types anything).
(
        if [ -f /root/.ssh/id_ed25519 ] && [ ! -f /root/.ssh/id_dropbear ]; then
                /sbin/dropbearconvert openssh dropbear \
                        /root/.ssh/id_ed25519 /root/.ssh/id_dropbear \
                        > /dev/kmsg 2>&1 \
                        && chmod 0600 /root/.ssh/id_dropbear \
                        && echo "ssh: id_dropbear ready (converted from id_ed25519)" \
                                > /dev/kmsg
        fi
) &

# brcmfmac auto-modprobe disabled while we work on the SMEM reboot-
# reason slot discovery. Reboot reason scanner runs at core_initcall
# (qcom-msm7x30-restart.c) and logs every offset matching an HTC
# magic; debugfs at /sys/kernel/debug/msm7x30-smem/ exposes raw
# dump/poke/scan/items for live testing. Re-enable the auto-modprobe
# once we've identified + verified the slot.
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
dir /opt 0755 0 0
dir /usr 0755 0 0
dir /usr/share 0755 0 0
dir /usr/share/udhcpc 0755 0 0
file /usr/share/udhcpc/default.script $HERE/udhcpc-default.sh 0755 0 0
slink /etc/dbus-1        /opt/etc/dbus-1        0755 0 0
slink /usr/share/dbus-1  /opt/usr/share/dbus-1  0755 0 0
dir /etc/init.d 0755 0 0
dir /root 0700 0 0
dir /cache 0755 0 0
dir /usr 0755 0 0
dir /usr/local 0755 0 0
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
file /bin/fb-rotate $INITRAMFS/fb-rotate 0755 0 0
file /bin/hwdaemon $INITRAMFS/hwdaemon 0755 0 0
file /bin/rpc-test $INITRAMFS/rpc-test 0755 0 0
file /bin/evdev-watch $INITRAMFS/evdev-watch 0755 0 0
file /bin/gpio-watch $INITRAMFS/gpio-watch 0755 0 0
file /bin/kmsg-pager $INITRAMFS/kmsg-pager 0755 0 0
file /bin/kmsg-pager-pstore $HERE/kmsg-pager-pstore.sh 0755 0 0
file /bin/memcat $INITRAMFS/memcat 0755 0 0
file /bin/reboot-to $HERE/reboot-to.sh 0755 0 0
file /bin/arm-wedge $HERE/arm-wedge.sh 0755 0 0
file /sbin/hotplug $HERE/firmware-hotplug.sh 0755 0 0
file /sbin/panic $HERE/panic.sh 0755 0 0
file /sbin/debug-mmci $HERE/debug-mmci.sh 0755 0 0
file /sbin/debug-brcm $HERE/debug-brcm.sh 0755 0 0
file /sbin/debug-sdio $HERE/debug-sdio.sh 0755 0 0
file /sbin/debug-wq $HERE/debug-wq.sh 0755 0 0
file /sbin/dump-mmci-regs $HERE/dump-mmci-regs.sh 0755 0 0
file /sbin/dumpstack $HERE/dumpstack.sh 0755 0 0
file /sbin/pskconnect $HERE/pskconnect.sh 0755 0 0
file /sbin/vib-off $HERE/vib-off.sh 0755 0 0
file /bin/mount-local $HERE/mount-local.sh 0755 0 0
file /bin/load-wifi $HERE/load-wifi.sh 0755 0 0
file /bin/test-wifi $HERE/test-wifi.sh 0755 0 0
file /bin/test-wifi-mmci $HERE/test-wifi-mmci.sh 0755 0 0
file /bin/cycle-wifi-mmci $HERE/cycle-wifi-mmci.sh 0755 0 0
file /bin/mount-cache $HERE/mount-cache.sh 0755 0 0
file /bin/dump-mmci $HERE/dump-mmci.sh 0755 0 0
file /bin/dump-lk $HERE/dump-lk.sh 0755 0 0
file /bin/dump-pinctrl $HERE/dump-pinctrl.sh 0755 0 0
file /bin/cycle-wifi $HERE/cycle-wifi.sh 0755 0 0
file /bin/init-mmc-root $HERE/init-mmc-root.sh 0755 0 0
file /bin/mmc-flash $HERE/mmc-flash.sh 0755 0 0
file /bin/mmc-blk-flash $INITRAMFS/mmc-blk-flash 0755 0 0
file /bin/mmc $HERE/mmc.sh 0755 0 0
file /etc/inittab $INITRAMFS/etc/inittab 0644 0 0
file /etc/init.d/rcS $INITRAMFS/etc/rcS 0755 0 0
file /etc/passwd $INITRAMFS/etc/passwd 0644 0 0
file /etc/profile $INITRAMFS/etc/profile 0644 0 0
file /etc/shadow $INITRAMFS/etc/shadow 0600 0 0
file /etc/group $INITRAMFS/etc/group 0644 0 0
dir  /etc/dropbear 0755 0 0
dir  /root/.ssh 0700 0 0
$( [ -s "$INITRAMFS/root/.ssh/authorized_keys" ] && echo "file /root/.ssh/authorized_keys $INITRAMFS/root/.ssh/authorized_keys 0600 0 0" )
$( [ -s "$INITRAMFS/root/.ssh/id_ed25519" ]      && echo "file /root/.ssh/id_ed25519 $INITRAMFS/root/.ssh/id_ed25519 0600 0 0" )
$( [ -s "$INITRAMFS/root/.ssh/id_ed25519.pub" ]  && echo "file /root/.ssh/id_ed25519.pub $INITRAMFS/root/.ssh/id_ed25519.pub 0644 0 0" )
# Dropbear's dbclient default identity is ~/.ssh/id_dropbear, which it
# parses in its native format -- openssh format trips "string too long".
# rcS converts id_ed25519 -> id_dropbear on first boot via the device's
# own dropbearconvert (a build-host one isn't always available).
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
	stage_wifi_psk

	# Pull firmware into the initramfs from $FWSTAGE (single source of
	# truth -- same tree the firmware.tgz artifact is built from).
	# phase_stage_firmware ran earlier and populated this directory.
	stage_bin="$FWSTAGE/lib/firmware/brcm/brcmfmac4329-sdio.bin"
	stage_nvram="$FWSTAGE/lib/firmware/brcm/brcmfmac4329-sdio.txt"
	if [ -s "$stage_bin" ] && [ -s "$stage_nvram" ]; then
		echo "[mk] embedding $FWSTAGE/lib/firmware/brcm/ in initramfs"
		cat >> "$INITRAMFS/initramfs.list" <<WIFI_FW_EOF
dir  /lib 0755 0 0
dir  /lib/firmware 0755 0 0
dir  /lib/firmware/brcm 0755 0 0
file /lib/firmware/brcm/brcmfmac4329-sdio.bin $stage_bin 0644 0 0
file /lib/firmware/brcm/brcmfmac4329-sdio.txt $stage_nvram 0644 0 0
# brcmfmac walks DT-compatible variants first: it builds the firmware
# name as "<base>.<machine-compat>.bin" / ".txt" where <machine-compat>
# is the root DT node's compatible (the speedy DTS sets "htc,speedy").
# So a fresh probe looks for brcmfmac4329-sdio.htc,speedy.bin BEFORE
# falling through to the generic one. Without these symlinks brcmfmac
# does 4 direct-load attempts then falls to the sysfs hotplug, which
# in our setup may not have /proc/sys/kernel/hotplug set yet because
# the SDIO scan triggers brcmfmac probe before rcS runs.
slink /lib/firmware/brcm/brcmfmac4329-sdio.htc,speedy.bin /lib/firmware/brcm/brcmfmac4329-sdio.bin 0644 0 0
slink /lib/firmware/brcm/brcmfmac4329-sdio.htc,speedy.txt /lib/firmware/brcm/brcmfmac4329-sdio.txt 0644 0 0
WIFI_FW_EOF
	else
		echo "[mk] firmware not staged in $FWSTAGE; initramfs will lack BCM4329 blobs"
	fi

	# Embed wireless-regdb (regulatory.db + signature) so cfg80211 can
	# load it from /lib/firmware on first wiphy registration. Without
	# this every wiphy comes up locked to the "world" regdom.
	stage_regdb="$FWSTAGE/lib/firmware/regulatory.db"
	stage_regdb_sig="$FWSTAGE/lib/firmware/regulatory.db.p7s"
	if [ -s "$stage_regdb" ]; then
		echo "[mk] embedding regulatory.db in initramfs"
		cat >> "$INITRAMFS/initramfs.list" <<REGDB_EOF
file /lib/firmware/regulatory.db $stage_regdb 0644 0 0
REGDB_EOF
		if [ -s "$stage_regdb_sig" ]; then
			cat >> "$INITRAMFS/initramfs.list" <<REGDB_SIG_EOF
file /lib/firmware/regulatory.db.p7s $stage_regdb_sig 0644 0 0
REGDB_SIG_EOF
		fi
	fi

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
                # LZMA1 format (no XZ container, no CRC tax) for tighter
                # ramdisks -- helps boot-min squeeze under the 4 MiB p22
                # cap. Kernel's lib/decompress_unlzma.c handles legacy
                # .lzma stream format; CONFIG_RD_LZMA=y enables it.
                # 'xz --format=lzma' produces the right format; we use
                # extreme preset for max compression.
                xz --format=lzma -e -9 --lzma1=preset=9e,dict=1MiB -f "$tmpcpio"
                mv "$tmpcpio.lzma" "$OUT/ramdisk-init.xz"

                # Preserve a build-mode-tagged copy so a subsequent full
                # build doesn't overwrite the boot-min / boot-micro
                # ramdisk (and vice versa). Useful when staging multiple
                # flavours on an ext2 boot partition or comparing sizes.
                if [ "$MICRO" = 1 ]; then
                        cp "$OUT/ramdisk-init.xz" "$OUT/ramdisk-init-micro.xz"
                elif [ "$MIN" = 1 ]; then
                        cp "$OUT/ramdisk-init.xz" "$OUT/ramdisk-init-min.xz"
                else
                        cp "$OUT/ramdisk-init.xz" "$OUT/ramdisk-init-full.xz"
                fi

                cat arch/arm/boot/zImage \
                    arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb \
                    > "$OUT/zImage-dtb"

                # Mirror /chosen/bootargs from the compiled DTB into the
                # boot.img header cmdline field. The kernel reads bootargs
                # from the DTB regardless (we append the DTB to zImage),
                # but HBOOT passes the header cmdline to the kernel via
                # ATAGs and an empty header makes "abootimg / hexdump"
                # inspection misleading. Single source of truth = DTS.
                BOOTARGS=$(fdtget \
                    arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb \
                    /chosen bootargs 2>/dev/null || true)

                mkbootimg --kernel "$OUT/zImage-dtb" \
                          --ramdisk "$OUT/ramdisk-init.xz" \
                          --base 0x04000000 \
                          --kernel_offset 0x00008000 \
                          --ramdisk_offset 0x01000000 \
                          --tags_offset 0x00000100 \
                          --pagesize 2048 \
                          ${BOOTARGS:+--cmdline "$BOOTARGS"} \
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

phase_package_devuan_image() {
        # Disk-rooted boot.img sibling: no ramdisk, /chosen/bootargs gains
        # `root=/dev/mmcblk0p26 rootwait ro`. Kernel boots straight to
        # prepare_namespace and execs /sbin/init from the disk root once
        # mmci enumerates p26. Useful for isolating "is initramfs the
        # difference" when chasing chipidea / fbcon / WiFi differences
        # between initramfs boot and disk-root boot.
        #
        # Reuses the already-built zImage and dtb; only patches a copy of
        # the dtb's /chosen/bootargs and re-runs mkbootimg without a
        # --ramdisk arg. ~3 MiB output vs 5 MiB for the full image.
        if [ "$SKIP_PACKAGE" = 0 ]; then
                echo "[mk] packaging $DEVUAN_IMG..."
                cp arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb \
                    "$OUT/qcom-msm7630-htc-speedy-devuan.dtb"
                BASE_BOOTARGS=$(fdtget \
                    arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb \
                    /chosen bootargs 2>/dev/null || true)
                DEVUAN_BOOTARGS="$BASE_BOOTARGS root=/dev/mmcblk0p26 rootwait ro"
                fdtput -t s "$OUT/qcom-msm7630-htc-speedy-devuan.dtb" \
                    /chosen bootargs "$DEVUAN_BOOTARGS"
                cat arch/arm/boot/zImage \
                    "$OUT/qcom-msm7630-htc-speedy-devuan.dtb" \
                    > "$OUT/zImage-dtb-devuan"
                mkbootimg --kernel "$OUT/zImage-dtb-devuan" \
                          --base 0x04000000 \
                          --kernel_offset 0x00008000 \
                          --tags_offset 0x00000100 \
                          --pagesize 2048 \
                          --cmdline "$DEVUAN_BOOTARGS" \
                          -o "$DEVUAN_IMG"
        fi
}

phase_package_boot_tgz() {
        # Package a tgz with everything under extlinux/ for lk2nd's
        # extlinux loader. Layout (extracted on-device with
        # `tar xzf boot-<tag>.tgz -C /cache/`):
        #
        #   /cache/extlinux/zImage
        #   /cache/extlinux/qcom-msm7630-htc-speedy.dtb
        #   /cache/extlinux/ramdisk-init.xz
        #   /cache/extlinux/extlinux.conf
        #
        # extlinux.conf KERNEL/FDT/INITRD paths are relative to the
        # config's own directory, so all four files sit next to each
        # other. APPEND comes from the DTB's /chosen/bootargs so the
        # single source of truth is still the DTS.
        if [ ! -f "$OUT/ramdisk-init.xz" ]; then
                echo "mk.sh: $OUT/ramdisk-init.xz not found -- run 'mk.sh init' first" >&2
                exit 1
        fi

        BOOT_STAGE="$OUT/boot-staging"
        rm -rf "$BOOT_STAGE"
        mkdir -p "$BOOT_STAGE/extlinux"

        cp "$ROOT/arch/arm/boot/zImage"                                "$BOOT_STAGE/extlinux/zImage"
        cp "$ROOT/arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb"  "$BOOT_STAGE/extlinux/"
        cp "$OUT/ramdisk-init.xz"                                      "$BOOT_STAGE/extlinux/"

        BOOTARGS=$(fdtget \
                "$ROOT/arch/arm/boot/dts/qcom/qcom-msm7630-htc-speedy.dtb" \
                /chosen bootargs 2>/dev/null || true)

        # Default APPEND for the speedy label (initramfs-only boot, root
        # comes from the cpio). The debian label boots straight to the
        # eMMC ext4 rootfs at /dev/mmcblk0p26 -- no INITRD, kernel mounts
        # root directly. `rootwait` blocks until the block device probes
        # so we don't race sdcc2 enumeration. `ro` is the standard
        # safety mount for the first stage; the debian rootfs's own
        # systemd remounts rw once it's running.
        # brcmfmac.ramrw_chunk_size=4096 caps each SDIO RAMRW burst to
        # 4 KB (matches the MMC native page). BCM4329 on SDC3 sees CMD53
        # DATACRCFAIL on larger bursts during firmware download; 4 KB is
        # the largest size that consistently survives the bus on this
        # board. Cheap to bake in -- ignored by other drivers.
        SPEEDY_APPEND=${BOOTARGS:-console=ttyGS0,115200 console=tty0 earlycon=null printk.devkmsg=on panic=3}
        SPEEDY_APPEND="${SPEEDY_APPEND} brcmfmac.ramrw_chunk_size=4096"
        DEBIAN_APPEND="${SPEEDY_APPEND} root=/dev/mmcblk0p26 rootwait ro init=/sbin/init"

        cat > "$BOOT_STAGE/extlinux/extlinux.conf" <<EXTLINUX_EOF
DEFAULT speedy

LABEL speedy
    KERNEL zImage
    FDT qcom-msm7630-htc-speedy.dtb
    INITRD ramdisk-init.xz
    APPEND ${SPEEDY_APPEND}

LABEL debian
    KERNEL zImage
    FDT qcom-msm7630-htc-speedy.dtb
    APPEND ${DEBIAN_APPEND}
EXTLINUX_EOF

        tar -C "$BOOT_STAGE" -czf "$BOOT_TGZ" extlinux
        sz=$(stat -c %s "$BOOT_TGZ")
        echo "[mk] boot tgz: $BOOT_TGZ ($sz bytes)"
        echo "[mk]   on-device: tar xzf speedy-boot-$IMG_TAG.tgz -C /cache/"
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

phase_stage_tools_sqfs() {
        # Diagnostic / bring-up tools bundled as a read-only squashfs
        # image so they can be mounted from the device without bloating
        # the initramfs cpio. The .sqfs is built from $TOOLS_STAGE and
        # output as $TOOLS_SQFS; mount it on-device with:
        #   mount -o loop -t squashfs /path/to/tools.sqfs /mnt/tools
        # Requires CONFIG_SQUASHFS=y (set in msm7x30_defconfig).
        TOOLS_STAGE="$OUT/tools-stage"
        TOOLS_SQFS="$OUT/speedy-boot-${IMG_TAG}.sqfs"

        if ! command -v mksquashfs >/dev/null 2>&1; then
                echo "[mk] mksquashfs not available; skipping tools sqfs"
                return
        fi

        rm -rf "$TOOLS_STAGE"
        mkdir -p "$TOOLS_STAGE/bin"

        # The diagnostic binaries we already build into the initramfs.
        # Same set, just packaged separately so they can ship as a
        # mountable add-on instead of inflating boot.img.
        for tool in drm-test fb-rotate hwdaemon rpc-test evdev-watch gpio-watch kmsg-pager mmc-blk-flash memcat; do
                src="$INITRAMFS/$tool"
                [ -x "$src" ] && install -m 0755 "$src" "$TOOLS_STAGE/bin/$tool"
        done

        # Helper shell scripts (dump-mmci, mmci-debug, cycle-wifi-mmci,
        # test-wifi-mmci, ...) -- the *.sh under scripts/msm7x30 that
        # are useful at runtime for poking the hardware.
        for sh in dump-mmci mmci-debug cycle-wifi-mmci test-wifi-mmci \
                  dump-pinctrl arm-wedge firmware-hotplug \
                  init-mmc-root load-wifi kmsg-pager-pstore; do
                src="$HERE/${sh}.sh"
                [ -f "$src" ] && install -m 0755 "$src" "$TOOLS_STAGE/bin/$sh"
        done

        # Cross-built networking userspace: iw (cfg80211 management),
        # wpa_supplicant + wpa_cli (WPA), tailscale + tailscaled
        # (mesh VPN, Go static). iw + wpa_* are dynamically linked,
        # so we also stage their shared libraries from
        # /tmp/tools-stage/opt/lib into the sqfs /lib and install a
        # wrapper script for each that invokes the embedded
        # ld-linux.so.3 with --library-path. Lets us avoid touching
        # the rootfs /lib (busybox owns that).
        mkdir -p "$TOOLS_STAGE/lib" "$TOOLS_STAGE/bin"

        TS_LIBSRC=/tmp/tools-stage/opt/lib
        if [ -d "$TS_LIBSRC" ]; then
                for lib in "$TS_LIBSRC"/*.so*; do
                        [ -e "$lib" ] || continue
                        # Preserve symlinks; copy regular files
                        cp -P "$lib" "$TOOLS_STAGE/lib/"
                done
        fi

        # Pull libatomic from the cross-toolchain — wpa_supplicant links
        # against it but it isn't part of the cross-built userspace blob
        # set in /tmp/tools-stage/opt/lib.
        for lib in /usr/arm-linux-gnueabi/lib/libatomic.so.1 \
                   /usr/arm-linux-gnueabi/lib/libatomic.so.1.*; do
                [ -e "$lib" ] && cp -P "$lib" "$TOOLS_STAGE/lib/"
        done

        # Wrapper template invoked under any of the dynamic-binary names.
        # Resolves ld-linux + the binary relative to wherever the sqfs is
        # mounted so the tools work without hard-coding /mnt/tools.
        cat > "$TOOLS_STAGE/bin/.runner.sh" <<'RUNNER_EOF'
#!/bin/sh
# Wrapper: $0 = /path/to/<bin>, real ELF at <bin>.bin
self="$0"
name="${0##*/}"
prefix="${self%/bin/*}"
exec "$prefix/lib/ld-linux.so.3" \
        --library-path "$prefix/lib" \
        "$prefix/bin/${name}.bin" "$@"
RUNNER_EOF
        chmod +x "$TOOLS_STAGE/bin/.runner.sh"

        install_dyn() {
                # $1 = source ELF path, $2 = name to expose at $TOOLS_STAGE/bin/
                local src="$1" name="$2"
                [ -x "$src" ] || return 0
                install -m 0755 "$src" "$TOOLS_STAGE/bin/${name}.bin"
                ln -sf .runner.sh "$TOOLS_STAGE/bin/$name"
        }

        # ---- Alpine musl iwd stage ----
        # Pull iwd + ell + musl + crypto + readline from Alpine v3.20
        # (armv7 = ARMv7 hardfloat, matches Speedy). Caches apks under
        # /tmp/alpine-iwd-cache so re-runs only hit the network for fresh
        # builds. Skips silently on network errors so an offline build
        # still produces a usable image without iwd.
        stage_alpine_musl_iwd() {
                local CACHE=/tmp/alpine-iwd-cache
                local SYSROOT=/tmp/alpine-iwd-sysroot
                local MIRROR=https://dl-cdn.alpinelinux.org/alpine
                local AVER=v3.20
                local AARCH=armv7

                mkdir -p "$CACHE"
                rm -rf "$SYSROOT" && mkdir -p "$SYSROOT"

                # Fetch APKINDEX for both repos (cached).
                for repo in main community; do
                        local idx="$CACHE/APKINDEX-$repo.tar.gz"
                        [ -f "$idx" ] || curl -fsSL -o "$idx" \
                                "$MIRROR/$AVER/$repo/$AARCH/APKINDEX.tar.gz" || {
                                echo "[mk]   musl/iwd: $repo APKINDEX fetch failed, skipping" >&2
                                return 1
                        }
                done

                # Resolve a package name to its full apk URL via APKINDEX.
                _apk_url() {
                        local want=$1 repo url
                        for repo in main community; do
                                local idx="$CACHE/APKINDEX-$repo.tar.gz"
                                local ver
                                ver=$(tar -xzOf "$idx" APKINDEX 2>/dev/null | \
                                        awk -v want="$want" '
                                                BEGIN{RS=""; FS="\n"}
                                                {
                                                  name=""; v=""
                                                  for(i=1;i<=NF;i++){
                                                    if(substr($i,1,2)=="P:") name=substr($i,3)
                                                    if(substr($i,1,2)=="V:") v=substr($i,3)
                                                  }
                                                  if(name==want){print v; exit}
                                                }')
                                if [ -n "$ver" ]; then
                                        echo "$MIRROR/$AVER/$repo/$AARCH/${want}-${ver}.apk"
                                        return 0
                                fi
                        done
                        return 1
                }

                # Packages: iwd's runtime SO closure on Alpine armv7
                # (per APKINDEX: `D:` line of iwd-2.17-r0 reads
                # `dbus so:libc.musl-armv7.so.1 so:libreadline.so.8`,
                # ell is statically linked). dbus is bundled here as
                # the daemon + dbus-libs + expat + libgcc closure
                # (iwd's hard IPC dependency), so a single Alpine pull
                # gives us a runnable iwd + dbus stack.
                for pkg in musl iwd readline libncursesw \
                           dbus dbus-libs libexpat libgcc; do
                        local url
                        url=$(_apk_url "$pkg") || {
                                echo "[mk]   musl/iwd: $pkg not in APKINDEX, skipping" >&2
                                continue
                        }
                        local apk="$CACHE/${url##*/}"
                        if [ ! -f "$apk" ]; then
                                curl -fsSL -o "$apk" "$url" || {
                                        echo "[mk]   musl/iwd: download $pkg failed" >&2
                                        continue
                                }
                        fi
                        # apk is a tar.gz (with control segments that tar
                        # silently ignores). Extract just the file payload.
                        tar -xzf "$apk" -C "$SYSROOT" 2>/dev/null || true
                done

                # Stage musl libs into a separate /lib-musl so we never
                # collide with the glibc set already in /lib.
                # Note the asymmetry: Alpine's musl package on the armv7
                # arch ships the actual linker as `ld-musl-armhf.so.1`
                # (a leftover from the armhf=ARMv6 era), with
                # `libc.musl-armv7.so.1` as a symlink to it. ELFs from
                # the iwd package have DT_INTERP=/lib/ld-musl-armhf.so.1
                # and DT_NEEDED=libc.musl-armv7.so.1, so we need both
                # names present in /lib-musl.
                mkdir -p "$TOOLS_STAGE/lib-musl" "$TOOLS_STAGE/sbin"
                for pat in ld-musl-armhf.so.1 libc.musl-armv7.so.1 \
                           'libreadline.so.8*' 'libncursesw.so.6*' \
                           'libtinfo.so.6*' \
                           'libdbus-1.so.3*' 'libexpat.so.1*' \
                           'libgcc_s.so.1*'; do
                        for d in "$SYSROOT/lib" "$SYSROOT/usr/lib"; do
                                for src in "$d"/$pat; do
                                        [ -e "$src" ] && cp -P "$src" \
                                                "$TOOLS_STAGE/lib-musl/"
                                done 2>/dev/null
                        done
                done

                # Binaries: iwd may live under libexec or sbin depending
                # on Alpine's build flags; pick whichever exists.
                for src in "$SYSROOT/usr/libexec/iwd" \
                           "$SYSROOT/usr/sbin/iwd"; do
                        [ -x "$src" ] && \
                                install -m 0755 "$src" \
                                        "$TOOLS_STAGE/sbin/iwd.bin" && \
                                break
                done
                [ -x "$SYSROOT/usr/bin/iwctl" ] && \
                        install -m 0755 "$SYSROOT/usr/bin/iwctl" \
                                "$TOOLS_STAGE/sbin/iwctl.bin"

                # dbus-daemon -- iwd uses the system bus for IPC.
                # Also stage the bus config tree (/etc/dbus-1/) so the
                # daemon has something to read; iwd's bus policy file
                # (system.d/iwd.conf) is shipped in iwd's apk.
                [ -x "$SYSROOT/usr/bin/dbus-daemon" ] && \
                        install -m 0755 "$SYSROOT/usr/bin/dbus-daemon" \
                                "$TOOLS_STAGE/sbin/dbus-daemon.bin"
                # dbus-send for liveness pings -- start-wifi uses it to
                # confirm the bus is actually answering method calls
                # before launching iwd (socket existing is not enough).
                [ -x "$SYSROOT/usr/bin/dbus-send" ] && \
                        install -m 0755 "$SYSROOT/usr/bin/dbus-send" \
                                "$TOOLS_STAGE/sbin/dbus-send.bin"
                if [ -d "$SYSROOT/etc/dbus-1" ]; then
                        mkdir -p "$TOOLS_STAGE/etc"
                        cp -r "$SYSROOT/etc/dbus-1" "$TOOLS_STAGE/etc/"
                fi
                if [ -d "$SYSROOT/usr/share/dbus-1" ]; then
                        mkdir -p "$TOOLS_STAGE/usr/share"
                        cp -r "$SYSROOT/usr/share/dbus-1" \
                              "$TOOLS_STAGE/usr/share/"
                        # Alpine's system.conf references wheel + netdev +
                        # messagebus -- we provide all three at uid/gid 0
                        # via the initramfs /etc/group + /etc/passwd so
                        # the upstream config is unmodified.
                fi

                # Wrapper template for musl-linked binaries (sibling to
                # the existing glibc .runner.sh; can't share because
                # ld-linux's path is different).
                cat > "$TOOLS_STAGE/bin/.runner-musl.sh" <<'MUSL_RUNNER_EOF'
#!/bin/sh
# musl wrapper: $0 = /<prefix>/bin/<name>, ELF at /<prefix>/sbin/<name>.bin
self="$0"; name="${0##*/}"; prefix="${self%/bin/*}"
exec "$prefix/lib-musl/ld-musl-armhf.so.1" \
        --library-path "$prefix/lib-musl" \
        "$prefix/sbin/${name}.bin" "$@"
MUSL_RUNNER_EOF
                chmod +x "$TOOLS_STAGE/bin/.runner-musl.sh"

                # Expose under their names via the musl wrapper.
                for n in iwd iwctl dbus-daemon dbus-send; do
                        [ -x "$TOOLS_STAGE/sbin/${n}.bin" ] && \
                                ln -sf .runner-musl.sh "$TOOLS_STAGE/bin/$n"
                done

                # start-wifi.sh -- one-shot helper that starts
                # dbus-daemon + iwd and (if a /var/lib/iwd/*.psk file
                # is present, staged by the initramfs from .env)
                # auto-connects to the pre-configured SSID. Plain
                # shell, no musl dep.
                if [ -f "$HERE/start-wifi.sh" ]; then
                        install -m 0755 "$HERE/start-wifi.sh" \
                                "$TOOLS_STAGE/bin/start-wifi"
                fi

                local count
                count=$(ls "$TOOLS_STAGE/sbin/"*.bin 2>/dev/null | wc -l)
                echo "[mk]   musl/iwd: staged $count binaries + libs from Alpine $AVER ($AARCH)"
        }

        install_dyn "$IW" iw
        # wpa_supplicant + wpa_cli re-enabled as the simpler-than-iwd
        # PSK path. iwd's runtime crypto check has too many false-
        # positive prerequisites for our use case; wpa_supplicant's
        # single-config-file flow is closer to "drop in and forget."
        # Both binaries staged via the same glibc-2.36 cross-build as
        # the rest of /tmp/tools-stage/out/sbin (see iw line above).
        install_dyn /tmp/tools-stage/out/sbin/wpa_supplicant wpa_supplicant
        install_dyn /tmp/tools-stage/out/sbin/wpa_cli        wpa_cli
        install_dyn /tmp/tools-stage/out/sbin/wpa_passphrase wpa_passphrase
        # iwd from the glibc cross-build requires glibc 2.38; the Debian 12
        # base in /opt only ships 2.36. Pull a musl-linked iwd from Alpine
        # armv7 instead; it ships with its own ld-musl-armv7.so.1 + libs.
        stage_alpine_musl_iwd

        # Tailscale binaries are statically linked Go; ship as-is.
        for bin in tailscale tailscaled; do
                src="/tmp/tools-stage/out/sbin/$bin"
                [ -x "$src" ] && install -m 0755 "$src" "$TOOLS_STAGE/bin/$bin"
        done

        mksquashfs "$TOOLS_STAGE" "$TOOLS_SQFS" -noappend -quiet -comp xz \
                -all-root -no-progress >/dev/null
        sz=$(stat -c %s "$TOOLS_SQFS" 2>/dev/null || echo 0)
        echo "[mk] tools sqfs: $TOOLS_SQFS ($sz bytes)"
}

# ========================================================================
# Mode dispatch
# ========================================================================

case "$MODE" in
        init)
                phase_busybox
                phase_dropbear
                phase_iw
                phase_iwd
                phase_kernel
                phase_modules
                phase_headers
                phase_drmtest
                phase_mmcblkflash
                phase_stage_firmware
                phase_initramfs_files
                phase_package_image
                phase_package_devuan_image
                phase_stage_modules
                phase_stage_tools_sqfs
                echo "[mk] done. fastboot boot $OUT_IMG"
                echo "[mk] done. fastboot boot $DEVUAN_IMG  (disk-root, no initramfs)"
                ;;
        boot)
                phase_busybox
                phase_dropbear
                phase_iw
                phase_iwd
                phase_kernel
                phase_modules
                # Rebake the cpio: kernel version is in the modules tree
                # path (/lib/modules/$KERNEL_VER), so when the kernel
                # changes the cpio's old /lib/modules tree no longer
                # matches and modprobe on the device fails. phase_drmtest
                # + phase_initramfs_files are cheap and let evdev-watch /
                # other helpers land too without needing "mk.sh init".
                phase_drmtest
                phase_mmcblkflash
                phase_stage_firmware
                phase_initramfs_files
                phase_package_image
                phase_package_devuan_image
                phase_stage_modules
                phase_stage_tools_sqfs
                echo "[mk] done. fastboot boot $OUT_IMG"
                echo "[mk] done. fastboot boot $DEVUAN_IMG  (disk-root, no initramfs)"
                ;;
        mod)
                phase_kernel    # Need KERNEL_VER even in mod mode.
                phase_modules
                phase_stage_modules
                echo "[mk] done. modules tagged $MOD_TAG (image base: $IMG_TAG)"
                ;;
        boot-min)
                # Stripped initramfs aimed at the LK ext2 / lk2nd boot
                # path. Uses busybox-min instead of the full defconfig
                # busybox, ships only a curated applet set, but keeps
                # dropbear + ssh keys + USB ethernet bring-up so we can
                # scp tools sqfs / firmware onto the runtime from the
                # build host without rebuilding the cpio.
                phase_busybox_min
                phase_dropbear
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
        boot.tgz)
                # Same artifacts as `boot` (zImage + dtb + full ramdisk
                # + modules + tools sqfs), packaged as a /cache-rooted
                # tgz for extlinux boot via lk2nd. Produces both the
                # fastboot-able boot.img and the boot.tgz so either
                # deployment path works.
                phase_busybox
                phase_dropbear
                phase_iw
                phase_iwd
                phase_kernel
                phase_modules
                phase_drmtest
                phase_mmcblkflash
                phase_stage_firmware
                phase_initramfs_files
                phase_package_image
                phase_package_devuan_image
                phase_package_boot_tgz
                phase_stage_modules
                phase_stage_tools_sqfs
                echo "[mk] done. fastboot boot $OUT_IMG"
                echo "[mk] done. fastboot boot $DEVUAN_IMG  (disk-root, no initramfs)"
                echo "[mk] done. extlinux tgz $BOOT_TGZ"
                ;;
        boot-micro)
                # Tighter still than boot-min. No dropbear / SSH keys,
                # but keeps USB ethernet + busybox nc so file transfer
                # is still possible via raw nc pipes:
                #   host$ nc -q1 192.168.7.2 9999 < tools.sqfs
                #   speedy# nc -l -p 9999 > /tmp/tools.sqfs
                # Adds memcat for /dev/mem inspection. Used as the LK
                # ext2 ramdisk when even boot-min won't fit.
                phase_busybox_min
                phase_kernel
                phase_modules
                phase_drmtest          # builds memcat (among others)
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
                ;;
esac
