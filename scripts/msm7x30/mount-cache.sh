#!/bin/sh
# /bin/mount-cache -- mount /dev/mmcblk0p28 (the Android /cache partition
# on HTC Speedy) at /cache, then chain to /cache/opt/sbin/opt-init for
# the /opt bind-mount + ld-linker symlink + env setup.
#
# Usage:
#   mount-cache             # mount + run opt-init
#   mount-cache --no-init   # just mount, don't run opt-init
#
# Idempotent: re-running with /cache already mounted is a no-op for the
# mount step; modprobes are no-ops on already-loaded modules.

set -e

NO_INIT=
case "${1:-}" in
--no-init) NO_INIT=1 ;;
"") ;;
*) echo "usage: $0 [--no-init]" >&2; exit 1 ;;
esac

# ---- load eMMC stack (sdcc2) -------------------------------------
# msm7x30-sdcc binds a0500000.mmc on the platform bus. Its DMA path
# needs qcom-adm registered first; modprobe order matters because
# msm7x30-sdcc.c aborts probe (rather than EPROBE_DEFER-looping) when
# its dma_request_chan fails -- so load the dmaengine driver before
# the consumer.
modprobe qcom-adm 2>/dev/null || true
modprobe msm7x30-sdcc 2>/dev/null || true

# eMMC card detect runs async after bind via mmc_rescan; poll briefly
# for mmcblk0 to appear before we try to mount its partition.
echo -n "[mount-cache] wait for mmcblk0 "
for i in $(seq 1 30); do
	[ -b /dev/mmcblk0 ] && break
	echo -n "."
	sleep 1
done
echo " (waited ${i}s)"

# ---- modprobe filesystem stack -----------------------------------
# ext4 + jbd2 (journaling block dev) + mbcache (xattr cache) are the
# core. crc32c-generic supplies the metadata_csum / journal_checksum
# CRCs ext4 enables by default; without it ext4 errors out at mount.
echo "[mount-cache] modprobe ext4 stack"
modprobe crc32c_generic 2>/dev/null \
	|| modprobe crc32c 2>/dev/null \
	|| echo "[mount-cache] WARN: crc32c module not found"
modprobe mbcache 2>/dev/null || true   # bundled into ext4 sometimes
modprobe jbd2
modprobe ext4

# ---- mount /cache ------------------------------------------------
mkdir -p /cache
if mount | grep -q ' /cache '; then
	echo "[mount-cache] /cache already mounted, skipping"
else
	echo "[mount-cache] mount /dev/mmcblk0p28 -> /cache"
	# Options:
	#   ro       : read-only; we don't want to modify /cache from
	#              this side. Drop or remount,rw if needed.
	#   noatime  : skip access-time writes; avoids eMMC churn on
	#              every read even in ro+remount-rw scenarios.
	#   noload   : skip ext4 journal replay. The partition was
	#              last written by Android; its journal may be
	#              dirty. Without noload, ext4 refuses to mount
	#              read-only over a dirty journal because replay
	#              would require write access. With noload we
	#              skip replay entirely -- safe for ro use, may
	#              expose slightly-stale metadata if Android was
	#              mid-transaction at shutdown.
	mount -t ext4 -o ro,noatime,noload /dev/mmcblk0p28 /cache
fi

# ---- chain to opt-init -------------------------------------------
if [ -z "$NO_INIT" ]; then
	if [ -x /cache/opt/sbin/opt-init ]; then
		echo "[mount-cache] running /cache/opt/sbin/opt-init"
		exec /cache/opt/sbin/opt-init
	else
		echo "[mount-cache] /cache/opt/sbin/opt-init not found or not"
		echo "[mount-cache] executable -- /cache mounted but /opt not"
		echo "[mount-cache] populated. Extract tools-sdccv5-NN.tgz to"
		echo "[mount-cache] /cache first."
		exit 1
	fi
fi
