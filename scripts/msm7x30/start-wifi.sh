#!/bin/sh
# start-wifi -- bring up dbus-daemon + iwd, associate with the
# pre-staged PSK if one is present.
#
# Pre-staged PSK comes from the `.env` file in the kernel source root
# (WIFI_SSID / WIFI_PSK), wired into the initramfs at build time as
# /var/lib/iwd/<SSID>.psk. If no such file is present, iwd starts
# anyway and `iwctl` can be used interactively.
#
# Designed to be called from rcS or run manually post-boot. Idempotent
# enough that re-running won't double-fork dbus or iwd.

set -u

log() { echo "start-wifi: $*"; }

# dbus runtime + state dirs. /run/dbus is where dbus-daemon's
# system-bus socket lands; messagebus user not used (running as root).
mkdir -p /run/dbus /var/run/dbus /var/lib/dbus \
         /var/lib/iwd /var/lib/iwd/.state

# Find binaries. Prefer /opt/bin (tools sqfs); fall back to PATH.
DBUS_DAEMON=/opt/bin/dbus-daemon
DBUS_SEND=/opt/bin/dbus-send
# Alpine ships TWO system.conf files: /etc/dbus-1/system.conf (an empty
# stub: "this file is no longer required") and /usr/share/dbus-1/system.conf
# (the actual canonical one with the <listen> + policy elements). Always
# use the share one. Verified by hexdumping the stub: it's just an empty
# <busconfig></busconfig> with a banner comment, which dbus-daemon
# rejects with "Configuration file needs one or more <listen> elements".
DBUS_CONF=/opt/usr/share/dbus-1/system.conf
IWD=/opt/bin/iwd
IWCTL=/opt/bin/iwctl
for bin in "$DBUS_DAEMON" "$DBUS_SEND" "$IWD" "$IWCTL"; do
        if [ ! -x "$bin" ]; then
                log "missing $bin -- is the tools sqfs mounted at /opt?"
                exit 1
        fi
done

# Alpine's dbus-daemon looks for /usr/share/dbus-1/{system,session}.conf
# by default, but our config tree is at /opt/etc/dbus-1/ via the tools
# sqfs. Pass --config-file explicitly. Both files need to be readable;
# bail loudly if the sqfs is mounted wrong.
if [ ! -r "$DBUS_CONF" ]; then
        log "missing $DBUS_CONF -- is the tools sqfs mounted at /opt?"
        exit 1
fi

# Machine ID. dbus-daemon refuses to start without /var/lib/dbus/machine-id
# (and /etc/machine-id on newer systems). Generate one from uname+hostname
# md5; deterministic-per-device but not actually a UUID -- good enough
# for a local-only system bus that no remote client uses.
for mid in /var/lib/dbus/machine-id /etc/machine-id; do
        if [ ! -s "$mid" ]; then
                mkdir -p "$(dirname "$mid")"
                printf "%s\n" "$(uname -nm)$(cat /proc/sys/kernel/random/boot_id 2>/dev/null)" \
                        | md5sum | awk '{print $1}' > "$mid"
        fi
done

# dbus-daemon: start if not already running. Note we CANNOT combine
# --system with --config-file: --system is just shorthand for
# `--config-file=<datadir>/dbus-1/system.conf` and dbus-daemon errors
# out with "configuration file already requested" if both are passed.
# Use --config-file alone -- the system.conf already specifies
# <type>system</type> internally so all the system-bus semantics
# (socket location, auth, fork policy) come along.
if ! pgrep -f "dbus-daemon.*$DBUS_CONF" >/dev/null 2>&1; then
        log "starting dbus-daemon (system bus) with $DBUS_CONF"
        "$DBUS_DAEMON" --fork --config-file="$DBUS_CONF"
else
        log "dbus-daemon already running"
fi

# Two-stage readiness check. The socket appearing is necessary but
# NOT sufficient -- dbus-daemon creates the socket before it finishes
# loading policy / setting up the internal /org/freedesktop/DBus
# object, and iwd connecting in that window fails with "Failed to
# fetch org.freedesktop.DBus reply" (or just hangs in name request).
#
# 1) Wait up to 5 s for /run/dbus/system_bus_socket to appear.
# 2) Then dbus-send a Ping method call to the bus daemon's own well-
#    known name (org.freedesktop.DBus) at the stable object path
#    (/org/freedesktop/DBus). The bus answers Ping itself before any
#    user service registers, so a successful reply means the bus is
#    fully up and accepting method calls. Up to 10 retries @ 200 ms.
log "waiting for dbus socket"
for _ in 1 2 3 4 5; do
        [ -S /run/dbus/system_bus_socket ] && break
        sleep 1
done
if [ ! -S /run/dbus/system_bus_socket ]; then
        log "dbus-daemon socket never appeared at /run/dbus/system_bus_socket"
        exit 1
fi

log "pinging dbus (org.freedesktop.DBus.Peer.Ping)"
DBUS_OK=0
for _ in 1 2 3 4 5 6 7 8 9 10; do
        if "$DBUS_SEND" --system --print-reply --reply-timeout=500 \
                --dest=org.freedesktop.DBus /org/freedesktop/DBus \
                org.freedesktop.DBus.Peer.Ping >/dev/null 2>&1; then
                DBUS_OK=1
                break
        fi
        sleep 0.2
done
if [ "$DBUS_OK" != 1 ]; then
        log "dbus did not answer Ping within ~2 s -- bus is unhealthy"
        exit 1
fi
log "dbus is up"

# iwd: start if not already running. Backgrounds; logs to dmesg via
# stderr→/dev/kmsg redirect if /dev/kmsg writable.
if ! pgrep -x iwd >/dev/null 2>&1; then
        log "starting iwd"
        if [ -w /dev/kmsg ]; then
                "$IWD" >/dev/kmsg 2>&1 &
        else
                "$IWD" >/dev/null 2>&1 &
        fi
        sleep 2
else
        log "iwd already running"
fi

# Identify the wireless device name iwd registered (kernel netdev name).
# Newer iwd may rename to wlan0 directly; older may use phy-prefixed
# names depending on udev/mdev. Pick the first wlan* netdev present.
WLAN=$(ls /sys/class/net/ 2>/dev/null | grep -E '^wlan[0-9]' | head -1)
if [ -z "$WLAN" ]; then
        log "no wlan* netdev present yet -- iwd may still be loading firmware"
        log "  retry start-wifi after `dmesg | grep brcmfmac` shows device up"
        exit 0
fi
log "wireless device: $WLAN"

# Connect to the pre-staged SSID if a .psk file exists for it. iwd
# reads /var/lib/iwd/<SSID>.psk on demand, so the file just needs to
# be in place with mode 0600.
PSK_FILE=$(ls /var/lib/iwd/*.psk 2>/dev/null | head -1)
if [ -n "$PSK_FILE" ]; then
        SSID=$(basename "$PSK_FILE" .psk)
        log "auto-connecting $WLAN to '$SSID' (from $PSK_FILE)"
        "$IWCTL" station "$WLAN" connect "$SSID" || \
                log "  connect failed -- try \`iwctl\` interactively"
else
        log "no pre-staged PSK in /var/lib/iwd; run \`iwctl\` to connect"
fi
