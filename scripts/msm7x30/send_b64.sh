#!/bin/bash
# send_b64.sh -- host-side helper to push a binary file to the MSM7x30
# device over ttyACM0 by base64-encoding the bytes into the shell tty.
# Sidesteps xmodem-vs-printk contention; the wire stream is pure ASCII
# so kernel console output mixing in doesn't corrupt a transfer (it
# just yields a base64 decode error at the end and we retry).
#
# Usage:
#   send_b64.sh <local_file> [device_path]
#
# If device_path is omitted it defaults to /tmp/<basename(local_file)>.
#
# On the device side, the user must FIRST quiet the console (so dmesg
# noise can't land in the middle of the base64 stream) and then START
# the receiver:
#
#   echo 0 > /proc/sys/kernel/printk
#   base64 -d > /tmp/foo.tgz
#   # cursor blinks; this script writes b64 lines + Ctrl-D
#
# Then on the host:
#   scripts/msm7x30/send_b64.sh out/modules-usb3-26.tgz /tmp/modules.tgz
#
# After the script returns, on the device side run Enter to break out
# of the base64 -d (or it'll see the Ctrl-D and exit by itself):
#
#   ls -la /tmp/modules.tgz
#   echo 7 > /proc/sys/kernel/printk

set -euo pipefail

LOCAL="${1:?usage: send_b64.sh <local_file> [device_path]}"
REMOTE="${2:-/tmp/$(basename "$LOCAL")}"
TTY="${TTY:-/dev/ttyACM0}"

[ -r "$LOCAL" ] || { echo "send_b64.sh: cannot read $LOCAL" >&2; exit 1; }
[ -w "$TTY" ]   || { echo "send_b64.sh: cannot write $TTY (try sudo or chown)" >&2; exit 1; }

# Force the tty into a sane raw mode so the host doesn't translate
# \n -> \r\n or strip 8th bit. base64 stream is ASCII but precision
# matters for the Ctrl-D terminator.
stty -F "$TTY" 115200 raw -echo

bytes=$(wc -c < "$LOCAL")
echo "[send_b64] $LOCAL -> $TTY:$REMOTE  ($bytes bytes)"
echo "[send_b64] make sure device is running 'base64 -d > $REMOTE' before continuing"
read -rp "[send_b64] press Enter to start..."

# Stream the base64 then send EOT (Ctrl-D, 0x04) so the device's
# base64 -d sees EOF on stdin and exits cleanly.
( base64 < "$LOCAL"; printf '\x04' ) > "$TTY"

echo "[send_b64] done. Device should now have $REMOTE."
echo "          verify with: ls -la $REMOTE  (size should be $bytes)"
