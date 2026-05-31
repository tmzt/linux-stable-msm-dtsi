#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0
#
# usb_debug.sh -- crank host-side USB verbosity for MSM7x30 bring-up.
#
# Run on the LAPTOP (the USB host) before plugging the Speedy in. Enables
# dynamic_debug on usbcore + xhci so every enumeration step (port reset,
# Set Address, GET_DESCRIPTOR, etc.) gets printed with bytes + error codes.
# Also loads usbmon for packet-level capture.
#
# Usage:
#   sudo ./usb_debug.sh on       # enable verbose USB logging
#   sudo ./usb_debug.sh off      # quiet things back down
#   sudo ./usb_debug.sh tail     # live-tail dmesg with USB filter
#   sudo ./usb_debug.sh mon [bus]  # cat usbmon for bus (default 1)
#
# The "on" path is idempotent -- safe to run repeatedly.
#
# Bring-up reference: device-side traces land in the panel snapshot via
# the msm7x30-fb autoflush; host-side traces land here.

set -u

CTL=/sys/kernel/debug/dynamic_debug/control
USBMON_DIR=/sys/kernel/debug/usb/usbmon

need_root() {
	if [ "$(id -u)" -ne 0 ]; then
		echo "must be root (try: sudo $0 $*)" >&2
		exit 1
	fi
}

ddebug() {
	# $1 = dynamic_debug directive, e.g. 'module usbcore +p'
	if [ ! -w "$CTL" ]; then
		echo "warn: $CTL not writable (debugfs not mounted?)" >&2
		return 1
	fi
	echo "$1" > "$CTL"
}

cmd_on() {
	need_root on

	# Make sure all printk levels reach dmesg.
	dmesg -n 8 2>/dev/null || true

	# Whole-subsystem traces:
	ddebug 'module usbcore +p'    || true
	ddebug 'module xhci_hcd +p'   || true
	ddebug 'module xhci_mtk +p'   || true
	ddebug 'module xhci_pci +p'   || true   # in case host is xhci_pci instead
	# Narrower, in case the above is too chatty -- already enabled by +p,
	# kept here as a reference for selectively disabling:
	#   echo 'file drivers/usb/core/hub.c +p'     > "$CTL"
	#   echo 'file drivers/usb/core/message.c +p' > "$CTL"

	# Packet-level capture (usbmon). Module load is a no-op if built-in.
	modprobe usbmon 2>/dev/null || true

	echo "usb_debug: ON"
	echo "  dynamic_debug:  usbcore, xhci_hcd, xhci_mtk, xhci_pci -> +p"
	echo "  usbmon:         $(ls -d $USBMON_DIR/ 2>/dev/null || echo 'unavailable')"
	echo "  next:           plug the cable, then '$0 tail' or '$0 mon'"
}

cmd_off() {
	need_root off
	ddebug 'module usbcore -p'   || true
	ddebug 'module xhci_hcd -p'  || true
	ddebug 'module xhci_mtk -p'  || true
	ddebug 'module xhci_pci -p'  || true
	echo "usb_debug: OFF (dynamic_debug back to defaults)"
}

cmd_tail() {
	# Live tail, filtered to USB-related noise. Ctrl-C to stop.
	dmesg -wT --color=always \
		| stdbuf -oL grep --line-buffered -iE \
			'usb|xhci|hub|gadget|chipidea|hsusb|ci_hdrc'
}

cmd_mon() {
	need_root "mon"
	local bus="${1:-1}"
	local node="$USBMON_DIR/${bus}u"
	if [ ! -r "$node" ]; then
		echo "no $node -- is usbmon loaded? available: $(ls $USBMON_DIR 2>/dev/null)" >&2
		exit 1
	fi
	echo "usbmon: capturing on bus $bus (cat $node)" >&2
	echo "         Ctrl-C to stop; for pretty decoding pipe through 'usbmon_parse' or use wireshark with interface usbmon$bus" >&2
	cat "$node"
}

case "${1:-}" in
	on)    cmd_on ;;
	off)   cmd_off ;;
	tail)  cmd_tail ;;
	mon)   shift; cmd_mon "$@" ;;
	*)
		cat <<EOF
usb_debug.sh -- host-side USB verbosity helper

  $0 on              enable dynamic_debug + load usbmon
  $0 off             disable dynamic_debug
  $0 tail            live-tail dmesg, filtered to USB
  $0 mon [BUS]       cat usbmon for BUS (default 1)

Typical sequence:
  sudo $0 on
  sudo $0 tail          (in another terminal)
  # plug Speedy in via USB cable
EOF
		exit 1
		;;
esac
