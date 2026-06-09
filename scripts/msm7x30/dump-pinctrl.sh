#!/bin/sh
# dump-pinctrl -- dump pinctrl + GPIO state from debugfs. Useful for
# confirming PM8058 GPIO 38 (WLAN+BT 32 kHz LPO sleep clock) is in
# function "func2" and pushing the oscillator through.

DBG=/sys/kernel/debug

if [ ! -d "$DBG" ]; then
	echo "dump-pinctrl: $DBG not present -- is debugfs mounted?" >&2
	echo "  mount -t debugfs none /sys/kernel/debug" >&2
	exit 1
fi

if [ -r "$DBG/gpio" ]; then
	echo "=========================================="
	echo "  /sys/kernel/debug/gpio"
	echo "=========================================="
	cat "$DBG/gpio"
	echo
fi

if [ -d "$DBG/pinctrl" ]; then
	for d in "$DBG"/pinctrl/*; do
		[ -d "$d" ] || continue
		echo "=========================================="
		echo "  $d"
		echo "=========================================="
		for f in pinmux-pins pinconf-groups gpio-ranges; do
			if [ -r "$d/$f" ]; then
				echo "---- $f ----"
				cat "$d/$f"
			fi
		done
		echo
	done
fi

echo "=========================================="
echo "  WLAN LPO sleep clock check (PM8058 gpio38)"
echo "=========================================="
grep -E 'gpio38' "$DBG/gpio" 2>/dev/null
