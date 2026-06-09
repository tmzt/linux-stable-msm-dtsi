#!/bin/sh
# dump-lk -- read 32-bit words from the LK (Little Kernel) info region
# at 0x2FC00000 + offsets. Lives just above the ramoops reserved-memory
# region; downstream HBOOT / LK leaves a small block of cookie /
# reboot-reason / handoff fields here that we can sniff for clues.
#
# Each line prints as: "+<off>: <hex value>"

for off in 0c 10 14 18 1c 20 24 28 2c 30 34 38 3c 40 44 \
	   48 4c 50 54 58 5c 60 64 68 6c 70 74 78 7c 80 84 88; do
	printf '+%s: ' "$off"
	devmem 0x2FC000$off
done
