#!/bin/sh
# debug-brcm -- toggle dyndbg traces, manage brcmfmac bindings, pre-load
# vendor subdrivers.
#
#   debug-brcm on       enable dyndbg (default)
#   debug-brcm off      disable dyndbg
#   debug-brcm status   show currently-enabled sites
#   debug-brcm load     modprobe brcmfmac + brcmfmac-wcc/bca/cyw in the
#                       right order so the in-kernel request_module()
#                       for "brcmfmac-wcc" during probe never has to fire.
#                       Avoids the -ENOENT we see when the kernel-side
#                       request_module can't locate the vendor module
#                       (busybox modprobe quirks, stale modules.dep, etc).
#   debug-brcm unbind   unbind brcmfmac from its SDIO device(s)
#   debug-brcm bind     bind brcmfmac to its SDIO device(s)
#   debug-brcm rescan   trigger a full mmc-core re-enumeration of the
#                       WiFi host via the local `scan` sysfs attr
#                       (drivers/mmc/core/host.c). The kernel tears
#                       down the bound SDIO card (bus_ops->remove +
#                       mmc_detach_bus + mmc_power_off, which fires
#                       mmc_pwrseq_power_off) and then re-attaches via
#                       mmc_detect_change -> mmc_rescan -> mmc_power_up
#                       (mmc_pwrseq_post_power_on). brcmfmac sees a
#                       fresh probe without us touching modules.
#
#                       Caveat: Speedy's gp10 (Vdd) and wlan-1v8 (vqmmc)
#                       are regulator-always-on in DT, so the rails
#                       don't actually drop -- only the pwrseq hooks
#                       fire. A real power cycle would need a WL_REG_ON
#                       gpio wired into a pwrseq driver (not in DT yet).
#                       Use this when the driver state is stale but the
#                       chip still answers CIS reads.
#
# Enables dev_dbg / brcmf_dbg sites in:
#   - drivers/net/wireless/broadcom/brcm80211/brcmfmac/    (main driver)
#   - drivers/net/wireless/broadcom/brcm80211/brcmfmac-wcc (BCM4329 family)
#   - drivers/net/wireless/broadcom/brcm80211/brcmutil/    (shared util)
#
# Useful for chasing firmware-download stalls, SDIO CMD53 errors, and
# chip_attach issues on BCM4329 via SDC3. Without dyndbg the brcmf_dbg
# trace points are compiled in but silent. unbind/bind let you re-run
# probe after `debug-brcm on` so the verbose firmware-load trace
# appears in dmesg from the start.

CTRL=/sys/kernel/debug/dynamic_debug/control
DRV=/sys/bus/sdio/drivers/brcmfmac

# Modules to flip. wcc/bca/cyw are family-specific subdrivers in the
# split-up brcmfmac (post-6.6 layout); only the loaded ones will match.
MODS="brcmfmac brcmfmac_wcc brcmfmac_bca brcmfmac_cyw brcmutil"

case "${1:-on}" in
        on)
                if [ ! -w "$CTRL" ]; then
                        echo "debug-brcm: $CTRL not writable -- is debugfs mounted?" >&2
                        exit 1
                fi
                for m in $MODS; do
                        echo "module $m +p"  > "$CTRL" 2>/dev/null
                done
                echo "debug-brcm: dyndbg enabled for $MODS"
                ;;
        off)
                if [ ! -w "$CTRL" ]; then
                        echo "debug-brcm: $CTRL not writable -- is debugfs mounted?" >&2
                        exit 1
                fi
                for m in $MODS; do
                        echo "module $m -p"  > "$CTRL" 2>/dev/null
                done
                echo "debug-brcm: dyndbg disabled"
                ;;
        status)
                if [ ! -r "$CTRL" ]; then
                        echo "debug-brcm: $CTRL not readable -- is debugfs mounted?" >&2
                        exit 1
                fi
                grep -E "brcmfmac|brcmutil" "$CTRL" \
                        | awk '{print $1, $NF}' \
                        | sort -u
                ;;
        load)
                # Load main driver first so its symbols are exported and
                # the fwvid registration API is available before any
                # vendor subdriver tries to call into it.
                modprobe brcmfmac || {
                        echo "debug-brcm: modprobe brcmfmac failed" >&2
                        exit 1
                }
                # Then each vendor subdriver. Best-effort: not every
                # build ships all three, and we don't actually need them
                # all unless the SDIO chip family demands one we missed.
                for v in wcc bca cyw; do
                        if modprobe brcmfmac-$v 2>/dev/null; then
                                echo "debug-brcm: loaded brcmfmac-$v"
                        else
                                echo "debug-brcm: brcmfmac-$v not loaded (ok if not built)" >&2
                        fi
                done
                ;;
        unbind)
                # Any directory entry in $DRV that's a device sym -- e.g.
                # mmc1:0001:1, mmc1:0001:2 -- gets unbound. Quiet skip if
                # the driver isn't loaded or has no devices bound.
                if [ ! -d "$DRV" ]; then
                        echo "debug-brcm: $DRV missing -- brcmfmac not loaded" >&2
                        exit 1
                fi
                for d in "$DRV"/*; do
                        [ -L "$d" ] || continue
                        name=${d##*/}
                        case "$name" in
                                bind|unbind|uevent|module|mod|.) continue ;;
                        esac
                        echo "$name" > "$DRV/unbind" && \
                                echo "debug-brcm: unbound $name"
                done
                ;;
        bind)
                # Walk the live SDIO bus for devices the brcmfmac driver
                # claims (compatible per drvdata), and bind each one. The
                # device path is the directory name under /sys/bus/sdio
                # /devices/.
                if [ ! -d "$DRV" ]; then
                        echo "debug-brcm: $DRV missing -- brcmfmac not loaded" >&2
                        exit 1
                fi
                for d in /sys/bus/sdio/devices/*; do
                        [ -d "$d" ] || continue
                        name=${d##*/}
                        # Skip already-bound: the device dir has a `driver`
                        # symlink only when bound.
                        [ -L "$d/driver" ] && continue
                        echo "$name" > "$DRV/bind" 2>/dev/null && \
                                echo "debug-brcm: bound $name"
                done
                ;;
        rescan)
                # Locate the mmc_host that has BCM4329 bound. The SDIO
                # vendor/device IDs for BCM4329 are 02d0:4329; we walk
                # /sys/bus/sdio/devices and follow the device->host
                # backlink. Falls back to mmc1 if nothing matches (the
                # Speedy default for sdcc3).
                host=
                for d in /sys/bus/sdio/devices/*; do
                        [ -d "$d" ] || continue
                        ven=$(cat "$d/vendor" 2>/dev/null)
                        if [ "$ven" = "0x02d0" ]; then
                                # ../../mmcN:0001 -> ../../../mmc_host/mmcN
                                host=$(basename "$(readlink -f "$d/../..")")
                                break
                        fi
                done
                if [ -z "$host" ]; then
                        host=mmc1
                        echo "debug-brcm: no BCM4329 found, defaulting to $host" >&2
                fi
                scan="/sys/class/mmc_host/$host/scan"
                if [ ! -w "$scan" ]; then
                        echo "debug-brcm: $scan missing or not writable" >&2
                        exit 1
                fi
                echo 1 > "$scan"
                echo "debug-brcm: rescan triggered on $host"
                ;;
        *)
                echo "usage: debug-brcm [on|off|status|load|unbind|bind|rescan]" >&2
                exit 2
                ;;
esac
