#!/bin/sh
# dumpstack [pid|comm|all]
#
# Walk /proc/[pid]/stack for tasks of interest and print each. With no
# argument, dumps every task in D (uninterruptible) state -- the usual
# suspects for SDIO / MMC / brcmfmac wedges. "all" dumps every task in
# the system. A numeric pid or a comm substring matches that one.
#
# Output format per task:
#
#   ==== PID 60 (kworker/0:1) state=D wchan=__mmc_claim_host
#   [<0>] __mmc_claim_host+0xbc/0x1b8
#   [<0>] brcmf_sdio_readshared+0x40/0x1e8 [brcmfmac]
#   ...

want="${1:-D}"

dump_one() {
        pid="$1"
        [ -d "/proc/$pid" ] || return
        [ -r "/proc/$pid/stack" ] || return
        comm=$(cat "/proc/$pid/comm" 2>/dev/null)
        state=$(awk '/^State:/ {print $2}' "/proc/$pid/status" 2>/dev/null)
        wchan=$(cat "/proc/$pid/wchan" 2>/dev/null)
        printf '==== PID %s (%s) state=%s wchan=%s\n' \
                "$pid" "$comm" "$state" "$wchan"
        cat "/proc/$pid/stack" 2>/dev/null
        echo
}

case "$want" in
        all)
                for d in /proc/[0-9]*; do
                        dump_one "${d#/proc/}"
                done
                ;;
        D)
                # Default: D-state tasks only
                for d in /proc/[0-9]*; do
                        pid="${d#/proc/}"
                        state=$(awk '/^State:/ {print $2}' "$d/status" 2>/dev/null)
                        [ "$state" = "D" ] && dump_one "$pid"
                done
                ;;
        [0-9]*)
                dump_one "$want"
                ;;
        *)
                # Treat as comm substring
                for d in /proc/[0-9]*; do
                        pid="${d#/proc/}"
                        comm=$(cat "$d/comm" 2>/dev/null)
                        case "$comm" in
                                *"$want"*) dump_one "$pid" ;;
                        esac
                done
                ;;
esac
