#!/bin/sh
# debug-mmci -- toggle dyndbg traces for the mmci stack.
#
#   debug-mmci on       enable (default)
#   debug-mmci off      disable
#   debug-mmci status   show currently-enabled sites
#
# Enables dev_dbg sites in:
#   - drivers/mmc/host/mmci.c           (mmci_request, mmci_cmd_irq, etc.)
#   - drivers/mmc/host/mmci_qcom_adm.c  (qcom_adm dma_start, pre_exec, kick)
#   - drivers/dma/qcom/qcom_adm.c       (ADM-DMA engine internals)
#
# Useful for chasing read/write hangs on the variant_qcom_adm path.
# Without dyndbg the traces are compiled in but silent.

CTRL=/sys/kernel/debug/dynamic_debug/control

if [ ! -w "$CTRL" ]; then
        echo "debug-mmci: $CTRL not writable -- is debugfs mounted?" >&2
        exit 1
fi

case "${1:-on}" in
        on)
                echo 'module armmmci +p'  > "$CTRL"
                echo 'module qcom_adm +p' > "$CTRL"
                echo "debug-mmci: dyndbg enabled for armmmci + qcom_adm"
                ;;
        off)
                echo 'module armmmci -p'  > "$CTRL"
                echo 'module qcom_adm -p' > "$CTRL"
                echo "debug-mmci: dyndbg disabled"
                ;;
        status)
                grep -E "armmmci|qcom_adm" "$CTRL" \
                        | awk '{print $1, $NF}' \
                        | sort -u
                ;;
        *)
                echo "usage: debug-mmci [on|off|status]" >&2
                exit 2
                ;;
esac
