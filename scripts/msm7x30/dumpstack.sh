#!/bin/sh
# dumpstack -- walk /proc/<pid>/{status,stack} for every task and dump
# the ones that aren't running freely. Picks up both userspace processes
# and kernel threads.
#
# Defaults to D (uninterruptible) only. Pass extra state letters as the
# first arg to broaden, e.g. "DR" to also include R (running), "DRSZ"
# to dump everything except 'S' (interruptible sleep) which is the
# normal idle state and would flood the log.
#
# Output:
#   PID COMM (STATE) [parent=PPID]
#     <stack>
#
# Example:
#   dumpstack          -- only D-state (default)
#   dumpstack DR       -- D and R
#   dumpstack DRTZ     -- everything except S and I
#
# Uses /bin/sh + busybox seq + grep; no awk dependence beyond what
# busybox already provides.

STATES="${1:-D}"

# Build a sed-friendly character class from STATES (e.g. "DR" -> "[DR]")
class="["
i=0
len=${#STATES}
while [ $i -lt $len ]; do
    c=$(printf '%s' "$STATES" | cut -c$((i + 1)))
    class="$class$c"
    i=$((i + 1))
done
class="$class]"

echo "=== dumpstack: matching State: $class ($(date)) ==="

# /proc/[0-9]* covers TGIDs only; for threads we walk /proc/<tgid>/task/<tid>
for tgid_dir in /proc/[0-9]*; do
    [ -d "$tgid_dir" ] || continue
    tgid=${tgid_dir##*/}

    for task_dir in "$tgid_dir"/task/[0-9]*; do
        [ -d "$task_dir" ] || continue
        tid=${task_dir##*/}

        status_file="$task_dir/status"
        stack_file="$task_dir/stack"

        [ -r "$status_file" ] || continue
        [ -r "$stack_file" ] || continue

        # State line is e.g. "State:	D (disk sleep)"
        if ! grep -q "^State:[[:space:]]*$class" "$status_file" 2>/dev/null; then
            continue
        fi

        comm=$(cat "$task_dir/comm" 2>/dev/null)
        state=$(grep '^State:' "$status_file" 2>/dev/null | cut -f2-)
        ppid=$(grep '^PPid:' "$status_file" 2>/dev/null | cut -f2-)

        # tgid==tid is the group leader; otherwise it's a thread
        if [ "$tgid" = "$tid" ]; then
            echo "=== $tid $comm ($state) [parent=$ppid] ==="
        else
            echo "=== $tgid/$tid $comm ($state) [parent=$ppid, thread of $tgid] ==="
        fi
        cat "$stack_file" 2>/dev/null
    done
done

echo "=== dumpstack: done ==="
