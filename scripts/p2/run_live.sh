#!/usr/bin/env bash
# Run on the X5 with source and detect.py beside this script.
set -euo pipefail
umask 077
if ! systemctl is-active --quiet cam-service.service; then
    echo "X5 cam-service is not ready. Check systemctl status cam-service.service before capture." >&2
    exit 1
fi

if [[ $# == 2 && $1 == --seconds ]]; then
    shift
fi
seconds=${1:-60}
if [[ $# -gt 1 || ! $seconds =~ ^[1-9][0-9]{0,2}$ ]] || (( seconds > 595 )); then
    echo "Usage: $0 [--seconds N] (1..595, default 60)" >&2
    exit 2
fi

here=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
if [[ ! -x "$here/source" || ! -r "$here/detect.py" ]]; then
    echo "Expected an executable source and readable detect.py in $here" >&2
    exit 1
fi
run=$(mktemp -d -- "${HOME:?}/edgevision-p2.XXXXXXXX")
cd -- "$run"
printf 'Run directory: %s\n' "$run"

capture_pid=
detector_pid=
cleanup() {
    local status=$?
    trap - EXIT
    trap '' HUP INT TERM
    for pid in "$detector_pid" "$capture_pid"; do
        if [[ -n $pid ]]; then
            kill -TERM "$pid" 2>/dev/null || :
            wait "$pid" 2>/dev/null || :
        fi
    done
    # The capture process writes its first/middle/last NV12 snapshots at shutdown.
    rm -f -- latest.nv12 {detection,preview}-{first,middle,last}.nv12 || status=1
    exit "$status"
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

# Allow time for model initialization and three warmup frames.
unset P2_FAIL_AFTER
P2_SECONDS=$((seconds + 5)) P2_STALL_PREVIEW=0 "$here/source" -s 11 >capture.log 2>&1 &
capture_pid=$!
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
/usr/bin/python3 -s -B "$here/detect.py" --live --seconds "$seconds" >detect.log 2>&1 &
detector_pid=$!

status=0
wait "$detector_pid" || status=$?
detector_pid=
if (( status != 0 )); then
    echo "Detection failed. See $run/detect.log and $run/capture.log" >&2
    exit "$status"
fi
wait "$capture_pid" || status=$?
capture_pid=
if (( status != 0 )); then
    echo "Capture failed. See $run/capture.log" >&2
    exit "$status"
fi
cat -- summary.json
