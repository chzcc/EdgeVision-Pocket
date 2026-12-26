#!/usr/bin/env bash
# Run in an empty, private directory on the X5. Keep all evidence on the board.
set -euo pipefail
umask 077
if ! systemctl is-active --quiet cam-service.service; then
    echo "X5 cam-service is not ready. Check systemctl status cam-service.service before capture." >&2
    exit 1
fi

case "${1:-}" in
    stress)   capture_seconds=28; stalls=1; rounds=1; detect_seconds=26 ;;
    baseline) capture_seconds=600; stalls=0; rounds=3; detect_seconds=60 ;;
    *) echo "Usage: bash $0 stress|baseline" >&2; exit 2 ;;
esac
if (( $# != 1 )); then
    echo "Expected a single profile name" >&2
    exit 2
fi
here=$(CDPATH= cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
shopt -s dotglob nullglob
entries=(*)
if (( ${#entries[@]} != 0 )) || [[ ! -x "$here/source" || ! -r "$here/detect.py" ]]; then
    echo "Use an empty working directory with source and detect.py beside profile.sh" >&2
    exit 1
fi

capture_pid=
detect_pid=
cleanup() {
    trap '' HUP INT TERM
    for pid in "$detect_pid" "$capture_pid"; do
        if [[ -n $pid ]]; then
            kill -TERM "$pid" 2>/dev/null || :
            wait "$pid" 2>/dev/null || :
        fi
    done
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

process_fields() {
    local pid=$1 rss
    local -a stat=()
    # A process can exit between reads. Leave unavailable fields empty.
    rss=$(awk '/^VmRSS:/ {print $2}' "/proc/$pid/status" 2>/dev/null) || rss=
    # The process names here (python3 and source) contain no spaces.
    read -r -a stat 2>/dev/null < "/proc/$pid/stat" || :
    printf '%s,%s,%s' "$rss" "${stat[13]:-}" "${stat[14]:-}"
}

sample_resources() {
    local uptime ratio
    echo 'uptime_s,bpu0_ratio,detect_rss_kb,detect_utime,detect_stime,capture_rss_kb,capture_utime,capture_stime'
    while kill -0 "$detect_pid" 2>/dev/null; do
        read -r uptime _ < /proc/uptime
        ratio=
        read -r ratio 2>/dev/null < /sys/devices/system/bpu/bpu0/ratio || :
        printf '%s,%s,' "$uptime" "$ratio"
        process_fields "$detect_pid"
        printf ','
        process_fields "$capture_pid"
        printf '\n'
        sleep 1
    done
}

export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
unset P2_FAIL_AFTER
for ((i = 1; i <= rounds; i++)); do
    mkdir "round-$i"
    ln -s ../latest.nv12 "round-$i/latest.nv12"
done
P2_SECONDS=$capture_seconds P2_STALL_PREVIEW=$stalls "$here/source" -s 11 >capture.log 2>&1 &
capture_pid=$!
for ((i = 1; i <= rounds; i++)); do
    (
        cd "round-$i"
        exec /usr/bin/python3 -s -B "$here/detect.py" --live --seconds "$detect_seconds"
    ) >"round-$i/detect.log" 2>&1 &
    detect_pid=$!
    sample_resources >"round-$i/resources.csv"
    wait "$detect_pid"
    detect_pid=
done
wait "$capture_pid"
capture_pid=
