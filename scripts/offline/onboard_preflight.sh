#!/usr/bin/env bash
# Read-only X5 inventory followed by serial native build/test runs.
set -uo pipefail

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
stamp=$(date -u +%Y%m%dT%H%M%SZ)
out_root=${1:-"$root/../outputs/edgevision-pocket/preflight/$stamp"}
mkdir -p "$out_root"
summary="$out_root/summary.json"
service_state=unavailable
if command -v systemctl >/dev/null 2>&1; then
    service_state=$(systemctl is-active cam-service.service 2>&1 || true)
fi
if command -v media-ctl >/dev/null 2>&1; then
    media_output=$(media-ctl -p 2>&1 || true)
elif command -v v4l2-ctl >/dev/null 2>&1; then
    media_output=$(v4l2-ctl --list-devices 2>&1 || true)
else
    media_status=missing_tool
    media_output="media-ctl and v4l2-ctl are unavailable"
fi
if [[ ${media_status:-} != missing_tool ]]; then
    if grep -Eiq 'IMX[ -]?415' <<<"$media_output"; then
        media_status=imx415_found
    else
        media_status=imx415_not_found
    fi
fi
if [[ -e /dev/ttyS1 ]]; then
    tty_status=present
    if command -v fuser >/dev/null 2>&1; then
        tty_owners=$(fuser /dev/ttyS1 2>&1 || true)
        [[ -n "$tty_owners" ]] && tty_status=busy || tty_status=free
    else
        tty_status="present; fuser unavailable"
    fi
else
    tty_status=missing
fi

printf 'cam-service.service: %s\nIMX415 enumeration tool: %s\n%s\n/dev/ttyS1: %s\n' \
    "$service_state" "$media_status" "$media_output" "$tty_status" | tee "$out_root/preflight.txt"

declare -a modes=(none address thread)
declare -a codes=()
for mode in "${modes[@]}"; do
    build="$out_root/build-$mode"
    log="$out_root/test-native-$mode.log"
    (cd "$root" && bash scripts/test_native.sh x5 "$mode" "$build") >"$log" 2>&1
    code=$?
    codes+=("$code")
    printf '%s: exit=%s log=%s\n' "$mode" "$code" "$log" | tee -a "$out_root/preflight.txt"
done

printf '{"service":"%s","media_enumeration":"%s","ttyS1":"%s","tests":{"none":%s,"address":%s,"thread":%s}}\n' \
    "$service_state" "$media_status" "$tty_status" "${codes[0]}" "${codes[1]}" "${codes[2]}" > "$summary"
if [[ ${codes[0]} -ne 0 || ${codes[1]} -ne 0 || ${codes[2]} -ne 0 ]]; then
    exit 1
fi
exit 0
