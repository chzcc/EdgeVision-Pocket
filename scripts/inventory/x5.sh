#!/usr/bin/env bash
# Read-only discovery. Never open the camera, I2C bus or UART.
set -u
export LC_ALL=C
if [[ $(uname -s) != Linux ]]; then
    echo 'Run this on the RDK X5 under Linux.' >&2
    exit 2
fi
printf '== Kernel and board ==\n'
date -u '+%FT%TZ'
uname -srm
grep '^MemTotal:' /proc/meminfo
df -h /tmp
for tool in cmake ctest g++ make python3; do
    command -v "$tool" && "$tool" --version | head -n 1
done
if [[ -r /proc/device-tree/model ]]; then
    tr -d '\000' </proc/device-tree/model
    printf '\n'
else
    echo 'Board model unavailable. Check the board label.'
fi
if [[ -r /etc/os-release ]]; then
    grep -E '^(PRETTY_NAME|VERSION_ID)=' /etc/os-release
fi
printf '\n== Installed packages ==\n'
if command -v dpkg-query >/dev/null; then
    dpkg-query -W -f='${db:Status-Abbrev} ${Package} ${Version}\n' |
        grep -Ei '^ii +[^ ]*(hobot|rdk-|tros|mipi-cam|hbrt|libdnn|multimedia)' ||
        echo 'No matching packages reported.'
else
    echo 'dpkg-query unavailable'
fi
printf '\n== Device paths only, no hardware access ==\n'
shopt -s nullglob
nodes=(/dev/ttyS* /dev/ttyUSB* /dev/ttyACM* /dev/video* /dev/media* /dev/i2c-* /dev/bpu*)
if (( ${#nodes[@]} )); then
    ls -ld -- "${nodes[@]}"
else
    echo 'No matching nodes.'
fi
if [[ -r /proc/cmdline ]]; then
    tr ' ' '\n' </proc/cmdline | grep '^console=' || echo 'No console= entry found.'
fi
if command -v systemctl >/dev/null; then
    printf 'serial-getty@ttyS1: '
    systemctl is-active serial-getty@ttyS1.service || true
fi
printf '\n== Candidate examples and environments ==\n'
for path in /app /opt/tros /opt/ros; do
    if [[ -d $path ]]; then
        find "$path" -maxdepth 7 ! -readable -prune -o \( -name read_isp_data -o -name get_isp_data -o -name mipi_camera.py -o -name mipi_cam.launch.py -o -name setup.bash -o -name sample_pipeline -o -name bpu -o -iname '*imx415*' \) -print
    else
        printf '%s absent\n' "$path"
    fi
done
printf '\nInventory only. Verify the board, pin mux, ownership and wiring separately.\n'
