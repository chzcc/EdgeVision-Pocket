#!/usr/bin/env bash
# Run inside a fresh, user-owned P0 work directory on the X5.
set -euo pipefail
src=/app/multimedia_samples
demo="$src/sample_isp/get_isp_data"
here=$(cd "$(dirname "$0")" && pwd)
test ! -e p0_sample.inc
sha256sum "$demo/get_isp_data.c" "$here/isp_probe.c"
"$demo/get_isp_data" -h | grep -E 'index: 11 +sensor_name: imx415-30fps-4lane'
# Keep the vendor's initialization, stop and release paths. The sample declares
# its handler at the top and defines it at the end. Fail on layout changes.
python3 - "$demo/get_isp_data.c" <<'PY'
import sys, pathlib
text=pathlib.Path(sys.argv[1]).read_text()
marker='static void handle_user_command(pipe_contex_t *pipe_contex, int sensor_count)\n{'
assert text.count(marker)==1 and 'hbn_vflow_stop' in text.split(marker)[0]
pathlib.Path('p0_sample.inc').write_text(text.split(marker)[0])
PY
mapfile -t objs < <(cd "$demo" && make -nB all | awk '$3=="-o" && $4=="get_isp_data" {for(i=6;i<=NF;i++) if ($i ~ /\.o$/) print $i}')
test -n "$objs"
set -x
gcc -Wall -Werror -O2 -I. -I/usr/hobot/include/ -I/usr/hobot/include/HAL/ \
  -I"$src/include/" -I"$src/utils/" -I/usr/include/drm/ -I/usr/include/GC820/ \
  -I/usr/include/dnn/ -I"$src/vp_sensors" "$here/isp_probe.c" "${objs[@]}" \
  -L/usr/hobot/lib -L"$src/lib" -lcam -lvpf -lhbmem -lgdcbin -lcjson -lpthread -lalog -ldl -o isp_probe
