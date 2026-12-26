#!/usr/bin/env bash
# Run inside a fresh, user-owned work directory on the X5.
set -euo pipefail
src=/app/multimedia_samples
demo="$src/sample_isp/get_isp_data"
here=$(cd "$(dirname "$0")" && pwd)
sha256sum "$demo/get_isp_data.c" "$here/scene_probe.c"
"$demo/get_isp_data" -h | grep -E 'index: 11 +sensor_name: imx415-30fps-4lane'

# Keep vendor initialization and teardown and substitute the command handler.
python3 - "$demo/get_isp_data.c" <<'PY'
import sys
from pathlib import Path

text = Path(sys.argv[1]).read_text()
marker = 'static void handle_user_command(pipe_contex_t *pipe_contex, int sensor_count)\n{'
prefix, separator, suffix = text.partition(marker)
if not separator or marker in suffix or 'hbn_vflow_stop' not in prefix:
    raise SystemExit('unexpected get_isp_data.c layout')
with Path('p1c_sample.inc').open('x') as output:
    output.write(prefix)
PY

link_commands=$(cd "$demo" && make -nB all)
mapfile -t objs < <(awk '$3=="-o" && $4=="get_isp_data" {for(i=6;i<=NF;i++) if ($i ~ /\.o$/) print $i}' <<< "$link_commands")
test "${#objs[@]}" -gt 0
set -x
gcc -Wall -Werror -O3 -I. -I/usr/hobot/include/ -I/usr/hobot/include/HAL/ \
  -I"$src/include/" -I"$src/utils/" -I/usr/include/drm/ -I/usr/include/GC820/ \
  -I/usr/include/dnn/ -I"$src/vp_sensors" "$here/scene_probe.c" "${objs[@]}" \
  -L/usr/hobot/lib -L"$src/lib" -lcam -lvpf -lhbmem -lgdcbin -lcjson -lpthread -lalog -ldl -o scene_probe
