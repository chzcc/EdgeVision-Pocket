#!/usr/bin/env bash
# Run in a new user-owned build directory on the X5.
set -euo pipefail
demo=/app/multimedia_samples/sample_pipeline/single_pipe_vin_isp_vse
here=$(cd "$(dirname "$0")" && pwd)
sample=$demo/single_pipe_vin_isp_vse.c
sha256sum "$sample" "$here/source.c"

python3 - "$demo" "$here/source.c" <<'PY'
import shlex
import subprocess
import sys
from pathlib import Path

demo, source = map(Path, sys.argv[1:])
build = Path.cwd()
target = demo.name
vendor = (demo / f'{target}.c').read_text()
generated = []
for node, next_function in (('vin', 'create_isp_node'), ('isp', 'check_vse_scale_ratio')):
    start = f'static int create_{node}_node(pipe_contex_t *pipe_contex)'
    _, separator, body = vendor.partition(start)
    block, end, _ = body.partition(f'static int {next_function}(')
    if not separator or not end or vendor.count(start) != 1:
        raise SystemExit(f'unexpected vendor {node} function layout')
    open_call = next((line for line in block.splitlines() if 'ret = hbn_vnode_open(' in line), '')
    if not open_call or block.count(open_call) != 1:
        raise SystemExit(f'unexpected vendor {node} open call')
    block = block.replace(open_call, open_call + '\n\t*opened = ret == 0;')
    generated.append(f'static int create_{node}_node(pipe_contex_t *pipe_contex, bool *opened)' + block)

with (build / 'p2_vendor.inc').open('x') as output:
    output.write('\n'.join(generated))

commands = [shlex.split(line) for line in subprocess.check_output(
    ['make', '-nB', 'all'], cwd=demo, text=True).splitlines() if line.strip()]
link = [line for line in commands if '-o' in line and
        Path(line[line.index('-o') + 1]).name == target and '-c' not in line]
compile_commands = [line for line in commands if '-c' in line and
                    Path(line[line.index('-c') + 1]).name == f'{target}.c']
if len(link) != 1 or len(compile_commands) != 1:
    raise SystemExit('unexpected vendor make commands')

def run(command):
    print(shlex.join(command), flush=True)
    subprocess.run(command, cwd=demo, check=True)

object_file = str(build / 'source.o')
command = compile_commands[0]
command[command.index('-c') + 1] = str(source)
command[command.index('-o') + 1] = object_file
run(command + ['-I', str(build), '-O3', '-pthread', '-fopenmp'])

command = link[0]
command[command.index('-o') + 1] = str(build / 'source')
vendor_object = [i for i, arg in enumerate(command) if Path(arg).name == f'{target}.o']
if len(vendor_object) != 1:
    raise SystemExit('unexpected vendor link object')
command[vendor_object[0]] = object_file
run(command + ['-pthread','-fopenmp'])
PY
