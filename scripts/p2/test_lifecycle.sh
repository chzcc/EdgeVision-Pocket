#!/usr/bin/env bash
# Run in a fresh test directory with the X5 source executable as the sole argument.
set -euo pipefail
umask 077
if ! systemctl is-active --quiet cam-service.service; then
    echo "X5 cam-service is not ready. Check systemctl status cam-service.service before capture." >&2
    exit 1
fi
if [[ $# != 1 || ! -f $1 || ! -x $1 ]]; then
    echo "usage: bash test_lifecycle.sh /path/to/source" >&2
    exit 2
fi

exec /usr/bin/python3 -s -B - "$1" <<'PY'
import csv
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

source = Path(sys.argv[1]).resolve(strict=True)
cases = [('fail-vin', 1), ('sigterm', 143)] + [(f'round-{n:02}', 0) for n in range(1, 11)]
interrupted = 0


def interrupt(signum, _frame):
    global interrupted
    interrupted = signum


for sig in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
    signal.signal(sig, interrupt)


def rows(path):
    with path.open(newline='', encoding='utf-8') as file:
        return list(csv.DictReader(file, strict=True))


def snapshot(log, label):
    flow = Path('/sys/class/vps/flow')
    interrupts = {}
    print(label, time.monotonic_ns(), file=log)
    for line in Path('/proc/interrupts').read_text().splitlines():
        fields = line.split()
        if fields and fields[-1] in ('isp', 'isp_mi', 'isp_fe', 'vse'):
            print(line, file=log)
            interrupts[fields[-1]] = sum(int(value) for value in fields[1:] if value.isdigit())
    for name in ('fps_stats', 'fmgr_stats', 'path_stat'):
        print(name, (flow / name).read_text(), file=log)
    return interrupts


def supervise(child, directory, case, board):
    deadline = time.monotonic() + 20
    started = None
    sent = False
    while child.poll() is None:
        if interrupted:
            return 'interrupted'
        if time.monotonic() >= deadline:
            return 'timeout'
        if case != 'fail-vin' and started is None:
            log = directory / 'lifecycle.csv'
            if log.exists() and log.stat().st_size:
                if any(event['stage'] == 'preview_start' and event['rc'] == '0' for event in rows(log)):
                    started = time.monotonic()
                    time.sleep(0.4)
                    snapshot(board, 'capture')
        if case == 'sigterm' and not sent and started is not None and time.monotonic() - started >= 1:
            child.terminate()
            sent = True
        time.sleep(0.05)
    return 'term_not_sent' if case == 'sigterm' and not sent else ''


def verify(directory, case, expected):
    events = [(row['stage'], row['rc']) for row in rows(directory / 'lifecycle.csv')]
    soft = os.environ.get('P2_SOFT_ISP') == '1'
    if case == 'fail-vin':
        tail = [('vin_init', '0'), ('injected_after_vin', '-1'), ('vin_close', 'void'),
                ('camera_close', '0'), ('memory_close', '0'), ('exit', '1')]
    else:
        tail = [('flow_start', '0'), ('preview_start', '0'), ('flow_pause', '0'),
                ('flow_stop_begin', '0'), ('flow_stop', '0')]
        if not soft:
            tail += [('unbind_isp_vse', '0'), ('unbind_vin_isp', '0')]
        tail.append(('detach_camera', '0'))
        if soft:
            tail += [('vse_stop', '0'), ('vse_close', 'void')]
        else:
            tail += [('vse_close', 'void'), ('isp_close', 'void')]
        tail += [('vin_close', 'void'), ('camera_close', '0'), ('flow_close', 'void')]
        if soft:
            tail.append(('input_free', '0'))
        tail += [('memory_close', '0'), ('exit', str(expected))]
    if events[-len(tail):] != tail or any(rc != '0' for _, rc in events[:-len(tail)]):
        return 'lifecycle'
    pools = rows(directory / 'pool.csv')
    frames = rows(directory / 'frames.csv')
    if sorted(row['branch'] for row in pools) != ['detection', 'preview']:
        return 'pool_branches'
    if any(frame['branch'] not in ('detection', 'preview') for frame in frames):
        return 'frame_branch'
    if soft:
        vin = rows(directory / 'vin.csv')
        if len(vin) * 2 != len(frames):
            return 'vin_pair_count'
        for seq, record in enumerate(vin, 1):
            if (any(int(record[k]) != seq for k in ('seq', 'detection_seq', 'preview_seq'))
                    or record['completed'] != '1'
                    or any(int(record[k]) for k in ('cache_rc', 'convert_rc', 'release_rc', 'flush_rc', 'send_rc'))):
                return 'vin_ownership'
    for pool in pools:
        branch = pool['branch']
        records = [frame for frame in frames if frame['branch'] == branch]
        count = len(records)
        if (count == 0) != (case == 'fail-vin'):
            return f'{branch}_frame_count'
        if any(int(pool[key]) != count for key in ('borrowed', 'returned', 'valid')):
            return f'{branch}_balance'
        if any(int(pool[key]) for key in ('outstanding', 'duplicate_returns', 'pending', 'invalid')):
            return f'{branch}_ownership'
        if any(frame['release_rc'] != '0' or frame['valid'] != '1' for frame in records):
            return f'{branch}_release'
    return ''


def run(case, expected):
    directory = Path(case)
    directory.mkdir()
    env = dict(os.environ, P2_SECONDS='5', P2_STALL_PREVIEW='0')
    env.pop('P2_FAIL_AFTER', None)
    if case == 'fail-vin':
        env['P2_FAIL_AFTER'] = 'vin'
    child = None
    reason = ''
    with (directory / 'source.log').open('xb') as log, (directory / 'board.log').open('x') as board:
        before = snapshot(board, 'before')
        try:
            child = subprocess.Popen([source, '-s', '11'], cwd=directory, env=env,
                                     stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
            reason = supervise(child, directory, case, board)
        except (OSError, csv.Error, KeyError) as error:
            print(error, file=sys.stderr)
            reason = 'launch_or_monitor'
        finally:
            if child is not None and child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait()
                    reason = 'forced_kill'
            # Each directory was created exclusively for this invocation.
            for image in directory.glob('*.nv12'):
                image.unlink()
            after = snapshot(board, 'after')
            print('delta', {key: after[key] - before[key] for key in before}, file=board)
            board.flush()
            subprocess.run(['dmesg'], stdout=board, stderr=board)
    actual = child.returncode if child is not None else 'not_started'
    if not reason and actual != expected:
        reason = 'exit_code'
    if not reason:
        try:
            reason = verify(directory, case, expected)
        except (OSError, csv.Error, KeyError, ValueError) as error:
            print(error, file=sys.stderr)
            reason = 'missing_or_invalid_log'
    return actual, reason


with Path('lifecycle.tsv').open('x', encoding='utf-8') as output:
    def emit(*fields):
        line = '\t'.join(map(str, fields))
        print(line, file=output, flush=True)
        print(line, flush=True)

    emit('case', 'expected_rc', 'actual_rc', 'result', 'detail')
    passed = completed = 0
    for case, expected in cases:
        if interrupted:
            break
        if completed:
            # Allow the IMX415 power cycle to settle between independent processes.
            time.sleep(1)
        actual, reason = run(case, expected)
        completed += 1
        passed += not reason
        emit(case, expected, actual, 'FAIL' if reason else 'PASS', reason or '-')
        if reason:
            break
    status = 128 + interrupted if interrupted else int(passed != len(cases))
    emit('summary', 0, status, 'FAIL' if status else 'PASS',
         f'passed={passed} failed={completed - passed} skipped={len(cases) - completed}')
    sys.exit(status)
PY
