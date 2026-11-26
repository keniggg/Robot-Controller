#!/usr/bin/python3
"""Read Linux resource counters while one recorded task is running."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W / 'tools'))
from experiment_storage import select


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--result', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--phase', required=True)
    args = p.parse_args()
    storage = select('ssd')
    identity = storage.validate(args.output, subtree=storage.maintenance_root)
    storage.validate(args.result)
    rows = []
    started = time.monotonic()
    with args.output.open('x', buffering=1) as stream:
        while True:
            storage.validate(args.output, expected=identity)
            mem = dict(line.split(':', 1) for line in Path('/proc/meminfo').read_text().splitlines())
            row = dict(utc_ns=time.time_ns(), monotonic=time.monotonic(),
                cpu=[int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:]],
                loadavg=os.getloadavg(), mem_available_kib=int(mem['MemAvailable'].split()[0]),
                swap_used_kib=int(mem['SwapTotal'].split()[0])-int(mem['SwapFree'].split()[0]),
                io_pressure=Path('/proc/pressure/io').read_text(),
                cpu_pressure=Path('/proc/pressure/cpu').read_text(),
                result_exists=args.result.exists())
            stream.write(json.dumps(row) + '\n')
            rows.append(row)
            if row['result_exists'] or time.monotonic()-started > 2400.:
                break
            time.sleep(2.)
    intervals = []
    for first, last in zip(rows, rows[1:]):
        delta = [b-a for a, b in zip(first['cpu'], last['cpu'])]
        total = sum(delta[:8])
        if total > 0:
            intervals.append(dict(busy=100.*(total-delta[3]-delta[4])/total,
                io_wait=100.*delta[4]/total))
    summary = dict(phase=args.phase, source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        storage_binding=identity, sample_count=len(rows), elapsed_sec=time.monotonic()-started,
        cpu_count=len(os.sched_getaffinity(0)),
        mean_host_busy_percent=sum(r['busy'] for r in intervals)/max(1, len(intervals)),
        peak_host_busy_percent=max((r['busy'] for r in intervals), default=0.),
        mean_io_wait_percent=sum(r['io_wait'] for r in intervals)/max(1, len(intervals)),
        minimum_mem_available_kib=min(r['mem_available_kib'] for r in rows),
        maximum_swap_used_kib=max(r['swap_used_kib'] for r in rows),
        result_observed=rows[-1]['result_exists'],
        interpretation='Whole-host task-time counters include live camera/GUI/control; CPU configuration is not measured utilization.')
    output = args.output.with_suffix('.summary.json')
    raw = (json.dumps(summary, indent=2) + '\n').encode()
    with output.open('xb') as stream:
        stream.write(raw)
        stream.flush()
        os.fsync(stream.fileno())
    assert output.read_bytes() == raw
    print(json.dumps(summary))


if __name__ == '__main__':
    main()
