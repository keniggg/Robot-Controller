#!/usr/bin/env python3
"""Continuously check the calibration heartbeat; never access a device port."""
import argparse
import json
import os
from pathlib import Path
import time

import psutil
from experiment_storage import select


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    args = parser.parse_args()
    storage = select(path=args.session)
    binding = storage.validate(args.session)
    last_state = None
    last_seq = None
    first = time.monotonic()
    events = (args.session/'monitor_events.jsonl').open('a', buffering=1)
    with (args.session/'monitor_pid.json').open('w') as stream:
        json.dump(dict(pid=os.getpid(), storage=binding, started=time.time()), stream, indent=2)
    process = None
    while True:
        storage.validate(args.session, expected=binding)
        try:
            data = json.loads((args.session/'latest.json').read_text())
            age = time.time() - data['time']
            fresh = 0 <= age < 1.5
            valid = {side: data['sides'][side]['valid'] for side in ('left', 'right')}
            state = 'online' if fresh and all(valid.values()) else 'stale' if not fresh else 'invalid_sensor'
            if process is None:
                process = psutil.Process(data['pid'])
                process.cpu_percent()
            status = dict(time=time.time(), state=state, data_age_sec=age, frame_seq=data['seq'],
                          new_frames=data['seq']-last_seq if last_seq is not None else None,
                          read_errors=data['errors'], sides_valid=valid,
                          units={side: data['sides'][side].get('unit') for side in valid},
                          totals={side: data['sides'][side].get('total') for side in valid},
                          capture=data.get('capture'), sample_count=data['sample_count'],
                          acquisition_cpu_percent=process.cpu_percent(),
                          acquisition_rss_mib=process.memory_info().rss/1024**2,
                          elapsed_sec=time.monotonic()-first)
            last_seq = data['seq']
        except (OSError, ValueError, KeyError, psutil.Error) as exc:
            state = 'monitor_read_error'
            status = dict(time=time.time(), state=state, error=str(exc))
        tmp = args.session/'monitor_latest.json.tmp'
        tmp.write_text(json.dumps(status, ensure_ascii=False, indent=2))
        tmp.replace(args.session/'monitor_latest.json')
        if state != last_state:
            events.write(json.dumps(status, ensure_ascii=False)+'\n')
            print(json.dumps(status, ensure_ascii=False), flush=True)
            last_state = state
        time.sleep(1)


if __name__ == '__main__':
    main()
