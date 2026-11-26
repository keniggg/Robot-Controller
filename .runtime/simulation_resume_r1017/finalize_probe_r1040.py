"""Finite original-spool fsync diagnostic; does not rewrite original evidence.

Without --run-fsync this prints a read-only plan. The root agent owns actual
execution. Run only after the declared R1035 physical and render writers stop.
All original files are opened read-only; fsync changes durability, not bytes.
Reports go to one fresh, verified SSD output. This starts no physics/service.

Important limit: the historical spool has already been partly flushed. Hash
readback also warms page cache. Results cannot establish a cold-new-write bound.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import stat
import sys
import time

WORKSPACE = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(WORKSPACE))
from simulation_validation.evidence import reference, write_new
from simulation_validation.gpu_session_service import unit_info
from simulation_validation.isolation import _storage
from simulation_validation import render_spool

CAMPAIGN = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
                'simulation_supplement_completion_20261109T041430Z')
SOURCE = CAMPAIGN/'link_r1033/experiments/gpu_render_task_r1035/physics/render_channel'
DEFAULT_OUTPUT = CAMPAIGN/'finalize_probe_r1040'
UNITS = ('simulation-gpu-render-task-r1035.service', 'simulation-render-data-r1034.service')


def inventory(root, *, hashes):
    files = {}; directories = []
    for p in sorted(root.rglob('*')):
        if p.is_symlink(): raise ValueError('source spool symlink forbidden')
        s = p.stat()
        if stat.S_ISDIR(s.st_mode):
            directories.append(str(p.relative_to(root)))
        elif stat.S_ISREG(s.st_mode):
            row = dict(device=s.st_dev, inode=s.st_ino, bytes=s.st_size, mtime_ns=s.st_mtime_ns)
            if hashes: row['sha256'] = reference(p)['sha256']
            files[str(p.relative_to(root))] = row
        else: raise ValueError('source spool must contain regular files/directories only')
    return dict(files=files, directories=directories)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument('--run-fsync', action='store_true')
    parser.add_argument('--absolute-sec', type=int, default=120, choices=range(1, 121))
    args = parser.parse_args()
    root = SOURCE.resolve(strict=True)
    states = {u: unit_info(u) for u in UNITS}
    if any(s.get('ActiveState') in ('active', 'activating', 'deactivating') for s in states.values()):
        raise RuntimeError('refusing fsync measurement while a declared source writer is active')
    physical_root = root.parent
    latest = json.loads((physical_root/'latest.json').read_bytes())
    if latest['mode'] != 'finished_mj_step': raise ValueError('source physics is not closed')
    closed = json.loads((root/'closed.json').read_bytes())
    if closed['frames'] != 4556 or closed['failure'] is not None:
        raise ValueError('this finite diagnostic is bound to the sealed R1035 render spool')
    baseline = inventory(root, hashes=False)
    plan = dict(kind='closed_R1035_original_render_spool_flush_diagnostic',
        source_root=str(root), source_physics_stopped=True,
        source_first_failure='REFERENCE_RELEASE_NOT_SAME_WIRE',
        source_frames=closed['frames'], source_files=len(baseline['files']),
        source_directories=len(baseline['directories'])+1,
        source_logical_bytes=sum(r['bytes'] for r in baseline['files'].values()),
        scope='exactly one invocation of original render_spool.flush',
        fsync_uses_read_only_descriptors=True, original_file_content_rewrites=0,
        original_physical_steps=0, diagnostic_absolute_sec=args.absolute_sec,
        history_already_partly_synced=True, cold_new_write_bound_claimed=False,
        full_readback_hashing_warms_page_cache=True, units=states,
        original_flush_source=reference(WORKSPACE/'simulation_validation/render_spool.py'))
    if not args.run_fsync:
        print(json.dumps(plan, ensure_ascii=False, indent=2)); return

    storage, binding = _storage(args.output, 'ssd')
    output = args.output; output.mkdir()
    write_new(output/'plan.json', dict(plan, storage_binding=binding))
    before = inventory(root, hashes=True)
    if {n: {k:v for k,v in r.items() if k != 'sha256'} for n,r in before['files'].items()} != baseline['files']:
        raise ValueError('source changed while preparing read-only diagnostic')
    write_new(output/'before.json', before)
    original_fsync = os.fsync
    progress = dict(phase='starting', completed_files=0, completed_directories=0,
        completed_bytes=0, fsync_calls=0, fsync_wall_sec=0., progress_write_wall_sec=0.,
        maximum_fsync_wall_sec=0., current_path=None, last_completed_path=None,
        last_completed_monotonic_ns=None)
    last_write = 0
    slow = []
    def publish(force=False):
        nonlocal last_write
        now = time.monotonic_ns()
        if not force and now-last_write < 250_000_000: return
        start = time.perf_counter_ns()
        row = dict(progress, observed_monotonic_ns=now,
                   source_run_id=latest['run_id'], source_real_steps=latest['real_mj_step_calls'],
                   physical_steps=0, counter_semantics='increment only after original fsync returns successfully')
        tmp = output/'progress.json.tmp'
        with tmp.open('wb') as f: f.write(json.dumps(row, ensure_ascii=False).encode())
        os.replace(tmp, output/'progress.json')
        progress['progress_write_wall_sec'] += (time.perf_counter_ns()-start)/1e9
        last_write = now
    def traced_fsync(fd):
        path = Path(os.readlink('/proc/self/fd/'+str(fd)))
        if path != root and root not in path.parents:
            raise ValueError('diagnostic may fsync only the declared original render spool')
        s = os.fstat(fd); is_directory = stat.S_ISDIR(s.st_mode)
        progress.update(phase='fsync_directory' if is_directory else 'fsync_file', current_path=str(path))
        publish()
        began = time.perf_counter_ns()
        result = original_fsync(fd)
        elapsed = (time.perf_counter_ns()-began)/1e9
        progress['fsync_calls'] += 1; progress['fsync_wall_sec'] += elapsed
        progress['maximum_fsync_wall_sec'] = max(progress['maximum_fsync_wall_sec'], elapsed)
        progress['completed_directories' if is_directory else 'completed_files'] += 1
        if not is_directory: progress['completed_bytes'] += s.st_size
        progress['last_completed_path'] = str(path)
        progress['last_completed_monotonic_ns'] = time.monotonic_ns()
        if elapsed >= .010: slow.append(dict(path=str(path), directory=is_directory, fsync_wall_sec=elapsed))
        publish()
        return result
    def alarm(_signum, _frame):
        raise TimeoutError('diagnostic_absolute_fsync_limit')

    result = None; error = None; began = time.monotonic(); duration = None
    old_handler = signal.signal(signal.SIGALRM, alarm)
    signal.alarm(args.absolute_sec)
    os.fsync = traced_fsync
    try:
        publish(force=True)
        result = render_spool.flush(root)
        duration = time.monotonic()-began
    except BaseException as exc:
        duration = time.monotonic()-began
        error = dict(type=type(exc).__name__, message=str(exc))
    finally:
        os.fsync = original_fsync; signal.alarm(0); signal.signal(signal.SIGALRM, old_handler)
        progress['phase'] = 'completed' if error is None else 'failed'
        publish(force=True)

    after = inventory(root, hashes=True)
    unchanged = before == after
    write_new(output/'after.json', after)
    record = dict(plan, storage_binding=binding, original_flush_result=result,
        original_flush_wall_sec=duration, traced_fsync=progress,
        slow_fsync_calls=slow, error=error, before_after_contents_and_identity_equal=unchanged,
        full_hash_readback_verified=unchanged,
        wrappers_add_timing_and_progress_overhead=True,
        fsync_wait_and_python_metadata_time_are_separate=True,
        physical_steps=0, physics_started=False, source_failure_reclassified=False)
    write_new(output/'results.json', record)
    storage.validate(output, expected=binding)
    print(json.dumps(dict(output=str(output), fsync_wall_sec=duration,
        original_fsync_calls=progress['fsync_calls'], source_unchanged=unchanged,
        error=error), ensure_ascii=False))
    if error or not unchanged: raise RuntimeError('finite finalization diagnostic did not fully pass')


if __name__ == '__main__':
    main()
