"""One-shot, host-side save/stop for an explicitly requested simulation deadline.

No robot imports, network, start/retry, or production process control.  The
operator supplies one canonical experiment root and the verified disk identity.
Only exact simulation module commands with an output below that root qualify.
"""
import argparse
import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time


MODULES = {'simulation_validation.a_physics_run', 'simulation_validation.isolation',
           'simulation_validation.prediction_run',
           'simulation_validation.gpu_broker', 'simulation_validation.gpu_registration_dispatch'}


def atomic(path, value):
    path = Path(path)
    tmp = path.with_name(path.name+'.tmp.'+str(os.getpid()))
    raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
    with tmp.open('xb') as f:
        f.write(raw); f.flush(); os.fsync(f.fileno())
    os.replace(tmp, path)
    fd = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
    try: os.fsync(fd)
    finally: os.close(fd)


def qualifies(argv, root):
    """Match argv tokens, never shell substrings, and reject symlink escapes."""
    try:
        i = argv.index('-m')
        module = argv[i+1]
        if module not in MODULES or argv[i+2] != 'run': return None
        output = Path(argv[argv.index('--output', i+3)+1])
        if not output.is_absolute() or output.resolve() != output or root not in output.parents:
            return None
        return {'module': module, 'output': str(output)}
    except (ValueError, IndexError, OSError):
        return None


def identity(pid):
    p = Path('/proc')/str(pid)
    stat = (p/'stat').read_text().rsplit(')', 1)[1].split()
    argv = (p/'cmdline').read_bytes().decode().rstrip('\0').split('\0')
    return {'pid': pid, 'start_ticks': int(stat[19]), 'argv': argv,
            'argv_sha256': hashlib.sha256((p/'cmdline').read_bytes()).hexdigest()}


def scan(root):
    found = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try:
            if p.stat().st_uid != os.getuid(): continue
            row = identity(int(p.name))
            match = qualifies(row['argv'], root)
            if match: found.append(dict(row, **match))
        except (OSError, ValueError, IndexError, UnicodeError):
            pass
    return found


def same_process(row):
    try: return identity(row['pid']) == {k: row[k] for k in ('pid','start_ticks','argv','argv_sha256')}
    except (OSError, ValueError, IndexError): return False


def disk_check(config):
    mount = Path(config['mount_point'])
    if not mount.is_mount() or mount.resolve() != mount:
        raise RuntimeError('selected SSD is not mounted; no fallback')
    st = mount.stat()
    uuid = Path('/dev/disk/by-uuid')/config['filesystem_uuid']
    if uuid.stat().st_rdev != st.st_dev or st.st_dev != config['device']:
        raise RuntimeError('selected SSD identity changed; no fallback')
    root = Path(config['experiment_root'])
    dest = Path(config['checkpoint_directory'])
    if (root.resolve() != root or dest.resolve() != dest or mount not in root.parents
            or mount not in dest.parents or root.stat().st_dev != st.st_dev):
        raise RuntimeError('noncanonical output or storage changed')
    return root, dest


def snapshot(root, workspace):
    records = []
    names = ('results.json','worker_results.json','latest.json','progress.json',
             'owner.json','accepted_qualification.json','reviewed_analysis.json',
             'analysis_summary.md','display_stop.json','worker_status.json','startup_receipt.json',
             'registration_watch.json','CURRENT_PROGRESS.md')
    # References plus hashes preserve traceability without copying large raw
    # trajectories or mutating historical results. Open files are marked live.
    for name in names:
        for f in sorted(root.glob('**/'+name)):
            if f.is_symlink() or f.stat().st_size > 8*1024*1024: continue
            raw = f.read_bytes()
            row = dict(path=str(f), sha256=hashlib.sha256(raw).hexdigest(), bytes=len(raw))
            if name in ('latest.json','progress.json','results.json'):
                try:
                    d = json.loads(raw)
                    row['summary'] = {k:d[k] for k in ('run_id','mode','sequence','cycle','phase',
                        'simulation_time_sec','real_mj_step_calls','status','success',
                        'full_task_success','error','total_physical_steps') if k in d}
                except ValueError: row['parse_error'] = True
            records.append(row)
    sources = {str(f): hashlib.sha256(f.read_bytes()).hexdigest()
               for f in sorted((workspace/'simulation_validation').rglob('*.py'))}
    return dict(utc=dt.datetime.now(dt.timezone.utc).isoformat(), records=records,
                simulation_source_sha256=sources, active_owned_processes=scan(root))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--request', type=Path, required=True)
    p.add_argument('--inspect-only', action='store_true')
    args = p.parse_args()
    config = json.loads(args.request.read_text())
    root, dest = disk_check(config)
    if args.inspect_only:
        print(json.dumps(dict(deadline_utc=config['deadline_utc'], active_owned_processes=scan(root))))
        return
    if time.time() < config['deadline_epoch_sec']:
        raise RuntimeError('deadline has not arrived; refusing early pause')
    workspace = Path(config['workspace'])
    # Save the actual pre-stop state first; then latch pause and request graceful
    # close. A process PID is always rechecked before signalling.
    atomic(dest/'progress_before_pause.json', snapshot(root, workspace))
    atomic(dest/'PAUSED.json', dict(reason=config.get('pause_reason','user_requested_2h50_deadline'),
        deadline_utc=config['deadline_utc'], resume_requires_user=True,
        request_path=str(args.request), recorded_utc=dt.datetime.now(dt.timezone.utc).isoformat()))
    targets = scan(root)
    actions = []
    for row in targets:
        output = Path(row['output'])
        if row['module'] in ('simulation_validation.gpu_broker','simulation_validation.gpu_registration_dispatch'):
            if same_process(row):
                os.kill(row['pid'],signal.SIGINT)
                actions.append(dict(pid=row['pid'],action='SIGINT_verified_simulation_data_process'))
        if row['module'] == 'simulation_validation.a_physics_run':
            latest = output/'physics/latest.json'
            owner = output/'owner.json'
            if latest.exists() and owner.exists():
                state = json.loads(latest.read_text()); own = json.loads(owner.read_text())
                stop = output/'physics/display_stop.json'
                if own.get('pid') == row['pid'] and own.get('run_id') == state.get('run_id') and not stop.exists():
                    atomic(stop, dict(run_id=state['run_id'], reason='user_requested_timed_pause',
                                      checkpoint=str(dest/'progress_before_pause.json')))
                    actions.append(dict(pid=row['pid'], action='graceful_stop_file', path=str(stop)))
    until = time.monotonic()+20.
    while any(same_process(r) for r in targets) and time.monotonic()<until:
        time.sleep(.25)
    for row in targets:
        if same_process(row):
            os.kill(row['pid'], signal.SIGINT)
            actions.append(dict(pid=row['pid'], action='SIGINT_verified_simulation_owner'))
    until = time.monotonic()+20.
    while any(same_process(r) for r in targets) and time.monotonic()<until:
        time.sleep(.25)
    # If an owner remains, record the incomplete stop. No broad process kill.
    final = snapshot(root, workspace)
    final.update(actions=actions, pause_complete=not final['active_owned_processes'])
    atomic(dest/'progress_after_pause.json', final)
    note = ('按用户要求到时保存并暂停；等待用户明确唤醒。\n\n'
            '本文件不表示抓取成功。各轮真实结果和原始轨迹留在原实验目录，'
            'progress_after_pause.json 保存结果索引、源码哈希和停止状态。\n\n'
            '暂停完成：'+str(final['pause_complete'])+'\n'
            '实验根：'+str(root)+'\n'
            '恢复前读取本目录 CURRENT_PROGRESS.md 与 progress_after_pause.json；'
            '核对来源/SSD、检查有无残留本任务进程，再经用户唤醒新建 run_id。\n')
    (dest/'PAUSE_RECEIPT.md').write_text(note)
    print(json.dumps(dict(checkpoint=str(dest), pause_complete=final['pause_complete'])))


if __name__ == '__main__': main()
