#!/usr/bin/python3
"""Launch the existing isolated validator and passively sample its task window."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

W = Path(__file__).resolve().parents[2]
E = Path('/media/zhuyupei/SanStand/实验记录/Robot-Controller')
R = E/'ros_log/full_latest_gen41_restart_20261018T011222Z/gen58_resume_r1/observation_pose_fix/held_lattice_fix_r1/seed_wait_fix_r1/contact_feedback_fix_r1/actual_gen63_baseline_validation_20261023T041149Z/high_accuracy_grasp_r1/arrival_margin_repair_r1'
RUNNER = W/'.runtime/verify_integrated_failure_repair.py'
SAMPLER = W/'tools/diagnostics/sample_bound_process_resources.py'
CHILDREN = []
LAUNCH_OUTPUT = None


def ref(path):
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def save(path, value):
    assert Path('/media/zhuyupei/SanStand').is_mount()
    assert E.stat().st_dev == Path('/media/zhuyupei/SanStand').stat().st_dev
    raw = (json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
    with path.open('xb') as stream:
        stream.write(raw)
    assert path.read_bytes() == raw


def identity(pid):
    fields = (Path('/proc')/str(pid)/'stat').read_text().rsplit(')', 1)[1].split()
    return dict(pid=pid, start_ticks=int(fields[19]), parent_pid=int(fields[1]))


def cpu():
    return [int(v) for v in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]


def own(child):
    CHILDREN.append((child, identity(child.pid)))
    return child


def cleanup_owned():
    rows = []
    for child, expected in reversed(CHILDREN):
        row = dict(identity=expected, returncode=child.poll(), terminated_by_launcher=False)
        try:
            if child.poll() is None:
                assert identity(child.pid) == expected
                assert os.getpgid(child.pid) == child.pid
                os.killpg(child.pid, signal.SIGTERM)
                row['terminated_by_launcher'] = True
                try:
                    child.wait(timeout=5.)
                except subprocess.TimeoutExpired:
                    assert identity(child.pid) == expected
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=5.)
            row['returncode'] = child.poll()
        except (OSError, AssertionError, subprocess.SubprocessError) as exc:
            row['cleanup_error'] = repr(exc)
        rows.append(row)
    if LAUNCH_OUTPUT is not None and LAUNCH_OUTPUT.is_dir():
        try:
            save(LAUNCH_OUTPUT/'launcher_cleanup.json', dict(children=rows,
                completion_written=(LAUNCH_OUTPUT/'completion.json').exists()))
        except (OSError, AssertionError):
            pass  # Never write a cleanup report to another disk after unmount.


def main():
    global LAUNCH_OUTPUT
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name', required=True)
    parser.add_argument('--jobs', type=int, default=8)
    parser.add_argument('--pilot-file', action='append', default=[])
    args = parser.parse_args()
    assert sys.flags.no_user_site and not sys.flags.optimize
    assert Path('/media/zhuyupei/SanStand').is_mount()
    assert Path(args.name).name == args.name and 1 <= args.jobs <= 8
    assert not (R/args.name).exists(), 'native output already exists; never reuse results'
    out = R/(args.name+'_launch')
    out.mkdir()
    LAUNCH_OUTPUT = out
    affinity = sorted(os.sched_getaffinity(0))
    quota = {str(p):p.read_text().strip() for p in (
        Path('/sys/fs/cgroup/cpu.max'), Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us'),
        Path('/sys/fs/cgroup/cpu/cpu.cfs_period_us')) if p.exists()}
    a = cpu()
    tick = time.monotonic()
    time.sleep(2.)
    delta = [b-a for a,b in zip(a, cpu())]
    mem = {k:int(v.split()[0])*1024 for k,v in (line.split(':',1)
        for line in Path('/proc/meminfo').read_text().splitlines())}
    busy = (sum(delta)-delta[3]-delta[4])/sum(delta)*os.cpu_count()
    storage = os.statvfs(E)
    preflight = dict(recorded_ns=time.time_ns(), sample_sec=time.monotonic()-tick,
        available_cpus=affinity, cpu_quota=quota, available_memory_bytes=mem['MemAvailable'],
        loadavg=os.getloadavg(), host_busy_core_equivalents=busy,
        iowait_fraction=delta[4]/sum(delta), free_bytes=storage.f_bavail*storage.f_frsize,
        pressure={n:Path('/proc/pressure/'+n).read_text() for n in ('cpu','io','memory')},
        jobs=args.jobs, test_affinity=affinity[-args.jobs:], nice_increment=10,
        allocation_reason='At most eight workers on eight CPUs, leaving four CPUs outside the test affinity on this twelve-CPU VM; lower test scheduling priority preserves the live camera/control/GUI budget. Host samples include all tasks; GNU time attributes actual test CPU separately.')
    save(out/'prelaunch_resources.json', preflight)
    assert len(affinity) >= args.jobs+2 and mem['MemAvailable'] > 6*2**30
    assert preflight['iowait_fraction'] < .10 and busy < len(affinity)-args.jobs+1
    assert preflight['free_bytes'] > 4*2**30
    for key,value in quota.items():
        if key.endswith('quota_us'):
            assert value == '-1'
        if key.endswith('cpu.max'):
            assert value.split()[0] == 'max'
    parent = identity(os.getpid())
    save(out/'targets.json', dict(targets={'launcher':parent}, evidence=[ref(Path(__file__))]))
    sampler_command = [sys.executable, '-B', str(SAMPLER), '--targets', str(out/'targets.json'),
        '--output', str(out/'resources'), '--duration-sec', '2400',
        '--stop-file', str(out/'STOP'), '--task-window-file', str(out/'task_window.json'),
        '--extra-targets-file', str(out/'extra_targets.json')]
    env = dict(os.environ, PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1')
    with (out/'sampler.log').open('x') as sampler_log:
        sampler = own(subprocess.Popen(sampler_command, cwd=W, env=env,
            stdout=sampler_log, stderr=subprocess.STDOUT, start_new_session=True))
        ready_by = time.monotonic()+10.
        while True:
            assert sampler.poll() is None and time.monotonic() < ready_by
            try:
                ready = json.loads((out/'resources/manifest.json').read_bytes())
                assert ready['sampler_identity']['pid'] == sampler.pid
                break
            except (OSError, ValueError):
                pass
            time.sleep(.05)
        command = [sys.executable, '-B', str(RUNNER), '--name', args.name,
                   '--jobs', str(args.jobs)]
        for path in args.pilot_file:
            command.extend(['--pilot-file', path])
        assert not (R/args.name).exists(), 'native output appeared before start'
        started = time.time_ns()
        save(out/'task_window.json', dict(start_ns=started, end_ns=None,
            scope='actual native validator invocation; preparation excluded'))
        def test_budget():
            os.nice(10)
            os.sched_setaffinity(0, affinity[-args.jobs:])
        with (out/'native.log').open('x') as native_log:
            runner = own(subprocess.Popen(command, cwd=W, env=env, stdout=native_log,
                stderr=subprocess.STDOUT, preexec_fn=test_budget, start_new_session=True))
            save(out/'extra_targets.json', dict(targets={'native_runner':identity(runner.pid)}))
            save(out/'launch.json', dict(command=command, runner=identity(runner.pid),
                launcher=parent, sampler=identity(sampler.pid), started_ns=started,
                native_runner=ref(RUNNER), sampler_source=ref(SAMPLER), launcher_source=ref(Path(__file__)),
                sampler_ready_before_runner=True,
                worker_cpu_scope='Each independent file GNU time; native process CPU excludes children',
                host_scope='whole VM within exact validator invocation'))
            print(json.dumps(dict(started=True, command=command, output=str(out))), flush=True)
            code = runner.wait()
        sampler_ended_early = sampler.poll() is not None
        ended = time.time_ns()
        # The sampler deliberately rereads this caller-owned boundary file.
        window = dict(start_ns=started, end_ns=ended,
                      scope='actual native validator invocation; preparation excluded')
        raw = json.dumps(window).encode()
        temp = out/'task_window.complete.tmp'
        temp.write_bytes(raw)
        os.replace(temp, out/'task_window.json')
        (out/'STOP').write_text('native runner completed\n')
        sampler_code = sampler.wait(timeout=10.)
    result_path = R/args.name/'result.json'
    completion = dict(native_returncode=code, sampler_returncode=sampler_code,
        sampler_ended_before_runner=sampler_ended_early,
        started_ns=started, finished_ns=ended,
        result=ref(result_path) if code == 0 and result_path.exists() else None)
    save(out/'completion.json', completion)
    if code == 0 and result_path.exists():
        result = json.loads(result_path.read_bytes())
        native_manifest = json.loads((R/args.name/'manifest.json').read_bytes())
        resources = []
        for row in result['files']:
            path = Path(row['output'])/'resources.txt'
            text = path.read_text()
            def number(label):
                match = re.search(r'^\s*'+re.escape(label)+r':\s*([0-9.]+)\s*$', text, re.M)
                assert match, (path,label)
                return float(match.group(1))
            resources.append(dict(binding=ref(path), cpu_sec=number('User time (seconds)')+
                number('System time (seconds)'), peak_rss_kib=number('Maximum resident set size (kbytes)')))
        samples = [json.loads(line) for line in (out/'resources/samples.jsonl').read_text().splitlines()]
        # Each rate covers the preceding sample too. Discard the first/last
        # boundary-straddling interval rather than counting preparation idle.
        active = [row for previous,row in zip(samples,samples[1:])
            if started <= previous['wall_ns'] < row['wall_ns'] < ended
            and 'busy_fraction_excluding_iowait' in row.get('host',{})]
        duration = sum(row['interval_sec'] for row in active)
        assert duration > 0.
        summary = dict(run=ref(result_path), wall_sec=result['wall_sec'],
            jobs=native_manifest['jobs'], requested_jobs=args.jobs,
            worker_total_cpu_sec=sum(row['cpu_sec'] for row in resources),
            worker_average_busy_core_equivalents=sum(row['cpu_sec'] for row in resources)/result['wall_sec'],
            host_average_busy_core_equivalents=sum(row['host']['busy_fraction_excluding_iowait']*
                row['interval_sec'] for row in active)*os.cpu_count()/duration,
            host_iowait_fraction=sum(row['host']['iowait_fraction']*row['interval_sec'] for row in active)/duration,
            host_min_available_memory_bytes=min(row['host']['memory']['MemAvailable_bytes'] for row in active),
            worker_resources=resources, sampled_task_seconds=duration,
            task_window_seconds=(ended-started)/1e9,
            complete_interval_coverage_fraction=duration/((ended-started)/1e9),
            boundary_partial_intervals_excluded=True,
            host_scope='all VM processes during actual run, including online ROS and storage maintenance',
            single_thread_acceleration_claimed=False)
        save(out/'resource_summary.json', summary)
        print(json.dumps({k:v for k,v in summary.items() if k != 'worker_resources'}), flush=True)
        print(json.dumps(dict(summary=result['summary'], passed=result['passed'],
            full_regression_passed=result['full_regression_passed'], source_unchanged=result['source_unchanged'])), flush=True)
    return code or sampler_code or (2 if sampler_ended_early else 0)


if __name__ == '__main__':
    def cancelled(number, _frame):
        raise SystemExit(128+number)
    signal.signal(signal.SIGTERM, cancelled)
    try:
        code = main()
    finally:
        cleanup_owned()
    raise SystemExit(code)
