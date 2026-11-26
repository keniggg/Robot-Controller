"""Run the complete adapter-only suite with isolated external worker outputs."""
import argparse
import ast
import concurrent.futures
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
CONTEXT = json.loads((HERE/'context.json').read_text())
RUN = Path(CONTEXT['run_dir'])


def resource_budget():
    memory = {k: int(v.split()[0]) for k, v in (line.split(':', 1)
        for line in Path('/proc/meminfo').read_text().splitlines()) if k in ('MemTotal', 'MemAvailable')}
    cpus = len(os.sched_getaffinity(0))
    quota, period = -1, 100000
    q, p = Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us'), Path('/sys/fs/cgroup/cpu/cpu.cfs_period_us')
    if q.is_file() and p.is_file(): quota, period = int(q.read_text()), int(p.read_text())
    if quota > 0: cpus = min(cpus, max(1, int(quota/period)))
    load = os.getloadavg()
    pressure = Path('/proc/pressure/io')
    io_pressure = pressure.read_text() if pressure.is_file() else None
    relevant = []
    for d in Path('/proc').iterdir():
        if not d.name.isdecimal(): continue
        try:
            argv = [x.decode('utf-8','replace') for x in (d/'cmdline').read_bytes().split(b'\0') if x]
            if any(Path(x).name in ('camera_node.py','alicia_d_driver_node','main_gui.py','roslaunch','rosmaster') for x in argv[:4]):
                relevant.append({'pid': int(d.name), 'argv': argv[:6]})
        except OSError: pass
    jobs = min(8, max(1, cpus-4))
    reason = 'Reserve four available CPUs for existing control/camera/UI; offline processes nice10, BLAS/OMP threads1.'
    if memory['MemAvailable'] < 3*1024**2 or load[0] > cpus*.85:
        jobs = min(jobs, 2); reason += ' Reduced due to measured memory/load pressure.'
    return dict(available_cpus=cpus, affinity_cpus=len(os.sched_getaffinity(0)),
        quota_us=quota, period_us=period, memory_kib=memory, load_average=load,
        io_pressure=io_pressure, passive_online_processes=relevant, selected_workers=jobs,
        reason=reason, sample_kind='preflight baseline, not task utilization or feedback-latency measurement')


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--name', default='full_r1')
    args = parser.parse_args()
    if not os.path.ismount('/media/zhuyupei/SanStand'): raise SystemExit('SanStand absent; no fallback')
    target = RUN/'workers'/args.name; target.mkdir()
    logs = target/'launch_logs'; logs.mkdir()
    budget = resource_budget()
    tests = sorted((HERE/'tests').glob('test_*.py'))
    expected = []
    for p in tests:
        tree = ast.parse(p.read_text())
        for cls in tree.body:
            if isinstance(cls, ast.ClassDef):
                expected += [p.stem+'.'+cls.name+'.'+n.name for n in cls.body
                             if isinstance(n, ast.FunctionDef) and n.name.startswith('test_')]
    before = {str(p.relative_to(HERE)): hashlib.sha256(p.read_bytes()).hexdigest() for p in HERE.rglob('*.py')}
    (target/'preflight.json').write_text(json.dumps(budget, ensure_ascii=False, indent=2)+'\n')
    (target/'expected_cases.json').write_text(json.dumps(expected, indent=2)+'\n')
    jobs = min(budget['selected_workers'], len(tests))
    start = time.monotonic(); rows = []
    def one(p):
        output = target/p.stem
        argv = ['nice','-n','10',sys.executable,'-I','-B',str(HERE/'worker_runner.py'),
                '--test',p.name,'--output',str(output)]
        env = dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1', PYTHONDONTWRITEBYTECODE='1')
        t0 = time.monotonic()
        with (logs/(p.stem+'.stdout.log')).open('xb') as out, (logs/(p.stem+'.stderr.log')).open('xb') as err:
            process = subprocess.run(argv, cwd=str(HERE), env=env, stdin=subprocess.DEVNULL, stdout=out, stderr=err)
        return dict(test_file=p.name, argv=argv, output=str(output), returncode=process.returncode,
                    wall_elapsed_sec=time.monotonic()-t0)
    with concurrent.futures.ThreadPoolExecutor(max_workers=jobs) as pool:
        futures = [pool.submit(one, p) for p in tests]
        for future in concurrent.futures.as_completed(futures): rows.append(future.result())
    actual = []; failures = []
    for r in rows:
        p = Path(r['output'])/'result.json'
        if p.is_file():
            data = json.loads(p.read_text()); actual.extend(data['case_ids'])
            if not data['passed'] or data['skipped'] or data['prohibited_modules_loaded']: failures.append(r['test_file'])
        else: failures.append(r['test_file'])
        if r['returncode'] != 0 and r['test_file'] not in failures: failures.append(r['test_file'])
    after = {str(p.relative_to(HERE)): hashlib.sha256(p.read_bytes()).hexdigest() for p in HERE.rglob('*.py')}
    result = dict(status='passed' if not failures and set(actual)==set(expected) and len(actual)==len(expected)==len(set(actual)) and before==after else 'failed',
        actual_workers=jobs, test_files=len(tests), expected_cases=len(expected), executed_cases=len(actual),
        missing_cases=sorted(set(expected)-set(actual)), unexpected_cases=sorted(set(actual)-set(expected)),
        duplicate_case_count=len(actual)-len(set(actual)), failed_test_files=failures,
        code_sha256=before, source_code_unchanged_during_run=before==after,
        worker_runs=sorted(rows,key=lambda r:r['test_file']), measured_wall_sec=time.monotonic()-start,
        complete_adapter_suite=True, complete_repository_suite=False, hardware_validation=False,
        network_calls=0, Stage2_calls=0, grasp_evaluator_calls=0,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat())
    (target/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    with (RUN/'logs/commands.jsonl').open('a',encoding='utf-8') as f:
        f.write(json.dumps({'argv':[sys.executable,'-I','-B',str(Path(__file__).resolve()),'--name',args.name],
            'cwd':os.getcwd(),'result':str(target/'result.json'),'worker_commands':rows}, ensure_ascii=False)+'\n')
    print(json.dumps({k:result[k] for k in ('status','actual_workers','test_files','expected_cases','executed_cases','missing_cases','duplicate_case_count','failed_test_files','measured_wall_sec')},ensure_ascii=False))
    return 0 if result['status']=='passed' else 1


if __name__=='__main__': raise SystemExit(main())
