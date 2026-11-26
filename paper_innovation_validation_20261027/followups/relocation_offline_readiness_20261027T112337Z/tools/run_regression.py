"""Bounded necessary post-relocation regression, strace plus Python audit."""
import argparse
import ast
import concurrent.futures
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

F=Path(__file__).resolve().parents[1]
sys.excepthook=sys.__excepthook__
sys.path.insert(0,str(F/'tools'))


def budget():
    cpus=len(os.sched_getaffinity(0));quota=-1;period=100000
    for q,p in [(Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us'),Path('/sys/fs/cgroup/cpu/cpu.cfs_period_us'))]:
        if q.is_file() and p.is_file():quota=int(q.read_text());period=int(p.read_text())
    v2=Path('/sys/fs/cgroup/cpu.max')
    if quota<0 and v2.is_file():
        q,p=v2.read_text().split();quota=-1 if q=='max' else int(q);period=int(p)
    effective=cpus if quota<0 else min(cpus,max(1,quota//period))
    mem={k:int(v.split()[0]) for k,v in (l.split(':',1) for l in Path('/proc/meminfo').read_text().splitlines()) if k in ('MemAvailable','MemTotal')}
    load=os.getloadavg();io=Path('/proc/pressure/io').read_text();avg=float(re.search(r'some avg10=([\d.]+)',io).group(1))
    jobs=min(8,max(1,effective-4));reason='Reserve four CPU equivalents for existing control/UI; nice10 and BLAS/OMP=1.'
    if load[0]>.85*effective or mem['MemAvailable']<3*1024**2 or avg>10:
        jobs=min(jobs,2);reason+=' Reduced for observed load/memory/I/O pressure.'
    return dict(affinity_cpus=cpus,effective_cpus=effective,quota_us=quota,period_us=period,memory_kib=mem,
        load_average=load,io_pressure=io,selected_workers=jobs,reason=reason,
        meaning='preflight, not online feedback latency or real task utilization')


def main():
    p=argparse.ArgumentParser();p.add_argument('--variant',choices=('all','prep','passive'),default='all')
    p.add_argument('--name',default='post_relocation_r1');p.add_argument('--tests');p.add_argument('--describe',action='store_true')
    args=p.parse_args();versions=('prep','passive') if args.variant=='all' else (args.variant,)
    if args.describe:
        print(json.dumps(dict(followup=str(F),variants=list(versions),code=[str(F/'src'/v) for v in versions],
            output_roots=[str(F/'runs'/v) for v in versions],offline_only=True,external_access_allowed=False),ensure_ascii=False));return 0
    if not re.fullmatch(r'[A-Za-z0-9_.-]+',args.name):raise ValueError('safe new run name required')
    if not Path('/usr/bin/strace').is_file():raise RuntimeError('strace dependency unavailable; not installing')
    from offline_guard import install,audit_state
    scripts=[F/'src'/v/'worker_runner.py' for v in versions]
    install(F,allowed_child_scripts=scripts)
    target=F/'runs/acceptance'/args.name;target.mkdir(parents=True)
    launch=target/'launch_logs';launch.mkdir()
    neutral=target/'neutral_cwd';neutral.mkdir()
    measured=budget();(target/'preflight.json').write_text(json.dumps(measured,indent=2)+'\n')
    requested=set(args.tests.split(',')) if args.tests else None
    jobs=[];expected=[]
    for version in versions:
        code=F/'src'/version;output_parent=F/'runs'/version/'workers'/args.name;output_parent.mkdir(parents=True)
        for path in sorted((code/'tests').glob('test_*.py')):
            if requested and path.name not in requested:continue
            cases=[]
            for cls in ast.parse(path.read_text()).body:
                if isinstance(cls,ast.ClassDef):cases.extend(path.stem+'.'+cls.name+'.'+n.name for n in cls.body if isinstance(n,ast.FunctionDef) and n.name.startswith('test_'))
            expected.extend(version+'::'+x for x in cases)
            jobs.append((version,path,output_parent/path.stem))
    if not jobs:raise RuntimeError('no selected test files')
    (target/'expected_cases.json').write_text(json.dumps(expected,indent=2)+'\n')
    before={str(p.relative_to(F)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (F/'src').rglob('*.py')}
    start=time.monotonic();rows=[]
    trace='open,openat,creat,write,pwrite64,writev,close,mkdir,mkdirat,rmdir,rename,renameat,renameat2,unlink,unlinkat,symlink,symlinkat,link,linkat,truncate,ftruncate,chmod,fchmod,fchmodat,utime,utimes,utimensat,chdir,fchdir,execve,execveat,clone,fork,vfork,socket,connect,bind,sendto,recvfrom,fsync,fdatasync'
    def one(index,job):
        version,path,output=job;stem=version+'__'+path.stem
        cwd=(F,F/'src'/version,neutral)[index%3]
        syscall_file=launch/(stem+'.syscalls.log')
        argv=['/usr/bin/strace','-f','-qq','-yy','-s','256','-e','trace='+trace,'-o',str(syscall_file),'--',sys.executable,'-I','-B',str(F/'src'/version/'worker_runner.py'),'--test',path.name,'--output',str(output)]
        env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1',DISPLAY='')
        t=time.monotonic()
        with (launch/(stem+'.stdout.log')).open('xb') as stdout,(launch/(stem+'.stderr.log')).open('xb') as stderr:
            result=subprocess.run(argv,cwd=str(cwd),env=env,stdin=subprocess.DEVNULL,stdout=stdout,stderr=stderr)
        return dict(variant=version,test_file=path.name,output=str(output),argv=argv,cwd=str(cwd),returncode=result.returncode,
            wall_sec=time.monotonic()-t,syscall_log=str(syscall_file))
    workers=min(measured['selected_workers'],len(jobs))
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:
        futures=[pool.submit(one,i,job) for i,job in enumerate(jobs)]
        for f in concurrent.futures.as_completed(futures):rows.append(f.result())
    from syscall_audit import summarize
    actual=[];failed=[];io_summary=[]
    for row in rows:
        path=Path(row['output'])/'result.json'
        if path.is_file():
            data=json.loads(path.read_text());actual.extend(row['variant']+'::'+x for x in data['case_ids'])
            if not data['passed'] or data['skipped']:failed.append(row['variant']+'/'+row['test_file'])
        else:failed.append(row['variant']+'/'+row['test_file'])
        if row['returncode'] and row['variant']+'/'+row['test_file'] not in failed:failed.append(row['variant']+'/'+row['test_file'])
        audit=summarize(row['syscall_log'],row['cwd'],F)
        io_summary.append(dict(variant=row['variant'],test_file=row['test_file'],**audit))
        if audit['outside_persistent_writes'] or audit['actual_network_syscalls'] or audit['unresolved_relevant_lines']:
            if row['variant']+'/'+row['test_file'] not in failed:failed.append(row['variant']+'/'+row['test_file'])
    after={str(p.relative_to(F)):hashlib.sha256(p.read_bytes()).hexdigest() for p in (F/'src').rglob('*.py')}
    passed=(not failed and set(actual)==set(expected) and len(actual)==len(expected)==len(set(actual)) and before==after)
    (target/'actual_syscall_io.json').write_text(json.dumps(io_summary,ensure_ascii=False,indent=2)+'\n')
    result=dict(status='passed' if passed else 'failed',phase='post_relocation_offline_only',expected_cases=len(expected),executed_cases=len(actual),
        case_ids=actual,missing_cases=sorted(set(expected)-set(actual)),unexpected_cases=sorted(set(actual)-set(expected)),duplicate_count=len(actual)-len(set(actual)),
        failed_files=failed,test_files=len(jobs),actual_workers=workers,measured_wall_sec=time.monotonic()-start,
        worker_commands=sorted(rows,key=lambda r:(r['variant'],r['test_file'])),source_sha256_at_test=before,
        tested_source_unchanged=before==after,real_device_validation=False,actual_capture=False,model_calls=0,Stage2_calls=0,grasp_evaluation_calls=0)
    (target/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    with (F/'logs/commands.jsonl').open('a',encoding='utf-8') as f:f.write(json.dumps(dict(argv=[sys.executable,'-I','-B',str(Path(__file__).resolve())]+sys.argv[1:],cwd=os.getcwd(),result=str(target/'result.json')),ensure_ascii=False)+'\n')
    (target/'master_python_io.json').write_text(json.dumps(audit_state(),ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:result[k] for k in ('status','expected_cases','executed_cases','failed_files','actual_workers','measured_wall_sec')},ensure_ascii=False))
    return 0 if passed else 1


if __name__=='__main__':raise SystemExit(main())
