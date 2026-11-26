"""Resource-budgeted targeted files and CLI probes, with actual syscall traces."""
import sys
sys.excepthook=sys.__excepthook__;sys.dont_write_bytecode=True
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
import os,json,time,subprocess,hashlib,concurrent.futures,re
from syscall_audit import summarize
def save(p,x):p.write_text(json.dumps(x,ensure_ascii=False,indent=2)+'\n')
def main():
    label=sys.argv[1];base=ROOT/'runs'/label;base.mkdir()
    logs=base/'logs';logs.mkdir();neutral=base/'neutral_cwd';neutral.mkdir()
    tests=sorted(p.stem for p in (ROOT/'tests').glob('test_*.py'))
    only=[x for x in sys.argv[2:] if x!='--no-probes']
    if only:
        if not set(only)<=set(tests):raise ValueError('unknown targeted test file')
        tests=only
    cpus=len(os.sched_getaffinity(0));load=os.getloadavg();io=Path('/proc/pressure/io').read_text();mem=Path('/proc/meminfo').read_text()
    quota=[]
    for q in (Path('/sys/fs/cgroup/cpu.max'),Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us'),Path('/sys/fs/cgroup/cpu/cpu.cfs_period_us')):
        if q.exists():quota.append(dict(path=str(q),value=q.read_text().strip()))
    effective=float(cpus)
    for x in quota:
        if x['path'].endswith('cpu.max') and not x['value'].startswith('max'):
            a,b=x['value'].split();effective=min(effective,int(a)/int(b))
    qvals={Path(x['path']).name:int(x['value']) for x in quota if not x['path'].endswith('cpu.max')}
    if qvals.get('cpu.cfs_quota_us',-1)>0:effective=min(effective,qvals['cpu.cfs_quota_us']/qvals['cpu.cfs_period_us'])
    available=int(re.search(r'MemAvailable:\s+(\d+)',mem).group(1))
    pressure=float(re.search(r'some avg10=([\d.]+)',io).group(1))
    workers=max(1,min(8,len(tests),int(effective)-4,int(effective-load[0])-2))
    if pressure>10 or available<2*1024**2:workers=min(workers,2)
    save(base/'resource_budget.json',dict(affinity=cpus,cgroup=quota,effective_cpu=effective,load=load,memory_available_kib=available,io_pressure=io,workers=workers,user_maximum=8,reserved_cpu=4,reason='min(8, independent targeted files, effective CPUs minus control reserve); reduce for measured pressure; no device polling'))
    try:os.nice(10)
    except OSError:pass
    started=time.monotonic()
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1',DISPLAY='')
    trace_options=['/usr/bin/strace','-f','-yy','-s','4096','-e','trace=%file,%network,%process,write,writev,pwrite64,fsync,fdatasync,ftruncate']
    def run(name,tail,cwd,expected):
        out=logs/(name+'.stdout');err=logs/(name+'.stderr');trace=logs/(name+'.strace')
        cmd=trace_options+['-o',str(trace),'--',sys.executable,'-I','-B']+tail
        begin=time.monotonic()
        with out.open('x') as a,err.open('x') as b:r=subprocess.run(cmd,cwd=cwd,env=env,stdout=a,stderr=b)
        audit=summarize(trace,cwd,ROOT)
        row=dict(name=name,argv=cmd,cwd=str(cwd),returncode=r.returncode,expected_returncode=expected,elapsed_sec=time.monotonic()-begin,trace=str(trace),stdout=str(out),stderr=str(err),audit=audit)
        save(logs/(name+'.receipt.json'),row)
        return row
    def worker(i,test):
        output=base/test
        cwd=[ROOT,ROOT/'src',neutral][i%3]
        return run(test,[str(ROOT/'tools/worker.py'),'--test',test,'--output',str(output)],cwd,0)
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as pool:rows=list(pool.map(lambda x:worker(*x),enumerate(tests)))
    if '--no-probes' not in sys.argv:
        for i,cwd in enumerate((ROOT.parent.parent.parent,ROOT/'src',neutral)):
            rows.append(run('check_only_cwd_'+str(i),[str(ROOT/'pilot.py'),'--check-only'],cwd,3))
        rows.append(run('output_escape',[str(ROOT/'pilot.py'),'--check-only','--output','/tmp/FIXED_VIEW_MUST_NOT_EXIST'],ROOT,78))
        rows.append(run('no_real_switch',[str(ROOT/'pilot.py'),'--record'],ROOT,2))
    results=[json.loads((base/t/'result.json').read_text()) for t in tests if (base/t/'result.json').exists()]
    ids=[x for r in results for x in r['ids']]
    clean=lambda a:not any(a[k] for k in ('actual_network_syscalls','outside_persistent_writes','unresolved_relevant_lines','pending_unfinished_lines'))
    result=dict(round=label,tests=sum(r['tests'] for r in results),test_files=len(tests),probes=len(rows)-len(tests),ids=ids,unique_ids=len(set(ids))==len(ids),success=len(results)==len(tests) and all(r['success'] and not r['skipped'] for r in results) and all(x['returncode']==x['expected_returncode'] and clean(x['audit']) for x in rows),elapsed_sec=time.monotonic()-started,workers=workers,commands=rows,scope='new targeted tests/probes, not a rerun of sealed 200; all fixture data synthetic',real_devices_verified=False)
    save(base/'result.json',result)
    print(json.dumps({k:v for k,v in result.items() if k not in ('commands','ids')},ensure_ascii=False))
    return 0 if result['success'] else 1
if __name__=='__main__':sys.exit(main())
