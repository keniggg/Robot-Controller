#!/usr/bin/python3
from pathlib import Path
import json,os,time,shutil,sys,subprocess
D=Path(sys.argv[1])
def cpu(): return [int(x) for x in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
a=cpu();start=time.monotonic();time.sleep(2.);b=cpu();dt=time.monotonic()-start;x=[v-u for u,v in zip(a,b)]
mem={k:int(v.split()[0])*1024 for k,v in (line.split(':',1) for line in Path('/proc/meminfo').read_text().splitlines())}
active=[]
for p in Path('/proc').iterdir():
    if not p.name.isdigit() or int(p.name)==os.getpid():continue
    try:
        args=[v.decode(errors='replace') for v in (p/'cmdline').read_bytes().split(b'\0') if v]
        names=[Path(v).name for v in args]
        if any(v in names for v in ['roslaunch','alicia_d_driver','move_group','alicia_supervisor_gui.py','verify_integrated_failure_repair.py']) or ('pytest' in args):
            active.append(dict(pid=int(p.name),command=args))
    except OSError:pass
quota={str(p):p.read_text().strip() for p in [Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us'),Path('/sys/fs/cgroup/cpu/cpu.cfs_period_us'),Path('/sys/fs/cgroup/cpu.max')] if p.exists()}
r=dict(recorded_ns=time.time_ns(),sample_sec=dt,affinity=sorted(os.sched_getaffinity(0)),cpu_quota=quota,available_memory_bytes=mem['MemAvailable'],loadavg=os.getloadavg(),host_busy_core_equivalents=(sum(x)-x[3]-x[4])/sum(x)*os.cpu_count(),iowait_fraction=x[4]/sum(x),online_runtime_processes=active,requested_jobs=8,external_free_gib=shutil.disk_usage('/media/zhuyupei/SanStand').free/2**30,reason='12 logical CPUs without cgroup quota; bound old stack stopped; no other test process; 8 worker maximum leaves four logical CPUs available')
assert Path('/media/zhuyupei/SanStand').is_mount()
assert len(r['affinity'])>=12 and r['available_memory_bytes']>8*2**30 and not active and r['iowait_fraction']<.1
assert r['external_free_gib']>6.,'preserve external headroom for full regression evidence'
assert all(v=='-1' for k,v in quota.items() if k.endswith('quota_us'))
with (D/'prelaunch_resources.json').open('x') as f:json.dump(r,f,ensure_ascii=False,indent=2);f.write('\n')
print(json.dumps(r,ensure_ascii=False))

