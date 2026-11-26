#!/usr/bin/python3
"""Build an already installed, reviewed offline driver; never start ROS nodes."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
M = Path('/media/zhuyupei/SanStand')
E = M/'实验记录/Robot-Controller'
DRIVER = W/'src/real-arm/alicia_d_driver'
OLD_RECEIPT = E/'ros_log/pending_actuation_drift_20261007T104410.504268Z/driver_build.json'
TESTS = ('actuation_confirmation_test', 'gui_direct_profile_test',
         'gripper_stroke_snapshot_test', 'sdk_diagnostic_evidence_test')

def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def ref(p):
    return dict(path=str(Path(p).resolve()), sha256=sha(p))

def save(p, v):
    raw = (json.dumps(v, ensure_ascii=False, indent=2, allow_nan=False)+'\n').encode()
    with p.open('xb') as f:
        f.write(raw); f.flush(); os.fsync(f.fileno())
    assert p.read_bytes() == raw

def sources():
    paths = [p for p in DRIVER.rglob('*') if p.is_file() and
             (p.suffix in ('.cpp', '.hpp', '.h') or p.name in ('CMakeLists.txt', 'package.xml'))]
    return {str(p.relative_to(W)): sha(p) for p in sorted(paths)}

def offline_process_check():
    found = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try:
            argv = [a.decode(errors='replace') for a in (p/'cmdline').read_bytes().split(b'\0') if a]
        except (OSError, ProcessLookupError): continue
        names = {Path(a).name for a in argv}
        if names.intersection(('rosmaster', 'roslaunch', 'alicia_d_driver_node', 'move_group',
                               'mode_aware_gui.py', 'run_recorded_manual_grasp.py')):
            found.append(dict(pid=int(p.name), argv=argv))
    assert not found, 'Live runtime found: '+repr(found)

def budget():
    def ticks():
        return list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
    a = ticks(); start = time.monotonic(); time.sleep(2.); b = ticks()
    delta = [y-x for x,y in zip(a,b)]; total = sum(delta)
    mem = {l.split(':')[0]:int(l.split()[1])*1024 for l in Path('/proc/meminfo').read_text().splitlines()}
    quota = {str(p):p.read_text().strip() for p in
             (Path('/sys/fs/cgroup/cpu.max'), Path('/sys/fs/cgroup/cpu/cpu.cfs_quota_us'),
              Path('/sys/fs/cgroup/cpu/cpu.cfs_period_us')) if p.exists()}
    return dict(recorded_ns=time.time_ns(), sample_sec=time.monotonic()-start,
                affinity=sorted(os.sched_getaffinity(0)), cpu_quota=quota,
                available_memory_bytes=mem['MemAvailable'], loadavg=os.getloadavg(),
                host_busy_core_equivalents=(total-delta[3]-delta[4])/total*os.cpu_count(),
                iowait_fraction=delta[4]/total, online_runtime_processes=[])

def unit(name, root):
    d = root/name; d.mkdir(); (d/'empty').mkdir()
    binary = W/'devel/lib/alicia_d_driver'/name
    sandbox = ['/usr/bin/bwrap', '--die-with-parent', '--new-session', '--unshare-all',
               '--ro-bind','/','/', '--dev','/dev', '--proc','/proc', '--bind',str(d),str(d),
               '--tmpfs','/tmp', '--tmpfs','/var/tmp', '--ro-bind',str(d/'empty'),'/run',
               '--ro-bind',str(d/'empty'),'/sys', '--chdir',str(W)]
    env = dict(os.environ, ROS_MASTER_URI='http://127.0.0.1:1', ROS_LOG_DIR=str(d/'ros'),
               ROS_HOME=str(d/'ros_home'), PYTHONNOUSERSITE='1', PYTHONDONTWRITEBYTECODE='1')
    for k in ('DISPLAY','WAYLAND_DISPLAY','DBUS_SESSION_BUS_ADDRESS'): env.pop(k,None)
    for k in list(env):
        if k.startswith('GTEST_'): env.pop(k)
    declaration_command=sandbox+[str(binary),'--gtest_filter=*','--gtest_list_tests']
    declared_run=subprocess.run(declaration_command,env=env,capture_output=True,text=True,timeout=30.)
    (d/'declaration.stdout').write_text(declared_run.stdout)
    (d/'declaration.stderr').write_text(declared_run.stderr)
    assert declared_run.returncode==0, 'GTest declaration failed: '+name
    declared=[]; suite=None
    for raw in declared_run.stdout.splitlines():
        line=raw.split('#',1)[0].rstrip()
        if not line: continue
        if not line[0].isspace() and line.endswith('.'):
            suite=line[:-1]
        elif line[0].isspace() and suite is not None:
            declared.append((suite,line.strip()))
    assert declared and len(declared)==len(set(declared)), 'Empty/duplicate GTest declaration'
    save(d/'declaration.json',dict(command=declaration_command,cases=declared,
         stdout=ref(d/'declaration.stdout'),binary=ref(binary),all_gtest_environment_removed=True))
    command=sandbox+['/usr/bin/time','-v','-o',str(d/'resources.txt'),str(binary),
                    '--gtest_filter=*','--gtest_repeat=1','--gtest_output=xml:'+str(d/'result.xml')]
    start = time.time_ns()
    with (d/'stdout.log').open('x') as log:
        proc = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT, timeout=180.)
    xml = ET.parse(d/'result.xml').getroot() if (d/'result.xml').exists() else None
    cases = [] if xml is None else [dict(classname=c.get('classname'),name=c.get('name'),
               status=c.get('status'),failure=c.find('failure') is not None,
               skipped=c.find('skipped') is not None) for c in xml.iter('testcase')]
    good = (proc.returncode == 0 and bool(cases) and len(cases)==len({(c['classname'],c['name']) for c in cases})
            and all(c['status']=='run' and not c['failure'] and not c['skipped'] for c in cases)
            and int(xml.get('failures','0'))==0 and int(xml.get('errors','0'))==0
            and int(xml.get('disabled','0'))==0 and int(xml.get('tests','-1'))==len(cases)
            and set(declared)=={(c['classname'],c['name']) for c in cases})
    result = dict(name=name,passed=good,command=command,returncode=proc.returncode,
                  started_ns=start,finished_ns=time.time_ns(),binary=ref(binary),cases=cases,
                  xml=ref(d/'result.xml') if xml is not None else None,
                  declaration=ref(d/'declaration.json'),exact_declared_cases_match=good,
                  sandbox='private network/dev/run/sys; read-only source; external output only')
    save(d/'receipt.json',result)
    return result

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--installation',type=Path,required=True)
    parser.add_argument('--installation-sha256',required=True)
    parser.add_argument('--jobs',type=int,default=8)
    args=parser.parse_args()
    assert M.is_mount() and not os.statvfs(M).f_flag & os.ST_RDONLY
    d=args.output.resolve(); assert E/'ros_log' in d.parents
    assert 1 <= args.jobs <= 8 and shutil.which('bwrap') == '/usr/bin/bwrap'
    assert sha(args.installation)==args.installation_sha256
    installed=json.loads(args.installation.read_bytes())
    assert installed['installed'] is True and installed['runtime_loaded'] is False
    for row in installed['files']:
        assert sha(W/row['path'])==row['after_sha256'], row['path']
    offline_process_check(); d.mkdir(exist_ok=False)
    assessment=budget(); save(d/'prelaunch_resources.json',assessment)
    assert assessment['available_memory_bytes']>4*1024**3
    before=sources(); old=ref(OLD_RECEIPT)
    binary=W/'devel/lib/alicia_d_driver/alicia_d_driver_node'
    backup=d/'before_driver_binary'; shutil.copy2(binary,backup)
    assert sha(backup)==sha(binary)
    jobs=min(args.jobs,len(assessment['affinity']))
    command=['cmake','--build','build','--target','alicia_d_driver_node',*TESTS,'--','-j'+str(jobs)]
    save(d/'build_intent.json',dict(command=command,cwd=str(W),source_sha256=before,
         previous_build=old,before_binary=ref(backup),installation=ref(args.installation),
         helper=ref(Path(__file__)),hardware_access=False,maximum_build_jobs=jobs))
    start=time.time_ns()
    with (d/'build.log').open('x') as log:
        proc=subprocess.run(['/usr/bin/time','-v','-o',str(d/'build_resources.txt'),*command],
                            cwd=W,stdout=log,stderr=subprocess.STDOUT)
    after=sources()
    result=dict(command=command,cwd=str(W),returncode=proc.returncode,started_ns=start,
                finished_ns=time.time_ns(),before_binary_sha256=sha(backup),binary_sha256=sha(binary),
                source_sha256=before,source_unchanged=(before==after),previous_build=old,
                installation=ref(args.installation),helper=ref(Path(__file__)),
                resources=ref(d/'build_resources.txt'),log=ref(d/'build.log'),runtime_loaded=False)
    save(d/'driver_build.json',result)
    assert ref(OLD_RECEIPT)==old, 'Historical build receipt changed'
    assert proc.returncode==0 and before==after, 'Build failed or source changed'
    offline_process_check()
    with ThreadPoolExecutor(max_workers=min(8,len(TESTS))) as pool:
        results=list(pool.map(lambda name:unit(name,d),TESTS))
    good=all(r['passed'] for r in results) and sources()==before
    save(d/'formal_cpp_tests.json',dict(passed=good,tests=sum(len(r['cases']) for r in results),
         targets=[ref(d/r['name']/'receipt.json') for r in results],driver_build=ref(d/'driver_build.json'),
         source_unchanged=sources()==before,no_hardware_or_ros_started=True))
    print(json.dumps(dict(passed=good,tests=sum(len(r['cases']) for r in results),
                          driver_build=ref(d/'driver_build.json')),ensure_ascii=False),flush=True)
    return 0 if good else 1

if __name__=='__main__': raise SystemExit(main())
