"""Independent exit-code and parent-death checks. All spawned processes are fixed test fixtures."""
import ctypes, json, os, signal, subprocess, sys, time
from pathlib import Path
from monitor import ROOT, HERE, CONFIG, now
from io06d import put,sha
libc=ctypes.CDLL(None,use_errno=True)

def wait_reap(pid, deadline):
    while now()<deadline:
        done,status=os.waitpid(pid,os.WNOHANG)
        if done:
            return ('SIGNAL',os.WTERMSIG(status)) if os.WIFSIGNALED(status) else ('EXIT',os.WEXITSTATUS(status))
        time.sleep(.001)
    return ('UNCONFIRMED',None)

def fixture_orphan_parent():
    expected=os.getpid()
    child=os.fork()
    if child==0:
        if libc.prctl(1,signal.SIGKILL,0,0,0)!=0 or os.getppid()!=expected:os._exit(9)
        print(os.getpid(),flush=True)
        while True:signal.pause()
    while True:signal.pause()

def run():
    cases=[]
    for target in [0,37]:
        with subprocess.Popen([sys.executable,'-I','-S','-c','import os;os._exit('+str(target)+')'],
             stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,start_new_session=True) as child:
            data,_=child.communicate(timeout=3)
            assert data==b'' and child.returncode==target
            cases.append(dict(case='no_ack_exit_'+str(target),actual_exit_code=child.returncode,receipt_bytes=len(data),verdict='FAULT'))
    # Reap grandchildren in this isolated, single-purpose Python process, including the orphan.
    assert libc.prctl(36,1,0,0,0)==0
    p=subprocess.Popen([sys.executable,'-B',str(Path(__file__).resolve()),'parent_fixture'],
        stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,start_new_session=True)
    grand=None
    try:
        import select
        assert select.select([p.stdout],[],[],3)[0]
        grand=int(p.stdout.readline());assert grand!=p.pid and os.getpgid(grand)==p.pid
        before=now();p.kill();p.wait(timeout=CONFIG['kill_reap_s'])
        mode,signum=wait_reap(grand,now()+round(CONFIG['kill_reap_s']*1e9))
        assert p.returncode==-signal.SIGKILL and (mode,signum)==('SIGNAL',signal.SIGKILL)
        cases.append(dict(case='supervising_parent_exit',parent_return=p.returncode,child_signal=signum,child_reaped=True,
                     wall_measured_ns=now()-before,verdict='FAULT',worst_wall_ns=None))
    finally:
        if p.poll() is None:p.kill();p.wait(timeout=1)
        if grand is not None:
            try:
                if os.waitpid(grand,os.WNOHANG)[0]==0:
                    os.kill(grand,signal.SIGKILL);os.waitpid(grand,0)
            except ChildProcessError:pass
        p.stdout.close()
    return cases

if __name__=='__main__':
    if 'parent_fixture' in sys.argv:fixture_orphan_parent()
    else:
        data=run()
        if '--archive' in sys.argv:put('wallclock_monitor/exit_paths.json',dict(cases=data,physical_steps=0,
                scope='three independent inert process checks, including actual early 0 and nonzero exits; no deadline guarantee',source=sha(Path(__file__))))
        print(data)
