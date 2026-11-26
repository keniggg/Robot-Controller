"""Wall-clock supervisor for a dedicated child session, independent of the simulation clock.
Only used with a non-physics fixture in 06A preflight. Never retries a timed out child.
"""
import math, os, signal, subprocess, sys, time
from pathlib import Path

def supervise_once(argv, timeout_s, termination_grace_s, cwd, *, environment=None):
    if not all(math.isfinite(v) and v>0 for v in (timeout_s,termination_grace_s)):
        raise ValueError('positive finite wall budgets required')
    start=time.monotonic_ns()
    child=subprocess.Popen(argv,cwd=cwd,env=environment,start_new_session=True,close_fds=True,
        stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
    if os.getpgid(child.pid)!=child.pid:
        raise RuntimeError('dedicated process group is required')
    deadline=start+round(timeout_s*1e9)
    try:
        rc=child.wait(timeout=max(0.,(deadline-time.monotonic_ns())/1e9))
        return dict(status='COMPLETED' if rc==0 else 'FAULT',exit_code=rc,spawned=1,retries=0,
            wall_start_ns=start,wall_end_ns=time.monotonic_ns(),clock='monotonic_ns')
    except subprocess.TimeoutExpired:
        sent=[]
        def stop_group(sig):
            try:os.killpg(child.pid,sig);sent.append(sig.name)
            except ProcessLookupError:pass
        stop_group(signal.SIGTERM)
        try:child.wait(timeout=termination_grace_s)
        except subprocess.TimeoutExpired:pass
        # A descendant can outlive an already exited leader.
        stop_group(signal.SIGKILL)
        child.wait(timeout=termination_grace_s+1.)
        return dict(status='FAULT',reason='wall_deadline',exit_code=child.returncode,signals=sent,
             wall_start_ns=start,wall_deadline_ns=deadline,wall_end_ns=time.monotonic_ns(),clock='monotonic_ns',
             spawned=1,retries=0,physical_settled_proved=False)

if __name__=='__main__':
    import json,tempfile
    here=Path(__file__).resolve().parent
    tests=[]
    for name,body,max_s in [('success','pass',1.),('exception','raise SystemExit(7)',1.),
            ('hung_child','import signal,time; signal.signal(signal.SIGTERM,signal.SIG_IGN); time.sleep(5)',0.35)]:
        out=supervise_once([sys.executable,'-I','-S','-B','-c',body],max_s,0.1,here)
        assert out['retries']==0 and out['status']==('COMPLETED' if name=='success' else 'FAULT')
        if name=='hung_child': assert 'SIGKILL' in out['signals'] and out['exit_code']<0
        tests.append(dict(name=name,**out))
    with (here/'watchdog_software_receipt.json').open('x') as f:
        json.dump(dict(evidence='software process only, no trial, fixture wall budgets not physical bounds',tests=tests),f,indent=2)
