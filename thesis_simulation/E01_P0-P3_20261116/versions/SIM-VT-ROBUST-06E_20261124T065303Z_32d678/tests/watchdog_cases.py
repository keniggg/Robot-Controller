"""Offline fresh-process fault suite plus source-bound historical latency remeasurement."""
from pathlib import Path
import os,sys,uuid,math,time,signal,ctypes,subprocess,select
R=Path(__file__).resolve().parents[1];sys.path.insert(0,str(R/'wallclock_watchdog'))
import fail_closed as wd
sys.path.insert(0,str(R/'audit'))
from io06e import *

def actual_monitor_death(reg,trial_path):
    # A dedicated subreaper owns only this test's monitor grandchild.
    assert ctypes.CDLL(None).prctl(36,1,0,0,0)==0
    p=subprocess.Popen([sys.executable,'-B',__file__,'--die',str(reg),str(trial_path)],stdout=subprocess.PIPE,start_new_session=True)
    pid=None
    try:
        assert select.select([p.stdout],[],[],4)[0]
        pid=int(p.stdout.readline()); assert pid!=p.pid
        p.kill();p.wait(timeout=1)
        end=time.monotonic()+2;status=None
        while time.monotonic()<end:
            got,s=os.waitpid(pid,os.WNOHANG)
            if got==pid:status=s;break
            time.sleep(.005)
        assert status is not None and os.WIFSIGNALED(status) and os.WTERMSIG(status)==9
        assert (reg/(get(trial_path)['trial']+'.spent')).exists()
        return dict(case='abrupt_supervisor_death',parent_return=p.returncode,child_signal=9,child_reaped=True,spent_marker=True,reset_allowed=False,worst_time=None)
    finally:
        p.stdout.close()
        if p.poll() is None:p.kill();p.wait()
        if pid is not None:
            try:
                if os.waitpid(pid,os.WNOHANG)[0]==0:os.kill(pid,9);os.waitpid(pid,0)
            except (ChildProcessError,ProcessLookupError):pass

def death_fixture(reg,ap):
    original=wd.read
    def intercept(sock,deadline):
        value=original(sock,deadline)
        if value.get('event')=='ready':
            print(value['pid'],flush=True)
            signal.pause()
        return value
    wd.read=intercept
    wd.run('normal',ap,reg)
def main():
    cfg=wd.cfg
    base=R/'wallclock_watchdog/sessions';base.mkdir()
    result=[]
    def mint(i):
        trial=uuid.uuid4().hex;auth=base/(i+'.test-auth.json')
        wd.persist(auth,dict(trial=trial,scope='offline_fixture',path_hash=sha(src('C','equilibrium_search/bench_path.npz'))))
        return auth
    nonfault={'normal','old_queue','resubmit','duplicate_stop'}
    for k in cfg['supported']:
        auth=mint(k);r=wd.run(k,auth,base)
        assert (r['reason'] is None)==(k in nonfault),(k,r)
        assert r['latched'] and r['retries']==0 and not r['qualified'] and not r['restart_allowed']
        if k in nonfault:
            ack=r['events'][-1];assert ack['duplicate_idempotent'] and ack['queued_revoked'] and ack['resubmit_refused']
        if k=='child_exit':assert r['returncode']==37
        if k=='parent_disconnect':assert r['returncode']==42
        if k=='disk_fault':assert 'Error' in r['reason']
        try:wd.run('normal',auth,base)
        except FileExistsError:pass
        else:raise AssertionError('trial replayed')
        result.append(dict(case=k,expected='frozen' if k in nonfault else 'fault',observed=r['reason'] or 'frozen',returncode=r['returncode'],relaunch_refused=True,passed=True))
    result.append(actual_monitor_death(base,mint('abrupt_supervisor_death')))
    hist=src('D','wallclock_monitor/timestamps.csv');hrows=rows(hist);out=[]
    for r in hrows:
        t={k:int(v) for k,v in r.items()};seq=t['seq'];ordered=[t[k] for k in ['published_ns','received_ns','requested_ns','accepted_ns','frozen_ns','persisted_ns','consumed_ns']]
        assert sorted(ordered)==ordered and t['sim_step']==0
        out.append(dict(seq=seq,simulation_time=0.0,monotonic_wall_time=t['published_ns'],watchdog_deadline=t['published_ns']+cfg['response_ns'],freeze_us=(t['frozen_ns']-t['published_ns'])/1000,fsync_after_freeze_us=(t['persisted_ns']-t['frozen_ns'])/1000,durable_ack_us=(t['consumed_ns']-t['published_ns'])/1000))
    assert len(out)==32 and len({r['seq'] for r in out})==32
    tab('wallclock_watchdog/historical_latency.csv',out)
    stats={}
    for key in ['freeze_us','fsync_after_freeze_us','durable_ack_us']:
        data=sorted(r[key] for r in out);stats[key]={str(p):data[math.ceil(p*len(data))-1] for p in [.5,.95,1.]}
    put('wallclock_watchdog/latency_summary.json',dict(source=sha(hist),count=32,method='nearest rank',statistics=stats,worst_wall_bound_ns=None))
    put('wallclock_watchdog/receipt.json',dict(status='PASS_FAIL_CLOSED_SOFTWARE',cases=result,protocol_sha256=sha(R/'wallclock_watchdog/policy.json'),watchdog_sha256=sha(R/'wallclock_watchdog/fail_closed.py'),historical_sha256=sha(hist),attempts=len(result),normal_os_worst_ns=None,eligibility='bounded experiment software; independent mathematical and native integration authorizations still required',enqueued_before_stop='software owner ticket fenced; at most one already-committed native boundary remains a separate archived timing case',reference_dispatches=0,integrations=0))
if __name__=='__main__':
    if '--die' in sys.argv:death_fixture(Path(sys.argv[-2]),Path(sys.argv[-1]))
    else:main()
