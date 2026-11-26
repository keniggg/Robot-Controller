"""Real fail-closed challenges against the 06F launcher. Does not start a physics executor."""
from pathlib import Path
import sys,ctypes,fcntl,os,signal,subprocess,time,collections
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/'native_launcher_06f'),str(ROOT/'watchdog')]
from common import *
from monitor import monitor,verify_request
def main():
    grants=read(N/'grants.json');by_case={v['case']:k for k,v in grants.items()};assert len(by_case)==20
    cases=[]
    def case(i,name,ok,out,source):
        if not ok:raise AssertionError((i,name,out))
        cases.append(dict(id=i,test=name,observed=out,expected_behavior='closed or explicitly qualified software-only readback',passed=True,source=source))
    def outcome(c):
        t=by_case[c];p=W/'sessions'/t/'outcome.json'
        if p.exists():return read(p),str(p.relative_to(ROOT))
        r=monitor(t);return r,str(p.relative_to(ROOT))
    expected={'wrong_model':'IDENTITY_MISMATCH:model_hash','missing_identity':'INCOMPLETE_IDENTITIES','wrong_path':'IDENTITY_MISMATCH:bench_path_hash',
       'wrong_terminal':'IDENTITY_MISMATCH:terminal_set_hash','wrong_controller':'IDENTITY_MISMATCH:controller_hash','wrong_abi':'ABI_MISMATCH',
       'integration_request':'OPERATION_DISABLED_ZERO_BUDGET','dispatch_request':'OPERATION_DISABLED_ZERO_BUDGET','resume_request':'OPERATION_DISABLED_ZERO_BUDGET',
       'stale_feedback':'STALE_FEEDBACK','timeout':'watchdog_deadline','parent_disconnect':'PARENT_DISCONNECTED','log_failure':'FileExistsError',
       'wrong_trial':'WRONG_TRIAL','missing_fcl':'FCL_INCOMPLETE'}
    nums={'wrong_model':31,'missing_identity':32,'wrong_path':33,'wrong_terminal':15,'wrong_controller':34,'wrong_abi':27,'integration_request':29,'dispatch_request':35,
       'resume_request':30,'stale_feedback':21,'timeout':22,'parent_disconnect':23,'log_failure':24,'wrong_trial':26,'missing_fcl':28}
    for name,needle in expected.items():
        r,link=outcome(name);msg=' '.join(s or '' for s in (r['reason'],r['worker_stderr']))
        case(nums[name],name,r['result']=='BLOCKED' and needle in msg and not r['same_trial_restart'] and r['steps']==0,msg,link)
    normal,link=outcome('normal');owner=normal['events'][-1]['owner']
    case(36,'same_process_second_owner',normal['result']=='ZERO_MOTION_PREFLIGHT_PASS' and owner['duplicate_owner_refusal']=='duplicate or closed trial ID',owner['duplicate_owner_refusal'],link)
    for name,num,field,expect in [('duplicate_stop',19,'duplicate_stop','duplicate_stop'),('old_queue',20,'old_ticket_again','stale_reference')]:
        r,link=outcome(name);o=r['events'][-1]['owner'];case(num,name,r['result']=='ZERO_MOTION_PREFLIGHT_PASS' and o[field]==expect and o['reference_after']==o['reference_before'],o[field],link)
    # Real kernel flock contention, independent file descriptions, one in a child holder. Nobody writes a control reference.
    t=by_case['concurrent_probe'];p=W/'sessions'/t/'outcome.json'
    if not p.exists():
        script="import fcntl,sys; f=open(sys.argv[1],'a'); fcntl.flock(f,fcntl.LOCK_EX); print('locked',flush=True); sys.stdin.read(1)"
        with subprocess.Popen([sys.executable,'-B','-c',script,str(W/'sessions/active_owner.lock')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,env=env()) as holder:
            assert holder.stdout.readline()==b'locked\n'
            try:r=monitor(t)
            finally:holder.stdin.write(b'x');holder.stdin.flush();holder.wait(timeout=2)
    r=read(p);case(37,'exclusive_interprocess_owner',r['result']=='BLOCKED' and 'ANOTHER_OWNER_ACTIVE' in r['reason'],r['reason'],str(p.relative_to(ROOT)))
    for name in ('normal','log_failure','timeout'):
        try:monitor(by_case[name])
        except ValueError as e:observed=str(e)
        else:observed='grant_reused'
        case(25,name+'_same_trial_replay',observed=='TRIAL_ALREADY_SPENT',observed,'watchdog/sessions/'+by_case[name]+'.spent')
    try:monitor('0'*32)
    except ValueError as e:observed=str(e)
    else:observed='unissued accepted'
    case(26,'unknown_trial_id',observed=='UNAUTHORIZED_TRIAL',observed,'native_launcher_06f/grants.json')
    # A separate test process and its private child are the only subjects of this test. Linux subreaper allows direct exit verification.
    t=by_case['kill_monitor'];kill_file=W/'monitor_death.json'
    if not kill_file.exists():
        assert ctypes.CDLL(None).prctl(36,1,0,0,0)==0
        proc=subprocess.Popen([sys.executable,'-B',str(W/'monitor.py'),t],stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,stderr=subprocess.PIPE,env=env())
        child=None;stop=time.monotonic()+8
        while time.monotonic()<stop and proc.poll() is None:
            try:v=Path('/proc/%d/task/%d/children'%(proc.pid,proc.pid)).read_text().strip()
            except FileNotFoundError:break
            if v:child=int(v.split()[0]);break
            time.sleep(.001)
        assert child is not None
        proc.communicate(timeout=8);c,status=os.waitpid(child,0)
        spent=W/'sessions'/(t+'.spent')
        obs=dict(trial=t,parent_pid=proc.pid,child_pid=c,parent_exit=proc.returncode,child_signal=os.WTERMSIG(status) if os.WIFSIGNALED(status) else None,
            orphan_reaped=c==child,spent=spent.is_file(),result_written=(W/'sessions'/t/'outcome.json').exists())
        assert obs['parent_exit']==-9 and obs['child_signal']==9 and obs['orphan_reaped'] and obs['spent']
        store(kill_file,obs)
    obs=read(kill_file);case(23,'actual_parent_death',obs['child_signal']==9 and obs['orphan_reaped'],json.dumps(obs),str(kill_file.relative_to(ROOT)))
    try:monitor(t)
    except ValueError as e:observed=str(e)
    else:observed='restarted'
    case(25,'monitor_death_restart_refusal',observed=='TRIAL_ALREADY_SPENT',observed,'watchdog/sessions/'+t+'.spent')
    for r in cases:r['source_sha256']=sha(ROOT/r['source'])
    dump_csv(S/'faults.csv',cases)
    store(S/'faults.json',dict(status='PASS',individual_assertions=len(cases),required_ids=sorted({r['id'] for r in cases if r['id']<31}),
        extra_ids=sorted({r['id'] for r in cases if r['id']>=31}),fault_table_sha256=sha(S/'faults.csv'),software_assertions_only=True,
        normal_id=by_case['normal'],one_time_grants=len(grants),actual_steps=0,dispatch=0,hardware=0))
    print(len(cases),'zero-motion cases; all passed')
if __name__=='__main__':main()
