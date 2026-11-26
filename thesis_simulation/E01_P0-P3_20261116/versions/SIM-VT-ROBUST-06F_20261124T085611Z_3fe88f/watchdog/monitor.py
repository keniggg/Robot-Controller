"""Version-bound supervisor. Each zero-motion request can be consumed once across processes."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'native_launcher_06f'))
from common import *
import fcntl,re,select,signal,socket,subprocess,time
from bench_clock import read_clock,feedback_is_current
@lru_cache(None)
def helpers():
    p=src(E,'wallclock_watchdog/fail_closed.py');src(E,'wallclock_watchdog/policy.json');src(E,'audit/io06e.py')
    sys.path.insert(0,str(p.parent));import fail_closed
    if Path(fail_closed.__file__).resolve()!=p.resolve():raise RuntimeError('wrong watchdog source')
    return fail_closed
def verify_request(trial):
    from pins import TEST_GRANTS_SHA
    if not re.fullmatch('[0-9a-f]{32}',trial):raise ValueError('UNAUTHORIZED_TRIAL')
    registry=N/'grants.json'
    if sha(registry)!=TEST_GRANTS_SHA:raise ValueError('UNAUTHORIZED_GRANTS')
    grant=read(registry).get(trial)
    if not isinstance(grant,dict) or grant['trial']!=trial or grant['scope']!='06F_zero_step_software_test':raise ValueError('UNAUTHORIZED_TRIAL')
    return grant
def read_claim(r,p):
    claim=read(W/'sessions'/(r['trial']+'.spent'))
    if claim!={'pid':p,'trial':r['trial'],'grant':join_hash(r),'deny_motion':True}:raise ValueError('NO_ACTIVE_PARENT_CLAIM')
def monitor(trial):
    h=helpers();r=verify_request(trial);from identity import check
    # An existing persisted claim is final. Never mint a new request or adopt an alternate path.
    registry=W/'sessions';spent=registry/(trial+'.spent')
    try:h.persist(spent,dict(pid=os.getpid(),trial=trial,grant=join_hash(r),deny_motion=True))
    except FileExistsError as e:raise ValueError('TRIAL_ALREADY_SPENT') from e
    case=r['case'];folder=registry/trial;folder.mkdir()
    proc=None;a=None;b=None;events=[];result=None;reason=None;active_fd=None;stderr=''
    try:
        from backend import check_intent
        check_intent(r['intent']);check(r)
        # The lock is shared by all software tickets in this exact research root.
        active_fd=(registry/'active_owner.lock').open('a')
        try:fcntl.flock(active_fd.fileno(),fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError as e:raise ValueError('ANOTHER_OWNER_ACTIVE') from e
        a,b=socket.socketpair(type=socket.SOCK_SEQPACKET)
        proc=subprocess.Popen([sys.executable,'-B',str(N/'launcher.py'),'--isolated-zero',str(b.fileno()),str(os.getpid()),trial],
            pass_fds=(b.fileno(),),stderr=subprocess.PIPE,stdout=subprocess.DEVNULL,start_new_session=True,env=env(),cwd=N)
        b.close();b=None
        deadline=read_clock()+h.cfg['startup_ns'];ready=h.read(a,deadline)
        if ready.get('event')!='ready' or ready['trial']!=trial or ready.get('pairs')!=85 or ready['state_sha256']!=r['identities']['initial_state_hash']:raise ValueError('MISSING_NATIVE_FCL_OR_IDENTITY')
        events.append(ready)
        if case=='kill_monitor':os.kill(os.getpid(),signal.SIGKILL)
        start=read_clock();deadline=start+h.cfg['response_ns'];h.packet(a,dict(event='poll',trial=trial,deadline=deadline))
        fb=h.read(a,deadline)
        if fb.get('event')!='feedback' or fb.get('trial')!=trial:raise ValueError('WRONG_TRIAL')
        feedback_is_current(fb['stamp'],read_clock(),deadline,h.cfg['response_ns'])
        events.append(fb);published=read_clock();deadline=published+h.cfg['response_ns'];msg=dict(event='stop',trial=trial,published=published,deadline=deadline)
        h.packet(a,msg);events.append(msg);ack=h.read(a,deadline)
        if ack.get('event')!='frozen' or ack.get('trial')!=trial:raise ValueError('WRONG_TRIAL')
        if not published<=ack['observed_ns']<=ack['owner']['freeze_ns']<=ack['clock']<=read_clock()<=deadline:raise ValueError('STALE_ACK')
        owner=ack['owner']
        if not owner['latched'] or owner['old_ticket']!='stale_reference' or owner['old_ticket_again']!='stale_reference' or owner['duplicate_stop']!='duplicate_stop' or owner['new_lease_after_stop']:raise ValueError('REFERENCE_FENCE')
        events.append(ack)
        if case=='parent_disconnect':
            a.shutdown(socket.SHUT_RDWR);proc.wait(timeout=1);raise ValueError('PARENT_DISCONNECTED')
        ackfile=folder/'ack.json' if case!='log_failure' else folder
        h.persist(ackfile,ack)
        if read_clock()>deadline:raise ValueError('PERSISTENCE_LATE')
        if proc.wait(timeout=1)!=0:raise ValueError('CHILD_EXIT')
        result='ZERO_MOTION_PREFLIGHT_PASS'
    except (OSError,ValueError,KeyError,RuntimeError,h.Fail,subprocess.TimeoutExpired) as exc:
        reason=type(exc).__name__+':'+str(exc);result='BLOCKED'
    finally:
        if a is not None:a.close()
        if b is not None:b.close()
        if proc is not None:
            if proc.poll() is None:
                try:proc.wait(timeout=.04)
                except subprocess.TimeoutExpired:
                    proc.terminate()
                    try:proc.wait(timeout=h.cfg['term_grace_ns']*1e-9)
                    except subprocess.TimeoutExpired:proc.kill();proc.wait(timeout=h.cfg['exit_ns']*1e-9)
            stderr=proc.stderr.read(4096).decode(errors='replace').strip();proc.stderr.close()
        if active_fd is not None:active_fd.close()
    rec=dict(result=result,case=case,trial=trial,reason=reason,worker_stderr=stderr,worker_return=proc.returncode if proc is not None else None,
       events=events,spent=spent.exists(),same_trial_restart=False,steps=0,dispatch=0,permitted_native_steps=0,actuator_dispatch=0,hardware=0,
       current_native_worker=sha(N/'readonly.so'),source_domain='06F private MjData; original frozen geometry and real static FCL',armed=False)
    store(folder/'outcome.json',rec)
    return rec
if __name__=='__main__':
    if len(sys.argv)!=2:raise SystemExit('supply a pre-registered software-test ID')
    try:out=monitor(sys.argv[1]);print(out['result'],out['reason']);raise SystemExit(0 if out['result']=='ZERO_MOTION_PREFLIGHT_PASS' else 2)
    except (OSError,ValueError) as e:print(str(e),file=sys.stderr);raise SystemExit(2)
