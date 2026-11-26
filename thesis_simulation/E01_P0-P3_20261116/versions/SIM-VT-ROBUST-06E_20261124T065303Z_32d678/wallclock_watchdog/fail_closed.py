"""Independent software STOP monitor with one-shot persistent fencing. No physics I/O."""
from pathlib import Path
import ctypes, json, os, select, signal, socket, subprocess, sys, time, hashlib
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'audit'))
from io06e import N,src,get,sha,V
cfg=get(R/'wallclock_watchdog/policy.json')
now=time.monotonic_ns
class Fail(Exception):pass

def persist(path,obj):
    with path.open('x',encoding='utf8') as f:
        json.dump(obj,f,sort_keys=True);f.flush();os.fsync(f.fileno())
    fd=os.open(str(path.parent),os.O_RDONLY|os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)

def packet(s,data):
    raw=json.dumps(data,separators=(',',':')).encode()
    if len(raw)>8192 or s.send(raw)!=len(raw):raise Fail('packet_write')

def read(s,deadline):
    left=deadline-now()
    if left<=0 or not select.select([s],[],[],left*1e-9)[0]:raise Fail('watchdog_deadline')
    raw=s.recv(8193)
    if now()>deadline:raise Fail('watchdog_deadline')
    if not raw or len(raw)>8192:raise Fail('disconnect_or_packet_length')
    return json.loads(raw)

def event(kind,deadline,**data):return dict(event=kind,simulation_time=0.0,source_step=0,monotonic_wall_time=now(),watchdog_deadline=deadline,**data)

def worker(fd,ppid,case,trial):
    if ctypes.CDLL(None).prctl(1,signal.SIGKILL,0,0,0)!=0 or os.getppid()!=ppid:return 97
    sys.path.insert(0,str(src('PREP','source/stop_owner.py').parent))
    src('PREP','source/stop_owner_adapter.py')
    from stop_owner import EightAxisOwner,Clock
    from stop_owner_adapter import ReferenceSchedule
    p=src('C','equilibrium_search/bench_path.npz')
    binding=get(src('C','geometry_binding/binding.json'))
    ident={k:binding[k] for k in ('model_hash','scene_hash','path_hash','source_state_hash')}
    ident['trial_id']=trial
    clock=lambda:Clock(0,0,now())
    owner=EightAxisOwner(ident,ReferenceSchedule.from_frozen_path(p,ident['path_hash']),clock(),policy=None,authorization=dict(scope='software_dry_run',trial_id=trial,path_hash=ident['path_hash']))
    # Exactly one prepared ticket. No advance is allowed before receiving the STOP challenge.
    queued=owner.lease()
    with socket.socket(fileno=fd) as s:
        packet(s,event('ready',None,trial=trial,pid=os.getpid()))
        req=read(s,now()+cfg['startup_ns'])
        if req.get('trial')!=trial or req.get('type')!='poll':return 77
        if case=='child_exit':return 37
        if case=='heartbeat_missing':time.sleep(1)
        packet(s,event('feedback',req['deadline'],trial=trial,seq=0))
        req=read(s,now()+cfg['startup_ns'])
        if case=='late_receive':time.sleep(.55)
        if req.get('trial')!=trial or req['type']!='stop' or req['seq']!=1:return 78
        clock_start=now()
        if clock_start>req['deadline']:return 79
        owner.request_stop('STOP1','all',clock(),ident)
        frozen=owner.accept_stop('STOP1',clock(),ident)
        stale=owner.advance(queued,clock(),ident,producer='arm')
        duplicate=owner.request_stop('STOP2','fingers',clock(),ident)
        # A repeat stale submit uses the same revoked ticket. Remains at the frozen index.
        stale2=owner.advance(queued,clock(),ident,producer='fingers')
        assert frozen['stop_latched'] and stale['event']==stale2['event']=='stale_reference' and duplicate['event']=='duplicate_stop'
        assert frozen['q_reference8']==stale['q_reference8']==stale2['q_reference8']
        ack=event('frozen',req['deadline'],trial=trial,seq=1,received=clock_start,request_ns=owner.events[-6]['wall_time_ns'] if len(owner.events)>=6 else None,
             freeze_ns=frozen['wall_time_ns'],stop_latched=True,queued_revoked=True,resubmit_refused=True,duplicate_idempotent=True,hold_complete=False,reference8=frozen['q_reference8'])
        if case=='wrong_trial':ack['trial']='foreign'
        if case=='stale_clock':ack['monotonic_wall_time']=req['published']-1
        packet(s,ack)
        if case=='parent_disconnect':
            # Child sees EOF or a parent death signal. No new reference commit.
            try:read(s,req['deadline'])
            except (Fail,ConnectionError):return 42
        return 0

def run(case,auth_path,registry):
    if case not in cfg['supported']:raise ValueError(case)
    auth=get(auth_path);trial=auth['trial']
    if len(trial)!=32 or any(x not in '0123456789abcdef' for x in trial):raise Fail('bad_trial')
    if auth['scope']!='offline_fixture' or auth['path_hash']!=sha(src('C','equilibrium_search/bench_path.npz')):raise Fail('invalid_authorization')
    # Creating the irreversible deny marker before spawning handles parent death or failed final fsync.
    # Same trial cannot be relaunched after normal stop, process death, timeout or loss of disk.
    consumed=registry/(trial+'.spent')
    persist(consumed,event('consume_once_default_deny',None,trial=trial,auth_sha256=sha(auth_path)))
    a,b=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    proc=None;events=[];reason=None;ack=None
    try:
        proc=subprocess.Popen([sys.executable,'-IB',__file__,'worker',str(b.fileno()),str(os.getpid()),case,trial],
                     pass_fds=(b.fileno(),),stdin=subprocess.DEVNULL,start_new_session=True,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,
                     env=dict(os.environ,OPENBLAS_NUM_THREADS='1',PYTHONDONTWRITEBYTECODE='1'))
        b.close()
        ready=read(a,now()+cfg['startup_ns'])
        if ready.get('trial')!=trial or ready.get('pid')!=proc.pid:raise Fail('bad_handshake')
        edge=now()+cfg['response_ns'];packet(a,dict(type='poll',deadline=edge,trial=trial));fb=read(a,edge)
        if fb['event']!='feedback' or fb['trial']!=trial or fb['seq']!=0 or fb['source_step']!=0:raise Fail('bad_feedback')
        events.append(fb); intent=now();deadline=intent+cfg['response_ns']
        if case=='late_publication':time.sleep(.45)
        if now()>=deadline:raise Fail('stop_publication_expired')
        msg=event('published',deadline,trial=trial);events.append(msg)
        packet(a,dict(type='stop',trial=trial,seq=1,deadline=deadline,published=msg['monotonic_wall_time']))
        ack=read(a,deadline)
        if ack.get('trial')!=trial or ack['seq']!=1 or ack['watchdog_deadline']!=deadline:raise Fail('stale_identity')
        if not (msg['monotonic_wall_time']<=ack['received']<=ack['freeze_ns']<=ack['monotonic_wall_time']<=now()<=deadline):raise Fail('clock_contract')
        if not all(ack[k] for k in ['stop_latched','queued_revoked','resubmit_refused','duplicate_idempotent']):raise Fail('reference_not_frozen')
        events.append(ack)
        if case=='parent_disconnect':
            a.shutdown(socket.SHUT_RDWR);a.close();proc.wait(timeout=1);raise Fail('parent_channel_lost')
        if case=='frozen_no_hold_resume':raise Fail('hold_incomplete_resume_denied')
        final=registry/(trial+'.ack')
        if case=='disk_fault':final=registry # actual failure opening existing directory
        persist(final,ack)
        if now()>deadline:raise Fail('persistence_late')
        if proc.wait(timeout=1)!=0:raise Fail('child_exit')
    except (OSError,ValueError,KeyError,Fail,subprocess.TimeoutExpired) as e:reason=type(e).__name__+':'+str(e)
    finally:
        a.close();b.close()
        if proc is not None and proc.poll() is None:
            try:proc.wait(timeout=.06)
            except subprocess.TimeoutExpired:
                try:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=cfg['term_grace_ns']*1e-9)
                except (ProcessLookupError,subprocess.TimeoutExpired):
                    if proc.poll() is None:
                        try:os.killpg(proc.pid,signal.SIGKILL)
                        except ProcessLookupError:pass
                        try:proc.wait(timeout=cfg['exit_ns']*1e-9)
                        except subprocess.TimeoutExpired:reason='exit_not_confirmed'
        if proc is not None:proc.stderr.close()
    result=event('closed',None,reason=reason,trial=trial,events=events,returncode=proc.poll() if proc else None,
        latched=True,restart_allowed=False,retries=0,spend_marker_exists=consumed.exists(),qualified=False,physical_steps=0)
    persist(registry/(trial+'.result'),result)
    return result
if __name__=='__main__':
    if len(sys.argv)!=6 or sys.argv[1]!='worker':raise SystemExit('Use tests/watchdog_cases.py for offline-only suites')
    raise SystemExit(worker(int(sys.argv[2]),int(sys.argv[3]),sys.argv[4],sys.argv[5]))
