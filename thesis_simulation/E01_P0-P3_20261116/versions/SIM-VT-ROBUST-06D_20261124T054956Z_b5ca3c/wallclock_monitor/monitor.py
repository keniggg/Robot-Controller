"""Process-local STOP watchdog. The only child entry point is a fixed offline software fixture."""
import ctypes, json, math, os, select, signal, socket, subprocess, sys, time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'audit'))
from io06d import get, sha, verified
HERE=ROOT/'wallclock_monitor'
CONFIG=get(HERE/'protocol.json')
now=time.monotonic_ns
class Fault(Exception):pass

def send(s,payload):
    data=json.dumps(payload,separators=(',',':')).encode()
    if len(data)>4096 or s.send(data)!=len(data):raise Fault('packet_write')

def receive(s,deadline):
    remaining=(deadline-now())*1e-9
    if remaining<=0 or not select.select([s],[],[],remaining)[0]:raise Fault('wall_deadline')
    data=s.recv(4097)
    if now()>deadline:raise Fault('wall_deadline')
    if not data:raise Fault('early_eof')
    if len(data)>4096:raise Fault('oversize_packet')
    return json.loads(data)

def terminated(child,reason):
    signals=[]
    def issue(sig):
        try:os.killpg(child.pid,sig);signals.append(sig.name)
        except ProcessLookupError:pass
    if child.poll() is None:
        issue(signal.SIGTERM)
        try:child.wait(timeout=CONFIG['term_grace_s'])
        except subprocess.TimeoutExpired:pass
    if child.poll() is None:
        issue(signal.SIGKILL)
        try:child.wait(timeout=CONFIG['kill_reap_s'])
        except subprocess.TimeoutExpired:reason='exit_not_confirmed'
    return dict(status='FAULT',reason=reason,retries=0,signals=signals,returncode=child.poll(),confirmed_exit=child.poll() is not None)

def monitor(case,count,journal):
    if case not in CONFIG['cases'] or not 1<=count<=CONFIG['normal_rounds']:raise ValueError('unregistered fixture')
    a,b=socket.socketpair(socket.AF_UNIX,socket.SOCK_SEQPACKET)
    start=now();boot=start+round(CONFIG['startup_s']*1e9);end=start+round(CONFIG['session_s']*1e9)
    cmd=[sys.executable,'-I','-B',str(Path(__file__).resolve()),'child',str(b.fileno()),str(os.getpid()),case,str(journal),str(count)]
    env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
    with a,b:
        child=subprocess.Popen(cmd,pass_fds=(b.fileno(),),close_fds=True,start_new_session=True,stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,env=env)
        b.close()
        a.setblocking(False)
        events=[]
        try:
            ready=receive(a,min(end,boot))
            if ready!=dict(ready=child.pid,parent=os.getpid()):raise Fault('invalid_start')
            for i in range(count):
                request=now();deadline=min(end,request+round(CONFIG['response_s']*1e9))
                send(a,dict(stop=i,published_ns=request))
                ack=receive(a,deadline);consumed=now()
                if ack.get('seq')!=i:raise Fault('sequence_mismatch')
                if ack.get('status')!='reference_freeze':raise Fault(ack.get('reason','invalid_ack'))
                times=[request,ack['received_ns'],ack['requested_ns'],ack['accepted_ns'],ack['frozen_ns'],ack['persisted_ns'],consumed]
                if consumed>deadline or sorted(times)!=times or ack['sim_step']!=0:raise Fault('time_contract')
                events.append(dict(seq=i,published_ns=request,**{k:v for k,v in ack.items() if k not in ['seq','status']},consumed_ns=consumed))
            rc=child.wait(timeout=max(0.,min(end,now()+round(CONFIG['kill_reap_s']*1e9))-now())/1e9)
            if rc:raise Fault('nonzero_exit')
            result=dict(status='COMPLETED',reason='all_freezes_durable',signals=[],returncode=rc,confirmed_exit=True,retries=0)
        except (Fault,OSError,subprocess.TimeoutExpired,ValueError,KeyError) as exc:
            result=terminated(child,str(exc))
        finally:
            if child.poll() is None:
                result=terminated(child,'exit_not_confirmed') if 'result' not in locals() else result
            if child.poll() is not None:child.stderr.close()
        return dict(case=case,pid=child.pid,monitor_pid=os.getpid(),clock='CLOCK_MONOTONIC',start_ns=start,end_ns=now(),events=events,**result)

def worker(fd,ppid,case,journal,count):
    libc=ctypes.CDLL(None,use_errno=True)
    if libc.prctl(1,signal.SIGKILL,0,0,0)!=0 or os.getppid()!=ppid:return 91
    if case=='hang':signal.signal(signal.SIGTERM,signal.SIG_IGN)
    process_socket=socket.socket(fileno=fd)
    src=verified('PREP','source/stop_owner.py')
    verified('PREP','source/stop_owner_adapter.py')
    sys.path.insert(0,str(src.parent))
    from stop_owner import Clock,EightAxisOwner
    from stop_owner_adapter import ReferenceSchedule
    eq=get(verified('C','equilibrium/bound_candidate.json'))
    schedule=ReferenceSchedule.from_frozen_path(verified('C','equilibrium_search/bench_path.npz'),eq['path_sha256'])
    clock=lambda:Clock(0,0,now())
    with process_socket as s, Path(journal).open('x',encoding='utf-8') as f:
        owners=[]
        for i in range(count):
            ident=dict(model_hash=eq['model_sha256'],scene_hash=eq['scene_sha256'],path_hash=schedule.path_hash,source_state_hash=eq['state_vector_sha256'],trial_id='software-wall-%d-%d'%(os.getpid(),i))
            # Timing fixture observes STOP acceptance and freeze only. Motion and settling are unavailable here.
            owner=EightAxisOwner(ident,schedule,clock(),policy=None,authorization=dict(scope='software_dry_run',trial_id=ident['trial_id'],path_hash=schedule.path_hash))
            owners.append((ident,owner))
        send(s,dict(ready=os.getpid(),parent=os.getppid()))
        for i in range(count):
            packet=json.loads(s.recv(4096));received=now()
            if case=='crash':return 37
            if case=='silent_success':return 0
            if case=='hang':signal.pause()
            if case=='late_freeze':time.sleep(1.5*CONFIG['response_s'])
            if packet['stop']!=i:return 3
            ident,owner=owners[i]
            owner.request_stop(str(i),'all',clock(),ident)
            freeze=owner.accept_stop(str(i),clock(),ident);ev=owner.events
            if [r['event'] for r in ev[-3:]]!=['stop_request','stop_accept','reference_freeze'] or not freeze['stop_latched']:return 4
            if case=='journal_fault':
                send(s,dict(seq=i,status='fault',reason='journal_write_failed'));return 74
            row=dict(seq=i,received_ns=received,requested_ns=ev[-3]['wall_time_ns'],accepted_ns=ev[-2]['wall_time_ns'],frozen_ns=freeze['wall_time_ns'],sim_step=freeze['source_step'])
            f.write(json.dumps(dict(**ident,**row))+'\n');f.flush();os.fsync(f.fileno())
            row.update(persisted_ns=now(),status=freeze['event'])
            if case=='wrong_sequence':row['seq']=i+1
            send(s,row)
    return 0
if __name__=='__main__':
    if len(sys.argv)!=7 or sys.argv[1]!='child':raise SystemExit('Use run_tests.py for the software-only fixture.')
    raise SystemExit(worker(int(sys.argv[2]),int(sys.argv[3]),sys.argv[4],sys.argv[5],int(sys.argv[6])))
