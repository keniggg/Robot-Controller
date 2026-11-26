"""Single reference monitor for one TEST-only observer session."""
import array,ctypes,fcntl,os,platform,re,secrets,select,socket,struct,time
from pathlib import Path
from trust_anchor.codec import *
from independent_observer.verify import FREEZE_PIN,NAMES,packet_metrics,events_check
STORE=ROOT/'independent_observer/software_witness_store'
ORIGIN_PIN='9c0d98199b7010da2ca41cf20d761e766da962ea38582d2b09c00db9210d19c1'
ZERO='0'*64
def syncdir(path):
    fd=os.open(str(path),os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)
def store_guard():
    d=(ROOT/'trust_anchor/software_ledger_origin.json').read_bytes()
    must(sha(d)==ORIGIN_PIN,'independent ledger origin pin')
    k=read_json(d);s=STORE.stat();m=STORE/'ORIGIN'
    must(not STORE.is_symlink() and (s.st_dev,s.st_ino)==(k['dev'],k['ino']) and m.stat().st_ino==k['marker_ino'] and sha(m.read_bytes())==k['marker_sha256'],'independent ledger origin replaced')
def under_root(path):
    p=Path(path);must(p.is_absolute() and p==p.resolve() and ROOT in p.parents,'nonlocal software fixture path');return p
def reserve(msg):
    store_guard()
    for k in ('trial_id','nonce','edge_id','ticket_sha256','release_manifest_sha256'):
        must(isinstance(msg[k],str) and re.fullmatch(r'[A-Za-z0-9_./:-]{1,180}',msg[k]),'invalid witness identifier:'+k)
    must(all(re.fullmatch(r'[0-9a-f]{64}',msg[k]) for k in ('ticket_sha256','release_manifest_sha256')),'digest format')
    ledger=under_root(msg['ledger_dir']);must(ledger!=STORE and STORE not in ledger.parents,'writer and witness ledger must differ')
    with (STORE/'ORIGIN').open('rb') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        meta=STORE/('writer_'+sha(str(ledger).encode()))
        if meta.exists():
            m=read_json(meta.read_bytes())
            must(ledger.exists() and not ledger.is_symlink() and (ledger.stat().st_dev,ledger.stat().st_ino)==tuple(m['inode']) and (ledger/'WITNESS_ENROLLED').is_file() and sha((ledger/'WITNESS_ENROLLED').read_bytes())==m['local_pin'],'writer ledger deleted, reverted or replaced')
        else:
            ledger.mkdir(parents=True,exist_ok=True);marker=ledger/'WITNESS_ENROLLED';disk(marker,os.urandom(32))
            save(meta,dict(inode=[ledger.stat().st_dev,ledger.stat().st_ino],local_pin=sha(marker.read_bytes())))
        # The atomic sequence record is authoritative even if writing one secondary index
        # previously failed. An inconsistent or incomplete set is permanently fail-closed.
        keys=('trial_id','nonce','ticket_sha256','edge_id')
        history=sorted(STORE.glob('seq_*'))
        for idx,record in enumerate(history,1):
            prev=read_json(record.read_bytes())
            must(prev['reservation_seq']==idx and record.name=='seq_%012d'%idx,'witness sequence gap')
            for k in keys:
                tomb=STORE/(k+'_'+sha(prev[k].encode()))
                must(tomb.is_file() and read_json(tomb.read_bytes())==prev,'incomplete external reservation')
        slots={k:STORE/(k+'_'+sha(msg[k].encode())) for k in keys}
        for k,v in slots.items():
            if v.exists():
                failure=dict(reason='permanent '+k+' reservation',prior=read_json(v.read_bytes()),monotonic_ns=time.monotonic_ns())
                save(STORE/('denied_'+secrets.token_hex(8)),failure);raise ValueError(failure['reason'])
        # All four values and the append-only sequence are reserved under the one lock.
        seq=1+len(history)
        row=dict(reservation_seq=seq,trial_id=msg['trial_id'],ticket_sha256=msg['ticket_sha256'],edge_id=msg['edge_id'],nonce=msg['nonce'],permanent=True)
        save(STORE/('seq_%012d'%seq),row)
        for path in slots.values():save(path,row)
        return seq
def receive_fd(control):
    a=array.array('i');data,anc,flags,_=control.recvmsg(256,socket.CMSG_SPACE(a.itemsize))
    must(not flags&socket.MSG_CTRUNC and data==b'WORKER_CHANNEL','worker channel transfer')
    for level,typ,raw in anc:
        if level==socket.SOL_SOCKET and typ==socket.SCM_RIGHTS:a.frombytes(raw[:len(raw)//a.itemsize*a.itemsize])
    must(len(a)==1,'worker channel count')
    worker=socket.socket(fileno=a[0]);worker.setsockopt(socket.SOL_SOCKET,socket.SO_PASSCRED,1);return worker
def receive_as(s,pid):
    raw,anc,flags,_=s.recvmsg(196608,socket.CMSG_SPACE(12))
    must(raw and not flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC),'disconnected or truncated evidence')
    cred=[struct.unpack('3i',b[:12]) for l,t,b in anc if l==socket.SOL_SOCKET and t==socket.SCM_CREDENTIALS]
    must(len(cred)==1 and cred[0][:2]==(pid,os.getuid()),'wrong kernel sender PID/UID')
    return read_json(raw)
def pidfd_open(pid):
    must(platform.machine()=='x86_64','pidfd ABI')
    fd=ctypes.CDLL(None,use_errno=True).syscall(434,pid,0)
    if fd<0:raise OSError(ctypes.get_errno(),'pidfd_open')
    return fd
def session(control,msg,parent_pid,private):
    control.settimeout(20)
    freeze_raw=under_root(msg['freeze_path']).read_bytes()
    must(sha(freeze_raw)==FREEZE_PIN,'freeze pin mismatch');f=read_json(freeze_raw)
    dest=under_root(msg['outdir'])/'witness';dest.mkdir(parents=True,exist_ok=False)
    worker=receive_fd(control);control.setsockopt(socket.SOL_SOCKET,socket.SO_PASSCRED,1)
    seq=None;events=[];res=None;child_fd=None;verdict=None
    def log(name,pid,payload):
        e=dict(seq=len(events),previous_sha256=events[-1]['sha256'] if events else ZERO,event=name,sender_pid=pid,payload=payload,monotonic_ns=time.monotonic_ns())
        e['sha256']=sha(canonical(e))
        with (dest/'events.jsonl').open('ab') as fp:fp.write(canonical(e)+b'\n');fp.flush();os.fsync(fp.fileno())
        events.append(e)
    try:
        seq=reserve(msg);send(control,dict(ok=True,observer_pid=os.getpid(),reservation_seq=seq))
        bind=receive_as(control,parent_pid);must(bind['action']=='bind' and type(bind['pid']) is int,'missing kernel child binding')
        child=bind['pid'];child_fd=pidfd_open(child)
        ppid=int(re.search(r'^PPid:\s*(\d+)',Path('/proc/%d/status'%child).read_text(),re.M).group(1));must(ppid==parent_pid,'worker not child of bound supervisor')
        claim={k:msg[k] for k in ('trial_id','nonce','edge_id','ticket_sha256','release_manifest_sha256')}
        claim.update(domain=RESERVE,freeze_sha256=FREEZE_PIN,state_sha256=f['identities']['initial_state_hash'],parent_pid=parent_pid,worker_pid=child,boot_id=Path('/proc/sys/kernel/random/boot_id').read_text().strip(),reservation_seq=seq,status='PERMANENTLY_RESERVED')
        res=sign(private,claim,RESERVE);save(dest/'reservation.json',res);send(control,dict(ok=True,reservation=res))
        for expected in NAMES[:-1]:
            s,pid=(control,parent_pid) if expected=='PARENT_ACKED' else (worker,child)
            # Stop promptly if parent disconnects. Worker may legitimately have a packet queued before ACK.
            start=time.monotonic()
            while True:
                ready,_,_=select.select([s] if s==control else [s,control],[],[],max(0,18-(time.monotonic()-start)))
                must(ready,'witness event timeout')
                if s!=control and control in ready:raise ValueError('out-of-order parent message or disconnect')
                if s in ready:break
            item=receive_as(s,pid);must(item.get('action')=='event' and item.get('event')==expected,'out-of-order event: '+expected)
            log(expected,pid,item['payload']);send(s,dict(ok=True,event=expected,seq=events[-1]['seq']))
        final=receive_as(control,parent_pid);must(final['action']=='finish' and type(final['exitcode']) is int,'missing OS wait status')
        must(select.select([child_fd],[],[],0)[0],'child still alive at claimed supervisor wait')
        log(NAMES[-1],parent_pid,{'exitcode':final['exitcode'],'kernel_pidfd_exited':True})
        packet=final['packet'];save(dest/'packet.json',packet)
        tail=events_check(events,claim,packet);metrics=packet_metrics(packet,f)
        v=dict(domain=TEST,mode='SOFTWARE_SUBSTITUTE',verdict='SOFTWARE_SUBSTITUTE_WITNESSED',freeze_sha256=FREEZE_PIN,reservation_sha256=sha(canonical(res)),last_event_sha256=tail,events_sha256=sha((dest/'events.jsonl').read_bytes()),packet_sha256=sha(canonical(packet)),observer_pid=os.getpid(),worker_pid=child,parent_pid=parent_pid,exitcode=final['exitcode'],metrics=metrics,native_calls=0,permanently_closed=True)
        env=sign(private,v,TEST);save(dest/'attestation.json',env);save(STORE/('closed_%012d'%seq),env);verdict=True;send(control,dict(ok=True,attestation=env,verdict=v['verdict']))
    except Exception as ex:
        if seq is not None and verdict is None:
            err=dict(domain=TEST,verdict='OUTCOME_UNKNOWN',permanently_closed=True,trial_id=msg['trial_id'],ticket_sha256=msg['ticket_sha256'],reservation_seq=seq,reservation_sha256=sha(canonical(res)) if res else None,observed_events=[e['event'] for e in events],last_event_sha256=events[-1]['sha256'] if events else ZERO,reason=str(ex),native_calls=0)
            envelope=sign(private,err,TEST)
            try:save(STORE/('closed_%012d'%seq),envelope)
            finally:save(dest/'failure.json',envelope)
        for s in (control,worker):
            try:send(s,dict(ok=False,reason=str(ex)))
            except OSError:pass
        raise
    finally:
        if child_fd is not None:os.close(child_fd)
        worker.close()
