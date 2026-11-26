"""GDB adapter for one pinned SDK-free inferior. Only the supervisor receives observer messages."""
import hashlib,json,os,select,struct,sys,time
from pathlib import Path
import gdb
D=Path(os.environ['K03_CODE']);OUT=Path(os.getcwd()); MODE=os.environ['K03_CASE']
P=json.loads((D/'profile.json').read_text()); S=P['sites']; CH=os.environ['K03_CHALLENGE']
sys.path.insert(0,str(D));sys.dont_write_bytecode=True
from edge_machine import TemporaryEdge,require
from counter_stream import FixtureStops

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def now():return time.monotonic_ns()
def cmd(s):return gdb.execute(s,to_string=True)
def reg(s):return int(gdb.parse_and_eval('$'+s))
def word(p):return int.from_bytes(bytes(gdb.selected_inferior().read_memory(p,8)),'little')
def clock(p):return struct.unpack('<d',bytes(gdb.selected_inferior().read_memory(p,8)))[0]
def stack():
 f=gdb.newest_frame();out=[]
 while f and len(out)<32:
    out.append(int(f.pc()));f=f.older()
 return out
def append(p,o):
 with (OUT/p).open('a') as f:
    f.write(json.dumps(o,sort_keys=True,allow_nan=False)+'\n');f.flush();os.fsync(f.fileno())
def send(kind,payload):
 global seq
 seq+=1
 packet={'kind':kind,'seq':seq,'challenge':CH,'payload':payload}
 os.write(1,b'K03OBS '+json.dumps(packet,allow_nan=False).encode()+b'\n')
 limit=now()+8_000_000_000; buf=b''
 while b'\n' not in buf:
    require(now()<limit and select.select([0],[],[],max(0,(limit-now())/1e9))[0],'PARENT_ACK_TIMEOUT')
    c=os.read(0,4096);require(c and len(buf)<8192,'PARENT_DISCONNECTED');buf+=c
 reply=json.loads(buf)
 require(reply.get('ok') is True and reply.get('seq')==seq and reply.get('challenge')==CH,'PARENT_REFUSAL_OR_STALE_ACK')
 return reply
def write_token(key,r):
 limit=min(now()+2_000_000_000,int(r.get('deadline_ns',now()+2_000_000_000)))
 require(now()<limit,'TOKEN_EXPIRED')
 with (OUT/(key+'.token')).open('x') as f:
    f.write('%s %s %d %d\n'%(key,CH,pid,limit));f.flush();os.fsync(f.fileno())
 fd=os.open(OUT,os.O_DIRECTORY);os.fsync(fd);os.close(fd)
def durable(k,e):
 global rid
 if k=='BUILD_RESERVED':
    require(armed and not rid,'NO_BUILD_GRANT');return
 payload=dict(e,pid=pid,tid=pid,process_identity=instance,category='compiler_temporary',phase='compiler',
       generation=e['generation'],challenge=CH,reservation_id=rid,observer_pid=os.getpid(),counter_state=k)
 append('edge_journal.jsonl',dict(kind=k,payload=payload))
 if k=='STEP_RESERVED':
    answer=send('STEP_ENTRY',payload)
    val=answer.get('reservation_id');require(isinstance(val,str) and val.strip(),'NO_RESERVATION_ID');rid=val
 elif k=='STEP_RETURN':
    answer=send('STEP_RETURN',payload);require(answer.get('reservation_id')==rid,'RETURN_RESERVATION_MISMATCH')
 else:raise ValueError('UNKNOWN_JOURNAL_REQUEST')
 append('edge_journal.jsonl',dict(kind=k+'_ACK',reservation_id=rid,mono_ns=now()))
required={k:v for k,v in S.items() if k not in ('step_end','main_data')};target=(D/'build/register_fixture').resolve()
require(Path(gdb.current_progspace().filename).resolve()==target and sha(target)==P['fixture_sha256'],'UNPINNED_ELF')
seq=0;rid=None;pid=None;instance=None;machine=None;armed=False;rc=None;reason='';body_stops=0;sim_actuals=0;clock_stop={}
registered={};site=None;last_call=None;closed=False;observer_pid=os.getpid();prior_proof=None;child_proofs_verified=0
try:
 for k,a in required.items():
    if MODE=='noreg' or MODE=='missing_site' and k=='step_return':continue
    registered[k]=gdb.Breakpoint('*'+hex(a),internal=True)
 require(set(registered)==set(required) and all(b.is_valid() and b.enabled for b in registered.values()),'COUNTER_NOT_REGISTERED' if not registered else 'STOP_TABLE_INCOMPLETE')
 cmd('set inferior-tty /dev/null');cmd('set startup-with-shell off');cmd('set confirm off')
 cmd('run')
 pid=gdb.selected_inferior().pid; require(pid and reg('pc')==S['ready'],'UNEXPECTED_INITIAL_PC')
 pp=Path('/proc')/str(pid)
 start=int((pp/'stat').read_text().rsplit(')',1)[1].split()[19])
 ns=(pp/'ns/pid').stat().st_ino
 instance=Path('/proc/sys/kernel/random/boot_id').read_text().strip()+'/'+str(ns)+'/'+str(pid)+'/'+str(start)
 require((pp/'exe').resolve()==target,'PROCESS_IMAGE')
 machine=TemporaryEdge(S,pid,instance,durable,1,main_data=S['main_data'])
 decoder=FixtureStops(S,machine)
 key_by_pc={v:k for k,v in required.items()}
 while gdb.selected_inferior().pid:
    pc=reg('pc');site=key_by_pc.get(pc);require(site and all(b.is_valid() and b.enabled for b in registered.values()),'LOST_STOP')
    t=gdb.selected_thread();require(len(gdb.selected_inferior().threads())==1 and t.ptid[:2]==(pid,pid),'THREAD_IDENTITY')
    regs={f:reg(f) for f in ('rdi','rsi','rsp')};stk=stack();mt=now()
    s=dict(pid=pid,tid=pid,instance=instance,regs=regs,pc=pc,stack=stk,mono_ns=mt)
    m,d=machine.live or (None,None)
    ev={'kind':site,'pid':pid,'tid':pid,'process_identity':instance,'model':m,'data':d,'generation':machine.generation,
        'stack':stk,'phase':machine.phase,'entry':site=='step_body','normal_return':site=='step_return','mono_ns':mt,
        'sim_time':clock(d) if d is not None and site not in ('free_return','end') else None,
        'reservation_id':rid,'counter_state':machine.phase,'pc':pc,'regs':regs}
    append('native_events.jsonl',ev)
    if site in ('ready','final_check'):
        vals=dict(pid=pid,tid=pid,start_ticks=start,pid_ns_inode=ns,process_identity=instance,exe_sha256=sha(pp/'exe'),
          fixture_sha256=P['fixture_sha256'],registered_sites=required,mxcsr=reg('mxcsr'),fctrl=reg('fctrl'),challenge=CH,
          observer_pid=observer_pid,mono_ns=mt,sdk_free=True,pc=pc,scope='NATIVE_NO_MODEL')
        reply=send('READY' if site=='ready' else 'FINAL_CHECK',vals)
        if 'fixture_child_proof' in reply:
            sys.path.insert(0,str(D.parent/'handshake'))
            from child_final_check import verify
            prior_proof=verify('READY' if site=='ready' else 'FINAL_CHECK',reply['fixture_child_proof'],vals,prior_proof)
            require(prior_proof is not None,'CHILD_PROOF_UNBOUND')
            child_proofs_verified+=1
        elif prior_proof is not None or os.environ['K03_REQUIRE_CHILD_PROOF']=='1':raise ValueError('CHILD_FINAL_PROOF_MISSING')
        write_token('ACK' if site=='ready' else 'GRANT',reply)
        if site=='final_check':
            armed=True;machine.arm(independent_budget_checked=True,counter_identity_checked=True)
    elif site=='begin' or site=='end':
        machine.accept(dict(s,event='BEGIN' if site=='begin' else 'END',model=0,data=0))
    elif site=='step_call':
        require(last_call is None,'DUPLICATE_STEP_CALL')
        last_call=(regs['rdi'],regs['rsi'])
    elif site=='step_body':
        body_stops+=1
        require(last_call==(regs['rdi'],regs['rsi']),'UNMATCHED_CALL_INSTRUCTION')
        last_call=None
        if regs['rsi']==machine.main_data:raise ValueError('FORBIDDEN_MAIN_DATA')
        decoder.consume(s,word,clock)
    elif site=='step_return' and MODE=='lost_return':
        raise ValueError('MISSING_RETURN_RECORD')
    else:decoder.consume(s,word,clock)
    cmd('continue')
 rc=int(gdb.parse_and_eval('$_exitcode'))
 status=machine.classify(rc==0,True)
 if rc:reason='CHILD_EXIT_%d'%rc
except BaseException as exc:
 reason=str(exc)
 status='OUTCOME_UNKNOWN' if (machine and machine.pending) or (rid and machine and machine.entries!=machine.returns) else 'BLOCKED'
 if gdb.selected_inferior().pid:
    cmd('set confirm off');cmd('kill')
receipt=dict(status=status,reason=reason,child_proofs_verified=child_proofs_verified,child_exit=rc,body_stops=body_stops,admitted_entries=machine.entries if machine else 0,
 normal_returns=machine.returns if machine else 0,reservation_id=rid,actual_mj_step=0,actual_normal_mj_step_returns=0,
 actual_temporary_integrations=0,actual_main_integrations=0,actual_compiler_integrations=0,actual_trial_integrations=0,
 fixture_simulated_compiler_entries=machine.entries if machine else 0,positive_sdk_mode=False,subset='native_no_model')
try:send('FINAL' if status=='CLOSED' else 'FAULT',receipt)
except BaseException as exc:
 receipt.update(status='OUTCOME_UNKNOWN' if rid else 'BLOCKED',final_ack_error=str(exc))
(OUT/'observer_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n')
