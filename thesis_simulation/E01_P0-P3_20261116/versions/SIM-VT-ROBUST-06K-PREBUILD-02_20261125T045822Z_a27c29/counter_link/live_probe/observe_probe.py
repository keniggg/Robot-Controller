"""Observe only the pinned SDK-free fixture in the debugger's own child process."""
import hashlib, json, os, struct, sys, time
from pathlib import Path
import gdb

def check(ok, reason):
    if not ok:
        raise ValueError(reason)

out = Path(os.environ['COUNTER_FIXTURE_OUT']).resolve()
here = Path(os.environ['COUNTER_FIXTURE_SOURCE']).resolve()
sys.path.insert(0, str(here.parent))
sys.dont_write_bytecode = True
from edge_machine import TemporaryEdge
pins = json.loads((out.parent / 'pins.json').read_text())
target = (out.parent / 'register_fixture').resolve()
check(target == Path(gdb.current_progspace().filename).resolve(), 'UNEXPECTED_PROGRAM')
check(hashlib.sha256(target.read_bytes()).hexdigest() == pins['elf'], 'UNEXPECTED_PROGRAM_BYTES')
check(hashlib.sha256((here.parent/'edge_machine.py').read_bytes()).hexdigest()==pins['edge'], 'UNEXPECTED_GUARD')
journal = (out/'observer.jsonl').open('x')
rawfile = (out/'native_stops.jsonl').open('x')
obs = {'requested_at_body':0}
def log(file, row):
    file.write(json.dumps(row, sort_keys=True)+'\n')
    file.flush()
    os.fsync(file.fileno())
def durable(kind, row):
    if kind in ('BUILD_RESERVED', 'STEP_RESERVED'):
        with (out/kind).open('x') as token:
            token.write('fixture-only\n');token.flush();os.fsync(token.fileno())
        fd=os.open(out,os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
    log(journal, dict(kind=kind, details=row))
def command(cmd):
    return gdb.execute(cmd, to_string=True)
def reg(k):
    return int(gdb.parse_and_eval('$'+k))
def word(ptr):
    return int.from_bytes(bytes(gdb.selected_inferior().read_memory(ptr,8)), 'little')
def clock(ptr):
    return struct.unpack('<d',bytes(gdb.selected_inferior().read_memory(ptr,8)))[0]
def stack():
    rows=[]; frame=gdb.newest_frame()
    while frame is not None and len(rows)<20:
        rows.append(int(frame.pc()));frame=frame.older()
    return rows
sites=pins['sites']
sitemap={sites[k]:k for k in ('begin','end','alloc_call','alloc_return','step_body','step_return','free_call','free_return')}
probe=None; granted=False; control_refusal=False
rc=None; reason=''; live_before=None; free_before=None
try:
    for address in sitemap:
        gdb.Breakpoint('*0x%x'%address,internal=True)
    cmd=command('run')
    pid=gdb.selected_inferior().pid
    check(pid and reg('pc')==sites['begin'],'INITIAL_STOP')
    proc=Path('/proc')/str(pid)
    check((proc/'exe').resolve()==target, 'WRONG_PROCESS_IMAGE')
    tick=(proc/'stat').read_text().rsplit(')',1)[1].split()[19]
    inst=Path('/proc/sys/kernel/random/boot_id').read_text().strip()+'/'+str(pid)+'/'+tick
    probe=TemporaryEdge(sites,pid,inst,durable,1,main_data=sites['primary'])
    probe.arm(independent_budget_checked=True,counter_identity_checked=True)
    while gdb.selected_inferior().pid:
        pc=reg('pc');key=sitemap.get(pc)
        check(key is not None,'UNEXPLAINED_STOP')
        thread=gdb.selected_thread()
        check(len(gdb.selected_inferior().threads())==1 and thread.ptid[:2]==(pid,pid),'THREAD_OR_PID')
        s=stack()
        regs={r:reg(r) for r in ('rdi','rsi','rsp')}
        e=dict(pid=pid,tid=thread.ptid[1],mono_ns=time.monotonic_ns(),instance=inst,pc=pc,
               stack=s,model=0,data=0,sim_time=0.0,site=pc)
        evidence=dict(key=key,pc=pc,regs=regs,stack=s,pid=pid,tid=thread.ptid[1],mono_ns=e['mono_ns'])
        if key=='step_body':
            evidence['return_pc_from_stack']=word(regs['rsp'])
            obs['requested_at_body']+=1
        log(rawfile,evidence)
        if key=='begin':probe.accept(dict(e,event='BEGIN'))
        elif key=='alloc_call':
            check(live_before is None and not probe.live,'ALLOC_OVERLAP')
            live_before=(regs['rdi'],regs['rsi'])
        elif key=='alloc_return':
            where,m=live_before;d=word(where);live_before=None
            probe.accept(dict(e,event='ALLOC_RETURN',model=m,data=d))
        elif key=='step_body':
            m,d=regs['rdi'],regs['rsi']
            check(probe.live==(m,d) and d!=probe.main_data,'UNKNOWN_OR_MAIN_DATA')
            probe.accept(dict(e,event='STEP_BODY',model=m,data=d,site=word(regs['rsp']),sim_time=clock(d)))
        elif key=='step_return':
            check(probe.pending is not None,'RETURN_WITHOUT_ENTRY')
            m,d,_=probe.pending
            probe.accept(dict(e,event='STEP_RETURN',model=m,data=d,sim_time=clock(d)))
        elif key=='free_call':
            check(probe.live and regs['rdi']==probe.live[1],'FREE_IDENTITY')
            free_before=probe.live
        elif key=='free_return':
            m,d=free_before;free_before=None
            probe.accept(dict(e,event='FREE_RETURN',model=m,data=d))
        elif key=='end':probe.accept(dict(e,event='END'))
        cmd=command('continue')
    rc=int(gdb.parse_and_eval('$_exitcode'))
    status=probe.classify(rc==0,True)
    if rc: reason='CHILD_EXIT_%d'%rc
except BaseException as exc:
    reason=str(exc)
    if probe and probe.pending is not None:status='OUTCOME_UNKNOWN'
    else:status='BLOCKED'
    if gdb.selected_inferior().pid:
        command('set confirm off')
        command('kill')
finally:
    journal.close();rawfile.close()
result=dict(status=status,reason=reason,fixture_exit=rc,body_stops=obs['requested_at_body'],
            fixture_reservations=probe.entries if probe else 0,matched_returns=probe.returns if probe else 0,
            real_sdk_loaded=False,actual_mj_step=0,source='GNU gdb external PC/register/stack/memory reads')
(out/'receipt.json').write_text(json.dumps(result,indent=2)+'\n')
