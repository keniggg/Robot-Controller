"""GDB batch observer for two private 06K probe binaries. It never attaches.
Only the frozen SDK load-only executable can reach the real-library branch.
The synthetic suite alone can have a positive TEST allowance.
"""
import gdb, json, os, time, hashlib
from pathlib import Path
from enum import Enum

D=Path(__file__).resolve().parent if '__file__' in globals() else Path.cwd()/'compiler_step_accounting'
P=json.loads((D/'probe_identity.json').read_text())
OUT=Path(os.environ['K06_PROBE_OUT']).resolve()
TEST=D.parent/'tests/counter'
if TEST.resolve() not in OUT.parents:
    raise RuntimeError("outside private probe output")
CASE=OUT.parent.name
REAL=CASE=='fixed_dso_no_model'
fixture_cases={'ok','zero','twice','quiet','raw_integrator','wrong_caller','wrong_model','main','formal','reuse','crash','journal_fault'}
if not REAL and CASE not in fixture_cases: raise RuntimeError("unregistered case")
program=D/('frozen_probe' if REAL else 'fixture')
def hashfile(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()
if hashfile(program)!=P[program.name]:
    raise RuntimeError("private probe identity mismatch")
PROFILE=json.loads((D/'frozen_profile.json').read_text())
if REAL and hashfile(PROFILE['frozen_library'])!=PROFILE['library_sha256']:
    raise RuntimeError("frozen library identity mismatch")
BUDGET=0 if REAL or CASE=='zero' else 1
f=OUT.open('x',encoding='utf-8')
def sync_dir(directory):
    fd=os.open(str(directory),os.O_RDONLY|os.O_DIRECTORY)
    try: os.fsync(fd)
    finally: os.close(fd)
sync_dir(OUT.parent)
pid=0
started=None
sequence=0
counts={'step_body_requests':0,'admitted_entries':0,'normal_returns':0,'temporary_entries':0,'main_entries':0,'compiler_phase_entries':0,'formal_trial_entries':0,'integrator_calls':0}
phase='startup'
def emit(kind,**fields):
    global sequence
    thread=gdb.selected_thread()
    record={'seq':sequence+1,'kind':kind,'monotonic_ns':time.monotonic_ns(),'wall_ns':time.time_ns(),
            'pid':pid,'tid':thread.ptid[1] if thread else None,'process_instance':started,
            'phase':phase,'budget':BUDGET,'counts':dict(counts),'mode':'load_only_frozen_dso' if REAL else 'no_plant_fixture'}
    record.update(fields)
    if CASE=='journal_fault' and kind=='ENTRY_COMMITTED':
        raise OSError("injected durable-write failure before child resume")
    f.write(json.dumps(record,ensure_ascii=False,allow_nan=False)+'\n')
    f.flush()
    os.fsync(f.fileno())
    sequence+=1
def reg(name): return int(gdb.parse_and_eval('$'+name))
def word(address):
    return int.from_bytes(bytes(gdb.selected_inferior().read_memory(address,8)),'little')
def sim_time(d):
    return float(gdb.parse_and_eval('*(double*)'+hex(d)))
def stack():
    frame=gdb.newest_frame()
    parts=[]
    while frame and len(parts)<40:
        parts.append({'pc':hex(frame.pc()),'symbol':frame.name()})
        frame=frame.older()
    return parts
class Denied(Exception): pass
def block(reason): raise Denied(reason)
bp={}
def put(addr,label):
    if addr in bp:
        if bp[addr][0]==label: return
        block('ambiguous breakpoint')
    b=gdb.Breakpoint('*'+hex(addr),internal=True)
    bp[addr]=(label,b)
def take(addr):
    label,b=bp.pop(addr); b.delete()
    return label
def point(name):
    return int(gdb.parse_and_eval('(void*)&'+name))
def command(s): return gdb.execute(s,to_string=True)
def events():
    command('set confirm off')
    command('set auto-load off')
    command('set startup-with-shell off')
    command('set disable-randomization off')
    command('set debuginfod enabled off') if hasattr(gdb,'VERSION') and int(gdb.VERSION.split('.')[0])>=11 else None
    command('set pagination off')
    command('handle SIGABRT stop print nopass')
    command('file '+str(program))
    if not REAL: command('set args '+CASE)
    command('starti')
    global pid,started,phase
    pid=gdb.selected_inferior().pid
    ticks=Path('/proc/%s/stat'%pid).read_text().rsplit(')',1)[-1].split()[19]
    started=Path('/proc/sys/kernel/random/boot_id').read_text().strip()+'/'+str(pid)+'/'+ticks
    emit('CHILD_STOPPED_BEFORE_USER_CODE',program_sha256=hashfile(program))
    if REAL:
        command('set stop-on-solib-events 1')
        attached=False
        added=[]
        def new_object(event):
            added.append(event.new_objfile.filename)
        gdb.events.new_objfile.connect(new_object)
        while True:
            cmd=command('continue')
            if gdb.selected_inferior().pid==0:
                if int(gdb.parse_and_eval('$_exitcode'))!=0: block('nonzero inferior exit')
                if not attached: block('sdk never observed')
                break
            if len(gdb.selected_inferior().threads())!=1 or gdb.selected_inferior().pid!=pid: block('unexpected process or thread')
            lines=Path('/proc/%d/maps'%pid).read_text().splitlines()
            name=PROFILE['frozen_library']
            mappings=[line.split(maxsplit=5) for line in lines if line.endswith(' '+name)]
            if not mappings: continue
            if attached:
                if reg('pc') in bp: block('forbidden native entry: '+bp[reg('pc')][0])
                continue
            zero=[line for line in mappings if int(line[2],16)==0]
            if len(zero)!=1: block('ambiguous SDK mapping')
            base=int(zero[0][0].split('-')[0],16)
            bound={}
            for n,offset in PROFILE['body_offsets'].items():
                address=base+offset
                # Use exact ELF symbol and relative address; readable instruction in executable segment.
                if point(n)!=address: block('symbol mapping mismatch: '+n)
                if not any('x' in line[1] and int(line[0].split('-')[0],16)<=address<int(line[0].split('-')[1],16) for line in mappings):
                    block('non-code SDK address')
                put(address,n); bound[n]=hex(address)
            for n,offset in {'allocator_call':0x2cf526,'step_call':0x2cf55f,'delete_call':0x2cf568}.items():
                put(base+offset,n); bound[n]=hex(base+offset)
            if name not in added or not gdb.parameter('stop-on-solib-events'): block('missing loader stop identity')
            attached=True
            emit('FROZEN_LIBRARY_BODY_SENTINELS_ARMED',sdk_sha256=hashfile(name),load_base=hex(base),resolved_addresses=bound,loader_stack=stack(),objfile_events=added,mapped_library=mappings)
        return
    names={'fixture_new':'alloc','fixture_delete':'release','fixture_step':'step','fixture_advance':'advance',
           'k06_compile_begin':'begin','k06_compile_end':'end'}
    for n,label in names.items(): put(point(n),label)
    main_ptr=point('main_slot')
    pending=None; live=None; invocation=None; generation=0
    while True:
        cmd=command('continue')
        if gdb.selected_inferior().pid==0:
            if int(gdb.parse_and_eval('$_exitcode'))!=0: block('nonzero inferior exit')
            if invocation or pending or live or phase!='finished': block('missing closure')
            return
        pc=reg('pc')
        if pc not in bp: block('signal or premature termination before normal return: '+cmd.strip()[:110])
        label=bp[pc][0]
        rt=word(reg('rsp'))
        if label=='begin':
            if phase!='startup': block('repeated begin')
            phase='compiler'; emit('BEGIN')
        elif label=='end':
            if pending or invocation: block('unfinished compiler operation')
            phase='finished'; emit('END')
        elif label=='alloc':
            if phase!='compiler' or pending or live: block('unexpected allocation')
            pending=(reg('rdi'),reg('rsi'))
            put(rt,'alloc_return')
        elif label=='alloc_return':
            take(pc); where,m=pending; pending=None
            d=word(where); generation+=1
            if not d or d==main_ptr: block('invalid temporary allocation')
            live=(m,d)
            emit('TEMP_CREATED',data_ptr=hex(d),model_ptr=hex(m),generation=generation)
        elif label=='release':
            if invocation or not live or reg('rdi')!=live[1]: block('unexpected release')
            emit('TEMP_RELEASE_REQUEST',data_ptr=hex(live[1]),generation=generation)
            put(rt,'release_return')
        elif label=='release_return':
            take(pc); live=None; emit('TEMP_RELEASE_RETURN',generation=generation)
        elif label=='step':
            m,d=reg('rdi'),reg('rsi')
            counts['step_body_requests']+=1
            frames=stack()
            category='main' if d==main_ptr else 'compiler_temporary' if live==(m,d) else 'unknown'
            emit('BODY_ENTRY_REQUEST',data_ptr=hex(d),model_ptr=hex(m),caller_return_pc=hex(rt),stack=frames,data_kind=category,entry_sim_time=sim_time(d),generation=generation)
            if phase!='compiler': block('prohibited phase')
            if category!='compiler_temporary': block('prohibited or unknown object')
            if len(frames)<2 or frames[1]['symbol']!='fixed_caller' or rt!=P['fixture_caller_return_pc']:
                block('caller outside registered address')
            if invocation or counts['admitted_entries']>=BUDGET: block('nested or over budget')
            # Count only after durable reservation, while body is still stopped.
            eid=counts['admitted_entries']+1
            emit('ENTRY_COMMITTED',event_id=eid,generation=generation,entry_sim_time=sim_time(d),model_ptr=hex(m),data_ptr=hex(d))
            counts['admitted_entries']+=1; counts['compiler_phase_entries']+=1; counts['temporary_entries']+=1
            invocation=(eid,m,d); put(rt,'step_return')
        elif label=='advance':
            if not invocation or invocation[1:]!=(reg('rdi'),reg('rsi')): block('standalone or mismatched integrator')
            counts['integrator_calls']+=1; emit('INTEGRATOR',event_id=invocation[0])
        elif label=='step_return':
            take(pc); eid,m,d=invocation; invocation=None
            counts['normal_returns']+=1
            emit('NORMAL_RETURN',event_id=eid,generation=generation,return_sim_time=sim_time(d),model_ptr=hex(m),data_ptr=hex(d))
if __name__=='__main__':
    result='CLOSED'; reason=None
    try:
        events()
    except BaseException as exc:
        result='BLOCKED'; reason=repr(exc)
        try:
            if gdb.selected_inferior().pid: command('set confirm off'); command('kill')
        except gdb.error: pass
    emit('FINAL',result=result,reason=reason,unmatched_entries=counts['admitted_entries']-counts['normal_returns'])
    f.close()
