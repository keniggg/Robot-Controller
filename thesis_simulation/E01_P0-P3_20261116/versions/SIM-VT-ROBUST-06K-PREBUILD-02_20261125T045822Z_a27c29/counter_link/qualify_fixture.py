"""Build and inspect an SDK-free test process. The live driver only accepts this exact fixture."""
import argparse,csv,hashlib,json,os,re,select,subprocess,sys,time
from pathlib import Path
from edge_machine import TemporaryEdge,Denied,require
D=Path(__file__).resolve().parent
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def dump(p,o):
    with p.open("x",encoding="utf-8") as f:json.dump(o,f,ensure_ascii=False,indent=2);f.write("\n")
def fsdir(p):
    fd=os.open(p,os.O_DIRECTORY)
    try:os.fsync(fd)
    finally:os.close(fd)
def put_new(p,data):
    with p.open("xb") as f:f.write(data);f.flush();os.fsync(f.fileno())
    fsdir(p.parent)
def raw(o):return json.dumps(o,sort_keys=True,separators=(",",":")).encode()
def get(cmd):return subprocess.check_output([str(x) for x in cmd],text=True)
class Ledger:
    """Two file roots in this local fixture. Witness intentionally lives outside the guest ledger."""
    def __init__(self,root,case):
        self.root=root;self.log=root/'guest/events.jsonl';self.witness=root/'witness'
        self.case=case;self.reserved=False;self.attempted=False
        self.log.parent.mkdir();self.witness.mkdir()
        put_new(self.log,b"");self.original_identity=self.log.stat().st_ino
    def chain(self):
        require(self.log.is_file() and self.log.stat().st_ino==self.original_identity,"LOG_MISSING_OR_REPLACED")
        records=self.log.read_bytes().splitlines(); seals=sorted(self.witness.glob('*.sha256'))
        require(len(seals)==len(records),"WITNESS_ROLLBACK_OR_LOG_LOSS")
        prev="0"*64
        for i,(line,seal) in enumerate(zip(records,seals),1):
            rec=json.loads(line)
            require(rec['seq']==i and rec['prior']==prev,'LOG_SEQUENCE')
            prev=hashlib.sha256(line).hexdigest()
            require(seal.read_text()==prev,'WITNESS_DIGEST')
        return records,prev
    def persist(self,kind,details):
        prior,head=self.chain()
        if kind=='BUILD_RESERVED':
            put_new(self.witness/'BUILD_ATTEMPT_USED',b'fixture-only reservation\n');self.attempted=True
        if kind=='STEP_RESERVED':
            put_new(self.witness/'STEP_BUDGET_USED',b'fixture-only reservation\n');self.reserved=True
        row=raw({'seq':len(prior)+1,'prior':head,'event':kind,'time_ns':time.monotonic_ns(),'details':details})
        if self.case=='ledger_failure' and kind=='STEP_RESERVED':
            # Reserve succeeded, but the next append targets a directory and fails with an actual OS error.
            self.log.rename(self.log.parent/'prior-guest-log');self.log.mkdir()
        with self.log.open('ab') as f:f.write(row+b'\n');f.flush();os.fsync(f.fileno())
        put_new(self.witness/('%04d.sha256'%(len(prior)+1)),hashlib.sha256(row).hexdigest().encode())
    def retry_forbidden(self):
        return (self.witness/'BUILD_ATTEMPT_USED').exists() or (self.witness/'STEP_BUDGET_USED').exists()
    def head_intact(self):
        try:self.chain();return True
        except (OSError,ValueError):return False
def sites(exe):
    dis=get(['objdump','-dw','--disassemble=fixture_compile',exe])
    table={}
    for name,key in [('fixture_allocate','alloc_return'),('fixture_body','step_return'),('fixture_release','free_return')]:
        match=re.findall(r'\bcallq?\s+[\da-f]+ <'+name+r'>\s*\n\s*([\da-f]+):',dis)
        require(len(match)==1,'FIXTURE_CALLSITE_'+name);table[key]=int(match[0],16)
    symbols=get(['nm','-S','--defined-only',exe])
    match=re.search(r'^([\da-f]+) ([\da-f]+) T fixture_body$',symbols,re.M)
    require(match is not None,'FIXTURE_BODY')
    table['step_body']=int(match[1],16);table['step_end']=table['step_body']+int(match[2],16)
    return table
def build(out):
    cc=Path('/usr/bin/x86_64-linux-gnu-gcc-9')
    flags=['-std=c11','-g','-fno-omit-frame-pointer','-fno-pie','-fno-inline','-O0','-Wall','-Wextra','-Werror']
    objects=[];cmds=[]
    for unit in ['fixture_program','fixture_grant']:
        obj=out/(unit+'.o'); cmd=[str(cc),*flags,'-c',str(D/(unit+'.c')),'-o',str(obj)]
        subprocess.run(cmd,check=True);objects.append(str(obj));cmds.append(cmd)
    elf=out/'no_plant_link_fixture'
    link=[str(cc),'-no-pie','-Wl,-z,now','-Wl,-z,relro',*objects,'-o',str(elf)]
    subprocess.run(link,check=True)
    imports=get(['nm','-Du',elf]);deps=get(['readelf','-dW',elf])
    require(not any(t in imports+deps for t in ['mj_step','mj_load','mj_compile','libmujoco','dlopen','dlsym']),'UNSAFE_FIXTURE_ABI')
    require(' U k06_verified_parent_build_grant_and_live_counter' in get(['nm','-u',out/'fixture_program.o']),'FIXTURE_ABI_MISSING')
    table=sites(elf); asm=get(['objdump','-dw','--disassemble=main',elf])
    require(asm.index('<k06_verified_parent_build_grant_and_live_counter>')<asm.index('<fixture_compile>'),'CALL_ORDER')
    (out/'linked_main.asm.txt').write_text(asm)
    (out/'linked_edge.asm.txt').write_text(get(['objdump','-dw','--disassemble=fixture_compile',elf]))
    pins={'elf_sha256':sha(elf),'symbol_sites':table,'symbol':'fixture_body','needed':deps,'imports':imports,
          'units':{str(p.name):sha(p) for p in D.glob('fixture_*.c')},'cc_sha256':sha(cc),'commands':cmds+[link],
          'counter_source_sha256':sha(D/'edge_machine.py'),'counter_file':'edge_machine.py'}
    dump(out/'link_receipt.json',pins);return elf,pins
def read_event(line,instance):
    vals=line.split()
    require(len(vals)>=9,'WIRE_FORMAT')
    event=vals[0];pid,tid,mono,pc,site,m,d=map(int,vals[1:8])
    return dict(event=event,pid=pid,tid=tid,mono_ns=mono,pc=pc,site=site,model=m,data=d,sim_time=float(vals[8]),
                stack=[int(x) for x in vals[9:]],instance=instance)
def run_case(out,elf,pins,case):
    box=out/case;box.mkdir()
    ledger=Ledger(box,case);obs=[];machine=None;proc=None;fd=None;err="";reason="";disconnected=False;known_refusal=False
    stash=None
    try:
        # Activation of the observer requires the fixed file bytes and symbol layout.
        counter=D/('NO_COUNTER_SUPPLIED' if case=='counter_missing' else pins['counter_file'])
        require(counter.is_file() and sha(counter)==pins['counter_source_sha256'],'COUNTER_MISSING_OR_DIFFERENT')
        table=sites(elf); identity=dict(pins['symbol_sites'])
        if case=='counter_symbol_substitution':
            # Substitute an authentic but incorrect address in the provided binding.
            identity['step_body']=identity['free_return']
        require(table==identity,'COUNTER_SYMBOL_BINDING')
        fd=os.open(elf,os.O_RDONLY|os.O_NOFOLLOW)
        require(sha('/proc/self/fd/%s'%fd)==pins['elf_sha256'],'FIXTURE_BINARY_IDENTITY')
        proc=subprocess.Popen([str(elf),case],executable='/proc/self/fd/%d'%fd,pass_fds=(fd,),stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,bufsize=1)
        pid=proc.pid
        tick=Path('/proc/%d/stat'%pid).read_text().rsplit(')',1)[1].split()[19]
        instance=Path('/proc/sys/kernel/random/boot_id').read_text().strip()+'/'+str(pid)+'/'+tick
        machine=TemporaryEdge(table,pid,instance,ledger.persist,1)
        while True:
            require(bool(select.select([proc.stdout],[],[],2)[0]),'WIRE_TIMEOUT')
            line=proc.stdout.readline()
            if not line:break
            e=read_event(line,instance);obs.append(e)
            require((e['pid'],e['tid'])==(pid,pid),'WRONG_CHILD')
            if e['event']=='BUILD_CHECK':
                require(not ledger.retry_forbidden(),'RETRY_FORBIDDEN')
                # Only this frozen TEST binary may negotiate; no external approval is synthesized.
                machine.arm(independent_budget_checked=True,counter_identity_checked=(table==identity))
                stash=ledger.log.read_bytes()
            else:
                if case=='missing_log' and e['event']=='STEP_BODY':ledger.log.rename(ledger.log.parent/'displaced-original.log')
                if case=='rollback' and e['event']=='STEP_RETURN':
                    (box/'superseded-guest-log').write_bytes(ledger.log.read_bytes());ledger.log.write_bytes(stash)
                ledger.chain();machine.accept(e)
            if case=='parent_lost' and e['event']=='STEP_BODY':
                # Remove the only live reply stream after reservation, before resume.
                proc.stdin.close();disconnected=True;reason='PARENT_CHANNEL_LOST';break
            proc.stdin.write('FIXTURE_ACK\n');proc.stdin.flush()
    except (ValueError,OSError) as exc:
        reason=str(exc);known_refusal=True
        if proc and proc.stdin and not proc.stdin.closed:proc.stdin.close()
    finally:
        if fd is not None:os.close(fd)
        if proc:
            if not proc.stdin.closed:proc.stdin.close()
            try:rc=proc.wait(timeout=2)
            except subprocess.TimeoutExpired:proc.kill();rc=proc.wait();reason='WATCHDOG_UNKNOWN';known_refusal=False
            err=proc.stderr.read()
        else:rc=None
    intact=ledger.head_intact()
    if not machine:result='BLOCKED'
    elif not intact or (ledger.reserved and machine.pending) or disconnected:result='OUTCOME_UNKNOWN'
    elif known_refusal:result='BLOCKED'
    else:result=machine.classify(rc==0,intact)
    if rc==79:reason='CHILD_CRASH_AFTER_RESERVATION'
    receipt={'case':case,'status':result,'reason':reason,'child_exit':rc,'stderr':err,'attempts':machine.attempts if machine else 0,
             'admitted_fixture_entries':machine.entries if machine else 0,'normal_fixture_returns':machine.returns if machine else 0,
             'witness_step_reserved':ledger.reserved,'no_retry_marker':ledger.retry_forbidden(),'ledger_intact':intact,
             'formal_grants':0,'actual_mj_step':0}
    if ledger.retry_forbidden():
        try:put_new(ledger.witness/'BUILD_ATTEMPT_USED',b'unreachable duplicate')
        except FileExistsError:receipt['second_reservation_result']='DENIED_EEXIST'
        else:raise RuntimeError('unexpected duplicate reservation')
    dump(box/'wire.json',obs);dump(box/'receipt.json',receipt);return receipt
TESTS=[
 (0,'normal','CLOSED','',1,1),
 (5,'counter_missing','BLOCKED','COUNTER_MISSING_OR_DIFFERENT',0,0),
 (6,'counter_symbol_substitution','BLOCKED','COUNTER_SYMBOL_BINDING',0,0),
 (7,'second_entry','BLOCKED','SECOND_OR_UNBUDGETED_STEP',1,1),
 (8,'unknown_data','BLOCKED','UNKNOWN_OR_MAIN_DATA',0,0),
 (9,'crash','OUTCOME_UNKNOWN','CHILD_CRASH_AFTER_RESERVATION',1,0),
 (10,'missing_log','OUTCOME_UNKNOWN','LOG_MISSING_OR_REPLACED',0,0),
 (11,'ledger_failure','OUTCOME_UNKNOWN','Is a directory',0,0),
 (12,'rollback','OUTCOME_UNKNOWN','WITNESS_ROLLBACK_OR_LOG_LOSS',1,0),
 (19,'parent_lost','OUTCOME_UNKNOWN','PARENT_CHANNEL_LOST',1,0)]
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--out',required=True,type=Path);args=parser.parse_args()
    out=args.out.resolve();out.mkdir(parents=True,exist_ok=False)
    elf,pins=build(out);rows=[]
    for num,case,state,reason,n,m in TESTS:
        r=run_case(out,elf,pins,case)
        ok=(r['status']==state and reason in r['reason'] and r['admitted_fixture_entries']==n and r['normal_fixture_returns']==m and (not r['no_retry_marker'] or r['second_reservation_result']=='DENIED_EEXIST'))
        rows.append({'id':num,'name':case,'expected':{'status':state,'reason_contains':reason,'fixture_entries':n,'fixture_returns':m},
                     'observed':r,'pass':bool(ok),'scope':'native no-plant substitute, independent local witness fixture'})
    dump(out/'fault_tests.json',{'cases':rows,'passed':sum(r['pass'] for r in rows),'total':len(rows),'actual_mj_step':0})
    for row in rows:print(row['id'],row['name'],row['pass'],row['observed']['status'],row['observed']['reason'])
    return not all(r['pass'] for r in rows)
if __name__=='__main__':sys.exit(main())
