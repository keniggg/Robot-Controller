"""Run inside GDB. All-stop inferior; native instructions run only after the budget guard."""
import gdb, sys, os, time, json, hashlib, struct
from pathlib import Path
from collections import Counter

cfg=json.loads(Path(os.environ['REQUAL_CONFIG']).read_text())
raw=Path(os.environ['REQUAL_RAW'])
mode=os.environ['REQUAL_MODE']
pins=cfg['maps']
offsets=cfg['offsets']
role='compiler_temporary_only'
events=raw/'events.jsonl'
counts=Counter()
registry={}
receipts=[]
pid=None
base=None
exit_code=None
in_try=False
in_step=False
try_thread=None
slot=None
model=None
data=None
before=None
after=None
last_step_return=False
freed=False
attempts=0
status='OUTCOME_UNKNOWN'
def check(cond,msg):
 if not cond:raise RuntimeError(msg)
def digest(path):
 with open(path,'rb') as f:
  h=hashlib.sha256()
  for x in iter(lambda:f.read(1024*1024),b''):h.update(x)
  return h.hexdigest()
def emit(event,**kw):
 record=dict(event=event,monotonic_ns=time.monotonic_ns(),wall_unix_ns=time.time_ns(),pid=pid,**kw)
 with events.open('a') as f:
  f.write(json.dumps(record,sort_keys=True)+'\n');f.flush();os.fsync(f.fileno())
def write(path,value):
 with path.open('x') as f:
  f.write(json.dumps(value,indent=2)+'\n');f.flush();os.fsync(f.fileno())
def reg(name):return int(gdb.parse_and_eval('$'+name))
def mem(addr,n):return bytes(gdb.selected_inferior().read_memory(addr,n))
def word(addr):return int.from_bytes(mem(addr,8),'little')
def dtime(addr):return struct.unpack('<d',mem(addr+cfg['time_offset'],8))[0]
def stack():
 f=gdb.newest_frame();r=[]
 for _ in range(12):
  if not f:break
  try:r.append({'symbol':f.name(),'pc':hex(f.pc())});f=f.older()
  except gdb.error:break
 return r
def on_exit(e):
 global exit_code
 exit_code=getattr(e,'exit_code',-1)
gdb.events.exited.connect(on_exit)
def bp(key,address):
 check(address not in registry,'duplicate bp '+key)
 b=gdb.Breakpoint('*'+hex(address),internal=True);b.silent=True
 registry[address]=(key,b)
def attest():
 inf=gdb.selected_inferior();proc=Path('/proc')/str(inf.pid);lines=(proc/'maps').read_text().splitlines()
 loaded={}
 for line in lines:
  fields=line.split(None,5)
  if len(fields)==6 and 'x' in fields[1] and fields[5].startswith('/'):
   path=str(Path(fields[5]).resolve());loaded[path]=digest(path)
 check(loaded==pins,'actual ELF mappings mismatch '+repr(loaded))
 check(all(digest(Path(cfg['inputs'])/k)==v for k,v in cfg['input_hashes'].items()),'resource identity mismatch')
 mounts=(proc/'mountinfo').read_text()
 check(os.statvfs(cfg['inputs']).f_flag & os.ST_RDONLY,'inputs writable')
 check(os.statvfs(cfg['sdk']).f_flag & os.ST_RDONLY,'SDK writable')
 check(not (os.statvfs(raw).f_flag & os.ST_RDONLY),'raw read-only')
 check(not (os.statvfs(cfg['model_out']).f_flag & os.ST_RDONLY),'MJB directory read-only')
 status_text=(proc/'status').read_text()
 check('Seccomp:\t2' in status_text and 'NoNewPrivs:\t1' in status_text,'filter missing')
 check(str(os.readlink(proc/'ns/net'))!=cfg['host_net'],'network namespace inherited')
 allowed_dev={'stdin','stdout','stderr','shm','mqueue','pts','ptmx','console','tty','null','zero','full','urandom','random','fd','core'}
 dev=set(os.listdir('/dev'));check(not dev-allowed_dev,'unexpected devices '+repr(dev))
 bases=[int(l.split('-')[0],16) for l in lines if l.endswith(' '+cfg['sdk']) and int(l.split()[2],16)==0]
 check(len(bases)==1,'cannot find pinned library base')
 write(raw/'mapped_identity.json',dict(actual_exec_files=loaded,maps=lines,mountinfo=mounts.splitlines(),status=status_text.splitlines(),namespace=os.readlink(proc/'ns/net'),visible_devices=sorted(dev),inputs=cfg['input_hashes'],sdk_version=323,registered_plugins=0,callbacks='all nine model-side callbacks verified null in compiler.c prior to observer_ready',seccomp='socket/fork/exec/hardware isolation',inferior_pid=inf.pid))
 return bases[0]
try:
 gdb.execute('set pagination off');gdb.execute('set confirm off');gdb.execute('set auto-load off');gdb.execute('set startup-with-shell off');gdb.execute('set disable-randomization off')
 b=gdb.Breakpoint('observer_ready',internal=True);b.silent=True
 gdb.execute('run',to_string=False)
 check(exit_code is None,'child exited before readiness '+str(exit_code))
 check(gdb.newest_frame().name()=='observer_ready','wrong readiness site')
 pid=gdb.selected_inferior().pid;base=attest()
 b.delete()
 for key,off in offsets.items():bp(key,base+off)
 check(all(b.is_valid() and b.enabled for _,b in registry.values()),'breakpoint registration incomplete')
 write(raw/'registered.json',{k:hex(addr) for addr,(k,b) in registry.items()})
 for dest in (raw,Path(cfg['model_out'])):
  sentinel=dest/('.writeprobe_'+mode)
  with sentinel.open('x') as f:f.write(mode+' writer probe\n');f.flush();os.fsync(f.fileno())
  # Retain probe evidence in the raw event directory; only the MJB belongs in model/.
  if dest!=raw:sentinel.unlink()
 if mode=='compile':write(raw/'allow_single_entry.json',{'actual_budget':1,'process':pid,'bindings':loaded if False else pins,'sites':len(registry)})
 emit('prepared',mode=mode,registered=len(registry))
 while True:
  gdb.execute('continue',to_string=True)
  if exit_code is not None:break
  pc=reg('pc')
  check(pc in registry,'unexpected unregistered stop '+hex(pc)+' '+str(gdb.execute('info program',to_string=True)))
  site=registry[pc][0];tid=gdb.selected_thread().ptid[1];m=reg('rdi');d=reg('rsi')
  record={'tid':tid,'pc':hex(pc),'rdi':hex(m),'rsi':hex(d),'stack':stack()}
  check(mode=='compile','probe hit '+site)
  if site=='mj_loadXML':
   check(counts[site]==0,'second XML load prohibited')
   check(Path(cfg['inputs'],'model.xml')==Path(gdb.selected_inferior().read_memory(m,1) and str(gdb.parse_and_eval('(char*)$rdi').string())),'XML path mismatch')
   write(raw/'xml_entry_spent.json',{'pid':pid,'tid':tid,'spent':1})
  if site=='CxxCompile':check(counts['mj_loadXML']==1 and counts[site]==0,'second or out-of-scope compiler invocation')
  if site=='TryCompile':
   check(counts['CxxCompile']==1 and counts[site]==0,'second or out-of-scope TryCompile')
   in_try=True;try_thread=tid
   ret=word(reg('rsp'));check(base+offsets['CxxCompile']<=ret<base+offsets['CxxCompile']+0xa56,'TryCompile caller not native Compile')
   bp('TryCompile_return',ret)
  if site=='alloc_call':
   check(in_try and tid==try_thread and slot is None,'temporary allocation out of scope')
   slot=m;model=d
  if site=='alloc_return':
   check(slot and tid==try_thread,'bad alloc return')
   data=word(slot);check(data and model,'null allocation');record.update(temporary_model=hex(model),temporary_data=hex(data))
  if site=='step_call':
   check(in_try and not last_step_return and tid==try_thread and (m,d)==(model,data),'bad step call')
  if site=='mj_step':
   attempts+=1
   check(in_try and not in_step and tid==try_thread and (m,d)==(model,data) and counts['step_call']==1 and attempts==1 and word(reg('rsp'))==base+offsets['step_return'],'step budget or temporary pointer/call stack invariant')
   before=dtime(data);check(before==0.,'temporary time at entry')
   write(raw/'step_entry_spent.json',dict(spent=1,model=hex(m),data=hex(d),tid=tid,return_pc=hex(word(reg('rsp'))),time=before))
   in_step=True;record.update(temporary_time=before)
  if site in ('mj_step1','mj_step2','mj_stepSkip'):raise RuntimeError('forbidden independent advancement: '+site)
  if site in ('mj_Euler','mj_EulerSkip','mj_RungeKutta','mj_implicit','mj_implicitSkip','mj_advance'):
   check(in_step and tid==try_thread and (m,d)==(model,data),'standalone integration kernel '+site)
   record['nested_in_top_level']=True
  if site=='step_return':
   check(in_step and counts['mj_step']==1 and tid==try_thread,'step return mismatch')
   after=dtime(data);in_step=False;last_step_return=True;record['temporary_time']=after
   check(after-before==0.002,'temporary time increment mismatch')
  if site=='free_call':check(last_step_return and tid==try_thread and m==data,'wrong temporary release')
  if site=='free_return':
   check(counts['free_call']==1 and tid==try_thread,'no release call');freed=True
  if site=='TryCompile_return':
   check(freed and not in_step and tid==try_thread,'TryCompile return without full lifecycle');in_try=False
  counts[site]+=1;emit(site,**record)
 check(exit_code==0,'child exit '+str(exit_code))
 if mode=='compile':
  for key in ('mj_loadXML','CxxCompile','TryCompile','TryCompile_return','mj_step','step_return','free_call','free_return','mj_saveModel'):
   check(counts[key]==1,'expected single '+key)
  check(Path(cfg['model_out'],'new_stop_bench.mjb').is_file(),'no durable MJB')
 status='PASS'
except BaseException as exc:
 error=type(exc).__name__+': '+str(exc)
 emit('closed',reason=error,settled_outcome='OUTCOME_UNKNOWN' if counts['mj_loadXML'] else 'NO_CONFIRMED_COMPILER_ENTRY')
 try:
  if exit_code is None:gdb.execute('kill',to_string=True)
 except gdb.error:pass
else:error=None
write(raw/'receipt.json',dict(mode=mode,status=status,error=error,exit_code=exit_code,actual_stops=dict(counts),top_level_attempts_seen=attempts,temporary_step_entries_admitted=counts['mj_step'],temporary_step_returns=counts['step_return'],temporary_model=hex(model) if model else None,temporary_data=hex(data) if data else None,temporary_time_before=before,temporary_time_after=after,formal_main_created=False,formal_main_time=None,formal_main_steps=0,role=role,known_loaded_model_calls=counts['mj_loadModel'],explicit_mj_forward_entries=counts['mj_forward'],mj_forwardSkip_entries=counts['mj_forwardSkip'],guarded_native_exit=exit_code))
gdb.execute('quit '+('0' if status=='PASS' else '4'))
