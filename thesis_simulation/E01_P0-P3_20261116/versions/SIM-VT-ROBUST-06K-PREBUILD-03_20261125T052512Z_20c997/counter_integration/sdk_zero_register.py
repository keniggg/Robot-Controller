"""GDB script. Only a byte-pinned no-model dlopen probe can be observed; no authorization path."""
import gdb,hashlib,json,os,time
from pathlib import Path
D=Path(os.environ['K03_CODE']);O=Path.cwd();rows=json.loads((D/'consumed_inputs.json').read_text())
def src(leaf):
 r=next(r for r in rows if r['path'].endswith('/'+leaf));p=Path(r['path'])
 if hashlib.sha256(p.read_bytes()).hexdigest()!=r['sha256']:raise RuntimeError('SOURCE_BYTES_CHANGED_'+leaf)
 return p
probe=src('frozen_probe');sdk=src('libmujoco.so.3.2.3');profile=json.loads(src('frozen_profile.json').read_text())
if probe.resolve()!=Path(gdb.current_progspace().filename).resolve():raise RuntimeError('SDK_PROBE_ELF_REFUSED')
bounds=dict(profile['body_offsets'],mj_compile=0x229670,mj_loadModel=0x3146e0,mj_parseXML=0x3148c0,TryCompile_entry=0x2bc9d0)
calls=dict(alloc_call=0x2cf526,alloc_return=0x2cf52b,step_call=0x2cf55f,step_return=0x2cf564,free_call=0x2cf568,free_return=0x2cf56d)
def cmd(v):return gdb.execute(v,to_string=True)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
errors=[];armed={};hits=[];pid=None;base=None;maps=[];snaps=[];rc=None
try:
 cmd('set stop-on-solib-events 1');cmd('set startup-with-shell off');cmd('set confirm off');cmd('set inferior-tty /dev/null');cmd('starti')
 pid=gdb.selected_inferior().pid
 while pid and gdb.selected_inferior().pid:
    pc=int(gdb.parse_and_eval('$pc'))
    m=(Path('/proc')/str(pid)/'maps').read_text().splitlines()
    maps=[s for s in m if s.endswith(' '+str(sdk))]
    if not armed and maps:
       first=[s for s in maps if int(s.split()[2],16)==0];assert len(first)==1
       base=int(first[0].split('-')[0],16)
       for k,offset in {**bounds,**calls}.items():
          v=base+offset
          assert any('x' in s.split()[1] and int(s.split()[0].split('-')[0],16)<=v<int(s.split()[0].split('-')[1],16) for s in maps)
          if k in bounds and k!='TryCompile_entry':assert int(gdb.parse_and_eval('(void*)&'+k))==v
          b=gdb.Breakpoint('*'+hex(v),internal=True);assert b.enabled and b.is_valid()
          armed[v]=(k,b)
       snaps=list(maps)
    if pc in armed:
       hits.append(armed[pc][0]);raise RuntimeError('PROHIBITED_BODY_OR_CALLSITE')
    if armed and any(not b.is_valid() or not b.enabled for k,b in armed.values()):raise RuntimeError('STOP_LOST')
    cmd('continue')
 rc=int(gdb.parse_and_eval('$_exitcode'))
 assert rc==0 and len(armed)==len(bounds)+len(calls) and not hits
except BaseException as e:
 errors.append(repr(e))
 if gdb.selected_inferior().pid:cmd('kill')
doc=dict(status='BLOCKED' if errors else 'REGISTERED_ZERO_BUDGET',errors=errors,mode='pinned_no_model_dlopen_only',
 probe_sha256=sha(probe),sdk_sha256=sha(sdk),monotonic_ns=time.monotonic_ns(),pid=pid,base=base,registered={k:hex(v) for v,(k,_) in armed.items()},
 hits=hits,process_maps=snaps,child_exit=rc,actual_step_body_entries=sum(k=='mj_step' for k in hits),models_created=0,formal_authorizations=0)
(O/'receipt.json').write_text(json.dumps(doc,indent=2)+'\n')
