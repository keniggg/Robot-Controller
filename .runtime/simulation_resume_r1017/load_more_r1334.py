"""Owned, bounded load samples for one explicitly selected complete-task case.

No services are started/stopped. The only write toward the physical owner is
its original display_stop.json contract if the frozen1GiB reserve is crossed.
"""
import argparse,json,os,shutil,subprocess,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--case',choices=('A','B','C'),required=True);args=p.parse_args()
batch_ref=reference(C/'complete_batch_plan_r1330/criteria.json');batch=json.loads(checked_path(batch_ref).read_bytes());case=next(x for x in batch['cases'] if x['case_id']==args.case)
number={'A':1334,'B':1314,'C':1322}[args.case];link_number={'A':1332,'B':1312,'C':1320}[args.case]
unit='simulation-gpu-render-task-r'+str(number)+'.service';assert case['task_unit']==unit and case['task_name']=='gpu_render_task_r'+str(number)
P=C/('link_r'+str(link_number))/'experiments'/case['task_name']/'physics';assert case['link_root']==str(P.parents[2])
assert batch['source_manifest']==reference(C/'source_manifest_r1281.json')
out=C/('runtime_load_r'+str(number));storage,binding=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,batch_plan=batch_ref,case_id=args.case,unit=unit,physics_output=str(P),samples=850,period_sec=2,initial_worker_wait_sec=60,storage_reserve_bytes=1073741824,storage_stop_file_is_original_shutdown_contract=True,own_unit_only=True,physical_state_modified=False,event_read_policy='incremental bytes,4MiB per sample,action records only',storage_binding=binding,helper=reference(__file__)))
ROLES=['simulation_validation.graph_process','simulation_validation.a_physics_worker','simulation_validation.perception_process','simulation_validation.prediction_process','simulation_validation.sensor_process']

def unit_state():
 r=subprocess.run(['systemctl','--user','show',unit,'-p','ActiveState','-p','MainPID','-p','ExecStart','-p','ControlGroup','-p','InvocationID'],capture_output=True,text=True,timeout=5)
 return dict(x.split('=',1) for x in r.stdout.splitlines() if '=' in x)

def cgroup_base(info):
 cg=info.get('ControlGroup','')
 if not cg:return None
 if not cg.endswith('/'+unit):raise ValueError('owned unit cgroup differs')
 if info.get('ActiveState') in ('active','activating','deactivating') and str(P.parent) not in info.get('ExecStart',''):
  raise ValueError('active task unit output differs from frozen case')
 for root in [Path('/sys/fs/cgroup/systemd'),Path('/sys/fs/cgroup')]:
  value=root/cg.lstrip('/')
  if value.is_dir():return value
 return None

cursor=0;carry=b'';last_action=None;events=P/'production_graph/virtual_execution/events.jsonl'
def observe_actions():
 global cursor,carry,last_action
 if not events.exists():return
 with events.open('rb') as f:
  if f.seek(0,2)<cursor:raise ValueError('owned event log truncated during measurement')
  f.seek(cursor);data=f.read(4*1024**2);cursor=f.tell()
 lines=(carry+data).split(b'\n');carry=lines.pop()
 if len(carry)>256*1024:raise ValueError('unexpected oversized incomplete event row')
 for raw in lines:
  if b'"action_accepted"' in raw or b'"action_terminal"' in raw:
   row=json.loads(raw)
   if row.get('event') in ('action_accepted','action_terminal'):last_action=row

started=time.monotonic();seen=False;end_reason='sample_bound';count=0
with (out/'samples.jsonl').open('x') as log:
 for i in range(850):
  info=unit_state();base=cgroup_base(info);sample=dict(index=i,at_ns=time.monotonic_ns(),unit_state=info,processes=[],ssd_free_bytes=shutil.disk_usage(C).free)
  if sample['ssd_free_bytes']<1073741824:
   storage.validate(out,expected=binding);latest=P/'latest.json';stop=P/'display_stop.json'
   if latest.exists() and not stop.exists():
    live=json.loads(latest.read_bytes())
    if live.get('mode')=='live_mj_step' and type(live.get('real_mj_step_calls')) is int and live['real_mj_step_calls']>0:
     write_new(stop,dict(run_id=live['run_id'],reason='declared_storage_reserve_reached',free_bytes=sample['ssd_free_bytes'],reserve_bytes=1073741824))
   sample['storage_stop_requested']=stop.exists()
  if base is not None:
   pids=set()
   for pf in base.rglob('cgroup.procs'):
    try:pids.update(pf.read_text().split())
    except FileNotFoundError:continue
   for value in sorted(pids,key=int):
    try:
     proc=Path('/proc')/value;argv=proc.joinpath('cmdline').read_bytes().split(b'\0');role=next((r for r in ROLES if r.encode() in argv),None)
     if role is None or Path(argv[0].decode()).name!='python3':continue
     threads=[]
     for task in proc.joinpath('task').iterdir():
      fields=task.joinpath('stat').read_text().rsplit(')',1)[1].split();threads.append(dict(tid=int(task.name),cpu_ticks=int(fields[11])+int(fields[12]),state=fields[0],schedstat=task.joinpath('schedstat').read_text().strip()))
     sample['processes'].append(dict(pid=int(value),role=role,threads=threads))
    except (FileNotFoundError,ProcessLookupError):continue
  f=P/'progress.json'
  if f.exists():sample['physics']=json.loads(f.read_bytes())
  observe_actions();sample['last_action']=last_action;sample['action_event_bytes_observed']=cursor
  seen=seen or bool(sample['processes']);sample['owned_worker_seen']=seen
  log.write(json.dumps(sample,allow_nan=False)+'\n');log.flush();count=i+1
  active=info.get('ActiveState') in ('active','activating','deactivating')
  if not sample['processes']:
   if seen and not active:end_reason='owned_task_stopped';break
   if not seen and (P/'stepping_finished.json').exists() and not active:end_reason='task_finished_before_worker_sampling';break
   if not seen and time.monotonic()-started>=60:end_reason='initial_worker_wait_bound_no_worker_observed';break
  if i<849:time.sleep(2)
write_new(out/'results.json',dict(schema=1,batch_plan=batch_ref,case_id=args.case,samples=count,owned_worker_seen=seen,end_reason=end_reason,wall_sec=time.monotonic()-started,physical_steps_executed_by_sampler=0,unit_after=unit_state(),helper=reference(__file__)))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding);print(json.dumps(dict(output=str(out),samples=count,owned_worker_seen=seen,end_reason=end_reason)))
