"""Owned, bounded load samples for one explicitly selected complete-task case.

No services are started/stopped. The only write toward the physical owner is
its original display_stop.json contract when the separate resource stop line is crossed.
The2s sampler is not a hard byte ceiling and includes unrelated filesystem growth.
"""
import argparse,json,os,shutil,subprocess,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
sys.path.insert(0,str(W/'.runtime/simulation_resume_r1017'))
from affinity_runtime_evidence_r1532 import capture_process
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
batch_ref=reference(C/'observer32_withheld_B_plan_r1658/criteria.json');batch=json.loads(checked_path(batch_ref).read_bytes())
actual_affinity_helper=reference(capture_process.__code__.co_filename)
assert actual_affinity_helper==batch['affinity_evidence_helper']
assert [x['case_id'] for x in batch['cases']]==['B'] and batch['maximum_complete_task_entries']==1
case=batch['cases'][0]
unit='simulation-observer32-withheld-b-r1661.service';assert case['task_unit']==unit and case['task_name']=='observer32_withheld_B_r1661'
assert case['load_unit']=='simulation-observer32-withheld-b-load-r1662.service' and case['load_output']==str(C/'performance_r1662')
P=C/'link_r1659/experiments/observer32_withheld_B_r1661/physics';assert case['link_root']==str(P.parents[2])
assert batch['source_manifest']==reference(C/'source_manifest_r1646.json')
budget_ref=batch['absolute_budget_plan'];budget=json.loads(checked_path(budget_ref).read_bytes())
assert budget_ref==reference(C/'observer32_withheld_B_plan_r1658/absolute_budget.json')
assert budget['absolute_task_growth_budget_bytes']==7*1024**3 and budget['ssd_available_floor_bytes']==11*1024**3//2
launch_path=Path(case['launch_root'])/'criteria.json';launch_wait=time.monotonic()+95
while not launch_path.exists() and time.monotonic()<launch_wait:time.sleep(.25)
launch_ref=reference(launch_path);launch_doc=json.loads(checked_path(launch_ref).read_bytes())
assert launch_doc['batch_plan']==batch_ref and launch_doc['absolute_budget_plan']==budget_ref
assert launch_doc['source_manifest']==batch['source_manifest']
launch_available=launch_doc['absolute_budget_start_available_bytes'];stop_available=launch_doc['absolute_budget_stop_available_bytes']
assert type(launch_available) is int and launch_available>=25*1024**3//2
assert stop_available==max(11*1024**3//2,launch_available-7*1024**3)
out=C/'performance_r1662';storage,binding=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,batch_plan=batch_ref,case_id='B',unit=unit,physics_output=str(P),
 samples=1000,period_sec=2,initial_worker_wait_sec=140,storage_reserve_bytes=11*1024**3//2,
 absolute_budget_plan=budget_ref,launch_criteria=launch_ref,launch_available_bytes=launch_available,
 stop_available_bytes=stop_available,absolute_task_growth_budget_bytes=7*1024**3,resource_stop_is_not_hard_byte_ceiling=True,
 filesystem_growth_includes_unrelated_writers=True,storage_stop_file_is_original_shutdown_contract=True,own_unit_only=True,
 affinity_helper=actual_affinity_helper,
 affinity_measurement='bounded read-only all-current-thread masks; descriptive 2s coverage',
 process_bound=64,thread_bound=256,baseline_sampler_has_affinity_measurement=False,
 physical_state_modified=False,event_read_policy='incremental bytes,4MiB per sample,action records only',storage_binding=binding,helper=reference(__file__)))
ROLES=['simulation_validation.graph_process','simulation_validation.a_physics_worker','simulation_validation.perception_process','simulation_validation.prediction_process','simulation_validation.sensor_process','simulation_validation.observation_search_process']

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

started=time.monotonic();seen=False;end_reason='sample_bound';count=0;any_resource_limit=False;max_global_growth=0;min_free=launch_available
with (out/'samples.jsonl').open('x') as log:
 for i in range(1000):
  info=unit_state();base=cgroup_base(info);sample=dict(index=i,at_ns=time.monotonic_ns(),unit_state=info,processes=[],ssd_free_bytes=shutil.disk_usage(C).free)
  sample['global_growth_bytes_since_launch']=max(0,launch_available-sample['ssd_free_bytes'])
  sample['resource_limit_reached']=sample['ssd_free_bytes']<=stop_available
  sample['stop_available_bytes']=stop_available;sample['resource_stop_written']=False
  if sample['resource_limit_reached']:
   storage.validate(out,expected=binding);latest=P/'latest.json';stop=P/'display_stop.json'
   if latest.exists() and not stop.exists() and info.get('ActiveState') in ('active','activating','deactivating'):
    live=json.loads(latest.read_bytes())
    if live.get('mode')=='live_mj_step' and type(live.get('real_mj_step_calls')) is int and live['real_mj_step_calls']>0:
     write_new(stop,dict(run_id=live['run_id'],reason='declared_absolute_storage_budget_stop_line',
      free_bytes=sample['ssd_free_bytes'],stop_available_bytes=stop_available,absolute_budget_plan=budget_ref,
      launch_available_bytes=launch_available,resource_stop_is_not_hard_byte_ceiling=True))
     sample['resource_stop_written']=True
   sample['storage_stop_requested']=stop.exists()
  any_resource_limit=any_resource_limit or sample['resource_limit_reached']
  max_global_growth=max(max_global_growth,sample['global_growth_bytes_since_launch'])
  min_free=min(min_free,sample['ssd_free_bytes'])
  if base is not None:
   pids=set()
   for pf in base.rglob('cgroup.procs'):
    try:pids.update(pf.read_text().split())
    except FileNotFoundError:continue
   sample['owned_pid_count']=len(pids);sample['owned_pid_bound_exceeded']=len(pids)>64
   for value in (sorted(pids,key=int) if len(pids)<=64 else []):
    try:
     proc=Path('/proc')/value;argv=proc.joinpath('cmdline').read_bytes().split(b'\0');role=next((r for r in ROLES if r.encode() in argv),None)
     if role is None or Path(argv[0].decode()).name!='python3':continue
     sample['processes'].append(capture_process(int(value),role))
    except (FileNotFoundError,ProcessLookupError):continue
  f=P/'progress.json'
  if f.exists():sample['physics']=json.loads(f.read_bytes())
  observe_actions();sample['last_action']=last_action;sample['action_event_bytes_observed']=cursor
  seen=seen or bool(sample['processes']);sample['owned_worker_seen']=seen
  log.write(json.dumps(sample,allow_nan=False)+'\n');log.flush();count=i+1
  active=info.get('ActiveState') in ('active','activating','deactivating')
  control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
  if control.get('user_paused') is True:end_reason='explicit_user_pause';break
  if (control.get('resume')!=batch['user_resume'] or control.get('active_resume_authorization')!=batch['continuation']):
   end_reason='superseded_resume';break
  if (Path(case['launch_root'])/'startup_failure.json').exists() and not active:end_reason='owned_launch_failed';break
  if not sample['processes']:
   if seen and not active:end_reason='owned_task_stopped';break
   if not seen and (P/'stepping_finished.json').exists() and not active:end_reason='task_finished_before_worker_sampling';break
   if not seen and time.monotonic()-started>=140:end_reason='initial_worker_wait_bound_no_worker_observed';break
  if i<999:time.sleep(2)
write_new(out/'results.json',dict(schema=1,batch_plan=batch_ref,case_id='B',unit=unit,samples=count,owned_worker_seen=seen,end_reason=end_reason,wall_sec=time.monotonic()-started,physical_steps_executed_by_sampler=0,absolute_budget_plan=budget_ref,launch_criteria=launch_ref,
 launch_available_bytes=launch_available,stop_available_bytes=stop_available,maximum_global_growth_observed_bytes=max_global_growth,
 minimum_available_bytes_observed=min_free,resource_limit_reached=any_resource_limit,resource_stop_is_not_hard_byte_ceiling=True,unit_after=unit_state(),helper=reference(__file__)))
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding);print(json.dumps(dict(output=str(out),samples=count,owned_worker_seen=seen,end_reason=end_reason)))
