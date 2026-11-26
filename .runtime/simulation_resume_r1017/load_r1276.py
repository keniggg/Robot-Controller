import json,os,sys,time,subprocess,shutil
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'runtime_load_r1276';storage,binding=_storage(out,'ssd');out.mkdir()
unit='simulation-gpu-render-task-r1274.service';cg=subprocess.check_output(['systemctl','--user','show',unit,'--property=ControlGroup','--value'],text=True).strip();assert cg.endswith('/'+unit)
base=Path('/sys/fs/cgroup/systemd')/cg.lstrip('/')
if not base.is_dir():base=Path('/sys/fs/cgroup')/cg.lstrip('/')
assert base.is_dir()
write_new(out/'criteria.json',dict(unit=unit,cgroup=cg,samples=850,period_sec=2,storage_reserve_bytes=1073741824,storage_stop_file_is_original_shutdown_contract=True,own_unit_only=True,physical_state_modified=False,storage_binding=binding))
with (out/'samples.jsonl').open('x') as log:
 for i in range(850):
  sample=dict(index=i,at_ns=time.monotonic_ns(),processes=[])
  sample['ssd_free_bytes']=shutil.disk_usage(C).free
  if sample['ssd_free_bytes']<1073741824:
   physics=C/'link_r1272/experiments/gpu_render_task_r1274/physics'
   latest=physics/'latest.json';stop=physics/'display_stop.json'
   if latest.exists() and not stop.exists():
    live=json.loads(latest.read_bytes())
    if live.get('mode')=='live_mj_step':write_new(stop,dict(run_id=live['run_id'],reason='declared_storage_reserve_reached',free_bytes=sample['ssd_free_bytes'],reserve_bytes=1073741824))
   sample['storage_stop_requested']=stop.exists()
  for pf in base.rglob('cgroup.procs'):
   for v in pf.read_text().split():
    try:
     proc=Path('/proc')/v;args=proc.joinpath('cmdline').read_bytes().split(b'\0')
     role='other_owned'
     for wanted in ['simulation_validation.graph_process','simulation_validation.a_physics_worker','simulation_validation.perception_process','simulation_validation.prediction_process','simulation_validation.sensor_process']:
      if wanted.encode() in args:role=wanted
     if role=='other_owned':continue
     name=Path(args[0].decode()).name
     if name!='python3':continue
     threads=[]
     for t in proc.joinpath('task').iterdir():
      fields=t.joinpath('stat').read_text().rsplit(')',1)[1].split()
      threads.append(dict(tid=int(t.name),cpu_ticks=int(fields[11])+int(fields[12]),state=fields[0],schedstat=t.joinpath('schedstat').read_text().strip()))
     sample['processes'].append(dict(pid=int(v),role=role,threads=threads))
    except (FileNotFoundError,ProcessLookupError):pass
  p=C/'link_r1272/experiments/gpu_render_task_r1274/physics/progress.json'
  if p.exists():sample['physics']=json.loads(p.read_text())
  p=C/'link_r1272/experiments/gpu_render_task_r1274/physics/production_graph/virtual_execution/events.jsonl'
  if p.exists():
   relevant=[x for x in map(json.loads,p.read_text().splitlines()) if x.get('event') in ('action_accepted','action_terminal')]
   sample['last_action']=relevant[-1] if relevant else None
  log.write(json.dumps(sample)+'\n');log.flush()
  if not sample['processes']:break
  if i<849:time.sleep(2)
(out/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(out,expected=binding);print('owned task load samples saved')
