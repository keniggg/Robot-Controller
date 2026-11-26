import hashlib,json,subprocess,sys,time,uuid
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.gpu_session_service import ROOT,launch,unit_info
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'render_cold_r1030';storage,binding=_storage(o,'ssd');o.mkdir();(o/'experiments').mkdir();(o/'experiments/first_frame').mkdir();physics=o/'experiments/first_frame/physics'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert json.loads((C/'scene_connection_checks_r1029/results.json').read_bytes())['all_passed']
unit='simulation-render-data-r1030.service';assert unit_info(unit).get('ActiveState') not in ('active','activating','deactivating')
script=W/'.runtime/simulation_resume_r1017/cold_scene_probe.py';raw=script.read_bytes();assert hashlib.sha256(raw).hexdigest()=='ee2b33e9f35f447856612ba2f9fa2414833530b4455f689267074019246a9719';(o/'probe.py').write_bytes(raw)
kit=C/'windows_render_package_r647/kit';files=json.loads((kit/'render-kit.json').read_bytes())['files']
for n,h in files.items():assert reference(W/'simulation_validation'/('render_wire_v2.py' if n=='render_wire.py' else n))['sha256']==h
session=dict(schema=1,kind='isolated_windows_rgbd_render',purpose='historical_optical_qualification',session_id='render-'+uuid.uuid4().hex,cpu_fallback=False,physics_owner='Ubuntu',max_frames=1,lifetime_sec=300.,physics_output=str(physics),worker_files=files,source_manifest=reference(C/'source_manifest_r1029.json'),complete_task_trials=0,physical_steps=0,automatic_retry=False)
write_new(o/'session.json',session)
write_new(o/'criteria.json',dict(plan=reference(C/'scene_connection_plan_r1028/criteria.json'),checks=reference(C/'scene_connection_checks_r1029/results.json'),prior_windows_report=dict(session_id='render-d79b55e928f14207b23718c622369bee',failure='RemoteDisconnected: Remote end closed connection without response',frames=0,wall_sec=38.125,source='user-supplied Windows Codex read-only receipt'),input_request=reference(C/'link_r1023/experiments/gpu_render_task_r1025/physics/render_channel/000000/request.json'),probe=reference(o/'probe.py'),maximum_frames=1,physical_steps=0,storage_binding=binding))
command=['/usr/bin/python3','-B','-m','simulation_validation.render_broker','run','--session',str(o/'session.json'),'--access',str(ROOT/'access/access.json'),'--bundle',str(kit),'--output',str(o/'broker')]
write_new(o/'broker_start.json',launch(unit,command,330))
result={};failure=None
try:
 until=time.monotonic()+60
 while time.monotonic()<until:
  p=o/'broker/worker_status.json'
  if p.exists():
   d=json.loads(p.read_bytes())
   if d.get('session_id')==session['session_id'] and d.get('status')=='ready' and 0<=time.monotonic_ns()-d.get('received_monotonic_ns',0)<6_000_000_000:break
  time.sleep(.25)
 else:raise TimeoutError('single historical render worker not ready; no probe or retry')
 prefix="import sys;sys.argv="+repr(['historical-probe','--session',str(o/'session.json'),'--output',str(physics)])+'\n'
 result=run_isolated(physics,C/'source_manifest_r1029.json',['-c',prefix+raw.decode()],cpus=[4,5],timeout_sec=180)
 report=physics/'cold_scene_probe_results.json';d=json.loads(report.read_bytes()) if report.exists() else {}
 result=dict(isolation=result,probe=reference(report) if report.exists() else None,one_frame_delivered=bool(result['passed'] and d.get('frames')==1 and d.get('failure') is None and d.get('source_fields_unchanged') and d.get('physical_steps')==0 and d.get('blocked_step_attempts')==0))
except BaseException as exc:failure=dict(type=type(exc).__name__,message=str(exc));raise
finally:
 before=unit_info(unit);stop=None
 if before.get('ActiveState') in ('active','activating','deactivating'):
  assert str(o/'session.json') in before.get('ExecStart','');p=subprocess.run(['systemctl','--user','stop',unit],capture_output=True,text=True,timeout=20);stop=dict(returncode=p.returncode,stderr=p.stderr)
 write_new(o/'results.json',dict(result=result,failure=failure,broker_stop=stop,broker_after=unit_info(unit),physical_steps=0,complete_task_trials=0,storage_binding=binding));(o/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(o,expected=binding)
print(json.dumps(dict(one_frame_delivered=result.get('one_frame_delivered'),failure=failure,session_id=session['session_id'])))
