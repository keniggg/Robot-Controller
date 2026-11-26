"""One fresh R5 history qualification, only after an explicit Windows review receipt."""
import argparse,importlib.util,json,subprocess,sys,time,uuid
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.gpu_session_service import launch,unit_info,ROOT
from simulation_validation.render_wire_v2 import validate_renderer
from simulation_validation.render_qualification import require_sensor_qualified
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
p=argparse.ArgumentParser();p.add_argument('--windows-receipt',type=Path,required=True);args=p.parse_args()
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert json.loads((C/'render_functional_policy_r1230/criteria.json').read_bytes())['max_history_sessions']==1
kit=C/'windows_render_package_r1232/kit';descriptor=json.loads((kit/'render-kit.json').read_bytes());receipt=json.loads(args.windows_receipt.read_bytes())
assert receipt['reviewed'] is True and receipt['old_r4_exited'] is True and receipt['files']==descriptor['files']
assert receipt['bundle_sha256']==descriptor['bundle_sha256'] and type(receipt['worker_pid']) is int and receipt['worker_pid']>0
assert json.loads((C/'render_functional_checks_r1231/results.json').read_bytes())['all_passed']
manifest=C/'source_manifest_r1231.json'
for path,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(path)['sha256']==h,path
out=C/'render_activation_r1235';storage,binding=_storage(out,'ssd');out.mkdir();physics=out/'experiments/history/physics';physics.parent.mkdir(parents=True)
inputs=C/'render_states_r874/historical_inputs.json';assert json.loads((C/'render_states_r874/results.json').read_bytes())['all_passed']
review_unit='simulation-render-kit-r1233.service';info=unit_info(review_unit)
if info.get('ActiveState') in ('active','activating'):
 assert 'simulation_validation.render_kit_delivery' in info['ExecStart'] and str(kit) in info['ExecStart'] and str(C/'render_kit_delivery_r1233') in info['ExecStart']
 proc=subprocess.run(['systemctl','--user','stop',review_unit],capture_output=True,text=True,timeout=20)
 write_new(out/'review_delivery_stop.json',dict(before=info,returncode=proc.returncode,stderr=proc.stderr,after=unit_info(review_unit)));assert proc.returncode==0
session=dict(schema=1,kind='isolated_windows_rgbd_render',purpose='historical_optical_qualification',session_id='render-'+uuid.uuid4().hex,cpu_fallback=False,physics_owner='Ubuntu',max_frames=120,lifetime_sec=360.,physics_output=str(physics),worker_files=descriptor['files'],source_manifest=reference(manifest),historical_inputs=reference(inputs),prior_images_available=False,storage_binding=binding,windows_local_review_receipt=reference(args.windows_receipt),automatic_task_launch=False,complete_task_trials=0,lift_tested=False)
write_new(out/'session.json',session);unit='simulation-render-data-r1235.service';assert unit_info(unit).get('ActiveState') not in ('active','activating','deactivating')
command=['/usr/bin/python3','-B','-m','simulation_validation.render_broker','run','--session',str(out/'session.json'),'--access',str(ROOT/'access/access.json'),'--bundle',str(kit),'--output',str(out/'broker'),'--http-phase-trace']
write_new(out/'startup_receipt.json',launch(unit,command,390.));(out/'helper.py').write_bytes(Path(__file__).read_bytes());failure=None;accepted=False
try:
 until=time.monotonic()+55
 while time.monotonic()<until:
  f=out/'broker/worker_status.json';status=json.loads(f.read_bytes()) if f.exists() else {}
  if status.get('status')=='ready' and status.get('session_id')==session['session_id'] and 0<=time.monotonic_ns()-status.get('received_monotonic_ns',0)<6_000_000_000:break
  time.sleep(.5)
 else:raise RuntimeError('fresh R5 registration absent; no retry')
 reg=json.loads((out/'broker/worker_registration.json').read_bytes());assert reg['files']==descriptor['files'];validate_renderer(reg['renderer'])
 write_new(out/'actual_worker.json',dict(registration=reference(out/'broker/worker_registration.json'),status=status));print('R5 actual registration accepted; 120 historical states, zero physics',flush=True)
 iso=run_isolated(physics,manifest,['-m','simulation_validation.render_history','--inputs',str(inputs),'--render-session',str(out/'session.json')],cpus=[4,5,6,7],timeout_sec=240)
 write_new(out/'isolation_receipt.json',iso);assert iso['passed']
 result=json.loads((physics/'history_results.json').read_bytes());scene=json.loads((C/'render_states_r874/baseline/scene/manifest.json').read_bytes())
 require_sensor_qualified(dict(purpose='complete_closure_task',qualification=reference(physics/'history_results.json'),worker_files=descriptor['files']),scene)
 accepted=True
except BaseException as exc:
 failure=dict(type=type(exc).__name__,message=str(exc));raise
finally:
 helper=W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py';assert reference(helper)['sha256']=='779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'
 spec=importlib.util.spec_from_file_location('owned_stop',helper);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
 stop=mod.stop_render_owned(unit,out/'session.json',out/'broker',timeout_sec=8.);write_new(out/'owned_stop.json',stop)
 write_new(out/'results.json',dict(sensor_integrity_passed=accepted,failure=failure,owned_stop=reference(out/'owned_stop.json'),cleanup_complete=stop['complete'],physical_steps=0,complete_task_trials=0,lift_tested=False,real_time_acceptance_separate=True))
 storage.validate(out,expected=binding)
