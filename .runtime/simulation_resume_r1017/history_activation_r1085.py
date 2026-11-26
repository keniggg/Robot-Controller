import json,subprocess,sys,time,uuid,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.gpu_session_service import ROOT,launch,unit_info
from simulation_validation.batch import resources
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z');o=C/'render_phase_history_r1085';storage,binding=_storage(o,'ssd');o.mkdir();(o/'experiments').mkdir();(o/'experiments/probe').mkdir();physics=o/'experiments/probe/physics'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert json.loads((C/'render_phase_trace_checks_r1084/results.json').read_bytes())['all_passed']
manifest=C/'source_manifest_r1084.json'
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
unit='simulation-render-data-r1085.service';assert unit_info(unit).get('ActiveState') not in ('active','activating','deactivating')
kit=C/'windows_render_package_r647/kit';files=json.loads((kit/'render-kit.json').read_bytes())['files']
for n,h in files.items():assert reference(W/'simulation_validation'/('render_wire_v2.py' if n=='render_wire.py' else n))['sha256']==h
script=W/'.runtime/simulation_resume_r1017/history_trace_probe_r1081.py';raw=script.read_bytes();(o/'probe.py').write_bytes(raw)
session=dict(schema=1,kind='isolated_windows_rgbd_render',purpose='historical_optical_qualification',session_id='render-'+uuid.uuid4().hex,cpu_fallback=False,physics_owner='Ubuntu',max_frames=40,lifetime_sec=300.,physics_output=str(physics),worker_files=files,source_manifest=reference(manifest),complete_task_trials=0,physical_steps=0,automatic_retry=False)
write_new(o/'session.json',session)
write_new(o/'criteria.json',dict(plan=reference(C/'render_phase_trace_plan_r1080/criteria.json'),checks=reference(C/'render_phase_trace_checks_r1084/results.json'),resume=reference(C/'resume_r1083/authorization.json'),source_manifest=reference(manifest),probe=reference(o/'probe.py'),maximum_sessions=1,max_frames=40,physical_steps=0,complete_task_trials=0,windows_sources_unchanged=True,first_budget_sec=120,warm_budget_sec=2,socket_timeout_sec=5.,post_producer_worker_finished_grace_sec=5.,resources=resources(),ssd_free_bytes=shutil.disk_usage(C).free,storage_binding=binding))
command=['/usr/bin/python3','-B','-m','simulation_validation.render_broker','run','--session',str(o/'session.json'),'--access',str(ROOT/'access/access.json'),'--bundle',str(kit),'--output',str(o/'broker'),'--http-phase-trace']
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
 else:raise TimeoutError('new historical render worker not ready within finite registration wait; no replay or retry')
 result=run_isolated(physics,manifest,[str(script),'--session',str(o/'session.json'),'--output',str(physics)],cpus=[4,5],timeout_sec=220)
 # After producer sealing only, allow the unchanged worker to observe finished
 # before stopping the data server; this does not extend any frame deadline.
 terminal=o/'broker/http_phase_trace.jsonl';until=time.monotonic()+5.
 while time.monotonic()<until:
  if terminal.exists():
   lines=terminal.read_bytes().splitlines()
   try:last=json.loads(lines[-1]) if lines else {}
   except (ValueError,IndexError):last={}
   if last.get('route')=='/next' and last.get('phase')=='request_end' and 'frame_index' not in last:break
  time.sleep(.02)
except BaseException as exc:failure=dict(type=type(exc).__name__,message=str(exc))
finally:
 cleanup_errors=[];stop=None;before={};after={}
 try:
  before=unit_info(unit)
  if before.get('ActiveState') in ('active','activating','deactivating'):
   if str(o/'session.json') not in before.get('ExecStart',''):raise RuntimeError('owned render activation binding differs; do not stop')
   p=subprocess.run(['systemctl','--user','stop',unit],capture_output=True,text=True,timeout=20);stop=dict(returncode=p.returncode,stderr=p.stderr)
   if p.returncode:cleanup_errors.append(dict(phase='stop',returncode=p.returncode))
 except BaseException as exc:cleanup_errors.append(dict(phase='stop',type=type(exc).__name__,message=str(exc)))
 try:after=unit_info(unit)
 except BaseException as exc:cleanup_errors.append(dict(phase='after_status',type=type(exc).__name__,message=str(exc)))
 cleanup_complete=not cleanup_errors and after.get('ActiveState') in ('inactive','failed')
 def report_value(path):
  if not path.exists():return {}
  try:return json.loads(path.read_bytes())
  except Exception as exc:cleanup_errors.append(dict(phase='report_read',file=path.name,type=type(exc).__name__));return {}
 report=physics/'history_trace_probe_results.json';d=report_value(report)
 trace=o/'broker/http_phase_trace_status.json';t=report_value(trace)
 broker=o/'broker/results.json';br=report_value(broker)
 cleanup_complete=cleanup_complete and not cleanup_errors
 accepted=bool(result.get('passed') and d.get('transport_probe_passed') and d.get('frames')==40 and t.get('complete') and br.get('frames_received')==40 and not br.get('failed') and failure is None and cleanup_complete)
 write_new(o/'results.json',dict(transport_diagnostic_passed=accepted,isolation=result,probe=reference(report) if report.exists() else None,trace_status=reference(trace) if trace.exists() else None,broker_results=reference(broker) if broker.exists() else None,failure=failure,frames=d.get('frames'),broker_frames=br.get('frames_received'),trace_complete=t.get('complete'),broker_stop=stop,broker_after=after,cleanup_errors=cleanup_errors,cleanup_complete=cleanup_complete,physical_steps=0,complete_task_trials=0,simulation_phase_success=False,storage_binding=binding));(o/'helper.py').write_bytes(Path(__file__).read_bytes());storage.validate(o,expected=binding)
print(json.dumps(dict(transport_diagnostic_passed=accepted,frames=d.get('frames'),broker_frames=br.get('frames_received'),trace_complete=t.get('complete'),failure=failure,session_id=session['session_id'])),flush=True)
raise SystemExit(0 if accepted else 2)
