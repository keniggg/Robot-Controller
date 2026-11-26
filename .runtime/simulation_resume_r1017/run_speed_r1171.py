import json,sys,time,uuid
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage,run_isolated
from simulation_validation.batch import resources
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());P=C/'link_r1154/experiments/gpu_render_task_r1156/physics';out=C/'main_motion_speed_r1171';manifest=C/'source_manifest_r1170.json';prep=C/'main_motion_prepare_r1168/prepared/prepared.json'
assert json.loads((C/'main_motion_prepare_r1168/results.json').read_bytes())['prepared']
assert json.loads((C/'main_motion_checks_r1167b/results.json').read_bytes())['all_passed']
assert json.loads((C/'simulation_speed_requalification_r1166/results.json').read_bytes())['accepted']
oldargs=json.loads((P/'command.json').read_bytes())['command'];cfg=json.loads((P/'configuration_criteria.json').read_bytes());data=json.loads(prep.read_bytes())
args=['-m','simulation_validation.a_physics_worker','--static-scene',oldargs[oldargs.index('--static-scene')+1],'--static-zip',oldargs[oldargs.index('--static-zip')+1],'--run-id','mujoco-'+uuid.uuid4().hex,'--rounds','1','--round-sim-sec',str(data['required_sim_sec']),'--max-wall-sec','120','--profile','mimic_adjacent_implicit','--opening-m','.05','--qualify-stability','--headless','--mimic-solver-contrast','--feedback-model','sdk_encoder','--main-motion-speed-component',str(prep)]
for flag,name in [('--world-object','world_object'),('--nominal-camera-registration','nominal_camera_registration'),('--measured-camera-configuration','measured_camera_configuration')]:args += [flag,cfg[name]['path']]
s,b=_storage(out,'ssd');out.mkdir();r=resources();assert r['memory']['MemAvailable']>6*1024**3
write_new(out/'criteria.json',dict(plan=reference(C/'simulation_speed_plan_r1164/criteria.json'),preparation=reference(prep),source_manifest=reference(manifest),maximum_entries=1,argv=args,original_path=True,actual_state_checkpoint=True,sdk_feedback=True,physics_and_each_step_checks_unchanged=True,cpus=[8,9],resources=r,storage_binding=b,automatic_retry=False,complete_task_trials=0,lift_tested=False))
began=time.monotonic();iso=run_isolated(out/'physics',manifest,args,cpus=[8,9],timeout_sec=150)
f=out/'physics/worker_results.json';d=json.loads(f.read_bytes()) if f.exists() else {};rows=d.get('rounds',[])
accepted=bool(iso['passed'] and d.get('completed_without_numeric_or_limit_failure') and d.get('stability_qualified') and d.get('trajectory_component_passed') and len(rows)==1 and rows[0]['trajectory_component'].get('action_state')==3)
result=dict(accepted=accepted,isolation=iso,physics=reference(f) if f.exists() else None,source_manifest=reference(manifest),prepared_trajectory_duration_sec=data['duration_sec'],historical_main_duration_sec=191.445085375,trajectory_duration_ratio=191.445085375/data['duration_sec'],wall_sec=time.monotonic()-began,measured_physics_wall_sec=d.get('physics_wall_sec'),total_physical_steps=d.get('total_physical_steps'),termination=rows[0].get('termination') if rows else None,stability_measurements=rows[0].get('stability_measurements') if rows else None,complete_task_trials=0,full_task_success=False,lift_tested=False)
write_new(out/'results.json',result);s.validate(out,expected=b);print(json.dumps(result));raise SystemExit(0 if accepted else 2)
