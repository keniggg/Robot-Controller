import json,sys,time,shutil
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.sensor_fault import validate
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'transient_depth_speed_plan_r1181';s,b=_storage(out,'ssd');out.mkdir()
old=C/'transient_depth_plan_r912/fault.json';cfg=json.loads(old.read_bytes());cfg['active_until_frame']=450;validate(cfg);write_new(out/'fault.json',cfg)
reports={}
for n in ['r1177_observation_failure.md','r1177_affinity_observation.md','r1177_affinity_observation_data.json','r1177_finalization.md']:
 p=Path('/tmp')/n
 if p.exists():shutil.copyfile(p,out/n);reports[n]=reference(out/n)
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),authorization=reference(C/'simulation_speed_plan_r1164/authorization.json'),previous_runtime=reference(C/'runtime_review_r1178/results.json'),source_manifest=reference(C/'source_manifest_r1170.json'),previous_fault=reference(old),fault=reference(out/'fault.json'),only_new_factor=dict(field='active_until_frame',before=900,after=450),camera_hz=15.,schedule_seconds_approx=dict(before=60.,after=30.),purpose='finite positive logic-chain control: initial sensor stress triggers original supplemental decision; fixed capture window ends before nominal view arrival; persistent depth-stress rejection retained as negative outcome',schedule_depends_only_on_capture_index=True,algorithm_phase_or_object_truth_not_used=True,source_runtime_unchanged=True,physical_model_speed_geometry_and_check_thresholds_unchanged=True,maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,lift_tested=False,hardware_connected=False,controls=['same actual frame original versus injected depth','prefix frames unchanged','inactive suffix equals original sensor depth including pre-existing holes'],reports=reports,storage_binding=b))
s.validate(out,expected=b);print(str(out))
