import json,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'runtime_plan_r1183';s,b=_storage(out,'ssd')
for rel in ['main_motion_speed_r1171/results.json','simulation_speed_requalification_r1166/results.json']:assert json.loads((C/rel).read_bytes())['accepted']
assert json.loads((C/'transient_depth_checks_r1182/results.json').read_bytes())['all_passed']
assert json.loads((C/'runtime_review_r1178/results.json').read_bytes())['cleanup_complete']
manifest=C/'source_manifest_r1170.json'
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
out.mkdir();write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),authorization=reference(C/'simulation_speed_plan_r1164/authorization.json'),previous_run=reference(C/'runtime_review_r1178/results.json'),source_manifest=reference(manifest),only_new_factor=dict(field='sensor_fault.active_until_frame',before=900,after=450),fault_plan=reference(C/'transient_depth_speed_plan_r1181/criteria.json'),boundary_checks=reference(C/'transient_depth_checks_r1182/results.json'),paired_depth_diagnostic=reference(C/'paired_depth_r1180b/results.json'),source_runtime_unchanged=True,source_runtime_speed_and_model_unchanged=True,geometry_and_all_original_acceptance_checks_unchanged=True,speed_parameters=reference(C/'simulation_speed_parameters_r1165/derived_parameters.json'),speed_component=reference(C/'main_motion_speed_r1171/results.json'),qualification=reference(C/'simulation_speed_requalification_r1166/results.json'),maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,stop_on_first_failure=True,purpose='one accelerated unknown-object supplemental-view through loaded closure with finite initial sensor stress',original_persistent_stress_failure_retained=True,selected_view_must_be_recorded=True,clean_sensor_does_not_grant_qualification=True,algorithm_phase_or_truth_not_used_by_fault=True,production_source_read_only=True,hardware_connected=False,lift_tested=False,task_clock='physics',simulated_horizon_sec=360,outer_wall_sec=1700,closing_reserve_sec=60,real_time_performance_accepted=False,launch_helper=reference(W/'.runtime/simulation_resume_r1017/launch_r1184.py'),review_helper=reference(W/'.runtime/simulation_resume_r1017/review_r1188.py'),storage_binding=b))
s.validate(out,expected=b);print(str(out))
