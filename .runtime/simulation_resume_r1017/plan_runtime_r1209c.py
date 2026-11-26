import json,sys,time
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'runtime_plan_r1209c';manifest=C/'source_manifest_r1207c.json'
checks=reference(C/'arm_write_barrier_checks_r1207c/results.json');fixture=reference(C/'arm_write_barrier_fixture_r1208/results.json')
assert json.loads(Path(checks['path']).read_bytes())['all_passed']
assert json.loads(Path(fixture['path']).read_bytes())['all_passed']
assert json.loads((C/'runtime_review_r1202/results.json').read_bytes())['cleanup_complete']
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
qref=reference(C/'simulation_speed_requalification_r1194/qualification/qualification.json');q=json.loads(Path(qref['path']).read_bytes());assert len(q['binding']['sources'])==43
for p,h in q['binding']['sources'].items():assert reference(p)['sha256']==h,p
s,b=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),previous_run=reference(C/'runtime_review_r1202/results.json'),source_manifest=reference(manifest),
 candidate_plan=reference(C/'arm_write_barrier_plan_r1206/criteria.json'),candidate_checks=checks,candidate_native_fixture=fixture,
 only_new_factor='bounded ARM-lifecycle scheduling of uncommitted identical stationary SDK keepalives; new finite drain waits for real subscribers',
 original_arm_callable_and_native_predicates_unchanged=True,source_message_bytes_and_timestamps_unchanged=True,original_deadlines_and_starts_unchanged=True,
 production_source_read_only=True,physical_model_and_per_step_checks_unchanged=True,
 speed_parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),speed_component=reference(C/'main_motion_speed_r1196/results.json'),
 qualification=qref,qualification_reexecuted=False,qualification_sources_unchanged=43,
 fault_configuration=reference(C/'transient_depth_speed_plan_r1181/fault.json'),fault_checks=reference(C/'transient_depth_checks_r1182/results.json'),
 maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,stop_on_first_failure=True,
 purpose='one 2x unknown-object supplemental-view through loaded closure with finite ARM keepalive handoff candidate',
 task_clock='physics',simulated_horizon_sec=360,outer_wall_sec=1700,closing_reserve_sec=60,
 hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,
 launch_helper=reference(W/'.runtime/simulation_resume_r1017/launch_r1210b.py'),review_helper=reference(W/'.runtime/simulation_resume_r1017/review_r1214b.py'),storage_binding=b))
write_new(out/'predecessor_launch_failure.json',dict(previous_plan=reference(C/'runtime_plan_r1209/criteria.json'),previous_helper=reference(W/'.runtime/simulation_resume_r1017/launch_r1210.py'),error="KeyError: 'plan'",line=97,physical_steps=0,data_sessions_created=False,task_started=False,correction='resolve plan through hash-bound retained_results; no simulation source or test outcomes changed'))
s.validate(out,expected=b);print(str(out))
