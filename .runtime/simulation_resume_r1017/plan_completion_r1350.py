import json,sys,time,collections
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
# Isolated completion-poll correction; accepted1281 evidence is retained unchanged.
# --case selects one already declared case; this helper never loops/retries cases.
import argparse
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
args_parser=argparse.ArgumentParser(description='One explicitly selected, predeclared supplemental-to-closure case')
args_parser.add_argument('--case',choices=('A','B','C'),required=True)
args=args_parser.parse_args()
batch_plan_ref=reference(C/'complete_batch_plan_r1344/criteria.json')
batch_plan=json.loads(checked_path(batch_plan_ref).read_bytes())
resume_ref=reference(C/'resume_r1370/authorization.json')
manifest=C/'source_manifest_r1341.json'
assert batch_plan['schema']==1 and batch_plan['source_manifest']==reference(manifest)
assert batch_plan['user_resume']==resume_ref and batch_plan['maximum_complete_task_entries']==3
assert batch_plan['automatic_retry'] is False and batch_plan['manual_case_launch_only'] is True
assert batch_plan['stop_on_infrastructure_failure'] is True and batch_plan['continue_on_declared_algorithm_rejection'] is True
batch_cases=batch_plan['cases']
assert isinstance(batch_cases,list) and len(batch_cases)==3
assert [r['case_id'] for r in batch_cases]==['A','B','C']
declared_case=next(r for r in batch_cases if r['case_id']==args.case)
case_id=declared_case['case_id']
expected_numbers={'A':(1345,1346,1347,1348,1349,1350),'B':(1353,1354,1355,1356,1357,1358),'C':(1361,1362,1363,1364,1365,1366)}
number_root,number_link,number_render,number_task,number_review,number_plan=expected_numbers[case_id]
expected_paths=dict(launch_root=str(C/('gpu_render_task_r'+str(number_root))),
    link_root=str(C/('link_r'+str(number_link))),render_root=str(C/('render_task_r'+str(number_render))),
    task_name='gpu_render_task_r'+str(number_task),task_unit='simulation-gpu-render-task-r'+str(number_task)+'.service',
    render_unit='simulation-render-data-r'+str(number_render)+'.service',
    review_output=str(C/('runtime_review_r'+str(number_review))),
    runtime_plan=str(C/('runtime_plan_r'+str(number_plan))/'criteria.json'),
    review_helper=str(W/'.runtime/simulation_resume_r1017/review_completion_r1349.py'))
for key,value in expected_paths.items():assert declared_case[key]==value,(key,declared_case[key])
root=Path(declared_case['launch_root']);link=Path(declared_case['link_root']);render=Path(declared_case['render_root'])
name=declared_case['task_name'];unit=declared_case['task_unit'];render_unit=declared_case['render_unit']
runtime_plan_path=Path(declared_case['runtime_plan']);review_output=Path(declared_case['review_output'])
review_helper=Path(declared_case['review_helper'])
initial_scene_path=checked_path(declared_case['initial_scene']);world_object_path=checked_path(declared_case['world_object'])
assert declared_case['world_object']==reference(C/'rectangular_box_r873/box/world.json')
initial_scene=json.loads(initial_scene_path.read_bytes())
assert initial_scene.get('center_and_visibility_preflight_passed') is True
assert initial_scene.get('grasp_executed') is False and type(initial_scene.get('real_mj_step_calls')) is int and initial_scene['real_mj_step_calls']==0
assert initial_scene.get('world_object_configuration')==declared_case['world_object']
if case_id=='A':
    assert declared_case['initial_scene']==reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json')
    assert declared_case.get('geometry_preflight') is None
else:
    checked_path(declared_case['geometry_preflight'])
    accepted_a=json.loads((C/'runtime_review_r1349/results.json').read_bytes())
    assert accepted_a.get('simulation_phase_success') is True and accepted_a.get('cleanup_complete') is True
    assert accepted_a.get('review_error') is None and accepted_a.get('source_manifest')==reference(manifest)
    assert len(accepted_a.get('checks',{}))==29 and all(v is True for v in accepted_a['checks'].values())
previous_review_ref=reference(Path(declared_case['previous_review']))
previous_review_path=checked_path(previous_review_ref)
expected_previous=C/({'A':'runtime_review_r1335','B':'runtime_review_r1349','C':'runtime_review_r1357'}[case_id])/'results.json'
assert previous_review_path==expected_previous
previous_review_doc=json.loads(previous_review_path.read_bytes())
assert previous_review_doc.get('cleanup_complete') is True and previous_review_doc.get('review_error') is None
# Algorithm decisions and infrastructure outcomes are reviewed by the sole runtime owner.
# This helper does not loop or advance automatically to C.

def current_control():
    control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
    assert {'user_paused','resume','new_user_deadline','timed_pause_request'}<=set(control)
    assert control.get('user_paused') is False and control.get('resume')==resume_ref
    assert control.get('new_user_deadline') is None and control.get('timed_pause_request') is None
    return control
current_control()
# Bind the new correction independently of retained endpoint/finger evidence.
retained_endpoint_source_ref=reference(C/'source_manifest_r1281.json')
retained_endpoint_sources=json.loads(checked_path(retained_endpoint_source_ref).read_bytes())['canonical_source_sha256']
completion_source_manifest_ref=reference(manifest)
completion_sources=json.loads(checked_path(completion_source_manifest_ref).read_bytes())['canonical_source_sha256']
completion_plan_ref=reference(C/'completion_source_poll_plan_r1340/criteria.json')
completion_checks_ref=reference(C/'completion_source_poll_checks_r1342/results.json')
completion_plan=json.loads(checked_path(completion_plan_ref).read_bytes())
completion_checks=json.loads(checked_path(completion_checks_ref).read_bytes())
completion_criteria=json.loads((C/'completion_source_poll_checks_r1342/criteria.json').read_bytes())
completion_changed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
completion_added={str(W/'simulation_validation'/n) for n in ('completion_source_poll.py','test_completion_source_poll.py')}
assert completion_plan['previous_manifest']==retained_endpoint_source_ref
assert completion_plan['optional_flag']=='completion_source_poll_candidate' and completion_plan['default_enabled'] is False
assert completion_plan['maximum_complete_task_entries']==3 and completion_plan['maximum_correction_repeat_entries']==1
assert completion_plan['nonrenewed_real_resource_sec']==30. and completion_plan['original_source_deadline_sec']==.5
assert completion_plan['automatic_retry'] is False
assert set(completion_plan['changed_sources'])==completion_changed and set(completion_plan['added_sources'])==completion_added
assert set(retained_endpoint_sources)<=set(completion_sources)
assert set(completion_sources)-set(retained_endpoint_sources)==completion_added
assert {p for p,h in retained_endpoint_sources.items() if completion_sources[p]!=h}==completion_changed
for path in completion_changed:
    archived=C/'completion_source_poll_plan_r1340/before'/Path(path).name
    assert reference(archived)['sha256']==retained_endpoint_sources[path]
for proposed in completion_plan['proposed_files']:
    path=proposed['target']
    assert proposed['previous_sha256']==retained_endpoint_sources.get(path)
    assert reference(checked_path(proposed['proposal']))['sha256']==completion_sources[path]==reference(path)['sha256']
assert completion_checks['all_passed'] is True and completion_checks['exact_collected_test_coverage'] is True
assert completion_checks['source_manifest']==completion_source_manifest_ref and completion_checks['plan']==completion_plan_ref
assert completion_checks['total_cases']==completion_checks['expected_total_cases']>523
assert completion_criteria['source_manifest']==completion_source_manifest_ref and completion_criteria['previous_manifest']==retained_endpoint_source_ref
assert completion_criteria['plan']==completion_plan_ref
assert set(completion_criteria['changed_sources'])==completion_changed and set(completion_criteria['added_sources'])==completion_added
assert batch_plan['completion_source_poll_plan']==completion_plan_ref
assert batch_plan['completion_source_poll_checks']==completion_checks_ref
assert batch_plan['retained_endpoint_source_manifest']==retained_endpoint_source_ref
assert batch_plan['completion_source_poll_candidate'] is True and batch_plan['maximum_correction_repeat_entries']==1
if case_id=='A':
    assert previous_review_ref==completion_plan['previous_failed_task_review']
    assert previous_review_doc.get('simulation_phase_success') is False
    previous_result=previous_review_doc.get('original_task_result')
    assert isinstance(previous_result,dict) and previous_result.get('success') is False
    assert 'PHYSICAL_COMPLETION_' in str(previous_result.get('message',''))
out=runtime_plan_path.parent;checks_ref=reference(C/'gripper_clock_checks_r1248/results.json');checks=json.loads(checked_path(checks_ref).read_bytes())
assert checks['all_passed'] and checks['total_cases']>0 and checks['exact_collected_test_coverage']
assert checks['source_manifest']==reference(C/'source_manifest_r1248.json')
assert previous_review_doc['cleanup_complete']
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
qref=reference(C/'simulation_speed_requalification_r1194/qualification/qualification.json');q=json.loads(checked_path(qref).read_bytes());assert len(q['binding']['sources'])==43
for p,h in q['binding']['sources'].items():assert reference(p)['sha256']==h,p
paths=sorted(set(x.resolve() for x in (C/'quiesce_idle_drain_checks_r1219b').glob('group_*/testdata/*/typed_native/results.json')));assert len(paths)==25
cases=[]
for p in paths:
 d=json.loads(p.read_bytes());assert d['mj_steps']==0 and d['physics_passed'] is False and d['historical_raw_arm_replay'] is False
 cases.append(dict(result=reference(p),outcome=d['outcome'],negative_control=d.get('negative_control'),physical_steps=0))
counts=collections.Counter(x['outcome'] for x in cases)
assert counts['expected_original_quiesce_rejection_after_successful_native_quiesce']==1
assert counts['candidate_original_callback_drain_and_bind_next_goal_passed']==1
hist=json.loads((C/'render_activation_r1235/results.json').read_bytes());assert hist['sensor_integrity_passed'] and hist['cleanup_complete']
history=json.loads((C/'render_activation_r1235/experiments/history/physics/history_results.json').read_bytes());assert history['frames']==120 and history['sensor_contract_passed'] and history['all_state_bytes_unchanged'] and history['all_source_stamps_unchanged']
policy_ref=reference(C/'finger_policy_plan_r1262/criteria.json')
policy_checks_ref=reference(C/'finger_policy_checks_r1264b/results.json')
controls_plan_ref=reference(C/'finger_policy_controls_plan_r1265/criteria.json')
controls_ref=reference(C/'finger_policy_controls_r1266/results.json')
controls_sealing_ref=reference(C/'finger_policy_controls_r1266/sealing_receipt.json')
diagnostic_sealing_ref=reference(C/'finger_response_r1261/sealing_receipt.json')
pc=json.loads(checked_path(policy_checks_ref).read_bytes())
fc=json.loads(checked_path(controls_ref).read_bytes())
assert pc['all_passed'] and pc['exact_collected_test_coverage'] and pc['total_cases']==438
assert pc['source_manifest']==reference(C/'source_manifest_r1263.json') and pc['plan']==policy_ref
assert fc['diagnostic_complete'] and fc['baseline_reproduced'] and fc['physical_control_expectations_met']
assert fc['total_physical_steps']==4000 and len(fc['cases'])==4 and fc['criteria']==controls_plan_ref
for sealing_ref,result_ref,count in ((controls_sealing_ref,controls_ref,4),
        (diagnostic_sealing_ref,reference(C/'finger_response_r1261/results.json'),3)):
    sealing=json.loads(checked_path(sealing_ref).read_bytes())
    assert sealing['all_cases_passed'] and sealing['original_results']==result_ref and len(sealing['cases'])==count
    assert sealing['new_mj_step_calls']==0 and sealing['physical_trial_repeated'] is False
controls_iso=json.loads((C/'finger_policy_controls_r1266/isolation_result.json').read_bytes())
assert controls_iso['passed'] and controls_iso['source_manifest_sha256']==reference(C/'source_manifest_r1263.json')['sha256']
endpoint_plan_ref=reference(C/'endpoint_exit_plan_r1280/criteria.json')
endpoint_checks_ref=reference(C/'endpoint_exit_checks_r1282/results.json')
ec=json.loads(checked_path(endpoint_checks_ref).read_bytes())
assert ec['all_passed'] and ec['exact_collected_test_coverage'] and ec['total_cases']==ec['expected_total_cases']==523
assert ec['source_manifest']==retained_endpoint_source_ref and ec['plan']==endpoint_plan_ref
s,b=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,completion_source_poll_candidate=True,completion_source_poll_plan=completion_plan_ref,completion_source_poll_checks=completion_checks_ref,retained_endpoint_source_manifest=retained_endpoint_source_ref,maximum_correction_repeat_entries=1,case_id=case_id,batch_plan=batch_plan_ref,batch_declared_task_entries=3,scene_case=declared_case['scene_case'],declared_initial_scene=declared_case['initial_scene'],declared_world_object=declared_case['world_object'],geometry_preflight=declared_case.get('geometry_preflight'),relative_to_accepted_source1281_all_per_step_checks_unchanged=True,endpoint_exit_plan=endpoint_plan_ref,endpoint_exit_checks=endpoint_checks_ref,closure_endpoint_handshake_candidate=True,retained_finger_source_manifest=reference(C/'source_manifest_r1263.json'),finger_policy_plan=policy_ref,finger_policy_checks=policy_checks_ref,physical_controls_plan=controls_plan_ref,physical_controls=controls_ref,finger_controls_sealing=controls_sealing_ref,finger_diagnostic_sealing=diagnostic_sealing_ref,
 finger_policy_addendum=reference(C/'finger_policy_plan_r1262/partial_and_priority_addendum.json'),closure_finger_tracking_policy='dynamic_closure_measurement_v1',
 legacy_candidate_fields_describe_retained_gripper_clock=True,retained_gripper_source_manifest=reference(C/'source_manifest_r1248.json'),
 required_total_chain_checks=29,maximum_fresh_complete_task_entries=1,created_utc_ns=time.time_ns(),timed_pause_request=None,user_pause_deadline=None,previous_run=previous_review_ref,source_manifest=reference(manifest),
 user_resume=resume_ref,candidate_plan=reference(C/'gripper_clock_plan_r1247/criteria.json'),candidate_checks=checks_ref,axis_addendum=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json'),expected_baseline=reference(C/'gripper_clock_baseline_r1248b/results.json'),render_policy=reference(C/'render_functional_policy_r1230/criteria.json'),retained_render_checks=reference(C/'render_functional_checks_r1231/results.json'),retained_render_source_manifest=reference(C/'source_manifest_r1231.json'),render_tests_reexecuted=False,quiesce_plan=reference(C/'quiesce_idle_drain_plan_r1218/criteria.json'),quiesce_checks=reference(C/'quiesce_idle_drain_checks_r1219b/results.json'),optical_qualification=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),windows_review_receipt=reference(C/'windows_review_receipt_r1235/receipt.json'),terminal_word_guard=reference(C/'quiesce_idle_drain_plan_r1218/terminal_word_guard/criteria.json'),diagnosis=reference(C/'quiesce_idle_drain_plan_r1218/diagnosis/results.json'),
 retained_constructed_native_cases=cases,retained_constructed_native_physical_steps=0,retained_native_is_historical_raw_request_replay=False,retained_quiesce_source_manifest=reference(C/'source_manifest_r1219.json'),retained_quiesce_result_rewritten=False,
 retained_arm_checks=reference(C/'arm_write_barrier_checks_r1207c/results.json'),retained_arm_native_fixture=reference(C/'arm_write_barrier_fixture_r1208/results.json'),retained_arm_source=reference(C/'source_manifest_r1207c.json'),retained_arm_305_case_suite_reexecuted=False,original_arm_wiring_reexecuted_with_quiesce_R1219=True,
 only_new_factor=declared_case['only_new_factor'],
 original_native_predicates_unchanged=True,source_message_bytes_and_timestamps_unchanged=True,original_deadlines_and_starts_unchanged=True,production_source_read_only=True,physical_model_and_per_step_checks_unchanged=False,physical_model_unchanged=True,all_non_finger_checks_unchanged=True,
 speed_parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),speed_component=reference(C/'main_motion_speed_r1196/results.json'),latest_actual_performance=reference(C/'performance_r1291/results.json'),qualification=qref,qualification_reexecuted=False,qualification_sources_unchanged=43,
 fault_configuration=reference(C/'transient_depth_speed_plan_r1181/fault.json'),fault_checks=reference(C/'transient_depth_checks_r1182/results.json'),maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,stop_on_first_failure=True,
 purpose='one complete supplemental-view to loaded closure and clean bounded no-lift terminal handoff',task_clock='physics',simulated_horizon_sec=360,outer_wall_sec=1700,closing_reserve_sec=60,hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,
 launch_helper=reference(W/'.runtime/simulation_resume_r1017/launch_completion_r1345.py'),review_helper=reference(review_helper),storage_binding=b))
s.validate(out,expected=b);print(str(out))
