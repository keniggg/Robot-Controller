import json,sys,time,collections
from pathlib import Path
W=Path.cwd();sys.path.insert(0,str(W))
from simulation_validation.evidence import reference,checked_path,write_new
from simulation_validation.isolation import _storage
C=Path(Path('/tmp/simulation_current_campaign_path').read_text().strip());out=C/'runtime_plan_r1284';manifest=C/'source_manifest_r1281.json';checks_ref=reference(C/'gripper_clock_checks_r1248/results.json');checks=json.loads(checked_path(checks_ref).read_bytes())
assert checks['all_passed'] and checks['total_cases']>0 and checks['exact_collected_test_coverage']
assert checks['source_manifest']==reference(C/'source_manifest_r1248.json')
assert json.loads((C/'runtime_review_r1275/results.json').read_bytes())['cleanup_complete']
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
assert ec['source_manifest']==reference(manifest) and ec['plan']==endpoint_plan_ref
s,b=_storage(out,'ssd');out.mkdir()
write_new(out/'criteria.json',dict(schema=1,endpoint_exit_plan=endpoint_plan_ref,endpoint_exit_checks=endpoint_checks_ref,closure_endpoint_handshake_candidate=True,retained_finger_source_manifest=reference(C/'source_manifest_r1263.json'),finger_policy_plan=policy_ref,finger_policy_checks=policy_checks_ref,physical_controls_plan=controls_plan_ref,physical_controls=controls_ref,finger_controls_sealing=controls_sealing_ref,finger_diagnostic_sealing=diagnostic_sealing_ref,
 finger_policy_addendum=reference(C/'finger_policy_plan_r1262/partial_and_priority_addendum.json'),closure_finger_tracking_policy='dynamic_closure_measurement_v1',
 legacy_candidate_fields_describe_retained_gripper_clock=True,retained_gripper_source_manifest=reference(C/'source_manifest_r1248.json'),
 required_total_chain_checks=28,maximum_fresh_complete_task_entries=1,created_utc_ns=time.time_ns(),timed_pause_request=reference(C/'deadline_r1236/request.json'),user_pause_deadline=json.loads((C/'deadline_r1236/request.json').read_bytes())['deadline_epoch_sec'],previous_run=reference(C/'runtime_review_r1275/results.json'),source_manifest=reference(manifest),
 user_resume=reference(C/'resume_r1228/authorization.json'),candidate_plan=reference(C/'gripper_clock_plan_r1247/criteria.json'),candidate_checks=checks_ref,axis_addendum=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json'),expected_baseline=reference(C/'gripper_clock_baseline_r1248b/results.json'),render_policy=reference(C/'render_functional_policy_r1230/criteria.json'),retained_render_checks=reference(C/'render_functional_checks_r1231/results.json'),retained_render_source_manifest=reference(C/'source_manifest_r1231.json'),render_tests_reexecuted=False,quiesce_plan=reference(C/'quiesce_idle_drain_plan_r1218/criteria.json'),quiesce_checks=reference(C/'quiesce_idle_drain_checks_r1219b/results.json'),optical_qualification=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),windows_review_receipt=reference(C/'windows_review_receipt_r1235/receipt.json'),terminal_word_guard=reference(C/'quiesce_idle_drain_plan_r1218/terminal_word_guard/criteria.json'),diagnosis=reference(C/'quiesce_idle_drain_plan_r1218/diagnosis/results.json'),
 retained_constructed_native_cases=cases,retained_constructed_native_physical_steps=0,retained_native_is_historical_raw_request_replay=False,retained_quiesce_source_manifest=reference(C/'source_manifest_r1219.json'),retained_quiesce_result_rewritten=False,
 retained_arm_checks=reference(C/'arm_write_barrier_checks_r1207c/results.json'),retained_arm_native_fixture=reference(C/'arm_write_barrier_fixture_r1208/results.json'),retained_arm_source=reference(C/'source_manifest_r1207c.json'),retained_arm_305_case_suite_reexecuted=False,original_arm_wiring_reexecuted_with_quiesce_R1219=True,
 only_new_factor='bounded original inactive-state/event/source-step terminal handshake and authenticated expected-stop classification; originalFalse response and all physical checks retained',
 original_native_predicates_unchanged=True,source_message_bytes_and_timestamps_unchanged=True,original_deadlines_and_starts_unchanged=True,production_source_read_only=True,physical_model_and_per_step_checks_unchanged=False,physical_model_unchanged=True,all_non_finger_checks_unchanged=True,
 speed_parameters=reference(C/'simulation_speed_parameters_r1192/derived_parameters.json'),speed_component=reference(C/'main_motion_speed_r1196/results.json'),latest_actual_performance=reference(C/'performance_r1277/results.json'),qualification=qref,qualification_reexecuted=False,qualification_sources_unchanged=43,
 fault_configuration=reference(C/'transient_depth_speed_plan_r1181/fault.json'),fault_checks=reference(C/'transient_depth_checks_r1182/results.json'),maximum_complete_task_entries=1,automatic_retry=False,no_scene_search=True,stop_on_first_failure=True,
 purpose='one complete supplemental-view to loaded closure and clean bounded no-lift terminal handoff',task_clock='physics',simulated_horizon_sec=360,outer_wall_sec=1700,closing_reserve_sec=60,hardware_connected=False,lift_tested=False,real_time_performance_accepted=False,
 launch_helper=reference(W/'.runtime/simulation_resume_r1017/launch_r1285.py'),review_helper=reference(W/'.runtime/simulation_resume_r1017/review_r1289.py'),storage_binding=b))
s.validate(out,expected=b);print(str(out))
