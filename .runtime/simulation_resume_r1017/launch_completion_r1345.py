import json,os,shutil,subprocess,sys,time,uuid
from pathlib import Path
from types import SimpleNamespace
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.batch import resources
from simulation_validation.gpu_session_service import start,status,launch,unit_info,ROOT,stop_owned,BROKER,DISPATCH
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
# Each selected case retains one entry; the separately frozen batch has three declared cases.
assert json.loads((C/'connection_checks_r1001/results.json').read_bytes())['all_passed']
assert json.loads((C/'candidate_axis_checks_r1021/results.json').read_bytes())['all_passed']
assert json.loads((C/'render_cold_r1030/results.json').read_bytes())['result']['one_frame_delivered']
assert json.loads((C/'scene_connection_checks_r1029/results.json').read_bytes())['all_passed']
assert json.loads((runtime_plan_path).read_bytes())['maximum_complete_task_entries']==1
assert json.loads((C/'render_shutdown_history_r1095/results.json').read_bytes())['transport_diagnostic_passed']
assert json.loads((C/'render_shutdown_checks_r1094/results.json').read_bytes())['all_passed']
assert json.loads((C/'graph_wait_fixture_checks_r1121/results.json').read_bytes())['all_passed']
assert json.loads((C/'contact_baseline_checks_r1066/results.json').read_bytes())['all_passed']
assert json.loads((C/'fixture_checks_r1018/results.json').read_bytes())['all_passed']
assert json.loads((C/'graph_diagnostic_checks_r988/results.json').read_bytes())['all_passed']
assert json.loads((C/'post_commit_stationary_checks_r1126b/results.json').read_bytes())['all_passed']
assert json.loads((C/'render_tail_checks_r1137/results.json').read_bytes())['all_passed']
assert json.loads((C/'logic_speed_checks_r1165/results.json').read_bytes())['all_passed']
assert json.loads((C/'simulation_speed_checks_r1193/results.json').read_bytes())['all_passed']
assert json.loads((C/'arm_write_barrier_checks_r1207c/results.json').read_bytes())['all_passed']
assert json.loads((C/'arm_write_barrier_fixture_r1208/results.json').read_bytes())['all_passed']
assert json.loads((C/'quiesce_idle_drain_checks_r1219b/results.json').read_bytes())['all_passed']
assert json.loads((C/'main_motion_speed_r1196/results.json').read_bytes())['accepted']
assert json.loads((C/'transient_depth_checks_r1182/results.json').read_bytes())['all_passed']
qualification=C/'simulation_speed_requalification_r1194/qualification/accepted_phase_qualification.json'
review=json.loads((C/'simulation_speed_requalification_r1194/results.json').read_text())
assert review['accepted'] and review['fresh_case_count']==7
assert json.loads((C/'horizon_guard_checks_r975/results.json').read_bytes())['all_passed']
assert not (C/'gpu_render_task_r967/start.json').exists()
assert json.loads((C/'reference_coordinate_checks_r962b/results.json').read_bytes())['all_passed']
assert json.loads((C/'reference_horizon_r965/criteria.json').read_bytes())['task_horizon_sim_sec']==360
assert json.loads((C/'depth_dedup_r966/application/receipt.json').read_bytes())['state']=='complete'
assert json.loads((C/'contact_policy_checks_r925/results.json').read_bytes())['all_passed']
assert json.loads((C/'contact_full_requests_r927b/results.json').read_bytes())['all_component_phases_passed']
assert json.loads((C/'depth_reference_checks_r931/results.json').read_bytes())['all_passed']
assert json.loads((C/'depth_dedup_r926/application/receipt.json').read_bytes())['state']=='complete'
assert json.loads((C/'execution_ledger_plan_r951/criteria.json').read_bytes())['maximum_complete_task_entries']==1
assert json.loads((C/'execution_ledger_checks_r953b/results.json').read_bytes())['all_passed']
assert json.loads((C/'depth_dedup_r952/application/receipt.json').read_bytes())['state']=='complete'
assert json.loads((C/'state_schedule_checks_r942b/results.json').read_bytes())['all_passed']
for suffix in ['', 'b', 'c']:assert json.loads((C/('depth_dedup_r941'+suffix)/'application/receipt.json').read_bytes())['state']=='complete'
assert json.loads((C/'registration_capture_checks_r872/results.json').read_bytes())['all_passed']
assert json.loads((C/'depth_stress_checks_r885/results.json').read_bytes())['all_passed']
assert json.loads((C/'transient_depth_checks_r913/results.json').read_bytes())['all_passed']
assert json.loads((C/'transient_depth_speed_plan_r1181/criteria.json').read_bytes())['maximum_complete_task_entries']==1
assert (C/'runtime_review_r959/results.json').is_file()
assert not json.loads((C/'runtime_review_r919/results.json').read_bytes())['simulation_phase_success']
assert json.loads((C/'initial_aperture_plan_r901/criteria.json').read_bytes())['maximum_complete_task_entries']==1
assert json.loads((C/'prediction_clock_checks_r791/results.json').read_text())['all_passed']
assert json.loads((C/'clock_transport_checks_r802/results.json').read_text())['all_passed']
assert json.loads((C/'search_clock_checks_r782/accepted_results.json').read_text())['all_passed']
render_review=json.loads((C/'render_activation_r1235/experiments/history/physics/history_results.json').read_text())
assert render_review['sensor_contract_passed'] and render_review['all_state_bytes_unchanged'] and render_review['all_source_stamps_unchanged']
assert render_review['frames']==120 and render_review['ubuntu_physical_steps']==0
assert json.loads((C/'render_activation_r1235/results.json').read_bytes())['cleanup_complete']
assert json.loads((C/'render_functional_checks_r1147/results.json').read_bytes())['all_passed']
assert json.loads((C/'render_policy_checks_r609/results.json').read_text())['all_passed']
assert json.loads((C/'pixel_center_checks_r646/results.json').read_text())['all_passed']
q=json.loads((C/'simulation_speed_requalification_r1194/qualification/qualification.json').read_bytes())
assert len(q['binding']['sources'])==43
for p,h in q['binding']['sources'].items():assert reference(p)['sha256']==h,p
assert json.loads((C/'render_host_checks_r608/results.json').read_text())['all_passed']
for p,h in json.loads(manifest.read_bytes())['canonical_source_sha256'].items():assert reference(p)['sha256']==h,p
# Reuse the immutable 450-frame input checks under their actual R1170 source
# binding. R1170 to R1193 has four speed-file changes, R1193 to R1207c has
# the ARM candidate, then QUIESCE under R1219, then the declared R1231 transport changes. Every executed
# dependency of the retained fault fixture remains identical.
fault_plan=json.loads((C/'transient_depth_speed_plan_r1181/criteria.json').read_bytes())
fault_checks=json.loads((C/'transient_depth_checks_r1182/results.json').read_bytes())
fault_source_ref=reference(C/'source_manifest_r1170.json')
assert fault_plan['source_manifest']==fault_source_ref
assert fault_checks['isolation']['passed'] and fault_checks['isolation']['source_manifest_sha256']==fault_source_ref['sha256']
old_sources=json.loads(checked_path(fault_source_ref).read_bytes())['canonical_source_sha256']
new_sources=json.loads(manifest.read_bytes())['canonical_source_sha256']
speed_only_sources={str(W/'simulation_validation'/name) for name in (
    'simulation_parameter_record.py','main_motion_speed_diagnostic.py',
    'test_simulation_speed_record.py','test_main_motion_speed_diagnostic.py')}
speed_sources=json.loads((C/'source_manifest_r1193.json').read_bytes())['canonical_source_sha256']
assert set(old_sources)==set(speed_sources)
assert {p for p in old_sources if old_sources[p]!=speed_sources[p]}==speed_only_sources
candidate_checks=json.loads((C/'arm_write_barrier_checks_r1207c/results.json').read_bytes())
arm_source_ref=reference(C/'source_manifest_r1207c.json')
arm_sources=json.loads(checked_path(arm_source_ref).read_bytes())['canonical_source_sha256']
assert candidate_checks['all_passed'] and candidate_checks['source_manifest']==arm_source_ref
expected_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
expected_added={str(W/'simulation_validation'/n) for n in ('arm_write_barrier_candidate.py','arm_write_barrier_native_fixture.py','test_arm_write_barrier.py','test_arm_write_barrier_wiring.py','test_arm_write_barrier_additional.py')}
assert set(speed_sources)<=set(arm_sources) and set(arm_sources)-set(speed_sources)==expected_added
assert {p for p in speed_sources if speed_sources[p]!=arm_sources[p]}==expected_changed
assert set(candidate_checks['changed_sources'])==expected_changed and set(candidate_checks['added_sources'])==expected_added
quiesce_changed={str(W/'simulation_validation'/n) for n in ('a_physics_run.py','a_physics_worker.py','production_sensor_graph.py')}
quiesce_added={str(W/'simulation_validation'/n) for n in ('quiesce_idle_drain_candidate.py','quiesce_idle_drain_native_fixture.py','test_quiesce_idle_drain.py','test_quiesce_idle_drain_wiring.py')}
quiesce_source_ref=reference(C/'source_manifest_r1219.json')
quiesce_sources=json.loads(checked_path(quiesce_source_ref).read_bytes())['canonical_source_sha256']
assert set(arm_sources)<=set(quiesce_sources) and set(quiesce_sources)-set(arm_sources)==quiesce_added
assert {p for p in arm_sources if arm_sources[p]!=quiesce_sources[p]}==quiesce_changed
quiesce_plan_ref=reference(C/'quiesce_idle_drain_plan_r1218/criteria.json')
quiesce_guard_ref=reference(C/'quiesce_idle_drain_plan_r1218/terminal_word_guard/criteria.json')
quiesce_checks_ref=reference(C/'quiesce_idle_drain_checks_r1219b/results.json')
quiesce_checks=json.loads(checked_path(quiesce_checks_ref).read_bytes())
quiesce_criteria=json.loads((C/'quiesce_idle_drain_checks_r1219b/criteria.json').read_bytes())
assert quiesce_checks['all_passed'] and quiesce_checks['source_manifest']==quiesce_source_ref
assert quiesce_checks['plan']==quiesce_plan_ref and quiesce_checks['exact_collected_test_coverage']
assert quiesce_checks['expected_total_cases']==quiesce_checks['total_cases']>0
assert set(quiesce_checks['changed_sources'])==quiesce_changed and set(quiesce_checks['added_sources'])==quiesce_added
assert quiesce_criteria['previous_manifest']==arm_source_ref and quiesce_criteria['terminal_word_guard']==quiesce_guard_ref
assert quiesce_checks['physical_task_entries']==0 and quiesce_checks['simulation_phase_success'] is False
render_source_ref=reference(C/'source_manifest_r1231.json')
render_sources=json.loads(checked_path(render_source_ref).read_bytes())['canonical_source_sha256']
render_plan_ref=reference(C/'render_functional_policy_r1230/criteria.json')
render_checks_ref=reference(C/'render_functional_checks_r1231/results.json')
render_checks=json.loads(checked_path(render_checks_ref).read_bytes())
render_criteria=json.loads((C/'render_functional_checks_r1231/criteria.json').read_bytes())
render_changed={str(W/'simulation_validation'/n) for n in ('render_wire_v2.py','render_broker.py')}
render_added={str(W/'simulation_validation'/n) for n in ('test_render_functional_30s.py','test_render_30s_connection.py')}
assert set(quiesce_sources)<=set(render_sources) and set(render_sources)-set(quiesce_sources)==render_added
assert {p for p in quiesce_sources if quiesce_sources[p]!=render_sources[p]}==render_changed
assert render_checks['all_passed'] and render_checks['source_manifest']==render_source_ref
assert render_checks['plan']==render_plan_ref and render_checks['exact_collected_test_coverage']
assert render_checks['expected_total_cases']==render_checks['total_cases']==252
assert set(render_checks['changed_sources'])==render_changed and set(render_checks['added_sources'])==render_added
assert render_criteria['previous_manifest']==quiesce_source_ref
assert render_checks['physical_task_entries']==0 and render_checks['simulation_phase_success'] is False
gripper_sources=json.loads((C/'source_manifest_r1248.json').read_bytes())['canonical_source_sha256']
gripper_plan_ref=reference(C/'gripper_clock_plan_r1247/criteria.json')
axis_plan_ref=reference(C/'gripper_clock_plan_r1247/axis_handoff/criteria.json')
gripper_checks_ref=reference(C/'gripper_clock_checks_r1248/results.json')
gripper_checks=json.loads(checked_path(gripper_checks_ref).read_bytes())
gripper_criteria=json.loads((C/'gripper_clock_checks_r1248/criteria.json').read_bytes())
gripper_changed={str(W/'simulation_validation'/n) for n in ('virtual_execution.py','gated_reference_coordinate.py')}
gripper_added={str(W/'simulation_validation'/'test_gated_gripper_handoff.py')}
assert set(render_sources)<=set(gripper_sources) and set(gripper_sources)-set(render_sources)==gripper_added
assert {p for p in render_sources if render_sources[p]!=gripper_sources[p]}==gripper_changed
assert gripper_checks['all_passed'] and gripper_checks['source_manifest']==reference(C/'source_manifest_r1248.json')
assert gripper_checks['plan']==gripper_plan_ref and gripper_checks['exact_collected_test_coverage']
assert gripper_checks['expected_total_cases']==gripper_checks['total_cases']>0
assert set(gripper_checks['changed_sources'])==gripper_changed and set(gripper_checks['added_sources'])==gripper_added
assert gripper_criteria['previous_manifest']==render_source_ref
assert gripper_checks['physical_task_entries']==0 and gripper_checks['simulation_phase_success'] is False
clock_plan=json.loads(checked_path(gripper_plan_ref).read_bytes())
axis_plan=json.loads(checked_path(axis_plan_ref).read_bytes())
assert clock_plan['source_manifest']==render_source_ref and axis_plan['parent']==gripper_plan_ref
old_execution=checked_path(clock_plan['original_source']).read_text()
new_execution=(W/'simulation_validation/virtual_execution.py').read_text()
assert new_execution.count('gripper_elapsed')==4 and new_execution.replace('gripper_elapsed','elapsed')==old_execution
assert clock_plan['original_source']['sha256']==render_sources[str(W/'simulation_validation/virtual_execution.py')]
assert axis_plan['old_source']['sha256']==render_sources[str(W/'simulation_validation/gated_reference_coordinate.py')]
# The old accepted gripper correction stays bound to its original manifest.
# Only the declared no-lift dynamic finger criterion is new in this entry.
policy_sources=json.loads((C/'source_manifest_r1263.json').read_bytes())['canonical_source_sha256']
diag_ref=reference(C/'source_manifest_r1260.json')
diag_sources=json.loads(checked_path(diag_ref).read_bytes())['canonical_source_sha256']
assert set(gripper_sources)<=set(diag_sources)
assert set(diag_sources)-set(gripper_sources)=={str(W/'simulation_validation/finger_response_diagnostic.py')}
assert all(diag_sources[p]==h for p,h in gripper_sources.items())
policy_changed={str(W/'simulation_validation'/n) for n in ('a_physics_worker.py','a_physics_run.py')}
policy_added={str(W/'simulation_validation'/n) for n in ('closure_finger_tracking.py','test_closure_finger_tracking.py','test_closure_finger_hard_guards.py','finger_policy_controls.py')}
assert set(diag_sources)<=set(policy_sources) and set(policy_sources)-set(diag_sources)==policy_added
assert {p for p,h in diag_sources.items() if policy_sources[p]!=h}==policy_changed
finger_policy_plan_ref=reference(C/'finger_policy_plan_r1262/criteria.json')
finger_policy_addendum_ref=reference(C/'finger_policy_plan_r1262/partial_and_priority_addendum.json')
finger_policy_checks_ref=reference(C/'finger_policy_checks_r1264b/results.json')
finger_controls_plan_ref=reference(C/'finger_policy_controls_plan_r1265/criteria.json')
finger_controls_ref=reference(C/'finger_policy_controls_r1266/results.json')
finger_controls_sealing_ref=reference(C/'finger_policy_controls_r1266/sealing_receipt.json')
finger_diagnostic_sealing_ref=reference(C/'finger_response_r1261/sealing_receipt.json')
policy_plan=json.loads(checked_path(finger_policy_plan_ref).read_bytes())
policy_checks=json.loads(checked_path(finger_policy_checks_ref).read_bytes())
controls_plan=json.loads(checked_path(finger_controls_plan_ref).read_bytes())
controls=json.loads(checked_path(finger_controls_ref).read_bytes())
assert policy_plan['previous_source_manifest']==diag_ref and policy_plan['maximum_fresh_complete_task_entries']==1
assert policy_plan['policy']=='dynamic_closure_measurement_v1' and policy_plan['threshold_raised'] is False
assert policy_checks['all_passed'] and policy_checks['source_manifest']==reference(C/'source_manifest_r1263.json')
assert policy_checks['plan']==finger_policy_plan_ref and policy_checks['exact_collected_test_coverage']
assert policy_checks['expected_total_cases']==policy_checks['total_cases']==438
assert controls_plan['source_manifest']==reference(C/'source_manifest_r1263.json') and controls_plan['candidate_checks']==finger_policy_checks_ref
assert controls_plan['policy_plan']==finger_policy_plan_ref and controls['criteria']==finger_controls_plan_ref
assert controls['diagnostic_complete'] and controls['baseline_reproduced'] and controls['physical_control_expectations_met']
assert controls['total_physical_steps']==4000 and len(controls['cases'])==4
assert all(r['physical_steps']==1000 and r['expected_contact_outcome_observed'] is True for r in controls['cases'])
for sealing_ref,result_ref,source_ref,count in (
        (finger_controls_sealing_ref,finger_controls_ref,reference(C/'source_manifest_r1263.json'),4),
        (finger_diagnostic_sealing_ref,reference(C/'finger_response_r1261/results.json'),diag_ref,3)):
    sealing=json.loads(checked_path(sealing_ref).read_bytes())
    assert sealing['kind']=='closed_finger_trace_sealing_v1' and sealing['all_cases_passed']
    assert sealing['original_results']==result_ref and sealing['source_manifest']==source_ref
    assert sealing['evidence_binding_only'] and not sealing['physical_trial_repeated'] and sealing['new_mj_step_calls']==0
    assert not sealing['original_results_modified'] and not sealing['original_traces_modified'] and len(sealing['cases'])==count
    for row in sealing['cases']:
        assert row['actual_rows']==1000 and row['original_digest_matches_closed_prefix'] and row['prefix_match_count']==1
        checked_path(row['closed_trace'])
controls_isolation=json.loads((C/'finger_policy_controls_r1266/isolation_result.json').read_bytes())
assert controls_isolation['passed'] and controls_isolation['source_manifest_sha256']==reference(C/'source_manifest_r1263.json')['sha256']
endpoint_exit_plan_ref=reference(C/'endpoint_exit_plan_r1280/criteria.json')
endpoint_exit_checks_ref=reference(C/'endpoint_exit_checks_r1282/results.json')
endpoint_plan=json.loads(checked_path(endpoint_exit_plan_ref).read_bytes())
endpoint_checks=json.loads(checked_path(endpoint_exit_checks_ref).read_bytes())
assert endpoint_plan['previous_manifest']==reference(C/'source_manifest_r1263.json')
assert endpoint_plan['maximum_complete_task_entries']==1 and endpoint_plan['maximum_extra_actual_steps']==10
assert set(policy_sources)<=set(retained_endpoint_sources)
assert {p for p,h in policy_sources.items() if retained_endpoint_sources[p]!=h}==set(endpoint_plan['changed_sources'])
assert set(retained_endpoint_sources)-set(policy_sources)==set(endpoint_plan['added_sources'])
assert endpoint_checks['all_passed'] and endpoint_checks['source_manifest']==retained_endpoint_source_ref
assert endpoint_checks['plan']==endpoint_exit_plan_ref and endpoint_checks['exact_collected_test_coverage']
assert endpoint_checks['total_cases']==endpoint_checks['expected_total_cases']>438
assert previous_review_doc['cleanup_complete']
arm_plan_ref=reference(C/'arm_write_barrier_plan_r1206/criteria.json')
assert candidate_checks['retained_results']==reference(C/'arm_write_barrier_checks_r1207/results.json')
retained_checks=json.loads(checked_path(candidate_checks['retained_results']).read_bytes())
assert retained_checks['all_passed'] and retained_checks['plan']==arm_plan_ref
assert candidate_checks['runtime_unchanged'] and candidate_checks['total_cases']==305
assert candidate_checks['previous_additional_results']==reference(C/'arm_write_barrier_checks_r1207b/results.json')
previous_additional=json.loads(checked_path(candidate_checks['previous_additional_results']).read_bytes())
assert previous_additional['retained_results']==candidate_checks['retained_results']
assert previous_additional['runtime_unchanged']
runtime_plan=json.loads((runtime_plan_path).read_bytes())
assert runtime_plan['candidate_plan']==gripper_plan_ref and runtime_plan['candidate_checks']==gripper_checks_ref
assert runtime_plan['source_manifest']==reference(manifest)
assert runtime_plan['finger_policy_plan']==finger_policy_plan_ref and runtime_plan['finger_policy_checks']==finger_policy_checks_ref
assert runtime_plan['physical_controls_plan']==finger_controls_plan_ref and runtime_plan['physical_controls']==finger_controls_ref
assert runtime_plan['endpoint_exit_plan']==endpoint_exit_plan_ref and runtime_plan['endpoint_exit_checks']==endpoint_exit_checks_ref
assert runtime_plan['required_total_chain_checks']==29
assert runtime_plan['completion_source_poll_candidate'] is True
assert runtime_plan['completion_source_poll_plan']==completion_plan_ref and runtime_plan['completion_source_poll_checks']==completion_checks_ref
assert runtime_plan['retained_endpoint_source_manifest']==retained_endpoint_source_ref
native_summary_ref=reference(C/'arm_write_barrier_fixture_r1208/results.json')
native_summary=json.loads(checked_path(native_summary_ref).read_bytes())
assert native_summary['kind']=='constructed_native_arm_handoff_fixture_summary'
assert native_summary['source_manifest']==arm_source_ref
assert native_summary['checks']==reference(C/'arm_write_barrier_checks_r1207c/results.json')
assert native_summary['original_checks']==reference(C/'arm_write_barrier_checks_r1207/results.json')
assert all(native_summary[k] is True for k in ('all_passed','baseline_rejection_reproduced',
    'candidate_original_native_armed','committed_callback_drain_passed','next_goal_different_baseline_passed'))
assert native_summary['physical_steps']==0 and native_summary['historical_raw_arm_replay'] is False
assert native_summary['full_task_success'] is False and native_summary['cases']
for row in native_summary['cases']:checked_path(row['result'])
q_manifest_sources=[];q_external_inputs=[]
for p,h in q['binding']['sources'].items():
    if p in speed_sources or p in new_sources:
        assert speed_sources.get(p)==new_sources.get(p)==h,p
        q_manifest_sources.append(p)
    else:q_external_inputs.append(p)
fault_import_audits=sorted(checked_path(fault_checks['boundary']).parent.glob('imports.*.json'))
assert len(fault_import_audits)==fault_checks['isolation']['imported_source_audits'] and fault_import_audits
for audit_path in fault_import_audits:
    audit=json.loads(audit_path.read_bytes());assert audit['complete'] and not audit['violations']
    for row in audit['sources']:
        if row['category']=='project':
            assert old_sources.get(row['path'])==new_sources.get(row['path'])==row['sha256']==reference(row['path'])['sha256']
assert json.loads((C/'mimic_authorized_r533/authorization.json').read_text())['approved']
assert qualification.is_file()
assert json.loads((C/'render_states_r874/results.json').read_bytes())['all_passed']
from simulation_validation.render_qualification import require_sensor_qualified
require_sensor_qualified(dict(purpose='complete_closure_task',qualification=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),worker_files=json.loads((C/'windows_render_package_r1232/kit/render-kit.json').read_bytes())['files']),json.loads((C/'render_states_r874/baseline/scene/manifest.json').read_bytes()))
assert json.loads((C/'rectangular_box_r873/box/selection.json').read_bytes())['selected_case_was_predeclared']
assert json.loads((C/'connection_checks_r666/results.json').read_text())['all_passed']
assert json.loads((C/'speed_profile_checks_r676/results.json').read_text())['all_passed']
assert json.loads((C/'runtime_checks_r686/results.json').read_text())['all_passed']
assert json.loads((C/'pipeline_checks_r715/results.json').read_text())['all_passed']
assert json.loads((C/'encoder_checks_r723/results.json').read_text())['all_passed']
assert json.loads((C/'sensor_process_checks_r734/results.json').read_text())['all_passed']
assert json.loads((C/'sensor_process_checks_r734/history/results.json').read_text())['accepted']
assert json.loads((C/'task_clock_checks_r745/results.json').read_text())['all_passed']
assert json.loads((C/'endpoint_handoff_checks_r754/accepted_results.json').read_text())['all_passed']
cleanup=C.parent/'minimal_trace_cleanup_ssd_20261111_r663/receipt.json'
assert cleanup.exists(), 'complete storage cleanup before new physical task'
cleanup_result=json.loads(cleanup.read_text())
assert cleanup_result['state']=='complete' and not cleanup_result['skipped']
storage,binding=_storage(root,'ssd');root.mkdir();resource=resources()
assert unit_info(unit).get('ActiveState') not in ('active','activating','deactivating')
assert unit_info(render_unit).get('ActiveState') not in ('active','activating','deactivating')
assert resource['memory']['MemAvailable']>6*1024**3
st=os.statvfs(C);assert st.f_bavail*st.f_frsize>7*1024**3
argv=json.loads((C/'direct_graph_task_r557/criteria.json').read_text())['argv']
for key,value in [('--output',link/'experiments'/name),('--source-manifest',manifest),
        ('--gpu-inference-channel',link/'session.json'),('--closure-phase-qualification',qualification),
        ('--production-graph-config',C/'simulation_speed_parameters_r1192/derived_parameters.json'),
        ('--initial-scene',initial_scene_path),
        ('--world-object',world_object_path),
        ('--twin-scene-manifest',C/'mimic_validation_r535/model_build/qualification/scene/manifest.json')]:
    argv[argv.index(key)+1]=str(value)
assert '--mimic-solver-contrast' in argv
assert '--graph-thread-switch-ms' in argv
assert '--graph-direct-pipe' in argv
assert json.loads((C/'direct_graph_benchmark_r556/results.json').read_text())['accepted']
argv+=['--render-session',str(render/'session.json'),'--graph-connection-delivery','--graph-source-speed-profiles','--pipelined-rgbd','--process-rgbd','--task-clock','physics']
argv+=['--graph-ipc-wall-budget-sec','30','--closure-finger-tracking-policy','dynamic_closure_measurement_v1','--closure-endpoint-handshake-candidate']
argv+=['--completion-source-poll-candidate']
assert argv.count('--completion-source-poll-candidate')==1
argv+=['--closure-sensor-stress','--sensor-fault',str(C/'transient_depth_speed_plan_r1181/fault.json'),'--actuation-response-candidate','--reference-write-barrier-candidate','--contact-geometry-baseline-candidate','--post-commit-stationary-candidate','--contact-linear-tolerance-candidate','--arm-write-barrier-candidate','--quiesce-idle-drain-candidate']
argv[argv.index('--opening-m')+1]='.05'
argv[argv.index('--round-sim-sec')+1]='360'
write_new(root/'criteria.json',dict(schema=1,completion_source_poll_candidate=True,completion_source_poll_plan=completion_plan_ref,completion_source_poll_checks=completion_checks_ref,retained_endpoint_source_manifest=retained_endpoint_source_ref,maximum_correction_repeat_entries=1,case_id=case_id,batch_plan=batch_plan_ref,batch_declared_task_entries=3,declared_initial_scene=declared_case['initial_scene'],declared_world_object=declared_case['world_object'],geometry_preflight=declared_case.get('geometry_preflight'),relative_to_accepted_source1281_all_per_step_checks_unchanged=True,argv=argv,source_manifest=reference(manifest),startup_zero_step_rejection=reference(C/'horizon_guard_plan_r974/criteria.json'),horizon_guard_checks=reference(C/'horizon_guard_checks_r975/results.json'),coordinate_plan=reference(C/'reference_coordinate_plan_r961/criteria.json'),coordinate_checks=reference(C/'reference_coordinate_checks_r962b/results.json'),horizon_plan=reference(C/'reference_horizon_r965/criteria.json'),
    endpoint_exit_plan=endpoint_exit_plan_ref,endpoint_exit_checks=endpoint_exit_checks_ref,
    retained_finger_source_manifest=reference(C/'source_manifest_r1263.json'),closure_endpoint_handshake_candidate=True,
    finger_policy_plan=finger_policy_plan_ref,finger_policy_addendum=finger_policy_addendum_ref,
    finger_policy_checks=finger_policy_checks_ref,physical_controls_plan=finger_controls_plan_ref,physical_controls=finger_controls_ref,
    finger_controls_sealing=finger_controls_sealing_ref,finger_diagnostic_sealing=finger_diagnostic_sealing_ref,
    closure_finger_tracking_policy='dynamic_closure_measurement_v1',retained_gripper_source_manifest=reference(C/'source_manifest_r1248.json'),
    arm_write_barrier_candidate=True,arm_write_barrier_plan=arm_plan_ref,
    arm_write_barrier_checks=reference(C/'arm_write_barrier_checks_r1207c/results.json'),
    arm_write_barrier_native_fixture=native_summary_ref,
    retained_arm_source_manifest=arm_source_ref,retained_arm_summary_rewritten=False,
    quiesce_idle_drain_candidate=True,quiesce_idle_drain_plan=quiesce_plan_ref,
    quiesce_idle_drain_terminal_word_guard=quiesce_guard_ref,
    quiesce_idle_drain_checks=quiesce_checks_ref,
    retained_quiesce_source_manifest=quiesce_source_ref,retained_quiesce_result_rewritten=False,
    render_functional_plan=render_plan_ref,render_functional_checks=render_checks_ref,
    retained_render_source_manifest=render_source_ref,render_252_case_suite_reexecuted=False,
    gripper_clock_plan=gripper_plan_ref,gripper_axis_handoff_plan=axis_plan_ref,gripper_clock_checks=gripper_checks_ref,
    retained_qualification_source_count=43,qualification_reexecuted=False,
    retained_qualification_manifest_sources=sorted(q_manifest_sources),
    retained_qualification_external_inputs=sorted(q_external_inputs),
    transient_depth_plan=reference(C/'transient_depth_speed_plan_r1181/criteria.json'),paired_depth_diagnostic=reference(C/'paired_depth_r1180b/results.json'),transient_checks=reference(C/'transient_depth_checks_r1182/results.json'),initial_aperture_plan=reference(C/'initial_aperture_plan_r901/criteria.json'),fault_plan=reference(C/'depth_stress_plan_r884/criteria.json'),fault_configuration=reference(C/'transient_depth_speed_plan_r1181/fault.json'),fault_checks=reference(C/'depth_stress_checks_r885/results.json'),original_and_derived_streams_separate=True,calibrated_noise_claimed=False,
    authorization=reference(C/'mimic_authorized_r533/authorization.json'),
    model_comparison=reference(C/'mimic_validation_r535/model_build/result.json'),
    retained_7_case_speed_qualification_with_31_historical_references=reference(C/'simulation_speed_requalification_r1194/results.json'),
    phase_qualification=reference(qualification),previous_10mm_scene=reference(C/'runtime_review_r762/results.json'),render_qualification=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),render_history=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),source_audit=reference(C/'full_task_sources_r612/receipt.json'),
    purpose='one independent supplemental-view through loaded closure with actual terminal message delivery and expected no-lift stop classification',
    only_new_factor=declared_case['only_new_factor'],original_warm_capture_budget_sec=2.,selected_warm_capture_budget_sec=30.,render_tail_plan=reference(C/'render_tail_plan_r1136/criteria.json'),render_tail_checks=reference(C/'render_tail_checks_r1137/results.json'),render_timeout_fixed=False,post_commit_stationary_candidate=True,post_commit_plan=reference(C/'post_commit_stationary_plan_r1125/criteria.json'),post_commit_checks=reference(C/'post_commit_stationary_checks_r1126b/results.json'),graph_wait_contract=reference(C/'graph_wait_contract_r1107/criteria.json'),graph_wait_resource_policy=reference(C/'graph_wait_contract_r1107/resource_policy.json'),graph_wait_checks=reference(C/'graph_wait_fixture_checks_r1121/results.json'),original_ipc_budget_sec=3.,selected_ipc_budget_sec=30.,selected_nonprogress_ceiling_sec=32.,contact_geometry_baseline_candidate=True,contact_baseline_plan=reference(C/'contact_baseline_plan_r1060/criteria.json'),baseline_checks=reference(C/'contact_baseline_checks_r1066/results.json'),reference_write_barrier_candidate=True,barrier_plan=reference(C/'reference_barrier_plan_r1038/criteria.json'),sealing_plan=reference(C/'finalization_plan_r1041/criteria.json'),handoff_finalize_checks=reference(C/'contact_baseline_checks_r1066/results.json'),closing_reserve_sec=60,owned_render_stop_helper=reference(W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'),owned_render_stop_checks=reference(C/'render_shutdown_checks_r1094/results.json'),http_phase_trace_coverage='bounded first4096/2MiB plus last256/256KiB suffix; incomplete coverage preserved',http_phase_trace=True,http_trace_checks=reference(C/'render_phase_trace_checks_r1084/results.json'),history_trace_diagnostic=reference(C/'render_shutdown_history_r1095/results.json'),discovery_connection_checks=reference(C/'connection_checks_r1001/results.json'),resume_plan=reference(C/'resume_r1370/criteria.json'),runtime_plan=reference(runtime_plan_path),cold_scene_component=reference(C/'render_cold_r1030/results.json'),scene_connection_checks=reference(C/'scene_connection_checks_r1029/results.json'),candidate_plan=reference(C/'candidate_axis_plan_r1020/criteria.json'),candidate_checks=reference(C/'candidate_axis_checks_r1021/results.json'),actuation_response_candidate=True,diagnostic_checks=reference(C/'graph_diagnostic_checks_r988/results.json'),execution_ledger_plan=reference(C/'execution_ledger_plan_r951/criteria.json'),execution_ledger_checks=reference(C/'execution_ledger_checks_r953b/results.json'),state_schedule_plan=reference(C/'state_schedule_plan_r940/criteria.json'),state_schedule_checks=reference(C/'state_schedule_checks_r942b/results.json'),previous_task=previous_review_ref,prediction_correction=reference(C/'contact_policy_plan_r924/criteria.json'),prediction_correction_checks=reference(C/'contact_policy_checks_r925/results.json'),full_request_components=reference(C/'contact_full_requests_r927b/results.json'),depth_storage_checks=reference(C/'depth_reference_checks_r931/results.json'),storage_reserve_stop_bytes=1073741824,storage_representative_budget_note='R917158sim seconds used2.69GiB excluding redundant raw NPY copies;360sim seconds estimated6.13GiB; require7GiB initial and preserve1GiB stop reserve; original stop evidence retained',depth_contrast=reference(C/'depth_stress_plan_r884/criteria.json'),clock_transport_checks=reference(C/'clock_transport_checks_r802/results.json'),user_pause_deadline=None,timed_pause_request=None,user_resume=resume_ref,prediction_clock_checks=reference(C/'prediction_clock_checks_r791/results.json'),independent_prediction_resource_watchdog_sec=120.,search_clock_checks=reference(C/'search_clock_checks_r782/accepted_results.json'),prior_failure=reference(C/'runtime_review_r919/results.json'),new_scene_source_checks=reference(C/'render_states_r874/results.json'),previous_zero_step_startup=reference(C/'render_scene_plan_r770/startup_failure.json'),target_geometry_mass_inertia_changed_from_10mm_reference=True,target_geometry_mass_inertia_changed_from_previous_run=False,world_contrast=reference(C/'rectangular_box_r873/box/selection.json'), registration_capture_checks=reference(C/'registration_capture_checks_r872/results.json'),original_sync_budget_sec=2.,task_clock_mode='physics',real_time_performance_accepted=False,task_clock_authorization=reference(C/'task_clock_plan_r743/authorization.json'),task_clock_checks=reference(C/'task_clock_checks_r745/results.json'),predeclared=reference(C/'transient_depth_speed_plan_r1181/criteria.json'),endpoint_handoff_checks=reference(C/'endpoint_handoff_checks_r754/accepted_results.json'),sensor_process_checks=reference(C/'sensor_process_checks_r734/results.json'),encoder_checks=reference(C/'encoder_checks_r723/results.json'),runtime_checks=reference(C/'runtime_checks_r686/results.json'),pipeline_checks=reference(C/'pipeline_checks_r715/results.json'),speed_profile_checks=reference(C/'speed_profile_checks_r676/results.json'),connection_checks=reference(C/'connection_checks_r666/results.json'),sensor_performance_policy=reference(C/'render_policy_checks_r609/policy_correction.json'),transport_comparison=reference(C/'direct_graph_benchmark_r556/results.json'),
    physical_model_and_per_step_checks_unchanged=False,physical_model_unchanged=True,all_non_finger_checks_unchanged=True,dynamic_finger_criterion_use_explicitly_changed=True,original_controller_speed=False,simulation_higher_limits=True,contact_linear_tolerance_candidate=True,logic_checks=reference(C/'logic_speed_checks_r1165/results.json'),speed_component=reference(C/'main_motion_speed_r1196/results.json'),
    maximum_task_entries=1,scene_case=declared_case['scene_case'],contrast_total_task_entries=1,no_scene_search=True,automatic_retry=False,no_scene_replacement=True,
    world_truth_to_algorithm=False,full_task_success=None,lift_tested=False,
    resources=resource,storage_binding=binding))
# Register only this explicit case before any new data/physics activation.
# This is ownership evidence, not a timer and not a new deadline.
registry_path=C/'complete_batch_plan_r1344/owned_registry.json'
registry=json.loads(registry_path.read_bytes())
assert registry.get('batch_plan')==batch_plan_ref
assert all(r['unit']!=unit and r.get('case_id')!=case_id for r in registry['owned_tasks'])
assert len(registry['owned_tasks'])<3
for previous_owned in registry['owned_tasks']:
    assert unit_info(previous_owned['unit']).get('ActiveState') not in ('active','activating','deactivating')
write_new(root/'owned_registry_before.json',registry)
registry['owned_tasks'].append(dict(case_id=case_id,unit=unit,output=str(link/'experiments'/name),physics_output=str(link/'experiments'/name/'physics'),source_manifest=reference(manifest),review_output=str(review_output)))
registry['owned_renders'].append(dict(case_id=case_id,unit=render_unit,session=str(render/'session.json'),output=str(render/'broker')))
registry['owned_cuda'].append(dict(case_id=case_id,session=str(link/'session.json')))
current_control()
from simulation_validation.experiment_capture import atomic_json
atomic_json(registry_path,registry)
write_new(root/'ownership_registration.json',dict(batch_plan=batch_plan_ref,case_id=case_id,user_resume=resume_ref,new_user_deadline=None,timed_pause_request=None,registry=reference(registry_path),new_task=unit))
shutil.copyfile(__file__,root/'orchestrator_recovery.py')
kit=C/'windows_render_package_r1232/kit';descriptor=json.loads((kit/'render-kit.json').read_bytes())
for n,h in descriptor['files'].items():assert reference(W/'simulation_validation'/('render_wire_v2.py' if n=='render_wire.py' else n))['sha256']==h,n
render.mkdir()
session=dict(schema=1,completion_source_poll_candidate=True,completion_source_poll_plan=completion_plan_ref,completion_source_poll_checks=completion_checks_ref,retained_endpoint_source_manifest=retained_endpoint_source_ref,case_id=case_id,batch_plan=batch_plan_ref,batch_declared_task_entries=3,kind='isolated_windows_rgbd_render',purpose='complete_closure_task',task_clock_mode='physics',transport_policy=dict(schema=1,name='source_time_functional_30s_v1',warm_frame_wall_budget_sec=30.),session_id='render-'+uuid.uuid4().hex,cpu_fallback=False,physics_owner='Ubuntu',max_frames=5402,lifetime_sec=1800.,physics_output=str(link/'experiments'/name/'physics'),worker_files=descriptor['files'],source_manifest=reference(manifest),qualification=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),qualification_review=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),storage_binding=binding,windows_local_review_receipt=reference(C/'windows_review_receipt_r1235/receipt.json'),maximum_task_entries=1,scene_case=declared_case['scene_case'],contrast_total_task_entries=1,no_scene_search=True,automatic_retry=False,lift_tested=False)
write_new(render/'session.json',session)
command=['/usr/bin/python3','-B','-m','simulation_validation.render_broker','run','--session',str(render/'session.json'),'--access',str(ROOT/'access/access.json'),'--bundle',str(kit),'--output',str(render/'broker'),'--http-phase-trace']
m=C.parent
try:
    print(json.dumps(start(SimpleNamespace(output=link,source_manifest=manifest,
        base_kit=m/'simulation_full_supplement_20261107T045442Z/wsl_gpu_probe_r210/kit',
        sensor=m/'simulation_supplement_resume_20261107T023253Z/production_graph_r184/physics/public_sensor_stream/frame_000030',
        scene_manifest=m/'simulation_supplement_resume_20261107T023253Z/production_graph_r184/physics/scene/manifest.json',
        lifetime_sec=1800.))),flush=True)
    write_new(render/'startup_receipt.json',launch(render_unit,command,1830.))
    # Leave the full declared task resource window inside both finite data activations.
    end=time.monotonic()+min(95.,max(0.,status()['activation']['service_deadline_epoch_sec']-time.time()-1700.));roundtrip=link/'registration_dispatch/results.json'
    while time.monotonic()<end:
        h=status();rp=render/'broker/worker_status.json';rw=json.loads(rp.read_bytes()) if rp.exists() else {};render_fresh=rw.get('session_id')==session['session_id'] and rw.get('status')=='ready' and 0<=time.monotonic_ns()-rw.get('received_monotonic_ns',0)<6_000_000_000
        if render_fresh and roundtrip.exists() and h.get('worker_fresh') and json.loads(roundtrip.read_text()).get('status')=='ROUNDTRIP_PASSED':break
        time.sleep(.5)
    else:
        write_new(root/'dependency_not_ready.json',dict(worker_fresh=h.get('worker_fresh',False),
            renderer_fresh=render_fresh,task_started=False,automatic_retry=False));print('fresh CUDA or render dependency not ready; task not started');stop_owned(DISPATCH,link/'session.json');stop_owned(BROKER,link/'session.json');sys.exit(2)
    assert h['activation']['session_id']==json.loads((link/'session.json').read_text())['session_id']
    current_control()
    assert h['activation']['service_deadline_epoch_sec']-time.time()>1700
    from simulation_validation.render_wire_v2 import validate_renderer
    registration=json.loads((render/'broker/worker_registration.json').read_bytes());assert registration['files']==session['worker_files'];validate_renderer(registration['renderer'])
    assert json.loads((render/'broker/ready.json').read_bytes())['started_utc_ns']/1e9+1800-time.time()>1700
    write_new(root/'actual_worker.json',dict(worker=h['worker'],history_roundtrip=reference(roundtrip),renderer=reference(render/'broker/worker_registration.json'),renderer_status=rw))
    plan=argv[:];plan[plan.index('run')]='plan';p=subprocess.run(plan,capture_output=True,text=True,cwd=W)
    write_new(root/'plan.json',dict(argv=plan,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr));assert p.returncode==0,p.stderr
    storage.validate(root,expected=binding)
    cmd=['systemd-run','--user','--collect','--unit',unit,'--property=WorkingDirectory='+str(W),
        '--property=RuntimeMaxSec=1750','--property=TimeoutStopSec=15','--property=KillSignal=SIGINT',*argv]
    p=subprocess.run(cmd,capture_output=True,text=True)
    write_new(root/'start.json',dict(argv=cmd,returncode=p.returncode,stdout=p.stdout,stderr=p.stderr));assert p.returncode==0,p.stderr
    print('started '+unit,flush=True)

except BaseException as exc:
    # A failed new activation is sealed once and never reused.
    if unit_info(unit).get('ActiveState') in ('active','activating','deactivating'):
        write_new(root/'startup_owner_active.json',dict(error=repr(exc),task_unit=unit,data_services_untouched=True))
        raise
    import importlib.util
    cleanup_errors=[];render_stop=None
    helper=W/'.runtime/simulation_resume_r1017/render_stop_owned_r1092.py'
    try:
        assert reference(helper)['sha256']=='779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'
        spec=importlib.util.spec_from_file_location('owned_stop',helper);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
        render_stop=mod.stop_render_owned(render_unit,render/'session.json',render/'broker',timeout_sec=8.)
    except Exception as cleanup_exc:cleanup_errors.append(dict(service='render',error=repr(cleanup_exc)))
    for service in [DISPATCH,BROKER]:
        try:stop_owned(service,link/'session.json')
        except Exception as cleanup_exc:cleanup_errors.append(dict(service=service,error=repr(cleanup_exc)))
    write_new(root/'startup_failure.json',dict(type=type(exc).__name__,message=str(exc),render_stop=render_stop,cleanup_errors=cleanup_errors,automatic_retry=False))
    raise
