"""Freeze one unchanged-A full-chain trial of the tested two-line perception caller."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import time

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
DEADLINE=None
PAUSE_REQUEST=None
B=W/'.runtime/simulation_resume_r1017'
OUT=C/'support_diagnostic_full_plan_r1595'
SOURCE=C/'source_manifest_r1592.json'
BASE_SOURCE=C/'source_manifest_r1403.json'
CONTROL_SOURCE=C/'source_manifest_r1562.json'
CHECKS=C/'production_loader_checks_r1404/results.json'
QROOT=C/'affinity_requalification_r1523'
QUALIFICATION_SOURCE=C/'source_manifest_r1521.json'
LAUNCHER=B/'launch_support_diagnostic_full_r1596.py'
REVIEWER=B/'review_support_diagnostic_full_r1600.py'
PAUSE_TEMPLATE=B/'manual_pause_support_diagnostic_template_r1595.py'
PAUSE=B/'manual_pause_support_diagnostic_r1595.py'
SAMPLER=B/'load_support_diagnostic_full_r1601.py'
RESUME=reference(C/'resume_r1513/authorization.json')
FACTOR='support_diagnostic_ticket_NPY_codec_only; source1592 measured recorder change; retainedclock1562/0.1ms/CPU2-4-2/scene/model/speed/observer8/algorithm/deadlines; no buffer'
SUPPORT=B/'support_diagnostic_trial_support_r1595.py'
sys.path.insert(0,str(Path(__file__).parent))
from support_diagnostic_trial_support_r1595 import prerequisite_records
import argparse
selection=argparse.ArgumentParser(description=__doc__)
selection.add_argument('--selected-single-factor',choices=('support_diagnostic_codec_only',),required=True)
selection.parse_args()
continuation=reference(C/'continue_r1578/authorization.json')
assert continuation['sha256']=='b2d8eb7fdeb1cc8ebf445704990928a2d3b301647723e93e3f1e80ab403c172d'
prerequisites=prerequisite_records()
assert prerequisites['absolute_budget_evidence']['budget_frozen'] is True
assert prerequisites['absolute_budget_evidence']['current_start_admission'] is True

assert not OUT.exists() and not PAUSE.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control.get('user_paused') is False and control.get('resume')==RESUME
assert control.get('new_user_deadline')==DEADLINE and control.get('timed_pause_request')==PAUSE_REQUEST
source=json.loads(SOURCE.read_bytes())
for path,sha in source['canonical_source_sha256'].items():assert reference(path)['sha256']==sha,path
record_ref=source['production_candidate_record'];record=json.loads(checked_path(record_ref).read_bytes())
checks=json.loads(CHECKS.read_bytes())
assert checks['all_passed'] is True and checks['source_manifest']==reference(BASE_SOURCE)
assert checks['exact_collected_test_coverage'] is True and checks['total_cases']==checks['expected_total_cases']>0
assert checks['production_candidate_record']==record_ref and checks['real_import_probe']['passed'] is True
qualification=json.loads((QROOT/'results.json').read_bytes())
assert qualification['accepted'] is True and qualification['fresh_case_count']==7
assert qualification['source_manifest']==reference(QUALIFICATION_SOURCE) and qualification['loader_checks']==reference(CHECKS)
assert qualification['production_candidate_record']==record_ref
qref=qualification['qualification'];seal=qualification['accepted_qualification']
q=json.loads(checked_path(qref).read_bytes());checked_path(seal)
actual_refs=[record_ref,reference(W/'simulation_validation/production_candidate_loader.py'),*record['modules'].values()]
assert q['qualified'] is True
assert all(q['binding']['sources'].get(r['path'])==r['sha256'] for r in actual_refs)
previous=reference(C/'runtime_review_r1589/results.json')
previous_doc=json.loads(checked_path(previous).read_bytes())
assert previous_doc['cleanup_complete'] is True and previous_doc.get('review_error') is None
assert previous_doc['simulation_phase_success'] is True and previous_doc['source_manifest']==reference(CONTROL_SOURCE)
assert previous_doc['original30_checks_passed'] is True and len(previous_doc['checks'])==32
assert previous_doc['candidate_full_phase_passed'] is True and previous_doc['all32_evidence_checks_passed'] is False
assert previous_doc['retained_thread_switch_binding']['passed'] is True
assert previous_doc['clock_publication_candidate_full_phase_passed'] is True and previous_doc['diagnostic_dataset_accepted'] is False
baseline=previous
for path in (LAUNCHER,REVIEWER,PAUSE_TEMPLATE,SAMPLER,SUPPORT):assert path.is_file(),path
storage,binding=_storage(OUT,'ssd');OUT.mkdir()
master=copy.deepcopy(json.loads((C/'clock_full_plan_r1579/criteria.json').read_bytes()))
case=copy.deepcopy(master['cases'][0])
case.update(launch_root=str(C/'support_diagnostic_full_r1596'),link_root=str(C/'link_r1597'),
    render_root=str(C/'render_task_r1598'),task_name='support_diagnostic_full_r1599',
    task_unit='simulation-support-diagnostic-full-r1599.service',render_unit='simulation-render-data-r1598.service',
    load_unit='simulation-support-diagnostic-load-r1601.service',load_output=str(C/'performance_r1601'),
    review_output=str(C/'runtime_review_r1600'),runtime_plan=str(OUT/'runtime_criteria.json'),
    review_helper=str(REVIEWER),previous_review=previous['path'],only_new_factor=FACTOR)
assert case['case_id']=='A' and case['initial_scene']==reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json')
assert case['world_object']==reference(C/'rectangular_box_r873/box/world.json') and case['geometry_preflight'] is None
master.update(standing_user_request_reference=continuation,new_explicit_user_request_received=False,
    independent_diagnostic_factor_entry=True,prior_clock_trial_closed=True,continuation=continuation,interrupted_prior_trial=prerequisites['interrupted_prior_trial'],
    selected_single_factor='support_diagnostic_codec_only',
    buffered_reader_candidate_enabled=False,graph_thread_switch_ms=.1,previous_graph_thread_switch_ms=.1,
    cases=[case],source_manifest=reference(SOURCE),user_resume=RESUME,
    maximum_complete_task_entries=1,maximum_correction_repeat_entries=0,
    automatic_retry=False,manual_case_launch_only=True,stop_on_infrastructure_failure=True,
    continue_on_declared_algorithm_rejection=False,new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,
    timed_pause_request=PAUSE_REQUEST,baseline_review=baseline,previous_review=previous,
    production_candidate_record=record_ref,production_candidate_loader_plan=reference(C/'production_loader_plan_r1386/criteria.json'),
    production_candidate_loader_checks=reference(CHECKS),production_candidate_requalification=reference(QROOT/'results.json'),
    production_candidate_test_correction=reference(C/'production_loader_test_correction_r1398/criteria.json'),
    production_candidate_probe_correction=reference(C/'production_loader_probe_correction_r1401/criteria.json'),
    production_candidate_worker_fixture_correction=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),
    actual_candidate_sources=actual_refs,qualification=qref,phase_qualification=seal,
    fresh_qualification_case_count=0,retained_qualification_case_count=7,qualification_reexecuted=False,
    qualification_sources_unchanged=True,qualification_execution_manifest=reference(QUALIFICATION_SOURCE),
    historical_model_reference_count=31,all_38_fresh=False,
    contact_geometry_baseline_candidate=False,
    only_new_factor=FACTOR,selection='one retained A initialization; no scene search or replacement',
    plan_helper=reference(__file__),launch_helper=reference(LAUNCHER),review_helper=reference(REVIEWER),
    load_helper=reference(SAMPLER),pause_template=reference(PAUSE_TEMPLATE),
    storage_binding=binding,hardware_connected=False,lift_tested=False,real_time_performance_accepted=False)
master['retained_original_batch_plan']=reference(C/'complete_batch_plan_r1344/criteria.json')
# Historical source/check references remain under their actual original sources.
# Their old maximum_correction_repeat_entries does not license a new retry.
master.update(cpu_policy_acceptance_separate_from_original30=True,cpu_policy_requires_actual_task_receipts=True,
    observation_difference='same bounded two-second affinity sampler/helper as1530; separate closure/diagnostic/performance outcomes',
    prerequisites=prerequisites,**{k:prerequisites[k] for k in ('codec_source_plan','sensor_stream_codec_record','codec_checks','codec_benchmark','absolute_budget_plan','arrival_source_plan','arrival_input_capture_record','arrival_checks','perception_candidate_record','perception_candidate_plan','retained_caller_checks','process_affinity_record','affinity_source_plan','affinity_checks','affinity_requalification','affinity_evidence_helper','arm_owner_review_helper','cpu_evidence_checks','arm_owner_evidence_checks','arm_owner_execution_receipt','clock_publication_plan','clock_publication_checks','support_diagnostic_plan','support_diagnostic_component','support_diagnostic_checks','support_diagnostic_validation','support_diagnostic_source_transition')},
    codec_support=reference(SUPPORT),paired_control_review=baseline,historical_success_reference=reference(C/'runtime_review_r1395/results.json'),
    fixed_sourceframe_replay_claimed=False,diagnostic_dataset_acceptance_separate_from_original30=True,
    caller_binding_acceptance_separate_from_original30=True,expected_physical_check_count=30,expected_diagnostic_check_count=1,expected_caller_binding_check_count=1,retained_original_a_review=reference(C/'runtime_review_r1349/results.json'),
    required_total_chain_checks=32,absolute_storage_acceptance='independent_monitored8GiB_growth_20GiB_floor_28GiB_admission_may_abort',
    old_relative_disk_gate_passed=False,old_relative_gate_failure_preserved=True)
write_new(OUT/'criteria.json',master)
master_ref=reference(OUT/'criteria.json')
runtime=copy.deepcopy(json.loads((C/'clock_full_plan_r1579/runtime_criteria.json').read_bytes()))
runtime.update(standing_user_request_reference=continuation,new_explicit_user_request_received=False,
    independent_diagnostic_factor_entry=True,prior_clock_trial_closed=True,continuation=continuation,interrupted_prior_trial=prerequisites['interrupted_prior_trial'],
    selected_single_factor='support_diagnostic_codec_only',
    buffered_reader_candidate_enabled=False,graph_thread_switch_ms=.1,previous_graph_thread_switch_ms=.1,
    created_utc_ns=time.time_ns(),source_manifest=reference(SOURCE),user_resume=RESUME,
    batch_plan=master_ref,case_id='A',batch_declared_task_entries=1,previous_run=previous,baseline_review=baseline,
    historical_quiesce_diagnosis=runtime['historical_quiesce_diagnosis'],diagnosis=reference(C/'production_candidate_checks_r1383/results.json'),
    historical_gripper_baseline=runtime['historical_gripper_baseline'],expected_baseline=baseline,
    historical_previous_performance=runtime['historical_previous_performance'],latest_actual_performance=baseline,
    qualification=qref,phase_qualification=seal,actual_qualification_source_count=len(q['binding']['sources']),
    fresh_qualification_case_count=0,retained_qualification_case_count=7,qualification_reexecuted=False,
    qualification_sources_unchanged=True,qualification_execution_manifest=reference(QUALIFICATION_SOURCE),
    historical_model_reference_count=31,all_38_fresh=False,
    maximum_complete_task_entries=1,maximum_fresh_complete_task_entries=1,
    maximum_correction_repeat_entries=0,automatic_retry=False,no_scene_search=True,stop_on_first_failure=True,
    only_new_factor=FACTOR,purpose='ordinary production-candidate supplemental-view through bilateral loaded closure and bounded no-lift terminal delivery',
    production_candidate_record=record_ref,production_candidate_loader_plan=reference(C/'production_loader_plan_r1386/criteria.json'),
    production_candidate_loader_checks=reference(CHECKS),production_candidate_requalification=reference(QROOT/'results.json'),
    production_candidate_test_correction=reference(C/'production_loader_test_correction_r1398/criteria.json'),
    production_candidate_probe_correction=reference(C/'production_loader_probe_correction_r1401/criteria.json'),
    production_candidate_worker_fixture_correction=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),
    actual_candidate_sources=actual_refs,contact_geometry_baseline_candidate=False,
    declared_initial_scene=case['initial_scene'],declared_world_object=case['world_object'],geometry_preflight=None,
    launch_helper=reference(LAUNCHER),review_helper=reference(REVIEWER),storage_binding=binding,
    source_message_bytes_and_timestamps_unchanged=True,original_deadlines_and_starts_unchanged=True,
    simulated_horizon_sec=360,outer_wall_sec=1700,closing_reserve_sec=60,
    new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,required_total_chain_checks=32,
    real_time_performance_accepted=False,lift_tested=False,hardware_connected=False)
runtime.update(cpu_policy_acceptance_separate_from_original30=True,cpu_policy_requires_actual_task_receipts=True,
    prerequisites=prerequisites,**{k:prerequisites[k] for k in ('codec_source_plan','sensor_stream_codec_record','codec_checks','codec_benchmark','absolute_budget_plan','arrival_source_plan','arrival_input_capture_record','arrival_checks','perception_candidate_record','perception_candidate_plan','retained_caller_checks','process_affinity_record','affinity_source_plan','affinity_checks','affinity_requalification','affinity_evidence_helper','arm_owner_review_helper','cpu_evidence_checks','arm_owner_evidence_checks','arm_owner_execution_receipt','clock_publication_plan','clock_publication_checks','support_diagnostic_plan','support_diagnostic_component','support_diagnostic_checks','support_diagnostic_validation','support_diagnostic_source_transition')},
    codec_support=reference(SUPPORT),paired_control_review=baseline,historical_success_reference=reference(C/'runtime_review_r1395/results.json'),
    fixed_sourceframe_replay_claimed=False,diagnostic_dataset_acceptance_separate_from_original30=True,
    caller_binding_acceptance_separate_from_original30=True,expected_physical_check_count=30,expected_diagnostic_check_count=1,expected_caller_binding_check_count=1,retained_original_a_review=reference(C/'runtime_review_r1349/results.json'))
write_new(OUT/'runtime_criteria.json',runtime)
write_new(OUT/'owned_registry.json',dict(schema=1,batch_plan=master_ref,owned_tasks=[],owned_renders=[],owned_cuda=[],owned_observers=[],
    user_resume=RESUME,new_user_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,automatic_resume=False))
pause=PAUSE_TEMPLATE.read_text()
assert pause.count('@SOURCE_SHA@')==1 and pause.count('@MASTER_SHA@')==1
pause=pause.replace('@SOURCE_SHA@',reference(SOURCE)['sha256']).replace('@MASTER_SHA@',master_ref['sha256'])
with PAUSE.open('x') as stream:stream.write(pause)
compile(pause,str(PAUSE),'exec')
write_new(OUT/'owner_binding.json',dict(schema=1,batch_plan=master_ref,source_manifest=reference(SOURCE),
    registry_path=str(OUT/'owned_registry.json'),pause_helper=reference(PAUSE),pause_template=reference(PAUSE_TEMPLATE),
    runtime_plan=reference(OUT/'runtime_criteria.json'),maximum_task_entries=1,
    standing_user_request_reference=continuation,new_explicit_user_request_received=False,independent_diagnostic_factor_entry=True,
    new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,
    no_services_started=True,hardware_connected=False,lift_tested=False))
storage.validate(OUT,expected=binding)
print(json.dumps(dict(plan=master_ref,runtime=reference(OUT/'runtime_criteria.json'),pause=reference(PAUSE),
    source=reference(SOURCE),services_started=False),ensure_ascii=False))
