"""Freeze one monitored may-abort resource stage; no source or physical changes."""
import copy,json,shutil,sys,time
from pathlib import Path
W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W));sys.path.insert(0,str(Path(__file__).parent))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
from support_diagnostic_trial_support_r1595 import component_evidence,arrival_checks_evidence,source_transition,capacity_evidence,CAPACITY_PLAN,RETAINED_CAPACITY,ANALYSIS,SOURCE,RESUME,C,CALLER_PLAN,ARRIVAL_CHECKS,affinity_prerequisites,diagnostic_prerequisites,RESOURCE_ASSESSMENT,RESOURCE_ASSESSMENT_SHA
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control.get('user_paused') is False and control.get('resume')==reference(RESUME)
assert control.get('new_user_deadline') is None and control.get('timed_pause_request') is None
source=json.loads(SOURCE.read_bytes());assert all(reference(p)['sha256']==h for p,h in source['canonical_source_sha256'].items())
assert not CAPACITY_PLAN.parent.exists()
components=component_evidence();wiring=arrival_checks_evidence();transition=source_transition();affinity=affinity_prerequisites();diagnostic=diagnostic_prerequisites()
old_ref=reference(RETAINED_CAPACITY);old=json.loads(checked_path(old_ref).read_bytes())
analysis_ref=old['analysis'];old_analysis=json.loads(checked_path(analysis_ref).read_bytes())
assessment_ref=reference(RESOURCE_ASSESSMENT);assert assessment_ref['sha256']==RESOURCE_ASSESSMENT_SHA
assessment=json.loads(checked_path(assessment_ref).read_bytes());selected=assessment['root_selected_single_trial_policy']
assert selected['growth_budget_bytes']==8*1024**3 and selected['floor_bytes']==20*1024**3
assert selected['admission_bytes']==28*1024**3 and selected['sample_period_sec']==2
assert assessment['assessment']['single_monitored_trial_with_resource_abort_reasonable'] is True
assert assessment['assessment']['complete_full_horizon_capacity_proven'] is False
assert assessment['assessment']['eightGiB_covers_latest_empirical_conservative_scenario'] is False
assert old['absolute_task_growth_budget_bytes']==12*1024**3 and old['ssd_available_floor_bytes']==20*1024**3
assert old['minimum_available_before_start_bytes']==32*1024**3 and old['monitor_period_sec']==2
storage,binding=_storage(CAPACITY_PLAN.parent,'ssd')
changes={k:[old['storage_binding'].get(k),binding.get(k)] for k in set(old['storage_binding'])|set(binding) if old['storage_binding'].get(k)!=binding.get(k)}
assert set(changes)<={'mount_id','device'} and binding['filesystem_uuid']==old['storage_binding']['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
assert shutil.disk_usage(C).free>=28*1024**3
CAPACITY_PLAN.parent.mkdir()
write_new(ANALYSIS,dict(schema=1,source_manifest=reference(SOURCE),storage_binding=binding,
    retained_analysis=analysis_ref,resource_assessment=assessment_ref,operational_storage_rebind=changes,
    old_empirical_projection=assessment['old_empirical_projection'],
    refreshed_conservative_projection=assessment['current_measured_maxima_scenario'],
    complete_full_horizon_capacity_proven=False,old_projection_not_rewritten=True,
    no_diagnostic_codec_savings_credited=True,resource_stop_is_not_hard_byte_ceiling=True))
plan=copy.deepcopy(old)
plan.pop('observer_bytes_included_in_same_12GiB',None)
plan.update(target=str(CAPACITY_PLAN),prepared_utc_ns=time.time_ns(),source_manifest=reference(SOURCE),
    user_resume=reference(RESUME),standing_user_request_reference=control['continuation'],
    new_explicit_user_request_received=False,analysis=reference(ANALYSIS),storage_binding=binding,
    retained_budget_plan=old_ref,retained_analysis=analysis_ref,operational_storage_rebind=changes,
    arrival_source_plan=reference(CALLER_PLAN),arrival_checks=reference(ARRIVAL_CHECKS),
    arrival_input_capture_record=source['arrival_input_capture_record'],perception_candidate_record=source['perception_candidate_record'],
    immediate_predecessor=reference(C/'runtime_review_r1589/results.json'),predecessor_phase_passed=True,
    resource_assessment=assessment_ref,independent_resource_stage=True,
    absolute_task_growth_budget_bytes=8*1024**3,ssd_available_floor_bytes=20*1024**3,
    minimum_available_before_start_bytes=28*1024**3,monitor_period_sec=2,
    monitor_stop_floor_formula='max(20 GiB, launch_available_bytes - 8 GiB)',
    observer_bytes_included_in_task_budget=True,complete_full_horizon_capacity_proven=False,
    refreshed_conservative_projection_bytes=assessment['current_measured_maxima_scenario']['projection_bytes'],
    resource_stop_may_abort_task=True,resource_stop_is_separate_from_algorithm_failure=True,
    resource_stop_cannot_count_as_pass=True,old12GiB_32GiB_policy_rewritten=False,
    diagnostic_source_change_separately_declared=True,budget_change_modifies_source_or_algorithm=False)
plan.pop('source_or_algorithm_or_sensor_or_physics_changes',None)
plan['budget_policy_changes_source_or_algorithm_or_sensor_or_physics']=False
plan.update(affinity);plan.update(diagnostic)
write_new(CAPACITY_PLAN,plan)
write_new(CAPACITY_PLAN.parent/'freeze_receipt.json',dict(schema=1,plan=reference(CAPACITY_PLAN),retained_budget_plan=old_ref,
    helper=reference(__file__),frozen_utc_ns=time.time_ns(),source_manifest=reference(SOURCE),user_resume=reference(RESUME),
    resource_assessment=assessment_ref,available_bytes_at_freeze=shutil.disk_usage(C).free,storage_binding=binding,
    old_relative_gate_failure_preserved=True,old_analysis_and_plan_unchanged=True,
    services_started=False,physics_started=False,hardware_connected=False,lift_tested=False))
capacity=capacity_evidence();assert capacity['budget_frozen'] and capacity['current_start_admission']
storage.validate(CAPACITY_PLAN.parent,expected=binding)
print(json.dumps(dict(absolute_budget_plan=reference(CAPACITY_PLAN),services_started=False,physics_started=False),ensure_ascii=False))
