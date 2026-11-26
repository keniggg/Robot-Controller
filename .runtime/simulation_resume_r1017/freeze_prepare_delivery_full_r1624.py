"""Freeze the reviewed source, storage and ownership for one A comparison."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys
import time

W = Path(__file__).resolve().parents[2]
B = Path(__file__).parent
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage
from prepare_delivery_trial_support_r1624 import (C, SOURCE, CHECKS, CAPACITY_PLAN,
    ADMISSION, GROWTH, FLOOR, PRIOR_MASTER, prerequisite_records, read)

AUTH = reference(C/'continue_r1618/authorization.json')
OUT = C/'prepare_delivery_full_plan_r1624'
LAUNCH = B/'launch_prepare_delivery_full_r1625.py'
LOAD = B/'load_prepare_delivery_full_r1630.py'
REVIEW = B/'review_prepare_delivery_full_r1629.py'
PAUSE_TEMPLATE = B/'manual_pause_support_diagnostic_template_r1595.py'
PAUSE = B/'manual_pause_prepare_delivery_r1624.py'
STAGED = B/'staging_resume_r1618/prepare_delivery_full_task/PREPARATION.json'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--expected-reviewer-sha256', required=True)
    p.add_argument('--expected-launch-preparation-sha256', required=True)
    a=p.parse_args()
    assert not OUT.exists() and not PAUSE.exists() and not CAPACITY_PLAN.parent.exists()
    assert reference(REVIEW)['sha256']==a.expected_reviewer_sha256
    staging=reference(STAGED)
    assert staging['sha256']==a.expected_launch_preparation_sha256
    stage=read(staging)
    for path in (LAUNCH, LOAD):
        assert reference(path)['sha256']==reference(STAGED.parent/path.name)['sha256']
    source=reference(SOURCE)
    check=reference(CHECKS)
    assert read(check)['all_passed'] and read(check)['source_manifest']==source
    assert read(check)['executed']==98
    kept=reference(PRIOR_MASTER)
    master=copy.deepcopy(read(kept))
    runtime=copy.deepcopy(read(reference(PRIOR_MASTER.parent/'runtime_criteria.json')))
    control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
    assert control.get('continuation')==reference(C/'continue_r1578/authorization.json')
    assert control['user_paused'] is False and master['user_resume']==control['resume']
    assert control['new_user_deadline'] is None and control['timed_pause_request'] is None
    success=reference(C/'runtime_review_r1589/results.json')
    failed=reference(C/'runtime_review_r1600/results.json')
    assert read(success)['candidate_full_phase_passed'] is True
    assert read(failed)['candidate_full_phase_passed'] is False
    history=reference(C/'performance_r1585/results.json')
    measured=read(history)['maximum_global_growth_observed_bytes']
    assert 0 < measured < GROWTH
    free=shutil.disk_usage(C).free
    assert free>=ADMISSION, ('SSD free below predeclared admission',free,ADMISSION)
    storage,binding=_storage(CAPACITY_PLAN.parent,'ssd')
    assert binding['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
    CAPACITY_PLAN.parent.mkdir()
    write_new(CAPACITY_PLAN,dict(schema=1,source_manifest=source,
        prepare_delivery_checks=check,authorization=AUTH,
        absolute_task_growth_budget_bytes=GROWTH,ssd_available_floor_bytes=FLOOR,
        minimum_available_before_start_bytes=ADMISSION,monitor_period_sec=2,
        monitor_stop_floor_formula='max(5.5 GiB, launch_available_bytes - 7 GiB)',
        measured_prior_complete_A_max_growth_bytes=measured,prior_complete_A_sampling=history,
        previous_budget=master['absolute_budget_plan'],available_bytes_at_freeze=free,
        resource_stop_may_abort_task=True,resource_stop_is_not_hard_byte_ceiling=True,
        resource_stop_is_separate_from_algorithm_failure=True,resource_stop_cannot_count_as_pass=True,
        complete_full_horizon_capacity_proven=False,storage_binding=binding,cleanup_performed=False))
    prerequisites=prerequisite_records()
    new_keys=('absolute_budget_plan','prepare_delivery_plan','prepare_delivery_checks','prepare_delivery_source_transition')
    helpers=dict(launch_helper=reference(LAUNCH),review_helper=reference(REVIEW),load_helper=reference(LOAD),
                 codec_support=reference(B/'prepare_delivery_trial_support_r1624.py'))
    factor='bounded first driver PREPARE delivery guard only; source1621 vs latest failed1599/source1592'
    common=dict(source_manifest=source, continuation=AUTH, standing_user_request_reference=AUTH,
        prepare_delivery_candidate=True, selected_single_factor='prepare_delivery_candidate_only',
        new_explicit_user_request_received=True, independent_diagnostic_factor_entry=False,
        observed_control_review=failed, baseline_review=success, only_new_factor=factor,
        prerequisites=prerequisites,storage_binding=binding,
        **{key:prerequisites[key] for key in new_keys},**helpers)
    case=master['cases'][0]
    case.update(launch_root=str(C/'prepare_delivery_full_r1625'),link_root=str(C/'link_r1626'),
        render_root=str(C/'render_task_r1627'),task_name='prepare_delivery_full_r1628',
        task_unit='simulation-prepare-delivery-full-r1628.service',render_unit='simulation-render-data-r1627.service',
        load_unit='simulation-prepare-delivery-load-r1630.service',load_output=str(C/'performance_r1630'),
        review_output=str(C/'runtime_review_r1629'),runtime_plan=str(OUT/'runtime_criteria.json'),
        review_helper=str(REVIEW),previous_review=success['path'],only_new_factor=factor)
    assert [case['case_id']]==['A'] and master['maximum_complete_task_entries']==1
    master.update(common, retained_launch_preparation=staging, plan_helper=reference(__file__),
        previous_review=success,retained_prior_master=kept, user_pause_deadline=None,
        absolute_storage_acceptance='independent_monitored7GiB_growth_5.5GiB_floor_12.5GiB_admission_may_abort')
    runtime.update(common, previous_run=success, created_utc_ns=time.time_ns())
    storage.validate(CAPACITY_PLAN.parent,expected=binding)
    storage.validate(OUT.parent,expected=binding)
    OUT.mkdir()
    master_ref=write_new(OUT/'criteria.json',master)
    runtime_ref=write_new(OUT/'runtime_criteria.json',dict(runtime,batch_plan=master_ref))
    write_new(OUT/'owned_registry.json',dict(schema=1,batch_plan=master_ref,
        owned_tasks=[],owned_renders=[],owned_cuda=[],owned_observers=[],user_resume=control['resume'],
        new_user_deadline=None,timed_pause_request=None,automatic_resume=False))
    substitutions={'support_diagnostic_full_plan_r1595':'prepare_delivery_full_plan_r1624',
        'source_manifest_r1592':'source_manifest_r1621',
        'simulation-support-diagnostic-full-r1599':'simulation-prepare-delivery-full-r1628',
        'simulation-support-diagnostic-load-r1601':'simulation-prepare-delivery-load-r1630',
        'performance_r1601':'performance_r1630','pause_r1595':'pause_r1624',
        '@SOURCE_SHA@':source['sha256'],'@MASTER_SHA@':master_ref['sha256']}
    pause=PAUSE_TEMPLATE.read_text()
    for old,new in substitutions.items():
        assert pause.count(old)==1,old
        pause=pause.replace(old,new)
    compile(pause,str(PAUSE),'exec')
    with PAUSE.open('x') as f: f.write(pause)
    write_new(OUT/'owner_binding.json',dict(schema=1,batch_plan=master_ref,source_manifest=source,
        registry_path=str(OUT/'owned_registry.json'),pause_helper=reference(PAUSE),pause_template=reference(PAUSE_TEMPLATE),
        runtime_plan=runtime_ref,maximum_task_entries=1,standing_user_request_reference=AUTH,
        new_explicit_user_request_received=True,independent_diagnostic_factor_entry=False,
        new_user_deadline=None,user_pause_deadline=None,timed_pause_request=None,
        no_services_started=True,hardware_connected=False,lift_tested=False))
    storage.validate(OUT,expected=binding)
    print(json.dumps(dict(plan=master_ref,runtime=runtime_ref,remaining_gib=free/2**30,
        reviewer=reference(REVIEW),physics_started=False),ensure_ascii=False))


if __name__=='__main__':
    main()
