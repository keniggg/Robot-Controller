"""Publish one owned observer-only experiment after isolated comparison checks."""
import argparse
import ast
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import stat
import sys
import tempfile
import time

from observer32_live_support import (
    AUTH, BASE, C, D, FACTOR, FILE, GIB, NEW, O, OLD, SOURCE_PLAN, W, load,
    prerequisite_records, retained_component, verify_live_transition,
)
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_session_service import BROKER, DISPATCH, unit_info
from simulation_validation.isolation import _storage


def replace_bytes(path, data):
    status = path.stat()
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.observer32-', delete=False) as handle:
        staged = Path(handle.name)
        handle.write(data)
    try:
        staged.chmod(stat.S_IMODE(status.st_mode))
        os.replace(staged,path)
    finally:
        if staged.exists():
            staged.unlink()


def write_bytes(path, data):
    with Path(path).open('xb') as handle:
        handle.write(data)
    assert Path(path).read_bytes()==data


def check_files(before, installed=False):
    expected = load(reference(before))['canonical_source_sha256']
    for path,digest in expected.items():
        if not installed and path==str(FILE):
            continue
        assert reference(path)['sha256']==digest, path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',nargs='?',choices=('plan','apply'),default='plan')
    parser.add_argument('--reviewer-sha256')
    args=parser.parse_args()
    tested,checks,lifecycle,auth,observed,arrival_record=retained_component()
    state=load(reference(C/'checkpoint/PAUSED.json'))
    assert state['user_paused'] is False and state['active_resume_authorization']==auth
    assert state['new_user_deadline'] is None and state['timed_pause_request'] is None
    assert reference(FILE)['sha256']==tested['original_archive']['sha256']
    assert not NEW.exists() and not O.exists()
    storage,binding=_storage(O,'ssd')
    assert binding==load(auth)['storage_binding']
    free=shutil.disk_usage(C).free
    assert free>=25*GIB//2
    closure_history=reference(C/'runtime_review_r1589/results.json')
    prior=reference(C/'prepare_delivery_full_plan_r1624/criteria.json')
    prior_runtime=reference(Path(prior['path']).parent/'runtime_criteria.json')
    old=load(prior)
    old_runtime=load(prior_runtime)
    assert old['source_manifest']==old_runtime['source_manifest']==reference(OLD)
    assert old['baseline_review']==old_runtime['baseline_review']==closure_history
    assert old['user_resume']==state['resume']
    case=old['cases'][0]
    assert [p['case_id'] for p in old['cases']]==['A'] and old['maximum_complete_task_entries']==1
    assert old['automatic_retry'] is False and old['manual_case_launch_only'] is True
    review=D/'review_observer32_full_r1651.py'
    launch=D/'launch_observer32_full_r1647.py'
    sampler=D/'load_observer32_full_r1652.py'
    support=D/'observer32_live_support.py'
    pause=D/'manual_pause_observer32_r1646.py'
    scope=('arrival recorder queue items 8 to 32 only; original measured inputs, task clocks, '
           'motion controller, model and acceptance gates retained')
    case.update(launch_root=str(C/'observer32_full_r1647'),link_root=str(C/'link_r1648'),
        render_root=str(C/'render_task_r1649'),task_name='observer32_full_r1650',
        task_unit='simulation-observer32-full-r1650.service',render_unit='simulation-render-data-r1649.service',
        load_unit='simulation-observer32-load-r1652.service',load_output=str(C/'performance_r1652'),
        review_output=str(C/'runtime_review_r1651'),runtime_plan=str(O/'runtime_criteria.json'),
        review_helper=str(review),previous_review=closure_history['path'],only_new_factor=scope)
    for key in ('launch_root','link_root','render_root','load_output','review_output'):
        assert not Path(case[key]).exists()
    if args.operation=='plan':
        print(json.dumps(dict(case=case,scope=scope,proved_offline=checks,available_gib=free/GIB,
            execution_started=False,writes_performed=False),ensure_ascii=False))
        return
    assert args.reviewer_sha256
    review_ref=reference(review)
    assert args.reviewer_sha256==review_ref['sha256']
    for unit in (case['task_unit'],case['render_unit'],case['load_unit'],BROKER,DISPATCH):
        assert unit_info(unit).get('ActiveState') not in ('activating','active','deactivating'),unit
    assert not pause.exists()
    trial_root=Path(prior['path']).parent
    old_pause=Path(load(reference(trial_root/'owner_binding.json'))['pause_helper']['path'])
    old_pause_ref=reference(old_pause)
    assert old_pause_ref==load(reference(trial_root/'owner_binding.json'))['pause_helper']
    old_budget=old['absolute_budget_plan']
    check_files(OLD)
    O.mkdir()
    write_bytes(NEW,checked_path(tested['source_manifest']).read_bytes())
    new=reference(NEW)
    assert new['sha256']==tested['source_manifest']['sha256']
    old_source=reference(OLD)
    trans_ref=write_new(O/'source_transition.json',dict(schema=1,previous_manifest=old_source,
        source_manifest=new,changed_sources=tested['changed_sources'],added_sources=tested['added_sources'],
        original_archive=tested['original_archive'],candidate_archive=tested['candidate_archive'],
        closed_prior_task=observed,continuation=auth,arrival_input_capture_record=arrival_record,
        observer32_component=checks,loader_history_checks=lifecycle,
        tested_source_plan=reference(SOURCE_PLAN),selected_single_factor=FACTOR,old_results_modified=False,
        physical_changes={},production_changes={},hardware_connected=False,lift_tested=False))
    saved_budget=load(old_budget)
    assert saved_budget['absolute_task_growth_budget_bytes']==7*GIB
    updated_budget=dict(saved_budget,source_manifest=new,previous_budget=old_budget,authorization=auth,
        available_bytes_at_freeze=free,storage_binding=binding)
    write_new(O/'absolute_budget.json',updated_budget)
    candidate=checked_path(tested['candidate_archive']).read_bytes()
    original=checked_path(tested['original_archive']).read_bytes()
    assert FILE.read_bytes()==original
    current=load(reference(C/'checkpoint/PAUSED.json'))
    assert current==state,'resume authorization changed during plan freeze'
    installed=False
    try:
        replace_bytes(FILE,candidate);installed=True
        verify_live_transition()
        assert reference(FILE)['sha256']==tested['candidate_archive']['sha256']
        prerequisites=prerequisite_records()
        common=dict(source_manifest=new,continuation=auth,standing_user_request_reference=auth,
            new_explicit_user_request_received=True,independent_diagnostic_factor_entry=True,
            selected_single_factor=FACTOR,only_new_factor=scope,baseline_review=closure_history,
            observer32_control_review=observed,observer32_component=checks,loader_history_checks=lifecycle,
            storage_binding=binding,launch_helper=reference(launch),review_helper=review_ref,
            plan_helper=reference(__file__),load_helper=reference(sampler),codec_support=reference(support),
            absolute_budget_plan=prerequisites['absolute_budget_plan'],arrival_source_plan=trans_ref,
            arrival_checks=checks,arrival_input_capture_record=arrival_record,prerequisites=prerequisites,
            new_user_deadline=None,timed_pause_request=None,user_pause_deadline=None)
        master=write_new(O/'criteria.json',dict(old,**common,retained_prior_master=prior))
        runtime=write_new(O/'runtime_criteria.json',dict(old_runtime,**common, batch_plan=master,
            created_utc_ns=time.time_ns()))
        write_new(O/'owned_registry.json',dict(schema=1,batch_plan=master,owned_tasks=[],owned_renders=[],
            owned_cuda=[],owned_observers=[],user_resume=state['resume'],new_user_deadline=None,
            timed_pause_request=None,automatic_resume=False))
        src=old_pause.read_text()
        changes={
            'prepare_delivery_full_plan_r1624':'observer32_full_plan_r1646',
            'source_manifest_r1621':'source_manifest_r1646',
            'simulation-prepare-delivery-full-r1628':'simulation-observer32-full-r1650',
            'simulation-prepare-delivery-load-r1630':'simulation-observer32-load-r1652',
            'performance_r1630':'performance_r1652',
            'pause_r1624':'pause_r1653',
            old_source['sha256']:new['sha256'],
            prior['sha256']:master['sha256'],
        }
        for before,after in changes.items():
            assert before in src,before
            src=src.replace(before,after)
        ast.parse(src)
        write_bytes(pause,src.encode('utf-8'))
        write_new(O/'owner_binding.json',dict(schema=1,batch_plan=master,source_manifest=new,
            registry_path=str(O/'owned_registry.json'),pause_helper=reference(pause),pause_template=old_pause_ref,
            runtime_plan=runtime,maximum_task_entries=1,standing_user_request_reference=auth,
            new_explicit_user_request_received=True,independent_diagnostic_factor_entry=True,
            new_user_deadline=None,user_pause_deadline=None,timed_pause_request=None,
            no_services_started=True,hardware_connected=False,lift_tested=False))
        assert load(reference(C/'checkpoint/PAUSED.json'))==state
        storage.validate(O,expected=binding)
        write_new(O/'source_application.json',dict(schema=1,transition=trans_ref,actual_writer=reference(FILE),
            trial_plan=master,at_utc=datetime.now(timezone.utc).isoformat(),reverted=False,automatic_retry=False))
    except BaseException as exc:
        if installed and FILE.read_bytes()==candidate:
            replace_bytes(FILE,original)
        write_new(O/'application_failure.json',dict(error=repr(exc),source_restored=FILE.read_bytes()==original))
        raise
    print(json.dumps(dict(plan=master,new_source=new,selected_factor=FACTOR,available_gib=free/GIB,
        launch_requested=False,hardware_connected=False),ensure_ascii=False))


if __name__=='__main__':
    main()
