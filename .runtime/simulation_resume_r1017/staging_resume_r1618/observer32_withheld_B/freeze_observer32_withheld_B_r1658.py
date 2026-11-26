"""Freeze a single B input variant of the accepted source1646 A task."""
import argparse
import ast
import json
from pathlib import Path
import shutil
import sys
import time

D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parent/'observer32_full'))
from observer32_live_support import (
    AUTH, C, GIB, NEW, O as A_PLAN, prerequisite_records, verify_live_transition, load,
)
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.gpu_session_service import BROKER, DISPATCH, unit_info
from simulation_validation.isolation import _storage

O=C/'observer32_withheld_B_plan_r1658'
REVIEW=D/'review_observer32_withheld_B_r1661.py'
LAUNCH=D/'launch_observer32_withheld_B_r1658.py'
SAMPLER=D/'load_observer32_withheld_B_r1662.py'
PAUSE=D/'manual_pause_observer32_withheld_B_r1658.py'
PREVIOUS_REVIEW = C/'runtime_review_r1656/results.json'
B_ROBUSTNESS_SCOPE = 'only the previously frozen B target translation of +10 mm along world Y'


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',nargs='?',choices=('plan','freeze'),default='plan')
    parser.add_argument('--reviewer-sha256')
    args=parser.parse_args()
    assert not O.exists() and not PAUSE.exists()
    auth=reference(AUTH)
    state=load(reference(C/'checkpoint/PAUSED.json'))
    assert state['user_paused'] is False and state['active_resume_authorization']==auth
    assert state['new_user_deadline'] is None and state['timed_pause_request'] is None
    source=reference(NEW)
    transition=verify_live_transition()
    assert transition['source_manifest']==source
    previous=reference(PREVIOUS_REVIEW)
    baseline=load(previous)
    assert baseline['source_manifest']==source and baseline['case_id']=='A'
    assert baseline['all32_evidence_checks_passed'] is True and baseline['simulation_phase_success'] is True
    assert baseline['cleanup_complete'] and not baseline['lift_tested'] and not baseline['hardware_acceptance']
    assert len(baseline['checks'])==32 and all(v is True for v in baseline['checks'].values())
    initial=reference(C/'initial_pose_preflight_r1302/B/results.json')
    optical=reference(C/'initial_pose_preflight_r1302/B/geometric_acceptance.json')
    assert initial['sha256']=='4ddd1d070ae6cf682940f583fe2f752db19919b2b1bd2f99eb4fd145b722a7ed'
    assert optical['sha256']=='c8666988d92dbf7e1601570b3eaad2129bbbe980e1e9c12ab8497183503e7159'
    i=load(initial)
    p=load(optical)
    assert i['case_id']=='B' and i['world_translation_m']==[0.,.01,0.] and i['world_z_rotation_deg']==0.
    assert i['hardware_connected'] is False and i['object_truth_to_algorithm'] is False
    assert i['initial_qpos_assignments'] and i['center_and_visibility_preflight_passed']
    assert not i['real_mj_step_calls'] and not i['grasp_executed']
    assert p['initial_scene']==initial and p['passed'] is True and not p['real_mj_step_calls']
    historical=[reference(C/f'runtime_review_r{n}/results.json') for n in (1357,1415)]
    assert all(load(r)['case_id']=='B' and load(r)['simulation_phase_success'] is True for r in historical)
    old_ref=reference(A_PLAN/'criteria.json')
    main_doc=load(old_ref)
    runtime_doc=load(reference(A_PLAN/'runtime_criteria.json'))
    case=main_doc['cases'][0]
    assert case['case_id']=='A' and main_doc['source_manifest']==runtime_doc['source_manifest']==source
    assert case['world_object']==p['world_object']==i['world_object_configuration']
    assert i['original_initial_scene']==case['initial_scene']
    case.update(case_id='B',initial_scene=initial,geometry_preflight=optical,
        launch_root=str(C/'observer32_withheld_B_r1658'),link_root=str(C/'link_r1659'),
        render_root=str(C/'render_task_r1660'),task_name='observer32_withheld_B_r1661',
        task_unit='simulation-observer32-withheld-b-r1661.service',render_unit='simulation-render-data-r1660.service',
        load_unit='simulation-observer32-withheld-b-load-r1662.service',load_output=str(C/'performance_r1662'),
        review_output=str(C/'runtime_review_r1661'),runtime_plan=str(O/'runtime_criteria.json'),
        review_helper=str(REVIEW),previous_review=previous['path'],scene_case='B_world_y_plus_10mm',
        only_new_factor=B_ROBUSTNESS_SCOPE)
    assert all(not Path(case[k]).exists() for k in ('launch_root','link_root','render_root','load_output','review_output'))
    storage,binding=_storage(O,'ssd')
    assert binding==load(auth)['storage_binding']
    available=shutil.disk_usage(C).free
    assert available>=25*GIB//2
    if args.operation=='plan':
        print(json.dumps(dict(case=case,source=source,accepted_current_A=previous,
            previous_B=historical,available_gib=available/GIB,execution_started=False),ensure_ascii=False))
        return
    reviewer=reference(REVIEW)
    assert reviewer['sha256']==args.reviewer_sha256
    for owner in (case['task_unit'],case['render_unit'],case['load_unit'],BROKER,DISPATCH,
            'simulation-observer32-full-r1650.service','simulation-render-data-r1649.service','simulation-render-data-r1657.service'):
        assert unit_info(owner).get('ActiveState') not in ('active','activating','deactivating'), owner
    prerequisites=prerequisite_records()
    for file_path,expected in load(source)['canonical_source_sha256'].items():
        assert reference(file_path)['sha256']==expected,file_path
    O.mkdir()
    old_budget=main_doc['absolute_budget_plan']
    budget=dict(load(old_budget),authorization=auth,source_manifest=source,previous_budget=old_budget,
        available_bytes_at_freeze=available,storage_binding=binding)
    budget_ref=write_new(O/'absolute_budget.json',budget)
    prerequisites.update(absolute_budget_plan=budget_ref,
        absolute_budget_evidence=dict(budget,plan=budget_ref,budget_frozen=True,
            current_available_bytes=available,current_start_admission=True))
    common=dict(source_manifest=source,continuation=auth,standing_user_request_reference=auth,
        independent_diagnostic_factor_entry=False,selected_single_factor='withheld_B_initial_pose_only',
        only_new_factor=B_ROBUSTNESS_SCOPE,baseline_review=previous,paired_control_review=previous,
        historical_b_reviews=historical,geometry_preflight=optical,
        observer_same_source_as_A=True,storage_binding=binding,absolute_budget_plan=budget_ref,
        launch_helper=reference(LAUNCH),review_helper=reviewer,plan_helper=reference(__file__),
        load_helper=reference(SAMPLER),prerequisites=prerequisites)
    master=write_new(O/'criteria.json',dict(main_doc,**common,previous_review=previous,retained_prior_master=old_ref))
    runtime=write_new(O/'runtime_criteria.json',dict(runtime_doc,**common,batch_plan=master,
        previous_run=previous,declared_initial_scene=initial,declared_world_object=case['world_object'],
        case_id='B',scene_case=case['scene_case'],created_utc_ns=time.time_ns()))
    write_new(O/'owned_registry.json',dict(schema=1,batch_plan=master,owned_tasks=[],owned_renders=[],owned_cuda=[],
        owned_observers=[],user_resume=state['resume'],new_user_deadline=None,timed_pause_request=None,automatic_resume=False))
    prior_pause=load(reference(A_PLAN/'owner_binding.json'))['pause_helper']
    code=checked_path(prior_pause).read_text()
    replacements={
        'observer32_full_plan_r1646':'observer32_withheld_B_plan_r1658',
        'simulation-observer32-full-r1650':'simulation-observer32-withheld-b-r1661',
        'simulation-observer32-load-r1652':'simulation-observer32-withheld-b-load-r1662',
        'performance_r1652':'performance_r1662',
        'pause_r1653':'pause_r1663',
        "==['A']":"==['B']",
        old_ref['sha256']:master['sha256'],
    }
    for before,after in replacements.items():
        assert before in code,before
        code=code.replace(before,after)
    ast.parse(code)
    with PAUSE.open('x') as h:h.write(code)
    write_new(O/'owner_binding.json',dict(schema=1,batch_plan=master,source_manifest=source,
        registry_path=str(O/'owned_registry.json'),pause_helper=reference(PAUSE),pause_template=prior_pause,
        runtime_plan=runtime,maximum_task_entries=1,standing_user_request_reference=auth,
        new_explicit_user_request_received=True,independent_diagnostic_factor_entry=False,
        new_user_deadline=None,user_pause_deadline=None,timed_pause_request=None,
        no_services_started=True,hardware_connected=False,lift_tested=False))
    assert load(reference(C/'checkpoint/PAUSED.json'))==state
    storage.validate(O,expected=binding)
    print(json.dumps(dict(plan=master,accepted_current_A=previous,case='B',launch_requested=False),ensure_ascii=False))


if __name__=='__main__':
    main()
