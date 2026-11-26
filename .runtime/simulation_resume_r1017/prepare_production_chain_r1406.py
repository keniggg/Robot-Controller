"""Freeze one new ordinary-production-candidate full-chain trial; no activation."""
import copy
from datetime import datetime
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
DEADLINE='2026-11-13T20:42:49Z'
DEADLINE_SEC=datetime.fromisoformat(DEADLINE.replace('Z','+00:00')).timestamp()
PAUSE_REQUEST=reference(C/'deadline_r1405/request.json')
assert PAUSE_REQUEST['sha256']=='f5f487daac951636ad450bdf27021103bcdbac1cdd97258c5197aaea99c917d8'
B=W/'.runtime/simulation_resume_r1017'
OUT=C/'production_full_chain_plan_r1406'
SOURCE=C/'source_manifest_r1403.json'
CHECKS=C/'production_loader_checks_r1404/results.json'
QROOT=C/'production_candidate_requalification_r1400'
LAUNCHER=B/'launch_production_chain_r1391.py'
REVIEWER=B/'review_production_chain_r1406.py'
PAUSE_TEMPLATE=B/'manual_pause_production_template_r1406.py'
PAUSE=B/'manual_pause_production_r1406.py'
SAMPLER=B/'load_production_chain_r1396.py'
RESUME=reference(C/'resume_r1384/authorization.json')
FACTOR='ordinary source-bound production-candidate modules replace isolated contact-baseline AST derivative; scene/fault/model/speed unchanged'

assert not OUT.exists() and not PAUSE.exists()
control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
assert control.get('user_paused') is False and control.get('resume')==RESUME
assert control.get('new_user_deadline')==DEADLINE and control.get('timed_pause_request')==PAUSE_REQUEST
assert DEADLINE_SEC-time.time()>1845.,'insufficient remaining user window for a new finite complete task'
source=json.loads(SOURCE.read_bytes())
for path,sha in source['canonical_source_sha256'].items():assert reference(path)['sha256']==sha,path
record_ref=source['production_candidate_record'];record=json.loads(checked_path(record_ref).read_bytes())
checks=json.loads(CHECKS.read_bytes())
assert checks['all_passed'] is True and checks['source_manifest']==reference(SOURCE)
assert checks['exact_collected_test_coverage'] is True and checks['total_cases']==checks['expected_total_cases']>0
assert checks['production_candidate_record']==record_ref and checks['real_import_probe']['passed'] is True
qualification=json.loads((QROOT/'results.json').read_bytes())
assert qualification['accepted'] is True and qualification['fresh_case_count']==7
assert qualification['source_manifest']==reference(SOURCE) and qualification['loader_checks']==reference(CHECKS)
assert qualification['production_candidate_record']==record_ref
qref=qualification['qualification'];seal=qualification['accepted_qualification']
q=json.loads(checked_path(qref).read_bytes());checked_path(seal)
actual_refs=[record_ref,reference(W/'simulation_validation/production_candidate_loader.py'),*record['modules'].values()]
assert q['qualified'] is True
assert all(q['binding']['sources'].get(r['path'])==r['sha256'] for r in actual_refs)
previous=reference(C/'runtime_review_r1365/results.json')
previous_doc=json.loads(checked_path(previous).read_bytes())
assert previous_doc['cleanup_complete'] is True and previous_doc.get('review_error') is None
baseline=reference(C/'runtime_review_r1349/results.json')
baseline_doc=json.loads(checked_path(baseline).read_bytes())
assert baseline_doc['simulation_phase_success'] is True and baseline_doc['cleanup_complete'] is True
assert baseline_doc['source_manifest']==reference(C/'source_manifest_r1341.json')
assert len(baseline_doc['checks'])==29 and all(baseline_doc['checks'].values())
for path in (LAUNCHER,REVIEWER,PAUSE_TEMPLATE,SAMPLER):assert path.is_file(),path
storage,binding=_storage(OUT,'ssd');OUT.mkdir()
master=copy.deepcopy(json.loads((C/'complete_batch_plan_r1344/criteria.json').read_bytes()))
case=copy.deepcopy(master['cases'][0])
case.update(launch_root=str(C/'production_full_chain_r1391'),link_root=str(C/'link_r1392'),
    render_root=str(C/'render_task_r1393'),task_name='production_full_chain_r1394',
    task_unit='simulation-production-full-chain-r1394.service',render_unit='simulation-render-data-r1393.service',
    review_output=str(C/'runtime_review_r1395'),runtime_plan=str(OUT/'runtime_criteria.json'),
    review_helper=str(REVIEWER),previous_review=previous['path'],only_new_factor=FACTOR)
assert case['case_id']=='A' and case['initial_scene']==reference(C/'rectangular_box_r873/box/catalog/centered_004/results.json')
assert case['world_object']==reference(C/'rectangular_box_r873/box/world.json') and case['geometry_preflight'] is None
master.update(cases=[case],source_manifest=reference(SOURCE),user_resume=RESUME,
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
    fresh_qualification_case_count=7,historical_model_reference_count=31,all_38_fresh=False,
    contact_geometry_baseline_candidate=False,
    only_new_factor=FACTOR,selection='one retained A initialization; no scene search or replacement',
    plan_helper=reference(__file__),launch_helper=reference(LAUNCHER),review_helper=reference(REVIEWER),
    load_helper=reference(SAMPLER),pause_template=reference(PAUSE_TEMPLATE),
    storage_binding=binding,hardware_connected=False,lift_tested=False,real_time_performance_accepted=False)
master['retained_original_batch_plan']=reference(C/'complete_batch_plan_r1344/criteria.json')
master['historical_completion_failed_repeat']=master.pop('previous_failed_repeat')
master['historical_completion_failed_review']=master.pop('previous_failed_review')
# Historical source/check references remain under their actual original sources.
# Their old maximum_correction_repeat_entries does not license a new retry.
write_new(OUT/'criteria.json',master)
master_ref=reference(OUT/'criteria.json')
runtime=copy.deepcopy(json.loads((C/'runtime_plan_r1350/criteria.json').read_bytes()))
runtime.update(created_utc_ns=time.time_ns(),source_manifest=reference(SOURCE),user_resume=RESUME,
    batch_plan=master_ref,case_id='A',batch_declared_task_entries=1,previous_run=previous,baseline_review=baseline,
    historical_quiesce_diagnosis=runtime['diagnosis'],diagnosis=reference(C/'production_candidate_checks_r1383/results.json'),
    historical_gripper_baseline=runtime['expected_baseline'],expected_baseline=baseline,
    historical_previous_performance=runtime['latest_actual_performance'],latest_actual_performance=reference(C/'realtime_assessment_r1376/report/results.json'),
    qualification=qref,phase_qualification=seal,qualification_reexecuted=True,
    qualification_sources_unchanged=False,actual_qualification_source_count=len(q['binding']['sources']),
    fresh_qualification_case_count=7,historical_model_reference_count=31,all_38_fresh=False,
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
    new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,required_total_chain_checks=29,
    real_time_performance_accepted=False,lift_tested=False,hardware_connected=False)
write_new(OUT/'runtime_criteria.json',runtime)
write_new(OUT/'owned_registry.json',dict(schema=1,batch_plan=master_ref,owned_tasks=[],owned_renders=[],owned_cuda=[],
    user_resume=RESUME,new_user_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,automatic_resume=False))
pause=PAUSE_TEMPLATE.read_text()
assert pause.count('@SOURCE_SHA@')==1 and pause.count('@MASTER_SHA@')==1
pause=pause.replace('@SOURCE_SHA@',reference(SOURCE)['sha256']).replace('@MASTER_SHA@',master_ref['sha256'])
with PAUSE.open('x') as stream:stream.write(pause)
compile(pause,str(PAUSE),'exec')
write_new(OUT/'owner_binding.json',dict(schema=1,batch_plan=master_ref,source_manifest=reference(SOURCE),
    registry_path=str(OUT/'owned_registry.json'),pause_helper=reference(PAUSE),pause_template=reference(PAUSE_TEMPLATE),
    runtime_plan=reference(OUT/'runtime_criteria.json'),maximum_task_entries=1,
    new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,
    no_services_started=True,hardware_connected=False,lift_tested=False))
storage.validate(OUT,expected=binding)
print(json.dumps(dict(plan=master_ref,runtime=reference(OUT/'runtime_criteria.json'),pause=reference(PAUSE),
    source=reference(SOURCE),services_started=False),ensure_ascii=False))
