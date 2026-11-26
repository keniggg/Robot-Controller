"""One manually invoked, frozen ordinary-production-candidate trial; no retry loop."""
import copy
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
from types import SimpleNamespace
import uuid

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade');sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference,write_new
from simulation_validation.isolation import _storage
from simulation_validation.batch import resources
from simulation_validation.gpu_session_service import start,status,launch,unit_info,ROOT,stop_owned,BROKER,DISPATCH
from simulation_validation.experiment_capture import atomic_json

C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
DEADLINE=None
PAUSE_REQUEST=None
B=W/'.runtime/simulation_resume_r1017'
D=Path(__file__).resolve().parent
MASTER=C/'observer32_withheld_B_plan_r1658/criteria.json'
MANIFEST=C/'source_manifest_r1646.json'
BASELINE_MANIFEST=C/'source_manifest_r1621.json'
BASE_SOURCE=C/'source_manifest_r1403.json'
CONTROL_SOURCE=MANIFEST
ARGUMENT_SOURCE=C/'source_manifest_r1592.json'
QROOT=C/'affinity_requalification_r1523'
QUALIFICATION_SOURCE=C/'source_manifest_r1521.json'
CHECKS=C/'production_loader_checks_r1404/results.json'
SUPPORT=D.parent/'observer32_full/observer32_live_support.py'
LOAD_UNIT='simulation-observer32-withheld-b-load-r1662.service'
SAMPLER=D/'load_observer32_withheld_B_r1662.py'
sys.path.insert(0,str(Path(__file__).parent))
sys.path.insert(0,str(SUPPORT.parent))
from observer32_live_support import prerequisite_records as prior_prerequisites, verify_live_transition

def prerequisite_records():
    records=prior_prerequisites()
    budget_ref=reference(MASTER.parent/'absolute_budget.json')
    budget=json.loads(checked_path(budget_ref).read_bytes())
    assert budget['source_manifest']==reference(MANIFEST)
    assert budget['authorization']==reference(C/'continue_r1642/authorization.json')
    assert budget['absolute_task_growth_budget_bytes']==7*1024**3
    assert budget['ssd_available_floor_bytes']==11*1024**3//2
    assert budget['minimum_available_before_start_bytes']==25*1024**3//2
    free=shutil.disk_usage(C).free
    records.update(absolute_budget_plan=budget_ref,
        absolute_budget_evidence=dict(budget,plan=budget_ref,budget_frozen=True,
            current_available_bytes=free,current_start_admission=free>=25*1024**3//2))
    return records
LIVE=('active','activating','deactivating')
prerequisites=prerequisite_records()
assert prerequisites['absolute_budget_evidence']['budget_frozen'] is True
assert prerequisites['absolute_budget_evidence']['current_start_admission'] is True
master_ref=reference(MASTER);master=json.loads(checked_path(master_ref).read_bytes())
resume_ref=reference(C/'resume_r1513/authorization.json')
assert master['source_manifest']==reference(MANIFEST) and master['user_resume']==resume_ref
assert master['maximum_complete_task_entries']==1 and master['automatic_retry'] is False
assert master['manual_case_launch_only'] is True and [x['case_id'] for x in master['cases']]==['B']
case=master['cases'][0]
expected=dict(launch_root=str(C/'observer32_withheld_B_r1658'),link_root=str(C/'link_r1659'),
    render_root=str(C/'render_task_r1660'),task_name='observer32_withheld_B_r1661',
    task_unit='simulation-observer32-withheld-b-r1661.service',render_unit='simulation-render-data-r1660.service',
    load_unit=LOAD_UNIT,load_output=str(C/'performance_r1662'),
    review_output=str(C/'runtime_review_r1661'),runtime_plan=str(MASTER.parent/'runtime_criteria.json'))
assert all(case[k]==v for k,v in expected.items())
root=Path(case['launch_root']);link=Path(case['link_root']);render=Path(case['render_root'])
unit=case['task_unit'];render_unit=case['render_unit'];name=case['task_name']
assert all(not p.exists() for p in (root,link,render))
runtime_path=Path(case['runtime_plan']);runtime=json.loads(runtime_path.read_bytes())
source=json.loads(MANIFEST.read_bytes())
observer_transition=verify_live_transition()
assert master['observer32_control_review']==runtime['observer32_control_review']==observer_transition['closed_prior_task']
for path,sha in source['canonical_source_sha256'].items():assert reference(path)['sha256']==sha,path
record_ref=source['production_candidate_record'];record=json.loads(checked_path(record_ref).read_bytes())
assert master['production_candidate_record']==runtime['production_candidate_record']==record_ref
assert master['launch_helper']==reference(__file__)
owner=json.loads((MASTER.parent/'owner_binding.json').read_bytes())
assert owner['batch_plan']==master_ref and owner['source_manifest']==reference(MANIFEST)
assert owner['runtime_plan']==reference(runtime_path)
checked_path(owner['pause_helper'])
assert owner['maximum_task_entries']==1 and owner['no_services_started'] is True
assert owner.get('new_user_deadline')==DEADLINE and owner.get('user_pause_deadline')==DEADLINE
assert owner.get('timed_pause_request')==PAUSE_REQUEST
for doc in (master,runtime):
    assert doc.get('new_user_deadline')==DEADLINE and doc.get('user_pause_deadline')==DEADLINE
    assert doc.get('timed_pause_request')==PAUSE_REQUEST
    assert doc['production_candidate_loader_checks']==reference(CHECKS)
    assert doc['production_candidate_requalification']==reference(QROOT/'results.json')
    assert doc['contact_geometry_baseline_candidate'] is False
checks=json.loads(CHECKS.read_bytes())
assert checks['all_passed'] is True and checks['exact_collected_test_coverage'] is True
assert checks['source_manifest']==reference(BASE_SOURCE) and checks['production_candidate_record']==record_ref
qreview=json.loads((QROOT/'results.json').read_bytes())
assert qreview['accepted'] is True and qreview['fresh_case_count']==7
assert qreview['source_manifest']==reference(QUALIFICATION_SOURCE) and qreview['loader_checks']==reference(CHECKS)
qualification=checked_path(qreview['accepted_qualification'])
q=json.loads(checked_path(qreview['qualification']).read_bytes())
assert q['qualified'] is True
assert runtime['qualification']==qreview['qualification'] and runtime['phase_qualification']==reference(qualification)
actual_refs=[record_ref,reference(W/'simulation_validation/production_candidate_loader.py'),*record['modules'].values()]
assert all(q['binding']['sources'].get(r['path'])==r['sha256'] for r in actual_refs)
previous_ref=reference(C/'runtime_review_r1656/results.json')
previous=json.loads(checked_path(previous_ref).read_bytes())
assert case['previous_review']==previous_ref['path'] and runtime['previous_run']==previous_ref
assert previous['cleanup_complete'] is True and previous.get('review_error') is None
assert master['baseline_review']==runtime['baseline_review']==previous_ref
assert previous['simulation_phase_success'] is True and previous['source_manifest']==reference(CONTROL_SOURCE)
assert previous['original30_checks_passed'] is True and len(previous['checks'])==32
assert previous['candidate_full_phase_passed'] is True and previous['retained_thread_switch_binding']['passed'] is True
assert previous['clock_publication_candidate_full_phase_passed'] is True and previous['diagnostic_dataset_accepted'] is True
assert previous['all32_evidence_checks_passed'] is True
observed_ref=reference(C/'runtime_review_r1600/results.json')
observed=json.loads(checked_path(observed_ref).read_bytes())
assert observed['cleanup_complete'] is True and observed.get('review_error') is None
assert observed['source_manifest']==reference(ARGUMENT_SOURCE) and observed['simulation_phase_success'] is False
assert master['observed_control_review']==runtime['observed_control_review']==observed_ref
assert master['prepare_delivery_candidate'] is runtime['prepare_delivery_candidate'] is True
initial=checked_path(case['initial_scene']);world=checked_path(case['world_object'])
assert initial==C/'initial_pose_preflight_r1302/B/results.json'
assert case['geometry_preflight']==reference(C/'initial_pose_preflight_r1302/B/geometric_acceptance.json')
assert world==C/'rectangular_box_r873/box/world.json'
initial_doc=json.loads(initial.read_bytes())
assert initial_doc['world_translation_m']==[0.,.01,0.] and initial_doc['world_z_rotation_deg']==0.
assert initial_doc['center_and_visibility_preflight_passed'] is True and initial_doc['grasp_executed'] is False
assert initial_doc['real_mj_step_calls']==0 and initial_doc['world_object_configuration']==case['world_object']

def current_control(minimum_remaining_sec=0.):
    control=json.loads((C/'checkpoint/PAUSED.json').read_bytes())
    assert control.get('user_paused') is False and control.get('resume')==resume_ref
    assert control.get('continuation')==reference(C/'continue_r1578/authorization.json')
    assert control.get('new_user_deadline')==DEADLINE and control.get('timed_pause_request')==PAUSE_REQUEST
    assert control['active_resume_authorization']==reference(C/'continue_r1642/authorization.json')
    return control

current_control()
for u in (unit,render_unit,LOAD_UNIT,BROKER,DISPATCH):assert unit_info(u).get('ActiveState') not in LIVE,u
resource=resources();assert resource['memory']['MemAvailable']>6*1024**3
absolute_budget=prerequisites['absolute_budget_evidence']
assert absolute_budget['absolute_task_growth_budget_bytes']==7*1024**3
assert absolute_budget['ssd_available_floor_bytes']==11*1024**3//2
assert absolute_budget['minimum_available_before_start_bytes']==25*1024**3//2
launch_available_bytes=shutil.disk_usage(C).free
assert launch_available_bytes>=absolute_budget['minimum_available_before_start_bytes']
stop_available_bytes=max(absolute_budget['ssd_available_floor_bytes'],launch_available_bytes-absolute_budget['absolute_task_growth_budget_bytes'])
storage,binding=_storage(root,'ssd');root.mkdir()
old_ref=reference(C/'observer32_full_r1647/criteria.json')
old=json.loads(checked_path(old_ref).read_bytes());argv=list(old['argv'])
assert argv[:5]==['/usr/bin/python3','-B','-m','simulation_validation.a_physics_run','run']
assert '--contact-geometry-baseline-candidate' not in argv
assert old['source_manifest']==reference(MANIFEST) and old['production_candidate_record']==record_ref
assert old['previous_task']==old['baseline_review']==reference(C/'runtime_review_r1589/results.json')
assert old['case_id']=='A'
assert old['argv'][old['argv'].index('--initial-scene')+1]==str(C/'rectangular_box_r873/box/catalog/centered_004/results.json')
assert old['phase_qualification']==reference(qualification)
assert qreview['process_affinity_record']==source['process_affinity_record']==prerequisites['process_affinity_record']
for flag,value in (('--output',link/'experiments'/name),('--source-manifest',MANIFEST),
        ('--gpu-inference-channel',link/'session.json'),('--render-session',render/'session.json'),
        ('--closure-phase-qualification',qualification),('--initial-scene',initial),('--world-object',world)):
    assert argv.count(flag)==1
    argv[argv.index(flag)+1]=str(value)
assert argv[argv.index('--production-graph-config')+1]==str(C/'simulation_speed_parameters_r1192/derived_parameters.json')
assert argv[argv.index('--rounds')+1]=='1' and argv[argv.index('--round-sim-sec')+1]=='360'
assert argv[argv.index('--task-clock')+1]=='physics'
assert argv[argv.index('--graph-ipc-wall-budget-sec')+1]=='30'
assert argv[argv.index('--closure-finger-tracking-policy')+1]=='dynamic_closure_measurement_v1'
for flag in ('--completion-source-poll-candidate','--closure-endpoint-handshake-candidate','--arm-write-barrier-candidate',
        '--quiesce-idle-drain-candidate','--post-commit-stationary-candidate','--contact-linear-tolerance-candidate',
        '--reference-write-barrier-candidate','--actuation-response-candidate'):
    assert argv.count(flag)==1
assert argv.count('--prepare-delivery-candidate')==1
assert master['selected_single_factor']==runtime['selected_single_factor']=='withheld_B_initial_pose_only'
assert master['buffered_reader_candidate_enabled'] is runtime['buffered_reader_candidate_enabled'] is False
assert master['continuation']==runtime['continuation']==reference(C/'continue_r1642/authorization.json')
assert master['standing_user_request_reference']==runtime['standing_user_request_reference']==master['continuation']
assert master['new_explicit_user_request_received'] is runtime['new_explicit_user_request_received'] is True
assert argv.count('--graph-thread-switch-ms')==1 and argv[argv.index('--graph-thread-switch-ms')+1]=='0.1'
argv[argv.index('--graph-thread-switch-ms')+1]='0.1'
normalized_old=list(old['argv']);normalized_new=list(argv)
assert normalized_new.count('--prepare-delivery-candidate')==1
for flag in ('--output','--source-manifest','--gpu-inference-channel','--render-session','--closure-phase-qualification','--initial-scene'):
    normalized_old[normalized_old.index(flag)+1]='<bound-new-run>'
    normalized_new[normalized_new.index(flag)+1]='<bound-new-run>'
assert normalized_old==normalized_new,'single-factor launch changed an undeclared physical argument'
launch_doc=copy.deepcopy(old)
launch_doc.update(standing_user_request_reference=master['standing_user_request_reference'],
    new_explicit_user_request_received=True,independent_diagnostic_factor_entry=False,independent_prepare_delivery_factor_entry=False,continuation=master['continuation'],selected_single_factor=master['selected_single_factor'],
    buffered_reader_candidate_enabled=False,graph_thread_switch_ms=.1,previous_graph_thread_switch_ms=.1,argv=argv,source_manifest=reference(MANIFEST),runtime_plan=reference(runtime_path),batch_plan=master_ref,
    case_id='B',batch_declared_task_entries=1,maximum_task_entries=1,maximum_correction_repeat_entries=0,
    contrast_total_task_entries=1,automatic_retry=False,only_new_factor=case['only_new_factor'],
    previous_task=previous_ref,baseline_review=master['baseline_review'],user_resume=resume_ref,
    resume_plan=reference(C/'resume_r1513/authorization.json'),new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,
    phase_qualification=reference(qualification),qualification=qreview['qualification'],qualification_reexecuted=False,
    qualification_sources_unchanged=True,qualification_execution_manifest=reference(QUALIFICATION_SOURCE),retained_qualification_case_count=7,
    retained_qualification_source_count=len(q['binding']['sources']),actual_qualification_source_count=len(q['binding']['sources']),
    retained_qualification_manifest_sources=sorted(p for p in q['binding']['sources'] if p in source['canonical_source_sha256']),
    retained_qualification_external_inputs=sorted(p for p in q['binding']['sources'] if p not in source['canonical_source_sha256']),
    fresh_qualification_case_count=0,historical_model_reference_count=31,all_38_fresh=False,
    production_candidate_record=record_ref,production_candidate_loader_plan=master['production_candidate_loader_plan'],
    production_candidate_loader_checks=reference(CHECKS),production_candidate_requalification=reference(QROOT/'results.json'),
    production_candidate_test_correction=reference(C/'production_loader_test_correction_r1398/criteria.json'),
    production_candidate_probe_correction=reference(C/'production_loader_probe_correction_r1401/criteria.json'),
    production_candidate_worker_fixture_correction=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),
    actual_candidate_sources=actual_refs,contact_geometry_baseline_candidate=False,
    baseline_checks_retained_as_historical_only=True,old_baseline_ast_derivative_disabled=True,
    baseline_launch=old_ref,declared_initial_scene=case['initial_scene'],declared_world_object=case['world_object'],
    scene_case=case['scene_case'],geometry_preflight=case['geometry_preflight'],historical_b_reviews=master['historical_b_reviews'],
    observer_same_source_as_A=True,resources=resource,storage_binding=binding,
    hardware_connected=False,lift_tested=False,full_task_success=None,real_time_performance_accepted=False,
    owned_pause_helper=owner['pause_helper'],codec_source_plan=master['codec_source_plan'],
    sensor_stream_codec_record=master['sensor_stream_codec_record'],codec_checks=master['codec_checks'],
    codec_benchmark=master['codec_benchmark'],codec_support=master['codec_support'],
    arrival_source_plan=master['arrival_source_plan'],arrival_input_capture_record=master['arrival_input_capture_record'],arrival_checks=master['arrival_checks'],
    perception_candidate_record=master['perception_candidate_record'],perception_candidate_plan=master['perception_candidate_plan'],retained_caller_checks=master['retained_caller_checks'],
    absolute_budget_plan=master['absolute_budget_plan'],absolute_budget_start_available_bytes=launch_available_bytes,
    absolute_budget_stop_available_bytes=stop_available_bytes,absolute_task_growth_budget_bytes=7*1024**3,
    ssd_available_floor_bytes=11*1024**3//2,resource_stop_is_not_hard_byte_ceiling=True,old_relative_disk_gate_passed=False,
    paired_control_review=master['baseline_review'],observed_control_review=observed_ref,
    observer32_control_review=master['observer32_control_review'],observer32_component=master['observer32_component'],
    loader_history_checks=master['loader_history_checks'],
    prepare_delivery_candidate=True,legacy_control_continuation=reference(C/'continue_r1578/authorization.json'))
launch_doc.update(**{k:prerequisites[k] for k in ('process_affinity_record','affinity_source_plan','affinity_checks','affinity_requalification','affinity_evidence_helper','arm_owner_review_helper','cpu_evidence_checks','arm_owner_evidence_checks','arm_owner_execution_receipt','clock_publication_plan','clock_publication_checks','support_diagnostic_plan','support_diagnostic_component','support_diagnostic_checks','support_diagnostic_validation','support_diagnostic_source_transition','prepare_delivery_plan','prepare_delivery_checks','prepare_delivery_source_transition')})
for field in ('codec_source_plan','sensor_stream_codec_record','codec_checks','codec_benchmark','absolute_budget_plan','arrival_source_plan','arrival_input_capture_record','arrival_checks','perception_candidate_record','perception_candidate_plan','retained_caller_checks','process_affinity_record','affinity_source_plan','affinity_checks','affinity_requalification','affinity_evidence_helper','arm_owner_review_helper','cpu_evidence_checks','arm_owner_evidence_checks','arm_owner_execution_receipt','clock_publication_plan','clock_publication_checks','support_diagnostic_plan','support_diagnostic_component','support_diagnostic_checks','support_diagnostic_validation','support_diagnostic_source_transition','prepare_delivery_plan','prepare_delivery_checks','prepare_delivery_source_transition','loader_history_checks'):
    assert master[field]==runtime[field]==launch_doc[field]==prerequisites[field]
assert master['codec_support']==reference(SUPPORT)
write_new(root/'criteria.json',launch_doc)
registry_path=MASTER.parent/'owned_registry.json';registry=json.loads(registry_path.read_bytes())
assert registry['batch_plan']==master_ref and not any(registry[k] for k in ('owned_tasks','owned_renders','owned_cuda','owned_observers'))
write_new(root/'owned_registry_before.json',registry)
registry['owned_tasks'].append(dict(case_id='B',unit=unit,output=str(link/'experiments'/name),
    physics_output=str(link/'experiments'/name/'physics'),source_manifest=reference(MANIFEST),review_output=case['review_output']))
registry['owned_renders'].append(dict(case_id='B',unit=render_unit,session=str(render/'session.json'),output=str(render/'broker')))
registry['owned_cuda'].append(dict(case_id='B',session=str(link/'session.json')))
registry['owned_observers'].append(dict(case_id='B',unit=LOAD_UNIT,output=str(C/'performance_r1662'),helper=master['load_helper']))
current_control();atomic_json(registry_path,registry)
write_new(root/'ownership_registration.json',dict(batch_plan=master_ref,case_id='B',user_resume=resume_ref,
    registry=reference(registry_path),pause_helper=owner['pause_helper'],new_task=unit,
    new_user_deadline=DEADLINE,user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST))
shutil.copyfile(__file__,root/'orchestrator_recovery.py')
kit=C/'windows_render_package_r1232/kit';descriptor=json.loads((kit/'render-kit.json').read_bytes())
for n,h in descriptor['files'].items():assert reference(W/'simulation_validation'/('render_wire_v2.py' if n=='render_wire.py' else n))['sha256']==h,n
from simulation_validation.render_qualification import require_sensor_qualified
render_history=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json')
require_sensor_qualified(dict(purpose='complete_closure_task',qualification=render_history,worker_files=descriptor['files']),
    json.loads((C/'render_states_r874/baseline/scene/manifest.json').read_bytes()))
render.mkdir()
session=dict(schema=1,kind='isolated_windows_rgbd_render',purpose='complete_closure_task',task_clock_mode='physics',
    transport_policy=dict(schema=1,name='source_time_functional_30s_v1',warm_frame_wall_budget_sec=30.),
    session_id='render-'+uuid.uuid4().hex,cpu_fallback=False,physics_owner='Ubuntu',max_frames=5402,lifetime_sec=1800.,
    case_id='B',batch_plan=master_ref,batch_declared_task_entries=1,new_user_deadline=DEADLINE,
    user_pause_deadline=DEADLINE,timed_pause_request=PAUSE_REQUEST,physics_output=str(link/'experiments'/name/'physics'),
    worker_files=descriptor['files'],source_manifest=reference(MANIFEST),production_candidate_record=record_ref,
    sensor_stream_codec_record=source['sensor_stream_codec_record'],arrival_input_capture_record=source['arrival_input_capture_record'],
    perception_candidate_record=source['perception_candidate_record'],
    completion_source_poll_candidate=True,completion_source_poll_plan=old['completion_source_poll_plan'],
    completion_source_poll_checks=old['completion_source_poll_checks'],retained_endpoint_source_manifest=old['retained_endpoint_source_manifest'],
    qualification=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),
    qualification_review=reference(C/'render_activation_r1235/experiments/history/physics/history_results.json'),
    windows_local_review_receipt=reference(C/'windows_review_receipt_r1235/receipt.json'),storage_binding=binding,
    maximum_task_entries=1,scene_case=case['scene_case'],contrast_total_task_entries=1,no_scene_search=True,
    automatic_retry=False,lift_tested=False)
write_new(render/'session.json',session)
command=['/usr/bin/python3','-B','-m','simulation_validation.render_broker','run','--session',str(render/'session.json'),
    '--access',str(ROOT/'access/access.json'),'--bundle',str(kit),'--output',str(render/'broker'),'--http-phase-trace']
try:
    current_control();m=C.parent
    activation=start(SimpleNamespace(output=link,source_manifest=MANIFEST,
        base_kit=m/'simulation_full_supplement_20261107T045442Z/wsl_gpu_probe_r210/kit',
        sensor=m/'simulation_supplement_resume_20261107T023253Z/production_graph_r184/physics/public_sensor_stream/frame_000030',
        scene_manifest=m/'simulation_supplement_resume_20261107T023253Z/production_graph_r184/physics/scene/manifest.json',lifetime_sec=1800.))
    write_new(root/'cuda_start_receipt.json',activation)
    current_control();write_new(render/'startup_receipt.json',launch(render_unit,command,1830.))
    end=time.monotonic()+min(95.,max(0.,status()['activation']['service_deadline_epoch_sec']-time.time()-1700.))
    roundtrip=link/'registration_dispatch/results.json';h={};rw={};render_fresh=False
    while time.monotonic()<end:
        current_control();h=status();rp=render/'broker/worker_status.json';rw=json.loads(rp.read_bytes()) if rp.exists() else {}
        render_fresh=rw.get('session_id')==session['session_id'] and rw.get('status')=='ready' and 0<=time.monotonic_ns()-rw.get('received_monotonic_ns',0)<6_000_000_000
        if render_fresh and roundtrip.exists() and h.get('worker_fresh') and json.loads(roundtrip.read_bytes()).get('status')=='ROUNDTRIP_PASSED':break
        time.sleep(.5)
    else:
        write_new(root/'dependency_not_ready.json',dict(worker_fresh=h.get('worker_fresh',False),renderer_fresh=render_fresh,
            task_started=False,automatic_retry=False))
        raise RuntimeError('fresh CUDA or R5 dependency not ready; task not started')
    assert h['activation']['session_id']==json.loads((link/'session.json').read_bytes())['session_id']
    current_control();assert h['activation']['service_deadline_epoch_sec']-time.time()>1700
    from simulation_validation.render_wire_v2 import validate_renderer
    registration=json.loads((render/'broker/worker_registration.json').read_bytes())
    assert registration['files']==session['worker_files'];validate_renderer(registration['renderer'])
    assert json.loads((render/'broker/ready.json').read_bytes())['started_utc_ns']/1e9+1800-time.time()>1700
    write_new(root/'actual_worker.json',dict(worker=h['worker'],history_roundtrip=reference(roundtrip),
        renderer=reference(render/'broker/worker_registration.json'),renderer_status=rw))
    plan=list(argv);plan[plan.index('run')]='plan'
    result=subprocess.run(plan,capture_output=True,text=True,cwd=W,timeout=60.)
    write_new(root/'plan.json',dict(argv=plan,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    assert result.returncode==0,result.stderr
    current_control();storage.validate(root,expected=binding)
    assert shutil.disk_usage(C).free>stop_available_bytes,'absolute storage stop line reached before task launch'
    assert master['load_helper']==reference(SAMPLER)
    write_new(root/'load_start.json',launch(LOAD_UNIT,['/usr/bin/python3','-B',str(SAMPLER)],2050.))
    load_ready=time.monotonic()+5.
    while time.monotonic()<load_ready and not (C/'performance_r1662/criteria.json').exists():time.sleep(.1)
    assert (C/'performance_r1662/criteria.json').exists() and unit_info(LOAD_UNIT).get('ActiveState')=='active','owned resource observer failed to start'
    final_status=status();final_worker=json.loads((render/'broker/worker_status.json').read_bytes())
    assert final_status['activation']['session_id']==h['activation']['session_id'] and final_status['worker_fresh']
    assert final_status['activation']['service_deadline_epoch_sec']-time.time()>1700
    assert final_worker.get('session_id')==session['session_id'] and final_worker.get('status')=='ready'
    assert 0<=time.monotonic_ns()-final_worker.get('received_monotonic_ns',0)<6_000_000_000
    assert json.loads((render/'broker/ready.json').read_bytes())['started_utc_ns']/1e9+1800-time.time()>1700
    cmd=['systemd-run','--user','--collect','--unit',unit,'--property=WorkingDirectory='+str(W),
        '--property=RuntimeMaxSec=1750','--property=TimeoutStopSec=15','--property=KillSignal=SIGINT',*argv]
    result=subprocess.run(cmd,capture_output=True,text=True,timeout=20.)
    write_new(root/'start.json',dict(argv=cmd,returncode=result.returncode,stdout=result.stdout,stderr=result.stderr))
    assert result.returncode==0,result.stderr
    print('started '+unit,flush=True)
except BaseException as exc:
    if unit_info(unit).get('ActiveState') in LIVE:
        write_new(root/'startup_owner_active.json',dict(error=repr(exc),task_unit=unit,data_services_untouched=True))
        raise
    errors=[];render_stop=None
    helper=B/'render_stop_owned_r1092.py'
    try:
        assert reference(helper)['sha256']=='779ffea341645ac1eeeedbae0878f62b11a9d212e69b2ef1180b461286d74e94'
        spec=importlib.util.spec_from_file_location('owned_stop1391',helper)
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        render_stop=module.stop_render_owned(render_unit,render/'session.json',render/'broker',timeout_sec=8.)
    except Exception as cleanup_exc:errors.append(dict(service='render',error=repr(cleanup_exc)))
    for service in (DISPATCH,BROKER):
        try:stop_owned(service,link/'session.json')
        except Exception as cleanup_exc:errors.append(dict(service=service,error=repr(cleanup_exc)))
    write_new(root/'startup_failure.json',dict(type=type(exc).__name__,message=str(exc),render_stop=render_stop,
        cleanup_errors=errors,automatic_retry=False))
    raise
