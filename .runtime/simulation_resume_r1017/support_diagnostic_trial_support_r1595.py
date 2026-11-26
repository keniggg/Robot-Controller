"""Read-only custody checks for one lossless sensor codec trial."""
import json
import math
import os
from pathlib import Path
import statistics
import sys
import xml.etree.ElementTree as ET
import zipfile

W=Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0,str(W))
from simulation_validation.evidence import checked_path,reference
C=Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
SOURCE=C/'source_manifest_r1592.json'
CLOCK_SOURCE=C/'source_manifest_r1562.json'
DIAG_PLAN=C/'support_diagnostic_plan_r1592/criteria.json'
DIAG_COMPONENT=C/'support_diagnostic_component_r1588/results.json'
DIAG_CHECKS=C/'support_diagnostic_checks_r1593/results.json'
AFFINITY_SOURCE=C/'source_manifest_r1521.json'
CLOCK_PLAN=C/'clock_publication_plan_r1562/criteria.json'
CLOCK_CHECKS=C/'clock_atomic_review_r1572/results.json'
CALLER_SOURCE=C/'source_manifest_r1506.json'
AFFINITY_PLAN=C/'affinity_plan_r1520/criteria.json'
AFFINITY_CHECKS=C/'affinity_checks_r1522/results.json'
CODEC_SOURCE=C/'source_manifest_r1444.json'
ARRIVAL_PLAN=C/'arrival_capture_plan_r1470/criteria.json'
ARRIVAL_SOURCE=C/'source_manifest_r1471.json'
CALLER_PLAN=C/'perception_candidate_plan_r1500/criteria.json'
ARRIVAL_CHECKS=C/'clock_wiring_checks_r1571/results.json'
HISTORICAL_ARRIVAL_CHECKS=C/'perception_candidate_wiring_checks_r1503/results.json'
BASE_SOURCE=C/'source_manifest_r1403.json'
PREVIOUS_SOURCE=C/'source_manifest_r1424.json'
FAILED_STORAGE_PLAN=C/'sensor_storage_plan_r1423/criteria.json'
PLAN=C/'sensor_codec_plan_r1443/criteria.json'
CHECKS=C/'sensor_codec_checks_r1445/results.json'
BENCHMARK=C/'sensor_codec_benchmark_r1446/results.json'
QROOT=C/'affinity_requalification_r1523'
POLICY='npz_deflate_level1_v1'
CAPACITY_PLAN=C/'support_diagnostic_absolute_budget_plan_r1595/criteria.json'
ANALYSIS=CAPACITY_PLAN.parent/'analysis.json'
RETAINED_CAPACITY=C/'affinity_absolute_budget_plan_r1524/criteria.json'
OLD_DRAFT=W/'.runtime/simulation_resume_r1017/staging_resume_r1422/codec_trial_proposal/DRAFT_PREPARATION.json'
RESUME=C/'resume_r1513/authorization.json'
GIB=1024**3
RESOURCE_ASSESSMENT=W/'.runtime/simulation_resume_r1017/staging_resume_r1578/resource_budget_analysis/ASSESSMENT.json'
RESOURCE_ASSESSMENT_SHA='b59ec0adba2637331284cc8ee3dfd345359a3f009d54f0c5b9e2022eb2b0c33f'

def need(ok,message):
    if not ok:raise ValueError(message)

def read(ref):
    return json.loads(checked_path(ref).read_bytes())

def declared_delta(before,after,plan_path,*,live=False):
    old=read(reference(before));new=read(reference(after));plan=read(reference(plan_path))
    a=old['canonical_source_sha256'];b=new['canonical_source_sha256']
    changed={p for p in a if p in b and a[p]!=b[p]};added=set(b)-set(a)
    need(plan.get('previous_manifest')==reference(before) and plan.get('source_manifest')==reference(after)
         and not(set(a)-set(b)) and changed==set(plan['changed_sources']) and added==set(plan['added_sources']),
        'exact no-removal sensor codec/storage source transition differs')
    need(old.get('production_unchanged') is True and new.get('production_unchanged') is True,
        'storage trial cannot change production source')
    proposed=plan.get('proposed_files',[]);extra=plan.get('additional_declared_sources',{})
    need(isinstance(proposed,list) and isinstance(extra,dict),'explicit source inventories required')
    targets=[item['target'] for item in proposed]
    need(len(targets)==len(set(targets)) and not(set(targets)&set(extra))
         and set(targets)|set(extra)==changed|added,'proposal/additional-source inventory differs')
    verified={}
    for item in proposed:
        p=item['target'];proposal=item['proposal']
        need(item.get('previous_sha256')==a.get(p) and reference(checked_path(proposal))['sha256']==b[p],
            'exact source proposal differs: '+p)
        if p in changed:need(reference(plan_path.parent/'before'/Path(p).name)['sha256']==a[p],
            'predecessor bytes not retained exactly: '+p)
        verified[p]=reference(p) if live else proposal
        if live:need(verified[p]['sha256']==b[p],'active source differs from frozen proposal: '+p)
    need(all(b.get(p)==h for p,h in extra.items()),'additional bound source differs')
    for p,h in extra.items():
        need(reference(p)['sha256']==h,'additional source bytes changed: '+p);verified[p]=reference(p)
    return dict(before=reference(before),after=reference(after),source_plan=reference(plan_path),
        changed=sorted(changed),added=sorted(added),removed=[],production_unchanged=True,
        verified_sources=verified)

def failed_storage_transition():
    transition=declared_delta(BASE_SOURCE,PREVIOUS_SOURCE,FAILED_STORAGE_PLAN)
    summary=read(reference(C/'sensor_storage_benchmark_r1426/results.json'))
    need(summary.get('all_passed') is False and summary.get('integrity_passed') is True
         and summary.get('performance_improvement_passed') is False,
        'failed hardlink benchmark outcome was omitted or relabelled')
    transition['failed_component_benchmark']=reference(C/'sensor_storage_benchmark_r1426/results.json')
    transition['world_trial_started']=False
    return transition

def codec_source_transition():
    transition=declared_delta(PREVIOUS_SOURCE,CODEC_SOURCE,PLAN,live=True)
    old=read(reference(PREVIOUS_SOURCE));new=read(reference(CODEC_SOURCE));plan=read(reference(PLAN))
    need(plan.get('default_enabled') is False and plan.get('automatic_retry') is False
         and plan.get('automatic_tuning') is False and plan.get('maximum_complete_task_entries')==1
         and plan.get('full_task_requires_checks_and_benchmark_passed') is True
         and plan.get('hardware_connected') is False and plan.get('lift_tested') is False,
        'codec plan changed its finite isolated trial scope')
    changed=set(transition['changed']);added=set(transition['added'])
    allowed={str(W/'simulation_validation/sensor_stream.py')}
    need(changed==allowed,'only the stream codec implementation may change')
    telemetry=str(W/'simulation_validation/live_telemetry.py')
    need(new['canonical_source_sha256'][telemetry]==old['canonical_source_sha256'][telemetry],
        'CameraTelemetry changed from the retained legacy-compatible predecessor')
    ignored={'canonical_source_sha256','retained_runtime_source_bindings','sensor_stream_storage_record','sensor_stream_codec_record'}
    need({k:v for k,v in old.items() if k not in ignored}=={k:v for k,v in new.items() if k not in ignored}
         and 'sensor_stream_storage_record' not in new,'codec revision changed unrelated selection/metadata or left alias policy active')
    retained=dict(old.get('retained_runtime_source_bindings',{}));canonical=new['canonical_source_sha256']
    for p in changed:
        if p in retained:retained[p]=canonical[p]
    actual=new.get('retained_runtime_source_bindings',{})
    need(all(actual.get(p)==h for p,h in retained.items())
         and all(p in added and canonical[p]==h for p,h in actual.items() if p not in retained),
        'retained bindings changed beyond declared codec sources')
    record_ref=new.get('sensor_stream_codec_record')
    need(record_ref==plan.get('stream_codec_record') and record_ref==reference(PLAN.parent/'stream_codec_record.json')
         and canonical.get(record_ref['path'])==record_ref['sha256'],'codec record was not exactly frozen')
    record=read(record_ref)
    need(record.get('schema')==1 and record.get('kind')=='isolated_sensor_stream_codec_record'
         and record.get('policy')==POLICY and record.get('compression_level')==1
         and record.get('hardware_connected') is False and record.get('production_files_modified') is False,
        'codec record scope/level differs')
    names={str(W/'simulation_validation'/n) for n in ('sensor_stream_codec_policy.py','sensor_stream.py','live_telemetry.py')}
    need(set(record.get('source_files',{}))==names and all(canonical[p]==h==reference(p)['sha256']
        for p,h in record['source_files'].items()),'codec implementation role hashes differ')
    need(record.get('storage_binding')==plan.get('storage_binding'),'codec record/plan target identity differs')
    stack=record['numerical_stack']
    need(set(stack)=={'numpy_version','numpy_module','numpy_savez_source','numpy_format_source',
         'zipfile_source','zlib_runtime_version'}
         and all(isinstance(stack[k],str) and stack[k] for k in ['numpy_version','zlib_runtime_version']),
        'codec numerical-stack binding is incomplete')
    for value in stack.values():
        if isinstance(value,dict) and set(value)=={'path','sha256'}:checked_path(value)
    transition['policy_record']=record_ref
    return transition

def qualification_dependencies_current():
    """Fresh1523 keeps its actual1521 execution and exact47 binding; old1400 is history."""
    source=read(reference(AFFINITY_SOURCE));plan=read(reference(AFFINITY_PLAN))
    report_ref=reference(QROOT/'results.json');report=read(report_ref)
    qref=report['qualification'];q=read(qref);seal=read(report['accepted_qualification'])
    criteria=read(report['criteria']);expected=plan['expected_new_qualification_binding']
    need(report.get('accepted') is True and report.get('fresh_case_count')==7
         and report.get('source_manifest')==reference(AFFINITY_SOURCE) and q.get('qualified') is True
         and q['binding']==expected and len(expected['sources'])==47
         and report['plan']==criteria['plan']==reference(AFFINITY_PLAN)
         and report['affinity_checks']==criteria['affinity_checks']==reference(AFFINITY_CHECKS)
         and report['process_affinity_record']==criteria['process_affinity_record']==source['process_affinity_record']
         and criteria['source_manifest']==reference(AFFINITY_SOURCE) and criteria['cpus']==[8,9]
         and criteria['actual_role_policy_exercised'] is False
         and report['actual_role_policy_exercised'] is False,
        'fresh seven-case qualification execution/source/role scope differs')
    old=read(reference(C/'production_candidate_requalification_r1400/qualification/qualification.json'))
    expected_old=dict(expected);expected_old['sources']=dict(expected['sources'])
    path=str(W/'simulation_validation/process_affinity.py')
    expected_old['sources'][path]=read(reference(CALLER_SOURCE))['canonical_source_sha256'][path]
    need(old['binding']==expected_old,'47 qualification bindings changed beyond one affinity source')
    need(all(reference(p)['sha256']==h for p,h in expected['sources'].items()),'actual qualified dependency bytes changed')
    iso_ref=seal['isolation_result'];iso=read(iso_ref);command=read(seal['command'])
    need(seal['qualification']==qref and iso.get('passed') is True and iso.get('returncode')==0
         and iso.get('source_manifest_sha256')==reference(AFFINITY_SOURCE)['sha256']
         and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
         and command.get('manifest')==str(AFFINITY_SOURCE) and command['cpus']==[8,9],
        'fresh qualification isolation provenance differs')
    audits=sorted(checked_path(iso_ref).parent.glob('imports.*.json'));dependencies={}
    need(audits and len(audits)==iso['imported_source_audits'],'fresh qualification import audit missing')
    for audit_path in audits:
        audit=read(reference(audit_path));need(audit.get('complete') is True and not audit.get('violations'),'qualification import audit incomplete')
        for item in audit['sources']:
            p=item['path'];h=item['sha256']
            need(h==item['expected_sha256']==reference(p)['sha256'],'qualification actual import changed: '+p)
            if item['category']=='project':need(source['canonical_source_sha256'].get(p)==h,'qualification project import not current')
            dependencies[p]=h
    return dict(review=report_ref,qualification=qref,accepted_qualification=report['accepted_qualification'],
        qualification_execution_manifest=reference(AFFINITY_SOURCE),qualification_reexecuted=False,
        fresh_qualification_case_count=0,retained_qualification_case_count=7,
        bound_source_count=47,actual_import_dependency_count=len(dependencies),
        import_audits=[reference(p) for p in audits],all_actual_dependencies_current=True,
        role_policy_exercised_by_qualification=False,retained1400_qualification=reference(C/'production_candidate_requalification_r1400/results.json'))

def checks_evidence():
    failed_predecessor=failed_storage_transition()
    transition=codec_source_transition();record=read(reference(CODEC_SOURCE))['sensor_stream_codec_record']
    q=qualification_dependencies_current()
    checks=read(reference(CHECKS))
    need(checks.get('all_passed') is True and checks.get('source_manifest')==reference(CODEC_SOURCE)
         and checks.get('exact_collected_test_coverage') is True
         and type(checks.get('total_cases')) is int and checks['total_cases']>0
         and checks['total_cases']==checks.get('expected_total_cases'),'new storage checks incomplete')
    criterion=read(checks['criteria'])
    need(checks['criteria']==reference(CHECKS.parent/'criteria.json')
         and checks.get('plan')==reference(PLAN) and criterion.get('plan')==reference(PLAN)
         and checks.get('stream_codec_record')==record==criterion.get('stream_codec_record'),
        'storage checks did not bind this exact plan and policy record')
    off_ref=criterion['defaultoff_manifest'];off=read(off_ref);active=read(reference(CODEC_SOURCE))
    expected_off=dict(active);need(expected_off.pop('sensor_stream_codec_record')==record and off==expected_off,
        'storage default-off checks changed anything besides the one selector')
    collected=read(checks['collected']);groups=checks['groups']
    expected_files=['test_sensor_stream_codec_policy.py','test_sensor_stream_storage_policy.py','test_sensor_stream.py',
        'test_live_telemetry.py','test_unknown_packet.py','test_depth_record.py','test_sensor_fault.py','test_sensor_process.py']
    need(criterion.get('files')==[reference(W/'simulation_validation'/name) for name in expected_files]
         and criterion.get('maximum_parallel_workers')==8 and criterion.get('actual_file_workers')==8
         and criterion.get('collect_before_execution') is True,
        'codec checks changed the finite original-consumer and legacy-compatibility inventory')
    need(checks['collected']==reference(CHECKS.parent/'collected_cases.json')
         and collected.get('collection_complete') is True and len(groups)==len(collected.get('groups',[]))==8,
        'new storage checks omitted their complete eight-file collection')
    def ids(ref,expected_path):
        need(ref==reference(expected_path),'storage test inventory path/hash differs')
        value=read(ref);actual=value['collected_case_ids']
        need(value.get('exitstatus')==0 and value.get('source_manifest')==off_ref['path']
             and actual and len(actual)==len(set(actual)),
            'actual storage test collection/execution inventory is incomplete')
        return actual
    all_ids=[]
    for number,(collection,group) in enumerate(zip(collected['groups'],groups)):
        directory=CHECKS.parent/('run_%02d'%number);collection_dir=CHECKS.parent/('collect_%02d'%number)
        need(collection.get('test_file')==group.get('test_file')==expected_files[number],
            'codec collected/executed file ordering or inventory differs')
        expected=ids(collection['inventory'],collection_dir/'test_inventory.json')
        executed=ids(group['inventory'],directory/'test_inventory.json')
        need(group.get('collected_inventory')==collection['inventory'] and expected==executed==group.get('nodeids')
             and group.get('exact_group_coverage') is True and group.get('passed') is True,
            'storage test collected/executed case IDs differ')
        for row,output in ((collection,collection_dir),(group,directory)):
            iso_ref=reference(output/'isolation_result.json');iso=read(iso_ref);command=read(reference(output/'command.json'))
            need(row.get('isolation')==iso_ref and row.get('isolation_summary')==iso and row.get('passed') is True
                 and row.get('source_manifest')==off_ref and iso.get('passed') is True and iso.get('returncode')==0
                 and iso.get('source_manifest_sha256')==off_ref['sha256'] and not iso.get('source_changed')
                 and not iso.get('import_violations') and not iso.get('boundary_attempts')
                 and iso.get('sandbox',{}).get('private_namespace_verified') is True
                 and iso.get('seccomp',{}).get('installed') is True
                 and iso.get('seccomp',{}).get('network_syscalls_permitted') is False
                 and command.get('manifest')==off_ref['path'] and command.get('manifest_sha256')==off_ref['sha256']
                 and command.get('hardware_access') is False and command.get('production_writable') is False
                 and command.get('network_permitted') is False,'actual storage test isolation provenance differs')
            audits=sorted(output.glob('imports.*.json'))
            need(audits and len(audits)==iso['imported_source_audits'],'storage test actual source import audit absent')
            for path in audits:
                audit=read(reference(path));need(audit.get('complete') is True and not audit.get('violations'),
                    'storage test source audit incomplete')
                for imported in audit.get('sources',[]):
                    path=imported['path'];sha=imported['sha256']
                    need(reference(path)['sha256']==sha==imported['expected_sha256'],
                        'storage test actual imported bytes changed: '+path)
                    if imported.get('category')=='project':need(off['canonical_source_sha256'].get(path)==sha,
                        'storage test source was not frozen: '+path)
        xml_ref=reference(directory/'junit.xml');need(group.get('junit')==xml_ref,'storage test JUnit reference differs')
        tree=ET.parse(checked_path(xml_ref));counts={k:sum(int(x.get(k,0)) for x in tree.iter('testsuite'))
            for k in ('tests','failures','errors','skipped')}
        actual_junit=[x.get('classname','')+'::'+x.get('name','') for x in tree.iter('testcase')]
        def key(node):
            parts=node.split('::');return parts[0][:-3].replace('/','.')+''.join('.'+x for x in parts[1:-1])+'::'+parts[-1]
        expected_junit=[key(node) for node in expected]
        need(counts==dict(tests=len(expected),failures=0,errors=0,skipped=0)==group.get('junit_counts')
             and sorted(actual_junit)==sorted(expected_junit)==sorted(group.get('actual_junit_ids',[])),
            'actual storage test JUnit cases failed or coverage differs')
        all_ids.extend(expected)
    need(len(all_ids)==len(set(all_ids))==checks['total_cases']==collected.get('total_cases'),
        'storage checks have omitted or duplicate case execution')
    return dict(codec_source_plan=reference(PLAN),sensor_stream_codec_record=record,
        codec_checks=reference(CHECKS),retained_qualification=q,source_transition=transition,
        failed_hardlink_predecessor=failed_predecessor,
        current_collected_case_count=len(all_ids),current_test_file_count=len(groups),
        current_test_case_ids_verified=True,current_junit_verified=True,current_isolation_and_imports_verified=True)

def component_evidence():
    prerequisites=checks_evidence();benchmark=read(reference(BENCHMARK))
    need(benchmark.get('integrity_passed') is True and benchmark.get('source_manifest')==reference(CODEC_SOURCE)
         and benchmark.get('sensor_payload_bytes_identical') is True and isinstance(benchmark.get('pairs'),list)
         and benchmark['pairs'],'paired frozen-input codec benchmark incomplete')
    proof=benchmark_evidence(benchmark)
    need(proof['integrity_independently_verified'] is True and proof['performance_improvement_passed'] is True,
        'single capacity trial still requires the actual codec integrity and speed checks')
    need(benchmark.get('all_passed') is False and proof['disk_budget_passed'] is False,
        'historical relative disk-gate failure was omitted or relabelled')
    old=read(reference(OLD_DRAFT))
    need(old.get('status')=='blocked_by_predeclared_component_disk_gate' and old.get('full1450_world_started') is False
         and old.get('disk_gate_passed') is False and old.get('benchmark')==reference(BENCHMARK),
        'blocked1450 draft outcome was changed')
    binding=codec_current_binding()
    return dict(prerequisites,sensor_stream_codec_record=binding['active_record'],codec_storage_rebind=binding,
        codec_benchmark=reference(BENCHMARK),codec_benchmark_evidence=proof,
        old_relative_disk_gate_passed=False,old_relative_benchmark_all_passed=False,
        blocked1450_draft=reference(OLD_DRAFT))

def capacity_evidence(proposal_only=False):
    need(not proposal_only and CAPACITY_PLAN.exists(),'freeze the new finite resource plan before preflight')
    ref=reference(CAPACITY_PLAN);plan=read(ref);old=read(reference(RETAINED_CAPACITY));analysis=read(reference(ANALYSIS))
    assessment_ref=reference(RESOURCE_ASSESSMENT)
    need(assessment_ref['sha256']==RESOURCE_ASSESSMENT_SHA,'resource assessment changed')
    assessment=read(assessment_ref);selected=assessment['root_selected_single_trial_policy']
    need(plan.get('retained_budget_plan')==reference(RETAINED_CAPACITY)
         and plan.get('target')==str(CAPACITY_PLAN) and plan.get('source_manifest')==reference(SOURCE)
         and plan.get('user_resume')==reference(RESUME) and plan.get('analysis')==reference(ANALYSIS)
         and plan.get('resource_assessment')==analysis.get('resource_assessment')==assessment_ref,
         'new resource policy/source/resume custody differs')
    limits=dict(absolute_task_growth_budget_bytes=8*GIB,ssd_available_floor_bytes=20*GIB,
        minimum_available_before_start_bytes=28*GIB,monitor_period_sec=2,maximum_complete_task_entries=1,
        max_frames=5402,source_horizon_sec=360,outer_wall_sec=1700,observer_payload_cap_bytes=512*1024**2,
        observer_allocation_overhead_allowance_bytes=128*1024**2)
    need(all(plan.get(k)==v for k,v in limits.items()),'new single-trial resource limits differ')
    need(old['absolute_task_growth_budget_bytes']==12*GIB and old['minimum_available_before_start_bytes']==32*GIB
         and all(old[k]==limits[k] for k in limits if k not in ('absolute_task_growth_budget_bytes','minimum_available_before_start_bytes')),
         'retained12/32 resource evidence or physical horizons changed')
    need(selected['growth_budget_bytes']==limits['absolute_task_growth_budget_bytes']
         and selected['floor_bytes']==limits['ssd_available_floor_bytes']
         and selected['admission_bytes']==limits['minimum_available_before_start_bytes'] and selected['sample_period_sec']==2
         and assessment['assessment']['single_monitored_trial_with_resource_abort_reasonable'] is True
         and assessment['assessment']['complete_full_horizon_capacity_proven'] is False
         and assessment['assessment']['eightGiB_covers_latest_empirical_conservative_scenario'] is False,
         'a may-abort resource trial was mislabeled as a full-capacity qualification')
    need(all(plan.get(k) is False for k in ('automatic_retry','automatic_tuning','automatic_resume',
         'hardware_connected','lift_tested','old_relative_disk_gate_passed','old_relative_benchmark_all_passed',
         'complete_full_horizon_capacity_proven','old12GiB_32GiB_policy_rewritten'))
         and all(plan.get(k) is True for k in ('old_gate_failure_preserved','resource_stop_is_not_hard_byte_ceiling',
             'observer_bytes_included_in_task_budget','same_model_speed_fault_and_29_checks',
             'resource_stop_may_abort_task','resource_stop_is_separate_from_algorithm_failure','resource_stop_cannot_count_as_pass'))
         and plan.get('old_relative_gate_threshold')==1.5
         and plan.get('codec_checks')==reference(CHECKS) and plan.get('codec_benchmark')==reference(BENCHMARK)
         and plan.get('old_blocked1450_draft')==reference(OLD_DRAFT)
         and plan.get('arrival_source_plan')==reference(CALLER_PLAN) and plan.get('arrival_checks')==reference(ARRIVAL_CHECKS)
         and plan.get('arrival_input_capture_record')==read(reference(SOURCE))['arrival_input_capture_record'],
         'new finite policy or retained evidence differs')
    binding=plan['storage_binding'];prior=old['storage_binding']
    need(binding==analysis['storage_binding']
         and binding['filesystem_uuid']==prior['filesystem_uuid']=='32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
         and {k for k in set(binding)|set(prior) if binding.get(k)!=prior.get(k)}<={'mount_id','device'}
         and analysis['retained_analysis']==old['analysis']
         and plan['empirical_projection_bytes']==old['empirical_projection_bytes']==assessment['old_empirical_projection']['bytes']
         and plan['refreshed_conservative_projection_bytes']==assessment['current_measured_maxima_scenario']['projection_bytes']
         and plan['refreshed_conservative_projection_bytes']>8*GIB,
         'old/new projection truth or same-SSD identity differs')
    v=os.statvfs(C);available=v.f_bavail*v.f_frsize
    return dict(plan=ref,analysis=reference(ANALYSIS),resource_assessment=assessment_ref,
        absolute_task_growth_budget_bytes=8*GIB,ssd_available_floor_bytes=20*GIB,
        minimum_available_before_start_bytes=28*GIB,current_available_bytes=available,current_start_admission=available>=28*GIB,
        empirical_projection_bytes=plan['empirical_projection_bytes'],
        refreshed_conservative_projection_bytes=plan['refreshed_conservative_projection_bytes'],
        complete_full_horizon_capacity_proven=False,resource_stop_may_abort_task=True,
        resource_stop_is_separate_from_algorithm_failure=True,resource_stop_cannot_count_as_pass=True,
        monitor_period_sec=2,independent_absolute_budget_stage=True,old_relative_gate_failure_preserved=True,
        resource_stop_is_not_hard_byte_ceiling=True,budget_frozen=True)

def interrupted_trial_evidence():
    """Retain the user-interrupted1567 separately from the failed1554 control."""
    root=C/'pause_r1577';request_ref=reference(root/'request.json');request=read(request_ref)
    receipt_ref=reference(root/'CONTINUATION.json');receipt=read(receipt_ref)
    progress_ref=reference(root/'PROGRESS.json');progress=read(progress_ref)
    need(request.get('explicit_pause') is True and request.get('user_request')=='先暂停'
         and request.get('source_manifest')==receipt.get('source_manifest')==reference(CLOCK_SOURCE)
         and progress.get('all_owned_task_and_data_units_stopped') is True
         and progress.get('full_review_executed') is False and not progress.get('errors')
         and receipt.get('source_changed')==[], 'interrupted1567 pause/source custody differs')
    trial=receipt['interrupted_trial'];worker=read(receipt['worker'])
    actions=[json.loads(x) for x in checked_path(receipt['actions']).read_bytes().splitlines() if x]
    states=[x.get('state') for x in actions if x.get('event')=='action_terminal']
    need(trial.get('classification')=='explicit_user_pause_before_full_phase_completion'
         and trial.get('trial')==1567 and trial.get('complete_phase_acceptance') is None
         and trial.get('physical_steps')==worker.get('total_physical_steps')==71434
         and worker.get('finalization_complete') is True and states==[3,3,3,2]
         and trial.get('closure_not_executed') is True and trial.get('descent_not_executed') is True
         and trial.get('fourth_action_preempted_by_pause') is True,
        'interrupted1567 was not preserved as incomplete explicit-user cancellation')
    return dict(request=request_ref,progress=progress_ref,continuation=receipt_ref,
        worker=receipt['worker'],actions=receipt['actions'],classification=trial['classification'],
        prior_terminal_states=states,physical_steps=71434,complete_phase_acceptance=None,
        algorithm_failure_claimed=False,old_session_reused=False,automatic_retry=False)

def prerequisite_records():
    prerequisites=component_evidence();capacity=capacity_evidence()
    # Start admission is checked by preparation/launcher. Post-run review keeps
    # the same policy without requiring a second 32GiB of unused capacity.
    return dict(prerequisites,interrupted_prior_trial=interrupted_trial_evidence(),
        absolute_budget_plan=capacity['plan'],absolute_budget_evidence=capacity,
        arrival_source_plan=reference(CALLER_PLAN),arrival_input_capture_record=read(reference(SOURCE))['arrival_input_capture_record'],
        arrival_checks=reference(ARRIVAL_CHECKS),arrival_check_evidence=arrival_checks_evidence(),
        perception_candidate_record=read(reference(SOURCE))['perception_candidate_record'],
        perception_candidate_plan=reference(CALLER_PLAN),retained_caller_checks=reference(C/'rgb_valid_caller_checks_r1497/results.json'),
        clock_publication_plan=reference(CLOCK_PLAN),clock_publication_checks=reference(CLOCK_CHECKS),
        clock_publication_transition=clock_source_transition(),**affinity_prerequisites(),**diagnostic_prerequisites())

def benchmark_evidence(summary):
    """Recompute both predeclared codec gates from all eight actual packet pairs."""
    root=BENCHMARK.parent;criterion_ref=reference(root/'criteria.json')
    need(summary.get('criteria')==criterion_ref,'codec benchmark criteria path/hash differs')
    criterion=read(criterion_ref);plan=read(reference(PLAN));inputs=criterion['inputs'];pairs=summary['pairs']
    need(criterion.get('source_manifest')==reference(CODEC_SOURCE) and criterion.get('plan')==reference(PLAN)
         and criterion.get('checks')==reference(CHECKS) and summary.get('plan')==reference(PLAN)
         and summary.get('checks')==reference(CHECKS)
         and criterion.get('improvement_statistic')=='median_of_all_pair_total_record_wall_ratios'
         and criterion.get('total_wall_median_ratio_max')==plan.get('total_wall_median_ratio_max')==.90
         and criterion.get('disk_statistic')=='median_of_all_pair_total_npz_byte_ratios'
         and criterion.get('npz_bytes_median_ratio_max')==plan.get('npz_bytes_median_ratio_max')==1.50
         and criterion.get('each_variant_owns_real_isolated_output') is True
         and criterion.get('variants_sequential_within_pair') is True
         and criterion.get('unchanged_destination_load_packet_included') is True
         and criterion.get('fixed_packet_benchmark_only') is True,
        'codec benchmark changed the finite protocol or predeclared wall/disk statistics')
    off_ref=criterion['defaultoff_manifest'];off=read(off_ref);active=read(reference(CODEC_SOURCE))
    expected_off=dict(active);expected_off.pop('sensor_stream_codec_record')
    need(off==expected_off,'codec benchmark baseline changed anything besides its selector')
    indices=[0,449,450,451,1000,1500,2500,3077]
    need([x['frame_index'] for x in inputs]==[x['frame_index'] for x in pairs]==plan.get('frozen_benchmark_frames')==indices
         and summary.get('total_pairs')==criterion.get('maximum_pairs')==8
         and criterion.get('variants_per_pair')==2
         and criterion.get('variant_order')==['off_on' if i%2==0 else 'on_off' for i in range(8)],
        'codec benchmark omitted, duplicated or changed its eight frozen pairs')
    frozen_root=C/'link_r1392/experiments/production_full_chain_r1394/physics'
    ratios=[];byte_ratios=[];verified=[]
    for sample,pair in zip(inputs,pairs):
        index=sample['frame_index'];same_capture=index>=450
        for stream,archive_key,meta_key in [('public_sensor_stream','original_archive','original_metadata'),
                ('derived_sensor_stream','derived_archive','derived_metadata')]:
            directory=frozen_root/stream/('frame_%06d'%index)
            need(sample[archive_key]==reference(directory/'sensor.npz')
                 and sample[meta_key]==reference(directory/'sensor.json')
                 and read(sample[meta_key])['arrays_sha256']==sample[archive_key]['sha256'],
                'codec benchmark input is not the accepted actual A packet/hash')
        need(sample.get('expected_eligible') is same_capture and pair.get('eligible') is same_capture
             and (sample['original_archive']['sha256']==sample['derived_archive']['sha256']) is same_capture,
            'codec benchmark changed its prefix-control/same-capture labels')
        sides={name:benchmark_variant(pair[name],sample,mode,manifest_ref)
            for name,mode,manifest_ref in [('baseline','off',off_ref),('candidate','on',reference(CODEC_SOURCE))]}
        ratio=sides['candidate']['total_record_sec']/sides['baseline']['total_record_sec']
        derived_ratio=sides['candidate']['derived_append_sec']/sides['baseline']['derived_append_sec']
        byte_ratio=sides['candidate']['total_npz_bytes']/sides['baseline']['total_npz_bytes']
        need(pair.get('passed') is True and pair.get('sensor_payload_bytes_identical') is True
             and pair.get('source_metadata_unchanged_except_archive_sha') is True
             and abs(pair.get('total_wall_ratio',math.inf)-ratio)<=1e-12
             and abs(pair.get('wall_ratio',math.inf)-derived_ratio)<=1e-12,
            'codec benchmark reported pair outcome or measured ratios differ')
        for name in ['baseline','candidate']:
            side=pair[name];proof=sides[name]
            need(side.get('passed') is True and side.get('source_manifest')==proof['source_manifest']
                 and side.get('derived_append_sec')==proof['derived_append_sec']
                 and side.get('original_append_sec')==proof['original_append_sec']
                 and side.get('total_npz_bytes')==proof['total_npz_bytes']
                 and side.get('sensor_payload_bytes_identical') is True
                 and side.get('source_metadata_unchanged_except_archive_sha') is True
                 and side.get('container_bytes_identical') is proof['container_bytes_identical'],
                'codec benchmark side summary differs from its actual isolated result')
        # Every pair, including both changed-prefix controls, participates.
        ratios.append(ratio);byte_ratios.append(byte_ratio)
        verified.append(dict(frame_index=index,same_capture=same_capture,included_in_both_gates=True,
            total_wall_ratio=ratio,npz_byte_ratio=byte_ratio,**sides))
    median=statistics.median(ratios);bytes_median=statistics.median(byte_ratios)
    for key,reported,actual in [('pair_total_wall_ratios',summary.get('pair_total_wall_ratios'),ratios),
            ('pair_npz_byte_ratios',summary.get('pair_npz_byte_ratios'),byte_ratios)]:
        need(isinstance(reported,list) and len(reported)==8
             and all(type(x) in (int,float) and math.isfinite(x) for x in reported)
             and all(abs(a-b)<=1e-12 for a,b in zip(reported,actual)),
            'codec benchmark all-pair measured statistic differs: '+key)
    performance=median<=.90;disk=bytes_median<=1.50
    need(abs(summary.get('total_median_wall_ratio',math.inf)-median)<=1e-12
         and abs(summary.get('median_npz_bytes_ratio',math.inf)-bytes_median)<=1e-12
         and summary.get('improvement_statistic')==criterion['improvement_statistic']
         and summary.get('disk_statistic')==criterion['disk_statistic']
         and summary.get('total_wall_median_ratio_max')==.90 and summary.get('npz_bytes_median_ratio_max')==1.50
         and summary.get('integrity_passed') is True and summary.get('sensor_payload_bytes_identical') is True
         and summary.get('source_metadata_unchanged_except_archive_sha') is True
         and summary.get('container_bytes_identical') is all(x['candidate']['container_bytes_identical'] for x in verified)
         and summary.get('performance_improvement_passed') is performance
         and summary.get('disk_budget_passed') is disk and summary.get('all_passed') is (performance and disk),
        'codec benchmark final integrity/performance/disk outcome does not recompute')
    return dict(criteria=criterion_ref,verified_pairs=verified,total_pairs=8,
        improvement_statistic=criterion['improvement_statistic'],pair_total_wall_ratios=ratios,
        total_median_wall_ratio=median,total_wall_median_ratio_max=.90,
        disk_statistic=criterion['disk_statistic'],pair_npz_byte_ratios=byte_ratios,
        median_npz_bytes_ratio=bytes_median,npz_bytes_median_ratio_max=1.50,
        integrity_independently_verified=True,performance_improvement_passed=performance,disk_budget_passed=disk,
        container_byte_identity_required=False,full_loop_speedup_inferred=False)

def benchmark_variant(side,sample,mode,manifest_ref):
    """Read actual child/isolation evidence and independently compare NPY bytes."""
    root=BENCHMARK.parent;index=sample['frame_index'];result_ref=side['result']
    result_path=checked_path(result_ref);output=result_path.parent
    need(result_path==root/('pair_%06d_%s'%(index,mode))/'results.json',
        'codec benchmark result escaped its predeclared isolated output')
    result=read(result_ref);iso_ref=reference(output/'isolation_result.json');iso=read(iso_ref)
    command=read(reference(output/'command.json'));active=read(reference(CODEC_SOURCE))
    need(side.get('isolation')==iso_ref and side.get('isolation_summary')==iso
         and iso.get('passed') is True and iso.get('returncode')==0
         and iso.get('source_manifest_sha256')==manifest_ref['sha256']
         and not iso.get('source_changed') and not iso.get('import_violations') and not iso.get('boundary_attempts')
         and iso.get('sandbox',{}).get('private_namespace_verified') is True
         and iso.get('seccomp',{}).get('installed') is True
         and iso.get('seccomp',{}).get('network_syscalls_permitted') is False
         and command.get('manifest')==manifest_ref['path'] and command.get('manifest_sha256')==manifest_ref['sha256']
         and command.get('hardware_access') is False and command.get('production_writable') is False
         and command.get('network_permitted') is False,
        'codec benchmark actual command/kernel isolation failed')
    audits=sorted(output.glob('imports.*.json'))
    need(audits and len(audits)==iso.get('imported_source_audits'),'codec benchmark import audits absent')
    for path in audits:
        audit=read(reference(path));need(audit.get('complete') is True and not audit.get('violations'),
            'codec benchmark import audit incomplete')
        for item in audit.get('sources',[]):
            p=item['path'];h=item['sha256']
            need(h==item['expected_sha256']==reference(p)['sha256'],'codec benchmark imported source bytes changed: '+p)
            if item.get('category')=='project':need(active['canonical_source_sha256'].get(p)==h,
                'codec benchmark imported project source was not frozen: '+p)
    need(result.get('schema')==1 and result.get('mode')==mode and result.get('frame_index')==index
         and result.get('source_manifest')==manifest_ref and result.get('integrity_passed') is True
         and result.get('sensor_payload_bytes_identical') is True
         and result.get('source_metadata_unchanged_except_archive_sha') is True
         and result.get('required_readbacks')==2 and result.get('same_inode') is False
         and result.get('physical_steps')==0 and result.get('hardware_connected') is False
         and result.get('source_stamps_changed') is False,
        'codec benchmark original packet/readback result failed')
    actual_dirs=[output/'public_sensor_stream/frame_000000',output/'derived_sensor_stream/frame_000000']
    need(result.get('readback_paths')==[str(p) for p in actual_dirs],
        'codec benchmark did not retain both original destination packet reads')
    names=['color_bgr.npy','depth_raw.npy','joint_positions.npy','T_base_camera_link.npy','T_tool_camera_link.npy']
    total_bytes=0;container_flags=[];actual_refs=[]
    for directory,archive_key,meta_key,input_archive,input_meta in [
            (actual_dirs[0],'original_archive','original_metadata','original_archive','original_metadata'),
            (actual_dirs[1],'archive','metadata','derived_archive','derived_metadata')]:
        actual_archive=reference(directory/'sensor.npz');actual_meta=reference(directory/'sensor.json')
        need(result.get(archive_key)==actual_archive and result.get(meta_key)==actual_meta,
            'codec benchmark output archive/metadata reference differs')
        metadata=read(actual_meta);expected_metadata=read(sample[input_meta])
        omit=lambda value:{k:v for k,v in value.items() if k!='arrays_sha256'}
        need(metadata.get('arrays_sha256')==actual_archive['sha256'] and omit(metadata)==omit(expected_metadata),
            'codec benchmark source metadata changed outside archive container digest')
        source_archive=checked_path(sample[input_archive]);archive_path=checked_path(actual_archive)
        with zipfile.ZipFile(source_archive) as before,zipfile.ZipFile(archive_path) as after:
            need(before.namelist()==after.namelist()==names,'codec benchmark NPZ sensor member/order differs')
            for name in names:
                need(before.read(name)==after.read(name),
                    'codec benchmark decompressed NPY header/payload bytes differ: '+name)
        same=actual_archive['sha256']==sample[input_archive]['sha256'];container_flags.append(same)
        total_bytes+=archive_path.stat().st_size
        actual_refs.append(dict(archive=actual_archive,metadata=actual_meta,
            source_archive=sample[input_archive],source_metadata=sample[input_meta],npy_members_identical=True))
    need(result.get('source_container_bytes_identical') is container_flags[0]
         and result.get('derived_container_bytes_identical') is container_flags[1]
         and result.get('container_bytes_identical') is all(container_flags)
         and result.get('total_npz_bytes')==total_bytes,
        'codec benchmark container-byte or disk accounting differs')
    if mode=='off':need(all(container_flags),'unchanged default writer changed baseline NPZ bytes')
    codec=result.get('storage_metrics')
    if mode=='on':
        need(isinstance(codec,dict) and codec.get('policy_record')==active['sensor_stream_codec_record']
             and codec.get('implementation')==POLICY and codec.get('compression_level')==1
             and codec.get('frames')==1 and codec.get('required_packet_readback_preserved') is True
             and codec.get('container_bytes_may_differ') is True
             and result.get('codec_events')==codec.get('events')==reference(output/'derived_sensor_stream/codec_events.jsonl'),
            'codec benchmark did not exercise the bound level1 writer')
    else:need(codec is None and result.get('codec_events') is None,'codec benchmark baseline selected a codec')
    elapsed=result['derived_append_sec'];original=result['original_append_sec']
    need(all(type(x) in (int,float) and math.isfinite(x) and x>0 for x in [elapsed,original]),
        'codec benchmark measured append wall duration is invalid')
    return dict(result=result_ref,isolation=iso_ref,source_manifest=manifest_ref,
        actual_import_audits=[reference(p) for p in audits],derived_append_sec=elapsed,original_append_sec=original,
        total_record_sec=elapsed+original,total_npz_bytes=total_bytes,actual_packets=actual_refs,
        sensor_payload_bytes_independently_verified=True,npy_headers_and_members_identical=True,
        source_metadata_unchanged_except_archive_sha=True,container_bytes_identical=all(container_flags),
        required_original_readbacks=2)

def actual_codec_evidence(physics,worker):
    """Account for every source-bound codec write and mandatory packet readback.

    Pixel readback/byte comparison happens in the frozen SensorStream before its
    receipt is written. This review verifies those receipts and every archive
    digest; it does not replay the algorithm or claim a real-time acceptance.
    """
    physics=Path(physics);prerequisites=prerequisite_records()
    record=prerequisites['sensor_stream_codec_record'];final=worker['rgbd_final_metrics']
    count=final['frames'];need(type(count) is int and count>450,
        'codec trial lacks the frozen fault prefix and recovered suffix')
    child=read(reference(physics/'sensor_process/child_results.json'))
    need(child.get('frames')==count and child.get('failure') is None and child.get('finalization_failure') is None
         and child.get('physical_steps')==0 and child.get('blocked_step_attempts')==0,
        'codec sensor child did not seal its admitted capture count without stepping')
    fault_ref=reference(physics/'sensor_fault/events.jsonl')
    faults=[json.loads(x) for x in checked_path(fault_ref).read_bytes().splitlines() if x]
    need(len(faults)==count,'fault ledger count differs from codec capture count')
    streams={};total_bytes=0;total_write=0.
    for stream,metric in [('public_sensor_stream','sensor_stream'),('derived_sensor_stream','derived_sensor_stream')]:
        root=physics/stream;metrics=final[metric]
        need(metrics==child['final_metrics'][metric] and metrics.get('frames')==count
             and metrics.get('rejected_frames')==0 and 'storage_policy' not in metrics,
            'codec owner/sensor metrics differ or incompatible alias policy was active')
        need(not(root/'storage_reuse.jsonl').exists(),'legacy hardlink evidence cannot be combined with codec trial')
        index_ref=reference(root/'frames.jsonl');need(metrics.get('index')==index_ref,
            'actual codec stream index path/hash differs')
        rows=[json.loads(x) for x in checked_path(index_ref).read_bytes().splitlines() if x]
        codec=metrics.get('storage_codec')
        need(isinstance(codec,dict) and codec.get('policy_record')==record
             and codec.get('implementation')==POLICY and codec.get('compression_level')==1
             and codec.get('required_packet_readback_preserved') is True
             and codec.get('container_bytes_may_differ') is True,
            'actual lossless codec selection/readback/level differs')
        events_ref=reference(root/'codec_events.jsonl');need(codec.get('events')==events_ref,
            'codec rolling digest differs from complete event file SHA256')
        events=[json.loads(x) for x in checked_path(events_ref).read_bytes().splitlines() if x]
        need(len(rows)==len(events)==count,'codec receipts must cover every admitted frame exactly once')
        archive_bytes=0;write_wall=0.;packets=[];last_stamp=last_sim=None
        for i,(row,event) in enumerate(zip(rows,events)):
            directory=root/('frame_%06d'%i);metadata_ref=reference(directory/'sensor.json')
            metadata=read(metadata_ref);archive_ref=reference(directory/'sensor.npz');stat=(directory/'sensor.npz').stat()
            stamp=metadata.get('stamp_ns');sim=metadata.get('simulation_time_sec')
            need(row.get('frame_index')==i and row.get('cycle')==0 and row.get('rejection') is None
                 and row.get('packet')==metadata_ref and row.get('simulation_time_sec')==sim
                 and metadata.get('run_id')==worker['run_id'] and type(stamp) is int and stamp>0
                 and (last_stamp is None or stamp>last_stamp and sim>last_sim),
                'actual codec source index/frame/identity/time differs')
            need(event.get('schema')==1 and event.get('frame_index')==i
                 and event.get('simulation_time_sec')==sim and event.get('policy_record')==record
                 and event.get('metadata')==metadata_ref and event.get('archive')==archive_ref
                 and metadata.get('arrays_sha256')==archive_ref['sha256']
                 and event.get('codec')=='zip_deflate' and event.get('compression_level')==1
                 and event.get('required_packet_readback_completed') is True
                 and event.get('algorithm_array_bytes_unchanged') is True
                 and event.get('source_stamps_changed') is False
                 and event.get('archive_container_bytes_may_differ') is True and event.get('physical_steps')==0,
                'codec receipt archive/source/readback/byte-comparison identity differs')
            elapsed=event.get('write_wall_sec')
            need(type(elapsed) in (int,float) and math.isfinite(elapsed) and elapsed>0,
                'actual codec write duration is invalid')
            archive_bytes+=stat.st_size;write_wall+=elapsed
            packets.append(dict(metadata=metadata,archive=archive_ref,inode=(stat.st_dev,stat.st_ino)))
            last_stamp,last_sim=stamp,sim
        need(codec.get('frames')==count and codec.get('archive_bytes')==archive_bytes
             and abs(codec.get('write_wall_sec',math.inf)-write_wall)<=max(1e-9,write_wall*1e-12),
            'actual codec frame/byte/write-duration counters do not recompute')
        streams[stream]=dict(index=index_ref,events=events_ref,frames=count,archive_bytes=archive_bytes,
            write_wall_sec=write_wall,packets=packets)
        total_bytes+=archive_bytes;total_write+=write_wall
    changed_prefix=0
    for i,(original,derived) in enumerate(zip(streams['public_sensor_stream']['packets'],streams['derived_sensor_stream']['packets'])):
        omit=lambda value:{k:v for k,v in value.items() if k!='arrays_sha256'}
        need(omit(original['metadata'])==omit(derived['metadata']) and original['inode']!=derived['inode'],
            'codec changed sensor metadata/source time or reused an archive inode')
        fault=faults[i]
        need(fault.get('frame_index')==i and fault.get('source_stamp_ns')==original['metadata']['stamp_ns']
             and fault.get('simulation_time_sec')==original['metadata']['simulation_time_sec'],
            'codec sensor capture does not match original fault receipt')
        if fault.get('changed_pixels',0)>0:
            need(i<450 and original['archive']['sha256']!=derived['archive']['sha256'],
                'changed prefix lost its separate original/derived sensor evidence')
            changed_prefix+=1
        elif i>=450:
            need(fault.get('original_depth_sha256')==fault.get('derived_depth_sha256'),
                'recovered codec suffix changed its sensor depth bytes')
    need(changed_prefix>0,'actual codec trial did not exercise the changed fault prefix')
    for value in streams.values():value.pop('packets')
    capacity=actual_capacity_evidence(physics)
    return dict(prerequisites=prerequisites,absolute_capacity=capacity,actual_streams=streams,total_captures=count,
        total_codec_archives=count*2,total_archive_bytes=total_bytes,total_write_wall_sec=total_write,
        changed_prefix_frames=changed_prefix,original_destination_packet_readback_preserved=True,
        all_actual_ledger_rows_verified=True,every_archive_sha256_recomputed=True,
        source_metadata_unchanged_except_archive_sha=True,source_header_and_clock_unchanged=True,
        container_byte_identity_required=False,codec_level_verified_by_bound_writer_and_record=True,
        pixel_identity_enforced_by_bound_runtime_before_receipt=True,pixels_redecompressed_in_review=False,
        sensor_or_algorithm_inputs_changed=False,physical_step_checks_unchanged=True,
        full_task_pass_from_codec_only=False,real_time_performance_accepted=False)

def actual_capacity_evidence(physics):
    """Verify the separate resource observer; never call it a hard byte cap."""
    policy=capacity_evidence();root=C/'performance_r1601';criteria_ref=reference(root/'criteria.json')
    criteria=read(criteria_ref);result_ref=reference(root/'results.json');result=read(result_ref)
    launch_ref=reference(C/'support_diagnostic_full_r1596/criteria.json');launch=read(launch_ref)
    start=launch['absolute_budget_start_available_bytes'];stop=launch['absolute_budget_stop_available_bytes']
    need(type(start) is int and start>=28*GIB and stop==max(20*GIB,start-8*GIB)
         and launch.get('absolute_budget_plan')==policy['plan'],
        'actual launch absolute capacity admission or stop line differs')
    master=read(reference(C/'support_diagnostic_full_plan_r1595/criteria.json'))
    need(criteria.get('helper')==result.get('helper')==master.get('load_helper'),'actual resource observer helper differs')
    for record in (criteria,result):
        need(record.get('absolute_budget_plan')==policy['plan'] and record.get('launch_criteria')==launch_ref
             and record.get('launch_available_bytes')==start and record.get('stop_available_bytes')==stop
             and record.get('unit')=='simulation-support-diagnostic-full-r1599.service'
             and record.get('resource_stop_is_not_hard_byte_ceiling') is True,
            'actual resource observer policy/launch binding differs')
    need(criteria.get('physics_output')==str(physics) and criteria.get('period_sec')==2 and criteria.get('samples')==1000
         and criteria.get('storage_reserve_bytes')==20*GIB
         and criteria.get('physical_state_modified') is False
         and result.get('physical_steps_executed_by_sampler')==0 and result.get('owned_worker_seen') is True
         and result.get('end_reason')=='owned_task_stopped',
        'resource observer did not span the actual owned task without stepping')
    rows=[json.loads(x) for x in (root/'samples.jsonl').read_bytes().splitlines() if x]
    need(rows and len(rows)==result.get('samples'),'resource observer sample count differs')
    minimum=start;growth=0
    for i,row in enumerate(rows):
        available=row.get('ssd_free_bytes');need(type(available) is int and available>=0,
            'resource observer available-space reading invalid')
        need(row.get('index')==i and row.get('stop_available_bytes')==stop
             and row.get('global_growth_bytes_since_launch')==max(0,start-available)
             and row.get('resource_limit_reached') is (available<=stop)
             and row.get('resource_limit_reached') is False and row.get('resource_stop_written') is False,
            'absolute resource stop line was crossed or its sample accounting differs')
        minimum=min(minimum,available);growth=max(growth,max(0,start-available))
    need(result.get('resource_limit_reached') is False and result.get('minimum_available_bytes_observed')==minimum
         and result.get('maximum_global_growth_observed_bytes')==growth,
        'actual capacity observer final extrema or outcome differ')
    return dict(policy=policy['plan'],criteria=criteria_ref,result=result_ref,samples=reference(root/'samples.jsonl'),
        sample_count=len(rows),minimum_available_bytes_observed=minimum,maximum_global_growth_observed_bytes=growth,
        stop_available_bytes=stop,period_sec=2,resource_limit_reached=False,
        filesystem_growth_includes_unrelated_writers=True,resource_stop_is_not_hard_byte_ceiling=True,
        old_relative_disk_gate_passed=False,old_relative_gate_failure_preserved=True)

def historical_arrival_transition():
    transition=declared_delta(CODEC_SOURCE,ARRIVAL_SOURCE,ARRIVAL_PLAN,live=False)
    old=read(reference(ARRIVAL_SOURCE));record=read(old['arrival_input_capture_record'])
    need(set(transition['changed'])=={str(W/'simulation_validation/perception_process.py')},
        'historical observer transition changed another runtime file')
    for name in ('arrival_input_capture.py','arrival_capture_selection.py'):
        path=str(W/'simulation_validation'/name)
        need(record['source_files'][path]==old['canonical_source_sha256'][path]==reference(path)['sha256'],
            'retained observer implementation changed')
    return transition

def codec_current_binding():
    old_ref=read(reference(CODEC_SOURCE))['sensor_stream_codec_record'];old=read(old_ref)
    new_ref=read(reference(SOURCE))['sensor_stream_codec_record'];new=read(new_ref)
    plan=read(reference(CALLER_PLAN))
    need(new_ref['path']==str(CALLER_PLAN.parent/'stream_codec_record.json'),
        'active codec storage record escapes the exact current source plan')
    need({k:v for k,v in new.items() if k!='storage_binding'}=={k:v for k,v in old.items() if k!='storage_binding'},
        'codec remount changed implementation/policy beyond storage binding')
    before=old['storage_binding'];after=new['storage_binding']
    changes={k:dict(before=before.get(k),after=after.get(k)) for k in set(before)|set(after) if before.get(k)!=after.get(k)}
    need(set(changes)<={'mount_id','device'} and before['filesystem_uuid']==after['filesystem_uuid']
         =='32eb02e3-31f1-42c4-9b1a-6af81f5751e3' and plan['storage_binding']==after,
        'codec storage remount changed disk identity or frozen plan binding')
    need(read(reference(SOURCE))['canonical_source_sha256'].get(new_ref['path'])==new_ref['sha256'],
        'active codec storage record is not manifest bound')
    receipt=read(plan['codec_storage_rebind'])
    need(receipt.get('previous_record')==old_ref and receipt.get('current_record')==new_ref
         and receipt.get('storage_binding_changes')=={k:[v['before'],v['after']] for k,v in changes.items()}
         and receipt.get('same_physical_storage_uuid') is True
         and receipt.get('codec_source_parameters_and_numerical_stack_unchanged') is True
         and receipt.get('historical_codec_checks_reexecuted') is False,
        'same-SSD codec operational rebind receipt differs')
    return dict(active_record=new_ref,retained_test_record=old_ref,changes=changes,receipt=plan['codec_storage_rebind'],
        policy_and_implementation_unchanged=True,retained_checks_reexecuted=False)

def caller_source_transition():
    historical_arrival_transition()
    transition=declared_delta(ARRIVAL_SOURCE,CALLER_SOURCE,CALLER_PLAN,live=True)
    old=read(reference(ARRIVAL_SOURCE));new=read(reference(CALLER_SOURCE));plan=read(reference(CALLER_PLAN))
    need(set(transition['changed'])=={str(W/'simulation_validation/perception_process.py')},
        'caller wiring changed another existing runtime file')
    ignored={'canonical_source_sha256','retained_runtime_source_bindings','arrival_input_capture_record',
             'perception_candidate_record','sensor_stream_codec_record'}
    need({k:v for k,v in old.items() if k not in ignored}=={k:v for k,v in new.items() if k not in ignored},
        'caller source changed unrelated selection or metadata')
    codec_current_binding()
    from simulation_validation.perception_candidate_selection import record_for_current_runtime
    candidate_ref=new['perception_candidate_record'];candidate=read(candidate_ref)
    need(candidate_ref==plan['perception_candidate_record']
         and candidate_ref==reference(CALLER_PLAN.parent/'perception_candidate_record.json')
         and candidate==record_for_current_runtime(plan['storage_binding']),
        'fixed caller candidate source/proof binding differs')
    record_ref=new['arrival_input_capture_record'];record=read(record_ref)
    from simulation_validation.arrival_capture_selection import record_for_current_runtime as observer_record
    need(record_ref==plan['arrival_input_capture_record']
         and record_ref==reference(CALLER_PLAN.parent/'arrival_input_capture_record.json')
         and record==observer_record(plan['storage_binding'],candidate['candidate_source']),
        'observer is not bound to the actual selected caller')
    for name in ('arrival_input_capture.py','arrival_capture_selection.py'):
        path=str(W/'simulation_validation'/name)
        need(new['canonical_source_sha256'][path]==old['canonical_source_sha256'][path]==reference(path)['sha256'],
            'caller comparison changed observer implementation')
    need(plan.get('maximum_complete_task_entries')==1 and plan.get('automatic_retry') is False
         and plan.get('automatic_tuning') is False and plan.get('default_enabled') is False
         and plan.get('observer_implementation_and_limits_unchanged') is True
         and plan.get('original_geometry_ownership_clock_and_deadline_checks_retained') is True,
        'caller finite single-factor scope differs')
    return dict(transition,arrival_record=record_ref,perception_candidate_record=candidate_ref,
        operational_codec_remount=codec_current_binding())

def arrival_checks_evidence():
    summary=read(reference(ARRIVAL_CHECKS));criteria=read(summary['criteria']);active=read(reference(SOURCE))
    need(summary.get('source_manifest')==reference(CLOCK_SOURCE) and summary.get('all_passed') is True
         and summary.get('collected')==summary.get('executed')==61
         and summary.get('fresh_test_case_count')==61
         and summary.get('exact_collected_test_coverage') is True
         and all(summary.get(k)==0 for k in ('failures','errors','skipped','physical_steps')),
        'current caller/observer child wiring evidence is incomplete')
    need(summary.get('historical_checks')==reference(HISTORICAL_ARRIVAL_CHECKS)
         and summary.get('clock_publication_plan')==reference(CLOCK_PLAN), 'new child checks omit exact historical/source transition')
    off_ref=criteria['defaultoff_manifest'];off=read(off_ref);expected=dict(read(reference(CLOCK_SOURCE)))
    expected.pop('arrival_input_capture_record');expected.pop('perception_candidate_record')
    need(off==expected and criteria.get('plan')==reference(CALLER_PLAN),
        'current child checks changed more than the two default-off selections')
    collected=read(summary['collected_cases']);shards=summary['shards']
    expected_files=['test_perception_candidate_selection.py','test_arrival_capture_wiring.py','test_node_pipe.py']
    need(len(collected['shards'])==len(shards)==3 and [x['job']['file'] for x in collected['shards']]==expected_files,
        'current caller checks omit an affected child lifecycle file')
    all_ids=[];verified=[]
    for col,run in zip(collected['shards'],shards):
        job=col['job'];name=job['name'];need(run['name']==name and run.get('passed') is True,'current executed shard differs')
        for stage,row in [('collect',col),('run',run)]:
            root=ARRIVAL_CHECKS.parent/(stage+'_'+name);iso_ref=reference(root/'isolation_result.json');iso=read(iso_ref)
            command=read(reference(root/'command.json'));inventory=read(row['inventory'])
            need(row['isolation']==iso_ref and iso.get('passed') is True and iso.get('returncode')==0
                 and iso.get('source_manifest_sha256')==off_ref['sha256'] and not iso.get('source_changed')
                 and not iso.get('import_violations') and not iso.get('boundary_attempts')
                 and iso.get('sandbox',{}).get('private_namespace_verified') is True
                 and command.get('manifest')==off_ref['path'] and command.get('cpus')==list(range(4,12))
                 and command.get('hardware_access') is False
                 and command.get('network_permitted') is False and command.get('production_writable') is False
                 and inventory['exitstatus']==0 and inventory['collected_case_ids']==col['ids'],
                'current child exact collection/execution isolation failed')
            audits=list(root.glob('imports.*.json'));need(audits and len(audits)==iso.get('imported_source_audits'),
                'current child import audit missing')
            for path in audits:
                audit=read(reference(path));need(audit.get('complete') is True and not audit.get('violations'),
                    'current child import audit incomplete')
                for item in audit['sources']:
                    need(item.get('category') in ('project','runner_bootstrap'),
                         'new child checks introduced an undeclared executable fixture/category')
                    need(item['sha256']==item['expected_sha256']==reference(item['path'])['sha256'],
                        'current child imported source bytes changed')
                    if item.get('category')=='project':
                        need(off['canonical_source_sha256'].get(item['path'])==item['sha256']
                             and active['canonical_source_sha256'].get(item['path'])==item['sha256'],
                             'historical child actual project import differs from current bytes')
        tree=ET.parse(checked_path(run['junit']));actual=[x.get('classname','')+'::'+x.get('name','') for x in tree.iter('testcase')]
        need(len(actual)==run['executed']==len(col['ids'])
             and sorted(actual)==sorted(col['expected_junit_ids'])==sorted(run['actual_junit_ids'])
             and not list(tree.iter('failure')) and not list(tree.iter('error')) and not list(tree.iter('skipped')),
            'current child actual JUnit failed or differs from collection')
        all_ids+=col['ids'];verified.append(dict(name=name,cases=len(actual),isolation=run['isolation'],junit=run['junit']))
    need(len(all_ids)==len(set(all_ids))==summary['executed'] and all_ids==collected['case_ids'],
        'current child cases omitted or duplicated')
    need(criteria['retained_caller_checks']==reference(C/'rgb_valid_caller_checks_r1497/results.json')
         and criteria['retained_caller_checks_reexecuted'] is False,'retained118 source proof was relabelled')
    return dict(results=reference(ARRIVAL_CHECKS),criteria=summary['criteria'],fresh_cases=0,retained_cases=len(all_ids),execution_manifest=reference(CLOCK_SOURCE),reexecuted=False,shards=verified,
        retained_caller118=criteria['retained_caller_checks'],historical200_and246_reexecuted=False,
        historical_observer26=reference(C/'arrival_freeze_checks_r1469/results.json'))

def actual_arrival_diagnostic(physics):
    """Validate recorded live calls, not reproduce or qualify their geometry."""
    root=Path(physics)/'production_graph/perception_process';output=root/'arrival_input_capture'
    child=read(reference(root/'child_results.json'));runtime=read(reference(root/'runtime.json'))
    wrapper=child.get('arrival_input_capture');record=read(reference(SOURCE))['arrival_input_capture_record']
    need(isinstance(wrapper,dict) and wrapper.get('record')==record and wrapper.get('output')==str(output)
         and wrapper.get('installed') is True and wrapper.get('complete') is True and not wrapper.get('adapter_errors'),
        'arrival observer adapter absent, failed or incomplete')
    need(runtime['arrival_input_capture']['record']==record and runtime['arrival_input_capture']['installed'] is True,
        'arrival selected runtime does not bind actual observer record')
    result_ref=reference(output/'results.json');result=read(result_ref);config=read(reference(output/'configuration.json'))
    need(wrapper.get('observer')==result and result.get('complete') is True and not result.get('errors')
         and result.get('dropped_records')==0 and result.get('pending_bytes')==0
         and result.get('writer_thread_alive_at_seal') is False and result.get('unsealed_records')==0
         and result.get('original_algorithm_calls_not_repeated') is True
         and result.get('features_tf_feedback_not_queried_by_observer') is True,
        'arrival durable dataset was not sealed complete')
    need(config.get('observer_source')==reference(W/'simulation_validation/arrival_input_capture.py')
         and config.get('original_node_source')==read(record)['original_source']
         and config.get('observer_close_wait_budget_sec')==2. and config.get('maximum_total_array_bytes')==512*1024**2
         and config.get('world_truth_used') is False and config.get('acceptance_or_timestamp_changed') is False,
        'arrival dataset source/limit/scope changed')
    receipts=result['receipts'];need(len(receipts)==result['durable_records']==result['enqueued_records'],'arrival record accounting differs')
    kinds={};inputs={};returns={};arrays={}
    for number,receipt in enumerate(receipts,1):
        need(receipt==reference(output/('record_%04d.json'%number)),'arrival receipt path/hash differs')
        row=read(receipt);need(row.get('index')==number and row.get('observer_diagnostic_only') is True,'arrival record index/scope differs')
        kind=row['kind'];kinds[kind]=kinds.get(kind,0)+1;body=row['structure']
        for value in row['arrays'].values():
            path=checked_path(value);need(path.parent==output and path.name=='array_'+value['sha256']+'.npy','arrival raw array path/hash differs')
            arrays[value['path']]=value
        if kind=='freeze_measured_face_input':
            index=body['freeze_call_index'];need(index not in inputs and body.get('features_tf_depth_conversion_not_invoked') is True,'arrival freeze input duplicated or extra work recorded')
            for key in ['source','bgr','whole_mask','rgb_valid']:need(body.get(key) is not None,'arrival actual premotion input missing: '+key)
            original=body['original_function'];need(original.get('callable') is True and isinstance(original.get('source'),dict),'arrival original freeze source absent')
            checked_path(original['source']);inputs[index]=receipt
        elif kind=='freeze_measured_face_return':
            index=body['freeze_call_index'];need(index not in returns and body.get('original_called_once') is True,'arrival freeze completion duplicated or calls repeated')
            need((body.get('actual_exception') is None)!=(body.get('actual_return') is None),'arrival original result/exception boundary missing')
            returns[index]=receipt
    need(inputs and set(inputs)==set(returns)==set(range(1,result['observed_freeze_calls']+1)),
        'arrival observed freeze entry/return/exception coverage incomplete')
    return dict(record=record,result=result_ref,configuration=reference(output/'configuration.json'),records=len(receipts),
        kinds=kinds,freeze_calls=len(inputs),distinct_array_files=len(arrays),durable_bytes=result['durable_bytes'],
        copy_wall_ns=result['copy_wall_ns'],copy_thread_cpu_ns=result['copy_thread_cpu_ns'],writer_wall_ns=result['writer_wall_ns'],
        close_wait_wall_ns=result['observer_close_wait_wall_ns'],observer_wait_budget_sec=2.,whole_close_wall_bound_claimed=False,
        processing_calls=result.get('processed_arrival_calls'),sourceframe_input_is_live_not_fixed_replay=True,
        sourceframe_or_trajectory_identity_with1464_claimed=False,geometry_result_not_changed_or_requalified=True,
        diagnostic_dataset_complete=True,physical_phase_success_not_inferred=True)

def actual_perception_candidate_binding(physics):
    """Prove the effective child source; do not infer algorithm success from loading."""
    root=Path(physics)/'production_graph/perception_process'
    runtime_ref=reference(root/'runtime.json');child_ref=reference(root/'child_results.json')
    runtime=read(runtime_ref);child=read(child_ref);configuration=read(reference(root/'configuration.json'))
    manifest=read(reference(SOURCE));record_ref=manifest['perception_candidate_record'];record=read(record_ref)
    candidate=record['candidate_source'];original=record['original_source']
    need(configuration.get('original_source')==original and runtime.get('source')==candidate,
        'perception configuration baseline or effective runtime source differs')
    for data in (runtime,child):
        item=data.get('perception_candidate')
        need(isinstance(item,dict) and item.get('record')==record_ref
             and item.get('policy')=='rgb_valid_none_caller_v1'
             and item.get('original_source')==original and item.get('candidate_source')==candidate
             and item.get('actual_module_source')==candidate and item.get('callback_code_filename')==candidate['path']
             and item.get('targeted_checks')==record['targeted_checks']
             and item.get('production_applied') is False and item.get('hardware_connected') is False,
            'actual child/callback import did not bind the exact tested perception candidate')
    need(child.get('source_timestamps_preserved') is True and child.get('physical_steps')==0
         and runtime.get('monotonic_clock')=='same parent physical task clock',
        'selected perception source changed clock or physical ownership')
    pid=runtime['pid'];audit_ref=reference(Path(physics)/('imports.%s.json'%pid));audit=read(audit_ref)
    need(audit.get('pid')==pid and audit.get('complete') is True and not audit.get('violations'),
        'actual perception child import audit incomplete')
    sources=[r for r in audit['sources'] if r['path']==candidate['path']]
    need(sources and all(r['sha256']==r['expected_sha256']==candidate['sha256'] for r in sources)
         and not any(r['path']==original['path'] and r.get('label')=='exec' for r in audit['sources']),
        'child actually executed another perception caller source')
    observer=read(manifest['arrival_input_capture_record'])
    capture_configuration=read(reference(root/'arrival_input_capture/configuration.json'))
    need(observer['original_source']==capture_configuration['original_node_source']==candidate,
        'arrival observer is labelled as a different effective caller')
    return dict(record=record_ref,runtime=runtime_ref,child=child_ref,actual_import_audit=audit_ref,
        actual_original_source=original,actual_effective_source=candidate,
        candidate_import_verified=True,candidate_behavior_accepted_from_import=False,
        production_applied=False,physical_steps=0)

def actual_caller_freeze_behavior(physics):
    """Report retained real input/return pairs even if the optional whole recorder overflowed."""
    import numpy as np
    output=Path(physics)/'production_graph/perception_process/arrival_input_capture'
    summary=read(reference(output/'results.json'));record=read(read(reference(SOURCE))['perception_candidate_record'])
    candidate=record['candidate_source'];inputs={};returns={};appearance=[]
    for receipt in summary['receipts']:
        path=checked_path(receipt);need(path.parent==output,'freeze record escapes actual observation output')
        row=read(receipt);kind=row['kind'];body=row['structure']
        if kind=='freeze_measured_face_input':
            key=body['freeze_call_index'];need(key not in inputs,'duplicate actual freeze input')
            inputs[key]=(receipt,row)
        elif kind=='freeze_measured_face_return':
            key=body['freeze_call_index'];need(key not in returns,'duplicate actual freeze return')
            returns[key]=(receipt,row)
        elif kind=='appearance_return':appearance.append(receipt)
    pairs=[];failures={}
    for index in sorted(set(inputs)&set(returns)):
        ir,entry=inputs[index];rr,returned=returns[index];body=entry['structure'];result=returned['structure']
        need(body['check_current']['source']==candidate and body.get('features_tf_depth_conversion_not_invoked') is True
             and result.get('original_called_once') is True,'freeze input did not use selected caller/currentness check once')
        valid=body.get('rgb_valid');array_valid=False;all_true=None;array_ref=None
        if isinstance(valid,dict) and 'array' in valid:
            array_ref=entry['arrays'][valid['array']];path=checked_path(array_ref)
            need(path.parent==output and path.name=='array_'+array_ref['sha256']+'.npy','validity array identity differs')
            value=np.load(path,allow_pickle=False)
            array_valid=value.dtype==np.dtype(bool) and list(value.shape)==body['whole_mask']['shape']==valid['shape']
            all_true=bool(np.all(value)) if array_valid else None
        exc=result.get('actual_exception');value=result.get('actual_return')
        need((exc is None)!=(value is None),'freeze result/exception boundary absent')
        succeeded=bool(exc is None and isinstance(value,dict) and value.get('returned_none') is False
            and value.get('source_is_actual_input') is True and value.get('reference_digest'))
        if exc is not None:
            message=exc.get('type','')+': '+exc.get('message','');failures[message]=failures.get(message,0)+1
        pairs.append(dict(index=index,input=ir,returned=rr,actual_validity_is_boolean_image=array_valid,
            validity_all_true=all_true,validity_array=array_ref,freeze_returned_bound_face=succeeded,
            actual_exception=exc,actual_return=value,source_clock_record=body.get('clock')))
    return dict(observer_result=reference(output/'results.json'),whole_dataset_complete=summary.get('complete') is True,
        observed_freeze_calls=summary.get('observed_freeze_calls'),retained_input_count=len(inputs),retained_return_count=len(returns),
        paired_freeze_count=len(pairs),unpaired_inputs=sorted(set(inputs)-set(returns)),unpaired_returns=sorted(set(returns)-set(inputs)),
        pairs=pairs,actual_boolean_normalization_observed=bool(pairs) and all(p['actual_validity_is_boolean_image'] for p in pairs),
        successful_bound_freeze_returns=sum(p['freeze_returned_bound_face'] for p in pairs),actual_failures=failures,
        actual_original_input_invalid_rejection_observed=any('measured_face_source_inputs_invalid' in key for key in failures),
        appearance_return_records=appearance,common_face_identity_fallback_verified=False,
        common_face_identity_scope='not inferred from freeze success or module loading; appearance return paths require separate review',
        diagnostic_records_dropped=summary.get('dropped_records'),physical_phase_success_not_inferred=True)

def source_transition():
    historical=caller_source_transition()
    transition=declared_delta(CALLER_SOURCE,AFFINITY_SOURCE,AFFINITY_PLAN,live=True)
    old=read(reference(CALLER_SOURCE));new=read(reference(AFFINITY_SOURCE));plan=read(reference(AFFINITY_PLAN))
    path=str(W/'simulation_validation/process_affinity.py')
    need(set(transition['changed'])=={path},'affinity changed another existing runtime source')
    for key in ('production_candidate_record','perception_candidate_record','arrival_input_capture_record','sensor_stream_codec_record'):
        need(new[key]==old[key],'affinity changed another selected record: '+key)
    ignored={'canonical_source_sha256','retained_runtime_source_bindings','process_affinity_record'}
    need({k:v for k,v in old.items() if k not in ignored}=={k:v for k,v in new.items() if k not in ignored},'affinity unrelated manifest metadata changed')
    retained=dict(old.get('retained_runtime_source_bindings',{}));canonical=new['canonical_source_sha256']
    for p in transition['changed']:
        if p in retained:retained[p]=canonical[p]
    actual=new.get('retained_runtime_source_bindings',{})
    need(all(actual.get(p)==h for p,h in retained.items())
         and all(p in transition['added'] and canonical[p]==h for p,h in actual.items() if p not in retained),
        'retained bindings changed beyond declared affinity sources')
    record_ref=new['process_affinity_record'];record=read(record_ref)
    need(record_ref==plan['process_affinity_record']==reference(AFFINITY_PLAN.parent/'process_affinity_record.json')
         and new['canonical_source_sha256'].get(record_ref['path'])==record_ref['sha256']
         and record['policy']=='physics2_graph4_prediction2_v1' and record['cpu_budget']==list(range(4,12))
         and record['allocation']==dict(physics=[4,5],graph=[6,7,8,9],prediction=[10,11])
         and record['source_files']=={path:new['canonical_source_sha256'][path]}
         and record['max_threads']==256 and record['max_passes']==3
         and record['hardware_connected'] is False and record['production_files_modified'] is False,
        'selected affinity policy/source/budget differs')
    need(plan['default_enabled'] is False and plan['maximum_full_task_entries']==1
         and plan['automatic_retry'] is False and plan['physical_model_speed_clock_thresholds_unchanged'] is True
         and plan['baseline_full_review']==reference(C/'runtime_review_r1518/results.json'),
        'affinity finite single-factor scope differs')
    return dict(transition,historical_caller_transition=historical,process_affinity_record=record_ref)


def affinity_prerequisites():
    transition=source_transition();plan=read(reference(AFFINITY_PLAN));source=read(reference(AFFINITY_SOURCE))
    summary=read(reference(AFFINITY_CHECKS));criteria=read(summary['criteria'])
    need(summary['all_passed'] is True and summary['exact_collected_test_coverage'] is True
         and summary['collected']==summary['executed']==50
         and all(summary[k]==0 for k in ('failures','errors','skipped','physical_steps'))
         and summary['plan']==criteria['plan']==reference(AFFINITY_PLAN)
         and summary['source_manifest']==criteria['source_manifest']==reference(AFFINITY_SOURCE)
         and summary['process_affinity_record']==criteria['process_affinity_record']==source['process_affinity_record']
         and criteria['cpus']==list(range(4,12)) and criteria['maximum_workers']==1,
        'actual fifty affinity checks/source/cpu allocation differs')
    off_ref=criteria['defaultoff_manifest'];off=read(off_ref);expected=dict(source)
    need(expected.pop('process_affinity_record')==source['process_affinity_record'] and off==expected,'affinity default-off manifest changed beyond selector')
    collected=read(summary['collection']);executed=read(summary['inventory']);ids=collected['case_ids']
    need(len(ids)==len(set(ids))==50 and executed['collected_case_ids']==ids
         and executed['exitstatus']==0 and executed['intact_cpu_budget']==list(range(4,12))
         and executed['actual_namespace_is_private'] is True,'actual affinity inventory or intact budget differs')
    tree=ET.parse(checked_path(summary['junit']));actual=[x.get('classname','')+'::'+x.get('name','') for x in tree.iter('testcase')]
    need(len(actual)==50 and sorted(actual)==sorted(collected['expected_junit_ids'])==sorted(summary['actual_junit_ids'])
         and not list(tree.iter('failure')) and not list(tree.iter('error')) and not list(tree.iter('skipped')),'affinity JUnit coverage differs')
    for stage in ('collect','run'):
        root=AFFINITY_CHECKS.parent/stage;iso=read(reference(root/'isolation_result.json'));command=read(reference(root/'command.json'))
        need(iso['passed'] is True and iso['returncode']==0 and iso['source_manifest_sha256']==off_ref['sha256']
             and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts']
             and command['manifest']==off_ref['path'] and command['cpus']==list(range(4,12)), 'affinity actual isolation differs')
        audits=list(root.glob('imports.*.json'));need(audits and len(audits)==iso['imported_source_audits'],'affinity import audit missing')
        for p in audits:
            audit=read(reference(p));need(audit['complete'] is True and not audit['violations'],'affinity import audit incomplete')
            for item in audit['sources']:
                need(item['sha256']==item['expected_sha256']==reference(item['path'])['sha256'],'affinity actual import bytes changed')
                if item['category']=='project':need(off['canonical_source_sha256'].get(item['path'])==item['sha256'],'affinity project import not frozen')
    retained=read(plan['retained_dependency_audit'])
    for name,count in (('production_loader_checks_r1404',246),('sensor_codec_checks_r1445',200),('perception_candidate_wiring_checks_r1503',61)):
        item=retained['retained'][name];historical=read(item['results'])
        need(item['cases']==count and item['reexecuted'] is False and item['affinity_imported'] is False
             and historical['source_manifest']==item['execution_source'] and historical['all_passed'] is True,
            'retained historical execution source/count differs')
        for p,h in item['actual_sources'].items():
            if name=='perception_candidate_wiring_checks_r1503' and p==str(W/'simulation_validation/async_transport.py'):
                clock_transition=clock_source_transition()
                need(reference(CLOCK_PLAN.parent/'before/async_transport.py')['sha256']==h
                     ==read(reference(AFFINITY_SOURCE))['canonical_source_sha256'][p],
                     'historical1503 clock bytes not preserved exactly')
                current=read(reference(ARRIVAL_CHECKS))
                need(current['all_passed'] is True and current['source_manifest']==reference(CLOCK_SOURCE)
                     and current['historical_checks']==item['results'], 'affected historical caller checks lack current1571 replacement')
            else:need(reference(p)['sha256']==h,'retained actual import bytes changed: '+p)
        need(str(W/'simulation_validation/process_affinity.py') not in item['actual_sources'],'historical check imported changed affinity source')
    q=qualification_dependencies_current()
    helpers=dict(affinity_evidence_helper=reference(W/'.runtime/simulation_resume_r1017/affinity_runtime_evidence_r1532.py'),
        arm_owner_review_helper=reference(W/'.runtime/simulation_resume_r1017/staging_resume_r1522/arm_owner_review/arm_owner_steps.py'))
    cpu_checks_ref=reference(C/'cpu_runtime_checks_r1534/results.json');cpu_checks=read(cpu_checks_ref)
    arm_checks_ref=reference(C/'arm_owner_review_checks_r1533/results.json');arm_checks=read(arm_checks_ref)
    arm_receipt_ref=reference(C/'arm_owner_review_plan_r1533/execution_receipt.json');arm_receipt=read(arm_receipt_ref)
    cpu_criterion=read(cpu_checks['criteria']);cpu_preparation=read(cpu_criterion['preparation']);cpu_sources=cpu_preparation['helpers'][:2]
    arm_plan=read(arm_checks['plan']);arm_sources=arm_plan['helper_sources']
    need(cpu_checks['all_passed'] is True and cpu_checks['collected']==cpu_checks['executed']==5
         and all(cpu_checks[k]==0 for k in ('failures','errors','skipped','physical_steps'))
         and cpu_checks['source_manifest']==reference(AFFINITY_SOURCE)
         and cpu_checks['exact_collected_case_ids']==cpu_criterion['expected_case_ids']
         and cpu_checks['helper']==cpu_sources[0]
         and cpu_checks['helper']['sha256']==helpers['affinity_evidence_helper']['sha256']
         and cpu_checks['actual_runtime_cpu_use_claimed'] is False,
        'CPU evidence helper finite checks/source differ')
    need(arm_checks['all_passed'] is True and arm_checks['total_cases']==len(arm_checks['case_ids'])==27
         and arm_checks['skipped']==arm_checks['physical_steps']==0
         and all(case['passed'] is True for case in arm_checks['cases'])
         and arm_checks['case_ids']==arm_plan['expected_check_ids']==[case['id'] for case in arm_checks['cases']]
         and arm_checks['helper_sources']==arm_sources and arm_checks['fixture']==arm_plan['fixture']
         and helpers['arm_owner_review_helper'] in arm_checks['helper_sources']
         and arm_checks['fixture_source_manifest']==reference(CALLER_SOURCE)
         and arm_checks['fixture_source_relabelled'] is False
         and arm_receipt['accepted'] is True and arm_receipt['results']==arm_checks_ref,
        'generic ARM readonly evidence checks or original fixture attribution differ')
    for manifest_ref,extra in ((cpu_criterion['test_manifest'],cpu_sources),(arm_checks['test_source_manifest'],arm_sources)):
        test_source=read(manifest_ref);expected_source=dict(source)
        expected_source['canonical_source_sha256']=dict(source['canonical_source_sha256'])
        expected_source['canonical_source_sha256'].update({r['path']:r['sha256'] for r in extra})
        need(test_source==expected_source,'evidence-helper test manifest differs beyond its two declared files')
        for r in extra:checked_path(r)
    test_runs=((cpu_checks['collection'],cpu_criterion['test_manifest'],cpu_sources,[6,7]),
        (cpu_checks['isolation'],cpu_criterion['test_manifest'],cpu_sources,[6,7]),
        (arm_receipt['isolation'],arm_checks['test_source_manifest'],arm_sources,[8,9]))
    for iso_ref,test_ref,extra,cpus in test_runs:
        iso=read(iso_ref);root=checked_path(iso_ref).parent;command=read(reference(root/'command.json'))
        need(iso['passed'] is True and iso['returncode']==0 and not iso['source_changed']
             and not iso['import_violations'] and not iso['boundary_attempts']
             and iso['source_manifest_sha256']==test_ref['sha256']
             and command['manifest']==test_ref['path'] and command['manifest_sha256']==test_ref['sha256']
             and command['cpus']==cpus,
            'readonly evidence helper isolation failed')
        imported={};audits=list(root.glob('imports.*.json'))
        need(audits and len(audits)==iso['imported_source_audits'],'evidence helper actual import audit missing')
        frozen=read(test_ref)['canonical_source_sha256']
        for p in audits:
            audit=read(reference(p));need(audit['complete'] is True and not audit['violations'],'evidence helper import audit incomplete')
            for item in audit['sources']:
                need(item['sha256']==item['expected_sha256']==reference(item['path'])['sha256'],'evidence helper imported bytes changed')
                if item['category']=='project':need(frozen.get(item['path'])==item['sha256'],'evidence helper import not frozen')
                imported[item['path']]=item['sha256']
        need(all(imported.get(r['path'])==r['sha256'] for r in extra),'evidence helper or test file not actually imported')
    return dict(process_affinity_record=source['process_affinity_record'],affinity_source_plan=reference(AFFINITY_PLAN),
        affinity_checks=reference(AFFINITY_CHECKS),affinity_requalification=reference(QROOT/'results.json'),
        affinity_transition=transition,affinity_qualification=q,retained_dependency_audit=plan['retained_dependency_audit'],
        cpu_evidence_checks=cpu_checks_ref,arm_owner_evidence_checks=arm_checks_ref,arm_owner_execution_receipt=arm_receipt_ref,**helpers)


def clock_source_transition():
    transition=declared_delta(AFFINITY_SOURCE,CLOCK_SOURCE,CLOCK_PLAN,live=True)
    before=read(reference(AFFINITY_SOURCE));after=read(reference(CLOCK_SOURCE));plan=read(reference(CLOCK_PLAN))
    target=str(W/'simulation_validation/async_transport.py')
    need(transition['changed']==[target] and not transition['added']
         and {k:v for k,v in before.items() if k!='canonical_source_sha256'}
             =={k:v for k,v in after.items() if k!='canonical_source_sha256'},
         'clock correction changed another source or selection record')
    checks=read(reference(CLOCK_CHECKS))
    need(plan['targeted_checks']==reference(CLOCK_CHECKS) and checks['all_passed'] is True
         and checks['source_manifest']==reference(AFFINITY_SOURCE)
         and checks['collected']==checks['executed']==35 and checks['exact_collected_test_coverage'] is True
         and all(checks[k]==0 for k in ('failures','errors','skipped','physical_steps')),
         'clock source requires actual finite35 corrected audit')
    need(checks['original_failure']==reference(C/'clock_atomic_checks_r1561/results.json')
         and checks['original_failure_preserved'] is True and checks['tests_reexecuted'] is False
         and checks['new_executed_case_count']==0 and checks['protected_original_refs_unchanged'] is True,
         'clock component audit correction lost original failed host review or fabricated a rerun')
    need(plan['previous_failed_review']==reference(C/'runtime_review_r1555/results.json')
         and plan['qualification_execution_manifest']==reference(AFFINITY_SOURCE)
         and plan['qualification_reexecuted'] is False
         and all(plan[k] is False for k in ('original_deadlines_changed','mapping_tolerance_changed',
             'physical_model_changed','source_time_advanced_by_adapter','observer32_enabled','buffered_reader_enabled'))
         and plan['isolated_clock_publication_only'] is True and plan['thread_switch_ms']==.1,
         'clock source scope or failed predecessor changed')
    application=read(reference(CLOCK_PLAN.parent/'application.json'))
    need(application['plan']==reference(CLOCK_PLAN) and application['source_manifest']==reference(CLOCK_SOURCE)
         and application['target']==reference(target) and application['all_frozen_source_hashes_verified'] is True,
         'actual clock source application not bound')
    return dict(transition,clock_checks=reference(CLOCK_CHECKS),previous_failed_review=plan['previous_failed_review'],
        qualification_execution_manifest=reference(AFFINITY_SOURCE),historical_qualification_reexecuted=False,
        application=reference(CLOCK_PLAN.parent/'application.json'))


def actual_clock_publication_binding(physics):
    """Bind tested single-cache source to the actual two clock-using processes."""
    root=Path(physics);transition=clock_source_transition();manifest=read(reference(SOURCE))
    target=str(W/'simulation_validation/async_transport.py')
    task_clock=str(W/'simulation_validation/task_clock.py')
    transport=str(W/'simulation_validation/transport.py')
    graph_config=read(reference(root/'production_graph_process/configuration.json'))
    need(graph_config['task_clock_mode']=='physics','actual graph task clock mode changed')
    owner_config=read(reference(root/'configuration_criteria.json'))
    need(owner_config['task_clock']=='physics' and owner_config['frozen_source_manifest']==reference(SOURCE),
         'physical owner clock/source configuration differs')
    processes=[];shared=None
    for role,runtime_rel,clock_rel in (
        ('graph','production_graph_process/runtime.json','production_graph/task_clock/configuration.json'),
        ('perception','production_graph/perception_process/runtime.json','production_graph/perception_process/task_clock/configuration.json')):
        runtime_ref=reference(root/runtime_rel);runtime=read(runtime_ref);pid=runtime['pid']
        need(type(pid) is int and pid>0 and runtime['hardware_connected'] is False,'actual clock process identity invalid')
        audit_ref=reference(root/('imports.%d.json'%pid));audit=read(audit_ref)
        need(audit['pid']==pid and audit['complete'] is True and not audit['violations'],
             'actual clock process import audit incomplete')
        roles={}
        for path in (target,task_clock,transport):
            hits=[x for x in audit['sources'] if x['path']==path]
            need(len(hits)==1 and hits[0]['category']=='project'
                 and hits[0]['sha256']==hits[0]['expected_sha256']==manifest['canonical_source_sha256'][path]
                 ==reference(path)['sha256'],'actual clock source role not bound: '+path)
            roles[path]=reference(path)
        clock_ref=reference(root/clock_rel);clock=read(clock_ref)
        need(clock['source']==reference(task_clock) and clock['source_manifest']==reference(SOURCE)
             and clock['owner']=='actual parent mj_step via original source clock messages'
             and clock['original_task_numeric_limits_preserved'] is True and clock['source_headers_preserved'] is True
             and clock['production_files_modified'] is False and clock['real_time_performance_accepted'] is False,
             'actual TaskClock construction record differs')
        if shared is None:shared=clock['binding']
        need(clock['binding']==shared,'graph/perception task source mapping differs')
        processes.append(dict(role=role,pid=pid,runtime=runtime_ref,actual_import=audit_ref,
            task_clock_configuration=clock_ref,sources=roles))
    return dict(passed=True,transition=transition,processes=processes,shared_binding=shared,
        actual_source_and_TaskClock_construction_verified=True,direct_runtime_getter_identity_probe=False,
        source_semantics='tested async source routes public ROS getters and TaskClock to original ROS cache',
        raw_internal_now_ns_atomicity_claimed=False,original_mapping_tolerance_sec=1e-6,
        original_deadlines_changed=False,physical_success_inferred_from_import=False)


# Insert these functions into the reviewed full-task support helper.
# Requires its existing W/C/SOURCE/CLOCK_SOURCE/DIAG_* constants and
# need/read/reference/checked_path/declared_delta/Path/json helpers.

def diagnostic_source_transition():
    transition = declared_delta(CLOCK_SOURCE, SOURCE, DIAG_PLAN, live=True)
    before, after, plan = read(reference(CLOCK_SOURCE)), read(reference(SOURCE)), read(reference(DIAG_PLAN))
    diagnostic = str(W/'simulation_validation/planning_diagnostics.py')
    codec = str(W/'simulation_validation/support_diagnostic_codec.py')
    need(transition['changed'] == [diagnostic] and transition['added'] == [codec]
         and {k:v for k,v in before.items() if k != 'canonical_source_sha256'}
         == {k:v for k,v in after.items() if k != 'canonical_source_sha256'},
         'support diagnostic transition changed another source or selection record')
    need(plan['component'] == reference(DIAG_COMPONENT)
         and plan['original_function_and_verdicts_preserved'] is True
         and plan['physical_or_algorithm_parameters_changed'] is False
         and plan['observer32_enabled'] is False and plan['diagnostic_record_schema'] == 2
         and plan['host_decoder_ready'] is False and plan['no_automatic_physical_launch'] is True,
         'support diagnostic application scope differs')
    application_ref = reference(DIAG_PLAN.parent/'application.json')
    application = read(application_ref)
    need(application['plan'] == reference(DIAG_PLAN) and application['source_manifest'] == reference(SOURCE)
         and application['targets'] == [reference(diagnostic), reference(codec)]
         and application['all_source_hashes_verified'] is True
         and application['production_unchanged'] is True and application['physical_task_started'] is False,
         'support diagnostic actual source application differs')
    return dict(transition, application=application_ref, original_numeric_predicates_changed=False)


def diagnostic_prerequisites():
    transition = diagnostic_source_transition()
    component, checks = read(reference(DIAG_COMPONENT)), read(reference(DIAG_CHECKS))
    for summary, count, manifest in ((component, 26, CLOCK_SOURCE), (checks, 12, SOURCE)):
        need(summary['all_passed'] is True and summary['collected'] == summary['executed'] == count
             and summary['source_manifest'] == reference(manifest)
             and summary['exact_collected_test_coverage'] is True and not summary['source_changed']
             and all(summary[k] == 0 for k in ('failures', 'errors', 'skipped', 'physical_steps'))
             and summary['hardware_connected'] is False,
             'support diagnostic finite check provenance or verdict differs')
    need(component['performance_screen_passed'] is True and component['fixture_bytes_unchanged'] is True
         and component['component_only'] is True and component['full_task_speedup_claimed'] is False,
         'support diagnostic component scope differs')
    criteria = read(checks['criteria'])
    active = read(reference(SOURCE))['canonical_source_sha256']
    targets = [str(W/'simulation_validation'/n) for n in ('planning_diagnostics.py', 'support_diagnostic_codec.py')]
    need(criteria['source_manifest'] == reference(SOURCE)
         and criteria['application'] == transition['application'], 'canonical12 application binding differs')
    for phase in ('collect', 'run'):
        row = checks[phase]; binding = read(row['canonical_import_binding']); iso = read(row['isolation'])
        need(binding['source_manifest'] == reference(SOURCE) and binding['staging_module_substitution'] is False
             and binding['physical_steps'] == 0 and binding['hardware_connected'] is False
             and len(binding['bindings']) == 2
             and [x['source']['path'] for x in binding['bindings']] == targets,
             'canonical12 actual module binding missing')
        for item in binding['bindings']:
            p = item['source']['path']
            need(item['co_filename'] == p and item['source'] == reference(p)
                 and item['source']['sha256'] == active[p], 'canonical12 imported code path/hash differs')
        need(iso['passed'] is True and iso['returncode'] == 0
             and iso['source_manifest_sha256'] == criteria['test_manifest']['sha256']
             and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts'],
             'canonical12 isolation differs')
        found = set()
        for audit_ref in row['imports']:
            audit = read(audit_ref)
            need(audit['complete'] is True and not audit['violations'], 'canonical12 import audit incomplete')
            for item in audit['sources']:
                if item['path'] in targets:
                    need(item['category'] == 'project' and item['sha256'] == item['expected_sha256']
                         == active[item['path']], 'canonical12 diagnostic import hash differs')
                    found.add(item['path'])
        need(found == set(targets), 'canonical12 diagnostic sources not actually imported')
    validated_ref = reference(DIAG_PLAN.parent/'validated.json'); validated = read(validated_ref)
    need(validated['all12_passed'] is True and validated['source_manifest'] == reference(SOURCE)
         and validated['application'] == transition['application']
         and validated['canonical_import_regression'] == reference(DIAG_CHECKS)
         and validated['component'] == reference(DIAG_COMPONENT) and validated['automatic_deployment'] is False,
         'support diagnostic validation receipt differs')
    return dict(support_diagnostic_plan=reference(DIAG_PLAN), support_diagnostic_component=reference(DIAG_COMPONENT),
        support_diagnostic_checks=reference(DIAG_CHECKS), support_diagnostic_validation=validated_ref,
        support_diagnostic_source_transition=transition)


def actual_support_diagnostic_evidence(physics):
    """Host-only JSON/SHA custody proof; no isolated decoder or NPY execution."""
    import re
    root = Path(physics)
    output = root/'production_graph/planning_diagnostics'
    need(root.is_absolute() and root.resolve(strict=True) == root
         and output.resolve(strict=True) == output, 'support diagnostic output root is not canonical')
    source = read(reference(SOURCE))['canonical_source_sha256']
    runtime_ref = reference(root/'production_graph_process/runtime.json'); runtime = read(runtime_ref)
    pid = runtime['pid']
    need(type(pid) is int and pid > 0 and runtime['hardware_connected'] is False,
         'actual diagnostic graph process identity invalid')
    audit_ref = reference(root/('imports.%d.json' % pid)); audit = read(audit_ref)
    need(audit['pid'] == pid and audit['complete'] is True and not audit['violations'],
         'actual diagnostic graph import audit incomplete')
    imports = []
    for name in ('planning_diagnostics.py', 'support_diagnostic_codec.py'):
        p = str(W/'simulation_validation'/name); hits = [x for x in audit['sources'] if x['path'] == p]
        need(len(hits) == 1 and hits[0]['category'] == 'project'
             and hits[0]['sha256'] == hits[0]['expected_sha256'] == source[p] == reference(p)['sha256'],
             'actual diagnostic canonical source not imported: '+p)
        imports.append(reference(p))
    summary_ref = reference(output/'results.json'); summary = read(summary_ref)
    calls = summary['observation_support_calls']
    need(type(calls) is int and calls > 0 and summary['observation_support_record_limit'] == 256
         and summary['observation_support_record_errors'] == []
         and summary['observation_support_recording_complete'] is True
         and summary['verdicts_modified'] is False and summary['hardware_connected'] is False,
         'support diagnostic summary incomplete or contains a recording error')
    reports = sorted(output.glob('observation_support_[0-9][0-9][0-9][0-9].json'))
    metrics_paths = sorted(output.glob('observation_support_[0-9][0-9][0-9][0-9]_metrics.json'))
    need(len(reports) == min(calls, 256)
         and [p.name for p in reports] == ['observation_support_%04d.json' % n for n in range(1, min(calls, 256)+1)]
         and metrics_paths == [p.with_name(p.stem+'_metrics.json') for p in reports]
         and not list(output.glob('observation_support_*_error.json')),
         'support diagnostic report/metrics pairing or error inventory differs')
    tag = '__support_ticket_array_v1__'; codec = 'lossless_support_ticket_arrays_v1'
    blobs = {}; records = []
    def nonnegative(value):
        return type(value) is int and value >= 0
    def walk(value, allow_arrays):
        if isinstance(value, list):
            return sum(walk(x, allow_arrays) for x in value)
        if not isinstance(value, dict):
            return 0
        if tag not in value:
            return sum(walk(x, allow_arrays) for x in value.values())
        need(allow_arrays and set(value) == {tag}, 'support array marker outside ticket or mixed mapping')
        description = value[tag]
        need(isinstance(description, dict) and set(description) == {'file','dtype','shape','original_strides','original_writeable'},
             'support array metadata fields differ')
        ref = description['file']; path = Path(ref['path']); digest = ref['sha256']
        need(isinstance(digest, str) and re.fullmatch('[0-9a-f]{64}', digest) is not None
             and path.parent == output and path.name == 'support_array_'+digest+'.npy'
             and path.resolve(strict=True) == path and not path.is_symlink()
             and path.stat().st_size <= 64*1024**2+65536, 'support array escaped bound root or size')
        need(isinstance(description['dtype'], str) and bool(description['dtype'])
             and isinstance(description['shape'], list) and isinstance(description['original_strides'], list)
             and len(description['shape']) == len(description['original_strides']) <= 32
             and all(nonnegative(x) for x in description['shape'])
             and all(type(x) is int for x in description['original_strides'])
             and type(description['original_writeable']) is bool, 'support array declared layout malformed')
        checked_path(ref)
        blobs[str(path)] = ref
        return 1
    for path, metrics_path in zip(reports, metrics_paths):
        need(not path.is_symlink() and not metrics_path.is_symlink(), 'support diagnostic report symlink forbidden')
        report_ref = reference(path); report = read(report_ref)
        metrics_ref = reference(metrics_path); metrics = read(metrics_ref)
        need(report['schema'] == 2 and report['diagnostic_codec'] == codec
             and report['verdict_modified'] is False and report['execution_authority'] is False
             and type(report['source_stamp_ns']) is int and report['source_stamp_ns'] > 0
             and isinstance(report['result'], list) and len(report['result']) == 2
             and all(isinstance(item, dict) for item in report['result']),
             'support report schema/result/authority differs')
        occurrences = walk(report['ticket'], True); walk(report['result'], False)
        need(metrics['schema'] == 1 and metrics['codec'] == codec and metrics['record'] == report_ref
             and checked_path(metrics['record']) == path and metrics['blob_occurrences'] == occurrences
             and all(nonnegative(metrics[k]) for k in ('blob_occurrences','blob_writes','blob_reuses','blob_written_bytes'))
             and metrics['blob_writes'] + metrics['blob_reuses'] == occurrences,
             'support metrics/reference/array occurrence binding differs')
        need(all(nonnegative(metrics[k]) for k in ('original_call_wall_ns','original_call_thread_cpu_ns',
                 'recorder_lock_wait_ns','completed_record_wall_ns'))
             and metrics['metrics_receipt_write_excluded'] is True
             and metrics['encode_totals_include_array_stages'] is True and metrics['timings_additive'] is False
             and metrics['file_write_is_not_fsync_or_device_latency'] is True
             and metrics['clock'] == 'actual host perf_counter_ns/thread_time_ns'
             and metrics['hardware_connected'] is False, 'support timing scope or fields differ')
        stages = metrics['stages']
        need(isinstance(stages, dict) and {'encode_ticket_total','encode_result_total','json_encode','json_write',
             'json_byte_readback','json_memory_sha256','json_readback_sha256'} <= set(stages),
             'support diagnostic completed timing stages missing')
        for timing in stages.values():
            need(set(timing) == {'calls','wall_ns','thread_cpu_ns'} and all(nonnegative(x) for x in timing.values())
                 and timing['calls'] > 0, 'support diagnostic stage timing malformed')
        records.append(dict(report=report_ref, metrics=metrics_ref, source_stamp_ns=report['source_stamp_ns'],
            array_occurrences=occurrences, timings=metrics))
    return dict(passed=True, source_manifest=reference(SOURCE), graph_runtime=runtime_ref,
        graph_import_audit=audit_ref, actual_canonical_sources=imports, summary=summary_ref,
        report_count=len(records), original_support_call_count=calls, records=records,
        unique_blobs=[blobs[p] for p in sorted(blobs)], host_decoded_array_values=False,
        declared_layout_only=True, all_referenced_file_hashes_verified=True,
        original32_predicates_changed=False, timings_additive=False,
        source_timestamps_substituted=False, real_time_performance_accepted=False)
