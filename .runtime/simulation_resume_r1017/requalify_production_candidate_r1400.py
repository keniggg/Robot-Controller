"""Seven fresh, source-bound prediction qualification cases; no world task."""
import json
from pathlib import Path
import subprocess
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
out = C/'production_candidate_requalification_r1400'
manifest = C/'source_manifest_r1403.json'
plan = C/'production_loader_plan_r1386/criteria.json'
checks = C/'production_loader_checks_r1404/results.json'
assert not json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused']
assert not out.exists()
source = json.loads(manifest.read_bytes())
for path, digest in source['canonical_source_sha256'].items():
    assert reference(path)['sha256'] == digest, path
candidate_record_ref = source['production_candidate_record']
candidate_record = json.loads(checked_path(candidate_record_ref).read_bytes())
directed = json.loads(checks.read_bytes())
assert directed['all_passed'] is True and directed['source_manifest'] == reference(manifest)
parameters = C/'simulation_speed_parameters_r1192/derived_parameters.json'
old = json.loads((C/'simulation_speed_requalification_r1194/criteria.json').read_bytes())
argv = list(old['argv'])
assert argv[:3] == ['-m','simulation_validation.closure_phase','qualify']
assert argv[argv.index('--parameter-record')+1] == str(parameters)
assert argv[argv.index('--timeout-sec')+1] == '40'
assert argv[argv.index('--contact-reference-policy')+1] == 'source_following_contact_closure_v1'
input_refs = {flag: reference(argv[argv.index(flag)+1]) for flag in
    ('--scene-manifest','--request','--collision-request','--contact-request')}
assert input_refs == old['immutable_request_refs']
resource = resources()
assert resource['memory']['MemAvailable'] > 6*1024**3
assert set([8,9]) <= set(resource['affinity'])
storage,binding = _storage(out,'ssd')
out.mkdir()
write_new(out/'criteria.json',dict(schema=1,created_utc_ns=time.time_ns(),
    user_resume=reference(C/'resume_r1384/authorization.json'),source_manifest=reference(manifest),
    plan=reference(plan),correction_plan=reference(C/'production_loader_test_correction_r1398/criteria.json'),probe_correction_plan=reference(C/'production_loader_probe_correction_r1401/criteria.json'),worker_fixture_correction_plan=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),loader_checks=reference(checks),production_candidate_record=candidate_record_ref,
    previous_qualification=reference(C/'simulation_speed_requalification_r1194/results.json'),
    fresh_physical_cases=4,fresh_protocol_cases=3,fresh_cases_total=7,
    historical_model_controls=old['historical_control_review'],historical_model_control_references=31,
    historical_model_controls_reexecuted=False,all_38_fresh=False,
    old_qualification_not_relabelled=True,immutable_request_refs=input_refs,
    parameter_record=reference(parameters),argv=argv,cpus=[8,9],resources=resource,
    original_prediction_wall_budget_sec=40.,outer_resource_budget_sec=300.,
    maximum_qualification_entries=1,automatic_retry=False,automatic_tuning=False,
    world_task_started=False,current_full_worker_qualified=False,full_task_success=None,
    lift_tested=False,hardware_connected=False,storage_binding=binding,helper=reference(__file__)))
iso = run_isolated(out/'qualification',manifest,argv,cpus=[8,9],timeout_sec=300.)
write_new(out/'qualification_receipt.json',iso)
qp = out/'qualification/qualification.json'
q = json.loads(qp.read_bytes()) if qp.exists() else {}
sources = q.get('binding',{}).get('sources',{})
actual_refs = [candidate_record_ref,reference(W/'simulation_validation/production_candidate_loader.py'),
               *candidate_record['modules'].values()]
accepted = bool(iso['passed'] and q.get('qualified') is True
    and [x.get('role') for x in q.get('cases',[])] == ['positive','repeat','collision_negative','contact_negative']
    and [x.get('role') for x in q.get('protocol_negatives',[])] == ['stale','future','source_invalid']
    and q.get('binding',{}).get('parameter_sha256') == reference(parameters)['sha256']
    and all(sources.get(ref['path']) == ref['sha256'] for ref in actual_refs))
sealed = False
if accepted:
    seal = subprocess.run([sys.executable,'-B','-m','simulation_validation.closure_phase','seal',
        '--run-directory',str(out/'qualification')],cwd=W,capture_output=True,text=True,timeout=60.)
    write_new(out/'seal_receipt.json',dict(returncode=seal.returncode,stdout=seal.stdout,stderr=seal.stderr))
    sealed = seal.returncode == 0 and (out/'qualification/accepted_phase_qualification.json').exists()
result = dict(accepted=accepted and sealed,source_manifest=reference(manifest),
    plan=reference(plan),correction_plan=reference(C/'production_loader_test_correction_r1398/criteria.json'),probe_correction_plan=reference(C/'production_loader_probe_correction_r1401/criteria.json'),worker_fixture_correction_plan=reference(C/'worker_prefix_test_correction_r1403/criteria.json'),loader_checks=reference(checks),production_candidate_record=candidate_record_ref,
    planned_fresh_case_count=7,fresh_case_count=len(q.get('cases',[]))+len(q.get('protocol_negatives',[])),
    actual_qualification_source_count=len(sources),actual_candidate_sources=actual_refs,
    qualification=reference(qp) if qp.exists() else None,
    accepted_qualification=reference(out/'qualification/accepted_phase_qualification.json') if sealed else None,
    checks=q.get('checks'),parameter_record=reference(parameters),
    historical_model_reference_count=31,historical_model_controls_reexecuted=False,all_38_fresh=False,
    current_full_worker_qualified=False,world_task_started=False,full_task_success=None,
    lift_tested=False,hardware_connected=False,automatic_retry=False)
write_new(out/'results.json',result)
storage.validate(out,expected=binding)
print(json.dumps(result,ensure_ascii=False))
if not result['accepted']:
    raise SystemExit(2)
