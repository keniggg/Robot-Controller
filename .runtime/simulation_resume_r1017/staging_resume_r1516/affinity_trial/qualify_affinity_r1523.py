"""Requalify seven prediction cases after one bound source changes; no world task."""
import json
from pathlib import Path
import subprocess
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT = C / 'affinity_requalification_r1523'
MANIFEST = C / 'source_manifest_r1521.json'
PLAN = C / 'affinity_plan_r1520/criteria.json'
CHECKS = C / 'affinity_checks_r1522/results.json'
assert not OUT.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
plan = json.loads(PLAN.read_bytes())
source = json.loads(MANIFEST.read_bytes())
tests = json.loads(CHECKS.read_bytes())
assert plan['source_manifest'] == tests['source_manifest'] == reference(MANIFEST)
assert tests['all_passed'] and tests['exact_collected_test_coverage'] and tests['collected'] == tests['executed'] == 50
assert tests['skipped'] == 0 and tests['process_affinity_record'] == plan['process_affinity_record']
assert all(reference(p)['sha256'] == h for p,h in source['canonical_source_sha256'].items())
expected = plan['expected_new_qualification_binding']
assert len(expected['sources']) == 47 and all(reference(p)['sha256'] == h for p,h in expected['sources'].items())
retained = json.loads(checked_path(plan['retained_dependency_audit']).read_bytes())
for entry in retained['retained'].values():
    checked_path(entry['results'])
    assert all(reference(p)['sha256'] == h for p,h in entry['actual_sources'].items())
production_record = json.loads(checked_path(source['production_candidate_record']).read_bytes())
actual_candidate_sources = [source['production_candidate_record'],
    reference(W / 'simulation_validation/production_candidate_loader.py'), *production_record['modules'].values()]
assert all(expected['sources'].get(r['path']) == r['sha256'] for r in actual_candidate_sources)
old_path = C / 'production_candidate_requalification_r1400/criteria.json'
old = json.loads(old_path.read_bytes())
argv = list(old['argv'])
assert argv[:3] == ['-m','simulation_validation.closure_phase','qualify']
assert argv[argv.index('--timeout-sec')+1] == '40' and old['cpus'] == [8,9]
assert argv[argv.index('--contact-reference-policy')+1] == 'source_following_contact_closure_v1'
inputs = {flag:reference(argv[argv.index(flag)+1]) for flag in ('--scene-manifest','--request','--collision-request','--contact-request')}
assert inputs == old['immutable_request_refs']
assert reference(argv[argv.index('--parameter-record')+1]) == old['parameter_record']
resource = resources()
assert resource['memory']['MemAvailable'] > 6 * 1024**3 and {8,9} <= set(resource['affinity'])
storage,binding = _storage(OUT, 'ssd')
OUT.mkdir()
write_new(OUT / 'criteria.json', dict(schema=1, user_resume=control['resume'], source_manifest=reference(MANIFEST),
    plan=reference(PLAN), affinity_checks=reference(CHECKS), process_affinity_record=plan['process_affinity_record'],
    retained_dependency_audit=plan['retained_dependency_audit'], previous_qualification_criteria=reference(old_path),
    immutable_request_refs=inputs, parameter_record=old['parameter_record'], argv=argv, cpus=[8,9], resources=resource,
    expected_qualification_binding=expected, fresh_physical_cases=4, fresh_protocol_cases=3, fresh_cases_total=7,
    historical_model_reference_count=31, historical_model_controls_reexecuted=False,
    original_prediction_wall_budget_sec=40., outer_resource_budget_sec=300.,
    maximum_entries=1, automatic_retry=False, world_task_started=False, hardware_connected=False, lift_tested=False,
    actual_role_policy_exercised=False, role_policy_requires_separate_actual_task_receipts=True,
    storage_binding=binding, helper=reference(__file__)))
began = time.monotonic()
result = dict(schema=1, accepted=False, source_manifest=reference(MANIFEST), plan=reference(PLAN),
    criteria=reference(OUT / 'criteria.json'), affinity_checks=reference(CHECKS),
    process_affinity_record=plan['process_affinity_record'], fresh_case_count=0,
    production_candidate_record=source['production_candidate_record'], actual_candidate_sources=actual_candidate_sources,
    loader_checks=retained['retained']['production_loader_checks_r1404']['results'], loader_checks_reexecuted=False,
    parameter_record=old['parameter_record'], planned_fresh_case_count=7, all_38_fresh=False,
    historical_model_reference_count=31, historical_model_controls_reexecuted=False,
    actual_role_policy_exercised=False, world_task_started=False, hardware_connected=False, lift_tested=False,
    full_task_success=None, real_time_performance_accepted=False)
try:
    iso = run_isolated(OUT / 'qualification', MANIFEST, argv, cpus=[8,9], timeout_sec=300.)
    write_new(OUT / 'qualification_receipt.json', iso)
    qpath = OUT / 'qualification/qualification.json'
    q = json.loads(qpath.read_bytes())
    result['fresh_case_count'] = len(q.get('cases',[])) + len(q.get('protocol_negatives',[]))
    result['qualification'] = reference(qpath)
    result['checks'] = q.get('checks')
    assert iso['passed'] and q.get('qualified') is True and q['binding'] == expected
    assert [x['role'] for x in q['cases']] == ['positive','repeat','collision_negative','contact_negative']
    assert [x['role'] for x in q['protocol_negatives']] == ['stale','future','source_invalid']
    seal = subprocess.run([sys.executable,'-B','-m','simulation_validation.closure_phase','seal',
        '--run-directory',str(OUT / 'qualification')], cwd=W, capture_output=True,text=True,timeout=60.)
    write_new(OUT / 'seal_receipt.json',dict(returncode=seal.returncode,stdout=seal.stdout,stderr=seal.stderr))
    assert seal.returncode == 0
    result['accepted_qualification'] = reference(OUT / 'qualification/accepted_phase_qualification.json')
    result['actual_qualification_source_count'] = len(q['binding']['sources'])
    result['accepted'] = True
except BaseException as exc:
    result['error'] = dict(type=type(exc).__name__, message=str(exc))
result['wall_sec'] = time.monotonic() - began
write_new(OUT / 'results.json',result)
storage.validate(OUT, expected=binding)
print(json.dumps({k:result.get(k) for k in ('accepted','fresh_case_count','actual_qualification_source_count','error','wall_sec')}))
if not result['accepted']:
    raise SystemExit(2)
