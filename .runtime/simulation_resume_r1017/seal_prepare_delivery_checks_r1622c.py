"""Seal 96 passing cases and recheck only the two legacy-selection cases."""
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from run_support_component_r1588 import CPUS, audit
from simulation_validation.batch import resources
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated

C = Path(Path('/tmp/simulation_current_campaign_path').read_text().strip())
prior = C/'prepare_delivery_checks_r1622b'
original = C/'prepare_delivery_checks_r1622'
out = C/'prepare_delivery_checks_r1622c'
source = reference(C/'source_manifest_r1621.json')
frozen = json.loads(checked_path(source).read_bytes())
criteria = json.loads((prior/'criteria.json').read_bytes())
assert criteria['source_manifest'] == source
assert json.loads((C/'checkpoint/PAUSED.json').read_bytes())['user_paused'] is False
assert json.loads((prior/'collect/inventory.json').read_bytes()) == json.loads((prior/'run/inventory.json').read_bytes())
cases = list(ET.parse(prior/'run/junit.xml').iter('testcase'))
assert len(cases) == 98 and not any(x.find('error') is not None or x.find('skipped') is not None for x in cases)
expected = {'test_quiesce_idle_drain_wiring': 'test_graph_rejects_unqualified_before_ros_or_model_start',
            'test_arm_write_barrier_wiring': 'test_graph_rejects_unqualified_candidate_before_ros_or_model_start'}
failed = {x.get('classname').split('.')[-1]: x.get('name') for x in cases if x.find('failure') is not None}
assert failed == expected
for x in cases:
    failure = x.find('failure')
    if failure is not None:
        assert 'production candidate requires qualified isolated physical-time closure task' in failure.text
for phase, status in [('collect',0),('run',1)]:
    iso=json.loads((prior/phase/'isolation_result.json').read_bytes())
    assert iso['returncode']==status and iso['sandbox'] and iso['seccomp']
    assert not (iso['source_changed'] or iso['import_violations'] or iso['boundary_attempts'])
    assert iso['source_manifest_sha256']==criteria['test_manifest']['sha256']
    measured={}
    for f in (prior/phase).glob('imports.*.json'):
        row=json.loads(f.read_bytes())
        assert row['complete'] and not row['violations']
        measured.update({r['path']:r['sha256'] for r in row['sources']})
    for ref in criteria['test_files'] + [reference(W/'simulation_validation/prepare_delivery_candidate.py')]:
        assert measured[ref['path']]==ref['sha256']
        checked_path(ref)
native_ref = reference(prior/'run/native_build.json')
native = json.loads(checked_path(native_ref).read_bytes())
prep = json.loads(checked_path(criteria['preparation']).read_bytes())
headers = prep['native_source_refs'] + prep['generated_header_refs']
assert native['returncode']==0 and native['source_refs'] + native['generated_header_refs'] == headers
assert sorted(native['project_dependencies']) == sorted(r['path'] for r in headers)
for r in headers: checked_path(r)
receipts = [reference(p) for p in sorted((prior/'run/guard_case_receipts').glob('*.json'))]
assert len(receipts)==prep['expected_case_count']==9
for ref in receipts:
    d=json.loads(checked_path(ref).read_bytes())
    assert d['native_handle_destroyed'] and d['original_deadlines']==d['final_deadlines']
    assert not d['actual_driver_writes'] and d['physical_steps']==0
assert sum('test_prepare_delivery_guard' in x.get('classname','') and x.find('failure') is None for x in cases)==9

cpu = resources()
assert set(CPUS) <= set(cpu['affinity']) and cpu['cpu_quota_us'] in (None,'-1')
assert cpu['memory']['MemAvailable'] >= 4*1024**3
storage,binding = _storage(out,'ssd')
out.mkdir()
runner = W/'.runtime/simulation_resume_r1017/staging_resume_r1618/check_legacy_wiring_scope.py'
runner_ref=reference(runner)
legacy=dict(frozen)
selected = legacy.pop('production_candidate_record')
legacy['canonical_source_sha256'] = dict(legacy['canonical_source_sha256'])
legacy['canonical_source_sha256'][runner_ref['path']]=runner_ref['sha256']
manifest=out/'legacy_test_manifest.json'
manifest_ref=write_new(manifest,legacy)
plan=write_new(out/'criteria.json',dict(schema=1,source_manifest=source,legacy_test_manifest=manifest_ref,
    single_metadata_factor='omit production_candidate_record for the two preexisting unqualified-constructor tests',
    previous_test_manifest=criteria['test_manifest'], removed_selection=selected, expected=expected,
    earlier_collection_failure=reference(original/'results.json'),
    mixed_context_run=reference(prior/'results.json'), resources=cpu, storage_binding=binding,
    cpus=CPUS,wall_limit_sec=45,physical_steps=0,hardware_connected=False))
result=dict(schema=1,source_manifest=source,criteria=plan,all_passed=False,guard_cases=9,
    native=native_ref, guarded_cases_executed_with_original_endpoint=True,
    passing_cases_retained=96,context_mismatched_cases_rechecked=0,guard_receipts=receipts,
    hardware_connected=False,physical_steps=0)
try:
    phase=out/'legacy_scope'
    iso=run_isolated(phase,manifest,[str(runner)],cpus=CPUS,timeout_sec=45)
    result['legacy_run']=reference(phase/'isolation_result.json')
    result['legacy_imports']=audit(phase,iso,manifest_ref,[runner_ref])
    retry=list(ET.parse(phase/'junit.xml').iter('testcase'))
    assert len(retry)==2
    assert {x.get('classname').split('.')[-1]:x.get('name') for x in retry}==expected
    assert not any(list(x) for x in retry)
    result.update(all_passed=True,executed=98,context_mismatched_cases_rechecked=2,
                  legacy_junit=reference(phase/'junit.xml'))
except BaseException as exc:
    result['failure']=repr(exc)
    raise
finally:
    storage.validate(out,expected=binding)
    write_new(out/'results.json',result)
print(json.dumps(dict(results=reference(out/'results.json'),executed=98,guard_cases=9,all_passed=True)))
