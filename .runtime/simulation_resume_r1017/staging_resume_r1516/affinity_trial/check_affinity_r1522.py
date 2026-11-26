"""Collect and execute one exact fifty-case affinity contract set, no physics."""
import copy
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OUT = C / 'affinity_checks_r1522'
MANIFEST = C / 'source_manifest_r1521.json'
PLAN = C / 'affinity_plan_r1520/criteria.json'
assert not OUT.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
plan = json.loads(PLAN.read_bytes())
source = json.loads(MANIFEST.read_bytes())
assert plan['source_manifest'] == reference(MANIFEST)
assert all(reference(p)['sha256'] == h for p,h in source['canonical_source_sha256'].items())
runner = checked_path(plan['runner'])
resource = resources()
assert resource['memory']['MemAvailable'] > 6 * 1024**3 and set(range(4,12)) <= set(resource['affinity'])
assert resource['cpu_quota_us'] in (None, '-1')
storage, binding = _storage(OUT, 'ssd')
OUT.mkdir()
default = copy.deepcopy(source)
assert default.pop('process_affinity_record') == plan['process_affinity_record']
off = OUT / 'defaultoff_source_manifest.json'
write_new(off, default)
write_new(OUT / 'criteria.json', dict(schema=1, source_manifest=reference(MANIFEST),
    plan=reference(PLAN), defaultoff_manifest=reference(off), process_affinity_record=plan['process_affinity_record'],
    runner=reference(runner), cpus=list(range(4,12)), maximum_workers=1, expected_cases=50,
    collect_before_execution=True, entry_timeout_sec=120., resources=resource,
    reason_for_single_worker='real affinity fixtures need intact eight-CPU budget; avoid competing full-budget workers',
    hardware_connected=False, physical_steps=0, automatic_retry=False, storage_binding=binding, helper=reference(__file__)))
result = dict(schema=1, all_passed=False, collected=0, executed=0, failures=0, errors=0, skipped=0,
    exact_collected_test_coverage=False, source_manifest=reference(MANIFEST), plan=reference(PLAN),
    criteria=reference(OUT / 'criteria.json'), process_affinity_record=plan['process_affinity_record'],
    hardware_connected=False, physical_steps=0)
began = time.monotonic()
try:
    collected = run_isolated(OUT / 'collect', off, [str(runner),'--collect-only'], cpus=list(range(4,12)), timeout_sec=120.)
    inv = json.loads((OUT / 'collect/test_inventory.json').read_bytes())
    ids = inv['collected_case_ids']
    assert collected['passed'] and inv['exitstatus'] == 0 and len(ids) == len(set(ids)) == 50
    result['collected'] = len(ids)
    result['collection'] = write_new(OUT / 'collected_cases.json', dict(case_ids=ids,
        expected_junit_ids=inv['expected_junit_ids'], inventory=reference(OUT / 'collect/test_inventory.json'),
        isolation=reference(OUT / 'collect/isolation_result.json')))
    control_now = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
    assert not control_now['user_paused'] and control_now['resume'] == control['resume']
    executed = run_isolated(OUT / 'run', off, [str(runner)], cpus=list(range(4,12)), timeout_sec=120.)
    actual_inv = json.loads((OUT / 'run/test_inventory.json').read_bytes())
    tree = ET.parse(OUT / 'run/junit.xml')
    cases = list(tree.iter('testcase'))
    actual = [row.get('classname','') + '::' + row.get('name','') for row in cases]
    result.update(executed=len(cases), failures=len(list(tree.iter('failure'))), errors=len(list(tree.iter('error'))),
        skipped=len(list(tree.iter('skipped'))), actual_junit_ids=actual,
        exact_collected_test_coverage=(actual_inv['collected_case_ids'] == ids and sorted(actual) == sorted(inv['expected_junit_ids'])),
        isolation=reference(OUT / 'run/isolation_result.json'), inventory=reference(OUT / 'run/test_inventory.json'),
        junit=reference(OUT / 'run/junit.xml'))
    assert actual_inv['affinity_module'] == inv['affinity_module'] == reference(W / 'simulation_validation/process_affinity.py')
    assert actual_inv['intact_cpu_budget'] == list(range(4,12)) and actual_inv['actual_namespace_is_private'] is True
    result['all_passed'] = bool(executed['passed'] and actual_inv['exitstatus'] == 0
        and result['exact_collected_test_coverage'] and result['executed'] == 50
        and not any(result[k] for k in ('failures','errors','skipped')))
except BaseException as exc:
    result['host_error'] = dict(type=type(exc).__name__, message=str(exc))
result['wall_sec'] = time.monotonic() - began
write_new(OUT / 'results.json', result)
storage.validate(OUT, expected=binding)
print(json.dumps({k:result.get(k) for k in ('all_passed','collected','executed','failures','errors','skipped','host_error','wall_sec')}))
if not result['all_passed']:
    raise SystemExit(2)
