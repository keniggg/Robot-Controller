"""Collect and run the fixed caller-selector and affected child lifecycle checks."""
from concurrent.futures import ThreadPoolExecutor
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
B = W / '.runtime/simulation_resume_r1017'
plan = C / 'perception_candidate_wiring_plan_r1501'
out = C / 'perception_candidate_wiring_checks_r1503'
manifest = C / 'source_manifest_r1506.json'
assert not plan.exists() and not out.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert not control['user_paused'] and control['resume'] == reference(C / 'resume_r1513/authorization.json')
m = json.loads(manifest.read_bytes())
assert all(reference(p)['sha256'] == h for p, h in m['canonical_source_sha256'].items())
application = json.loads((C / 'perception_candidate_plan_r1500/criteria.json').read_bytes())
assert application['source_manifest'] == reference(manifest)
runner = checked_path(application['runner'])
res = resources()
assert res['memory']['MemAvailable'] > 6 * 1024**3 and set(range(4, 10)) <= set(res['affinity'])
storage, binding = _storage(out, 'ssd')
plan.mkdir()
out.mkdir()
default = copy.deepcopy(m)
default.pop('perception_candidate_record')
default.pop('arrival_input_capture_record')
off = out / 'defaultoff_source_manifest.json'
write_new(off, default)
jobs = [dict(name='selector', file='test_perception_candidate_selection.py', cpus=[4, 5]),
        dict(name='arrival_lifecycle', file='test_arrival_capture_wiring.py', count=27, cpus=[6, 7]),
        dict(name='node_pipe', file='test_node_pipe.py', count=4, cpus=[8, 9])]
write_new(plan / 'criteria.json', dict(
    schema=1, source_manifest=reference(manifest), defaultoff_manifest=reference(off),
    plan=reference(C / 'perception_candidate_plan_r1500/criteria.json'), user_resume=control['resume'],
    jobs=jobs, resources=res, maximum_workers=3,
    resource_policy='three independent test files, two CPUs each, six CPUs outside their affinity; no physical task',
    collect_before_execution=True, entry_timeout_sec=120., runner=reference(runner),
    retained_caller_checks=reference(C / 'rgb_valid_caller_checks_r1497/results.json'),
    retained_caller_checks_reexecuted=False, physical_steps=0, hardware_connected=False,
    storage_binding=binding, helper=reference(__file__)))
began = time.monotonic()
result = dict(schema=1, all_passed=False, collected=0, executed=0, failures=0, errors=0, skipped=0,
    exact_collected_test_coverage=False, source_manifest=reference(manifest), criteria=reference(plan / 'criteria.json'),
    physical_steps=0, hardware_connected=False, shards=[])

def collect(job):
    path = out / ('collect_' + job['name'])
    iso = run_isolated(path, off, [str(runner), '--test-file', job['file'], '--collect-only'],
                       cpus=job['cpus'], timeout_sec=120.)
    inv = json.loads((path / 'test_inventory.json').read_bytes())
    ids = inv['collected_case_ids']
    assert iso['passed'] and inv['exitstatus'] == 0 and len(ids) == len(set(ids)) > 0, job['name']
    if 'count' in job:
        assert len(ids) == job['count']
    return dict(job=job, ids=ids, expected_junit_ids=inv['expected_junit_ids'],
        isolation=reference(path / 'isolation_result.json'), inventory=reference(path / 'test_inventory.json'))

def run(col):
    job = col['job']
    path = out / ('run_' + job['name'])
    iso = run_isolated(path, off, [str(runner), '--test-file', job['file']], cpus=job['cpus'], timeout_sec=120.)
    inv = json.loads((path / 'test_inventory.json').read_bytes())
    tree = ET.parse(path / 'junit.xml')
    cases = list(tree.iter('testcase'))
    actual = [case.get('classname', '') + '::' + case.get('name', '') for case in cases]
    counts = {kind: len(list(tree.iter(tag))) for kind, tag in [('failures', 'failure'), ('errors', 'error'), ('skipped', 'skipped')]}
    exact = inv['collected_case_ids'] == col['ids'] and sorted(actual) == sorted(col['expected_junit_ids'])
    return dict(name=job['name'], test_file=job['file'], executed=len(cases), **counts,
        actual_junit_ids=actual, exact_collected_test_coverage=exact,
        passed=bool(iso['passed'] and inv['exitstatus'] == 0 and exact and len(cases) == len(col['ids']) and not any(counts.values())),
        isolation=reference(path / 'isolation_result.json'), inventory=reference(path / 'test_inventory.json'),
        junit=reference(path / 'junit.xml'))

try:
    with ThreadPoolExecutor(max_workers=3) as pool:
        collected = list(pool.map(collect, jobs))
    ids = [case for col in collected for case in col['ids']]
    assert len(ids) == len(set(ids))
    result['collected'] = len(ids)
    result['collected_cases'] = write_new(out / 'collected_cases.json', dict(case_ids=ids, shards=collected))
    with ThreadPoolExecutor(max_workers=3) as pool:
        result['shards'] = list(pool.map(run, collected))
    for key in ('executed', 'failures', 'errors', 'skipped'):
        result[key] = sum(shard[key] for shard in result['shards'])
    actual = [case for shard in result['shards'] for case in shard['actual_junit_ids']]
    result['exact_collected_test_coverage'] = (len(actual) == len(set(actual)) == len(ids)
        and all(shard['exact_collected_test_coverage'] for shard in result['shards']))
    result['all_passed'] = result['exact_collected_test_coverage'] and all(shard['passed'] for shard in result['shards'])
except BaseException as exc:
    result['host_error'] = dict(type=type(exc).__name__, message=str(exc))
result['wall_sec'] = time.monotonic() - began
write_new(out / 'results.json', result)
storage.validate(out, expected=binding)
print(json.dumps({key: result.get(key) for key in (
    'all_passed', 'collected', 'executed', 'failures', 'errors', 'skipped',
    'exact_collected_test_coverage', 'wall_sec', 'host_error')}))
if not result['all_passed']:
    raise SystemExit(2)
