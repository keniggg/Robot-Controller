"""Collect and run the fixed caller-selector and affected child lifecycle checks."""
from concurrent.futures import ThreadPoolExecutor
import copy
import json
from pathlib import Path
import sys
import shutil
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
B = W / '.runtime/simulation_resume_r1017'
out = C / 'clock_wiring_checks_r1571'
plan = out
manifest = C / 'source_manifest_r1562.json'
previous_source = C / 'source_manifest_r1521.json'
historical = C / 'perception_candidate_wiring_checks_r1503/results.json'
historical_result = json.loads(checked_path(reference(historical)).read_bytes())
historical_inventory = checked_path(historical_result['collected_cases'])
historical_cases = json.loads(historical_inventory.read_bytes())
assert reference(historical_inventory)['sha256'] == '3746171a55c7d1473882abc098d9ab6187998d159a058a9d6668a7fd43952625'
assert historical_result['all_passed'] and historical_result['executed'] == 61
assert historical_result['source_manifest'] == reference(C / 'source_manifest_r1506.json')
assert not out.exists()
control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
assert control['user_paused'] is False and control['resume'] == reference(C / 'resume_r1513/authorization.json')
assert control.get('new_user_deadline') is None and control.get('timed_pause_request') is None
continuation_path = C / 'continue_r1574/authorization.json'
assert reference(continuation_path)['sha256'] == 'd1790fd21b6f94c7761bf9668104a3594c87a89429d593a004b92b79f7c0f723'
assert control['continuation'] == reference(continuation_path)
continuation = json.loads(continuation_path.read_bytes())
assert continuation['source_manifest'] == reference(previous_source) and continuation['existing_resume'] == control['resume']
source_plan = C / 'clock_publication_plan_r1562/criteria.json'
application = json.loads(checked_path(reference(source_plan)).read_bytes())
applied = json.loads(checked_path(reference(source_plan.parent / 'application.json')).read_bytes())
m = json.loads(manifest.read_bytes())
prior = json.loads(previous_source.read_bytes())
target = W / 'simulation_validation/async_transport.py'
assert application['previous_manifest'] == reference(previous_source)
assert application['source_manifest'] == applied['source_manifest'] == reference(manifest)
assert application['continuation'] == reference(continuation_path)
assert reference(manifest)['sha256'] == '2c06041f60ee3929c339273933b8458f94bd08c136b1bda12d815ffa1628fbaa'
assert reference(source_plan)['sha256'] == 'f3a06658ba7be375479006828bb479ba65f8d2c86bb8f6853fa61707b6fdf82c'
assert application['changed_sources'] == [str(target)] and application['added_sources'] == []
assert application['isolated_clock_publication_only'] is True and application['original_deadlines_changed'] is False
assert applied['all_frozen_source_hashes_verified'] is True and applied['target'] == reference(target)
assert reference(target)['sha256'] == '100ad9d14a65c1f1e29a4e90eadcce83b3211676e1d57fe3375e8a815203b339'
expected = copy.deepcopy(prior)
expected['canonical_source_sha256'][str(target)] = reference(target)['sha256']
assert m == expected
assert all(reference(p)['sha256'] == h for p, h in m['canonical_source_sha256'].items())
caller_plan = C / 'perception_candidate_plan_r1500/criteria.json'
caller_application = json.loads(checked_path(reference(caller_plan)).read_bytes())
assert caller_application['source_manifest'] == reference(C / 'source_manifest_r1506.json')
runner = checked_path(caller_application['runner'])
assert reference(runner)['sha256'] == '19c7b7cc2545189b7882456d27db006b8f34d1c273ba0d909aac466abf654148'
old_source = json.loads(checked_path(historical_result['source_manifest']).read_bytes())
for key in ('production_candidate_record', 'perception_candidate_record', 'arrival_input_capture_record', 'sensor_stream_codec_record'):
    assert m[key] == old_source[key]
files = [W / 'simulation_validation' / col['job']['file'] for col in historical_cases['shards']]
assert all(reference(f)['sha256'] == old_source['canonical_source_sha256'][str(f)] for f in files)
res = resources()
assert set(range(4, 12)) <= set(res['affinity']) and res['cpu_quota_us'] == '-1'
assert res['memory']['MemAvailable'] > 4 * 1024**3
load = float(res['loadavg'].split()[0])
io_avg10 = float(res['pressure']['io'].splitlines()[0].split('avg10=')[1].split()[0])
workers = 3 if res['memory']['MemAvailable'] > 6 * 1024**3 and load < 8 and io_avg10 < 10 else 1
storage, binding = _storage(out, 'ssd')
assert binding == continuation['storage_binding']
assert shutil.disk_usage(out.parent).free > 20 * 1024**3
out.mkdir()
default = copy.deepcopy(m)
default.pop('perception_candidate_record')
default.pop('arrival_input_capture_record')
assert default['process_affinity_record'] == m['process_affinity_record']
off = out / 'defaultoff_source_manifest.json'
write_new(off, default)
jobs = [dict(name=col['job']['name'], file=col['job']['file'], count=len(col['ids']), cpus=list(range(4, 12)))
        for col in historical_cases['shards']]
expected_by_name = {col['job']['name']: col for col in historical_cases['shards']}
write_new(plan / 'criteria.json', dict(
    schema=1, source_manifest=reference(manifest), defaultoff_manifest=reference(off),
    plan=reference(caller_plan), clock_publication_plan=reference(source_plan), user_resume=control['resume'],
    continuation=reference(continuation_path),
    historical_checks=reference(historical), historical_collected_cases=reference(historical_inventory),
    jobs=jobs, resources=res, maximum_workers=workers, available_independent_files=3, user_worker_cap=8,
    resource_policy='three independent test files share the selected policy eight-CPU budget; CPUs0..3 excluded; BLAS1; reduce to one worker under measured memory/load/IO pressure',
    historical_resources_changed=True, previous_job_cpus={s['job']['name']:s['job']['cpus'] for s in historical_cases['shards']},
    previous_wall_sec=historical_result['wall_sec'], previous_time_is_not_new_performance_acceptance=True,
    collect_before_execution=True, entry_timeout_sec=120., runner=reference(runner),
    retained_caller_checks=reference(C / 'rgb_valid_caller_checks_r1497/results.json'),
    retained_caller_checks_reexecuted=False, exact_expected_case_ids=historical_cases['case_ids'],
    generated_fixture_policy='none declared by these unchanged 61 cases; unexpected executable fixture is rejected and its audit retained',
    physical_steps=0, hardware_connected=False, storage_binding=binding, helper=reference(__file__)))
began = time.monotonic()
result = dict(schema=1, all_passed=False, collected=0, executed=0, failures=0, errors=0, skipped=0,
    exact_collected_test_coverage=False, source_manifest=reference(manifest), criteria=reference(plan / 'criteria.json'),
    clock_publication_plan=reference(source_plan), historical_checks=reference(historical),
    historical_execution_manifest=historical_result['source_manifest'], fresh_test_case_count=61,
    physical_steps=0, hardware_connected=False, shards=[])

def import_evidence(path, isolation, *, require_async):
    assert isolation['passed'] is True and isolation['source_manifest_sha256'] == reference(off)['sha256']
    command = json.loads((path / 'command.json').read_bytes())
    assert command['cpus'] == list(range(4, 12)) and command['network_permitted'] is False
    assert command['hardware_access'] is False and command['production_writable'] is False
    audits = sorted(path.glob('imports.*.json'))
    assert audits and len(audits) == isolation['imported_source_audits']
    imported = {}
    for audit_path in audits:
        audit = json.loads(audit_path.read_bytes())
        assert audit['complete'] is True and not audit['violations']
        for item in audit['sources']:
            p = Path(item['path']); category = item['category']
            # This unchanged inventory generates data, but no executable fixture.
            # A new executable input needs its own declared provenance; do not
            # mistake expected_sha256=None for a canonical source mismatch.
            assert category != 'generated_fixture', ('UNDECLARED_GENERATED_FIXTURE', str(audit_path), str(p))
            assert category in ('project', 'runner_bootstrap')
            assert item['sha256'] == item['expected_sha256'] == reference(p)['sha256']
            if category == 'project':
                assert default['canonical_source_sha256'].get(str(p)) == item['sha256']
            imported[str(p)] = item['sha256']
    assert imported.get(str(runner)) == reference(runner)['sha256']
    if require_async:
        assert imported.get(str(target)) == reference(target)['sha256']
    return dict(command=reference(path / 'command.json'), audits=[reference(p) for p in audits],
        actual_async_source=reference(target) if str(target) in imported else None,
        generated_fixture_count=0, every_actual_source_byte_checked=True)


def collect(job):
    path = out / ('collect_' + job['name'])
    iso = run_isolated(path, off, [str(runner), '--test-file', job['file'], '--collect-only'],
                       cpus=job['cpus'], timeout_sec=120.)
    inv = json.loads((path / 'test_inventory.json').read_bytes())
    ids = inv['collected_case_ids']
    assert iso['passed'] and inv['exitstatus'] == 0 and len(ids) == len(set(ids)) > 0, job['name']
    assert len(ids) == job['count']
    expected = expected_by_name[job['name']]
    assert ids == expected['ids'] and inv['expected_junit_ids'] == expected['expected_junit_ids']
    actual_imports = import_evidence(path, iso, require_async=False)
    return dict(job=job, ids=ids, expected_junit_ids=inv['expected_junit_ids'],
        isolation=reference(path / 'isolation_result.json'), inventory=reference(path / 'test_inventory.json'),
        actual_import_evidence=actual_imports)

def run(col):
    job = col['job']
    path = out / ('run_' + job['name'])
    iso = run_isolated(path, off, [str(runner), '--test-file', job['file']], cpus=job['cpus'], timeout_sec=120.)
    inv = json.loads((path / 'test_inventory.json').read_bytes())
    tree = ET.parse(path / 'junit.xml')
    cases = list(tree.iter('testcase'))
    actual = [case.get('classname', '') + '::' + case.get('name', '') for case in cases]
    actual_imports = import_evidence(path, iso, require_async=True)
    counts = {kind: len(list(tree.iter(tag))) for kind, tag in [('failures', 'failure'), ('errors', 'error'), ('skipped', 'skipped')]}
    exact = inv['collected_case_ids'] == col['ids'] and sorted(actual) == sorted(col['expected_junit_ids'])
    return dict(name=job['name'], test_file=job['file'], executed=len(cases), **counts,
        actual_junit_ids=actual, exact_collected_test_coverage=exact,
        passed=bool(iso['passed'] and inv['exitstatus'] == 0 and exact and len(cases) == len(col['ids']) and not any(counts.values())),
        isolation=reference(path / 'isolation_result.json'), inventory=reference(path / 'test_inventory.json'),
        junit=reference(path / 'junit.xml'), actual_import_evidence=actual_imports)

try:
    with ThreadPoolExecutor(max_workers=workers) as pool:
        collected = list(pool.map(collect, jobs))
    ids = [case for col in collected for case in col['ids']]
    assert ids == historical_cases['case_ids'] and len(ids) == len(set(ids)) == 61
    result['collected'] = len(ids)
    result['collected_cases'] = write_new(out / 'collected_cases.json', dict(case_ids=ids, shards=collected))
    with ThreadPoolExecutor(max_workers=workers) as pool:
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
result['resource_after'] = resources()
result['source_unchanged_after_checks'] = all(reference(p)['sha256'] == h for p, h in m['canonical_source_sha256'].items())
result['all_passed'] = result['all_passed'] and result['source_unchanged_after_checks']
write_new(out / 'results.json', result)
storage.validate(out, expected=binding)
print(json.dumps({key: result.get(key) for key in (
    'all_passed', 'collected', 'executed', 'failures', 'errors', 'skipped',
    'exact_collected_test_coverage', 'wall_sec', 'host_error')}))
if not result['all_passed']:
    raise SystemExit(2)
