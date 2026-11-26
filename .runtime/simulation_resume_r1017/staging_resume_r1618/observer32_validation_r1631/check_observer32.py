"""Prepared-only observer32 launcher; default plan never executes tests.

Run requires a future, explicitly bound, single-factor source/record application.
The current source1621/observer8 is rejected. No source is applied here.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import copy
import json
from pathlib import Path
import shutil
import sys
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = Path(__file__).resolve().parent
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
BASE = C / 'source_manifest_r1621.json'
BASE_SHA = '69c45caeadb28d2c6f42e08c098932fd8bb7774c88549d0ac6f1de1eb3eeca12'
CLOSED_PRIOR = C / 'runtime_review_r1629/results.json'
CLOSED_PRIOR_SHA = '931645b6b936fe9c025eb98e100181e5c24d159f6b737d07bfd82d34c702995c'
CONTINUATION = C / 'continue_r1618/authorization.json'
CONTINUATION_SHA = '7edae67752108516cd72a34f961ce541bd737a5ca09f3121ba2a6297f8f3b8a1'
MIN_SSD_AVAILABLE_BYTES = 6 * 1024**3
OFFLINE_FLOOR_BYTES = 11 * 1024**3 // 2
TARGET = W / 'simulation_validation/arrival_input_capture.py'
CANDIDATE = W / '.runtime/simulation_resume_r1017/staging_resume_r1539/observer/arrival_input_capture_slots32.py'
sys.path.insert(0, str(W))
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources


def read(ref):
    return json.loads(checked_path(ref).read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('plan', 'run'), nargs='?', default='plan')
    for name in ('source-manifest', 'source-plan', 'continuation', 'output'):
        parser.add_argument('--' + name, type=Path)
    for name in ('source-manifest', 'source-plan', 'continuation', 'preparation'):
        parser.add_argument('--expected-' + name + '-sha256')
    args = parser.parse_args()
    prep_path = D / 'PREPARATION.json'
    inventory = json.loads((D / 'TEST_INVENTORY.json').read_bytes())
    if args.operation == 'plan':
        print(json.dumps(dict(preparation=reference(prep_path), expected_cases=83,
            jobs=inventory['jobs'], execution_started=False,
            prerequisite='future exact observer32 manifest/arrival record; current task closed; explicit root selection',
            retained_replay=str(C / 'observer_replay_r1543/results.json'))))
        return 0
    assert all(getattr(args, name) is not None for name in (
        'source_manifest', 'source_plan', 'continuation', 'output',
        'expected_source_manifest_sha256', 'expected_source_plan_sha256',
        'expected_continuation_sha256', 'expected_preparation_sha256'))
    assert reference(prep_path)['sha256'] == args.expected_preparation_sha256
    prep = read(reference(prep_path))
    for ref in prep['prepared_sources'] + [prep['inventory'], prep['candidate'], prep['test_patch']]:
        checked_path(ref)
    assert prep['candidate'] == reference(CANDIDATE)
    assert reference(CANDIDATE)['sha256'] == '46ccb6a03442b07a6b75f6f98e778624841693b51d89c85a3d4d975857034400'
    manifest_ref = dict(path=str(args.source_manifest), sha256=args.expected_source_manifest_sha256)
    source_plan_ref = dict(path=str(args.source_plan), sha256=args.expected_source_plan_sha256)
    continuation_ref = dict(path=str(args.continuation), sha256=args.expected_continuation_sha256)
    current = read(manifest_ref); previous = read(reference(BASE)); source_plan = read(source_plan_ref)
    continuation = read(continuation_ref)
    assert manifest_ref != reference(BASE)
    assert reference(BASE)['sha256'] == BASE_SHA
    assert continuation_ref == dict(path=str(CONTINUATION), sha256=CONTINUATION_SHA)
    assert source_plan['continuation'] == continuation_ref
    assert source_plan['previous_manifest'] == reference(BASE) and source_plan['source_manifest'] == manifest_ref
    assert source_plan['changed_sources'] == [str(TARGET)]
    new_record_ref = current['arrival_input_capture_record']; old_record_ref = previous['arrival_input_capture_record']
    assert new_record_ref != old_record_ref and source_plan['added_sources'] == [new_record_ref['path']]
    expected_record = copy.deepcopy(read(old_record_ref))
    expected_record['source_files'][str(TARGET)] = reference(CANDIDATE)['sha256']
    assert read(new_record_ref) == expected_record
    expected = copy.deepcopy(previous)
    expected['canonical_source_sha256'][str(TARGET)] = reference(CANDIDATE)['sha256']
    expected['canonical_source_sha256'][new_record_ref['path']] = new_record_ref['sha256']
    expected['arrival_input_capture_record'] = new_record_ref
    assert current == expected, 'observer32 may not be combined with another factor'
    assert reference(TARGET)['sha256'] == reference(CANDIDATE)['sha256']
    assert all(reference(p)['sha256'] == h for p, h in current['canonical_source_sha256'].items())
    control = read(reference(C / 'checkpoint/PAUSED.json'))
    assert control['user_paused'] is False
    assert control['resume'] == reference(C / 'resume_r1513/authorization.json')
    assert continuation['pause_control'] == reference(C / 'checkpoint/PAUSED.json')
    assert continuation['hardware'] is False and continuation['lift_tested'] is False
    assert control.get('new_user_deadline') is None and control.get('timed_pause_request') is None
    # Root selects/applies the independent future source only after the current task closes.
    assert source_plan['closed_prior_task'] == dict(path=str(CLOSED_PRIOR), sha256=CLOSED_PRIOR_SHA)
    prior_task = read(source_plan['closed_prior_task'])
    assert prior_task['source_manifest'] == reference(BASE) and prior_task['cleanup_complete'] is True
    assert prior_task['simulation_phase_success'] is False and prior_task['all32_evidence_checks_passed'] is False
    replay = read(prep['retained_offline_replay'])
    assert replay['all_passed'] is True and replay['executed'] == 3
    assert read(replay['replay'])['candidate'] == reference(CANDIDATE)
    out = args.output
    assert out.is_absolute() and out.resolve() == out and out.parent == C and not out.exists()
    storage, binding = _storage(out, 'ssd')
    assert binding == continuation['storage_binding'] == expected_record['storage_binding']
    assert source_plan['offline_minimum_available_bytes'] == MIN_SSD_AVAILABLE_BYTES
    assert source_plan['offline_floor_bytes'] == OFFLINE_FLOOR_BYTES
    launch_available = shutil.disk_usage(C).free
    assert launch_available >= MIN_SSD_AVAILABLE_BYTES, 'offline83 admission requires at least6GiB'
    assert source_plan['full_task_authorized'] is False
    res = resources()
    assert set(range(4, 12)) <= set(res['affinity']) and res['cpu_quota_us'] == '-1'
    assert res['memory']['MemAvailable'] > 4 * 1024**3
    io = float(res['pressure']['io'].splitlines()[0].split('avg10=')[1].split()[0])
    workers = 4 if res['memory']['MemAvailable'] > 6 * 1024**3 and float(res['loadavg'].split()[0]) < 8 and io < 10 else 1
    out.mkdir()
    default = copy.deepcopy(current)
    default.pop('perception_candidate_record'); default.pop('arrival_input_capture_record')
    for ref in prep['prepared_sources']:
        default['canonical_source_sha256'][ref['path']] = ref['sha256']
    off = out / 'test_source_manifest.json'; write_new(off, default)
    jobs = inventory['jobs']; runner = D / 'run_one_file.py'
    assert sum(j['count'] for j in jobs) == 83
    expected_ids = [node for job in jobs for node in job['expected_ids']]
    assert len(expected_ids) == len(set(expected_ids)) == 83
    write_new(out / 'criteria.json', dict(schema=1, source_manifest=manifest_ref, source_plan=source_plan_ref,
        continuation=continuation_ref, preparation=reference(prep_path), jobs=jobs, exact_expected_case_ids=expected_ids,
        test_source_manifest=reference(off), resources=res, maximum_workers=workers, cpus=list(range(4, 12)),
        worker_policy='four independent files share selected eight-CPU budget; CPUs0..3 reserved; BLAS1; reduce under measured pressure',
        per_entry_timeout_sec=120., collect_before_execution=True, storage_binding=binding,
        launch_available_bytes=launch_available, offline_minimum_available_bytes=MIN_SSD_AVAILABLE_BYTES,
        offline_floor_bytes=OFFLINE_FLOOR_BYTES, space_limit_scope='offline83 only; not a full-task budget',
        observed_control=continuation['pause_control'], closed_prior_task=source_plan['closed_prior_task'],
        retained_offline_replay=prep['retained_offline_replay'], offline_replay_reexecuted=False,
        retained_node_pipe=prep['retained_node_pipe'], node_pipe_reexecuted=False,
        automatic_retry=False, physical_steps=0, hardware_connected=False))

    def imports(path, iso, job, execute):
        assert iso['passed'] is True and iso['returncode'] == 0
        assert iso['source_manifest_sha256'] == reference(off)['sha256']
        cmd = read(reference(path / 'command.json'))
        assert cmd['cpus'] == list(range(4, 12))
        assert all(cmd[k] is False for k in ('hardware_access', 'production_writable', 'network_permitted'))
        audits = sorted(path.glob('imports.*.json')); found = {}
        assert audits and len(audits) == iso['imported_source_audits']
        for p in audits:
            audit = read(reference(p)); assert audit['complete'] is True and not audit['violations']
            for item in audit['sources']:
                assert item['category'] in ('project', 'runner_bootstrap'), 'undeclared executable fixture'
                assert item['sha256'] == item['expected_sha256'] == reference(item['path'])['sha256']
                if item['category'] == 'project':
                    assert default['canonical_source_sha256'][item['path']] == item['sha256']
                found[item['path']] = item['sha256']
        assert found.get(str(runner)) == reference(runner)['sha256']
        assert found.get(job['test_file']) == reference(job['test_file'])['sha256']
        if execute:
            assert found.get(str(TARGET)) == reference(CANDIDATE)['sha256']
        return dict(audits=[reference(p) for p in audits], actual_observer=reference(TARGET) if str(TARGET) in found else None)

    def phase(job, execute):
        path = out / (('run_' if execute else 'collect_') + job['name'])
        argv = [str(runner), '--job', job['name']] + ([] if execute else ['--collect-only'])
        row = dict(name=job['name'], expected_count=job['count'], collected=0, executed=0,
            failures=0, errors=0, skipped=0, passed=False, exact_collected_test_coverage=False)
        try:
            assert read(continuation['pause_control'])['user_paused'] is False
            storage.validate(out, expected=binding)
            assert shutil.disk_usage(C).free >= MIN_SSD_AVAILABLE_BYTES, 'offline83 phase admission below6GiB'
            iso = run_isolated(path, off, argv, cpus=list(range(4, 12)), timeout_sec=120.)
            row['isolation'] = reference(path / 'isolation_result.json')
            inv = read(reference(path / 'test_inventory.json'))
            row['inventory'] = reference(path / 'test_inventory.json')
            row['collected'] = len(inv['collected_case_ids'])
            if execute:
                tree = ET.parse(path / 'junit.xml'); cases = list(tree.iter('testcase'))
                ids = [x.get('classname', '') + '::' + x.get('name', '') for x in cases]
                row.update(junit=reference(path / 'junit.xml'), actual_junit_ids=ids, executed=len(cases),
                    failures=len(list(tree.iter('failure'))), errors=len(list(tree.iter('error'))),
                    skipped=len(list(tree.iter('skipped'))))
                assert len(ids) == len(set(ids)) == job['count']
                assert sorted(ids) == sorted(inv['expected_junit_ids'])
                assert all(row[k] == 0 for k in ('failures', 'errors', 'skipped'))
            assert iso['passed'] and inv['exitstatus'] == 0 and inv['collected_case_ids'] == job['expected_ids']
            row['actual_imports'] = imports(path, iso, job, execute)
            row.update(passed=True, exact_collected_test_coverage=True)
        except BaseException as exc:
            row['error'] = dict(type=type(exc).__name__, message=str(exc))
            row['unavailable_case_counts_are_not_complete'] = True
        return row

    started = time.monotonic()
    result = dict(schema=1, all_passed=False, collected=0, executed=0, source_manifest=manifest_ref,
        criteria=reference(out / 'criteria.json'), automatic_retry=False, physical_steps=0, hardware_connected=False,
        collection=[], execution=[], old_missing_records_recovered=False, full_task_accepted=False)
    try:
        with ThreadPoolExecutor(max_workers=workers) as pool:
            result['collection'] = list(pool.map(lambda job: phase(job, False), jobs))
        result['collected'] = sum(r['collected'] for r in result['collection'])
        assert all(r['passed'] for r in result['collection']), 'collection/import proof failed; no tests launched'
        with ThreadPoolExecutor(max_workers=workers) as pool:
            result['execution'] = list(pool.map(lambda job: phase(job, True), jobs))
        result['executed'] = sum(r['executed'] for r in result['execution'])
        for key in ('failures', 'errors', 'skipped'):
            result[key] = sum(r[key] for r in result['execution'])
        result['exact_collected_test_coverage'] = all(r['exact_collected_test_coverage'] for r in result['execution'])
        result['all_passed'] = (result['collected'] == result['executed'] == 83
            and all(r['passed'] for r in result['execution']) and result['exact_collected_test_coverage'])
    except BaseException as exc:
        result['host_error'] = dict(type=type(exc).__name__, message=str(exc))
    result['wall_sec'] = time.monotonic() - started
    result['all_sources_unchanged'] = all(reference(p)['sha256'] == h for p, h in default['canonical_source_sha256'].items())
    result['available_bytes_after_checks'] = shutil.disk_usage(C).free
    result['offline_floor_observed_at_end'] = result['available_bytes_after_checks'] >= OFFLINE_FLOOR_BYTES
    result['all_passed'] = result['all_passed'] and result['all_sources_unchanged'] and result['offline_floor_observed_at_end']
    write_new(out / 'results.json', result); storage.validate(out, expected=binding)
    print(json.dumps({k: result.get(k) for k in ('all_passed', 'collected', 'executed', 'wall_sec', 'host_error')}))
    return 0 if result['all_passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
