"""Plan by default; run one finite isolated, reconstructed transport microbenchmark.

This host shell does not import the benchmark, graph algorithms or candidate
reader. Collection and measured execution use separate new isolated children.
"""
import argparse
import copy
import json
import math
from pathlib import Path
import re
import shutil
import statistics
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = W / '.runtime/simulation_resume_r1017'
STAGE = B / 'staging_resume_r1539'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
SOURCE = C / 'source_manifest_r1521.json'
SOURCE_SHA = 'cbe6e048db8ddf56cdc96dd16dc8d524eba4878e81d071aeae9fb7cd49f55348'
RESUME = C / 'resume_r1513/authorization.json'
RESUME_SHA = '52e84ea1676a0cbe5f35401ec3c173aa8e84ef9695f82ff8ad192edad4f53728'
CONTINUE = C / 'continue_r1539/authorization.json'
CONTINUE_SHA = '5fb79ff6d198df55af801b830856681153bc84be340be0e158696c412ac64b73'
CPUS = [6, 7]
BOUNDS = dict(benchmark_workers=1, collection_wall_sec=20.0,
    execution_wall_sec=90.0, payload_wall_sec=60.0,
    maximum_declared_sources=8, maximum_declared_fixtures=8,
    maximum_source_bytes=4 * 1024**2, maximum_fixture_bytes=4 * 1024**2,
    maximum_result_bytes=8 * 1024**2, maximum_output_bytes=64 * 1024**2,
    minimum_available_bytes=20 * 1024**3, minimum_memory_bytes=4 * 1024**3,
    maximum_case_count=64, maximum_iterations_per_block=2048,
    maximum_blocks=8, maximum_requests_per_iteration=3,
    maximum_wire_bytes_per_request=1024**2)
PERFORMANCE_DECISION = dict(minimum_contended_median_wall_improvement=0.10,
    maximum_uncontended_median_wall_regression=0.05,
    controls_must_pass=True, criterion_is_not_real_time_or_full_task_acceptance=True)

sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json_ref(ref, limit=8 * 1024**2):
    path = checked_path(ref)
    require(path.stat().st_size <= limit, 'bounded JSON exceeded: ' + str(path))
    return json.loads(path.read_bytes())


def control():
    require(reference(SOURCE)['sha256'] == SOURCE_SHA, 'active source manifest changed')
    require(reference(RESUME)['sha256'] == RESUME_SHA, 'resume authorization changed')
    require(reference(CONTINUE)['sha256'] == CONTINUE_SHA, 'continuation authorization changed')
    current = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
    require(current.get('user_paused') is False and current.get('resume') == reference(RESUME)
        and current.get('new_user_deadline') is None and current.get('timed_pause_request') is None,
        'pause, continuation identity or deadline changed')
    continued = json.loads(CONTINUE.read_bytes())
    require(continued['source_manifest'] == reference(SOURCE)
        and continued['existing_resume'] == reference(RESUME), 'continuation source/resume differs')
    return continued


def validate_preparation(path, expected_sha):
    ref = reference(path)
    require(ref['sha256'] == expected_sha, 'preparation SHA differs')
    prep = read_json_ref(ref)
    require(prep['source_manifest'] == reference(SOURCE), 'payload preparation source differs')
    sources = prep['sources']; fixtures = prep['fixtures']; spec = prep['specification']
    require(0 < len(sources) <= BOUNDS['maximum_declared_sources'], 'source count bound')
    require(0 < len(fixtures) <= BOUNDS['maximum_declared_fixtures'], 'fixture count bound')
    require(len({r['path'] for r in sources}) == len(sources), 'duplicate source declaration')
    require(len({r['path'] for r in fixtures}) == len(fixtures), 'duplicate fixture declaration')
    require(prep['payload'] in sources, 'payload not in declared executable sources')
    for r in sources:
        p = checked_path(r)
        require(STAGE in p.parents and p.resolve() == p and p.suffix == '.py',
            'new benchmark code escapes the reviewed staging tree')
    for r in fixtures:
        p = checked_path(r)
        require(p.resolve() == p and (STAGE in p.parents or C in p.parents),
            'fixed input escapes reviewed data roots')
    require(sum(checked_path(r).stat().st_size for r in sources) <= BOUNDS['maximum_source_bytes'],
        'source byte bound')
    require(sum(checked_path(r).stat().st_size for r in fixtures) <= BOUNDS['maximum_fixture_bytes'],
        'fixed-input byte bound')
    ids = spec['case_ids']; negatives = spec['negative_case_ids']; measurements = spec['measurement_case_ids']
    require(0 < len(ids) <= BOUNDS['maximum_case_count'] and len(ids) == len(set(ids))
        and all(isinstance(x, str) and x for x in ids), 'finite exact case inventory required')
    require(set(ids) == set(negatives) | set(measurements) and not set(negatives) & set(measurements)
        and len(negatives) == len(set(negatives)) and len(measurements) == len(set(measurements)),
        'negative and measurement inventory differs')
    require(spec['input_kind'] == 'reconstructed_transport_fixture'
        and spec['original_wire_capture'] is False and spec['algorithm_replayed'] is False,
        'fixture must not claim original wire capture or algorithm replay')
    order = spec['measurement_order']
    require(order == ['current', 'buffered', 'buffered', 'current'] * 2,
        'two fixed ABBA strata required')
    require(type(spec['iterations_per_block']) is int
        and 1 <= spec['iterations_per_block'] <= BOUNDS['maximum_iterations_per_block']
        and len(order) <= BOUNDS['maximum_blocks']
        and spec['requests_per_iteration'] == 3
        and type(spec['payload_wall_sec']) in (int, float)
        and 0 < spec['payload_wall_sec'] <= BOUNDS['payload_wall_sec'], 'finite clock/iteration bounds differ')
    required_negatives = {'truncated', 'oversize', 'bad_json', 'timeout', 'eof', 'glued_frames'}
    require(required_negatives <= set(spec['negative_kinds']), 'required negative/control families missing')
    return ref, prep


def audit_child(root, isolation, test_ref, required_sources):
    require(isolation['passed'] is True and isolation['returncode'] == 0
        and isolation['source_manifest_sha256'] == test_ref['sha256']
        and not isolation['source_changed'] and not isolation['import_violations']
        and not isolation['boundary_attempts'], 'isolated phase failed')
    command = json.loads((root / 'command.json').read_bytes())
    require(command['manifest'] == test_ref['path'] and command['manifest_sha256'] == test_ref['sha256']
        and command['cpus'] == CPUS and command['network_permitted'] is False
        and command['hardware_access'] is False and command['production_writable'] is False,
        'actual isolation command boundary differs')
    files = sorted(root.glob('imports.*.json'))
    require(files and len(files) == isolation['imported_source_audits'], 'actual import audit missing')
    canonical = read_json_ref(test_ref)['canonical_source_sha256']; imported = {}
    for p in files:
        audit = json.loads(p.read_bytes())
        require(audit['complete'] is True and not audit['violations'], 'actual import audit incomplete')
        for item in audit['sources']:
            require(item['sha256'] == item['expected_sha256'] == reference(item['path'])['sha256'],
                'actual imported source changed')
            if item['category'] == 'project':
                require(canonical.get(item['path']) == item['sha256'], 'actual project import not frozen')
            imported[item['path']] = item['sha256']
    require(all(imported.get(r['path']) == r['sha256'] for r in required_sources),
        'payload/candidate not actually imported')
    return dict(command=reference(root / 'command.json'), isolation=reference(root / 'isolation_result.json'),
        import_audits=[reference(p) for p in files])


def bounded_output(root):
    files = [p for p in root.rglob('*') if p.is_file()]
    require(not any(p.is_symlink() for p in files), 'output contains a symlink')
    size = sum(p.stat().st_size for p in files)
    require(size <= BOUNDS['maximum_output_bytes'], 'benchmark output byte bound exceeded')
    return size


def performance_comparison(measurements):
    """A predeclared next-step screen, separate from protocol coverage."""
    groups = {}
    for condition in ('uncontended', 'fixed_contention'):
        rows = [r for r in measurements if r['condition'] == condition]
        require([r['method'] for r in rows] == ['current', 'buffered', 'buffered', 'current'],
            'condition-specific ABBA schedule differs')
        medians = {method: statistics.median(r['wall_sec'] for r in rows if r['method'] == method)
            for method in ('current', 'buffered')}
        require(medians['current'] > 0, 'zero baseline wall time cannot define improvement')
        groups[condition] = dict(median_wall_sec=medians,
            median_wall_improvement_fraction=1.0 - medians['buffered'] / medians['current'])
    useful = (groups['fixed_contention']['median_wall_improvement_fraction'] >=
        PERFORMANCE_DECISION['minimum_contended_median_wall_improvement']
        and groups['uncontended']['median_wall_improvement_fraction'] >=
        -PERFORMANCE_DECISION['maximum_uncontended_median_wall_regression'])
    return dict(criteria=PERFORMANCE_DECISION, conditions=groups,
        meets_predeclared_microbenchmark_screen=useful, automatically_adopted=False,
        full_task_speedup_claimed=False, real_time_performance_accepted=False,
        confidence_interval_or_general_speedup_claimed=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('plan', 'run'), nargs='?', default='plan')
    parser.add_argument('--preparation', type=Path, required=True)
    parser.add_argument('--expected-preparation-sha256', required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    continued = control()
    output = args.output.absolute()
    require(output.parent == C and output.resolve() == output
        and re.fullmatch(r'handoff_microbenchmark_r[0-9]+', output.name), 'new direct benchmark output required')
    prep_ref, prep = validate_preparation(args.preparation, args.expected_preparation_sha256)
    storage, binding = _storage(output, 'ssd')
    require(binding == continued['storage_binding'], 'SSD identity differs from current continuation')
    current_resources = resources()
    require(set(CPUS) <= set(current_resources['affinity'])
        and current_resources['memory']['MemAvailable'] >= BOUNDS['minimum_memory_bytes']
        and current_resources['cpu_quota_us'] in (None, '-1'), 'finite benchmark CPU/memory budget unavailable')
    require(shutil.disk_usage(C).free >= BOUNDS['minimum_available_bytes'] + BOUNDS['maximum_output_bytes'],
        'SSD free-space reserve unavailable')
    source = json.loads(SOURCE.read_bytes())
    for p, digest in source['canonical_source_sha256'].items():
        require(reference(p)['sha256'] == digest, 'frozen source changed: ' + p)
    manifest = copy.deepcopy(source)
    for r in prep['sources']:
        require(r['path'] not in manifest['canonical_source_sha256'], 'benchmark source must be new')
        manifest['canonical_source_sha256'][r['path']] = r['sha256']
    plan = dict(schema=1, kind='finite_reconstructed_transport_microbenchmark',
        source_manifest=reference(SOURCE), continuation=reference(CONTINUE), user_resume=reference(RESUME),
        preparation=prep_ref, payload=prep['payload'], fixtures=prep['fixtures'],
        specification=prep['specification'], bounds=BOUNDS, cpus=CPUS,
        performance_decision=PERFORMANCE_DECISION,
        benchmark_workers=1, worker_reason='one measured child, sequential ABBA; no competing benchmark workers',
        resources=current_resources, storage_binding=binding, helper=reference(__file__),
        collection_is_not_execution=True, full_task_started=False, hardware_connected=False,
        physical_steps=0, lift_tested=False, real_time_performance_accepted=False,
        transport_fixture_is_not_original_wire=True, algorithm_replayed=False, automatic_retry=False,
        performance_result_is_not_end_to_end_speedup=True)
    if args.operation == 'plan':
        print(json.dumps(plan, ensure_ascii=False, indent=2)); return 0
    output.mkdir()
    write_new(output / 'test_source_manifest.json', manifest)
    plan['test_manifest'] = reference(output / 'test_source_manifest.json')
    write_new(output / 'criteria.json', plan)
    plan_ref = reference(output / 'criteria.json')
    result = dict(schema=1, criteria=plan_ref, source_manifest=reference(SOURCE),
        all_passed=False, phase='before_collection', measurements_executed=False,
        physical_steps=0, hardware_connected=False, full_task_started=False,
        real_time_performance_accepted=False, algorithm_replayed=False, automatic_retry=False)
    started = time.monotonic()
    try:
        child = [prep['payload']['path'], '--plan', plan_ref['path']]
        control(); storage.validate(output, expected=binding)
        collect = run_isolated(output / 'collect', output / 'test_source_manifest.json',
            child + ['--phase', 'collect'], cpus=CPUS, timeout_sec=BOUNDS['collection_wall_sec'])
        result['collection'] = audit_child(output / 'collect', collect, plan['test_manifest'], [prep['payload']])
        inventory = read_json_ref(reference(output / 'collect/inventory.json'), BOUNDS['maximum_result_bytes'])
        require(inventory['phase'] == 'collect' and inventory['case_ids'] == prep['specification']['case_ids']
            and inventory['timings_executed'] is False and inventory['physical_steps'] == 0,
            'actual collected inventory differs or collection ran timings')
        result.update(phase='collected', inventory=reference(output / 'collect/inventory.json'))
        control(); storage.validate(output, expected=binding); bounded_output(output)
        checked_path(prep_ref)
        for r in prep['sources'] + prep['fixtures']:
            checked_path(r)
        require(shutil.disk_usage(C).free >= BOUNDS['minimum_available_bytes'], 'SSD reserve crossed before measurement')
        result.update(execution_started=True, measurements_executed=None)
        executed = run_isolated(output / 'execute', output / 'test_source_manifest.json',
            child + ['--phase', 'execute'], cpus=CPUS, timeout_sec=BOUNDS['execution_wall_sec'])
        result['execution'] = audit_child(output / 'execute', executed, plan['test_manifest'], prep['sources'])
        actual_ref = reference(output / 'execute/results.json')
        actual = read_json_ref(actual_ref, BOUNDS['maximum_result_bytes'])
        require(actual['phase'] == 'execute' and actual['all_passed'] is True
            and actual['case_ids'] == prep['specification']['case_ids']
            and actual['physical_steps'] == 0 and actual['hardware_connected'] is False,
            'executed benchmark semantic/boundary checks failed')
        negatives = actual['negative_controls']; measurements = actual['measurements']
        require([x['id'] for x in negatives] == prep['specification']['negative_case_ids']
            and all(x['passed'] is True for x in negatives), 'required finite negative controls incomplete')
        require([x['id'] for x in measurements] == prep['specification']['measurement_case_ids']
            and [x['method'] for x in measurements] == prep['specification']['measurement_order']
            and all(x['passed'] is True for x in measurements), 'measurement coverage/order or equivalence failed')
        require(all(type(x['wall_sec']) in (int, float) and math.isfinite(x['wall_sec'])
            and 0 <= x['wall_sec'] <= BOUNDS['payload_wall_sec'] for x in measurements),
            'measurement wall durations invalid')
        result['performance_comparison'] = performance_comparison(measurements)
        result['all_passed_scope'] = 'protocol conformance and exact case coverage only; not performance'
        result.update(all_passed=True, phase='completed', benchmark_result=actual_ref, measurements_executed=True)
    except BaseException as exc:
        result.update(error=type(exc).__name__ + ': ' + str(exc), phase='stopped')
        raise
    finally:
        result['wall_sec'] = time.monotonic() - started
        result['resources_after'] = resources()
        result['observed_output_bytes'] = sum(p.stat().st_size for p in output.rglob('*') if p.is_file())
        if result['observed_output_bytes'] > BOUNDS['maximum_output_bytes']:
            result.update(all_passed=False, output_bound_exceeded=True)
        result['available_bytes_after'] = shutil.disk_usage(C).free
        if result['available_bytes_after'] < BOUNDS['minimum_available_bytes']:
            result.update(all_passed=False, storage_reserve_crossed=True)
        result['changed_inputs_or_helpers'] = []
        for r in prep['sources'] + prep['fixtures']:
            try:
                checked_path(r)
            except (OSError, ValueError) as exc:
                result['changed_inputs_or_helpers'].append(dict(reference=r, error=str(exc)))
        if result['changed_inputs_or_helpers']:
            result['all_passed'] = False
        storage.validate(output, expected=binding)
        write_new(output / 'results.json', result)
    print(json.dumps(dict(all_passed=result['all_passed'], results=reference(output / 'results.json'))))
    return 0 if result['all_passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
