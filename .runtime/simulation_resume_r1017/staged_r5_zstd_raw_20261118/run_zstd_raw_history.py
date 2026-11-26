"""Plan or launch one bounded isolated, historical R5 raw Zstd comparison."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import sys

D = Path(__file__).resolve().parent
W = D.parents[2]
sys.path.insert(0, str(W))
from simulation_validation.batch import resources
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
PREPARATION = D / 'PREPARATION.json'
O = C / 'offline_r5_zstd_raw_20261118'


def need(condition, message):
    if not condition:
        raise ValueError(message)


def read(ref):
    return json.loads(checked_path(ref).read_bytes())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', nargs='?', choices=('plan', 'run'), default='plan')
    parser.add_argument('--expected-preparation-sha256', required=True)
    parser.add_argument('--source-manifest', type=Path, required=True)
    parser.add_argument('--expected-source-manifest-sha256', required=True)
    parser.add_argument('--cpu', type=int, default=4)
    args = parser.parse_args()
    prepared = reference(PREPARATION)
    need(prepared['sha256'] == args.expected_preparation_sha256, 'prepared comparison differs')
    plan = read(prepared)
    need(plan['host'] == reference(__file__), 'prepared host launcher differs')
    for ref in (plan['input_manifest'], plan['compressor'], plan['benchmark']):
        checked_path(ref)
    inputs = read(plan['input_manifest'])
    need(inputs['native_library']==plan['native_library'], 'installed Zstd binding differs')
    checked_path(plan['native_library'])
    for historical in inputs['refs'].values():
        checked_path(historical)
    source = reference(args.source_manifest)
    need(source['sha256'] == args.expected_source_manifest_sha256, 'selected source manifest differs')
    manifest = read(source)
    canonical = manifest['canonical_source_sha256']
    for ref in (plan['compressor'], plan['benchmark'], plan['input_manifest'], plan['native_library']):
        need(ref['path'] not in canonical, 'new benchmark files must not replace canonical sources')
        canonical[ref['path']] = ref['sha256']
    control_path = C / 'checkpoint/PAUSED.json'
    control_ref = reference(control_path)
    control = read(control_ref)
    need(control.get('user_paused') is False, 'current experiment is paused')
    authorization = control['active_resume_authorization']
    read(authorization)
    observed = resources()
    need(args.cpu in observed['affinity'], 'allowed dedicated CPU required')
    need(observed['memory']['MemAvailable'] >= 4 * 1024**3, 'current memory reserve unavailable')
    need(shutil.disk_usage(C).free >= 6 * 1024**3, 'SSD reserve unavailable')
    storage, binding = _storage(O, 'ssd')
    need(binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3', 'verified SSD required')
    argv = [plan['benchmark']['path'], '--run', '--inputs', plan['input_manifest']['path']]
    report = dict(schema=1, preparation=prepared, source_manifest=source, caller_resume=authorization,
        pause_control=control_ref, cpus=[args.cpu], launch_resources=observed, argv=argv,
        history_frames=120, repetitions=3, timed_encodes=720, timed_decodes=720, threads=1, outer_wall_sec=180.,
        hardware_connected=False, network_used=False, physical_steps=0, automatic_retry=False,
        storage_binding=binding)
    if args.operation == 'plan':
        print(json.dumps(dict(report, execution_started=False), ensure_ascii=False, indent=2))
        return

    need(reference(control_path) == control_ref, 'launch control changed')
    O.mkdir()
    manifest_ref = write_new(O / 'test_source_manifest.json', manifest)
    criteria = write_new(O / 'launch_criteria.json', dict(report, execution_source_manifest=manifest_ref,
        started_utc=datetime.now(timezone.utc).isoformat()))
    output = O / 'component'
    iso = run_isolated(output, manifest_ref['path'], argv, cpus=[args.cpu], timeout_sec=180.)
    records = sorted(output.glob('imports.*.json'))
    required = {ref['path']: ref['sha256'] for ref in (plan['compressor'], plan['benchmark'])}
    actual = {}
    for path in records:
        evidence = read(reference(path))
        if not (evidence.get('complete') and not evidence.get('violations')):
            raise ValueError('import audit incomplete')
        for item in evidence['sources']:
            source_path = item['path']
            if source_path in required and item['sha256'] == item['expected_sha256'] == required[source_path]:
                actual[source_path] = item['sha256']
    result_path = output / 'results.json'
    result_ref = reference(result_path) if result_path.exists() else None
    result = read(result_ref) if result_ref else {}
    isolated = (iso['passed'] is True and iso['returncode'] == 0 and not iso['source_changed']
        and not iso['import_violations'] and not iso['boundary_attempts']
        and iso['source_manifest_sha256'] == manifest_ref['sha256']
        and len(records) == iso['imported_source_audits'] and actual == required)
    completed = bool(isolated and result.get('component_complete') is True
        and result.get('executed') == 720 and len(result.get('negative_controls', ())) == 15
        and all(row.get('rejected') is True for row in result['negative_controls'])
        and result.get('native_runtime_version')==plan['library_version'])
    outer = write_new(O / 'results.json', dict(schema=1, criteria=criteria,
        isolation=reference(output / 'isolation_result.json'), component=result_ref,
        executed_imports=[reference(path) for path in records], import_audit_passed=isolated,
        completed=completed, candidate_screen=result.get('offline_go_no_go'),
        hardware_connected=False, physical_steps=0, windows_tested=False, realtime_15hz_accepted=False))
    storage.validate(O, expected=binding)
    print(json.dumps(dict(results=outer, completed=completed,
        candidate_screen=result.get('offline_go_no_go')), ensure_ascii=False), flush=True)
    if not completed:
        raise RuntimeError('offline component did not complete; see original evidence')


if __name__ == '__main__':
    main()
