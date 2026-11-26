"""Execute only when called by the experiment owner: finite isolated recorder replay."""
import copy
import json
from pathlib import Path
import shutil
import sys
import time

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
D = Path(__file__).resolve().parent
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
M = C / 'source_manifest_r1521.json'
O = C / 'observer_replay_r1543'
PLAN = C / 'observer_plan_r1542.json'
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources


def main():
    control = json.loads((C / 'checkpoint/PAUSED.json').read_bytes())
    assert control['user_paused'] is False and control['new_user_deadline'] is None
    assert control['timed_pause_request'] is None
    assert control['resume'] == reference(C / 'resume_r1513/authorization.json')
    continued = json.loads((C / 'continue_r1539/authorization.json').read_bytes())
    assert continued['source_manifest'] == reference(M) and continued['existing_resume'] == control['resume']
    assert reference(M)['sha256'] == 'cbe6e048db8ddf56cdc96dd16dc8d524eba4878e81d071aeae9fb7cd49f55348'
    assert not O.exists() and not PLAN.exists()
    prep = json.loads((D / 'PREPARATION.json').read_bytes())
    for ref in prep['sources'] + [prep['fixture'], prep['patch']]:
        checked_path(ref)
    fixture = json.loads(checked_path(prep['fixture']).read_bytes())
    assert fixture['source_manifest'] == reference(M)
    for ref in fixture['records'] + fixture['arrays'] + [fixture['configuration'], fixture['historical_result'], fixture['observer_source']]:
        checked_path(ref)
    resource = resources()
    assert {6, 7} <= set(resource['affinity']) and resource['memory']['MemAvailable'] > 4 * 1024**3
    assert resource['cpu_quota_us'] == '-1'
    storage, binding = _storage(O, 'ssd')
    assert binding == continued['storage_binding']
    assert shutil.disk_usage(O.parent).free > 20 * 1024**3
    plan = dict(schema=1, source_manifest=reference(M), preparation=reference(D / 'PREPARATION.json'),
        continuation=reference(C / 'continue_r1539/authorization.json'), resume=control['resume'],
        fixture=prep['fixture'], helper=reference(__file__), sources=prep['sources'],
        case_ids=fixture['case_ids'], worker_count=1, cpus=[6, 7], timeout_sec=120.,
        resources=resource, storage_binding=binding,
        only_factor='queue slots 8 to 32; recorded configuration agrees',
        preserved_limits=dict(pending_bytes=64*1024**2, record_bytes=32*1024**2,
            durable_bytes=512*1024**2, records=2048, close_wait_sec=2.),
        comparison='same preserved 91 inputs; constructed gate; bursts 32/32/27; candidate byte-cap negative',
        expected_admitted=[24,91], expected_dropped=[67,0],
        original_missing_records=19, original_missing_records_recoverable=False,
        original_algorithm_replayed=False, original_schedule_replayed=False,
        physical_steps=0, hardware_connected=False, full_task_acceptance=False,
        current_source_will_remain=reference(M))
    write_new(PLAN, plan)
    O.mkdir()
    source = json.loads(M.read_bytes())
    manifest = copy.deepcopy(source)
    for ref in prep['sources']:
        manifest['canonical_source_sha256'][ref['path']] = ref['sha256']
    manifest_path = O / 'test_source_manifest.json'
    write_new(manifest_path, manifest)
    write_new(O / 'criteria.json', dict(plan=reference(PLAN), test_manifest=reference(manifest_path)))
    began = time.monotonic()
    result = run_isolated(O / 'run', manifest_path, [str(D / 'replay_observer.py')], cpus=[6, 7], timeout_sec=120.)
    payload_path = O / 'run/replay_results.json'
    payload = json.loads(payload_path.read_bytes()) if payload_path.exists() else {}
    imports = [json.loads(f.read_bytes()) for f in (O / 'run').glob('imports.*.json')]
    imported = {(v['path'], v['sha256']) for audit in imports for v in audit['sources']}
    required_imports = [fixture['observer_source']] + [r for r in prep['sources']
        if Path(r['path']).name in ('replay_observer.py', 'arrival_input_capture_slots32.py')]
    imported_as_bound = all((r['path'], r['sha256']) in imported for r in required_imports)
    passed = bool(result['passed'] and payload.get('all_passed')
        and imported_as_bound and [v['case_id'] for v in payload.get('cases', [])] == fixture['case_ids'])
    write_new(O / 'results.json', dict(all_passed=passed, executed=len(payload.get('cases', [])),
        source_manifest=reference(M), test_manifest=reference(manifest_path), plan=reference(PLAN),
        isolation=reference(O / 'run/isolation_result.json'), import_audit_count=len(imports),
        required_imports=required_imports, required_imports_observed=imported_as_bound,
        replay=reference(payload_path) if payload_path.exists() else None,
        wall_sec=time.monotonic()-began, physical_steps=0, hardware_connected=False,
        full_task_acceptance=False, original_19_missing_recovered=False))
    storage.validate(O, expected=binding)
    print(json.dumps(dict(all_passed=passed, executed=len(payload.get('cases', [])))))
    if not passed:
        raise SystemExit(2)


if __name__ == '__main__':
    main()
