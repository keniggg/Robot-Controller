"""One isolated forensic ready/stop baseline; default is read-only plan."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = W/'.runtime/simulation_resume_r1017'
D = Path(__file__).parent
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C/'observation_shutdown_component_r1636'
sys.path[:0] = [str(W), str(B)]
from simulation_validation.evidence import checked_path, reference, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources
from run_support_component_r1588 import audit


def read(ref):
    return json.loads(checked_path(ref).read_bytes())


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('operation', choices=['plan', 'run'], nargs='?', default='plan')
parser.add_argument('--expected-preparation-sha256', required=True)
args = parser.parse_args()
prep_ref = reference(D/'READY_STOP_PREPARATION.json')
assert prep_ref['sha256'] == args.expected_preparation_sha256
prep = read(prep_ref)
assert reference(__file__) == prep['host_runner']
assert reference(B/'run_support_component_r1588.py')['sha256'] == '20bbbecaefab10188c5420cff8087b03a8ea65783dcfc36129598e0741a9e9fc'
assert read(reference(C/'checkpoint/PAUSED.json'))['user_paused'] is False
assert read(prep['closed_task_review'])['cleanup_complete'] is True
source = read(prep['source_manifest'])
for p, h in source['canonical_source_sha256'].items():
    assert reference(p)['sha256'] == h
for r in prep['source_refs'] + prep['historical_refs']:
    checked_path(r)
manifest = copy.deepcopy(source)
assert len(prep['additional_sources']) == 1
for ref in prep['additional_sources']:
    path = checked_path(ref)
    assert path.parent == D and ref['path'] not in manifest['canonical_source_sha256']
    manifest['canonical_source_sha256'][ref['path']] = ref['sha256']
res = resources()
cpus = list(range(4, 12))
assert set(cpus) <= set(res['affinity']) and res['cpu_quota_us'] == '-1'
assert res['memory']['MemAvailable'] >= 4*1024**3
assert shutil.disk_usage(C).free >= 1024**3
storage, binding = _storage(O, 'ssd')
assert binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
argv = [str(checked_path(prep['runner']))]
if args.operation == 'plan':
    print(json.dumps(dict(preparation=prep_ref, output=str(O), source_manifest=prep['source_manifest'],
        argv=argv, cpus=cpus, outer_wall_sec=60, pool_trials=1, directions=6,
        searches=0, physical_steps=0, storage_binding=binding, resources=res), ensure_ascii=False))
    raise SystemExit(0)

O.mkdir()
write_new(O/'test_source_manifest.json', manifest)
test_ref = reference(O/'test_source_manifest.json')
write_new(O/'criteria.json', dict(schema=1, preparation=prep_ref, source_manifest=prep['source_manifest'],
    test_manifest=test_ref, helper=reference(__file__), argv=argv, cpus=cpus,
    outer_wall_sec=60, original_per_direction_ready_sec=15., original_per_direction_exit_sec=6.,
    original_graph_close_limit_sec=15., graph_close_executed=False,
    pool_trials=1, directions=6, search_requests=0, physical_steps=0,
    historical_cases=prep['historical_cases'], resources=res, storage_binding=binding,
    max_output_bytes=64*1024**2, output_limit_is_posthoc=True, automatic_retry=False,
    production_writable=False, network_permitted=False, hardware_connected=False))
result = dict(schema=1, measurement_complete=False, criteria=reference(O/'criteria.json'),
    source_manifest=prep['source_manifest'], physical_steps=0, full_task_acceptance=False,
    forensic_baseline_only=True, automatic_retry=False)
try:
    assert read(reference(C/'checkpoint/PAUSED.json'))['user_paused'] is False
    isolated = run_isolated(O/'run', O/'test_source_manifest.json', argv, cpus=cpus, timeout_sec=60)
    result['isolation_result'] = reference(O/'run/isolation_result.json')
    result['execution'] = audit(O/'run', isolated, test_ref, prep['additional_sources']+prep['required_import_refs'])
    measurement = read(reference(O/'run/measurement.json'))
    assert measurement['case_id'] == 'original_six_directions_ready_stop'
    assert measurement['measurement_complete'] and measurement['searches_submitted'] == 0
    assert len(measurement['children']) == 6
    child_sources = [r for r in prep['required_import_refs'] if r != prep['pool_source']]
    leaf_audits = []
    for child in measurement['children']:
        audit_ref = child['file_markers']['import_audit']['reference']
        actual = read(audit_ref)
        assert actual['pid'] == child['pid'] and actual['complete'] and not actual['violations']
        found = {r['path']:r['sha256'] for r in actual['sources']}
        assert all(found.get(r['path']) == r['sha256'] for r in child_sources)
        leaf_audits.append(audit_ref)
    result.update(measurement_complete=True, measurement=reference(O/'run/measurement.json'),
        child_import_audits=leaf_audits, all_children_clean=measurement['all_children_clean'],
        reproduced_all_six_exit_timeouts=measurement['reproduced_all_six_exit_timeouts'],
        startup_wall_ns=measurement['startup_wall_ns'], pool_close_wall_ns=measurement['pool_close_wall_ns'],
        historical_cases=prep['historical_cases'], historical_workload_differs=True)
except BaseException as exc:
    result['failure'] = dict(type=type(exc).__name__, message=str(exc))
    raise
finally:
    result['source_changed'] = [p for p,h in source['canonical_source_sha256'].items() if reference(p)['sha256'] != h]
    result['historical_inputs_unchanged'] = all(reference(r['path']) == r for r in prep['historical_refs'])
    result['output_bytes'] = sum(p.stat().st_size for p in O.rglob('*') if p.is_file())
    result['output_within_posthoc_bound'] = result['output_bytes'] <= 64*1024**2
    if result['source_changed'] or not result['historical_inputs_unchanged'] or not result['output_within_posthoc_bound']:
        result['measurement_complete'] = False
    storage.validate(O, expected=binding)
    write_new(O/'results.json', result)
print(json.dumps(dict(results=reference(O/'results.json'), measurement_complete=result['measurement_complete'],
    all_children_clean=result.get('all_children_clean'), reproduced_all_six_exit_timeouts=result.get('reproduced_all_six_exit_timeouts'))))
