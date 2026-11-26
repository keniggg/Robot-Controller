"""One forensic exact historical search and stop, paired to sealed R1636."""
import argparse
import copy
import json
from pathlib import Path
import shutil
import sys

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = W/'.runtime/simulation_resume_r1017'
D = Path(__file__).resolve().parent
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
O = C/'observation_shutdown_search_pair_r1645'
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
prep_ref = reference(D/'SEARCH_PAIR_PREPARATION.json')
assert prep_ref['sha256'] == args.expected_preparation_sha256
prep = read(prep_ref)
assert reference(__file__) == prep['host_runner']
assert reference(B/'run_support_component_r1588.py')['sha256'] == '20bbbecaefab10188c5420cff8087b03a8ea65783dcfc36129598e0741a9e9fc'
assert read(reference(C/'checkpoint/PAUSED.json'))['user_paused'] is False
control = read(reference(C/'checkpoint/PAUSED.json'))
assert control['active_resume_authorization'] == prep['resume']
assert read(prep['resume'])['explicit_resume'] is True
assert read(prep['closed_task_review'])['cleanup_complete'] is True
idle = read(prep['idle_control_result'])
assert idle['measurement_complete'] is True and idle['all_children_clean'] is True
assert idle['source_manifest'] == prep['source_manifest'] and idle['physical_steps'] == 0
idle_m = read(idle['measurement'])
assert idle_m['startup_and_stop_only'] is True and idle_m['searches_submitted'] == 0
assert idle_m['original_child_wait_sec'] == 6. and idle_m['pool_close_wall_ns'] == 756256049
idle_prep = read(prep['idle_preparation'])
assert prep['source_refs'] == idle_prep['source_refs']
assert prep['required_import_refs'] == idle_prep['required_import_refs']
assert prep['historical_graph_configuration'] == idle_prep['historical_graph_configuration']
assert prep['parameters'] == idle_prep['parameters']
captured = read(prep['capture'])
assert captured['source_manifest'] == prep['source_manifest']
historical_receipt = read(prep['capture_receipt'])
assert historical_receipt['input'] == prep['capture']
assert historical_receipt['direction_ranks'] == list(range(6))
assert historical_receipt['original_total_budget_sec'] == 5.
assert historical_receipt['source_stamps_modified'] is False
assert historical_receipt['execution_authority'] is False
source = read(prep['source_manifest'])
for p, h in source['canonical_source_sha256'].items():
    assert reference(p)['sha256'] == h
for r in prep['source_refs'] + prep['historical_refs'] + prep['capture_input_files']:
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
assert binding == read(prep['resume'])['storage_binding']
argv = [str(checked_path(prep['runner']))]
if args.operation == 'plan':
    print(json.dumps(dict(preparation=prep_ref, output=str(O), source_manifest=prep['source_manifest'],
        argv=argv, cpus=cpus, outer_wall_sec=60, pool_trials=1, directions=6,
        searches=1, historical_capture=prep['capture'], original_search_sec=5., physical_steps=0,
        paired_idle_control=prep['idle_control_result'], storage_binding=binding, resources=res), ensure_ascii=False))
    raise SystemExit(0)

O.mkdir()
write_new(O/'test_source_manifest.json', manifest)
test_ref = reference(O/'test_source_manifest.json')
write_new(O/'criteria.json', dict(schema=1, preparation=prep_ref, source_manifest=prep['source_manifest'],
    test_manifest=test_ref, helper=reference(__file__), argv=argv, cpus=cpus,
    outer_wall_sec=60, original_per_direction_ready_sec=15., original_per_direction_exit_sec=6.,
    original_graph_close_limit_sec=15., graph_close_executed=False,
    pool_trials=1, directions=6, search_requests=1, physical_steps=0, original_search_sec=5.,
    paired_idle_control=prep['idle_control_result'], original_search_capture=prep['capture'],
    factor='same pool executes one recorded search before immediate close', hardware_scene_changed=False,
    historical_cases=prep['historical_cases'], resources=res, storage_binding=binding,
    max_output_bytes=64*1024**2, output_limit_is_posthoc=True, automatic_retry=False,
    production_writable=False, network_permitted=False, hardware_connected=False))
result = dict(schema=1, measurement_complete=False, criteria=reference(O/'criteria.json'),
    source_manifest=prep['source_manifest'], physical_steps=0, full_task_acceptance=False,
    forensic_pair_only=True, automatic_retry=False)
try:
    control = read(reference(C/'checkpoint/PAUSED.json'))
    assert control['user_paused'] is False and control['active_resume_authorization'] == prep['resume']
    isolated = run_isolated(O/'run', O/'test_source_manifest.json', argv, cpus=cpus, timeout_sec=60)
    result['isolation_result'] = reference(O/'run/isolation_result.json')
    result['execution'] = audit(O/'run', isolated, test_ref, prep['additional_sources']+prep['required_import_refs'])
    measurement = read(reference(O/'run/measurement.json'))
    assert measurement['case_id'] == 'original_six_directions_search_then_stop'
    assert measurement['measurement_complete'] and measurement['searches_submitted'] == 1
    assert measurement['recaptured_arguments_exact'] and measurement['physical_steps'] == 0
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
        paired_idle_control=prep['idle_control_result'], idle_control_close_wall_ns=idle_m['pool_close_wall_ns'],
        pool_close_delta_wall_ns=measurement['pool_close_wall_ns']-idle_m['pool_close_wall_ns'],
        single_search_wall_ns=measurement['search_wall_ns'], search_error=measurement['search_error'],
        all_six_searches_observed=measurement['all_six_searches_observed'],
        exact_input_successfully_searched=measurement['search_success'] and measurement['all_six_searches_observed'],
        historical_cases=prep['historical_cases'], full_task_runtime_recaptured=False,
        search_alone_attribution_limited_to_component=True)
except BaseException as exc:
    result['failure'] = dict(type=type(exc).__name__, message=str(exc))
    raise
finally:
    result['source_changed'] = [p for p,h in source['canonical_source_sha256'].items() if reference(p)['sha256'] != h]
    result['historical_inputs_unchanged'] = all(reference(r['path']) == r for r in prep['historical_refs'] + prep['capture_input_files'])
    result['output_bytes'] = sum(p.stat().st_size for p in O.rglob('*') if p.is_file())
    result['output_within_posthoc_bound'] = result['output_bytes'] <= 64*1024**2
    if result['source_changed'] or not result['historical_inputs_unchanged'] or not result['output_within_posthoc_bound']:
        result['measurement_complete'] = False
    storage.validate(O, expected=binding)
    write_new(O/'results.json', result)
print(json.dumps(dict(results=reference(O/'results.json'), measurement_complete=result['measurement_complete'],
    all_children_clean=result.get('all_children_clean'), exact_input_successfully_searched=result.get('exact_input_successfully_searched'),
    reproduced_all_six_exit_timeouts=result.get('reproduced_all_six_exit_timeouts'))))
