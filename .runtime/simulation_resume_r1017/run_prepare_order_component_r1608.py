"""One isolated native PREPARE delivery-order component; no physics or repair."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import re
import shlex
import shutil
import sys
import time
import xml.etree.ElementTree as ET

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = W / '.runtime/simulation_resume_r1017'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
D = B / 'staging_resume_r1578/prepare_stationary_component'
M = C / 'source_manifest_r1592.json'
O = C / 'prepare_order_component_r1608'
CPUS = list(range(4, 12))
sys.path[:0] = [str(W), str(B)]
from simulation_validation.evidence import reference, checked_path, write_new
from simulation_validation.isolation import _storage, run_isolated
from simulation_validation.batch import resources
from run_support_component_r1588 import audit


def need(value, message):
    if not value:
        raise ValueError(message)


def read(ref):
    path = checked_path(ref)
    need(path.stat().st_size <= 8 * 1024**2, 'bounded JSON exceeded: ' + str(path))
    return json.loads(path.read_bytes())


def verify_native_and_cases(root, prep, source, ids):
    native_ref = reference(root / 'native_build.json')
    build = read(native_ref)
    refs = prep['native_sources'] + prep['generated_header_refs']
    need(build['returncode'] == 0 and build['source_refs'] == prep['native_sources']
         and build['generated_header_refs'] == prep['generated_header_refs']
         and build['clock_derivative'] is False and build['physical_steps'] == 0
         and build['hardware_connected'] is False and build['source_bytes_unchanged'] is True
         and build['generated_headers_are_separately_bound'] is True, 'native provenance differs')
    binary = checked_path(build['binary'])
    depfile = checked_path(build['dependency_file'])
    dynamic = checked_path(build['dynamic_audit'])
    checked_path(build['build_log'])
    need(binary == root / 'reference_endpoints.so' and depfile == root / 'reference_endpoints.d'
         and dynamic == root / 'dynamic_link_audit.txt', 'native output escaped component root')
    expected_argv = ['/usr/bin/g++', '-std=c++14', '-O2', '-shared', '-fPIC',
        '-MMD', '-MF', str(depfile), '-I'+str(W/'src/real-arm/alicia_d_driver/include'),
        '-I'+str(W/'devel/include'), '-I/opt/ros/noetic/include',
        str(W/'simulation_validation/virtual_execution_reference.cpp'),
        '-L/opt/ros/noetic/lib', '-Wl,-rpath,/opt/ros/noetic/lib', '-Wl,-z,defs',
        '-Wl,-Bsymbolic', '-lroscpp_serialization', '-lrostime', '-lcpp_common',
        '-lcrypto', '-o', str(binary)]
    need(build['argv'] == expected_argv, 'native compiler/include/library command differs')
    need(depfile.stat().st_size <= 1024**2 and dynamic.stat().st_size <= 1024**2,
         'native audit byte bound exceeded')
    deps = shlex.split(depfile.read_text().replace('\\\n', ' ').split(':', 1)[1])
    project = sorted({str(Path(p).resolve()) for p in deps
                      if W == Path(p).resolve() or W in Path(p).resolve().parents})
    need(project == sorted(r['path'] for r in refs) == build['project_dependencies'],
         'actual native project dependencies differ from frozen refs')
    need(build['nonproject_dependencies'] == [p for p in deps if p not in project],
         'native nonproject dependency receipt differs')
    needed = re.findall(r'\(NEEDED\).*\[(.*?)\]', dynamic.read_text())
    need(needed and needed == build['needed_libs'] and not any(n.startswith(
        ('libroscpp.so', 'librosconsole', 'libxmlrpcpp', 'libros_transport')) for n in needed),
        'native linked an unauthorized ROS transport library')
    case_ref = reference(root / 'case_receipts.json')
    case = read(case_ref)
    need(case['source_manifest'] == reference(M) and case['replay_of_1599'] is False
         and case['fixture_kind'] == 'constructed_fixed_component_input'
         and case['physical_steps'] == 0 and case['hardware_connected'] is False,
         'component input attribution differs')
    rows, case_refs = case['cases'], case['case_refs']
    need(len(rows) == len(case_refs) == len(ids)
         and len({r['path'] for r in case_refs}) == len(ids)
         and sorted(r['nodeid'] for r in rows) == sorted(ids), 'case receipts missing or duplicated')
    for row, ref in zip(rows, case_refs):
        path = checked_path(ref)
        need(path.parent == root / 'case_receipts' and read(ref) == row,
             'case receipt path or content differs')
        need(row['fresh_native_handle'] is True and row['native_handle_destroyed'] is True
             and row['physical_steps'] == 0 and row['hardware_connected'] is False
             and row['actual_physics_evidence'] is False and row['replay_of_1599'] is False,
             'case handle lifetime/input attribution differs')
        for event in row['events']:
            for key in ('request', 'response', 'message'):
                if key in event:
                    wire = event[key]
                    raw = bytes.fromhex(wire['hex'])
                    need(len(raw) == wire['size'] and hashlib.sha256(raw).hexdigest() == wire['sha256'],
                         'case wire receipt differs')
    positives, negatives = [], {}
    for row in rows:
        calls = [e for e in row['events'] if e['event'] == 'original_typed_service']
        need(calls, 'case contains no original typed service')
        if 'negative_control' in row:
            kind = row['negative_control']
            need(kind not in negatives and prep['expected_negative_codes'].get(kind) == row['expected_rejection']
                 and calls[-1]['success'] is False and calls[-1]['code'] == row['expected_rejection'],
                 'negative control did not preserve exact rejection')
            negatives[kind] = calls[-1]['code']
        else:
            direct = row.get('original_commit_then_delivery_order_without_failed_prepare') is True
            calls = calls[-2:] if direct else calls[-3:]
            expected_success = [True, True] if direct else [False, True, True]
            expected_codes = ['REFERENCE_PREPARED_OUTPUT_GATED'] * 2
            if not direct:
                need(row.get('identical_prepare_wire_for_all_retries') is True,
                     'reused request proof missing')
                expected_codes.insert(0, 'REFERENCE_PREPARE_NOT_STATIONARY')
            need(len(calls) == len(expected_success)
                 and [e['success'] for e in calls] == expected_success
                 and [e['code'] for e in calls] == expected_codes
                 and len({e['request']['hex'] for e in calls}) == 1,
                 'same-request delivery sequence differs')
            need((direct or calls[0]['pending_complete'] is False) and all(
                e['pending_complete'] is True and e['stationary'] is True
                for e in (calls if direct else calls[1:])),
                'native pending/stationary sequence differs')
            positives.append(dict(nodeid=row['nodeid'], request_sha256=calls[0]['request']['sha256'],
                response_codes=[e['code'] for e in calls],
                byte_identical_requests_include_original_absolute_deadline_fields=True))
    need(len(positives) == 3 and negatives == prep['expected_negative_codes']
         and len(negatives) == len(ids)-3,
         'sequence/negative partition differs')
    return dict(native_build=native_ref, case_receipts=case_ref, positives=positives, negative_codes=negatives,
        actual_native_project_dependencies=len(project), generated_headers_bound_separately=True,
        historical_original_wire_replayed=False, repair_candidate_verified=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expected-preparation-sha256', required=True)
    args = parser.parse_args()
    need(not O.exists(), 'unique component output already exists')
    control = read(reference(C / 'checkpoint/PAUSED.json'))
    need(control['user_paused'] is False, 'user paused')
    closed_ref = reference(C / 'runtime_review_r1600/results.json')
    closed = read(closed_ref)
    source_ref = reference(M)
    need(source_ref['sha256'] == '7419fbf38de0879b422c1f6624590b75e280691908356b497d7c211db969b77b',
         'base source1592 changed')
    need(closed['cleanup_complete'] is True and closed.get('review_error') is None
         and closed['source_manifest'] == source_ref, 'prior owned task not sealed')
    prep_ref = reference(D / 'PREPARATION.json')
    need(prep_ref['sha256'] == args.expected_preparation_sha256, 'preparation differs')
    prep = read(prep_ref)
    need(prep['source_manifest'] == source_ref, 'preparation base source differs')
    extras, ids = prep['additional_sources'], prep['expected_case_ids']
    need(len(extras) == 2 and len(ids) == len(set(ids)) == prep['expected_case_count'] == 16,
         'finite case/source inventory differs')
    need(prep['standing_request'] == control['continuation'] and prep['physical_steps'] == 0
         and prep['hardware_connected'] is False and prep['replay_of_1599'] is False
         and prep['no_cpp_source_derivative'] is True and prep['no_deadline_renewal'] is True
         and prep['collect_wall_sec'] == 30 and prep['run_wall_sec'] == 120
         and prep['maximum_workers'] == 1 and prep['automatic_retry'] is False,
         'component authorization/scope/budget differs')
    source = read(source_ref)
    manifest = copy.deepcopy(source)
    for path, sha in source['canonical_source_sha256'].items():
        need(reference(path)['sha256'] == sha, 'current source changed: ' + path)
    for ref in extras:
        path = checked_path(ref)
        need(D in path.parents and str(path) not in manifest['canonical_source_sha256'],
             'extra source is not the reviewed staging addition')
        manifest['canonical_source_sha256'][str(path)] = ref['sha256']
    need(prep['runner'] in extras, 'runner absent from added sources')
    imports = prep['candidate_import_refs']
    for ref in imports:
        checked_path(ref)
        need(source['canonical_source_sha256'].get(ref['path']) == ref['sha256'],
             'required canonical Python import is not source1592')
    native = prep['native_sources']
    generated = prep['generated_header_refs']
    need(native and generated and len(native) + len(generated) < 256, 'native source bounds differ')
    need(len({r['path'] for r in native + generated}) == len(native) + len(generated),
         'duplicate native provenance')
    for ref in native:
        checked_path(ref)
        need(source['canonical_source_sha256'].get(ref['path']) == ref['sha256'],
             'native source not source1592 byte identity')
    for ref in generated:
        path = checked_path(ref)
        need(W / 'devel/include' in path.parents and ref['path'] not in source['canonical_source_sha256'],
             'generated header must be explicitly frozen separately from source1592')
    audit_ref = reference(B / 'run_support_component_r1588.py')
    need(audit_ref['sha256'] == '20bbbecaefab10188c5420cff8087b03a8ea65783dcfc36129598e0741a9e9fc',
         'reviewed audit helper changed')
    res = resources()
    need(set(CPUS) <= set(res['affinity']) and res['cpu_quota_us'] == '-1'
         and res['memory']['MemAvailable'] >= 4 * 1024**3, 'one-worker resource budget unavailable')
    storage, binding = _storage(O, 'ssd')
    need(binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3'
         and shutil.disk_usage(C).free >= 20 * 1024**3, 'SSD identity/reserve unavailable')
    O.mkdir()
    write_new(O / 'test_source_manifest.json', manifest)
    test_ref = reference(O / 'test_source_manifest.json')
    write_new(O / 'criteria.json', dict(schema=1, preparation=prep_ref, source_manifest=source_ref,
        test_manifest=test_ref, closed_prior_task=closed_ref, continuation=control['continuation'],
        expected_case_ids=ids, native_sources=native, generated_header_refs=generated,
        resources=res, cpus=CPUS, maximum_workers=1, collect_wall_sec=30, run_wall_sec=120,
        storage_binding=binding, helper=reference(__file__), audit_helper=audit_ref,
        derived_transport_fixture=True, historical_original_wire_replayed=False,
        actual_original_native_endpoint=True, candidate_repair_applied=False,
        physical_steps=0, hardware_connected=False, automatic_retry=False))
    result = dict(schema=1, all_passed=False, criteria=reference(O / 'criteria.json'),
        source_manifest=source_ref, collected=0, executed=0, component_only=True,
        physical_steps=0, hardware_connected=False, candidate_repair_applied=False,
        full_task_success_claimed=False, hardware_failure_reproduced=False)
    start = time.monotonic()
    try:
        inventory = None
        for phase, options, timeout in [('collect', ['--collect-only'], 30), ('run', [], 120)]:
            need(read(reference(C / 'checkpoint/PAUSED.json'))['user_paused'] is False,
                 'user paused before ' + phase)
            iso = run_isolated(O / phase, O / 'test_source_manifest.json',
                [str(checked_path(prep['runner']))] + options, cpus=CPUS, timeout_sec=timeout)
            result[phase] = audit(O / phase, iso, test_ref, extras + imports)
            inv = read(reference(O / phase / 'test_inventory.json'))
            need(inv['exitstatus'] == 0 and inv['collected_case_ids'] == ids,
                 phase + ' case inventory differs')
            proof_ref = reference(O / phase / 'canonical_import_binding.json')
            proof = read(proof_ref)
            need(proof['source_manifest'] == source_ref and proof['staging_module_substitution'] is False
                 and [r['source'] for r in proof['bindings']] == imports
                 and all(r['co_filename'] == r['source']['path'] for r in proof['bindings']),
                 phase + ' actual canonical import binding differs')
            result[phase]['canonical_import_binding'] = proof_ref
            if phase == 'collect':
                inventory = inv
                result['collected'] = len(ids)
        xml = ET.parse(O / 'run/junit.xml')
        cases = list(xml.iter('testcase'))
        actual = [r.get('classname', '') + '::' + r.get('name', '') for r in cases]
        counts = {k: len(list(xml.iter(t))) for k, t in
                  [('failures', 'failure'), ('errors', 'error'), ('skipped', 'skipped')]}
        result.update(executed=len(cases), actual_junit_ids=actual, junit=reference(O / 'run/junit.xml'), **counts)
        need(len(cases) == len(ids) and actual == inventory['expected_junit_ids']
             and not any(counts.values()), 'actual execution coverage/verdict differs')
        result['native_and_cases'] = verify_native_and_cases(O / 'run', prep, source, ids)
        result.update(all_passed=True, exact_collected_test_coverage=True)
    except BaseException as exc:
        result['failure'] = type(exc).__name__ + ': ' + str(exc)
        raise
    finally:
        result['wall_sec'] = time.monotonic() - start
        result['source_changed'] = [p for p, h in source['canonical_source_sha256'].items()
                                    if reference(p)['sha256'] != h]
        result['staging_and_generated_sources_unchanged'] = all(reference(r['path']) == r
            for r in extras + generated + native)
        if result['source_changed'] or not result['staging_and_generated_sources_unchanged']:
            result['all_passed'] = False
        storage.validate(O, expected=binding)
        write_new(O / 'results.json', result)
    print(json.dumps(dict(all_passed=result['all_passed'], executed=result['executed'],
                          results=reference(O / 'results.json'))))


if __name__ == '__main__':
    main()
