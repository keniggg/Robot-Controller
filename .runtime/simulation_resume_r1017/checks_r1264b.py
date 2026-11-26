"""Single missing-parameter fixture repair; preserve R1264's failed suite.

Only the one original child-clock testcase is rerun. No physical task or source
change is authorized here. Each of the 438 accepted cases cites its actual run.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
OLD = C/'finger_policy_checks_r1264'
OUT = C/'finger_policy_checks_r1264b'
MANIFEST = C/'source_manifest_r1263.json'
NODE = 'simulation_validation/test_task_clock.py::test_actual_perception_child_shares_origin_and_never_advances_time_by_waiting'


def require(value, message):
    if not value:
        raise ValueError(message)


def source_gate(manifest_ref):
    require(reference(MANIFEST) == manifest_ref, 'source manifest identity changed')
    m = json.loads(checked_path(manifest_ref).read_bytes())
    require(m['canonical_source_sha256'] and all(reference(p)['sha256'] == h
        for p, h in m['canonical_source_sha256'].items()), 'frozen1263 source changed')


def pause_gate():
    pause = json.loads((C/'checkpoint/PAUSED.json').read_bytes())
    req_ref = reference(C/'deadline_r1236/request.json')
    request = json.loads(checked_path(req_ref).read_bytes())
    require(pause.get('user_paused') is False, 'user pause latch set')
    require(pause.get('timed_pause_request') == req_ref
        and pause.get('new_user_deadline') == request['deadline_epoch_sec'], 'current deadline request changed')
    require(time.time() + 190 < request['deadline_epoch_sec'], 'insufficient authorized deadline remaining')
    return dict(pause=reference(C/'checkpoint/PAUSED.json'), request=req_ref,
                checked_utc_sec=time.time(), deadline_epoch_sec=request['deadline_epoch_sec'])


def audit(directory, manifest_ref, expected_returncode):
    iso_ref = reference(directory/'isolation_result.json')
    iso = json.loads(checked_path(iso_ref).read_bytes())
    require(iso['schema'] == 1 and iso['returncode'] == expected_returncode,
            'unexpected isolation returncode: '+str(directory))
    require(iso['source_manifest_sha256'] == manifest_ref['sha256']
        and iso['source_changed'] == [] and iso['import_violations'] == []
        and iso['boundary_attempts'] == [], 'isolation source/boundary violation')
    require(iso['passed'] is (expected_returncode == 0), 'original isolation status differs')
    sandbox = iso['sandbox']; seccomp = iso['seccomp']
    require(sandbox['private_namespace_verified'] is True
        and sandbox['net_namespace'] != sandbox['host_net_namespace']
        and sandbox['allow_own_loopback'] is False, 'private namespace missing')
    require(seccomp['installed'] is True and seccomp['no_new_privs'] is True
        and seccomp['network_syscalls_permitted'] is False, 'seccomp boundary missing')
    require(seccomp == json.loads((directory/'seccomp.json').read_bytes()), 'seccomp record differs')
    require(sandbox == json.loads((directory/'sandbox.jsonl').read_text().splitlines()[0]), 'sandbox record differs')
    boundary = directory/'boundary.jsonl'
    require(not boundary.exists() or not boundary.read_text().strip(), 'actual boundary log not empty')
    imports = sorted(directory.glob('imports.*.json'))
    require(len(imports) == iso['imported_source_audits'] and bool(imports), 'missing import audit')
    for p in imports:
        item = json.loads(p.read_bytes())
        require(item['schema'] == 1 and item['complete'] is True and item['violations'] == [], 'incomplete/violating import audit')
        require(item['sources'] and all(x['sha256'] == x['expected_sha256']
            for x in item['sources']), 'imported source hash mismatch')
    events = sorted(directory.glob('source_events.*.jsonl'))
    require(bool(events), 'source event log missing')
    for p in events:
        for line in p.read_text().splitlines():
            x = json.loads(line)
            require(x['sha256'] == x['expected_sha256'], 'source event digest mismatch')
    return dict(isolation=iso_ref, imported_source_audits=[reference(p) for p in imports],
        source_events=[reference(p) for p in events], seccomp=reference(directory/'seccomp.json'),
        sandbox=reference(directory/'sandbox.jsonl'), safety_verified=True,
        original_suite_pytest_returncode=expected_returncode, original_isolation_passed=iso['passed'])


def xml_cases(path):
    cases = list(ET.parse(path).getroot().iter('testcase'))
    ids = [x.get('classname', '')+'::'+x.get('name', '') for x in cases]
    require(cases and len(ids) == len(set(ids)), 'missing/duplicate JUnit test identity')
    return [(identity, case, [x for x in case if x.tag in ('failure', 'error', 'skipped')])
            for identity, case in zip(ids, cases)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('describe', 'run'), nargs='?', default='describe')
    args = parser.parse_args()
    if args.operation == 'describe':
        print(json.dumps(dict(output=str(OUT), rerun_nodeid=NODE, cpus=[8], timeout_sec=180,
            expected_total_cases=438, reused_positive_cases=437, physical_task_entries=0)))
        return 0
    from simulation_validation.isolation import _storage, run_isolated
    from simulation_validation.batch import resources
    began = time.monotonic()
    before_pause = pause_gate()
    old_ref = reference(OLD/'results.json')
    old = json.loads(checked_path(old_ref).read_bytes())
    old_criteria_ref = reference(OLD/'criteria.json')
    old_criteria = json.loads(checked_path(old_criteria_ref).read_bytes())
    manifest_ref = old_criteria['source_manifest']
    require(old['source_manifest'] == manifest_ref and old['plan'] == old_criteria['plan'], 'original binding differs')
    source_gate(manifest_ref)
    require(old['all_passed'] is False and old['expected_total_cases'] == old['total_cases'] == 438
        and old['exact_collected_test_coverage'] is True, 'original failed-suite status differs')
    plan_ref = old_criteria['plan']; plan = json.loads(checked_path(plan_ref).read_bytes())
    parameters = reference(C/'simulation_speed_parameters_r1192/derived_parameters.json')
    require(parameters == plan['speed_parameters'], 'actual R1192 parameter reference differs')
    nodeids = json.loads(checked_path(old_criteria['collected_nodeids']).read_bytes())
    mapping = json.loads(checked_path(old_criteria['collected_junit_ids']).read_bytes())
    require(len(nodeids) == 438 and len(set(nodeids)) == 438 and set(mapping) == set(nodeids)
        and len(set(mapping.values())) == 438 and NODE in mapping, 'original collection mapping invalid')
    collection_audit = audit(OLD/'collection', manifest_ref, 0)
    inverse = {value:key for key,value in mapping.items()}
    groups = old_criteria['groups']
    require(len(groups) == 8 and Counter(x for g in groups for x in g) == Counter(nodeids), 'collection group mapping differs')
    rows = old['rows']; require([x['group'] for x in rows] == list(range(8)), 'original groups differ')
    accepted = []; excluded = []; old_audits = []
    for index, row in enumerate(rows):
        directory = OLD/('group_%d' % index)
        evidence = audit(directory, manifest_ref, 1 if index == 5 else 0)
        old_audits.append(dict(group=index, **evidence))
        junit = reference(directory/'junit.xml')
        require(junit == row['junit'], 'original JUnit bytes changed')
        cases = xml_cases(checked_path(junit))
        require(Counter(x[0] for x in cases) == Counter(mapping[n] for n in groups[index])
            and row['exact_group_coverage'] is True, 'original exact JUnit coverage differs')
        for identity, case, bad in cases:
            nodeid = inverse[identity]
            if bad:
                require(index == 5 and nodeid == NODE and len(bad) == 1 and bad[0].tag == 'failure'
                    and bad[0].get('message') == "KeyError: 'SIMULATION_CLOCK_PARAMETERS'"
                    and "KeyError: 'SIMULATION_CLOCK_PARAMETERS'" in (bad[0].text or ''), 'unexpected original failure')
                excluded.append(dict(nodeid=nodeid, junit_test_id=identity, junit=junit,
                    isolation=evidence['isolation'], failure_message=bad[0].get('message'), original_outcome='failed'))
            else:
                accepted.append(dict(nodeid=nodeid, junit_test_id=identity, passed=True,
                    evidence_origin='R1264_original_positive_case', group=index, junit=junit, **evidence))
    require(len(accepted) == 437 and len(excluded) == 1
        and sum(x['group'] == 5 for x in accepted) == 139, 'wrong original positive-case salvage')
    require(not OUT.exists(), 'new one-shot output required; no overwrite/retry')
    storage, binding = _storage(OUT, 'ssd')
    require(binding['filesystem_uuid'] == '32eb02e3-31f1-42c4-9b1a-6af81f5751e3', 'SSD identity differs')
    storage.validate(OUT.parent, expected=old_criteria['storage_binding'])
    budget = resources(); require(8 in budget['affinity'] and budget['memory']['MemAvailable'] > 1024**3, 'single CPU8 fixture budget unavailable')
    OUT.mkdir()
    criterion_ref = write_new(OUT/'criteria.json', dict(schema=1,
        kind='single_case_harness_parameter_repair', plan=plan_ref, source_manifest=manifest_ref,
        previous_results=old_ref, previous_criteria=old_criteria_ref, parameters=parameters,
        rerun_nodeids=[NODE], rerun_cases=1, reused_positive_cases=437, expected_total_cases=438,
        change='set SIMULATION_CLOCK_PARAMETERS to the actual immutable R1192 parameter reference; runtime and test source unchanged',
        collection_nodeids=old_criteria['collected_nodeids'], collection_junit_ids=old_criteria['collected_junit_ids'],
        original_failed_case_preserved=excluded[0], cpus=[8], timeout_sec=180,
        physical_steps=0, physical_task_entries=0, automatic_retry=False,
        pause_before=before_pause, storage_binding=binding, resources=budget, helper=reference(__file__)))
    (OUT/'helper.py').write_bytes(Path(__file__).read_bytes())
    directory = OUT/'fixture'
    pytest_args = ['-q', '-p', 'no:cacheprovider', '--junitxml='+str(directory/'junit.xml'),
                   '--basetemp='+str(directory/'testdata'), NODE]
    code = ("import os,sys,json;os.environ['MUJOCO_GL']='disable';"
            "sys.path.insert(0,'.runtime/mujoco-3.2.3');sys.path.insert(0,'src/alicia_flexible_grasp_supervisor/tests');"
            'os.environ["SIMULATION_CLOCK_PARAMETERS"]='+repr(json.dumps(parameters))+';'
            'import pytest;raise SystemExit(pytest.main('+repr(pytest_args)+'))')
    before_run_pause = pause_gate(); source_gate(manifest_ref)
    iso = run_isolated(directory, MANIFEST, ['-c', code], cpus=[8], timeout_sec=180)
    fresh_audit = audit(directory, manifest_ref, 0)
    cases = xml_cases(directory/'junit.xml')
    require(iso['passed'] and len(cases) == 1 and cases[0][0] == mapping[NODE] and not cases[0][2], 'single rerun not passed/exact')
    child_paths = list((directory/'testdata').rglob('perception/child_results.json'))
    require(len(child_paths) == 1, 'one actual perception child result required')
    child_ref = reference(child_paths[0]); child = json.loads(checked_path(child_ref).read_bytes())
    clock_ref = reference(child_paths[0].parent/'task_clock/results.json')
    clock = json.loads(checked_path(clock_ref).read_bytes())
    epoch = 1_794_407_527_643_577_084
    require(child['physical_steps'] == 0 and not child['failure'] and not child['background_failures']
        and child['last_source_ns'] == epoch+12_000_000, 'actual child failed or physical state advanced')
    require(clock['binding'] == dict(source_epoch_ns=epoch, monotonic_origin_ns=20_000_000_000)
        and clock['simulated_elapsed_sec'] == .012 and clock['real_elapsed_sec'] > .03
        and clock['global_host_clock_replaced'] is False, 'actual child clock contract differs')
    accepted.append(dict(nodeid=NODE, junit_test_id=mapping[NODE], passed=True,
        evidence_origin='R1264b_single_fixture_rerun', group=5, junit=reference(directory/'junit.xml'),
        actual_perception_child=child_ref, actual_child_clock=clock_ref, **fresh_audit))
    by_id = {x['nodeid']:x for x in accepted}
    exact = (len(accepted) == len(by_id) == 438 and set(by_id) == set(nodeids)
        and Counter(x['junit_test_id'] for x in accepted) == Counter(mapping.values()))
    require(exact and all(x['passed'] and x['safety_verified'] for x in accepted), 'accepted case coverage differs')
    source_gate(manifest_ref); after_pause = pause_gate()
    storage.validate(OUT, expected=binding)
    require(reference(OLD/'results.json') == old_ref and reference(OLD/'criteria.json') == old_criteria_ref,
            'historical failed results changed')
    result = dict(schema=1, kind='exact_case_harness_repair_summary', all_passed=True,
        criteria=criterion_ref, plan=plan_ref, source_manifest=manifest_ref,
        expected_total_cases=438, total_cases=len(accepted), exact_collected_test_coverage=exact,
        exact_test_ids_no_duplicates=exact, case_results=[by_id[n] for n in nodeids],
        rerun_cases=1, reused_original_positive_cases=437, reused_original_group5_positive_cases=139,
        original_failed_results=old_ref, original_suite_all_passed=False, excluded_original_failure=excluded[0],
        collection_audit=collection_audit, original_group_safety_audits=old_audits,
        runtime_and_test_source_unchanged=True, parameters=parameters,
        pause_before_run=before_run_pause, pause_after=after_pause,
        actual_perception_child=child_ref, actual_child_clock=clock_ref,
        actual_perception_child_physical_steps=0, physical_steps=0, physical_task_entries=0,
        full_historical_regression_repeated=False, simulation_phase_success=False,
        full_task_success=None, lift_tested=False, wall_sec=time.monotonic()-began)
    accepted_ref = write_new(OUT/'results.json', result)
    print(json.dumps(dict(accepted=accepted_ref, all_passed=True, cases=438, reused_cases=437,
        fresh_cases=1, actual_child_physical_steps=0, wall_sec=result['wall_sec'])), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
