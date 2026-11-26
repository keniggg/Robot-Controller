"""Finite read-only supplement to sealed review1511; no lifecycle/service calls."""
import argparse
from copy import deepcopy
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path

from arm_graph_evidence import (ARM, CALLER, DIAGNOSTIC, ERROR, REASON, SOURCE_ROLES,
    MANIFEST_SHA, ORIGINAL_REVIEW_SHA, ORIGINAL_REVIEWER_SHA, need, validate)

W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
B = W / '.runtime/simulation_resume_r1017'
C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/simulation_supplement_completion_20261109T041430Z')
P = C / 'link_r1508/experiments/rgb_valid_caller_full_r1510/physics'
HERE = Path(__file__).resolve().parent
CHANGED_KEYS = {'checks', 'arm_write_barrier', 'reasons', 'original30_checks_passed',
    'candidate_full_phase_passed', 'simulation_phase_success', 'full_task_passed',
    'all32_evidence_checks_passed', 'classification'}


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def reference(path):
    return dict(path=str(path.resolve()), sha256=digest(path))


def checked(ref):
    path = Path(ref['path'])
    need(digest(path) == ref['sha256'], 'file hash changed: ' + str(path))
    return path


def read(path):
    return json.loads(path.read_bytes())


def write_new(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n')


def line_ref(path, number, raw):
    return dict(path=str(path), line=number, line_sha256=hashlib.sha256(raw).hexdigest())


def extract():
    original_path = C / 'runtime_review_r1511/results.json'
    original_ref = reference(original_path)
    need(original_ref['sha256'] == ORIGINAL_REVIEW_SHA, 'sealed review changed')
    old = read(original_path)
    reviewer_ref = reference(B / 'review_rgb_valid_caller_full_r1511.py')
    need(reviewer_ref['sha256'] == ORIGINAL_REVIEWER_SHA, 'sealed reviewer changed')
    manifest_ref = reference(C / 'source_manifest_r1506.json')
    need(manifest_ref['sha256'] == MANIFEST_SHA, 'sealed manifest changed')
    manifest = read(Path(manifest_ref['path']))
    file_refs = [original_ref, reviewer_ref, manifest_ref]

    def document(relative):
        path = P / relative
        ref = reference(path)
        retained = old['evidence'].get(relative)
        if retained:
            need(ref['sha256'] == retained['original_sha256'], 'original evidence changed: ' + relative)
        file_refs.append(ref)
        return read(path)

    configuration = document('configuration_criteria.json')
    graph_cfg = document('production_graph/configuration_criteria.json')
    execution_cfg = document('production_graph/virtual_execution/configuration.json')
    arm_cfg = document('production_graph/arm_write_barrier_candidate/configuration.json')
    execution_status = document('production_graph/virtual_execution/results.json')['status']
    physical_reference_cfg = document('production_graph/virtual_execution/physical_reference/configuration.json')
    parameters_ref = configuration['production_graph_config']
    checked(parameters_ref)
    file_refs.append(parameters_ref)
    sources = {}
    for role, relative in SOURCE_ROLES.items():
        ref = reference(W / relative)
        need(manifest['canonical_source_sha256'].get(ref['path']) == ref['sha256'], 'actual source changed: ' + role)
        sources[role] = ref
        file_refs.append(ref)
    reports = []
    for retained in old['arm_write_barrier']['reports']:
        path = checked(retained['record'])
        need(path.parent == P / 'production_graph/arm_write_barrier_candidate', 'ARM record outside actual run')
        report = read(path)
        verified_inputs = {}
        for name in ('action_goal.bin', 'template.bin', 'wire_plan.bin', 'physical_plan.bin'):
            need(checked(report[name]) == path.with_name(path.stem + '_' + name), 'ARM input path differs')
            verified_inputs[name] = report[name]
            file_refs.append(report[name])
        reports.append(dict(reference=retained['record'], record=report, verified_inputs=verified_inputs))
        file_refs.append(retained['record'])
    wanted = {entry['next_real_step'] + delta for item in reports for entry in item['record']['suppressed'] for delta in (-1, 0)}
    need(wanted, 'actual suppressed step required')
    samples = {}
    trace = Path(old['trajectory']['path'])
    need(trace == P / 'round_00/trajectory.jsonl', 'trajectory outside actual run')
    h = hashlib.sha256()
    done = False
    with trace.open('rb') as stream:
        for number, raw in enumerate(stream, 1):
            h.update(raw)
            if done:
                continue
            sample = json.loads(raw)
            step = sample['real_mj_step_calls']
            if step in wanted:
                need(step not in samples, 'duplicate physical step')
                samples[step] = (sample, line_ref(trace, number, raw))
            if step >= max(wanted):
                done = True
    need(h.hexdigest() == old['trajectory']['sha256'], 'sealed full trajectory changed')
    need(set(samples) == wanted, 'required adjacent physical sample absent')
    file_refs.append(old['trajectory'])
    pairs = []
    for item in reports:
        for entry in item['record']['suppressed']:
            step = entry['next_real_step']
            previous, previous_ref = samples[step - 1]
            current, current_ref = samples[step]
            pairs.append(dict(previous=previous, previous_ref=previous_ref, current=current, current_ref=current_ref))
    commits = []
    feedback = P / 'production_graph/virtual_feedback.jsonl'
    with feedback.open('rb') as stream:
        for number, raw in enumerate(stream, 1):
            item = json.loads(raw)
            if item.get('event') == 'actual_actuator_write_committed':
                commits.append(dict(record=item, reference=line_ref(feedback, number, raw)))
    file_refs.append(reference(feedback))
    return dict(schema=1, kind='sealed_actual_graph_ARM_evidence_fixture', worktree=str(W),
        original_review_ref=original_ref, original_reviewer_ref=reviewer_ref, original_review=old,
        manifest_ref=manifest_ref, manifest=manifest, source_references=sources,
        configuration=configuration, graph_configuration=graph_cfg, execution_configuration=execution_cfg,
        arm_configuration=arm_cfg, execution_status=execution_status,
        physical_reference_configuration=physical_reference_cfg, graph_parameters_ref=parameters_ref,
        lifecycle_reports=reports, physical_pairs=pairs, actual_commits=commits,
        verified_file_references=file_refs, full_trajectory_hash_verified=True,
        full_manifest_source_set_rehashed=False, required_execution_sources_rehashed=list(SOURCE_ROLES))


def helper_refs():
    return [reference(HERE / name) for name in ('arm_graph_evidence.py', 'test_arm_review.py', 'review_derivative.py')]


def load_plan(path):
    plan = read(path)
    need(plan['kind'] == 'finite_read_only_ARM_review_correction', 'plan kind')
    need(plan['helper_sources'] == helper_refs(), 'prepared helper source changed')
    fixture = read(checked(plan['fixture']))
    need(fixture['original_review_ref'] == plan['original_review'], 'fixture/original review binding')
    return plan, fixture


def prepare(args):
    need(args.plan == C / 'arm_review_plan_r1517/criteria.json'
         and args.checks == C / 'arm_review_checks_r1516/results.json'
         and args.result == C / 'runtime_review_r1518/results.json', 'finite output paths changed')
    from test_arm_review import CASE_IDS
    fixture = extract()
    fixture_path = args.plan.parent / 'actual_fixture.json'
    write_new(fixture_path, fixture)
    plan = dict(schema=1, kind='finite_read_only_ARM_review_correction',
        at_utc=datetime.now(timezone.utc).isoformat(), original_review=fixture['original_review_ref'],
        original_reviewer=fixture['original_reviewer_ref'], source_manifest=fixture['manifest_ref'],
        fixture=reference(fixture_path), helper_sources=helper_refs(), expected_check_ids=CASE_IDS,
        test_source_manifest=str(args.plan.parent / 'test_source_manifest.json'),
        checks_output=str(args.checks), result_output=str(args.result),
        changed_top_level_fields=sorted(CHANGED_KEYS), original_parser_error=ERROR,
        acceptance_scope='correct nullable component-only telemetry interpretation in the sealed graph run; preserve all unaffected conclusions',
        new_physics_or_algorithm_replay=False, cleanup_repeated=False, display_or_services_touched=False,
        original_review_rewritten=False, diagnostic_capture_drops_reclassified=False,
        motion_or_time_thresholds_changed=False)
    write_new(args.plan, plan)
    print(json.dumps(dict(plan=reference(args.plan), fixture=reference(fixture_path), prepared=True)))


def isolation_evidence(plan, plan_path, fixture):
    root = Path(plan['checks_output']).parent
    manifest_path = Path(plan['test_source_manifest'])
    tested_manifest = read(manifest_path)
    expected = deepcopy(fixture['manifest'])
    tested_helpers = [ref for ref in plan['helper_sources']
                      if Path(ref['path']).name in ('arm_graph_evidence.py', 'test_arm_review.py')]
    need(len(tested_helpers) == 2, 'test helper inventory')
    for ref in tested_helpers:
        expected['canonical_source_sha256'][ref['path']] = ref['sha256']
    need(tested_manifest == expected, 'test manifest differs beyond two finite test sources')
    manifest_ref = reference(manifest_path)
    iso_path, command_path = root / 'isolation_result.json', root / 'command.json'
    iso, command = read(iso_path), read(command_path)
    need(iso['passed'] is True and type(iso['returncode']) is int and iso['returncode'] == 0
         and iso['source_manifest_sha256'] == manifest_ref['sha256']
         and not iso['source_changed'] and not iso['import_violations'] and not iso['boundary_attempts'],
         'actual kernel isolation failed')
    need(iso['sandbox']['private_namespace_verified'] is True
         and iso['sandbox']['net_namespace'] != iso['sandbox']['host_net_namespace']
         and iso['seccomp']['installed'] is True and iso['seccomp']['no_new_privs'] is True
         and iso['seccomp']['network_syscalls_permitted'] is False, 'kernel isolation boundary absent')
    need(command['manifest'] == str(manifest_path) and command['manifest_sha256'] == manifest_ref['sha256']
         and command['output'] == str(root) and command['hardware_access'] is False
         and command['production_writable'] is False and command['network_permitted'] is False
         and command['command'][-3:] == [str(HERE / 'test_arm_review.py'), '--plan', str(plan_path)],
         'actual isolated test command differs')
    audits = sorted(root.glob('imports.*.json'))
    need(audits and len(audits) == iso['imported_source_audits'], 'import audits absent')
    seen = set()
    for path in audits:
        audit = read(path)
        need(audit['complete'] is True and not audit['violations'], 'import audit incomplete')
        for source in audit['sources']:
            need(source['sha256'] == source['expected_sha256'] == digest(Path(source['path'])),
                 'actual import source changed')
            if source['category'] == 'project':
                need(tested_manifest['canonical_source_sha256'].get(source['path']) == source['sha256'],
                     'imported project source absent from test manifest')
            seen.add(source['path'])
    need({ref['path'] for ref in tested_helpers} <= seen, 'actual checker/runner imports unobserved')
    return dict(isolation_result=reference(iso_path), command=reference(command_path),
        test_source_manifest=manifest_ref, imported_source_audits=[reference(p) for p in audits],
        physical_source_manifest_unchanged=True, test_manifest_only_adds_checker_and_runner=True)


def derive(args):
    plan, fixture = load_plan(args.plan)
    from test_arm_review import CASE_IDS
    tests_path = Path(plan['checks_output'])
    tests = read(tests_path)
    need(tests['plan'] == reference(args.plan) and tests['fixture'] == plan['fixture']
         and tests['helper_sources'] == plan['helper_sources'], 'check source/plan binding')
    need(tests['case_ids'] == CASE_IDS == plan['expected_check_ids'] and tests['all_passed'] is True
         and len(tests['cases']) == len(CASE_IDS) and [r['id'] for r in tests['cases']] == CASE_IDS
         and all(r['passed'] is True for r in tests['cases']) and tests['physical_steps'] == 0
         and tests['total_cases'] == len(CASE_IDS) and tests['skipped'] == 0,
         'finite evidence checks incomplete')
    isolation = isolation_evidence(plan, args.plan, fixture)
    for ref in fixture['verified_file_references']:
        checked(ref)
    supplement = validate(fixture)
    old = fixture['original_review']
    result = deepcopy(old)
    result['checks'][ARM] = True
    result['arm_write_barrier']['errors'] = []
    result['arm_write_barrier']['actual_same_control_owner_steps_verified'] = True
    result['reasons'] = [reason for reason in old['reasons'] if reason != REASON]
    physical_names = set(result['checks']) - {DIAGNOSTIC, CALLER}
    passed = len(physical_names) == 30 and all(result['checks'][key] for key in physical_names)
    result.update(original30_checks_passed=passed, simulation_phase_success=passed, full_task_passed=passed,
        candidate_full_phase_passed=passed and result['checks'][CALLER],
        all32_evidence_checks_passed=passed and result['checks'][DIAGNOSTIC] and result['checks'][CALLER],
        classification='complete_supplemental_to_loaded_closure_phase_passed' if passed else 'independent_phase_not_passed_or_incomplete')
    need({k: v for k, v in result['checks'].items() if k != ARM}
         == {k: v for k, v in old['checks'].items() if k != ARM}, 'unaffected 31 checks changed')
    for key in old:
        if key not in CHANGED_KEYS:
            need(result[key] == old[key], 'unaffected field changed: ' + key)
    result['arm_review_correction'] = dict(schema=1, kind='read_only_supplement_to_sealed_review1511',
        at_utc=datetime.now(timezone.utc).isoformat(), plan=reference(args.plan), tests=reference(tests_path),
        original_review=plan['original_review'], original_parser_error=ERROR,
        original_arm_result=old['arm_write_barrier'], supplemental_evidence=supplement,
        actual_isolation=isolation,
        changed_fields=sorted(k for k in old if result[k] != old[k]),
        unaffected_top_level_fields_preserved=sorted(set(old) - CHANGED_KEYS),
        unaffected_check_count=31, original_review_unchanged=True, cleanup_repeated=False,
        new_physical_steps=0, runtime_or_algorithm_replayed=False, original_at_utc_retained=True,
        full_manifest_source_set_rehashed=False, required_execution_sources_rehashed=list(SOURCE_ROLES))
    out = Path(plan['result_output'])
    write_new(out, result)
    print(json.dumps(dict(result=reference(out), original30_checks_passed=passed,
        candidate_full_phase_passed=result['candidate_full_phase_passed'],
        diagnostic_dataset_accepted=result['diagnostic_dataset_accepted'],
        all32_evidence_checks_passed=result['all32_evidence_checks_passed'])))


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='operation', required=True)
    prepare_parser = sub.add_parser('prepare')
    prepare_parser.add_argument('--plan', type=Path, required=True)
    prepare_parser.add_argument('--checks', type=Path, required=True)
    prepare_parser.add_argument('--result', type=Path, required=True)
    derive_parser = sub.add_parser('derive')
    derive_parser.add_argument('--plan', type=Path, required=True)
    args = parser.parse_args()
    (prepare if args.operation == 'prepare' else derive)(args)


if __name__ == '__main__':
    main()
