"""Seven fresh 2x speed-bound closure cases; preserve 31 historical model references.

Prepared for the sole experiment owner. Default plan mode writes and launches nothing.
The old controls do not qualify the new speed or the current complete worker.
"""
import argparse
import ast
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import textwrap

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import canonical, checked_path, reference, write_new

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def historical_control_review(previous):
    controls_ref = previous['control_results']
    controls = json.loads(checked_path(controls_ref).read_bytes())
    require(controls['all_passed'] is True and controls['exact_case_set'] is True,
            'historical model/control reference is incomplete')
    catalog_ref = reference(C/'mimic_validation_r535/criteria.json')
    catalog = json.loads(checked_path(catalog_ref).read_bytes())['catalog']
    expected_ids = {row['id'] for row in catalog if row['group'] != 'closure_qualification'}
    require(len(controls['cases']) == len(expected_ids) == 31 and
            {row['id'] for row in controls['cases']} == expected_ids,
            'historical 31-case identities differ')
    worker_path = W/'simulation_validation/a_physics_worker.py'
    worker = worker_path.read_text()
    begin = worker.index('                failure=None\n                if warnings:')
    end = worker.index('                if not failure and component:', begin)
    guard = textwrap.dedent(worker[begin:end])
    begin = worker.index('    def contacts():\n')
    end = worker.index('    reset()\n', begin)
    contacts = textwrap.dedent(worker[begin:end])
    source_rows = {}; case_rows = []; checked_models = set()
    for case in controls['cases']:
        result_path = checked_path(case['result'])
        result = json.loads(result_path.read_bytes()); directory = result_path.parent
        require(case['passed'] is True and case['isolation_passed'] is True and
                canonical(result) == canonical(case['summary']) and result['case'] == case['id'] and
                result['case_passed'] is True and result['qpos_written_during_steps'] is False and
                result['algorithm_executed'] is False and result['lift_tested'] is False and
                result['physical_steps'] == result['expected_total_steps'],
                'historical control result differs: '+case['id'])
        audit_ref = reference(directory/'imports.3.json')
        audit = json.loads(checked_path(audit_ref).read_bytes())
        require(audit['complete'] is True and not audit['violations'], 'historical import audit incomplete')
        for row in audit['sources']:
            if row['category'] == 'project':
                source_rows[(row['path'], row['sha256'])] = row
        guard_ref = reference(directory/'unchanged_guard_source.json')
        guard_record = json.loads(checked_path(guard_ref).read_bytes())
        require(guard_record['exact_copied_block'] == guard, 'executed safety guard changed')
        command_ref = reference(directory/'command.json')
        body = json.loads(checked_path(command_ref).read_bytes())['command'][-1]
        tree = ast.parse(body)
        require(not any(isinstance(node, ast.ImportFrom) and
                        'a_physics_worker' in (node.module or '') for node in ast.walk(tree)),
                'historical harness imported the complete physical worker')
        require("source.index('    def contacts():\\n')" in body and
                "source.index('                failure=None\\n                if warnings:')" in body and
                "'MOVE_PREGRASP')" in body and 'closure.result(' not in body and
                'production_graph_config' not in body and 'strict_execution_velocity_scaling' not in body,
                'historical fixed-control harness scope differs')
        model_path = checked_path(result['new_model_manifest'])
        if model_path not in checked_models:
            model = json.loads(model_path.read_bytes())
            for name, sha in model['files'].items():
                if name == 'model.xml' or name.startswith('assets/'):
                    require(reference(model_path.parent/name)['sha256'] == sha, 'historical model/assets changed')
            checked_models.add(model_path)
        case_rows.append(dict(id=case['id'], result=case['result'], import_audit=audit_ref,
            copied_guard=guard_ref, command=command_ref, model=result['new_model_manifest'],
            historical_worker=guard_record['source']))
    qualification_ref = previous['qualification']
    prior_qualification = json.loads(checked_path(qualification_ref).read_bytes())
    changes = []; dependencies = []
    for (path, old_sha), row in sorted(source_rows.items()):
        current = reference(path)
        if current['sha256'] != old_sha:
            require(path == str(W/'simulation_validation/closure_phase.py') and
                    prior_qualification['binding']['sources'].get(path) == current['sha256'],
                    'historical control dependency needs fresh review: '+path)
            changes.append(dict(path=path, historical_sha256=old_sha, current=current,
                independently_qualified_by=qualification_ref,
                control_scope='ClosureWorldChecks.observe only; loaded_opposed_contact is used by its uncalled result method'))
        dependencies.append(dict(path=path, historical_sha256=old_sha, current=current))
    require(len(dependencies) == 39, 'historical imported dependency set changed')
    require(not any(Path(row['path']).name in ('a_physics_worker.py', 'virtual_execution.py',
                    'virtual_feedback.py', 'simulation_parameter_record.py') for row in dependencies),
            'historical model controls depend on task/speed transport')
    return dict(control_results=controls_ref, catalog=catalog_ref, cases=case_rows,
        imported_project_identities=dependencies, imported_project_identity_count=39,
        changed_imported_sources=changes, current_worker=reference(worker_path),
        whole_worker_unchanged_claim=False, worker_imported=False,
        executed_guard_exact_in_all_31=True, copied_guard_sha256=hashlib.sha256(guard.encode()).hexdigest(),
        current_contacts_slice_sha256=hashlib.sha256(contacts.encode()).hexdigest(),
        historical_contacts_bytes_available=False, historical_contacts_equality_claim=False,
        contacts_validation='current frozen motion component must exercise contacts and every-step checks',
        reuse_scope='31 immutable historical fixed-control model references; not new speed or current full-worker acceptance',
        new_speed_qualified=False, current_full_worker_qualified=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('plan','run'), nargs='?', default='plan')
    parser.add_argument('--source-manifest', type=Path, default=C/'source_manifest_r1193.json')
    parser.add_argument('--checks-result', type=Path, default=C/'simulation_speed_checks_r1193/results.json')
    args = parser.parse_args()
    from simulation_validation.batch import resources
    from simulation_validation.isolation import _storage, run_isolated
    from simulation_validation.simulation_parameter_record import historical_contract_record, MAIN_ARM_SPEED_2X_POLICY
    from simulation_validation.closure_contact_reference import POLICY
    manifest_ref = reference(args.source_manifest)
    manifest = json.loads(checked_path(manifest_ref).read_bytes())
    for path, sha in manifest['canonical_source_sha256'].items():
        require(reference(path)['sha256'] == sha, 'source manifest changed: '+path)
    parameter_ref = reference(C/'simulation_speed_parameters_r1192/derived_parameters.json')
    historical_contract_record(parameter_ref, allow_measured_policy_derivation=True)
    parameters = json.loads(checked_path(parameter_ref).read_bytes())
    require(parameters['simulation_derivation']['policy'] == MAIN_ARM_SPEED_2X_POLICY, 'wrong speed policy')
    require(manifest_ref == reference(C/'source_manifest_r1193.json'), 'fresh 2x source manifest required')
    checks_ref = reference(args.checks_result)
    checks = json.loads(checked_path(checks_ref).read_bytes())
    require(checks.get('all_passed') is True and checks.get('source_manifest') == manifest_ref,
            'targeted checks have not passed on the exact new source manifest')
    require(parameters['simulation_derivation']['plan'] == reference(C/'simulation_speed_plan_r1192/criteria.json'),
            'independent 2x plan binding differs')
    previous_ref = reference(C/'contact_requalification_r929/results.json')
    previous = json.loads(checked_path(previous_ref).read_bytes())
    require(previous['accepted'] is True, 'prior independent qualification was not accepted')
    review = historical_control_review(previous)
    original_criteria_ref = reference(C/'contact_requalification_r929/criteria.json')
    argv = list(json.loads(checked_path(original_criteria_ref).read_bytes())['argv'])
    require(argv[:3] == ['-m', 'simulation_validation.closure_phase', 'qualify'], 'qualification entry changed')
    argv[argv.index('--parameter-record')+1] = parameter_ref['path']
    require(argv[argv.index('--timeout-sec')+1] == '40' and
            argv[argv.index('--contact-reference-policy')+1] == POLICY, 'qualification policy/budget changed')
    request_refs = {flag:reference(argv[argv.index(flag)+1]) for flag in
                    ('--scene-manifest', '--request', '--collision-request', '--contact-request')}
    res = resources(); cpus = [8, 9]
    require(res['memory']['MemAvailable'] > 6*1024**3 and set(cpus) <= set(res['affinity']),
            'insufficient reviewed qualification resources')
    out = C/'simulation_speed_requalification_r1194'
    if args.operation == 'plan':
        print(json.dumps(dict(operation='plan', output=str(out), source_manifest=manifest_ref,
            parameter_record=parameter_ref, checks=checks_ref, argv=argv, cpus=cpus, resources=res,
            fresh_case_count=7, historical_model_reference_count=31, all_38_fresh=False,
            speed_tracking_component_still_required=True, full_task_entry_authorized=False,
            physics_started=False, ssd_output_written=False), ensure_ascii=False, indent=2))
        return 0
    require(not out.exists(), 'new single-use qualification output required; no retry')
    storage, binding = _storage(out, 'ssd'); out.mkdir()
    (out/'helper.py').write_bytes(Path(__file__).read_bytes())
    review_ref = write_new(out/'historical_control_review.json', review)
    write_new(out/'criteria.json', dict(schema=1, speed_policy=MAIN_ARM_SPEED_2X_POLICY, plan=parameters['simulation_derivation']['plan'],
        parameter_record=parameter_ref, source_manifest=manifest_ref, checks=checks_ref,
        previous_qualification=previous_ref, original_criteria=original_criteria_ref,
        historical_control_review=review_ref, historical_model_control_references=31,
        fresh_physical_cases=4, fresh_protocol_cases=3, fresh_cases_total=7,
        combined_reference_count=38, all_38_fresh=False,
        historical_cases_do_not_qualify_new_speed=True, speed_tracking_component_still_required=True,
        full_task_entry_authorized=False, argv=argv, immutable_request_refs=request_refs,
        cpus=cpus, resources=res, storage_binding=binding, helper=reference(__file__),
        original_prediction_wall_budget_sec=40, outer_resource_budget_sec=300,
        lift_tested=False, hardware_connected=False, automatic_retry=False, automatic_tuning=False))
    storage.validate(out, expected=binding)
    receipt = run_isolated(out/'qualification', args.source_manifest, argv, cpus=cpus, timeout_sec=300)
    write_new(out/'qualification_receipt.json', receipt)
    qpath = out/'qualification/qualification.json'
    q = json.loads(qpath.read_bytes()) if qpath.exists() else {}
    accepted = bool(receipt['passed'] and q.get('qualified') is True and
        [x.get('role') for x in q.get('cases', [])] == ['positive', 'repeat', 'collision_negative', 'contact_negative'] and
        [x.get('role') for x in q.get('protocol_negatives', [])] == ['stale', 'future', 'source_invalid'] and
        q.get('binding', {}).get('parameter_sha256') == parameter_ref['sha256'] and
        q.get('binding', {}).get('contact_reference_policy') == POLICY)
    sealed = False
    if accepted:
        seal = subprocess.run([sys.executable, '-B', '-m', 'simulation_validation.closure_phase',
            'seal', '--run-directory', str(out/'qualification')], capture_output=True, text=True, cwd=W)
        write_new(out/'seal_receipt.json', dict(returncode=seal.returncode, stdout=seal.stdout, stderr=seal.stderr))
        sealed = seal.returncode == 0 and (out/'qualification/accepted_phase_qualification.json').is_file()
    result = dict(accepted=accepted and sealed, speed_policy=MAIN_ARM_SPEED_2X_POLICY, planned_fresh_case_count=7,
        fresh_case_count=len(q.get('cases', []))+len(q.get('protocol_negatives', [])),
        historical_model_reference_count=31,
        combined_reference_count=38, all_38_fresh=False, historical_control_review=review_ref,
        control_results=previous['control_results'], qualification=reference(qpath) if qpath.exists() else None,
        accepted_qualification=reference(out/'qualification/accepted_phase_qualification.json') if sealed else None,
        checks=q.get('checks'), source_manifest=manifest_ref, parameter_record=parameter_ref,
        speed_tracking_component_still_required=True, current_full_worker_qualified=False,
        full_task_success=None, lift_tested=False, hardware_connected=False, automatic_retry=False)
    write_new(out/'results.json', result)
    storage.validate(out, expected=binding)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result['accepted'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
