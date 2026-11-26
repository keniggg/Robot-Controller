"""Finite historical-input checks for the next run's generic ARM cross-check.

No runtime imports, physical replay or services. Historical source1506 fixture
keeps its original identity; the isolated test manifest is independently bound.
"""
import argparse
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from arm_owner_steps import EvidenceError, need, validate_owner_evidence, verify_arm_owner_steps

CASE_IDS = ['actual_null_graph', 'explicit_zero_vector', 'missing_velocity_key', 'empty_velocity', 'nonzero_velocity', 'bool_velocity', 'nonfinite_ctrl', 'changed_ctrl', 'coherent_ctrl_change', 'noncontiguous_steps', 'run_identity_mismatch', 'model_identity_mismatch', 'cycle_mismatch', 'component_mode_null', 'graph_parameters_absent', 'source_binding_changed', 'arm_original_predicate_changed', 'arm_deadline_invalid', 'duplicate_suppressed_step', 'retained_receipt_missing', 'retained_receipt_duplicate', 'retained_sdk_words_changed', 'retained_motion_intent', 'intervening_same_word_commit', 'receipt_order_conflict', 'zero_suppressed', 'zero_suppressed_count_mismatch']


def previous_mutation(fixture, name):
    data = deepcopy(fixture)
    pair = data['physical_pairs'][0]
    measurement = pair['current']['measurement']
    lifecycle = data['lifecycle_reports'][0]['record']
    retained_stamp = lifecycle['retained_write_stamp_ns']
    index = next(i for i, c in enumerate(data['actual_commits']) if c['record']['stamp_ns'] == retained_stamp)
    receipt = data['actual_commits'][index]['record']
    if name == 'actual_null_graph':
        return data, None
    if name == 'explicit_zero_vector':
        measurement['commanded_velocity_rad_s'] = [0.] * 8
        return data, None
    if name == 'missing_velocity_key':
        del measurement['commanded_velocity_rad_s']
        return data, 'commanded velocity key missing'
    if name == 'empty_velocity':
        measurement['commanded_velocity_rad_s'] = []
        return data, 'vector dimension'
    if name == 'nonzero_velocity':
        measurement['commanded_velocity_rad_s'] = [0.] * 7 + [.000001]
        return data, 'nonzero commanded velocity'
    if name == 'bool_velocity':
        measurement['commanded_velocity_rad_s'] = [False] * 8
        return data, 'finite non-bool numbers required'
    if name == 'nonfinite_ctrl':
        measurement['ctrl'][0] = float('nan')
        return data, 'finite non-bool numbers required'
    if name == 'changed_ctrl':
        measurement['ctrl'][0] += .000001
        return data, 'actual control changed'
    if name == 'coherent_ctrl_change':
        measurement['ctrl'][0] += .000001
        pair['previous']['measurement']['ctrl'][0] += .000001
        return data, 'retained SDK value/words'
    if name == 'noncontiguous_steps':
        pair['previous']['real_mj_step_calls'] -= 1
        return data, 'physical steps not contiguous'
    if name == 'run_identity_mismatch':
        pair['previous']['run_id'] += '-different'
        return data, 'physical run/model/cycle identity'
    if name == 'model_identity_mismatch':
        pair['previous']['model_sha256'] = '0' * 64
        return data, 'physical run/model/cycle identity'
    if name == 'cycle_mismatch':
        pair['previous']['cycle'] += 1
        return data, 'physical run/model/cycle identity'
    if name == 'component_mode_null':
        data['configuration']['trajectory_component'] = {'path': 'component', 'sha256': '0' * 64}
        return data, 'graph-only component mode required'
    if name == 'graph_parameters_absent':
        data['configuration']['production_graph_config'] = None
        return data, 'graph parameters/mode binding'
    if name == 'source_binding_changed':
        data['source_references']['graph_process']['sha256'] = '0' * 64
        return data, 'source binding: graph_process'
    if name == 'arm_original_predicate_changed':
        lifecycle['native_arm_predicates_changed'] = True
        return data, 'ARM lifecycle changed'
    if name == 'arm_deadline_invalid':
        lifecycle['exit_source_ns'] = lifecycle['deadline_ns']
        return data, 'ARM fixed time bounds'
    if name == 'duplicate_suppressed_step':
        lifecycle['suppressed'].append(deepcopy(lifecycle['suppressed'][0]))
        data['original_review']['arm_write_barrier']['reports'][0]['suppressed'] += 1
        return data, 'suppressed step duplicate/invalid'
    if name == 'retained_receipt_missing':
        del data['actual_commits'][index]
        return data, 'retained SDK receipt not unique'
    if name == 'retained_receipt_duplicate':
        data['actual_commits'].insert(index, deepcopy(data['actual_commits'][index]))
        return data, 'SDK commit order/duplicate'
    if name == 'retained_sdk_words_changed':
        receipt['sdk_position_words'][0] += 1
        return data, 'retained SDK value/words'
    if name == 'retained_motion_intent':
        receipt['motion_intent'] = True
        return data, 'retained SDK commit mode/motion'
    if name == 'intervening_same_word_commit':
        extra = deepcopy(data['actual_commits'][index])
        extra['record']['next_real_step'] = pair['current']['real_mj_step_calls']
        extra['record']['stamp_ns'] = lifecycle['suppressed'][0]['source_ns']
        data['actual_commits'].insert(index + 1, extra)
        return data, 'intervening SDK commit'
    if name == 'receipt_order_conflict':
        data['actual_commits'][index + 1]['record']['next_real_step'] = receipt['next_real_step']
        return data, 'SDK commit order/duplicate'
    raise AssertionError('unknown finite case')


def mutated(fixture, name):
    if name not in ('zero_suppressed', 'zero_suppressed_count_mismatch'):
        return previous_mutation(fixture, name)
    data = deepcopy(fixture)
    for wrapped, prior in zip(data['lifecycle_reports'], data['checked_arm_reports']):
        wrapped['record']['suppressed'] = []
        prior['suppressed'] = 0
    data['suppressed_steps'] = []
    data['execution_status']['arm_optional_commits_suppressed'] = 0
    # Prove the vacuous case does not demand samples that cannot exist.
    for key in ('physical_pairs', 'actual_commits', 'source_references', 'configuration'):
        del data[key]
    if name == 'zero_suppressed_count_mismatch':
        data['execution_status']['arm_optional_commits_suppressed'] = 1
        return data, 'suppressed count'
    return data, None


def ref(path):
    return dict(path=str(path.resolve()), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--plan', type=Path, required=True)
    args = parser.parse_args()
    need(os.environ.get('INTEGRATED_SANDBOX') == '1', 'kernel isolation required')
    plan = json.loads(args.plan.read_bytes())
    output = Path(plan['checks_output'])
    need(output.parent.resolve() == Path(os.environ['SIMULATION_VALIDATION_OUTPUT']).resolve()
         == Path(os.environ['INTEGRATED_WORKER_DIR']).resolve(), 'test output differs from isolated root')
    need(plan['expected_check_ids'] == CASE_IDS, 'predeclared exact cases changed')
    expected_sources = {str(Path(__file__).resolve()), str(Path(__file__).resolve().with_name('arm_owner_steps.py'))}
    need({s['path'] for s in plan['helper_sources']} == expected_sources, 'test source inventory changed')
    for source in plan['helper_sources']:
        need(ref(Path(source['path'])) == source, 'prepared helper source changed')
    fixture_path = Path(plan['fixture']['path'])
    need(ref(fixture_path) == plan['fixture'], 'historical actual fixture changed')
    fixture = json.loads(fixture_path.read_bytes())
    fixture['checked_arm_reports'] = fixture['original_review']['arm_write_barrier']['reports']
    fixture['suppressed_steps'] = sorted({entry['next_real_step'] for report in fixture['lifecycle_reports']
                                        for entry in report['record']['suppressed']})
    began = time.monotonic()
    results = []
    for name in CASE_IDS:
        data, rejection = mutated(fixture, name)
        error, accepted, wrapper_exercised = None, None, False
        try:
            accepted = validate_owner_evidence(data)
            passed = rejection is None
            if name == 'actual_null_graph':
                physical = Path(data['configuration']['model']['path']).parent.parent
                wrapper_exercised = True
                actual = verify_arm_owner_steps(physical, physical / 'production_graph', data['manifest'],
                    data['configuration'], data['graph_configuration'], data['execution_configuration'],
                    data['arm_configuration'], data['execution_status'], data['checked_arm_reports'],
                    set(data['suppressed_steps']))
                passed = passed and all(actual[key] == value for key, value in accepted.items())
            if name == 'zero_suppressed':
                passed = passed and accepted['suppressed_count'] == 0 and accepted['physical_crosscheck_exercised'] is False
        except EvidenceError as exc:
            error = str(exc)
            passed = rejection is not None and rejection in error
        except Exception as exc:
            error = type(exc).__name__ + ': ' + str(exc)
            passed = False
        results.append(dict(id=name, passed=passed, expected_rejection=rejection, actual_error=error,
            actual_read_only_wrapper_exercised=wrapper_exercised,
            evidence='retained actual fixture' if name == 'actual_null_graph' else 'constructed change to actual fixture'))
    result = dict(schema=1, kind='reusable_ARM_owner_step_checks', plan=ref(args.plan), fixture=plan['fixture'],
        fixture_source_manifest=fixture['manifest_ref'], fixture_source_relabelled=False,
        test_source_manifest=ref(Path(os.environ['INTEGRATED_SOURCE_MANIFEST'])),
        helper_sources=plan['helper_sources'], case_ids=CASE_IDS, cases=results,
        total_cases=len(results), skipped=0, all_passed=all(r['passed'] for r in results),
        wall_sec=time.monotonic()-began, physical_steps=0, runtime_or_algorithm_replayed=False,
        kernel_isolation_requested=True, isolation_acceptance_requires_parent_receipt=True,
        historical_actual_positive_is_not_new_task_acceptance=True)
    with output.open('x', encoding='utf-8') as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2, sort_keys=True)
        stream.write('\n')
    print(json.dumps(dict(output=str(output), passed=sum(r['passed'] for r in results), total=len(results))))
    return 0 if result['all_passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
