"""Prepared candidate only: describe by default, explicit plan/build writes new records.

No physics, services, patch application or manifest creation occurs here.
The sole experiment owner may use this after the R1191 original guards pass.
"""
import argparse
import json
from pathlib import Path
import sys
import time

W = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(W))
from simulation_validation.evidence import checked_path, reference, write_new

C = Path('/home/zhuyupei/ssd_data/实验记录/Robot-Controller/maintenance/'
         'simulation_supplement_completion_20261109T041430Z')
PLAN = C/'simulation_speed_plan_r1192'
PARAMETERS = C/'simulation_speed_parameters_r1192'
MANIFEST = C/'source_manifest_r1193.json'
POLICY = 'arm_main_speed_2x_v1'
PREVIOUS = C/'simulation_speed_plan_r1164/criteria.json'
DIAGNOSTIC = C/'speed_clearance_r1191/results.json'


def require(value, reason):
    if not value:
        raise ValueError(reason)


def diagnostic_gate():
    result_ref = reference(DIAGNOSTIC)
    result = json.loads(checked_path(result_ref).read_bytes())
    isolation_ref = reference(DIAGNOSTIC.parent/'isolation_result.json')
    isolation = json.loads(checked_path(isolation_ref).read_bytes())
    source_ref = reference(C/'source_manifest_r1170.json')
    old_plan_ref = reference(C/'speed_clearance_plan_r1190/criteria.json')
    old_plan = json.loads(checked_path(old_plan_ref).read_bytes())
    require(result.get('plan') == old_plan_ref and result.get('source_manifest') == source_ref
            and old_plan.get('source_manifest') == source_ref
            and result.get('physical_steps') == 0 and result.get('complete_task_trials') == 0
            and result.get('execution_authorized') is False and result.get('production_modified') is False
            and isolation.get('passed') is True and isolation.get('returncode') == 0
            and isolation.get('source_manifest_sha256') == source_ref['sha256']
            and not isolation.get('source_changed') and not isolation.get('import_violations')
            and not isolation.get('boundary_attempts'), 'R1191 complete isolated diagnostic required')
    checked_path(result['helper'])
    for item in result['inputs']:
        checked_path(item)
    rows = result.get('variants', [])
    require([(r['variant']['velocity_scaling'],r['variant']['joint346_cap_rad_s']) for r in rows]
            == [(.2,.02),(.4,.04),(.8,.08)], 'R1191 finite three-point identity differs')
    candidate = rows[1]; original_failure = rows[2]
    reproduction = original_failure.get('reproduction', {})
    require(original_failure.get('goal_support', {}).get('ok') is False
            and all(reproduction.get(k) is True for k in
                    ('wire_sha_exact','physical_sha_exact','duration_exact'))
            and reproduction.get('reason_equal') is True
            and reproduction.get('bound_max_abs_error', float('inf')) <= 1e-10
            and reproduction.get('nominal_clearance_abs_error', float('inf')) <= 1e-12
            and reproduction.get('counterexample_clearance_abs_error') is not None
            and reproduction['counterexample_clearance_abs_error'] <= 1e-10,
            'original 4x guard rejection was not reproduced')
    require(candidate.get('goal_support', {}).get('ok') is True
            and isinstance(candidate.get('full_curve_guard'), dict)
            and candidate['full_curve_guard'].get('ok') is True
            and candidate.get('geometry_unchanged') is True
            and candidate.get('source_bias_unchanged') is True
            and candidate.get('native_acceleration_scaling_unchanged') is True,
            '2x candidate has not passed the unchanged goal and complete curve guards')
    return dict(result=result_ref, isolation=isolation_ref, plan=old_plan_ref,
        diagnostic_source_manifest=source_ref, physical_tracking_accepted=False,
        original_guard_passed=True, new_task_or_execution_authority=False)


def new_plan():
    previous_ref = reference(PREVIOUS)
    previous = json.loads(checked_path(previous_ref).read_bytes())
    require(previous.get('policy') == 'arm_main_speed_4x_v1', 'original 4x plan required')
    checked_path(previous['authorization']); checked_path(previous['baseline_parameters'])
    value = dict(previous)
    value.pop('storage_binding', None)
    value.pop('no_uniform_all_stage_4x_claim', None)
    value.update(policy=POLICY, previous_speed_plan=previous_ref,
        changes=[dict(path='/robot/strict_execution_velocity_scaling',before=.2,after=.4)] +
            [dict(path='/robot/strict_execution_joint_velocity_limits_rad_s.'+name,before=.02,after=.04)
             for name in ('Joint3','Joint4','Joint6')],
        diagnostic=diagnostic_gate(), no_uniform_all_stage_2x_claim=True,
        new_duration_sec=None, created_utc_ns=time.time_ns(),
        purpose='one exact 2x simulation main-speed contrast after original stopping/support guards',
        maximum_complete_task_entries=0, automatic_retry=False, automatic_tuning=False,
        physical_tracking_component_required_before_fulltask=True,
        historical_4x_qualification_does_not_qualify_2x=True)
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('describe','plan','build'), nargs='?', default='describe')
    parser.add_argument('--checks-result', type=Path)
    args = parser.parse_args()
    if args.operation == 'describe':
        print(json.dumps(dict(prepared_only=True,plan=str(PLAN),parameters=str(PARAMETERS),
            source_manifest=str(MANIFEST),policy=POLICY,diagnostic_gate=str(DIAGNOSTIC),
            stages=['R1191 original guards pass','write independent plan','apply reviewed patch',
                'freeze new manifest and run isolated targeted checks','build exact derived record',
                'fresh seven-case qualification','fresh 2x actual tracking component'],
            source_changed=False,physics_started=False,ssd_output_written=False),ensure_ascii=False,indent=2))
        return 0
    from simulation_validation.isolation import _storage
    if args.operation == 'plan':
        value = new_plan()
        storage,binding = _storage(PLAN,'ssd'); PLAN.mkdir()
        value['storage_binding'] = binding
        write_new(PLAN/'criteria.json',value)
        (PLAN/'helper.py').write_bytes(Path(__file__).read_bytes())
        storage.validate(PLAN,expected=binding)
        print(json.dumps(reference(PLAN/'criteria.json'),ensure_ascii=False))
        return 0
    require(args.checks_result is not None, 'build requires source-bound targeted checks')
    manifest_ref = reference(MANIFEST); manifest = json.loads(checked_path(manifest_ref).read_bytes())
    for path,sha in manifest['canonical_source_sha256'].items():
        require(reference(path)['sha256'] == sha, 'new source manifest differs: '+path)
    checks_ref = reference(args.checks_result)
    checks = json.loads(checked_path(checks_ref).read_bytes())
    require(checks.get('all_passed') is True and checks.get('source_manifest') == manifest_ref,
            'targeted checks must pass against the exact new manifest')
    plan_ref = reference(PLAN/'criteria.json'); plan = json.loads(checked_path(plan_ref).read_bytes())
    require(plan.get('policy') == POLICY and plan.get('diagnostic') == diagnostic_gate(),
            'frozen new plan/diagnostic changed')
    from simulation_validation.simulation_parameter_record import (
        build_main_arm_speed_record, historical_contract_record)
    record = build_main_arm_speed_record(plan['baseline_parameters'],plan_ref)
    require(record['simulation_derivation']['policy'] == POLICY, '2x candidate implementation unavailable')
    storage,binding = _storage(PARAMETERS,'ssd'); PARAMETERS.mkdir()
    record_ref = write_new(PARAMETERS/'derived_parameters.json',record)
    historical_contract_record(record_ref,allow_measured_policy_derivation=True)
    write_new(PARAMETERS/'receipt.json',dict(parameters=record_ref,checks=checks_ref,
        source_manifest=manifest_ref,plan=plan_ref,storage_binding=binding,
        production_parameters_changed=False,physical_tracking_accepted=False,
        full_task_entry_authorized=False,helper=reference(__file__)))
    storage.validate(PARAMETERS,expected=binding)
    print(json.dumps(record_ref,ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
