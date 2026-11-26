"""Validate exact, explicitly declared simulation-only parameter contrasts.

The historical launch stays immutable. This does not create a startup record,
change a service, or authorize any motion. Ordinary evaluators reject derived
records; the separate closure phase must opt into these derived records.
"""
from .evidence import canonical, read_json


MEASURED_POLICY = '/grasp/unknown_require_measured_bilateral_contact'
MAIN_ARM_SPEED_POLICY = 'arm_main_speed_4x_v1'
MAIN_ARM_SPEED_RECORD = 'derived_simulation_only_main_arm_speed_record'
MAIN_ARM_SPEED_2X_POLICY = 'arm_main_speed_2x_v1'
MAIN_ARM_SPEED_CHANGES = (
    ('/robot/strict_execution_velocity_scaling', .2, .8),
    ('/robot/strict_execution_joint_velocity_limits_rad_s/Joint3', .02, .08),
    ('/robot/strict_execution_joint_velocity_limits_rad_s/Joint4', .02, .08),
    ('/robot/strict_execution_joint_velocity_limits_rad_s/Joint6', .02, .08),
)

MAIN_ARM_SPEED_2X_CHANGES = (
    ('/robot/strict_execution_velocity_scaling', .2, .4),
    ('/robot/strict_execution_joint_velocity_limits_rad_s/Joint3', .02, .04),
    ('/robot/strict_execution_joint_velocity_limits_rad_s/Joint4', .02, .04),
    ('/robot/strict_execution_joint_velocity_limits_rad_s/Joint6', .02, .04),
)


def _speed_reference(record):
    if not isinstance(record, dict) or set(record) != {'path', 'sha256'}:
        raise ValueError('speed contrast requires an exact path/SHA256 reference')
    value = read_json(record)
    if not isinstance(value, dict):
        raise ValueError('speed contrast evidence must be a mapping')
    return value


def build_main_arm_speed_record(baseline_record, plan_record):
    """Return new record bytes' data; never write, launch, or grant execution.

    The baseline must be the original measured-only derivative. The new
    record points directly to its historical source, never a general chain.
    """
    baseline = _speed_reference(baseline_record)
    if (not isinstance(baseline.get('simulation_derivation'), dict)
            or baseline['simulation_derivation'].get('record_type') !=
                'derived_simulation_only_parameter_record'):
        raise ValueError('speed baseline must be the exact measured-only derivative')
    source, _ = historical_contract_record(baseline_record, allow_measured_policy_derivation=True)
    original = _speed_reference(source)
    plan = _speed_reference(plan_record)
    policy = plan.get('policy')
    if policy == MAIN_ARM_SPEED_POLICY:
        changes = MAIN_ARM_SPEED_CHANGES
    elif policy == MAIN_ARM_SPEED_2X_POLICY:
        changes = MAIN_ARM_SPEED_2X_CHANGES
    else:
        raise ValueError('undeclared exact main-arm speed policy')
    # Frozen plan spelling separates the joint name with a dot; runtime
    # flattened parameter keys retain their original slash spelling.
    planned_changes = [dict(path=path.replace('_rad_s/Joint', '_rad_s.Joint'),
                            before=before, after=after)
                       for path, before, after in changes]
    required = dict(schema=1, policy=policy, baseline_parameters=baseline_record,
        changes=planned_changes, automatic_retry=False, automatic_tuning=False,
        hardware_connected=False, lift_tested=False, maximum_complete_task_entries=0,
        simulation_parameter_derivative_only=True, speed_candidate_variants=1,
        physical_tracking_component_required_before_fulltask=True)
    if any(key not in plan or canonical(plan[key]) != canonical(value)
           for key, value in required.items()):
        raise ValueError('speed contrast differs from the exact frozen plan')
    previous_plan = None
    if policy == MAIN_ARM_SPEED_2X_POLICY:
        previous_plan = plan.get('previous_speed_plan')
        previous = _speed_reference(previous_plan)
        if (previous.get('policy') != MAIN_ARM_SPEED_POLICY
                or previous.get('authorization') != plan.get('authorization')):
            raise ValueError('2x contrast requires the original 4x plan and identical authorization')
        # Validate the complete old contract against the same measured-only
        # baseline. No arbitrary chain or 2x-to-2x recursion is admitted.
        build_main_arm_speed_record(baseline_record, previous_plan)
    authorization_ref = plan.get('authorization')
    authorization = _speed_reference(authorization_ref)
    if (type(authorization.get('schema')) is not int or authorization['schema'] != 1
            or authorization.get('scope') !=
                'independent simulation only; no production source/configuration or hardware deployment'
            or not isinstance(authorization.get('user_instruction'), str)
            or not authorization['user_instruction'].strip()):
        raise ValueError('speed contrast requires bound simulation-only authorization')
    parameters = original['parameters']
    for path, before, _ in changes:
        if path not in parameters or canonical(parameters[path]) != canonical(before):
            raise ValueError('speed contrast original parameter value differs: '+path)
    expected = dict(original)
    expected['parameters'] = dict(parameters, **{MEASURED_POLICY: True})
    expected['parameters'].update({path: after for path, _, after in changes})
    expected['parameters_uploaded'] = False
    expected['simulation_derivation'] = dict(source=source, record_type=MAIN_ARM_SPEED_RECORD,
        policy=policy, baseline=baseline_record, plan=plan_record,
        authorization=authorization_ref,
        captured_launch_metadata='historical, not a new hardware launch',
        changes=[dict(path='parameters.'+MEASURED_POLICY, before=False, after=True)] +
                [dict(path='parameters.'+path, before=before, after=after)
                 for path, before, after in changes],
        production_configuration_changed=False, upload_performed=False)
    if previous_plan is not None:
        expected['simulation_derivation']['previous_speed_plan'] = previous_plan
    return expected


def historical_contract_record(record, *, allow_measured_policy_derivation=False):
    value = read_json(record)
    if 'simulation_derivation' not in value:
        return record, []
    if allow_measured_policy_derivation is not True:
        raise ValueError('derived policy is limited to the explicit simulation closure phase')
    derivation = value['simulation_derivation']
    if not isinstance(derivation, dict):
        raise ValueError('simulation derivation must be a mapping')
    if derivation.get('record_type') == MAIN_ARM_SPEED_RECORD:
        expected = build_main_arm_speed_record(derivation.get('baseline'), derivation.get('plan'))
        if canonical(value) != canonical(expected):
            raise ValueError('derived record changes more than the declared main-arm speed policy')
        bound = expected['simulation_derivation']
        refs = [record, bound['source'], bound['baseline'], bound['plan'], bound['authorization']]
        if bound['policy'] == MAIN_ARM_SPEED_2X_POLICY:
            refs.append(bound['previous_speed_plan'])
        return bound['source'], refs
    source = derivation.get('source')
    original = read_json(source)
    if 'simulation_derivation' in original:
        raise ValueError('nested parameter derivations are not supported')
    parameters = original.get('parameters', {})
    if parameters.get(MEASURED_POLICY) is not False or '/grasp' in parameters:
        raise ValueError('the original measured-contact policy must be unambiguous and false')
    expected = dict(original)
    expected['parameters'] = dict(parameters, **{MEASURED_POLICY: True})
    expected['parameters_uploaded'] = False
    expected['simulation_derivation'] = dict(
        source=source, record_type='derived_simulation_only_parameter_record',
        captured_launch_metadata='historical, not a new hardware launch',
        changes=[dict(path='parameters.'+MEASURED_POLICY, before=False, after=True)],
        production_configuration_changed=False, upload_performed=False)
    # Typed canonical bytes reject 0/1 masquerading as booleans and hidden
    # changes to physical limits, clocks, launch metadata or nested parameters.
    if canonical(value) != canonical(expected):
        raise ValueError('derived record changes more than the declared stricter measured policy')
    return source, [record, source]
