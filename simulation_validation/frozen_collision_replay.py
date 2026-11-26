"""Exact-wire diagnostic replay of sealed contact collision receipts.

The default CLI only describes the inputs. Execute exclusively through
simulation_validation.isolation. No planner, service, controller or physics
is started. The first continuous check uses the real monotonic clock and the
unchanged production budget; its exact clock calls are then replayed once.
This proves repeatability of this offline check, not historical timing,
future following, physical collision or grasp success.
"""
import argparse
from copy import deepcopy
import gzip
import hashlib
import json
import os
from pathlib import Path
import time

from .evidence import digest, plain, reference, write_new
from .observation_replay import ClockTranscript


WORKSPACE = Path(__file__).resolve().parents[1]
PRODUCTION = WORKSPACE / 'src/alicia_flexible_grasp_supervisor/src/alicia_flexible_grasp'
SOURCE_PATHS = {
    'contact_sequence_precheck.py': PRODUCTION / 'robot/contact_sequence_precheck.py',
    'observation_path_guard.py': PRODUCTION / 'robot/observation_path_guard.py',
    'finger_cad_separation.py': PRODUCTION / 'robot/finger_cad_separation.py',
    'gripper_geometry.py': PRODUCTION / 'grasp/gripper_geometry.py',
}
CHECKER_OPTIONS = frozenset(('max_checks', 'max_depth', 'max_seconds',
                             'joint_error_bounds_rad', 'scheduled_start_ns'))


def read_receipt(path):
    """Bind both compressed bytes and the producer's content-addressed JSON."""
    path = Path(path).absolute()
    if path.resolve(strict=True) != path or not path.name.endswith('.json.gz'):
        raise ValueError('receipt must be a canonical .json.gz file')
    encoded = path.read_bytes()
    raw = gzip.decompress(encoded)
    object_sha = hashlib.sha256(raw).hexdigest()
    if path.name != object_sha + '.json.gz':
        raise ValueError('receipt content address differs from decompressed bytes')
    receipt = json.loads(raw)
    return receipt, dict(path=str(path), sha256=hashlib.sha256(encoded).hexdigest(),
                         object_sha256=object_sha, compressed_bytes=len(encoded),
                         uncompressed_bytes=len(raw))


def verify_sources(receipt):
    expected = receipt['config']['replay_source_sha256']
    if set(expected) != set(SOURCE_PATHS):
        raise ValueError('receipt lacks the complete original geometry source binding')
    checked = {}
    for name, path in SOURCE_PATHS.items():
        actual = reference(path)
        if actual['sha256'] != expected[name]:
            raise ValueError('frozen production source changed: ' + name)
        checked[name] = actual
    proof = receipt['first_failed_sample'].get('cad_target_projection', {})
    provenance = proof.get('provenance', {})
    assets = {}
    for relative, expected_sha in provenance.get('assets', {}).items():
        path = WORKSPACE / relative
        if path.resolve(strict=True) != path or WORKSPACE not in path.parents:
            raise ValueError('CAD asset path escapes the frozen workspace')
        actual = reference(path)
        if actual['sha256'] != expected_sha:
            raise ValueError('frozen CAD asset changed: ' + relative)
        assets[relative] = actual
    return dict(production=checked, cad_assets=assets)


def restore_point(data):
    import rospy
    from trajectory_msgs.msg import JointTrajectoryPoint
    ns = data.get('time_from_start_ns', 0)
    return JointTrajectoryPoint(**{name: list(data[name]) for name in
        ('positions', 'velocities', 'accelerations', 'effort')},
        time_from_start=rospy.Duration(ns // 10**9, ns % 10**9))


def restore_curve(data):
    """No float timestamp conversion, bias subtraction or derivative invention."""
    import rospy
    from moveit_msgs.msg import RobotTrajectory
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    curve = RobotTrajectory()
    tr = curve.joint_trajectory
    header = data['header']
    ns = header['stamp_ns']
    tr.header.seq = header['seq']
    tr.header.frame_id = header['frame_id']
    tr.header.stamp = rospy.Time(ns // 10**9, ns % 10**9)
    tr.joint_names = list(data['joint_names'])
    tr.points = [restore_point(point) for point in data['points']]
    if wire_digest(curve) != data['wire_sha256']:
        raise ValueError('restored RobotTrajectory is not the original wire payload')
    return curve


def outcome(operation, path_check, error_type):
    """Only a completed full continuous check can verify this geometry path."""
    try:
        report = operation()
    except error_type as exc:
        return plain(dict(completed=True, accepted=False, path_verified=False,
            reason=str(exc), rejection_code=getattr(exc, 'candidate_rejection_code', None),
            sample=getattr(exc, 'contact_replay_sample', None)))
    return plain(dict(completed=True, accepted=True, path_verified=bool(path_check),
                      report=report))


def measured_projection(receipt):
    """Report recorded projections without calling overlap a penetration depth."""
    sample = receipt['first_failed_sample']
    proof = sample.get('cad_target_projection', {})
    axis = proof.get('axis_base')
    result = dict(scope='recorded_axis_projection_only',
                  physical_collision_proven=False, zero_bias_counterfactual=False)
    if not axis or 'finger_projection_m' not in proof:
        return result
    target, finger = proof['target_projection_m'], proof['finger_projection_m']
    result.update(axis_base=axis,
        signed_interval_gap_m=max(target[0]-finger[1], finger[0]-target[1]),
        target_projection_m=target, finger_projection_m=finger,
        gap_is_not_penetration_depth=True)
    values = receipt.get('plan_data', {}).get('poses_xyz_xyzw', ())
    transform = sample.get('T_base_tool0')
    if len(values) > 2 and transform is not None:
        command = [transform[i][3] for i in range(3)]
        goal = values[2][:3]
        result['recorded_command_minus_nominal_goal_axis_m'] = sum(
            axis[i]*(command[i]-goal[i]) for i in range(3))
    following = receipt['following_sample']
    result['recorded_sdk_minus_encoder_rad'] = [a-b for a, b in zip(
        following['sdk_positions_rad'], following['accepted_positions_rad'])]
    return result


def replay_case(receipt, source_ref):
    import numpy as np
    from alicia_flexible_grasp.grasp.gripper_geometry import GripperGeometry
    from alicia_flexible_grasp.robot.contact_replay_receipt import validate_data
    from alicia_flexible_grasp.robot import observation_path_guard as guard
    from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_curve_terminal_collision

    validate_data(receipt)
    before_receipt = digest(receipt)
    sources = verify_sources(receipt)
    curve = restore_curve(receipt['checked_curve'])
    hold = restore_point(receipt['controller_desired'])
    fk = guard.SerialUrdfFk(receipt['model']['xml'], receipt['checked_curve']['joint_names'])
    if fk.model_sha256 != receipt['model']['sha256']:
        raise ValueError('reconstructed FK model differs')
    sample = receipt['first_failed_sample']
    proof = sample.get('cad_target_projection', {})
    if proof.get('provenance'):
        if fk.finger_cad_model is None or fk.finger_cad_model.provenance != proof['provenance']:
            raise ValueError('active/reference CAD union provenance differs')
    scene = guard.FrozenObservationScene(**{key: np.asarray(value, dtype=float)
        if key in ('normal', 'center', 'rotation', 'size') else value
        for key, value in receipt['scene'].items()})
    gripper = GripperGeometry(**receipt['config']['evaluated_gripper'])
    options = deepcopy(receipt['config'].get('checker_options', {}))
    if not set(options) <= CHECKER_OPTIONS:
        raise ValueError('unsupported recorded checker option; no silent omission')
    if not sample.get('available'):
        raise ValueError('receipt lacks a frozen FK comparison sample')
    actual_fk = fk(sample['joint_positions_rad'])
    if not np.array_equal(actual_fk, np.asarray(sample['T_base_tool0'])):
        raise ValueError('frozen failing sample FK is not numerically identical')
    hold_before = plain(receipt['controller_desired'])
    wire_before = guard.wire_digest(curve)
    runs = []
    clock_rows = None
    for mode in ('measured_monotonic', 'replay_measured_offline_clock'):
        clock = ClockTranscript(clock_rows)
        started, cpu = time.monotonic(), time.process_time()
        terminal = outcome(lambda: contact_curve_terminal_collision(
            curve, fk, scene, gripper, receipt['opening_m']), False, guard.ObservationPathError)
        continuous = outcome(lambda: guard.validate_observation_trajectory(
            curve, scene, fk, gripper, receipt['opening_m'], hold,
            clock=clock, **options), True, guard.ObservationPathError)
        clock.finish()
        runs.append(dict(clock_mode=mode, terminal_endpoint_screen=terminal,
            continuous_geometry=continuous, wall_sec=time.monotonic()-started,
            process_cpu_sec=time.process_time()-cpu, clock_call_count=clock.index,
            semantic_sha256=digest(dict(terminal=terminal, continuous=continuous))))
        if clock_rows is None:
            clock_rows = clock.rows
        if (guard.wire_digest(curve) != wire_before or digest(receipt) != before_receipt
                or plain(dict(positions=hold.positions, velocities=hold.velocities,
                    accelerations=hold.accelerations, effort=hold.effort,
                    **({'time_from_start_ns': hold.time_from_start.to_nsec()}
                       if 'time_from_start_ns' in hold_before else {}))) != hold_before):
            raise ValueError('frozen curve, hold or receipt mutated during replay')
    terminal_sample = runs[0]['terminal_endpoint_screen'].get('sample') or {}
    originally_terminal = sample.get('validation_kind') == 'terminal_endpoint_screen'
    terminal_same = (not runs[0]['terminal_endpoint_screen']['accepted']
        and all(terminal_sample.get(key) == sample.get(key) for key in
                ('label', 'body', 'joint_positions_rad', 'T_base_tool0', 'cad_target_projection')))
    repeatable = runs[0]['semantic_sha256'] == runs[1]['semantic_sha256']
    return dict(schema=1, kind='exact_wire_contact_geometry_replay', source=source_ref,
        source_verification=sources, binding=receipt['binding'],
        checked_curve_wire_sha256=wire_before, checked_curve_wire_exact=True,
        model_sha256=fk.model_sha256, original_failure=receipt['failure'],
        original_validation_kind=sample.get('validation_kind', 'not_recorded'),
        original_terminal_only=originally_terminal,
        original_first_collision_along_curve_claimed=sample.get('first_collision_along_curve_claimed'),
        recorded_terminal_reproduced=terminal_same if originally_terminal else None,
        checker_options=options, checker_defaults_unchanged=True,
        measured_projection=measured_projection(receipt), runs=runs,
        offline_clock=dict(historical_clock=False, measured_calls=clock_rows,
                           original_wall_budget_preserved_on_first_run=True),
        exact_offline_repeatability=repeatable,
        replay_verification_passed=repeatable and (terminal_same if originally_terminal else True),
        diagnostic_only=True, execution_authorized=False, future_following_verified=False,
        physical_collision_proven=False, real_grasp_success=False,
        complete_task_success=False, real_mj_step_calls=0,
        missing_scope=['new IK branches', 'whole arm MoveIt collision', 'actual motion',
                       'new following measurement', 'closure', 'lift'])


def bound_output():
    if (os.environ.get('INTEGRATED_SANDBOX') != '1'
            or os.readlink('/proc/self/ns/net') == os.environ.get('INTEGRATED_HOST_NET_NS')):
        raise RuntimeError('private kernel isolation required before algorithm imports')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    binding = json.loads((output/'storage_alias.json').read_bytes())
    stat = output.stat()
    if (output.resolve() != output or binding['host_path'] != str(output)
            or not binding['same_physical_output'] or binding['copy_or_fallback']
            or (stat.st_dev, stat.st_ino) != (binding['device'], binding['inode'])
            or not os.path.samefile(output, binding['isolated_path'])):
        raise RuntimeError('verified experiment output binding changed')
    return output


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--receipt-root', type=Path, required=True,
                        help='sealed contact_replay_receipts root; read only')
    parser.add_argument('--execute', action='store_true')
    args = parser.parse_args(argv)
    paths = sorted(args.receipt_root.resolve(strict=True).glob('sha256/*/*.json.gz'))
    if not 1 <= len(paths) <= 64:
        raise ValueError('expected 1..64 explicitly bounded sealed receipts')
    inputs = [read_receipt(path) for path in paths]
    if len({row['object_sha256'] for _, row in inputs}) != len(inputs):
        raise ValueError('duplicate receipt content in the selected root')
    plan = dict(schema=1, kind='frozen_contact_geometry_replay_plan',
        receipt_root=str(args.receipt_root.resolve()), inputs=[row for _, row in inputs],
        runs_per_receipt=2, stages=['terminal_endpoint_screen', 'continuous_geometry'],
        continuous_clock='measure real monotonic budget, replay those exact calls once',
        thresholds_changed=False, cad_union_changed=False, bias_changed=False,
        hardware_access=False, physics_started=False)
    if not args.execute:
        print(json.dumps(plan, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    output = bound_output()
    write_new(output/'replay_plan.json', plan)
    rows = []
    for receipt, source_ref in inputs:
        try:
            result = replay_case(receipt, source_ref)
        except Exception as exc:
            result = dict(source=source_ref, replay_verification_passed=False,
                error_type=type(exc).__name__, error=str(exc), diagnostic_only=True,
                execution_authorized=False, complete_task_success=False,
                real_grasp_success=False, physical_collision_proven=False)
        ref = write_new(output/(source_ref['object_sha256']+'.replay.json'), result)
        rows.append(dict(source=source_ref, result=ref,
            replay_verification_passed=result['replay_verification_passed']))
    passed = all(row['replay_verification_passed'] for row in rows)
    write_new(output/'results.json', dict(schema=1, cases=rows,
        replay_verification_passed=passed, complete_task_success=False,
        real_grasp_success=False, diagnostic_only=True, real_mj_step_calls=0,
        execution_authorized=False, cpu_affinity=sorted(os.sched_getaffinity(0))))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
