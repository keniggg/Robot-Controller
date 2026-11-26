"""Read-only original lift checks starting at an actual A closure checkpoint.

The production lift enable flag, task authority and gates are not changed.
This diagnostic preserves both source occupancy hypotheses and fails closed
if the isolated native transport cannot represent a required MoveIt request.
"""
import argparse
from copy import deepcopy
import json
import os
from pathlib import Path
import time

import numpy as np

from .evidence import reference, write_new
from .trajectory_component import ARM, checked, hold_point, wire, SourceSpline


def probe(args, output):
    import rospy
    from sensor_msgs.msg import JointState
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest
    from alicia_flexible_grasp.robot.observation_path_guard import (
        SerialUrdfFk, analyze_observation_trajectory_velocity)
    from alicia_flexible_grasp.robot.lift_path_continuity import (
        derive_lift_path, validate_lift_pair)
    from alicia_flexible_grasp.robot.lift_linear_gateway import LiftLinearCompensationGateway
    from alicia_flexible_grasp.robot.lift_moveit_adapter import ClosedLiftMoveItAdapter
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    from alicia_flexible_grasp.grasp.rich_plan_integrity import pose_values
    from .native_commander import NativeCommander, trajectory, matrix
    from .inprocess_transport import InProcessTransport

    baseline = json.loads(args.baseline.read_bytes())
    if (baseline['termination'] != 'completed' or
            not baseline.get('trajectory_component', {}).get('contact_close_success')):
        raise ValueError('actual completed opposed-contact closure required')
    physical_config = json.loads(checked(baseline['configuration']).read_bytes())
    stage_config = json.loads(checked(physical_config['motion_stage']).read_bytes())
    prep_ref = stage_config['source_preparation']
    prep = json.loads(checked(prep_ref).read_bytes())
    request = CheckContactSequenceRequest().deserialize(checked(prep['source_request']).read_bytes())
    parameters_path = checked(prep['configuration'])
    params = json.loads(parameters_path.read_bytes())['parameters']
    contact = json.loads(args.contact_probe.read_bytes())
    if contact['source_preparation'] != prep_ref or contact['status'] != 'qualified_planning_component':
        raise ValueError('original contact query/source identity mismatch')
    snapshot_path = args.baseline.parent.parent / 'latest.json'
    snapshot = json.loads(snapshot_path.read_bytes())
    if snapshot['run_id'] != baseline['run_id'] or snapshot['mode'] != 'finished_mj_step':
        raise ValueError('actual closed checkpoint identity mismatch')
    source_ns = snapshot['producer_utc_ns']
    measured = baseline['observed']['last']
    actual, sdk = measured['joint_qpos'][:6], measured['ctrl'][:6]
    gap = measured['joint_qpos'][7] - measured['joint_qpos'][6]
    fk = SerialUrdfFk(params['/robot_description'], ARM)
    sample = dict(model_sha256=fk.model_sha256, joint_names=list(ARM),
        accepted_positions_rad=actual, sdk_positions_rad=sdk,
        accepted_opening_m=gap, epoch_ns=baseline['started_utc_ns'],
        accepted_stamp_ns=source_ns, sdk_stamp_ns=source_ns)
    query = deepcopy(contact['original_query'])
    query.update(start=actual, right_finger_position_m=gap/2.,
                 waypoints=[matrix(request.plan.poses[3])])
    geometry = {k.rsplit('/', 1)[1]: v for k, v in params.items()
                if k.startswith('/grasp_6d/remote/gripper_geometry/')}
    gripper = LiftLinearCompensationGateway._lift_gripper({'geometry': geometry})
    goal = pose_values(request.plan.poses[3])
    result = dict(schema=1, kind='actual_close_lift_planning_component',
        baseline=reference(args.baseline), checkpoint=reference(snapshot_path),
        source_preparation=prep_ref, original_contact_probe=reference(args.contact_probe),
        configuration=reference(parameters_path), native_build=reference(args.native_build),
        source=reference(Path(__file__)), measured_sample=sample,
        source_plan_stamp_ns=int(request.plan.header.stamp.to_nsec()),
        endpoint_source_utc_ns=source_ns, endpoint_simulation_time_sec=snapshot['simulation_time_sec'],
        source_query=query, source_visual_goal=goal,
        original_production_lift_enabled=params.get('/grasp/unknown_lift_after_close'),
        production_lift_flag_modified=False, missing_tool_body_models=['camera', 'mount'],
        stages=[], physical_steps=0, execution_authorized=False,
        full_task_trials=0, grasp_success=None, lift_success=None, hardware_connected=False)
    write_new(output/'configuration_criteria.json', dict(**result,
        criteria='original lift path derivation, continuous dual-occupancy geometry and complete robot FCL request hypotheses',
        physical_values_modified=False, object_truth_passed=False, maximum_wall_sec=45.))
    bus = InProcessTransport(params, source_ns).install()
    native = None
    stage = 'source_lift_segment_length'
    started = time.monotonic()
    try:
        if np.linalg.norm(fk(actual)[:3, 3]-np.asarray(goal[:3])) > .08:
            raise ValueError('LIFT_CARTESIAN_SEGMENT_TOO_LONG')
        result['stages'].append(dict(stage=stage, passed=True))
        native = NativeCommander(bus, args.native_build, parameters_path,
                                 output/'native_moveit', 20261105)
        feedback = JointState()
        feedback.name = list(ARM)+['right_finger']
        feedback.position = list(actual)+[gap]
        feedback.velocity = list(measured['joint_qvel'][:6])+[
            measured['joint_qvel'][7]-measured['joint_qvel'][6]]
        feedback.header.stamp = rospy.Time(source_ns//1000000000, source_ns%1000000000)
        native.on_feedback(feedback)
        stage = 'native_cartesian_lift'
        solved = native.native.query(query, timeout=8.)
        result['native_cartesian'] = {k: v for k, v in solved.items() if k != 'points'}
        if not solved.get('solved') or solved.get('fraction') != 1.:
            raise ValueError('INCOMPLETE_NATIVE_CARTESIAN_LIFT')
        result['stages'].append(dict(stage=stage, passed=True))
        nominal = trajectory(solved, bus)
        stage = 'source_lift_bias_derivation'
        command, frozen, derivation = derive_lift_path(nominal, request.plan, fk, sample, gap)
        result['derivation'] = derivation
        result['stages'].append(dict(stage=stage, passed=True))
        stage = 'source_continuous_velocity'
        limits = prep['joint_velocity_limits_rad_s']
        factor = max(analyze_observation_trajectory_velocity(curve, hold_point(held), limits)
                     ['required_time_scale'] for curve, held in ((nominal, actual), (command, sdk))) * (1.+1e-6)
        nominal, error = MoveItPlanner._stretch_trajectory_timing(nominal, factor)
        if error:
            raise ValueError(error)
        command, frozen, derivation = derive_lift_path(nominal, request.plan, fk, sample, gap)
        for name, curve, held in (('nominal', nominal, actual), ('command', command, sdk)):
            spline = SourceSpline(curve, hold_point(held), limits)
            path = output/(name+'_retimed.bin')
            path.write_bytes(wire(curve))
            result[name] = dict(trajectory=reference(path), duration_sec=spline.duration,
                velocity=spline.velocity_audit, timing_scale=factor)
        result['stages'].append(dict(stage=stage, passed=True))
        stage = 'source_continuous_dual_occupancy'
        result['geometry'] = validate_lift_pair(nominal, command, request.plan, frozen,
                                                fk, sample, gap, gripper)
        result['stages'].append(dict(stage=stage, passed=True))
        stage = 'source_whole_arm_dual_occupancy_fcl'
        adapter = ClosedLiftMoveItAdapter(params['/robot_description'], native.validity, native.scene)
        result['whole_arm'] = adapter(nominal=nominal, shifted=command, frozen=frozen,
            start_state=native.get_current_state(), sdk_hold=hold_point(sdk), bodies=(), gripper=gripper,
            constraints=params['/alicia_controller/constraints'],
            stop_duration=params['/alicia_controller/stop_trajectory_duration'])
        result['stages'].append(dict(stage=stage, passed=True))
        result.update(status='qualified_planning_component', first_failure_stage=None)
    except Exception as exc:
        result.update(status='rejected', first_failure_stage=stage,
                      failure_type=type(exc).__name__, failure=str(exc))
    finally:
        if native:
            native.close()
        bus.close()
        result['wall_sec'] = time.monotonic()-started
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True)
    parser.add_argument('--contact-probe', type=Path, required=True)
    parser.add_argument('--native-build', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    try:
        result = probe(args, output)
        write_new(output/'results.json', result)
        print(json.dumps({k: result.get(k) for k in ('status', 'first_failure_stage', 'failure', 'stages', 'wall_sec')}, ensure_ascii=False))
    except BaseException as exc:
        write_new(output/'failure.json', dict(type=type(exc).__name__, message=str(exc),
                                            physical_steps=0, hardware_connected=False))
        raise


if __name__ == '__main__':
    main()
