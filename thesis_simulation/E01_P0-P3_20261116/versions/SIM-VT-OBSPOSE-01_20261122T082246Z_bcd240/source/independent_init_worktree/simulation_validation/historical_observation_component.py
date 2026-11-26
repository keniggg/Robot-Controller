"""Physical tracking of a byte-bound historical observation command.

This diagnoses a recorded movement on a synthetic world. It does not renew an
old plan's authority or claim a new supplemental decision. World geometry is
used only by the independent collision evaluator, never by perception.
"""
import argparse
import json
import math
import os
from pathlib import Path

import numpy as np

from .evidence import checked_path, digest, reference, write_new
from .trajectory_component import (
    ARM, SourceSpline, TrajectoryComponent, hold_point,
    retime_with_source_controller, wire)

KIND = 'historical_observation_controller_component'


def matched_goal(transcript, goal_id):
    goals = [g for g in transcript['goals'] if g['goal_id'] == goal_id]
    if len(goals) != 1:
        raise ValueError('one exact historical GoalID required')
    goal = goals[0]
    results = [r for r in transcript['results'] if r['goal_id'] == goal_id
               and r['goal_stamp_ns'] == goal['goal_stamp_ns']]
    if len(results) != 1 or results[0]['status'] != 3 or results[0]['error_code'] != 0:
        raise ValueError('historical observation action did not complete successfully')
    if results[0]['bag_receive_ns'] <= goal['source_event']['bag_receive_ns']:
        raise ValueError('historical reception order invalid')
    return goal, results[0]


def prepare(args, output):
    from control_msgs.msg import FollowJointTrajectoryActionGoal
    from moveit_msgs.msg import RobotTrajectory
    from tf.transformations import quaternion_matrix
    from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_precheck_gripper
    from alicia_flexible_grasp.robot.observation_path_guard import (
        SerialUrdfFk, FrozenObservationScene, validate_observation_trajectory,
        segment_coefficients)
    transcript = json.loads(args.transcript.read_bytes())
    if (transcript.get('kind') != 'historical_supplemental_controller_transcript'
            or not transcript.get('original_bag_sha256_verified')):
        raise ValueError('verified historical controller transcript required')
    goal, result = matched_goal(transcript, args.goal_id)
    raw = checked_path(goal['message']).read_bytes()
    if reference(goal['message']['path'])['sha256'] != goal['source_event']['payload_sha256']:
        raise ValueError('historical serialized goal differs')
    message = FollowJointTrajectoryActionGoal().deserialize(raw)
    if (message.goal_id.id != goal['goal_id']
            or message.goal_id.stamp.to_nsec() != goal['goal_stamp_ns']
            or message.header.stamp.to_nsec() != goal['source_event']['header_stamp_ns']):
        raise ValueError('historical command identity or timestamp differs')
    command = RobotTrajectory(); command.joint_trajectory = message.goal.trajectory
    if command.joint_trajectory.header.stamp.to_nsec() != 0:
        raise ValueError('absolute historical scheduled starts are not rebased')
    params = json.loads(args.configuration.read_bytes())['parameters']
    scene_data = json.loads(args.initial_scene.read_bytes())
    if not scene_data.get('center_and_visibility_preflight_passed'):
        raise ValueError('private initial scene failed admission')
    initial = scene_data['initial_arm_joint_positions_rad']
    if not np.allclose(initial, command.joint_trajectory.points[0].positions, atol=1e-12, rtol=0.):
        raise ValueError('world initialization differs from the recorded command origin')
    desired = hold_point(initial)
    original_wire = wire(command)
    timed, timing, limits = retime_with_source_controller(command, desired, params)
    if wire(command) != original_wire:
        raise ValueError('source command was modified by derived timing')
    curve = SourceSpline(timed, desired, limits)
    # Retiming must preserve every polynomial's normalized spatial curve.
    points = command.joint_trajectory.points
    times = [p.time_from_start.to_sec() for p in points]
    first = next(i for i, t in enumerate(times) if t > 0.)
    segments = [(desired, points[first], times[first])]
    segments += [(points[i], points[i+1], times[i+1]-times[i]) for i in range(first, len(points)-1)]
    delta = max(float(np.max(np.abs(segment_coefficients(a, b, dt, 6)-part[2])))
                for (a, b, dt), part in zip(segments, curve.segments))
    if delta > 1e-7:
        raise ValueError('retiming changed the recorded continuous path')
    fk = SerialUrdfFk(params['/robot_description'], ARM)
    gripper = contact_precheck_gripper({k.rsplit('/', 1)[1]: v for k, v in params.items()
                                     if k.startswith('/grasp_6d/remote/gripper_geometry/')})
    if not 0. < args.opening_m <= gripper.max_inner_gap_m:
        raise ValueError('opening violates original gripper limit')
    quat = scene_data['private_object_quaternion_wxyz']
    rotation = quaternion_matrix(quat[1:]+quat[:1])[:3, :3]
    world = FrozenObservationScene(plan_id='historical_component_'+goal['goal_id'],
        digest=digest(scene_data), source_ns=goal['source_event']['header_stamp_ns'],
        normal=np.array([0., 0., 1.]), offset=0.,
        center=np.array(scene_data['private_object_position_m']), rotation=rotation,
        size=np.array(scene_data['private_nominal_dimensions_m']))
    geometry = validate_observation_trajectory(timed, world, fk, gripper, args.opening_m,
                                               desired, max_seconds=10.)
    (output/'original_observation.bin').write_bytes(original_wire)
    (output/'retimed_observation.bin').write_bytes(wire(timed))
    cfg = dict(schema=1, kind=KIND, prepared=True, source_execution_authorized=False,
        transcript=reference(args.transcript), historical_goal=goal, historical_action_result=result,
        configuration=reference(args.configuration), historical_configuration=transcript['configuration'],
        private_initial_scene=reference(args.initial_scene), source=reference(Path(__file__)),
        original_trajectory=reference(output/'original_observation.bin'),
        trajectory=reference(output/'retimed_observation.bin'),
        initial_command_rad=list(initial), final_command_rad=curve.final.tolist(), opening_m=args.opening_m,
        robot_description_sha256=fk.model_sha256, original_duration_sec=times[-1], duration_sec=curve.duration,
        joint_velocity_limits_rad_s=limits, source_controller_timing=timing,
        normalized_polynomial_max_delta=delta, velocity_validation=curve.velocity_audit,
        continuous_command_geometry=geometry,
        geometry_scope='independent evaluator of synthetic box and unchanged z=0 support; not historical scene reconstruction or algorithm input',
        settle_before_sec=4., settle_after_sec=4., required_sim_sec=math.ceil((curve.duration+8.)/.002)*.002,
        endpoint_joint_error_rad=params['/robot/strict_execution_controller_sync_tolerance_rad'],
        endpoint_joint_error_source='/robot/strict_execution_controller_sync_tolerance_rad',
        success=None, complete_task_trials=0, hardware_connected=False,
        source_timestamps_preserved=True, current_supplemental_decision_evaluated=False,
        acceptance_scope='recorded observation motion component; no task entry or twin-gate authority')
    write_new(output/'results.json', cfg)
    print(json.dumps({k: cfg[k] for k in ('kind', 'duration_sec', 'required_sim_sec', 'normalized_polynomial_max_delta')}))


class HistoricalObservationComponent(TrajectoryComponent):
    def __init__(self, record, context, initial_scene, duration):
        from moveit_msgs.msg import RobotTrajectory
        self.config = json.loads(Path(record).read_bytes()); cfg = self.config
        if (cfg.get('kind') != KIND or cfg.get('prepared') is not True
                or cfg.get('source_execution_authorized') is not False):
            raise ValueError('prepared non-authorizing historical observation component required')
        for key in ('transcript', 'configuration', 'historical_configuration', 'private_initial_scene',
                    'source', 'original_trajectory', 'trajectory'):
            checked_path(cfg[key])
        if reference(initial_scene) != cfg['private_initial_scene']:
            raise ValueError('historical component world binding differs')
        if not np.allclose(context['targets'][:6], cfg['initial_command_rad'], atol=1e-12, rtol=0.):
            raise ValueError('historical component initial controller state differs')
        if abs(float(context['targets'][7]-context['targets'][6])-cfg['opening_m']) > 1e-12:
            raise ValueError('historical component opening differs')
        if abs(duration-cfg['required_sim_sec']) > .002:
            raise ValueError('historical component horizon differs')
        plan = RobotTrajectory().deserialize(checked_path(cfg['trajectory']).read_bytes())
        self.spline = SourceSpline(plan, hold_point(cfg['initial_command_rad']), cfg['joint_velocity_limits_rad_s'])
        self.phase = 'initialized'; self.velocity = np.zeros(6)

    def command(self, seconds):
        values = super().command(seconds)
        self.phase = {'settle_before_pregrasp': 'settle_before_observation',
                      'pregrasp_motion': 'historical_observation_motion',
                      'pregrasp_hold': 'historical_observation_hold'}[self.phase]
        return values

    def status(self, phase=None):
        phase = phase or self.phase
        return dict(kind=KIND, current_phase=phase, autonomous_grasp_started=False,
            summary='真机记录的补视轨迹／MuJoCo 物理跟踪；本轮未重做补视决策，完整抓取未验收',
            stages=[dict(id='motion', label='历史补视轨迹物理验证',
                         status='running' if phase == 'historical_observation_motion' else
                         'completed' if phase == 'historical_observation_hold' else 'not_started'),
                    dict(id='arrival', label='观察终点稳定检查',
                         status='running' if phase == 'historical_observation_hold' else 'not_started'),
                    dict(id='grasp', label='完整自主补视抓取', status='blocked')],
            blockers=['记录轨迹组件不赋予任务执行权；A 动态孪生资格与闭环仍未通过'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('transcript', 'configuration', 'initial-scene'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--goal-id', required=True)
    parser.add_argument('--opening-m', type=float, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    try:
        prepare(args, output)
    except Exception as exc:
        write_new(output/'preparation_error.json', dict(error=type(exc).__name__, reason=str(exc),
            real_mj_step_calls=0, source_execution_authorized=False))
        raise


if __name__ == '__main__':
    main()
