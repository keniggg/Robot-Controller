"""Frozen source-planned trajectory component, never a task-gateway permission.

Reconstruct a successful read-only precheck's command by its wire digest. Use
the production Noetic spline, timing stretch and continuous geometry/velocity
validators. The consumer returns servo references only; it cannot write qpos.
"""
import argparse
from bisect import bisect_right
import io
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .evidence import reference, write_new

ARM = tuple('Joint%d' % i for i in range(1, 7))


def checked(item):
    path = Path(item['path'])
    if reference(path)['sha256'] != item['sha256']:
        raise ValueError('trajectory input identity changed: ' + str(path))
    return path


def wire(message):
    buffer = io.BytesIO(); message.serialize(buffer)
    return buffer.getvalue()


def hold_point(positions):
    from trajectory_msgs.msg import JointTrajectoryPoint
    return JointTrajectoryPoint(positions=list(positions), velocities=[0.] * 6, accelerations=[0.] * 6)


class SourceSpline:
    """Evaluate the exact production segments, including the dropped t=0 point."""
    def __init__(self, plan, desired, limits, *, scheduled_start_ns=None):
        from alicia_flexible_grasp.robot.observation_path_guard import (
            validate_observation_trajectory_velocity, segment_coefficients)
        if tuple(plan.joint_trajectory.joint_names) != ARM:
            raise ValueError('canonical arm joint order required')
        self.velocity_audit = validate_observation_trajectory_velocity(plan, desired, limits,
            scheduled_start_ns=scheduled_start_ns)
        points = plan.joint_trajectory.points
        times = [p.time_from_start.to_sec() for p in points]
        first = next(i for i, value in enumerate(times) if value > 0.)
        self.segments = [(0., times[first], segment_coefficients(desired, points[first], times[first], 6))]
        self.segments.extend((times[i], times[i+1], segment_coefficients(points[i], points[i+1], times[i+1]-times[i], 6))
                             for i in range(first, len(points)-1))
        self.segment_ends = tuple(hi for _,hi,_ in self.segments)
        self.initial = np.array(desired.positions, float)
        self.final = np.array(points[-1].positions, float)
        self.duration = times[-1]

    def sample(self, seconds):
        from alicia_flexible_grasp.robot.observation_path_guard import _polynomial
        if not math.isfinite(seconds) or seconds < 0.:
            raise ValueError('nonnegative finite spline time required')
        if seconds >= self.duration:
            return self.final.copy(), np.zeros(6)
        lo, hi, coefficients = self.segments[bisect_right(self.segment_ends, seconds)]
        s = (seconds-lo)/(hi-lo)
        return (_polynomial(coefficients, s),
                _polynomial(coefficients[:, 1:]*np.arange(1, 6), s)/(hi-lo))


def select_command(queries, response):
    """The accepted response selects the path; log order/candidate number do not."""
    from .native_commander import trajectory
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    import rospy
    evidence = json.loads(response.evidence_json)
    if not response.success or not evidence.get('success') or evidence.get('execution_authorized') is not False:
        raise ValueError('successful read-only candidate precheck required')
    wanted = evidence['held_pregrasp_selection']['full_path']['command']['trajectory_sha256']
    found = []
    with Path(queries).open() as stream:
        for line in stream:
            row = json.loads(line); result = row.get('result', {})
            if not result.get('points'):
                continue
            candidate = trajectory(result, SimpleNamespace(rospy=rospy))
            if wire_digest(candidate) == wanted:
                found.append((candidate, row['sequence']))
    if not found:
        raise ValueError('accepted command missing from native planner records')
    if any(wire(item[0]) != wire(found[0][0]) for item in found):
        raise ValueError('ambiguous accepted trajectory bytes')
    return found[0][0], evidence, [item[1] for item in found]


def retime_with_source_controller(command, desired, params):
    """Invoke the original timing method without constructing a ROS planner.

    This detached shell has no transport, robot or execution callback. The
    optional original stopping-derivative contract is also required for this
    component; its use does not assert that a live task enabled that option.
    """
    from alicia_flexible_grasp.robot.moveit_planner import MoveItPlanner
    planner = MoveItPlanner.__new__(MoveItPlanner)
    planner.controller_reference_guard_required = True
    planner.observation_tracking_contract_required = True
    planner.strict_execution_max_joint_velocity_rad_s = params['/robot/strict_execution_max_joint_velocity_rad_s']
    prefix = '/robot/strict_execution_joint_velocity_limits_rad_s/'
    planner.strict_execution_joint_velocity_limits_rad_s = {
        key[len(prefix):]: value for key, value in params.items() if key.startswith(prefix)}
    limits = planner._controller_reference_velocity_limits(command.joint_trajectory.joint_names)
    from .exact_bound_cache import exact_derivative_bound_cache
    with exact_derivative_bound_cache(prewarm=True) as cache:
        timed, evidence, error = planner._prepare_controller_reference_timing(command, bound_reference=desired)
    if timed is None or evidence is None or error:
        raise ValueError('original controller timing rejected component: '+error)
    audit=dict(planner._last_controller_reference_audit, exact_bound_cache=dict(cache))
    return timed, audit, limits


def prepare(args, output):
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest, CheckContactSequenceResponse
    from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_precheck_gripper
    from alicia_flexible_grasp.robot.observation_path_guard import (
        SerialUrdfFk, FrozenObservationScene, validate_observation_trajectory,
        analyze_observation_trajectory_velocity, wire_digest)
    response = CheckContactSequenceResponse().deserialize(args.response.read_bytes())
    request = CheckContactSequenceRequest().deserialize(args.request.read_bytes())
    command, evidence, sequences = select_command(args.queries, response)
    if evidence['plan_id'] != request.plan.plan_id:
        raise ValueError('precheck request/response plan identity differs')
    params = json.loads(args.configuration.read_bytes())['parameters']
    fk = SerialUrdfFk(params['/robot_description'], ARM)
    if fk.model_sha256 != evidence['model_sha256']:
        raise ValueError('source robot model changed')
    initial = json.loads(args.initial_scene.read_bytes())['initial_arm_joint_positions_rad']
    if not np.allclose(initial, command.joint_trajectory.points[0].positions, atol=1e-12, rtol=0.):
        raise ValueError('scene initialization does not match command start')
    geometry = {key.rsplit('/', 1)[1]: value for key, value in params.items()
                if key.startswith('/grasp_6d/remote/gripper_geometry/')}
    gripper = contact_precheck_gripper(geometry)
    if not 0. < args.opening_m <= gripper.max_inner_gap_m:
        raise ValueError('opening violates existing physical cap')
    scene = FrozenObservationScene.from_contact_plan(request.plan)
    desired = hold_point(initial)
    timed, timing_audit, limits = retime_with_source_controller(command, desired, params)
    advice = analyze_observation_trajectory_velocity(command, desired, limits)
    scale = timing_audit['applied_time_scale']
    spline = SourceSpline(timed, desired, limits)
    from alicia_flexible_grasp.robot.observation_path_guard import segment_coefficients
    old_points = command.joint_trajectory.points
    old_times = [p.time_from_start.to_sec() for p in old_points]
    first = next(i for i, t in enumerate(old_times) if t > 0.)
    original = [(desired, old_points[first], old_times[first])]
    original += [(old_points[i], old_points[i+1], old_times[i+1]-old_times[i]) for i in range(first, len(old_points)-1)]
    difference = max(float(np.max(np.abs(segment_coefficients(a, b, dt, 6)-part[2])))
                     for (a, b, dt), part in zip(original, spline.segments))
    if difference > 1e-7:
        raise ValueError('retiming changed normalized spline geometry')
    # Recheck this exact curve at the experimental opening. The earlier 50mm
    # candidate proof is preserved but cannot certify the current 45mm scene.
    geometry_audit = validate_observation_trajectory(timed, scene, fk, gripper, args.opening_m,
                                                   desired, max_seconds=10.)
    (output/'source_pregrasp.bin').write_bytes(wire(command))
    (output/'retimed_pregrasp.bin').write_bytes(wire(timed))
    result = dict(schema=1,kind='source_pregrasp_controller_component',prepared=True,
        source_request=reference(args.request),source_response=reference(args.response),
        source_queries=reference(args.queries),configuration=reference(args.configuration),
        private_initial_scene=reference(args.initial_scene),original_trajectory=reference(output/'source_pregrasp.bin'),
        trajectory=reference(output/'retimed_pregrasp.bin'),robot_description_sha256=fk.model_sha256,
        accepted_source_trajectory_sha256=wire_digest(command),matched_query_sequences=sequences,
        original_source_stamp_ns=int(request.plan.header.stamp.to_nsec()),
        source_precheck_scope=evidence['scope'],source_execution_authorized=False,
        initial_command_rad=list(initial),final_command_rad=spline.final.tolist(),opening_m=args.opening_m,
        original_candidate_opening_m=evidence['opening_m'],joint_velocity_limits_rad_s=limits,
        timing_scale=scale,original_duration_sec=old_times[-1],duration_sec=spline.duration,
        normalized_polynomial_max_delta=difference,velocity_advice=advice,velocity_validation=spline.velocity_audit,
        source_controller_timing=timing_audit,component_requires_original_stopping_derivative_contract=True,
        continuous_command_geometry=geometry_audit,
        settle_before_sec=4.,settle_after_sec=4.,required_sim_sec=math.ceil((spline.duration+8.)/.002)*.002,
        endpoint_joint_error_rad=params['/robot/strict_execution_controller_sync_tolerance_rad'],
        endpoint_joint_error_source='/robot/strict_execution_controller_sync_tolerance_rad',
        acceptance_scope='virtual servo component only; no production task entry or dynamic-twin gate permission',
        success=None,grasp_trials=0,complete_task_trials=0,hardware_connected=False,
        source=reference(Path(__file__)))
    write_new(output/'results.json',result)
    print(json.dumps({k:result[k] for k in ('prepared','duration_sec','required_sim_sec','joint_velocity_limits_rad_s','trajectory')},ensure_ascii=False))


class TrajectoryComponent:
    def __init__(self, record, context, initial_scene, duration):
        from moveit_msgs.msg import RobotTrajectory
        self.record = Path(record); self.config = json.loads(self.record.read_text())
        cfg = self.config
        if cfg.get('kind') != 'source_pregrasp_controller_component' or cfg.get('prepared') is not True:
            raise ValueError('prepared source trajectory component required')
        for key in ('source_request','source_response','source_queries','configuration','private_initial_scene',
                    'original_trajectory','trajectory','source'):
            checked(cfg[key])
        if reference(initial_scene) != cfg['private_initial_scene']:
            raise ValueError('trajectory world initialization differs')
        if not np.allclose(context['targets'][:6],cfg['initial_command_rad'],atol=1e-12,rtol=0.):
            raise ValueError('trajectory desired-hold baseline differs')
        if abs(float(context['targets'][7]-context['targets'][6])-cfg['opening_m'])>1e-12:
            raise ValueError('trajectory opening differs from revalidated curve')
        if duration+1e-9<cfg['required_sim_sec']:
            raise ValueError('budget insufficient for complete trajectory and terminal hold')
        plan=RobotTrajectory().deserialize(checked(cfg['trajectory']).read_bytes())
        self.spline=SourceSpline(plan,hold_point(cfg['initial_command_rad']),cfg['joint_velocity_limits_rad_s'])
        self.phase='initialized'
        self.velocity=np.zeros(6)

    def command(self, sim_time):
        cfg=self.config; elapsed=sim_time-cfg['settle_before_sec']
        if elapsed<0.:
            self.phase='settle_before_pregrasp';self.velocity=np.zeros(6)
            return self.spline.initial.copy()
        self.phase='pregrasp_motion' if elapsed<self.spline.duration else 'pregrasp_hold'
        values,self.velocity=self.spline.sample(elapsed)
        if any(abs(v)>cfg['joint_velocity_limits_rad_s'][n]+1e-12 for n,v in zip(ARM,self.velocity)):
            raise RuntimeError('COMMAND_SPLINE_SPEED_LIMIT')
        return values

    def status(self, phase=None):
        phase=phase or self.phase
        return dict(kind='source_pregrasp_controller_component',current_phase=phase,autonomous_grasp_started=False,
            summary='原程序预抓取轨迹的真实动力学跟踪测试；完整自主抓取尚未执行',
            stages=[dict(id='prepare',label='冻结轨迹与连续检查',status='completed'),
                    dict(id='motion',label='预抓取真实物理运动',status=('running' if phase=='pregrasp_motion' else 'completed' if phase=='pregrasp_hold' else 'not_started')),
                    dict(id='hold',label='终点稳定和误差测量',status='running' if phase=='pregrasp_hold' else 'not_started'),
                    dict(id='close',label='完整任务／夹持／抬升',status='blocked')],
            blockers=['此组件不替代完整生产状态机和 A 动态孪生门控；轨迹来源为记录的感知与规划结果'])

    def evaluate(self, measurement, termination, simulated):
        if measurement is None:
            return dict(passed=False,termination=termination,endpoint_joint_error_rad=None)
        from alicia_flexible_grasp.robot.observation_path_guard import SerialUrdfFk
        params=json.loads(checked(self.config['configuration']).read_text())['parameters']
        fk=SerialUrdfFk(params['/robot_description'],ARM)
        actual=np.array(measurement['joint_qpos'][:6]);error=float(np.max(np.abs(actual-self.spline.final)))
        measured=fk(actual);desired=fk(self.spline.final)
        angle=math.acos(float(np.clip((np.trace(measured[:3,:3].T@desired[:3,:3])-1.)/2.,-1.,1.)))
        speed=max(abs(v) for v in measurement['joint_qvel'][:6])
        return dict(passed=bool(termination=='completed' and simulated+1e-9>=self.config['required_sim_sec']
            and error<=self.config['endpoint_joint_error_rad'] and speed<=.01),termination=termination,
            endpoint_joint_error_rad=error,endpoint_joint_error_limit_rad=self.config['endpoint_joint_error_rad'],
            endpoint_speed_rad_s=speed,endpoint_speed_limit_rad_s=.01,
            endpoint_fk_position_error_m=float(np.linalg.norm(measured[:3,3]-desired[:3,3])),
            endpoint_fk_orientation_error_rad=angle,endpoint_fk_reference='command endpoint, not task success',
            command_end_rad=self.spline.final.tolist(),actual_end_rad=actual.tolist(),
            complete_task_trials=0,grasp_success=None,execution_authorized=False)


def motion_contact_failure(pairs):
    for pair in pairs:
        if pair['target_support'] or pair['body1']==pair['body2']:
            continue
        # The model's original adjacent exclusions are already enforced by
        # MuJoCo. Every other robot collision stops this free-space component.
        return 'PREGRASP_UNEXPECTED_PHYSICAL_CONTACT'
    return None


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for arg in ('response','request','queries','configuration','initial-scene'):
        parser.add_argument('--'+arg,type=Path,required=True)
    parser.add_argument('--opening-m',type=float,required=True)
    args=parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX')!='1':
        raise RuntimeError('kernel isolation required')
    output=Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    try:
        prepare(args,output)
    except Exception as exc:
        write_new(output/'failure.json',dict(prepared=False,type=type(exc).__name__,message=str(exc),
                  diagnostic=getattr(exc,'contact_replay_sample',None),grasp_trials=0,hardware_connected=False))
        raise


if __name__=='__main__':
    main()
