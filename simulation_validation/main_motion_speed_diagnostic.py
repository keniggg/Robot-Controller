"""One recorded main path on actual physics and SDK transport, never a task.

Preparation performs one native retime, not a new path search. The existing
physical worker owns all state writes/steps and all its physical guards.
Required hooks: command -> bounded ctrl write -> after_write -> mj_step ->
worker guards -> after_step. Historical reference leases are not restored.
"""
import argparse
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from .evidence import checked_path, reference, write_new
from .motion_stage_component import MotionStage
from .trajectory_component import ARM, SourceSpline, hold_point, motion_contact_failure, wire

KIND = 'source_main_motion_speed_component'
DT = .002


def validate_worker_scope(args):
    """Permit this component's existing world builder, never another owner."""
    required = ('headless', 'qualify_stability', 'mimic_solver_contrast', 'world_object',
                'nominal_camera_registration', 'measured_camera_configuration')
    forbidden = ('production_graph_config', 'native_moveit_build', 'virtual_execution',
        'initial_scene', 'initial_checkpoint', 'trajectory_component', 'motion_stage',
        'telemetry_rgbd', 'render_session', 'record_sensor_stream', 'process_rgbd', 'pipelined_rgbd',
        'export_sensor_packet', 'sensor_fault', 'gpu_inference_channel', 'twin_scene_manifest',
        'twin_qualification', 'closure_phase_qualification', 'closure_phase_study',
        'closure_sensor_stress', 'complete_task_study', 'observation_task_study',
        'observation_sensor_continuity', 'observation_sensor_stress', 'diagnostic_rgbd_hz',
        'render_state_baseline', 'audit_only', 'pace', 'actuation_response_candidate',
        'reference_write_barrier_candidate', 'contact_geometry_baseline_candidate',
        'post_commit_stationary_candidate', 'contact_linear_tolerance_candidate')
    if (not getattr(args, 'main_motion_speed_component', None)
            or not all(getattr(args, name, None) for name in required)
            or any(getattr(args, name, None) for name in forbidden)
            or args.rounds != 1 or args.time_scale != 1.
            or args.profile != 'mimic_adjacent_implicit' or args.feedback_model != 'sdk_encoder'
            or getattr(args, 'idle_planning_delay_ms', 0.) != 0.):
        raise ValueError('main motion diagnostic requires its sole bounded headless physical owner')
    for value in (args.round_sim_sec, args.max_wall_sec):
        if type(value) not in (int, float) or not math.isfinite(value) or not 0. < value <= 120.:
            raise ValueError('main motion diagnostic exceeds 120 simulated/wall second bounds')


def selected_row(path, key, value):
    """Select an exact recorded row; retain its byte identity including LF."""
    found = None
    with Path(path).open('rb') as stream:
        for raw in stream:
            row = json.loads(raw)
            if row.get(key) == value:
                if found is not None:
                    raise ValueError('ambiguous recorded row')
                found = row, hashlib.sha256(raw).hexdigest()
    if found is None:
        raise ValueError('recorded row unavailable')
    return found


def validate_checkpoint(snapshot, manifest, step):
    if (type(step) is not int or step <= 0
            or snapshot.get('round_step') != step or snapshot.get('real_mj_step_calls') != step
            or snapshot.get('run_id') != manifest['run_id']
            or snapshot.get('model_sha256') != manifest['model_sha256']
            or snapshot.get('hardware_connected') is not False
            or snapshot.get('mode') != 'live_mj_step'
            or len(snapshot.get('state', [])) != manifest['state_size']
            or not np.isfinite(snapshot['state']).all()
            or not math.isfinite(snapshot.get('simulation_time_sec', float('nan')))
            or abs(snapshot['simulation_time_sec']-step*DT) > 1e-7):
        raise ValueError('recorded real integration checkpoint differs')
    measurement = snapshot['measurement']
    for key in ('joint_qpos', 'joint_qvel', 'ctrl'):
        if len(measurement[key]) != 8 or not np.isfinite(measurement[key]).all():
            raise ValueError('incomplete actual checkpoint measurement')


def retime_request(row, parameters):
    request = deepcopy(row['request'])
    if (request.get('operation') != 'retime' or not row.get('result', {}).get('solved')
            or len(request.get('path', [])) != 2
            or request.get('objects') != []
            or request.get('acceleration_scaling') != parameters['/robot/strict_execution_acceleration_scaling']):
        raise ValueError('frozen successful two-endpoint main retime required')
    for point in request['path']:
        if len(point) != 6 or not np.isfinite(point).all():
            raise ValueError('invalid frozen main path')
    request['velocity_scaling'] = parameters['/robot/strict_execution_velocity_scaling']
    if type(request['velocity_scaling']) not in (int, float) or request['velocity_scaling'] not in (.2, .4, .8):
        raise ValueError('undeclared main speed variant')
    return request


def horizon(duration, grace):
    if (type(duration) not in (int, float) or not math.isfinite(duration) or duration <= 0
            or type(grace) not in (int, float) or not math.isfinite(grace) or grace <= 0):
        raise ValueError('finite trajectory and original goal grace required')
    # One timestep accounts for the action's original next-step start.
    value = math.ceil((4. + duration + grace + DT)/DT)*DT
    if value > 120.:
        raise ValueError('main motion exceeds frozen 120 second component bound')
    return value


def prepare(args, output):
    from .native_moveit import NativeMoveIt
    from .native_commander import trajectory
    from .simulation_parameter_record import historical_contract_record, MAIN_ARM_SPEED_RECORD
    from .trajectory_component import retime_with_source_controller
    from alicia_flexible_grasp_supervisor.srv import CheckContactSequenceRequest, CheckContactSequenceResponse
    from alicia_flexible_grasp.robot.contact_sequence_precheck import contact_precheck_gripper
    from alicia_flexible_grasp.robot.observation_path_guard import (
        FrozenObservationScene, SerialUrdfFk, validate_observation_trajectory, segment_coefficients)
    import rospy

    parameter_ref = reference(args.parameter_record)
    historical_contract_record(parameter_ref, allow_measured_policy_derivation=True)
    parameter_record = json.loads(args.parameter_record.read_bytes())
    if parameter_record.get('simulation_derivation', {}).get('record_type') != MAIN_ARM_SPEED_RECORD:
        raise ValueError('exact authorized main speed derivative required')
    params = parameter_record['parameters']
    baseline = json.loads(args.baseline.read_bytes())
    manifest_path = args.baseline.parent.parent/'scene/manifest.json'
    manifest = json.loads(manifest_path.read_bytes())
    if baseline.get('qpos_written_after_reset') is not False:
        raise ValueError('source physical trace prescribed dynamic state')
    source_trace = checked_path(baseline['raw_trajectory'])
    snapshot, snapshot_hash = selected_row(source_trace, 'round_step', args.checkpoint_step)
    validate_checkpoint(snapshot, manifest, args.checkpoint_step)
    row, row_hash = selected_row(args.queries, 'sequence', args.query_sequence)
    request = retime_request(row, params)
    desired = hold_point(snapshot['measurement']['ctrl'][:6])
    if not np.array_equal(request['path'][0], desired.positions):
        raise ValueError('path start differs from actual retained control reference')
    if not np.array_equal(snapshot['measurement']['ctrl'][-2:], [-.025, .025]):
        raise ValueError('this main component requires the retained 50mm open command')
    native = NativeMoveIt(args.native_build, args.parameter_record, output/'native_moveit', 20261105)
    try:
        result = native.query(request, timeout=8.)
    finally:
        native.close()
    if not result.get('solved') or [p['positions'] for p in result['points']] != request['path']:
        raise ValueError('native retime changed frozen path endpoints')
    command = trajectory(result, SimpleNamespace(rospy=rospy))
    timed, audit, limits = retime_with_source_controller(command, desired, params)
    spline = SourceSpline(timed, desired, limits)
    point = command.joint_trajectory.points[-1]
    delta = float(np.max(np.abs(segment_coefficients(desired, point, point.time_from_start.to_sec(), 6)
                               - spline.segments[0][2])))
    if len(spline.segments) != 1 or delta > 1e-7:
        raise ValueError('source timing changed normalized spline geometry')
    contact_request = CheckContactSequenceRequest().deserialize(args.contact_request.read_bytes())
    contact_response = CheckContactSequenceResponse().deserialize(args.contact_response.read_bytes())
    contact_evidence = json.loads(contact_response.evidence_json)
    if (not contact_response.success or not contact_evidence.get('success')
            or contact_evidence.get('plan_id') != contact_request.plan.plan_id
            or contact_evidence.get('execution_authorized') is not False):
        raise ValueError('matching successful read-only contact precheck required')
    scene = FrozenObservationScene.from_contact_plan(contact_request.plan)
    fk = SerialUrdfFk(params['/robot_description'], ARM)
    geometry = {k.rsplit('/', 1)[1]: v for k, v in params.items()
                if k.startswith('/grasp_6d/remote/gripper_geometry/')}
    gripper = contact_precheck_gripper(geometry)
    geometry_audit = validate_observation_trajectory(timed, scene, fk, gripper, .05, desired, max_seconds=10.)
    (output/'native_trajectory.bin').write_bytes(wire(command))
    (output/'trajectory.bin').write_bytes(wire(timed))
    checkpoint = write_new(output/'checkpoint.json', snapshot)
    dependencies = ('trajectory_component.py', 'motion_stage_component.py', 'virtual_feedback.py',
                    'virtual_execution.py', 'virtual_execution_reference.py', 'native_moveit.py')
    cfg = dict(schema=1, kind=KIND, prepared=True, source_execution_authorized=False,
        complete_task_trials=0, hardware_connected=False, historical_mapped_ARM_replayed=False,
        scope='fresh wire-domain diagnostic action over recorded main path; not gateway/lease replay',
        baseline=reference(args.baseline), source_manifest=reference(manifest_path),
        source_trajectory=baseline['raw_trajectory'], checkpoint=checkpoint,
        source_checkpoint_line_sha256=snapshot_hash, source_round_step=args.checkpoint_step,
        source_run_id=manifest['run_id'], source_simulation_time_sec=snapshot['simulation_time_sec'],
        source_queries=reference(args.queries), source_query_sequence=args.query_sequence,
        source_query_line_sha256=row_hash, parameter_record=parameter_ref,
        contact_request=reference(args.contact_request), contact_response=reference(args.contact_response),
        native_build=reference(args.native_build),
        model_sha256=manifest['model_sha256'], state_spec=manifest['state_spec'], state_size=manifest['state_size'],
        initial_command_rad=list(desired.positions), final_command_rad=spline.final.tolist(),
        trajectory=reference(output/'trajectory.bin'), native_trajectory=reference(output/'native_trajectory.bin'),
        source_controller_timing=audit, joint_velocity_limits_rad_s=limits,
        continuous_command_geometry=geometry_audit, velocity_validation=spline.velocity_audit,
        normalized_polynomial_max_delta=delta, duration_sec=spline.duration,
        native_duration_sec=command.joint_trajectory.points[-1].time_from_start.to_sec(),
        required_sim_sec=horizon(spline.duration, params['/alicia_controller/constraints/goal_time']),
        settle_before_sec=4., max_wall_sec=120., timestep_sec=DT, diagnostic_source_epoch_ns=1_000_000_000,
        feedback_model='sdk_encoder', actuation_response_candidate=True,
        source=reference(Path(__file__)), dependencies=[reference(Path(__file__).with_name(n)) for n in dependencies])
    write_new(output/'prepared.json', cfg)
    return cfg


class MainMotionSpeedDiagnostic:
    restore = MotionStage.restore

    def __init__(self, record, context, duration):
        from moveit_msgs.msg import RobotTrajectory
        from .inprocess_transport import InProcessTransport
        from .virtual_feedback import VirtualFeedback
        from .virtual_execution import VirtualExecution
        self.c = context
        self.config = cfg = json.loads(Path(record).read_bytes())
        if (cfg.get('kind') != KIND or cfg.get('prepared') is not True
                or cfg.get('source_execution_authorized') is not False
                or cfg.get('historical_mapped_ARM_replayed') is not False
                or cfg.get('feedback_model') != 'sdk_encoder'
                or cfg.get('actuation_response_candidate') is not True
                or duration != cfg['required_sim_sec'] or not 0 < duration <= 120.):
            raise ValueError('exact bounded main motion diagnostic required')
        for name in ('model_sha256', 'state_spec', 'state_size'):
            if cfg[name] != context['manifest'][name]:
                raise ValueError('main checkpoint model/layout differs: '+name)
        if context['model'].opt.timestep != DT or cfg['timestep_sec'] != DT:
            raise ValueError('original physical timestep changed')
        for key in ('baseline', 'source_manifest', 'source_trajectory', 'checkpoint', 'source_queries',
                    'parameter_record', 'contact_request', 'contact_response', 'native_build',
                    'trajectory', 'native_trajectory', 'source'):
            checked_path(cfg[key])
        for dep in cfg['dependencies']:
            checked_path(dep)
        self.snapshot = json.loads(checked_path(cfg['checkpoint']).read_bytes())
        validate_checkpoint(self.snapshot, json.loads(checked_path(cfg['source_manifest']).read_bytes()), cfg['source_round_step'])
        scratch = context['mj'].MjData(context['model'])
        self.restore(scratch)
        qadr = [context['model'].jnt_qposadr[j] for j in context['joints']]
        if (not np.array_equal(scratch.qpos[qadr], self.snapshot['measurement']['joint_qpos'])
                or not np.array_equal(scratch.ctrl, self.snapshot['measurement']['ctrl'])):
            raise ValueError('restored integration state differs from actual measurement')
        context['targets'][:] = scratch.ctrl[context['actuators']]
        self.plan = RobotTrajectory().deserialize(checked_path(cfg['trajectory']).read_bytes())
        self.spline = SourceSpline(self.plan, hold_point(cfg['initial_command_rad']), cfg['joint_velocity_limits_rad_s'])
        self.params = json.loads(checked_path(cfg['parameter_record']).read_bytes())['parameters']
        prior_manual = self.params['/gui/joint_direct_mode']
        # Same explicit local operator initialization used by the existing
        # production_sensor_graph adapter; never edit the frozen record.
        self.params['/gui/joint_direct_mode'] = False
        self.output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])/'main_motion_sdk'
        self.output.mkdir()
        write_new(self.output/'operator_initialization.json', dict(
            parameter_record=cfg['parameter_record'], parameter='/gui/joint_direct_mode',
            historical_value=prior_manual, isolated_runtime_value=False,
            scope='fresh diagnostic automatic controller ownership; no hardware or old lease restored',
            source=reference(Path(__file__).with_name('production_sensor_graph.py'))))
        self.bus = InProcessTransport(self.params, cfg['diagnostic_source_epoch_ns']).install()
        self.driver = self.execution = None
        try:
            self.driver = VirtualFeedback(self.bus, self.params, self.output, context['manifest']['run_id'],
                cfg['model_sha256'], measurement_model='sdk_encoder', actuation_response_candidate=True)
            self.execution = VirtualExecution(self.bus, self.params, self.output/'execution', self.driver,
                context['targets'], DT)
            self.bus.drain()
        except BaseException:
            self.close()
            raise
        self.steps = 0
        self.next_feedback_ns = cfg['diagnostic_source_epoch_ns']
        self.client = None
        self.phase = 'sdk_acquisition_hold'
        self.velocity = np.zeros(6)
        self.closed = False

    def reset_evidence(self):
        if self.steps:
            raise ValueError('one physical round only; diagnostic retry forbidden')

    def command(self, seconds):
        from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
        from .virtual_execution import LocalActionClient, ACTION, GATEWAY
        if abs(seconds-self.steps*DT) > 1e-7:
            raise ValueError('component time differs from completed physical steps')
        if self.client is None and seconds+1e-12 >= self.config['settle_before_sec']:
            if not self.driver.acquired:
                raise RuntimeError('actual SDK acquisition incomplete before diagnostic motion')
            goal = FollowJointTrajectoryGoal()
            goal.trajectory = deepcopy(self.plan.joint_trajectory)
            with self.bus.node(GATEWAY):
                self.client = LocalActionClient(self.execution, ACTION, FollowJointTrajectoryAction)
                self.client.send_goal(goal)
            self.bus.drain()
            envelope = self.execution.goals[self.client.goal_id]['envelope']
            (self.output/'diagnostic_action.bin').write_bytes(wire(envelope))
            if self.client.get_state() != 1:
                raise RuntimeError('diagnostic action rejected: '+self.client.get_result().error_string)
        targets = self.execution.next_command(seconds, self.steps)
        self.velocity = self.execution.command_velocity[:6].copy()
        self.phase = ('sdk_acquisition_hold' if self.client is None else
                      'main_motion' if self.client.get_state() == 1 else 'main_endpoint_hold')
        return targets

    def after_write(self, actual_targets, seconds, real_steps):
        if real_steps != self.steps:
            raise ValueError('command commit physical owner step differs')
        self.execution.commit_written(actual_targets, seconds, real_steps)
        self.bus.drain()

    def observe(self, measurement, data):
        return motion_contact_failure(measurement['contact_pairs'])

    def after_step(self, measurement, data, real_steps):
        if real_steps != self.steps+1 or abs(float(data.time)-real_steps*DT) > 1e-7:
            raise ValueError('SDK observation requires exactly the next checked physical step')
        stamp = self.config['diagnostic_source_epoch_ns']+round(float(data.time)*1e9)
        self.bus.advance(stamp, run_timers=False)
        if stamp >= self.next_feedback_ns:
            self.driver.observe(measurement['joint_qpos'], measurement['joint_qvel'], stamp, real_steps,
                data.ctrl[self.c['actuators']].copy(), physical_aperture_m=measurement['aperture_m'])
            self.next_feedback_ns = stamp+round(1e9/self.driver.poll_hz)
        self.bus.drain()
        self.execution.observe_step(float(data.time), real_steps)
        self.bus.drain()
        self.steps = real_steps
        if self.client is not None and self.client.get_state() not in (1, 3):
            raise RuntimeError('actual SDK action failed: '+self.client.get_result().error_string)

    def status(self, phase=None):
        return dict(kind=KIND, current_phase=phase or self.phase, autonomous_grasp_started=False,
            summary='记录主路径的加速动力学与 SDK 跟踪组件；不执行完整任务', stages=[],
            blockers=['component only; historical ARM/lease and complete task not replayed'])

    def evaluate(self, measurement, termination, simulated):
        state = self.client.get_state() if self.client is not None else None
        result = self.client.get_result() if self.client is not None else None
        return dict(kind=KIND, passed=bool(termination == 'completed'
            and simulated+1e-9 >= self.config['required_sim_sec'] and state == 3
            and result is not None and result.error_code == 0 and self.steps > 0),
            physical_steps=self.steps, duration_sec=self.spline.duration, action_state=state,
            action_error=getattr(result, 'error_string', None), sdk_accepted_samples=self.driver.accepted,
            sdk_rejected_samples=self.driver.rejected, execution=self.execution.status(),
            historical_mapped_ARM_replayed=False, complete_task_trials=0, grasp_success=None,
            hardware_connected=False, lift_tested=False, execution_authorized=False)

    def close(self):
        if getattr(self, 'closed', False):
            return
        self.closed = True
        try:
            if self.execution is not None:
                self.execution.close(restore=True)
        finally:
            try:
                if self.driver is not None:
                    self.driver.close()
            finally:
                self.bus.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('baseline', 'queries', 'parameter-record', 'native-build', 'contact-request', 'contact-response'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--query-sequence', type=int, required=True)
    parser.add_argument('--checkpoint-step', type=int, required=True)
    args = parser.parse_args()
    if os.environ.get('INTEGRATED_SANDBOX') != '1':
        raise RuntimeError('kernel isolation required')
    output = Path(os.environ['SIMULATION_VALIDATION_OUTPUT'])
    result = prepare(args, output)
    print(json.dumps({k: result[k] for k in ('kind', 'duration_sec', 'required_sim_sec', 'prepared')}))


if __name__ == '__main__':
    main()
