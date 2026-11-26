"""Eight additional constructed typed/native boundaries; never physics.

The next-goal fixture sends the original typed goal/result and replays the
original commanded spline as synthetic protocol inputs. It uses the existing
exact clock-only native derivative, original quiesce/bind_next_goal, and no
native evidence/cache assignments. No mj_step, real terminal, or grasp claim.
"""
from copy import deepcopy
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from . import arm_write_barrier_native_fixture as fixture_module
from .inprocess_transport import InProcessTransport
from .test_reference_write_barrier import original_codec
from .trajectory_component import SourceSpline
from .virtual_execution import ARM, ACTION, point
from .virtual_execution_reference import serialized


@pytest.fixture
def case(tmp_path, original_codec, monkeypatch):
    class ConstructedSourceClockTransport(InProcessTransport):
        def __init__(self, parameters, now_ns):
            super().__init__(parameters, now_ns)
            self.task_clock_binding = dict(source_epoch_ns=now_ns,
                monotonic_origin_ns=now_ns)
    # Transport/time only: native transaction predicates and messages unchanged.
    monkeypatch.setattr(fixture_module, 'InProcessTransport', ConstructedSourceClockTransport)
    result = fixture_module.NativeArmCase(tmp_path/'additional_typed_native', original_codec)
    result.injected_typed_inputs = []
    try:
        yield result
    finally:
        result.close()


def save(c, outcome, **extra):
    return c.save(outcome, injected_typed_inputs=c.injected_typed_inputs,
        clock_scope='constructed source schedule via existing exact clock-only derivative', **extra)


def inject_original_typed(c, topic, message, caller):
    message = deepcopy(message)
    message._connection_header = {'callerid': caller}
    raw = serialized(message)
    c.injected_typed_inputs.append(dict(topic=topic, caller=caller,
        source_ns=c.bus.now_ns, bytes=raw.hex()))
    # Calls the real serialization/native subscriber dispatch, not a core setter.
    c.execution.reference.inject(topic, message)


def test_reentry_rejects_only_inner_transaction_and_preserves_outer(case):
    c = case; c.prepare_keepalive(); manager = c.enable_candidate()
    with manager.context(c.lease, c.envelope):
        outer = manager.active
        with pytest.raises(ValueError, match='REENTRANT'):
            with manager.context(c.lease, c.envelope):
                pytest.fail('nested transaction entered')
        assert manager.active is outer
        c.on_driver_query = c.commit_keepalive
        c.lease.arm(c.envelope)
    assert manager.active is None and manager.suppressed == 1
    reports = [json.loads(p.read_text()) for p in sorted((c.output/'candidate').glob('*.json'))]
    assert len(reports) == 2 and reports[0]['passed'] and not reports[1]['passed']
    assert len([r for r in c.calls if r['operation'] == c.lease.ARM]) == 2
    save(c, 'outer_original_native_arm_passed_inner_reentry_rejected')


@pytest.mark.parametrize('fault', ['epoch', 'action_id', 'goal_token', 'inner_goal'])
def test_identity_change_after_transaction_capture_remains_rejected(case, fault):
    from std_msgs.msg import Header
    c = case; c.prepare_keepalive(); manager = c.enable_candidate()
    before = serialized(c.envelope)
    with pytest.raises(ValueError):
        with manager.context(c.lease, c.envelope):
            if fault == 'epoch':
                changed = Header(); changed.stamp = c.stamp(c.lease.model.epoch_ns+1)
                c.epoch_pub.publish(changed); c.bus.drain(); c.execution.reference.tick()
            elif fault == 'action_id': c.envelope.goal_id.id += '-after-capture'
            elif fault == 'goal_token': c.lease.template.goal_token += '-after-capture'
            else:
                last = c.envelope.goal.trajectory.points[-1]
                positions = list(last.positions); positions[0] += .001
                last.positions = positions
            # Check the actual commit boundary before granting a driver ARM.
            c.commit_keepalive()
    assert manager.active is None and manager.suppressed == 0 and not c.writer.commits
    assert not any(r['operation'] == c.lease.ARM for r in c.calls)
    if fault == 'epoch':
        states = c.execution.reference.snapshot_states()
        assert any(s.phase == c.lease.FAULT for s in states)
    if fault in ('action_id', 'inner_goal'): assert serialized(c.envelope) != before
    save(c, 'expected_after_capture_identity_rejection', negative_control=fault)


def test_changed_gripper_word_is_rejected_at_original_commit_boundary(case):
    c = case; c.prepare_keepalive(); manager = c.enable_candidate()
    before = c.execution.written.copy()
    with pytest.raises(ValueError, match='MOVING_OR_CHANGED_COMMAND'):
        with manager.context(c.lease, c.envelope):
            changed = before.copy(); changed[-2:] = [-.024, .024]
            target, words = c.writer.quantize_command(changed)
            assert words[-1] != 1000
            c.execution.pending.update(target=target.copy(), requested=changed,
                sdk_words=words.copy())
            c.execution.commit_written(target, c.sim_time, 5)
    assert manager.active is None and manager.suppressed == 0
    assert not c.writer.commits and np.array_equal(c.execution.written, before)
    assert not any(r['operation'] == c.lease.ARM for r in c.calls)
    save(c, 'expected_changed_gripper_word_rejection')


def next_contract(c):
    """Original pure proof builder over declared synthetic fixture geometry."""
    from alicia_flexible_grasp.robot.physical_reference_contract import (
        bind_dual_reference, physical_plan_from_wire, physical_reference_from_wire,
        commanded_reference_bounds)
    from alicia_flexible_grasp.robot.observation_path_guard import wire_digest
    wire = c.contract.wire_plan()
    start = np.asarray(wire.joint_trajectory.points[-1].positions).copy()
    wire.joint_trajectory.header.stamp = c.stamp(13_800_000_000)
    for index, p in enumerate(wire.joint_trajectory.points):
        p.positions = (start+index*.01).tolist()
        p.velocities = p.accelerations = [0.]*6
        p.time_from_start = c.bus.rospy.Duration.from_sec(index*2.)
    wire_reference = NS(positions=tuple(start), velocities=(0.,)*6, accelerations=(0.,)*6)
    physical = physical_plan_from_wire(wire, c.lease.model)
    physical_reference = physical_reference_from_wire(wire_reference, c.lease.model)
    wa, pa = json.loads(c.contract.wire_audit_json), json.loads(c.contract.physical_audit_json)
    for audit, plan, reference in ((wa, wire, wire_reference), (pa, physical, physical_reference)):
        audit['trajectory_sha256'] = wire_digest(plan)
        audit['bridge_start_joint_positions_rad'] = list(reference.positions)
    bounds = commanded_reference_bounds(wire, wire_reference, .5)
    wa['wire_reference_contract'] = bounds
    wa['following_support']['joint_error_bounds_rad'] = bounds['joint_error_bounds_rad']
    return bind_dual_reference(wire, physical, wa, pa, following_model=c.lease.model,
        wire_reference=wire_reference, physical_reference=physical_reference)


def finish_first_constructed_episode(c, *, terminal_success):
    """Synthetic protocol schedule, not a measured physical terminal."""
    from sensor_msgs.msg import JointState
    from control_msgs.msg import JointTrajectoryControllerState, FollowJointTrajectoryActionResult
    from actionlib_msgs.msg import GoalStatusArray
    c.prepare_keepalive(); c.commit_keepalive(); c.bus.drain(); c.execution.reference.tick()
    c.lease.arm(c.envelope)
    inject_original_typed(c, ACTION+'/goal', c.envelope, '/motion_gateway')
    c.lease.query(phases=(c.lease.EXECUTING,))
    assert all(s.phase == c.lease.EXECUTING and s.goal_observed
        for s in c.execution.reference.snapshot_states())
    e = c.execution
    start_ns = c.envelope.goal.trajectory.header.stamp.to_nsec()
    e.curve = SourceSpline(c.contract.physical_plan(), point(c.contract.physical_reference[0]),
        e.speed, scheduled_start_ns=start_ns)
    e.curve_start = start_ns
    # Follow the original spline's source schedule, then 400 ms stationary.
    # No observe_step or physics API is called; these are constructed messages.
    end_ns = start_ns+c.envelope.goal.trajectory.points[-1].time_from_start.to_nsec()+400_000_000
    for stamp in range(start_ns, end_ns+1, 100_000_000):
        c.bus.advance(stamp, run_timers=False)
        sim_time = (stamp-e.epoch)*1e-9; completed = e.write_step
        target = e.next_command(sim_time, completed)
        e.commit_written(target, sim_time, completed)
        encoder = JointState(); encoder.header.stamp = c.stamp(stamp)
        encoder.header.frame_id = 'sdk_measured'; encoder.name = list(ARM)+['right_finger']
        encoder.position = (target[:6]-np.asarray(c.lease.model.bias_rad)).tolist()+[.05]
        encoder.velocity = e.command_velocity[:6].tolist()+[0.]
        c.encoder.publish(encoder)
        controller = JointTrajectoryControllerState(); controller.header.stamp = c.stamp(stamp)
        controller.joint_names = list(ARM); controller.desired = deepcopy(e.desired)
        controller.actual = point(encoder.position[:6], encoder.velocity[:6])
        controller.error = point(np.asarray(e.desired.positions)-np.asarray(encoder.position[:6]))
        c.controller.publish(controller)
        idle = GoalStatusArray(); idle.header.stamp = c.stamp(stamp); c.actions.publish(idle)
        c.bus.drain(); e.reference.tick()
        assert all(s.phase == c.lease.EXECUTING for s in e.reference.snapshot_states())
    result = FollowJointTrajectoryActionResult(); result.header.stamp = c.stamp(c.bus.now_ns)
    result.status.goal_id = deepcopy(c.envelope.goal_id)
    result.status.status = 3 if terminal_success else 4
    result.result.error_code = 0 if terminal_success else -1
    inject_original_typed(c, ACTION+'/result', result, '/bessica_d_hw_interface')
    c.lease.query(phases=(c.lease.EXECUTING,))
    states = e.reference.snapshot_states()
    assert all(s.goal_terminal and s.pending_complete and s.stationary for s in states)
    assert all(tuple(s.sdk_counts) != tuple(c.lease.template.baseline_sdk_counts) for s in states)
    assert e.last_observed_step == 0
    return next_contract(c)


@pytest.mark.parametrize('terminal_success', [True, False])
def test_next_goal_uses_original_terminal_and_changed_retained_words(case, terminal_success):
    from control_msgs.msg import FollowJointTrajectoryActionGoal
    from actionlib_msgs.msg import GoalID
    from std_msgs.msg import Header
    c = case; original_baseline = tuple(c.lease.template.baseline_sdk_counts)
    contract = finish_first_constructed_episode(c, terminal_success=terminal_success)
    if not terminal_success:
        with pytest.raises(ValueError, match='PREVIOUS_GOAL_NOT_SUCCESSFUL'):
            c.lease.bind_next_goal(contract, goal_token='constructed-second-goal')
        assert len([r for r in c.calls if r['operation'] == c.lease.ARM]) == 2
        save(c, 'expected_failed_terminal_next_goal_rejection', first_terminal_synthetic=True)
        return
    deadlines = (c.lease.outer_deadline, c.lease.local_deadline)
    c.lease.bind_next_goal(contract, goal_token='constructed-second-goal')
    c.contract = contract
    c.envelope = FollowJointTrajectoryActionGoal(header=Header(stamp=c.stamp(c.bus.now_ns)),
        goal_id=GoalID(id='constructed-second-native-goal', stamp=c.stamp(c.bus.now_ns)),
        goal=contract.action_goal())
    e = c.execution; e.curve = None; e.desired = point(contract.physical_reference[0])
    c.bus.advance(13_700_000_000, run_timers=False)
    sim_time = (c.bus.now_ns-e.epoch)*1e-9; completed = e.write_step
    target = e.next_command(sim_time, completed)
    assert e.pending['transmit'] and tuple(e.pending['sdk_words'][:6]) != original_baseline
    manager = c.enable_candidate()
    c.on_driver_query = lambda: e.commit_written(target, sim_time, completed)
    with manager.context(c.lease, c.envelope):
        states = c.lease.arm(c.envelope)
    assert manager.active is None and manager.suppressed == 1
    assert all(s.phase == c.lease.ARMED and s.action_goal_id == c.envelope.goal_id.id for s in states)
    assert all(tuple(s.sdk_counts) != original_baseline for s in states)
    assert tuple(c.lease.template.baseline_sdk_counts) == original_baseline
    assert deadlines == (c.lease.outer_deadline, c.lease.local_deadline)
    assert e.last_observed_step == 0
    save(c, 'original_next_goal_native_arm_passed_with_different_prepare_baseline',
        first_terminal_synthetic=True, original_prepare_baseline=list(original_baseline),
        next_goal_sdk_words=list(states[0].sdk_counts), native_arm_count=4)
