"""Constructed typed/native release handoff, with zero physical steps.

Reuse the source-bound ARM fixture and original commanded spline schedule.
Only protocol inputs and their delivery schedule are constructed. No native
state, ACK, pending flag or terminal cache is replaced. The real native
endpoints compute terminal/quiescence and the SDK-stamp pending predicate.
"""
from copy import deepcopy

import numpy as np

from . import arm_write_barrier_native_fixture as arm_fixture
from .inprocess_transport import InProcessTransport
from .test_arm_write_barrier_additional import (
    finish_first_constructed_episode, inject_original_typed, save)
from .virtual_execution import ARM, ACTION, point


class ConstructedSourceClockTransport(InProcessTransport):
    def __init__(self, parameters, now_ns):
        super().__init__(parameters, now_ns)
        self.task_clock_binding = dict(source_epoch_ns=now_ns, monotonic_origin_ns=now_ns)


class NativeQuiesceCase:
    def __init__(self, output, codec, monkeypatch):
        monkeypatch.setattr(arm_fixture, 'InProcessTransport', ConstructedSourceClockTransport)
        self.base = arm_fixture.NativeArmCase(output, codec)
        self.base.injected_typed_inputs = []
        self.original_quiesce = self.base.lease.quiesce
        self.restore_candidate = None
        self.next_contract = None

    def __getattr__(self, name):
        return getattr(self.base, name)

    def finish(self, *, success=True):
        self.next_contract = finish_first_constructed_episode(self.base, terminal_success=success)
        return self.execution.reference.snapshot_states()

    def executing_without_terminal(self):
        self.base.prepare_keepalive(); self.base.commit_keepalive()
        self.bus.drain(); self.execution.reference.tick()
        self.lease.arm(self.envelope)
        inject_original_typed(self.base, ACTION+'/goal', self.envelope, '/motion_gateway')
        states = self.lease.query(phases=(self.lease.EXECUTING,))
        assert all(s.goal_observed and not s.goal_terminal for s in states)
        return states

    def make_idle(self):
        states = self.original_quiesce()
        assert all(s.phase == self.lease.ACTIVE_IDLE and s.goal_terminal
            and s.pending_complete and s.stationary for s in states)
        self.execution.curve = None
        return states

    def pending_keepalive(self, *, at_ns=None):
        """Use original VE next/commit; leave the real typed SDK bytes queued."""
        e = self.execution
        stamp = e.write_stamp+e.keepalive_period if at_ns is None else at_ns
        assert stamp >= e.write_stamp+e.keepalive_period
        self.bus.advance(stamp, run_timers=False)
        sim_time = (self.bus.now_ns-e.epoch)*1e-9
        completed = e.write_step
        target = e.next_command(sim_time, completed)
        assert e.pending['transmit'] and not e.pending['motion']
        assert np.array_equal(target, e.written)
        previous_stamp = e.write_stamp
        e.commit_written(target, sim_time, completed)
        assert e.write_stamp-previous_stamp >= e.keepalive_period
        states = self.lease.query(phases=(self.lease.ACTIVE_IDLE,), armed=True)
        assert all(s.phase == self.lease.ACTIVE_IDLE and s.goal_terminal
            and not s.pending_complete and not s.stationary and s.evidence_valid for s in states)
        assert all(s.sdk_stamp_ns == previous_stamp for s in states)
        return states

    def bind(self):
        from .quiesce_idle_drain_candidate import bind_quiesce
        self.restore_candidate = bind_quiesce(self.lease, self.output/'candidate')
        return self.lease.quiesce

    def deliver(self):
        # The candidate never calls this; it is the explicit test scheduler.
        self.bus.drain()

    def publish_stationary_inputs(self, stamp):
        from sensor_msgs.msg import JointState
        from control_msgs.msg import JointTrajectoryControllerState
        from actionlib_msgs.msg import GoalStatusArray
        e = self.execution
        measured = e.written[:6]-np.asarray(self.lease.model.bias_rad)
        encoder = JointState(); encoder.header.stamp = self.base.stamp(stamp)
        encoder.header.frame_id = 'sdk_measured'; encoder.name = list(ARM)+['right_finger']
        encoder.position = measured.tolist()+[float(e.written[7]-e.written[6])]
        encoder.velocity = [0.]*7
        self.encoder.publish(encoder)
        controller = JointTrajectoryControllerState(); controller.header.stamp = self.base.stamp(stamp)
        controller.joint_names = list(ARM); controller.desired = deepcopy(e.desired)
        controller.actual = point(measured); controller.error = point(np.asarray(e.desired.positions)-measured)
        self.controller.publish(controller)
        idle = GoalStatusArray(); idle.header.stamp = self.base.stamp(stamp); self.actions.publish(idle)

    def hold_until(self, target_ns):
        """Finite constructed source schedule; no observe_step/mj_step call."""
        e = self.execution
        while self.bus.now_ns < target_ns:
            stamp = min(target_ns, self.bus.now_ns+100_000_000)
            self.bus.advance(stamp, run_timers=False)
            sim_time = (stamp-e.epoch)*1e-9; completed = e.write_step
            target = e.next_command(sim_time, completed)
            e.commit_written(target, sim_time, completed)
            self.publish_stationary_inputs(stamp)
            self.bus.drain(); e.reference.tick()

    def save(self, outcome, **extra):
        return save(self.base, outcome, **extra)

    def close(self):
        try:
            if self.restore_candidate is not None:self.restore_candidate()
        finally:
            self.base.close()
