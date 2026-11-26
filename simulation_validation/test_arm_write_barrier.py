"""Constructed typed/native ARM schedule; 0 mj_step and no task acceptance.

Original C++ endpoint responses decide every ARM result. No evidence snapshot,
lease response or native predicate is replaced. Sleep hooks below deliver only
already queued typed bytes, or advance the declared synthetic schedule.
"""
from copy import deepcopy
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from .arm_write_barrier_candidate import ArmWriteBarrier, install, validate_scope
from .arm_write_barrier_native_fixture import NativeArmCase
from .test_reference_write_barrier import original_codec
from .virtual_execution_reference import serialized


@pytest.fixture
def native_case(tmp_path, original_codec):
    case = NativeArmCase(tmp_path/'typed_native', original_codec)
    try:
        yield case
    finally:
        case.close()


def arm_result(case):
    rows = [r for r in case.calls if r['operation'] == case.lease.ARM]
    assert len(rows) == 2 and [r['endpoint'] for r in rows] == ['hardware', 'driver']
    return rows


def test_original_native_rejects_same_word_commit_between_query_and_driver_arm(native_case):
    c = native_case; c.prepare_keepalive()
    original_action = serialized(c.envelope)
    c.on_driver_query = c.commit_keepalive
    with pytest.raises(ValueError, match='REFERENCE_ARM_INVALID'):
        c.lease.arm(c.envelope)
    hardware, driver = arm_result(c)
    assert hardware['success'] and hardware['state'].pending_complete
    assert not driver['success'] and not driver['state'].pending_complete
    assert driver['state'].sdk_stamp_ns == 9_990_000_000
    assert c.execution.write_stamp == 10_090_000_000
    assert c.writer.commits[-1]['words'] == [2048]*6+[1000]
    assert serialized(c.envelope) == original_action
    assert c.execution.last_observed_step == 0
    c.save('expected_original_native_rejection', baseline_failure_reproduced=True,
        original_error='REFERENCE_ARM_INVALID', observed_pending_complete=False)


def test_candidate_suppresses_preconstructed_keepalive_and_original_native_arms(native_case):
    c = native_case; c.prepare_keepalive(); manager = c.enable_candidate()
    pending_before = deepcopy(c.execution.pending)
    action_before = serialized(c.envelope)
    bounds = (c.lease.local_deadline, c.lease.outer_deadline,
        c.envelope.goal.trajectory.header.stamp.to_nsec())
    c.on_driver_query = c.commit_keepalive
    with manager.context(c.lease, c.envelope):
        states = c.lease.arm(c.envelope)
    assert all(s.phase == c.lease.ARMED for s in states)
    assert all(row['success'] for row in arm_result(c))
    assert manager.active is None and manager.suppressed == 1
    assert not c.writer.commits and c.execution.write_stamp == 9_990_000_000
    assert pending_before['transmit'] and c.execution.pending is None
    assert serialized(c.envelope) == action_before
    assert bounds == (c.lease.local_deadline, c.lease.outer_deadline,
        c.envelope.goal.trajectory.header.stamp.to_nsec())
    c.save('candidate_original_native_armed', suppression_count=1,
        original_deadlines_and_action_preserved=True)


def test_committed_sdk_waits_for_real_typed_delivery_before_original_arm(native_case, monkeypatch):
    from . import arm_write_barrier_candidate as module
    c = native_case; c.prepare_keepalive(); c.commit_keepalive()
    c.lease.query()  # Real native query records the pre-delivery pending=false.
    states = c.execution.reference.snapshot_states()
    assert not states[0].pending_complete and states[0].sdk_stamp_ns == 9_990_000_000
    manager = c.enable_candidate(); deliveries = []
    original_perf = module.time.perf_counter_ns
    def deliver(seconds):
        assert manager.active is not None
        assert not deliveries
        deliveries.append(seconds)
        c.bus.drain()  # Only deliver bytes already published by the real commit path.
        c.execution.reference.tick()  # Original timers publish freshly computed native states.
    monkeypatch.setattr(module, 'time', NS(perf_counter_ns=original_perf, sleep=deliver))
    with manager.context(c.lease, c.envelope):
        assert deliveries and all(s.sdk_stamp_ns == 10_090_000_000
            for s in c.execution.reference.snapshot_states())
        c.lease.arm(c.envelope)
    assert all(row['success'] for row in arm_result(c))
    assert manager.active is None and manager.suppressed == 0
    assert len(c.writer.commits) == 1 and c.execution.write_stamp == 10_090_000_000
    assert c.bus.now_ns == 10_090_000_000
    c.save('candidate_after_original_typed_callback_delivery', delivery_count=1,
        original_commit_retained=True, source_clock_advanced_by_drain=False)


def test_missing_sdk_callback_expires_finite_drain_without_arm(native_case, monkeypatch):
    from . import arm_write_barrier_candidate as module
    c = native_case; c.prepare_keepalive(); c.commit_keepalive(); c.lease.query()
    manager = c.enable_candidate(); began = c.bus.now_ns
    old = (c.lease.local_deadline, c.lease.outer_deadline, serialized(c.envelope))
    sleeps = []
    def no_delivery(seconds):
        sleeps.append(seconds)
        c.bus.advance(c.bus.now_ns+25_000_000, run_timers=False)
    monkeypatch.setattr(module, 'time', NS(perf_counter_ns=module.time.perf_counter_ns, sleep=no_delivery))
    with pytest.raises(ValueError, match='ARM_WRITE_BARRIER_DRAIN_TIMEOUT'):
        with manager.context(c.lease, c.envelope):
            pytest.fail('missing native callback must not enter ARM')
    assert len(sleeps) == 4 and c.bus.now_ns-began == 100_000_000
    assert manager.active is None and not any(r['operation'] == c.lease.ARM for r in c.calls)
    assert old == (c.lease.local_deadline, c.lease.outer_deadline, serialized(c.envelope))
    c.save('expected_missing_callback_drain_deadline', arm_called=False)


@pytest.mark.parametrize('fault', ['arm_velocity', 'gripper_velocity', 'new_target',
    'different_binding', 'expired_start', 'unconfirmed'])
def test_invalid_inputs_cannot_gain_candidate_arm_permission(native_case, fault):
    from std_msgs.msg import String
    c = native_case; c.prepare_keepalive(); manager = c.enable_candidate()
    if fault == 'arm_velocity': c.execution.command_velocity[0] = .001
    elif fault == 'gripper_velocity': c.execution.command_velocity[-1] = .0001
    elif fault == 'new_target': c.execution.requested_targets[0] += .01
    elif fault == 'different_binding': c.lease.template.owner_token += '-changed'
    elif fault == 'expired_start':
        c.bus.advance(c.envelope.goal.trajectory.header.stamp.to_nsec(), run_timers=False)
    elif fault == 'unconfirmed':
        c.status_pub.publish(String(data='UNCONFIRMED:constructed-negative-input'))
        c.bus.drain(); c.execution.reference.tick()
    with pytest.raises(ValueError):
        with manager.context(c.lease, c.envelope):
            c.lease.arm(c.envelope)
    assert manager.active is None and not any(r['operation'] == c.lease.ARM for r in c.calls)
    assert not c.writer.commits and manager.suppressed == 0
    c.save('expected_candidate_rejection', negative_control=fault, arm_called=False)


def test_changed_pending_cannot_be_suppressed_as_same_word_hold(native_case):
    c = native_case; c.prepare_keepalive(); manager = c.enable_candidate()
    def invalid_commit():
        # Late mutation of an actual pending target is rejected, not dropped.
        c.execution.pending['requested'][0] += .01
        c.commit_keepalive()
    c.on_driver_query = invalid_commit
    with pytest.raises(ValueError):
        with manager.context(c.lease, c.envelope): c.lease.arm(c.envelope)
    assert manager.active is None and manager.suppressed == 0 and not c.writer.commits
    assert [r['endpoint'] for r in c.calls if r['operation'] == c.lease.ARM] == ['hardware']
    c.save('expected_changed_pending_rejection', no_driver_arm=True)


def test_original_arm_exception_clears_transaction(native_case):
    c = native_case; c.prepare_keepalive(); manager = c.enable_candidate()
    with pytest.raises(RuntimeError, match='constructed body failure'):
        with manager.context(c.lease, c.envelope):
            raise RuntimeError('constructed body failure')
    assert manager.active is None and not c.writer.commits
    report = json.loads((c.output/'candidate/000001.json').read_text())
    assert not report['passed'] and report['lifecycle_cleared']
    c.save('expected_body_exception_cleanup')


@pytest.mark.parametrize('enabled, qualified, virtual, clock', [
    (1, True, True, 'physics'), (True, False, True, 'physics'),
    (True, True, False, 'physics'), (True, True, True, 'wall')])
def test_scope_cannot_enable_ordinary_execution(enabled, qualified, virtual, clock):
    with pytest.raises(ValueError):
        validate_scope(enabled, qualified_phase=qualified, virtual_execution=virtual, task_clock=clock)


def test_default_off_install_does_not_touch_node_execution_or_output(tmp_path):
    node, execution = object(), object()
    restore = install(node, execution, tmp_path/'unused')
    restore()
    assert not (tmp_path/'unused').exists()
