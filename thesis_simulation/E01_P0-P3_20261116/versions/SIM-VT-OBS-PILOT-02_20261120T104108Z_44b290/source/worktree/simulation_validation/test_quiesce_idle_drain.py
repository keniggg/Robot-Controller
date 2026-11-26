"""Real original native predicates over constructed typed inputs; 0 mj_step.

No native state/ACK is replaced. Controlled sleep hooks deliver queued bytes
or advance only the explicitly synthetic source schedule; production and
candidate code never advance that clock. Results are not physical acceptance.
"""
from copy import deepcopy
from dataclasses import replace
import json
from types import SimpleNamespace as NS

import numpy as np
import pytest

from . import quiesce_idle_drain_candidate as candidate
from .quiesce_idle_drain_native_fixture import NativeQuiesceCase
from .test_reference_write_barrier import original_codec
from .virtual_execution import ARM, point
from .virtual_execution_reference import serialized


@pytest.fixture
def native_case(tmp_path, original_codec, monkeypatch):
    c = NativeQuiesceCase(tmp_path/'typed_native', original_codec, monkeypatch)
    try:
        yield c
    finally:
        c.close()


def blocked(c, *, terminal_success=True):
    c.finish(success=terminal_success); c.make_idle(); c.pending_keepalive()
    assert c.execution.last_observed_step == 0
    return c


def scheduler(monkeypatch, callback):
    calls = []
    def sleep(seconds):
        calls.append(seconds); callback(len(calls))
    monkeypatch.setattr(candidate, 'time', NS(sleep=sleep,
        perf_counter_ns=candidate.time.perf_counter_ns))
    return calls


def reports(c):
    return [json.loads(p.read_bytes()) for p in sorted((c.output/'candidate').glob('[0-9]*.json'))]


def assert_query_only(c, after):
    assert c.calls[after:] and all(r['operation'] == c.lease.QUERY for r in c.calls[after:])


def test_original_repeated_quiesce_rejects_real_idle_terminal_pending_window(native_case):
    c = blocked(native_case); begin = len(c.calls)
    with pytest.raises(ValueError, match='PHYSICAL_QUIESCE_TERMINAL_REQUIRED'):
        c.original_quiesce()
    assert_query_only(c, begin)
    assert all(r['success'] and r['state'].phase == c.lease.ACTIVE_IDLE
        and r['state'].goal_terminal and r['state'].goal_status == 3
        and not r['state'].pending_complete for r in c.calls[begin:])
    c.save('expected_original_quiesce_rejection_after_successful_native_quiesce',
        baseline_failure_reproduced=True)


def test_real_callback_drain_allows_original_bind_next_goal_without_mutation_retry(native_case, monkeypatch):
    c = blocked(native_case); c.bind(); begin = len(c.calls)
    original = (serialized(c.lease.template), serialized(c.lease.armed_envelope),
        c.lease.local_deadline, c.lease.outer_deadline)
    stamp = c.bus.now_ns; commits = len(c.writer.commits)
    waits = scheduler(monkeypatch, lambda number: c.deliver())
    states = c.lease.quiesce()
    assert len(waits) == 1 and all(s.phase == c.lease.ACTIVE_IDLE and s.goal_terminal
        and s.pending_complete and s.stationary for s in states)
    assert_query_only(c, begin)
    assert original == (serialized(c.lease.template), serialized(c.lease.armed_envelope),
        c.lease.local_deadline, c.lease.outer_deadline)
    assert c.bus.now_ns == stamp and len(c.writer.commits) == commits
    # Continue through the real caller's existing success gate, not just helper return.
    c.lease.bind_next_goal(c.next_contract, goal_token='quiesce-drained-next-goal')
    assert c.lease.contract is c.next_contract and c.lease.armed_envelope is None
    assert c.lease.template.goal_token == 'quiesce-drained-next-goal'
    assert len(waits) == 1 and all(r['operation'] == c.lease.QUERY for r in c.calls[begin:])
    rows = reports(c)
    assert rows[0]['passed'] and rows[0]['drain_entered']
    assert rows[1]['passed'] and not rows[1]['drain_entered']
    c.save('candidate_original_callback_drain_and_bind_next_goal_passed',
        original_queries_only=True, source_clock_advanced_by_candidate=False)


def test_missing_callback_is_bounded_without_retrying_quiesce(native_case, monkeypatch):
    c = blocked(native_case); c.bind(); began = c.bus.now_ns; begin = len(c.calls)
    waits = scheduler(monkeypatch, lambda n: c.bus.advance(c.bus.now_ns+25_000_000, run_timers=False))
    with pytest.raises(ValueError, match='QUIESCE_IDLE_DRAIN_TIMEOUT'):
        c.lease.quiesce()
    assert len(waits) == 4 and c.bus.now_ns-began == 100_000_000
    assert_query_only(c, begin)
    row = reports(c)[0]
    assert row['drain_entered'] and not row['passed'] and row['lifecycle_cleared']
    c.save('expected_no_callback_timeout', elapsed_source_ns=c.bus.now_ns-began)


def test_near_original_lease_deadline_bounds_the_new_wait(native_case, monkeypatch):
    c = native_case; c.finish(); c.make_idle()
    original_deadline = c.lease.local_deadline
    deadline_ns = round(original_deadline*1e9)  # Declared fixture source/mono origins are equal.
    c.hold_until(deadline_ns-200_000_000)
    c.pending_keepalive(at_ns=deadline_ns-20_000_000); c.bind()
    began = c.bus.now_ns
    waits = scheduler(monkeypatch, lambda n: c.bus.advance(c.bus.now_ns+5_000_000, run_timers=False))
    with pytest.raises(ValueError, match='DEADLINE|EXPIRED|TIMEOUT'):
        c.lease.quiesce()
    assert len(waits) <= 4 and c.bus.now_ns-began <= 20_000_000
    assert c.lease.local_deadline == original_deadline
    assert reports(c)[0]['drain_deadline_clock'] <= original_deadline
    c.save('expected_original_lease_deadline_rejection', new_wait_renewed_lease=False)


def test_ready_query_returning_after_drain_cap_is_rejected(native_case, monkeypatch):
    c = blocked(native_case); transport = c.lease.hardware_call; count = [0]
    def late_hardware(request):
        response = transport(request); count[0] += 1
        if count[0] == 2:
            assert response.state.pending_complete and response.state.stationary
            c.bus.advance(c.bus.now_ns+100_000_000, run_timers=False)
        return response  # Exact original response; only its delivery schedule is late.
    c.lease.hardware_call = late_hardware
    c.bind(); scheduler(monkeypatch, lambda n: c.deliver())
    with pytest.raises(ValueError, match='QUIESCE_IDLE_DRAIN_TIMEOUT'):
        c.lease.quiesce()
    assert count[0] == 2
    row = reports(c)[0]
    assert all(s['pending_complete'] and s['stationary'] for s in row['queries'][-1]['states'])
    assert not row['passed']
    c.save('expected_late_ready_query_rejection')


def test_false_terminal_remains_the_original_rejection(native_case, monkeypatch):
    c = native_case; c.executing_without_terminal(); c.bind()
    waits = scheduler(monkeypatch, lambda n: pytest.fail('nonterminal branch must not wait'))
    with pytest.raises(ValueError, match='PHYSICAL_QUIESCE_TERMINAL_REQUIRED'):
        c.lease.quiesce()
    assert not waits and not reports(c)[0]['drain_entered']
    c.save('expected_original_nonterminal_rejection')


def test_mixed_idle_executing_phases_remain_the_original_rejection(native_case, monkeypatch):
    c = native_case; c.finish()
    request = c.lease._request(c.lease.QUIESCE)
    reply = c.lease.driver_call(request)  # Original native driver only; hardware remains EXECUTING.
    assert reply.success and reply.state.phase == c.lease.ACTIVE_IDLE
    c.bind(); waits = scheduler(monkeypatch, lambda n: pytest.fail('mixed phases must not wait'))
    with pytest.raises(ValueError, match='PHYSICAL_QUIESCE_TERMINAL_REQUIRED'):
        c.lease.quiesce()
    assert not waits and not reports(c)[0]['drain_entered']
    c.save('expected_original_mixed_phase_rejection')


def test_ready_idle_preserves_original_immediate_return(native_case, monkeypatch):
    c = native_case; c.finish(); c.make_idle(); c.bind(); begin = len(c.calls)
    waits = scheduler(monkeypatch, lambda n: pytest.fail('ready original branch must not wait'))
    states = c.lease.quiesce()
    assert not waits and all(s.phase == c.lease.ACTIVE_IDLE and s.pending_complete
        and s.stationary for s in states)
    assert_query_only(c, begin)
    assert not reports(c)[0]['drain_entered']
    c.save('original_ready_idle_branch_preserved')


def test_terminal_executing_preserves_original_native_quiesce_mutations(native_case, monkeypatch):
    c = native_case; c.finish(); c.bind(); begin = len(c.calls)
    waits = scheduler(monkeypatch, lambda n: pytest.fail('original EXECUTING branch must not wait'))
    states = c.lease.quiesce()
    assert not waits and all(s.phase == c.lease.ACTIVE_IDLE for s in states)
    assert [r['operation'] for r in c.calls[begin:]] == [0, 0, 4, 4]
    assert all(r['success'] for r in c.calls[begin:])
    assert not reports(c)[0]['drain_entered']
    c.save('original_executing_native_quiesce_branch_preserved')


@pytest.mark.parametrize('caller', ['release_prepare', 'bind_next_goal'])
def test_failed_terminal_is_still_rejected_by_original_callers(native_case, monkeypatch, caller):
    c = blocked(native_case, terminal_success=False); c.bind(); begin = len(c.calls)
    scheduler(monkeypatch, lambda n: c.deliver())
    with pytest.raises(ValueError, match='RELEASE_SUCCESSFUL_STATIONARY_TERMINAL_REQUIRED|PREVIOUS_GOAL_NOT_SUCCESSFUL'):
        if caller == 'release_prepare': c.lease.release_prepare()
        else: c.lease.bind_next_goal(c.next_contract, goal_token='must-not-bind-failed-terminal')
    assert_query_only(c, begin)
    assert c.lease.contract is c.contract and c.lease.template.goal_token != 'must-not-bind-failed-terminal'
    assert c.lease.release_counts is None and not c.lease.released
    assert reports(c)[0]['passed']  # Original quiesce can return; caller must still reject failure.
    c.save('expected_original_failed_terminal_caller_rejection', caller=caller)


@pytest.mark.parametrize('fault', ['owner', 'epoch', 'binding', 'goal_token', 'action', 'contract', 'model'])
def test_changed_identity_during_wait_is_not_hidden_by_later_ready(native_case, monkeypatch, fault):
    c = blocked(native_case); c.bind(); begin = len(c.calls)
    def mutate(number):
        assert number == 1
        if fault == 'owner': c.lease.template.owner_token += '-changed'
        elif fault == 'epoch': c.lease.template.epoch_ns += 1
        elif fault == 'binding': c.lease.template.binding_id += '-changed'
        elif fault == 'goal_token': c.lease.template.goal_token += '-changed'
        elif fault == 'action': c.lease.armed_envelope.goal_id.id += '-changed'
        elif fault == 'contract': c.lease.contract = replace(c.lease.contract)
        else: c.lease.model = replace(c.lease.model)
        c.deliver()
    waits = scheduler(monkeypatch, mutate)
    with pytest.raises(ValueError, match='QUIESCE_IDLE_DRAIN_BINDING_CHANGED'):
        c.lease.quiesce()
    assert len(waits) == 1 and not reports(c)[0]['passed']
    assert_query_only(c, begin)
    c.save('expected_identity_change_rejection', negative_control=fault)


@pytest.mark.parametrize('fault', ['fault', 'stale', 'future'])
def test_original_native_fault_or_source_time_rejection_is_not_polled_away(native_case, monkeypatch, fault):
    c = blocked(native_case)
    if fault == 'fault':
        request = c.lease._request(c.lease.REVOKE)
        reply = c.lease.driver_call(request)
        assert reply.success and reply.state.phase == c.lease.FAULT
    elif fault == 'stale': c.bus.advance(c.bus.now_ns+500_000_001, run_timers=False)
    else:
        # A lagging consumer clock makes the untouched original native response future-dated.
        c.lease.ros_now_ns = lambda: c.bus.now_ns-1
    c.bind(); waits = scheduler(monkeypatch, lambda n: pytest.fail('invalid source must not be polled away'))
    with pytest.raises(ValueError): c.lease.quiesce()
    assert not waits and not reports(c)[0]['drain_entered']
    c.save('expected_original_source_rejection', negative_control=fault)


@pytest.mark.parametrize('fault', ['sdk_words', 'physical_reference'])
def test_changed_terminal_reference_during_drain_is_rejected(native_case, monkeypatch, fault):
    from sensor_msgs.msg import JointState
    from control_msgs.msg import JointTrajectoryControllerState
    c = blocked(native_case); c.bind()
    def changed_reference(number):
        assert number == 1
        c.deliver()
        if fault == 'sdk_words':
            c.bus.advance(c.bus.now_ns+2_000_000, run_timers=False)
            msg = JointState(); msg.header.stamp = c.base.stamp(c.bus.now_ns)
            msg.header.frame_id = 'sdk_transmitted'; msg.name = list(ARM)
            changed = c.execution.written.copy(); changed[0] += .004
            canonical, _ = c.writer.quantize_command(changed)
            msg.position = canonical[:6].tolist(); c.writer.command_pub.publish(msg)
        else:
            msg = JointTrajectoryControllerState(); msg.header.stamp = c.base.stamp(c.bus.now_ns)
            msg.joint_names = list(ARM); msg.desired = deepcopy(c.execution.desired)
            values = list(msg.desired.positions); values[0] += .00001; msg.desired.positions = values
            msg.actual = point(c.execution.written[:6]-np.asarray(c.lease.model.bias_rad))
            msg.error = point([0.]*6); c.controller.publish(msg)
        c.deliver()
    scheduler(monkeypatch, changed_reference)
    with pytest.raises(ValueError, match='QUIESCE_IDLE_DRAIN_TERMINAL_REFERENCE_CHANGED'):
        c.lease.quiesce()
    c.save('expected_terminal_reference_change_rejection', negative_control=fault)


@pytest.mark.parametrize('motion', ['arm', 'gripper'])
def test_original_nonzero_motion_predicate_never_becomes_ready(native_case, monkeypatch, motion):
    from control_msgs.msg import JointTrajectoryControllerState
    c = blocked(native_case); c.bind(); began = c.bus.now_ns
    def moving(number):
        if number == 1:
            c.deliver()
            if motion == 'arm':
                msg = JointTrajectoryControllerState(); msg.header.stamp = c.base.stamp(c.bus.now_ns)
                msg.joint_names = list(ARM); msg.desired = deepcopy(c.execution.desired)
                msg.desired.velocities = [.001]+[0.]*5
                msg.actual = point(c.execution.written[:6]-np.asarray(c.lease.model.bias_rad))
                msg.error = point([0.]*6); c.controller.publish(msg); c.deliver()
            else:
                # Original actuator-environment input, not a pending/core override.
                velocity = np.zeros(8); velocity[-1] = .0001
                c.execution.reference.environment(True, c.execution.write_stamp,
                    c.execution.written, c.execution.requested_targets, velocity)
        c.bus.advance(c.bus.now_ns+25_000_000, run_timers=False)
    scheduler(monkeypatch, moving)
    with pytest.raises(ValueError, match='QUIESCE_IDLE_DRAIN_TIMEOUT'):
        c.lease.quiesce()
    assert c.bus.now_ns-began == 100_000_000
    assert not reports(c)[0]['passed']
    c.save('expected_nonzero_motion_timeout', negative_control=motion)


@pytest.mark.parametrize('enabled, qualified, virtual, clock', [
    (1, True, True, 'physics'), (True, False, True, 'physics'),
    (True, True, False, 'physics'), (True, True, True, 'wall')])
def test_scope_rejects_nonqualified_runtime(enabled, qualified, virtual, clock):
    with pytest.raises(ValueError):
        candidate.validate_scope(enabled, qualified_phase=qualified,
            virtual_execution=virtual, task_clock=clock)


def test_default_off_install_has_no_effect(tmp_path):
    restore = candidate.install(object(), tmp_path/'not-created')
    restore()
    assert not (tmp_path/'not-created').exists()
