"""Eight constructed guard cases using the unchanged r1608 native endpoint.

No MuJoCo, driver writes, service network or historical wire replay. The execution
and lease holder are explicit test namespaces. Native pending/stationary/service
outcomes are calculated by the real existing C++ endpoint, never assigned here.
"""
import importlib.util
import hashlib
import os
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS

import numpy as np
import pytest

from simulation_validation import prepare_delivery_candidate as candidate
from simulation_validation.evidence import reference as source_ref, write_new
from simulation_validation.virtual_execution_reference import serialized


W = Path('/home/zhuyupei/alicia_wa_full/.worktrees/protocol-v3-upgrade')
OLD_TEST = W / '.runtime/simulation_resume_r1017/staging_resume_r1578/prepare_stationary_component/test_prepare_order.py'
spec = importlib.util.spec_from_file_location('_prepare_order_native_fixture_r1608', str(OLD_TEST))
old = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = old
spec.loader.exec_module(old)
native = old.native  # Original module fixture, its compile command and receipts.


@pytest.fixture
def case(native, request, monkeypatch):
    pair = old.Pair(native, request.node.nodeid)
    pair.seed()
    pair.ready()
    lock, reference_lock = threading.RLock(), threading.RLock()
    reference = NS(lock=reference_lock)
    frozen = np.array(old.WRITTEN, dtype=float)

    def fixed_fixture_codec(q):
        """Only this constructed zero-arm/full-open hold; not a general codec."""
        q = np.asarray(q)
        assert q.shape == (8,) and np.array_equal(q, frozen)
        return q.copy(), np.array([2048] * 6 + [1000], dtype=np.uint16)

    driver = NS(acquired=True, last_committed_stamp=old.OLD, last_command_step=5,
                quantize_command=fixed_fixture_codec)
    execution = NS(lock=lock, reference=reference, closed=False,
        bus=NS(stop_requested=False), manual=False, active=None, write_stamp=old.OLD,
        last_transmit=old.OLD, write_step=5, driver=driver, written=frozen.copy(),
        targets=frozen.copy(), requested_targets=frozen.copy(), command_velocity=np.zeros(8), pending=None)
    clock = NS(wall=0., sleeps=0, hook=None)
    template = old.request()
    # Explicit constructed schedule, encoded with the real ROS Header/Time types.
    wire_plan = NS(joint_trajectory=NS(header=old.Header(stamp=old.stamp(old.NOW + 500_000_000))))
    contract = NS(wire_plan=lambda: wire_plan)
    lease = NS(template=template, sequence=0, model=object(), contract=contract,
        local_deadline=3., outer_deadline=3., LEGACY=0, QUERY=0,
        ros_now_ns=lambda: pair.now)

    def check_deadline():
        if not (template.issued_ns <= pair.now < min(template.deadline_ns, template.episode_deadline_ns)
                and clock.wall < min(lease.local_deadline, lease.outer_deadline)):
            raise ValueError('CONSTRUCTED_ORIGINAL_LEASE_DEADLINE')

    calls = []
    def driver_call(req):
        with reference_lock:
            calls.append(dict(operation=req.operation, raw=serialized(req),
                              execution_lock_owned=lock._is_owned(), reference_lock_owned=reference_lock._is_owned()))
            return pair.call(req)

    lease.check_deadline = check_deadline
    lease.driver_call = driver_call
    node = NS(_physical_reference_lease=None, _control_reference_epoch_ns=template.epoch_ns)
    report = dict(queries=0)

    def sleep(seconds):
        assert seconds > 0 and not lock._is_owned() and not reference_lock._is_owned()
        clock.sleeps += 1
        assert clock.sleeps <= 4, 'constructed schedule exceeded finite event count'
        assert clock.hook is not None, 'unexpected wait on ready path'
        clock.hook()

    monkeypatch.setattr(candidate, 'time', NS(monotonic=lambda: clock.wall, sleep=sleep))

    def commit(ns):
        with lock, reference_lock:
            pair.environment(ns)
            execution.write_stamp = execution.last_transmit = driver.last_committed_stamp = ns
            execution.write_step += 1
            driver.last_command_step = execution.write_step
            execution.pending = None

    def deliver():
        with lock, reference_lock:
            pair.sdk(execution.write_stamp)

    def native_prepare():
        assert lock._is_owned() and reference_lock._is_owned()
        lease.check_deadline()
        lease.sequence += 1  # Constructed analogue of the original single _request.
        return lease.driver_call(template)

    holder = NS(pair=pair, execution=execution, lease=lease, node=node, report=report,
        clock=clock, calls=calls, commit=commit, deliver=deliver, native_prepare=native_prepare,
        wire_plan=wire_plan, template_before=serialized(template),
        deadlines_before=(lease.local_deadline, lease.outer_deadline))
    try:
        yield holder
    finally:
        assert not lock._is_owned() and not reference_lock._is_owned()
        assert serialized(template) == holder.template_before
        assert (lease.local_deadline, lease.outer_deadline) == holder.deadlines_before
        native.virtual_reference_delete(pair.handle)
        out = Path(os.environ['SIMULATION_VALIDATION_OUTPUT']) / 'guard_case_receipts'
        out.mkdir(exist_ok=True)
        write_new(out / (hashlib.sha256(request.node.nodeid.encode()).hexdigest() + '.json'), dict(
            schema=1, nodeid=request.node.nodeid, candidate=source_ref(candidate.__file__),
            original_fixture_source=source_ref(OLD_TEST), fixture_kind='constructed_fixed_component_input',
            replay_of_historical_wire=False, actual_driver_writes=False, physical_steps=0,
            native_handle_destroyed=True, guard_report=report, native_events=pair.receipt['events'],
            sleep_count=clock.sleeps, lease_sequence=lease.sequence,
            template_sha256=hashlib.sha256(holder.template_before).hexdigest(),
            original_deadlines=holder.deadlines_before, final_deadlines=(lease.local_deadline, lease.outer_deadline),
            constructed_scheduled_start_ns=wire_plan.joint_trajectory.header.stamp.to_nsec(),
            driver_calls=[dict(operation=r['operation'], request_sha256=hashlib.sha256(r['raw']).hexdigest(),
                request_hex=r['raw'].hex(), execution_lock_owned=r['execution_lock_owned'],
                reference_lock_owned=r['reference_lock_owned']) for r in calls]))


def guard(c):
    return candidate.driver_prepare_guard(c.node, c.execution, c.lease, c.report)


def prepared_once(c):
    calls = [r for r in c.calls if r['operation'] == old.SetPhysicalReferenceRequest.PREPARE]
    assert len(calls) == 1 and calls[0]['raw'] == c.template_before
    assert calls[0]['execution_lock_owned'] and calls[0]['reference_lock_owned']


def test_ready_native_prepare_is_atomic_and_unlocks_before_hardware(case):
    c = case
    with guard(c):
        # A different writer thread cannot enter between the original QUERY and PREPARE.
        acquired = []
        def probe():
            got = c.execution.lock.acquire(blocking=False)
            acquired.append(got)
            if got:
                c.execution.lock.release()
        thread = threading.Thread(target=probe)
        thread.start(); thread.join(timeout=1.)
        assert not thread.is_alive() and acquired == [False]
        old.expect(c.native_prepare(), old.PREPARED, True)
    assert c.report['decision'] == 'already_delivered' and c.clock.sleeps == 0
    assert not c.execution.lock._is_owned() and not c.execution.reference.lock._is_owned()
    old.expect(c.pair.call(c.lease.template, old.HW_SERVICE), old.PREPARED, True)
    prepared_once(c)


def test_lag_uses_real_sdk_callback_then_one_native_prepare(case):
    c = case
    c.commit(old.NOW)
    def arrive():
        c.pair.now += 2_000_000
        c.clock.wall += .002
        c.deliver()
    c.clock.hook = arrive
    with guard(c):
        assert c.clock.sleeps == 1
        old.expect(c.native_prepare(), old.PREPARED, True)
    assert c.report['decision'] == 'drained' and c.report['queries'] == 2
    assert c.report['wait_started']['pending_complete'] is False
    assert c.report['last_query']['pending_complete'] is True
    prepared_once(c)


def test_inflight_commit_and_callback_can_run_between_guard_polls(case):
    c = case
    c.execution.pending = dict(transmit=True, stamp=old.NOW,
        step=c.execution.write_step+1, target=c.execution.written.copy(),
        requested=c.execution.written.copy(), sdk_words=np.array([2048]*6+[1000]), motion=False)
    def finish_pending():
        c.commit(old.NOW)
        c.pair.now += 2_000_000
        c.clock.wall += .002
        c.deliver()
    c.clock.hook = finish_pending
    with guard(c):
        assert c.clock.sleeps == 1
        old.expect(c.native_prepare(), old.PREPARED, True)
    assert c.report['waited_for_inflight_write'] is True and c.report['decision'] == 'drained'
    prepared_once(c)


def test_nonzero_velocity_reaches_original_rejection_without_wait(case):
    c = case
    c.execution.command_velocity[0] = .001
    c.pair.environment(velocity=c.execution.command_velocity)
    with guard(c):
        old.expect(c.native_prepare(), old.NOT_STATIONARY)
    assert c.report['decision'] == 'original_without_stationary_commit'
    assert c.clock.sleeps == c.report['queries'] == 0
    prepared_once(c)


def test_missing_delivery_expires_at_source_cap_without_prepare(case):
    c = case
    c.commit(old.NOW)
    def expire():
        c.pair.now += candidate.DRAIN_SOURCE_NS
    c.clock.hook = expire
    with pytest.raises(ValueError, match='PREPARE_DELIVERY_TIMEOUT'):
        with guard(c):
            pytest.fail('missing SDK delivery reached original PREPARE')
    assert c.clock.sleeps == 1 and c.lease.sequence == 0
    assert all(r['operation'] == c.lease.QUERY for r in c.calls)


def test_missing_delivery_expires_at_wall_cap_without_prepare(case):
    c = case
    c.commit(old.NOW)
    def expire():
        c.clock.wall += candidate.DRAIN_WALL_SEC
    c.clock.hook = expire
    with pytest.raises(ValueError, match='PREPARE_DELIVERY_TIMEOUT'):
        with guard(c):
            pytest.fail('stalled source reached original PREPARE')
    assert c.clock.sleeps == 1 and c.lease.sequence == 0
    assert all(r['operation'] == c.lease.QUERY for r in c.calls)


def test_new_commit_during_delivery_wait_is_not_silently_rebound(case):
    c = case
    c.commit(old.NOW)
    def replace_commit():
        c.pair.now += 2_000_000
        c.clock.wall += .002
        c.commit(c.pair.now)
    c.clock.hook = replace_commit
    with pytest.raises(ValueError, match='PREPARE_DELIVERY_COMMITTED_REFERENCE_CHANGED'):
        with guard(c):
            pytest.fail('new commit replaced frozen delivery identity')
    assert c.clock.sleeps == 1 and c.lease.sequence == 0


def test_original_driver_exception_preserves_identity_and_releases_locks(case):
    c = case
    failure = RuntimeError('constructed-original-driver-rpc-failure')
    with pytest.raises(RuntimeError) as caught:
        with guard(c):
            assert c.execution.lock._is_owned() and c.execution.reference.lock._is_owned()
            raise failure
    assert caught.value is failure and c.clock.sleeps == 0 and c.lease.sequence == 0
    assert not c.execution.lock._is_owned() and not c.execution.reference.lock._is_owned()


def test_frozen_schedule_cutoff_precedes_source_wait_cap(case):
    c = case
    scheduled = old.NOW + 20_000_000
    c.wire_plan.joint_trajectory.header.stamp = old.stamp(scheduled)
    c.commit(old.NOW)
    def arrive_at_start():
        c.pair.now = scheduled
        c.clock.wall += .020
        c.deliver()
    c.clock.hook = arrive_at_start
    with pytest.raises(ValueError, match='PREPARE_DELIVERY_TIMEOUT'):
        with guard(c):
            pytest.fail('delivery at the frozen scheduled start reached PREPARE')
    assert c.report['source_deadline_ns'] == scheduled < old.NOW + candidate.DRAIN_SOURCE_NS
    assert c.wire_plan.joint_trajectory.header.stamp.to_nsec() == scheduled
    assert c.lease.sequence == 0 and c.clock.sleeps == 1
    assert all(r['operation'] == c.lease.QUERY for r in c.calls)
