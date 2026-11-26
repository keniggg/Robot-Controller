"""Synchronize the first typed PREPARE with real SDK delivery in isolation."""
from contextlib import contextmanager
import hashlib
import inspect
from pathlib import Path
import textwrap
import threading
import time
from types import MethodType

import numpy as np

from .evidence import reference, write_new
from .virtual_execution_reference import serialized


POLICY = 'isolated_first_prepare_sdk_delivery_v1'
ORIGINAL_SHA256 = 'c0a88b634e4a677abf0b8784ea837bc10e1d402d85019972b063a79d7972ac69'
DRAIN_SOURCE_NS = 100_000_000
DRAIN_WALL_SEC = 2.
MAX_SOURCE_AGE_NS = 500_000_000
DRIVER_PREFIX = '''    request = self._request(self.PREPARE)
    driver = self._state(self._call(self.driver_call,deepcopy(request)),
        (self.PREPARED,),baseline=True)
'''


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock == 'physics')):
        raise ValueError('PREPARE delivery candidate requires isolated qualified physical time')


def _original_and_derived(original):
    source = inspect.getsource(original)
    if hashlib.sha256(source.encode()).hexdigest() != ORIGINAL_SHA256:
        raise ValueError('PREPARE_DELIVERY_ORIGINAL_SOURCE_CHANGED')
    source = textwrap.dedent(source)
    if source.count(DRIVER_PREFIX) != 1:
        raise ValueError('PREPARE_DELIVERY_ORIGINAL_SHAPE_CHANGED')
    derived = source.replace(DRIVER_PREFIX, '    with _prepare_driver_guard(self):\n'
                             + textwrap.indent(DRIVER_PREFIX, '    '))
    return source, derived


def _committed_hold(execution, expected_words, now):
    stamp = execution.write_stamp
    driver = execution.driver
    if (execution.closed or execution.bus.stop_requested or execution.manual
            or execution.active is not None or not driver.acquired
            or stamp <= 0 or execution.last_transmit != stamp or driver.last_committed_stamp != stamp
            or not 0 < driver.last_command_step <= execution.write_step
            or not 0 <= now - stamp <= MAX_SOURCE_AGE_NS):
        return None
    written, target, requested, velocity = (np.asarray(value) for value in (
        execution.written, execution.targets, execution.requested_targets, execution.command_velocity))
    if (any(value.shape != (8,) or not np.isfinite(value).all()
            for value in (written, target, requested, velocity))
            or np.any(velocity != 0.) or not np.array_equal(target, written)):
        return None
    canonical, words = driver.quantize_command(written)
    proposed, proposed_words = driver.quantize_command(requested)
    if (np.asarray(words).shape != (7,) or not np.array_equal(written, canonical)
            or not np.array_equal(written, proposed) or not np.array_equal(words, proposed_words)
            or tuple(words[:6]) != expected_words):
        return None
    return (stamp, tuple(int(x) for x in words), tuple(float(x) for x in written))


def _usable_state(state, lease, now):
    stamps = (state.header.stamp.to_nsec(), state.sdk_stamp_ns,
              state.encoder_stamp_ns, state.controller_stamp_ns)
    return (state.phase == lease.LEGACY and state.output_gated is False
            and state.evidence_valid is True and state.manual_reference is False
            and state.epoch_ns == lease.template.epoch_ns
            and tuple(state.sdk_counts) == tuple(lease.template.baseline_sdk_counts)
            and all(0 < stamp and stamp >= state.epoch_ns
                    and 0 <= now - stamp <= MAX_SOURCE_AGE_NS for stamp in stamps))


@contextmanager
def driver_prepare_guard(node, execution, lease, report):
    """Freeze the write owner only during QUERY and the original driver call."""
    initial_template = serialized(lease.template)
    original_sequence = lease.sequence
    deadlines = lease.local_deadline, lease.outer_deadline
    original_model = lease.model
    original_contract = lease.contract
    scheduled_start = original_contract.wire_plan().joint_trajectory.header.stamp.to_nsec()
    held = None
    source_end = None
    wall_end = time.monotonic() + DRAIN_WALL_SEC
    prior_pending = False
    last_source = None
    while True:
        with execution.lock, execution.reference.lock:
            lease.check_deadline()
            if (getattr(node, '_physical_reference_lease', None) is not None
                    or getattr(node, '_control_reference_epoch_ns', None) != lease.template.epoch_ns
                    or lease.contract is not original_contract or lease.model is not original_model
                    or (lease.local_deadline, lease.outer_deadline) != deadlines
                    or lease.sequence != original_sequence or serialized(lease.template) != initial_template):
                raise ValueError('PREPARE_DELIVERY_BINDING_CHANGED')
            if execution.closed or execution.bus.stop_requested:
                raise ValueError('PREPARE_DELIVERY_STOPPED')
            now = lease.ros_now_ns()
            if last_source is not None and now < last_source:
                raise ValueError('PREPARE_DELIVERY_SOURCE_CLOCK_REVERSED')
            last_source = now
            committed = _committed_hold(execution, tuple(lease.template.baseline_sdk_counts), now)
            if held is not None:
                if held != committed:
                    raise ValueError('PREPARE_DELIVERY_COMMITTED_REFERENCE_CHANGED')
            if source_end is not None and (now >= source_end or time.monotonic() >= wall_end):
                raise ValueError('PREPARE_DELIVERY_TIMEOUT')
            if prior_pending and committed is None:
                raise ValueError('PREPARE_DELIVERY_PENDING_REFERENCE_CHANGED')
            if committed is None:
                report['decision'] = 'original_without_stationary_commit'
                yield
                return
            pending = execution.pending
            if pending is not None and pending['transmit']:
                prior_pending = True
                report['waited_for_inflight_write'] = True
            else:
                response = lease.driver_call(type(lease.template)(operation=lease.QUERY))
                state = response.state
                now = lease.ros_now_ns()
                if now < last_source:
                    raise ValueError('PREPARE_DELIVERY_SOURCE_CLOCK_REVERSED')
                last_source = now
                lease.check_deadline()
                if source_end is not None and (now >= source_end or time.monotonic() >= wall_end):
                    raise ValueError('PREPARE_DELIVERY_TIMEOUT')
                report['queries'] += 1
                report['last_query'] = dict(source_ns=now, sdk_stamp_ns=state.sdk_stamp_ns,
                    encoder_stamp_ns=state.encoder_stamp_ns, controller_stamp_ns=state.controller_stamp_ns,
                    commit_stamp_ns=committed[0], pending_complete=state.pending_complete,
                    stationary=state.stationary, phase=state.phase, code=response.code)
                usable = response.success is True and _usable_state(state, lease, now)
                if (usable and state.pending_complete is True and state.stationary is True
                        and state.sdk_stamp_ns == committed[0]):
                    report['decision'] = 'drained' if source_end is not None else 'already_delivered'
                    yield
                    return
                if not (usable and state.pending_complete is False and state.sdk_stamp_ns < committed[0]):
                    if held is not None or prior_pending:
                        raise ValueError('PREPARE_DELIVERY_WAIT_EVIDENCE_CHANGED')
                    report['decision'] = 'original_without_delivery_lag_evidence'
                    yield
                    return
                if held is None:
                    held = committed
                    report['wait_started'] = dict(report['last_query'])
            if source_end is None:
                source_end = min(now + DRAIN_SOURCE_NS, lease.template.deadline_ns,
                                 lease.template.episode_deadline_ns, scheduled_start)
                if source_end <= now:
                    raise ValueError('PREPARE_DELIVERY_SCHEDULE_EXPIRED')
                report['source_deadline_ns'] = source_end
        # The original writer and actual callback delivery can acquire both locks.
        time.sleep(.005)


def install(node, execution, output, *, enabled=False, qualified_phase=False,
            virtual_execution=False, task_clock='wall'):
    validate_scope(enabled, qualified_phase=qualified_phase,
                   virtual_execution=virtual_execution, task_clock=task_clock)
    if not enabled:
        return lambda: None
    from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
    from .frozen_collision_replay import bound_output

    output = Path(output).absolute()
    if output.resolve() != output or bound_output() not in output.parents:
        raise ValueError('PREPARE delivery output must bind an isolated experiment')
    original = PhysicalReferenceLease.prepare
    source, derived = _original_and_derived(original)
    gateway_prepare = node._prepare_physical_reference_lease
    if getattr(gateway_prepare, '__isolated_prepare_delivery__', False):
        raise ValueError('PREPARE delivery candidate already installed')
    output.mkdir()
    (output/'original_prepare.py').write_text(source)
    derived_path = output/'derived_prepare.py'
    derived_path.write_text(derived)
    code = compile(derived, str(derived_path), 'exec')
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY,
        source=reference(__file__), original_source=reference(inspect.getsourcefile(original)),
        original_callable_sha256=ORIGINAL_SHA256, derivative=reference(derived_path),
        source_wait_ns=DRAIN_SOURCE_NS, real_wall_wait_sec=DRAIN_WALL_SEC, default='off',
        original_deadlines_renewed=False, original_driver_prepare_retried=False,
        physics_and_production_source_modified=False))
    previous = vars(node).get('_prepare_physical_reference_lease')
    had_previous = '_prepare_physical_reference_lease' in vars(node)
    sequence = 0
    gateway_lock = threading.Lock()

    def prepare_gateway(self, lease):
        if not gateway_lock.acquire(blocking=False):
            raise ValueError('PREPARE delivery gateway already preparing a lease')
        try:
            return prepare_one(self, lease)
        finally:
            gateway_lock.release()

    def prepare_one(self, lease):
        nonlocal sequence
        if (type(lease) is not PhysicalReferenceLease or 'prepare' in vars(lease)
                or getattr(lease.prepare, '__func__', None) is not original):
            raise ValueError('PREPARE delivery requires the original typed lease method')
        sequence += 1
        report = dict(schema=1, policy=POLICY, binding_id=lease.template.binding_id,
            issued_ns=lease.template.issued_ns, deadline_ns=lease.template.deadline_ns,
            episode_deadline_ns=lease.template.episode_deadline_ns, queries=0, passed=False)
        report_path = output/('%06d.json' % sequence)
        environment = dict(original.__globals__)
        environment['_prepare_driver_guard'] = lambda owner: driver_prepare_guard(self, execution, owner, report)
        exec(code, environment)
        lease.prepare = MethodType(environment['prepare'], lease)
        began = time.monotonic()
        try:
            value = gateway_prepare(lease)
            report['passed'] = True
            return value
        except BaseException as exc:
            report['failure'] = type(exc).__name__ + ': ' + str(exc)
            raise
        finally:
            del lease.prepare
            report['wall_sec'] = time.monotonic() - began
            write_new(report_path, report)

    prepare_gateway.__isolated_prepare_delivery__ = True
    installed = MethodType(prepare_gateway, node)
    node._prepare_physical_reference_lease = installed

    def restore():
        if gateway_lock.locked() or node._prepare_physical_reference_lease is not installed:
            raise RuntimeError('PREPARE delivery gateway hook replaced')
        if had_previous:
            node._prepare_physical_reference_lease = previous
        else:
            del node._prepare_physical_reference_lease

    return restore
