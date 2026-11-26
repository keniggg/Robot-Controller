"""Default-off, bounded suppression of optional SDK keepalives during ARM.

The original instance-bound ARM callable and native predicates stay unchanged.
Already committed SDK messages must reach their real subscribers. Only a new,
same-word stationary keepalive may be withheld at the actual commit boundary.
"""
from contextlib import contextmanager
from functools import wraps
import hashlib
import inspect
import math
from pathlib import Path
import time
from types import MethodType

import numpy as np

from .evidence import reference, write_new


POLICY = 'isolated_arm_same_word_commit_barrier_v1'
DRAIN_BUDGET_NS = 100_000_000
BINDING_FIELDS = ('binding_id', 'owner_token', 'epoch_ns', 'selection_generation',
    'plan_sha256', 'model_sha256', 'deadline_ns', 'episode_id',
    'episode_deadline_ns', 'previous_binding_id')


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock == 'physics')):
        raise ValueError('ARM write barrier requires qualified isolated physical-time execution')


def _api():
    from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
    from alicia_flexible_grasp.robot.physical_reference_contract import (
        message_bytes, validate_dual_reference)
    return PhysicalReferenceLease, message_bytes, validate_dual_reference


class ArmWriteBarrier:
    def __init__(self, execution, node, output):
        self.execution = execution
        self.node = node
        self.output = Path(output)
        self.active = None
        self.sequence = 0
        self.suppressed = 0

    def _check(self, transaction):
        e = self.execution
        lease = transaction['lease']
        _, message_bytes, _ = _api()
        if (e.closed or e.bus.stop_requested or e.manual or e.active is not None
                or getattr(self.node, '_physical_reference_lease', None) is not lease
                or getattr(self.node, '_control_reference_epoch_ns', None) != lease.model.epoch_ns
                or lease.contract is not transaction['contract']
                or lease.model is not transaction['model']
                or message_bytes(lease.template) != transaction['template_bytes']
                or message_bytes(transaction['action']) != transaction['action_bytes']
                or (lease.armed_envelope is not None
                    and message_bytes(lease.armed_envelope) != transaction['action_bytes'])
                or lease.local_deadline != transaction['local_deadline']
                or lease.outer_deadline != transaction['outer_deadline']):
            raise ValueError('ARM_WRITE_BARRIER_BINDING_CHANGED')
        lease.check_deadline()
        now = e.bus.now_ns
        if (type(now) is not int
                or not transaction['entered_ns'] <= now < transaction['deadline_ns']):
            raise ValueError('ARM_WRITE_BARRIER_DEADLINE')
        if (not e.driver.acquired or e.write_stamp != transaction['write_stamp']
                or e.driver.last_committed_stamp != e.write_stamp
                or e.last_transmit != e.write_stamp or e.write_stamp <= 0
                or not 0 <= now-e.write_stamp <= 500_000_000
                or e.driver.last_command_step <= 0
                or e.driver.last_command_step > e.write_step):
            raise ValueError('ARM_WRITE_BARRIER_ACTUAL_WRITE_CHANGED')
        return now

    def _stationary(self, transaction, target, requested, velocity):
        e = self.execution
        vectors = [np.asarray(v, dtype=float) for v in
                   (e.written, target, requested, velocity)]
        if (any(v.shape != (8,) or not np.isfinite(v).all() for v in vectors)
                or np.any(vectors[3] != 0.)
                or not np.array_equal(vectors[0], transaction['written'])
                or not np.array_equal(vectors[1], vectors[0])):
            raise ValueError('ARM_WRITE_BARRIER_MOVING_OR_CHANGED_COMMAND')
        canonical, words = e.driver.quantize_command(vectors[0])
        proposed, proposed_words = e.driver.quantize_command(vectors[2])
        if (np.asarray(words).shape != (7,) or np.asarray(proposed_words).shape != (7,)
                or not np.array_equal(canonical, vectors[0])
                or not np.array_equal(proposed, vectors[0])
                or not np.array_equal(words, proposed_words)
                or tuple(int(x) for x in words) != transaction['words']):
            raise ValueError('ARM_WRITE_BARRIER_SDK_WORDS_CHANGED')
        # A gated map returns the retained decoded value instead of the prior
        # raw reference. The actual eight-axis command and all seven SDK words
        # must stay exact; harmless codec roundoff is not new physical motion.

    def _states(self, transaction, *, draining=False):
        e = self.execution
        lease = transaction['lease']
        self._check(transaction)
        states = e.reference.snapshot_states()
        # Snapshot first, then read the owner's clock: callbacks can publish
        # a newer valid state while the physical owner advances concurrently.
        now = self._check(transaction)
        phases = tuple(int(s.phase) for s in states)
        allowed = ((lease.ACTIVE_IDLE, lease.ACTIVE_IDLE),)
        if not draining:
            allowed += ((lease.ACTIVE_IDLE, lease.ARMED), (lease.ARMED, lease.ARMED))
        if len(states) != 2 or phases not in allowed:
            raise ValueError('ARM_WRITE_BARRIER_PHASE_CHANGED')
        for state in states:
            if (any(getattr(state, field) != getattr(lease.template, field)
                    for field in BINDING_FIELDS)
                    or tuple(state.bias_rad) != tuple(lease.model.bias_rad)
                    or tuple(state.sdk_counts) != transaction['words'][:6]
                    or state.evidence_valid is not True or state.manual_reference
                    or not 0 <= now-state.header.stamp.to_nsec() <= 500_000_000
                    or not 0 < state.sdk_stamp_ns <= transaction['write_stamp']
                    or state.output_gated != (state.phase == lease.ARMED)):
                raise ValueError('ARM_WRITE_BARRIER_SOURCE_BINDING_INVALID')
            if state.phase == lease.ARMED:
                if (any(getattr(state, field) != getattr(lease.template, field)
                        for field in ('goal_token', 'proof_sha256',
                            'physical_trajectory_sha256', 'wire_trajectory_sha256'))
                        or state.action_goal_id != transaction['action'].goal_id.id
                        or state.action_goal_stamp_ns != transaction['action'].goal_id.stamp.to_nsec()):
                    raise ValueError('ARM_WRITE_BARRIER_ARMED_GOAL_CHANGED')
        return states

    def suppress_commit(self, pending, actual):
        """Called under execution.lock, AFTER the owner's exact ctrl write check."""
        transaction = self.active
        if transaction is None or not pending['transmit']:
            return False
        self._states(transaction)
        if (pending['motion'] or pending['stamp'] != self.execution.bus.now_ns
                or pending['step'] != self.execution.write_step+1):
            raise ValueError('ARM_WRITE_BARRIER_PENDING_COMMAND_INVALID')
        self._stationary(transaction, actual, pending['requested'],
                         self.execution.command_velocity)
        if (not np.array_equal(pending['target'], actual)
                or pending['sdk_words'] is None
                or tuple(int(x) for x in pending['sdk_words']) != transaction['words']):
            raise ValueError('ARM_WRITE_BARRIER_PENDING_WORDS_CHANGED')
        self.suppressed += 1
        transaction['report']['suppressed'].append(dict(
            source_ns=self.execution.bus.now_ns, next_real_step=pending['step'],
            retained_write_stamp_ns=transaction['write_stamp']))
        return True

    @contextmanager
    def context(self, lease, action_goal):
        """Drain for <=0.1 source second; ARM retains its original time bounds."""
        lease_type, message_bytes, validate_dual = _api()
        e = self.execution
        transaction = None
        report = dict(schema=1, policy=POLICY, passed=False, suppressed=[], polls=0,
            source_timestamps_changed=False, action_bytes_changed=False,
            native_arm_predicates_changed=False, original_arm_retried=False,
            drain_budget_ns=DRAIN_BUDGET_NS, hardware_connected=False,
            acceptance_scope='ARM scheduling component only; not physical task success',
            host_watchdog='unchanged experiment owner finite watchdog')
        began = time.perf_counter_ns()
        with e.lock:
            self.sequence += 1
            number = self.sequence
        prefix = self.output/('%06d' % number)
        try:
            if type(lease) is not lease_type or lease.armed_envelope is not None:
                raise ValueError('ARM_WRITE_BARRIER_TYPED_UNCONSUMED_LEASE_REQUIRED')
            contract = validate_dual(lease.contract)
            if message_bytes(action_goal.goal) != message_bytes(contract.action_goal()):
                raise ValueError('ARM_WRITE_BARRIER_ACTION_CHANGED')
            start_ns = lease.validate_action_budget(action_goal)
            action_bytes = message_bytes(action_goal)
            template_bytes = message_bytes(lease.template)
            from alicia_flexible_grasp.robot.following_model import source_bias_model_record
            # Save the actual envelope, without rebuilding its ID or timestamps.
            for suffix, raw in (('action_goal.bin', action_bytes),
                    ('template.bin', template_bytes), ('wire_plan.bin', contract.wire_robot_bytes),
                    ('physical_plan.bin', contract.physical_robot_bytes)):
                path = prefix.with_name(prefix.name+'_'+suffix)
                with path.open('xb') as stream: stream.write(raw)
                report[suffix] = reference(path)
            report.update(model=source_bias_model_record(lease.model),
                proof_sha256=contract.proof_sha256, proof_kind=contract.proof_kind,
                wire_trajectory_sha256=contract.wire_trajectory_sha256,
                physical_trajectory_sha256=contract.physical_trajectory_sha256,
                wire_audit_json=contract.wire_audit_json,
                physical_audit_json=contract.physical_audit_json,
                wire_reference=contract.wire_reference, physical_reference=contract.physical_reference)
            with e.lock:
                if self.active is not None:
                    raise ValueError('ARM_WRITE_BARRIER_REENTRANT')
                now = e.bus.now_ns
                if type(now) is not int or not math.isfinite(lease.clock()):
                    raise ValueError('ARM_WRITE_BARRIER_INVALID_CLOCK')
                written = np.asarray(e.written, dtype=float).copy()
                canonical, words = e.driver.quantize_command(written)
                transaction = dict(lease=lease, model=lease.model, contract=contract,
                    action=action_goal, action_bytes=action_bytes, template_bytes=template_bytes,
                    entered_ns=now, deadline_ns=min(start_ns,
                        lease.template.deadline_ns, lease.template.episode_deadline_ns),
                    drain_deadline_ns=min(now+DRAIN_BUDGET_NS, start_ns,
                        lease.template.deadline_ns, lease.template.episode_deadline_ns),
                    local_deadline=lease.local_deadline, outer_deadline=lease.outer_deadline,
                    written=written,
                    words=tuple(int(x) for x in words), write_stamp=e.write_stamp, report=report)
                self._check(transaction)
                if not np.array_equal(canonical, written):
                    raise ValueError('ARM_WRITE_BARRIER_NONCANONICAL_WRITE')
                self._stationary(transaction, e.targets, e.requested_targets, e.command_velocity)
                self._states(transaction, draining=True)
                self.active = transaction
                report.update(entered_ns=now, deadline_ns=transaction['deadline_ns'],
                    drain_deadline_ns=transaction['drain_deadline_ns'],
                    fixed_start_ns=start_ns, retained_write_stamp_ns=e.write_stamp,
                    retained_sdk_words=list(transaction['words']),
                    pending_at_entry=bool(e.pending and e.pending['transmit']))
            while True:
                with e.lock:
                    states = self._states(transaction, draining=True)
                    if e.bus.now_ns >= transaction['drain_deadline_ns']:
                        raise ValueError('ARM_WRITE_BARRIER_DRAIN_TIMEOUT')
                    report['polls'] += 1
                    ready = all(s.pending_complete is True and s.stationary is True
                        and s.sdk_stamp_ns == transaction['write_stamp'] for s in states)
                    if ready:
                        report['drained_source_ns'] = e.bus.now_ns
                        break
                # Real host sleep only yields; the physical owner/real subscriber
                # retain their clocks and delivery. No query or cache is forged.
                time.sleep(.001)
            yield
            with e.lock:
                states = self._states(transaction)
                if any(s.phase != lease.ARMED for s in states):
                    raise ValueError('ARM_WRITE_BARRIER_ORIGINAL_ARM_NOT_COMPLETE')
                report['passed'] = True
        except BaseException as exc:
            report['error'] = repr(exc)
            raise
        finally:
            with e.lock:
                if transaction is not None and self.active is transaction:
                    self.active = None
                report['exit_source_ns'] = e.bus.now_ns
                report['lifecycle_cleared'] = transaction is None or self.active is not transaction
            report['real_wall_elapsed_sec'] = (time.perf_counter_ns()-began)/1e9
            write_new(prefix.with_suffix('.json'), report)


def install(node, execution, output, *, enabled=False, qualified_phase=False,
            virtual_execution=False, task_clock='wall'):
    validate_scope(enabled, qualified_phase=qualified_phase,
                   virtual_execution=virtual_execution, task_clock=task_clock)
    if not enabled:
        return lambda: None
    from .frozen_collision_replay import bound_output
    root = bound_output()
    output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('ARM barrier output must bind the verified isolated experiment')
    if (not execution.arm_write_barrier_candidate
            or execution.arm_write_barrier is not None):
        raise ValueError('ARM write barrier execution flag/installation mismatch')
    lease_type, _, _ = _api()
    original_prepare = node._prepare_physical_reference_lease
    original_arm = lease_type.arm
    if getattr(original_prepare, '__isolated_arm_write_barrier__', False):
        raise ValueError('ARM write barrier already installed')
    output.mkdir()
    manager = ArmWriteBarrier(execution, node, output)
    execution.arm_write_barrier = manager
    installed_leases = []
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY,
        enabled=True, default='off', source=reference(__file__),
        original_arm_source=reference(inspect.getsourcefile(original_arm)),
        original_arm_callable_sha256=hashlib.sha256(inspect.getsource(original_arm).encode()).hexdigest(),
        production_source_modified=False, production_class_modified=False,
        original_arm_callable_modified=False, drain_budget_ns=DRAIN_BUDGET_NS,
        scope=dict(qualified_phase=True, virtual_execution=True, task_clock='physics')))

    @wraps(original_prepare)
    def prepare(self, lease):
        result = original_prepare(lease)
        if (type(lease) is not lease_type or getattr(lease.arm, '__func__', None) is not original_arm
                or 'arm' in vars(lease)):
            raise ValueError('ARM barrier requires unchanged instance-bound original arm')
        bound_arm = lease.arm
        @wraps(bound_arm)
        def arm(action_goal):
            with manager.context(lease, action_goal):
                return bound_arm(action_goal)
        lease.arm = arm
        installed_leases.append((lease, arm))
        return result

    had_prepare = '_prepare_physical_reference_lease' in vars(node)
    prior_prepare = vars(node).get('_prepare_physical_reference_lease')
    prepare.__isolated_arm_write_barrier__ = True
    installed_prepare = MethodType(prepare, node)
    node._prepare_physical_reference_lease = installed_prepare

    def restore():
        with execution.lock:
            if (manager.active is not None or node._prepare_physical_reference_lease is not installed_prepare
                    or execution.arm_write_barrier is not manager
                    or any(lease.arm is not arm for lease, arm in installed_leases)):
                raise RuntimeError('cannot restore active or replaced ARM write barrier')
            for lease, arm in installed_leases:
                del lease.arm
            if had_prepare: node._prepare_physical_reference_lease = prior_prepare
            else: del node._prepare_physical_reference_lease
            execution.arm_write_barrier = None
    return restore
