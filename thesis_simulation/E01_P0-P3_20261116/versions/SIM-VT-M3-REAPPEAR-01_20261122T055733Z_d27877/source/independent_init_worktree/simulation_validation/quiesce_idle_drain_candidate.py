"""Default-off isolated wait for real SDK callbacks after native quiescence.

Only the already-terminal ACTIVE_IDLE branch is extended. Original QUERY,
QUIESCE and caller success predicates remain in use; no command is suppressed.
"""
from functools import wraps
import difflib
import hashlib
import inspect
import math
from pathlib import Path
import textwrap
import time
from types import MethodType

from .evidence import reference, write_new

POLICY = 'isolated_quiesce_terminal_idle_drain_v1'
DRAIN_BUDGET_NS = 100_000_000
ORIGINAL_QUIESCE_SHA256 = 'acb8c6fcfd48b546a38eaa3ff3ec2eb610788ffbce28d14673abd0804c14b365'


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock == 'physics')):
        raise ValueError('quiesce idle drain requires qualified isolated physical-time execution')


def _api():
    from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
    from alicia_flexible_grasp.robot.physical_reference_contract import PhysicalReferenceError, message_bytes
    return PhysicalReferenceLease, PhysicalReferenceError, message_bytes


def _fail(code):
    raise _api()[1]('QUIESCE_IDLE_DRAIN_'+code)


def _snapshot(lease):
    _, _, raw = _api()
    now, mono = lease.ros_now_ns(), lease.clock()
    if (type(now) is not int or isinstance(mono, bool)
            or not isinstance(mono, (int, float)) or not math.isfinite(mono)):
        _fail('INVALID_CLOCK')
    return dict(lease=lease, template=lease.template, template_bytes=raw(lease.template),
        contract=lease.contract, contract_repr=repr(lease.contract),
        model=lease.model, model_repr=repr(lease.model),
        action=lease.armed_envelope,
        action_bytes=raw(lease.armed_envelope) if lease.armed_envelope is not None else None,
        local_deadline=lease.local_deadline, outer_deadline=lease.outer_deadline,
        clock=lease.clock, ros_now_ns=lease.ros_now_ns, query=lease.query,
        endpoints=(lease.driver_call, lease.hardware_call),
        validators=(lease._state, lease._call, lease.check_deadline),
        entered_ns=now, entered_clock=mono, last_ns=now, last_clock=mono,
        deadline_ns=min(lease.template.deadline_ns, lease.template.episode_deadline_ns),
        deadline_clock=min(lease.local_deadline, lease.outer_deadline))


def _check(lease, locked):
    _, _, raw = _api()
    if (lease is not locked['lease'] or lease.template is not locked['template']
            or raw(lease.template) != locked['template_bytes']
            or lease.contract is not locked['contract'] or repr(lease.contract) != locked['contract_repr']
            or lease.model is not locked['model'] or repr(lease.model) != locked['model_repr']
            or lease.armed_envelope is not locked['action']
            or (raw(lease.armed_envelope) if lease.armed_envelope is not None else None) != locked['action_bytes']
            or lease.local_deadline != locked['local_deadline'] or lease.outer_deadline != locked['outer_deadline']
            or lease.clock != locked['clock'] or lease.ros_now_ns != locked['ros_now_ns']
            or lease.query != locked['query']
            or (lease.driver_call, lease.hardware_call) != locked['endpoints']
            or (lease._state, lease._call, lease.check_deadline) != locked['validators']):
        _fail('BINDING_CHANGED')
    lease.check_deadline()
    now, mono = lease.ros_now_ns(), lease.clock()
    if (type(now) is not int or isinstance(mono, bool)
            or not isinstance(mono, (int, float)) or not math.isfinite(mono)
            or now < locked['last_ns'] or mono < locked['last_clock']):
        _fail('CLOCK_REVERSED_OR_INVALID')
    locked['last_ns'], locked['last_clock'] = now, mono
    if now >= locked['deadline_ns'] or mono >= locked['deadline_clock']:
        _fail('TIMEOUT')
    return now, mono


def _audit_clock(call):
    try:
        value = call()
        if type(value) in (int, float) and math.isfinite(value):
            return value
        return dict(invalid_value=repr(value))
    except BaseException as exc:
        return dict(error_type=type(exc).__name__, error=str(exc))


def _record_states(lease, states, report):
    _, _, raw = _api()
    rows = []
    for state in states:
        data = raw(state)
        rows.append(dict(serialized_hex=data.hex(), sha256=hashlib.sha256(data).hexdigest(),
            source_ns=state.header.stamp.to_nsec(), phase=int(state.phase), code=state.code,
            binding_id=state.binding_id, goal_token=state.goal_token, action_goal_id=state.action_goal_id,
            goal_terminal=bool(state.goal_terminal), goal_status=int(state.goal_status),
            goal_error_code=int(state.goal_error_code), pending_complete=bool(state.pending_complete),
            stationary=bool(state.stationary), sdk_counts=list(state.sdk_counts),
            sdk_stamp_ns=int(state.sdk_stamp_ns), request_sequence=int(state.request_sequence),
            last_command_sequence=int(state.last_command_sequence)))
    # Read after the states: the physical owner may advance while QUERY runs.
    report.setdefault('queries', []).append(dict(observed_source_ns=_audit_clock(lease.ros_now_ns),
        observed_clock=_audit_clock(lease.clock), states=rows))


def _terminal_reference(state):
    return (tuple(state.sdk_counts), tuple(state.physical_reference_rad),
        tuple(state.wire_positions_rad), state.action_goal_id, state.action_goal_stamp_ns,
        state.goal_token, state.goal_status, state.goal_error_code)


def drain_idle(lease, states, report, *, _entry=None):
    """Wait on original QUERY only; states must be its just-returned results.

    The exported entry supports isolated real-native fixtures. It neither
    advances source time nor delivers callbacks itself. A late ready response
    is rejected, including when the original query validated before the cap.
    """
    locked = _entry if _entry is not None else _snapshot(lease)
    if not report.get('queries'):
        _record_states(lease, states, report)
    if (len(states) != 2 or not all(s.phase == lease.ACTIVE_IDLE and s.goal_terminal for s in states)
            or states[0].goal_status != states[1].goal_status
            or states[0].goal_error_code != states[1].goal_error_code
            or tuple(states[0].sdk_counts) != tuple(states[1].sdk_counts)):
        _fail('ENTRY_INVALID')
    # The original absolute deadlines and identity were frozen before QUERY.
    # Start the additional budget once, at selection of this narrow branch;
    # audit IO and the first original QUERY do not consume that new budget.
    now, mono = _check(lease, locked)
    locked['entered_ns'], locked['entered_clock'] = now, mono
    locked['deadline_ns'] = min(locked['deadline_ns'], now+DRAIN_BUDGET_NS)
    locked['deadline_clock'] = min(locked['deadline_clock'], mono+DRAIN_BUDGET_NS/1e9)
    references = tuple(_terminal_reference(s) for s in states)
    report.update(drain_entered=True, entered_ns=locked['entered_ns'],
        entered_clock=locked['entered_clock'], drain_deadline_ns=locked['deadline_ns'],
        drain_deadline_clock=locked['deadline_clock'], local_deadline=locked['local_deadline'],
        outer_deadline=locked['outer_deadline'], retained_terminal_references=references)
    while True:
        now, mono = _check(lease, locked)
        if (len(states) != 2 or not all(s.phase == lease.ACTIVE_IDLE and s.goal_terminal for s in states)):
            _fail('PHASE_OR_TERMINAL_CHANGED')
        if tuple(_terminal_reference(s) for s in states) != references:
            _fail('TERMINAL_REFERENCE_CHANGED')
        if all(s.pending_complete and s.stationary for s in states):
            report.update(drained_ns=now, drained_clock=mono)
            return states
        time.sleep(.002)
        _check(lease, locked)
        states = lease.query(phases=(lease.ACTIVE_IDLE, lease.EXECUTING), armed=True)
        _record_states(lease, states, report)
        # _check at the loop head samples after both original endpoint calls.


def _derived(original):
    source = inspect.getsource(original)
    if hashlib.sha256(source.encode()).hexdigest() != ORIGINAL_QUIESCE_SHA256:
        _fail('ORIGINAL_SOURCE_CHANGED')
    text = textwrap.dedent(source)
    query = '    states = self.query(phases=(self.ACTIVE_IDLE, self.EXECUTING), armed=True)\n'
    reject = '    if any(s.phase != self.EXECUTING or not s.goal_terminal for s in states):\n'
    if text.count(query) != 1 or text.count(reject) != 1:
        _fail('ORIGINAL_SHAPE_CHANGED')
    derived = text.replace(query, query+'    _candidate_observe(self, states)\n').replace(reject,
        '    if all(s.phase == self.ACTIVE_IDLE and s.goal_terminal for s in states):\n'
        '        return _candidate_drain(self, states)\n'+reject)
    return source, derived


def bind_quiesce(lease, output):
    """Bind one real lease after prepare; return an exact instance restore."""
    lease_type, _, raw = _api()
    original = lease_type.quiesce
    if (type(lease) is not lease_type or 'quiesce' in vars(lease)
            or getattr(lease.quiesce, '__func__', None) is not original):
        _fail('ORIGINAL_INSTANCE_REQUIRED')
    source, derived = _derived(original)
    output = Path(output)
    output.mkdir()
    (output/'original_quiesce.py').write_text(source)
    (output/'derived_quiesce.py').write_text(derived)
    (output/'derivative.patch').write_text(''.join(difflib.unified_diff(
        textwrap.dedent(source).splitlines(True), derived.splitlines(True),
        fromfile='original_quiesce', tofile='isolated_quiesce')))
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY,
        original_source=reference(inspect.getsourcefile(original)),
        original_quiesce=reference(output/'original_quiesce.py'),
        derived_quiesce=reference(output/'derived_quiesce.py'), patch=reference(output/'derivative.patch'),
        drain_budget_ns=DRAIN_BUDGET_NS, production_source_modified=False,
        production_class_modified=False, raw_query_requests_captured=False))
    sequence = 0
    active = False

    @wraps(lease.quiesce)
    def quiesce():
        nonlocal sequence, active
        if active:
            _fail('REENTRANT')
        active = True
        sequence += 1
        prefix = output/('%06d' % sequence)
        report = dict(schema=1, policy=POLICY, passed=False, drain_entered=False, queries=[],
            raw_query_requests_captured=False, historical_raw_request_replay=False,
            source_timestamps_changed=False, keepalives_suppressed=False,
            native_predicates_changed=False, arm_or_quiesce_retried=False,
            drain_budget_ns=DRAIN_BUDGET_NS, acceptance_scope='handoff only; not physical task success')
        began = time.perf_counter_ns()
        failure = None
        try:
            entry = _snapshot(lease)
            report.update(call_source_ns=entry['entered_ns'], call_clock=entry['entered_clock'],
                binding_id=lease.template.binding_id, episode_id=lease.template.episode_id,
                goal_token=lease.template.goal_token, model_sha256=lease.model.model_sha256,
                source_bias_sha256=lease.model.digest, source_bias_model_repr=entry['model_repr'],
                proof_sha256=lease.contract.proof_sha256,
                wire_trajectory_sha256=lease.contract.wire_trajectory_sha256,
                physical_trajectory_sha256=lease.contract.physical_trajectory_sha256)
            for name, data in (('template.bin', entry['template_bytes']),
                    ('action_goal.bin', entry['action_bytes']),
                    ('wire_plan.bin', lease.contract.wire_robot_bytes),
                    ('physical_plan.bin', lease.contract.physical_robot_bytes)):
                if data is None:
                    report[name] = None
                    continue
                path = prefix.with_name(prefix.name+'_'+name)
                with path.open('xb') as stream:
                    stream.write(data)
                report[name] = reference(path)
            namespace = dict(original.__globals__)
            namespace['_candidate_observe'] = lambda owner, states: _record_states(owner, states, report)
            namespace['_candidate_drain'] = lambda owner, states: drain_idle(owner, states, report, _entry=entry)
            exec(compile(derived, str(output/'derived_quiesce.py'), 'exec'), namespace)
            states = namespace['quiesce'](lease)
            report.update(passed=True, returned_state_sha256=[hashlib.sha256(raw(s)).hexdigest() for s in states])
            return states
        except BaseException as exc:
            failure = exc
            report.update(error_type=type(exc).__name__, error=str(exc))
            raise
        finally:
            active = False
            report.update(completed_source_ns=_audit_clock(lease.ros_now_ns),
                completed_clock=_audit_clock(lease.clock),
                host_elapsed_ns=time.perf_counter_ns()-began, lifecycle_cleared=True)
            try:
                write_new(prefix.with_suffix('.json'), report)
            except BaseException as audit_error:
                if failure is None:
                    raise
                if hasattr(failure, 'add_note'):
                    failure.add_note('quiesce audit write failed: '+repr(audit_error))

    lease.quiesce = quiesce

    def restore():
        if active or lease.quiesce is not quiesce:
            _fail('RESTORE_ACTIVE_OR_REPLACED')
        del lease.quiesce
    return restore


def install(node, output, *, enabled=False, qualified_phase=False,
            virtual_execution=False, task_clock='wall'):
    validate_scope(enabled, qualified_phase=qualified_phase,
        virtual_execution=virtual_execution, task_clock=task_clock)
    if not enabled:
        return lambda: None
    from .frozen_collision_replay import bound_output
    root = bound_output()
    output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('quiesce idle drain output must bind the verified isolated experiment')
    original_prepare = node._prepare_physical_reference_lease
    if getattr(original_prepare, '__isolated_quiesce_idle_drain__', False):
        _fail('ALREADY_INSTALLED')
    output.mkdir()
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY, enabled=True,
        default='off', source=reference(__file__), drain_budget_ns=DRAIN_BUDGET_NS,
        original_quiesce_callable_sha256=ORIGINAL_QUIESCE_SHA256,
        scope=dict(qualified_phase=True, virtual_execution=True, task_clock='physics')))
    restores = []

    @wraps(original_prepare)
    def prepare(self, lease):
        result = original_prepare(lease)
        restores.append(bind_quiesce(lease, output/('lease_%06d' % (len(restores)+1))))
        return result

    had_prepare = '_prepare_physical_reference_lease' in vars(node)
    previous = vars(node).get('_prepare_physical_reference_lease')
    prepare.__isolated_quiesce_idle_drain__ = True
    installed = MethodType(prepare, node)
    node._prepare_physical_reference_lease = installed

    def restore():
        if node._prepare_physical_reference_lease is not installed:
            _fail('PREPARE_REPLACED')
        for undo in reversed(restores):
            undo()
        if had_prepare:
            node._prepare_physical_reference_lease = previous
        else:
            del node._prepare_physical_reference_lease
    return restore
