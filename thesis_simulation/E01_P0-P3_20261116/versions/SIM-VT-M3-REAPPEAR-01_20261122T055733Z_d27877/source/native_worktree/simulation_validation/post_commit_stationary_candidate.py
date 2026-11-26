"""Default-off isolated reconfirmation after the original same-word COMMIT.

The original SDK observer can lose its stationary history when ordinary
keepalives resume after a gated interval. Wait for its actual post-COMMIT
receipts and original stationary predicate before creating an action envelope.
No source sample, deadline, trajectory, keepalive or ARM predicate is changed.
"""
import ast
import difflib
from functools import wraps
import hashlib
import inspect
import math
from pathlib import Path
import textwrap
import threading
import time
from types import MethodType, SimpleNamespace

from .evidence import reference, write_new
from .frozen_collision_replay import bound_output


POLICY = 'isolated_post_commit_original_stationary_v1'
EXPECTED_HANDLER_SHA256 = '2ca0f4b78895647ef6bccc2bfe27dfd2833da267046020193b97eac5b7928d0c'
INSERTION = '        lease.commit()\n'
ADDITION = '        _isolated_post_commit_stationary(self, lease)\n'


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock == 'physics')):
        raise ValueError('post-COMMIT stationary candidate requires qualified isolated physical-time execution')


def _api():
    import rospy
    from alicia_flexible_grasp.robot.physical_reference_client import PhysicalReferenceLease
    from alicia_flexible_grasp.robot.physical_reference_contract import message_bytes
    from alicia_flexible_grasp.robot.observation_path_guard import ObservationPathError
    return SimpleNamespace(rospy=rospy, lease_type=PhysicalReferenceLease,
        message_bytes=message_bytes, error=ObservationPathError)


def wait_post_commit_stationary(node, lease, *, audit=None):
    """Observe original evidence under fixed bounds; never drive source time.

The existing controller-sync timeout is reused as a resource budget for this
NEW wait, capped by the original lease deadline and already fixed trajectory
start. A stable pre-COMMIT cache is insufficient: each endpoint must observe a
successful SDK write whose source stamp is after this invocation's boundary.
    Later races remain subject to the unchanged ARM admission, without retries.
    Frozen source time remains bounded by the experiment owner's existing
    finite host watchdogs; this helper does not renew or replace those bounds.
"""
    api = _api()
    report = dict(schema=1, policy=POLICY, accepted=False, polls=0,
        source_timestamps_changed=False, stationary_evidence_synthesized=False,
        keepalive_changed=False, trajectory_start_changed=False,
        lease_deadlines_changed=False, arm_predicates_changed=False,
        action_submitted=False, downstream_arm_retry=False,
        acceptance_scope='helper snapshot only; original final controller check and ARM still required',
        frozen_source_host_bound='existing experiment-owner finite watchdogs; not renewed here',
        timeout_origin='existing controller-sync timeout reused for NEW post-COMMIT wait',
        transitions=[], transitions_dropped=0)
    wall_started = time.perf_counter()
    try:
        if (type(lease) is not api.lease_type
                or getattr(node, '_physical_reference_lease', None) is not lease
                or lease.armed_envelope is not None):
            raise api.error('POST_COMMIT_STATIONARY_LEASE_INVALID')
        lease.check_deadline()
        contract = lease.contract
        template_bytes = api.message_bytes(lease.template)
        template_sha256 = hashlib.sha256(template_bytes).hexdigest()
        model = lease.model
        local_deadline = lease.local_deadline
        outer_deadline = lease.outer_deadline
        boundary = lease.ros_now_ns()
        started = lease.clock()
        start_ns = contract.wire_plan().joint_trajectory.header.stamp.to_nsec()
        if (type(boundary) is not int or boundary <= 0 or type(start_ns) is not int
                or start_ns <= boundary or type(started) not in (int, float)
                or not math.isfinite(started)):
            raise api.error('POST_COMMIT_STATIONARY_START_OR_CLOCK_INVALID')
        cfg = api.rospy.get_param('/robot', {})
        timeout = cfg.get('strict_execution_controller_sync_timeout_sec', 2.)
        duration = cfg.get('strict_execution_controller_sync_duration_sec', .30)
        if (type(timeout) not in (int, float) or type(duration) not in (int, float)
                or not all(math.isfinite(v) for v in (timeout, duration))
                or not .05 <= duration < timeout <= 3.):
            raise api.error('POST_COMMIT_STATIONARY_TIMING_INVALID')
        deadline = min(started+timeout, local_deadline, started+(start_ns-boundary)*1e-9)
        names = tuple(node.joint_names[:-1])
        baseline = tuple(lease.template.baseline_sdk_counts)
        if (len(names) != 6 or len(set(names)) != 6 or len(baseline) != 6
                or any(type(v) is not int or not 0 <= v <= 4095 for v in baseline)):
            raise api.error('POST_COMMIT_STATIONARY_BASELINE_INVALID')
        report.update(boundary_source_ns=boundary, fixed_trajectory_start_ns=start_ns,
            original_local_deadline=local_deadline, original_outer_deadline=outer_deadline,
            configured_budget_sec=float(timeout), effective_budget_sec=deadline-started,
            epoch_ns=model.epoch_ns, baseline_sdk_counts=list(baseline),
            template_sha256=template_sha256)

        def live():
            lease.check_deadline()
            now, mono = lease.ros_now_ns(), lease.clock()
            if (type(now) is not int or now < boundary or type(mono) not in (int, float)
                    or not math.isfinite(mono) or mono < started):
                raise api.error('POST_COMMIT_STATIONARY_CLOCK_INVALID')
            if now >= start_ns or mono >= deadline:
                raise api.error('POST_COMMIT_STATIONARY_TIMEOUT')
            if (getattr(node, '_physical_reference_lease', None) is not lease
                    or node._manual_control_active()
                    or getattr(node, '_control_reference_epoch_ns', None) != model.epoch_ns
                    or lease.contract is not contract or lease.model is not model
                    or lease.armed_envelope is not None
                    or lease.local_deadline != local_deadline or lease.outer_deadline != outer_deadline
                    or api.message_bytes(lease.template) != template_bytes
                    or contract.wire_plan().joint_trajectory.header.stamp.to_nsec() != start_ns):
                raise api.error('POST_COMMIT_STATIONARY_AUTHORITY_OR_BINDING_CHANGED')
            if api.rospy.is_shutdown():
                raise api.error('POST_COMMIT_STATIONARY_SHUTDOWN')
            return now, mono

        last_transition = None
        while True:
            live()
            # This original provider checks actual accepted feedback, completed
            # command provenance, controller zero derivatives and mapped words.
            # It does not acquire another source model or synthesize samples.
            node._controller_reference_for_execution(names)
            live()
            states = lease.query(phases=(lease.ACTIVE_IDLE,), armed=False)
            now, mono = live()
            report['polls'] += 1
            if len(states) != 2:
                raise api.error('POST_COMMIT_STATIONARY_PAIRED_RECEIPTS_REQUIRED')
            snapshots = []
            for state in states:
                # Original query already validates all typed descriptor,
                # epoch, owner, deadline and response-age fields. Preserve it
                # and additionally assert this specific same-word boundary.
                if (state.phase != lease.ACTIVE_IDLE or state.output_gated is not False
                        or state.evidence_valid is not True
                        or tuple(state.sdk_counts) != baseline):
                    raise api.error('POST_COMMIT_STATIONARY_GATE_OR_WIRE_CHANGED')
                stamps = dict(state_ns=state.header.stamp.to_nsec(), sdk_ns=state.sdk_stamp_ns,
                    encoder_ns=state.encoder_stamp_ns, controller_ns=state.controller_stamp_ns)
                if any(type(v) is not int or v <= 0 or not 0 <= now-v <= 500000000
                        for v in stamps.values()):
                    raise api.error('POST_COMMIT_STATIONARY_SOURCE_STALE_OR_FUTURE')
                if type(state.pending_complete) is not bool or type(state.stationary) is not bool:
                    raise api.error('POST_COMMIT_STATIONARY_EVIDENCE_INVALID')
                snapshots.append(dict(**stamps, phase=state.phase,
                    pending_complete=state.pending_complete, stationary=state.stationary,
                    post_commit_sdk=state.sdk_stamp_ns > boundary))
            report['last_receipts'] = snapshots
            transition = tuple((s['post_commit_sdk'], s['pending_complete'], s['stationary'])
                for s in snapshots)
            if transition != last_transition:
                row = dict(source_ns=now, elapsed_sec=mono-started, receipts=snapshots)
                if len(report['transitions']) < 16: report['transitions'].append(row)
                else: report['transitions_dropped'] += 1
                last_transition = transition
            if all(s['post_commit_sdk'] and s['pending_complete'] and s['stationary'] for s in snapshots):
                live()
                report.update(accepted=True, accepted_source_ns=now, source_elapsed_sec=mono-started)
                return states
            # Sleeping yields this caller. Only the physics owner advances the
            # declared source clock or emits a new command/feedback receipt.
            time.sleep(min(.002, max(0., deadline-mono), max(0., (start_ns-now)*1e-9)))
    except BaseException as exc:
        # Original failures can contain task context/tokens. Keep the exception
        # itself intact for the caller, but never copy arbitrary strings here.
        report['exception_type'] = type(exc).__name__
        reason = str(exc)
        report['reason_code'] = reason if reason.startswith('POST_COMMIT_STATIONARY_') and len(reason) < 128 else 'ORIGINAL_VALIDATOR_REJECTED'
        raise
    finally:
        report['real_wall_elapsed_sec'] = time.perf_counter()-wall_started
        if audit is not None: audit(report)


def transformed_source(original):
    """One exact inserted call; the complete remaining source/AST is frozen."""
    before = textwrap.dedent(inspect.getsource(original))
    if hashlib.sha256(before.encode()).hexdigest() != EXPECTED_HANDLER_SHA256:
        raise ValueError('production reference prepare differs from reviewed source')
    if before.count(INSERTION) != 1 or ADDITION in before:
        raise ValueError('original COMMIT insertion boundary differs')
    after = before.replace(INSERTION, INSERTION+ADDITION)
    if after.replace(ADDITION, '') != before:
        raise ValueError('undeclared post-COMMIT source change')
    tree = ast.parse(after); removed = 0
    for block in ast.walk(tree):
        for field in ('body', 'orelse', 'finalbody'):
            nodes = getattr(block, field, None)
            if not isinstance(nodes, list): continue
            for i, statement in enumerate(list(nodes)):
                expected = ast.parse('_isolated_post_commit_stationary(self, lease)').body[0]
                if ast.dump(statement, include_attributes=False) == ast.dump(expected, include_attributes=False):
                    if i == 0 or ast.dump(nodes[i-1], include_attributes=False) != ast.dump(ast.parse('lease.commit()').body[0], include_attributes=False):
                        raise ValueError('candidate call is not immediately after original COMMIT')
                    nodes.remove(statement); removed += 1
    normalized = ast.dump(tree, include_attributes=False)
    if removed != 1 or normalized != ast.dump(ast.parse(before), include_attributes=False):
        raise ValueError('candidate changed more than one post-COMMIT call')
    return before, after, dict(inserted_calls=1, immediately_after_original_commit=True,
        original_final_controller_check_retained=True, all_other_ast_unchanged=True,
        normalized_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest())


def install(node, output, *, enabled=False, qualified_phase=False, virtual_execution=False, task_clock='wall'):
    """Change only one isolated node instance and return guarded restoration."""
    validate_scope(enabled, qualified_phase=qualified_phase, virtual_execution=virtual_execution, task_clock=task_clock)
    if not enabled: return lambda: None
    root = bound_output(); output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('post-COMMIT output must bind the verified isolated experiment')
    original = node._prepare_physical_reference_lease
    if getattr(original, '__isolated_post_commit_stationary_candidate__', False):
        raise ValueError('post-COMMIT stationary candidate already installed')
    function = getattr(original, '__func__', None)
    if function is None or getattr(original, '__self__', None) is not node:
        raise ValueError('original instance-bound reference prepare required')
    before, after, proof = transformed_source(function)
    output.mkdir(); target = output/'isolated_reference_prepare.py'; target.write_text(after)
    patch = output/'post_commit_stationary.patch'
    patch.write_text(''.join(difflib.unified_diff(before.splitlines(True), after.splitlines(True),
        fromfile='original_reference_prepare', tofile='isolated_reference_prepare')))
    derivation = write_new(output/'derivation.json', dict(schema=1, policy=POLICY,
        original_handler_sha256=hashlib.sha256(before.encode()).hexdigest(),
        candidate_handler_sha256=hashlib.sha256(after.encode()).hexdigest(), proof=proof,
        declared_change='one post-COMMIT original-evidence reconfirmation call',
        reversible_exact_text=True, production_source_modified=False))
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY, enabled=True, default='off',
        source=reference(inspect.getsourcefile(function)), candidate=reference(target), adapter=reference(__file__),
        patch=reference(patch), derivation=derivation, proof=proof,
        scope=dict(qualified_phase=True, virtual_execution=True, task_clock='physics'),
        production_modified=False, production_class_modified=False, physical_parameters_changed=False,
        source_timestamps_changed=False, trajectory_start_changed=False, keepalive_changed=False,
        arm_predicates_changed=False, hardware_deployment_allowed=False,
        full_task_success=None, physical_success=None))
    lock = threading.RLock(); sequence = [0]; active = [0]
    def record(row):
        with lock:
            sequence[0] += 1
            write_new(output/('%06d.json' % sequence[0]), row)
    context = dict(function.__globals__)
    context['_isolated_post_commit_stationary'] = lambda *args: wait_post_commit_stationary(*args, audit=record)
    exec(compile(after, str(target), 'exec'), context)
    copied = context['_prepare_physical_reference_lease']
    @wraps(function)
    def adapted(self, lease):
        with lock: active[0] += 1
        try: return copied(self, lease)
        finally:
            with lock: active[0] -= 1
    adapted.__isolated_post_commit_stationary_candidate__ = True
    had_instance = '_prepare_physical_reference_lease' in vars(node)
    prior = vars(node).get('_prepare_physical_reference_lease')
    installed = MethodType(adapted, node); node._prepare_physical_reference_lease = installed
    def restore():
        with lock:
            if active[0] or node._prepare_physical_reference_lease is not installed:
                raise RuntimeError('cannot restore an active or replaced reference prepare')
            if had_instance: node._prepare_physical_reference_lease = prior
            else: del node._prepare_physical_reference_lease
    return restore
