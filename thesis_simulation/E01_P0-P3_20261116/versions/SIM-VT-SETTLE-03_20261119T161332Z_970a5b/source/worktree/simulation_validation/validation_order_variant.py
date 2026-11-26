"""Default-off, request-local reordering of unchanged contact validators.

Install after isolated transport and before gateway construction/service
registration. The production handler is copied with seven bounded textual
edits. Its path constructors, held-stage starts, deadlines and final fresh
feedback/scene checks remain intact. Only selected-pregrasp/guide validation
is deferred until the complete original contact validator has returned.
Pending dictionaries explicitly contain no path verification or authority.
Survivors drain every frozen original check before success or local caching.
No motion verdict or deferred work crosses a request or a thread.
"""
import ast
from copy import deepcopy
import difflib
from functools import wraps
import inspect
import json
from pathlib import Path
import textwrap
import threading
import time

from .evidence import digest, plain, reference, write_new
from .frozen_collision_replay import bound_output


POLICY = 'isolated_contact_first_then_all_original_pregrasp_checks_v1'
LOCAL = threading.local()
WORKSPACE = Path(__file__).resolve().parents[1]
CONSTRUCTORS = frozenset(('_plan_pose_from_start_state', '_plan_joint_from_start_state',
    '_plan_cartesian_from_start_state', 'check_pose_sequence', 'select_held_pregrasp_endpoint',
    'predict_held_approach', 'PoseStamped'))
TRANSFORMS = (
    ('    metrics = {}\n', '    _order_attach(audit)\n    metrics = {}\n'),
    ('command_path_validator=lambda path: validate_held_guide_path_bounds(path,\n'
     '                                    begin_sdk, final_sdk)',
     'command_path_validator=lambda path, begin_sdk=tuple(begin_sdk), final_sdk=tuple(final_sdk): '
     'validate_held_guide_path_bounds(path,\n                                    begin_sdk, final_sdk)'),
    ("cache = getattr(self, '_contact_precheck_cache', {})", 'cache = _order_request_cache()'),
    ('            if not cached:\n                cache[cache_key]',
     '            if not cached:\n                _order_assert_complete()\n                cache[cache_key]'),
    ('self._contact_precheck_cache = cache', '_order_store_request_cache(cache)'),
    ('            audit.update(success=True, completion_sample=current)',
     '            _order_assert_complete()\n            audit.update(success=True, completion_sample=current)'),
    ('        except Exception as exc:\n            code = ',
     '        except Exception as exc:\n            failed_stage = _order_failure_stage(failed_stage)\n            code = '),
)


def _construction_ast(source):
    tree = ast.parse(source)
    calls, starts = [], []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            name = getattr(node.func, 'attr', getattr(node.func, 'id', ''))
            if name in CONSTRUCTORS:
                calls.append(ast.dump(node, include_attributes=False))
        if isinstance(node, ast.FunctionDef) and node.name == 'actual_stage_state':
            starts.append(ast.dump(node, include_attributes=False))
    return dict(constructor_calls=calls, actual_stage_state=starts)


def transformed_source(original):
    before = textwrap.dedent(inspect.getsource(original))
    after = before
    for old, new in TRANSFORMS:
        if after.count(old) != 1:
            raise ValueError('production contact handler differs at audited transform: '+old[:70])
        after = after.replace(old, new)
    proof = _construction_ast(before)
    if not proof['constructor_calls'] or len(proof['actual_stage_state']) != 1:
        raise ValueError('original path construction/source handoff proof unavailable')
    if proof != _construction_ast(after):
        raise ValueError('isolated transform changed a constructor or held-stage start')
    return before, after, dict(constructor_and_stage_start_ast_sha256=digest(proof),
        constructor_calls=len(proof['constructor_calls']), transforms=len(TRANSFORMS),
        constructor_ast_unchanged=True, actual_stage_state_ast_unchanged=True)


def _fingerprint(module, args, kwargs):
    path, fk, sample, scene, gripper, opening, _planner, state, _collision, _remaining = args
    cad = getattr(fk, 'finger_cad_model', None)
    validator = kwargs.get('command_path_validator')
    hold = module.JointTrajectoryPoint(positions=list(path.joint_trajectory.points[0].positions),
        velocities=[0.]*6, accelerations=[0.]*6)
    return dict(path_wire_sha256=module.wire_digest(path),
        hold_wire_sha256=module.wire_digest(hold), state_wire_sha256=module.wire_digest(state),
        sample=deepcopy(sample), scene=plain(scene), gripper=plain(gripper), opening_m=opening,
        fk=dict(model_sha256=fk.model_sha256, names=fk.names, base=fk.base_frame, tool=fk.tool_frame,
            chain=plain(fk.chain), limits=plain(fk.limits),
            cad_provenance=deepcopy(cad.provenance) if cad is not None else None),
        command_validator_defaults=plain(getattr(validator, '__defaults__', None)),
        following_model=plain(kwargs.get('following_model')),
        scheduled_start_ns=kwargs.get('scheduled_start_ns'), replay_stage=kwargs.get('replay_stage', 'pregrasp'))


class _Request:
    def __init__(self, module, request):
        self.module = module
        self.jobs = []
        self.audit = None
        self.cache = {}
        self.contact_complete = False
        self.drained = False
        self.failed_stage = None
        self.request = request
        self.request_wire_sha256 = module.wire_digest(request)
        self.report = dict(policy=POLICY, request_wire_sha256=self.request_wire_sha256,
            plan_id=str(request.plan.plan_id), source_stamp_ns=request.plan.header.stamp.to_nsec(),
            execution_authorized=False, all_deferred_checks_completed=False,
            contact_validation_completed=False, deferred_checks=[],
            cross_request_cache_used=False, deadline_extended=False,
            original_wall_timing_preserved=False, maximum_deferred_checks=3)

    def attach(self, audit):
        if self.audit is not None:
            raise self.module.ContactPrecheckError('duplicate validation-order request audit')
        self.audit = audit
        audit['validation_order'] = self.report

    def selected(self, *args, **kwargs):
        if self.drained or self.contact_complete or len(args) != 10 or len(self.jobs) >= 3:
            raise self.module.ContactPrecheckError('unsupported deferred validation call or budget')
        if set(kwargs)-{'command_path_validator', 'failure_sink', 'replay_stage',
                        'following_model', 'scheduled_start_ns'}:
            raise self.module.ContactPrecheckError('unknown deferred validation argument')
        stage = kwargs.get('replay_stage', 'pregrasp')
        if stage not in ('pregrasp', 'approach'):
            raise self.module.ContactPrecheckError('unsupported deferred original stage')
        # Keep planner, live absolute-deadline callback and original failure
        # sink by identity; all numerical geometry and message bytes are copied.
        frozen = tuple(deepcopy(value) if index in (0, 1, 2, 3, 4, 7) else value
                       for index, value in enumerate(args))
        options = dict(kwargs)
        if 'following_model' in options:
            options['following_model'] = deepcopy(options['following_model'])
        validator = options.get('command_path_validator')
        if validator is not None and (getattr(validator, '__closure__', None)
                or len(getattr(validator, '__defaults__', ()) or ()) != 2):
            raise self.module.ContactPrecheckError('held-guide endpoints were not frozen at creation')
        binding = _fingerprint(self.module, frozen, options)
        if digest(binding) != digest(_fingerprint(self.module, args, kwargs)):
            raise self.module.ContactPrecheckError('freezing changed path/hold/source inputs')
        placeholder = dict(scope='deferred_original_validation_pending', path_verified=False,
            execution_authorized=False, future_following_verified=False,
            deferred_original_stage=stage, deferred_index=len(self.jobs),
            path_wire_sha256=binding['path_wire_sha256'])
        row = dict(index=len(self.jobs), original_stage=stage, status='pending_unverified',
            path_verified=False, execution_authorized=False, binding=plain(binding),
            binding_sha256=digest(binding))
        self.report['deferred_checks'].append(row)
        self.jobs.append(dict(function=self.module.validate_selected_pregrasp_path,
            args=frozen, kwargs=options, placeholder=placeholder, row=row))
        return placeholder

    def contact(self, *args, **kwargs):
        if self.contact_complete or self.drained:
            raise self.module.ContactPrecheckError('duplicate contact validation in request')
        self.report['contact_nominal_wire_sha256'] = self.module.wire_digest(args[0])
        # This unchanged function contains BOTH terminal screens, BOTH full
        # continuous geometry checks and whole-arm predicted-command checks.
        result = self.module.validate_contact_prediction(*args, **kwargs)
        self.contact_complete = True
        self.report['contact_validation_completed'] = True
        self.report['contact_validation_report'] = deepcopy(result)
        self.drain()
        return result

    def drain(self):
        if not self.contact_complete or self.drained or not self.jobs:
            raise self.module.ContactPrecheckError('missing original pregrasp checks or duplicate drain')
        for job in self.jobs:
            row = job['row']
            began, cpu = time.monotonic(), time.thread_time()
            try:
                if digest(_fingerprint(self.module, job['args'], job['kwargs'])) != row['binding_sha256']:
                    raise self.module.ContactPrecheckError('deferred path/hold/source binding changed')
                result = job['function'](*job['args'], **job['kwargs'])
                if (not isinstance(result, dict) or result.get('scope') != 'constant_bias_full_pregrasp_curves'
                        or not result.get('command') or not result.get('predicted_actual')
                        or result.get('execution_authorized') is not False
                        or result.get('future_following_verified') is not False):
                    raise self.module.ContactPrecheckError('original deferred checker returned incomplete evidence')
                if digest(_fingerprint(self.module, job['args'], job['kwargs'])) != row['binding_sha256']:
                    raise self.module.ContactPrecheckError('original deferred checker mutated frozen inputs')
                job['placeholder'].clear()
                job['placeholder'].update(result)
                row.update(status='original_checks_passed', path_verified=True,
                    result_sha256=digest(result))
            except BaseException as exc:
                self.failed_stage = row['original_stage']
                row.update(status='original_checks_rejected', path_verified=False,
                    reason=str(exc), exception_type=type(exc).__name__)
                raise
            finally:
                row.update(wall_sec=time.monotonic()-began, thread_cpu_sec=time.thread_time()-cpu)
        self.drained = True
        self.assert_complete()

    def assert_complete(self):
        if (not self.contact_complete or not self.drained or not self.jobs
                or self.jobs[0]['row']['original_stage'] != 'pregrasp'
                or any(job['row']['status'] != 'original_checks_passed' for job in self.jobs)
                or self.module.wire_digest(self.request) != self.request_wire_sha256):
            raise self.module.ContactPrecheckError('unverified/missing deferred checks or request changed')
        self.report['all_deferred_checks_completed'] = True


def install(output, *, enabled=False):
    """Install before gateway construction; return a restore callback."""
    if enabled is not True:
        return lambda: None
    root = bound_output()
    output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('order-variant output must bind the verified isolated experiment')
    from alicia_flexible_grasp.robot import contact_sequence_precheck as module
    cls = module.ContactSequencePrecheckGateway
    original = cls.handle_contact_sequence_precheck
    if getattr(original, '__isolated_validation_order__', False):
        raise ValueError('validation-order variant already installed')
    before, after, proof = transformed_source(original)
    output.mkdir()
    source = output/'isolated_contact_handler.py'
    source.write_text(after)
    patch = output/'validation_order.patch'
    patch.write_text(''.join(difflib.unified_diff(before.splitlines(True), after.splitlines(True),
        fromfile='original_contact_handler', tofile='isolated_contact_handler')))
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY, enabled=True,
        source=reference(inspect.getsourcefile(original)), candidate=reference(source),
        adapter=reference(__file__), patch=reference(patch), proof=proof,
        default='off', gates_changed=False, physical_parameters_changed=False,
        hardware_deployment_allowed=False, no_cross_request_cache=True,
        source_timestamps_changed=False, identical_wall_timing_claimed=False,
        full_contact_validator_unchanged=True, full_pregrasp_validator_unchanged=True))

    def current():
        scope = getattr(LOCAL, 'request', None)
        if scope is None:
            raise module.ContactPrecheckError('validation-order request owner unavailable')
        return scope

    def selected(*args, **kwargs):
        scope = getattr(LOCAL, 'request', None)
        return (scope.selected(*args, **kwargs) if scope is not None
                else module.validate_selected_pregrasp_path(*args, **kwargs))

    def contact(*args, **kwargs):
        scope = getattr(LOCAL, 'request', None)
        return (scope.contact(*args, **kwargs) if scope is not None
                else module.validate_contact_prediction(*args, **kwargs))

    def store_cache(cache):
        current().assert_complete()
        if cache is not current().cache:
            raise module.ContactPrecheckError('cross-request validation cache unavailable')

    context = dict(original.__globals__)
    context.update(validate_selected_pregrasp_path=selected, validate_contact_prediction=contact,
        _order_attach=lambda audit: current().attach(audit),
        _order_request_cache=lambda: current().cache,
        _order_store_request_cache=store_cache,
        _order_assert_complete=lambda: current().assert_complete(),
        _order_failure_stage=lambda stage: current().failed_stage or stage)
    exec(compile(after, str(source), 'exec'), context)
    copied = context['handle_contact_sequence_precheck']
    lock = threading.RLock()
    sequence, active = [0], [0]

    @wraps(original)
    def ordered(self, request):
        # Only the exact held-approach/lookahead configuration has pure early
        # checks with the audited constructors. Everything else stays original.
        config = module.rospy.get_param('/grasp', {})
        supported = isinstance(config, dict) and all(config.get(key) is True for key in (
            'unknown_contact_cartesian_compensation_enabled',
            'unknown_approach_held_axes_feedforward_enabled',
            'pregrasp_cartesian_compensation_enabled', 'unknown_pregrasp_feedforward_enabled',
            'unknown_pregrasp_held_axes_feedforward_enabled'))
        if not supported or getattr(LOCAL, 'request', None) is not None:
            return original(self, request)
        scope = _Request(module, request)
        with lock:
            sequence[0] += 1
            seq = sequence[0]
            active[0] += 1
        LOCAL.request = scope
        try:
            response = copied(self, request)
            if response.success:
                scope.assert_complete()
            scope.report.update(response_success=bool(response.success),
                response_failure_code=str(response.failure_code),
                response_failed_stage=str(response.failed_stage))
            return response
        except BaseException as exc:
            scope.report.update(exception_type=type(exc).__name__, exception=str(exc))
            raise
        finally:
            for job in scope.jobs:
                if job['row']['status'] == 'pending_unverified':
                    job['row']['status'] = 'not_executed_request_rejected'
            try:
                write_new(output/('%06d.json' % seq), scope.report)
            finally:
                del LOCAL.request
                with lock:
                    active[0] -= 1
    ordered.__isolated_validation_order__ = True
    cls.handle_contact_sequence_precheck = ordered

    def restore():
        with lock:
            if active[0] or cls.handle_contact_sequence_precheck is not ordered:
                raise RuntimeError('cannot restore an active or replaced validation-order hook')
            cls.handle_contact_sequence_precheck = original
    return restore
