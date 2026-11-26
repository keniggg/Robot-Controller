"""Default-off isolated correction of two contact geometry baseline arguments.

Use the original live completed-reference provider in the trajectory's domain.
The original retimed trajectory, zero-velocity/acceleration requirement, source
clocks, ownership, model and continuous geometry checks remain unchanged.
Production files and class methods are never patched.
"""
import ast
import difflib
from functools import wraps
import hashlib
import inspect
import math
import numbers
from pathlib import Path
import textwrap
import threading
from types import MethodType, SimpleNamespace

from .evidence import digest, plain, reference, write_new
from .frozen_collision_replay import bound_output


POLICY = 'isolated_live_contact_geometry_baseline_v1'
EXPECTED_HANDLER_SHA256 = 'fda151d62063956ecfa8344b91bd55c226658aa7e5f57a3aceb7a95ee17a2954'
TRANSFORMS = (
    ('opening, nominal.joint_trajectory.points[0])',
     "opening, _isolated_contact_geometry_baseline(self, context, nominal, sample, 'physical'))"),
    ('opening, shifted.joint_trajectory.points[0])',
     "opening, _isolated_contact_geometry_baseline(self, context, shifted, sample, 'wire'))"),
)


def validate_scope(enabled, *, qualified_phase, virtual_execution, task_clock):
    if type(enabled) is not bool or (enabled and not (
            qualified_phase is True and virtual_execution is True and task_clock == 'physics')):
        raise ValueError('contact geometry baseline candidate requires qualified isolated physical-time execution')


def _api():
    from alicia_flexible_grasp.robot.following_model import ARM_NAMES, validate_source_bias_model
    from alicia_flexible_grasp.robot.mapped_contact_execution import following_options
    from alicia_flexible_grasp.robot.observation_path_guard import ObservationPathError, wire_digest
    return SimpleNamespace(names=ARM_NAMES, validate_model=validate_source_bias_model,
        following_options=following_options, error=ObservationPathError, wire_digest=wire_digest)


def _vector(value, names, label, error):
    try:
        result = tuple(value)
    except TypeError as exc:
        raise error('CONTACT_GEOMETRY_BASELINE_INVALID_'+label) from exc
    if (len(result) != len(names) or any(isinstance(x, bool) or not isinstance(x, numbers.Real)
            or not math.isfinite(x) for x in result)):
        raise error('CONTACT_GEOMETRY_BASELINE_INVALID_'+label)
    return result


def geometry_baseline(node, context, trajectory, sample, reference_domain, *, audit=None):
    """Return the original provider's unchanged hold, never the first waypoint.

The frozen source pair must still describe the start of this same path. This
uses the original 1e-9 start-position contract and never edits path derivatives
or substitutes a synthetic stationary point for a rejected live reference.
"""
    api = _api()
    report = dict(schema=1, policy=POLICY, reference_domain=reference_domain,
        provider='_observation_reference_for_domain', accepted=False,
        trajectory_modified=False, hold_values_modified=False,
        source_timestamps_changed=False, execution_authorized=False)
    try:
        if reference_domain not in ('physical', 'wire') or not isinstance(context, dict) or not isinstance(sample, dict):
            raise api.error('CONTACT_GEOMETRY_BASELINE_CONTEXT_INVALID')
        names = tuple(trajectory.joint_trajectory.joint_names)
        if names != tuple(api.names) or not trajectory.joint_trajectory.points:
            raise api.error('CONTACT_GEOMETRY_BASELINE_JOINTS_INVALID')
        original_wire = api.wire_digest(trajectory)
        original_sample = digest(sample)
        episode = context.get('physical_reference_episode')
        model = api.validate_model(api.following_options(context).get('following_model'), sample)
        if context.get('epoch') != model.epoch_ns:
            raise api.error('CONTACT_GEOMETRY_BASELINE_EPOCH_CHANGED')
        original_model = model.digest
        report.update(trajectory_sha256=original_wire, sample_sha256=original_sample,
            source_bias_sha256=original_model, binding_id=model.binding_id, epoch_ns=model.epoch_ns)
        provider = getattr(node, '_observation_reference_for_domain', None)
        if not callable(provider):
            raise api.error('CONTACT_GEOMETRY_BASELINE_PROVIDER_UNAVAILABLE')
        # The original provider retains its own freshness, completed-command,
        # zero-v/a, successful SDK words, epoch and current-model checks.
        hold = provider(names, model, reference_domain)
        vectors = {field: _vector(getattr(hold, field, ()), names, field.upper(), api.error)
            for field in ('positions', 'velocities', 'accelerations')}
        if any(x != 0. for field in ('velocities', 'accelerations') for x in vectors[field]):
            raise api.error('controller desired state is not a stationary hold')
        first = _vector(trajectory.joint_trajectory.points[0].positions, names, 'PATH_START', api.error)
        expected = _vector(sample['accepted_positions_rad' if reference_domain == 'physical'
            else 'sdk_positions_rad'], names, 'SOURCE_START', api.error)
        if (any(abs(a-b) > 1e-9 for a,b in zip(vectors['positions'], first))
                or any(abs(a-b) > 1e-9 for a,b in zip(vectors['positions'], expected))):
            raise api.error('CONTACT_GEOMETRY_BASELINE_START_CHANGED')
        if (api.wire_digest(trajectory) != original_wire or digest(sample) != original_sample
                or context.get('physical_reference_episode') is not episode
                or api.following_options(context).get('following_model') is not model
                or api.validate_model(model, sample).digest != original_model):
            raise api.error('CONTACT_GEOMETRY_BASELINE_SOURCE_CHANGED')
        report.update(accepted=True, joint_names=list(names), hold=plain(vectors),
            first_waypoint_positions=plain(first), frozen_source_start=plain(expected),
            original_start_tolerance_rad=1e-9,
            provider_metadata={key: plain(getattr(hold, key)) for key in (
                'controller_stamp_sec', 'sdk_stamp_sec', 'reference_domain', 'physical_positions',
                'physical_binding_id', 'source_bias_sha256') if hasattr(hold, key)})
        return hold
    except BaseException as exc:
        report.update(exception_type=type(exc).__name__, reason=str(exc))
        raise
    finally:
        if audit is not None: audit(report)


def transformed_source(original):
    """Exact known source, reversible two-argument edit, complete AST proof."""
    before = textwrap.dedent(inspect.getsource(original))
    if hashlib.sha256(before.encode()).hexdigest() != EXPECTED_HANDLER_SHA256:
        raise ValueError('production contact linear handler differs from reviewed source')
    after = before
    for old, new in TRANSFORMS:
        if after.count(old) != 1:
            raise ValueError('production contact linear baseline argument differs')
        after = after.replace(old, new)
    restored = after
    for old, new in reversed(TRANSFORMS): restored = restored.replace(new, old)
    if restored != before: raise ValueError('undeclared contact geometry source change')
    tree = ast.parse(after); changed = []
    domains = {'nominal': 'physical', 'shifted': 'wire'}
    for call in ast.walk(tree):
        if not isinstance(call, ast.Call) or not isinstance(call.func, ast.Name) or call.func.id != 'validate_observation_trajectory':
            continue
        if not call.args or not isinstance(call.args[0], ast.Name) or call.args[0].id not in domains: continue
        path = call.args[0].id; last = call.args[-1]
        expected = ast.parse("_isolated_contact_geometry_baseline(self, context, %s, sample, %r)" % (path, domains[path]), mode='eval').body
        if len(call.args) != 6 or call.keywords or ast.dump(last) != ast.dump(expected):
            raise ValueError('candidate edit is not the exact final baseline argument')
        call.args[-1] = ast.parse(path+'.joint_trajectory.points[0]', mode='eval').body
        changed.append(path)
    normalized = ast.dump(tree, include_attributes=False)
    original_ast = ast.dump(ast.parse(before), include_attributes=False)
    if sorted(changed) != ['nominal', 'shifted'] or normalized != original_ast:
        raise ValueError('candidate changed more than the two audited baseline arguments')
    return before, after, dict(transforms=2, baseline_arguments_only=True,
        all_other_ast_unchanged=True, normalized_ast_sha256=hashlib.sha256(normalized.encode()).hexdigest(),
        original_handler_sha256=EXPECTED_HANDLER_SHA256, trajectory_construction_unchanged=True,
        original_validators_unchanged=True)


def install(node, output, *, enabled=False, qualified_phase=False, virtual_execution=False, task_clock='wall'):
    """Install on one isolated gateway instance; return a guarded restore()."""
    validate_scope(enabled, qualified_phase=qualified_phase, virtual_execution=virtual_execution, task_clock=task_clock)
    if not enabled: return lambda: None
    root = bound_output(); output = Path(output).absolute()
    if output.resolve() != output or root not in output.parents:
        raise ValueError('contact baseline output must bind the verified isolated experiment')
    original = node._handle_contact_linear
    if getattr(original, '__isolated_contact_geometry_baseline_candidate__', False):
        raise ValueError('contact geometry baseline candidate already installed')
    function = getattr(original, '__func__', None)
    if function is None or getattr(original, '__self__', None) is not node:
        raise ValueError('original instance-bound contact handler required')
    before, after, proof = transformed_source(function)
    output.mkdir(); target = output/'isolated_contact_linear_handler.py'; target.write_text(after)
    patch = output/'contact_geometry_baseline.patch'
    patch.write_text(''.join(difflib.unified_diff(before.splitlines(True), after.splitlines(True),
        fromfile='original_contact_linear_handler', tofile='isolated_contact_linear_handler')))
    derivation = write_new(output/'derivation.json', dict(schema=1, policy=POLICY,
        original_handler_sha256=hashlib.sha256(before.encode()).hexdigest(),
        candidate_handler_sha256=hashlib.sha256(after.encode()).hexdigest(), proof=proof,
        declared_change='only two validate_observation_trajectory final baseline arguments',
        nominal_reference_domain='physical', shifted_reference_domain='wire',
        reversible_exact_text=True, production_source_modified=False))
    write_new(output/'configuration.json', dict(schema=1, policy=POLICY, enabled=True, default='off',
        source=reference(inspect.getsourcefile(function)), candidate=reference(target), adapter=reference(__file__),
        patch=reference(patch), derivation=derivation, proof=proof,
        scope=dict(qualified_phase=True,virtual_execution=True,task_clock='physics'),
        production_modified=False, production_class_modified=False, physical_parameters_changed=False,
        source_timestamps_changed=False, trajectory_bytes_changed=False, zero_derivatives_synthesized=False,
        completed_reference_provider_unchanged=True, hardware_deployment_allowed=False,
        full_task_success=None, physical_success=None))
    lock = threading.RLock(); sequence = [0]; active = [0]
    def record(row):
        with lock:
            sequence[0] += 1
            write_new(output/('%06d.json' % sequence[0]), row)
    context = dict(function.__globals__)
    context['_isolated_contact_geometry_baseline'] = lambda *args: geometry_baseline(*args, audit=record)
    exec(compile(after, str(target), 'exec'), context)
    copied = context['_handle_contact_linear']
    @wraps(function)
    def adapted(self, request, index):
        with lock: active[0] += 1
        try: return copied(self, request, index)
        finally:
            with lock: active[0] -= 1
    adapted.__isolated_contact_geometry_baseline_candidate__ = True
    had_instance = '_handle_contact_linear' in vars(node); prior = vars(node).get('_handle_contact_linear')
    installed = MethodType(adapted, node); node._handle_contact_linear = installed
    def restore():
        with lock:
            if active[0] or node._handle_contact_linear is not installed:
                raise RuntimeError('cannot restore an active or replaced contact geometry handler')
            if had_instance: node._handle_contact_linear = prior
            else: del node._handle_contact_linear
    return restore
